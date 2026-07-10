from shapely_prueba import crear_contorno
from calculo_coordenadas import global_a_local, local_a_global
from cinematica import calcular_angulos, calcular_coordenadas
import trimesh
from shapely.ops import unary_union



# Función: hay_colision_en_destino -----------------
# Evalúa si existe alguna colisión estática entre los cuatro brazos robóticos una vez que han alcanzado 
# sus puntos de destino finales. Utiliza la cinemática para calcular la posición exacta de cada eslabón 
# y crea polígonos 2D (con Shapely) para comprobar geométricamente si algún par de brazos se superpone, 
# asegurando que la asignación final sea físicamente viable y segura.

def hay_colision_en_destino(bases, orientaciones, codo, xo, yo, mejor):

    # Paso 1: construir los objetos Shapely de cada brazo en su posición final
    eslabones=[]
    for i in range(4):
        j=mejor[i]  # punto asignado al brazo i

        # Pasamos el punto destino de global a local para ese brazo
        xl, yl=global_a_local(xo[j], yo[j], bases[i], orientaciones[i])

        # Calculamos los ángulos para llegar a ese punto
        t1, t2=calcular_angulos(xl, yl, codo)

        # Calculamos las coordenadas del codo y efector en local
        x_codo_l, y_codo_l, _,_=calcular_coordenadas(t1, t2)

        # Pasamos todo a global
        gx0, gy0=local_a_global(0, 0, bases[i], orientaciones[i])
        gx1, gy1=local_a_global(x_codo_l, y_codo_l, bases[i], orientaciones[i])


        # Construimos los objetos Shapely de los dos eslabones
        t1_global=t1 + orientaciones[i]
        eslabon1, eslabon2=crear_contorno(gx0, gy0, gx1, gy1, t1_global, t2)

        eslabones.append((eslabon1, eslabon2))

    # Paso 2: comprobar todos los pares de brazos
    pares=[(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]

    for (a, b) in pares:
        eslabon1_a, eslabon2_a = eslabones[a]
        eslabon1_b, eslabon2_b = eslabones[b]

        # Comparamos cada eslabón del brazo a contra cada eslabón del brazo b
        if eslabon1_a.intersects(eslabon1_b):
            return True
        if eslabon1_a.intersects(eslabon2_b):
            return True
        if eslabon2_a.intersects(eslabon1_b):
            return True
        if eslabon2_a.intersects(eslabon2_b):
            return True

    return False


# Función: hay_colision_en_trayectoria_optimizado -----------------
# Determina si ocurre alguna colisión a lo largo de toda la trayectoria de movimiento de los brazos. 
# Para ello, utiliza la función de cálculo de "sombras" o áreas de barrido 2D (el espacio total que 
# barre cada brazo durante su recorrido) y verifica si estas huellas se cruzan entre sí en algún momento.

def hay_colision_en_trayectoria_optimizado(estado_trayectorias, orientaciones):
    sombras = calcular_sombras_optimizado(estado_trayectorias, orientaciones)
    
    pares=[(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]
    for (a, b) in pares:
        if sombras[a].intersects(sombras[b]):
            return True
    return False


# Función: calcular_sombras_optimizado -----------------
# Construye el área total o "sombra" que ocupa cada brazo robótico a lo largo de todo su movimiento. 
# Toma las posiciones precalculadas en cada instante de tiempo de la trayectoria, genera los contornos 
# geométricos de los eslabones y los fusiona en un único polígono por brazo utilizando operaciones 
# booleanas de unión, creando un mapa completo del espacio transitado.

def calcular_sombras_optimizado(estado_trayectorias, orientaciones):
    from shapely.ops import unary_union

    n_puntos=estado_trayectorias.shape[1]
    sombras=[]

    for i in range(4):
        formas=[]
        for k in range(n_puntos):
            # Extraer variables del estado precalculado
            t1=estado_trayectorias[i, k, 0]
            t2=estado_trayectorias[i, k, 1]
            gx0=estado_trayectorias[i, k, 2]
            gy0=estado_trayectorias[i, k, 3]
            gx1=estado_trayectorias[i, k, 4]
            gy1=estado_trayectorias[i, k, 5]

            # Construir contorno directamente
            t1_global=t1 + orientaciones[i]
            eslabon1, eslabon2=crear_contorno(gx0, gy0, gx1, gy1, t1_global, t2)

            formas.append(eslabon1)
            formas.append(eslabon2)

        sombras.append(unary_union(formas))

    return sombras


# Función: _construir_manager_colision -----------------
# Crea un gestor de colisiones 3D utilizando una técnica de barrido en el espacio-tiempo. Rellena los huecos 
# entre cada instante de la trayectoria extruyendo los polígonos 2D a lo largo de un eje que representa el tiempo. 
# Agrupa ambos eslabones de un mismo brazo en una única malla continua para que el sistema (Trimesh) evalúe de 
# manera muy precisa las colisiones únicamente entre brazos distintos, evitando falsos positivos internos.


def _construir_manager_colision(estado_trayectorias, orientaciones):
    # Construye el CollisionManager de trimesh con el volumen espacio-tiempo
    # de cada brazo. Se extrae en una funcion propia porque tanto
    # comprobar_colision_trimesh como detectar_brazos_en_colision necesitan
    # exactamente esta misma construccion, solo cambia que se hace despues
    # con el resultado (booleano puro, o el detalle de que pares chocan).
    n_puntos=estado_trayectorias.shape[1]
    manager=trimesh.collision.CollisionManager()
    
    for i in range(4):
        # Guardamos eslabon1 y eslabon2 de cada instante por separado,
        # para construir el barrido de cada eslabon con precision,
        # sin sobre-aproximar fusionandolos en una unica figura mas grande.
        eslabones1 = []
        eslabones2 = []
        for k in range(n_puntos):
            t1=estado_trayectorias[i, k, 0]
            t2=estado_trayectorias[i, k, 1]
            gx0=estado_trayectorias[i, k, 2]
            gy0=estado_trayectorias[i, k, 3]
            gx1=estado_trayectorias[i, k, 4]
            gy1=estado_trayectorias[i, k, 5]

            t1_global=t1 + orientaciones[i]
            eslabon1, eslabon2 = crear_contorno(gx0, gy0, gx1, gy1, t1_global, t2)
            eslabones1.append(eslabon1)
            eslabones2.append(eslabon2)

        # Construimos el volumen espacio-tiempo CONTINUO de cada eslabon,
        # rellenando el hueco entre cada par de instantes consecutivos con
        # la envolvente convexa de ambas siluetas (aproximacion del barrido real)
        bloques=[]
        for lista_eslabones in (eslabones1, eslabones2):
            for k in range(n_puntos - 1):
                envolvente = unary_union(
                    [lista_eslabones[k], lista_eslabones[k + 1]]
                ).convex_hull
                malla_3d=trimesh.creation.extrude_polygon(envolvente, height=1.0)
                malla_3d.apply_translation([0, 0, k])
                bloques.append(malla_3d)

        # IMPORTANTE: ambos eslabones del MISMO brazo se concatenan en una
        # unica malla y se añaden como UN SOLO objeto al manager. Asi, el
        # CollisionManager solo comprueba colisiones ENTRE objetos distintos
        # (brazo_0 vs brazo_1, brazo_0 vs brazo_2...), nunca entre el
        # eslabon1 y el eslabon2 de un mismo brazo.
        malla_completa_brazo=trimesh.util.concatenate(bloques)
        manager.add_object(f'brazo_{i}', malla_completa_brazo)

    return manager


# Función: comprobar_colision_trimesh -----------------
# Actúa como una función de verificación rápida que utiliza el gestor de colisiones espacio-temporales de 
# Trimesh. Su único propósito es devolver un simple valor booleano indicando si se produce o no algún 
# choque entre cualquier par de brazos en cualquier instante del recorrido continuo.


def comprobar_colision_trimesh(estado_trayectorias, orientaciones):
    manager=_construir_manager_colision(estado_trayectorias, orientaciones)
    hay_colision=manager.in_collision_internal()
    return hay_colision


# Función: detectar_brazos_en_colision -----------------
# Identifica y devuelve específicamente qué brazos están involucrados en una colisión durante su movimiento. 
# En lugar de solo indicar que existe un choque (booleano), extrae del gestor de colisiones los índices 
# únicos de los brazos conflictivos, lo que resulta fundamental para saber exactamente a qué robots hay 
# que recalcularles o modificarles la trayectoria.

def detectar_brazos_en_colision(estado_trayectorias, orientaciones):
    # Igual que comprobar_colision_trimesh, pero en vez de devolver solo
    # True/False, devuelve el CONJUNTO de indices de brazo que participan
    # en al menos una colision (sin importar con quien especificamente).
    # Ejemplo: si brazo 0 choca con brazo 1, y por separado brazo 2 choca
    # con brazo 3, devuelve {0, 1, 2, 3}.
    # trimesh permite pedir los nombres de los pares en colision directamente
    # con return_names=True, evitando tener que reimplementar la comparacion
    # par a par.
    manager=_construir_manager_colision(estado_trayectorias, orientaciones)
    hay_colision, nombres_en_colision=manager.in_collision_internal(return_names=True)

    if not hay_colision:
        return set()

    brazos_en_colision=set()
    for nombre_a, nombre_b in nombres_en_colision:
        brazos_en_colision.add(int(nombre_a.split('_')[1]))
        brazos_en_colision.add(int(nombre_b.split('_')[1]))

    return brazos_en_colision