import numpy as np
from calculo_coordenadas import global_a_local, local_a_global
from cinematica import calcular_angulos, calcular_coordenadas
import itertools


# Función: calcular_puntos_maximos -----------------
# Determina la cantidad máxima de pasos (puntos discretos) necesarios para que todos los brazos completen 
# su recorrido. Calcula la distancia euclidiana entre el inicio y el fin de cada brazo y la divide por un paso 
# máximo permitido, devolviendo el mayor número de puntos resultante. Esto es clave para poder sincronizar el 
# tiempo de viaje de todos los motores basándose en la trayectoria más larga.

def calcular_puntos_maximos(brazos_x_ini, brazos_y_ini, brazos_x_fin, brazos_y_fin, paso_maximo=0.5):
    
    puntos_max=20
    for i in range(len(brazos_x_ini)):
        distancia=np.sqrt((brazos_x_fin[i] - brazos_x_ini[i])**2 + (brazos_y_fin[i] - brazos_y_ini[i])**2) # Calcula la distancia euclidiana entre el punto inicial y final del brazo i
        puntos=int(np.ceil(distancia / paso_maximo)) # Calcula el número de puntos necesarios para recorrer esa distancia con el paso máximo permitido
        if puntos > puntos_max: # Si el número de puntos calculado para este brazo es mayor que el máximo actual, actualiza el máximo
            puntos_max=puntos
    return puntos_max


# Función: generar_trayectoria_base -----------------
# Construye matemáticamente una línea recta entre un punto de inicio y un punto de destino en el espacio. 
# Utiliza interpolación lineal para generar arreglos con la cantidad exacta de coordenadas intermedias solicitadas, 
# redondeando los resultados a 5 decimales para mantener la precisión durante la ejecución del movimiento.

def generar_trayectoria_base(punto_inicial_x, punto_inicial_y, punto_final_x, punto_final_y, puntos_inter):
    
    # Genera un arreglo de valores x y otro de valores y que representan la trayectoria lineal entre los puntos inicial y final
    x_vals=np.round(np.linspace(punto_inicial_x, punto_final_x, puntos_inter), 5)
    y_vals=np.round(np.linspace(punto_inicial_y, punto_final_y, puntos_inter), 5)
    return x_vals, y_vals


# Función: generar_trayectorias_sincronizadas -----------------
# Crea las rutas de movimiento simultáneo para los cuatro brazos robóticos en escenarios sin riesgo de choque. 
# Fuerza a que todos los brazos dividan sus respectivas distancias en la misma cantidad de puntos totales 
# (dictada por el trayecto más largo), asegurando así que empiecen y terminen de moverse exactamente al mismo tiempo.

def generar_trayectorias_sincronizadas(brazo_x_ini, brazo_y_ini, brazo_x_fin, brazo_y_fin):
    
    # Calcula la cantidad máxima de puntos necesarios para que todos los brazos completen su recorrido
    puntos_totales=calcular_puntos_maximos(brazo_x_ini, brazo_y_ini, brazo_x_fin, brazo_y_fin)
    
    trayectorias=[]
    # Genera la trayectoria para cada brazo utilizando la función de trayectoria base y almacena los resultados en una lista
    for i in range(4):
        x, y=generar_trayectoria_base(brazo_x_ini[i], brazo_y_ini[i], brazo_x_fin[i], brazo_y_fin[i], puntos_totales)
        trayectorias.append((x, y))
        
    return trayectorias


# Función: generar_trayectorias_secuenciales -----------------
# Construye trayectorias complejas divididas en distintas fases temporales para esquivar colisiones inminentes. 
# Organiza a los brazos en grupos para que se muevan por turnos: mantiene estáticos en su posición de origen a 
# los brazos que esperan su fase, ejecuta el avance de los que tienen el turno activo, y bloquea en su posición 
# de destino a los que ya terminaron su recorrido en fases anteriores.

def generar_trayectorias_secuenciales(brazo_x_ini, brazo_y_ini, destinos_x, destinos_y, fases):
    
    # Calcula la cantidad máxima de puntos necesarios para cada fase de movimiento
    for grupo in fases: 
        x_ini_grupo=[brazo_x_ini[i] for i in grupo]
        y_ini_grupo=[brazo_y_ini[i] for i in grupo]
        x_fin_grupo=[destinos_x[i] for i in grupo]
        y_fin_grupo=[destinos_y[i] for i in grupo]
        puntos_por_fase.append(calcular_puntos_maximos(x_ini_grupo, y_ini_grupo, x_fin_grupo, y_fin_grupo)) # Calcula la cantidad máxima de puntos necesarios para que todos los brazos del grupo completen su recorrido en esta fase y lo almacena en la lista puntos_por_fase

    trayectorias=[]
    # Para cada brazo, genera su trayectoria considerando las fases de movimiento y almacena los resultados en una lista
    for i in range(4):
        segmentos_x=[]
        segmentos_y=[]
        ya_se_movio=False

        # Itera sobre cada fase de movimiento y genera los segmentos de trayectoria correspondientes para el brazo actual
        for f_idx, grupo in enumerate(fases):
            puntos_fase=puntos_por_fase[f_idx]

            # Determina si el brazo actual pertenece al grupo que se mueve en esta fase, si ya se movió en fases anteriores o si aún no le toca moverse
            if i in grupo:
                # Es su fase: avanza de inicio a destino
                seg_x, seg_y=generar_trayectoria_base(
                    brazo_x_ini[i], brazo_y_ini[i], destinos_x[i], destinos_y[i], puntos_fase
                )
                ya_se_movio = True

            # Si ya se movió en fases anteriores, se mantiene en su destino
            elif ya_se_movio:
                # Ya llego a su destino en una fase anterior: se mantiene ahi
                seg_x=np.full(puntos_fase, destinos_x[i])
                seg_y=np.full(puntos_fase, destinos_y[i])
            else:
                # Todavia no le toca moverse: se mantiene en el inicio
                seg_x=np.full(puntos_fase, brazo_x_ini[i])
                seg_y=np.full(puntos_fase, brazo_y_ini[i])

            segmentos_x.append(seg_x)
            segmentos_y.append(seg_y)

        # Concatenar todos los segmentos de trayectoria para el brazo actual y almacenarlos en la lista de trayectorias
        x_total=np.concatenate(segmentos_x) 
        y_total=np.concatenate(segmentos_y)
        trayectorias.append((x_total, y_total))

    return trayectorias


# Función: precalcular_estado_trayectorias -----------------
# Procesa y consolida todo el estado cinemático del sistema robótico a lo largo del recorrido. Para cada instante 
# de tiempo, calcula los ángulos articulares requeridos y las coordenadas globales de la base, el codo y el 
# efector de los cuatro brazos, empaquetando esta información en una matriz tridimensional de acceso ultrarrápido 
# que será utilizada posteriormente para analizar colisiones y comandar motores sin tener que recalcular datos.


def precalcular_estado_trayectorias(trayectorias, bases, orientaciones, codo):
   
    # Determina el número de puntos en la trayectoria (asumiendo que todas las trayectorias tienen la misma longitud)
    n_puntos=len(trayectorias[0][0])
    estado=np.zeros((4, n_puntos, 8))
    
    # Itera sobre cada brazo para calcular su estado cinemático a lo largo de la trayectoria
    for i in range(4):
        # La base global no cambia, se calcula una vez por brazo
        gx0, gy0=local_a_global(0, 0, bases[i], orientaciones[i])
        
        # Itera sobre cada punto de la trayectoria para calcular los ángulos articulares y las coordenadas globales del codo y el efector
        for k in range(n_puntos):
            x_k=trayectorias[i][0][k]
            y_k=trayectorias[i][1][k]
            
            # Transformacion local y cinematica inversa
            xl, yl=global_a_local(x_k, y_k, bases[i], orientaciones[i])
            t1, t2=calcular_angulos(xl, yl, codo)
            
            # Cinematica directa
            x_codo_l, y_codo_l, x_ef_l, y_ef_l=calcular_coordenadas(t1, t2)
            
            # Transformacion a global
            gx1, gy1=local_a_global(x_codo_l, y_codo_l, bases[i], orientaciones[i])
            gx2, gy2=local_a_global(x_ef_l, y_ef_l, bases[i], orientaciones[i])
            
            # Almacenamiento en el array
            estado[i, k, 0]=t1
            estado[i, k, 1]=t2
            estado[i, k, 2]=gx0
            estado[i, k, 3]=gy0
            estado[i, k, 4]=gx1
            estado[i, k, 5]=gy1
            estado[i, k, 6]=gx2
            estado[i, k, 7]=gy2
            
    return estado


# Función: obtener_particiones_ordenadas -----------------
# Genera de manera recursiva todas las combinaciones y agrupaciones secuenciales posibles a partir de una lista 
# de elementos (en este caso, los índices de los brazos). Es el motor matemático fundamental para el sistema de 
# evasión de colisiones, ya que explora metódicamente en qué orden y agrupados de qué forma (todos juntos, uno por uno, 
# en parejas, etc.) deben moverse los brazos involucrados en un atasco para intentar resolver el conflicto.

def obtener_particiones_ordenadas(elementos):
                if not elementos:
                    yield []
                    return
                # Genera todas las combinaciones posibles de los elementos, desde subconjuntos de tamaño 1 hasta el tamaño completo
                for i in range(1, len(elementos) + 1):
                    for subconjunto in itertools.combinations(elementos, i): # Genera todas las combinaciones posibles de los elementos, desde subconjuntos de tamaño 1 hasta el tamaño completo
                        resto=[e for e in elementos if e not in subconjunto]
                        for particion_resto in obtener_particiones_ordenadas(resto):
                            yield [list(subconjunto)] + particion_resto