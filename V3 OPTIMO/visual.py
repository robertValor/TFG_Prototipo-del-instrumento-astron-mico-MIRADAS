import matplotlib.pyplot as plt
from shapely_prueba import crear_contorno
from matplotlib.animation import FuncAnimation
import trimesh
from shapely.ops import unary_union


# Número de brazos robóticos en el sistema
n_brazos=4


# Función: visualizar_escenario_optimizado -----------------
# Genera un gráfico estático en 2D utilizando Matplotlib que muestra el estado final de una simulación. 
# Dibuja el límite del área de trabajo (círculo gris), las áreas barridas o "sombras" translúcidas por donde 
# han pasado los brazos, las trayectorias de los efectores en diferentes colores y, finalmente, la silueta 
# física exacta de los cuatro brazos robóticos en su posición de destino final (k_final).


def visualizar_escenario_optimizado(trayectorias, sombras, estado_trayectorias, orientaciones):

    fig, ax=plt.subplots()

    circulo=plt.Circle((0, 0), 25, fill=False, color='gray', linestyle='--', linewidth=0.8)
    ax.add_patch(circulo)

    # --- Sombras ---
    for sombra in sombras:
        x_s, y_s=sombra.exterior.xy
        ax.fill(x_s, y_s, color='gray', alpha=0.2)

    # --- Brazos (Posición final) ---
    k_final=estado_trayectorias.shape[1] - 1  # Último punto de la trayectoria

    for i in range(n_brazos):
        t1=estado_trayectorias[i, k_final, 0]
        t2=estado_trayectorias[i, k_final, 1]
        gx0=estado_trayectorias[i, k_final, 2]
        gy0=estado_trayectorias[i, k_final, 3]
        gx1=estado_trayectorias[i, k_final, 4]
        gy1=estado_trayectorias[i, k_final, 5]
        gx2=estado_trayectorias[i, k_final, 6]
        gy2=estado_trayectorias[i, k_final, 7]

        t1_global=t1 + orientaciones[i]
        eslabon1, eslabon2=crear_contorno(gx0, gy0, gx1, gy1, t1_global, t2)

        x1_c, y1_c=eslabon1.exterior.xy
        x2_c, y2_c=eslabon2.exterior.xy
        ax.plot(x1_c, y1_c, color='green', linewidth=0.8)
        ax.plot(x2_c, y2_c, color='green', linewidth=0.8)

        ax.plot([gx0, gx1, gx2], [gy0, gy1, gy2], '-', color='blue', linewidth=1)

    # --- Trayectorias ---
    x_tray, y_tray=trayectorias[0]
    ax.plot(x_tray, y_tray, '-', color='blue', linewidth=0.8)

    x_tray, y_tray=trayectorias[1]
    ax.plot(x_tray, y_tray, '-', color='red', linewidth=0.8)

    x_tray, y_tray=trayectorias[2]
    ax.plot(x_tray, y_tray, '-', color='pink', linewidth=0.8)

    x_tray, y_tray=trayectorias[3]
    ax.plot(x_tray, y_tray, '-', color='yellow', linewidth=0.8)

    ax.set_xlim(-25, 25)
    ax.set_ylim(-25, 25)
    ax.set_aspect('equal')
    ax.grid(True)
    plt.show()


# Función: animar_escenario_optimizado -----------------
# Crea una animación 2D iterativa que reproduce visualmente el movimiento completo de los brazos robóticos 
# desde el punto inicial hasta el final. Utiliza `FuncAnimation` para redibujar los contornos físicos de 
# los brazos (eslabones) en cada instante `k` almacenado en la matriz de estados, permitiendo verificar 
# a simple vista el flujo del movimiento y detectar si existen superposiciones en tiempo real.

def animar_escenario_optimizado(trayectorias, estado_trayectorias, orientaciones):
 
    fig, ax=plt.subplots()

    circulo=plt.Circle((0, 0), 20, fill=False, color='gray', linestyle='--', linewidth=0.8)
    ax.add_patch(circulo)

    ax.set_xlim(-25, 25)
    ax.set_ylim(-25, 25)
    ax.set_aspect('equal')
    ax.grid(True)

    n_puntos=estado_trayectorias.shape[1]

    def update(k):
        ax.cla()

        circulo=plt.Circle((0, 0), 20, fill=False, color='gray', linestyle='--', linewidth=0.8)
        ax.add_patch(circulo)

        ax.set_xlim(-25, 25)
        ax.set_ylim(-25, 25)
        ax.set_aspect('equal')
        ax.grid(True)

        for i in range(n_brazos):
            t1=estado_trayectorias[i, k, 0]
            t2=estado_trayectorias[i, k, 1]
            gx0=estado_trayectorias[i, k, 2]
            gy0=estado_trayectorias[i, k, 3]
            gx1=estado_trayectorias[i, k, 4]
            gy1=estado_trayectorias[i, k, 5]
            gx2=estado_trayectorias[i, k, 6]
            gy2=estado_trayectorias[i, k, 7]

            t1_global=t1 + orientaciones[i]
            eslabon1, eslabon2=crear_contorno(gx0, gy0, gx1, gy1, t1_global, t2)

            x1_c, y1_c=eslabon1.exterior.xy
            x2_c, y2_c=eslabon2.exterior.xy
            ax.plot(x1_c, y1_c, color='green', linewidth=0.8)
            ax.plot(x2_c, y2_c, color='green', linewidth=0.8)

            ax.plot([gx0, gx1, gx2], [gy0, gy1, gy2], '-', color='blue', linewidth=1)

    ani=FuncAnimation(fig, update, frames=n_puntos, interval=100, repeat=True)
    plt.show()


# Función: visualizar_espacio_tiempo_3d -----------------
# Renderiza un modelo 3D interactivo que representa el volumen espacio-temporal (2D + Tiempo) ocupado por el 
# sistema. Utiliza Trimesh para extruir los polígonos 2D de los brazos a lo largo del eje Z, donde Z representa 
# el avance del tiempo. Esto genera mallas sólidas y continuas que permiten visualizar y comprender cómo, cuándo 
# y dónde se producen las intersecciones conflictivas entre las trayectorias de los distintos brazos.

def visualizar_espacio_tiempo_3d(estado_trayectorias, orientaciones):
    n_puntos=estado_trayectorias.shape[1]
    escena=trimesh.Scene()

    colores=[[0, 0, 255, 150], [255, 0, 0, 150], [255, 165, 0, 150], [0, 255, 0, 150]]

    for i in range(n_brazos):
        # Recogemos las siluetas de cada eslabon en cada instante, por separado
        eslabones1=[]
        eslabones2=[]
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

        # Construimos el barrido continuo de cada eslabon: para cada par de
        # instantes consecutivos, la envolvente convexa de ambas siluetas
        mallas_brazo=[]
        for lista_eslabones in (eslabones1, eslabones2):
            for k in range(n_puntos - 1):
                envolvente=unary_union(
                    [lista_eslabones[k], lista_eslabones[k + 1]]
                ).convex_hull
                malla_3d=trimesh.creation.extrude_polygon(envolvente, height=1.0)
                malla_3d.apply_translation([0, 0, k])
                mallas_brazo.append(malla_3d)

        if mallas_brazo:
            malla_completa_brazo=trimesh.util.concatenate(mallas_brazo)
            malla_completa_brazo.visual.face_colors = colores[i]
            escena.add_geometry(malla_completa_brazo, node_name=f'brazo_{i}')

    escena.show(caption="Espacio-Tiempo 3D (Eje Z = Tiempo, barrido continuo)")


# Función: visualizar_posicion_home -----------------
# Genera un gráfico estático sencillo (Matplotlib) para comprobar que la configuración inicial del sistema es 
# correcta. Dibuja los cuatro brazos partiendo de sus respectivas bases de anclaje con los ángulos predeterminados 
# del "home", permitiendo validar visualmente que las orientaciones iniciales, longitudes y orígenes coinciden 
# con la disposición física real del equipo.


def visualizar_posicion_home(bases, x_codo, y_codo, xi, yi, theta_1, theta_2, orientaciones, n_brazos):
    fig, ax=plt.subplots()

    circulo=plt.Circle((0, 0), 25, fill=False, color='gray', linestyle='--', linewidth=0.8)
    ax.add_patch(circulo)

    for i in range(n_brazos):
        gx0, gy0=bases[i]
        gx1, gy1=x_codo[i], y_codo[i]
        gx2, gy2=xi[i], yi[i]

        t1_global=theta_1 + orientaciones[i]
        t2=theta_2

        eslabon1, eslabon2=crear_contorno(gx0, gy0, gx1, gy1, t1_global, t2)

        x1_c, y1_c=eslabon1.exterior.xy
        x2_c, y2_c=eslabon2.exterior.xy
        
        ax.plot(x1_c, y1_c, color='green', linewidth=0.8)
        ax.plot(x2_c, y2_c, color='green', linewidth=0.8)
        
        # Línea central de los eslabones
        ax.plot([gx0, gx1, gx2], [gy0, gy1, gy2], '-', color='blue', linewidth=1)

    ax.set_xlim(-25, 25)
    ax.set_ylim(-25, 25)
    ax.set_aspect('equal')
    ax.grid(True)
    plt.title("Posición Home de los Brazos")
    plt.show()