from shapely.geometry import Point, Polygon
from shapely.affinity import rotate, translate
import numpy as np


# Definición de parámetros geométricos de los brazos robóticos
radio_base=4
radio_semicirculo=2
l1=10
l2=12
altura_trap=l2 - radio_semicirculo


# Función: crear_brazo_1 -----------------
# Genera la geometría 2D estática del primer eslabón del brazo robótico (desde la base hasta el codo). 
# Utiliza la librería Shapely para fusionar un cuadrado que actúa como base de articulación y un triángulo 
# que se extiende hasta la longitud de diseño del eslabón (l1), creando así la silueta física del componente centrada en el origen.

def crear_brazo_1():

    # Se crea un brazo robótico con una base cuadrada y un segmento triangular que representa el brazo extendido.
    cuadrado=Polygon([(-radio_base, -radio_base), (-radio_base, radio_base), (radio_base, radio_base), (radio_base, -radio_base)]) #
    triangulo=Polygon([(-radio_base, radio_base), (radio_base, radio_base), (0, l1)])
    return cuadrado.union(triangulo)


# Función: crear_brazo_2 -----------------
# Define la forma geométrica 2D del segundo eslabón del robot (desde el codo hasta el efector final). 
# Construye la pieza uniendo un círculo de revolución en la articulación intermedia, un trapecio para 
# el cuerpo principal del brazo y un semicírculo en la punta, ajustándose a la longitud total requerida (l2).

def crear_brazo_2():

    # Se crea un brazo robótico con una base circular y un segmento trapezoidal que representa el brazo extendido.
    circulo=Point(0, 0).buffer(radio_base)
    semi_circulo=Point(0, altura_trap).buffer(radio_semicirculo)
    trapezio=Polygon([(-radio_base, 0), (-radio_semicirculo, altura_trap), (radio_semicirculo, altura_trap), (radio_base, 0)])
    punta=trapezio.union(semi_circulo)
    return circulo.union(punta)



# Función: crear_contorno -----------------
# Sitúa y orienta los polígonos genéricos de los dos eslabones en el espacio de trabajo real. Toma los ángulos 
# articulares para rotar cada pieza a su orientación física correcta (ajustando por los 90 grados de la figura base) 
# y luego traslada las geometrías a las coordenadas exactas de la base y el codo. Devuelve los dos objetos 
# poligonales finales listos para ser utilizados por el sistema de detección de colisiones.

def crear_contorno(x_inicial, y_inicial, x_union, y_union, angulo_1, angulo_2):

    # Se crean los contornos de los brazos robóticos en su posición y orientación actuales, aplicando rotaciones y traslaciones según los ángulos articulares y las posiciones de la base y la unión.   
    angulo_2_absoluto=angulo_1 + angulo_2
    brazo_base_1=crear_brazo_1()
    brazo_base_2=crear_brazo_2()
    
    brazo_1_rotado=rotate(brazo_base_1, angulo_1 - np.radians(90), origin=(0, 0), use_radians=True)
    brazo_1_final=translate(brazo_1_rotado, xoff=x_inicial, yoff=y_inicial)

    brazo_2_rotado=rotate(brazo_base_2, angulo_2_absoluto - np.radians(90), origin=(0, 0), use_radians=True)
    brazo_2_final=translate(brazo_2_rotado, xoff=x_union, yoff=y_union)

    return brazo_1_final, brazo_2_final

