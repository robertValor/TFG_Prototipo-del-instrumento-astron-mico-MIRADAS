import numpy as np


# Función: calcular_angulos -----------------
# Resuelve la cinemática inversa del brazo robótico. Recibe unas coordenadas objetivo (x, y) y la configuración deseada del 
# "codo" (arriba o abajo). Mediante trigonometría, calcula los ángulos exactos (theta_1 y theta_2) necesarios para llegar a ese 
# punto. Además, integra protecciones de seguridad para lanzar un error si el punto está físicamente fuera de alcance o si el 
# primer ángulo supera el límite de giro seguro (179 grados).


def calcular_angulos(x, y, codo):

    # Definición de las longitudes de los segmentos del brazo robótico
    l1 = 10
    l2 = 12

    # Cálculo del ángulo theta_2 utilizando la ley de cosenos
    cos_num=(x**2 + y**2 - l1**2 - l2**2)
    cos_den=2*l1*l2
    full_cos=cos_num/cos_den #

    # Validación de que el valor de full_cos esté dentro del rango válido para arccos
    if full_cos < -1 or full_cos > 1:
        raise ValueError("Las coordenadas x, y no son alcanzables fisicamente por el robot")

    # Cálculo de los ángulos theta_1 y theta_2 --------
    theta_2=np.arccos(full_cos) 
    theta_2=round(theta_2, 5)

    # Cálculo del ángulo phi y alfa para determinar theta_1
    phi=np.arctan2(y, x)
    tan_num=l2*np.sin(theta_2) 
    tan_den=l1 + l2*full_cos

    alfa=np.arctan2(tan_num, tan_den)

    # Determinación de theta_1 según la posición del codo

    if codo==1: # Si el codo está hacia arriba, se ajusta theta_2 y se calcula theta_1 en consecuencia
        theta_2=theta_2 * -1
        theta_1=phi + alfa
    else:
        theta_1=phi - alfa # Si el codo está hacia abajo, se calcula theta_1 directamente

    theta_1=round(theta_1, 5) # Redondeo del ángulo theta_1 para mayor precisión


    # Validación de los rangos de los ángulos para asegurar que el robot no exceda sus límites físicos
    if theta_1 > np.radians(179) or theta_1 < np.radians(-179):
        raise ValueError("El robot se sale de su rango de giro de seguridad")

    return theta_1, theta_2


# Función: calcular_coordenadas --------------------
# Resuelve la cinemática directa del brazo robótico. A partir de los ángulos actuales de ambas articulaciones, proyecta las 
# longitudes de los eslabones (l1 y l2) para encontrar la posición exacta en el espacio. Devuelve tanto las coordenadas de la 
# articulación intermedia (el codo) como las del efector final (la punta del brazo).

def calcular_coordenadas(angulo_1, angulo_2):

    # Definición de las longitudes de los segmentos del brazo robótico
    l1=10
    l2=12
    
    # Cálculo de las coordenadas del codo y del extremo final del brazo robótico utilizando las fórmulas de cinemática directa
    coordenada_codo_x=l1*np.cos(angulo_1)
    coordenada_codo_y=l1*np.sin(angulo_1)

    coordenada_final_x=l2*np.cos(angulo_1 + angulo_2) + coordenada_codo_x
    coordenada_final_y=l2*np.sin(angulo_1 + angulo_2) + coordenada_codo_y

    # Redondeo de las coordenadas para mayor precisión
    codo_x=round(coordenada_codo_x, 5)
    codo_y=round(coordenada_codo_y, 5)

    final_x=round(coordenada_final_x, 5)
    final_y=round(coordenada_final_y, 5)

    # Conversión de las coordenadas a tipo float para asegurar consistencia en los tipos de datos
    coo_codo_x=float(codo_x)
    coo_codo_y=float(codo_y)
    coo_final_x=float(final_x)
    coo_final_y=float(final_y)


    return coo_codo_x, coo_codo_y, coo_final_x, coo_final_y


