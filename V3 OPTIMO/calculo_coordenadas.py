import numpy as np

#Función: rotar -----------------
# Rota un punto 2D (x, y) alrededor del origen de coordenadas un ángulo especificado (en radianes). Utiliza las fórmulas 
# trigonométricas estándar de matrices de rotación para calcular  la nueva posición del punto.


def rotar(x, y, angulo):
    x_rot=x*np.cos(angulo) - y*np.sin(angulo) # Calcula la nueva coordenada x después de la rotación
    y_rot=x*np.sin(angulo) + y*np.cos(angulo) # Calcula la nueva coordenada y después de la rotación
    return x_rot, y_rot


# Función: global_a_local -----------------
# Convierte un punto desde el sistema de referencia global al sistema de referencia local de un objeto (como un brazo robótico). 
# Primero traslada el punto restando las coordenadas de la base (origen local) y luego lo rota en sentido inverso a la 
# orientación del objeto para alinearlo con sus ejes.


def global_a_local(x, y, base, orientacion):
    x_t=x - base[0] # Traslada el punto restando la coordenada x de la base
    y_t=y - base[1] # Traslada el punto restando la coordenada y de la base
    return rotar(x_t, y_t, -orientacion)


# Función: local_a_global ------------------
# Realiza el proceso inverso, transformando las coordenadas relativas del sistema local de un objeto de vuelta al sistema 
# de coordenadas global. Primero rota el punto según la orientación del objeto y después lo traslada sumándole la 
# posición exacta de su base en el espacio global.


def local_a_global(xl, yl, base, orientacion):
    x_rot, y_rot=rotar(xl, yl, orientacion) # Rota el punto local según la orientación del objeto
    return x_rot + base[0], y_rot + base[1] # Traslada el punto rotado sumando las coordenadas de la base para obtener la posición global
