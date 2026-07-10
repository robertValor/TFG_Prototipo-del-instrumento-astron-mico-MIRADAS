import numpy as np
from cinematica import calcular_coordenadas
from calculo_coordenadas import local_a_global


# Función: calcular_home_pos -----------------
# Calcula las posiciones globales iniciales (home) de los codos y efectores finales de todos los brazos 
# robóticos. A partir de los ángulos articulares iniciales, obtiene primero las coordenadas locales mediante 
# cinemática directa y luego aplica una transformación geométrica para ubicarlas en el sistema de referencia 
# global, tomando en cuenta la base y orientación exacta de cada brazo.


def calcular_home_pos(theta_1, theta_2, bases, orientaciones):  

    x_codo =[]; y_codo =[]
    x_final=[]; y_final=[]

    x1_local, y1_local, x2_local, y2_local=calcular_coordenadas(theta_1, theta_2) # Cinemática directa para obtener coordenadas locales de codo y efector final

    for i in range(len(bases)):  #Bucle para cada brazo

        x1_global, y1_global=local_a_global(x1_local, y1_local, bases[i], orientaciones[i])  #Codos
        x2_global, y2_global=local_a_global(x2_local, y2_local, bases[i], orientaciones[i])  #Efector final

        x_codo.append(round(x1_global, 5))
        y_codo.append(round(y1_global, 5))
        x_final.append(round(x2_global, 5))
        y_final.append(round(y2_global, 5))

    return x_codo, y_codo, x_final, y_final



# Función: leer_angulos_iniciales -----------------
# Extrae los ángulos de reposo iniciales desde un archivo de texto de configuración (por defecto "data.txt"). 
# Lee los valores en grados de la primera línea, bajo la premisa de que todos los brazos inician con la misma 
# postura relativa respecto a su base, y los devuelve convertidos automáticamente a radianes para su uso 
# directo en las funciones trigonométricas del resto del programa.

def leer_angulos_iniciales(archivo="data.txt"):  
    with open(archivo, "r") as f:
        linea = f.readline().strip()
        theta1, theta2=map(float, linea.split(", "))
    return theta1 * np.pi / 180, theta2 * np.pi / 180    #Cambiamos angulos de grados a radianes



# Función: leer_escenarios -----------------
# Procesa un archivo de texto en lotes ("puntos.txt") que define las misiones o coordenadas objetivo. 
# Escanea el archivo línea por línea omitiendo los comentarios (que inician con "#") y las líneas en blanco. 
# De cada línea válida extrae 8 valores numéricos (cuatro pares de coordenadas X,Y) y los agrupa en listas, 
# devolviendo una colección completa de todos los escenarios a simular y enviar al robot.

def leer_escenarios(archivo="puntos.txt"): 
    escenarios=[]
    with open(archivo, "r") as f:
        for linea in f:
            linea=linea.strip()
            if not linea or linea.startswith("#"):
                continue
            valores = [float(v) for v in linea.split(",")]
            # Se crean listas separadas para las coordenadas X y Y de los puntos objetivo de cada brazo, tomando los valores pares e impares respectivamente.
            xo=[valores[0], valores[2], valores[4], valores[6]] 
            yo=[valores[1], valores[3], valores[5], valores[7]]
            escenarios.append((xo, yo))
    return escenarios