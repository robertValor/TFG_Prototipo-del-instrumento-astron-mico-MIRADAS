import numpy as np
import serial
import time


# Configuración física de los motores
pasos=00
micro=16
revolucion=pasos * micro  # 3200 pasos teóricos por revolución

# Relaciones de reducción mecánica
reduction_l1=1  # Conexión directa
reduction_l2=3  # Relación 3:1 mediante poleas

# Función: angulo_a_pasos -----------------
# Convierte un ángulo dado en radianes a su equivalente en pasos de motor paso a paso. 
# Para ello, toma en cuenta la resolución por revolución del motor y la relación de 
# reducción mecánica acoplada a la articulación, devolviendo el número entero de pasos redondeado.


def angulo_a_pasos(angulo_radianes, reduccion):
    pasos=(angulo_radianes / (2 * np.pi)) * (revolucion * reduccion) # Cálculo de pasos a partir del ángulo
    return int(np.round(pasos))


# Función: generar_trama_home -----------------
# Traduce los ángulos de la posición inicial de referencia ("home") de un brazo a pasos de motor 
# y los empaqueta en una cadena de texto formateada con un identificador específico. Esta trama 
# sirve para indicarle al controlador que establezca el origen de coordenadas de sus motores.


def generar_trama_home(theta_1_home, theta_2_home):
   
    p1=angulo_a_pasos(theta_1_home, reduction_l1) # Cálculo de pasos para el motor 1
    p2=angulo_a_pasos(theta_2_home, reduction_l2) # Cálculo de pasos para el motor 2
    return f"<H,{p1},{p2}>"



# Función: generar_tramas_movimiento -----------------
# Procesa la matriz completa de la trayectoria y convierte los ángulos de los cuatro brazos robóticos 
# en pasos de motor para cada instante de tiempo. Realiza un ajuste geométrico en el segundo eslabón 
# para adaptar la cinemática al sistema de calibración real del motor y empaqueta las posiciones de los 
# 8 motores en cadenas de texto consecutivas listas para ser enviadas.

def generar_tramas_movimiento(estado_trayectorias):
    n_puntos=estado_trayectorias.shape[1] # Número de puntos en la trayectoria
    lista_tramas=[] # Lista para almacenar las tramas generadas
    for k in range(n_puntos): # Iteración sobre cada punto de la trayectoria
        pasos_instante_k=[] # Lista para almacenar los pasos de cada motor en el instante k
        for i in range(4): 
            # Índices 0 y 1 corresponden a theta_1 y theta_2
            t1=estado_trayectorias[i, k, 0]
            t2=estado_trayectorias[i, k, 1]

            # Conversion: el motor 2 esta calibrado con el cero en "brazo recto", mientras que la cinematica interna usa el angulo entre eslabones.
            # Se convierte aqui, justo antes de pasar a pasos.
            t2_motor=np.pi - t2

            # Se aplica la reducción respectiva a cada ángulo
            pasos_instante_k.append(angulo_a_pasos(t1, reduction_l1))
            pasos_instante_k.append(angulo_a_pasos(t2_motor, reduction_l2))
        # Ensamblar la cadena de texto
        trama = f"<{pasos_instante_k[0]},{pasos_instante_k[1]},{pasos_instante_k[2]},{pasos_instante_k[3]},{pasos_instante_k[4]},{pasos_instante_k[5]},{pasos_instante_k[6]},{pasos_instante_k[7]}>"
        lista_tramas.append(trama)
    return lista_tramas


# Función: guardar_tramas_en_txt -----------------
# Escribe y almacena la lista completa de tramas de movimiento generadas en un archivo de texto externo. 
# Organiza la información añadiendo un encabezado con el número de escenario correspondiente, lo que permite 
# registrar o depurar las trayectorias calculadas sin necesidad de enviarlas directamente al robot.


def guardar_tramas_en_txt(lista_tramas, numero_escenario, nombre_archivo="movimientos_totales.txt"):
    with open(nombre_archivo, 'a') as archivo:
        archivo.write(f"--- ESCENARIO {numero_escenario} ---\n")
        for trama in lista_tramas: # Iteración sobre cada trama generada que se desea guardar en el archivo de texto
            archivo.write(trama + '\n')
        archivo.write("\n") 



# Función: conectar_serial -----------------
# Inicializa la comunicación por puerto serie con la placa controladora (como un Arduino) a una 
# velocidad de transmisión específica. Maneja posibles errores de apertura de puerto y detiene el flujo 
# temporalmente para permitir el reinicio físico de la placa, esperando de forma síncrona a recibir 
# la señal de confirmación "READY" antes de habilitar el uso del puerto.


def conectar_serial(puerto='COM3', baudios=115200):
    try:
        arduino=serial.Serial(puerto, baudios, timeout=1) # Intento de conexión con el Arduino a través del puerto serie especificado
        time.sleep(2)  # Pausa por el reinicio automático del Arduino
    except serial.SerialException:
        print(f"Error: No se puede abrir el puerto {puerto}. Verifique la conexión.")
        return None
    # Esperar confirmación inicial del Arduino (una sola vez)
    while True:
        if arduino.in_waiting > 0:
            respuesta=arduino.readline().decode('utf-8').strip() # Lectura de la respuesta del Arduino y decodificación a UTF-8
            if respuesta=="READY":
                break
    return arduino


# Función: calibrar_home_serial -----------------
# Envía la trama de inicialización de coordenadas al controlador por medio de la conexión serie activa. 
# Transmite los datos codificados en formato de bytes y detiene la ejecución del script principal hasta 
# que la placa responda con un mensaje "OK", asegurando que los motores estén sincronizados antes de iniciar trayectorias.


def calibrar_home_serial(arduino, theta_1_home, theta_2_home):
    
    if arduino is None: # Validación de que la conexión con el Arduino sea exitosa antes de enviar la trama de calibración
        return
    trama_home=generar_trama_home(theta_1_home, theta_2_home) # Generación de la trama de calibración para el home
    arduino.write((trama_home + '\n').encode('utf-8'))
    while True:
        if arduino.in_waiting > 0: # Lectura de la respuesta del Arduino para confirmar la recepción de la trama de calibración
            respuesta = arduino.readline().decode('utf-8').strip()
            if respuesta=="OK":
                break


# Función: enviar_tramas_serial -----------------
# Transmite de manera secuencial y sincronizada toda la lista de movimientos al robot a través de la interfaz serie. 
# Implementa un protocolo de control de flujo estricto (handshake), donde envía una trama de posición por vez 
# y espera a recibir la confirmación "OK" desde la placa antes de proceder a enviar la siguiente línea.


def enviar_tramas_serial(arduino, lista_tramas):
    if arduino is None:
        return
    # Enviar tramas con validación
    for trama in lista_tramas:
        arduino.write((trama + '\n').encode('utf-8'))
        while True:
            if arduino.in_waiting > 0: # Lectura de la respuesta del Arduino para confirmar la recepción de cada trama de movimiento
                respuesta=arduino.readline().decode('utf-8').strip() # Decodificación de la respuesta a UTF-8
                if respuesta=="OK":
                    break


# Función: desconectar_serial -----------------
# Finaliza la comunicación serie de forma segura liberando el recurso del puerto del sistema operativo. 
# Verifica previamente si el objeto de conexión existe para evitar excepciones, asegurando un cierre limpio 
# que previene bloqueos de hardware en ejecuciones posteriores del software.

def desconectar_serial(arduino):
    if arduino is not None:
        arduino.close()