import numpy as np
from home import calcular_home_pos, leer_angulos_iniciales, leer_escenarios
from asignacion import matriz_alcanzabilidad, combinaciones_validas, calcular_prioridades
from trayectoria import generar_trayectorias_sincronizadas, generar_trayectorias_secuenciales, precalcular_estado_trayectorias, obtener_particiones_ordenadas
from visual import visualizar_escenario_optimizado, animar_escenario_optimizado, visualizar_espacio_tiempo_3d, visualizar_posicion_home
from colisiones import hay_colision_en_destino, calcular_sombras_optimizado, comprobar_colision_trimesh, detectar_brazos_en_colision
from comunicacion import generar_tramas_movimiento, guardar_tramas_en_txt, conectar_serial, enviar_tramas_serial, desconectar_serial, calibrar_home_serial
import time


bases=[(-(42/2 + 1.5), 0), (0, -42/2), ((42/2 + 2.5), 0), (0, 42/2)] # Definicion de las bases de los 4 brazos (x, y) en cm
orientaciones=[0, np.pi/2, np.pi, np.pi*3/2] # Orientaciones de los 4 brazos (0, 90, 180, 270) en radianes
codo=2 # Longitud del codo de los brazos en cm
n_brazos=4 # Cantidad de brazos en el sistema

tiempos_individuales=[] # Lista para almacenar los tiempos de ejecución de cada escenario
tiempo_global=0 # Variable para almacenar el tiempo total de ejecución de todos los escenarios

escenarios_exitosos_sin_parada=0 # Contador de escenarios exitosos sin necesidad de parar brazos
escenarios_validos=0 # Contador de escenarios válidos (con asignación posible)

# Definición de las longitudes de los segmentos de los brazos
l1=10
l2=12

# Inicialización de listas para almacenar las posiciones finales de los efectores de cada brazo
brazo_x1=[]
brazo_x2=[]
brazo_x3=[]
brazo_x4=[]
brazo_y1=[]
brazo_y2=[]
brazo_y3=[]
brazo_y4=[]

# Se inicializan las posiciones de los efectores finales de cada brazo en la posición "home"
theta_1, theta_2=leer_angulos_iniciales("data.txt")
x_codo, y_codo, xi, yi=calcular_home_pos(theta_1, theta_2, bases, orientaciones)
print("Posicion home:")


# Se imprimen las posiciones finales de los efectores de cada brazo en la posición "home"
for i in range(n_brazos):
    print(f"  Brazo {i+1}: efector final en ({round(xi[i],2)}, {round(yi[i],2)})")
    if i == 0:
        brazo_x1.append(xi[i])
        brazo_y1.append(yi[i])
    elif i == 1:
        brazo_x2.append(xi[i])
        brazo_y2.append(yi[i])
    elif i == 2:
        brazo_x3.append(xi[i])
        brazo_y3.append(yi[i])
    elif i == 3:
        brazo_x4.append(xi[i])
        brazo_y4.append(yi[i])

escenarios=leer_escenarios("puntos.txt") # Lee los escenarios de puntos de destino desde el archivo de texto
print(f"\nCargados {len(escenarios)} escenarios.\n")

open("movimientos_totales.txt", 'w').close()

#arduino = conectar_serial('COM3')
#calibrar_home_serial(arduino, theta_1, theta_2)

#visualizar_posicion_home(bases, x_codo, y_codo, xi, yi, theta_1, theta_2, orientaciones, n_brazos)


# Para cada escenario, se realiza la asignación de puntos a brazos, se verifica la colisión en destino y en trayectoria, y se generan las tramas de movimiento correspondientes.

# 
for caso, (xo, yo) in enumerate(escenarios):
    inicio = time.perf_counter() # Inicia el temporizador para medir el tiempo de ejecución del escenario actual
    print(f"{'-'*67}")
    print(f"ESCENARIO {caso+1}")

    alcanzable=matriz_alcanzabilidad(xo, yo, bases, orientaciones, codo) # Calcula la matriz de alcanzabilidad para determinar qué puntos son alcanzables por cada brazo
    combinaciones=combinaciones_validas(alcanzable) # Genera todas las combinaciones válidas de asignación de puntos a brazos según la matriz de alcanzabilidad

    if not combinaciones: # Si no hay combinaciones válidas, se descarta el escenario y se pasa al siguiente
        print("  No hay asignacion valida. Saltando.\n")
        fin=time.perf_counter()
        tiempo_total=fin - inicio
        tiempos_individuales.append(tiempo_total)
        tiempo_global+=tiempo_total
        print(f"Caso {caso + 1} tardó: {tiempo_total:.4f} segundos (DESCARTADO)")
        continue

    prioridades=calcular_prioridades(alcanzable) # Calcula las prioridades de los brazos según la cantidad de puntos alcanzables
    brazo_prio=int(np.argmin(prioridades)) # Determina cuál brazo tiene la menor cantidad de puntos alcanzables (mayor prioridad) y debería moverse primero
    print(f"Alcanzabilidad por brazo: {prioridades}")
    print(f"Brazo prioritario: Brazo {brazo_prio+1}")
    print(f"{prioridades[brazo_prio]} punto/s alcanzable/s")


    combinaciones_con_distancia=[] # Lista para almacenar las combinaciones junto con la distancia total de cada asignación

    for perm in combinaciones: # Para cada combinación válida de asignación de puntos a brazos, se calcula la distancia total que cada brazo debe recorrer para llegar a su punto asignado. 
                               # Esta distancia se utiliza para ordenar las combinaciones y priorizar aquellas que minimizan el movimiento total de los brazos.
        distancia_total=0

        for i in range(n_brazos): 
            distancia_brazo=np.sqrt((xo[perm[i]] - xi[i])**2 + (yo[perm[i]] - yi[i])**2) # Calcula la distancia euclidiana entre la posición inicial del efector final del brazo y el punto asignado en la combinación actual.
            distancia_total+=distancia_brazo # Suma la distancia de cada brazo a la distancia total de la combinación actual.

        combinaciones_con_distancia.append((distancia_total, perm)) # Agrega la combinación junto con su distancia total a la lista de combinaciones con distancia.

    combinaciones_con_distancia.sort() # Ordena las combinaciones por distancia total, de menor a mayor, para priorizar aquellas que minimizan el movimiento total de los brazos.

    combinaciones_ordenadas=[] # Lista para almacenar las combinaciones ordenadas por distancia total.
    for distancia, perm in combinaciones_con_distancia: # Agrega solo la combinación (sin la distancia) a la lista de combinaciones ordenadas.
        combinaciones_ordenadas.append(perm)

    n_combinaciones_escenario=len(combinaciones_ordenadas) # Calcula el número total de combinaciones ordenadas para el escenario actual y lo imprime.
    print(f"Asignaciones totales a comprobar: {n_combinaciones_escenario}")
    intentos_escenario=0

    mejor=None

    combinaciones_sin_colision_destino=[] # Lista para almacenar las combinaciones que no presentan colisión en el destino, es decir, aquellas asignaciones de puntos a brazos que no generan conflictos al llegar a sus posiciones finales.

    estados_sincronizados={} # Diccionario para almacenar los estados sincronizados de las trayectorias de cada combinación sin colisión en destino.

    for candidata in combinaciones_ordenadas: # Itera sobre cada combinación ordenada de asignación de puntos a brazos para evaluar si hay colisión en el destino y, si no la hay, generar las trayectorias sincronizadas correspondientes.

        intentos_escenario+=1

        if hay_colision_en_destino(bases, orientaciones, codo, xo, yo, candidata): # Si hay colisión en el destino para la combinación candidata y se pasa a la siguiente iteración del bucle.
            continue

        combinaciones_sin_colision_destino.append(candidata) # Agrega la combinación candidata a la lista de combinaciones sin colisión en destino, ya que no presenta conflictos al llegar a sus posiciones finales.

        trayectorias_candidata=generar_trayectorias_sincronizadas( # Genera las trayectorias sincronizadas para la combinación candidata, utilizando las posiciones finales de los efectores de cada brazo y los puntos asignados en la combinación candidata.
            [brazo_x1[-1], brazo_x2[-1], brazo_x3[-1], brazo_x4[-1]], 
            [brazo_y1[-1], brazo_y2[-1], brazo_y3[-1], brazo_y4[-1]],
            [xo[candidata[0]], xo[candidata[1]], xo[candidata[2]], xo[candidata[3]]],
            [yo[candidata[0]], yo[candidata[1]], yo[candidata[2]], yo[candidata[3]]]
        )

        # Se intenta precalcular el estado de las trayectorias generadas para la combinación candidata. Si ocurre un error (por ejemplo, si las trayectorias no son válidas), se captura la excepción ValueError y se continúa con la siguiente combinación candidata.
        try:
            estado_candidata=precalcular_estado_trayectorias(trayectorias_candidata, bases, orientaciones, codo)
            #visualizar_espacio_tiempo_3d(estado_candidata, orientaciones)
        except ValueError:
            continue

        estados_sincronizados[candidata]=estado_candidata # Almacena el estado sincronizado de la combinación candidata en el diccionario estados_sincronizados, utilizando la combinación candidata como clave.

        colision=comprobar_colision_trimesh(estado_candidata, orientaciones) # Comprueba si hay colisión en la trayectoria generada para la combinación candidata utilizando la función comprobar_colision_trimesh. 
        
        # Si no hay colisión, se considera que la combinación candidata es una solución válida y se almacena como la mejor asignación encontrada hasta el momento.

        if not colision:
            mejor=candidata
            print(f"Solucion sin colision encontrada en el intento {intentos_escenario} de {n_combinaciones_escenario}")
            break

    
    # Si no se encontró una asignación sin colisión en la primera fase, se pasa a la segunda fase donde se intenta parar los brazos en conflicto para evitar colisiones simultáneas durante el movimiento hacia los puntos asignados.

    fases_mejor=None
    brazo_x_actual=[brazo_x1[-1], brazo_x2[-1], brazo_x3[-1], brazo_x4[-1]] # Lista que almacena las posiciones finales actuales de los efectores de cada brazo en el eje x.
    brazo_y_actual=[brazo_y1[-1], brazo_y2[-1], brazo_y3[-1], brazo_y4[-1]] # Lista que almacena las posiciones finales actuales de los efectores de cada brazo en el eje y.

    # Si no se encontró una asignación sin colisión en la primera fase y no hay combinaciones sin colisión en destino, se imprime un mensaje indicando que ninguna asignación evita la colisión en destino.
    if mejor is None and len(combinaciones_sin_colision_destino)==0:
        print("  Ninguna asignacion evita la colision en destino.")

    # Si no se encontró una asignación sin colisión en la primera fase pero hay combinaciones sin colisión en destino, se pasa a la segunda fase donde se intenta parar los brazos en conflicto para evitar colisiones simultáneas durante el movimiento hacia los puntos asignados.
    elif mejor is None:
        print("  No se encontraron asignaciones sin colision simultanea. Pasando a parar brazos.")
        print(f"  Opciones candidatas a evaluar (sin colision en destino): {len(combinaciones_sin_colision_destino)}")

        intentos_fase2=0

        # Se itera sobre cada combinación candidata sin colisión en destino para evaluar si es posible evitar colisiones simultáneas durante el movimiento hacia los puntos asignados. Se generan todas las particiones posibles de los brazos y se descartan aquellas que presenten conflictos en la misma fase de movimiento.
        for candidata in combinaciones_sin_colision_destino:

            intentos_fase2+=1

            # Se obtiene el estado sincronizado de la combinación candidata desde el diccionario estados_sincronizados. Si no se encuentra el estado sincronizado, se pasa a la siguiente combinación candidata.
            estado_sincronizado=estados_sincronizados.get(candidata)
            if estado_sincronizado is None:
                continue
            
            # Se detectan los brazos que están en colisión simultánea en el estado sincronizado de la combinación candidata utilizando la función detectar_brazos_en_colision. Esta función devuelve un grupo de brazos que están en conflicto y necesitan ser parados para evitar colisiones durante el movimiento.
            grupo_colision=detectar_brazos_en_colision(estado_sincronizado, orientaciones)

            if not grupo_colision:
                continue

            # Generar todas las particiones matemáticas para los 4 brazos (0, 1, 2, 3)
            todas_particiones=list(obtener_particiones_ordenadas([0, 1, 2, 3]))

            # Filtrar particiones válidas: descartar aquellas que tengan más de un brazo en conflicto en la misma fase
            fases_validas=[]
            for particion in todas_particiones:
                es_valida=True
                for fase in particion: # Itera sobre cada fase de la partición actual para verificar si hay más de un brazo en conflicto en la misma fase.
                    conflictos_en_fase=sum(1 for b in fase if b in grupo_colision)
                    if conflictos_en_fase > 1: # Si hay más de un brazo en conflicto en la misma fase, se marca la partición como no válida y se rompe el bucle para pasar a la siguiente partición.
                        es_valida=False
                        break
                if es_valida: # Si la partición es válida (no hay más de un brazo en conflicto en la misma fase), se agrega a la lista de fases válidas.
                    fases_validas.append(particion)

            # Ordenar por eficiencia: prioridad a las particiones con menor cantidad de fases (más rápidas físicamente)
            fases_validas.sort(key=len)

            solucion_encontrada=False

            # Se itera sobre cada partición válida de fases para la combinación candidata y se generan las trayectorias secuenciales correspondientes. 
            # Luego, se verifica si hay colisión en las trayectorias generadas. Si no hay colisión, se considera que se ha encontrado una solución válida y se almacena como la mejor asignación encontrada hasta el momento.
            for fases_candidata in fases_validas: 

                trayectorias_secuencial=generar_trayectorias_secuenciales(
                    brazo_x_actual, brazo_y_actual,
                    [xo[candidata[0]], xo[candidata[1]], xo[candidata[2]], xo[candidata[3]]],
                    [yo[candidata[0]], yo[candidata[1]], yo[candidata[2]], yo[candidata[3]]],
                    fases_candidata
                )

                try:
                    estado_secuencial=precalcular_estado_trayectorias(trayectorias_secuencial, bases, orientaciones, codo)
                    #visualizar_espacio_tiempo_3d(estado_secuencial, orientaciones)
                except ValueError:
                    continue
                
                # Se comprueba si hay colisión en las trayectorias generadas para la combinación candidata y la partición de fases actual utilizando la función comprobar_colision_trimesh.
                colision=comprobar_colision_trimesh(estado_secuencial, orientaciones)

                # Si no hay colisión, se considera que se ha encontrado una solución válida y se almacena como la mejor asignación encontrada hasta el momento. 
                if not colision:
                    mejor=candidata
                    fases_mejor=fases_candidata
                    solucion_encontrada=True
                    print(f"  Solucion encontrada en el intento {intentos_fase2} de {len(combinaciones_sin_colision_destino)}")
                    print(f"  Brazos con conflicto simultaneo inicial: {[b+1 for b in grupo_colision]}")
                    for idx_fase, grupo in enumerate(fases_candidata):
                        nombres=", ".join(f"Brazo {b+1}" for b in grupo)
                        print(f"    Fase {idx_fase+1}: se mueven {nombres}")
                    break
            # Si se ha encontrado una solución válida en la iteración actual, se rompe el bucle para pasar a la siguiente combinación candidata.       
            if solucion_encontrada:
                break

    # Si no se encontró ninguna asignación sin colisión en la primera fase ni en la segunda fase, se imprime un mensaje indicando que no hay asignación sin colisión y se pasa al siguiente escenario.
    if mejor is None:
        print("  No hay asignacion sin colision. Saltando.")
        fin = time.perf_counter()
        tiempo_total=fin - inicio
        tiempos_individuales.append(tiempo_total)
        tiempo_global+=tiempo_total
        print(f"Caso {caso + 1} tardó: {tiempo_total:.4f} segundos (DESCARTADO)")
        continue
    
    # Si se encontró una asignación sin colisión, se imprime un mensaje indicando que se ha encontrado una solución válida y se procede a generar las trayectorias correspondientes para los brazos según la asignación óptima encontrada.
    if fases_mejor is None:
        pass
    else:
        print(f"\nPARANDO BRAZOS:\n")

    print(f"Asignacion optima:")
    for i in range(n_brazos):
        print(f"  Brazo {i+1} -> Punto {mejor[i]+1} ({round(xo[mejor[i]],1)}, {round(yo[mejor[i]],1)})")
        if i == 0: # Se agregan las posiciones finales de los efectores de cada brazo en la asignación óptima encontrada a las listas correspondientes para su posterior uso en la generación de trayectorias y visualización.
            brazo_x1.append(xo[mejor[i]])
            brazo_y1.append(yo[mejor[i]])
        elif i == 1:
            brazo_x2.append(xo[mejor[i]])
            brazo_y2.append(yo[mejor[i]])
        elif i == 2:
            brazo_x3.append(xo[mejor[i]])
            brazo_y3.append(yo[mejor[i]])
        elif i == 3:
            brazo_x4.append(xo[mejor[i]])
            brazo_y4.append(yo[mejor[i]])

    # Se generan las trayectorias correspondientes para los brazos según la asignación óptima encontrada. Si se ha determinado una partición de fases para evitar colisiones simultáneas, se generan trayectorias secuenciales. 
    # De lo contrario, se generan trayectorias sincronizadas.
    if fases_mejor is not None:
        trayectorias=generar_trayectorias_secuenciales(
            [brazo_x1[-2], brazo_x2[-2], brazo_x3[-2], brazo_x4[-2]],
            [brazo_y1[-2], brazo_y2[-2], brazo_y3[-2], brazo_y4[-2]],
            [xo[mejor[0]], xo[mejor[1]], xo[mejor[2]], xo[mejor[3]]],
            [yo[mejor[0]], yo[mejor[1]], yo[mejor[2]], yo[mejor[3]]],
            fases_mejor
        )
    else:
        trayectorias=generar_trayectorias_sincronizadas(
            [brazo_x1[-2], brazo_x2[-2], brazo_x3[-2], brazo_x4[-2]],
            [brazo_y1[-2], brazo_y2[-2], brazo_y3[-2], brazo_y4[-2]],
            [brazo_x1[-1], brazo_x2[-1], brazo_x3[-1], brazo_x4[-1]],
            [brazo_y1[-1], brazo_y2[-1], brazo_y3[-1], brazo_y4[-1]]
        )

    # Se precalcula el estado de las trayectorias generadas para la asignación óptima encontrada, lo que permite obtener los ángulos de los motores y la posición de los efectores finales en cada punto de la trayectoria.
    estado_trayectorias=precalcular_estado_trayectorias(trayectorias, bases, orientaciones, codo)
    numero_puntos=estado_trayectorias.shape[1]
    print(f"Puntos empleados en la trayectoria: {numero_puntos}")

    print("Angulos de destino:")
    for i in range(n_brazos):
        theta1_dest=estado_trayectorias[i, -1, 0]
        theta2_dest=estado_trayectorias[i, -1, 1]
        theta2_motor_dest=np.pi - theta2_dest
        print(f"  Brazo {i+1}: theta_1 = {round(np.degrees(theta1_dest), 2)} deg, "
            f"theta_2 = {round(np.degrees(theta2_motor_dest), 2)} deg")

    # Se generan las tramas de instrucciones absolutas para el movimiento físico de los brazos según el estado de las trayectorias precalculadas. 
    # Estas tramas contienen los comandos necesarios para que los motores de los brazos se muevan a las posiciones finales correspondientes.
    tramas=generar_tramas_movimiento(estado_trayectorias)
    print(f"Se han generado {len(tramas)} tramas de instrucciones absolutas.")

    guardar_tramas_en_txt(tramas, caso + 1)
    print(f"Tramas añadidas a movimientos_totales.txt")

    print("Iniciando movimiento físico...")
    #enviar_tramas_serial(arduino, tramas);
    print("Movimiento físico completado.")

    # Se calcula la sombra de los brazos en el escenario optimizado, lo que permite visualizar las áreas ocupadas por los brazos durante el movimiento y detectar posibles colisiones.
    sombras=calcular_sombras_optimizado(estado_trayectorias, orientaciones)
    fin=time.perf_counter()
    visualizar_escenario_optimizado(trayectorias, sombras, estado_trayectorias, orientaciones)
    
    visualizar_espacio_tiempo_3d(estado_trayectorias, orientaciones)

    tiempo_total=fin - inicio
    tiempos_individuales.append(tiempo_total)
    tiempo_global+=tiempo_total
    print(f"Caso {caso + 1} tardó: {tiempo_total:.4f} segundos")

#desconectar_serial(arduino);
print(f"Tiempo total: {tiempo_global:.4f}s")
for i, tiempo in enumerate(tiempos_individuales):
    print(f"{tiempo:.4f}")
# print(f"{brazo_x1}    y   {brazo_y1}")
# print(f"{brazo_x2}    y   {brazo_y2}")
# print(f"{brazo_x3}    y   {brazo_y3}")