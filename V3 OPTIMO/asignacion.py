
from itertools import permutations
import itertools
from cinematica import calcular_angulos
from calculo_coordenadas import global_a_local



# Función: matriz_alcanzabilidad------------
# Evalúa la capacidad física de cada brazo robótico para llegar a 
# cada uno de los puntos objetivo. Pasa las coordenadas al sistema 
# local del brazo y usa cinemática para probar si es alcanzable.
#
# Se utiliza para generar un mapa o "matriz de viabilidad" 
# (booleana) que sirve como base para saber qué conexiones 
# brazo-punto son posibles antes de hacer las asignaciones.


def matriz_alcanzabilidad(xo, yo, bases, orientaciones, codo):   #Funcion que devuelve una matriz donde indica si cada brazo puede alcanzar cada punto. Brazo(i) y Punto(j)

    n = len(bases)
    alcanzable=[[False] * n for _ in range(n)]  #Define el numero de brazos (bases) y crea una matriz alcanzable inicializada a false al completo.

    for i in range(n):
        for j in range(n):
            xl, yl=global_a_local(xo[j], yo[j], bases[i], orientaciones[i])    #Pasa una de las coordenadas de global a coordenada local para un brazo
            try:
                calcular_angulos(xl, yl, codo)       #Calcula si esa coordenada es alcanzable por el brazo(i), si lo es, se guarda ese elemento de la matriz alcanzable como true
                alcanzable[i][j]=True
            except ValueError:
                pass                   #En caso de no ser alcanzable se mantiene como False

    return alcanzable   #Devuelve la matriz


# Función: calcular_prioridades ----------------
# Analiza la matriz de alcanzabilidad y cuenta la cantidad total 
# de puntos a los que puede llegar cada brazo.
#
# Sirve para identificar el "cuello de botella" del sistema. 
# Un brazo que puede alcanzar muy pocos puntos es más crítico 
# y debe tener prioridad en la asignación para evitar que 
# se quede sin opciones válidas.



def calcular_prioridades(alcanzable):  #Cuenta para cada brazo a cuantos puntos puede llegar, el brazo con el numero mas pequeño representa mayor prioridad, ya que alcanza menos puntos.

    n = len(alcanzable)    #Definimos n como el numero de brazos en funcion del numero de filas de la matriz alcanzable
    prioridad=[0] * n   #Inicializar lista de 0 de tamaño n
    for i in range(n):
        for j in range(n):
            if alcanzable[i][j]:
                prioridad[i]+=1    #Si para un brazo, un punto es alcanzable, se suma 1, cuanto mas alto el numero, ese brazo puede alcanzar mas puntos 
    return prioridad


# Función: combinaciones_validas----------------
# Genera todas las permutaciones matemáticas posibles de asignación 
# y filtra aquellas en las que todos los brazos logran alcanzar 
# su punto correspondiente.
#
# Es el paso final que devuelve las soluciones reales del 
# problema. Se usa para obtener los emparejamientos exactos 
# (brazo-punto) que el sistema de control ejecutará para 
# que ningún brazo falle en su trayectoria.




def combinaciones_validas(alcanzable):     #Funcion para devolver todas las permutaciones brazo punto donde cada brazo puede alcanzar el punto asignado

    n=len(alcanzable)
    validas=[]
    for perm in permutations(range(n)):   #Genera una lista indicando todas las posibilidades reales, siendo el indice el brazo y el valor el punto
        if all(alcanzable[i][perm[i]] for i in range(n)):   #Para cada permutación, comprueba si los 3 brazos pueden alcanzar los puntos asignados para esa misma permutacion
            validas.append(perm)   #Si los 3 puntos son alcanzados, guarda esa permutacion en la lista
    return validas