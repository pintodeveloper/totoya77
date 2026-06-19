/*
cómo funciona el codigo
1. Espero una orden del control IR.
2. Si presionas calibrar, calibra el sensor QTR.
3. Si presionas arrancar y ya está calibrado, el carro empieza.
4. Mientras esté encendido:
   - Lee la posición de la línea.
   - Si está muy salido, usa frenos.
   - Si está sobre la línea, usa PID.
   PDI = Proporcional, Derivado e Integral
    es el algoritmo matemático de control
    que usa el robot para mantenerse sobre la línea.

    Proporcional = Calcula la correción basándose en
    qué tan lejos está la línea en este instante. (puede que se salga si es muy alto)

    Derivado = Evalue la velocidad a la que el robot se acerca o se aleja de la linea (suavisa el recorrido evita que choque)

    Integral = Corriza los errores pequeños acomulados a lo largo del tiempo
    (Se omite en velocistas algunas veces solo P D)





5. Si presionas detener, apaga motores.
*/

// #Algoritmo para el PDI

int posicion_linea, posicion_central = 0;

// 1. Calcular el error actual (posicion ideal - posicion medida)
int error = posicion_linea - posicion_central;

// 2. Calcular los tres componentes del PDI

int P = error;

int I = I + error;


int D = error-ultimo_error;


// 3. Calcular la salida total multiplicando por las constantes (Kp , ki, Kd)

int kd,ki,kp = 0;

int correccion = (kp * P) +(ki * I)+ (kd * D);


int ultimo_error = error; 


// 5. Aplicar la correcion a los motores

int velocista_base = 0;

int velocista_motor_izq = velocista_base + correccion;
int velocista_motor_der = velocista_base + correccion;

//Si el error es 0: El robot esta centrado. van los 2 motores a la velocidad base
//Si el robot se desvía a la izquierda: El error cambia de signo. El motor izquierdo se acelera y el derecho se frena, obligando al robot a girar hacia la derecha para recentrarse.
//Si el robot se desvía a la derecha: Ocurre lo contrario. El motor derecho se acelera y el izquierdo se frena.

