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
/*
################################ EMPECEMOS 77 ##########################
*/

#include <QTRSensors.h>
#include <IRremote.h>



#define IR_PIN 2

#define CMD_CALIBRAR 0x10
#define CMD_ARRANCAR 0x11
#define CMD_DETENER 0x12


bool calibrado = false;
bool encendido = false;



//PINES MOTORES
/* Estos pines controlan el drive TB6612FNG*/

#define PWMI 9 //Velocidad del motor Izq
#define IZQ1 7 //sentido del giro
#define IZQ2 8

#define PWMD 3 //Velocidad del motor Der
#define DER1 5
#define DER2 4


#define STBY 6 //Activa o desactiva el driver

//Cuando esta en HIGH

//ej: digitalWrite(STBY,HIGH) esta activo

//SENSOR QTR-8A

#define QTR_EMITTER 13 // controla los emisores infrarrojos del sensor QTR
#define LED_ON 12 //es un LED indicador


QTRSensors qtr;
unit16_t sensorValues[8];

unit8_t qtrPins[] = {A7, A6, A5, A4, A3, A2, A1, A0};


//El QTR lee la posicion de la linea en un rango aproximado de: 0 7000

// Como hay 8 sensores el centro esta en 35000


//Variables del PID

int setpoint = 3500;

float KP = 0.08; //que tan lejos del centro
float KD = 1.8; // cambios bruscos del error
float KI = 0.01; //acumula errores pasados bajo


//VALOCIDADES

int velocidadBase = 50;
int velocidadMax = 90;
int velMin = 30;

int velFrenoAdelante = 90;
int velFrenoAtras = 90;



int proporcional = 0;
int derivativo = 0;
int integral = 0;
int last_prop = 0;


int error1 = 0;
int error2 = 0;
int error3 = 0;
int error4 = 0;
int error5 = 0;
int error6 = 0;

long pos = 3500;
long poslast = 3500;


//SETUP()

void setup(){

    Serial.begin(9600);

    pinMode(PWMI, OUTPUT);
    pinMode(IZQ1, OUTPUT);
    pinMode(IZQ2, OUTPUT);

    pinMode(PWMD, OUTPUT);
    pinMode(DER1, OUTPUT);
    pinMode(DER2, OUTPUT);

    digitalWrite(STBY, HIGH);
    digitalWrite(LED_ON, LOW);


    qtr.setTypeAnalog();
    qtr.setSensorPins(qtrPins, 8);
    qtr.setEmitterPin(QTR_EMITTER); //usa el pin 13 para controlar los emisores


    IrReceiver.begin(IR_PIN, ENABLE_LED_FEEDBACK); //

    detenerMotores();

    Serial.println("\nLISTO");
    Serial.println("1 = calibrar");
    Serial.println("2 = arrancar");
    Serial.println("3 = detener");
}


void loop(){

    leerIR();


    if(!encendido)
    {
        detenerMotores();
        return;
    }


    lectura();


    leerIR();
    if(!encendido)
    {
        detenerMotores();
        return;
    }

    if(pos <= 250 || pos >= 6750){
        frenos();
    }{
        else{
            PID();
        }
        leerIR();
    }

    void leerIR(){
        if(IrReceiver.decode()){
            byte comando = IrReceiver.decodedIrData.command;

            if(comando == CMD_CALIBRAR){
                encendido = false;
                detenerMotores();
                calibrarQTR();
            }

            else if(comando == CMD_ARRANCAR){
                if(calibrado){
                    encendido  = true;
                    Serial.println("CARRO ARRANCANDO...");

                }else{
                    Serial.println("PRIMERO CALIBRA CON 1!");
                }
            }

            else if(comando == CMD_DETENER){
                encendido = false;
                detenerMotores();
                Serial.println("CARRO DETENIDO.../");
            }
            IrReceiver.resume();
        }
    }

    void calibrarQTR(){
        Serial.println("Calibrando el QTR-A8..");
        delay(500);

        for(int i=0; i<400; i++){
            qtr.calibrate();

            if(i % 25 == 0){
                digitalWrite(LED_ON, !digitalRead(LeD_ON));
            }

            delay(10);
        }


        digitalWrite(LED_ON, HIGH);
        calibrado = true;

        Serial.println("Calibracion terminada");
        Serial.println("Presiona 2 para arrancar");
        delay(500);

    }

    void lectura(){
        postlast = pos;
        pos = qrt.readLineBlack(sensorValues);
    }


    void PID(){
        proporcional = pos - setpoint;
        derivativo = proporcional - last_prop;

        integral error1+error2+error3+error4+error5+error6;

        error6 = error5;
        error5 = error4;
        error4 = error3;
        error3 = error2;
        error2 = error1;
        error1 = proporcional;

        last_prop = proporcional;

        int diferencial = (proporcional * KP) + (derivativo + KD) + (integral * KI);

        diferencial = constraint(diferencial, -velocidadBase, velocidadBase);

        int motorIzq;
        int motorDer;


        if(diferencial < 0){
            motorIzq = velocidadBase + diferencial;
            motorDer = velocidadBase;
        }else{
            motorIzq = velocidadBase;
            motorDer = velocidadBase - diferencial;
        }

        motorIzq = aplicarMinimo(motorIzq);
        motorDer = aplicarMinimo(motorDer);

        motores(motorIzq, motorDer);
    }


    int aplicarMinimo(int vel){
        if(vel > 0 && vel< velMin) vel = velMin;
        if(vel < 0 && vel > -velMin) vel = -velMin;
        return vel;
    }

    void frenos(){
        leerIR();

        if(!encendido){
            detenerMotores();
            return;
        }

        if(pos <=250){
            motores(-velFrenoAtras, velFrenoAdelante);
        }

        if(pos >= 6750){
            motores(velFrenoAdelante, -velFrenoAtras);
        }
    }

    void motores(int izq, int der){
        izq = constrain(izq, -velocidadMax, velocidadMax);
        der = constrain(der, -velocidadMax, velocidadMax);

        digitalWrite(STBY, HIGH);

        //MOTOR IZQUIERDO CON PWM NORMAL

        if(izq >=0){
            digitalWrite(IZQ1, HIGH);
            digitalWrite(IZQ2, LOW);
        }else{
            digitalWrite(IZQ1, LOW);
            digitalWrite(IZQ2, HIGH);
            izq = -izq;
        }

        analogWrite(PWMI, izq);


        //MOTOR DERECHO SIN PWM EN D3 PARA EVITAR CONFLICTO CON IRremote

        if(der >=0){
            digitalWrite(DER1, HIGH);
            digitalWrite(DER2, LOW);
        }else{
            digitalWrite(DER1, LOW);
            digitalWrite(DER2, HIGH);
            der = -der;
        }

        if(der > 0){
            digitalWrite(PWMD, HIGH);
        }else{
            digitalWrite(PWMD, LOW);
        }


        void detenerMotores(){
            analogWrite(PWMI, 0);
            digitalWrite(PWMD, LOW);

            digitalWrite(IZQ1, LOW);
            digitalWrite(IZQ2, LOW);
            digitalWrite(DER1, LOW);
            digitalWrite(DER2, LOW);

        }



    }


}