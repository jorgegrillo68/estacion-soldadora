//#include <Arduino.h>
//#include <avr/io.h>
#include <LiquidCrystal.h>
//#include <TimerOne.h>
//#include <C:\Users\Jorge\Documents\Arduino\libraries\Arduino-PIDController-Library-main\Arduino-PIDController-Library-main\src\PIDController.hpp>
#include <C:\Jorge\Arduino\libraries\Arduino-PIDController-Library-main\Arduino-PIDController-Library-main\src\PIDController.hpp>
#include <Thermocouple.h>
#include <MAX6675_Thermocouple.h>
#include <SmoothThermocouple.h>
//#include "AiEsp32RotaryEncoder.h"
//*************************************


//Thermocupla
#define SCK_PIN 13
#define CS_PIN 9
#define SO_PIN 10

/* Smoothing factor of a temperature value.*/
#define SMOOTHING_FACTOR 5
Thermocouple* thermocouple = NULL;

double celsius = 0;
//double celsius2 = 0;
//double promediocelsius = 0;

//*************************************
double Kp = 10; //10;
double Ki = 0.95; //0.95;
double Kd = 2; //2;
PID::PIDParameters<double> parameters(Kp, Ki, Kd);
PID::PIDController<double> pidController(parameters);

//Puerto A
// A0| A1| A2| A3| A4| A5| A6| A7|
// 14| 15| 16| 17| 18| 19|



//*************************************
// Definimos las constantes
#define COLS 16  // Columnas del LCD
#define ROWS 2   // Filas del LCD
LiquidCrystal lcd(15, 16, 4, 5, 6, 7);

#define MOTOR 3          // pwm pin al que se ha conectado motor.
#define RESISTENCIA 11          // pwm pin al que se ha conectado motor.
#define Sensor 2  // pin al que se ha sensor interupcion externa cruce por cero.
#define backlight 8
#define IntA A4           // interuptor A encoder
#define IntB A5           // Interuptor B encoder
#define IntP A3           // Interuptor P encoder

int analogPin = A6;
int adc_value;           //valor ADC
int valuePID;            //valor ADC
int valuePwm2;            //valor ADC

boolean EstadoInt1 = false; // Estado Interuptor 1
boolean EstadoInt2 = false; // Estado Interuptor 2
boolean EstadoInt3 = false; // Estado Interuptor 3
boolean EstadoInt4 = false; // Estado Interuptor 4
boolean EstadoInt5 = false; // Estado Interuptor 5
boolean EstadoInt6 = false; // Estado Interuptor 6

boolean BanderaIntA = false; // Bandera Interuptor A
boolean EstadoIntA = false; // Estado Interuptor A
boolean prevEstadoIntA =true; 
boolean BanderaIntB = false; // Bandera Interuptor B
boolean prevEstadoIntB = false; 
boolean EstadoIntB = false; // Estado Interuptor B
boolean BanderaIntP = false; // Bandera Interuptor P
boolean EstadoIntP = false; // Estado Interuptor P
boolean Pistola = false; // Estado Interuptor P

//Encoder Rotativo
const int timeThreshold = 2; 
unsigned long currentTime;
unsigned long loopTime;

//Temperatura
const int maxStepsTemp = 700;
const int minStepsTemp = 100;
int prevValueTemp;
int valueTemp= 300;

//Aire
const int maxStepsAire = 99;
const int minStepsAire = 50;
int prevValueAire;
int valueAire= 50;

boolean IntPistola = true; // Bandera Menu Funcion
boolean IntPAire = false; // Bandera Menu Aire
boolean IntPTemp = false; // Bandera Menu Temperatura
boolean BanderaMas = false; // Bandera giro a la redecha
boolean BanderaMenos = false; // Bandera giro a la izquierda
int posicion= 1;

//establesco el tiempo de muestreo para no agregar el delay de 500ms al resto de los procesos
unsigned long millisAnterior = 0;
unsigned long millisActual = 0;
unsigned long millisDelta = 0;
unsigned long Periodo1 = 2000;

unsigned int BanderaCruce = 0; //Bandera para demorar mostrar la temperatura sin afectar a las mediciones

//flecha
byte iArrow[8] = { B00000, B00100, B00110, B11111, B00110, B00100, B00000, B00000 };
int ARROW = 0;

void configuraHzPWM() {
  /*formula
FOC2A = 16M clock / Prescalador*(1 +Top)   => 16.000.000/8(1+79)=25.000Hz  
Top = (Fclock/(prescaler * Fpwm) )-1
*/
  TCCR2A = 0;                                             //TC2 Control Register A
  TCCR2B = 0;                                             //TC2 Control Register B
  TIMSK2 = 0;                                             //TC2 Interrupt Mask Register
  TIFR2 = 0;                                              //TC2 Interrupt Flag Register
  //TCCR2A |= (1 << COM2B1) | (1 << WGM21) | (1 << WGM20);  //OC2B cleared/set on match when up/down counting, fast PWM
  //TCCR2B |= (1 << WGM22) | (1 << CS21);                   //prescaler 8
  //OCR2A = 79;                                             //TOP overflow value (25KHz)
  TCCR2A |= (1 << COM2B1) | (1 << WGM21) | (1 << WGM20);  //OC2B cleared/set on match when up/down counting, fast PWM
  TCCR2B |= (1 << WGM22) | (1 << CS22) | (1 << CS21) | (1 << CS20);         //prescaler 1024
  OCR2A = 155;                       //TOP overflow value (100Hz)
  OCR2B = 0;
}

void cicloPWM(byte ocrb) {
  OCR2B = ocrb;
}

void configurainterupcionTimer(){    // timer1 
  TCCR1A = 0;                        // El registro de control A queda todo en 0, pines OC1A y OC1B deshabilitados
  TCCR1B = 0;                        //limpia el registrador
  TCCR1B |= (1<<ICES1)|(1<<CS10)|(1 << CS12);   // configura prescaler para 1024: CS12 = 1 e CS10 = 1, ICES1 falco acendente
  TCNT1 = 0;                    // inicia timer para desbordamiento
  OCR1A = 1024;                       // lo pongo a 1024 para que tarde en dispararce y asegurarme que no se dispara antes 
                                      // rango 0 a 155 (155 x 63,9us = 9,909 ms) 1/2 siclo a 50Hz tarda 10ms, utilice 135 = 8,62ms para no acercarme a la deteccion x 0
                                      // 65536-(65535*(1/16MHz)*1024) = 0,000063seg, es lo que tarda en contar x unidad
  //TIMSK1 |= (1 << TOIE1);           // habilita la interrupcion del Timer/Countern, Overflow Interrupt Enable
  TIMSK1 |= (1 << OCIE1A);           // habilita la interrupcion del Timer/Countern, Habilitación de interrupción de coincidencia de comparación de salida
  //TIMSK1 = 0;                       // deshabilito interrupción
}

int digitalPinToInterrup(int pin) {
  int interup;
  if (pin == 2) {
    interup = 0;
  } else {
    interup = 1;
  }
  return interup;
}

ISR(TIMER1_COMPA_vect) {
  TCNT1 = 0; // en caso de perdida de cruce por cero la interrupcion no se volveria a producir y no se verificaria la bandera
  digitalWrite(RESISTENCIA, LOW);
  if (BanderaCruce == 1)  {
    BanderaCruce = 0;
    digitalWrite(RESISTENCIA, HIGH);
  }
}

//void deteccion_Cruce_cero
ISR (PCINT2_vect) {
  digitalWrite(RESISTENCIA, LOW);
  TCNT1 = 0;
  BanderaCruce = 1; //bandera para avisar que sigo detectando el cruce por cero 
}

//void deteccion_Encoder Ritativo
ISR (PCINT1_vect) {
  EstadoIntA = digitalRead(IntA);
  EstadoIntB = digitalRead(IntB);
}

void setup() {
  Serial.begin(9600);  // Configuración monitor serie

  lcd.begin(COLS, ROWS);  // Configuramos las filas y las columnas del LCD en este caso 16 columnas y 2 filas
  lcd.createChar(ARROW, iArrow);
  lcd.clear();            // Limpiamos la pantalla
  

  pinMode(backlight, OUTPUT);  //Led backlight LCD
  digitalWrite(backlight, HIGH);
  pinMode(RESISTENCIA, OUTPUT);
  digitalWrite(RESISTENCIA, LOW);
  
  pinMode(IntA, INPUT);
  //pinMode(IntA, INPUT_PULLUP);
  pinMode(IntB, INPUT);
  //pinMode(IntB, INPUT_PULLUP);
  pinMode(IntP, INPUT);
  pinMode(IntP, INPUT_PULLUP);

  pinMode(MOTOR, OUTPUT);
  digitalWrite(MOTOR, LOW);
  configuraHzPWM();

  configurainterupcionTimer();

  //interupciones externa
  /*
    LOW, La interrupción se dispara cuando el pin es LOW.
    CHANGE, Se dispara cuando pase de HIGH a LOW o viceversa.
    RISING, Dispara en el flanco de subida (Cuando pasa de LOW a HIGH).
    FALLING, Dispara en el flanco de bajada (Cuando pasa de HIGH a LOW).
    Y una solo para el DUE: HIGH se dispara cuando el pin esta HIGH.*/
  pinMode(Sensor, INPUT);
  pinMode(Sensor, INPUT_PULLUP);
  //pin 2 coresponde a la interrupcion 0 y el pin 3 a la interupcion 1
  //attachInterrupt(digitalPinToInterrup(Sensor), deteccion_Cruce_cero, RISING);
  *digitalPinToPCMSK(Sensor) |= bit (digitalPinToPCMSKbit(Sensor));  // activar pin en PCMSK
    PCIFR  |= bit (digitalPinToPCICRbit(Sensor)); // limpiar flag de la interrupcion en PCIFR
    PCICR  |= bit (digitalPinToPCICRbit(Sensor)); // activar interrupcion para el grupo en PCICR
    //PCICR  &= ~bit (digitalPinToPCICRbit(Sensor)); // desactivar interrupcion para el grupo en PCICR
  //interupciones interna
  //Timer1.initialize(500000);                // Dispara cada segundo
  //Timer1.attachInterrupt(VueltasXsegundos);  // Activa la interrupcion y la asocia a ISR_Blink

  *digitalPinToPCMSK(IntA) |= bit (digitalPinToPCMSKbit(IntA));  // activar pin en PCMSK
    PCIFR  |= bit (digitalPinToPCICRbit(IntA)); // limpiar flag de la interrupcion en PCIFR
    PCICR  |= bit (digitalPinToPCICRbit(IntA)); // activar interrupcion para el grupo en PCICR

  // Thermocouple
  //Thermocouple* originThermocouple = new MAX6675_Thermocouple(SCK_PIN, CS_PIN, SO_PIN);
  //thermocouple = new SmoothThermocouple(originThermocouple, SMOOTHING_FACTOR);
  thermocouple = new SmoothThermocouple(new MAX6675_Thermocouple(SCK_PIN, CS_PIN, SO_PIN),SMOOTHING_FACTOR);
  celsius = thermocouple->readCelsius();

  //PID
  pidController.Input = celsius;
  pidController.Setpoint = 21;
  pidController.TurnOn();

  //Encoder Rotativo
  currentTime = millis();
  loopTime = currentTime;

  //le doy nombre a las variables por separado para poder identificar las graficarlas en el plotter
  Serial.println("serie1 serie2");

 
}

int promedioADC(int contador) {
  int lectura = 0;
  for (int cuenta = 0; cuenta < contador; cuenta++) {
    lectura = (lectura + analogRead(analogPin));
  }
  return (lectura / contador);
}

void CompletaEspacios(unsigned long valor) {
  unsigned long valor2 = valor;
  int largo = 1;
  if (valor2 >= 10) {  //Unidad
    largo++;
    //valor2 = valor2 / 10;//Decenas
    if (valor2 >= 100) {
      largo++;
      //valor2 = valor2 / 10;//Centenas
      if (valor2 >= 1000) {
        largo++;
        //valor2 = valor2 / 10;//Miles
        if (valor2 >= 10000) {
          largo++;
          //valor2 = valor2 / 10;
          if (valor2 >= 100000) {
          } else {
            lcd.print(valor);
          }
        } else {
          lcd.print(" ");
          lcd.print(valor);
        }
      } else {
        lcd.print("");
        lcd.print(valor);
      }
    } else {
      lcd.print(" ");
      lcd.print(valor);
    }
  } else {
    lcd.print("  ");
    lcd.print(valor);
  }
}

void thermocoupleK(){
  //establesco periodos de tiempo para leer la temperatura 
  millisActual=millis();
  millisDelta= (double) millisActual - millisAnterior;
  if (millisDelta >= Periodo1) {
    millisAnterior = millisActual;
    celsius = thermocouple->readCelsius();
    lcd.setCursor(10, 1);  // Situamos el cursor en la columna 0 fila 1
    lcd.print("C ");       // Escribimos Probando el LCD.
    lcd.print(celsius,1);  //Se lee e imprime la temperatura en grados Centigrados
  }
}

void Boton_ADC(){
  if(adc_value > 230 && adc_value < 245){
    EstadoInt1 = false;
    EstadoInt2 = true;
    EstadoInt3 = false;
    EstadoInt4 = false;
    EstadoInt5 = false;
    EstadoInt6 = false;
  }else{
    if(adc_value > 310 && adc_value < 320){
      EstadoInt1 = true;
      EstadoInt2 = false;
      EstadoInt3 = false;
      EstadoInt4 = false;
      EstadoInt5 = false;
      EstadoInt6 = false;
    }else{
      if(adc_value > 700){
        EstadoInt1 = false;
        EstadoInt2 = false;
        EstadoInt3 = false;
        EstadoInt4 = false;
        EstadoInt5 = false;
        EstadoInt6 = false;
      }
    }
  }
}

void EncoderRotativo(){
  BanderaMas = false;
  BanderaMenos = false;
  if ((!EstadoIntA) && (prevEstadoIntA)){ //and 
    if (!EstadoIntB){ // B es HIGH, es CW
      BanderaMas = true;
      BanderaMenos = false;
    }else{  // B es LOW, es CWW
      BanderaMenos = true;
      BanderaMas = false;
    }
  }
  prevEstadoIntA = EstadoIntA;   // Guardar valores para siguiente
}

void InteruptorP(){
  if(BanderaIntP == false){
    if(digitalRead(IntP) == LOW){
      BanderaIntP = true;
      //digitalWrite(RESISTENCIA, HIGH);
      EstadoIntP = !EstadoIntP;
    }
  }
  if(BanderaIntP == true){
    if(digitalRead(IntP) == HIGH){
      BanderaIntP = false;
      //digitalWrite(RESISTENCIA, LOW);
    }
  }
} 

void loop() {
  thermocoupleK();  

  lcd.setCursor(10, 0);
  lcd.print("C ");
  //CompletaEspacios(value);
  lcd.print(valueTemp);

  //Boton_ADC();

  EncoderRotativo();
  
  //PID + PWM
  pidController.Setpoint = valueTemp;
  pidController.Input = celsius;
  pidController.Update();
  
  //Menu
  if(IntPAire or IntPTemp or IntPistola){
    if(IntPTemp){
      if (BanderaMas != BanderaMenos)  {
        if (BanderaMas) {
          if (valueTemp + 1 <= maxStepsTemp){ 
            valueTemp++; // Asegurar que no sobrepasamos maxSteps
          }
        }else{
          if (valueTemp - 1 >= minStepsTemp){
            valueTemp--; // Asegurar que no tenemos negativos
          }
        }
      }  
    }
    if (IntPAire){
      if (BanderaMas != BanderaMenos)  {
        if (BanderaMas) {
          if (valueAire + 1 <= maxStepsAire){ 
            valueAire++; // Asegurar que no sobrepasamos maxSteps
          }
        }else{
          if (valueAire - 1 >= minStepsAire){
            valueAire--; // Asegurar que no tenemos negativos
          }
        }
      }
    }
    if(IntPistola){
      if (BanderaMas != BanderaMenos)  {
        if (BanderaMas) {
          Pistola = !Pistola;
        }else{
          Pistola = !Pistola;
        }
      }  
    }
  }else {
    if (BanderaMas != BanderaMenos)  {
      if (BanderaMas) {
        posicion++;
        if (!Pistola and posicion == 3){
          posicion = 1;
        }else{
          if (posicion > 3){ 
            posicion = 1;
          }
        }
      }
      if (BanderaMenos){
        posicion--;
        if (!Pistola and posicion == 0){
          posicion = 2;
        }else{
          if (posicion < 1){ 
            posicion = 3;
          }
        }
      } 
    } 
  }
    
  switch (posicion) {
      case 1: //Menu Selección Funcion
        lcd.setCursor(0, 1);
        lcd.print(" ");
        lcd.setCursor(9, 0);
        lcd.print(" ");
        lcd.setCursor(0, 0);
        lcd.write(ARROW);
        InteruptorP();
        if(EstadoIntP != IntPistola){
          IntPistola = EstadoIntP;
        }
        break;
      case 2: //Menu Selección Temperatur
        lcd.setCursor(0, 1);
        lcd.print(" ");
        lcd.setCursor(0, 0);
        lcd.print(" ");
        lcd.setCursor(9, 0);
        lcd.write(ARROW);
        InteruptorP();
        if(EstadoIntP != IntPTemp){
          IntPTemp = EstadoIntP;
        }
        break;
      case 3: //Menu Selección Caudal de Aire
        lcd.setCursor(9, 0);
        lcd.print(" ");
        lcd.setCursor(0, 0);
        lcd.print(" ");
        lcd.setCursor(0, 1);
        lcd.write(ARROW);
        InteruptorP();
        if(EstadoIntP != IntPAire){
          IntPAire = EstadoIntP;
        }
        break;
      default:
        break;
    }

  if (Pistola)  {
    lcd.setCursor(1, 0);  // Situamos el cursor en la columna y fila
    lcd.print("Pistola ");
    PCICR  |= bit (digitalPinToPCICRbit(Sensor)); // activar interrupcion para el grupo en PCICR
    OCR1A = map(pidController.Output, 0, 255, 135, 1); //la salida la doy vuelta ya que controlo el tiempo de disparo - mas tiempo menos ciclo de disparo

    //adc_value = promedioADC(3);
    valuePwm2 = map(valueAire, 50, 99, 100, 155); //al utilizar Frecuencia de 100hz
    cicloPWM(valuePwm2); // al utilizar el cambio de frecuencia Hz en el PWM dependiendo del valor de valueAire
    lcd.setCursor(1, 1);  // Situamos el cursor en la columna y fila
    lcd.print("Aire ");
    //lcd.print(map(adc_value, 0, 1023, 50, 99));
    lcd.print(valueAire);
    lcd.print("%");
    
    
    lcd.setCursor(0, 1);  // Situamos el cursor en la columna 0 fila 0
    //lcd.print("PID");
    //lcd.setCursor(3, 1);
    //CompletaEspacios(OCR1A);
  }else {
    lcd.setCursor(1, 0);  // Situamos el cursor en la columna y fila
    lcd.print("Soldador"); 
    PCICR  &= ~bit (digitalPinToPCICRbit(Sensor)); // desactivar interrupcion para el grupo en PCICR
    valuePID = map(pidController.Output, 0, 255, 0, 155);
    cicloPWM(valuePID); // al utilizar el cambio de frecuencia Hz en el PWM dependiendo del valor de PID
    lcd.setCursor(1, 1);  // Situamos el cursor en la columna 0 fila 0
    lcd.print("PID ");
    lcd.setCursor(5, 1);
    CompletaEspacios(valuePID);
  }
}