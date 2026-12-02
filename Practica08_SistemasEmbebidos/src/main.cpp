
#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LiquidCrystal.h>
#include <Keypad.h>
#include <ESP32Servo.h>

// -------------------------
// SENSOR DS18B20
// -------------------------
#define DS18B20_PIN 4

OneWire oneWire(DS18B20_PIN);
DallasTemperature sensors(&oneWire);

// -------------------------
// LCD 16x2
// -------------------------
LiquidCrystal lcd(13, 14, 27, 26, 25, 33);

// -------------------------
// TECLADO 4x4
// -------------------------
const byte FILAS = 4;
const byte COLUMNAS = 4;

char teclas[FILAS][COLUMNAS] = {
  {'C', 'D', 'B', 'A'},
  {'9', '#', '6', '3'},
  {'8', '0', '5', '2'},
  {'7', '*', '4', '1'}
};

byte pinesFilas[FILAS] = {15, 21, 18, 22};
byte pinesColumnas[COLUMNAS] = {16, 2, 17, 32};

Keypad teclado = Keypad(
  makeKeymap(teclas),
  pinesFilas,
  pinesColumnas,
  FILAS,
  COLUMNAS
);

// -------------------------
// RELEVADORES
// -------------------------
#define RELE_PELTIER 19
#define RELE_LAMPARA 23

#define ENCENDIDO LOW
#define APAGADO HIGH

// -------------------------
// SERVOMOTOR
// -------------------------
#define SERVO_PIN 5

Servo servoDimmer;

const int ANGULO_MIN = 0;
const int ANGULO_MAX = 180;

int anguloServo = 0;

// -------------------------
// VARIABLES DEL CONTROL P
// -------------------------

float SP = 28.0;       // Temperatura deseada
float K = 40.0;
float Plus = 0.0;       // Ganancia proporcional

float temperatura = 0.0;
float error = 0.0;
float control = 0.0;

// -------------------------
// CONFIGURACIÓN TECLADO
// -------------------------
// A = Guardar
// B = Configurar SP
// C = Configurar K

char modo = 'A';

String entrada = "";

// -------------------------
// TEMPORIZADORES
// -------------------------
unsigned long tiempoSensor = 0;
unsigned long tiempoLCD = 0;

// -------------------------
// CONVERTIR ENTRADA
// -------------------------
float convertirValor(String numero) {

  long valor = numero.toInt();

  if (numero.length() >= 3) {
    return valor / 100.0;
  }

  return valor;
}

// -------------------------
// MOSTRAR TEXTO EN LCD
// -------------------------
void mostrarLinea(byte fila, String texto) {

  lcd.setCursor(0, fila);
  lcd.print("                ");

  lcd.setCursor(0, fila);
  lcd.print(texto.substring(0, 16));
}

// -------------------------
// CONTROL PROPORCIONAL
// -------------------------
void controlarTemperatura() {

  // Calcular error
  error = SP - temperatura;

  // Calcular control proporcional
  control = K * error;
  control = control + Plus;

  // Limitar control entre 0 y 180 grados
  if (control > ANGULO_MAX) {

    anguloServo = ANGULO_MAX;

  }

  else if (control < ANGULO_MIN) {

    anguloServo = ANGULO_MIN;

  }

  else {

    anguloServo = (int)round(control);
  }

  // Mover servomotor
  servoDimmer.write(anguloServo);

  // Mostrar información en monitor serial
  Serial.println("------------------------");

  Serial.print("SP: ");
  Serial.print(SP, 2);
  Serial.println(" C");

  Serial.print("Act: ");
  Serial.print(temperatura, 2);
  Serial.println(" C");

  Serial.print("Error: ");
  Serial.println(error, 2);

  Serial.print("K: ");
  Serial.println(K, 2);

  Serial.print("Cont: ");
  Serial.print(control, 2);
  Serial.println(" grados");

  Serial.print("Angulo servo: ");
  Serial.println(anguloServo);

  Serial.println("------------------------");
}

// -------------------------
// ACTUALIZAR LCD
// -------------------------
void actualizarLCD() {

  // CONFIGURAR SP
  if (modo == 'B') {

    mostrarLinea(0, "Configurar SP");
    mostrarLinea(1, "Entrada: " + entrada);

  }

  // CONFIGURAR K
  else if (modo == 'C') {

    mostrarLinea(0, "Configurar K");
    mostrarLinea(1, "Entrada: " + entrada);

  }

  // MOSTRAR CONTROL
  else {

    String linea1 =
      "SP:" + String(SP, 1) +
      " Act:" + String(temperatura, 1);

    String signo = "";

    if (error >= 0) {
      signo = "+";
    }

    String linea2 =
      "E:" + signo + String(error, 1) +
      " C:" + String(anguloServo);

    mostrarLinea(0, linea1);
    mostrarLinea(1, linea2);
  }
}

// -------------------------
// PROCESAR TECLADO
// -------------------------
void procesarTeclado() {

  char tecla = teclado.getKey();

  if (tecla == NO_KEY) {
    return;
  }

  Serial.print("Tecla: ");
  Serial.println(tecla);

  // B = CONFIGURAR SP
  if (tecla == 'B') {

    modo = 'B';
    entrada = "";

    return;
  }

  // C = CONFIGURAR K
  if (tecla == 'C') {

    modo = 'C';
    entrada = "";

    return;
  }

  // A = GUARDAR
  if (tecla == 'A') {

    if (modo != 'B' && modo != 'C') {
      return;
    }

    if (entrada.length() == 0) {
      return;
    }

    float nuevoValor = convertirValor(entrada);

    // GUARDAR SP
    if (modo == 'B') {

      if (nuevoValor > 0 && nuevoValor <= 99) {

        SP = nuevoValor;

        modo = 'A';
        entrada = "";

        Serial.print("Nuevo SP: ");
        Serial.println(SP, 2);

      }

      else {

        mostrarLinea(0, "SP incorrecto");
        mostrarLinea(1, "Rango 0-99");

        delay(1200);
        entrada = "";
      }
    }

    // GUARDAR K
    else if (modo == 'C') {

      if (nuevoValor > 0 && nuevoValor <= 1000) {

        K = nuevoValor;

        modo = 'A';
        entrada = "";

        Serial.print("Nuevo valor K: ");
        Serial.println(K, 2);

      }

      else {

        mostrarLinea(0, "K incorrecta");
        mostrarLinea(1, "Debe ser > 0");

        delay(1200);
        entrada = "";
      }
    }

    // Actualizar inmediatamente el control
    controlarTemperatura();

    return;
  }

  // INGRESAR NUMEROS
  if (tecla >= '0' && tecla <= '9') {

    // SI ESCRIBE 88, BORRAR
    if (entrada == "8" && tecla == '8') {

      entrada = "";
      return;
    }

    // MAXIMO 6 DIGITOS
    if (entrada.length() < 6) {

      entrada += tecla;
    }
  }
}

// -------------------------
// SETUP
// -------------------------
void setup() {

  Serial.begin(115200);

  // Inicializar sensor
  sensors.begin();

  sensors.setResolution(12);

  // Inicializar LCD
  lcd.begin(16, 2);

  // Inicializar relevadores
  pinMode(RELE_PELTIER, OUTPUT);
  pinMode(RELE_LAMPARA, OUTPUT);

  // AMBOS RELEVADORES SIEMPRE ACTIVOS
  digitalWrite(RELE_PELTIER, ENCENDIDO);
  digitalWrite(RELE_LAMPARA, ENCENDIDO);

  // Inicializar servomotor
  servoDimmer.setPeriodHertz(50);

  servoDimmer.attach(
    SERVO_PIN,
    500,
    2400
  );

  servoDimmer.write(0);

  lcd.clear();

  mostrarLinea(0, "Control P");
  mostrarLinea(1, "Iniciando...");

  delay(1500);

  // Obtener primera temperatura
  sensors.requestTemperatures();

  float lectura = sensors.getTempCByIndex(0);

  if (lectura != DEVICE_DISCONNECTED_C) {

    temperatura = lectura;

    controlarTemperatura();

  }

  else {

    mostrarLinea(0, "Error sensor");
    mostrarLinea(1, "Revisar DS18B20");

    Serial.println("ERROR: DS18B20 desconectado");
  }

  Serial.println("SISTEMA CONTROL P");
  Serial.print("SP inicial: ");
  Serial.println(SP);

  Serial.print("K inicial: ");
  Serial.println(K);
}

// -------------------------
// LOOP
// -------------------------
void loop() {

  // Leer teclado
  procesarTeclado();

  // LEER SENSOR CADA SEGUNDO
  if (millis() - tiempoSensor >= 1000) {

    tiempoSensor = millis();

    sensors.requestTemperatures();

    float nuevaTemperatura =
      sensors.getTempCByIndex(0);

    if (nuevaTemperatura != DEVICE_DISCONNECTED_C) {

      temperatura = nuevaTemperatura;

      // Ejecutar control proporcional
      controlarTemperatura();

    }

    else {

      Serial.println("ERROR: Sensor desconectado");
    }
  }

  // ACTUALIZAR LCD
  if (millis() - tiempoLCD >= 300) {

    tiempoLCD = millis();

    actualizarLCD();
  }
}
