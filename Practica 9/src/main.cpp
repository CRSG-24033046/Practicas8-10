/*
  Controlador PID de temperatura - ESP32
  - Sensor: DS18B20
  - Calentamiento: foco 100W con dimmer accionado por servo
  - Enfriamiento: celda Peltier (PWM hacia MOSFET/puente H)
  - HMI: LCD 16x2 + teclado matricial 4x4 (sin WiFi)

  Teclado (modo normal):
    A = editar SP      B = editar Kp
    C = editar Ki      D = editar Kd
    * = iniciar/detener PID
    # = alternar pantalla (T/SP/Error/Salida  <->  Kp/Ki/Kd)

  Teclado (modo edicion):
    0-9 = digitos      * = punto decimal
    # = aceptar        A = borrar ultimo digito
    D = cancelar

  Libreria necesaria: "Keypad" de Mark Stanley / Alexander Brevig
*/

#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LiquidCrystal.h>
#include <ESP32Servo.h>
#include <Keypad.h>

// ---------- DS18B20 ----------
#define DS18B20_PIN 4
OneWire oneWire(DS18B20_PIN);
DallasTemperature sensors(&oneWire);

// ---------- LCD paralelo ----------
LiquidCrystal lcd(13, 14, 27, 26, 25, 33);

// ---------- Teclado matricial 4x4 ----------
const byte FILAS = 4, COLUMNAS = 4;
char teclas[FILAS][COLUMNAS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};
byte pinesFilas[FILAS]       = {19, 18, 17, 16};
byte pinesColumnas[COLUMNAS] = {21, 22, 5, 15};
Keypad teclado = Keypad(makeKeymap(teclas), pinesFilas, pinesColumnas, FILAS, COLUMNAS);

// ---------- Servo / dimmer ----------
#define SERVO_PIN 23
Servo dimmerServo;
const int ANGULO_MIN = 90;   // 0% de calentamiento
const int ANGULO_MAX = 180;  // 100% de calentamiento

// ---------- Peltier (enfriamiento) ----------
#define PELTIER_PIN 32
ESP32PWM peltierPWM;
const int PELTIER_BITS = 10;           // 0..1023
const int PELTIER_MAX  = 1023;

// ---------- Variables del PID ----------
float T_medida = 0.0;
float SP = 40.0;
float Kp = 5.0, Ki = 0.05, Kd = 1.0;
float errorTemp = 0.0;
float integral = 0.0;
float T_anterior = 0.0;
float derivadaFilt = 0.0;
float salida = 0.0;          // -100..+100  (+ calienta, - enfria)
bool  pidActivo = true;
bool  primeraMuestra = true;
int   anguloServo = ANGULO_MIN;
int   peltierPct = 0;

const unsigned long Ts_ms = 500;
unsigned long ultimaMuestra = 0;

// ---------- Estado de la interfaz ----------
enum Modo  { NORMAL, EDITAR };
enum Param { P_SP, P_KP, P_KI, P_KD };

Modo  modo = NORMAL;
Param paramEdit = P_SP;
int   pantalla = 0;               // 0 = medicion, 1 = ganancias
char  entrada[9];
byte  nEntrada = 0;
bool  hayPunto = false;
String mensaje = "";
unsigned long mensajeHasta = 0;

// ---------- Aplicar salida a los actuadores ----------
void aplicarActuadores(float u) {
  float calor = 0, frio = 0;
  if (u > 0) calor = u;
  else if (u < 0) frio = -u;

  float ang = ANGULO_MIN + (calor / 100.0) * (ANGULO_MAX - ANGULO_MIN);
  anguloServo = (int)constrain(ang, (float)ANGULO_MIN, (float)ANGULO_MAX);
  dimmerServo.write(anguloServo);

  peltierPct = (int)constrain(frio, 0.0f, 100.0f);
  peltierPWM.write((int)(peltierPct / 100.0 * PELTIER_MAX));
}

// ---------- PID ----------
void calcularPID() {
  float dt = Ts_ms / 1000.0;
  errorTemp = SP - T_medida;

  if (primeraMuestra) {
    T_anterior = T_medida;
    primeraMuestra = false;
  }

  float derivada = -(T_medida - T_anterior) / dt;
  derivadaFilt = 0.7 * derivadaFilt + 0.3 * derivada;
  T_anterior = T_medida;

  float P = Kp * errorTemp;
  float D = Kd * derivadaFilt;
  float uSinSat = P + Ki * integral + D;

  float u = constrain(uSinSat, -100.0f, 100.0f);

  // Anti-windup
  if (u == uSinSat || (u >= 100.0 && errorTemp < 0) || (u <= -100.0 && errorTemp > 0)) {
    integral += errorTemp * dt;
    if (Ki > 0) integral = constrain(integral, -100.0f / Ki, 100.0f / Ki);
  }

  salida = constrain(P + Ki * integral + D, -100.0f, 100.0f);
  aplicarActuadores(salida);
}

void detenerSalidas() {
  salida = 0;
  integral = 0;
  aplicarActuadores(0);
}

// ---------- LCD ----------
void escribirLinea(byte fila, const char* txt) {
  char b[17];
  snprintf(b, sizeof(b), "%-16s", txt);
  lcd.setCursor(0, fila);
  lcd.print(b);
}

const char* nombreParam(Param p) {
  switch (p) {
    case P_SP: return "SP";
    case P_KP: return "Kp";
    case P_KI: return "Ki";
    default:   return "Kd";
  }
}

void actualizarLCD() {
  char l0[24], l1[24];

  if (millis() < mensajeHasta) {
    escribirLinea(0, mensaje.c_str());
    escribirLinea(1, "");
    return;
  }

  if (modo == EDITAR) {
    snprintf(l0, sizeof(l0), "Nuevo %s: (#=OK)", nombreParam(paramEdit));
    snprintf(l1, sizeof(l1), "> %s", entrada);
  } else if (pantalla == 0) {
    snprintf(l0, sizeof(l0), "T:%4.1f SP:%4.1f", T_medida, SP);
    if (pidActivo) snprintf(l1, sizeof(l1), "E:%5.1f U:%4d%%", errorTemp, (int)salida);
    else           snprintf(l1, sizeof(l1), "PID DETENIDO");
  } else {
    snprintf(l0, sizeof(l0), "Kp:%.2f Ki:%.3f", Kp, Ki);
    snprintf(l1, sizeof(l1), "Kd:%.2f %s", Kd, pidActivo ? "ON" : "OFF");
  }
  escribirLinea(0, l0);
  escribirLinea(1, l1);
}

void mostrarMensaje(const char* m, unsigned long ms = 1200) {
  mensaje = m;
  mensajeHasta = millis() + ms;
}

// ---------- Edicion de parametros ----------
void iniciarEdicion(Param p) {
  paramEdit = p;
  modo = EDITAR;
  nEntrada = 0;
  hayPunto = false;
  entrada[0] = '\0';
}

void aceptarEdicion() {
  modo = NORMAL;
  if (nEntrada == 0) return;            // nada escrito: se descarta

  float v = atof(entrada);
  bool ok = false;

  switch (paramEdit) {
    case P_SP: if (v >= 0 && v <= 100) { SP = v; ok = true; } break;
    case P_KP: if (v >= 0 && v <= 100) { Kp = v; ok = true; } break;
    case P_KI: if (v >= 0 && v <= 10)  { Ki = v; integral = 0; ok = true; } break;
    case P_KD: if (v >= 0 && v <= 100) { Kd = v; ok = true; } break;
  }
  mostrarMensaje(ok ? "Guardado" : "Fuera de rango");
}

void alternarPID() {
  pidActivo = !pidActivo;
  if (!pidActivo) detenerSalidas();
  else { integral = 0; primeraMuestra = true; }
}

void procesarTecla(char k) {
  if (modo == NORMAL) {
    switch (k) {
      case 'A': iniciarEdicion(P_SP); break;
      case 'B': iniciarEdicion(P_KP); break;
      case 'C': iniciarEdicion(P_KI); break;
      case 'D': iniciarEdicion(P_KD); break;
      case '*': alternarPID(); break;
      case '#': pantalla = 1 - pantalla; break;
    }
  } else {
    if (k >= '0' && k <= '9') {
      if (nEntrada < sizeof(entrada) - 1) {
        entrada[nEntrada++] = k;
        entrada[nEntrada] = '\0';
      }
    } else if (k == '*') {
      if (!hayPunto && nEntrada < sizeof(entrada) - 1) {
        if (nEntrada == 0) entrada[nEntrada++] = '0';
        entrada[nEntrada++] = '.';
        entrada[nEntrada] = '\0';
        hayPunto = true;
      }
    } else if (k == 'A') {                       // borrar
      if (nEntrada > 0) {
        if (entrada[nEntrada - 1] == '.') hayPunto = false;
        entrada[--nEntrada] = '\0';
      }
    } else if (k == 'D') {                       // cancelar
      modo = NORMAL;
      mostrarMensaje("Cancelado", 800);
    } else if (k == '#') {                       // aceptar
      aceptarEdicion();
    }
  }
  actualizarLCD();
}

// ---------- Setup / Loop ----------
void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  dimmerServo.setPeriodHertz(50);
  dimmerServo.attach(SERVO_PIN, 500, 2400);
  dimmerServo.write(ANGULO_MIN);
  peltierPWM.attachPin(PELTIER_PIN, 1000, PELTIER_BITS);
  peltierPWM.write(0);

  lcd.begin(16, 2);
  lcd.setCursor(0, 0); lcd.print("  Control PID   ");
  lcd.setCursor(0, 1); lcd.print("  Teclado 4x4   ");

  sensors.begin();
  sensors.setResolution(9);
  sensors.setWaitForConversion(false);
  sensors.requestTemperatures();

  delay(1500);
  lcd.clear();
}

void loop() {
  char k = teclado.getKey();
  if (k) procesarTecla(k);

  unsigned long ahora = millis();
  if (ahora - ultimaMuestra >= Ts_ms) {
    ultimaMuestra = ahora;

    float tempRead = sensors.getTempCByIndex(0);
    if (tempRead > -55.0 && tempRead < 125.0) T_medida = tempRead;
    sensors.requestTemperatures();

    if (pidActivo) calcularPID();
    else errorTemp = SP - T_medida;

    actualizarLCD();
    Serial.printf("T:%.2f SP:%.2f E:%.2f U:%.1f Servo:%d Peltier:%d%%\n",
                  T_medida, SP, errorTemp, salida, anguloServo, peltierPct);
  }
}
