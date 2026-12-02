/*
  Controlador PID de temperatura - ESP32
  - Sensor: DS18B20
  - Calentamiento: foco 100W con dimmer accionado por servo
  - Enfriamiento: celda Peltier (PWM hacia MOSFET/puente H)
  - HMI: pagina web servida por la ESP32 (punto de acceso WiFi)

  Conexion: WiFi "ESP32_PID" / clave "12345678"  ->  http://192.168.4.1
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LiquidCrystal.h>
#include <ESP32Servo.h>

// ---------- WiFi (modo punto de acceso) ----------
const char* AP_SSID = "ESP32_PID";
const char* AP_PASS = "12345678";   // minimo 8 caracteres
WebServer server(80);

// ---------- DS18B20 ----------
#define DS18B20_PIN 4
OneWire oneWire(DS18B20_PIN);
DallasTemperature sensors(&oneWire);

// ---------- LCD paralelo (opcional) ----------
LiquidCrystal lcd(13, 14, 27, 26, 25, 33);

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
void actualizarLCD() {
  char l0[17], l1[17];
  snprintf(l0, sizeof(l0), "T:%4.1fC SP:%4.1f", T_medida, SP);
  snprintf(l1, sizeof(l1), "E:%5.1f U:%4d%%  ", errorTemp, (int)salida);
  lcd.setCursor(0, 0); lcd.print(l0);
  lcd.setCursor(0, 1); lcd.print(l1);
}

// ---------- Pagina web (HMI) ----------
const char PAGINA[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>PID Temperatura</title>
<style>
 body{font-family:system-ui,sans-serif;margin:0;padding:10px;background:#111;color:#eee}
 h2{margin:4px 0 10px;text-align:center}
 .grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
 .card{background:#222;border-radius:10px;padding:8px;text-align:center}
 .card b{display:block;font-size:1.6em}
 .card span{font-size:.8em;color:#aaa}
 canvas{width:100%;height:230px;background:#1a1a1a;border-radius:10px;margin:8px 0}
 .form{background:#222;border-radius:10px;padding:10px}
 label{display:block;font-size:.85em;margin-top:6px}
 input{width:100%;box-sizing:border-box;padding:8px;border-radius:6px;border:0;font-size:1em}
 button{width:100%;padding:12px;margin-top:10px;border:0;border-radius:8px;font-size:1em;color:#fff}
 #ap{background:#2e7d32} #run{background:#1565c0}
 .leg{font-size:.8em;text-align:center}
</style></head><body>
<h2>Controlador PID de temperatura</h2>
<div class="grid">
 <div class="card"><span>VP (°C)</span><b id="vp" style="color:#ff7043">--</b></div>
 <div class="card"><span>SP (°C)</span><b id="sp" style="color:#66bb6a">--</b></div>
 <div class="card"><span>Error (°C)</span><b id="er">--</b></div>
 <div class="card"><span>Salida (%)</span><b id="u">--</b><span id="modo"></span></div>
</div>
<canvas id="g" width="600" height="300"></canvas>
<div class="leg"><span style="color:#ff7043">&#9632; VP</span> &nbsp; <span style="color:#66bb6a">&#9632; SP</span> &nbsp; <span style="color:#42a5f5">&#9632; Salida</span></div>

<div class="form">
 <label>Setpoint SP (°C)</label><input id="isp" type="number" step="0.1">
 <label>Kp</label><input id="ikp" type="number" step="0.01">
 <label>Ki</label><input id="iki" type="number" step="0.001">
 <label>Kd</label><input id="ikd" type="number" step="0.01">
 <button id="ap" onclick="aplicar()">Aplicar cambios</button>
 <button id="run" onclick="toggleRun()">PID: --</button>
</div>

<script>
let hist=[], MAXP=300, activo=true, llenado=false;
const $=id=>document.getElementById(id);

async function leer(){
  try{
    const r=await fetch('/data'); const d=await r.json();
    $('vp').textContent=d.t.toFixed(1);
    $('sp').textContent=d.sp.toFixed(1);
    $('er').textContent=d.e.toFixed(1);
    $('u').textContent=d.u.toFixed(0);
    $('modo').textContent= d.u>0?'Calentando':(d.u<0?'Enfriando':'Reposo');
    activo=d.run;
    $('run').textContent='PID: '+(d.run?'ACTIVO (tocar para detener)':'DETENIDO (tocar para iniciar)');
    if(!llenado){ $('isp').value=d.sp; $('ikp').value=d.kp; $('iki').value=d.ki; $('ikd').value=d.kd; llenado=true; }
    hist.push(d); if(hist.length>MAXP) hist.shift();
    dibujar();
  }catch(e){}
}

function dibujar(){
  const c=$('g'), x=c.getContext('2d'), W=c.width, H=c.height;
  x.clearRect(0,0,W,H);
  if(hist.length<2) return;
  let vals=[]; hist.forEach(h=>{vals.push(h.t,h.sp)});
  let mn=Math.min(...vals)-2, mx=Math.max(...vals)+2;
  const Y=v=>H-30-(v-mn)/(mx-mn)*(H-45);
  const Xp=i=>40+i/(MAXP-1)*(W-50);
  x.strokeStyle='#333'; x.fillStyle='#999'; x.font='12px sans-serif';
  for(let k=0;k<=4;k++){
    let v=mn+(mx-mn)*k/4, y=Y(v);
    x.beginPath(); x.moveTo(40,y); x.lineTo(W-5,y); x.stroke();
    x.fillText(v.toFixed(0),5,y+4);
  }
  const linea=(f,col)=>{x.strokeStyle=col;x.lineWidth=2;x.beginPath();
    hist.forEach((h,i)=>{const px=Xp(i),py=f(h); i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke();};
  linea(h=>H-30-((h.u+100)/200)*(H-45),'#42a5f5');
  linea(h=>Y(h.sp),'#66bb6a');
  linea(h=>Y(h.t),'#ff7043');
}

async function aplicar(){
  const q=`sp=${$('isp').value}&kp=${$('ikp').value}&ki=${$('iki').value}&kd=${$('ikd').value}`;
  await fetch('/set?'+q);
}
async function toggleRun(){ await fetch('/run?on='+(activo?0:1)); }

setInterval(leer,1000); leer();
</script></body></html>
)rawliteral";

// ---------- Rutas del servidor ----------
void handleRoot() { server.send_P(200, "text/html", PAGINA); }

void handleData() {
  char buf[200];
  snprintf(buf, sizeof(buf),
    "{\"t\":%.2f,\"sp\":%.2f,\"e\":%.2f,\"u\":%.1f,\"kp\":%.3f,\"ki\":%.4f,\"kd\":%.3f,\"run\":%s}",
    T_medida, SP, errorTemp, salida, Kp, Ki, Kd, pidActivo ? "true" : "false");
  server.send(200, "application/json", buf);
}

void handleSet() {
  if (server.hasArg("sp")) {
    float v = server.arg("sp").toFloat();
    if (v >= 0 && v <= 100) SP = v;
  }
  if (server.hasArg("kp")) {
    float v = server.arg("kp").toFloat();
    if (v >= 0 && v <= 100) Kp = v;
  }
  if (server.hasArg("ki")) {
    float v = server.arg("ki").toFloat();
    if (v >= 0 && v <= 10) { Ki = v; integral = 0; }
  }
  if (server.hasArg("kd")) {
    float v = server.arg("kd").toFloat();
    if (v >= 0 && v <= 100) Kd = v;
  }
  server.send(200, "text/plain", "OK");
}

void handleRun() {
  if (server.hasArg("on")) {
    pidActivo = server.arg("on").toInt() == 1;
    if (!pidActivo) detenerSalidas();
    else { integral = 0; primeraMuestra = true; }
  }
  server.send(200, "text/plain", "OK");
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
  lcd.setCursor(0, 1); lcd.print(" 192.168.4.1    ");

  sensors.begin();
  sensors.setResolution(9);
  sensors.setWaitForConversion(false);
  sensors.requestTemperatures();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("IP: "); Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/set", handleSet);
  server.on("/run", handleRun);
  server.begin();

  delay(1500);
  lcd.clear();
}

void loop() {
  server.handleClient();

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