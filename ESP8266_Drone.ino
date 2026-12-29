// ESP8266 WiFi quadcopter (NodeMCU / Wemos D1 mini + MPU6050 + 4 brushed motors)
// NOT flight tested. Do all first tests with PROPELLERS OFF.
// WiFi: ESP-DRONE   Password: 12345678   Open http://192.168.4.1
// Sensor mounting: MPU6050 flat, X arrow to the FRONT, Z up.

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <Wire.h>

// Motors: M1 front right (CW), M2 front left (CCW), M3 rear left (CW), M4 rear right (CCW)
const uint8_t MOTOR[4] = {D5, D6, D7, D8};
const int PWM_MAX = 1023;
const int THROTTLE_MAX = 800;          // leaves headroom for corrections
const uint8_t MPU = 0x68;

// Tuning (can also be changed from the web page, not saved after power off)
float angleP = 4.0;                    // wanted deg/s per degree of tilt error
float Kp = 1.2, Ki = 0.8, Kd = 0.02;   // roll and pitch rate PID
float yawP = 2.0;

ESP8266WebServer server(80);
bool armed = false, sensorOK = false;
int throttle = 0;
float cmdRoll = 0, cmdPitch = 0, cmdYaw = 0;        // degrees, degrees, deg/s
float roll = 0, pitch = 0;                          // + = right side down, nose down
float gxOff = 0, gyOff = 0, gzOff = 0, rollOff = 0, pitchOff = 0;
float iRoll = 0, iPitch = 0, lastGx = 0, lastGy = 0;
unsigned long lastCmd = 0, lastLoop = 0, testUntil = 0;

const char PAGE[] PROGMEM = R"HTML(
<!doctype html><meta name=viewport content="width=device-width,user-scalable=0">
<style>body{background:#123;color:#fff;font:16px sans-serif;text-align:center;user-select:none}button{font-size:17px;height:48px;margin:4px;border:0;border-radius:12px;background:#346;color:#fff}.a{width:45%}p{color:#9ab}#v{font-size:28px;color:#fff}#s{background:#234;border-radius:12px;padding:10px}div{display:flex;justify-content:space-around}i{display:block;width:min(43vw,185px);height:min(43vw,185px);border-radius:50%;background:#234;border:2px solid #47a;position:relative;touch-action:none}b{position:absolute;width:36%;height:36%;border-radius:50%;background:#38f;left:32%;top:32%}</style>
<button class=a style=background:#e33 onclick=stop()>STOP</button><button class=a style=background:#193 onclick=arm()>ARM</button><p id=s><p id=v><div><span><i id=L><b></b></i>Throttle, turn</span><span><i id=R><b></b></i>Move</span></div><p>Motor test, props off<br>
<script>
var T,A,D=0,r=0,p=0,y=0,w=0,M=Math
function C(v){return M.max(-1,M.min(1,v))}
function K(e,x,u){e=e.firstChild.style;e.left=32+x*32+'%';e.top=32-u*32+'%'}
function Z(){D++;T=0;v.textContent='0%';K(L,0,-1)}
function J(e,l){var id,a,c,t,d
function m(g){if(g.pointerId!==id||l&&d!=D)return
var h=e.clientWidth/3,x=C((g.clientX-a)/h),u=C((c-g.clientY)/h)
if(M.abs(x)<(l?.25:.1))x=0
if(l){y=M.round(-60*x);T=M.round(M.max(0,M.min(800,t+800*(c-g.clientY)/e.clientWidth/1.4)));v.textContent=M.round(T/8)+'%';K(e,x,T/400-1)}else{r=M.round(12*x);p=M.round(12*u);K(e,x,u)}}
e.onpointerdown=g=>{if(id!=null)return;id=g.pointerId;e.setPointerCapture(id);var q=e.getBoundingClientRect()
a=l?g.clientX:q.x+q.width/2;c=l?g.clientY:q.y+q.height/2;t=T;d=D;m(g)}
e.onpointermove=m
e.onlostpointercapture=g=>{if(g.pointerId!==id)return;id=null;if(l){y=0;K(e,0,T/400-1)}else{r=p=0;K(e,0,0)}}}
J(L,1);J(R);Z()
function G(u){var c=new AbortController;setTimeout(()=>c.abort(),400);return fetch(u,{signal:c.signal}).then(x=>x.text())}
function S(x){s.textContent=x}
function stop(){Z();G('/stop')}
function arm(){Z();G('/arm').then(S)}
for(let n=1;n<5;n++){let o=document.createElement('button');o.textContent='M'+n;o.onclick=()=>{G('/test?m='+n).then(S)};document.body.append(o)}
document.onvisibilitychange=()=>{if(document.hidden)stop()}
setInterval(()=>{if(w)return;w=1;G('/c?t='+T+'&r='+r+'&p='+p+'&y='+y).then(x=>{S(x);var n=x[0]=="A";if(A&&!n)Z();A=n}).catch(()=>S('NO LINK')).finally(()=>w=0)},100)
</script>
)HTML";

void motorsOff() { for (int i = 0; i < 4; i++) analogWrite(MOTOR[i], 0); }

void disarm() { armed = false; throttle = 0; iRoll = iPitch = 0; testUntil = 0; motorsOff(); }

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

int16_t read16() { uint8_t h = Wire.read(); uint8_t l = Wire.read(); return (int16_t)((h << 8) | l); }

// a[] in g, g[] in deg/s
bool mpuRead(float a[3], float g[3]) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 3; i++) a[i] = read16() / 8192.0f;
  read16();                                   // temperature
  for (int i = 0; i < 3; i++) g[i] = read16() / 65.5f;
  return true;
}

float accRoll(const float a[3])  { return atan2f(a[1], a[2]) * RAD_TO_DEG; }
float accPitch(const float a[3]) { return atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD_TO_DEG; }

// Keep the drone still and level while this runs
bool calibrate() {
  float a[3], g[3], sx = 0, sy = 0, sz = 0, sr = 0, sp = 0;
  const int N = 1000;
  for (int i = 0; i < N; i++) {
    if (!mpuRead(a, g)) return false;
    sx += g[0]; sy += g[1]; sz += g[2]; sr += accRoll(a); sp += accPitch(a);
    delay(2);
  }
  gxOff = sx / N; gyOff = sy / N; gzOff = sz / N; rollOff = sr / N; pitchOff = sp / N;
  return true;
}

void handleCommand() {
  lastCmd = millis();
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 300) {          // show phone input on the Serial Monitor
    lastPrint = millis();
    Serial.println("INPUT throttle=" + server.arg("t") + " turn=" + server.arg("y") +
                   " pitch=" + server.arg("p") + " roll=" + server.arg("r") +
                   (armed ? "  ARMED" : "  DISARMED"));
  }
  if (armed) {
    throttle = constrain(server.arg("t").toInt(), 0, THROTTLE_MAX);
    cmdRoll  = constrain(server.arg("r").toFloat(), -15.0f, 15.0f);
    cmdPitch = constrain(server.arg("p").toFloat(), -15.0f, 15.0f);
    cmdYaw   = constrain(server.arg("y").toFloat(), -90.0f, 90.0f);
  }
  server.send(200, "text/plain", String(armed ? "ARMED" : "DISARMED") + (sensorOK ? "" : " SENSOR FAIL") +
              "  roll " + String(roll, 0) + "  pitch " + String(pitch, 0));
}

void handleArm() {
  if (sensorOK && fabsf(roll) < 10 && fabsf(pitch) < 10) {
    armed = true; throttle = 0; cmdRoll = cmdPitch = cmdYaw = 0; iRoll = iPitch = 0; lastCmd = millis(); testUntil = 0;
    server.send(200, "text/plain", "ARMED");
  } else server.send(200, "text/plain", "DISARMED: check sensor / put drone level");
}

void handleTest() {
  int m = server.arg("m").toInt();
  if (armed || m < 1 || m > 4) { server.send(200, "text/plain", "Press STOP first"); return; }
  motorsOff();
  analogWrite(MOTOR[m - 1], 250);
  testUntil = millis() + 1000;
  server.send(200, "text/plain", "Testing M" + String(m));
}

void handleTune() {
  if (armed) { server.send(200, "text/plain", "Press STOP first"); return; }
  Kp = constrain(server.arg("p").toFloat(), 0.0f, 5.0f);
  Ki = constrain(server.arg("i").toFloat(), 0.0f, 5.0f);
  Kd = constrain(server.arg("d").toFloat(), 0.0f, 0.2f);
  server.send(200, "text/plain", "PID set");
}

void setup() {
  for (int i = 0; i < 4; i++) { pinMode(MOTOR[i], OUTPUT); digitalWrite(MOTOR[i], LOW); }
  analogWriteRange(PWM_MAX);
  analogWriteFreq(1000);
  motorsOff();
  Serial.begin(115200);

  Wire.begin(D2, D1);            // SDA, SCL
  Wire.setClock(400000);
  delay(200);
  sensorOK = mpuWrite(0x6B, 0x00) && mpuWrite(0x1A, 0x03) &&   // wake, 42 Hz filter
             mpuWrite(0x1B, 0x08) && mpuWrite(0x1C, 0x08);     // 500 deg/s, 4 g
  delay(100);
  if (sensorOK) sensorOK = calibrate();
  Serial.println(sensorOK ? "MPU6050 OK" : "MPU6050 FAIL: check wiring");

  WiFi.mode(WIFI_AP);
  WiFi.softAP("ESP-DRONE", "12345678");
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/c", handleCommand);
  server.on("/arm", handleArm);
  server.on("/stop", []() { disarm(); server.send(200, "text/plain", "DISARMED"); });
  server.on("/test", handleTest);
  server.on("/tune", handleTune);
  server.begin();
  lastLoop = micros();
}

void loop() {
  server.handleClient();

  if (testUntil && (long)(millis() - testUntil) >= 0) { testUntil = 0; motorsOff(); }
  if (armed && millis() - lastCmd > 600) disarm();          // phone link lost

  unsigned long now = micros();
  if (now - lastLoop < 4000) return;                        // about 250 Hz
  float dt = (now - lastLoop) * 1e-6f;
  lastLoop = now;
  if (dt > 0.02f) dt = 0.02f;

  float a[3], g[3];
  if (!sensorOK || !mpuRead(a, g)) { sensorOK = false; disarm(); return; }
  float gx = g[0] - gxOff, gy = g[1] - gyOff, gz = g[2] - gzOff;

  // Complementary filter
  roll  = 0.996f * (roll + gx * dt)  + 0.004f * (accRoll(a) - rollOff);
  pitch = 0.996f * (pitch + gy * dt) + 0.004f * (accPitch(a) - pitchOff);

  if (!armed) return;
  if (fabsf(roll) > 60 || fabsf(pitch) > 60) { disarm(); return; }   // tipped over
  if (throttle < 60) { iRoll = iPitch = 0; lastGx = gx; lastGy = gy; motorsOff(); return; }

  float errR = angleP * (cmdRoll - roll) - gx;
  float errP = angleP * (cmdPitch - pitch) - gy;
  iRoll  = constrain(iRoll + Ki * errR * dt, -100.0f, 100.0f);
  iPitch = constrain(iPitch + Ki * errP * dt, -100.0f, 100.0f);
  float R = Kp * errR + iRoll  - Kd * (gx - lastGx) / dt;
  float P = Kp * errP + iPitch - Kd * (gy - lastGy) / dt;
  float Y = yawP * (cmdYaw - gz);
  lastGx = gx; lastGy = gy;

  float m[4] = { throttle - R - P + Y,     // M1 front right
                 throttle + R - P - Y,     // M2 front left
                 throttle + R + P + Y,     // M3 rear left
                 throttle - R + P - Y };   // M4 rear right
  for (int i = 0; i < 4; i++) analogWrite(MOTOR[i], constrain((int)m[i], 0, PWM_MAX));
}
