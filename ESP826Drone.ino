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
<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1,user-scalable=no">
<style>body{font-family:sans-serif;background:#13294b;color:#fff;text-align:center;user-select:none;-webkit-user-select:none;margin:8px}
button{font-size:18px;padding:12px;margin:3px;border:0;border-radius:10px}.top{display:flex;gap:6px}.top button{flex:1;font-weight:bold}
.sticks{display:flex;justify-content:space-around;margin:14px 0}
.j{position:relative;width:44vw;height:44vw;max-width:200px;max-height:200px;border-radius:50%;background:#0b1a33;border:3px solid #4a6aa5;touch-action:none}
.j:before,.j:after{content:"";position:absolute;background:#2b4470;left:50%;top:8%;width:2px;height:84%}.j:after{left:8%;top:50%;width:84%;height:2px}
.k{position:absolute;width:36%;height:36%;margin:-18%;border-radius:50%;background:#1f6feb;border:3px solid #fff;box-sizing:border-box;z-index:1;pointer-events:none}
small{display:block;color:#c7d2fe;margin-top:6px}input{width:60px}summary{padding:10px}</style>
<div class=top><button style="background:#d92d20;color:#fff" onclick=stop()>STOP</button><button onclick=arm()>ARM</button></div>
<p id=st>-</p><div>Throttle <b id=tv>0</b></div>
<div class=sticks><div><div class=j id=L><div class=k></div></div><small>Up/down: throttle<br>Left/right: turn</small></div>
<div><div class=j id=R><div class=k></div></div><small>Move<br>forward, back, sideways</small></div></div>
<details><summary>Motor test and tuning</summary><p>Props OFF<br><button onclick=mt(1)>M1</button><button onclick=mt(2)>M2</button><button onclick=mt(3)>M3</button><button onclick=mt(4)>M4</button></p>
<p>P <input type=number id=kp step=0.1 value=1.2> I <input type=number id=ki step=0.1 value=0.8> D <input type=number id=kd step=0.01 value=0.02> <button onclick=tune()>Set</button></p></details>
<script>
let T=0,r=0,p=0,y=0,busy=false;const st=document.getElementById('st'),tv=document.getElementById('tv');
function clamp(v,a,b){return Math.max(a,Math.min(b,v))}
function get(u){const c=new AbortController();setTimeout(()=>c.abort(),400);return fetch(u,{signal:c.signal}).then(r=>r.text())}
function knob(el,x,up){el.firstChild.style.left=(50+x*32)+'%';el.firstChild.style.top=(50-up*32)+'%'}
function stick(el,isL){let id=null,sx,sy,t0;
function move(e){if(e.pointerId!==id)return;const h=el.clientWidth*0.32;let x=clamp((e.clientX-sx)/h,-1,1),up=clamp((sy-e.clientY)/h,-1,1);
if(isL){if(Math.abs(x)<0.25)x=0;y=Math.round(-x*60);T=Math.round(clamp(t0+(sy-e.clientY)/(h*2)*800,0,800));tv.textContent=T;knob(el,x,T/400-1)}
else{if(Math.abs(x)<0.1)x=0;if(Math.abs(up)<0.1)up=0;r=Math.round(x*12);p=Math.round(up*12);knob(el,x,up)}}
el.onpointerdown=e=>{if(id!==null)return;id=e.pointerId;el.setPointerCapture(id);const b=el.getBoundingClientRect();
if(isL){sx=e.clientX;sy=e.clientY;t0=T}else{sx=b.left+b.width/2;sy=b.top+b.height/2;move(e)}};
el.onpointermove=move;
el.onpointerup=el.onpointercancel=el.onlostpointercapture=e=>{if(e.pointerId!==id)return;id=null;
if(isL){y=0;knob(el,0,T/400-1)}else{r=p=0;knob(el,0,0)}}}
function zero(){T=0;tv.textContent=0;knob(L,0,-1)}
stick(L,true);stick(R,false);zero();knob(R,0,0);
function stop(){zero();get('/stop')}
function arm(){zero();get('/arm').then(x=>st.textContent=x)}
function mt(n){get('/test?m='+n).then(x=>st.textContent=x)}
function tune(){get('/tune?p='+kp.value+'&i='+ki.value+'&d='+kd.value).then(x=>st.textContent=x)}
document.onvisibilitychange=()=>{if(document.hidden)stop()};
setInterval(()=>{if(busy)return;busy=true;get(`/c?t=${T}&r=${r}&p=${p}&y=${y}`)
.then(x=>{st.textContent=x;if(x.startsWith('DISARMED'))zero()}).catch(()=>st.textContent='NO LINK').finally(()=>busy=false)},100);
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
