// Two-stick joystick remote for the hexapod (ESP32-C3 Super Mini)
//
// Wiring (both sticks powered from 3.3V, NOT 5V; share 3.3 and G on the breadboard rails):
//   stick 1:  VRx -> GPIO 0   VRy -> GPIO 1   SW -> GPIO 5
//   stick 2:  VRx -> GPIO 3   VRy -> GPIO 4   SW -> GPIO 6
//
// Controls:
//   stick 1 up/down    = forward / back
//   stick 1 left/right = walk sideways (strafe)
//   stick 2 up/down    = tilt the body (forward = nose down)
//   stick 2 left/right = lean the body left / right ... or TWIST the body (feet stay planted)
//   press stick 2 button = switch stick 2 left/right between LEAN and TWIST
//   click stick 1 button = switch stick 1 between WALK and ROTATE
//        ROTATE: stick 1 left/right spins the whole bot in place (left = counterclockwise, right = clockwise)
//   hold stick 1 button  = emergency stop (hold about half a second)
//   speed knob (GPIO 2)  = turn clockwise to step faster
//
// Keep both sticks untouched while the remote boots, it measures their centers then.

#include <WiFi.h>
#include <esp_now.h>

// Stick 1 on this remote: GPIO 0 is the UP/DOWN axis and GPIO 1 is the LEFT/RIGHT axis (so S1_X/S1_Y are swapped on purpose)
#define S1_X   1
#define S1_Y   0
#define S1_BTN 5
#define S2_X   3
#define S2_Y   4
#define S2_BTN 6
#define POT_PIN 2          // speed knob: outer pins to 3.3V and GND, middle pin here
#define USE_POT true      // set false if the knob isn't wired yet
#define INVERT_POT false  // flip if turning clockwise makes it slower

#define INVERT_FWD    false  // flip if up drives backward
#define INVERT_STRAFE false  // flip if right strafes left
#define INVERT_ROLL   false  // flip if pushing right leans the body left
#define INVERT_PITCH  false  // flip if pushing up tilts the nose up
#define INVERT_YAW    false  // flip if right twists the body left
#define DEADZONE 0.15      // ignore small stick wobble
#define EXPO     0.5       // 0 = linear, 1 = very soft near the center (fine control for slow walking)
#define SNAP     0.25      // push one axis hard and the other one below this = snap to a clean straight line
#define SMOOTH   0.5       // 0..1, how much of the new reading is used each time (lower = smoother, slower)
#define REMOTE_KEY 0xA6    // must match the hexapod sketch
#define SEND_MS 30

uint8_t broadcastAddr[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};   // no MAC needed

struct __attribute__((packed)) Packet {
  uint8_t key;
  int8_t  f;
  int8_t  s;
  int8_t  roll;
  int8_t  pitch;
  int8_t  yaw;
  uint8_t stop;
  int8_t  rot;     // spin the whole bot in place (stick 1 rotate mode)
  uint8_t spd;     // speed knob 0..100, 255 = no knob
};

int c1x = 2048, c1y = 2048, c2x = 2048, c2y = 2048;
float sF = 0, sS = 0, sRoll = 0, sPitch = 0, sYaw = 0;
bool twistMode = false;            // false: stick 2 left/right leans, true: it twists
bool lastB2 = HIGH;
unsigned long lastB2Time = 0;   // smoothed stick values
unsigned long lastSend = 0, lastPrint = 0;
bool rotateMode = false;           // false: stick 1 walks, true: stick 1 left/right spins the bot
bool lastB1 = HIGH;
unsigned long b1Down = 0;
float sRot = 0;
float sPot = -1;
#define HOLD_MS 500                // hold the stick 1 button this long = emergency stop; a shorter click = switch mode

int readAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < 32; i++) { sum += analogRead(pin); delay(2); }
  return sum / 32;
}

// returns -1..1 with a dead zone in the middle
float readAxis(int pin, int center) {
  int raw = analogRead(pin);
  float v = (raw >= center) ? (float)(raw - center) / (4095 - center)
                            : (float)(raw - center) / center;
  v = constrain(v, -1.0, 1.0);
  if (fabs(v) < DEADZONE) return 0;
  return (v > 0) ? (v - DEADZONE) / (1.0 - DEADZONE) : (v + DEADZONE) / (1.0 - DEADZONE);
}

// soft near the center, full at the edge
float expoCurve(float v) {
  float a = fabs(v);
  float o = EXPO * a * a * a + (1.0 - EXPO) * a;
  return (v < 0) ? -o : o;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(S1_BTN, INPUT_PULLUP);
  pinMode(S2_BTN, INPUT_PULLUP);
  analogReadResolution(12);

  c1x = readAvg(S1_X);
  c1y = readAvg(S1_Y);
  c2x = readAvg(S2_X);
  c2y = readAvg(S2_Y);
  Serial.print("centers: s1x="); Serial.print(c1x);
  Serial.print(" s1y="); Serial.print(c1y);
  Serial.print(" s2x="); Serial.println(c2x);

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init failed"); return; }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastAddr, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  Serial.println("Remote ready.");
}

void loop() {
  if (millis() - lastSend < SEND_MS) return;
  lastSend = millis();

  float fwd    = readAxis(S1_Y, c1y);
  float strafe = readAxis(S1_X, c1x);
  float roll   = readAxis(S2_X, c2x);
  float pitch  = readAxis(S2_Y, c2y);
  if (INVERT_FWD)    fwd    = -fwd;
  if (INVERT_STRAFE) strafe = -strafe;
  if (INVERT_ROLL)   roll   = -roll;
  if (INVERT_PITCH)  pitch  = -pitch;

  // stick 2 button toggles lean / twist
  bool b2 = digitalRead(S2_BTN);
  if (b2 == LOW && lastB2 == HIGH && millis() - lastB2Time > 250) {
    lastB2Time = millis();
    twistMode = !twistMode;
    Serial.println(twistMode ? "mode: TWIST" : "mode: LEAN");
  }
  lastB2 = b2;
  float yaw = 0;
  if (twistMode) { yaw = INVERT_YAW ? -roll : roll; roll = 0; }

  fwd = expoCurve(fwd); strafe = expoCurve(strafe); roll = expoCurve(roll); pitch = expoCurve(pitch); yaw = expoCurve(yaw);

  // rotate mode: stick 1 left/right becomes spin, walking is off
  float rot = 0;
  if (rotateMode) { rot = strafe; fwd = 0; strafe = 0; }

  // clean directions: pushing mostly forward gives a dead-straight walk, mostly sideways a dead-straight strafe
  if (fabs(fwd) > 0.6 && fabs(strafe) < SNAP) strafe = 0;
  if (fabs(strafe) > 0.6 && fabs(fwd) < SNAP) fwd = 0;

  // smooth out jitter in the readings
  sF += SMOOTH * (fwd - sF);
  sS += SMOOTH * (strafe - sS);
  sRoll  += SMOOTH * (roll - sRoll);
  sPitch += SMOOTH * (pitch - sPitch);
  sYaw   += SMOOTH * (yaw - sYaw);
  sRot   += SMOOTH * (rot - sRot);
  if (fabs(sRot) < 0.02) sRot = 0;
  if (fabs(sF) < 0.02) sF = 0;
  if (fabs(sS) < 0.02) sS = 0;
  if (fabs(sRoll) < 0.02) sRoll = 0;
  if (fabs(sPitch) < 0.02) sPitch = 0;
  if (fabs(sYaw) < 0.02) sYaw = 0;
  fwd = sF; strafe = sS; roll = sRoll; pitch = sPitch; yaw = sYaw;

  Packet p;
  p.key  = REMOTE_KEY;
  p.f    = (int8_t)round(constrain(fwd,  -1.0, 1.0) * 100);
  p.s    = (int8_t)round(constrain(strafe, -1.0, 1.0) * 100);
  p.roll  = (int8_t)round(constrain(roll,  -1.0, 1.0) * 100);
  p.pitch = (int8_t)round(constrain(pitch, -1.0, 1.0) * 100);
  p.yaw   = (int8_t)round(constrain(yaw,   -1.0, 1.0) * 100);
  bool b1 = digitalRead(S1_BTN);
  if (b1 == LOW && lastB1 == HIGH) b1Down = millis();
  if (b1 == HIGH && lastB1 == LOW) {
    unsigned long held = millis() - b1Down;
    if (held > 40 && held < HOLD_MS) { rotateMode = !rotateMode; Serial.println(rotateMode ? "stick 1: ROTATE" : "stick 1: WALK"); }
  }
  lastB1 = b1;
  p.stop = (b1 == LOW && millis() - b1Down >= HOLD_MS) ? 1 : 0;
  p.rot  = (int8_t)round(constrain(sRot, -1.0, 1.0) * 100);
  if (USE_POT) {
    float pv = analogRead(POT_PIN) / 4095.0;
    if (INVERT_POT) pv = 1.0 - pv;
    sPot = (sPot < 0) ? pv : sPot + 0.15 * (pv - sPot);      // smooth so the speed doesn't jitter
    p.spd = (uint8_t)round(constrain(sPot, 0.0, 1.0) * 100);
  } else p.spd = 255;
  esp_now_send(broadcastAddr, (uint8_t *)&p, sizeof(p));

  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.print("f="); Serial.print(p.f);
    Serial.print(" s="); Serial.print(p.s);
    Serial.print(" roll="); Serial.print(p.roll);
    Serial.print(" pitch="); Serial.print(p.pitch);
    Serial.print(" yaw="); Serial.print(p.yaw);
    Serial.print(" rot="); Serial.print(p.rot);
    Serial.print(" spd="); Serial.print(p.spd);
    Serial.print(" stop="); Serial.println(p.stop);
  }
}
