#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <WiFi.h>
#include <esp_now.h>

Adafruit_PWMServoDriver pwmA = Adafruit_PWMServoDriver(0x40); // legs 1-3
Adafruit_PWMServoDriver pwmB = Adafruit_PWMServoDriver(0x41); // legs 4-6

#define PWM_FREQ_HZ 50
#define DEFAULT_MIN_US 800
#define DEFAULT_MAX_US 2200
#define LIMIT_LOW_US   400
#define LIMIT_HIGH_US  2600
#define GAIT_STEPS     24      // sets the length of a half-cycle: halfCycle = stepMs * GAIT_STEPS (ms)
#define UPDATE_MS      10      // legs are re-aimed every 10 ms (100 times a second)

#define REMOTE_KEY 0xA6            // must match the remote sketch
#define REMOTE_TIMEOUT_MS 600      // stop if the phone goes quiet this long
#define BUTTON_PIN 9               // BOOT button on the Super Mini

int servoMinUs[7][3] = {
  {0, 0, 0},
  {DEFAULT_MIN_US, DEFAULT_MIN_US, DEFAULT_MIN_US},
  {DEFAULT_MIN_US, DEFAULT_MIN_US, DEFAULT_MIN_US},
  {DEFAULT_MIN_US, DEFAULT_MIN_US, DEFAULT_MIN_US},
  {DEFAULT_MIN_US, DEFAULT_MIN_US, DEFAULT_MIN_US},
  {DEFAULT_MIN_US, DEFAULT_MIN_US, DEFAULT_MIN_US},
  {DEFAULT_MIN_US, DEFAULT_MIN_US, DEFAULT_MIN_US}
};
int servoMaxUs[7][3] = {
  {0, 0, 0},
  {DEFAULT_MAX_US, DEFAULT_MAX_US, DEFAULT_MAX_US},
  {DEFAULT_MAX_US, DEFAULT_MAX_US, DEFAULT_MAX_US},
  {DEFAULT_MAX_US, DEFAULT_MAX_US, DEFAULT_MAX_US},
  {DEFAULT_MAX_US, DEFAULT_MAX_US, DEFAULT_MAX_US},
  {DEFAULT_MAX_US, DEFAULT_MAX_US, DEFAULT_MAX_US},
  {DEFAULT_MAX_US, DEFAULT_MAX_US, DEFAULT_MAX_US}
};

// Legs 4-6 are mounted as a mirror image, so their angles are flipped for you.
bool invertServo[7][3] = {
  {false, false, false},
  {false, false, false},   // leg 1
  {false, false, false},   // leg 2
  {false, false, false},   // leg 3
  {true,  true,  true},    // leg 4
  {true,  true,  true},    // leg 5
  {true,  true,  true}     // leg 6
};

// Standing pose (all legs identical): {coxa, femur, tibia}. With the new 135.6 mm tibia and the horns as seated
// (at 90/90/90 the femur is ~30 deg above level and the tibia hangs ~vertical), femur 70 / tibia 60 puts the foot at
// reachX 84 out and standDown 125 down: femur ~10 deg above level, tibia vertical. Re-measure and tell me if it looks different.
int standAngle[7][3] = {
  {0, 0, 0},
  {90, 70, 60},   // leg 1
  {90, 70, 60},   // leg 2
  {90, 70, 60},   // leg 3
  {90, 70, 60},   // leg 4
  {90, 70, 60},   // leg 5
  {90, 70, 60}    // leg 6
};

int curAngle[7][3];
int lastCount[7][3];   // last PWM count sent, so we only write when it changes (less jitter)

// ---- leg geometry (mm) ----
const float L1 = 24.0;   // coxa axis -> femur axis (horizontal)
const float L2 = 60.0;   // femur axis -> tibia axis
const float L3 = 135.6;  // tibia axis -> foot tip (new long tibia; the old one was 83)

// ---- gait settings (change live with commands when USB is connected) ----
float reachX   = 84.0;  // foot distance out from the coxa axis at stand (mm): 24 (coxa) + 60 (femur held level)
float standDown = 125.0; // foot height below the femur axis at stand (mm): must match the physical pose of the standAngle table
float stepMm   = 60.0;  // most the foot may travel, +/- mm from center (the planner shortens it to what the legs can reach)
float liftMm   = 45.0;  // how high a swinging foot lifts (mm), from the IK
float femurLift = 35.0; // EXTRA femur angle (degrees) while a foot is lifted: the exaggerated leg raise. "femurlift<deg>"
float tibiaHold = 0.55; // how much the tibia counter-rotates as the femur raises. 1 or -1 keeps it pointing down
                        // (whichever sign matches your servos; if the foot kicks OUT, use the other sign). 0 = off. "tibiahold<x>"
float tibiaPoint = 0.0; // extra tibia angle (degrees) while a foot is lifted, so the foot hangs/points down.
                        // 0 at touchdown. Try +15, or -15 if that makes it worse. "tibiapoint<deg>"
float airHold  = 0.08;  // extra air time for legs that move mostly in/out (the diagonal legs): keeps the foot up longer before it comes down. "airhold<0-0.08>"
float tibiaBoost = 10.0; // extra tibia angle (deg) while those in/out legs are lifted. Try +10 or -10 and see which way helps. "tibiaboost<deg>"
// Speed knob on the remote: knob fully counterclockwise = SLOW_MS, fully clockwise = FAST_MS (ms per step, smaller = faster)
#define KNOB_SLOW_MS 60
#define KNOB_FAST_MS 15
int   stepMs   = 40;    // gait speed: half-cycle = stepMs * 24 ms (bigger = slower)
int   femurDir = -1;    // flip with "femurflip" if the body goes the wrong way
int   tibiaDir = -1;    // flip with "tibiaflip" if the foot goes the wrong way
int   coxaSign[7] = {0, 1, 1, 1, 1, 1, 1};   // flip one leg with "coxaflip<leg>"
// Body layout: six legs radiate from the center like a hexagon, 60 degrees apart.
// The middle legs (2 and 5) point straight out sideways. The front legs (1, 4) point
// LEG_YAW_DEG forward of sideways, the rear legs (3, 6) point LEG_YAW_DEG backward.
// Legs 1-3 are the robot's left side (swap with "turnflip"), 1 and 4 are the front pair.
const float LEG_MOUNT_R = 80.0;    // coxa axis distance from body center (mm), only the proportion matters
float LEG_YAW_DEG = 60.0;          // front/rear legs point this far forward/back of straight sideways. "legyaw<deg>"
bool  swapSides  = false;          // "turnflip": legs 1-3 are the right side instead of the left
float leftGain   = 1.0;           // "lgain 0.9": scale the left legs' steps (legs 1-3)
float rightGain  = 1.0;           // "rgain 1.1": scale the right legs' steps (legs 4-6)
bool  frontFlip  = false;          // "frontflip": legs 3 and 6 are the front pair instead of 1 and 4
float ampFwd[7] = {0,0,0,0,0,0,0}; // per-leg foot travel along its forward axis, -1..1
float ampOut[7] = {0,0,0,0,0,0,0}; // per-leg foot travel outward (away from the body), -1..1
// Stride planning (so the diagonal legs never run out of room and drag the foot):
float minReach   = 14.0;  // closest a foot may get to the coxa axis (mm). Was a hidden 34. "minreach<mm>"
float coxaMaxDeg = 70.0;  // most the coxa may swing away from straight out (deg). "coxamax<deg>"
float shiftMax   = 22.0;  // most a leg's stride may be shifted ahead/behind its stand spot (mm). "shiftmax<mm>"
float strideScale = 1.0;  // 0..1, how much of "step" fits for the current direction (display only)
float ampCF[7] = {0,0,0,0,0,0,0};  // per-leg stride-centre shift along its forward axis (mm)
float ampCO[7] = {0,0,0,0,0,0,0};  // per-leg stride-centre shift outward (mm)
bool  remoteControlled = false;
unsigned long lastCmd = 0;

// Smooth driving: the stick sets a TARGET, the robot eases toward it.
float tgtF = 0, tgtS = 0, tgtR = 0;     // what the stick asks for (-1..1)
float curF = 0, curS = 0, curR = 0;     // what the legs are actually doing
float rampPerSec = 3.0;                 // how fast cur follows tgt (3 = 0 to full in 1/3 s). "ramp<x>"
float curMag = 0;                       // 0..1, how hard the robot is being driven
unsigned long lastRamp = 0;

// Body tilt (right stick): the body leans by raising/lowering the feet on each side.
float tiltMaxDeg = 25.0;                 // how far a full stick leans the body. "tiltmax<deg>"
float tiltRollTgt = 0, tiltPitchTgt = 0; // what the stick asks for (degrees)
float yawMaxDeg = 30.0;                  // how far a full stick twists the body (feet stay planted). "yawmax<deg>"
float tiltYawTgt = 0, tiltYaw = 0;       // body twist in degrees, + = turn right (clockwise)
float tiltRoll = 0, tiltPitch = 0;       // where the body actually is (degrees); roll + = right side down, pitch + = nose down
unsigned long lastTiltMs = 0, lastTiltUpdate = 0;

float alpha0 = 0, beta0 = 0;   // IK angles at the stand pose (computed in setup)

bool walking = false;
int  gaitPhase = 0;     // 0: group A swings, 1: group B swings
float gaitP = 0;        // 0..1 progress through the current half-cycle (runs on the clock)
bool firstHalf = false; // the very first half-cycle starts from the stand pose
bool stopping = false;  // stick released: finish the stride, then stand
unsigned long lastGaitUs = 0, lastWriteMs = 0;
// Per leg: the stance path is frozen for the whole stride (feet on the ground never get a new target);
// the swing path (foot in the air) is free to steer toward the latest stick input.
float stF[7], stO[7];   // frozen stance direction (scales the stride)
float swF[7], swO[7];   // swing target direction (follows the stick)
float s0F[7], s0O[7];   // where the swing starts (mm), = where the stance ended
// ---- ripple gait (legs lift one at a time, staggered, 4 feet always down) ----
bool  ripple    = false;       // "ripple" / "tripod" / "wave" switch the gait (stand first)
bool  waveGait  = false;       // wave = ripple machinery, but only ONE leg in the air at a time (5 feet always down)
float swingFrac = 1.0 / 3.0;   // fraction of the cycle each leg spends in the air. "swingfrac<0.2-0.33>"
float rippleC   = 0;           // 0..1 position in the full cycle
float rStart[7];               // when in the cycle each leg lifts
bool  rSwing[7];               // is this leg in the air right now
float rQs[7];                  // how far into its stance a leg already was when walking started
float rAF[7], rAO[7], rBF[7], rBO[7];   // frozen stance path start (A) and end (B), mm
// ---- taught swing path ("teach", "foot", "rec", "play") ----
// The path of a lifting foot, from lift-off to touchdown, built from points you record on ONE leg.
// Every leg then plays the same path, split into its own swing / in-out movement.
const int MAX_KF = 12;
int   nK = 5;                         // how many points are recorded
float kfS[MAX_KF] = {-0.750, -0.250, 0.375, 0.800, 0.800};   // ahead (+) / behind (-) of the stand spot, as a fraction of the half-stride (-1..1)
float kfH[MAX_KF] = {45.0, 80.0, 80.0, 45.0, 0.0};          // foot height in mm
bool  customSwing = true;             // "play" turns it on, "playoff" turns it off
int   teachLeg = 0;                   // 0 = not teaching
float teachS = 0, teachH = 0;         // where the taught foot is now (mm ahead of stand spot, mm up)
// ---- single-leg tuning ("trim") ----
float trimX[7]     = {0,0,0,0,0,0,0};   // mm: this foot reaches farther out (+) or closer (-)
float trimY[7]     = {0,0,0,0,0,0,0};   // mm: this foot sits more forward (+) or back (-)
float trimH[7]     = {0,0,0,0,0,0,0};   // mm: this leg reaches farther down (+, lifts the body at this leg) or less (-)
float liftScale[7] = {1,1,1,1,1,1,1};   // multiplies how high this leg lifts
// ---- body bob: the body walks a little lower and rises while the other feet are in the air ----
float bobMm    = 8.0;   // how far the body rises while a foot is in the air (mm). "bob<mm>"
float walkDrop = 0.0;   // how much lower than standing the body walks (mm). Keep it >= bob: your legs are nearly fully stretched when standing. "walkdrop<mm>"
float walkBlend = 0;    // 0..1, eases the body down when walking starts and back up when it stops
// ---- taught path: how much of the lift comes from the femur ----
float femurShare = 0.4; // 0 = the whole lift comes from the foot position (IK, both joints move), 1 = the lift comes from "femurlift" only
                        // (femur raises, tibia counter-rotates by "tibiahold" to stay pointing down). "femurshare<0-1>"
float stCF[7], stCO[7]; // frozen stance centre shift (mm)
float swCF[7], swCO[7]; // swing target centre shift (follows the stick)

// button handling
bool lastButton = HIGH;
unsigned long lastButtonTime = 0;

void calibrateServo(int leg, int joint, int minUs, int maxUs) {
  if (leg < 1 || leg > 6 || joint < 0 || joint > 2) return;
  if (minUs >= maxUs) return;
  servoMinUs[leg][joint] = constrain(minUs, LIMIT_LOW_US, LIMIT_HIGH_US);
  servoMaxUs[leg][joint] = constrain(maxUs, LIMIT_LOW_US, LIMIT_HIGH_US);
}

void setJoint(int leg, int joint, float angle) {
  angle = constrain(angle, 0.0, 180.0);
  curAngle[leg][joint] = (int)round(angle);
  float physical = invertServo[leg][joint] ? (180.0 - angle) : angle;
  float us = servoMinUs[leg][joint] + (servoMaxUs[leg][joint] - servoMinUs[leg][joint]) * physical / 180.0;
  int count = (int)(us * 4096.0 * PWM_FREQ_HZ / 1000000.0 + 0.5);
  if (count == lastCount[leg][joint]) return;      // nothing changed, skip the I2C write
  lastCount[leg][joint] = count;
  int channel = ((leg - 1) % 3) * 4 + joint;
  if (leg <= 3) pwmA.setPWM(channel, 0, count);
  else          pwmB.setPWM(channel, 0, count);
}

// slow stand (used at startup and by "stand")
void standUp() {
  for (int leg = 1; leg <= 6; leg++) {
    for (int joint = 0; joint < 3; joint++) {
      setJoint(leg, joint, standAngle[leg][joint]);
      delay(150);
    }
  }
}

void poseStand();
bool anyTrim() {
  for (int l = 1; l <= 6; l++) if (fabs(trimX[l]) > 0.01 || fabs(trimY[l]) > 0.01 || fabs(trimH[l]) > 0.01) return true;
  return false;
}
// instant return to the stand pose (used when you stop walking)
void holdStand() {
  for (int l = 0; l < 7; l++) for (int j = 0; j < 3; j++) lastCount[l][j] = -1;
  for (int leg = 1; leg <= 6; leg++)
    for (int joint = 0; joint < 3; joint++)
      setJoint(leg, joint, standAngle[leg][joint]);
  if (anyTrim()) poseStand();      // legs with a trim stand on their trimmed spot
}

void copyLeg1(bool includeCoxa) {
  int a0 = curAngle[1][0];
  int a1 = curAngle[1][1];
  int a2 = curAngle[1][2];
  for (int leg = 1; leg <= 6; leg++) {
    if (includeCoxa) { standAngle[leg][0] = a0; setJoint(leg, 0, a0); delay(100); }
    standAngle[leg][1] = a1; setJoint(leg, 1, a1); delay(100);
    standAngle[leg][2] = a2; setJoint(leg, 2, a2); delay(100);
  }
}

// ease in/out: 0..1 -> 0..1 with soft start and stop
float smooth01(float x) {
  x = constrain(x, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

// Crisp swing: (1) rise straight up, (2) travel through the air, (3) drop straight down, (4) short rest on the ground.
// p = 0..1 through the swing. Lift envelope 0..1 and how far along the horizontal travel is 0..1.
// e (0..~0.1) pushes the end of the air time later, for legs whose foot has a long in/out way to travel.
float swingLift(float p, float e) {
  float hold = 0.72 + e;                                       // lift is held until the travel is done
  if (p < 0.20) return smooth01(p / 0.20);                     // quick lift
  if (p < hold + 0.02) return 1.0;                             // clear of the ground while moving
  float q = (p - hold - 0.02) / 0.18;
  if (q < 1.0) return 1.0 - smooth01(q);                       // quick drop
  return 0.0;                                                  // planted, short rest before the push
}
float swingTravel(float p, float e) {
  return smooth01((p - 0.20) / (0.52 + e));                    // only moves sideways while it is up in the air
}
// 0..1: how much of this leg's swing is in/out (the diagonal legs, mostly) instead of along its coxa swing
float radialShare(int leg) {
  float o = fabs(swO[leg]), f = fabs(swF[leg]);
  return o / (o + f + 0.001);
}

// ---- inverse kinematics ----
// x = mm out from the coxa axis, y = mm forward, down = mm below the femur axis.
// Gives: gamma = coxa angle, alpha = femur angle below horizontal, beta = knee (tibia) angle.
void ikAngles(float x, float y, float down, float &gamma, float &alpha, float &beta) {
  gamma = atan2(y, x) * 180.0 / PI;
  float r = sqrt(x * x + y * y) - L1;          // horizontal reach from the femur axis
  float d = sqrt(r * r + down * down);         // straight line femur axis -> foot
  float dMax = L2 + L3 - 1.0, dMin = fabs(L2 - L3) + 1.0;
  if (d > dMax) { float k = dMax / d; r *= k; down *= k; d = dMax; }   // out of reach: clamp
  if (d < dMin) { float k = dMin / d; r *= k; down *= k; d = dMin; }
  float phi   = atan2(down, r);                                        // angle to the foot
  float theta = acos(constrain((L2*L2 + d*d - L3*L3) / (2.0*L2*d), -1.0, 1.0));
  alpha = (phi - theta) * 180.0 / PI;
  beta  = acos(constrain((L2*L2 + L3*L3 - d*d) / (2.0*L2*L3), -1.0, 1.0)) * 180.0 / PI;
}

// Move one foot to a position. Angles are measured from your tuned stand pose,
// so standing at (reachX, 0, standDown) gives exactly your standAngle values.
void moveFoot(int leg, float x, float y, float down, float tibiaExtra = 0, float femurExtra = 0) {
  float g, a, b;
  ikAngles(x, y, down, g, a, b);
  setJoint(leg, 0, standAngle[leg][0] + coxaSign[leg] * g);
  setJoint(leg, 1, standAngle[leg][1] + femurDir * (a - alpha0) + femurExtra);
  setJoint(leg, 2, standAngle[leg][2] + tibiaDir * (b - beta0) + tibiaExtra);
}

void computeReference() {
  float g;
  ikAngles(reachX, 0, standDown, g, alpha0, beta0);
}

// ---- tripod gait: one small update per call, no blocking ----
// Body tilt like a seesaw on the middle of the body: only each leg's HEIGHT changes.
// Pitch + = nose down (stick forward), roll + = right side down.
// A leg on the low side is pulled closer to the body (its foot sits less far below the femur axis),
// a leg on the high side is pushed farther away. Feet stay at the same spot horizontally.
float bodyR = 80.0;     // coxa axis distance from body center (mm). Sets how big the height change is. "bodyr<mm>"
void tiltBase0(int l, float &x, float &y, float &d) {
  x = reachX; y = 0; d = standDown;
  if (tiltRoll == 0 && tiltPitch == 0 && tiltYaw == 0) return;
  int   pos = (l - 1) % 3;
  bool  left = (l <= 3) != swapSides;
  float ys = (pos == 0) ? 1.0 : (pos == 2 ? -1.0 : 0.0);
  if (frontFlip) ys = -ys;
  float phiM = ys * LEG_YAW_DEG * PI / 180.0;
  float lx = bodyR * sin(phiM);                               // + = toward the front
  float ly = bodyR * (left ? -cos(phiM) : cos(phiM));         // + = toward the right
  d = standDown + sin(tiltPitch * PI / 180.0) * (-lx) - sin(tiltRoll * PI / 180.0) * ly;
  if (tiltYaw != 0) {
    // Body twist: the foot stays planted in the world while the body turns around it.
    float phi = phiM + (standAngle[l][0] - 90) * PI / 180.0;
    float sp = sin(phi), cp = cos(phi);
    float ox = sp, oy = left ? -cp : cp;          // leg's outward direction
    float fx = cp, fy = left ?  sp : -sp;         // leg's forward direction
    float Fx = lx + reachX * ox, Fy = ly + reachX * oy;     // planted foot (world frame)
    float ya = tiltYaw * PI / 180.0;
    float bx =  Fx * cos(ya) + Fy * sin(ya);      // the same foot seen from the turned body
    float by = -Fx * sin(ya) + Fy * cos(ya);
    float vx = bx - lx, vy = by - ly;
    x = vx * ox + vy * oy;
    y = vx * fx + vy * fy;
  }
  // pitch + (nose down): front legs (lx > 0) get closer to the body, back legs farther.
  // roll + (right side down): right legs (ly > 0) get closer, left legs farther.
}

// stand spot for a leg, including its single-leg trim
void tiltBase(int l, float &x, float &y, float &d) {
  tiltBase0(l, x, y, d);
  x += trimX[l]; y += trimY[l]; d += trimH[l];
}

// Stand pose with the current tilt applied.
void poseStand() {
  for (int l = 1; l <= 6; l++) { float x, y, d; tiltBase(l, x, y, d); moveFoot(l, x, y, d); }
}

// ---- taught swing path ----
// How a body move of (vx forward, vy right) splits into a leg's own "out" and "forward" parts (same maths as setMotion).
void travelSplit(int l, float vx, float vy, float &dOut, float &dFwd) {
  bool leftSide = (l <= 3) != swapSides;
  int  pos = (l - 1) % 3;
  float yawSign = (pos == 0) ? 1.0 : (pos == 2 ? -1.0 : 0.0);
  if (frontFlip) yawSign = -yawSign;
  float phiM = yawSign * LEG_YAW_DEG * PI / 180.0;
  float phi = phiM + (standAngle[l][0] - 90) * PI / 180.0;
  float sp = sin(phi), cp = cos(phi);
  float ox = sp, oy = leftSide ? -cp : cp;
  float fx = cp, fy = leftSide ?  sp : -sp;
  dFwd = vx * fx + vy * fy;
  dOut = vx * ox + vy * oy;
}

static float catmull(float a, float b, float c, float d, float t) {
  return 0.5 * ((2 * b) + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (-a + 3 * b - 3 * c + d) * t * t * t);
}
// The taught path at swing progress p (0..1): sn = -1..+1 ahead/behind (as a fraction of the half-stride), h = mm up.
// It starts at (-1, 0) (where the foot left the ground), passes through your points, and ends at (+1, 0) (touchdown).
bool customPoint(float p, float &sn, float &h) {
  if (nK < 1) return false;
  int M = nK + 2;
  float sv[MAX_KF + 2], hv[MAX_KF + 2];
  sv[0] = -1; hv[0] = 0;
  for (int i = 0; i < nK; i++) { sv[i + 1] = kfS[i]; hv[i + 1] = kfH[i]; }
  sv[M - 1] = 1; hv[M - 1] = 0;
  float x = constrain(p, 0.0, 1.0) * (M - 1);
  int i = (int)x; if (i > M - 2) i = M - 2;
  float t = x - i;
  int i0 = (i > 0) ? i - 1 : 0, i1 = i, i2 = i + 1, i3 = (i + 2 < M) ? i + 2 : M - 1;
  sn = catmull(sv[i0], sv[i1], sv[i2], sv[i3], t);
  h  = fmax(catmull(hv[i0], hv[i1], hv[i2], hv[i3], t), 0.0);
  return true;
}

float kfMaxH() {            // highest recorded point (mm), at least 1
  float m = 1.0;
  for (int i = 0; i < nK; i++) if (kfH[i] > m) m = kfH[i];
  return m;
}

float strideRefMm() { return stepMm > 1.0 ? stepMm : 40.0; }

// Put the taught leg's foot where teachS / teachH say (straight-ahead travel).
void teachMove() {
  if (teachLeg < 1) return;
  float dO, dF;
  travelSplit(teachLeg, 1, 0, dO, dF);
  float bx, by, bd;
  tiltBase(teachLeg, bx, by, bd);
  moveFoot(teachLeg, fmax(bx + teachS * dO, minReach), by + teachS * dF, bd - teachH);
}

// Show the taught path once on the taught leg (or leg 2): swing through your points, then slide back along the ground.
void previewPath() {
  if (nK < 1) { Serial.println("No points yet. Use: teach 2, foot <ahead mm> <up mm>, rec"); return; }
  int l = teachLeg ? teachLeg : 2;
  int savedLeg = teachLeg;
  float dO, dF; travelSplit(l, 1, 0, dO, dF);
  float bx, by, bd; tiltBase(l, bx, by, bd);
  float ref = strideRefMm();
  for (int k = 0; k <= 60; k++) {
    float sn, h; customPoint(k / 60.0, sn, h);
    moveFoot(l, fmax(bx + sn * ref * dO, minReach), by + sn * ref * dF, bd - h);
    delay(20);
  }
  for (int k = 0; k <= 60; k++) {                     // stance: straight line on the ground, front to back
    float sn = 1.0 - 2.0 * k / 60.0;
    moveFoot(l, fmax(bx + sn * ref * dO, minReach), by + sn * ref * dF, bd);
    delay(20);
  }
  teachLeg = savedLeg;
  if (savedLeg) teachMove(); else holdStand();
}

void startGait() {
  gaitPhase = 0; gaitP = 0; firstHalf = true; stopping = false; walking = true; walkBlend = 0;
  for (int l = 1; l <= 6; l++) {
    stF[l] = swF[l] = ampFwd[l];
    stO[l] = swO[l] = ampOut[l];
    s0F[l] = s0O[l] = 0;
    stCF[l] = swCF[l] = ampCF[l];
    stCO[l] = swCO[l] = ampCO[l];
  }
  if (ripple) {
    rippleC = 0;
    for (int l = 1; l <= 6; l++) {
      int  pos  = (l - 1) % 3;                                          // 0 front, 1 middle, 2 rear
      bool left = (l <= 3) != swapSides;
      float st  = waveGait ? ((2 - pos) / 6.0 + (left ? 0.0 : 0.5))     // wave: 6 slots, left rear->front, then right rear->front
                           : ((2 - pos) / 3.0 + (left ? 0.0 : 0.5));    // ripple: rear lifts first, wave runs forward; sides half a cycle apart
      rStart[l] = st - floor(st);
      float ph  = rippleC - rStart[l]; ph -= floor(ph);
      rSwing[l] = ph < swingFrac;
      rQs[l]    = rSwing[l] ? 0.0 : (ph - swingFrac) / (1.0 - swingFrac);
      rAF[l] = rAO[l] = 0;                                              // first stance starts from the stand pose
      rBF[l] = stCF[l] - stepMm * stF[l];
      rBO[l] = stCO[l] - stepMm * stO[l];
      s0F[l] = s0O[l] = 0;
    }
  }
  lastGaitUs = micros(); lastWriteMs = 0;
}

// End of a half-cycle: legs that just landed freeze their new stance path,
// legs that just finished stance get ready to swing from where they ended.
void endHalf() {
  for (int l = 1; l <= 6; l++) {
    bool groupA = (l == 1 || l == 3 || l == 5);
    bool wasSwinging = (gaitPhase == 0) ? groupA : !groupA;
    if (wasSwinging) { stF[l] = swF[l]; stO[l] = swO[l]; stCF[l] = swCF[l]; stCO[l] = swCO[l]; }
    else             { s0F[l] = stCF[l] - stepMm * stF[l]; s0O[l] = stCO[l] - stepMm * stO[l]; }
  }
  firstHalf = false;
  gaitPhase = 1 - gaitPhase;
  if (stopping) {                       // all feet back at the stand pose?
    bool done = true;
    for (int l = 1; l <= 6; l++) if (fabs(stF[l]) > 0.02 || fabs(stO[l]) > 0.02 || fabs(stCF[l]) > 0.3 || fabs(stCO[l]) > 0.3) done = false;
    if (walkBlend > 0.02) done = false;              // wait until the body is back at standing height
    if (done) { walking = false; stopping = false; holdStand(); if (tiltRoll != 0 || tiltPitch != 0 || tiltYaw != 0) poseStand(); }
  }
}

// Aim every foot for the current moment of the stride.
void drawLegs() {
  float p = gaitP;
  float bodyDz = walkBlend * (bobMm * sin(PI * p) - walkDrop);   // body height change: lower overall, rising while the other group is in the air
  for (int leg = 1; leg <= 6; leg++) {
    bool groupA = (leg == 1 || leg == 3 || leg == 5);
    bool swinging = (gaitPhase == 0) ? groupA : !groupA;

    float rs = radialShare(leg);
    float e  = airHold * rs;
    bool custom = false;
    float hh = 0;
    float pf, po, up = 0;
    if (swinging) {
      float sm = swingTravel(p, e);
      custom = customSwing && customPoint(p, sm, hh);        // taught path: sm = -1..+1 here
      if (custom) sm = (sm + 1.0) * 0.5;
      float ef = swCF[leg] + stepMm * swF[leg], eo = swCO[leg] + stepMm * swO[leg];
      pf = s0F[leg] + (ef - s0F[leg]) * sm;
      po = s0O[leg] + (eo - s0O[leg]) * sm;
      up = (custom ? hh * (1.0 - femurShare) : liftMm * swingLift(p, e)) * liftScale[leg];
    } else {
      // stance: a straight line on the ground, from (centre + step) to (centre - step) along the leg's direction
      float aF = firstHalf ? 0.0 : stCF[leg] + stepMm * stF[leg];
      float aO = firstHalf ? 0.0 : stCO[leg] + stepMm * stO[leg];
      float bF = stCF[leg] - stepMm * stF[leg];
      float bO = stCO[leg] - stepMm * stO[leg];
      pf = aF + (bF - aF) * p;
      po = aO + (bO - aO) * p;
    }
    // Exaggerated step: raise the femur by femurLift degrees, counter-rotate the tibia so it keeps pointing down.
    float env = swinging ? (custom ? fmin(femurShare * hh * liftScale[leg] / kfMaxH(), 1.5) : swingLift(p, e)) : 0;
    float femurExtra = femurLift * env;
    float tibiaExtra = tibiaPoint * env - tibiaDir * femurExtra * tibiaHold + (custom ? 0.0 : tibiaBoost * env * rs);
    float bx, by, bd;
    tiltBase(leg, bx, by, bd);
    moveFoot(leg, fmax(bx + po, minReach), by + pf, bd - up + bodyDz, tibiaExtra, femurExtra);
  }
}

// Ripple gait: every leg has its own clock. It swings for swingFrac of the cycle and stands for the rest.
// While standing, a foot slides along a straight line (same speed for every leg, so nothing drags).
void rippleStep(float dt, float cycleS) {
  rippleC += dt / cycleS;
  if (rippleC >= 1.0) rippleC -= 1.0;
  for (int l = 1; l <= 6; l++) {
    float ph = rippleC - rStart[l]; ph -= floor(ph);
    bool nowSwing = ph < swingFrac;
    if (rSwing[l] && !nowSwing) {                 // touchdown: freeze this leg's new stance path
      stF[l] = swF[l]; stO[l] = swO[l]; stCF[l] = swCF[l]; stCO[l] = swCO[l];
      rAF[l] = stCF[l] + stepMm * stF[l];  rAO[l] = stCO[l] + stepMm * stO[l];
      rBF[l] = stCF[l] - stepMm * stF[l];  rBO[l] = stCO[l] - stepMm * stO[l];
      rQs[l] = 0;
    } else if (!rSwing[l] && nowSwing) {          // lift-off: swing starts where the stance ended
      s0F[l] = rBF[l]; s0O[l] = rBO[l];
    }
    rSwing[l] = nowSwing;
  }
  if (stopping) {                                  // every leg has landed with a zero stride -> stand
    bool done = true;
    for (int l = 1; l <= 6; l++)
      if (fabs(stF[l]) > 0.02 || fabs(stO[l]) > 0.02 || fabs(stCF[l]) > 0.3 || fabs(stCO[l]) > 0.3) done = false;
    if (walkBlend > 0.02) done = false;              // wait until the body is back at standing height
    if (done) { walking = false; stopping = false; holdStand(); if (tiltRoll != 0 || tiltPitch != 0 || tiltYaw != 0) poseStand(); }
  }
}

void drawRippleLegs() {
  float bodyDz = -walkBlend * walkDrop;                           // ripple: body stays flat, just lower (always 4 feet down, so no bob needed)
  for (int leg = 1; leg <= 6; leg++) {
    float ph = rippleC - rStart[leg]; ph -= floor(ph);
    bool swinging = ph < swingFrac;
    float p = swinging ? ph / swingFrac : 0.0;
    float rs = radialShare(leg);
    float e  = airHold * rs;
    bool custom = false;
    float hh = 0;
    float pf, po, up = 0;
    if (swinging) {
      float sm = swingTravel(p, e);
      custom = customSwing && customPoint(p, sm, hh);        // taught path: sm = -1..+1 here
      if (custom) sm = (sm + 1.0) * 0.5;
      float ef = swCF[leg] + stepMm * swF[leg], eo = swCO[leg] + stepMm * swO[leg];
      pf = s0F[leg] + (ef - s0F[leg]) * sm;
      po = s0O[leg] + (eo - s0O[leg]) * sm;
      up = (custom ? hh * (1.0 - femurShare) : liftMm * swingLift(p, e)) * liftScale[leg];
    } else {
      float q = (ph - swingFrac) / (1.0 - swingFrac);                 // 0..1 through the stance
      float u = constrain((q - rQs[leg]) / (1.0 - rQs[leg] + 1e-6), 0.0, 1.0);
      pf = rAF[leg] + (rBF[leg] - rAF[leg]) * u;
      po = rAO[leg] + (rBO[leg] - rAO[leg]) * u;
    }
    float env = swinging ? (custom ? fmin(femurShare * hh * liftScale[leg] / kfMaxH(), 1.5) : swingLift(p, e)) : 0;
    float femurExtra = femurLift * env;
    float tibiaExtra = tibiaPoint * env - tibiaDir * femurExtra * tibiaHold + (custom ? 0.0 : tibiaBoost * env * rs);
    float bx, by, bd;
    tiltBase(leg, bx, by, bd);
    moveFoot(leg, fmax(bx + po, minReach), by + pf, bd - up + bodyDz, tibiaExtra, femurExtra);
  }
}

// Runs every loop. The stride is driven by the clock, not by a fixed number of ticks.
void gaitTick() {
  if (!walking) return;
  unsigned long nowUs = micros();
  float dt = (nowUs - lastGaitUs) / 1000000.0;
  lastGaitUs = nowUs;
  if (dt > 0.1) dt = 0.1;

  // half-cycle length: gentle push = slower, full push = your speed setting, finishing a stop = a bit quicker
  float factor = stopping ? 0.7 : (1.8 - 0.8 * constrain(curMag, 0.0, 1.0));
  // when the stride had to be shortened to fit the legs, step a bit faster so the body speed doesn't drop as much
  float halfS = (stepMs * GAIT_STEPS / 1000.0) * factor * constrain(strideScale, 0.6, 1.0);
  if (ripple) {
    rippleStep(dt, (waveGait ? 3.0 : 2.0) * halfS);   // full cycle = two tripod half-cycles (wave: three, so each lift is still gentle)
    if (!walking) return;
  } else {
    gaitP += dt / halfS;
    if (gaitP >= 1.0) { gaitP -= 1.0; if (gaitP > 1.0) gaitP = 0; endHalf(); if (!walking) return; }
  }

  // body height eases down when walking starts and back up when it stops
  float wbStep = dt / 0.5;
  walkBlend += constrain((stopping ? 0.0 : 1.0) - walkBlend, -wbStep, wbStep);

  // the swing target follows the stick smoothly
  float k = constrain(dt * 10.0, 0.0, 1.0);
  for (int l = 1; l <= 6; l++) {
    swF[l] += (ampFwd[l] - swF[l]) * k;
    swO[l] += (ampOut[l] - swO[l]) * k;
    swCF[l] += (ampCF[l] - swCF[l]) * k;
    swCO[l] += (ampCO[l] - swCO[l]) * k;
  }

  if (millis() - lastWriteMs < UPDATE_MS) return;
  lastWriteMs = millis();
  if (ripple) drawRippleLegs(); else drawLegs();
}

// ---- stride planning ----
// A foot walks along a straight line through its stand spot, in the direction (uo, uf) = (outward, forward).
// This finds how far along that line (t, mm, can be negative) the foot can go before it
//  - gets closer than minReach to the coxa axis,
//  - gets farther than the leg can stretch at stand height,
//  - makes the coxa swing more than coxaMaxDeg.
static void cutLine(float a, float b, float &lo, float &hi) {     // keep only t with a*t <= b
  if (fabs(a) < 1e-6) { if (b < 0) { lo = 1; hi = 0; } return; }
  if (a > 0) hi = fmin(hi, b / a); else lo = fmax(lo, b / a);
}
static void legWindow(float uo, float uf, float &lo, float &hi) {
  lo = -1000; hi = 1000;
  // The body walks lower than standing (walkDrop), so the legs can reach farther out. Tripod: the feet reach their far end when the body is lowest.
  // (Ripple walks flat at the lowered height, so the same limit applies.)
  float hWalk = standDown - walkDrop;
  float rout = L1 + sqrt(fmax((L2 + L3 - 1.0) * (L2 + L3 - 1.0) - hWalk * hWalk, 0.0)) - 2.0;   // 2 mm safety margin
  cutLine(-uo, reachX - minReach, lo, hi);                              // x >= minReach
  float T = tan(coxaMaxDeg * PI / 180.0);
  cutLine( uf - T * uo, T * reachX, lo, hi);                            // y <=  T x
  cutLine(-uf - T * uo, T * reachX, lo, hi);                            // y >= -T x
  float disc = rout * rout - reachX * reachX * uf * uf;                 // |foot| <= rout
  if (disc < 0) { lo = 1; hi = 0; return; }
  float sq = sqrt(disc), b = -reachX * uo;
  cutLine(1, b + sq, lo, hi);
  cutLine(-1, -(b - sq), lo, hi);
}

// Called after the per-leg directions are set. Shortens the common stride if some leg can't fit it,
// and slides each leg's stride centre ahead/behind its stand spot just enough to fit
// (front legs reach out ahead and pull in, rear legs start close and push out).
void planStride() {
  float lo[7], hi[7], uo[7], uf[7], mm[7];
  bool act[7];
  float s = 1.0;
  for (int l = 1; l <= 6; l++) {
    mm[l] = sqrt(ampOut[l] * ampOut[l] + ampFwd[l] * ampFwd[l]);
    act[l] = mm[l] > 0.02 && stepMm > 1.0;
    if (!act[l]) continue;
    uo[l] = ampOut[l] / mm[l]; uf[l] = ampFwd[l] / mm[l];
    legWindow(uo[l], uf[l], lo[l], hi[l]);
    if (hi[l] < lo[l]) { lo[l] = hi[l] = 0; }                           // stand spot itself is out of range: check your settings
    float c = constrain((lo[l] + hi[l]) / 2, -shiftMax, shiftMax);
    c = constrain(c, lo[l], hi[l]);
    float avail = fmin(hi[l] - c, c - lo[l]);                           // room on the tighter side
    s = fmin(s, fmax(avail, 0.0) / (stepMm * mm[l]));
  }
  s = constrain(s, 0.15, 1.0);
  strideScale = s;
  for (int l = 1; l <= 6; l++) {
    ampCF[l] = ampCO[l] = 0;
    if (!act[l]) continue;
    float H = stepMm * mm[l] * s;                                       // this leg's half-stride in mm
    float c = 0;
    if (c < lo[l] + H) c = lo[l] + H;                                   // smallest shift that fits
    if (c > hi[l] - H) c = hi[l] - H;
    c = constrain(c, -shiftMax, shiftMax);
    ampCF[l] = c * uf[l];
    ampCO[l] = c * uo[l];
  }
  for (int l = 1; l <= 6; l++) { ampFwd[l] *= s; ampOut[l] *= s; }
}

// fwd, strafe, rot are all -1..1. strafe > 0 = right, rot > 0 = turn right (clockwise).
// For every leg, works out which way its foot has to travel to make the body do that.
// Body axes: X forward, Y right. Each leg has its own "out" direction (away from the body)
// and "forward" direction (the way its coxa swings when the angle goes up).
void setMotion(float fwd, float strafe, float rot) {
  bool any = false;
  for (int l = 1; l <= 6; l++) {
    bool leftSide = (l <= 3) != swapSides;
    int  pos = (l - 1) % 3;                                   // 0 front, 1 middle, 2 rear
    float yawSign = (pos == 0) ? 1.0 : (pos == 2 ? -1.0 : 0.0);
    if (frontFlip) yawSign = -yawSign;
    // Where the coxa is mounted on the hexagon (nominal angle)
    float phiM = yawSign * LEG_YAW_DEG * PI / 180.0;
    float legX = LEG_MOUNT_R * sin(phiM);
    float legY = LEG_MOUNT_R * (leftSide ? -cos(phiM) : cos(phiM));

    // Where the leg actually points: the nominal angle plus how far its stand coxa is from 90.
    // (coxa above 90 turns the leg toward the front, below 90 toward the back)
    float phi = phiM + (standAngle[l][0] - 90) * PI / 180.0;
    float sp = sin(phi), cp = cos(phi);
    float ox = sp,           oy = leftSide ? -cp : cp;        // leg's outward direction (body frame)
    float fx = cp,           fy = leftSide ?  sp : -sp;       // leg's forward direction (body frame)

    // body velocity at this foot: translation plus rotation (clockwise)
    float vx = fwd    - rot * legY / LEG_MOUNT_R;
    float vy = strafe + rot * legX / LEG_MOUNT_R;

    float dFwd = vx * fx + vy * fy;                           // component along the leg's swing direction
    float dOut = vx * ox + vy * oy;                           // component along the leg's outward direction
    float m = sqrt(dFwd * dFwd + dOut * dOut);
    if (m > 1.0) { dFwd /= m; dOut /= m; m = 1.0; }
    float g = leftSide ? leftGain : rightGain;
    ampFwd[l] = dFwd * g;
    ampOut[l] = dOut * g;
    if (m > 0.05) any = true;      // (gain is applied after the check)
  }
  if (!any) {
    for (int l = 1; l <= 6; l++) { ampFwd[l] = 0; ampOut[l] = 0; ampCF[l] = 0; ampCO[l] = 0; }
    if (walking) stopping = true;     // finish the stride, then stand
    return;
  }
  planStride();
  stopping = false;
  if (!walking) startGait();
}

void setDrive(float fwd, float turn) { setMotion(fwd, 0, turn); }

// Ask for a motion; rampDrive() eases the robot toward it.
void driveTo(float f, float st, float r) { tgtF = f; tgtS = st; tgtR = r; }

// Stop right now and return to the stand pose.
void emergencyStop() {
  tiltRollTgt = tiltPitchTgt = tiltRoll = tiltPitch = 0;
  tiltYawTgt = tiltYaw = 0;
  tgtF = tgtS = tgtR = 0;
  curF = curS = curR = 0;
  curMag = 0;
  setMotion(0, 0, 0);
  walking = false;
  holdStand();
}

// Stop walking without touching the stand pose (used before moving single joints by hand).
void haltDrive() {
  tiltYawTgt = tiltYaw = 0;
  tiltRollTgt = tiltPitchTgt = tiltRoll = tiltPitch = 0;
  tgtF = tgtS = tgtR = 0;
  curF = curS = curR = 0;
  curMag = 0;
  walking = false;
  for (int l = 1; l <= 6; l++) { ampFwd[l] = 0; ampOut[l] = 0; ampCF[l] = 0; ampCO[l] = 0; }
}

void startWalking(int dir) { remoteControlled = false; driveTo(dir, 0, 0); }

void stopWalking() { remoteControlled = false; emergencyStop(); }

// Move cur toward tgt a little each loop, so starts, stops and direction changes are smooth.
void rampDrive() {
  unsigned long now = millis();
  float dt = (lastRamp == 0) ? 0.02 : (now - lastRamp) / 1000.0;
  lastRamp = now;
  float maxD = rampPerSec * dt;
  bool changed = false;

  float dF = tgtF - curF, dS = tgtS - curS, dR = tgtR - curR;
  if (fabs(dF) > 0.0001) { curF += constrain(dF, -maxD, maxD); changed = true; }
  if (fabs(dS) > 0.0001) { curS += constrain(dS, -maxD, maxD); changed = true; }
  if (fabs(dR) > 0.0001) { curR += constrain(dR, -maxD, maxD); changed = true; }

  curMag = fmax(fabs(curF), fmax(fabs(curS), fabs(curR)));
  if (changed) setMotion(curF, curS, curR);
}

// Ease the body toward the tilt the stick asks for.
void updateTilt() {
  unsigned long now = millis();
  float dt = (lastTiltUpdate == 0) ? 0.02 : (now - lastTiltUpdate) / 1000.0;
  lastTiltUpdate = now;
  if (dt > 0.1) dt = 0.1;
  float dR = tiltRollTgt - tiltRoll, dP = tiltPitchTgt - tiltPitch, dY = tiltYawTgt - tiltYaw;
  if (fabs(dR) < 0.01 && fabs(dP) < 0.01 && fabs(dY) < 0.01) return;
  float maxD = 60.0 * dt;                    // up to 60 degrees per second
  tiltRoll  += constrain(dR, -maxD, maxD);
  tiltPitch += constrain(dP, -maxD, maxD);
  tiltYaw   += constrain(dY, -maxD, maxD);
  if (!walking && now - lastTiltMs >= UPDATE_MS) { lastTiltMs = now; poseStand(); }
}

// BOOT button: press to stop, press again to start walking forward
void checkButton() {
  bool b = digitalRead(BUTTON_PIN);
  if (b == LOW && lastButton == HIGH && millis() - lastButtonTime > 300) {
    lastButtonTime = millis();
    if (walking) stopWalking();
    else         startWalking(1);
  }
  lastButton = b;
}

void printCalibration() {
  Serial.println("--- calibration in us {min,max} ---");
  for (int leg = 1; leg <= 6; leg++) {
    Serial.print("leg "); Serial.print(leg); Serial.print(": ");
    for (int j = 0; j < 3; j++) {
      Serial.print("{"); Serial.print(servoMinUs[leg][j]);
      Serial.print(","); Serial.print(servoMaxUs[leg][j]); Serial.print("} ");
    }
    Serial.println();
  }
}

void printPose() {
  Serial.println("--- current pose {coxa, femur, tibia} ---");
  for (int leg = 1; leg <= 6; leg++) {
    Serial.print("  {");
    Serial.print(curAngle[leg][0]); Serial.print(", ");
    Serial.print(curAngle[leg][1]); Serial.print(", ");
    Serial.print(curAngle[leg][2]); Serial.print("},   // leg ");
    Serial.println(leg);
  }
}

void printSettings() {
  Serial.print("step(mm)="); Serial.print(stepMm);
  Serial.print(" lift(mm)="); Serial.print(liftMm);
  Serial.print(" speed(ms)="); Serial.print(stepMs);
  Serial.print(" reach="); Serial.print(reachX);
  Serial.print(" femurshare="); Serial.print(femurShare);
  Serial.print(" bob="); Serial.print(bobMm); Serial.print(" walkdrop="); Serial.print(walkDrop);
  Serial.print(" taught="); Serial.print(customSwing ? "ON" : "off"); Serial.print("("); Serial.print(nK); Serial.print("pts)");
  Serial.print(" legyaw="); Serial.print(LEG_YAW_DEG);
  Serial.print(" airhold="); Serial.print(airHold);
  Serial.print(" tibiaboost="); Serial.print(tibiaBoost);
  Serial.print(" gait="); Serial.print(ripple ? (waveGait ? "wave" : "ripple") : "tripod");
  Serial.print(" swingfrac="); Serial.print(swingFrac);
  Serial.print(" minreach="); Serial.print(minReach);
  Serial.print(" coxamax="); Serial.print(coxaMaxDeg);
  Serial.print(" shiftmax="); Serial.print(shiftMax);
  Serial.print(" stride="); Serial.print(strideScale * 100.0, 0); Serial.print("%");
  Serial.print(" height="); Serial.print(standDown);
  Serial.print(" femurDir="); Serial.print(femurDir);
  Serial.print(" tibiaDir="); Serial.print(tibiaDir);
  Serial.print(" ramp="); Serial.print(rampPerSec);
  Serial.print(" tiltmax="); Serial.print(tiltMaxDeg);
  Serial.print(" yawmax="); Serial.print(yawMaxDeg);
  Serial.print(" femurlift="); Serial.print(femurLift);
  Serial.print(" tibiahold="); Serial.print(tibiaHold);
  Serial.print(" tibiapoint="); Serial.print(tibiaPoint);
  Serial.print(" lgain="); Serial.print(leftGain);
  Serial.print(" rgain="); Serial.println(rightGain);
}

// ---- ESP-NOW remote (joystick on a second ESP32) ----
struct __attribute__((packed)) Packet {
  uint8_t key;    // REMOTE_KEY, so other ESP-NOW devices nearby are ignored
  int8_t  f;      // forward/back, -100..100
  int8_t  s;      // strafe, -100..100 (positive = right)
  int8_t  roll;   // body tilt left/right, -100..100 (positive = right side down)
  int8_t  pitch;  // body tilt front/back, -100..100 (positive = nose down)
  int8_t  yaw;    // body twist, -100..100 (positive = turn right), feet stay planted
  uint8_t stop;   // 1 = stop button held
  int8_t  rot;    // spin the whole bot in place, -100..100 (positive = clockwise)
  uint8_t spd;    // speed knob 0..100 (0 = slowest, 100 = fastest), 255 = no knob connected
};

volatile int8_t rxF = 0, rxS = 0, rxRoll = 0, rxPitch = 0, rxYaw = 0, rxRot = 0;
volatile uint8_t rxStop = 0, rxSpd = 255;
volatile bool rxNew = false;

// The receive callback runs in the WiFi task, so it only stores the values.
// loop() does the actual driving.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len != sizeof(Packet)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  if (p.key != REMOTE_KEY) return;
  rxF = p.f; rxS = p.s; rxRoll = p.roll; rxPitch = p.pitch; rxYaw = p.yaw; rxStop = p.stop; rxRot = p.rot; rxSpd = p.spd;
  rxNew = true;
  lastCmd = millis();
}

void setup() {
  for (int l = 0; l < 7; l++) for (int j = 0; j < 3; j++) lastCount[l][j] = -1;
  Serial.begin(115200);
  delay(1500);                 // let USB connect so the banner isn't missed
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Wire.begin(21, 20);          // SDA = GPIO21, SCL = GPIO20
  Wire.setClock(400000);

  pwmA.begin();
  pwmA.setPWMFreq(PWM_FREQ_HZ);
  pwmB.begin();
  pwmB.setPWMFreq(PWM_FREQ_HZ);

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // helps Super Mini boards with weak antennas
  if (esp_now_init() == ESP_OK) esp_now_register_recv_cb(onRecv);
  else Serial.println("ESP-NOW init failed");

  computeReference();
  standUp();

  Serial.println("Hexapod IK ready (Serial Monitor line ending: Newline).");
  Serial.println("Joint:  <leg><c|f|t><angle>  e.g. 1f60");
  Serial.println("Gait:   walk | back | stop | move <fwd> <strafe> <rot> | turnflip | frontflip");
  Serial.println("Tune:   step<mm> lift<mm> speed<ms> reach<mm> height<mm> ramp<x> femurlift<deg> tibiahold<x> tibiapoint<deg> lgain<x> rgain<x> femurflip tibiaflip coxaflip<leg> settings");
  Serial.println("Test:   ik <leg> <out> <fwd> <down>   e.g. ik 1 84 0 135 (stand position)");
  Serial.println("Other:  stand | pose | show | copy | copyall");
  Serial.println("BOOT button: stop / start walking");

  Serial.print("ESP-NOW remote ready. This board MAC: "); Serial.println(WiFi.macAddress());
  Serial.println("Stays on the stand pose until the remote drives it (or press BOOT / type walk).");
}

void loop() {
  if (rxNew) {
    rxNew = false;
    remoteControlled = true;
    if (rxStop) { if (walking || curMag > 0 || tgtF != 0 || tgtS != 0 || tgtR != 0 || tiltRoll != 0 || tiltPitch != 0 || tiltYaw != 0) emergencyStop(); }
    else {
      if (rxSpd <= 100) stepMs = (int)round(KNOB_SLOW_MS + (KNOB_FAST_MS - KNOB_SLOW_MS) * rxSpd / 100.0);
      driveTo(rxF / 100.0, rxS / 100.0, rxRot / 100.0);
      tiltRollTgt  = constrain(rxRoll  / 100.0, -1.0, 1.0) * tiltMaxDeg;
      tiltPitchTgt = constrain(rxPitch / 100.0, -1.0, 1.0) * tiltMaxDeg;   // stick forward = nose down
      tiltYawTgt   = constrain(rxYaw   / 100.0, -1.0, 1.0) * yawMaxDeg;
    }
  }
  rampDrive();
  gaitTick();
  updateTilt();
  checkButton();
  if (remoteControlled && (walking || tiltRoll != 0 || tiltPitch != 0 || tiltYaw != 0) && millis() - lastCmd > REMOTE_TIMEOUT_MS) stopWalking();   // phone went quiet

  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    line.toLowerCase();

    // ---- gait commands ----
    if (line == "walk") { startWalking(1);  Serial.println("walking forward"); return; }
    if (line == "back") { startWalking(-1); Serial.println("walking backward"); return; }
    if (line == "stop") { stopWalking();    Serial.println("stopped"); return; }
    if (line == "settings") { printSettings(); return; }
    if (line == "frontflip") { frontFlip = !frontFlip; Serial.print("frontFlip = "); Serial.println(frontFlip); return; }
    if (line.startsWith("yawmax")) { yawMaxDeg = constrain(line.substring(6).toFloat(), 0, 40); Serial.print("yawMax = "); Serial.println(yawMaxDeg); return; }
    if (line.startsWith("bodyr")) { bodyR = constrain(line.substring(5).toFloat(), 40, 160); Serial.print("bodyR = "); Serial.println(bodyR); return; }
    if (line.startsWith("tiltmax")) { tiltMaxDeg = constrain(line.substring(7).toFloat(), 0, 30); printSettings(); return; }
    if (line.startsWith("ramp")) { rampPerSec = constrain(line.substring(4).toFloat(), 0.5, 20); printSettings(); return; }
    if (line.startsWith("femurlift")) { femurLift = constrain(line.substring(9).toFloat(), 0, 50); printSettings(); return; }
    if (line.startsWith("tibiahold")) { tibiaHold = constrain(line.substring(9).toFloat(), -4.0, 4.0); printSettings(); return; }
    if (line.startsWith("tibiapoint")) { tibiaPoint = constrain(line.substring(10).toFloat(), -40, 40); printSettings(); return; }
    if (line.startsWith("lgain")) { leftGain  = constrain(line.substring(5).toFloat(), 0.3, 1.5); Serial.print("leftGain = ");  Serial.println(leftGain);  return; }
    if (line.startsWith("rgain")) { rightGain = constrain(line.substring(5).toFloat(), 0.3, 1.5); Serial.print("rightGain = "); Serial.println(rightGain); return; }
    if (line.startsWith("move ")) {      // test without the remote: move <fwd> <strafe> <rot>, each -1..1
      float f, st, r;
      if (sscanf(line.c_str() + 5, "%f %f %f", &f, &st, &r) == 3) {
        remoteControlled = false;
        driveTo(f, st, r);
        Serial.println("moving (type stop to stop)");
      } else Serial.println("Usage: move <fwd> <strafe> <rot>   e.g. move 0 1 0");
      return;
    }
    if (line == "turnflip") { swapSides = !swapSides; Serial.print("swapSides = "); Serial.println(swapSides); return; }
    if (line == "femurflip") { femurDir = -femurDir; computeReference(); printSettings(); return; }
    if (line == "tibiaflip") { tibiaDir = -tibiaDir; computeReference(); printSettings(); return; }
    if (line.startsWith("coxaflip")) {
      int l = line.substring(8).toInt();
      if (l >= 1 && l <= 6) {
        coxaSign[l] = -coxaSign[l];
        Serial.print("leg "); Serial.print(l);
        Serial.print(" coxaSign = "); Serial.println(coxaSign[l]);
      }
      return;
    }
    if (line.startsWith("ik ")) {
      int l; float x, y, z;
      if (sscanf(line.c_str() + 3, "%d %f %f %f", &l, &x, &y, &z) == 4 && l >= 1 && l <= 6) {
        haltDrive();
        moveFoot(l, x, y, z);
        float g, a, b; ikAngles(x, y, z, g, a, b);
        Serial.print("leg "); Serial.print(l);
        Serial.print(" coxa="); Serial.print(curAngle[l][0]);
        Serial.print(" femur="); Serial.print(curAngle[l][1]);
        Serial.print(" tibia="); Serial.println(curAngle[l][2]);
      } else {
        Serial.println("Usage: ik <leg> <out> <fwd> <down>");
      }
      return;
    }
    if (line.startsWith("step"))   { stepMm    = constrain(line.substring(4).toFloat(), 0, 60);  printSettings(); return; }
    if (line.startsWith("lift"))   { liftMm    = constrain(line.substring(4).toFloat(), 0, 70);  printSettings(); return; }
    if (line.startsWith("speed"))  { stepMs    = constrain(line.substring(5).toInt(), 10, 200);  printSettings(); return; }
    if (line.startsWith("airhold")) { airHold = constrain(line.substring(7).toFloat(), 0, 0.08); printSettings(); return; }
    if (line.startsWith("tibiaboost")) { tibiaBoost = constrain(line.substring(10).toFloat(), -40, 40); printSettings(); return; }
    // ---- teach a swing path on one leg, play it on all ----
    if (line.startsWith("teach")) {
      String a = line.substring(5); a.trim();
      if (a == "off") { teachLeg = 0; haltDrive(); holdStand(); Serial.println("teach mode off"); return; }
      int l = a.length() ? a.toInt() : 2;
      if (l < 1 || l > 6) { Serial.println("Usage: teach <leg 1-6>   (teach off to leave)"); return; }
      haltDrive(); holdStand();
      teachLeg = l; teachS = 0; teachH = 0; teachMove();
      Serial.print("teaching leg "); Serial.print(l);
      Serial.println(". Move the foot: foot <mm ahead(+)/behind(-)> <mm up>, save it: rec");
      Serial.println("Record the points between lift-off and touchdown, in order (the start and end are added for you).");
      return;
    }
    if (line.startsWith("foot")) {
      float s, h;
      if (!teachLeg) { Serial.println("Start with: teach 2"); return; }
      if (sscanf(line.c_str() + 4, "%f %f", &s, &h) == 2) {
        teachS = constrain(s, -1.3 * strideRefMm(), 1.3 * strideRefMm());
        teachH = constrain(h, 0, 80);
        teachMove();
        Serial.print("foot "); Serial.print(teachS); Serial.print(" mm ahead, "); Serial.print(teachH); Serial.println(" mm up");
      } else Serial.println("Usage: foot <ahead mm> <up mm>   e.g. foot 10 40");
      return;
    }
    if (line == "rec") {
      if (!teachLeg) { Serial.println("Start with: teach 2"); return; }
      if (nK >= MAX_KF) { Serial.println("Full (12 points). Use undo or clear."); return; }
      kfS[nK] = constrain(teachS / strideRefMm(), -1.3, 1.3); kfH[nK] = teachH; nK++;
      Serial.print("saved point "); Serial.print(nK); Serial.print(": "); Serial.print(teachS); Serial.print(" mm ahead, "); Serial.print(teachH); Serial.println(" mm up");
      return;
    }
    if (line == "undo")  { if (nK > 0) nK--; Serial.print("points: "); Serial.println(nK); return; }
    if (line == "clear") { nK = 0; customSwing = false; Serial.println("cleared (using the built-in swing)"); return; }
    if (line == "list") {
      Serial.print(nK); Serial.println(" points (ahead mm at the current step setting, up mm):");
      for (int i = 0; i < nK; i++) { Serial.print(i + 1); Serial.print(": "); Serial.print(kfS[i] * strideRefMm()); Serial.print(", "); Serial.println(kfH[i]); }
      return;
    }
    if (line == "preview") { previewPath(); return; }
    if (line == "play") {
      if (nK < 1) { Serial.println("No points recorded yet."); return; }
      customSwing = true; teachLeg = 0; haltDrive(); holdStand();
      Serial.println("every leg now uses your taught path. walk / move / remote to try it. playoff = back to the built-in swing");
      return;
    }
    if (line == "playoff") { customSwing = false; Serial.println("built-in swing"); return; }
    if (line == "dump") {
      Serial.println("// paste these over the matching lines in the sketch to keep them after a reboot:");
      Serial.print("int nK = "); Serial.print(nK); Serial.println(";");
      Serial.print("float kfS[MAX_KF] = {"); for (int i = 0; i < nK; i++) { if (i) Serial.print(", "); Serial.print(kfS[i], 3); } Serial.println("};");
      Serial.print("float kfH[MAX_KF] = {"); for (int i = 0; i < nK; i++) { if (i) Serial.print(", "); Serial.print(kfH[i], 1); } Serial.println("};");
      Serial.print("bool  customSwing = "); Serial.print(customSwing ? "true" : "false"); Serial.println(";");
      Serial.print("float trimX[7]     = {0"); for (int l = 1; l <= 6; l++) { Serial.print(", "); Serial.print(trimX[l], 1); } Serial.println("};");
      Serial.print("float trimY[7]     = {0"); for (int l = 1; l <= 6; l++) { Serial.print(", "); Serial.print(trimY[l], 1); } Serial.println("};");
      Serial.print("float trimH[7]     = {0"); for (int l = 1; l <= 6; l++) { Serial.print(", "); Serial.print(trimH[l], 1); } Serial.println("};");
      Serial.print("float liftScale[7] = {1"); for (int l = 1; l <= 6; l++) { Serial.print(", "); Serial.print(liftScale[l], 2); } Serial.println("};");
      return;
    }
    // ---- single-leg tuning: trim <leg> <x|y|h|lift> <value> ----
    if (line == "trims") {
      Serial.println("leg   x(out)  y(fwd)  h(down)  lift");
      for (int l = 1; l <= 6; l++) {
        Serial.print(l); Serial.print("    "); Serial.print(trimX[l], 1); Serial.print("    "); Serial.print(trimY[l], 1);
        Serial.print("    "); Serial.print(trimH[l], 1); Serial.print("     "); Serial.println(liftScale[l], 2);
      }
      return;
    }
    if (line.startsWith("trimclear")) {
      int l = line.substring(9).toInt();
      for (int i = 1; i <= 6; i++) if (l == 0 || l == i) { trimX[i] = trimY[i] = trimH[i] = 0; liftScale[i] = 1; }
      if (!walking) { poseStand(); teachMove(); }
      Serial.println("trims cleared"); return;
    }
    if (line.startsWith("trim")) {
      int l; char what[8]; float v;
      if (sscanf(line.c_str() + 4, "%d %7s %f", &l, what, &v) == 3 && l >= 1 && l <= 6) {
        String w = String(what);
        if      (w == "x")    trimX[l] = constrain(v, -25, 25);
        else if (w == "y")    trimY[l] = constrain(v, -25, 25);
        else if (w == "h")    trimH[l] = constrain(v, -25, 25);
        else if (w == "lift") liftScale[l] = constrain(v, 0.3, 2.0);
        else { Serial.println("Parameter must be x, y, h or lift"); return; }
        if (!walking) { poseStand(); teachMove(); }
        Serial.print("leg "); Serial.print(l); Serial.print(" "); Serial.print(w); Serial.print(" = "); Serial.println(v);
      } else Serial.println("Usage: trim <leg> <x|y|h|lift> <value>   e.g. trim 3 h 4   (trims = list, trimclear [leg])");
      return;
    }
    if (line.startsWith("femurshare")) { femurShare = constrain(line.substring(10).toFloat(), 0, 1); printSettings(); return; }
    if (line.startsWith("walkdrop")) { walkDrop = constrain(line.substring(8).toFloat(), 0, 25); printSettings(); return; }
    if (line.startsWith("bob"))      { bobMm    = constrain(line.substring(3).toFloat(), 0, 20); printSettings(); return; }
    if (line.startsWith("legyaw")) { LEG_YAW_DEG = constrain(line.substring(6).toFloat(), 0, 90); printSettings(); return; }
    if (line == "ripple") { walking = false; stopping = false; ripple = true;  if (waveGait) swingFrac = 1.0 / 3.0; waveGait = false; holdStand(); printSettings(); return; }
    if (line == "tripod") { walking = false; stopping = false; ripple = false; if (waveGait) swingFrac = 1.0 / 3.0; waveGait = false; holdStand(); printSettings(); return; }
    if (line == "wave")   { walking = false; stopping = false; ripple = true;  waveGait = true; swingFrac = 1.0 / 6.0; holdStand(); printSettings(); return; }
    if (line.startsWith("swingfrac")) { swingFrac = constrain(line.substring(9).toFloat(), 0.15, 0.333); printSettings(); return; }
    if (line.startsWith("minreach")) { minReach = constrain(line.substring(8).toFloat(), 0, 40);   printSettings(); return; }
    if (line.startsWith("coxamax"))  { coxaMaxDeg = constrain(line.substring(7).toFloat(), 20, 80); printSettings(); return; }
    if (line.startsWith("shiftmax")) { shiftMax = constrain(line.substring(8).toFloat(), 0, 30);   printSettings(); return; }
    if (line.startsWith("reach"))  { reachX    = constrain(line.substring(5).toFloat(), 30, 110); printSettings(); return; }
    if (line.startsWith("height")) { standDown = constrain(line.substring(6).toFloat(), 90, 165); printSettings(); return; }

    // ---- everything below stops the walk first ----
    if (line == "show")    { printCalibration(); return; }
    if (line == "pose")    { printPose(); return; }
    if (line == "stand")   { haltDrive(); for (int l=0;l<7;l++) for(int j=0;j<3;j++) lastCount[l][j] = -1; standUp(); return; }
    if (line == "copy")    { haltDrive(); copyLeg1(false); return; }
    if (line == "copyall") { haltDrive(); copyLeg1(true);  return; }
    if (line.length() < 3) return;

    int leg = line.charAt(0) - '0';
    char j = line.charAt(1);
    String rest = line.substring(2);

    int joint = -1;
    if (j == 'c') joint = 0;
    else if (j == 'f') joint = 1;
    else if (j == 't') joint = 2;

    if (leg < 1 || leg > 6 || joint < 0) {
      Serial.println("Bad command. Example: 2f60");
      return;
    }
    haltDrive();

    if (rest.startsWith("min")) {
      int us = rest.substring(3).toInt();
      calibrateServo(leg, joint, us, servoMaxUs[leg][joint]);
      Serial.print("min = "); Serial.println(servoMinUs[leg][joint]);
    }
    else if (rest.startsWith("max")) {
      int us = rest.substring(3).toInt();
      calibrateServo(leg, joint, servoMinUs[leg][joint], us);
      Serial.print("max = "); Serial.println(servoMaxUs[leg][joint]);
    }
    else {
      int angle = rest.toInt();
      if (angle >= 0 && angle <= 180) {
        setJoint(leg, joint, angle);
        Serial.print("leg "); Serial.print(leg); Serial.print(" "); Serial.print(j);
        Serial.print(" -> "); Serial.println(angle);
      } else {
        Serial.println("Bad angle (0-180).");
      }
    }
  }
}