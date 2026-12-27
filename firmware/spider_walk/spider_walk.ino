/* Spider walk and car - 4 legs, 12 servos on a PCA9685, 4 wheel motors, FlySky or typed commands.

   Gait and leg math: SunFounder crawling robot (panerqiang) and Spiderbot V2,
   with a shorter stride. Rewritten around it: start-up, stand/sit, calibration, limits, control.

   Board:  Waveshare ESP32-S3-Nano (Arduino Nano ESP32, "By Arduino pin")
   Servos: PCA9685 at 0x40 on SDA/SCL
   FlySky: arrives by radio from the separate ESP32 running spider_flysky_tx

   At power-up it waits 3 s, sets the X and stands, once you have typed "save" and
   "auto 1". Before that, servos stay OFF until you type "stand" or "cal".

   Typed commands, 115200 baud, newline:
     cal        calibration pose: thighs level, shins straight down, legs diagonal
     t 5 3      set channel 5's servo angle in that pose (live)     trims   list them
     gain 1.1   servo degrees per real degree            auto 1  stand at power-up (0 = off)
     push 5     thighs under load press down 5 more degrees, against sagging
     lift 30    how high a foot lifts, mm
     step 36    stride length, mm (type it while standing in the X or with servos off)
     flipw 1  flipt 1   reverse the FlySky walk / turn stick
     save       keep trims, gain, push, lift, step, flips and auto through a power cycle
     stand  sit
     f 2  b 2   forward / back 2 steps      l 1  r 1   turn left / right
     spd 0.6    speed, 0.2 to 1.5
     swing 8    speed of a foot in the air, 3 to 10     body 2  speed of the body push, 1 to 4
     rc         show the FlySky channels
     fold 53    how far the thighs lift the folded legs before standing up, 30 to 53 degrees
                (front left servo is at its limit just above that)
     x          servos and wheels OFF now, even mid-step. The robot will drop.

     car        shins out, wheels on the floor ("stand" goes back)
     m 0        spin motor 0 for 1 s to see which wheel it is   m 0 -120  the other way, power 120
     mall       spin all four for 3 s                       mall -120
     wheel 1 0 -1   leg 1 has motor 0, turning backwards        power 180  top wheel power, to 255
     bal 0 40 60    motor 0 just turns at power 40 and matches the others at 60
     carpose 25 30  thighs 25 degrees below level, shins 30 below level (live), all legs
     carleg 1 29 40 the same for one leg (0 right front, 1 right back, 2 left front, 3 left back)

   FlySky: CH5 knob = stand / sit, CH6 knob = spider / car.
   Right stick = walk or drive, and turn. Left stick left/right = turn, or slide sideways as a car.
   As a car, left stick up/down = strength of the two fast motors: up if it won't push, down if it pulls crooked.
   After power-up CH5 must be seen in the sit position before it can stand.      */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define PCA9685_ADDR 0x40
#define RADIO_CH     1        // same number in spider_flysky_tx
#define CH_WALK      2        // FlySky channel numbers, counted from 1
#define CH_TURN      1        // right stick, left / right
#define CH_TURN2     4        // left stick does the same
#define CH_BOOST     3        // left stick up / down, it stays where you leave it
#define CH_STAND     5
#define CH_CAR       6        // low = spider, high = car, middle = no change
#define DEADBAND     150

/* Legs: 0 right front, 1 right back, 2 left front, 3 left back. The Nano side is
   the front, which is the original design turned around.                         */
const int servo_pin[4][3] = {{13, 14, 12}, {9, 10, 8}, {1, 2, 0}, {5, 6, 4}};  // thigh, knee, hip
#define LEG_DIR -1        // thighs and knees turn the opposite way from the original's
#define HIP_DIR  1        // hips turn the original way (tested on the robot, back legs)

/* Pulse counts at -90, -45, 0, 90, 135 degrees. This table is the one from the
   original design, so use "cal" and the trims to fit it to this robot.         */
const int CAL_ANGLE[5] = {-90, -45, 0, 90, 135};
const int cal_table[16][5] = {
  {145, 253, 360, 577, -1}, {618, 502, 385, 155, -1}, {-1, 573, 470, 262, 155}, {-1, -1, -1, -1, -1},
  {163, 267, 370, 590, -1}, {175, 284, 393, 630, -1}, {-1, 155, 257, 475, 590}, {-1, -1, -1, -1, -1},
  {145, 251, 357, 575, -1}, {610, 503, 395, 187, -1}, {-1, 605, 490, 275, 160}, {-1, -1, -1, -1, -1},
  {173, 282, 390, 610, -1}, {163, 265, 367, 590, -1}, {-1, 165, 270, 487, 605}, {-1, -1, -1, -1, -1}};
const float TRIM_MAX = 75;                       // hips sit about 45 off at servo centre
const float PULSE_MIN = 123, PULSE_MAX = 614;   // 500 and 2500 us at 60 Hz
const float KNEE_PULSE_MAX = 675;                // 2750 us. Knees 6 and 14 still follow at 2800 (tested in the air). Below 500 a servo goes limp

/* Wheel motors, two TB6612. Same pins as hardware_test ------------------------*/
const int MOT_IN1[4] = {D2, D4, D6, D8}, MOT_IN2[4] = {D3, D5, D7, D9}, MOT_PWM[4] = {A0, A1, A3, A6};
const int WHEEL_MIN = 60, WHEEL_RAMP = 15;      // weakest useful power, change per 20 ms
const int WHEEL_KICK = 110;                      // short push that gets a motor turning when it runs on low power
struct Wheels { int8_t motor[4], dir[4]; int16_t top; };
Wheels wheels = {{0, 1, 2, 3}, {1, 1, 1, 1}, 180};   // per leg. dir 1 = clockwise seen from the foot tip
struct Balance { int16_t lo[4], hi[4]; };           // per motor: power where it just turns, power at full stick
Balance bal = {{60, 60, 60, 60}, {255, 255, 255, 255}};
volatile float wheel_boost = 0;                      // 0 to 1, extra power for the fast motors (left stick up)
const int WHEEL_FAST = 170;                          // a motor balanced below this at full stick is a fast one
volatile int wheel_want[4], wheel_now[4];            // per motor, -255 to 255
volatile uint32_t wheel_fresh = 0, test_until = 0;
volatile int test_motor = 0, test_power = 0;
struct Body { float x, y, turn; };                   // mm to the right, mm ahead, radians to the left. Up here for the Arduino builder
struct CarPose { float thigh[4], shin[4]; };         // per leg, degrees below level. The real joints differ from leg to leg
CarPose car_pose = {{5, 5, 5, 5}, {20, 20, 20, 20}};

/* Robot size, mm ------------------------------------------------------------*/
const float length_a = 54.45, length_b = 92.05, length_c = 45.65, length_side = 61.6;
const float z_default = length_b;   // standing height
float z_up = 62;                    // foot height while a leg swings ("lift" sets it)
const float z_sit     = 64;         // sitting height
const float x_default = 58, x_offset = 0;    // 70.8 in the original. Closer feet load the thigh servos less
const float x_stand   = 52;         // X stance: thigh and knee share the weight, so the feet don't push outward
const float y_start = 0;
float y_step = 36;                  // 70 in the original. Long strides made it collapse ("step" sets it)

const float spot_turn_speed = 4, stand_seat_speed = 1;
const float shuffle_speed = 5;      // the one foot in the air while the feet change places
float leg_move_speed = 8;           // walking swing ("swing" sets it). 8 may be faster than the servos can turn
float body_move_speed = 2;          // all four feet pushing the body ("body" sets it)
const float KEEP = 255, pi = 3.1415926;

float turn_x0, turn_y0, turn_x1, turn_y1;   // foot spots for turning, they follow the stride

/* State ---------------------------------------------------------------------*/
enum Mode { OFF, CAL, SITTING, STANDING, CAR };
volatile Mode mode = OFF;
volatile bool leg_on[4] = {false, false, false, false};
volatile float site_now[4][3], site_expect[4][3];
float temp_speed[4][3];
float move_speed = 1, speed_multiple = 0.9, typed_speed = 0.9;
float trim_deg[16] = {0}, gain = 1.35;   // measured from photos
float push = 0;                          // extra degrees down for thighs that carry weight
bool auto_stand = false;
bool x_walk = true;                       // walk from X to X, one round of four feet per flick ("gait 0" = the old walk)
volatile uint32_t frames = 0;             // counts the 50 Hz servo updates
bool flip_walk = false, flip_turn = false;   // reverse a FlySky stick
volatile uint32_t limit_hits = 0;
volatile int limit_ch = -1;
volatile bool reach_stop = false;
bool driver_ok = false;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_ADDR);
Preferences prefs;
SemaphoreHandle_t lock_;

void set_stride(float mm)
{
  y_step = mm;
  float a = sqrt(pow(2 * x_default + length_side, 2) + pow(y_step, 2));
  float b = 2 * (y_start + y_step) + length_side;
  float c = sqrt(pow(2 * x_default + length_side, 2) + pow(2 * y_start + y_step + length_side, 2));
  float alpha = acos((pow(a, 2) + pow(b, 2) - pow(c, 2)) / 2 / a / b);
  turn_x1 = (a - length_side) / 2;
  turn_y1 = y_start + y_step / 2;
  turn_x0 = turn_x1 - b * cos(alpha);
  turn_y0 = b * sin(alpha) - turn_y1 - length_side;
}

bool car_angles_ok(float thigh, float shin) { return thigh >= -10 && thigh <= 50 && shin >= 0 && shin <= 60 && shin >= thigh - 15; }   // NaN fails too

/* The car pose bends the knees past straight, which no foot position can describe.
   So getting in and out of it turns the joints directly, all of them in step.     */
volatile bool joint_mode = false;
volatile float joint_mix = 1, joint_step = 0.0125;   // 1.6 s from pose to pose
float joint_from[4][3], joint_to[4][3];              // thigh degrees below level, knee angle (180 = straight), hip
float fold_up = 53;                                  // "fold": thighs this far above level while the knees fold
const float FOLD_LESS[4] = {0, 0, 5, 0};             // the left front thigh servo went limp at 533 us, so that leg folds less

/* Servo output --------------------------------------------------------------*/
float pulse_for(int ch, float deg)
{
  const int *p = cal_table[ch];
  int lo = 0, hi = 4;
  while (lo < 4 && p[lo] < 0) lo++;
  while (hi > lo && p[hi] < 0) hi--;
  float want = deg;
  bool far_knee = ch == 6 || ch == 14;
  deg = constrain(deg, CAL_ANGLE[lo] - 15.0f, CAL_ANGLE[hi] + (far_knee ? 40.0f : 15.0f));
  int s = lo;
  while (s < hi - 1 && deg >= CAL_ANGLE[s + 1]) s++;
  float pulse = p[s] + (deg - CAL_ANGLE[s]) * (p[s + 1] - p[s]) / (CAL_ANGLE[s + 1] - CAL_ANGLE[s]);
  float out = constrain(pulse, PULSE_MIN, far_knee ? KNEE_PULSE_MAX : PULSE_MAX);
  if (fabs(deg - want) > 0.5 || fabs(out - pulse) > 0.5) { limit_hits = limit_hits + 1; limit_ch = ch; }
  return out;
}

/* off = real degrees away from the calibration pose */
void write_joint(int ch, float off)
{
  if (isnan(off)) { limit_hits = limit_hits + 1; limit_ch = ch; return; }
  pwm.setPWM(ch, 0, (int)(pulse_for(ch, trim_deg[ch] + (ch % 4 == 0 ? HIP_DIR : LEG_DIR) * gain * off) + 0.5));
}

void all_off(void)
{
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096);
}

void polar_to_servo(int leg, float alpha, float beta, float gamma, float load)
{
  gamma = (leg == 0 || leg == 3) ? gamma - 45 : 45 - gamma;
  write_joint(servo_pin[leg][0], 90 - alpha + push * load);
  write_joint(servo_pin[leg][1], 90 - beta);
  write_joint(servo_pin[leg][2], gamma);
}

/* Servo board health: 0 fine, 1 no answer on SDA/SCL, 2 it lost power and reset */
int board_state(void)
{
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write((uint8_t)0);                              // MODE1, sleep bit is set after a reset
  if (Wire.endTransmission() != 0) return 1;
  if (Wire.requestFrom((int)PCA9685_ADDR, 1) != 1) return 1;
  return (Wire.read() & 0x10) ? 2 : 0;
}

void bus_restart(void) { Wire.end(); Wire.begin(); Wire.setTimeOut(10); }

/* Before every update. A short glitch is retried, anything longer stops the robot */
volatile uint32_t bus_glitches = 0;
volatile int board_fault = 0;
bool board_ok(void)
{
  static int bad = 0;
  int st = board_state();
  if (st == 0) { bad = 0; return true; }
  bus_glitches = bus_glitches + 1;
  if (st == 1 && ++bad < 5) { bus_restart(); return false; }
  bad = 0;
  mode = OFF;
  for (int i = 0; i < 4; i++) leg_on[i] = false;
  driver_ok = false;
  board_fault = st;
  return false;
}

bool start_board(void)
{
  if (board_state() == 1) bus_restart();
  driver_ok = board_state() != 1;
  if (driver_ok) { pwm.begin(); pwm.setPWMFreq(60); all_off(); }
  return driver_ok;
}

/* "bus": 10 s wire test, only when the servos are off. Wiggle the wires during it */
void bus_test(void)
{
  if (mode != OFF) { Serial.println("Type x first"); return; }
  int good = 0, none = 0, reset = 0;
  if (!driver_ok) start_board();
  for (int t = 0; t < 1000; t++)
  {
    int st = board_state();
    if (st == 0) good++;
    else if (st == 1) { none++; bus_restart(); }
    else { reset++; start_board(); }
    if (t % 100 == 99) Serial.printf("%2d s  good %d  no answer %d  lost power %d\n", t / 100 + 1, good, none, reset);
    delay(10);
  }
}

/* "reach": does one knee servo keep turning past its normal end? Only that servo is on.
   It goes to the normal end, waits, then creeps on by up to 300 us and switches off. */
void reach_test(int leg, int extra)
{
  if (mode != OFF) { Serial.println("Type x first"); return; }
  if (!driver_ok && !start_board()) { Serial.println("No servo driver"); return; }
  int ch = servo_pin[leg][1];
  bool up = cal_table[ch][4] > cal_table[ch][2];
  reach_stop = false;
  Serial.printf("Knee of leg %d, %d us past its end\n", leg, extra);
  for (int t = 0; t < 1000 + extra * 5 + 1500 && !reach_stop; t += 20)
  {
    float past = constrain((t - 1000) / 5.0f, 0.0f, (float)extra) * 0.24576f;   // 60 Hz, 4096 counts
    pwm.setPWM(ch, 0, (int)(up ? PULSE_MAX + past : PULSE_MIN - past));
    for (int k = 0; k < 20; k++) { if (read_line()) busy_line(); delay(1); }
  }
  all_off();
  Serial.println("Knee off");
}

float joint_now(int leg, int j) { return joint_from[leg][j] + joint_mix * (joint_to[leg][j] - joint_from[leg][j]); }

/* 50 Hz: move every foot toward its target in a straight line */
void servo_service(void)
{
  float alpha, beta, gamma;
  frames = frames + 1;
  xSemaphoreTake(lock_, portMAX_DELAY);
  if (mode != OFF && !board_ok()) { xSemaphoreGive(lock_); return; }
  if (mode == CAL)
  {
    for (int i = 0; i < 4; i++)
      if (leg_on[i])
      {
        write_joint(servo_pin[i][0], 0);
        write_joint(servo_pin[i][1], 0);
        write_joint(servo_pin[i][2], 0);
      }
  }
  else if (mode != OFF)
  {
    if (joint_mode) joint_mix = joint_mix + joint_step < 1 ? joint_mix + joint_step : 1;
    for (int i = 0; i < 4; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        if (fabs(site_now[i][j] - site_expect[i][j]) >= fabs(temp_speed[i][j]) && temp_speed[i][j] != 0)
          site_now[i][j] = site_now[i][j] + temp_speed[i][j];
        else
          site_now[i][j] = site_expect[i][j];
      }
      if (!leg_on[i]) continue;
      if (joint_mode)
      {
        polar_to_servo(i, 90 - joint_now(i, 0), joint_now(i, 1), joint_now(i, 2), 1);
        continue;
      }
      cartesian_to_polar(alpha, beta, gamma, site_now[i][0], site_now[i][1], site_now[i][2]);
      polar_to_servo(i, alpha, beta, gamma, constrain((site_now[i][2] - z_up) / (z_default - z_up), 0.0f, 1.0f));
    }
  }
  xSemaphoreGive(lock_);
}

/* Wheels. They stop by themselves if nothing has steered them for 300 ms. */
void wheel_out(int m, int power)
{
  digitalWrite(MOT_IN1[m], power > 0 ? HIGH : LOW);
  digitalWrite(MOT_IN2[m], power < 0 ? HIGH : LOW);
  analogWrite(MOT_PWM[m], abs(power));
}

/* The motors differ in speed. This turns a wanted speed (-255 to 255) into that motor's power */
int wheel_power(int m, int want)
{
  int n = abs(want), lo = bal.lo[m], hi = bal.hi[m];
  if (hi < WHEEL_FAST) { lo += wheel_boost * lo; hi += wheel_boost * (255 - hi); }
  int p = n <= WHEEL_MIN ? n * lo / WHEEL_MIN : lo + (n - WHEEL_MIN) * (hi - lo) / (255 - WHEEL_MIN);
  return want < 0 ? -p : p;
}

/* A motor that is balanced down to low power may not start by itself: push it for 0.1 s */
int with_kick(int m, int power)
{
  static int was[4]; static uint32_t since[4];
  int way = (power > 0) - (power < 0);
  if (way != was[m]) { was[m] = way; since[m] = millis(); }
  if (way == 0 || bal.hi[m] >= WHEEL_KICK || millis() - since[m] >= 100) return power;
  return way * max(abs(power), WHEEL_KICK);
}

void wheel_service(void)
{
  bool testing = (int32_t)(test_until - millis()) > 0;
  bool steered = mode == CAR && millis() - wheel_fresh < 300;
  for (int m = 0; m < 4; m++)
  {
    if (testing || mode != CAR) wheel_now[m] = 0;
    else wheel_now[m] = wheel_now[m] + constrain((steered ? wheel_want[m] : 0) - wheel_now[m], -WHEEL_RAMP, WHEEL_RAMP);
    if (testing) wheel_out(m, m == test_motor || test_motor == 4 ? test_power : 0);      // raw, not balanced
    else         wheel_out(m, with_kick(m, wheel_power(m, wheel_now[m])));
  }
}

/* go, turn, side: -1 to 1. Omni wheels in an X, each one rolls sideways to its leg */
void drive(float go, float turn, float side)
{
  float v[4] = {go - side - turn, go + side - turn, -go - side - turn, -go + side - turn};
  float most = 1;
  for (int i = 0; i < 4; i++) if (fabs(v[i]) > most) most = fabs(v[i]);
  for (int i = 0; i < 4; i++)
  {
    float u = v[i] / most * wheels.dir[i];
    wheel_want[wheels.motor[i]] = fabs(u) < 0.05 ? 0 : (int)((u > 0 ? WHEEL_MIN : -WHEEL_MIN) + u * (wheels.top - WHEEL_MIN));
  }
  wheel_fresh = millis();
}

void servo_task(void *)
{
  TickType_t last = xTaskGetTickCount();
  for (;;) { servo_service(); wheel_service(); vTaskDelayUntil(&last, pdMS_TO_TICKS(20)); }
}

/* Motion helpers ------------------------------------------------------------*/
void set_site(int leg, float x, float y, float z)
{
  float target[3] = {x, y, z}, d[3], len = 0;
  xSemaphoreTake(lock_, portMAX_DELAY);
  for (int j = 0; j < 3; j++)
  {
    d[j] = target[j] == KEEP ? 0 : target[j] - site_now[leg][j];
    len += d[j] * d[j];
  }
  len = sqrt(len);
  for (int j = 0; j < 3; j++)
  {
    temp_speed[leg][j] = len > 0 ? d[j] / len * move_speed * speed_multiple : 0;
    if (target[j] != KEEP) site_expect[leg][j] = target[j];
  }
  xSemaphoreGive(lock_);
}

bool arrived(void)
{
  if (joint_mode && joint_mix < 1) return false;
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 3; j++)
      if (site_now[i][j] != site_expect[i][j]) return false;
  return true;
}

void wait_all_reach(void)
{
  while (mode != OFF && !arrived()) { if (read_line()) busy_line(); delay(1); }
}

/* Put the model in the X pose without moving anything */
void reset_pose(float z)
{
  xSemaphoreTake(lock_, portMAX_DELAY);
  joint_mode = false;
  for (int i = 0; i < 4; i++)
  {
    site_expect[i][0] = x_stand;
    site_expect[i][1] = x_stand;                   // 45 degree X
    site_expect[i][2] = z;
    for (int j = 0; j < 3; j++) { site_now[i][j] = site_expect[i][j]; temp_speed[i][j] = 0; }
  }
  xSemaphoreGive(lock_);
}

void kill_servos(void)
{
  xSemaphoreTake(lock_, portMAX_DELAY);
  mode = OFF;
  reach_stop = true;
  test_until = 0;
  for (int i = 0; i < 4; i++) leg_on[i] = false;
  all_off();
  xSemaphoreGive(lock_);
  Serial.println("Servos OFF");
}

/* Switch legs on one at a time so 12 servos don't start together */
bool wake(Mode m)
{
  if (!driver_ok && !start_board()) { Serial.println("No servo driver at 0x40. Check SDA/SCL and 3V3."); return false; }
  mode = m;
  for (int i = 0; i < 4 && mode != OFF; i++)
  {
    leg_on[i] = true;
    for (int t = 0; t < 350 && mode != OFF; t++) { if (read_line()) busy_line(); delay(1); }
  }
  return mode != OFF;
}

/* Move the feet to new y positions one at a time. The body leans away from each
   foot before it lifts, so the other three always hold it (18 mm margin).       */
const float LEAN = 20;
void lean_from(int leg, const float x[4], const float y[4], float z)
{
  for (int i = 0; i < 4; i++)
  {
    bool same_side = (i < 2) == (leg < 2), same_end = (i % 2) == (leg % 2);
    set_site(i, x[i] + (same_side ? LEAN : -LEAN), y[i] + (same_end ? LEAN : -LEAN), i == leg ? z : z_default);
  }
  wait_all_reach();
}

void move_feet(float to_x, const float to_y[4])
{
  float x[4], y[4];
  for (int i = 0; i < 4; i++) { x[i] = site_now[i][0]; y[i] = site_now[i][1]; }
  for (int leg = 0; leg < 4; leg++)
  {
    if (y[leg] == to_y[leg] && x[leg] == to_x) continue;
    move_speed = body_move_speed;
    if (mode == STANDING) lean_from(leg, x, y, z_default);
    move_speed = shuffle_speed;                       // only this foot moves now, and it carries nothing
    if (mode == STANDING) lean_from(leg, x, y, z_up);
    x[leg] = to_x; y[leg] = to_y[leg];
    if (mode == STANDING) lean_from(leg, x, y, z_up);
    if (mode == STANDING) lean_from(leg, x, y, z_default);
  }
  move_speed = body_move_speed;
  for (int i = 0; i < 4 && mode == STANDING; i++) set_site(i, to_x, to_y[i], z_default);
  wait_all_reach();
}

bool in_x(void) { return site_now[0][1] == x_stand && site_now[2][1] == x_stand; }

void go_walk_stance(void)
{
  const float to[4] = {y_start + y_step, y_start + y_step, y_start, y_start};
  if (in_x()) move_feet(x_default, to);
}

/* Wait for the next 50 Hz servo update. False once the servos are off */
bool next_frame(void)
{
  uint32_t was = frames;
  while (mode != OFF && frames == was) { if (read_line()) busy_line(); delay(1); }
  return mode != OFF;
}

/* The X walk: from the X into the X. The body leans off each foot, the foot steps, and all
   four have moved once. Stopping needs no extra foot swapping, so one flick is one move.   */
Body body_at = {0, 0, 0};                              // where the body is, seen from the middle of the feet
const float X_AHEAD = 45, X_TURN = 0.38;               // one round: mm, radians (22 degrees)
const float X_MARGIN = 20;                             // mm the body stays inside the three feet that hold it

float ease(float t) { t = constrain(t, 0.0f, 1.0f); return t * t * (3 - 2 * t); }

void put_body(const float foot[4][2], Body b, int up, float height)
{
  float c = cos(b.turn), s = sin(b.turn);
  xSemaphoreTake(lock_, portMAX_DELAY);
  for (int leg = 0; leg < 4; leg++)
  {
    float dx = foot[leg][0] - b.x, dy = foot[leg][1] - b.y;
    float at[3] = {(leg < 2 ? 1 : -1) * (c * dx + s * dy) - length_side / 2,
                   (leg % 2 ? -1 : 1) * (c * dy - s * dx) - length_side / 2,
                   leg == up ? z_default - height : z_default};
    for (int j = 0; j < 3; j++) { site_now[leg][j] = site_expect[leg][j] = at[j]; temp_speed[leg][j] = 0; }
  }
  xSemaphoreGive(lock_);
}

void x_feet(float foot[4][2])
{
  for (int leg = 0; leg < 4; leg++)
  {
    foot[leg][0] = (leg < 2 ? 1 : -1) * (length_side / 2 + x_stand);
    foot[leg][1] = (leg % 2 ? -1 : 1) * (length_side / 2 + x_stand);
  }
}

void lean_body(const float foot[4][2], Body to)
{
  Body from = body_at;
  float far = hypot(to.x - from.x, to.y - from.y) + fabs(to.turn - from.turn) * 117;   // 117 mm from the middle to a foot
  int n = ceil(far / (body_move_speed * speed_multiple));
  for (int i = 1; i <= n && next_frame(); i++)
  {
    float t = ease((float)i / n);
    body_at = {from.x + t * (to.x - from.x), from.y + t * (to.y - from.y), from.turn + t * (to.turn - from.turn)};
    put_body(foot, body_at, -1, 0);
  }
}

/* One round: every foot steps once. Leaves the body leaning, so the next round flows on */
void x_round(float ahead, float turn)
{
  if (mode != STANDING) return;
  if (in_x()) body_at = {0, 0, 0};
  // Which foot goes first: round the body, the way that loads the servos least (simulated)
  const int orders[4][4] = {{1, 3, 2, 0}, {2, 0, 1, 3}, {1, 0, 2, 3}, {0, 1, 3, 2}};   // ahead, back, left, right
  const int *order = orders[turn > 0 ? 2 : turn < 0 ? 3 : ahead < 0 ? 1 : 0];
  float foot[4][2], home[4][2], c = cos(turn), s = sin(turn);
  x_feet(home); x_feet(foot);
  for (int k = 0; k < 4; k++)
  {
    int leg = order[k];
    // The body has to be on the inner side of the line between the two neighbour feet
    const float *a = foot[leg ^ 1], *b = foot[leg ^ 2], *o = foot[leg ^ 3];
    float nx = b[1] - a[1], ny = a[0] - b[0], len = hypot(nx, ny);
    if ((o[0] - a[0]) * nx + (o[1] - a[1]) * ny < 0) len = -len;
    nx /= len; ny /= len;
    float part = (k + 0.5) / 4;
    Body to = {0, ahead * part, turn * part};
    float inside = (to.x - a[0]) * nx + (to.y - a[1]) * ny;
    if (inside < X_MARGIN) { to.x += nx * (X_MARGIN - inside); to.y += ny * (X_MARGIN - inside); }
    lean_body(foot, to);

    float x0 = foot[leg][0], y0 = foot[leg][1], x1 = c * home[leg][0] - s * home[leg][1], y1 = s * home[leg][0] + c * home[leg][1] + ahead;
    float up = z_default - z_up;
    int n = ceil((hypot(x1 - x0, y1 - y0) + 2 * up) / (leg_move_speed * speed_multiple) * 1.3);   // 1.3 keeps the servos no faster than in the old walk
    for (int i = 1; i <= n && next_frame(); i++)
    {
      float t = (float)i / n, go = ease((t - 0.2) / 0.6);
      foot[leg][0] = x0 + go * (x1 - x0); foot[leg][1] = y0 + go * (y1 - y0);
      put_body(foot, body_at, leg, i == n ? 0 : up * ease((t < 0.5 ? t : 1 - t) / 0.45));
    }
    if (mode == OFF) return;
  }
  // The feet are an X again, further on: count from its middle
  float dx = body_at.x, dy = body_at.y - ahead;
  body_at = {c * dx + s * dy, c * dy - s * dx, body_at.turn - turn};
}

/* Stick let go: only the body moves back to the middle, the feet are already in the X */
void x_stop(void)
{
  if (mode != STANDING || in_x()) return;
  float foot[4][2];
  x_feet(foot);
  lean_body(foot, {0, 0, 0});
  if (mode == STANDING) reset_pose(z_default);         // exactly the X
}

/* Turn all joints from where they are to new angles, in step. KEEP leaves a joint alone */
void turn_joints(const float to[4][3], float seconds)
{
  xSemaphoreTake(lock_, portMAX_DELAY);
  for (int leg = 0; leg < 4; leg++)
  {
    float now[3], alpha, beta, gamma;
    if (joint_mode) for (int j = 0; j < 3; j++) now[j] = joint_now(leg, j);
    else
    {
      cartesian_to_polar(alpha, beta, gamma, site_now[leg][0], site_now[leg][1], site_now[leg][2]);
      now[0] = 90 - alpha; now[1] = beta; now[2] = gamma;
    }
    for (int j = 0; j < 3; j++) { joint_from[leg][j] = now[j]; joint_to[leg][j] = to[leg][j] == KEEP ? now[j] : to[leg][j]; }
  }
  joint_step = 0.02 / seconds;
  joint_mix = 0;
  joint_mode = true;
  xSemaphoreGive(lock_);
  wait_all_reach();
}

void turn_all(float thigh, float knee, float hip, float seconds)
{
  float to[4][3];
  for (int leg = 0; leg < 4; leg++) { to[leg][0] = thigh; to[leg][1] = knee; to[leg][2] = hip; }
  turn_joints(to, seconds);
}

const float KEEP_ALL[4][3] = {{KEEP, KEEP, KEEP}, {KEEP, KEEP, KEEP}, {KEEP, KEEP, KEEP}, {KEEP, KEEP, KEEP}};

void sit_angles(float &thigh, float &knee)
{
  float alpha, gamma;
  cartesian_to_polar(alpha, knee, gamma, x_stand, x_stand, z_sit);
  thigh = 90 - alpha;
}

/* Get the feet under the body without dragging them there. The body sinks onto its belly while
   the feet already start to come in, they skim in above the floor, and the legs press straight up.
   The thighs then have half the load of pulling the feet in while standing on them, and the green
   tips touch the floor instead of the wheels, which roll away sideways.                         */
const float SKIM = 25;                                 // lowest point of a leg in the air, mm below the thigh joint. The belly is 35 below
float leg_depth(float lean)                            // how far the shin or wheel reaches below the knee, "lean" = shin angle below level
{
  float r = lean * pi / 180, wheel = (length_b - 17) * sin(r) + 19 * cos(r), tip = length_b * sin(r);   // wheel: 17 mm from the tip, 19 mm radius (by eye)
  return wheel > tip ? wheel : tip;
}

float fold_top(int leg) { return FOLD_LESS[leg] - fold_up - push; }   // push is for thighs under load, these are not

void glide_in(float knee)
{
  const int n = 110, down = 70;                        // 2.2 s for the feet, the body is down after 1.4
  float thigh[4], hip[4], lean[4], depth[4];
  turn_joints(KEEP_ALL, 0.02);                         // read the present angles
  for (int leg = 0; leg < 4; leg++)
  {
    thigh[leg] = joint_now(leg, 0); hip[leg] = joint_now(leg, 2);
    lean[leg] = 180 + thigh[leg] - joint_now(leg, 1);
    depth[leg] = length_a * sin(thigh[leg] * pi / 180) + leg_depth(lean[leg]);
  }
  for (int i = 1; i <= n && next_frame(); i++)
  {
    float in = ease(0.8f * i / n) / ease(0.8f), sink = ease((float)i / down);   // still moving at the end, so there is no pause before the push up
    xSemaphoreTake(lock_, portMAX_DELAY);
    for (int leg = 0; leg < 4; leg++)
    {
      float top = fold_top(leg), now = lean[leg] + in * (180 + top - knee - lean[leg]);
      float up = (depth[leg] + sink * (SKIM - depth[leg]) - leg_depth(now)) / length_a;
      float t = up <= -1 ? -90 : up >= 1 ? 90 : asin(up) * 180 / pi;
      if (t < top) t = top;
      joint_from[leg][0] = joint_to[leg][0] = t;
      float k = 180 + t - now;
      joint_from[leg][1] = joint_to[leg][1] = k > knee ? k : knee;   // never tighter than folded
      joint_from[leg][2] = joint_to[leg][2] = hip[leg] + in * (45 - hip[leg]);
    }
    xSemaphoreGive(lock_);
  }
}

void tuck(void)
{
  float thigh, knee;
  sit_angles(thigh, knee);
  glide_in(knee);
  if (mode != OFF) turn_all(thigh, knee, 45, 1.0);
  if (mode != OFF) reset_pose(z_sit);                  // same place, now as foot positions
}

/* From sitting to the car pose */
void car_joints(void)
{
  float to[4][3];
  for (int leg = 0; leg < 4; leg++) { to[leg][0] = car_pose.thigh[leg]; to[leg][1] = 180 + car_pose.thigh[leg] - car_pose.shin[leg]; to[leg][2] = 45; }
  turn_joints(to, 1.6);
}

void sit(void)
{
  if (mode != STANDING && mode != CAR) return;
  bool was_car = mode == CAR;
  Serial.println("Sit");
  if (was_car)
  {
    mode = SITTING;                                    // wheels stop here
    tuck();
    return;
  }
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4; leg++) set_site(leg, KEEP, KEEP, z_sit);
  wait_all_reach();
  if (mode != OFF) mode = SITTING;
}

/* Always ends high in the X, however the legs were: first the belly goes down and the legs fold */
void stand(void)
{
  if (mode == STANDING && in_x()) return;
  Serial.println("Stand");
  if (mode == STANDING || mode == CAR || mode == SITTING) { mode = SITTING; tuck(); }
  else
  {
    if (mode == CAL) kill_servos();
    float thigh, knee;
    sit_angles(thigh, knee);
    reset_pose(z_sit);
    for (int leg = 0; leg < 4; leg++) { joint_from[leg][0] = joint_to[leg][0] = fold_top(leg); joint_from[leg][1] = joint_to[leg][1] = knee; joint_from[leg][2] = joint_to[leg][2] = 45; }
    joint_mix = 1;
    joint_mode = true;                                 // each leg wakes up folded, off the floor
    if (!wake(SITTING)) return;
    turn_all(thigh, knee, 45, 1.2);
    if (mode != OFF) reset_pose(z_sit);
  }
  if (mode == OFF) return;
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4 && mode != OFF; leg++) set_site(leg, x_stand, x_stand, z_default);
  wait_all_reach();
  if (mode != OFF) mode = STANDING;
}

void car(void)
{
  if (mode == CAR) return;
  if (mode == STANDING) sit();
  if (mode != SITTING) { Serial.println("Type stand first"); return; }
  Serial.println("Car");
  for (int leg = 0; leg < 4; leg++) set_site(leg, x_stand, x_stand, z_sit);   // from a walk the feet are not in the X yet
  wait_all_reach();
  if (mode == OFF) return;
  car_joints();
  if (mode == OFF) return;
  drive(0, 0, 0);
  mode = CAR;
}

/* One step at a time, so "x" ends the whole command */
bool rc_live(void);

void walk(char dir, int n)
{
  if (mode != STANDING) { Serial.println("Type stand first"); return; }
  uint32_t missed = bus_glitches, began = millis();
  if (!x_walk) go_walk_stance();
  for (int i = 0; i < n && mode == STANDING; i++)
  {
    if (x_walk) x_round(dir == 'f' ? X_AHEAD : dir == 'b' ? -X_AHEAD : 0, dir == 'l' ? X_TURN : dir == 'r' ? -X_TURN : 0);
    else if      (dir == 'f') step_forward(1);
    else if (dir == 'b') step_back(1);
    else if (dir == 'l') turn_left(1);
    else if (dir == 'r') turn_right(1);
  }
  if (!rc_live()) Serial.printf("Walk took %.1f s, missed servo board messages: %u\n", (millis() - began) / 1000.0, (unsigned)(bus_glitches - missed));
}

/* FlySky, sent over ESP-NOW by spider_flysky_tx -------------------------------*/
struct __attribute__((packed)) SpiderPacket { char id[4]; uint16_t ch[6]; };
volatile uint16_t rc_ch[6];
volatile uint32_t rc_last = 0;
volatile bool rc_seen = false;
bool rc_armable = false, rc_driving = false;

bool rc_live(void) { return rc_seen && millis() - rc_last < 300; }

void on_radio(const uint8_t *, const uint8_t *data, int len)
{
  SpiderPacket p;
  if (len != sizeof(p)) return;
  memcpy(&p, data, sizeof(p));
  if (memcmp(p.id, "SPD1", 4)) return;
  for (int i = 0; i < 6; i++) if (p.ch[i] < 880 || p.ch[i] > 2120) return;
  // Without its controller the receiver sends 1500 on every channel: that is no signal
  bool centred = true;
  for (int i = 0; i < 6; i++) if (abs((int)p.ch[i] - 1500) > 5) centred = false;
  if (centred) return;
  for (int i = 0; i < 6; i++) rc_ch[i] = p.ch[i];
  rc_last = millis();
  rc_seen = true;
}

int stick(int channel, bool invert)
{
  int v = constrain((int)rc_ch[channel - 1], 1000, 2000) - 1500;
  return invert ? -v : v;
}

float wheel_stick(int channel, bool invert)
{
  int v = stick(channel, invert);
  return abs(v) < DEADBAND ? 0 : (v - (v > 0 ? DEADBAND : -DEADBAND)) / float(500 - DEADBAND);
}

void rc_control(void)
{
  if (!rc_live())
  {
    if (mode == CAR) drive(0, 0, 0);
    if (rc_driving && millis() - rc_last > 1500) { Serial.println("FlySky lost"); sit(); rc_driving = false; }
    rc_armable = false;
    return;
  }
  int sw = rc_ch[CH_STAND - 1];       // switch or knob: low = sit, high = stand, middle = no change
  if (sw < 1300)
  {
    rc_armable = true;
    if (rc_driving) { sit(); rc_driving = false; }
    return;
  }
  if (!rc_driving)
  {
    if (sw < 1700 || !rc_armable) return;
    rc_armable = false;
    speed_multiple = typed_speed;
    stand();
    rc_driving = mode == STANDING;
    return;
  }
  if (mode != STANDING && mode != CAR) { rc_driving = false; return; }   // "x" was typed: turn CH5 to sit, then stand
  static bool steady = false;         // sticks must be centred once before the wheels may turn
  if (mode == STANDING && rc_ch[CH_CAR - 1] > 1700) { speed_multiple = typed_speed; car(); steady = false; return; }
  if (mode == CAR && rc_ch[CH_CAR - 1] < 1300) { speed_multiple = typed_speed; stand(); return; }
  if (mode == CAR)
  {
    float v[3] = {wheel_stick(CH_WALK, flip_walk), wheel_stick(CH_TURN, flip_turn), wheel_stick(CH_TURN2, false)};
    if (v[0] == 0 && v[1] == 0 && v[2] == 0) steady = true;
    wheel_boost = constrain((rc_ch[CH_BOOST - 1] - 1050) / 900.0f, 0.0f, 1.0f);
    if (steady) drive(v[0], v[1], v[2]); else drive(0, 0, 0);
    return;
  }
  int go = stick(CH_WALK, flip_walk), turn = stick(CH_TURN, flip_turn), turn2 = stick(CH_TURN2, flip_turn);
  if (abs(turn2) > abs(turn)) turn = turn2;
  int most = max(abs(go), abs(turn));
  static uint32_t moved = 0;
  if (most < DEADBAND)
  {
    if (x_walk) x_stop();
    else if (!in_x() && millis() - moved > 1500) stand();   // sticks let go: back up into the X
    return;
  }
  speed_multiple = typed_speed * (0.5 + 0.5 * most / 500.0);
  if (abs(turn) >= abs(go)) walk(turn < 0 ? 'l' : 'r', 1);
  else                      walk(go > 0 ? 'f' : 'b', 1);
  speed_multiple = typed_speed;
  moved = millis();
}

/* Typed commands ------------------------------------------------------------*/
char line_[32];

bool read_line(void)
{
  static uint8_t n = 0;
  while (Serial.available())
  {
    char c = Serial.read();
    if (c == '\r' || c == '\n')
    {
      if (n == 0) continue;
      line_[n] = 0; n = 0;
      return true;
    }
    if (n < sizeof(line_) - 1) line_[n++] = c;
  }
  return false;
}

void busy_line(void)
{
  if (!strcmp(line_, "x")) kill_servos();
  else Serial.println("Busy, only x works mid-move");
}

void show_car(void)
{
  for (int leg = 0; leg < 4; leg++) Serial.printf("carleg %d %.0f %.0f\n", leg, car_pose.thigh[leg], car_pose.shin[leg]);
}

void show_wheels(void)
{
  for (int i = 0; i < 4; i++) Serial.printf("wheel %d %d %d\n", i, wheels.motor[i], wheels.dir[i]);
  for (int m = 0; m < 4; m++) Serial.printf("bal %d %d %d\n", m, bal.lo[m], bal.hi[m]);
  Serial.printf("power %d\n", wheels.top);
}

void run_line(void)
{
  char cmd[8] = ""; float a = 0, b = 0, c = 0;
  int got = sscanf(line_, "%7s %f %f %f", cmd, &a, &b, &c);
  if (!strcmp(cmd, "x")) kill_servos();
  else if (!strcmp(cmd, "stand")) stand();
  else if (!strcmp(cmd, "sit")) sit();
  else if (!strcmp(cmd, "car")) car();
  else if (!strcmp(cmd, "mall") || (!strcmp(cmd, "m") && got > 1 && a >= 0 && a < 4))
  {
    bool all = cmd[1];
    if (mode == SITTING || mode == STANDING) { Serial.println("Type x, cal or car first"); return; }
    float power = all ? a : b;
    test_until = 0;
    test_motor = all ? 4 : (int)a;
    test_power = got > (all ? 1 : 2) ? constrain((int)power, -255, 255) : 150;
    test_until = millis() + (all ? 3000 : 1000);
    if (all) Serial.printf("All motors, power %d, 3 s\n", test_power);
    else     Serial.printf("Motor %d, power %d, 1 s\n", test_motor, test_power);
  }
  else if (!strcmp(cmd, "wheel") && got > 3 && a >= 0 && a < 4 && b >= 0 && b < 4)
  {
    int leg = (int)a, m = (int)b;
    for (int i = 0; i < 4; i++) if (wheels.motor[i] == m) wheels.motor[i] = wheels.motor[leg];   // swap, never two legs on one motor
    wheels.motor[leg] = m; wheels.dir[leg] = c < 0 ? -1 : 1;
    show_wheels();
  }
  else if (!strcmp(cmd, "bal") && got > 3 && a >= 0 && a < 4 && b >= 0 && c >= b && c <= 255)
  {
    bal.lo[(int)a] = (int)b; bal.hi[(int)a] = (int)c;
    show_wheels();
  }
  else if (!strcmp(cmd, "power") && got > 1) { wheels.top = constrain((int)a, WHEEL_MIN, 255); show_wheels(); }
  else if ((!strcmp(cmd, "carpose") && got > 2 && car_angles_ok(a, b)) || (!strcmp(cmd, "carleg") && got > 3 && a >= 0 && a < 4 && car_angles_ok(b, c)))
  {
    bool one = cmd[3] == 'l';
    for (int leg = 0; leg < 4; leg++)
      if (!one || leg == (int)a) { car_pose.thigh[leg] = one ? b : a; car_pose.shin[leg] = one ? c : b; }
    show_car();
    if (mode == CAR) car_joints();
  }
  else if (!strcmp(cmd, "reach") && got > 2 && a >= 0 && a < 4 && b >= 0 && b <= 300) reach_test((int)a, (int)b);
  else if (!strcmp(cmd, "cal"))
  {
    if (mode != OFF && mode != CAL) kill_servos();
    if (mode == OFF && wake(CAL)) Serial.println("Calibration pose. Trim with: t <channel> <degrees>");
  }
  else if (strlen(cmd) == 1 && strchr("fblr", cmd[0])) { walk(cmd[0], got > 1 ? constrain((int)a, 1, 20) : 1); if (x_walk) x_stop(); }
  else if (!strcmp(cmd, "gait") && got > 1)
  {
    if (mode == STANDING && !in_x()) Serial.println("Type stand first");
    else { x_walk = a > 0; Serial.printf("gait %d (not saved yet)\n", x_walk); }
  }
  else if (!strcmp(cmd, "spd") && got > 1) { typed_speed = speed_multiple = constrain(a, 0.2f, 1.5f); Serial.println(typed_speed); }
  else if (!strcmp(cmd, "t") && got > 2 && a >= 0 && a < 16 && cal_table[(int)a][2] > 0)
  {
    trim_deg[(int)a] = constrain(b, -TRIM_MAX, TRIM_MAX);
    Serial.printf("ch %d trim %.1f (not saved yet)\n", (int)a, trim_deg[(int)a]);
  }
  else if (!strcmp(cmd, "gain") && got > 1) { gain = constrain(a, 0.7f, 1.5f); Serial.printf("gain %.2f (not saved yet)\n", gain); }
  else if (!strcmp(cmd, "push") && got > 1) { push = constrain(a, 0.0f, 20.0f); Serial.printf("push %.1f (not saved yet)\n", push); }
  else if (!strcmp(cmd, "lift") && got > 1) { z_up = z_default - constrain(a, 15.0f, 45.0f); Serial.printf("lift %.0f mm (not saved yet)\n", z_default - z_up); }
  else if (!strcmp(cmd, "fold") && got > 1) { fold_up = constrain(a, 30.0f, 53.0f); Serial.printf("fold %.0f (not saved yet)\n", fold_up); }
  else if (!strcmp(cmd, "step") && got > 1)
  {
    if (mode != OFF && !in_x()) { Serial.println("Type stand first"); return; }
    set_stride(constrain(a, 15.0f, 45.0f));
    Serial.printf("step %.0f mm (not saved yet)\n", y_step);
  }
  else if (!strcmp(cmd, "swing") && got > 1) { leg_move_speed = constrain(a, 3.0f, 10.0f); Serial.printf("swing %.1f (not saved yet)\n", leg_move_speed); }
  else if (!strcmp(cmd, "body") && got > 1) { body_move_speed = constrain(a, 1.0f, 4.0f); Serial.printf("body %.1f (not saved yet)\n", body_move_speed); }
  else if (!strcmp(cmd, "auto") && got > 1) { auto_stand = a > 0; Serial.printf("auto %d (not saved yet)\n", auto_stand); }
  else if (!strcmp(cmd, "flipw") && got > 1) { flip_walk = a > 0; Serial.printf("flipw %d (not saved yet)\n", flip_walk); }
  else if (!strcmp(cmd, "flipt") && got > 1) { flip_turn = a > 0; Serial.printf("flipt %d (not saved yet)\n", flip_turn); }
  else if (!strcmp(cmd, "trims"))
  {
    for (int i = 0; i < 16; i++) if (cal_table[i][2] > 0) Serial.printf("t %d %.1f\n", i, trim_deg[i]);
    show_wheels();
    show_car();
    Serial.printf("spd %.2f\nfold %.0f\n", typed_speed, fold_up);
    Serial.printf("swing %.1f\nbody %.1f\n", leg_move_speed, body_move_speed);
    Serial.printf("gain %.2f\npush %.1f\nlift %.0f\nstep %.0f\nflipw %d\nflipt %d\nauto %d\ngait %d\n", gain, push, z_default - z_up, y_step, flip_walk, flip_turn, auto_stand, x_walk);
  }
  else if (!strcmp(cmd, "save"))
  {
    bool ok = prefs.putBytes("trim", trim_deg, sizeof(trim_deg)) == sizeof(trim_deg);
    ok = prefs.putFloat("gain", gain) && prefs.putFloat("push", push) && prefs.putFloat("zup", z_up) && prefs.putFloat("step", y_step) && prefs.putBool("flipw", flip_walk) && prefs.putBool("flipt", flip_turn) && prefs.putBool("auto", auto_stand) && prefs.putBool("gait", x_walk) && ok;
    ok = prefs.putBytes("wheels", &wheels, sizeof(wheels)) == sizeof(wheels) && prefs.putBytes("carl", &car_pose, sizeof(car_pose)) == sizeof(car_pose) && prefs.putFloat("spd", typed_speed) && ok;
    ok = prefs.putFloat("swing", leg_move_speed) && prefs.putFloat("body", body_move_speed) && prefs.putFloat("fold", fold_up) && ok;
    ok = prefs.putBytes("bal", &bal, sizeof(bal)) == sizeof(bal) && ok;
    Serial.println(ok ? "Saved" : "SAVE FAILED");
  }
  else if (!strcmp(cmd, "rc"))
  {
    Serial.print(rc_live() ? "FlySky live:" : "No FlySky signal. Last:");
    for (int i = 0; i < 6; i++) Serial.printf(" %u", rc_ch[i]);
    Serial.println();
  }
  else if (!strcmp(cmd, "bus")) bus_test();
  else Serial.println("cal, t <ch> <deg>, trims, gain <n>, push <deg>, lift <mm>, fold <deg>, gait <0/1>, step <mm>, flipw/flipt <0/1>, auto <0/1>, save, stand, sit, f/b/l/r <n>, spd <n>, swing <n>, body <n>, car, m <0-3> <power>, mall <power>, wheel <leg> <motor> <1/-1>, bal <motor> <low> <high>, power <n>, carpose <thigh> <shin>, carleg <leg> <thigh> <shin>, reach <leg> <us>, rc, bus, x");
}

/* ---------------------------------------------------------------------------*/
void setup()
{
  for (int m = 0; m < 4; m++) { pinMode(MOT_IN1[m], OUTPUT); pinMode(MOT_IN2[m], OUTPUT); wheel_out(m, 0); }
  Serial.begin(115200);
  lock_ = xSemaphoreCreateMutex();

  Wire.begin();
  Wire.setTimeOut(10);
  start_board();

  prefs.begin("spider", false);
  if (prefs.getBytesLength("trim") == sizeof(trim_deg)) prefs.getBytes("trim", trim_deg, sizeof(trim_deg));
  gain = prefs.getFloat("gain", 1.35);
  if (isnan(gain) || gain < 0.7 || gain > 1.5) gain = 1.35;
  push = prefs.getFloat("push", 0);
  if (isnan(push) || push < 0 || push > 20) push = 0;
  z_up = prefs.getFloat("zup", 62);
  if (isnan(z_up) || z_up < z_default - 45 || z_up > z_default - 15) z_up = 62;
  float stride = prefs.getFloat("step", 36);
  set_stride(stride >= 15 && stride <= 45 ? stride : 36);
  flip_walk = prefs.getBool("flipw", false);
  flip_turn = prefs.getBool("flipt", false);
  auto_stand = prefs.getBool("auto", false);
  x_walk = prefs.getBool("gait", true);
  typed_speed = prefs.getFloat("spd", 0.9);
  if (isnan(typed_speed) || typed_speed < 0.2 || typed_speed > 1.5) typed_speed = 0.9;
  speed_multiple = typed_speed;
  leg_move_speed = prefs.getFloat("swing", 8);
  body_move_speed = prefs.getFloat("body", 2);
  if (isnan(leg_move_speed) || leg_move_speed < 3 || leg_move_speed > 10) leg_move_speed = 8;
  if (isnan(body_move_speed) || body_move_speed < 1 || body_move_speed > 4) body_move_speed = 2;
  fold_up = prefs.getFloat("fold", 53);
  if (isnan(fold_up) || fold_up < 30 || fold_up > 53) fold_up = 53;
  float th = prefs.getFloat("cart", 5), sh = prefs.getFloat("cars", 20);   // older versions saved one pose for all legs
  if (!car_angles_ok(th, sh)) { th = 5; sh = 20; }
  for (int leg = 0; leg < 4; leg++) { car_pose.thigh[leg] = th; car_pose.shin[leg] = sh; }
  if (prefs.getBytesLength("carl") == sizeof(car_pose))
  {
    CarPose p; prefs.getBytes("carl", &p, sizeof(p));
    bool good = true;
    for (int leg = 0; leg < 4; leg++) good = good && car_angles_ok(p.thigh[leg], p.shin[leg]);
    if (good) car_pose = p;
  }
  if (prefs.getBytesLength("wheels") == sizeof(wheels))
  {
    Wheels w; prefs.getBytes("wheels", &w, sizeof(w));
    int seen = 0; bool good = w.top >= WHEEL_MIN && w.top <= 255;
    for (int i = 0; i < 4; i++) { good = good && w.motor[i] >= 0 && w.motor[i] < 4 && abs(w.dir[i]) == 1; seen |= 1 << (w.motor[i] & 3); }
    if (good && seen == 15) wheels = w;
  }
  if (prefs.getBytesLength("bal") == sizeof(bal))
  {
    Balance b; prefs.getBytes("bal", &b, sizeof(b));
    bool good = true;
    for (int m = 0; m < 4; m++) good = good && b.lo[m] >= 0 && b.lo[m] <= b.hi[m] && b.hi[m] <= 255;
    if (good) bal = b;
  }
  for (int i = 0; i < 16; i++) if (isnan(trim_deg[i]) || fabs(trim_deg[i]) > TRIM_MAX) trim_deg[i] = 0;

  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(RADIO_CH, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK || esp_now_register_recv_cb(on_radio) != ESP_OK) Serial.println("Radio failed, press RST");

  reset_pose(z_sit);
  xTaskCreatePinnedToCore(servo_task, "servos", 4096, NULL, 2, NULL, 1);
}

void loop()
{
  static uint32_t told = 0, hits = 0;
  static bool started = false;
  if (read_line()) { started = true; run_line(); }      // typing anything cancels the auto stand
  if (!started && millis() > 3000) { started = true; if (auto_stand) stand(); }
  rc_control();
  if (board_fault)
  {
    Serial.println(board_fault == 1 ? "STOPPED: no answer from the servo board. Check SDA/SCL. Legs may still be holding."
                                    : "STOPPED: the servo board lost power and reset.");
    board_fault = 0;
  }
  if (limit_hits != hits && millis() - told > 1000)
  {
    hits = limit_hits; told = millis();
    Serial.printf("Joint limit reached, channel %d\n", limit_ch);
  }
  delay(2);
}

/* Gait: original steps, unchanged -------------------------------------------*/
void turn_left(unsigned int step)
{
  move_speed = spot_turn_speed;
  while (step-- > 0)
  {
    if (site_now[3][1] == y_start)
    {
      //leg 3&1 move
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();

      set_site(0, turn_x1 - x_offset, turn_y1, z_default);
      set_site(1, turn_x0 - x_offset, turn_y0, z_default);
      set_site(2, turn_x1 + x_offset, turn_y1, z_default);
      set_site(3, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();

      set_site(3, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(0, turn_x1 + x_offset, turn_y1, z_default);
      set_site(1, turn_x0 + x_offset, turn_y0, z_default);
      set_site(2, turn_x1 - x_offset, turn_y1, z_default);
      set_site(3, turn_x0 - x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(1, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();

      set_site(0, x_default + x_offset, y_start, z_default);
      set_site(1, x_default + x_offset, y_start, z_up);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();

      set_site(1, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
    else
    {
      //leg 0&2 move
      set_site(0, x_default + x_offset, y_start, z_up);
      wait_all_reach();

      set_site(0, turn_x0 + x_offset, turn_y0, z_up);
      set_site(1, turn_x1 + x_offset, turn_y1, z_default);
      set_site(2, turn_x0 - x_offset, turn_y0, z_default);
      set_site(3, turn_x1 - x_offset, turn_y1, z_default);
      wait_all_reach();

      set_site(0, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(0, turn_x0 - x_offset, turn_y0, z_default);
      set_site(1, turn_x1 - x_offset, turn_y1, z_default);
      set_site(2, turn_x0 + x_offset, turn_y0, z_default);
      set_site(3, turn_x1 + x_offset, turn_y1, z_default);
      wait_all_reach();

      set_site(2, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();

      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_up);
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();

      set_site(2, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
  }
}

void turn_right(unsigned int step)
{
  move_speed = spot_turn_speed;
  while (step-- > 0)
  {
    if (site_now[2][1] == y_start)
    {
      //leg 2&0 move
      set_site(2, x_default + x_offset, y_start, z_up);
      wait_all_reach();

      set_site(0, turn_x0 - x_offset, turn_y0, z_default);
      set_site(1, turn_x1 - x_offset, turn_y1, z_default);
      set_site(2, turn_x0 + x_offset, turn_y0, z_up);
      set_site(3, turn_x1 + x_offset, turn_y1, z_default);
      wait_all_reach();

      set_site(2, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(0, turn_x0 + x_offset, turn_y0, z_default);
      set_site(1, turn_x1 + x_offset, turn_y1, z_default);
      set_site(2, turn_x0 - x_offset, turn_y0, z_default);
      set_site(3, turn_x1 - x_offset, turn_y1, z_default);
      wait_all_reach();

      set_site(0, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();

      set_site(0, x_default + x_offset, y_start, z_up);
      set_site(1, x_default + x_offset, y_start, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();

      set_site(0, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
    else
    {
      //leg 1&3 move
      set_site(1, x_default + x_offset, y_start, z_up);
      wait_all_reach();

      set_site(0, turn_x1 + x_offset, turn_y1, z_default);
      set_site(1, turn_x0 + x_offset, turn_y0, z_up);
      set_site(2, turn_x1 - x_offset, turn_y1, z_default);
      set_site(3, turn_x0 - x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(1, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(0, turn_x1 - x_offset, turn_y1, z_default);
      set_site(1, turn_x0 - x_offset, turn_y0, z_default);
      set_site(2, turn_x1 + x_offset, turn_y1, z_default);
      set_site(3, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();

      set_site(3, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();

      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_default);
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();

      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
  }
}

void step_forward(unsigned int step)
{
  move_speed = leg_move_speed;
  while (step-- > 0)
  {
    if (site_now[2][1] == y_start)
    {
      //leg 2&1 move
      set_site(2, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();

      move_speed = body_move_speed;

      set_site(0, x_default + x_offset, y_start, z_default);
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();

      move_speed = leg_move_speed;

      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
    else
    {
      //leg 0&3 move
      set_site(0, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();

      move_speed = body_move_speed;

      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_default);
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();

      move_speed = leg_move_speed;

      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
  }
}

void step_back(unsigned int step)
{
  move_speed = leg_move_speed;
  while (step-- > 0)
  {
    if (site_now[3][1] == y_start)
    {
      //leg 3&0 move
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();

      move_speed = body_move_speed;

      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(1, x_default + x_offset, y_start, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();

      move_speed = leg_move_speed;

      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
    else
    {
      //leg 1&2 move
      set_site(1, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();

      move_speed = body_move_speed;

      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();

      move_speed = leg_move_speed;

      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
  }
}

/* Foot position to joint angles */
void cartesian_to_polar(float &alpha, float &beta, float &gamma, float x, float y, float z)
{
  float v, w;
  w = (x >= 0 ? 1 : -1) * (sqrt(pow(x, 2) + pow(y, 2)));  //L1
  v = w - length_c; //L1-coxa
  alpha = atan2(v, z) + acos((pow(length_a, 2) - pow(length_b, 2) + pow(v, 2) + pow(z, 2)) / 2 / length_a / sqrt(pow(v, 2) + pow(z, 2)));
  beta = acos((pow(length_a, 2) + pow(length_b, 2) - pow(v, 2) - pow(z, 2)) / 2 / length_a / length_b);
  gamma = (w >= 0) ? atan2(y, x) : atan2(-y, -x);
  alpha = alpha / pi * 180;
  beta = beta / pi * 180;
  gamma = gamma / pi * 180;
}
