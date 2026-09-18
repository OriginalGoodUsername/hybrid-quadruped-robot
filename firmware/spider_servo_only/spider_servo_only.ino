/*
   Spider robot: ESP32 servo-only walking control.
   Based on the SunFounder crawling robot code (panerqiang@sunfounder.com)
   and Spiderbot V2 modifications by Regis Hsu and Anuchit.

   Board: Arduino Nano ESP32 (ABX00083)
   Driver: PCA9685 at 0x40; Wire.begin() uses the board's default SDA/SCL.
   This variant controls the legs only; it has no DC wheel-motor outputs.

   A 50 Hz FreeRTOS task on APP_CPU_NUM replaces the AVR FlexiTimer2 ISR.
   The wait loops yield with delay(1) while a blocking move completes.

   In CTRL_SERIAL mode, send commands at 115200 baud:
     w 0 1  : stand
     w 0 0  : sit
     w 1 x  : forward x steps
     w 2 x  : back x steps
     w 3 x  : turn right x steps
     w 4 x  : turn left x steps
     w 5 x  : hand shake x times
     w 6 x  : hand wave x times
*/

/* Includes */
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
// The "w a b" command parser is built in below (readSerialCommand) - no
// external SerialCommand library needed.

/*
   Control modes:
     CTRL_AUTOWALK : stands up and walks forward forever   (no receiver library needed)
     CTRL_SERIAL   : drive over USB serial with "w a b"    (no receiver library needed)
     CTRL_JOYSTICK : ESP-NOW receiver for an F310 / EspNowRcLink transmitter
   Only CTRL_JOYSTICK needs the "espnow-rclink" library (rtlopez) installed.
    */
#define CTRL_AUTOWALK 0
#define CTRL_SERIAL   1
#define CTRL_JOYSTICK 2
#define CONTROL_MODE  CTRL_JOYSTICK      // select a control mode

#if CONTROL_MODE == CTRL_JOYSTICK
#include "EspNowRcLink/Receiver.h"       // install "espnow-rclink" (rtlopez)
EspNowRcLink::Receiver rx;

// F310 stick mapping over EspNowRcLink channels:
//   ch1 = pitch (RIGHT stick Y) -> walk forward / back
//   ch3 = yaw   (LEFT  stick X) -> turn left / right
//   ch4 = arm   (RB = stand, LB / disarm = sit)
#define JOY_DEADBAND     200             // ignore sticks within +/-200 of 1500
#define JOY_INVERT_PITCH false           // set true if UP walks backward
#define JOY_INVERT_YAW   false           // set true if turn is reversed

volatile uint16_t rc_ch[8] = {1500, 1500, 1500, 1500, 1000, 1500, 1000, 1500};
volatile uint32_t rc_last_ms = 0;
volatile bool     rc_linked  = false;

// Services the ESP-NOW link continuously so it stays alive even while a
// blocking gait step is running. Runs as its own task.
void rc_task(void *pv)
{
  for (;;)
  {
    rx.update();
    if (rx.available())
    {
      for (int c = 0; c < 8; c++) rc_ch[c] = rx.getChannel(c);
      rc_last_ms = millis();
      rc_linked = true;
    }
    if (millis() - rc_last_ms > 500) rc_linked = false;   // failsafe: link lost
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// Called from loop(): read the latest sticks and take ONE gait step.
void joystick_control(void)
{
  static bool stood = false;

  if (!rc_linked)                        // no signal -> sit and wait
  {
    if (stood) { sit(); stood = false; }
    delay(50);
    return;
  }

  bool armed = rc_ch[4] > 1500;          // RB armed = stand, disarm = sit
  if (armed && !stood) { stand(); stood = true; }
  if (!armed && stood) { sit();  stood = false; }
  if (!stood) { delay(20); return; }

  int fb = (int)rc_ch[1] - 1500;  if (JOY_INVERT_PITCH) fb = -fb;
  int lr = (int)rc_ch[3] - 1500;  if (JOY_INVERT_YAW)   lr = -lr;

  if      (lr < -JOY_DEADBAND) turn_left(1);    // turning takes priority
  else if (lr >  JOY_DEADBAND) turn_right(1);
  else if (fb >  JOY_DEADBAND) step_forward(1);
  else if (fb < -JOY_DEADBAND) step_back(1);
  else delay(20);                        // sticks centered -> hold stance
}
#endif  // CTRL_JOYSTICK

/* Servos */
//define servos' ports (PCA9685 channel per joint)
const int servo_pin[4][3] = {
  {5, 6, 4},  //0
  {1, 2, 0},  //1
  {9, 10, 8}, //2
  {13, 14, 12}//3
};

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
#define SERVOMIN  170 // this is the 'minimum' pulse length count (out of 4096)
#define SERVOMAX  595 // this is the 'maximum' pulse length count (out of 4096)
uint8_t servonum = 0;
typedef struct servos {
  int num;
  int dn90;
  int dn45;
  int d0;
  int d90;
  int d135;
} servos_t;

servos_t s_servos[16] = {
  {0  , 145 ,  253  , 360 , 577 ,  -1 },
  {1  , 618 ,  502  , 385 , 155 ,  -1 },
  {2  , -1  ,  573  , 470 , 262 ,  155},

  {3  , -1  ,  -1   , -1  , -1  ,  -1 },

  {4  , 163 ,  267  , 370 , 590 ,  -1 },
  {5  , 175 ,  284  , 393 , 630 ,  -1 },
  {6  , -1  ,  155  , 257 , 475 ,  590},

  {7  , -1  ,  -1   , -1  , -1  ,  -1 },

  {8  , 145 ,  251  , 357 , 575 ,  -1 },
  {9  , 610 ,  503  , 395 , 187 ,  -1 },
  {10  , -1 ,  605  , 490 , 275 ,  160},

  {11  , -1  ,  -1   , -1  , -1  ,  -1 },

  {12  , 173 ,  282  , 390 , 610 ,  -1 },
  {13  , 163 ,  265  , 367 , 590 ,  -1 },
  {14  , -1  ,  165  , 270 , 487 ,  605},

  {15  , -1  ,  -1   , -1  , -1  ,  -1 }
};

/* Size of the robot */
const float length_a = 54.45; //femur
const float length_b = 92.05; //tibia
const float length_c = 45.65; //coxa
const float length_side = 61.6; //body
const float z_absolute = 28;
/* Constants for movement */
const float z_default = length_b, z_up = 50, z_boot = length_b;
const float x_default = sqrt(pow(length_a + length_c, 2) / 2),  x_offset = 0;
const float y_start =  0,  y_step = 70;
const float y_default = x_default;
/* variables for movement */
volatile float site_now[4][3];    //real-time coordinates of the end of each leg
volatile float site_expect[4][3]; //expected coordinates of the end of each leg
float temp_speed[4][3];   //each axis' speed, needs to be recalculated before each movement
float move_speed;     //movement speed
float speed_multiple = 1; //movement speed multiple
const float spot_turn_speed = 4;
const float leg_move_speed = 8;
const float body_move_speed = 3;
const float stand_seat_speed = 1;
volatile int rest_counter;      //+1/0.02s, for automatic rest
//functions' parameter
const float KEEP = 255;
//define PI for calculation
const float pi = 3.1415926;
/* Constants for turn */
const float temp_a = sqrt(pow(2 * x_default + length_side, 2) + pow(y_step, 2));
const float temp_b = 2 * (y_start + y_step) + length_side;
const float temp_c = sqrt(pow(2 * x_default + length_side, 2) + pow(2 * y_start + y_step + length_side, 2));
const float temp_alpha = acos((pow(temp_a, 2) + pow(temp_b, 2) - pow(temp_c, 2)) / 2 / temp_a / temp_b);
//site for turn
const float turn_x1 = (temp_a - length_side) / 2;
const float turn_y1 = y_start + y_step / 2;
const float turn_x0 = turn_x1 - temp_b * cos(temp_alpha);
const float turn_y0 = temp_b * sin(temp_alpha) - turn_y1 - length_side;

/* 50 Hz servo update task (ESP32 replacement for FlexiTimer2) */
void servo_task(void *pvParameters)
{
  const TickType_t period = pdMS_TO_TICKS(20);   // 20 ms -> 50 Hz
  TickType_t last_wake = xTaskGetTickCount();
  for (;;)
  {
    servo_service();
    vTaskDelayUntil(&last_wake, period);
  }
}

/*
  - setup function
   */
void setup()
{
  //start serial for debug
  Serial.begin(115200);
  Serial.println("Robot starts initialization");

  Wire.begin();                 // default board SDA/SCL pins
  pwm.begin();
  pwm.setPWMFreq(60);           // Analog servos run at ~60 Hz updates
  delay(100);

  //initialize default parameter
  set_site(0, x_default - x_offset, y_start + y_step, z_boot);
  set_site(1, x_default - x_offset, y_start + y_step, z_boot);
  set_site(2, x_default + x_offset, y_start, z_boot);
  set_site(3, x_default + x_offset, y_start, z_boot);

  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 3; j++)
      site_now[i][j] = site_expect[i][j];

  move_speed = 8;

  //start servo service task (independent of loop(), like the old timer ISR)
  //Uses APP_CPU_NUM; task placement follows the board core definition.
  xTaskCreatePinnedToCore(servo_task, "servo_service", 4096, NULL, 2, NULL, APP_CPU_NUM);
  Serial.println("Servo service started");

#if CONTROL_MODE == CTRL_JOYSTICK
  rx.begin(true);                 // ESP-NOW receiver, auto-pair (hidden AP)
  xTaskCreatePinnedToCore(rc_task, "rc_link", 4096, NULL, 1, NULL, APP_CPU_NUM);
  Serial.println("ESP-NOW joystick receiver started - power your F310 TX to pair");
#endif

  Serial.println("Robot initialization Complete");
}

/*
  - loop function
   */
void loop()
{
#if CONTROL_MODE == CTRL_AUTOWALK
  // Stand up once, then walk forward forever.
  static bool booted = false;
  if (!booted)
  {
    booted = true;
    delay(1500);      // let servos settle into the boot pose first
    stand();
    delay(500);
  }
  step_forward(1);

#elif CONTROL_MODE == CTRL_SERIAL
  // Drive over USB serial @115200:
  //   w 0 1 = stand, w 0 0 = sit, w 1 3 = fwd 3, w 2 3 = back,
  //   w 3 1 = turn right, w 4 1 = turn left, w 5 3 = shake, w 6 3 = wave
  readSerialCommand();

#elif CONTROL_MODE == CTRL_JOYSTICK
  // ESP-NOW joystick: RB=stand, LB=sit, right stick=walk, left stick=turn.
  joystick_control();
#endif
}

/*
  - self test / demo (servo moves only)
   */
void do_test(void)
{
  delay(1000);
  Serial.println("Stand");
  stand();
  delay(500);
  Serial.println("Step forward");
  step_forward(2);
  delay(500);
  Serial.println("Turn left");
  turn_left(2);
  delay(500);
  Serial.println("Step back");
  step_back(2);
  delay(500);
  Serial.println("Turn right");
  turn_right(2);
  delay(500);
  Serial.println("Hand wave");
  hand_wave(3);
  delay(1000);
  Serial.println("Hand shake");
  hand_shake(3);
  delay(1000);
  Serial.println("Sit");
  sit();
  delay(3000);
}

/* Command interface */
#define W_STAND_SIT    0
#define W_FORWARD      1
#define W_BACKWARD     2
#define W_LEFT         3
#define W_RIGHT        4
#define W_SHAKE        5
#define W_WAVE         6

/* Built-in serial command reader: parses "w <action> <steps>" */
void readSerialCommand(void)
{
  static char buf[16];
  static uint8_t idx = 0;
  while (Serial.available())
  {
    char c = Serial.read();
    if (c == '\n' || c == '\r')
    {
      if (idx == 0) return;
      buf[idx] = '\0';
      idx = 0;
      char *cmd = strtok(buf, " ");
      if (cmd && (cmd[0] == 'w' || cmd[0] == 'W'))
      {
        char *a = strtok(NULL, " ");
        char *b = strtok(NULL, " ");
        action_cmd(a ? atoi(a) : 0, b ? atoi(b) : 0);
      }
      else
        Serial.println("What?");
    }
    else if (idx < sizeof(buf) - 1)
      buf[idx++] = c;
  }
}

void action_cmd(int action_mode, int n_step)
{
  switch (action_mode)
  {
    case W_FORWARD:
      Serial.println("Step forward");
      if (!is_stand())
        stand();
      step_forward(n_step);
      break;
    case W_BACKWARD:
      Serial.println("Step back");
      if (!is_stand())
        stand();
      step_back(n_step);
      break;
    case W_LEFT:
      Serial.println("Turn left");
      if (!is_stand())
        stand();
      turn_left(n_step);
      break;
    case W_RIGHT:
      Serial.println("Turn right");
      if (!is_stand())
        stand();
      turn_right(n_step);
      break;
    case W_STAND_SIT:
      Serial.println("1:up,0:dn");
      if (n_step)
        stand();
      else
        sit();
      break;
    case W_SHAKE:
      Serial.println("Hand shake");
      hand_shake(n_step);
      break;
    case W_WAVE:
      Serial.println("Hand wave");
      hand_wave(n_step);
      break;
    default:
      Serial.println("Error");
      break;
  }
}

/*
  - legs init
   */
void legs_init(void) {
  move_speed = 8;
  for (int leg = 0; leg < 4; leg++)
    set_site(leg, KEEP, 0, 90);
  wait_all_reach();
}

/*
  - is_stand
   */
bool is_stand(void)
{
  if (site_now[0][2] == z_default)
    return true;
  else
    return false;
}

/*
  - sit  (blocking)
   */
void sit(void)
{
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4; leg++)
    set_site(leg, KEEP, KEEP, z_boot);
  wait_all_reach();
}

/*
  - stand  (blocking)
   */
void stand(void)
{
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4; leg++)
    set_site(leg, KEEP, KEEP, z_default);
  wait_all_reach();
}

/*
  - spot turn to left  (blocking)
   */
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

/*
  - spot turn to right  (blocking)
   */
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

/*
  - go forward  (blocking)
   */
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

/*
  - go back  (blocking)
   */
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

/* Body / hand gestures */
void body_left(int i)
{
  set_site(0, site_now[0][0] + i, KEEP, KEEP);
  set_site(1, site_now[1][0] + i, KEEP, KEEP);
  set_site(2, site_now[2][0] - i, KEEP, KEEP);
  set_site(3, site_now[3][0] - i, KEEP, KEEP);
  wait_all_reach();
}

void body_right(int i)
{
  set_site(0, site_now[0][0] - i, KEEP, KEEP);
  set_site(1, site_now[1][0] - i, KEEP, KEEP);
  set_site(2, site_now[2][0] + i, KEEP, KEEP);
  set_site(3, site_now[3][0] + i, KEEP, KEEP);
  wait_all_reach();
}

void hand_wave(int i)
{
  float x_tmp, y_tmp, z_tmp;
  move_speed = 1;
  if (site_now[3][1] == y_start)
  {
    body_right(15);
    x_tmp = site_now[2][0];
    y_tmp = site_now[2][1];
    z_tmp = site_now[2][2];
    move_speed = body_move_speed;
    for (int j = 0; j < i; j++)
    {
      set_site(2, turn_x1, turn_y1, 50);
      wait_all_reach();
      set_site(2, turn_x0, turn_y0, 50);
      wait_all_reach();
    }
    set_site(2, x_tmp, y_tmp, z_tmp);
    wait_all_reach();
    move_speed = 1;
    body_left(15);
  }
  else
  {
    body_left(15);
    x_tmp = site_now[0][0];
    y_tmp = site_now[0][1];
    z_tmp = site_now[0][2];
    move_speed = body_move_speed;
    for (int j = 0; j < i; j++)
    {
      set_site(0, turn_x1, turn_y1, 50);
      wait_all_reach();
      set_site(0, turn_x0, turn_y0, 50);
      wait_all_reach();
    }
    set_site(0, x_tmp, y_tmp, z_tmp);
    wait_all_reach();
    move_speed = 1;
    body_right(15);
  }
}

void hand_shake(int i)
{
  float x_tmp, y_tmp, z_tmp;
  move_speed = 1;
  if (site_now[3][1] == y_start)
  {
    body_right(15);
    x_tmp = site_now[2][0];
    y_tmp = site_now[2][1];
    z_tmp = site_now[2][2];
    move_speed = body_move_speed;
    for (int j = 0; j < i; j++)
    {
      set_site(2, x_default - 30, y_start + 2 * y_step, 55);
      wait_all_reach();
      set_site(2, x_default - 30, y_start + 2 * y_step, 10);
      wait_all_reach();
    }
    set_site(2, x_tmp, y_tmp, z_tmp);
    wait_all_reach();
    move_speed = 1;
    body_left(15);
  }
  else
  {
    body_left(15);
    x_tmp = site_now[0][0];
    y_tmp = site_now[0][1];
    z_tmp = site_now[0][2];
    move_speed = body_move_speed;
    for (int j = 0; j < i; j++)
    {
      set_site(0, x_default - 30, y_start + 2 * y_step, 55);
      wait_all_reach();
      set_site(0, x_default - 30, y_start + 2 * y_step, 10);
      wait_all_reach();
    }
    set_site(0, x_tmp, y_tmp, z_tmp);
    wait_all_reach();
    move_speed = 1;
    body_right(15);
  }
}

void head_up(int i)
{
  set_site(0, KEEP, KEEP, site_now[0][2] - i);
  set_site(1, KEEP, KEEP, site_now[1][2] + i);
  set_site(2, KEEP, KEEP, site_now[2][2] - i);
  set_site(3, KEEP, KEEP, site_now[3][2] + i);
  wait_all_reach();
}

void head_down(int i)
{
  set_site(0, KEEP, KEEP, site_now[0][2] + i);
  set_site(1, KEEP, KEEP, site_now[1][2] - i);
  set_site(2, KEEP, KEEP, site_now[2][2] + i);
  set_site(3, KEEP, KEEP, site_now[3][2] - i);
  wait_all_reach();
}

void body_dance(int i)
{
  float body_dance_speed = 2;
  sit();
  move_speed = 1;
  set_site(0, x_default, y_default, KEEP);
  set_site(1, x_default, y_default, KEEP);
  set_site(2, x_default, y_default, KEEP);
  set_site(3, x_default, y_default, KEEP);
  wait_all_reach();
  set_site(0, x_default, y_default, z_default - 20);
  set_site(1, x_default, y_default, z_default - 20);
  set_site(2, x_default, y_default, z_default - 20);
  set_site(3, x_default, y_default, z_default - 20);
  wait_all_reach();
  move_speed = body_dance_speed;
  head_up(30);
  for (int j = 0; j < i; j++)
  {
    if (j > i / 4)
      move_speed = body_dance_speed * 2;
    if (j > i / 2)
      move_speed = body_dance_speed * 3;
    set_site(0, KEEP, y_default - 20, KEEP);
    set_site(1, KEEP, y_default + 20, KEEP);
    set_site(2, KEEP, y_default - 20, KEEP);
    set_site(3, KEEP, y_default + 20, KEEP);
    wait_all_reach();
    set_site(0, KEEP, y_default + 20, KEEP);
    set_site(1, KEEP, y_default - 20, KEEP);
    set_site(2, KEEP, y_default + 20, KEEP);
    set_site(3, KEEP, y_default - 20, KEEP);
    wait_all_reach();
  }
  move_speed = body_dance_speed;
  head_down(30);
}

/*
  - microservos service / 50Hz
  - moves each leg end point toward its expected site in a straight line
   */
void servo_service(void)
{
  static float alpha, beta, gamma;

  for (int i = 0; i < 4; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      if (abs(site_now[i][j] - site_expect[i][j]) >= abs(temp_speed[i][j]))
        site_now[i][j] += temp_speed[i][j];
      else
        site_now[i][j] = site_expect[i][j];
    }

    cartesian_to_polar(alpha, beta, gamma, site_now[i][0], site_now[i][1], site_now[i][2]);
    polar_to_servo(i, alpha, beta, gamma);
  }
  rest_counter++;
}

/*
  - set one of end points' expect site (non-blocking)
   */
void set_site(int leg, float x, float y, float z)
{
  float length_x = 0, length_y = 0, length_z = 0;

  if (x != KEEP)
    length_x = x - site_now[leg][0];
  if (y != KEEP)
    length_y = y - site_now[leg][1];
  if (z != KEEP)
    length_z = z - site_now[leg][2];

  float length = sqrt(pow(length_x, 2) + pow(length_y, 2) + pow(length_z, 2));

  temp_speed[leg][0] = length_x / length * move_speed * speed_multiple;
  temp_speed[leg][1] = length_y / length * move_speed * speed_multiple;
  temp_speed[leg][2] = length_z / length * move_speed * speed_multiple;

  if (x != KEEP)
    site_expect[leg][0] = x;
  if (y != KEEP)
    site_expect[leg][1] = y;
  if (z != KEEP)
    site_expect[leg][2] = z;
}

/*
  - wait one leg to reach expect site (blocking)
   */
void wait_reach(int leg)
{
  while (1)
  {
    if (site_now[leg][0] == site_expect[leg][0])
      if (site_now[leg][1] == site_expect[leg][1])
        if (site_now[leg][2] == site_expect[leg][2])
          break;
    delay(1);   // yield to the servo task / RTOS (ESP32)
  }
}

/*
  - wait all legs to reach expect site (blocking)
   */
void wait_all_reach(void)
{
  for (int i = 0; i < 4; i++)
    wait_reach(i);
}

/*
  - trans site from cartesian to polar (IK)
   */
void cartesian_to_polar(volatile float &alpha, volatile float &beta, volatile float &gamma, volatile float x, volatile float y, volatile float z)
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

/*
  - trans site from polar to servo pulses
   */
void polar_to_servo(int leg, float alpha, float beta, float gamma)
{
  if (leg == 0)
  {
    alpha = 90 - alpha;
    beta = 180 - beta;
    gamma -= 45;
  }
  else if (leg == 1)
  {
    alpha = 90 - alpha;
    beta = 180 - beta;
    gamma = -gamma + 45;
  }
  else if (leg == 2)
  {
    alpha = 90 - alpha;
    beta = 180 - beta;
    gamma = -gamma + 45;
  }
  else if (leg == 3)
  {
    alpha = 90 - alpha;
    beta = 180 - beta;
    gamma -= 45;
  }
  set_servos(s_servos[servo_pin[leg][0]], alpha);
  set_servos(s_servos[servo_pin[leg][1]], beta);
  set_servos(s_servos[servo_pin[leg][2]], gamma);
}

void set_servos(servos_t servo, int degree)
{
  int in_min, in_max, out_min, out_max;
  if (degree < -90 || degree > 155)
  {
    Serial.print(servo.num);
    Serial.print(" d:");
    Serial.print(degree);
    Serial.println("fail");
    return;
  }
  if (degree < -45)
  {
    in_min = -90;  in_max = -45;
    out_min = servo.dn90; out_max = servo.dn45;
  }
  else if (degree < 0)
  {
    in_min = -45;  in_max = 0;
    out_min = servo.dn45; out_max = servo.d0;
  }
  else if (degree < 90)
  {
    in_min = 0;  in_max = 90;
    out_min = servo.d0; out_max = servo.d90;
  }
  else if (degree <= 155)
  {
    in_min = 90;  in_max = 135;
    out_min = servo.d90; out_max = servo.d135;
  }
  if (out_min == -1 || out_max == -1)
  {
    Serial.print(servo.num);
    Serial.print(" d:");
    Serial.print(degree);
    Serial.println("fail");
    return;
  }
  int pulsew = map(degree, in_min, in_max, out_min, out_max);
  pwm.setPWM(servo.num, 0, pulsew);
}
