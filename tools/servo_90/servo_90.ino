/* -----------------------------------------------------------------------------
   Servo centering utility - drive ALL PCA9685 channels to 90 degrees
   -----------------------------------------------------------------------------
   Purpose:
     Sends every channel of the PCA9685 to the 90 degree (mechanical centre)
     position. Run this before assembling the legs so each servo horn can be
     mounted at its neutral point. Confirm the pulse range for the servos.

   Board:  Waveshare ESP32-S3-Nano
   Driver: PCA9685 16-channel PWM/servo driver over I2C (default address 0x40)

   Wiring: same as the I2C scanner sketch (PCA9685 VCC->3V3, GND->GND common
           with servo supply, SDA->SDA, SCL->SCL, V+ -> external 5-6V supply).

   NOTE: run i2c_scanner first and confirm the PCA9685 shows up (0x40). If your
         board answers on a different address, change PCA9685_ADDR below.
   ---------------------------------------------------------------------------*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Configuration
#define PCA9685_ADDR  0x40    // I2C address reported by i2c_scanner
#define NUM_CHANNELS  16      // PCA9685 has 16 outputs
#define CENTER_ANGLE  90      // degrees to send every channel to
#define SERVO_FREQ    60      // Hz - matches the main spider_robot sketch

// Pulse-length counts (out of 4096) for 0 and 180 degrees at SERVO_FREQ.
// These match the values used in spider_robot.ino; tweak if your servos need it.
#define SERVOMIN  170         // ~ pulse count at 0 deg
#define SERVOMAX  595         // ~ pulse count at 180 deg

// Optional I2C pin override (leave commented to use the board defaults).
// #define I2C_SDA 11
// #define I2C_SCL 12

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_ADDR);

// Map an angle (0-180) to a PCA9685 pulse count and write it to one channel.
void writeAngle(uint8_t channel, int angle)
{
  int pulse = map(angle, 0, 180, SERVOMIN, SERVOMAX);
  pwm.setPWM(channel, 0, pulse);
}

void setup()
{
  Serial.begin(115200);
  while (!Serial && millis() < 3000) { /* wait up to 3s for USB serial */ }

#if defined(I2C_SDA) && defined(I2C_SCL)
  Wire.begin(I2C_SDA, I2C_SCL);
#else
  Wire.begin();               // board default SDA/SCL pins
#endif

  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);

  Serial.print("Centering all ");
  Serial.print(NUM_CHANNELS);
  Serial.print(" channels to ");
  Serial.print(CENTER_ANGLE);
  Serial.println(" degrees...");

  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++)
  {
    writeAngle(ch, CENTER_ANGLE);
    Serial.print("  ch ");
    Serial.print(ch);
    Serial.println(" -> 90 deg");
    delay(50);                // small stagger to limit inrush current
  }

  Serial.println("Done. All channels held at 90 degrees.");
}

void loop()
{
  // Nothing to do - the PCA9685 keeps holding the last commanded position.
}
