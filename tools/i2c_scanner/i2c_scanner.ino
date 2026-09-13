/* -----------------------------------------------------------------------------
   I2C bus scanner for the Waveshare ESP32-S3-Nano
   -----------------------------------------------------------------------------
   Purpose:
     Scans every 7-bit I2C address (0x01..0x7E) and prints any device that ACKs.
     Use this to confirm the PCA9685 servo driver is wired correctly before
     running the robot. A stock PCA9685 answers at 0x40 (and 0x70 = all-call).

   Board:  Waveshare ESP32-S3-Nano  (Arduino IDE board: "Waveshare ESP32-S3-Nano"
           or "Nano ESP32" if using that package)

   Wiring (PCA9685 -> ESP32-S3-Nano):
     VCC -> 3V3            (logic power for the PCA9685 chip)
     GND -> GND            (MUST be common with the servo power supply GND)
     SDA -> SDA  (see note below)
     SCL -> SCL  (see note below)
     V+  -> external 5-6V servo supply (NOT from the ESP32)

   About the SDA/SCL pins:
     Wire.begin() without arguments uses the selected board's default pins.
     If your wiring uses different GPIOs, uncomment I2C_SDA / I2C_SCL below and
     set them to the GPIO numbers you actually soldered to.
   ---------------------------------------------------------------------------*/

#include <Wire.h>

// Optional pin override
// Leave commented to use the board's default SDA/SCL pins. Uncomment and set
// the GPIO numbers if you wired the PCA9685 to non-default pins.
// #define I2C_SDA 11
// #define I2C_SCL 12

void setup()
{
  Serial.begin(115200);
  while (!Serial && millis() < 3000) { /* wait up to 3s for USB serial */ }

#if defined(I2C_SDA) && defined(I2C_SCL)
  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.print("I2C on custom pins  SDA=");
  Serial.print(I2C_SDA);
  Serial.print("  SCL=");
  Serial.println(I2C_SCL);
#else
  Wire.begin();                 // use the board's default SDA/SCL pins
  Serial.println("I2C on default board pins");
#endif

  Wire.setClock(100000);        // 100 kHz standard mode, safest for scanning
  Serial.println("\nI2C scanner ready");
}

void loop()
{
  byte count = 0;

  Serial.println("Scanning...");
  for (byte address = 1; address < 127; address++)
  {
    Wire.beginTransmission(address);
    byte error = Wire.endTransmission();

    if (error == 0)
    {
      Serial.print("  Device found at 0x");
      if (address < 16) Serial.print('0');
      Serial.print(address, HEX);
      if (address == 0x40) Serial.print("   <- looks like PCA9685 (servo driver)");
      if (address == 0x70) Serial.print("   <- PCA9685 all-call address");
      Serial.println();
      count++;
    }
    else if (error == 4)
    {
      Serial.print("  Unknown error at 0x");
      if (address < 16) Serial.print('0');
      Serial.println(address, HEX);
    }
  }

  if (count == 0)
    Serial.println("  No I2C devices found - check wiring, power and pull-ups.");
  else
  {
    Serial.print("  Done. ");
    Serial.print(count);
    Serial.println(" device(s) found.");
  }

  Serial.println();
  delay(3000);                  // rescan every 3 seconds
}
