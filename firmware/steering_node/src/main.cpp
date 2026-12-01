/*
 * Steering angle node (sender) - XIAO nRF52840 Sense.
 * Step 1 (2026-12-01 session): LED blink + LSM6DS3 gyro/accel over serial.
 * No BLE yet, no angle integration yet - this step only proves the board
 * talks to its built-in IMU and the numbers move when the board moves.
 * Next steps (see docs/steering-node-design.md): axis calibration,
 * gyro projection + integration, BLE peripheral Notify of SteerPacket.
 *
 * Session checklist:
 *   1. USB-C to PC, PlatformIO: upload (env steering_node, 115200 baud).
 *   2. Serial monitor: "IMU OK" banner, then G,/A, lines at 10 Hz.
 *   3. Board flat and still: gyro near 0 on all axes (a few dps of
 *      bias is normal - it is measured, not a fault).
 *   4. Twist the board around each axis in turn: one gyro axis should
 *      swing while the others stay near 0. That axis is the one the
 *      steering-axis calibration will lock onto later.
 *   5. BLE check comes after this: nRF Connect on the phone can only
 *      see advertising once step 2 (BLE) lands, not from this build.
 *
 * Sources (why each API / value below is what it is):
 *   - LSM6DS3 I2C address 0x6A: ST LSM6DS3 datasheet, I2C slave address
 *     is 0x6A with the SDO/SA0 pin low; the Sense ties it low.
 *   - imu.settings.* fields and readFloatGyro/Accel*(): Seeed Arduino
 *     LSM6DS3 library (LSM6DS3.h, settings struct), applied inside
 *     begin(), which programs the CTRL1_XL / CTRL2_G registers.
 *   - LED_BUILTIN: XIAO nRF52840 pinout (Seeed wiki) - pin 13, the red
 *     user LED next to the USB-C port.
 */
#include <Arduino.h>
#include <Wire.h>
#include <LSM6DS3.h>
#include "steering_packet.h"

/* Built-in LSM6DS3 on the Sense, I2C address 0x6A. */
static LSM6DS3 imu(I2C_MODE, 0x6A);

static void blink_error(void) {
  /* IMU did not answer: fast blink forever so the failure is visible
   * even without the serial monitor open. */
  while (1) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(100);
    digitalWrite(LED_BUILTIN, LOW);
    delay(100);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);

  /* Wait briefly for USB serial; do not hang if powered from LiPo. */
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 3000)) {
  }

  /* Gyro range +/-1000 dps, 104 Hz - the values the design doc fixes
   * so a fast steering flick does not saturate (see
   * docs/steering-node-design.md, "LSM6DS3 ODR 104Hz, +/-1000dps").
   * The library turns these two fields into the FS_G / ODR_G bits of
   * the gyro control register CTRL2_G (datasheet, register map). */
  imu.settings.gyroRange = 1000;
  imu.settings.gyroSampleRate = 104;

  if (imu.begin() != 0) {
    Serial.println("IMU ERR: LSM6DS3 begin() failed");
    blink_error();
  }

  Serial.println("IMU OK: LSM6DS3 gyro +-1000dps @104Hz");
  Serial.println("G,gx_dps,gy_dps,gz_dps");
  Serial.println("A,ax_g,ay_g,az_g");
}

void loop() {
  /* LED heartbeat: 1 Hz toggle, independent of the IMU reads. */
  static uint32_t last_blink = 0;
  static bool led_on = false;
  if (millis() - last_blink >= 500) {
    last_blink = millis();
    led_on = !led_on;
    digitalWrite(LED_BUILTIN, led_on ? HIGH : LOW);
  }

  /* IMU readout at 10 Hz - slow enough to read, fast enough to see
   * the numbers follow the board. Units: gyro dps, accel g. */
  static uint32_t last_read = 0;
  if (millis() - last_read >= 100) {
    last_read = millis();
    Serial.print("G,");
    Serial.print(imu.readFloatGyroX(), 2);
    Serial.print(",");
    Serial.print(imu.readFloatGyroY(), 2);
    Serial.print(",");
    Serial.println(imu.readFloatGyroZ(), 2);
    Serial.print("A,");
    Serial.print(imu.readFloatAccelX(), 3);
    Serial.print(",");
    Serial.print(imu.readFloatAccelY(), 3);
    Serial.print(",");
    Serial.println(imu.readFloatAccelZ(), 3);
  }
}
