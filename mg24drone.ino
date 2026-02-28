//MG24 code for just takeoff and throttle adjustment when it receives values over Serial1 (D6&D7) (HC12) in the format xxx,xxx,xxx,xxx,x,x from an analog joystick reading
#include <LSM6DS3.h>
#include <Wire.h>
#include "em_gpio.h"

#define FL_PORT gpioPortC
#define FL_PIN  0  // D0
#define FR_PORT gpioPortC
#define FR_PIN  2  // D2
#define BR_PORT gpioPortC
#define BR_PIN  3  // D3
#define BL_PORT gpioPortC
#define BL_PIN  1  // D1

#define LED_PIN LED_BUILTIN
const int IMU_PWR = PD5;
const int PWM_PERIOD = 2000;

float Kp = 1.6, Ki = 0.1, Kd = 0.4;
float pErr_int = 0, rErr_int = 0, pErr_prev = 0, rErr_prev = 0;

LSM6DS3 myIMU(I2C_MODE, 0x6A);
float pOff = 0, rOff = 0;
int motorPower[] = {0, 0, 0, 0};
int targetBaseThrottle = 0;
unsigned long lastUpdate = 0;
String serialBuffer = "";

void setup() {
  Serial1.begin(9600);
  pinMode(IMU_PWR, OUTPUT);
  digitalWrite(IMU_PWR, HIGH);
  delay(500);

  pinMode(D0, OUTPUT); // FL
  pinMode(D2, OUTPUT); // FR
  pinMode(D3, OUTPUT); // BR
  pinMode(D1, OUTPUT); // BL
  pinMode(LED_PIN, OUTPUT);

  if (myIMU.begin() != 0) while (1);

  for (int i = 0; i < 300; i++) {
    digitalWrite(LED_PIN, HIGH); delay(50);
    digitalWrite(LED_PIN, LOW); delay(50);

    pOff += atan2(-myIMU.readFloatAccelX(), sqrt(pow(myIMU.readFloatAccelY(), 2) + pow(myIMU.readFloatAccelZ(), 2))) * 57.3;
    rOff += atan2(myIMU.readFloatAccelY(), myIMU.readFloatAccelZ()) * 57.3;
  }
  pOff /= 300.0;
  rOff /= 300.0;
}

void loop() {
  unsigned long now = micros();
  static unsigned long lastCycle = 0;
  unsigned long elapsed = now - lastCycle;

  if (elapsed >= PWM_PERIOD) {
    lastCycle = now;
    elapsed = 0;
    if (motorPower[0] > 50) GPIO_PinOutSet(FL_PORT, FL_PIN);
    if (motorPower[1] > 50) GPIO_PinOutSet(FR_PORT, FR_PIN);
    if (motorPower[2] > 50) GPIO_PinOutSet(BR_PORT, BR_PIN);
    if (motorPower[3] > 50) GPIO_PinOutSet(BL_PORT, BL_PIN);
  }

  if (elapsed >= (unsigned long)motorPower[0]) GPIO_PinOutClear(FL_PORT, FL_PIN);
  if (elapsed >= (unsigned long)motorPower[1]) GPIO_PinOutClear(FR_PORT, FR_PIN);
  if (elapsed >= (unsigned long)motorPower[2]) GPIO_PinOutClear(BR_PORT, BR_PIN);
  if (elapsed >= (unsigned long)motorPower[3]) GPIO_PinOutClear(BL_PORT, BL_PIN);

  if (now - lastUpdate >= 5000) {
    lastUpdate = now;

    float accR = atan2(myIMU.readFloatAccelY(), myIMU.readFloatAccelZ()) * 57.3 - rOff;
    float accP = atan2(-myIMU.readFloatAccelX(), sqrt(pow(myIMU.readFloatAccelY(), 2) + pow(myIMU.readFloatAccelZ(), 2))) * 57.3 - pOff;

    static float roll = 0, pitch = 0;
    roll = 0.98 * (roll + myIMU.readFloatGyroX() * 0.005) + 0.02 * accR;
    pitch = 0.98 * (pitch + myIMU.readFloatGyroY() * 0.005) + 0.02 * accP;

    if (targetBaseThrottle > 200) {
      pErr_int = constrain(pErr_int + (pitch * Ki), -400, 400);
      rErr_int = constrain(rErr_int + (roll * Ki), -400, 400);

      float pCorr = (pitch * Kp) + pErr_int + ((pitch - pErr_prev) * Kd);
      float rCorr = (roll * Kp) + rErr_int + ((roll - rErr_prev) * Kd);
      pErr_prev = pitch; rErr_prev = roll;

      motorPower[0] = targetBaseThrottle - pCorr - rCorr; // FL (D0 / PC0)
      motorPower[1] = targetBaseThrottle - pCorr + rCorr; // FR (D2 / PC2)
      motorPower[2] = targetBaseThrottle + pCorr + rCorr; // BR (D3 / PC3)
      motorPower[3] = targetBaseThrottle + pCorr - rCorr; // BL (D1 / PC1)

      for (int i = 0; i < 4; i++) motorPower[i] = constrain(motorPower[i], 0, PWM_PERIOD);
    } else {
      pErr_int = 0; rErr_int = 0;
      for (int i = 0; i < 4; i++) motorPower[i] = 0;
    }

    int avgPower = (motorPower[0] + motorPower[1] + motorPower[2] + motorPower[3]) / 4;
    int ledBrightness = map(avgPower, 0, PWM_PERIOD, 0, 255);
    analogWrite(LED_PIN, ledBrightness);
  }

  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\n') {
      int comma = serialBuffer.indexOf(',');
      if (comma != -1) {
        int throttle = serialBuffer.substring(comma + 1).toInt();
        targetBaseThrottle = map(throttle, 400, 0, 0, PWM_PERIOD);
      }
      serialBuffer = "";
    } else if (c != '\r') serialBuffer += c;
  }
}
