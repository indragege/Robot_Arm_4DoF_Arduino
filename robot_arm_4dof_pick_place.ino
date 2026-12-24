// Lengan Robot 4-DoF Pick-and-Place (Custom GLB Mulus - Zero Collision)
// Pin PWM:
//   Base Yaw (Servo 1)       -> Pin 9  (aman: 55..125)
//   Shoulder Pitch (Servo 2) -> Pin 10 (aman: 80..102)
//   Elbow Pitch (Servo 3)    -> Pin 11 (aman: 74..106)
//   Gripper/Wrist (Servo 4)  -> Pin 6  (aman: 72..108)
#include <Servo.h>

Servo servoBase;
Servo servoShoulder;
Servo servoElbow;
Servo servoGripper;

const int PIN_BASE     = 9;
const int PIN_SHOULDER = 10;
const int PIN_ELBOW    = 11;
const int PIN_GRIPPER  = 6;

const int GRIPPER_OPEN  = 105;
const int GRIPPER_CLOSE = 75;

int posBase     = 90;
int posShoulder = 90;
int posElbow    = 90;
int posGripper  = 90;

void gerakHalus(int tBase, int tShoulder, int tElbow, int tGripper, int jedaMs) {
  tBase     = constrain(tBase, 55, 125);
  tShoulder = constrain(tShoulder, 80, 102);
  tElbow    = constrain(tElbow, 74, 106);
  tGripper  = constrain(tGripper, 72, 108);

  while (posBase != tBase || posShoulder != tShoulder ||
         posElbow != tElbow || posGripper != tGripper) {
    if (posBase < tBase) posBase++;
    else if (posBase > tBase) posBase--;

    if (posShoulder < tShoulder) posShoulder++;
    else if (posShoulder > tShoulder) posShoulder--;

    if (posElbow < tElbow) posElbow++;
    else if (posElbow > tElbow) posElbow--;

    if (posGripper < tGripper) posGripper++;
    else if (posGripper > tGripper) posGripper--;

    servoBase.write(posBase);
    servoShoulder.write(posShoulder);
    servoElbow.write(posElbow);
    servoGripper.write(posGripper);
    delay(jedaMs);
  }
}

void setup() {
  servoBase.attach(PIN_BASE);
  servoShoulder.attach(PIN_SHOULDER);
  servoElbow.attach(PIN_ELBOW);
  servoGripper.attach(PIN_GRIPPER);

  // Posisi home awal (tegak dan stabil)
  servoBase.write(posBase);
  servoShoulder.write(posShoulder);
  servoElbow.write(posElbow);
  servoGripper.write(posGripper);
  delay(800);
}

void loop() {
  // 1. Putar ke posisi ambil objek (kiri)
  gerakHalus(55, 90, 90, GRIPPER_OPEN, 20);
  delay(350);

  // 2. Turunkan bahu & siku mendekati objek (sudut aman bebas benturan)
  gerakHalus(55, 102, 76, GRIPPER_OPEN, 20);
  delay(350);

  // 3. Tutup/gerakkan capit
  gerakHalus(55, 102, 76, GRIPPER_CLOSE, 20);
  delay(400);

  // 4. Angkat objek
  gerakHalus(55, 82, 96, GRIPPER_CLOSE, 20);
  delay(350);

  // 5. Putar ke posisi taruh (kanan)
  gerakHalus(125, 82, 96, GRIPPER_CLOSE, 20);
  delay(350);

  // 6. Turunkan objek
  gerakHalus(125, 102, 76, GRIPPER_CLOSE, 20);
  delay(350);

  // 7. Buka/lepas capit
  gerakHalus(125, 102, 76, GRIPPER_OPEN, 20);
  delay(400);

  // 8. Kembali ke posisi home
  gerakHalus(90, 90, 90, 90, 20);
  delay(800);
}
