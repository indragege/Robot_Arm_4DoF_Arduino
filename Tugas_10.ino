// =========================================================================
// BAB 10: Simulasi Perakitan 3D & Kendali Interaktif Robot Arm 4-DoF (GLB)
// Platform : AtumX Constructa (Proyek: Robot_Arm_4DoF_10 - Versi 2 Stabil)
// Penulis  : Indra Mulyadi (NIM: 301230005 - Kelas 7A)
// Fitur    :
// 1. Kalibrasi Poros & Sudut Aman Zero-Collision khusus aset GLB kustom
// 2. Kendali Analog Real-Time Non-Blocking 4 Kanal (A0-A3) via map(analogRead())
// 3. Pemicu Instan Touch Sensor pada Pin D2 (tanpa perlu ditahan lama)
// 4. Antarmuka Serial 9600 bps: perintah 'AUTO', 'HOME', & 'B,S,E,G'
// =========================================================================
#include <Servo.h>

Servo servoBase;
Servo servoShoulder;
Servo servoElbow;
Servo servoGripper;

// Pemetaan pin PWM Servo pada Arduino Uno R3
const int pinBase     = 9;
const int pinShoulder = 10;
const int pinElbow    = 11;
const int pinGripper  = 6;

// Pemetaan pin kendali perangkat keras interaktif (Opsi A - Adaptasi Constructa)
const int pinAnalogBase     = A0;
const int pinAnalogShoulder = A1;
const int pinAnalogElbow    = A2;
const int pinAnalogGripper  = A3;
const int pinTouchAuto      = 2;   // Pin Digital D2 <- OUT Touch Sensor

// Batas sudut aman hasil kalibrasi dimensi lengan GLB (Zero Collision)
const int MIN_BASE     = 55,  MAX_BASE     = 125;
const int MIN_SHOULDER = 80,  MAX_SHOULDER = 102;
const int MIN_ELBOW    = 74,  MAX_ELBOW    = 106;
const int MIN_GRIPPER  = 72,  MAX_GRIPPER  = 108;

const int GRIPPER_OPEN  = 85;   // Posisi capit terbuka / siap ambil
const int GRIPPER_CLOSE = 106;  // Posisi capit menunduk menjepit di atas kubus

// Posisi aktual & target non-blocking setiap sendi (Home = 90, 90, 90, 90)
int posBase     = 90, targetManualBase     = 90;
int posShoulder = 90, targetManualShoulder = 90;
int posElbow    = 90, targetManualElbow    = 90;
int posGripper  = 90, targetManualGripper  = 90;

// Referensi pembacaan ADC untuk mendeteksi geseran slider secara responsif
int rawBaseRef     = 0;
int rawShoulderRef = 0;
int rawElbowRef    = 0;
int rawGripperRef  = 0;
int lastTouchState = LOW;
unsigned long lastStepMs = 0;
const int ADC_DEADBAND   = 8;
const int MANUAL_STEP_MS = 14;

// Fungsi gerak halus serempak 4-DoF untuk sekuens otomatis & perintah Serial
void gerakHalus4(int tBase, int tShoulder, int tElbow, int tGripper, int jedaMs) {
  tBase     = constrain(tBase,     MIN_BASE,     MAX_BASE);
  tShoulder = constrain(tShoulder, MIN_SHOULDER, MAX_SHOULDER);
  tElbow    = constrain(tElbow,    MIN_ELBOW,    MAX_ELBOW);
  tGripper  = constrain(tGripper,  MIN_GRIPPER,  MAX_GRIPPER);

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

void sinkronReferensiSensor() {
  rawBaseRef     = analogRead(pinAnalogBase);
  rawShoulderRef = analogRead(pinAnalogShoulder);
  rawElbowRef    = analogRead(pinAnalogElbow);
  rawGripperRef  = analogRead(pinAnalogGripper);

  targetManualBase     = posBase;
  targetManualShoulder = posShoulder;
  targetManualElbow    = posElbow;
  targetManualGripper  = posGripper;
  lastTouchState       = digitalRead(pinTouchAuto);
}

// Sekuens otomatis Pick-and-Place presisi dari Kubus Ambil (55 deg) ke Meja Taruh (125 deg)
void jalankanPickAndPlace() {
  Serial.println("[AUTO] Memulai sekuens Pick and Place (Zero Collision)...");

  // 1. Arahkan Base ke Meja Zona Ambil Kiri (55 deg) & siapkan capit
  gerakHalus4(55, 90, 90, GRIPPER_OPEN, 18);
  delay(300);

  // 2. Turunkan Shoulder (102) & Elbow (106) tepat menghampiri Kubus Target
  gerakHalus4(55, 102, 106, GRIPPER_OPEN, 18);
  delay(300);

  // 3. Gerakkan Gripper mencengkeram di atas Kubus Target
  gerakHalus4(55, 102, 106, GRIPPER_CLOSE, 16);
  Serial.println("[AUTO] Kubus target terjepit di Zona Ambil (Base 55 deg).");
  delay(350);

  // 4. Angkat lengan ke ketinggian jelajah aman
  gerakHalus4(55, 84, 88, GRIPPER_CLOSE, 18);
  delay(250);

  // 5. Putar Base menuju Meja Zona Taruh Kanan (125 deg)
  gerakHalus4(125, 84, 88, GRIPPER_CLOSE, 18);
  delay(300);

  // 6. Turunkan Shoulder (102) & Elbow (106) tepat di atas Alas Hijau Zona Taruh
  gerakHalus4(125, 102, 106, GRIPPER_CLOSE, 18);
  delay(300);

  // 7. Buka Gripper untuk melepas objek pada Zona Taruh
  gerakHalus4(125, 102, 106, GRIPPER_OPEN, 16);
  Serial.println("[AUTO] Objek dilepaskan tepat di Zona Taruh (Base 125 deg).");
  delay(350);

  // 8. Angkat lengan & kembali mulus ke Home Position (90, 90, 90, 90)
  gerakHalus4(125, 88, 90, 90, 18);
  gerakHalus4(90,  90, 90, 90, 18);
  Serial.println("[AUTO] Siklus selesai -> Kembali ke Home Position (90,90,90,90).");

  sinkronReferensiSensor();
}

void setup() {
  Serial.begin(9600);
  pinMode(pinTouchAuto, INPUT);

  servoBase.attach(pinBase);
  servoShoulder.attach(pinShoulder);
  servoElbow.attach(pinElbow);
  servoGripper.attach(pinGripper);

  servoBase.write(posBase);
  servoShoulder.write(posShoulder);
  servoElbow.write(posElbow);
  servoGripper.write(posGripper);
  delay(500);

  sinkronReferensiSensor();

  Serial.println("=== SISTEM KENDALI ROBOT ARM 4-DOF (BAB 10 - V2 STABIL) SIAP ===");
  Serial.println("- Geser slider Analog A0..A3 untuk kendali sudut real-time mulus.");
  Serial.println("- Klik Touch_Auto_D2 atau ketik 'AUTO' untuk siklus Pick & Place.");
  Serial.println("- Ketik 'HOME' atau sudut 'B,S,E,G' (contoh: 60,100,102,95).");
}

void loop() {
  // 1. Deteksi instan klik Touch_Auto_D2 (Rising Edge LOW -> HIGH, tanpa jeda blocking)
  int curTouch = digitalRead(pinTouchAuto);
  if (curTouch == HIGH && lastTouchState == LOW) {
    Serial.println("[TOUCH D2] Tombol Auto aktif -> Menjalankan Pick & Place!");
    jalankanPickAndPlace();
  }
  lastTouchState = curTouch;

  // 2. Pembacaan perintah Serial Monitor ('AUTO', 'HOME', atau 'B,S,E,G')
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.equalsIgnoreCase("AUTO")) {
      jalankanPickAndPlace();
    } else if (input.equalsIgnoreCase("HOME")) {
      Serial.println("[SERIAL] Mengembalikan lengan ke Home Position...");
      gerakHalus4(90, 90, 90, 90, 16);
      sinkronReferensiSensor();
    } else {
      int k1 = input.indexOf(',');
      int k2 = input.indexOf(',', k1 + 1);
      int k3 = input.indexOf(',', k2 + 1);

      if (k1 > 0 && k2 > k1 && k3 > k2) {
        int tB = constrain(input.substring(0, k1).toInt(),      MIN_BASE,     MAX_BASE);
        int tS = constrain(input.substring(k1 + 1, k2).toInt(), MIN_SHOULDER, MAX_SHOULDER);
        int tE = constrain(input.substring(k2 + 1, k3).toInt(), MIN_ELBOW,    MAX_ELBOW);
        int tG = constrain(input.substring(k3 + 1).toInt(),     MIN_GRIPPER,  MAX_GRIPPER);

        Serial.print("[MANUAL] Bergerak ke -> Base: "); Serial.print(tB);
        Serial.print(" | Shoulder: "); Serial.print(tS);
        Serial.print(" | Elbow: ");    Serial.print(tE);
        Serial.print(" | Gripper: ");  Serial.println(tG);

        gerakHalus4(tB, tS, tE, tG, 16);
        sinkronReferensiSensor();
      }
    }
  }

  // 3. Pembacaan real-time 4 Sensor Analog (A0-A3) secara Non-Blocking
  int rBase     = analogRead(pinAnalogBase);
  int rShoulder = analogRead(pinAnalogShoulder);
  int rElbow    = analogRead(pinAnalogElbow);
  int rGripper  = analogRead(pinAnalogGripper);

  if (abs(rBase - rawBaseRef) >= ADC_DEADBAND) {
    rawBaseRef = rBase;
    targetManualBase = map(rBase, 0, 1023, MIN_BASE, MAX_BASE);
    Serial.print("[ANALOG A0] Target Base -> "); Serial.println(targetManualBase);
  }
  if (abs(rShoulder - rawShoulderRef) >= ADC_DEADBAND) {
    rawShoulderRef = rShoulder;
    targetManualShoulder = map(rShoulder, 0, 1023, MIN_SHOULDER, MAX_SHOULDER);
    Serial.print("[ANALOG A1] Target Shoulder -> "); Serial.println(targetManualShoulder);
  }
  if (abs(rElbow - rawElbowRef) >= ADC_DEADBAND) {
    rawElbowRef = rElbow;
    targetManualElbow = map(rElbow, 0, 1023, MIN_ELBOW, MAX_ELBOW);
    Serial.print("[ANALOG A2] Target Elbow -> "); Serial.println(targetManualElbow);
  }
  if (abs(rGripper - rawGripperRef) >= ADC_DEADBAND) {
    rawGripperRef = rGripper;
    targetManualGripper = map(rGripper, 0, 1023, MIN_GRIPPER, MAX_GRIPPER);
    Serial.print("[ANALOG A3] Target Gripper -> "); Serial.println(targetManualGripper);
  }

  // Eksekusi langkah interpolasi halus 1 derajat tiap 14 ms tanpa mengunci loop()
  if (millis() - lastStepMs >= MANUAL_STEP_MS) {
    lastStepMs = millis();
    bool moved = false;

    if (posBase != targetManualBase) {
      posBase += (posBase < targetManualBase) ? 1 : -1;
      servoBase.write(posBase);
      moved = true;
    }
    if (posShoulder != targetManualShoulder) {
      posShoulder += (posShoulder < targetManualShoulder) ? 1 : -1;
      servoShoulder.write(posShoulder);
      moved = true;
    }
    if (posElbow != targetManualElbow) {
      posElbow += (posElbow < targetManualElbow) ? 1 : -1;
      servoElbow.write(posElbow);
      moved = true;
    }
    if (posGripper != targetManualGripper) {
      posGripper += (posGripper < targetManualGripper) ? 1 : -1;
      servoGripper.write(posGripper);
      moved = true;
    }
    (void)moved;
  }
}
