# Lengan Robot 4-DoF Pick-and-Place (Arduino Uno R3)

Repositori aset 3D modular (`.glb`) dan kode kontrol Arduino (`.ino`) untuk proyek **Tugas Bab 9 Praktikum IoT** — perancangan mekanik di Tinkercad serta simulasi kinematika bebas benturan (*zero collision*) di AtumX Constructa.

## Identitas Mahasiswa
* **Nama:** Indra Mulyadi

## Tautan Proyek Publik
* **Desain 3D Tinkercad:** https://www.tinkercad.com/things/96vP3xPn7aq-robotarm4dofarduino
* **Simulasi AtumX Constructa:** https://constructa-page.atumx.in/share/LhOaXiP5gGlmzgtolbDj4vh2

## Spesifikasi Aset 3D Modular (`.glb`)
| Nama Berkas | Komponen | Dimensi (mm) | Detail Rekayasa Kustom |
| :--- | :--- | :---: | :--- |
| `part1_base.glb` | Landasan Dasar (Base) | 130 × 130 × 45 | Dudukan Arduino Uno R3 (4 standoff), menara Servo 1, jalur kabel, 4 lubang pengurang beban |
| `part2_upper_arm.glb` | Lengan Bawah (Upper Arm) | 100 × 55 × 110 | Meja putar (*turntable*), rumah Servo 2 & 3, lubang pengurang beban, lubang jalur kabel |
| `part3_forearm.glb` | Lengan Atas (Forearm) | 90 × 25 × 20 | Ceruk tanduk Servo 3, 3 slot pengurang beban, flensa depan & celah kabel |
| `part4_gripper.glb` | Penjepit (Gripper) | 45 × 40 × 25 | Rongga Servo 4, sepasang capit bergerigi, lubang pemangkas massa |

## Pemetaan Pin Arduino Uno R3 & Batas Sudut Aman
Pengendalian menggunakan fungsi interpolasi bertahap `gerakHalus()` dengan jeda `20 ms` per derajat agar transisi mulus dan bebas *self-collision*.

| Sendi (DoF) | Variabel Servo | Pin Sinyal PWM | Daya & Ground | Rentang Sudut Aman |
| :--- | :--- | :---: | :---: | :---: |
| Joint 1 — Base (Yaw) | `servoBase` | D9 | 5V & GND | 55° – 125° |
| Joint 2 — Shoulder (Pitch) | `servoShoulder` | D10 | 5V & GND | 80° – 102° |
| Joint 3 — Elbow (Pitch) | `servoElbow` | D11 | 5V & GND | 74° – 106° |
| Joint 4 — Gripper / Wrist | `servoGripper` | D6 | 5V & GND | 72° – 108° |
