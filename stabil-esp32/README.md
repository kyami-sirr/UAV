# Stabil-ESP32: stabilisasi F450 di rig

Firmware ESP32 dengan satu tujuan: F450 diam dan level di rig bola-sendi, tanpa osilasi. Tekniknya diadaptasi dari:
- **Betaflight**: lowpass gyro, *dynamic notch* (FFT), D-term dari pengukuran, feedforward, I-term relax, blackbox;
- **PX4**: error sikap quaternion, mixer berprioritas (roll/pitch tidak pernah dikorbankan);
- **ArduPilot**: autotune "twitch" dan linearisasi thrust.

Tanpa remote, tanpa navigasi. Kendali lewat laptop, baik dengan kabel USB maupun nirkabel lewat ESP32 kedua (ESP-NOW).

## Keselamatan
- **Uji tanpa baling-baling dulu** setiap kali firmware atau gain berubah.
- PWM motor dibatasi maksimal `motor_max_us` 1600 µs. Motor selalu naik bertahap, `thr_ramp_us_s` 100 µs per detik (arm: 1000 → idle 1100 dalam 1 s, ke hover 1300 dalam 3 s; `motor test` juga).
- Motor mati otomatis kalau:
  - drone miring lebih dari 35° (`tilt_disarm_deg`);
  - sudah armed 120 detik (`max_arm_s`);
  - IMU gagal;
  - tautan ESP-NOW hilang lebih dari 500 ms (`link_timeout_ms`).
- Darurat: ketik `kill`, tekan tombol **BOOT** di ESP32 ground, atau **putus daya power supply**.
- Menutup terminal di port ESP32 ground juga mengirim KILL, karena adaptor CH340 menarik GPIO0 ke LOW.
- Kalibrasi throttle ESC SimonK (1000–2000 µs) dilakukan manual, tanpa baling-baling, mengikuti manual ESC. Firmware ini tidak pernah melakukannya sendiri.

## Upload
| Board | Port | Perintah |
|---|---|---|
| Drone (ESP32, CP2102) | `/dev/ttyUSB0` | `arduino-cli compile --fqbn esp32:esp32:esp32:UploadSpeed=115200 stabil -u -p /dev/ttyUSB0` |
| Ground (ESP32-S3, CH340) | `/dev/ttyUSB1` | `arduino-cli compile --fqbn esp32:esp32:esp32s3:UploadSpeed=115200 ground -u -p /dev/ttyUSB1` |

Ground berpasangan sendiri dengan drone saat boot (`# TERHUBUNG ke drone ...`). Setelah itu semua perintah dan balasan sama persis dengan lewat kabel. Perintah khusus ground: `!diam <detik>` membungkam radio untuk menguji failsafe.

Terminal: `python3 -m serial.tools.miniterm /dev/ttyUSB1 115200 --eol LF --echo`. Membuka port me-restart board; tunggu `# KALIBRASI GYRO SELESAI` (drone) atau `# TERHUBUNG` (ground).

## Cara pakai
```
hold 30          tahan 30 s di hover_thr_us dengan gain sekarang, lalu cetak: HASIL hold: roll rms .. maks ..
arm              lalu: thr 1300  (tunggu stabil beberapa detik)
autotune all     roll -> pitch -> yaw; ketik apa saja = batal (gain dikembalikan); selesai = disarm otomatis
hold 30          ukur lagi
save             simpan gain ke flash (hanya saat disarm)
```
Batas aman autotune: satu kali jalan, P naik paling banyak 3×, D 4×, dan `angle_p` 1,5×. Jalankan lagi kalau ingin lebih jauh.

Supaya motor tidak panas, autotune jalan `at_on_s` 30 detik lalu istirahat `at_off_s` 30 detik (motor turun pelan sampai diam, tetap armed). Sebelum menyala lagi ada aba-aba: motor berputar pelan 2 detik, diam 1,5 detik, lalu naik pelan ke hover. `set at_off_s 0` = tanpa istirahat. Dengan istirahat, batas armed sesi autotune 30 menit.

Perintah lain: `help`, `status`, `set/get/dump/defaults`, `calib level`, `motor test <1-4|all> <us> <s>` (≤1300 µs, ≤5 s, tanpa baling-baling), `tele <hz>|off`, `log start`, `log dump`.

## Mengukur (blackbox)
```
python3 tools/capture.py -o hold.txt arm "thr 1300" sleep:5 "log start" sleep:6 disarm "log dump" sleep:40
python3 tools/analyse.py hold.txt      # rms/maks, step response, puncak getaran; grafik hold.txt.png
```
Blackbox merekam 500 Hz selama ±4,5 s (sebesar RAM bebas).

## Tes di PC
`make -C test`: unit test, simulasi rig closed-loop (pivot di bawah CG, motor lag 40 ms, getaran 105 Hz), dan cek salinan `sb_link` ground.
