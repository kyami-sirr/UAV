# QuadNav ESP32

Flight controller baru untuk quadcopter F450 di atas ESP32. Logika stabilisasi, estimasi, navigasi, dan waypoint-nya diturunkan dari INAV. Kamu memerintahnya lewat **Serial Monitor Arduino IDE** (kabel USB), tanpa aplikasi tambahan. Ada juga **rig mode**: model fisik virtual di dalam firmware, jadi misi waypoint bisa dicoba saat drone terpasang di rig bola-sendi (ball-joint).

Spesifikasi lengkap: `docs/superpowers/specs/2026-12-17-quadnav-esp32-design.md`.

## 1. Apa ini

Kode kontrol (`quadnav/fc_*.cpp`) adalah C++ biasa tanpa header Arduino. Ia diuji di PC (unit test dan simulator 6-DOF), lalu dipakai apa adanya di ESP32 lewat lapisan tipis `hal_*` dan `quadnav.ino`. Teori di balik tiap modul dijelaskan di `docs/firmware/`:

| Modul | Fungsi | Bab penjelasan |
|---|---|---|
| `fc_math` | vektor, quaternion, konversi koordinat | `00-gambaran-besar.md` |
| `fc_sensors` | pemetaan sumbu mentah ke FRD, kalibrasi, bias gyro | `01-sensor-gyro-acc.md` |
| `fc_filter` | PT1, biquad LPF, notch | `02-filter.md` |
| `fc_ahrs` | estimasi sikap (Mahony) | `03-estimasi-sikap-imu.md` |
| `fc_pid` | kontrol angle, rate, PID navigasi | `04-pid.md` |
| `fc_mixer` | mixer Quad X | `05-mixer.md` |
| `hal_io` (output ESC) | PWM motor | `06-output-motor.md` |
| `fc_ubx`, `fc_estimator` | GPS UBX, estimasi posisi/kecepatan | `07-navigasi-estimasi-posisi.md` |
| `fc_navctrl` | kontrol ketinggian dan posisi | `07-navigasi-estimasi-posisi.md` |
| `fc_mission` | daftar waypoint, mesin status navigasi | `08-waypoint.md` |
| `fc_rigsim`, `fc_core`, `fc_cli`, `fc_settings` | rig virtual, mode/arming/failsafe, perintah, setting | `00-gambaran-besar.md` |

(Semua nama bab ada di `docs/firmware/`.)

## 2. Wiring

Sama seperti v36.

| Fungsi | Pin ESP32 |
|---|---|
| I2C SDA (MPU9250 0x68, AK8963 0x0C, BMP280 0x76), 400 kHz | GPIO 21 |
| I2C SCL | GPIO 22 |
| GPS RX (dari TX modul GPS), UART2 | GPIO 16 |
| GPS TX (ke RX modul GPS) | GPIO 17 |
| PPM penerima | GPIO 19 |
| Baterai (ADC, pembagi 7.5k/30k) | GPIO 34 |
| LED | GPIO 2 |
| Motor M1 depan-kiri (CCW) | GPIO 13 |
| Motor M2 belakang-kiri (CW) | GPIO 4 |
| Motor M3 belakang-kanan (CCW) | GPIO 14 |
| Motor M4 depan-kanan (CW) | GPIO 27 |

## 3. Kompilasi dan unggah

Arduino IDE:

1. Pilih board **ESP32 Dev Module** (paket `esp32` by Espressif, core 3.3.x).
2. Buka `quadnav/quadnav.ino`. Tidak perlu library tambahan.
3. Unggah, lalu buka Serial Monitor: **115200 baud**, line ending **Newline**.

Lewat arduino-cli:

```
arduino-cli compile --fqbn esp32:esp32:esp32 quadnav
```

Saat boot, banner menampilkan `RIG MODE AKTIF` atau `MODE TERBANG BEBAS`. Kalibrasi accelerometer lama dari v36 diimpor otomatis (jika ada di flash); ketik `save` untuk menyimpannya.

## 3b. Tanpa remote (hanya di rig)

Kalau tidak memakai remote, ketik `set rx_enable 0` lalu `save`. Firmware memakai RC virtual yang diam (throttle bawah, mode Angle, izin laptop ON), jadi `arm`, `takeoff`, `mission start` dan `motor test` bisa langsung dari Serial Monitor. Banner boot menulis `TANPA REMOTE`.

- Hanya berlaku saat `rig_mode 1`. Dengan `rig_mode 0` (terbang bebas) firmware menolak arm tanpa remote.
- Tidak ada failsafe RC: satu-satunya penghenti adalah `kill` dari laptop (atau cabut daya). Kabel USB harus tetap terhubung.
- Membuka port Serial me-reset ESP32. Waypoint yang belum `mission save` ikut hilang; simpan dulu, lalu `mission load` setelah port dibuka.
- Uji tanpa baling-baling hanya membuktikan alur perintah dan arah motor. Drone tidak bisa miring, jadi posisi virtual tidak bergerak ke waypoint dan I-term rate menumpuk (motor timpang, wajar). Untuk uji alur tanpa baling-baling: `set rate_rp_i 0` dan `set rate_y_i 0` tanpa `save`.

### UI sederhana (tanpa Arduino IDE)

`python3 tools/quadnav_ui.py`: pilih port, klik Hubungkan, tunggu "siap". Ada tombol untuk perintah umum, telemetri live, kolom perintah bebas, dan KILL (atau tombol Spasi). Tutup Arduino IDE / Betaflight dulu.

### Hasil uji di rig F450 ini (17 Des 2026, tanpa remote, power supply 12 V)

Nilai ini dipakai dan disimpan di drone (`save`). Gain bawaan lebih kaku dan berosilasi di rig.

| Setting | Nilai rig | Catatan |
|---|---|---|
| `angle_p` / `rate_rp_p` / `rate_rp_i` / `rate_rp_d` | 3 / 2 / 3 / 0.03 | AltHold: roll/pitch rms ~0,7 derajat. Satu langkah lebih kaku (4 / 2.5 / 4 / 0.04) berosilasi ~13 derajat |
| `nav_max_bank` / `nav_speed` | 12 / 1 | |
| `nav_face_wp` | 0 | drone tidak berputar ke arah waypoint |
| `mix_pitch_flip` | 0 | dicek: tiap motor sendiri di 1300 us memiringkan drone ke arah yang benar |

Misi uji (WP 10 m utara, hold 5 s di WP 10 m timur laut, land di home): ketinggian leg ~2,9 m, roll/pitch maks ~10 derajat (rms ~2,2), mendarat 0,1 m dari home, disarm otomatis.

GPS di dalam ruangan: `sat 0, fix 0, hacc 4294967.5 m` itu normal (nilai u-blox saat belum ada satelit); modul tetap mengirim NAV-PVT 5 Hz. Di rig posisi memakai `rig_home_lat_e7/lon_e7`.

## 4. Atur failsafe penerima FS-iA6B

Penerima tetap mengirim frame PPM yang valid setelah remote dimatikan, dengan nilai failsafe. Firmware mengenalinya sebagai RC hilang jika tidak ada frame selama `rc_timeout_ms` atau **CH3 < 950 us** (`rx_failsafe_us`). CH6 OFF bukan tanda RC hilang: CH6 OFF hanya berarti pilot mengambil alih dari laptop. Failsafe CH6 OFF dipasang supaya laptop tidak memegang kendali saat RC hilang. Maka:

1. Set endpoint throttle (CH3) di remote ke 120%.
2. Turunkan stik throttle ke paling bawah (CH3 jauh di bawah 1000 us).
3. Di menu failsafe FS-i6, simpan nilai failsafe **CH3** (posisi stik sekarang, sekitar 900 us) dan **CH6 OFF**.
4. Kembalikan endpoint throttle ke **100%**. Wajib: jika tetap 120%, stik paling bawah terbaca sekitar 900 us, firmware menganggap RC hilang saat throttle rendah, dan arm ditolak.
5. Stik throttle paling bawah, remote hidup: `status` harus `rc ok`. Matikan remote: `status` harus `rc HILANG`. Hidupkan lagi: harus kembali `rc ok`.

Jangan pernah menurunkan `rx_failsafe_us` untuk "memperbaiki" `rc HILANG` saat stik di bawah: perbaiki endpoint-nya (langkah 4). Jangan terbang sebelum langkah 5 lolos.

## 5. Daftar perintah

Ketik `help` untuk daftar di perangkat. Perintah (contoh nilai):

| Perintah | Fungsi |
|---|---|
| `help` | daftar perintah |
| `status` | ringkasan keadaan |
| `status loop` | waktu loop dan overrun |
| `status gps` | satelit, fix, home |
| `status imu` | roll/pitch/heading, gyro |
| `status nav` | status navigasi, jarak WP |
| `tele 10` | telemetri CSV 10 Hz (1-50) |
| `tele off` | matikan telemetri |
| `arm` | arm. Syarat: CH6 ON, RC valid, CH3 < 1050, kalibrasi gyro boot selesai, tidak sedang motor test/kalibrasi, IMU sehat, roll dan pitch < 25 derajat, baterai di atas `bat_crit_v` (diabaikan jika < 3 V, mis. lewat USB) |
| `disarm` | disarm |
| `kill` | motor mati seketika |
| `takeoff 5` | naik ke 5 m lalu POSHOLD |
| `mode angle` | mode Angle |
| `mode althold` | mode AltHold |
| `mode poshold` | mode PosHold |
| `wp add -6.2001 106.8166 10` | waypoint (lat lon alt), kecepatan opsional di belakang |
| `wp hold -6.2001 106.8166 10 30` | tahan 30 detik di titik |
| `wp land -6.2001 106.8166` | mendarat di titik |
| `wp rth` | kembali ke home |
| `wp here` | titik di posisi drone sekarang |
| `wp here 10` | idem, ketinggian 10 m |
| `wp list` | tampilkan waypoint |
| `wp del 1` | hapus waypoint ke-1 |
| `wp clear` | hapus semua waypoint |
| `mission start` | mulai misi |
| `mission pause` | jeda |
| `mission resume` | lanjut |
| `mission abort` | batalkan |
| `mission goto 2` | lompat ke waypoint ke-2 |
| `mission save` | simpan misi ke flash |
| `mission load` | muat misi dari flash |
| `rth` | return to home |
| `land` | mendarat |
| `set looptime_us 2000` | ubah setting |
| `get looptime_us` | baca setting |
| `dump` | tampilkan semua setting |
| `save` | simpan setting ke flash |
| `defaults` | kembalikan setting ke default (lalu `save`) |
| `calib acc` | kalibrasi accelerometer/level (drone datar) |
| `calib mag` | mulai kalibrasi kompas. Putar drone pelan-pelan ke semua orientasi (sekitar 30-60 detik) |
| `calib mag stop` | akhiri dan hitung. Ditolak jika rentang salah satu sumbu terlalu kecil: ulangi dengan gerakan lebih lengkap |
| `motor test 1 1150 2` | uji motor 1 pada 1150 us selama 2 detik |
| `motor test all 1150 2` | uji semua motor |

Contoh urutan di rig:

```
arm
takeoff 5
wp here
wp add -6.2001 106.8166 10
wp hold -6.2001 106.8166 10 20
mission start
tele 10
kill
```

`motor test`, `calib`, `defaults`, `mission load`, `save`, serta `set` untuk `rig_mode`, `looptime_us`, `esc_rate_hz`, `rig_pwm_max`, `rig_pwm_offset`, `rig_tilt_max`, `max_tilt_disarm` dan setting kalibrasi ditolak saat armed. `defaults` tidak menghapus kalibrasi gyro yang diukur saat boot. Ketinggian `wp add`/`wp hold` harus 1..120 m relatif terhadap home. `motor test` maksimal 1300 us dan 5 detik, hanya saat disarm.

## 6. Urutan uji bertahap

Jangan loncat tahap.

### (a) Meja, tanpa baling-baling

1. `status imu`. Miringkan drone: sisi kanan turun harus roll positif, hidung naik harus pitch positif, putar searah jarum jam harus heading naik.
2. `motor test 1 1150 2` sampai `motor test 4 1150 2`. Cocokkan urutan dan arah putar dengan tabel wiring (M1 CCW, M2 CW, M3 CCW, M4 CW).
3. Matikan remote: `status` harus `rc HILANG` (bagian 4).
4. Cek bangku: `status` menunjukkan hitungan error I2C, harus tetap 0 (pembacaan sekarang memakai repeated start, v36 tidak). `status loop`: jika overrun banyak, `set looptime_us 2000` lalu `save`. Kalibrasi `bat_scale` dengan multimeter: `bat_scale` baru = `bat_scale` sekarang x (tegangan multimeter / tegangan `status`), karena tegangan di `status` sudah memakai skala yang berlaku. Contoh: `bat_scale` 1, multimeter 12.40 V, `status` 12.00 V, maka `set bat_scale 1.0333`, lalu `save`.

### (b) Rig, mode Angle

Baling-baling dipasang, drone di rig bola-sendi. **Tahan rangka dalam posisi datar saat arm.** Arm saat rangka bersandar di penahan memicu disarm otomatis (rig-tilt).

`rate_rp_i` dinaikkan ke 8 (v36: 0.2) berdasarkan fisika rig di simulator. Verifikasi di rig sungguhan: mode Angle, gerak stik kecil bertahap, perhatikan osilasi dan windup, sebelum terbang bebas. Atur `angle_p`, `rate_rp_p`, `rate_rp_d` dengan `set`, lalu `save`.

Saat armed, `set` langsung berlaku untuk gain rate (`rate_rp_p/i/d`, `rate_y_p/i/d`), `angle_p`, `max_angle`, `max_rate_rp`, `max_yaw_rate`, dan setting navigasi (`nav_speed`, `wp_radius`, `rth_alt`, dst.). Filter (`gyro_lpf_hz`, `gyro_notch_*`, `dterm_lpf_hz`, `acc_lpf_hz`), `iterm_limit`, `pid_sum_limit`, kontroler ketinggian/posisi (`alt_p`, `vz_*`, `max_climb`, `max_descent`, `hover_thr_us`, `pos_p`, `vel_*`, `nav_max_bank`), batas motor/throttle, dan bobot estimator (`w_*`, `gps_min_sats`, `max_eph`) baru berlaku setelah disarm lalu arm lagi; jawabannya `OK (berlaku setelah arm ulang)`.

### (c) Rig + misi virtual

Di dalam ruangan tanpa fix GPS, home rig = `rig_home_lat_e7`/`rig_home_lon_e7` (default 0, 0). Set ke lokasimu (derajat x 10^7, mis. `set rig_home_lat_e7 -62001234`, `set rig_home_lon_e7 1068166000`, lalu `save`) supaya titik `wp add` berada dalam `wp_max_dist` dari home.

1. `arm`, `takeoff 5` (di rig mode, fisika translasi dihitung firmware).
2. `wp here`, lalu tambah titik berjarak sekitar 15 m dengan `wp add`.
3. `mission start`, pantau `tele 10`.
4. Hentikan dengan `mission abort`, `land`, atau `kill`.

### (d) Nanti: terbang bebas (`rig_mode 0`)

Hanya setelah (a) sampai (c) lolos. Checklist:

- [ ] Failsafe FS-iA6B terverifikasi (`rc HILANG` saat remote mati).
- [ ] `status gps` sebelum arm: sat >= 6, fix 3D. Home baru diset saat arm (atau setelah arm selama masih di darat); cek `status gps` setelah arm: home `ada`. Jika tidak, disarm dan tunggu fix.
- [ ] Baterai terisi; `bat_scale` sudah dikalibrasi. Dengan baterai terpasang, `status` harus menunjukkan tegangan sebenarnya: jika terbaca < 3 V (lewat USB, atau kabel ADC lepas) semua pengaman baterai mati.
- [ ] Kompas dikalibrasi (`calib mag`), heading benar.
- [ ] Arah dan urutan motor terverifikasi, baling-baling terpasang benar.
- [ ] `rate_rp_i` dan gain terverifikasi di rig.
- [ ] Area lapang, orang jauh, tangan siap di saklar CH6 dan `kill`.
- [ ] `set rig_mode 0`, `save`, reboot, banner harus `MODE TERBANG BEBAS`.

## 7. Pengaman dan batasan

- Rig mode: PWM fisik = min(perintah - `rig_pwm_offset` (150), `rig_pwm_max` (1600)), tidak pernah di bawah 1000. Model virtual memakai PWM *perintah*.
- Rig tilt lebih dari 35 derajat selama lebih dari 0,1 detik: disarm. Di luar rig mode, tilt lebih dari 60 derajat: disarm.
- CH6 OFF mengembalikan kendali ke pilot dan tidak pernah mematikan motor.
- RC hilang (tidak ada frame PPM > 500 ms, atau CH3 < 950) memicu failsafe.
- Chip CH340 tidak bisa mendeteksi kabel USB yang dicabut, jadi firmware tidak tahu laptop hilang. Pengaman laptop-putus ada di remote: CH6 OFF atau `kill`.
- `rig_mode 0` hanya untuk terbang bebas. Jangan pasang di rig dengan `rig_mode 0`, dan lepas baling-baling saat uji meja.
- `motor test` hanya saat disarm, maks 1300 us, maks 5 detik.
- IMU tidak terbaca (error I2C, atau chip reset sehingga semua nilai 0) lebih dari 50 ms saat armed: disarm (`IMU HILANG`).
- Terbang bebas: home hanya diset di darat. Jika fix GPS baru datang saat sudah terbang, home tetap kosong: RTH dan misi ditolak, dan failsafe akan mendarat di tempat.
- Terbang bebas: PosHold, misi, RTH, dan takeoff dengan GPS butuh data kompas dalam 1 detik terakhir (jika tidak, ditolak). Kompas hilang saat terbang (`KOMPAS HILANG`): PosHold turun ke AltHold, misi/RTH berubah jadi mendarat tanpa tahan posisi. Baro hilang (`BARO HILANG, TURUN`): AltHold/PosHold/auto turun dengan throttle tetap sedikit di bawah `hover_thr_us`; ambil alih dengan CH5 ke Angle. Rig mode tidak terpengaruh.
- Setelah mendarat dengan AltHold/PosHold, jika disarm lewat stik tidak jalan, pindahkan CH5 ke Angle dengan throttle paling bawah lalu disarm lewat stik, atau pakai `kill`.

## 8. Menjalankan uji PC

```
make -C quadnav-esp32/test
```

Hasil yang diharapkan: `ALL TESTS PASSED (N)` dan `SCENARIOS 7/7 PASS`. Uji ini juga memeriksa bahwa semua perintah di bagian 5 dikenali firmware (`test_readme_commands.cpp`).

## 9. Setting penting

Nilai default (output `dump`; ketik `dump` untuk daftar lengkap termasuk kalibrasi):

| Setting | Default | Keterangan |
|---|---|---|
| `rig_mode` | 1 | 1 = rig virtual, 0 = terbang bebas |
| `rig_pwm_max` / `rig_pwm_offset` | 1600 / 150 | batas PWM fisik di rig |
| `rig_tilt_max` | 35 | derajat |
| `max_tilt_disarm` | 60 | derajat, di luar rig mode |
| `looptime_us` | 1000 | |
| `angle_p` | 4.2 | |
| `max_angle` | 30 | derajat |
| `rate_rp_p` / `rate_rp_i` / `rate_rp_d` | 3.8 / 8 / 0.06 | |
| `rate_y_p` / `rate_y_i` | 3.2 / 1.5 | |
| `motor_idle_us` / `motor_max_us` | 1100 / 2000 | |
| `throttle_max_us` | 1850 | |
| `hover_thr_us` | 1540 | |
| `esc_rate_hz` | 400 | |
| `max_climb` / `max_descent` / `land_speed` | 1.5 / 1 / 0.5 | m/s |
| `nav_speed` / `nav_max_bank` | 2 / 20 | m/s, derajat |
| `wp_radius` / `wp_max_dist` | 2 / 500 | m |
| `rth_alt` | 10 | m |
| `gps_min_sats` / `max_eph` | 6 / 3 | |
| `rx_failsafe_us` / `rc_timeout_ms` | 950 / 500 | |
| `rx_enable` | 1 | 0 = tanpa remote, hanya di rig (lihat 3b) |
| `nav_face_wp` | 1 | 0 = drone tidak berputar menghadap waypoint. Di rig pakai 0: putaran yaw menyedot tenaga mixer sampai ketinggian anjlok |
| `mix_pitch_flip` | 0 | 1 jika mengangkat sisi M1/M4 membuat `pitch` negatif (sumbu depan IMU menghadap M2/M3). Cek dengan tangan, motor mati, sebelum arm pertama |
| `bat_scale` | 1 | baru = sekarang x (multimeter / status), lihat 6(a) |
| `bat_warn_v` / `bat_crit_v` | 10.5 / 9.9 | V; semua pengaman baterai mati jika tegangan terbaca < 3 V |
| `rig_home_lat_e7` / `rig_home_lon_e7` | 0 / 0 | home rig tanpa fix GPS, lihat 6(c) |
