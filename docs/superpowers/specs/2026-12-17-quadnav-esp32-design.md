# QuadNav ESP32: firmware drone waypoint dengan logika INAV

Tanggal: 17 Des 2026. Status: desain, menunggu persetujuan pemilik.

## Maksud dan alasan

Pemilik punya quad F450 dengan flight controller ESP32 buatan sendiri, QuadFS v36 (`DRONE-F450---MICROCONTROLLER/`). QuadFS sudah diuji sampai rig darat (R3), tapi **belum bisa terbang waypoint secara nyata**:

- di versi terbang, modul nav dimatikan (`NAV_ENABLE 0`);
- waypoint hanya jalan di rig R3, dengan GPS dan baro virtual dari MATLAB.

Pemilik juga ingin drone yang "stabil seperti DJI". Sebelas bab dokumentasi `docs/firmware/` sudah membedah INAV 9.1.0 dan menemukan apa yang membuat INAV stabil.

Tujuannya adalah program **baru**, di folder baru, untuk hardware yang sama. Program ini:

- memakai logika INAV yang diadaptasi ke ESP32 supaya stabil dan bisa terbang waypoint;
- untuk sementara dikendalikan dari laptop dengan mengetik perintah di Serial Monitor Arduino IDE.

Ada dua jenis misi: **bergerak** melewati titik, dan **diam di titik**, baik selama sekian detik maupun tanpa batas.

Pemilik memilih pendekatan 1 (tulis ulang dengan arsitektur INAV) dan meminta pengerjaan "sangat maksimal".

## Tujuan

1. **Stabilisasi meniru struktur INAV yang sudah dibedah:**
   - filter gyro: PT1, notch opsional;
   - sikap dengan quaternion Mahony dan pembobotan akselerometer;
   - PID rate dengan D dari pengukuran yang difilter, anti-windup saat mixer jenuh, dan dt terukur;
   - loop sudut ke rate;
   - mixer Quad X dengan desaturasi.
2. **Estimator posisi dan ketinggian gaya INAV.** Prediksi memakai akselerometer di kerangka bumi; koreksi memakai GPS (posisi dan kecepatan) serta baro, dengan bobot `inav_w_*`. Bias akselerometer ikut dipelajari.
3. **Kontrol posisi dan ketinggian bertingkat gaya INAV:**
   - posisi → kecepatan → percepatan → sudut;
   - ketinggian → laju naik → throttle, dengan hover throttle dan kompensasi miring.
4. **Misi waypoint dengan semantik INAV:**
   - WAYPOINT (lewat);
   - POSHOLD_TIME (diam N detik);
   - LAND;
   - RTH;
   - WP terakhir tanpa LAND/RTH berarti diam tanpa batas, sama seperti INAV.
   
   Misi bisa disimpan ke memori (NVS).
5. **Shell perintah teks lewat kabel USB** langsung ke drone (Serial Monitor Arduino IDE, line ending "Newline"). Kabel tetap tersambung selama drone di rig. Shell ini dipakai untuk arm, takeoff, misi, setting, kalibrasi, uji motor, status, dan telemetri.
6. **Lapisan keselamatan:**
   - remote FS-i6 tetap jadi kill switch dan pengambil alih;
   - failsafe RC dan baterai;
   - batas sudut;
   - pemeriksaan pra-arm;
   - uji motor hanya saat disarm.
7. **Bisa diuji di PC sebelum diuji di drone.** Inti kontrol ditulis dalam C++ murni tanpa Arduino, lalu diuji dengan unit test dan simulator 6-DOF sederhana memakai parameter F450 yang sudah diukur. Sketch juga harus lolos `arduino-cli compile` untuk ESP32.
8. **Dokumentasi berbahasa Indonesian** di folder baru: wiring, daftar perintah, urutan uji bertahap, dan penjelasan tiap modul dengan tautan ke bab `docs/firmware/`.

## Bukan tujuan

- ESP-NOW, sketch master/bridge, dan link nirkabel apa pun (ditunda).
- Kompatibel dengan INAV Configurator atau MSP. Itu proyek UI peta berikutnya, bukan sekarang.
- FFT dynamic notch, RPM filter, dan DShot. ESC yang dipakai adalah PWM 30 A.
- Pesawat sayap tetap, OSD, dan blackbox ke kartu SD. Log hanya lewat Serial.
- Kompatibel dengan MATLAB, `fc_mex`, atau SIL/HIL lama.
- Mengubah folder `DRONE-F450---MICROCONTROLLER/`. Folder itu hanya dibaca sebagai sumber driver dan nilai kalibrasi.

## Yang dianggap gagal walau secara teknis jalan

- Drone bisa arm, atau motor bisa berputar, tanpa izin dari remote. Contohnya: tanpa sinyal RC yang sah, atau saat saklar izin laptop mati.
- Perintah laptop tetap mengendalikan drone setelah pilot menggerakkan stik.
- Kehilangan link laptop atau RC membuat drone terbang liar, bukan hold, RTH, atau mendarat.
- Uji motor bisa jalan saat armed.
- Kode bisa dikompilasi tapi tidak pernah dijalankan dalam simulasi tertutup.

## Batasan dan hardware tetap

Semua diambil dari README dan `quadfs_v36.ino`.

**Board dan sensor:**
- Board: ESP32-WROOM-32 DevKit 38 pin, CH340, board "ESP32 Dev Module", core esp32 3.3.12 (terpasang).
- GY-91 di I²C 400 kHz, SDA 21 dan SCL 22:
  - MPU9250 0x68: gyro ±500 dps (65,5 LSB/dps), acc ±8 g (4096 LSB/g);
  - AK8963 0x0C lewat bypass;
  - BMP280 0x76.
  
  Urutan register dan rumus kompensasi BMP280 disalin dari v36.
- GPS NEO-M8N di UART2: RX 16, TX 17.

**Motor dan ESC:**
- Motor: M1 depan-kiri CCW (GPIO 13), M2 belakang-kiri CW (GPIO 4), M3 belakang-kanan CCW (GPIO 14), M4 depan-kanan CW (GPIO 27).
- Tanda mixer sama dengan v36, yang sudah tervalidasi di rig.
- ESC 30 A PWM 1000–2000 µs.

**Input dan daya:**
- PPM FS-iA6B di GPIO 19, memakai ISR bingkai-utuh t3.3.
- Baterai di GPIO 34, pembagi 30 k / 7,5 k. LED di GPIO 2.

**Rangka dan nilai kalibrasi:**
- F450: massa 0,945 kg, lengan 0,225 m, Ixx/Iyy/Izz 8,398 / 8,588 / 16,926 ×10⁻³ kg·m².
- Kurva thrust: T(u) = 169,8u + 475,5u² gram, u = (PWM−1000)/1000; hover ≈ 1543 µs.
- Kalibrasi kompas v36 jadi nilai awal: bias −136,79 / 442,25 / 55,97; skala 1,0016 / 0,9838 / 1,0150; koreksi 2× sin2 0,63° dan cos2 −3,25°.
- Kalibrasi acc diambil dari NVS ("drone_data") bila ada.

**Link laptop:** kabel USB (CH340) ke Serial0, 115200 baud. Wi-Fi dan ESP-NOW tidak dipakai. CH340 tidak bisa mendeteksi kabel dicabut atau Serial Monitor ditutup, jadi keselamatan tidak bergantung pada link laptop.
- Paket maksimal 250 byte.

**Bus I²C dan anggaran waktu:**
- Satu baca IMU 14 byte di 400 kHz butuh ≈ 0,4 ms.
- Kompas dan baro dibaca bergiliran di slot berbeda.
- Waktu loop dan overrun diukur dan dilaporkan.

## Pendekatan yang dipertimbangkan

1. **Tulis ulang dengan arsitektur INAV (DIPILIH pemilik).**
   - Driver sensor, ISR PPM, dan nilai kalibrasi yang terbukti dipakai ulang.
   - Seluruh logika kontrol, estimasi, dan nav ditulis baru mengikuti INAV.
   - Inti dalam C++ murni sehingga bisa diuji di PC.
   - Kelemahannya: hasil SIL/HIL/R3 lama tidak berlaku untuk inti baru, jadi validasi diulang lewat simulator PC dan uji bertahap.
2. **Tambal `fc_core` lama bagian demi bagian.** Rantai MATLAB tetap jalan, tapi struktur lama membatasi perbaikan: Kalman 1-D, jadwal slot 500 Hz, dan mixer tanpa desaturasi.
3. **Port kode INAV asli.** Tidak dipilih karena terlalu terikat STM32 dan sistem build INAV.

## Rancangan

### Tata letak folder (baru)

```
revers-CleanFlight/quadnav-esp32/
├── README.md                 panduan Indonesia: wiring, perintah, urutan uji, peta modul → bab docs/firmware
├── quadnav/                  sketch drone (Arduino IDE: buka quadnav.ino)
│   ├── quadnav.ino           setup/loop, penjadwal, task core 0
│   ├── hal_*.cpp/.h          lapisan hardware: imu_mpu9250, mag_ak8963, baro_bmp280, gps_ubx, rc_ppm, motor_ledc, link_espnow, nvs
│   └── fc_*.cpp/.h           inti tanpa Arduino: math (quat, vektor), filter, imu_ahrs, pid, rate_ctrl, mixer,
│                             pos_estimator, pos_ctrl, alt_ctrl, nav_mission, flight_mode, failsafe, settings, cli
└── test/                     uji PC (g++): unit test tiap modul inti + simulator 6-DOF F450 + skenario misi
```

Arduino IDE hanya mengompilasi berkas di folder sketch, jadi inti tinggal di `quadnav/`. `test/` mengompilasi berkas yang sama dari sana, sehingga hanya ada satu salinan kode.

### Penjadwalan (core 1, loop utama)

- Loop kontrol ditargetkan **1 kHz**. Dengan setting `looptime_us` bisa diubah ke 500 Hz bila overrun muncul.
- Tiap iterasi:
  1. baca IMU;
  2. filter gyro;
  3. AHRS;
  4. loop sudut;
  5. PID rate;
  6. mixer;
  7. tulis motor.
  
  dt diukur dengan `micros()`, seperti INAV yang memakai dt terukur untuk I dan D.
- Kompas dibaca 50 Hz dan baro ≈ 50 Hz, di slot berbeda supaya satu iterasi tidak membaca IMU, kompas, dan baro sekaligus.
- Estimator posisi berjalan tiap iterasi untuk prediksi, dengan koreksi saat data baru tiba. Controller posisi, ketinggian, dan nav berjalan **50 Hz**, sama dengan laju publish INAV.
- Core 0 menangani:
  - parsing GPS UBX;
  - shell perintah;
  - telemetri.
  
  Pertukaran data dengan core 1 lewat snapshot dalam bagian kritis.
- Statistik loop dilaporkan oleh perintah `status loop`: rerata, maksimum, overrun, dan error I²C.

### Stabilisasi (mengikuti bab 01–06)

**Gyro dan akselerometer:**
- DLPF MPU9250 diubah ke 184 Hz (CONFIG=1). v36 memakai 41 Hz dengan delay ≈ 5,9 ms. Sample 1 kHz.
- Lalu PT1 gyro `gyro_lpf_hz` (default 60 Hz, default INAV) dan notch statis opsional (`gyro_notch_hz`, default mati), diisi dari hasil log getaran.
- Akselerometer: PT1 `acc_lpf_hz` 15 Hz. Kalibrasi 6 posisi atau level lewat perintah.

**AHRS:**
- Quaternion Mahony seperti `imu.c` INAV: Kp 0,2 dan Ki 0,005 (`ahrs_dcm_kp/ki`).
- Bobot acc berbentuk kurva lonceng terhadap |a|, dan acc diabaikan saat laju putar tinggi.
- Koreksi yaw dari kompas: tilt-compensated di dalam Mahony, Kp_mag 0,2.
- Saat boot gain dikalikan 10 sampai sikap konvergen.
- Keluaran: roll, pitch, yaw, matriks rotasi, dan acc kerangka bumi.

**Loop sudut dan PID rate:**
- Loop sudut: P sudut → target rate, dengan batas rate. Stik ke sudut memakai batas `max_angle` 30°.
- PID rate per sumbu:
  - P dari error;
  - I dengan batas dan anti-windup: I dibekukan atau dibatasi saat mixer jenuh, juga saat throttle rendah dan belum terbang;
  - D dari pengukuran gyro (bukan error), lewat LPF `dterm_lpf_hz` (biquad, default 50 Hz);
  - keluaran dibatasi ±400 µs.
- Gain awal diambil dari gain v36 yang lolos rig (P 3,8, I 0,2, D 0,06 pada roll/pitch; yaw 3,2 / 1,5 / 0; sudut 4,2). Unit diubah ke kerangka baru supaya titik awalnya sama.
- Semua gain bisa diubah lewat `set`.

**Mixer dan motor:**
- Mixer Quad X dengan tanda v36, plus desaturasi INAV: rentang RPY diskalakan bila melebihi jendela, lalu throttle digeser. Ini menggantikan pemotongan per motor di v36.
- Idle 1100 µs (`motor_idle_us`) dan maksimum 2000 µs.
- Kompensasi miring throttle untuk mode ketinggian.
- Output ESC memakai LEDC **400 Hz** dengan resolusi 14 bit. v36 memakai 500 Hz, yang pulsanya 2000 µs = 100 % duty. Bisa diubah ke 50–490 Hz dengan setting.

### Estimasi dan kontrol posisi (mengikuti bab 07)

**GPS:**
- Saat boot GPS diatur ke protokol **UBX NAV-PVT** (menggantikan NMEA dan TinyGPSPlus): 5 Hz, 115200 baud, mode dinamis "airborne <1g".
- Diambil lat, lon, tinggi, velN/E/D, hAcc/vAcc, numSV, dan fixType.
- Pesan konfigurasi dikirim di 9600, 38400, dan 57600 baud supaya modul dari baud mana pun bisa dikonfigurasi.

**Estimator gaya INAV:**
- Home ditetapkan saat arm. Posisi dalam meter NE lokal.
- Prediksi dari acc bumi. Koreksi XY dari GPS dengan w_p 1,0 dan w_v 2,0; koreksi Z dari baro dengan w_z 0,35.
- Bias acc dipelajari (w_bias 0,01).
- EPH dan EPV, flag valid, dan timeout GPS.

**Kontrol ketinggian:**
- P ketinggian 0,5/s → laju naik, maks `nav_max_climb` 1,5 m/s.
- PID laju naik → throttle.
- Feedforward `hover_throttle`: awal 1500 µs; bisa di-set atau dipelajari dari rerata saat hover.
- Ditambah kompensasi miring.

**Kontrol posisi:**
- P posisi 0,65/s → kecepatan, maks `nav_speed`.
- PID kecepatan (P 2,0, I 0,15, D 1,0 pada pengukuran dengan LPF 2 Hz) → percepatan.
- Percepatan → sudut atan(a/g), diputar dengan heading, dibatasi `nav_max_bank` (default **20°**, lebih ketat dari 35° di INAV).

**Mode terbang**, dipilih oleh saklar RC CH5 (3 posisi) dan perintah:
- ANGLE: stik → sudut, throttle manual.
- ALTHOLD: + kunci ketinggian; stik throttle di tengah berarti tahan.
- POSHOLD: + kunci posisi.
- AUTO: misi, RTH, atau LAND dari laptop.

Stik roll/pitch yang digerakkan saat POSHOLD atau AUTO langsung mengambil alih. Di AUTO, stik throttle yang keluar dari pita tengah (1450–1550 µs) juga dihitung pengambilalihan, begitu pula CH6 dimatikan. Pengambilalihan menghentikan misi.

**Aturan pengambilalihan:** setelah diambil alih, ketinggian tetap ditahan (ALTHOLD, atau POSHOLD bila stik roll/pitch netral) **apa pun posisi CH5**, sampai stik throttle melewati pita tengah. Baru setelah itu mode CH5 berlaku. Ini mencegah drone jatuh bila pilot membiarkan stik throttle di bawah selama drone terbang dari laptop. `takeoff` dan AUTO boleh dijalankan dari posisi CH5 mana pun.

### Misi waypoint (mengikuti bab 08)

**Isi WP:** lat/lon (1e-7°), ketinggian relatif home (m), aksi, parameter, dan flag akhir. Maksimal 30 WP.

**Aksi:**

| Aksi | Arti |
|---|---|
| `WAYPOINT` | Terbang ke titik; tercapai bila jarak < `wp_radius` (default 2,0 m), lalu lanjut |
| `HOLD <detik>` | POSHOLD_TIME: datang lalu diam N detik |
| `LAND` | Mendarat di titik itu |
| `RTH` | Pulang ke home lalu mendarat (setting `rth_alt` dan `rth_land`) |
| WP terakhir tanpa LAND/RTH | Diam di titik itu tanpa batas, seperti INAV |

**Lintasan:**
- Kecepatan `nav_speed` (default 2,0 m/s, bisa per WP), perlambatan menjelang WP terakhir atau titik HOLD.
- Ketinggian dirampa ke target WP dengan laju `nav_climb` (default 1 m/s).
- Heading menghadap WP berikutnya, dan tetap saat hold.

**Mulai misi** dengan `mission start`. Syaratnya:
- armed dan sedang terbang;
- GPS 3D dengan ≥ 6 satelit dan EPH < 3 m;
- home sudah ada dan kompas sehat;
- saklar izin laptop RC CH6 ON.

**Selama misi:**
- `mission pause` (hold), `mission resume`, `mission goto <n>`, `rth`, `land`.
- Telemetri menyebut WP aktif dan state.

**Penyimpanan:** misi disimpan ke NVS dengan `mission save` dan dimuat otomatis saat boot.

### Perintah Serial (shell)

Formatnya satu baris per perintah, dengan balasan diawali `OK`/`ERR`. Contoh:

```
help                         daftar perintah
status [loop|gps|imu|nav]    ringkasan keadaan
tele <hz>|off                aliran telemetri CSV (maks 50 Hz, tidak memblokir loop)
arm | disarm | kill          kill = motor mati segera dari mode apa pun
takeoff <m>                  naik ke ketinggian lalu POSHOLD
mode angle|althold|poshold   (hanya bila CH6 izin ON)
wp add <lat> <lon> <alt>     WAYPOINT          wp hold <lat> <lon> <alt> <detik>
wp land <lat> <lon>          wp rth            wp list | wp del <n> | wp clear
wp here [alt]                titik di posisi drone sekarang
mission start|pause|resume|abort|goto <n>|save|load
rth | land
set <nama> <nilai> | get <nama> | dump | save | defaults
calib acc|mag|level          (hanya disarm)
motor test <1-4|all> <us> <detik>   (hanya disarm, maks 1300 us, maks 5 s; peringatan lepas baling-baling)
```

### Keselamatan dan failsafe

- **Saklar RC (FS-i6 6 kanal, diputuskan pemilik):**
  - CH5 (3 posisi): ANGLE / ALTHOLD / POSHOLD.
  - CH6: **izin laptop**. ON berarti laptop boleh arm, takeoff, mengganti mode, dan menjalankan misi. OFF berarti kendali langsung kembali ke pilot: misi berhenti dan aturan pengambilalihan berlaku. **CH6 OFF tidak mematikan motor.**
  - Motor dimatikan lewat `kill` dari laptop, gestur stik disarm (throttle bawah + yaw kiri), atau disarm otomatis.
- **Syarat arm:**
  - RC sah dan stik throttle di bawah;
  - kalibrasi selesai dan sikap < 25°;
  - tidak ada error sensor;
  - baterai > ambang.
  
  Arm bisa lewat gestur stik (seperti v36) atau perintah `arm`, yang hanya diterima bila CH6 izin ON. Throttle dari laptop baru berlaku setelah `takeoff`.
- **Disarm:** gestur stik, `disarm`, `kill`, sudut > 60° (bukan rig) atau `max_tilt_disarm`, dan mendarat terdeteksi.
- **Deteksi RC hilang**, dari mana pun yang lebih dulu terjadi:
  - (a) > 0,5 s tanpa bingkai PPM utuh;
  - (b) **nilai failsafe penerima**. FS-iA6B yang diberi nilai failsafe terus mengirim bingkai sah, jadi firmware menganggap RC hilang bila CH3 < `rx_failsafe_us` (default 950 µs, mirip `rx_min_usec` INAV).
  
  README memandu pemilik mengatur failsafe penerima: CH3 di bawah jangkauan stik normal (≈ 900 µs, dengan endpoint throttle diperpanjang) dan CH6 = OFF. Uji meja wajib: matikan pemancar, firmware harus melapor `RC LOST`.
- **Kehilangan RC:**
  - bila GPS dan home sah: RTH lalu mendarat;
  - bila tidak: mendarat di tempat dengan laju turun terkontrol;
  - bila belum terbang: disarm.
- **Link laptop** tidak punya heartbeat (Serial Monitor diketik manual). Misi tetap jalan tanpa perintah baru; keselamatan dipegang RC, `kill`, dan pengaman rig.
- **Baterai** di bawah `bat_warn` memicu peringatan; di bawah `bat_crit` memicu RTH atau mendarat.
- `motor test` ditolak saat armed dan dibatasi 1300 µs.

### Mode rig (`rig_mode 1`, keadaan pemilik sekarang)

Drone dibaut di rig ball-joint dan tidak bisa berpindah tempat. Tanpa mode ini GPS asli tidak pernah berubah, sehingga misi diam di WP pertama. Mode rig meniru R3 tetapi seluruhnya di ESP32, tanpa MATLAB:

- **Sikap nyata.** IMU, kompas, dan motor asli menutup loop sikap persis seperti terbang.
- **Translasi virtual di ESP32.** Model titik-massa F450 menghitung percepatan dari:
  - thrust per motor (kurva terukur T(u) dan skala per motor, memakai PWM *perintah*);
  - sikap nyata (matriks rotasi AHRS);
  - gravitasi;
  - hambatan linear sederhana;
  - angin opsional `rig_wind`;
  - tanah di z = 0, sehingga drone virtual tidak bisa di bawah tanah. Saat di tanah, gaya dorong di bawah berat membuatnya diam.
  
  Model diintegrasikan 1 kHz. Dari situ dibuat GPS virtual (5 Hz, NAV-PVT setara: posisi, kecepatan NED, hAcc, dengan noise dan latensi kecil) dan baro virtual. Keduanya masuk ke estimator lewat jalur data yang sama dengan sensor asli, jadi estimator, nav, dan misi diuji apa adanya.
- **Akselerometer tetap asli.** Di rig, acc tidak merasakan translasi virtual. Ada setting `rig_acc_inject` (default 1): percepatan virtual ditambahkan ke acc kerangka bumi yang masuk estimator posisi. Dengan begitu estimator melihat gerak yang konsisten dengan GPS virtual. Bila 0, estimator hanya memakai GPS dan baro virtual. AHRS tetap memakai acc asli.
- **Home virtual.** Saat arm, posisi virtual di-reset ke 0. Koordinat lat/lon dihitung dari home = fix GPS asli terakhir bila ada, atau `rig_home_lat/lon`. Dengan begitu `wp add` memakai koordinat dunia nyata di sekitar rig.
- **Pengaman rig** (nilai R3 yang terbukti):
  - PWM fisik dibatasi `rig_pwm_max` 1600 µs; model virtual dan telemetri memakai PWM perintah;
  - |roll| atau |pitch| > `rig_tilt_max` 35° selama > 0,1 s membuat drone disarm;
  - takeoff virtual dari ketinggian 0.
- **Baro dan GPS asli** tetap dibaca dan dilaporkan di `status` untuk diagnosis, tetapi tidak dipakai estimator.
- Saat boot, banner dan `status` menyebut **RIG MODE** dengan jelas. `rig_mode 0` hanya bisa disimpan saat disarm, dan untuk terbang bebas memakai sensor asli.

### Pengujian

**Di PC (`test/`, g++):**
- Model rig virtual diuji: di tanah dengan thrust < berat tetap diam; hover; miring 10° menghasilkan percepatan ≈ g·tan10°.
- Unit test tiap modul inti: filter (respons frekuensi), quaternion dan Mahony (konvergen, tahan akselerasi), PID (anti-windup, D dari pengukuran), mixer (kasus jenuh dari bab 05), estimator (bias, glitch), FSM misi (semua aksi, WP terakhir diam), dan parser perintah.
- **Simulator 6-DOF F450**: kurva thrust terukur, delay motor τ ≈ 50 ms, noise dan bias sensor, GPS 5 Hz dengan latensi, angin opsional.
- Skenario simulasi: hover, takeoff → hold → land, misi kotak 20 m, misi dengan HOLD 10 s, RTH saat RC hilang, dan angin 2 m/s.

**Kriteria lulus di simulasi:**
- semua WP tercapai;
- hold dalam radius 1,5 m;
- sudut maksimum ≤ `nav_max_bank` + 5°;
- tidak ada saturasi berkepanjangan.

**Kompilasi:** `arduino-cli compile --fqbn esp32:esp32:esp32` untuk sketch drone harus bersih. Ukuran dan RAM dicatat.

**Uji hardware** (dikerjakan pemilik, prosedur di README):
1. Meja tanpa baling-baling: sensor, arah sumbu, motor test urutan dan arah putar, serta failsafe.
2. Rig ball-joint: stabilisasi sikap (`rig_mode 1`, ANGLE).
3. Rig + misi virtual: takeoff virtual, POSHOLD, misi kotak, HOLD, RTH, kill, dan failsafe RC.
4. (Nanti, `rig_mode 0`) Terbang tertambat atau rendah di mode ANGLE dan ALTHOLD.
5. POSHOLD, lalu misi pendek.

## Yang diputuskan pemilik

- Pendekatan 1: tulis ulang dengan arsitektur INAV, di folder baru.
- Remote 6 kanal: CH5 untuk mode 3 posisi, CH6 untuk izin laptop. CH6 OFF mengembalikan kendali ke pilot, bukan mematikan motor.
- Perintah diketik di Serial Monitor Arduino IDE dari laptop, **lewat kabel USB langsung ke drone**, yang tetap tersambung selama drone di rig.
- Drone sekarang di rig, jadi waypoint diuji di rig dengan mode rig virtual (disetujui pemilik).

## Diputuskan perancang (bisa dikoreksi pemilik)

- Remote FS-i6 tetap wajib sebagai pengambil alih dan sumber failsafe.
- Kompatibilitas ESP-NOW/master untuk terbang bebas tanpa kabel ditunda (bukan tujuan sekarang).
- RC dianggap hilang lewat timeout bingkai ATAU CH3 < 950 µs (failsafe penerima).
- Aturan pengambilalihan: ketinggian ditahan sampai stik throttle melewati tengah.
- GPS diganti ke UBX NAV-PVT, ESC ke 400 Hz, DLPF ke 184 Hz, loop 1 kHz.
- Nama folder `quadnav-esp32/`.
- Default konservatif: `nav_max_bank` 20°, `wp_radius` 2 m, `nav_speed` 2 m/s.

## Yang diserahkan ke pembangun

- Bentuk API antar-modul inti, nama setting, dan format CSV telemetri.
- Konversi gain v36 ke unit baru.
- Detail simulator (model drag, noise) selama kriteria lulus di atas dipakai.
