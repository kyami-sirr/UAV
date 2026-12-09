# 07 - Navigasi: estimasi posisi (GPS + baro + akselerometer) dan controller posisi/ketinggian multirotor

Bab ini membedah dua hal yang menentukan apakah quad bisa **diam di satu titik di udara** seperti drone DJI: (1) **estimator posisi inersial** INAV 9.1.0, yang memadukan akselerometer, GPS, dan barometer menjadi posisi dan kecepatan yang halus pada laju loop, dan (2) **controller posisi dan ketinggian multirotor**, yang mengubah error posisi menjadi target kecepatan, lalu target percepatan, lalu target sudut miring yang diserahkan ke loop sudut di [04-pid.md](04-pid.md). Bab ini juga menghitung, dengan angka, kenapa quad hanyut jika estimasinya buruk: bias akselerometer, baro yang terkena angin baling-baling, latensi GPS, getaran, dan kompas yang terganggu arus motor.

Posisi kode navigasi di dalam satu iterasi ada di [urutan kanonik bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi): sesudah IMU dan perintah pilot, sebelum PID. Urutan itu tidak diulang di sini. Estimasi sikap (roll/pitch/yaw) yang dipakai untuk memutar akselerometer ke kerangka bumi dibahas di [03-estimasi-sikap-imu.md](03-estimasi-sikap-imu.md). Bab 03 sudah menetapkan dua fakta yang dipakai di sini: arah GPS baru dipakai sebagai heading jika kecepatan tanah ≥ 300 cm/s (`src/main/io/gps.c:651-656`), dan tingkat getaran hanya dipakai oleh estimator posisi, bukan oleh IMU ([03, Tingkat getaran](03-estimasi-sikap-imu.md#tingkat-getaran)). Waypoint (urutan misi, jalur, RTH) dibahas di [08-waypoint.md](08-waypoint.md).

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69). Hanya jalur multirotor (quad X) yang dibahas. Fungsi bersama yang punya cabang fixed-wing, rover, atau boat hanya dijelaskan jalur multirotornya, dengan satu kalimat bahwa cabang lain ada. Optical flow dan rangefinder (sensor jarak ke tanah) disebut sekilas saja, karena quad target pemilik memakai GPS + baro.

## Konsep

### Istilah yang dipakai

| Istilah | Arti di bab ini |
|---|---|
| NEU | Kerangka bumi lokal INAV: X = utara (*North*), Y = timur (*East*), Z = atas (*Up*). Titik nol = titik asal GPS (*GPS origin*), diset saat fix pertama. |
| Estimator inersial | Estimator yang **memprediksi** posisi dan kecepatan dengan mengintegrasikan akselerometer, lalu **mengoreksinya** dengan sensor acuan (GPS, baro). |
| Prediksi (*predict*) | Langkah yang memajukan posisi/kecepatan dengan percepatan terukur selama Δt. |
| Koreksi (*correct*) | Langkah yang menarik estimasi ke arah sensor acuan, sebanding dengan **residual** (selisih sensor − estimasi). |
| Bobot `inav_w_*` | Gain koreksi, dalam 1/s. Bobot w berarti residual ditarik dengan laju w per detik, jadi konstanta waktunya ≈ 1/w. |
| EPH / EPV | *Estimated Position error, Horizontal/Vertical*: perkiraan ketidakpastian posisi dalam cm. Bukan simpangan baku statistik yang ketat, tetapi angka "kepercayaan" yang naik jika sensor hilang dan turun jika sensor bagus. |
| Kaskade | Rantai controller: keluaran loop luar menjadi setpoint loop dalam (posisi → kecepatan → percepatan → sudut → laju putar). |
| *Hover throttle* | Throttle (µs) yang kira-kira membuat quad melayang. Dipakai sebagai *feedforward* (umpan maju) controller ketinggian. |
| *Toilet bowl* | Quad yang berputar melingkar di sekitar titik hold, lingkarannya membesar, mirip air di kloset yang disiram. Gejala heading yang salah. |
| Bandwidth | Kira-kira frekuensi tertinggi yang masih bisa diikuti sebuah loop. Untuk loop orde satu dengan gain k (1/s), bandwidth ≈ k/(2π) Hz. |

### Kenapa harus memadukan tiga sensor

Tidak ada satu sensor yang cukup:

- **Akselerometer** cepat (diukur setiap iterasi loop) dan halus dalam jangka pendek. Tetapi posisi didapat dengan **dua kali integrasi**, sehingga bias kecil tumbuh kuadratik terhadap waktu. Bias 0,05 m/s² menjadi 62,5 cm error dalam 5 s (dihitung di [Matematika](#kenapa-quad-hanyut-empat-sumber-error-dengan-angka)).
- **GPS** tidak hanyut dalam jangka panjang, tetapi lambat (default 8 Hz, `src/main/fc/settings.yaml:1781`), terlambat (data sampai sesudah dihitung modul GPS), dan berisik puluhan cm sampai beberapa meter.
- **Barometer** memberi ketinggian relatif dengan resolusi beberapa cm, tetapi terganggu tekanan dinamis: angin baling-baling, angin maju, efek tanah (*ground effect*), suhu.

Estimator INAV adalah **filter komplementer** (gabungan dua sensor yang saling melengkapi di rentang frekuensi berbeda): pada frekuensi tinggi estimasi mengikuti akselerometer, pada frekuensi rendah ia ditarik ke GPS dan baro. Batas frekuensinya diatur oleh bobot `inav_w_*`. Ini bukan Kalman filter. Bobotnya tetap, tidak dihitung dari kovarians.

### Di mana dan seberapa sering semuanya berjalan

| Bagian | Dijalankan oleh | Laju default | Rujukan |
|---|---|---|---|
| Prediksi + koreksi estimator (`updatePositionEstimator`) | Task PID, setiap iterasi | 2000 Hz (`looptime` 500 µs) | `src/main/fc/fc_core.c:982`, `src/main/fc/settings.yaml:240` |
| Publikasi posisi/kecepatan ke navigasi | Di dalam estimator, dengan timer | 50 Hz | `src/main/navigation/navigation_pos_estimator.c:881`, `src/main/navigation/navigation_pos_estimator_private.h:42` |
| Controller posisi XY dan ketinggian Z | Task PID, tetapi hanya menghitung ulang jika ada data publikasi baru | 50 Hz | `src/main/fc/fc_core.c:983`, `src/main/navigation/navigation_multicopter.c:243`, `src/main/navigation/navigation_multicopter.c:719` |
| Loop sudut dan loop laju (PID) | Task PID | 2000 Hz | [04-pid.md](04-pid.md) |
| Data GPS baru (`onNewGPSData`) | Task GPS (dipoll 50 Hz) saat solusi baru masuk | laju navigasi modul, default 8 Hz | `src/main/fc/fc_tasks.c:536-541`, `src/main/io/gps.c:390` |
| Data baro (`updatePositionEstimator_BaroTopic`) | Task BARO, dijadwal ulang oleh driver | tergantung sensor, mis. MS5611: task tiap 10 ms, sampel tekanan baru tiap 20 ms | `src/main/fc/fc_tasks.c:199-211`, `src/main/drivers/barometer/barometer_ms56xx.c:222-223` |

Jadi ada tiga "jam" berbeda: estimator memprediksi 2000 kali per detik dengan akselerometer, mengoreksi 8 kali per detik dengan GPS dan puluhan kali per detik dengan baro, dan controller navigasi membaca hasilnya 50 kali per detik.

### Alur satu iterasi estimator

Setiap iterasi task PID, sesudah IMU memperbarui quaternion ([03](03-estimasi-sikap-imu.md)):

1. **Topik IMU** (`updateIMUTopic`): hitung bobot akselerometer dari getaran dan *clipping* (pembacaan yang mentok di batas skala sensor). Putar akselerometer badan ke NEU dengan quaternion. Tambahkan bias yang sudah dipelajari. Kurangi gravitasi yang dikalibrasi saat diam.
2. **Degradasi ketidakpastian**: jika lebih dari 200 ms tidak ada koreksi XY (atau Z), EPH (atau EPV) naik 100 cm per detik.
3. **Flag validitas**: GPS valid? baro valid? estimasi XY/Z sendiri masih valid (EPH/EPV < 1000 cm)?
4. **Prediksi**: pos += vel·Δt + ½·a·Δt², vel += a·Δt, untuk Z dan XY.
5. **Koreksi Z** dari baro dan GPS, **koreksi XY** dari GPS: hanya dihitung pada iterasi pertama sesudah sampel sensor baru.
6. Jika tidak ada koreksi atau EPH/EPV terlalu besar: **redam kecepatan** ke nol.
7. **Terapkan koreksi**: perkuat jika bobot akselerometer turun, batasi, tambahkan ke posisi/kecepatan, perbarui bias akselerometer.
8. **Publikasi** (50 Hz): kecepatan dilewatkan PT1 3 Hz, lalu posisi/kecepatan dan statusnya diserahkan ke navigasi.

### Kaskade controller multirotor

```mermaid
flowchart LR
    subgraph NAV["Navigasi, 50 Hz"]
        PT["target posisi XY (cm)"] -->|"× 0,65 (cm/s per cm)"| VT["target kecepatan (cm/s)<br/>batas 500 cm/s, expo"]
        VT -->|"PID: P 2,0, I 0,15, D 1,0, FF 0,4"| AT["target percepatan (cm/s²)<br/>batas jerk 1700 cm/s³"]
        AT -->|"atan(a / g), putar ke badan"| ANG["target sudut (decidegree)<br/>batas ±35°"]
        ZT["target ketinggian (cm)"] -->|"sqrt controller, P 0,5"| ZV["target laju naik (cm/s)<br/>batas ±200 / ±500 cm/s"]
        ZV -->|"PID: P 1,5, I 2,5, D 0,1"| THR["koreksi throttle (µs)<br/>+ hover 1300 µs, PT1 4 Hz"]
    end
    subgraph PID["Task PID, 2000 Hz (bab 04)"]
        ANG -->|"rcCommand roll/pitch"| LVL["loop sudut pidLevel"] --> RATE["loop laju"] --> MIX["mixer"]
        THR -->|"rcCommand throttle"| MIX
    end
    EST["estimator posisi<br/>2000 Hz, publikasi 50 Hz"] -.->|"pos, vel"| PT
    EST -.-> VT
    EST -.-> ZT
    EST -.-> ZV
```

Yang penting dari diagram ini: **navigasi tidak pernah menyentuh motor langsung**. Untuk XY ia hanya menulis sudut roll/pitch yang diinginkan ke `rcCommand`, seolah-olah pilot menggerakkan stik di mode ANGLE (`src/main/navigation/navigation_multicopter.c:749-750`). Untuk Z ia hanya menulis `rcCommand[THROTTLE]` (`src/main/navigation/navigation_multicopter.c:274`). Semua stabilisasi tetap dikerjakan loop sudut dan loop laju 2000 Hz.

### Kenapa loop luar boleh jauh lebih lambat

Sebuah kaskade bekerja jika setiap loop dalam **jauh lebih cepat** dari loop di luarnya. Dari sudut pandang loop luar, loop dalam lalu tampak seperti "aktuator ideal" yang langsung mencapai setpoint. Dengan default INAV (angka dihitung di [Pemisahan bandwidth](#pemisahan-bandwidth-dengan-angka)):

- loop laju: puluhan Hz,
- loop sudut: konstanta waktu 0,33 s (≈ 0,5 Hz),
- pasangan posisi-kecepatan XY: frekuensi alami ≈ 0,13 Hz.

Laju **eksekusi** (berapa kali per detik loop dihitung) cukup 10-20 kali bandwidth loop itu. Posisi XY dengan bandwidth 0,13 Hz yang dihitung 50 Hz punya laju eksekusi ≈ 385 kali bandwidth-nya, yaitu 20-40 kali lebih rapat dari yang dibutuhkan. Menghitungnya 2000 Hz tidak memperbaiki apa pun, hanya membuang CPU. Yang membatasi kualitas hold posisi adalah **mutu estimasi** (bias, latensi, noise), bukan laju loop navigasi.

## Matematika

### Satuan dan skala

| Besaran | Satuan | Rujukan |
|---|---|---|
| `posEstimator.est.pos`, `gps.pos`, `baro.alt` | cm, NEU | `src/main/navigation/navigation_pos_estimator_private.h:72`, `src/main/navigation/navigation_geo.c:125-133`, `src/main/sensors/barometer.c:292-295` |
| `posEstimator.est.vel`, `gps.vel` | cm/s | `src/main/navigation/navigation_pos_estimator_private.h:73` |
| `imuMeasuredAccelBF`, `accelNEU`, `accelBias` | cm/s², `GRAVITY_CMSS` = 980,665 | [03](03-estimasi-sikap-imu.md#satuan-dan-skala-di-jalur-imu), `src/main/sensors/acceleration.h:27` |
| `gpsSol.eph/epv`, `est.eph/epv`, `inav_max_eph_epv` | cm (dari hAcc/vAcc u-blox mm / 10) | `src/main/io/gps.h:143`, `src/main/io/gps_ublox.c:663-664` |
| Bobot `inav_w_*` | 1/s (dikali residual dan Δt dalam s) | `src/main/navigation/navigation_pos_estimator.c:633-634` |
| `gpsSol.llh.lat/lon` | derajat × 10⁷, 1 unit = 1,113195 cm di arah utara | `src/main/navigation/navigation_private.h:20` |
| `posControl.desiredState.vel` | cm/s | `src/main/navigation/navigation_multicopter.c:543-544` |
| Target percepatan XY | cm/s² | `src/main/navigation/navigation_multicopter.c:636-657` |
| `posControl.rcAdjustment[ROLL/PITCH]` | decidegree (0,1°) | `src/main/navigation/navigation_multicopter.c:698-699` |
| `posControl.rcAdjustment[THROTTLE]`, `nav_mc_hover_thr` | µs PWM | `src/main/navigation/navigation_multicopter.c:119`, `src/main/fc/settings.yaml:1140` |

Semua jarak di navigasi adalah **cm**, semua kecepatan **cm/s**. Firmware buatan sendiri yang mencampur meter dan cm di satu jalur akan punya gain 100 kali salah tanpa error kompilasi.

### Prediksi: integrasi akselerometer

Akselerometer mengukur **gaya spesifik** (percepatan dikurangi gravitasi) di kerangka badan. Supaya bisa diintegrasikan menjadi posisi di bumi:

1. Putar ke kerangka bumi dengan quaternion IMU: a_NED = R(q)·a_badan. INAV lalu membalik tanda Y untuk berpindah ke NEU, yang menurut komentarnya adalah koreksi dari NED (`src/main/flight/imu.c:227-234`).
2. Tambahkan bias yang dipelajari: a = a_bumi + b (`src/main/navigation/navigation_pos_estimator.c:416-418`).
3. Kurangi gravitasi di sumbu Z: a_z −= g_kal, dengan g_kal hasil kalibrasi saat diam (`src/main/navigation/navigation_pos_estimator.c:446`).

Lalu untuk setiap sumbu, dengan Δt waktu terukur sejak iterasi sebelumnya (≈ 500 µs):

  p ← p + v·Δt + ½·a·Δt²
  v ← v + a·Δt

(`src/main/navigation/navigation_pos_estimator.c:538-541`, `src/main/navigation/navigation_pos_estimator.c:548-556`). Ini integrasi gerak dengan percepatan konstan selama Δt, persis rumus kinematika SMA.

Dua pengecualian penting:

- Kecepatan Z ditahan nol sampai quad pernah di-arm (`src/main/navigation/navigation_pos_estimator.c:540`), supaya bias saat di meja tidak menumpuk.
- Akselerometer XY hanya dipakai jika **heading dapat dipakai** (`src/main/navigation/navigation_pos_estimator.c:552`). Dengan GPS terpasang, syaratnya heading IMU valid: kompas terkalibrasi, atau heading GPS sudah pernah diinisialisasi (`src/main/navigation/navigation_pos_estimator.c:472-486`, `src/main/flight/imu.c:962-965`). Tanpa heading yang benar, "utara" akselerometer tidak diketahui, jadi INAV lebih memilih tidak memakainya sama sekali. Prediksi XY lalu hanya p += v·Δt dan semua informasi datang dari GPS.

### Koreksi: residual × bobot × Δt

Setiap kali sampel sensor baru masuk, INAV menghitung residual r = sensor − estimasi, lalu:

  p ← p + w_p · r_p · Δt_s
  v ← v + w_v · r_v · Δt_s

dengan Δt_s **periode sensor**, bukan periode loop (`src/main/navigation/navigation_pos_estimator.c:633-634`, `src/main/navigation/navigation_pos_estimator.c:717-722`). Karena koreksi diterapkan sekali per sampel dengan Δt_s, laju koreksi rata-ratanya = w·r per detik, tidak tergantung laju sensor. GPS 5 Hz dan 10 Hz memberi kekuatan koreksi yang sama, hanya lebih atau kurang "bertangga".

Perhatikan: residual posisi hanya mengoreksi posisi, residual kecepatan hanya mengoreksi kecepatan. GPS u-blox memberi kecepatan langsung dari Doppler (`velNED`), jadi koreksi kecepatan tidak perlu menurunkan posisi GPS (`src/main/navigation/navigation_pos_estimator.c:247-250`).

### Konstanta waktu dari bobot INAV

Untuk residual yang tetap dan tanpa akselerasi, koreksi berbentuk ṙ = −w·r: residual meluruh eksponensial dengan konstanta waktu τ = 1/w.

| Bobot | Default | τ = 1/w | Arti |
|---|---|---|---|
| `inav_w_xy_gps_p` | 1,0 (1/s) | 1,0 s | posisi XY ditarik ke GPS |
| `inav_w_xy_gps_v` | 2,0 (1/s) | 0,5 s | kecepatan XY ditarik ke kecepatan GPS |
| `inav_w_z_baro_p` | 0,35 (1/s) | 2,9 s | ketinggian ditarik ke baro |
| `inav_w_z_baro_v` | 0,35 (1/s) | 2,9 s | laju naik ditarik ke turunan baro |
| `inav_w_z_gps_p` | 0,35 (1/s) | 2,9 s | ketinggian ditarik ke GPS |
| `inav_w_z_gps_v` | 0,35 (1/s) | 2,9 s | laju naik ditarik ke kecepatan vertikal GPS |
| `inav_w_xy_res_v`, `inav_w_z_res_v` | 0,5 (1/s) | 2 s | redaman kecepatan ke 0 jika tidak ada koreksi |

Default dari `src/main/fc/settings.yaml:2476`, `src/main/fc/settings.yaml:2482`, `src/main/fc/settings.yaml:2488`, `src/main/fc/settings.yaml:2494`, `src/main/fc/settings.yaml:2497`, `src/main/fc/settings.yaml:2503`, `src/main/fc/settings.yaml:2509`, `src/main/fc/settings.yaml:2515`.

Di sumbu Z dengan baro dan GPS sama-sama valid dan bobot baro tidak dipudarkan, kedua koreksi dijumlahkan (`src/main/navigation/navigation_pos_estimator.c:665-666`) dan faktor 2/(w_gps + w_baro) = 1 (`src/main/navigation/navigation_pos_estimator.c:679-681`). Bobot efektifnya 0,35 + 0,35 = 0,7 1/s, τ ≈ 1,4 s, dan ketinggian estimasi pada frekuensi rendah duduk di **rata-rata** baro dan GPS. Kalau satu sensor dipudarkan ke bobot 0 (lihat bedah kode), faktor 2/(1 + 0) = 2 menggandakan koreksi sensor yang tersisa, sehingga kekuatan total sama.

Kenapa bobot GPS XY besar (1,0 dan 2,0) sedangkan Z kecil (0,35)? GPS horizontal adalah satu-satunya acuan XY, sedangkan di Z akselerometer lebih dipercaya dan baro/GPS vertikal lebih berisik.

### Bias akselerometer: apa yang dipelajari dan seberapa cepat

Selain posisi dan kecepatan, INAV mengestimasi bias akselerometer di kerangka bumi b. Pada setiap koreksi:

  Δb = w_bias · Δt_s · (w_p² · r_p + w_v² · r_v)

dengan `inav_w_acc_bias` = 0,01 (`src/main/navigation/navigation_pos_estimator.c:725-726`, `src/main/navigation/navigation_pos_estimator.c:843`, `src/main/fc/settings.yaml:2521`). b dibatasi ±0,25 g = ±245 cm/s² (`src/main/navigation/navigation_pos_estimator_private.h:35`, `src/main/navigation/navigation_pos_estimator.c:844`). Bentuk w² berasal dari filter komplementer orde tiga klasik (posisi, kecepatan, bias), di mana gain integrator bias sebanding dengan kuadrat gain posisi.

Model linier penulis untuk error estimasi e_p = p_est − p_benar, e_v = v_est − v_benar, dengan bias sisa b dan sensor acuan sempurna:

  ė_p = e_v − w_p·e_p
  ė_v = b − w_v·e_v

Kondisi tunak: **e_v = b/w_v, e_p = e_v/w_p**. Dengan bobot XY default (w_p = 1, w_v = 2): e_v = b/2 dan e_p = b/2 (dalam cm dan cm/s jika b dalam cm/s²). Laju belajar bias: ḃ = −0,01·(1²·b/2 + 2²·b/2) = −0,025·b, jadi bias XY dipelajari dengan **τ ≈ 40 s**. Untuk Z baro saja (w = 0,35): e_v = 2,86·b, e_p = 8,16·b, ḃ = −0,01·0,1225·(8,16 + 2,86)·b = −0,0135·b, **τ ≈ 74 s**. Bias dipelajari lambat dengan sengaja: belajar cepat akan ikut "mempelajari" noise GPS.

### Bobot akselerometer dari getaran dan clipping

Bobot akselerometer w_acc = f_getaran × f_clip (`src/main/navigation/navigation_pos_estimator.c:370-387`):

- f_getaran turun linier dari 1,0 pada getaran ≤ 1 g ke 0,3 pada getaran ≥ 3 g. Getaran di sini adalah `accVibe`, RMS komponen > ≈ 5 Hz dalam g ([03, Tingkat getaran](03-estimasi-sikap-imu.md#tingkat-getaran)). Contoh: 2 g → 1 − 0,7·(2 − 1)/2 = 0,65.
- f_clip langsung menjadi 0,5 saat ada sampel yang *clipping*, lalu pulih ke 1 dengan PT1 RC = 10 ms (`src/main/navigation/navigation_pos_estimator_private.h:56`).

Bobot ini **tidak** mengecilkan prediksi. Ia **memperbesar koreksi**: estPosCorr dan estVelCorr dikali 1/w_acc (`src/main/navigation/navigation_pos_estimator.c:828-829`). Pada getaran 3 g, koreksi 3,3 kali lebih kuat, jadi τ GPS posisi XY turun dari 1 s ke 0,3 s. Efeknya sama: estimasi lebih percaya sensor acuan daripada akselerometer yang kotor. Bias tidak ikut diperkuat (`src/main/navigation/navigation_pos_estimator.c:843`).

### EPH/EPV: ketidakpastian yang dibawa estimator

Pembaruan EPE (`src/main/navigation/navigation_pos_estimator.c:462-465`):

  EPE_baru = EPE_lama + (target − EPE_lama) · w · Δt_s

dengan target = max(akurasi sensor, |residual|) dan w = bobot posisi sensor (`src/main/navigation/navigation_pos_estimator.c:729`, `src/main/navigation/navigation_pos_estimator.c:636`, `src/main/navigation/navigation_pos_estimator.c:668`). Jadi EPH mendekati hAcc GPS dengan τ = 1 s, tetapi naik jika GPS dan estimasi berselisih lebih besar dari hAcc. EPV dengan baro mendekati max(`inav_baro_epv` = 100 cm, |residual|).

Jika lebih dari 200 ms tidak ada koreksi, EPE naik 100 cm/s (`src/main/navigation/navigation_pos_estimator.c:776-779`). Estimasi dianggap valid selama EPE < `inav_max_eph_epv` = 1000 cm (`src/main/navigation/navigation_pos_estimator.c:522-528`, `src/main/fc/settings.yaml:2527`). Dari EPH 150 cm (GPS bagus), tanpa GPS sama sekali, estimasi masih "valid" selama 0,2 + (1000 − 150)/100 = **8,7 s**. Begitu GPS dianggap hilang, koreksi XY gagal dan kecepatan diredam ke 0 dengan τ = 2 s (`src/main/navigation/navigation_pos_estimator.c:688-691`, `src/main/navigation/navigation_pos_estimator.c:802-806`), sehingga posisi estimasi praktis berhenti di dekat tempat terakhir. Kapan GPS dianggap hilang tergantung penyebabnya. Jika modul masih mengirim data tetapi fix hilang, flag GPS XY gugur sesudah 1500 ms tanpa sampel ber-fix (`INAV_GPS_TIMEOUT_MS`, `src/main/navigation/navigation_pos_estimator.c:500`). Jika komunikasi serial putus, driver GPS menghapus `SENSOR_GPS` sesudah 1000 ms tanpa pesan (`GPS_TIMEOUT`, `src/main/io/gps.c:582-587`, `src/main/io/gps_private.h:27`), sehingga redaman mulai ≈ 1000 ms. Sebelum itu flag GPS masih valid dan koreksi dianggap berhasil, jadi tidak ada redaman. Kecepatan estimasi tetap dipropagasi oleh akselerometer (jika heading dapat dipakai), tidak dibekukan.

### Kaskade posisi XY dengan angka

Gain internal dari `navigationUsePIDs()` (`src/main/navigation/navigation.c:4966-4984`):

| Tahap | Rumus kode | Default setting | Gain internal | Satuan |
|---|---|---|---|---|
| Posisi → kecepatan | P / 100 | `nav_mc_pos_xy_p` = 65 | 0,65 | (cm/s) per cm = 1/s |
| Kecepatan → percepatan, P | P / 20 | `nav_mc_vel_xy_p` = 40 | 2,0 | (cm/s²) per (cm/s) = 1/s |
| I | I / 100 | `nav_mc_vel_xy_i` = 15 | 0,15 | (cm/s²) per cm = 1/s² |
| D (pada pengukuran) | D / 100 | `nav_mc_vel_xy_d` = 100 | 1,0 | (cm/s²) per (cm/s²), tanpa satuan |
| FF | FF / 100 | `nav_mc_vel_xy_ff` = 40 | 0,4 | (cm/s²) per (cm/s) = 1/s |

Contoh: quad tergeser 1 m ke selatan dari titik hold, diam, mode POSHOLD, stik di tengah.

1. Error posisi 100 cm → target kecepatan 0,65 × 100 = 65 cm/s ke utara (`src/main/navigation/navigation_multicopter.c:514`). Di bawah batas `nav_auto_speed` 500 cm/s (`src/main/navigation/navigation.c:4294`), jadi tidak dipotong.
2. Expo (`nav_mc_pos_expo` = 10 → 0,1): faktor = 1 − 0,1·(1 − (65/500)²) = 0,902 (`src/main/navigation/navigation_multicopter.c:492`). Target kecepatan 58,6 cm/s. Expo membuat respons lebih lunak di dekat titik hold.
3. PID kecepatan sesaat, kecepatan terukur 0 dan I = 0: P = 2,0 × 58,6 = 117,2 cm/s², FF = 0,4 × 58,6 = 23,4 cm/s², D ≈ 0. Total 140,6 cm/s².
4. Batas jerk 1700 cm/s³ × 0,02 s = 34 cm/s² per update (`src/main/navigation/navigation_multicopter.c:594`). Target percepatan naik 0 → 34 → 68 → 102 → 136 → 140,6 cm/s², yaitu 5 update = 100 ms.
5. Sudut: pitch = atan2(140,6, 980,665) = 8,16° (`src/main/navigation/navigation_multicopter.c:695`), dibatasi ±35° (`nav_mc_bank_angle`, `src/main/fc/settings.yaml:2838`). Disimpan sebagai ≈ 82 decidegree.
6. Sudut dipetakan ke stik ±500 dengan `max_angle_inclination_rll/pit` = 450 decidegree (`src/main/flight/pid.c:423-427`, `src/main/fc/settings.yaml:2017`) lalu dipetakan balik ke sudut oleh loop sudut (`src/main/flight/pid.c:417-421`). Resolusi stik 1 unit = 0,9 decidegree = 0,09°.

Batas percepatan: `NAV_ACCELERATION_XY_MAX` = 980 cm/s² (≈ 45°, `src/main/navigation/navigation_private.h:36`) dibagi ke sumbu X/Y sebanding arah error kecepatan (`src/main/navigation/navigation_multicopter.c:583-589`). Yang lebih ketat biasanya batas sudut 35°: g·tan 35° = **687 cm/s²**.

**Dinamika tertutup** (model penulis, mengabaikan I, lag loop sudut, filter, dan batas). D bekerja pada pengukuran: −k_D·dv/dt = −k_D·a. Jika loop sudut ideal (a = a_cmd), maka a·(1 + k_D) = k_P·(v_sp − v) + k_FF·v_sp. Dengan v_sp = k_pos·(x_t − x) dan k_pos = 0,65 × 0,902 = 0,586:

  2·ẍ + 2·ẋ + (2,0 + 0,4)·0,586·x = ...  →  ẍ + ẋ + 0,70·x = ...

Frekuensi alami ω_n = √0,70 = 0,84 rad/s (**0,13 Hz**), redaman ζ = 1/(2·0,84) = **0,60**. Artinya: D = 1,0 membagi dua gain kecepatan efektif (τ kecepatan ≈ (1 + k_D)/k_P = 1 s), dan pasangan posisi-kecepatan berperilaku seperti pegas-peredam dengan sedikit overshoot (≈ 10% untuk ζ = 0,6). Waktu turun ke 2% ≈ 4/(ζ·ω_n) = 8 s.

### Kaskade ketinggian dengan angka

Gain internal (`src/main/navigation/navigation.c:4998-5014`):

| Tahap | Rumus kode | Default | Gain internal | Satuan |
|---|---|---|---|---|
| Ketinggian → laju naik | P / 100 | `nav_mc_pos_z_p` = 50 | 0,5 | (cm/s) per cm = 1/s |
| Laju naik → throttle, P | P / 66,7 | `nav_mc_vel_z_p` = 100 | 1,50 | µs per (cm/s) |
| I | I / 20 | `nav_mc_vel_z_i` = 50 | 2,5 | µs per cm |
| D (pada pengukuran) | D / 100 | `nav_mc_vel_z_d` = 10 | 0,1 | µs per (cm/s²) |

Error laju naik dilewatkan PT1 5 Hz, D juga PT1 5 Hz (`src/main/navigation/navigation_private.h:34-35`), dan keluaran PID dilewatkan PT1 4 Hz (`src/main/navigation/navigation_private.h:31`, `src/main/navigation/navigation_multicopter.c:116`).

**Sqrt controller yang sebenarnya linier.** Ketinggian → laju naik memakai *sqrt controller* (controller P yang berubah menjadi akar kuadrat untuk error besar, supaya perlambatan tidak melebihi batas percepatan). Diinisialisasi dengan k_P = 0,5, batas kecepatan v_max = `nav_mc_manual_climb_rate` 200 cm/s (ALTHOLD/POSHOLD) atau `nav_mc_auto_climb_rate` 500 cm/s (WP/RTH/failsafe), **dan batas percepatan d_max diisi dengan angka yang sama** (200 atau 500, dipakai sebagai cm/s²) (`src/main/navigation/navigation_multicopter.c:219-235`). Dari `sqrtControllerInverse` (`src/main/navigation/sqrt_controller.c:48-58`):

- Error dibatasi pada e_max = v_max/k_P jika v_max < d_max/k_P. Dengan d_max = v_max dan k_P = 0,5 < 1, syarat ini selalu benar: e_max = 2·v_max = 400 cm (ALTHOLD).
- Daerah akar baru mulai di |e| > d_max/k_P² = 4·v_max = 800 cm.

Karena error sudah dipotong di 400 cm, **daerah akar tidak pernah tercapai dengan default**. Hasilnya controller P murni: laju naik = 0,5 × error, maks ±200 cm/s. Daerah akar baru aktif jika `nav_mc_pos_z_p` > 100 (k_P > 1). Ini hasil turunan penulis dari kode, bukan pernyataan INAV.

Contoh: quad 1 m di bawah target ALTHOLD:

1. Target laju naik 0,5 × 100 = 50 cm/s.
2. Perubahan target laju naik dibatasi percepatan (`src/main/navigation/navigation_multicopter.c:85-103`): jika perubahan per update < 0,1 g·Δt (1,96 cm/s pada 50 Hz) langsung dipakai, jika naik dibatasi 0,5 g (9,8 cm/s per update), jika turun dibatasi 0,8 g. Jadi 0 → 50 cm/s dalam ≈ 6 update = 0,12 s.
3. Throttle = `nav_mc_hover_thr` (1300 µs) + PT1_4Hz(PID), dengan keluaran PID dibatasi [idle − hover, maks − hover] = [1080 − 1300, 2000 − 1300] = [−220, +700] µs (`src/main/navigation/navigation_multicopter.c:111-119`, idle 1080 µs dari [05](05-mixer.md)).

**Kenapa hover throttle penting.** Hover throttle adalah *feedforward*: tebakan throttle yang membuat percepatan vertikal nol. Jika quad sebenarnya melayang di 1450 µs tetapi setting 1300, I harus mengisi 150 µs. Dengan k_I = 2,5 µs per cm, itu butuh ∫e_v·dt = 150/2,5 = **60 cm** error kecepatan terintegrasi. Kira-kira quad melorot sekitar setengah meter saat ALTHOLD diaktifkan sebelum I menyusul (perkiraan penulis, mengabaikan P dan loop posisi). INAV mencoba menyiapkan I dengan −500 µs saat lepas landas dari throttle rendah (`src/main/navigation/navigation_multicopter.c:250-258`).

**Kompensasi kemiringan**: di ALTHOLD dan POSHOLD (flag `NAV_REQUIRE_THRTILT`, `src/main/navigation/navigation.c:409`, `src/main/navigation/navigation.c:445`), throttle di atas idle dikali 1/cos(kemiringan), dengan cos dibatasi ≥ 0,6 (≈ 53°) (`src/main/fc/fc_core.c:864-883`). Contoh: miring 35°, throttle 1300: 1080 + 220/cos 35° = 1080 + 268,6 = 1348,6 µs. Tanpa ini, setiap kali quad miring untuk mengejar posisi, ia turun dan controller ketinggian harus menebusnya.

### Pemisahan bandwidth dengan angka

| Loop | Dihitung | Gain atau τ default | Bandwidth kira-kira |
|---|---|---|---|
| Laju (rate) | 2000 Hz | [04-pid.md](04-pid.md) | puluhan Hz |
| Sudut | 2000 Hz | 3,05 deg/s per deg = 3,05 1/s ([04](04-pid.md)), τ = 0,33 s | 0,49 Hz |
| Kecepatan XY (efektif, dengan D) | 50 Hz | (1 + k_D)/k_P = 1 s | 0,16 Hz |
| Posisi-kecepatan XY (gabungan) | 50 Hz | ω_n = 0,84 rad/s, ζ = 0,60 | 0,13 Hz |
| Laju naik Z | 50 Hz | lihat catatan | ≈ 1 Hz (kasar) |
| Ketinggian Z | 50 Hz | 0,5 1/s, τ = 2 s | 0,08 Hz |
| Koreksi GPS XY di estimator | 8 Hz (GPS) | τ = 1 s (pos), 0,5 s (vel) | 0,16 / 0,32 Hz |

Catatan laju naik Z (perkiraan kasar penulis): jika dorong dianggap linier dari 0 di throttle idle sampai 1 g di hover, maka 1 µs ≈ 980/(1300 − 1080) = 4,5 cm/s². Gain loop = 1,5 µs per (cm/s) × 4,5 = 6,7 1/s, τ ≈ 0,15 s, ≈ 1 Hz. Dorong sebenarnya tidak linier terhadap throttle, jadi ini hanya orde besaran.

Yang terlihat dari tabel:

- **Laju → sudut**: terpisah sangat jauh (puluhan Hz vs 0,5 Hz). Loop sudut melihat loop laju sebagai aktuator ideal.
- **Sudut → kecepatan XY**: hanya ≈ 3 kali (0,49 vs 0,16 Hz). Ini sempit. Model penulis yang memasukkan lag loop sudut (τ 0,33 s) ke dinamika XY di atas tetap stabil: pasangan kutub lambat bergeser dari −0,50 ± 0,67j ke −0,52 ± 0,76j rad/s, kutub ketiga di −5,1 rad/s. Lag sudut hampir tidak mengubah respons hold. Tetapi jika loop sudut firmware Anda lebih lambat (mis. τ 1 s), pemisahan ini hilang dan hold posisi mulai berayun pelan.
- **Laju eksekusi vs bandwidth**: 50 Hz vs 0,13 Hz ≈ 385 kali. Delay *zero-order hold* setengah periode (10 ms) memberi fase 0,84 rad/s × 0,01 s = 0,5°. Tidak berarti. PT1 3 Hz pada kecepatan publikasi memberi atan(0,13/3) = 2,5°.
- **Latensi GPS** jauh lebih mahal: 100 ms (angka asumsi penulis untuk modul u-blox, termasuk transfer serial) pada 0,13 Hz memberi 360° × 0,13 × 0,1 = 4,7°. Untung estimator menutupi sebagian besar latensi ini di frekuensi tinggi dengan akselerometer (lihat di bawah).

Kesimpulan untuk firmware Anda: menjalankan loop posisi 50 Hz itu cukup. Yang harus 2000 Hz (atau setidaknya ≥ 500 Hz) adalah loop laju. Yang harus **halus dan tidak terlambat** adalah estimasi posisi/kecepatan yang masuk ke loop posisi.

### Kenapa quad hanyut: empat sumber error dengan angka

Rumus dasar integrasi ganda tanpa koreksi: x = ½·b·t², v = b·t.

**1. Bias akselerometer.** b = 0,05 m/s² = 5 cm/s²:

| Kondisi | Error kecepatan | Error posisi |
|---|---|---|
| Integrasi murni, 5 s | 25 cm/s | ½ × 5 × 25 = **62,5 cm** |
| Integrasi murni, 10 s | 50 cm/s | **250 cm** |
| Fusi INAV XY (w_p 1, w_v 2), tunak | b/2 = 2,5 cm/s | 2,5 cm |
| Fusi INAV Z baro + GPS (w_p 0,7, w_v 0,7), tunak | 5/0,7 = 7,1 cm/s | 7,1/0,7 = 10,2 cm |

Ditambah satu efek controller: loop posisi menahan **estimasi** di target. Karena estimasi kecepatan menyimpang e_v saat quad sebenarnya diam, I pada PID kecepatan membuat v_est = v_sp, sehingga titik tahan bergeser lagi e_v/k_pos. Untuk XY: 2,5/0,586 = 4,3 cm. Total ≈ 7 cm, lalu hilang dengan τ ≈ 40 s saat bias dipelajari.

Sumber bias terbesar di kerangka bumi biasanya **bukan** offset sensor, melainkan **error sikap**: error roll/pitch 1° membocorkan g·sin 1° = 17,1 cm/s² gravitasi ke sumbu mendatar. Integrasi murni: ½ × 17,1 × 25 = **2,1 m dalam 5 s**. Fusi INAV: e_v = 8,6 cm/s, e_p = 8,6 cm, geser titik tahan 14,6 cm, total ≈ 23 cm. Itu sebabnya sikap yang benar ([03](03-estimasi-sikap-imu.md)) adalah syarat hold posisi yang benar.

**2. Barometer: angin baling-baling, efek tanah, angin maju.** Tekanan dinamis q = ½·ρ·v² terbaca baro sebagai perubahan ketinggian Δh = q/(ρ·g) = v²/(2g). Batas atas fisika (penulis), jika lubang baro terkena aliran penuh:

- Hover, quad 1 kg dengan empat baling-baling 5" (luas total 4 × π × 0,0635² = 0,0507 m²): kecepatan induksi v_i = √(T/(2·ρ·A)) = √(9,81/(2 × 1,225 × 0,0507)) = 8,9 m/s → Δh = 8,9²/19,62 = **4,0 m**.
- Terbang maju 5 m/s: Δh = 25/19,62 = 1,3 m. 10 m/s: 5,1 m.

Di dalam kotak FC yang tertutup dan diberi busa, hanya sebagian kecil yang sampai ke sensor. Tetapi fluktuasi 1% dari 4 m sudah 4 cm noise, dan perubahan saat throttle naik/turun bisa puluhan cm. Busa (*open-cell foam*) di atas baro meredam fluktuasi tekanan cepat dan aliran langsung.

Bagaimana INAV menanganinya:

- Baro dilewatkan PT1 1 Hz (`src/main/navigation/navigation_pos_estimator_private.h:53`, `src/main/navigation/navigation_pos_estimator.c:318`).
- Bobot baro kecil (0,35), dan dengan default `inav_default_alt_sensor = GPS`, GPS menarik dengan bobot yang sama. Jika baro salah 50 cm secara tunak dan GPS benar, estimasi salah ≈ 25 cm (rata-rata). Jika GPS Z tidak valid, error penuh 50 cm.
- **Efek bantalan udara** saat lepas landas: selama baro < tinggi baro saat disarm + 20 cm, residual baro memakai tinggi tanah, residual kecepatan baro nol, dan bias tidak diperbarui (`src/main/navigation/navigation_pos_estimator.c:602-641`).
- Turunan baro mentah tidak pernah dipakai langsung untuk controller: noise baro σ = 10 cm pada 50 Hz memberi turunan dengan σ ≈ √2 × 10/0,02 = 707 cm/s. INAV memakai laju naik dari akselerometer, dikoreksi turunan baro yang sudah difilter dengan bobot 0,35.

**3. Latensi GPS.** INAV 9.1.0 **tidak** mengompensasi latensi GPS: tidak ada buffer keadaan tertunda. Sampel GPS diberi cap waktu saat **diterima** (`src/main/navigation/navigation_pos_estimator.c:181`) dan langsung dibandingkan dengan estimasi saat ini. Satu-satunya penanganan waktu adalah membulatkan Δt antar sampel ke laju standar (4, 5, 10, 20, 30, 40, 50 Hz, ±10%, `src/main/navigation/navigation_pos_estimator.c:155-165`). Laju default 8 Hz (125 ms) **tidak** ada di tabel itu, jadi dengan default INAV pembulatan tidak pernah berlaku dan Δt adalah selisih waktu kedatangan mentah (`src/main/navigation/navigation_pos_estimator.c:164`). Waktu kedatangan itu sendiri bergeser karena task GPS hanya dipoll 50 Hz (`src/main/fc/fc_tasks.c:539`): poll menambah latensi dan jitter sampai 20 ms.

Akibatnya, dengan latensi τ_d (angka 100 ms di bawah adalah asumsi penulis):

- Bergerak konstan 5 m/s: GPS melaporkan posisi 5 × 0,1 = **50 cm** di belakang. Pada frekuensi rendah estimasi ikut tertinggal sebesar itu. Tidak masalah saat jelajah, karena titik target juga bergerak.
- Mengerem dengan 2 m/s²: kecepatan GPS tertinggal a·τ_d = **20 cm/s**. Estimasi kecepatan ditarik ke angka yang tertinggal itu (τ 0,5 s), sehingga controller mengira quad belum berhenti dan menahan rem terlalu lama, lalu kembali. Gejalanya quad melewati titik berhenti puluhan cm lalu "memantul balik".
- Hover: kecepatan ≈ 0, efeknya kecil. Fase tambahan di 0,13 Hz ≈ 4,7° seperti di atas.

Untuk firmware yang memakai **GPS mentah** tanpa fusi, delay efektifnya jauh lebih besar: latensi 100 ms + setengah periode GPS (5 Hz: 100 ms) + kecepatan dari selisih posisi (setengah periode lagi, 100 ms) ≈ 300 ms. Pada ω = 0,84 rad/s itu 0,84 × 0,3 = 0,25 rad = 14°. Ditambah, setiap sampel GPS baru membuat target percepatan melompat, sehingga sudut miring "bertangga" 5 kali per detik.

**4. Getaran.** Getaran memengaruhi estimasi dengan tiga cara:

- Noise akselerometer langsung: diintegrasikan menjadi noise kecepatan. INAV menurunkan bobot akselerometer (memperkuat koreksi) mulai 1 g RMS getaran (lihat di atas).
- *Clipping* (melewati ±16 g): bentuk gelombang terpotong tidak simetris, jadi rata-ratanya bergeser, yaitu menjadi **bias** palsu yang berubah dengan throttle. INAV memotong bobot ke 0,5 setiap kali clipping (`src/main/navigation/navigation_pos_estimator.c:375-377`).
- *Aliasing* (frekuensi getaran di atas setengah laju sampel yang terlipat ke frekuensi rendah): getaran motor yang ter-alias ke < 1 Hz tidak bisa dibedakan dari gerak sungguhan. Penyebab dan pencegahannya di [01-sensor-gyro-acc.md](01-sensor-gyro-acc.md) dan [02-filter.md](02-filter.md).

Contoh angka (model linier penulis): bias Z palsu 0,05 g = 49 cm/s² dari getaran, dengan getaran 1,5 g RMS (w_acc = 0,825, jadi bobot efektif Z baro + GPS = 0,7/0,825 = 0,85 1/s): e_v = 49/0,85 = 58 cm/s, e_p = 58/0,85 = 68 cm, geser titik tahan 58/0,5 = 115 cm. Total ≈ **1,8 m** di bawah atau di atas target, dan bias baru dipelajari dalam ≈ 160 s (bias tidak ikut diperkuat 1/w_acc). Ini gejala klasik "ALTHOLD naik/turun sendiri sesudah throttle berubah" pada quad yang bergetar.

### Heading salah → toilet bowl

Controller posisi menghitung percepatan yang diinginkan di kerangka bumi, lalu memutarnya ke kerangka badan dengan yaw estimasi (`src/main/navigation/navigation_multicopter.c:691-692`). Jika yaw estimasi salah sebesar ψ, percepatan nyata yang dihasilkan quad berputar ψ dari yang diminta.

Intuisi dengan loop posisi P saja (k = gain, z = x + iy posisi kompleks): ż = −k·e^{iψ}·z. Solusinya spiral: meluruh dengan laju k·cos ψ dan berputar dengan laju k·sin ψ.

- ψ = 0: kembali lurus ke titik.
- 0 < ψ < 90°: spiral masuk. Makin besar ψ, makin banyak putaran.
- ψ = 90°: lingkaran tetap.
- ψ > 90°: spiral keluar, sampai dibatasi kecepatan maksimum menjadi orbit besar. Itulah *toilet bowl*.

Model kaskade lengkap penulis (posisi + kecepatan dengan FF dan D pada pengukuran + lag loop sudut 0,33 s, tanpa I dan batas): dengan ψ ≠ 0 koefisien persamaannya kompleks, jadi kutubnya tidak lagi berpasangan konjugat: setiap kutub adalah satu mode putar. Mode yang redamannya paling lemah: pada ψ = 0 meluruh 0,52 1/s (putaran 0,76 rad/s), pada 30° 0,48 1/s (putaran 0,96 rad/s), pada 60° 0,41 1/s (1,30 rad/s), pada 80° 0,24 1/s (1,73 rad/s), dan menjadi tidak stabil di **ψ ≈ 90°** dengan periode orbit ≈ 3,1 s. Model ini optimistis: I-term, batas sudut/jerk, dan lag GPS menurunkan ambangnya. Patokan penulis: jaga error heading < 10°.

Error heading juga merusak **estimator**: akselerometer diputar ke "utara" yang salah, sehingga setiap kali quad berakselerasi, prediksi dan GPS tidak cocok, dan koreksi menarik bolak-balik.

**Kompas terganggu arus motor.** Medan magnet kabel lurus: B = μ₀·I/(2π·r) = 2×10⁻⁷·I/r tesla. Kabel baterai 15 A (perkiraan arus hover quad 1 kg 4S) pada jarak 5 cm: B = 2×10⁻⁷ × 15/0,05 = **60 µT**. Medan bumi horizontal di Indonesia kira-kira 35-40 µT (perkiraan penulis, cek nilai lokal dengan kalkulator WMM). Gangguan tegak lurus B_d memberi error heading ψ = atan(B_d/B_h):

| Jarak / susunan | B_d | ψ (B_h = 39 µT) |
|---|---|---|
| Kabel tunggal 15 A, 5 cm | 60 µT | 57° |
| Kabel tunggal 15 A, 15 cm | 20 µT | 27° |
| Pasangan dipilin (jarak kawat 5 mm), 5 cm | ≈ 2×10⁻⁷·I·d/r² = 6 µT | 8,7° |
| Pasangan dipilin, 10 cm | 1,5 µT | 2,2° |

Gangguan yang **tetap** (besi, magnet tetap di frame) dihilangkan oleh kalibrasi. Gangguan yang **sebanding arus** berubah dengan throttle, jadi kalibrasi biasa tidak bisa menghapusnya. INAV 9.1.0 tidak punya kompensasi kompas berbasis arus (pencarian penulis untuk `compmot`/kompensasi arus di `src/main/sensors/`, `src/main/flight/`, dan `settings.yaml` tidak menemukan apa pun). Satu-satunya obat: kompas di tiang (*mast*), jauh dari kabel daya, kabel daya dipilin.

Tanpa kompas, INAV multirotor baru punya heading absolut setelah GPS heading diinisialisasi (≥ 3 m/s kecepatan tanah, [03](03-estimasi-sikap-imu.md#koreksi-heading-multirotor-arah-gps-cog)), dan bobot koreksi COG nol saat melayang. Heading saat hover lalu hanya dari gyro, yang hanyut.

## Bedah kode

### Pemanggil: task PID

```c
// src/main/fc/fc_core.c:982-983
    updatePositionEstimator();
    applyWaypointNavigationAndAltitudeHold();
```

Estimator dan controller navigasi dipanggil di task PID, setiap iterasi, sesudah `imuUpdateAttitude` (`src/main/fc/fc_core.c:958`) dan sebelum `pidController` (`src/main/fc/fc_core.c:993`). Jadi akselerometer yang diputar estimator memakai quaternion iterasi yang sama, dan sudut yang ditulis navigasi ke `rcCommand` dipakai PID di iterasi yang sama.

```c
// src/main/navigation/navigation_pos_estimator.c:984-1003
void updatePositionEstimator(void)
{
    static bool isInitialized = false;

    if (!isInitialized) {
        initializePositionEstimator();
        isInitialized = true;
    }

    const timeUs_t currentTimeUs = micros();

    /* Read updates from IMU, preprocess */
    updateIMUTopic(currentTimeUs);

    /* Update estimate */
    updateEstimatedTopic(currentTimeUs);

    /* Publish estimate */
    publishEstimatedTopic(currentTimeUs);
}
```

Tiga langkah: baca IMU, perbarui estimasi, publikasikan. Komentar "loop rate (>100Hz)" di atas fungsi (`src/main/navigation/navigation_pos_estimator.c:982`) menyatakan asumsi desainnya: prediksi harus jauh lebih cepat dari sensor acuan.

### Topik IMU: memutar akselerometer ke bumi

```c
// src/main/navigation/navigation_pos_estimator.c:405-418
        fpVector3_t accelReading;

        /* Read acceleration data in body frame */
        accelReading.x = imuMeasuredAccelBF.x;
        accelReading.y = imuMeasuredAccelBF.y;
        accelReading.z = imuMeasuredAccelBF.z;

        /* Adjust reading from Body to Earth frame - from Forward-Right-Down to North-East-Up*/
        imuTransformVectorBodyToEarth(&accelReading);

        /* Apply reading to NEU frame including correction for accelerometer bias */
        posEstimator.imu.accelNEU.x = accelReading.x + posEstimator.imu.accelBias.x;
        posEstimator.imu.accelNEU.y = accelReading.y + posEstimator.imu.accelBias.y;
        posEstimator.imu.accelNEU.z = accelReading.z + posEstimator.imu.accelBias.z;
```

- 408-410: akselerometer badan dalam cm/s², sesudah LPF akselerometer ([03](03-estimasi-sikap-imu.md#satuan-dan-skala-di-jalur-imu)).
- 413: rotasi badan → bumi.
- 416-418: tambahkan bias yang dipelajari (bias disimpan dengan tanda koreksi, jadi ditambahkan).

```c
// src/main/flight/imu.c:227-234
void imuTransformVectorBodyToEarth(fpVector3_t * v)
{
    // From body frame to earth frame
    quaternionRotateVectorInv(v, v, &orientation);

    // HACK: This is needed to correctly transform from NED (sensor frame) to NEU (navigation)
    v->y = -v->y;
}
```

`quaternionRotateVectorInv` memutar vektor dengan kebalikan quaternion orientasi, yaitu dari badan ke bumi. Baris 233 membalik Y.

```c
// src/main/navigation/navigation_pos_estimator.c:440-453
        if (gravityCalibrationComplete()) {
#ifdef USE_SIMULATOR
            if (ARMING_FLAG(SIMULATOR_MODE_HITL) || ARMING_FLAG(SIMULATOR_MODE_SITL)) {
                posEstimator.imu.calibratedGravityCMSS = GRAVITY_CMSS;
            }
#endif
            posEstimator.imu.accelNEU.z -= posEstimator.imu.calibratedGravityCMSS;
            posEstimator.imu.accelNEU.z += applySensorTempCompensation(10 * gyroGetTemperature(), imuMeasuredAccelBF.z, SENSOR_INDEX_ACC);
        }
        else {      // If calibration is incomplete - report zero acceleration
            posEstimator.imu.accelNEU.x = 0.0f;
            posEstimator.imu.accelNEU.y = 0.0f;
            posEstimator.imu.accelNEU.z = 0.0f;
        }
```

- 446: kurangi gravitasi hasil kalibrasi. Di dalam `#ifdef USE_SIMULATOR` (baris 441-445) hanya ada `if` tambahan yang aktif saat mode simulator. Di hardware nyata `if` itu salah, jadi baris 446 selalu yang berlaku.
- 447: kompensasi suhu sensor akselerometer (nol jika tidak dikonfigurasi).
- 449-453: selama kalibrasi gravitasi belum selesai, percepatan dilaporkan nol.

Kalibrasi gravitasi berjalan saat disarm: rata-rata a_z bumi selama 2 s, diulang sampai simpangan bakunya < `inav_gravity_cal_tolerance` = 5 cm/s² (`src/main/navigation/navigation_pos_estimator.c:424-434`, `src/main/navigation/navigation_pos_estimator_private.h:50`, `src/main/common/calibration.c:77-93`, `src/main/fc/settings.yaml:2416`). Nilai ini menyerap gabungan error offset dan skala akselerometer pada arah Z bumi saat datar, sehingga bias Z saat arm ≈ 0. Jika quad tidak diam (atau bergetar karena kipas angin, misalnya), kalibrasi terus diulang dan navigasi belum siap (`src/main/navigation/navigation_pos_estimator.c:1005-1008`).

### Bobot akselerometer dari getaran

```c
// src/main/navigation/navigation_pos_estimator.c:368-387
#define ACC_VIB_FACTOR_S 1.0f
#define ACC_VIB_FACTOR_E 3.0f
static void updateIMUEstimationWeight(const float dt)
{
    static float acc_clip_factor = 1.0f;
    // If accelerometer measurement is clipped - drop the acc weight to 0.5
    // and gradually restore weight back to 1.0 over time
    if (accIsClipped()) {
        acc_clip_factor = 0.5f;
    }
    else {
        const float relAlpha = dt / (dt + INAV_ACC_CLIPPING_RC_CONSTANT);
        acc_clip_factor = acc_clip_factor * (1.0f - relAlpha) + 1.0f * relAlpha;
    }
    // Update accelerometer weight based on vibration levels and clipping
    float acc_vibration_factor = scaleRangef(constrainf(accGetVibrationLevel(),ACC_VIB_FACTOR_S,ACC_VIB_FACTOR_E),ACC_VIB_FACTOR_S,ACC_VIB_FACTOR_E,1.0f,0.3f); // g/s
    posEstimator.imu.accWeightFactor = acc_vibration_factor * acc_clip_factor;
    // DEBUG_VIBE[0-3] are used in IMU
    DEBUG_SET(DEBUG_VIBE, 4, posEstimator.imu.accWeightFactor * 1000);
}
```

- 375-381: clipping → 0,5, lalu PT1 kembali ke 1 dengan RC 10 ms.
- 383: `scaleRangef(constrain(vibe, 1, 3), 1, 3, 1,0, 0,3)`: 1 g → 1,0, 3 g → 0,3, linier di antaranya. `accGetVibrationLevel()` mengembalikan `acc.accVibe` dalam g (`src/main/sensors/acceleration.c:637-640`).
- 386: ditulis ke `DEBUG_VIBE` kanal 4 (× 1000). Bias X/Y/Z ditulis ke kanal 5-7 (`src/main/navigation/navigation_pos_estimator.c:420-422`). Dengan `debug_mode = VIBE` Anda bisa melihat keduanya di blackbox INAV.

### Topik GPS: `onNewGPSData`

Dipanggil sekali per solusi GPS baru, dari `gpsProcessNewSolutionData()` (`src/main/io/gps.c:390`). Cabang `GPS_ESTIMATED_FIX` di fungsi ini adalah fitur estimasi fix tanpa GPS (default mati, `src/main/fc/settings.yaml:2428`) dan diabaikan di sini.

```c
// src/main/navigation/navigation_pos_estimator.c:192-203
        if (!(STATE(GPS_FIX)
#ifdef USE_GPS_FIX_ESTIMATION
                || STATE(GPS_ESTIMATED_FIX)
#endif
            )) {
            isFirstGPSUpdate = true;
            return;
        }

        if ((currentTimeUs - lastGPSNewDataTime) > MS2US(INAV_GPS_TIMEOUT_MS)) {
            isFirstGPSUpdate = true;
        }
```

Tanpa fix 3D (`src/main/io/gps.c:370-379`, butuh ≥ `gps_min_sats` = 6 satelit, `src/main/fc/settings.yaml:1775`) sampel dibuang dan sampel berikutnya dianggap "pertama". Jika jarak antar sampel > 1500 ms (`INAV_GPS_TIMEOUT_MS`, `src/main/navigation/navigation_pos_estimator_private.h:45`), kecepatan tidak dihitung dari sampel lama.

```c
// src/main/navigation/navigation_pos_estimator.c:236-272
            geoConvertGeodeticToLocal(&posEstimator.gps.pos, &posControl.gpsOrigin, &newLLH, GEO_ALT_ABSOLUTE);

            /* If not the first update - calculate velocities */
            if (!isFirstGPSUpdate) {
                float dT = US2S(getGPSDeltaTimeFilter(currentTimeUs - lastGPSNewDataTime));
                posEstimator.gps.updateDt = dT;

                /* Use VELNED provided by GPS if available, calculate from coordinates otherwise */
                float gpsScaleLonDown = constrainf(cos_approx((ABS(gpsSol.llh.lat) / 10000000.0f) * 0.0174532925f), 0.01f, 1.0f);
                /* SITL (X-Plane DataRef) passes zero velNED — use coordinate-difference velocity instead.
                 * MSP HITL explicitly injects real velNED via readMspSimulatorValues, so let it through. */
                if (!ARMING_FLAG(SIMULATOR_MODE_SITL) && gpsSol.flags.validVelNE) {
                    posEstimator.gps.vel.x = gpsSol.velNED[X];
                    posEstimator.gps.vel.y = gpsSol.velNED[Y];
                }
                else {
                    posEstimator.gps.vel.x = (posEstimator.gps.vel.x + (DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR * (gpsSol.llh.lat - previousLat) / dT)) / 2.0f;
                    posEstimator.gps.vel.y = (posEstimator.gps.vel.y + (gpsScaleLonDown * DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR * (gpsSol.llh.lon - previousLon) / dT)) / 2.0f;
                }

                if (gpsSol.flags.validVelD) {
                    posEstimator.gps.vel.z = -gpsSol.velNED[Z];   // NEU
                }
                else {
                    posEstimator.gps.vel.z = (posEstimator.gps.vel.z + (gpsSol.llh.alt - previousAlt) / dT) / 2.0f;
                }

                /* FIXME: use HDOP/VDOP */
                if (gpsSol.flags.validEPE) {
                    posEstimator.gps.eph = gpsSol.eph;
                    posEstimator.gps.epv = gpsSol.epv;
                }
                else {
                    posEstimator.gps.eph = INAV_GPS_DEFAULT_EPH;
                    posEstimator.gps.epv = INAV_GPS_DEFAULT_EPV;
                }
            }
```

- 236: lat/lon/alt → cm relatif titik asal (`src/main/navigation/navigation_geo.c:125-133`).
- 240: Δt GPS, dibulatkan ke laju standar oleh `getGPSDeltaTimeFilter`.
- 247-250: **kecepatan Doppler** dari GPS jika ada (u-blox: ya).
- 251-254: tanpa VELNED, kecepatan dari selisih posisi, dirata-rata dengan nilai sebelumnya. Rata-rata dua sampel ini menambah delay setengah periode GPS.
- 256-261: kecepatan vertikal, dengan tanda dibalik dari NED ke NEU.
- 264-271: EPH/EPV dari hAcc/vAcc modul, atau default 200/500 cm (`src/main/navigation/navigation_pos_estimator_private.h:30-31`).
Sesudah blok ini, `lastUpdateTime` diisi waktu saat sampel diterima (`src/main/navigation/navigation_pos_estimator.c:277`). Tidak ada pengurangan latensi.

```c
// src/main/navigation/navigation_pos_estimator.c:155-165
static timeUs_t getGPSDeltaTimeFilter(timeUs_t dTus)
{
    if (dTus >= 225000 && dTus <= 275000) return HZ2US(4);       //  4Hz Data 250ms
    if (dTus >= 180000 && dTus <= 220000) return HZ2US(5);       //  5Hz Data 200ms
    if (dTus >=  90000 && dTus <= 110000) return HZ2US(10);      // 10Hz Data 100ms
    if (dTus >=  45000 && dTus <=  55000) return HZ2US(20);      // 20Hz Data  50ms
    if (dTus >=  30000 && dTus <=  36000) return HZ2US(30);      // 30Hz Data  33ms
    if (dTus >=  23000 && dTus <=  27000) return HZ2US(40);      // 40Hz Data  25ms
    if (dTus >=  18000 && dTus <=  22000) return HZ2US(50);      // 50Hz Data  20ms
    return dTus;                                                 // Filter failed. Set GPS Hz by measurement
}
```

Komentar di atasnya (`src/main/navigation/navigation_pos_estimator.c:149-154`) menjelaskan alasannya: GPS mengirim pada laju yang tetap, tetapi waktu baca bergeser karena jitter interupsi, jadi Δt diganti dengan nilai nominal jika berada dalam ±10%. Ini **bukan** kompensasi latensi, hanya penghalus Δt. Catatan: default `gps_ublox_nav_hz` = 8 Hz (125 ms) jatuh di luar semua rentang di tabel (celahnya 110-180 ms dan 55-90 ms), sehingga baris 164 mengembalikan Δt terukur apa adanya. Δt itu adalah selisih waktu kedatangan, yang ber-jitter sampai ±20 ms karena task GPS hanya dipoll 50 Hz (`src/main/fc/fc_tasks.c:539`). Poll yang sama menambah latensi sampai 20 ms.

### Topik baro

```c
// src/main/navigation/navigation_pos_estimator.c:298-331
void updatePositionEstimator_BaroTopic(timeUs_t currentTimeUs)
{
    float newBaroAlt = baroCalculateAltitude();

    if (sensors(SENSOR_BARO) && baroIsCalibrationComplete()) {
        /* If required - keep altitude at zero */
        if (shouldResetReferenceAltitude()) {
            initialBaroAltitudeOffset = newBaroAlt;
        }

        const timeUs_t baroDtUs = currentTimeUs - posEstimator.baro.lastUpdateTime;

        posEstimator.baro.alt = newBaroAlt - initialBaroAltitudeOffset;
        posEstimator.baro.epv = positionEstimationConfig()->baro_epv;
        posEstimator.baro.lastUpdateTime = currentTimeUs;

        if (baroDtUs > 0 && baroDtUs <= MS2US(INAV_BARO_TIMEOUT_MS)) {
            const float baroDtSec = US2S(baroDtUs);
            posEstimator.baro.updateDt = baroDtSec;

            posEstimator.baro.alt = pt1FilterApply3(&posEstimator.baro.avgFilter, posEstimator.baro.alt, baroDtSec);

            // baro altitude rate
            static float baroAltPrevious = 0;
            posEstimator.baro.baroAltRate = (posEstimator.baro.alt - baroAltPrevious) / baroDtSec;
            baroAltPrevious = posEstimator.baro.alt;
            updateBaroAltitudeRate(posEstimator.baro.baroAltRate);
        }
    }
    else {
        posEstimator.baro.alt = 0;
        posEstimator.baro.lastUpdateTime = 0;
    }
}
```

- 300: ketinggian baro dalam cm relatif tekanan saat kalibrasi (`src/main/sensors/barometer.c:313-333`), dari rumus atmosfer standar (`src/main/sensors/barometer.c:292-295`).
- 304-306: selama disarm (default `inav_reset_altitude = FIRST_ARM`, `src/main/fc/settings.yaml:2433`), offset diset ulang supaya ketinggian 0 di titik lepas landas.
- 314: hanya jika sampel sebelumnya ≤ 200 ms lalu (`INAV_BARO_TIMEOUT_MS`).
- 316: `updateDt` ≠ 0 menandai "ada sampel baro baru" untuk langkah koreksi.
- 318: PT1 1 Hz. Group delay PT1 1 Hz pada frekuensi rendah = RC = 1/(2π) = 0,16 s.
- 322-324: laju baro dari selisih nilai yang sudah difilter, dipakai untuk koreksi kecepatan Z dan deteksi mendarat.

Task BARO memanggil fungsi ini setiap kali dijalankan, dan driver menjadwal ulang task sesuai waktu konversi sensor (`src/main/fc/fc_tasks.c:199-211`, `src/main/sensors/barometer.c:254-290`).

### Flag validitas dan timeout

```c
// src/main/navigation/navigation_pos_estimator.c:493-512
    const float max_eph_epv = positionEstimationConfig()->max_eph_epv;

    if ((sensors(SENSOR_GPS)
#ifdef USE_GPS_FIX_ESTIMATION
            || STATE(GPS_ESTIMATED_FIX)
#endif
        ) && posControl.gpsOrigin.valid &&
        ((currentTimeUs - posEstimator.gps.lastUpdateTime) <= MS2US(INAV_GPS_TIMEOUT_MS)) &&
        (posEstimator.gps.eph < max_eph_epv)) {
        if (posEstimator.gps.epv < max_eph_epv) {
            newFlags |= EST_GPS_XY_VALID | EST_GPS_Z_VALID;
        }
        else {
            newFlags |= EST_GPS_XY_VALID;
        }
    }

    if (sensors(SENSOR_BARO) && ((currentTimeUs - posEstimator.baro.lastUpdateTime) <= MS2US(INAV_BARO_TIMEOUT_MS))) {
        newFlags |= EST_BARO_VALID;
    }
```

- GPS XY valid: sensor GPS ada, titik asal valid, sampel terakhir ≤ 1500 ms, dan EPH GPS < 1000 cm. GPS Z valid jika juga EPV GPS < 1000 cm.
- Baro valid: sampel terakhir ≤ 200 ms.

```c
// src/main/navigation/navigation_pos_estimator.c:522-530
    if (posEstimator.est.eph < max_eph_epv) {
        newFlags |= EST_XY_VALID;
    }

    if (posEstimator.est.epv < max_eph_epv) {
        newFlags |= EST_Z_VALID;
    }

    return newFlags;
```

Estimasi XY/Z sendiri valid jika EPH/EPV estimasi < 1000 cm. Ini yang menentukan apakah prediksi dijalankan dan apakah posisi dipublikasikan ke navigasi.

| Timeout | Nilai | Rujukan |
|---|---|---|
| GPS | 1500 ms | `src/main/navigation/navigation_pos_estimator_private.h:45` |
| Baro | 200 ms | `src/main/navigation/navigation_pos_estimator_private.h:46` |
| Degradasi EPE tanpa koreksi | > 200 ms, lalu +100 cm/s | `src/main/navigation/navigation_pos_estimator.c:776-779` |
| Controller navigasi direset | > 200 ms antar update (5 Hz) | `src/main/navigation/navigation_private.h:30`, `src/main/navigation/navigation_private.h:48` |

### `updateEstimatedTopic`: urutan satu iterasi

```c
// src/main/navigation/navigation_pos_estimator.c:763-792
    /* Calculate dT */
    ctx.dt = US2S(currentTimeUs - posEstimator.est.lastUpdateTime);
    posEstimator.est.lastUpdateTime = currentTimeUs;

    /* If IMU is not ready we can't estimate anything */
    if (!isImuReady()) {
        posEstimator.est.eph = max_eph_epv + 0.001f;
        posEstimator.est.epv = max_eph_epv + 0.001f;
        posEstimator.flags = 0;
        return;
    }

    /* Calculate new degraded EPH and EPV for the case we didn't update estimation from sensors for > 200ms - linear degradation in max 10s */
    const bool XYSensorUpdateTimeout = US2MS(currentTimeUs) - lastXYSensorUpdateMs > 200;
    ctx.newEPH = posEstimator.est.eph + ((posEstimator.est.eph <= max_eph_epv && XYSensorUpdateTimeout) ? 100.0f * ctx.dt : 0.0f);
    const bool ZSensorUpdateTimeout = US2MS(currentTimeUs) - lastZSensorUpdateMs > 200;
    ctx.newEPV = posEstimator.est.epv + ((posEstimator.est.epv <= max_eph_epv && ZSensorUpdateTimeout) ? 100.0f * ctx.dt : 0.0f);

    ctx.newFlags = calculateCurrentValidityFlags(currentTimeUs);
    vectorZero(&ctx.estPosCorr);
    vectorZero(&ctx.estVelCorr);
    vectorZero(&ctx.accBiasCorr);
    ctx.applyCorrectionsXY = false;
    ctx.applyCorrectionsZ = false;

    /* AGL estimation - separate process, decouples from Z coordinate */
    estimationCalculateAGL(&ctx);

    /* Prediction stage: X,Y,Z */
    estimationPredict(&ctx);
```

- 764: Δt dari waktu terukur.
- 768-773: IMU belum siap → semua tidak valid.
- 776-779: degradasi EPH/EPV jika > 200 ms tanpa koreksi.
- 781-787: hitung flag, nolkan koreksi.
- 789: estimasi AGL (*above ground level*, ketinggian di atas tanah dari rangefinder), terpisah, tidak dibahas.
- 792: prediksi.

```c
// src/main/navigation/navigation_pos_estimator.c:794-810
    /* Correction stage: Z */
    const bool estZCorrectOk = estimationCalculateCorrection_Z(&ctx);

    /* Correction stage: XY: GPS, FLOW */
    // FIXME: Handle transition from FLOW to GPS and back - seamlessly fly indoor/outdoor
    const bool estXYCorrectOk = estimationCalculateCorrection_XY_GPS(&ctx) || estimationCalculateCorrection_XY_FLOW(&ctx);

    // If we can't apply correction or accuracy is off the charts - decay velocity to zero
    if (!estXYCorrectOk || ctx.newEPH > max_eph_epv) {
        const float w_xy_res_v = positionEstimationConfig()->w_xy_res_v;
        posEstimator.est.vel.x -= posEstimator.est.vel.x * w_xy_res_v * ctx.dt;
        posEstimator.est.vel.y -= posEstimator.est.vel.y * w_xy_res_v * ctx.dt;
    }

    if (!estZCorrectOk || ctx.newEPV > max_eph_epv) {
        posEstimator.est.vel.z -= posEstimator.est.vel.z * positionEstimationConfig()->w_z_res_v * ctx.dt;
    }
```

- 795, 799: koreksi Z lalu XY. XY mencoba GPS dulu, baru optical flow.
- 802-810: jika tidak ada koreksi atau EPE melebihi batas, kecepatan diredam dengan τ = 1/0,5 = 2 s. Tanpa ini, kecepatan terakhir terus diintegrasikan dan posisi estimasi "terbang" ke arah itu.

### `estimationPredict`

```c
// src/main/navigation/navigation_pos_estimator.c:533-559
static void estimationPredict(estimationContext_t * ctx)
{

    /* Prediction step: Z-axis */
    if ((ctx->newFlags & EST_Z_VALID)) {
        posEstimator.est.pos.z += posEstimator.est.vel.z * ctx->dt;
        posEstimator.est.pos.z += posEstimator.imu.accelNEU.z * sq(ctx->dt) / 2.0f;
        if (ARMING_FLAG(WAS_EVER_ARMED)) {   // Hold at zero until first armed
            posEstimator.est.vel.z += posEstimator.imu.accelNEU.z * ctx->dt;
        }
    }

    /* Prediction step: XY-axis */
    if ((ctx->newFlags & EST_XY_VALID)) {
        // Predict based on known velocity
        posEstimator.est.pos.x += posEstimator.est.vel.x * ctx->dt;
        posEstimator.est.pos.y += posEstimator.est.vel.y * ctx->dt;

        // If heading is valid, accelNEU is valid as well. Account for acceleration
        if (navIsHeadingUsable() && navIsAccelerationUsable()) {
            posEstimator.est.pos.x += posEstimator.imu.accelNEU.x * sq(ctx->dt) / 2.0f;
            posEstimator.est.pos.y += posEstimator.imu.accelNEU.y * sq(ctx->dt) / 2.0f;
            posEstimator.est.vel.x += posEstimator.imu.accelNEU.x * ctx->dt;
            posEstimator.est.vel.y += posEstimator.imu.accelNEU.y * ctx->dt;
        }
    }
}
```

Persis rumus di [Matematika](#prediksi-integrasi-akselerometer). Perhatikan 552: tanpa heading yang dapat dipakai, XY hanya diproyeksikan dengan kecepatan terakhir.

### Koreksi Z: pemilihan sensor

```c
// src/main/navigation/navigation_pos_estimator.c:572-592
    bool correctOK = false;
    const uint8_t defaultAltitudeSource = positionEstimationConfig()->default_alt_sensor;
    float wGps = defaultAltitudeSource == ALTITUDE_SOURCE_BARO_ONLY && ctx->newFlags & EST_BARO_VALID ? 0.0f : 1.0f;
    float wBaro = defaultAltitudeSource == ALTITUDE_SOURCE_GPS_ONLY && ctx->newFlags & EST_GPS_Z_VALID ? 0.0f : 1.0f;

    if (wBaro && ctx->newFlags & EST_BARO_VALID && wGps && ctx->newFlags & EST_GPS_Z_VALID) {
        const float gpsBaroResidual = fabsf(posEstimator.gps.pos.z - posEstimator.baro.alt);

        // Fade out the non default sensor to prevent sudden jump
        uint16_t residualErrorEpvLimit = defaultAltitudeSource == ALTITUDE_SOURCE_BARO ? 2 * positionEstimationConfig()->baro_epv : positionEstimationConfig()->max_eph_epv;
        const float start_epv = residualErrorEpvLimit;
        const float end_epv = residualErrorEpvLimit * 2.0f;

        // Calculate residual gps/baro sensor weighting based on assumed default altitude source = GPS
        wBaro = scaleRangef(constrainf(gpsBaroResidual, start_epv, end_epv), start_epv, end_epv, 1.0f, 0.0f);

        if (defaultAltitudeSource == ALTITUDE_SOURCE_BARO) {    // flip residual sensor weighting if default = BARO
            wGps = wBaro;
            wBaro = 1.0f;
        }
    }
```

- 574-575: bobot awal 1 untuk keduanya, kecuali mode `*_ONLY`.
- 577-591: jika baro dan GPS Z sama-sama valid, residual |GPS − baro| memudarkan bobot sensor non-default. Untuk default `GPS`: batas = `inav_max_eph_epv` = 1000 cm, jadi bobot baro turun dari 1 di selisih 10 m ke 0 di selisih 20 m. Untuk default `BARO`: batas 2 × `inav_baro_epv` = 200 cm, bobot GPS turun dari 1 di 2 m ke 0 di 4 m.

Default 9.1.0 adalah `GPS` (`src/main/fc/settings.yaml:2539`), artinya dalam praktik **keduanya dipakai dengan bobot sama** selama selisihnya < 10 m.

### Koreksi Z: baro dan efek bantalan udara

```c
// src/main/navigation/navigation_pos_estimator.c:599-619
            bool isAirCushionEffectDetected = false;
            static float baroGroundAlt = 0.0f;

            if (STATE(MULTIROTOR)) {
                static bool isBaroGroundValid = false;

                if (!ARMING_FLAG(ARMED)) {
                    baroGroundAlt = posEstimator.baro.alt;
                    isBaroGroundValid = true;
                }
                else if (isBaroGroundValid) {
                    // We might be experiencing air cushion effect during takeoff - use sonar or baro ground altitude to detect it
                    if (isMulticopterThrottleAboveMidHover()) {
                        // Disable ground effect detection at lift off when est alt and baro alt converge. Always disable if baro alt > 1m.
                        isBaroGroundValid = fabsf(posEstimator.est.pos.z - posEstimator.baro.alt) > 20.0f && posEstimator.baro.alt < 100.0f;
                    }

                    isAirCushionEffectDetected = (isEstimatedAglTrusted() && posEstimator.surface.alt < 20.0f) ||
                                                 posEstimator.baro.alt < baroGroundAlt + 20.0f;
                }
            }
```

- 605-608: selama disarm, simpan tinggi baro di tanah.
- 611-614: begitu throttle di atas setengah jalan idle→hover (1190 µs dengan default, `src/main/navigation/navigation_multicopter.c:941-944`), deteksi dimatikan jika estimasi dan baro sudah dekat (≤ 20 cm) atau baro ≥ 100 cm.
- 616-617: bantalan udara terdeteksi jika baro < tinggi tanah + 20 cm.

```c
// src/main/navigation/navigation_pos_estimator.c:621-641
            // Altitude
            float baroAltResidual = wBaro * ((isAirCushionEffectDetected ? baroGroundAlt : posEstimator.baro.alt) - posEstimator.est.pos.z);

            // Disable alt pos correction at point of lift off if ground effect active
            if (isAirCushionEffectDetected && isMulticopterThrottleAboveMidHover()) {
                baroAltResidual = 0.0f;
            }

            const float baroVelZResidual = isAirCushionEffectDetected ? 0.0f : wBaro * (posEstimator.baro.baroAltRate - posEstimator.est.vel.z);
            const float w_z_baro_p = positionEstimationConfig()->w_z_baro_p;
            const float w_z_baro_v = positionEstimationConfig()->w_z_baro_v;

            ctx->estPosCorr.z = baroAltResidual * w_z_baro_p * dT;
            ctx->estVelCorr.z = baroVelZResidual * w_z_baro_v * dT;

            ctx->newEPV = updateEPE(posEstimator.est.epv, dT, MAX(posEstimator.baro.epv, fabsf(baroAltResidual)), w_z_baro_p);

            // Accelerometer bias
            if (!isAirCushionEffectDetected) {
                ctx->accBiasCorr.z = dT * (baroAltResidual * sq(w_z_baro_p) + baroVelZResidual * sq(w_z_baro_v));
            }
```

- 622: selama bantalan udara, residual memakai tinggi tanah, bukan baro yang terganggu.
- 625-627: di titik lepas landas, koreksi posisi dimatikan.
- 629: residual kecepatan nol selama bantalan udara.
- 633-634: koreksi = residual × bobot × Δt baro.
- 636: EPV menuju max(100 cm, |residual|).
- 640: bias Z hanya dipelajari di luar bantalan udara.

### Koreksi Z: GPS

```c
// src/main/navigation/navigation_pos_estimator.c:647-676
    if (ctx->newFlags & EST_GPS_Z_VALID && (wGps || !(ctx->newFlags & EST_Z_VALID))) {
        if (posEstimator.gps.updateDt) {    // only update corrections once every sensor update
            // Reset current estimate to GPS altitude if estimate not valid (used for GPS and Baro)
            if (!(ctx->newFlags & EST_Z_VALID)) {
                posEstimator.est.pos.z = posEstimator.gps.pos.z;
                posEstimator.est.vel.z = posEstimator.gps.vel.z;
                ctx->newEPV = posEstimator.gps.epv;
            }
            else {
                ctx->applyCorrectionsZ = true;
                const float dT = posEstimator.gps.updateDt;

                // Altitude
                const float gpsAltResidual = wGps * (posEstimator.gps.pos.z - posEstimator.est.pos.z);
                const float gpsVelZResidual = wGps * (posEstimator.gps.vel.z - posEstimator.est.vel.z);
                const float w_z_gps_p = positionEstimationConfig()->w_z_gps_p;
                const float w_z_gps_v = positionEstimationConfig()->w_z_gps_v;

                ctx->estPosCorr.z += gpsAltResidual * w_z_gps_p * dT;
                ctx->estVelCorr.z += gpsVelZResidual * w_z_gps_v * dT;

                ctx->newEPV = updateEPE(ctx->newEPV, dT, MAX(posEstimator.gps.epv, fabsf(gpsAltResidual)), w_z_gps_p);

                // Accelerometer bias
                ctx->accBiasCorr.z += dT * (gpsAltResidual * sq(w_z_gps_p) + gpsVelZResidual * sq(w_z_gps_v));
            }
        }

        correctOK = ARMING_FLAG(WAS_EVER_ARMED);    // No correction until first armed
    }
```

- 650-654: jika estimasi Z belum valid, langsung disalin dari GPS.
- 659-671: sama seperti baro, dengan bobot GPS, dan **ditambahkan** (`+=`) ke koreksi baro.

```c
// src/main/navigation/navigation_pos_estimator.c:678-683
    // Factor corrections for sensor weightings to ensure magnitude consistency
    ctx->estPosCorr.z *= 2.0f / (wGps + wBaro);
    ctx->estVelCorr.z *= 2.0f / (wGps + wBaro);
    ctx->accBiasCorr.z *= 2.0f / (wGps + wBaro);

    return correctOK;
```

Normalisasi: jika bobot salah satu sensor dipudarkan, koreksi total diperbesar supaya kekuatannya tetap.

### Koreksi XY dari GPS

Jika GPS valid tetapi estimasi XY tidak valid (EPH ≥ 1000 cm), posisi dan kecepatan estimasi langsung disalin dari GPS dan EPH diisi hAcc GPS (`src/main/navigation/navigation_pos_estimator.c:693-699`). Ini juga yang terjadi pada fix pertama. Jika estimasi sudah valid:

```c
// src/main/navigation/navigation_pos_estimator.c:702-729
            const float dT = posEstimator.gps.updateDt;

            const float gpsPosXResidual = posEstimator.gps.pos.x - posEstimator.est.pos.x;
            const float gpsPosYResidual = posEstimator.gps.pos.y - posEstimator.est.pos.y;
            const float gpsVelXResidual = posEstimator.gps.vel.x - posEstimator.est.vel.x;
            const float gpsVelYResidual = posEstimator.gps.vel.y - posEstimator.est.vel.y;
            const float gpsPosResidualMag = calc_length_pythagorean_2D(gpsPosXResidual, gpsPosYResidual);

            //const float gpsWeightScaler = scaleRangef(bellCurve(gpsPosResidualMag, INAV_GPS_ACCEPTANCE_EPE), 0.0f, 1.0f, 0.1f, 1.0f);
            const float gpsWeightScaler = 1.0f;

            const float w_xy_gps_p = positionEstimationConfig()->w_xy_gps_p * gpsWeightScaler;
            const float w_xy_gps_v = positionEstimationConfig()->w_xy_gps_v * sq(gpsWeightScaler);

            // Coordinates
            ctx->estPosCorr.x = gpsPosXResidual * w_xy_gps_p * dT;
            ctx->estPosCorr.y = gpsPosYResidual * w_xy_gps_p * dT;

            // Velocity from direct measurement
            ctx->estVelCorr.x = gpsVelXResidual * w_xy_gps_v * dT;
            ctx->estVelCorr.y = gpsVelYResidual * w_xy_gps_v * dT;

            // Accelerometer bias
            ctx->accBiasCorr.x = dT * (gpsPosXResidual * sq(w_xy_gps_p) + gpsVelXResidual * sq(w_xy_gps_v));
            ctx->accBiasCorr.y = dT * (gpsPosYResidual * sq(w_xy_gps_p) + gpsVelYResidual * sq(w_xy_gps_v));

            /* Adjust EPH */
            ctx->newEPH = updateEPE(posEstimator.est.eph, dT, MAX(posEstimator.gps.eph, gpsPosResidualMag), w_xy_gps_p);
```

- 704-707: residual posisi dan kecepatan per sumbu.
- 711: `gpsWeightScaler` = 1. Penolakan *glitch* GPS berbasis kurva lonceng ada di komentar baris 710 tetapi **tidak aktif** di 9.1.0. Konstanta `INAV_GPS_GLITCH_RADIUS` (`src/main/navigation/navigation_pos_estimator_private.h:39-40`) tidak dipakai di jalur ini. Lompatan GPS 5 m ditarik masuk dengan τ 1 s, tanpa ditolak.
- 717-722: koreksi posisi dengan w_p, kecepatan dengan w_v.
- 725-726: koreksi bias dengan w².
- 729: EPH menuju max(hAcc, |residual|).

### Penerapan koreksi, batas, dan bias

```c
// src/main/navigation/navigation_pos_estimator.c:814-824
        float maxUpdateDt = MAX(posEstimator.gps.updateDt, posEstimator.baro.updateDt);
        maxUpdateDt = MAX(maxUpdateDt, posEstimator.flow.updateDt);
        float correctionLimit = INAV_EST_CORR_LIMIT_VALUE * maxUpdateDt;

        uint8_t axisStart = 0;
        uint8_t axisEnd = 2;
        if (!ctx.applyCorrectionsXY) {
            axisStart = 2;
        } else if (!ctx.applyCorrectionsZ) {
            axisEnd = 1;
        }
```

Batas koreksi = 4000 cm/s × Δt sensor terpanjang (`INAV_EST_CORR_LIMIT_VALUE`, `src/main/navigation/navigation_pos_estimator_private.h:37`): pada GPS 8 Hz, ±500 cm per sampel. Ini hanya pengaman. Lalu sumbu yang dikoreksi dipilih: XY (0-1), Z (2), atau ketiganya.

```c
// src/main/navigation/navigation_pos_estimator.c:826-846
        for (uint8_t axis = axisStart; axis <= axisEnd; axis++) {
            // Boost the corrections based on accWeight
            ctx.estPosCorr.v[axis] *= 1.0f / posEstimator.imu.accWeightFactor;
            ctx.estVelCorr.v[axis] *= 1.0f / posEstimator.imu.accWeightFactor;

            // Constrain corrections to prevent instability
            ctx.estPosCorr.v[axis] = constrainf(ctx.estPosCorr.v[axis], -correctionLimit, correctionLimit);
            ctx.estVelCorr.v[axis] = constrainf(ctx.estVelCorr.v[axis], -correctionLimit, correctionLimit);

            // Apply corrections
            posEstimator.est.pos.v[axis] += ctx.estPosCorr.v[axis];
            posEstimator.est.vel.v[axis] += ctx.estVelCorr.v[axis];

            /* Correct accelerometer bias */
            const float w_acc_bias = positionEstimationConfig()->w_acc_bias;
            if (w_acc_bias > 0.0f) {
                /* Correct accel bias */
                posEstimator.imu.accelBias.v[axis] += ctx.accBiasCorr.v[axis] * w_acc_bias;
                posEstimator.imu.accelBias.v[axis] = constrainf(posEstimator.imu.accelBias.v[axis], -INAV_ACC_BIAS_ACCEPTANCE_VALUE, INAV_ACC_BIAS_ACCEPTANCE_VALUE);
            }
        }
```

- 828-829: koreksi diperkuat 1/w_acc.
- 832-833: dibatasi.
- 836-837: diterapkan ke posisi dan kecepatan.
- 840-845: bias dikoreksi dengan `inav_w_acc_bias` (0,01), dibatasi ±245 cm/s².

```c
// src/main/navigation/navigation_pos_estimator.c:848-858
        // Reset sensor update time deltas once sensor corrections applied after sensor update
        posEstimator.gps.updateDt = 0.0f;
        posEstimator.baro.updateDt = 0.0f;
        posEstimator.flow.updateDt = 0.0f;

        if (ctx.applyCorrectionsXY) {
            lastXYSensorUpdateMs = US2MS(currentTimeUs);
        }
        if (ctx.applyCorrectionsZ) {
            lastZSensorUpdateMs = US2MS(currentTimeUs);
        }
```

`updateDt` dinolkan, sehingga sampel yang sama tidak dipakai dua kali, dan waktu koreksi terakhir dicatat untuk degradasi EPE.

### Publikasi 50 Hz ke navigasi

```c
// src/main/navigation/navigation_pos_estimator.c:882-913
        /* Publish heading update */
        /* IMU operates in decidegrees while INAV operates in deg*100
        * Use course over ground when GPS heading valid */
        int16_t cogValue = isGPSHeadingValid() ? posEstimator.est.cog : attitude.values.yaw;
        updateActualHeading(navIsHeadingUsable(), DECIDEGREES_TO_CENTIDEGREES(attitude.values.yaw), DECIDEGREES_TO_CENTIDEGREES(cogValue));

        /* Publish position update */
        if (posEstimator.est.eph < positionEstimationConfig()->max_eph_epv) {
            static pt1Filter_t estVelFilterState_X;
            static pt1Filter_t estVelFilterState_Y;
            float filteredVelX = pt1FilterApply4(&estVelFilterState_X, posEstimator.est.vel.x, INAV_EST_VEL_F_CUT_HZ, HZ2S(INAV_POSITION_PUBLISH_RATE_HZ));
            float filteredVelY = pt1FilterApply4(&estVelFilterState_Y, posEstimator.est.vel.y, INAV_EST_VEL_F_CUT_HZ, HZ2S(INAV_POSITION_PUBLISH_RATE_HZ));

            // FIXME!!!!!
            updateActualHorizontalPositionAndVelocity(true, true, posEstimator.est.pos.x, posEstimator.est.pos.y, filteredVelX, filteredVelY);
        }
        else {
            updateActualHorizontalPositionAndVelocity(false, false, posEstimator.est.pos.x, posEstimator.est.pos.y, 0, 0);
        }

        /* Publish altitude update and set altitude validity */
        if (posEstimator.est.epv < positionEstimationConfig()->max_eph_epv) {
            static pt1Filter_t estVelFilterState_Z;
            float filteredVelZ = pt1FilterApply4(&estVelFilterState_Z, posEstimator.est.vel.z, INAV_EST_VEL_F_CUT_HZ, HZ2S(INAV_POSITION_PUBLISH_RATE_HZ));

            const float gpsCfEstimatedAltitudeError = STATE(GPS_FIX) ? posEstimator.gps.pos.z - posEstimator.est.pos.z : 0;
            navigationEstimateStatus_e aglStatus = (posEstimator.est.aglQual == SURFACE_QUAL_LOW) ? EST_USABLE : EST_TRUSTED;
            updateActualAltitudeAndClimbRate(true, posEstimator.est.pos.z, filteredVelZ, posEstimator.est.aglAlt, posEstimator.est.aglVel, aglStatus, gpsCfEstimatedAltitudeError);
        }
        else {
            updateActualAltitudeAndClimbRate(false, posEstimator.est.pos.z, 0, posEstimator.est.aglAlt, 0, EST_NONE, 0);
        }
```

- 885-886: heading untuk navigasi: yaw IMU, dan COG estimasi jika GPS heading valid.
- 889-900: XY dipublikasikan jika EPH < 1000 cm. Kecepatan dilewatkan PT1 3 Hz (`INAV_EST_VEL_F_CUT_HZ`, `src/main/navigation/navigation_pos_estimator_private.h:63`), posisi tidak.
- 903-913: Z dengan aturan yang sama, ditambah status AGL.

`updateActualHorizontalPositionAndVelocity` lalu menyalakan `horizontalPositionDataNew` (`src/main/navigation/navigation.c:2816-2835`), yang dibaca controller posisi. Karena publikasi 50 Hz, controller juga dihitung ulang 50 Hz. Komentar "Occurs @ GPS update rate" di `src/main/navigation/navigation_multicopter.c:723` sudah tidak sesuai dengan kode: data baru datang dari timer publikasi 50 Hz, bukan dari GPS.

### Controller ketinggian

```c
// src/main/navigation/navigation_multicopter.c:243-271
    if (posControl.flags.verticalPositionDataNew) {
        const timeDeltaLarge_t deltaMicrosPositionUpdate = currentTimeUs - previousTimePositionUpdate;
        previousTimePositionUpdate = currentTimeUs;

        // Check if last correction was not too long ago
        if (deltaMicrosPositionUpdate < MAX_POSITION_UPDATE_INTERVAL_US) {
            // If we are preparing for takeoff - start with lowset possible climb rate, adjust alt target and make sure throttle doesn't jump
            if (prepareForTakeoffOnReset) {
                const navEstimatedPosVel_t *posToUse = navGetCurrentActualPositionAndVelocity();

                posControl.desiredState.vel.z = -navConfig()->mc.max_manual_climb_rate;
                posControl.desiredState.pos.z = posToUse->pos.z - (navConfig()->mc.max_manual_climb_rate / posControl.pids.pos[Z].param.kP);
                posControl.pids.vel[Z].integrator = -500.0f;
                pt1FilterReset(&altholdThrottleFilterState, -500.0f);
                prepareForTakeoffOnReset = false;
            }

            // Execute actual altitude controllers
            updateAltitudeVelocityController_MC(deltaMicrosPositionUpdate);
            updateAltitudeThrottleController_MC(deltaMicrosPositionUpdate);
        }
        else {
            // Position update has not occurred in time (first start or glitch), reset altitude controller
            resetMulticopterAltitudeController();
        }

        // Indicate that information is no longer usable
        posControl.flags.verticalPositionDataConsumed = true;
    }
```

- 243: hanya jika ada data vertikal baru (50 Hz).
- 248: jika jarak antar update ≥ 200 ms, controller direset (268, `resetMulticopterAltitudeController`).
- 250-258: persiapan lepas landas: target laju naik negatif, target ketinggian sedikit di bawah, I = −500 µs, sehingga throttle tidak melompat saat stik dinaikkan.
- 261-262: posisi → laju naik → throttle.

```c
// src/main/navigation/navigation_multicopter.c:273-277
    // Update throttle controller
    rcCommand[THROTTLE] = posControl.rcAdjustment[THROTTLE];

    // Save processed throttle for future use
    rcCommandAdjustedThrottle = rcCommand[THROTTLE];
```

Dijalankan **setiap iterasi** (2000 Hz), tetapi `rcAdjustment[THROTTLE]` hanya berubah 50 Hz. Throttle dari navigasi menggantikan throttle stik.

### Laju naik: `getDesiredClimbRate` dan sqrt controller

```c
// src/main/navigation/navigation.c:3640-3653
    const float targetAltitudeError = targetAltitude - navGetCurrentActualPositionAndVelocity()->pos.z;
    float targetVel = 0.0f;

    if (STATE(MULTIROTOR)) {
        targetVel = getSqrtControllerVelocity(targetAltitude, deltaMicros);
    } else {
        targetVel = pidProfile()->fwAltControlResponseFactor * targetAltitudeError / 100.0f;
    }

    if (emergLandingIsActive && targetAltitudeError > -50.0f) {
        return -100.0f;    // maintain 1 m/s descent during emerg landing when within 50cm of min speed landing altitude target
    } else {
        return constrainf(targetVel, -maxClimbRate, maxClimbRate);
    }
```

Untuk multirotor, target laju naik dari sqrt controller (3644), lalu dibatasi `maxClimbRate`. Pendaratan darurat di dalam 50 cm dari target memaksa −100 cm/s.

```c
// src/main/navigation/navigation_multicopter.c:219-235
    if (FLIGHT_MODE(FAILSAFE_MODE) || FLIGHT_MODE(NAV_RTH_MODE) || FLIGHT_MODE(NAV_WP_MODE) || navigationIsExecutingAnEmergencyLanding()) {
        nav_speed_up = navConfig()->mc.max_auto_climb_rate;
        nav_accel_z = navConfig()->mc.max_auto_climb_rate;
        nav_speed_down = navConfig()->mc.max_auto_climb_rate;
    } else {
        nav_speed_up = navConfig()->mc.max_manual_climb_rate;
        nav_accel_z = navConfig()->mc.max_manual_climb_rate;
        nav_speed_down = navConfig()->mc.max_manual_climb_rate;
    }

    sqrtControllerInit(
        &alt_hold_sqrt_controller,
        posControl.pids.pos[Z].param.kP,
        -fabsf(nav_speed_down),
        nav_speed_up,
        nav_accel_z
    );
```

Parameter keempat `sqrtControllerInit` adalah batas turunan (percepatan), dan diisi dengan **laju naik** yang sama. Itulah sebabnya daerah akar tidak pernah aktif dengan k_P = 0,5 ([Matematika](#kaskade-ketinggian-dengan-angka)).

```c
// src/main/navigation/sqrt_controller.c:111-127
    // Reset the variables
    sqrt_controller_pointer->kp = kp;
    sqrt_controller_pointer->derivative_max = 0.0f;
    sqrt_controller_pointer->error_min = 0.0f;
    sqrt_controller_pointer->error_max = 0.0f;

    if (derivative_out_max > 0.0f) {
        sqrt_controller_pointer->derivative_max = derivative_out_max;
    }

    if ((output_min < 0.0f) && (sqrt_controller_pointer->kp > 0.0f)) {
        sqrt_controller_pointer->error_min = sqrtControllerInverse(sqrt_controller_pointer->kp, sqrt_controller_pointer->derivative_max, output_min);
    }

    if ((output_max > 0.0f) && (sqrt_controller_pointer->kp > 0.0f)) {
        sqrt_controller_pointer->error_max = sqrtControllerInverse(sqrt_controller_pointer->kp, sqrt_controller_pointer->derivative_max, output_max);
    }
```

Batas error dihitung sekali saat init dari batas kecepatan.

```c
// src/main/navigation/sqrt_controller.c:89-96
        const float linear_dist = sqrt_controller_pointer->derivative_max / sq(sqrt_controller_pointer->kp);
        if (sqrt_controller_pointer->error > linear_dist) {
            correction_rate = fast_fsqrtf(2.0f * sqrt_controller_pointer->derivative_max * (sqrt_controller_pointer->error - (linear_dist / 2.0f)));
        } else if (sqrt_controller_pointer->error < -linear_dist) {
            correction_rate = -fast_fsqrtf(2.0f * sqrt_controller_pointer->derivative_max * (-sqrt_controller_pointer->error - (linear_dist / 2.0f)));
        } else {
            correction_rate = sqrt_controller_pointer->error * sqrt_controller_pointer->kp;
        }
```

Daerah linier |e| ≤ d_max/k_P², daerah akar di luarnya. Kontinu di batas: pada e = d_max/k_P², kedua cabang memberi d_max/k_P.

```c
// src/main/navigation/sqrt_controller.c:99-102
    if (deltaTime != 0.0f) {
        // This ensures we do not get small oscillations by over shooting the error correction in the last time step.
        return constrainf(correction_rate, -fabsf(sqrt_controller_pointer->error) / deltaTime, fabsf(sqrt_controller_pointer->error) / deltaTime);
    }
```

Pengaman: laju tidak boleh menyeberangi error dalam satu langkah Δt. Pada 50 Hz batas ini 50 × |e|, jauh di atas 0,5 × |e|, jadi tidak aktif dalam praktik.

### Pembatas percepatan vertikal

```c
// src/main/navigation/navigation_multicopter.c:78-106
static void updateAltitudeVelocityController_MC(timeDelta_t deltaMicros)
{
    float targetVel = getDesiredClimbRate(posControl.desiredState.pos.z, deltaMicros);

    posControl.pids.pos[Z].output_constrained = targetVel;      // only used for Blackbox and OSD info

    // Limit max up/down acceleration target
    const float smallVelChange = US2S(deltaMicros) * (GRAVITY_CMSS * 0.1f);
    const float velTargetChange = targetVel - posControl.desiredState.vel.z;

    if (velTargetChange <= -smallVelChange) {
        // Large & Negative - acceleration is _down_. We can't reach more than -1G in any possible condition. Hard limit to 0.8G to stay safe
        // This should be safe enough for stability since we only reduce throttle
        const float maxVelDifference = US2S(deltaMicros) * (GRAVITY_CMSS * 0.8f);
        posControl.desiredState.vel.z = constrainf(targetVel, posControl.desiredState.vel.z - maxVelDifference, posControl.desiredState.vel.z + maxVelDifference);
    }
    else if (velTargetChange >= smallVelChange) {
        // Large and positive - acceleration is _up_. We are limited by thrust/weight ratio which is usually about 2:1 (hover around 50% throttle).
        // T/W ratio = 2 means we are able to reach 1G acceleration in "UP" direction. Hard limit to 0.5G to be on a safe side and avoid abrupt throttle changes
        const float maxVelDifference = US2S(deltaMicros) * (GRAVITY_CMSS * 0.5f);
        posControl.desiredState.vel.z = constrainf(targetVel, posControl.desiredState.vel.z - maxVelDifference, posControl.desiredState.vel.z + maxVelDifference);
    }
    else {
        // Small - desired acceleration is less than 0.1G. We should be safe setting velocity target directly - any platform should be able to satisfy this
        posControl.desiredState.vel.z = targetVel;
    }

    navDesiredVelocity[Z] = constrain(lrintf(posControl.desiredState.vel.z), -32678, 32767);
}
```

- 85: "perubahan kecil" = 0,1 g × Δt.
- 88-93: turun: maks 0,8 g. Komentarnya: tidak mungkin turun lebih cepat dari 1 g, jadi 0,8 g aman.
- 94-99: naik: maks 0,5 g, dengan alasan rasio dorong/berat ≈ 2 (hover ≈ 50%).
- 105: kecepatan target untuk blackbox.

### Laju naik → throttle

```c
// src/main/navigation/navigation_multicopter.c:108-120
static void updateAltitudeThrottleController_MC(timeDelta_t deltaMicros)
{
    // Calculate min and max throttle boundaries (to compensate for integral windup)
    const int16_t thrCorrectionMin = getThrottleIdleValue() - currentBatteryProfile->nav.mc.hover_throttle;
    const int16_t thrCorrectionMax = getMaxThrottle() - currentBatteryProfile->nav.mc.hover_throttle;

    float velocity_controller = navPidApply2(&posControl.pids.vel[Z], posControl.desiredState.vel.z, navGetCurrentActualPositionAndVelocity()->vel.z, US2S(deltaMicros), thrCorrectionMin, thrCorrectionMax, 0);

    int16_t rcThrottleCorrection = pt1FilterApply4(&altholdThrottleFilterState, velocity_controller, NAV_THROTTLE_CUTOFF_FREQENCY_HZ, US2S(deltaMicros));
    rcThrottleCorrection = constrain(rcThrottleCorrection, thrCorrectionMin, thrCorrectionMax);

    posControl.rcAdjustment[THROTTLE] = setDesiredThrottle(currentBatteryProfile->nav.mc.hover_throttle + rcThrottleCorrection, false);
}
```

- 111-112: batas koreksi agar throttle akhir tetap di [idle, 2000 µs], juga batas anti-windup.
- 114: PID (`navPidApply2` = `navPidApply3` dengan skala 1, `src/main/common/fp_pid.c:132-135`). Flag 0: D pada pengukuran.
- 116-117: PT1 4 Hz pada keluaran, lalu batas lagi.
- 119: hover + koreksi, dibatasi lagi ke [idle, maks] oleh `setDesiredThrottle` (`src/main/flight/mixer.c:660-669`).

### PID navigasi: back-calculation anti-windup

```c
// src/main/common/fp_pid.c:92-99
    /* Pre-calculate output and limit it if actuator is saturating */
    const float outVal = newProportional + (pid->integrator * gainScaler) + newDerivative + newFeedForward;
    const float outValConstrained = constrainf(outVal, outMin, outMax);
    float backCalc = outValConstrained - outVal;//back-calculation anti-windup
    if (SIGN(backCalc) == SIGN(pid->integrator)) {
        //back calculation anti-windup can only shrink integrator, will not push it to the opposite direction
        backCalc = 0.0f;
    }
```

Keluaran dihitung, dibatasi, lalu selisihnya (backCalc) dipakai untuk mengempiskan integrator (`src/main/common/fp_pid.c:112`) dengan gain k_T. Seperti di PID utama ([04](04-pid.md)), back-calculation hanya boleh **mengecilkan** integrator, tidak membaliknya (96-99).

```c
// src/main/common/fp_pid.c:157-169
    if (_kI > 1e-6f && _kP > 1e-6f) {
        float Ti = _kP / _kI;
        float Td = _kD / _kP;
        pid->param.kT = 2.0f / (Ti + Td);
    }
    else if (_kI > 1e-6f) {
        pid->param.kI = _kI;
        pid->param.kT = 0.0f;
    }
    else {
        pid->param.kI = 0.0;
        pid->param.kT = 0.0;
    }
```

k_T = 2/(T_i + T_d), dengan T_i = k_P/k_I, T_d = k_D/k_P. Untuk kecepatan XY: T_i = 2,0/0,15 = 13,3 s, T_d = 0,5 s, k_T = 0,145 1/s. Untuk laju naik Z: T_i = 1,5/2,5 = 0,6 s, T_d = 0,067 s, k_T = 3,0 1/s.

### Controller posisi XY: pintu masuk

```c
// src/main/navigation/navigation_multicopter.c:706-712
    if (posControl.flags.estPosStatus < EST_USABLE) {
        /* No position data, disable automatic adjustment, rcCommand passthrough */
        posControl.rcAdjustment[PITCH] = 0;
        posControl.rcAdjustment[ROLL] = 0;

        return;
    }
```

Tanpa posisi yang dapat dipakai, koreksi sudut nol dan stik pilot diteruskan. Quad tetap di mode ANGLE.

```c
// src/main/navigation/navigation_multicopter.c:719-747
    if (posControl.flags.horizontalPositionDataNew) {
        // Indicate that information is no longer usable
        posControl.flags.horizontalPositionDataConsumed = true;

        static timeUs_t previousTimePositionUpdate = 0;     // Occurs @ GPS update rate
        const timeDeltaLarge_t deltaMicrosPositionUpdate = currentTimeUs - previousTimePositionUpdate;
        previousTimePositionUpdate = currentTimeUs;

        if (bypassPositionController) {
            return;
        }

        // If we have new position data - update velocity and acceleration controllers
        if (deltaMicrosPositionUpdate < MAX_POSITION_UPDATE_INTERVAL_US) {
            // Get max speed for current NAV mode
            float maxSpeed = getActiveSpeed();
            updatePositionVelocityController_MC(maxSpeed);
            updatePositionAccelController_MC(deltaMicrosPositionUpdate, NAV_ACCELERATION_XY_MAX, maxSpeed);

            navDesiredVelocity[X] = constrain(lrintf(posControl.desiredState.vel.x), -32678, 32767);
            navDesiredVelocity[Y] = constrain(lrintf(posControl.desiredState.vel.y), -32678, 32767);
        }
        else {
            // Position update has not occurred in time (first start or glitch), reset position controller
            resetMulticopterPositionController();
        }
    } else if (bypassPositionController) {
        return;
    }
```

- 719: hanya jika ada data posisi baru (50 Hz).
- 727-729 dan 745-746: default `nav_user_control_mode = ATTI` (`src/main/fc/settings.yaml:2581`): selama pilot menggerakkan stik, controller posisi dilewati dan stik langsung menjadi sudut dengan batas `nav_mc_bank_angle` (`src/main/flight/pid.c:647-648`).
- 732: jarak antar update harus < 200 ms.
- 734-736: kecepatan target lalu percepatan dan sudut.

```c
// src/main/navigation/navigation_multicopter.c:749-750
    rcCommand[PITCH] = pidAngleToRcCommand(posControl.rcAdjustment[PITCH], pidProfile()->max_angle_inclination[FD_PITCH]);
    rcCommand[ROLL] = pidAngleToRcCommand(posControl.rcAdjustment[ROLL], pidProfile()->max_angle_inclination[FD_ROLL]);
```

Sudut (decidegree) diubah ke `rcCommand` ±500. Ini dijalankan setiap iterasi dengan `rcAdjustment` yang diperbarui 50 Hz.

### Posisi → kecepatan

```c
// src/main/navigation/navigation_multicopter.c:510-544
    const float posErrorX = posControl.desiredState.pos.x - navGetCurrentActualPositionAndVelocity()->pos.x;
    const float posErrorY = posControl.desiredState.pos.y - navGetCurrentActualPositionAndVelocity()->pos.y;

    // Calculate target velocity
    float neuVelX = posErrorX * posControl.pids.pos[X].param.kP;
    float neuVelY = posErrorY * posControl.pids.pos[Y].param.kP;

    // Scale velocity to respect max_speed
    float neuVelTotal = calc_length_pythagorean_2D(neuVelX, neuVelY);

    /*
     * We override computed speed with max speed in following cases:
     * 1 - computed velocity is > maxSpeed
     * 2 - in WP mission or RTH Trackback when: slowDownForTurning is OFF, not a hold waypoint and computed speed is < maxSpeed
     */
    if (
        ((navGetCurrentStateFlags() & NAV_AUTO_WP || posControl.flags.rthTrackbackActive) &&
        !isNavHoldPositionActive() &&
        neuVelTotal < maxSpeed &&
        !navConfig()->mc.slowDownForTurning
        ) || neuVelTotal > maxSpeed
    ) {
        neuVelX = maxSpeed * (neuVelX / neuVelTotal);
        neuVelY = maxSpeed * (neuVelY / neuVelTotal);
        neuVelTotal = maxSpeed;
    }

    posControl.pids.pos[X].output_constrained = neuVelX;
    posControl.pids.pos[Y].output_constrained = neuVelY;

    // Apply expo & attenuation if heading in wrong direction - turn first, accelerate later (effective only in WP mode)
    const float velHeadFactor = getVelocityHeadingAttenuationFactor();
    const float velExpoFactor = getVelocityExpoAttenuationFactor(neuVelTotal, maxSpeed);
    posControl.desiredState.vel.x = neuVelX * velHeadFactor * velExpoFactor;
    posControl.desiredState.vel.y = neuVelY * velHeadFactor * velExpoFactor;
```

- 510-515: P murni pada error posisi.
- 525-535: dibatasi `maxSpeed`. Di misi WP dengan `nav_mc_wp_slowdown` mati, kecepatan juga dipaksa **naik** ke maxSpeed (dibahas di [08-waypoint.md](08-waypoint.md)).
- 541-544: faktor heading (hanya WP) dan expo.

Saat pilot melepas stik, target hold diletakkan di posisi + kecepatan × `nav_mc_pos_deceleration_time` (1,2 s):

```c
// src/main/navigation/navigation_multicopter.c:1001-1008
void calculateMulticopterInitialHoldPosition(fpVector3_t * pos)
{
    const float stoppingDistanceX = navGetCurrentActualPositionAndVelocity()->vel.x * posControl.posDecelerationTime;
    const float stoppingDistanceY = navGetCurrentActualPositionAndVelocity()->vel.y * posControl.posDecelerationTime;

    pos->x = navGetCurrentActualPositionAndVelocity()->pos.x + stoppingDistanceX;
    pos->y = navGetCurrentActualPositionAndVelocity()->pos.y + stoppingDistanceY;
}
```

Contoh: dilepas pada 5 m/s → target 6 m di depan. Quad mengerem ke sana, bukan berbalik ke titik stik dilepas.

### Kecepatan → percepatan

```c
// src/main/navigation/navigation_multicopter.c:575-605
    // Calculate velocity error
    const float velErrorX = setpointX - measurementX;
    const float velErrorY = setpointY - measurementY;

    // Calculate XY-acceleration limit according to velocity error limit
    float accelLimitX, accelLimitY;
    const float velErrorMagnitude = calc_length_pythagorean_2D(velErrorX, velErrorY);

    if (velErrorMagnitude > 0.1f) {
        accelLimitX = maxAccelLimit / velErrorMagnitude * fabsf(velErrorX);
        accelLimitY = maxAccelLimit / velErrorMagnitude * fabsf(velErrorY);
    } else {
        accelLimitX = maxAccelLimit / 1.414213f;
        accelLimitY = accelLimitX;
    }

    // Apply additional jerk limiting of 1700 cm/s^3 (~100 deg/s), almost any copter should be able to achieve this rate
    // This will assure that we wont't saturate out LEVEL and RATE PID controller

    float maxAccelChange = US2S(deltaMicros) * MC_POS_CONTROL_JERK_LIMIT_CMSSS;
    //When braking, raise jerk limit even if we are not boosting acceleration
#ifdef USE_MR_BRAKING_MODE
    if (STATE(NAV_CRUISE_BRAKING)) {
        maxAccelChange = maxAccelChange * 2;
    }
#endif

    const float accelLimitXMin = constrainf(lastAccelTargetX - maxAccelChange, -accelLimitX, +accelLimitX);
    const float accelLimitXMax = constrainf(lastAccelTargetX + maxAccelChange, -accelLimitX, +accelLimitX);
    const float accelLimitYMin = constrainf(lastAccelTargetY - maxAccelChange, -accelLimitY, +accelLimitY);
    const float accelLimitYMax = constrainf(lastAccelTargetY + maxAccelChange, -accelLimitY, +accelLimitY);
```

- 583-589: batas percepatan 980 cm/s² dibagi sebanding arah error kecepatan, supaya vektor percepatan searah error.
- 594: batas jerk 1700 cm/s³ × Δt. Komentar di 591-592 menyebut angka ini ≈ 100 deg/s perubahan sudut dan tujuannya agar loop sudut dan laju tidak jenuh.
- 597-599: saat mode rem (BRAKING), batas jerk dikali 2. Mode rem hanya aktif dengan mode BRAKING dipasang dan `nav_user_control_mode = CRUISE` (`src/main/navigation/navigation_multicopter.c:320-326`), jadi mati dengan default.
- 602-605: jendela percepatan yang diizinkan = percepatan sebelumnya ± batas jerk, di dalam batas percepatan.

```c
// src/main/navigation/navigation_multicopter.c:631-657
    const float dtermScale = 1.0f - MIN(setpointScale, measurementScale);

    // Apply PID with output limiting and I-term anti-windup
    // Pre-calculated accelLimit and the logic of navPidApply2 function guarantee that our newAccel won't exceed maxAccelLimit
    // Thus we don't need to do anything else with calculated acceleration
    float newAccelX = navPidApply3(
        &posControl.pids.vel[X],
        setpointX,
        measurementX,
        US2S(deltaMicros),
        accelLimitXMin,
        accelLimitXMax,
        0,      // Flags
        1.0f,   // Total gain scale
        dtermScale    // Additional dTerm scale
    );
    float newAccelY = navPidApply3(
        &posControl.pids.vel[Y],
        setpointY,
        measurementY,
        US2S(deltaMicros),
        accelLimitYMin,
        accelLimitYMax,
        0,      // Flags
        1.0f,   // Total gain scale
        dtermScale    // Additional dTerm scale
    );
```

- 615-631 (atenuasi D): D diskalakan turun saat kecepatan tinggi. Dengan default 90% (mulai 10%, penuh 60% dari maxSpeed, `src/main/fc/settings.yaml:2164`, `src/main/fc/settings.yaml:2167`, `src/main/fc/settings.yaml:2173`), D tinggal 10% saat jelajah cepat, dan penuh saat hold.
- 636-657: PID per sumbu, keluaran sudah dibatasi jendela jerk dan percepatan.

### Percepatan → sudut

```c
// src/main/navigation/navigation_multicopter.c:686-699
    // Save last acceleration target
    lastAccelTargetX = newAccelX;
    lastAccelTargetY = newAccelY;

    // Rotate acceleration target into forward-right frame (aircraft)
    const float accelForward = newAccelX * posControl.actualState.cosYaw + newAccelY * posControl.actualState.sinYaw;
    const float accelRight = -newAccelX * posControl.actualState.sinYaw + newAccelY * posControl.actualState.cosYaw;

    // Calculate banking angles
    const float desiredPitch = atan2_approx(accelForward, GRAVITY_CMSS);
    const float desiredRoll = atan2_approx(accelRight * cos_approx(desiredPitch), GRAVITY_CMSS);

    posControl.rcAdjustment[ROLL] = constrain(RADIANS_TO_DECIDEGREES(desiredRoll), -maxBankAngle, maxBankAngle);
    posControl.rcAdjustment[PITCH] = constrain(RADIANS_TO_DECIDEGREES(desiredPitch), -maxBankAngle, maxBankAngle);
```

- 691-692: putar percepatan dari NEU ke kerangka badan (maju-kanan) dengan yaw estimasi. **Di sinilah heading yang salah memutar seluruh koreksi** ([toilet bowl](#heading-salah--toilet-bowl)).
- 695: pitch = atan2(a_maju, g). Dorongan miring θ menghasilkan percepatan mendatar g·tan θ jika ketinggian dijaga, jadi θ = atan(a/g).
- 696: roll memakai a_kanan × cos(pitch), koreksi kecil untuk sudut gabungan.
- 698-699: radian → decidegree, dibatasi ±`nav_mc_bank_angle` (35° = 350 decidegree).

### Sudut → `pidLevel`

```c
// src/main/flight/pid.c:423-427
int16_t pidAngleToRcCommand(float angleDeciDegrees, int16_t maxInclination)
{
    angleDeciDegrees = constrainf(angleDeciDegrees, (float) -maxInclination, (float) maxInclination);
    return scaleRangef((float) angleDeciDegrees, (float) -maxInclination, (float) maxInclination, -500.0f, 500.0f);
}
```

```c
// src/main/flight/pid.c:417-421
static float FAST_CODE pidRcCommandToAngle(int16_t stick, int16_t maxInclination)
{
    stick = constrain(stick, -500, 500);
    return scaleRangef((float) stick, -500.0f, 500.0f, (float) -maxInclination, (float) maxInclination);
}
```

Navigasi memetakan sudut ke stik dengan `max_angle_inclination` (450 decidegree), dan `computePidLevelTarget` memetakannya kembali dengan batas yang sama (`src/main/flight/pid.c:647-653`), kecuali saat pilot sedang menggeser posisi di mode ATTI. Hasilnya target sudut yang sama, dengan kuantisasi 0,09°. Dari sini loop sudut dan loop laju bekerja persis seperti mode ANGLE biasa ([04](04-pid.md)). POSHOLD memaksa mode ANGLE lewat flag `NAV_REQUIRE_ANGLE` (`src/main/navigation/navigation.c:445`).

### Gain: `navigationUsePIDs`

```c
// src/main/navigation/navigation.c:4966-4984
    for (int axis = 0; axis < 2; axis++) {
        navPidInit(
            &posControl.pids.pos[axis],
            (float)pidProfile()->bank_mc.pid[PID_POS_XY].P / 100.0f,
            0.0f,
            0.0f,
            0.0f,
            NAV_DTERM_CUT_HZ,
            0.0f
        );

        navPidInit(&posControl.pids.vel[axis], (float)pidProfile()->bank_mc.pid[PID_VEL_XY].P / 20.0f,
                                               (float)pidProfile()->bank_mc.pid[PID_VEL_XY].I / 100.0f,
                                               (float)pidProfile()->bank_mc.pid[PID_VEL_XY].D / 100.0f,
                                               (float)pidProfile()->bank_mc.pid[PID_VEL_XY].FF / 100.0f,
                                               pidProfile()->navVelXyDTermLpfHz,
                                               0.0f
        );
    }
```

Posisi XY: P saja (I = D = 0). Kecepatan XY: P/20, I/100, D/100, FF/100, D-LPF `nav_mc_vel_xy_dterm_lpf_hz` = 2 Hz (`src/main/fc/settings.yaml:2158`), tanpa LPF error.

```c
// src/main/navigation/navigation.c:4998-5014
    navPidInit(
        &posControl.pids.pos[Z],
        (float)pidProfile()->bank_mc.pid[PID_POS_Z].P / 100.0f,
        0.0f,
        0.0f,
        0.0f,
        NAV_DTERM_CUT_HZ,
        0.0f
    );

    navPidInit(&posControl.pids.vel[Z], (float)pidProfile()->bank_mc.pid[PID_VEL_Z].P / 66.7f,
                                        (float)pidProfile()->bank_mc.pid[PID_VEL_Z].I / 20.0f,
                                        (float)pidProfile()->bank_mc.pid[PID_VEL_Z].D / 100.0f,
                                        0.0f,
                                        NAV_VEL_Z_DERIVATIVE_CUT_HZ,
                                        NAV_VEL_Z_ERROR_CUT_HZ
    );
```

Ketinggian: P saja. Laju naik: P/66,7, I/20, D/100, D-LPF 5 Hz, LPF error 5 Hz. Pembagi 66,7 dan 20 adalah skala historis INAV, tanpa arti fisik khusus: yang penting adalah gain internal di tabel [Matematika](#kaskade-ketinggian-dengan-angka).

## Setting terkait

Semua default dari `src/main/fc/settings.yaml` 9.1.0. Daftar lengkap ada di [`docs/Settings.md` INAV](https://github.com/iNavFlight/inav/blob/9.1.0/docs/Settings.md).

**Estimator:**

| Setting CLI | Default | Satuan | Yang diubah di kode |
|---|---|---|---|
| `inav_w_xy_gps_p` | 1,0 | 1/s | Koreksi posisi XY dari GPS, dan bias (`src/main/navigation/navigation_pos_estimator.c:713`). Default: `src/main/fc/settings.yaml:2497`. |
| `inav_w_xy_gps_v` | 2,0 | 1/s | Koreksi kecepatan XY dari kecepatan GPS (`src/main/navigation/navigation_pos_estimator.c:714`). Default: `src/main/fc/settings.yaml:2503`. |
| `inav_w_z_baro_p` | 0,35 | 1/s | Koreksi ketinggian dari baro, EPV (`src/main/navigation/navigation_pos_estimator.c:630`). Default: `src/main/fc/settings.yaml:2476`. |
| `inav_w_z_baro_v` | 0,35 | 1/s | Koreksi laju naik dari turunan baro (`src/main/navigation/navigation_pos_estimator.c:631`). Default: `src/main/fc/settings.yaml:2482`. |
| `inav_w_z_gps_p` | 0,35 | 1/s | Koreksi ketinggian dari GPS (`src/main/navigation/navigation_pos_estimator.c:662`). Default: `src/main/fc/settings.yaml:2488`. |
| `inav_w_z_gps_v` | 0,35 | 1/s | Koreksi laju naik dari GPS (`src/main/navigation/navigation_pos_estimator.c:663`). Default: `src/main/fc/settings.yaml:2494`. |
| `inav_w_xy_res_v` | 0,5 | 1/s | Redaman kecepatan XY tanpa koreksi (`src/main/navigation/navigation_pos_estimator.c:803-805`). Default: `src/main/fc/settings.yaml:2515`. |
| `inav_w_z_res_v` | 0,5 | 1/s | Redaman laju naik tanpa koreksi (`src/main/navigation/navigation_pos_estimator.c:809`). Default: `src/main/fc/settings.yaml:2509`. |
| `inav_w_acc_bias` | 0,01 | tanpa satuan | Laju belajar bias akselerometer (`src/main/navigation/navigation_pos_estimator.c:840-845`). 0 mematikannya. Default: `src/main/fc/settings.yaml:2521`. |
| `inav_max_eph_epv` | 1000 cm | cm | Batas validitas estimasi dan GPS (`src/main/navigation/navigation_pos_estimator.c:501-502`, `src/main/navigation/navigation_pos_estimator.c:522-528`), juga batas pudar baro (`src/main/navigation/navigation_pos_estimator.c:581`). Default: `src/main/fc/settings.yaml:2527`. |
| `inav_baro_epv` | 100 cm | cm | Akurasi baro yang diasumsikan (`src/main/navigation/navigation_pos_estimator.c:311`). Default: `src/main/fc/settings.yaml:2533`. |
| `inav_default_alt_sensor` | GPS | enum | Sensor yang tidak dipudarkan (`src/main/navigation/navigation_pos_estimator.c:573-592`). Default: `src/main/fc/settings.yaml:2539`. |
| `inav_gravity_cal_tolerance` | 5 cm/s² | cm/s² | Batas simpangan baku kalibrasi gravitasi (`src/main/navigation/navigation_pos_estimator.c:356`). Default: `src/main/fc/settings.yaml:2416`. |
| `inav_allow_dead_reckoning` | OFF | bool | Tanpa GPS: izinkan prediksi XY tanpa heading valid (`src/main/navigation/navigation_pos_estimator.c:484`). Default: `src/main/fc/settings.yaml:2422`. |
| `inav_reset_altitude` | FIRST_ARM | enum | Kapan ketinggian nol diset (`src/main/navigation/navigation_pos_estimator.c:136-143`). Default: `src/main/fc/settings.yaml:2433`. |
| `gps_ublox_nav_hz` | 8 Hz | Hz | Laju solusi u-blox (`src/main/io/gps_ublox.c:1069`). Default: `src/main/fc/settings.yaml:1781`. |
| `gps_min_sats` | 6 | satelit | Syarat `GPS_FIX` (`src/main/io/gps.c:370`). Default: `src/main/fc/settings.yaml:1775`. |

**Controller multirotor:**

| Setting CLI | Default | Satuan | Yang diubah di kode |
|---|---|---|---|
| `nav_mc_pos_xy_p` | 65 | /100 → (cm/s) per cm | P posisi XY (`src/main/navigation/navigation.c:4969`). Default: `src/main/fc/settings.yaml:2122`. |
| `nav_mc_vel_xy_p` | 40 | /20 → (cm/s²) per (cm/s) | P kecepatan XY (`src/main/navigation/navigation.c:4977`). Default: `src/main/fc/settings.yaml:2128`. |
| `nav_mc_vel_xy_i` | 15 | /100 → (cm/s²) per cm | I kecepatan XY (`src/main/navigation/navigation.c:4978`). Default: `src/main/fc/settings.yaml:2134`. |
| `nav_mc_vel_xy_d` | 100 | /100 → tanpa satuan | D kecepatan XY pada pengukuran (`src/main/navigation/navigation.c:4979`). Default: `src/main/fc/settings.yaml:2140`. |
| `nav_mc_vel_xy_ff` | 40 | /100 → (cm/s²) per (cm/s) | FF kecepatan XY (`src/main/navigation/navigation.c:4980`). Default: `src/main/fc/settings.yaml:2146`. |
| `nav_mc_vel_xy_dterm_lpf_hz` | 2 Hz | Hz | LPF D kecepatan XY (`src/main/navigation/navigation.c:4981`). Default: `src/main/fc/settings.yaml:2158`. |
| `nav_mc_vel_xy_dterm_attenuation` | 90 % | % | Pengurangan D maksimum saat cepat (`src/main/navigation/navigation.c:4989`). Default: `src/main/fc/settings.yaml:2164`. |
| `nav_mc_pos_z_p` | 50 | /100 → (cm/s) per cm | P ketinggian, k_P sqrt controller (`src/main/navigation/navigation.c:5000`, `src/main/navigation/navigation_multicopter.c:231`). Default: `src/main/fc/settings.yaml:2098`. |
| `nav_mc_vel_z_p` | 100 | /66,7 → µs per (cm/s) | P laju naik (`src/main/navigation/navigation.c:5008`). Default: `src/main/fc/settings.yaml:2104`. |
| `nav_mc_vel_z_i` | 50 | /20 → µs per cm | I laju naik (`src/main/navigation/navigation.c:5009`). Default: `src/main/fc/settings.yaml:2110`. |
| `nav_mc_vel_z_d` | 10 | /100 → µs per (cm/s²) | D laju naik (`src/main/navigation/navigation.c:5010`). Default: `src/main/fc/settings.yaml:2116`. |
| `nav_mc_hover_thr` | 1300 µs | µs | Feedforward throttle (`src/main/navigation/navigation_multicopter.c:111-119`). Default: `src/main/fc/settings.yaml:1140`. |
| `nav_mc_bank_angle` | 35° | derajat | Batas sudut dari navigasi (`src/main/navigation/navigation_multicopter.c:659`). Default: `src/main/fc/settings.yaml:2838`. |
| `nav_mc_manual_climb_rate` | 200 cm/s | cm/s | Laju naik maks ALTHOLD, juga batas sqrt controller (`src/main/navigation/navigation_multicopter.c:224-226`). Default: `src/main/fc/settings.yaml:2850`. |
| `nav_mc_auto_climb_rate` | 500 cm/s | cm/s | Laju naik maks mode otomatis (`src/main/navigation/navigation_multicopter.c:220-222`, `src/main/navigation/navigation.c:3624`). Default: `src/main/fc/settings.yaml:2844`. |
| `nav_auto_speed` | 500 cm/s | cm/s | maxSpeed saat hold dan WP (`src/main/navigation/navigation.c:4294`). Default: `src/main/fc/settings.yaml:2644`. |
| `nav_manual_speed` | 750 cm/s | cm/s | maxSpeed saat pilot menggeser posisi (`src/main/navigation/navigation.c:4290-4292`). Default: `src/main/fc/settings.yaml:2662`. |
| `nav_mc_pos_deceleration_time` | 120 | /100 → s | Jarak berhenti = v × 1,2 s (`src/main/navigation/navigation.c:4960`, `src/main/navigation/navigation_multicopter.c:1003-1004`). Default: `src/main/fc/settings.yaml:2918`. |
| `nav_mc_pos_expo` | 10 | /100 → 0,1 | Expo target kecepatan (`src/main/navigation/navigation.c:4963`). Default: `src/main/fc/settings.yaml:2924`. |
| `nav_user_control_mode` | ATTI | enum | Stik di POSHOLD: sudut langsung (ATTI) atau kecepatan (CRUISE) (`src/main/navigation/navigation_multicopter.c:715-717`). Default: `src/main/fc/settings.yaml:2581`. |
| `nav_mc_althold_throttle` | STICK | enum | Titik nol stik throttle di ALTHOLD (`src/main/navigation/navigation_multicopter.c:180-187`). Default: `src/main/fc/settings.yaml:2571`. |
| `alt_hold_deadband` | 50 µs | µs | Deadband stik throttle di ALTHOLD (`src/main/navigation/navigation_multicopter.c:149-150`). Default: `src/main/fc/settings.yaml:1809`. |
| `pos_hold_deadband` | 10 | unit stik (±500) | Deadband stik roll/pitch di POSHOLD. Default: `src/main/fc/settings.yaml:1804`. |

Konstanta yang tidak bisa diubah: publikasi 50 Hz, PT1 kecepatan 3 Hz, PT1 baro 1 Hz, timeout GPS 1500 ms dan baro 200 ms (`src/main/navigation/navigation_pos_estimator_private.h:42-63`); throttle PT1 4 Hz, error/D laju naik 5 Hz, percepatan XY maks 980 cm/s², jerk 1700 cm/s³, laju update minimum 5 Hz (`src/main/navigation/navigation_private.h:30-48`).

## Yang dicek di firmware Anda

Kode ESP32 Anda belum tersedia, jadi pemeriksaan di bawah ditulis umum. Semua angka lulus/gagal adalah **rekomendasi penulis**, bukan angka dari INAV. Angka pembanding INAV selalu ditandai dengan rujukan kodenya.

### 1. Fusi akselerometer + GPS + baro, atau GPS mentah?

Cari di kode Anda dari mana loop posisi mendapat posisi dan kecepatan:

- Jika `pos_error = gps_target - gps.lat/lon` dan `vel = (pos - pos_prev)/dt` langsung dari parser NMEA/UBX → **GPS mentah**. Loop posisi hanya mendapat data baru 5-10 kali per detik, dengan delay ≈ 300 ms (lihat [latensi GPS](#kenapa-quad-hanyut-empat-sumber-error-dengan-angka)). Ini cukup untuk jelajah pelan, tetapi tidak untuk hold "seperti DJI".
- Jika ada variabel seperti `est_pos`, `est_vel` yang diperbarui setiap loop dengan akselerometer bumi dan dikoreksi saat GPS datang → fusi. Bandingkan bobotnya dengan INAV dalam 1/s: posisi 1,0, kecepatan 2,0, bias 0,01 (`src/main/fc/settings.yaml:2497`, `src/main/fc/settings.yaml:2503`, `src/main/fc/settings.yaml:2521`).
- Periksa urutannya: akselerometer diputar ke bumi dengan **quaternion/DCM yang sama** dengan PID sudut, gravitasi dikurangi dengan nilai yang dikalibrasi saat diam (bukan 9,81 tetap), dan prediksi dijalankan ≥ 100 Hz. *Pembanding INAV:* 2000 Hz (`src/main/fc/fc_core.c:982`), kalibrasi gravitasi 2 s dengan simpangan baku < 5 cm/s² (`src/main/navigation/navigation_pos_estimator.c:424-434`).
- Periksa satuan: semua cm dan cm/s, atau semua m dan m/s. Satu `*100` yang hilang membuat bobot 100 kali salah.

**Uji (props off, di luar, GPS fix ≥ 8 satelit):** log 50 Hz `t_ms, gps_n_cm, gps_e_cm, gps_vn_cms, gps_ve_cms, est_n_cm, est_e_cm, est_vn_cms, est_ve_cms`. Bawa quad berjalan 10 m lurus dengan kecepatan ≈ 1 m/s, berhenti 10 s, kembali.

| Yang diukur | Lulus (rekomendasi penulis) | Arti jika gagal |
|---|---|---|
| Kehalusan `est_vn/ve`: berubah setiap baris log (50 Hz), bukan bertangga 5-10 Hz | Tidak ada tangga | Tidak ada prediksi akselerometer |
| Saat berhenti: `est_v` turun ke < 10 cm/s | dalam < 0,5 s sesudah berhenti | Akselerometer tidak dipakai atau salah arah/tanda |
| Selisih `est` − `gps` posisi saat diam | rata-rata < 20 cm | Bias tidak dipelajari, atau bobot posisi terlalu kecil |
| Arah: berjalan ke utara → `est_vn` positif | tanda benar | Rotasi bumi atau tanda Y (NED/NEU) salah |

### 2. Laju dan latensi GPS

- **Laju**: ≥ 5 Hz wajib, 8-10 Hz lebih baik. *Pembanding INAV:* default 8 Hz, minimum 5 Hz (`src/main/fc/settings.yaml:1779-1785`). Ukur: hitung pesan NAV-PVT per detik di log selama 60 s.
- **Baud**: hitung waktu transfer. NAV-PVT u-blox = 92 byte payload + 8 byte header/checksum = 100 byte = 1000 bit (8N1). Di 9600 baud itu **104 ms** hanya untuk mengirim satu pesan, lebih dari periode 10 Hz. Di 115200 baud: 8,7 ms. Pakai ≥ 57600 baud dan matikan pesan NMEA yang tidak perlu.
- **Kecepatan**: pakai `velN/velE/velD` Doppler dari NAV-PVT, bukan selisih posisi. *Pembanding INAV:* `src/main/navigation/navigation_pos_estimator.c:247-250`.
- **Latensi**: sambungkan pin TIMEPULSE (PPS) modul ke GPIO ESP32 dengan interupsi. Atur laju navigasi agar epoch jatuh tepat di detik penuh (5 atau 10 Hz). Latensi = waktu byte terakhir NAV-PVT dengan `iTOW` kelipatan 1000 ms diterima − waktu tepi PPS detik itu. Lulus (rekomendasi penulis): < 100 ms rata-rata, jitter < 20 ms. INAV sendiri tidak mengompensasi latensi (lihat [bedah kode](#topik-gps-onnewgpsdata)), jadi latensi kecil penting juga di firmware Anda.
- **Δt koreksi**: jika Anda memakai waktu kedatangan untuk Δt, bulatkan ke periode nominal seperti INAV (`src/main/navigation/navigation_pos_estimator.c:155-165`), atau pakai selisih `iTOW`.

### 3. Barometer: ada, difusi, dan terlindung

- **Ada dan difusi dengan akselerometer?** Jika ALTHOLD memakai `alt_baro` langsung sebagai pengukuran untuk PID, dan laju naik dari `(alt - alt_prev)/dt`, noise turunan σ ≈ 700 cm/s untuk noise baro 10 cm pada 50 Hz (lihat [Matematika](#kenapa-quad-hanyut-empat-sumber-error-dengan-angka)). D-term PID ketinggian akan menerjemahkannya menjadi throttle yang gemetar. *Pembanding INAV:* laju naik dari akselerometer, dikoreksi turunan baro PT1 1 Hz dengan bobot 0,35 (`src/main/navigation/navigation_pos_estimator.c:318`, `src/main/navigation/navigation_pos_estimator.c:629-634`).
- **Busa**: sensor ditutup busa sel terbuka (bukan busa tertutup, bukan selotip), dan FC tidak berada langsung di aliran baling-baling. Sebagian sensor baro juga peka cahaya (catatan penulis, cek datasheet sensor Anda): pakai busa hitam.

**Uji baro (rekomendasi penulis):** log 50 Hz `t_ms, baro_alt_cm, est_alt_cm, throttle_us`.

| Uji | Cara | Lulus |
|---|---|---|
| Diam | Motor mati, di dalam ruangan tanpa kipas, 60 s | σ `baro_alt` < 10 cm, hanyut < 30 cm/menit |
| Angin | Kipas angin meja 1 m dari quad, nyalakan/matikan | lompatan rata-rata `baro_alt` < 20 cm |
| Prop wash | Quad diikat ke meja berat, props terpasang, throttle naik dari idle ke hover dalam 1 s, tahan 10 s | lompatan `baro_alt` < 30 cm, σ saat hover < 15 cm |
| Efek tanah | Hover 30 cm dan 2 m di atas tanah (manual), bandingkan selisih baro dengan pita ukur | selisih error baro antara kedua ketinggian < 30 cm |

Jika uji prop wash gagal: tambah busa, pindahkan FC, atau tutup kotak FC. Jika tetap gagal, turunkan bobot baro dan andalkan akselerometer lebih lama (INAV: 0,35 1/s).

### 4. Kompas: kalibrasi dan gangguan arus

- **Kalibrasi**: putar quad ke segala arah (bola penuh) dan hitung |B| setiap sampel sesudah kalibrasi. Lulus (rekomendasi penulis): variasi |B| < 5% dari rata-rata. Variasi lebih besar berarti kalibrasi hard/soft iron belum benar.
- **Jarak ke kabel daya**: ukur jarak kompas ke kabel baterai/ESC terdekat. Hitung B_d = 2×10⁻⁷·I_hover/r. Lulus: B_d < 2 µT (error heading < 3°). Untuk 15 A, itu r ≥ 1,5 m untuk kabel tunggal (tidak mungkin), atau r ≥ 9 cm untuk pasangan dipilin dengan jarak kawat 5 mm. Kesimpulan: **pilin** kabel daya dan pasang kompas di tiang.
- **Uji arus (props on, quad diikat, rekomendasi penulis)**: log `heading_deg, mag_x, mag_y, mag_z, current_a` 50 Hz. Naikkan throttle dari idle ke 70% dalam 5 s, tahan, turunkan. Lulus: perubahan heading < 3° dan perubahan |B| < 5% antara idle dan 70%. Gagal → pindahkan kompas, bukan menaikkan gain.
- *Pembanding INAV:* tidak ada kompensasi arus di 9.1.0 (pencarian penulis); heading dari kompas dan COG ([03](03-estimasi-sikap-imu.md#koreksi-heading-multirotor-arah-gps-cog)).

### 5. Struktur kaskade: ke sudut, bukan ke motor

Cari keluaran controller posisi Anda:

- **Benar**: `angle_setpoint_roll/pitch = f(pos_error)` lalu masuk ke PID sudut yang sama dengan mode ANGLE. *Pembanding INAV:* posisi → kecepatan → percepatan → atan(a/g) → `rcCommand` → `pidLevel` (`src/main/navigation/navigation_multicopter.c:695-699`, `src/main/navigation/navigation_multicopter.c:749-750`).
- **Salah**: `motor[i] += k * pos_error` atau PID posisi yang keluarannya langsung ditambahkan ke mixer. Ini melewati loop sudut sehingga quad dimiringkan tanpa umpan balik sudut. Kombinasi dengan GPS 5 Hz hampir pasti berayun.
- **Ada loop kecepatan?** Posisi langsung ke sudut (P-D posisi) bisa jalan, tetapi peredamannya bergantung pada turunan posisi GPS yang berisik. INAV punya loop kecepatan terpisah dengan D pada pengukuran (k_D 1,0) yang meredam seperti umpan balik percepatan.
- **Batas**: sudut maks dari navigasi (INAV 35°, `src/main/fc/settings.yaml:2838`), kecepatan maks (500 cm/s, `src/main/fc/settings.yaml:2644`), jerk (1700 cm/s³, `src/main/navigation/navigation_private.h:40`), dan anti-windup I.
- **Rotasi yaw**: percepatan diputar dari bumi ke badan dengan yaw estimasi, dengan rumus `a_maju = aN·cos ψ + aE·sin ψ`, `a_kanan = −aN·sin ψ + aE·cos ψ` (`src/main/navigation/navigation_multicopter.c:691-692`). Uji tanda: dorong quad 1 m ke timur saat menghadap utara → target roll harus ke kiri (ke barat).
- **Laju**: loop posisi 20-50 Hz, loop sudut ≥ 3 kali lebih cepat dalam konstanta waktu (INAV: τ sudut 0,33 s vs τ kecepatan efektif 1 s).

### 6. Ketinggian: hover throttle dan kompensasi miring

- Ukur hover throttle nyata Anda dari log terbang manual (rata-rata throttle saat melayang 10 s). Masukkan sebagai feedforward. Selisih > 50 µs dari nilai yang dipakai → quad melorot/naik saat ALTHOLD aktif (lihat contoh 150 µs → 60 cm).
- Pastikan throttle dikali 1/cos(miring) saat hold. *Pembanding INAV:* `src/main/fc/fc_core.c:864-883`, cos dibatasi ≥ 0,6.
- Batas percepatan target vertikal: naik 0,5 g, turun 0,8 g (`src/main/navigation/navigation_multicopter.c:85-103`).

### 7. Uji hover-drift (rekomendasi penulis)

Lakukan **sesudah** uji 1-4 lulus. Hari tenang, angin < 3 m/s, lapangan terbuka tanpa gedung dalam 30 m, GPS ≥ 10 satelit dan hAcc < 1,5 m. Log 50 Hz: `t_ms, est_n, est_e, est_alt, gps_n, gps_e, baro_alt, roll_sp, pitch_sp, roll, pitch, yaw, throttle, vibe_rms_g`.

| Uji | Cara | Yang diukur | Lulus (rekomendasi penulis) |
|---|---|---|---|
| A. Hold diam | Hover 3 m, aktifkan POSHOLD, lepas stik 120 s | Jarak horizontal dari titik aktifasi (dari `gps_n/e`, dan bila ada, dari tanda di tanah via video) | 95% waktu < 1,5 m, maks < 2,5 m. Ketinggian ±0,5 m. |
| B. Bentuk hanyut | Dari log A, plot `est_n` vs `est_e` | Bentuk jejak | Gumpalan acak di sekitar titik. **Gagal**: lingkaran/spiral berulang dengan periode 3-10 s (toilet bowl → cek heading, uji 4). |
| C. Langkah posisi | Dari POSHOLD, geser target 2 m (atau geser dengan stik lalu lepas) | Overshoot, waktu sampai < 20 cm | Overshoot < 0,5 m (≈ 25%), tenang < 10 s, tanpa ayunan > 2 siklus. INAV (model penulis): ζ ≈ 0,6, overshoot ≈ 10%. |
| D. Rem | Terbang 5 m/s, lepas stik | Jarak dari titik lepas ke titik berhenti; pantulan balik | Pantulan balik < 1 m. Pantulan besar → latensi GPS atau estimasi kecepatan tertinggal. |
| E. Yaw di tempat | POSHOLD, putar yaw 360° pelan (30 deg/s) | Jari-jari hanyut selama putaran | < 1 m. Lingkaran yang membesar selama yaw → heading/kompas (error berubah dengan arah). |
| F. Throttle step di ALTHOLD | ALTHOLD, naik 2 m dengan stik, lepas | Overshoot ketinggian, error tunak | Overshoot < 50 cm, tunak ±30 cm. Naik/turun pelan sendiri → bias Z dari getaran (cek `vibe_rms_g`, INAV mulai menurunkan bobot acc di 1 g, `src/main/navigation/navigation_pos_estimator.c:368`). |

Jika A gagal tetapi B menunjukkan gumpalan acak: perbaiki estimasi (uji 1-3). Jika B menunjukkan lingkaran: perbaiki heading (uji 4) sebelum menyentuh gain. Jika C berayun pelan (periode 3-6 s) tanpa lingkaran: loop sudut terlalu lambat dibanding loop kecepatan, atau delay GPS terlalu besar; turunkan gain kecepatan atau perbaiki estimasi, bukan menaikkan P posisi.
