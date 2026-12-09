# 02 - Filter gyro dan D-term: LPF, notch, dynamic notch/FFT, RPM, Kalman, adaptive

Bab ini membedah semua yang terjadi pada sinyal gyro antara "angka deg/s keluar dari driver" ([bab 01](01-sensor-gyro-acc.md)) dan "angka dipakai PID" ([bab 04](04-pid.md)): filter *anti-aliasing*, LPF utama, *dynamic notch* berbasis FFT, filter RPM, filter Kalman, filter adaptif, dan LPF khusus D-term. Untuk setiap filter dijelaskan kenapa ia ada, rumusnya persis seperti di kode, nilai default-nya dalam Hz, dan berapa *phase delay* (keterlambatan fase) yang ia bayar.

Posisi filter di dalam satu iterasi loop sudah ditetapkan di [urutan kanonik bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi): langkah 2 (PT1 anti-aliasing di task GYRO, 4000 Hz) dan langkah 4 (`gyroFilter()` di task PID, 2000 Hz). Bab ini tidak mengulang urutan itu, tetapi membedah isi kedua langkah tersebut. Pergeseran cutoff PT1 akibat *jitter* Δt sudah diturunkan di [bab 00](00-gambaran-besar.md#jitter-juga-menggeser-cutoff-filter) dan tidak diulang di sini.

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69). Hanya jalur multirotor (quad X) yang dibahas.

Bab ini paling penting untuk kasus quad ESP32 yang tidak stabil. Getaran dan filter yang salah adalah tersangka utama, dan bagian [Yang dicek di firmware Anda](#yang-dicek-di-firmware-anda) berisi langkah ukur yang konkret.

## Konsep

### Kenapa getaran merusak kestabilan

Gyro tidak bisa membedakan "quad berputar karena angin" dari "frame bergetar karena motor". Keduanya sama-sama rotasi. Tugas filter adalah membuang bagian kedua tanpa terlalu memperlambat bagian pertama. Empat mekanisme membuat getaran berbahaya, dan semuanya bisa dihitung.

**1. Frekuensi noise motor jauh di atas frekuensi kontrol, tetapi tidak cukup jauh.** Sumber getaran terbesar adalah ketidakseimbangan rotor (motor dan propeller). Frekuensinya sama dengan putaran motor:

$$f_\text{motor} = \frac{\text{RPM}}{60}\ \text{Hz}$$

Perkiraan berikut dihitung dari KV × tegangan, dengan asumsi putaran berbeban ≈ 75-80% dari putaran tanpa beban. Ini **perkiraan penulis**, bukan angka dari kode INAV:

| Kelas quad | Motor dan baterai | RPM hover (perkiraan) | f motor saat hover | RPM throttle penuh (perkiraan) | f motor throttle penuh |
|---|---|---|---|---|---|
| 5 inch freestyle | 2306 2400KV, 4S (16,8 V) | 11 000-14 000 RPM | 180-230 Hz | ≈ 30 000 RPM | ≈ 500 Hz |
| 250-class (prop 5 inch) | 2204/2205 2300KV, 3S (12,6 V) | 9 000-12 000 RPM | 150-200 Hz | ≈ 22 000 RPM | ≈ 370 Hz |
| 7 inch long range | 2806.5 1300KV, 6S | 6 000-8 000 RPM | 100-130 Hz | ≈ 25 000 RPM | ≈ 420 Hz |

Selain frekuensi dasar ada harmonik ke-2 dan ke-3 (2× dan 3× f motor), dan *blade-pass frequency* (frekuensi lintasan bilah, yaitu jumlah bilah × f motor: 3 × 200 = 600 Hz untuk prop tiga bilah saat hover). Frame juga punya resonansi mekanis sendiri. INAV sendiri mengasumsikan rentang serupa: deskripsi setting `dynamic_gyro_notch_min_hz` menyebut 150 Hz untuk 5 inch, 100 Hz untuk 7 inch, dan 60-70 Hz untuk 10 inch (`src/main/fc/settings.yaml:301`).

Bandingkan dengan sinyal yang memang ingin dikendalikan: input pilot, angin, dan gerakan quad sendiri sebagian besar di bawah ≈ 20-30 Hz. *Bandwidth* loop rate (frekuensi tertinggi di mana loop masih mengikuti perintah) quad kecil yang ditala baik biasanya di kisaran puluhan Hz. Angka bandwidth ini **perkiraan umum**, INAV tidak menghitungnya. Jadi noise motor hanya terpisah ≈ 3 oktaf (faktor 8) dari sinyal kontrol. Filter yang memisahkan keduanya pasti punya efek samping di frekuensi kontrol (mekanisme 4).

**2. Suku D memperkuat frekuensi tinggi sebanding dengan frekuensinya.** Suku D (*derivative*, turunan) menghitung laju perubahan gyro. Turunan sinus berfrekuensi f dan amplitudo A adalah 2πf·A. Jadi penguatannya naik lurus dengan frekuensi. Dalam bentuk diskret di INAV (selisih dua sampel dibagi Δt, `src/main/flight/pid.c:781-786`), penguatan selisih-per-Δt pada laju 2000 Hz (Δt = 500 µs) adalah 2·sin(πf/2000)/0,0005 per detik:

| Frekuensi | Penguatan turunan diskret (1/s) | Relatif terhadap 5 Hz |
|---|---|---|
| 5 Hz (gerak quad) | 31,4 | 1× |
| 30 Hz | 188 | 6× |
| 200 Hz (motor hover 5 inch) | 1 236 | 39× |
| 500 Hz (motor throttle penuh) | 2 828 | 90× |

Contoh angka (asumsi amplitudo noise, bukan data terbang): gyro mentah membawa noise motor 50 deg/s amplitudo di 200 Hz, dan quad sedang berosilasi pelan 50 deg/s di 5 Hz. Turunan osilasi 5 Hz = 2π·5·50 = 1 571 deg/s². Noise 200 Hz setelah rantai filter default tanpa notch (penguatan 0,196, lihat [Matematika](#delay-fase-rantai-default-dengan-angka)) tinggal 9,8 deg/s. Selisih per sampelnya 9,8 × 2·sin(π·200/2000) = 6,06 deg/s, setelah LPF D-term 110 Hz (penguatan 0,277 di 200 Hz) tinggal 1,68 deg/s, dibagi 0,0005 s = **3 357 deg/s²**. Jadi bahkan setelah dua LPF gyro dan satu LPF D-term, noise di D masih **dua kali** sinyal yang sebenarnya. Tanpa filter apa pun, angkanya 50 × 1 236 = 61 800 deg/s², hampir 40 kali sinyal. Itulah sebabnya D-term punya LPF sendiri, dan itulah sebabnya notch sangat berharga: notch yang tepat di 200 Hz membuat penguatan di 200 Hz praktis nol.

**3. Aliasing: noise di atas Nyquist berubah menjadi noise frekuensi rendah.** Sinyal yang disampel pada laju f_s hanya bisa merepresentasikan frekuensi sampai f_s/2 (*frekuensi Nyquist*). Komponen di atasnya "dilipat" (*aliasing*) ke frekuensi

$$f_\text{alias} = |f - k\cdot f_s|, \quad k \text{ bilangan bulat terdekat ke } f/f_s$$

Setelah dilipat, noise itu tidak bisa dibedakan lagi dari gerakan asli, dan tidak ada filter digital yang bisa membuangnya tanpa membuang sinyal juga. Contoh:

- INAV, PID 2000 Hz (Nyquist 1000 Hz): komponen 1 800 Hz di gyro yang lolos ke PID muncul sebagai |1 800 − 2 000| = 200 Hz. Karena itu INAV menyampel gyro 4000 Hz dan memasang PT1 anti-aliasing 250 Hz di laju penuh sebelum PID mengambil setiap sampel kedua (langkah 2 urutan kanonik).
- Firmware dengan loop 500 Hz (Nyquist 250 Hz): motor hover 230 Hz masih di bawah Nyquist, tetapi harmonik ke-2 di 460 Hz muncul sebagai |460 − 500| = **40 Hz**, tepat di pita kontrol. Hasilnya osilasi pelan yang tidak bisa dihilangkan dengan tuning PID.
- Loop 1000 Hz (Nyquist 500 Hz): blade-pass 3 × 230 = 690 Hz muncul di |690 − 1 000| = 310 Hz.

Satu-satunya pertahanan terhadap aliasing ada **sebelum** penyampelan: filter analog/DLPF di chip IMU, atau penyampelan berlebih (*oversampling*) lalu filter digital di laju tinggi. Di INAV, DLPF chip diset 256 Hz dengan laju internal 8 kHz (lihat [bab 01](01-sensor-gyro-acc.md#konfigurasi-chip-full-scale-dlpf-dan-laju-sampel)), lalu PT1 250 Hz berjalan di 4000 Hz.

**4. Filter membayar dengan delay, dan delay memakan margin fase.** Setiap low-pass filter menunda sinyal. Delay τ detik pada frekuensi f berarti keterlambatan fase 360·f·τ derajat. Loop umpan balik berosilasi pada frekuensi di mana total keterlambatan fase mendekati 180° dan penguatan loop masih ≥ 1. *Phase margin* adalah sisa jarak ke 180° itu. Rantai filter gyro default INAV menunda sinyal sekitar 3,8 ms di 30 Hz, yaitu ≈ 41° (rinciannya di [Matematika](#delay-fase-rantai-default-dengan-angka)). Jika cutoff LPF utama diturunkan dari 60 Hz ke 30 Hz, delay PT1 itu naik dari 2,65 ms ke 5,31 ms, dan keterlambatannya di 30 Hz naik dari 26,0° ke 43,6°. Jadi "tambah filter" bukan solusi gratis: quad menjadi lebih halus di frekuensi tinggi tetapi lebih mudah berosilasi lambat (*bounce-back*, *prop wash*).

**5. Akibat lain.** Noise yang lolos ke motor membuat motor panas dan menghabiskan rentang throttle. Jika amplitudonya cukup besar sehingga mixer menyentuh batas (0% atau 100%), sebagian koreksi hilang tidak simetris, dan noise frekuensi tinggi berubah menjadi bias rendah. Getaran juga merusak akselerometer dan estimasi sikap ([bab 03](03-estimasi-sikap-imu.md)).

### Rantai filter gyro INAV 9.1.0, urutan persis

Urutan berikut adalah urutan pemrosesan satu sampel per sumbu, dari driver sampai PID. Kolom "default" memeriksa dua hal: apakah tahap itu **di-compile** untuk target multirotor biasa (STM32 F4/F7/H7), dan apakah ia **aktif** dengan setting default.

**Di task GYRO (4000 Hz):**

0. **PT1 anti-aliasing**, cutoff `gyro_anti_aliasing_lpf_hz` = 250 Hz (`src/main/fc/settings.yaml:244`), Δt = periode gyro 250 µs (`src/main/sensors/gyro.c:272`). Diterapkan di `src/main/sensors/gyro.c:575`. Selalu di-compile, aktif karena cutoff > 0 (`src/main/sensors/gyro.c:261-266`).

**Di task PID, `gyroFilter()` (2000 Hz), per sumbu:**

1. **Filter RPM** (bank notch per motor), `src/main/sensors/gyro.c:480-482`. Di-compile hanya jika target mendefinisikan `USE_ESC_SENSOR`, karena `USE_RPM_FILTER` diturunkan darinya (`src/main/target/common_post.h:134-136`). Kebanyakan target F4/F7/H7 mendefinisikannya, misalnya `src/main/target/AIKONF4V2/target.h:124`. **Default tidak aktif**: `rpm_gyro_filter_enabled` = OFF (`src/main/fc/settings.yaml:1695`), dan juga butuh port telemetri ESC yang aktif (`src/main/fc/fc_init.c:731`). Saat tidak aktif, fungsinya `nullRpmFilterApply` (`src/main/fc/fc_init.c:730`, `src/main/flight/rpm_filter.c:137-139`).
2. **Filter LULU** (filter non-linear berbasis urutan, mirip median), `src/main/sensors/gyro.c:487`. Selalu di-compile. **Default tidak aktif**: `gyro_lulu_enabled` = OFF (`src/main/fc/settings.yaml:249`), sehingga fungsinya `nullFilterApply` (`src/main/sensors/gyro.c:280-282`).
3. **LPF utama** PT1, cutoff `gyro_main_lpf_hz` = 60 Hz (`src/main/fc/settings.yaml:260`), Δt = `looptime` 500 µs (`src/main/sensors/gyro.c:285`). Diterapkan di `src/main/sensors/gyro.c:495`. **Aktif**, karena `gyro_filter_mode` default STATIC (`src/main/fc/settings.yaml:266`) dan hanya mode OFF yang mematikannya (`src/main/sensors/gyro.c:284-288`).
   - 3a. `adaptiveFilterPush()` (`src/main/sensors/gyro.c:497-499`) hanya **mengukur** noise untuk filter adaptif. Ia tidak mengubah sinyal. Di-compile (`src/main/target/common.h:231`).
4. **Dynamic notch** (disebut juga *Matrix Filter*), tiga notch biquad per sumbu, `src/main/sensors/gyro.c:502-505`. Sampel untuk FFT diambil **di titik ini**, setelah LPF utama dan sebelum notch (`src/main/sensors/gyro.c:503`). Di-compile (`src/main/target/common.h:72`). **Aktif**: `dynamic_gyro_notch_enabled` = ON (`src/main/fc/settings.yaml:289`).
5. **Secondary dynamic notch**, satu notch per sumbu, `src/main/sensors/gyro.c:512`. Di-compile, tetapi **default tidak aktif**: ia hanya aktif jika `dynamic_gyro_notch_mode` bukan 2D (`src/main/flight/secondary_dynamic_gyro_notch.c:44`), dan default-nya 2D (`src/main/fc/settings.yaml:309`).
6. **Filter Kalman**, `src/main/sensors/gyro.c:516-520`. Di-compile (`src/main/target/common.h:73`). **Aktif**: `setpoint_kalman_enabled` = ON (`src/main/fc/settings.yaml:328`).
7. Hasil ditulis ke `gyro.gyroADCf[axis]` (`src/main/sensors/gyro.c:522`), lalu PID membacanya (`src/main/flight/pid.c:1245`). *Smith predictor* (`src/main/flight/pid.c:1272`) mati secara default karena `smith_predictor_delay` = 0 ms (`src/main/fc/settings.yaml:2346`, syarat aktif `delay > 0.1f` di `src/main/flight/smith_predictor.c:57`).

Pengecualian kompilasi: `USE_DYNAMIC_FILTERS` di-undef hanya untuk SITL dan unit test (`src/main/target/common_post.h:144-148`), `USE_GYRO_KALMAN` dan `USE_ADAPTIVE_FILTER` hanya di target SITL (`src/main/target/SITL/target.h:85`, `src/main/target/SITL/target.h:105`). Di hardware nyata semuanya ada.

**Jadi rantai efektif quad default adalah: PT1 250 Hz (4 kHz) → PT1 60 Hz → 3 notch dinamis (Q 1,2) → Kalman.** Filter RPM, LULU, notch sekunder, filter adaptif, dan dynamic LPF semuanya ada di kode tetapi mati.

```mermaid
flowchart LR
    subgraph G["Task GYRO 4000 Hz"]
        R["gyro deg/s<br/>(bab 01)"] --> AA["PT1 anti-aliasing<br/>250 Hz"]
    end
    AA -->|"gyroADCf (ambil tiap sampel ke-2)"| RPM
    subgraph P["gyroFilter(), task PID 2000 Hz"]
        RPM["RPM notch<br/>(OFF)"] --> LULU["LULU<br/>(OFF)"] --> LPF["PT1 utama<br/>60 Hz"]
        LPF --> FFT["FFT 64 titik<br/>(analisis)"]
        LPF --> DN["3 notch dinamis<br/>Q 1,2"] --> DN2["notch sekunder<br/>(OFF, mode 2D)"] --> K["Kalman<br/>q 100"]
        FFT -.->|"frekuensi puncak"| DN
    end
    K --> PID["PID: P pakai gyro<br/>D pakai selisih gyro<br/>-> LPF D-term 110 Hz"]
```

### Rantai D-term

Suku D di INAV memakai **gyro yang sudah difilter**, dan memakai **pengukuran, bukan error** (*derivative on measurement*). Selisihnya `previousRateGyro - gyroRate` (`src/main/flight/pid.c:781`), bukan selisih error. Akibatnya perubahan mendadak setpoint (stik disentak) tidak menghasilkan lonjakan D (*derivative kick*). Selisih ini lalu melewati LPF D-term (`src/main/flight/pid.c:783`), dikalikan kD/Δt dan faktor *D-boost* (`src/main/flight/pid.c:786`). Skala kD dibahas di [bab 04](04-pid.md).

Cutoff `dterm_lpf_hz` = 110 Hz (`src/main/fc/settings.yaml:2029`), tipe `dterm_lpf_type` = PT2 (`src/main/fc/settings.yaml:2034`).

**Temuan: tipe LPF D-term yang dipilih tidak berpengaruh, hasilnya selalu biquad.** `initFilter()` dan `assignFilterApplyFn()` di `src/main/common/filter.c` memakai rantai `if ... } if ... } if ... } if (LULU) {...} else {biquad}`, bukan `else if`. `else` terakhir hanya terikat pada `if (FILTER_LULU)`. Jadi untuk PT1, PT2, atau PT3, filter yang benar diinisialisasi dulu, lalu ditimpa oleh `biquadFilterInitLPF()` pada union `filter_t` yang sama, dan fungsi apply ditimpa menjadi `biquadFilterApply` (dikutip di [Bedah kode](#temuan-initfilter-selalu-jatuh-ke-biquad)). Dengan default 9.1.0, LPF D-term sebenarnya adalah **biquad Butterworth orde 2 pada 110 Hz (Q = 0,7071)**, bukan PT2. Hanya tipe LULU yang berjalan sesuai namanya. LPF gyro tidak terkena, karena gyro memakai `initGyroFilter()` sendiri yang selalu PT1 (`src/main/sensors/gyro.c:258-267`).

Filter lain di jalur PID yang **tidak** memfilter sinyal D itu sendiri:
- `dBoostGyroLpf`, biquad LPF `d_boost_gyro_delta_lpf_hz` = 80 Hz (`src/main/fc/settings.yaml:2298`, init di `src/main/flight/pid.c:345`). Ia hanya menghaluskan percepatan gyro untuk menghitung faktor D-boost (`src/main/flight/pid.c:749-750`), lalu faktornya dihaluskan PT1 7 Hz (`src/main/flight/pid.c:153`, `src/main/flight/pid.c:761`).
- Bank RPM untuk D-term: field `dterm_filter_enabled` ada di struct (`src/main/flight/rpm_filter.h:32`), tetapi tidak punya entri di `settings.yaml`, tidak di-reset di template (`src/main/flight/rpm_filter.c:51-55`), dan tidak ada kode yang memakainya selain syarat di `src/main/fc/fc_init.c:731`. Di 9.1.0 tidak ada filter RPM untuk D-term.

### Dynamic notch dan FFT

LPF memotong semua yang di atas cutoff, termasuk sebagian sinyal kontrol. *Notch filter* (filter takik) hanya memotong pita sempit di sekitar satu frekuensi pusat, sehingga delay di frekuensi rendah jauh lebih kecil. Masalahnya, frekuensi motor berubah dengan throttle. *Dynamic notch* menyelesaikannya: INAV terus-menerus menjalankan FFT (*Fast Fourier Transform*, algoritma yang mengubah deret waktu menjadi spektrum frekuensi) pada gyro, mencari tiga puncak noise terbesar, lalu memindahkan tiga notch ke frekuensi puncak itu.

Parameter pada looptime default 500 µs (diturunkan di [Matematika](#fft-dynamic-notch-resolusi-rentang-dan-laju-update)):
- Gyro diambil tiap iterasi PID ke-2, jadi laju sampel FFT 1000 Hz. Jendela 64 sampel = 64 ms, dengan *Hanning window*.
- Resolusi 15,625 Hz per bin. Rentang pencarian puncak 62,5-468,75 Hz.
- Satu sumbu dianalisis per 4 iterasi PID, jadi setiap sumbu diperbarui setiap 6 ms. Frekuensi terdeteksi dihaluskan PT1 25 Hz.
- Notch: biquad, Q = `dynamic_gyro_notch_q` / 100 = 1,20 (`src/main/fc/settings.yaml:295`). Notch ini lebar: pada 200 Hz, pita −3 dB-nya 136-289 Hz.

### Filter RPM

Filter RPM menaruh notch tepat di frekuensi putaran setiap motor, diambil langsung dari telemetri ESC, bukan ditebak dari spektrum. Untuk quad: 4 motor × `rpm_gyro_harmonics` (default 1, `src/main/fc/settings.yaml:1700`) notch per sumbu, Q = `rpm_gyro_q` / 100 = 5,00 (`src/main/fc/settings.yaml:1714`, `src/main/flight/rpm_filter.c:107`). Notch Q 5 jauh lebih sempit daripada notch dinamis (pada 200 Hz pita −3 dB-nya 182-219 Hz), sehingga delay di frekuensi kontrol hampir nol.

**Perbedaan dari yang diharapkan brief:** di 9.1.0 sumber RPM **bukan** DShot dua arah (*bidirectional DShot*). Tree 9.1.0 tidak punya dekoder bidirectional DShot: makro `USE_DSHOT_TELEMETRY` hanya muncul sebagai syarat di `src/main/telemetry/srxl.c:198` dan tidak didefinisikan di mana pun. Sumbernya adalah telemetri ESC lewat kabel serial terpisah (fungsi port `FUNCTION_ESCSERIAL`, 115200 baud, frame 10 byte, `src/main/sensors/esc_sensor.c:55-57`, `src/main/sensors/esc_sensor.c:217-222`). Flight controller meminta telemetri satu motor per giliran lewat bit telemetri di frame DShot (`src/main/sensors/esc_sensor.c:253-255`, `src/main/drivers/pwm_output.c:443-455`), jadi tetap butuh protokol DShot. Dengan 4 motor bergiliran, setiap motor diperbarui paling cepat sekali per empat frame telemetri.

### Filter Kalman

Kalman di INAV adalah filter **skalar per sumbu** yang adaptif. Ia memperkirakan "nilai gyro sebenarnya" x dengan model kecepatan konstan (proyeksi x += x − x_lalu), lalu mengoreksi dengan pengukuran memakai gain k = p/(p + r). Yang membuatnya adaptif:
- **r** (perkiraan noise pengukuran) dihitung ulang setiap sampel dari simpangan baku 64 sampel gyro terakhir, × 0,67 (`src/main/flight/kalman.c:76-106`).
- **q** (noise proses) = `setpoint_kalman_q` × 0,03 = 100 × 0,03 = 3 (`src/main/flight/kalman.c:38`, `src/main/fc/settings.yaml:334`), dikalikan e = |1 − setpoint/x| (`src/main/flight/kalman.c:61-67`). Setpoint diambil dari target rate PID (`src/main/flight/pid.c:1267-1269`) iterasi **sebelumnya**, karena `gyroFilter()` berjalan sebelum `pidController()` (lihat urutan kanonik langkah 4 dan 10).

Akibatnya perilakunya berubah dengan situasi. Saat stik di tengah (setpoint 0), e = 1 dan Kalman hampir transparan (k ≈ 0,6-0,8). Saat quad berputar dan gyro sudah dekat setpoint, e kecil, p mengecil, k turun, dan Kalman menyaring lebih kuat. Angkanya di [Matematika](#kalman-gain-steady-state).

### Filter adaptif dan dynamic LPF

Keduanya bukan filter tambahan. Keduanya **mengubah cutoff LPF utama** (tahap 3) saat terbang lewat `gyroUpdateDynamicLpf()` (`src/main/sensors/gyro.c:613-617`). Dipilih dengan `gyro_filter_mode` (`src/main/fc/settings.yaml:195-197`, `src/main/sensors/gyro.h:56-59`):
- **STATIC** (default): cutoff tetap 60 Hz.
- **DYNAMIC**: cutoff mengikuti throttle, 200 Hz di idle sampai 500 Hz di throttle penuh (`gyro_dyn_lpf_min_hz`/`gyro_dyn_lpf_max_hz`, `src/main/fc/settings.yaml:271`, `src/main/fc/settings.yaml:277`), dihitung di task AUX 100 Hz (`src/main/fc/fc_tasks.c:329`, `src/main/flight/pid.h:56`). Perhatikan bahwa mode ini memakai rentang yang **jauh lebih tinggi** dari 60 Hz, jadi filternya lebih ringan.
- **ADAPTIVE**: cutoff dimulai dari 60 Hz dan digeser ±1 Hz secara bertahap di rentang 50-150 Hz (`src/main/fc/settings.yaml:377`, `src/main/fc/settings.yaml:384`), berdasarkan simpangan baku noise gyro yang diukur di tahap 3a. Berjalan sebagai task 100 Hz (`src/main/fc/fc_tasks.c:451-456`).

## Matematika

### PT1: bentuk diskret dan rumus cutoff → α

Kode PT1 sudah dikutip di [bab 00](00-gambaran-besar.md#jitter-juga-menggeser-cutoff-filter) (`src/main/common/filter.c:47-64`, `src/main/common/filter.c:80-84`). Intinya:

$$RC = \frac{1}{2\pi f_c}, \qquad \alpha = \frac{\Delta t}{RC + \Delta t}, \qquad y_n = y_{n-1} + \alpha\,(x_n - y_{n-1})$$

**Dari mana rumus α.** PT1 analog adalah rangkaian RC: RC·dy/dt = x − y. Diskretisasi *backward Euler* (turunan didekati dengan (y_n − y_{n−1})/Δt, ruas kanan dievaluasi di sampel n):

$$RC\,\frac{y_n - y_{n-1}}{\Delta t} = x_n - y_n \;\Rightarrow\; y_n (RC + \Delta t) = RC\,y_{n-1} + \Delta t\,x_n \;\Rightarrow\; y_n = y_{n-1} + \frac{\Delta t}{RC+\Delta t}(x_n - y_{n-1})$$

Itu persis baris kode `filter->alpha = filter->dT / (filter->RC + filter->dT)` dan `state + alpha * (input - state)`.

**Fungsi transfer dan respons frekuensi.** Dalam domain z (z⁻¹ = tunda satu sampel), H(z) = α / (1 − (1−α) z⁻¹). Dengan ω = 2πf/f_s (rad per sampel):

$$|H| = \frac{\alpha}{\sqrt{(1-(1-\alpha)\cos\omega)^2 + ((1-\alpha)\sin\omega)^2}}, \qquad \varphi = -\arctan\frac{(1-\alpha)\sin\omega}{1-(1-\alpha)\cos\omega}$$

**Delay di frekuensi rendah** (turunan fase terhadap ω di ω → 0) adalah (1−α)/α sampel. Karena (1−α)/α = RC/Δt, delay ini = **RC detik**, tidak tergantung laju sampel. Jadi PT1 60 Hz menunda ≈ 1/(2π·60) = 2,65 ms, dan PT1 250 Hz menunda ≈ 0,64 ms.

Angka untuk dua PT1 gyro default:

| | PT1 anti-aliasing | PT1 utama |
|---|---|---|
| f_c | 250 Hz | 60 Hz |
| Δt | 250 µs (4000 Hz) | 500 µs (2000 Hz) |
| RC = 1/(2π f_c) | 0,6366 ms | 2,6526 ms |
| α = Δt/(RC+Δt) | 0,25/(0,6366+0,25) = 0,2820 | 0,5/(2,6526+0,5) = 0,1586 |
| delay frekuensi rendah | 0,64 ms | 2,65 ms |
| −3 dB nyata (dihitung numerik dari H(z)) | 213 Hz | 55 Hz |

Kolom terakhir menunjukkan efek samping backward Euler: cutoff nyata sedikit di bawah f_c yang diminta, karena Δt tidak jauh lebih kecil dari RC.

### PT2 dan PT3: koreksi cutoff per orde

PT2/PT3 adalah 2 atau 3 PT1 identik berurutan (`src/main/common/filter.c:136-141`, `src/main/common/filter.c:169-175`). n PT1 identik dengan cutoff f₁ masing-masing memberi −3 dB total di f₁·√(2^{1/n} − 1). Supaya −3 dB total jatuh di f_c, setiap tahap diberi cutoff f_c/√(2^{1/n} − 1): faktor 1,5538 untuk n = 2 dan 1,9615 untuk n = 3. Itu konstanta `orderCutoffCorrection`:

```c
// src/main/common/filter.c:114-122
float pt2FilterGain(float f_cut, float dT)
{
    const float order = 2.0f;
    const float orderCutoffCorrection = 1 / sqrtf(powf(2, 1.0f / order) - 1);
    float RC = 1 / (2 * orderCutoffCorrection * M_PIf * f_cut);
    // float RC = 1 / (2 * 1.553773974f * M_PIf * f_cut);
    // where 1.553773974 = 1 / sqrt( (2^(1 / order) - 1) ) and order is 2
    return dT / (RC + dT);
}
```

Di 9.1.0, PT2/PT3 nyata dipakai untuk filter *control derivative* (`src/main/flight/pid.c:349-353`), tetapi **tidak** untuk LPF D-term, karena temuan `initFilter()` di atas.

### Biquad: fungsi transfer, Q, dan koefisien

Biquad adalah filter IIR orde 2 (*Infinite Impulse Response*, filter dengan umpan balik dari output lama):

$$H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}$$

Koefisien INAV adalah resep klasik "Audio EQ Cookbook" (R. Bristow-Johnson), yang dibuat dari prototipe analog lewat *bilinear transform*. Dengan ω₀ = 2π f₀ / f_s dan α_q = sin ω₀ / (2Q) (di kode namanya `alpha`, berbeda dari α PT1):

| | b₀ | b₁ | b₂ | a₀ | a₁ | a₂ |
|---|---|---|---|---|---|---|
| LPF | (1 − cos ω₀)/2 | 1 − cos ω₀ | (1 − cos ω₀)/2 | 1 + α_q | −2 cos ω₀ | 1 − α_q |
| Notch | 1 | −2 cos ω₀ | 1 | 1 + α_q | −2 cos ω₀ | 1 − α_q |

Semua koefisien lalu dibagi a₀ (`src/main/common/filter.c:256-260`), sehingga a₀ = 1 di persamaan di atas. Kode memakai `sin_approx`/`cos_approx` (`src/main/common/filter.c:231-232`), pendekatan polinom yang selisihnya dari sin/cos asli jauh di bawah satu persen. Angka di bab ini memakai sin/cos asli.

**Arti Q.** Untuk LPF, Q menentukan bentuk lutut kurva. `BIQUAD_Q` = 1/√2 ≈ 0,7071 (`src/main/common/filter.h:94`) adalah Butterworth: paling datar di pita lolos tanpa puncak, −3 dB tepat di f₀. Untuk notch, Q = f₀ / lebar pita −3 dB (pada prototipe analog). Q kecil berarti takik lebar dan dangkal di sekitarnya. Q besar berarti takik sempit. Notch biquad selalu nol mutlak tepat di f₀, karena pembilangnya 1 − 2cos ω₀ z⁻¹ + z⁻² punya akar tepat di e^{±jω₀}.

**Koefisien LPF D-term default**, f₀ = 110 Hz, f_s = 2000 Hz, Q = 0,7071:
- ω₀ = 2π·110/2000 = 0,34558 rad. sin ω₀ = 0,33874, cos ω₀ = 0,94088.
- α_q = 0,33874 / (2 · 0,7071) = 0,23952. a₀ = 1,23952.
- b₀ = b₂ = (1 − 0,94088)/2 / 1,23952 = 0,023848. b₁ = 0,047695.
- a₁ = −2·0,94088 / 1,23952 = −1,518133. a₂ = (1 − 0,23952)/1,23952 = 0,613523.
- Delay frekuensi rendah Butterworth orde 2 = √2/(2π f₀) = 1,414/691,2 = **2,05 ms**.

**Q dari pasangan frekuensi.** `filterGetNotchQ(f₀, f_c)` = f₀·f_c / (f₀² − f_c²) (`src/main/common/filter.c:196-199`). Ini dari sifat notch analog: tepi bawah f₁ dan tepi atas f₂ memenuhi f₁·f₂ = f₀², sehingga lebar pita = f₀²/f₁ − f₁ dan Q = f₀/lebar pita = f₀·f₁/(f₀² − f₁²). Di 9.1.0 fungsi ini hanya dipakai notch akselerometer (`src/main/sensors/acceleration.c:703`). Tidak ada notch gyro statis.

**Batas Nyquist.** Biquad hanya dibuat jika f₀ < 1 000 000 / Δt_µs / 2 (`src/main/common/filter.c:227`). Pada looptime 500 µs batasnya 1000 Hz. Di atas itu filter menjadi *passthrough* (`src/main/common/filter.c:261-263`).

### Delay fase rantai default, dengan angka

Semua angka di bawah dihitung dari H(z) masing-masing filter, dengan koefisien persis seperti rumus kode di atas. Delay ekuivalen = −φ / (360·f).

**Contoh hitung tangan, PT1 utama di 30 Hz:** ω = 2π·30/2000 = 0,094248. 1 − α = 0,84140. sin ω = 0,094108, cos ω = 0,995562. Pembilang = 0,84140 · 0,094108 = 0,079183. Penyebut = 1 − 0,84140 · 0,995562 = 0,162334. φ = −arctan(0,079183/0,162334) = −arctan(0,48779) = **−26,0°**, setara 26,0/(360·30) = 2,41 ms.

**PT1 anti-aliasing di 30 Hz** (f_s = 4000 Hz): ω = 0,047124, 1 − α = 0,71803, pembilang 0,033824, penyebut 0,282767, φ = −arctan(0,11962) = **−6,8°**.

Fase (derajat) per tahap, pada frekuensi kontrol:

| Tahap | 10 Hz | 20 Hz | 30 Hz | 50 Hz |
|---|---|---|---|---|
| PT1 anti-aliasing 250 Hz @4 kHz | −2,3 | −4,6 | −6,8 | −11,2 |
| PT1 utama 60 Hz @2 kHz | −9,4 | −18,2 | −26,0 | −37,9 |
| 1 notch dinamis di 200 Hz, Q 1,2 | −2,3 | −4,7 | −7,0 | −12,1 |
| notch dinamis ke-2 di 300 Hz, Q 1,2 | −1,5 | −3,0 | −4,5 | −7,5 |
| notch dinamis ke-3 di 400 Hz, Q 1,2 | −1,0 | −2,1 | −3,1 | −5,2 |
| Kalman, stik di tengah (k ≈ 0,69) | −0,4 | −0,8 | −1,2 | −2,1 |
| *Pembanding:* 1 notch RPM di 200 Hz, Q 5 | −0,6 | −1,1 | −1,7 | −3,0 |
| LPF D-term biquad 110 Hz | −7,3 | −14,7 | −22,4 | −38,7 |

**Total gyro → PID (suku P)**, dengan satu notch dinamis di 200 Hz: di 30 Hz, −6,8 − 26,0 − 7,0 − 1,2 = **−41,0°**, setara **3,8 ms**. Dengan tiga notch aktif (200/300/400 Hz): −48,6°, 4,5 ms.

**Total untuk suku D:** tambah LPF D-term −22,4° dan setengah sampel dari selisih diskret (fase 1 − z⁻¹ adalah 90° − ω/2, jadi tertinggal ω/2 = 0,0471 rad = 2,7° dari turunan ideal). Di 30 Hz: −41,0 − 22,4 − 2,7 = **−66,1°**, setara 6,1 ms.

Tanpa filter lain, PT1 anti-aliasing + PT1 utama saja memberi delay 3,26 ms di 10 Hz dan 3,04 ms di 30 Hz. Itu cocok dengan jumlah RC: 0,64 + 2,65 = 3,29 ms.

**Apa yang dibeli dengan delay itu** (penguatan |H| pada frekuensi noise):

| Frekuensi | PT1 250 Hz | PT1 60 Hz | gabungan | notch 200 Hz Q 1,2 | biquad D 110 Hz |
|---|---|---|---|---|---|
| 100 Hz | 0,904 | 0,484 | 0,44 | 0,883 | 0,772 |
| 200 Hz | 0,729 | 0,269 | 0,196 (−14,2 dB) | 0 | 0,277 |
| 300 Hz | 0,580 | 0,187 | 0,108 | 0,745 | 0,117 |
| 500 Hz | 0,399 | 0,121 | 0,048 | 0,957 | 0,030 |

Perhatikan bahwa PT1 hanya turun 20 dB per dekade. Di 200 Hz, rantai LPF gyro default hanya melemahkan noise menjadi 1/5. Notch memberi nol mutlak di frekuensinya, tetapi hampir tidak berpengaruh 100 Hz di sebelahnya.

**Delay yang bukan dari filter** tidak dihitung di sini: umur sampel gyro (sampai 250 µs, karena PID mengambil sampel terakhir task GYRO), waktu hitung, dan pengiriman ke ESC ([bab 06](06-output-motor.md)).

### Gain turunan dan aliasing, rumus

Selisih diskret pada suku D: |1 − e^{−jω}|/Δt = 2·sin(ω/2)/Δt = 2·sin(πf/f_s)/Δt. Untuk f ≪ f_s ini ≈ 2πf, sama dengan turunan ideal. Pada f_s = 2000 Hz: 31,4 /s di 5 Hz, 1 236 /s di 200 Hz, 2 828 /s di 500 Hz (tabel di [Konsep](#kenapa-getaran-merusak-kestabilan)).

Aliasing: f_alias = |f − k·f_s|. Pelemahan PT1 anti-aliasing (|H| di 4000 Hz) untuk komponen yang akan terlipat saat PID mengambil setiap sampel kedua (f_s efektif 2000 Hz): 0,229 di 1000 Hz, 0,177 di 1500 Hz, 0,165 di 1900 Hz. Jadi PT1 250 Hz hanya melemahkan komponen 1 500-1 900 Hz menjadi ≈ 1/6. Perlindungan utama terhadap noise di atas 1 kHz adalah DLPF 256 Hz di chip ([bab 01](01-sensor-gyro-acc.md)).

### FFT dynamic notch: resolusi, rentang, dan laju update

Dari `gyroDataAnalyseStateInit()` (`src/main/flight/gyroanalyse.c:72-102`), dengan `targetLooptimeUs` = 500 µs dan `FFT_SAMPLING_DENOMINATOR` = 2 (`src/main/flight/gyroanalyse.c:70`):

- Laju sampel FFT = 10⁶ / 500 / 2 = **1000 Hz** (`src/main/flight/gyroanalyse.c:79`).
- Frekuensi maksimum = 1000/2 = 500 Hz (`src/main/flight/gyroanalyse.c:80`).
- `FFT_WINDOW_SIZE` = 64 (`src/main/flight/gyroanalyse.h:32`), jadi `FFT_BIN_COUNT` = 32 (`src/main/flight/gyroanalyse.c:61`). Resolusi = 500/32 = **15,625 Hz** per bin (`src/main/flight/gyroanalyse.c:81`). Jendela = 64 sampel × 1 ms = 64 ms.
- Bin awal = `dynamic_gyro_notch_min_hz` / lrintf(15,625) = 50/16 = 3 (pembagian bilangan bulat, `src/main/flight/gyroanalyse.c:83`). Pencarian puncak mulai dari bin 4 dan berakhir di bin 30 (`src/main/flight/gyroanalyse.c:189`). Rentang efektif: **4 × 15,625 = 62,5 Hz sampai 30 × 15,625 = 468,75 Hz**. Notch dinamis tidak pernah ditaruh di atas ≈ 469 Hz.
- Mesin status 4 langkah per iterasi PID, satu sumbu per putaran: setiap sumbu diperbarui setiap 4 × 3 × 500 µs = **6 ms** (`src/main/flight/gyroanalyse.c:91-92`).
- PT1 penghalus frekuensi: f_c = 25 Hz, Δt = 6 ms, RC = 6,366 ms, α = 0,006/(0,006366 + 0,006) = 0,485 (`src/main/flight/gyroanalyse.c:63`, `src/main/flight/gyroanalyse.c:98`). State PT1 dimulai dari 0, jadi puncak pertama di 200 Hz terbaca 97 Hz, lalu 147, 173, ... Butuh ≈ 5 update (30 ms) untuk masuk 5%. Ini terjadi sejak boot, jauh sebelum terbang.
- Komentar di `src/main/flight/gyroanalyse.c:56-60` masih menyebut jendela 32 dan resolusi 31,25/62,5 Hz. Itu sisa versi lama. Angka di atas mengikuti konstanta yang berlaku.

**Aliasing di dalam FFT.** Penurunan laju ke 1000 Hz dilakukan dengan mengambil satu dari dua sampel, tanpa filter tambahan (`src/main/flight/gyroanalyse.c:118-129`). Yang menjaga hanya PT1 60 Hz di depannya (penguatan 0,15 di 600 Hz). Komponen 600 Hz yang kuat akan terlihat FFT sebagai |600 − 1000| = 400 Hz, dan notch ditaruh di 400 Hz, tempat yang salah. Ini **turunan penulis dari kode**, bukan perilaku yang didokumentasikan INAV.

### RPM: dari eRPM ke Hz

ESC mengirim eRPM (*electrical RPM*) dalam satuan 100 eRPM per LSB. `computeRpm()` membaginya dengan jumlah pasangan kutub (`src/main/sensors/esc_sensor.c:148-150`, `ERPM_PER_LSB` = 100 di `src/main/sensors/esc_sensor.h:44`):

$$\text{RPM} = \frac{\text{nilai} \times 100}{\text{motor\_poles}/2}, \qquad f = \frac{\text{RPM}}{60}\ \text{Hz}$$

Contoh: nilai telemetri 1 400, `motor_poles` = 14 (default, `src/main/fc/settings.yaml:859`): RPM = 140 000 / 7 = 20 000 RPM, f = 333 Hz. Pembagian 60 ada di `src/main/flight/rpm_filter.c:192` lewat makro `HZ_TO_RPM` yang bernilai 1/60 (`src/main/flight/rpm_filter.c:45`; namanya terbalik, tetapi nilainya benar untuk RPM → Hz).

Frekuensi lalu dihaluskan PT1 150 Hz pada laju task 500 Hz (`src/main/flight/rpm_filter.c:46`, `src/main/flight/rpm_filter.c:164`, `src/main/flight/rpm_filter.h:46`): RC = 1,061 ms, α = 0,002/(0,001061 + 0,002) = 0,653. Komentar task menyebut "300Hz" (`src/main/fc/fc_tasks.c:708`), tetapi konstanta yang dipakai 500 Hz. Setiap harmonik h dibatasi ke [`rpm_gyro_min_hz`, 0,48 × 10⁶/looptime] = [100 Hz, 960 Hz] (`src/main/flight/rpm_filter.c:113`, `src/main/flight/rpm_filter.c:147-148`).

### Kalman: gain steady state

Dari `kalman_process()` (`src/main/flight/kalman.c:53-74`): p⁻ = p + q·e, k = p⁻/(p⁻ + r), p = (1 − k)·p⁻. Jika q·e dan r konstan, iterasi ini konvergen ke k tetap. Hasil iterasi numerik:

| Situasi | q·e | r = 0,67 × std (std gyro) | k steady |
|---|---|---|---|
| Stik di tengah, noise kecil | 3 × 1 = 3 | 2 (std 3 deg/s) | 0,686 |
| Stik di tengah, noise besar | 3 | 10 (std 15 deg/s) | 0,418 |
| Berputar, gyro 3% dari setpoint | 3 × 0,033 = 0,1 | 2 | 0,200 |
| Berputar cepat, std jendela besar | 0,1 | 67 (std 100 deg/s) | 0,038 |

Dengan k tetap, Kalman INAV menjadi sistem linear: x⁻ₙ = 2xₙ₋₁ − x⁻ₙ₋₁ dan xₙ = x⁻ₙ + k(uₙ − x⁻ₙ), dengan satu pole di z = 1 − 2k. Fase pada 30 Hz: −1,2° (k = 0,686), −6,3° (k = 0,3), −23,0° (k = 0,1), −48,5° (k = 0,04). Jadi Kalman hampir gratis saat hover, tetapi bisa menambah delay besar di tengah manuver. Angka ini **pendekatan linear penulis**: k sebenarnya berubah setiap sampel.

### Dynamic LPF dan filter adaptif

**Dynamic LPF** (`src/main/flight/dynamic_lpf.c:31-36`): dengan t = throttle ternormalisasi 0-1 dan expo = `gyro_dyn_lpf_curve_expo`/10 = 0,5 (`src/main/fc/settings.yaml:283`):

$$\text{kurva} = t(1-t)\cdot \text{expo} + t, \qquad f_c = (f_\text{max} - f_\text{min})\cdot \text{kurva} + f_\text{min}$$

Contoh default (200-500 Hz): t = 0,25 → kurva 0,344 → 303 Hz. t = 0,5 → kurva 0,625 → 387,5 Hz.

**Filter adaptif** (`src/main/flight/adaptive_filter.c:149-180`): setiap 10 ms, untuk setiap sumbu, simpangan baku noise (gyro setelah LPF utama, dikurangi PT1 10 Hz, artinya *high-pass* 10 Hz) dihaluskan PT1 2 Hz, dikurangi target 3,5 deg/s, dikali faktor atenuasi stik (1 jika stik di tengah, 0 pada rate maksimum), dikali dt = 0,01 s, lalu dijumlahkan ke integrator. Jika integrator > 4, cutoff turun 1 Hz. Jika < −2, cutoff naik 1 Hz. Contoh: noise 1 deg/s di atas target di tiga sumbu menambah 3 × 1 × 0,01 = 0,03 per update, jadi butuh 4/0,03 ≈ 134 update = **1,3 s per 1 Hz**. Ini adaptasi lambat untuk kondisi rata-rata, bukan pelacak frekuensi.

## Bedah kode

### Inisialisasi filter gyro

LPF gyro selalu PT1. Fungsi bantu ini tidak punya pilihan tipe:

```c
// src/main/sensors/gyro.c:258-267
static void initGyroFilter(filterApplyFnPtr *applyFn, filter_t state[], uint16_t cutoff, uint32_t looptime)
{
    *applyFn = nullFilterApply;
    if (cutoff > 0) {
        *applyFn = (filterApplyFnPtr)pt1FilterApply;
        for (int axis = 0; axis < 3; axis++) {
            pt1FilterInit(&state[axis].pt1, cutoff, US2S(looptime));
        }
    }
}
```

- Baris 260: default-nya fungsi kosong `nullFilterApply`, jadi cutoff 0 berarti filter mati.
- Baris 262-265: cutoff > 0 memasang `pt1FilterApply` dan menginisialisasi PT1 tiga sumbu dengan Δt = `looptime` dalam detik.

```c
// src/main/sensors/gyro.c:269-301
static void gyroInitFilters(void)
{
    //First gyro LPF running at full gyro frequency 8kHz
    initGyroFilter(&gyroLpfApplyFn, gyroLpfState, gyroConfig()->gyro_anti_aliasing_lpf_hz, getGyroLooptime());

    if (gyroConfig()->gyroLuluEnabled && gyroConfig()->gyroLuluSampleCount > 0) {
        gyroLuluApplyFn = (filterApplyFnPtr)luluFilterApply;

        for (int axis = 0; axis < 3; axis++) {
            luluFilterInit(&gyroLuluState[axis].lulu, gyroConfig()->gyroLuluSampleCount);
        }
    } else {
        gyroLuluApplyFn = nullFilterApply;
    }

    if (gyroConfig()->gyroFilterMode != GYRO_FILTER_MODE_OFF) {
        initGyroFilter(&gyroLpf2ApplyFn, gyroLpf2State, gyroConfig()->gyro_main_lpf_hz, getLooptime());
    } else {
        gyroLpf2ApplyFn = nullFilterApply;
    }

#ifdef USE_ADAPTIVE_FILTER
    if (gyroConfig()->gyroFilterMode == GYRO_FILTER_MODE_ADAPTIVE) {
        adaptiveFilterSetDefaultFrequency(gyroConfig()->gyro_main_lpf_hz, gyroConfig()->adaptiveFilterMinHz, gyroConfig()->adaptiveFilterMaxHz);
    }
#endif

#ifdef USE_GYRO_KALMAN
    if (gyroConfig()->kalmanEnabled) {
        gyroKalmanInitialize(gyroConfig()->kalman_q);
    }
#endif
}
```

- Baris 272: PT1 anti-aliasing memakai `getGyroLooptime()` (periode gyro aktual dari driver, 250 µs). Komentar "8kHz" sudah usang, laju sebenarnya 4 kHz ([bab 00](00-gambaran-besar.md#laju-gyro-vs-laju-pid-dan-dari-mana-looptime-berasal)).
- Baris 274-282: LULU hanya dipasang jika diaktifkan dan jumlah sampel > 0.
- Baris 284-288: LPF utama memakai `getLooptime()` (500 µs). Hanya mode OFF yang mematikannya. Mode DYNAMIC dan ADAPTIVE memakai PT1 yang sama, cutoff-nya diubah belakangan.
- Baris 290-294: mode ADAPTIVE mencatat cutoff awal, min, dan max.
- Baris 296-300: Kalman diinisialisasi dengan `kalman_q`.

Dynamic notch dan FFT diinisialisasi setelahnya, di akhir `gyroInit()`, keduanya dengan `getLooptime()`:

```c
// src/main/sensors/gyro.c:338-349
#ifdef USE_DYNAMIC_FILTERS
    // Dynamic notch running at PID frequency
    dynamicGyroNotchFiltersInit(&dynamicGyroNotchState);

    secondaryDynamicGyroNotchFiltersInit(&secondaryDynamicGyroNotchState);

    gyroDataAnalyseStateInit(
        &gyroAnalyseState,
        gyroConfig()->dynamicGyroNotchMinHz,
        getLooptime()
    );
#endif
```

### `gyroFilter()`: rantai per sumbu

Fungsinya 76 baris, jadi dikutip dalam dua bagian. Loop `for` per sumbu dibuka di baris 477 dan ditutup di baris 523.

```c
// src/main/sensors/gyro.c:477-495
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        float gyroADCf = gyro.gyroADCf[axis];

#ifdef USE_RPM_FILTER
        gyroADCf = rpmFilterGyroApply(axis, gyroADCf);
#endif

        // LULU gyro filter
        DEBUG_SET(DEBUG_LULU, axis, gyroADCf); //Pre LULU debug
        float preLulu = gyroADCf;
        gyroADCf = gyroLuluApplyFn((filter_t *) &gyroLuluState[axis], gyroADCf);
        DEBUG_SET(DEBUG_LULU, axis + 3, gyroADCf); //Post LULU debug

        if (axis == ROLL) {
            DEBUG_SET(DEBUG_LULU, 6, gyroADCf - preLulu); //LULU delta debug
        }

        // Gyro Main LPF
        gyroADCf = gyroLpf2ApplyFn((filter_t *) &gyroLpf2State[axis], gyroADCf);
```

- Baris 478: input adalah `gyro.gyroADCf[axis]`, yaitu sampel terakhir yang sudah melewati PT1 anti-aliasing di task GYRO (`src/main/sensors/gyro.c:575`).
- Baris 480-482: filter RPM pertama, jika di-compile.
- Baris 485-492: LULU, dengan nilai debug sebelum dan sesudah.
- Baris 495: LPF utama.

```c
// src/main/sensors/gyro.c:497-522
#ifdef USE_ADAPTIVE_FILTER
        adaptiveFilterPush(axis, gyroADCf);
#endif

#ifdef USE_DYNAMIC_FILTERS
        if (dynamicGyroNotchState.enabled) {
            gyroDataAnalysePush(&gyroAnalyseState, axis, gyroADCf);
            gyroADCf = dynamicGyroNotchFiltersApply(&dynamicGyroNotchState, axis, gyroADCf);
        }

        /**
         * Secondary dynamic notch filter.
         * In some cases, noise amplitude is high enough not to be filtered by the primary filter.
         * This happens on the first frequency with the biggest aplitude
         */
        gyroADCf = secondaryDynamicGyroNotchFiltersApply(&secondaryDynamicGyroNotchState, axis, gyroADCf);

#endif

#ifdef USE_GYRO_KALMAN
        if (gyroConfig()->kalmanEnabled) {
            gyroADCf = gyroKalmanUpdate(axis, gyroADCf);
        }
#endif

        gyro.gyroADCf[axis] = gyroADCf;
```

- Baris 498: filter adaptif hanya mencatat sampel.
- Baris 502-505: jika notch dinamis aktif, sampel didorong ke FFT **sebelum** notch (baris 503), lalu tiga notch diterapkan (baris 504). FFT melihat sinyal setelah LPF tetapi sebelum notch, sehingga ia terus melihat puncak yang sedang ditakik. Kalau tidak, puncak akan hilang dari spektrum dan notch akan pindah.
- Baris 512: notch sekunder selalu dipanggil. Saat tidak aktif, function pointer-nya `nullFilterApply` (`src/main/flight/secondary_dynamic_gyro_notch.c:39-41`).
- Baris 516-520: Kalman terakhir.
- Baris 522: hasil ditulis balik ke array yang sama. Setelah baris ini, `gyro.gyroADCf[]` berisi gyro terfilter untuk IMU dan PID.

Setelah ketiga sumbu, analisis FFT maju satu langkah dan notch diperbarui jika ada hasil baru:

```c
// src/main/sensors/gyro.c:525-544
#ifdef USE_DYNAMIC_FILTERS
    if (dynamicGyroNotchState.enabled) {
        gyroDataAnalyse(&gyroAnalyseState);

        if (gyroAnalyseState.filterUpdateExecute) {
            dynamicGyroNotchFiltersUpdate(
                &dynamicGyroNotchState,
                gyroAnalyseState.filterUpdateAxis,
                gyroAnalyseState.centerFrequency[gyroAnalyseState.filterUpdateAxis]
            );

            secondaryDynamicGyroNotchFiltersUpdate(
                &secondaryDynamicGyroNotchState,
                gyroAnalyseState.filterUpdateAxis,
                gyroAnalyseState.centerFrequency[gyroAnalyseState.filterUpdateAxis]
            );

        }
    }
#endif
```

- Baris 527: satu langkah mesin status FFT per iterasi PID.
- Baris 529-541: jika langkah terakhir selesai, notch utama (tiga frekuensi) dan notch sekunder (hanya frekuensi pertama) sumbu itu diperbarui.

### Biquad: inisialisasi dan dua bentuk apply

Bagian dalam `biquadFilterInit()`, setelah pengecekan Nyquist di baris 227:

```c
// src/main/common/filter.c:228-260
        // setup variables
        const float sampleRate = 1.0f / ((float)samplingIntervalUs * 0.000001f);
        const float omega = 2.0f * M_PIf * ((float)filterFreq) / sampleRate;
        const float sn = sin_approx(omega);
        const float cs = cos_approx(omega);
        const float alpha = sn / (2 * Q);

        float b0, b1, b2;
        switch (filterType) {
            case FILTER_LPF:
                b0 = (1 - cs) / 2;
                b1 = 1 - cs;
                b2 = (1 - cs) / 2;
                break;
            case FILTER_NOTCH:
                b0 = 1;
                b1 = -2 * cs;
                b2 = 1;
                break;
            default:
                biquadFilterSetupPassthrough(filter);
                return;
        }
        const float a0 =  1 + alpha;
        const float a1 = -2 * cs;
        const float a2 =  1 - alpha;

        // precompute the coefficients
        filter->b0 = b0 / a0;
        filter->b1 = b1 / a0;
        filter->b2 = b2 / a0;
        filter->a1 = a1 / a0;
        filter->a2 = a2 / a0;
```

- Baris 229-233: f_s, ω₀, sin, cos, dan α_q = sin ω₀/(2Q).
- Baris 237-246: pembilang LPF dan notch sesuai tabel di Matematika.
- Baris 251-260: penyebut, lalu semua koefisien dinormalisasi dengan a₀. Perhatikan `a1` disimpan dengan tanda aslinya (−2cos ω₀/a₀). Rumus apply menguranginya.

```c
// src/main/common/filter.c:270-293
FAST_CODE float biquadFilterApplyDF1(biquadFilter_t *filter, float input)
{
    /* compute result */
    const float result = filter->b0 * input + filter->b1 * filter->x1 + filter->b2 * filter->x2 - filter->a1 * filter->y1 - filter->a2 * filter->y2;

    /* shift x1 to x2, input to x1 */
    filter->x2 = filter->x1;
    filter->x1 = input;

    /* shift y1 to y2, result to y1 */
    filter->y2 = filter->y1;
    filter->y1 = result;

    return result;
}

// Computes a biquad_t filter on a sample
float FAST_CODE NOINLINE biquadFilterApply(biquadFilter_t *filter, float input)
{
    const float result = filter->b0 * input + filter->x1;
    filter->x1 = filter->b1 * input - filter->a1 * result + filter->x2;
    filter->x2 = filter->b2 * input - filter->a2 * result;
    return result;
}
```

- `biquadFilterApplyDF1` (*Direct Form I*): menyimpan dua input lama (x1, x2) dan dua output lama (y1, y2). Rumus baris 273 adalah persamaan beda langsung yₙ = b₀xₙ + b₁xₙ₋₁ + b₂xₙ₋₂ − a₁yₙ₋₁ − a₂yₙ₋₂.
- `biquadFilterApply` (*Direct Form II transposed*): hanya dua variabel state, yang berisi campuran input dan output. Lebih hemat, tetapi state-nya bergantung pada koefisien.

**Kenapa notch dinamis dan RPM memakai DF1.** Notch tersebut koefisiennya diganti saat terbang. Di DF1, state adalah sampel input dan output asli, jadi tetap bermakna setelah koefisien diganti. Di DF2T, state dihitung dengan koefisien lama, sehingga penggantian koefisien bisa memicu lonjakan (*transient*). `biquadFilterUpdate()` sengaja menyimpan dan mengembalikan x1, x2, y1, y2 di sekitar inisialisasi ulang:

```c
// src/main/common/filter.c:302-317
FAST_CODE void biquadFilterUpdate(biquadFilter_t *filter, float filterFreq, uint32_t refreshRate, float Q, biquadFilterType_e filterType)
{
    // backup state
    float x1 = filter->x1;
    float x2 = filter->x2;
    float y1 = filter->y1;
    float y2 = filter->y2;

    biquadFilterInit(filter, filterFreq, refreshRate, Q, filterType);

    // restore state
    filter->x1 = x1;
    filter->x2 = x2;
    filter->y1 = y1;
    filter->y2 = y2;
}
```

Notch dinamis memasang `biquadFilterApplyDF1` (`src/main/flight/dynamic_gyro_notch.c:55`), begitu juga RPM (`src/main/flight/rpm_filter.c:95`) dan notch sekunder (`src/main/flight/secondary_dynamic_gyro_notch.c:52`). LPF D-term yang koefisiennya tetap memakai `biquadFilterApply` (DF2T).

### Temuan: `initFilter()` selalu jatuh ke biquad

```c
// src/main/common/filter.c:319-335
void initFilter(const uint8_t filterType, filter_t *filter, const float cutoffFrequency, const uint32_t refreshRate) {
    const float dT = US2S(refreshRate);

    if (cutoffFrequency) {
        if (filterType == FILTER_PT1) {
            pt1FilterInit(&filter->pt1, cutoffFrequency, dT);
        } if (filterType == FILTER_PT2) {
            pt2FilterInit(&filter->pt2, pt2FilterGain(cutoffFrequency, dT));
        } if (filterType == FILTER_PT3) {
            pt3FilterInit(&filter->pt3, pt3FilterGain(cutoffFrequency, dT));
        } if (filterType == FILTER_LULU) {
            luluFilterInit(&filter->lulu, cutoffFrequency);
        } else {
            biquadFilterInitLPF(&filter->biquad, cutoffFrequency, refreshRate);
        }
    }
}
```

- Baris 323, 325, 327, 329: empat `if` terpisah, bukan `else if`.
- Baris 331-333: `else` hanya milik `if (filterType == FILTER_LULU)`. Untuk PT1, PT2, dan PT3, setelah inisialisasi yang benar, `biquadFilterInitLPF()` tetap dijalankan dan menimpa union `filter_t` yang sama.

```c
// src/main/common/filter.c:337-352
void assignFilterApplyFn(uint8_t filterType, float cutoffFrequency, filterApplyFnPtr *applyFn) {
    *applyFn = nullFilterApply;
    if (cutoffFrequency) {
        if (filterType == FILTER_PT1) {
            *applyFn = (filterApplyFnPtr) pt1FilterApply;
        } if (filterType == FILTER_PT2) {
            *applyFn = (filterApplyFnPtr) pt2FilterApply;
        } if (filterType == FILTER_PT3) {
            *applyFn = (filterApplyFnPtr) pt3FilterApply;
        } if (filterType == FILTER_LULU) {
            *applyFn = (filterApplyFnPtr) luluFilterApply;
        } else {
            *applyFn = (filterApplyFnPtr) biquadFilterApply;
        }
    }
}
```

Pola yang sama: untuk semua tipe selain LULU, `*applyFn` akhirnya `biquadFilterApply`. Pemanggil kedua fungsi ini hanya LPF D-term:

```c
// src/main/flight/pid.c:331-333
    for (int axis = 0; axis < 3; ++ axis) {
        initFilter(pidProfile()->dterm_lpf_type, &pidState[axis].dtermLpfState, pidProfile()->dterm_lpf_hz, refreshRate);
    }
```

dan `assignFilterApplyFn(pidProfile()->dterm_lpf_type, ...)` di `src/main/flight/pid.c:1406`. Jadi dengan default `dterm_lpf_type` = PT2, D-term difilter biquad 110 Hz Q 0,7071. Biquad ini konsisten (init dan apply sama-sama biquad), jadi tidak ada crash atau nilai sampah, hanya tipe yang berbeda dari setting. Perbedaan praktisnya kecil: PT2 110 Hz punya delay frekuensi rendah 2·RC = 2/(2π·1,5538·110) = 1,86 ms, biquad Butterworth 2,05 ms. Tetapi siapa pun yang membaca setting akan salah mengira jenis filternya, dan setting PT1 (delay 1,45 ms) juga diam-diam menjadi biquad.

### Suku D

```c
// src/main/flight/pid.c:774-789
static float FAST_CODE dTermProcess(pidState_t *pidState, float currentRateTarget, float dT, float dT_inv) {
    // Calculate new D-term
    float newDTerm = 0;
    if (pidState->kD == 0) {
        // optimisation for when D is zero, often used by YAW axis
        newDTerm = 0;
    } else {
        float delta = pidState->previousRateGyro - pidState->gyroRate;

        delta = dTermLpfFilterApplyFn((filter_t *) &pidState->dtermLpfState, delta);

        // Calculate derivative
        newDTerm =  delta * (pidState->kD * dT_inv) * applyDBoost(pidState, currentRateTarget, dT, dT_inv);
    }
    return(newDTerm);
}
```

- Baris 777-779: jika kD = 0, D tidak dihitung, dan LPF-nya juga tidak berjalan.
- Baris 781: selisih **pengukuran**, gyro lama dikurangi gyro baru. Tandanya negatif dari turunan gyro, sehingga D melawan percepatan rotasi.
- Baris 783: LPF D-term diterapkan pada selisih, sebelum dibagi Δt. Karena filternya linear, ini sama dengan memfilter turunannya.
- Baris 786: dikali kD, 1/Δt (`dT_inv`, dari Δt terukur, lihat [bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi) langkah 3), dan faktor D-boost.

`previousRateGyro` diperbarui di akhir rate controller multirotor (`src/main/flight/pid.c:966`).

### FFT: pengumpulan sampel

```c
// src/main/flight/gyroanalyse.c:114-132
void gyroDataAnalyse(gyroAnalyseState_t *state)
{
    state->filterUpdateExecute = false; //This will be changed to true only if new data is present

    static uint8_t samplingIndex = 0;

    if (samplingIndex == 0) {
        // calculate mean value of accumulated samples
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            state->downsampledGyroData[axis][state->circularBufferIdx] = state->currentSample[axis];
        }

        state->circularBufferIdx = (state->circularBufferIdx + 1) % FFT_WINDOW_SIZE;
    }

    samplingIndex = (samplingIndex + 1) % FFT_SAMPLING_DENOMINATOR;

    gyroDataAnalyseUpdate(state);
}
```

- Baris 120-127: hanya saat `samplingIndex` = 0, yaitu setiap iterasi ke-2, sampel terakhir tiap sumbu dimasukkan ke buffer melingkar 64 elemen. Komentar "mean value" tidak sesuai kode: tidak ada rata-rata, hanya pengambilan satu dari dua sampel.
- Baris 131: mesin status analisis dijalankan **setiap** iterasi, terlepas dari sampel baru.

### FFT: mencari puncak

Langkah 3 mesin status (setelah langkah 1 FFT kompleks dan langkah 2 *bit reversal*, `src/main/flight/gyroanalyse.c:165-176`) menghitung magnitudo lalu mencari puncak:

```c
// src/main/flight/gyroanalyse.c:180-213
            arm_cmplx_mag_f32(state->rfftData, state->fftData, FFT_BIN_COUNT);

            //Zero the data structure
            for (int i = 0; i < DYN_NOTCH_PEAK_COUNT; i++) {
                state->peaks[i].bin = 0;
                state->peaks[i].value = 0.0f;
            }

            // Find peaks
            for (int bin = (state->fftStartBin + 1); bin < FFT_BIN_COUNT - 1; bin++) {
                /*
                 * Peak is defined if the current bin is greater than the previous bin and the next bin
                 */
                if (
                    state->fftData[bin] > state->fftData[bin - 1] &&
                    state->fftData[bin] > state->fftData[bin + 1]
                ) {
                    /*
                     * We are only interested in N biggest peaks
                     * Check previously found peaks and update the structure if necessary
                     */
                    for (int p = 0; p < DYN_NOTCH_PEAK_COUNT; p++) {
                        if (state->fftData[bin] > state->peaks[p].value) {
                            for (int k = DYN_NOTCH_PEAK_COUNT - 1; k > p; k--) {
                                state->peaks[k] = state->peaks[k - 1];
                            }
                            state->peaks[p].bin = bin;
                            state->peaks[p].value = state->fftData[bin];
                            break;
                        }
                    }
                    bin++; // If bin is peak, next bin can't be peak => jump it
                }
            }
```

- Baris 180: magnitudo 32 bin ditulis ke `fftData`.
- Baris 189: pencarian dari `fftStartBin + 1` sampai bin 30.
- Baris 193-196: sebuah bin adalah puncak jika lebih besar dari kedua tetangganya.
- Baris 201-210: tiga puncak terbesar disimpan berurutan dari terbesar (sisipan ke array 3 elemen).
- Baris 211: bin setelah puncak dilompati.

Puncak lalu diurutkan menurut bin (`src/main/flight/gyroanalyse.c:215-226`), sehingga notch 0, 1, 2 berurutan dari frekuensi terendah.

### FFT: frekuensi pusat dan temuan interpolasi parabola

```c
// src/main/flight/gyroanalyse.c:236-259
            for (int i = 0; i < DYN_NOTCH_PEAK_COUNT; i++) {

                if (state->peaks[i].bin > 0) {
                    const int bin = constrain(state->peaks[i].bin, state->fftStartBin, FFT_BIN_COUNT - 1);
                    float frequency = computeParabolaMean(state, bin) * state->fftResolution;

                    state->centerFrequency[state->updateAxis][i] = pt1FilterApply(&state->detectedFrequencyFilter[state->updateAxis][i], frequency);
                } else {
                    state->centerFrequency[state->updateAxis][i] = 0.0f;
                }
            }

            /*
             * Filters will be updated inside dynamicGyroNotchFiltersUpdate()
             */
            state->filterUpdateExecute = true;
            state->filterUpdateAxis = state->updateAxis;

            //Switch to the next axis
            state->updateAxis = (state->updateAxis + 1) % XYZ_AXIS_COUNT;

            // apply hanning window to gyro samples and store result in fftData
            // hanning starts and ends with 0, could be skipped for minor speed improvement
            arm_mult_f32(state->downsampledGyroData[state->updateAxis], state->hanningWindow, state->fftData, FFT_WINDOW_SIZE);
```

- Baris 238-242: untuk setiap puncak yang ada, frekuensi = bin (setelah interpolasi) × 15,625 Hz, lalu dihaluskan PT1 25 Hz per sumbu per puncak.
- Baris 243-245: jika puncak tidak ada, frekuensi diset 0. `dynamicGyroNotchFiltersUpdate()` tidak mengubah notch untuk frekuensi 0 (`src/main/flight/dynamic_gyro_notch.c:70-73`), jadi notch tetap di posisi terakhir.
- Baris 251-252: tandai bahwa sumbu ini punya hasil baru (dipakai `gyroFilter()` baris 529).
- Baris 255-259: pindah ke sumbu berikutnya dan isi `fftData` dengan sampel sumbu itu dikali jendela Hanning, untuk diproses 4 iterasi berikutnya. Perkalian dilakukan pada buffer dalam urutan memori, bukan mulai dari sampel tertua (`circularBufferIdx` tidak dipakai di sini). Jadi sambungan "terbaru-tertua" bisa berada di tengah jendela. Ini **pengamatan penulis**: efeknya kebocoran spektrum (*spectral leakage*) tambahan, bukan pergeseran puncak.

Interpolasi parabola dimaksudkan untuk memperkirakan puncak di antara dua bin:

```c
// src/main/flight/gyroanalyse.c:138-154
static float computeParabolaMean(gyroAnalyseState_t *state, uint8_t peakBinIndex) {
    float preciseBin = peakBinIndex;

    // Height of peak bin (y1) and shoulder bins (y0, y2)
    const float y0 = state->fftData[peakBinIndex - 1];
    const float y1 = state->fftData[peakBinIndex];
    const float y2 = state->fftData[peakBinIndex - 1];

    // Estimate true peak position aka. preciseBin (fit parabola y(x) over y0, y1 and y2, solve dy/dx=0 for x)
    const float denom = 2.0f * (y0 - 2 * y1 + y2);
    if (denom != 0.0f) {
        //Cap precise bin to prevent off values if parabola is not fitted correctly
        preciseBin += constrainf((y0 - y2) / denom, -0.5f, 0.5f);
    }

    return preciseBin;
}
```

**Temuan:** baris 144 mengambil `y2` dari `peakBinIndex - 1`, sama dengan `y0` di baris 142. Seharusnya `peakBinIndex + 1`. Akibatnya `y0 - y2` selalu 0 di baris 150, koreksinya selalu 0, dan frekuensi puncak selalu tepat di tengah bin, kelipatan 15,625 Hz. Dampaknya kecil, karena notch Q 1,2 lebarnya ≈ 150 Hz, jauh lebih lebar dari kesalahan maksimum setengah bin (7,8 Hz). Dampaknya akan lebih terasa jika Q dinaikkan, misalnya ke 2,5 seperti yang dipasang EzTune (`src/main/flight/ez_tune.c:96`).

### Notch dinamis: inisialisasi dan update

```c
// src/main/flight/dynamic_gyro_notch.c:43-60
    state->dynNotchQ = gyroConfig()->dynamicGyroNotchQ / 100.0f;
    state->enabled = gyroConfig()->dynamicGyroNotchEnabled;
    state->looptime = getLooptime();

    if (state->enabled) {
        /*
         * Step 1 - init all filters even if they will not be used further down the road
         */
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            //Any initial notch Q is valid sice it will be updated immediately after
            for (int i = 0; i < DYN_NOTCH_PEAK_COUNT; i++) {
                biquadFilterInit(&state->filters[axis][i], DYNAMIC_NOTCH_DEFAULT_CENTER_HZ, state->looptime, 1.0f, FILTER_NOTCH);
                state->filtersApplyFn[axis][i] = (filterApplyFnPtr)biquadFilterApplyDF1;
            }

        }

    }
```

- Baris 43: Q = setting/100 = 1,20.
- Baris 54: sebelum hasil FFT pertama, semua notch diinisialisasi di 350 Hz (`DYNAMIC_NOTCH_DEFAULT_CENTER_HZ`, `src/main/flight/dynamic_gyro_notch.h:31`) dengan Q 1,0. Komentar baris 52 menjelaskan bahwa Q ini sementara.

```c
// src/main/flight/dynamic_gyro_notch.c:63-76
void dynamicGyroNotchFiltersUpdate(dynamicGyroNotchState_t *state, int axis, float frequency[]) {

    if (state->enabled) {
        for (int i = 0; i < DYN_NOTCH_PEAK_COUNT; i++) {

            state->frequency[axis][i] = frequency[i];

            // Filter update happens only if peak was detected
            if (frequency[i] > 0.0f) {
                biquadFilterUpdate(&state->filters[axis][i], frequency[i], state->looptime, state->dynNotchQ, FILTER_NOTCH);
            }
        }
    }
}
```

- Baris 72: notch dihitung ulang dengan `biquadFilterUpdate()`, state DF1 dipertahankan. `biquadFilterInit()` menerima frekuensi sebagai `uint16_t` (`src/main/common/filter.h:130`), jadi pecahan Hz dibuang.

Notch sekunder memakai Q `dynamic_gyro_notch_3d_q`/100 = 2,0 dan hanya aktif jika mode bukan 2D:

```c
// src/main/flight/secondary_dynamic_gyro_notch.c:43-45
    state->dynNotchQ = gyroConfig()->dynamicGyroNotch3dQ / 100.0f;
    state->enabled = gyroConfig()->dynamicGyroNotchEnabled && gyroConfig()->dynamicGyroNotchMode != DYNAMIC_NOTCH_MODE_2D;
    state->looptime = getLooptime();
```

### Filter RPM

Aktivasi saat boot, setelah semua task dibuat:

```c
// src/main/fc/fc_init.c:729-735
#ifdef USE_RPM_FILTER
    disableRpmFilters();
    if (STATE(ESC_SENSOR_ENABLED) && (rpmFilterConfig()->gyro_filter_enabled || rpmFilterConfig()->dterm_filter_enabled)) {
        rpmFiltersInit();
        setTaskEnabled(TASK_RPM_FILTER, true);
    }
#endif
```

- Baris 730: function pointer diset ke fungsi kosong dulu, jadi tanpa telemetri ESC, `rpmFilterGyroApply()` aman dan tidak melakukan apa-apa.
- Baris 731: butuh `ESC_SENSOR_ENABLED`, yang hanya diset jika port serial `FUNCTION_ESCSERIAL` berhasil dibuka (`src/main/sensors/esc_sensor.c:217-231`).

Inisialisasi bank notch:

```c
// src/main/flight/rpm_filter.c:105-135
static void rpmFilterInit(rpmFilterBank_t *filter, uint16_t q, uint8_t minHz, uint8_t harmonics)
{
    filter->q = q / 100.0f;
    filter->minHz = minHz;
    filter->harmonics = harmonics;
    /*
     * Max frequency has to be lower than Nyquist frequency for looptime
     */
    filter->maxHz = 0.48f * 1000000.0f / getLooptime();

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++)
    {
        for (int motor = 0; motor < getMotorCount(); motor++)
        {

            /*
             * Harmonics are indexed from 1 where 1 means base frequency
             * C indexes arrays from 0, so we need to shift
             */
            for (int harmonicIndex = 0; harmonicIndex < harmonics; harmonicIndex++)
            {
                biquadFilterInit(
                    &filter->filters[axis][motor][harmonicIndex],
                    filter->minHz * (harmonicIndex + 1),
                    getLooptime(),
                    filter->q,
                    FILTER_NOTCH);
            }
        }
    }
}
```

- Baris 107: Q = setting/100 = 5,00.
- Baris 113: batas atas 0,48 × laju PID = 960 Hz, sedikit di bawah Nyquist 1000 Hz.
- Baris 115-134: notch untuk setiap sumbu × motor × harmonik, awalnya di `minHz × (h+1)`.

Task 500 Hz membaca RPM setiap motor, menghaluskannya, lalu memindahkan notch:

```c
// src/main/flight/rpm_filter.c:181-196
void rpmFilterUpdateTask(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);

    uint8_t motorCount = getMotorCount();
    /*
     * For each motor, read ERPM, filter it and update motor frequency
     */
    for (uint8_t i = 0; i < motorCount; i++)
    {
        const escSensorData_t *escState = getEscTelemetry(i); //Get ESC telemetry
        const float baseFrequency = pt1FilterApply(&motorFrequencyFilter[i], escState->rpm * HZ_TO_RPM); //Filter motor frequency

        rpmGyroUpdateFn(&gyroRpmFilters, i, baseFrequency);
    }
}
```

```c
// src/main/flight/rpm_filter.c:141-158
void rpmFilterUpdate(rpmFilterBank_t *filterBank, uint8_t motor, float baseFrequency)
{
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++)
    {
        for (int harmonicIndex = 0; harmonicIndex < filterBank->harmonics; harmonicIndex++)
        {
            float harmonicFrequency = baseFrequency * (harmonicIndex + 1);
            harmonicFrequency = constrainf(harmonicFrequency, filterBank->minHz, filterBank->maxHz);

            biquadFilterUpdate(
                &filterBank->filters[axis][motor][harmonicIndex],
                harmonicFrequency,
                getLooptime(),
                filterBank->q,
                FILTER_NOTCH);
        }
    }
}
```

- Baris 147: harmonik ke-h = f dasar × (h+1).
- Baris 148: dibatasi ke [100 Hz, 960 Hz]. Saat motor diam (RPM 0), notch parkir di 100 Hz.

Penerapannya: setiap sampel gyro melewati semua notch semua motor secara berurutan (DF1):

```c
// src/main/flight/rpm_filter.c:87-103
float rpmFilterApply(rpmFilterBank_t *filterBank, uint8_t axis, float input)
{
    float output = input;

    for (uint8_t motor = 0; motor < getMotorCount(); motor++)
    {
        for (int harmonicIndex = 0; harmonicIndex < filterBank->harmonics; harmonicIndex++)
        {
            output = biquadFilterApplyDF1(
                &filterBank->filters[axis][motor][harmonicIndex],
                output
            );
        }
    }

    return output;
}
```

Untuk quad dengan 1 harmonik: 4 notch per sumbu, 12 per iterasi.

### Kalman

```c
// src/main/flight/kalman.c:35-44
static void gyroKalmanInitAxis(kalman_t *filter, uint16_t q)
{
    memset(filter, 0, sizeof(kalman_t));
    filter->q = q * 0.03f; //add multiplier to make tuning easier
    filter->r = 88.0f;      //seeding R at 88.0f
    filter->p = 30.0f;      //seeding P at 30.0f
    filter->e = 1.0f;
    filter->w = MAX_KALMAN_WINDOW_SIZE;
    filter->inverseN = 1.0f / (float)(filter->w);
}
```

- Baris 38: q = setting × 0,03.
- Baris 39-40: r dan p awal. r langsung ditimpa pada sampel pertama oleh `updateAxisVariance()`.
- Baris 42-43: jendela varians 64 sampel = 32 ms pada 2000 Hz.

```c
// src/main/flight/kalman.c:53-74
float kalman_process(kalman_t *kalmanState, float input)
{
    //project the state ahead using acceleration
    kalmanState->x += (kalmanState->x - kalmanState->lastX);

    //update last state
    kalmanState->lastX = kalmanState->x;

    if (kalmanState->lastX != 0.0f)
    {
        kalmanState->e = fabsf(1.0f - (kalmanState->setpoint / kalmanState->lastX));
    }

    //prediction update
    kalmanState->p = kalmanState->p + (kalmanState->q * kalmanState->e);

    //measurement update
    kalmanState->k = kalmanState->p / (kalmanState->p + kalmanState->r);
    kalmanState->x += kalmanState->k * (input - kalmanState->x);
    kalmanState->p = (1.0f - kalmanState->k) * kalmanState->p;
    return kalmanState->x;
}
```

- Baris 56: proyeksi dengan kecepatan konstan: x ditambah selisih x terakhir.
- Baris 59: `lastX` menyimpan nilai **hasil proyeksi**, bukan hasil koreksi. Jadi selisih di baris 56 pada iterasi berikutnya sama dengan besar koreksi terakhir (k·(u − x⁻)).
- Baris 61-64: e = |1 − setpoint/x|. Jika x = 0, e tidak diperbarui.
- Baris 67: p bertambah q·e. Saat stik di tengah (setpoint 0), e = 1.
- Baris 70-72: gain Kalman, koreksi, dan pembaruan kovarians.

```c
// src/main/flight/kalman.c:94-105
    //New mean
    kalmanState->axisMean = kalmanState->axisSumMean * kalmanState->inverseN;
    kalmanState->axisVar = kalmanState->axisSumVar * kalmanState->inverseN;

#if !defined(SITL_BUILD)
    float squirt;
    arm_sqrt_f32(kalmanState->axisVar, &squirt);
#else
    float squirt = sqrtf(kalmanState->axisVar);
#endif

    kalmanState->r = squirt * VARIANCE_SCALE;
```

- Baris 95-96: rata-rata dan varians jendela, dengan pembagi 1/64.
- Baris 98-103: di hardware yang ter-compile adalah cabang `arm_sqrt_f32` (`SITL_BUILD` tidak didefinisikan untuk target nyata). Cabang `sqrtf` hanya untuk SITL.
- Baris 105: r = 0,67 × simpangan baku (deg/s). Semakin bergejolak gyro dalam 32 ms terakhir (oleh noise **atau** gerakan asli), semakin kecil k.

### Filter adaptif

```c
// src/main/flight/adaptive_filter.c:71-87
void adaptiveFilterPush(const flight_dynamics_index_t index, const float value) {

    if (!hpfFilterInitialized) {
        //Initialize the filter
        for (flight_dynamics_index_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            pt1FilterInit(&hpfFilter[axis], gyroConfig()->adaptiveFilterHpfHz, US2S(getLooptime()));
        }
        hpfFilterInitialized = 1;
    }

    //Apply high pass filter, we are not interested in slowly changing values, only noise
    const float filteredGyro = value - pt1FilterApply(&hpfFilter[index], value);

    //Push new sample to the buffer so later we can compute RMS and other measures
    adaptiveFilterSamples[index][adaptiveFilterSampleIndex] = filteredGyro;
    adaptiveFilterSampleIndex = (adaptiveFilterSampleIndex + 1) % ADAPTIVE_FILTER_BUFFER_SIZE;
}
```

- Baris 82: high-pass = sinyal dikurangi PT1 10 Hz miliknya.
- Baris 85-86: `adaptiveFilterSampleIndex` satu untuk semua sumbu, dan dinaikkan pada setiap pemanggilan (tiga kali per iterasi PID). Jadi buffer tiap sumbu tidak berisi 64 sampel berurutan sumbu itu, melainkan campuran slot yang ditulis bergiliran. Ini **pengamatan penulis**: simpangan baku tetap mewakili noise rata-rata sumbu itu kurang lebih 64 iterasi terakhir, tetapi tidak persis 64 sampel.

```c
// src/main/flight/adaptive_filter.c:149-180
    for (flight_dynamics_index_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {

        //Copy axis samples to a temporary buffer
        float32_t tempBuffer[ADAPTIVE_FILTER_BUFFER_SIZE];

        //Copute STD from buffer using arm_std_f32
        float32_t std;
        memcpy(tempBuffer, adaptiveFilterSamples[axis], sizeof(adaptiveFilterSamples[axis]));
        arm_std_f32(tempBuffer, ADAPTIVE_FILTER_BUFFER_SIZE, &std);

        const float filteredStd = pt1FilterApply(&stdFilter[axis], std);
        const float error = filteredStd - adaptiveIntegratorTarget;
        const float adjustedError = error * axisAttenuationFactor[axis];
        const float timeAdjustedError = adjustedError * dT;

        //Put into integrator
        adaptiveFilterIntegrator += timeAdjustedError;

        combinedStd += std;
    }

    if (adaptiveFilterIntegrator > gyroConfig()->adaptiveFilterIntegratorThresholdHigh) {
        //In this case there is too much noise, we need to lower the LPF frequency
        currentLpf = constrainf(currentLpf - 1.0f, minLpf, maxLpf);
        gyroUpdateDynamicLpf(currentLpf);
        adaptiveFilterResetIntegrator();
    } else if (adaptiveFilterIntegrator < gyroConfig()->adaptiveFilterIntegratorThresholdLow) {
        //In this case there is too little noise, we can to increase the LPF frequency
        currentLpf = constrainf(currentLpf + 1.0f, minLpf, maxLpf);
        gyroUpdateDynamicLpf(currentLpf);
        adaptiveFilterResetIntegrator();
    }
```

- Baris 157: simpangan baku 64 nilai di buffer.
- Baris 160: target **ditulis tetap 3,5** di `src/main/flight/adaptive_filter.c:119`. Setting `gyro_adaptive_filter_target` (`src/main/fc/settings.yaml:370`) disalin ke struct (`src/main/sensors/gyro.c:130`) tetapi tidak dibaca di mana pun. Default-nya juga 3,5, jadi hasil default sama, tetapi mengubah setting itu tidak berpengaruh.
- Baris 170-180: langkah ±1 Hz per update, lalu integrator di-reset.

Filter adaptif juga berhenti saat throttle `rcCommand[THROTTLE]` < 1200 (satuan PWM µs, `src/main/flight/adaptive_filter.c:138-140`) dan mengembalikan cutoff awal saat disarm (`src/main/flight/adaptive_filter.c:130-135`).

### Dynamic LPF

```c
// src/main/flight/dynamic_lpf.c:31-51
static float dynLpfCutoffFreq(float throttle, uint16_t dynLpfMin, uint16_t dynLpfMax, uint8_t expo) {
    const float expof = expo / 10.0f;
    static float curve;
    curve = throttle * (1 - throttle) * expof + throttle;
    return (dynLpfMax - dynLpfMin) * curve + dynLpfMin;
}

void dynamicLpfGyroTask(void) {

    if (gyroConfig()->gyroFilterMode != GYRO_FILTER_MODE_DYNAMIC) {
        return;
    }

    const float throttleConstrained = (float) constrain(rcCommand[THROTTLE], getThrottleIdleValue(), getMaxThrottle());
    const float throttle = scaleRangef(throttleConstrained, getThrottleIdleValue(), getMaxThrottle(), 0.0f, 1.0f);
    const float cutoffFreq = dynLpfCutoffFreq(throttle, gyroConfig()->gyroDynamicLpfMinHz, gyroConfig()->gyroDynamicLpfMaxHz, gyroConfig()->gyroDynamicLpfCurveExpo);

    DEBUG_SET(DEBUG_DYNAMIC_GYRO_LPF, 0, cutoffFreq);

    gyroUpdateDynamicLpf(cutoffFreq);
}
```

- Baris 40-42: hanya berjalan di mode DYNAMIC.
- Baris 44-45: throttle dinormalisasi dari idle sampai throttle maksimum ke 0-1.
- Baris 50: cutoff baru dipasang ke PT1 utama. `pt1FilterUpdateCutoff()` menghitung ulang α dengan Δt yang tersimpan (`src/main/common/filter.c:74-78`).

## Setting terkait

Semua default dari `src/main/fc/settings.yaml` 9.1.0. Daftar lengkap ada di [`docs/Settings.md` INAV](https://github.com/iNavFlight/inav/blob/9.1.0/docs/Settings.md).

| Setting CLI | Default | Satuan | Yang diubah di kode |
|---|---|---|---|
| `looptime` | 500 µs | µs | Δt semua filter di task PID (`src/main/sensors/gyro.c:285`, `src/main/flight/pid.c:325`). Default: `src/main/fc/settings.yaml:240`. |
| `gyro_anti_aliasing_lpf_hz` | 250 Hz | Hz | PT1 di laju gyro (`src/main/sensors/gyro.c:272`). Default: `src/main/fc/settings.yaml:244`. |
| `gyro_main_lpf_hz` | 60 Hz | Hz | PT1 utama (`src/main/sensors/gyro.c:285`), juga titik awal mode ADAPTIVE (`src/main/sensors/gyro.c:292`). Default: `src/main/fc/settings.yaml:260`. |
| `gyro_filter_mode` | STATIC | enum | OFF mematikan PT1 utama (`src/main/sensors/gyro.c:284-288`). DYNAMIC dan ADAPTIVE menggeser cutoff-nya. Default: `src/main/fc/settings.yaml:266`. |
| `gyro_dyn_lpf_min_hz` / `gyro_dyn_lpf_max_hz` | 200 Hz / 500 Hz | Hz | Rentang mode DYNAMIC (`src/main/flight/dynamic_lpf.c:46`). Default: `src/main/fc/settings.yaml:271`, `src/main/fc/settings.yaml:277`. |
| `gyro_dyn_lpf_curve_expo` | 5 | tanpa satuan (dibagi 10) | Lengkung throttle → cutoff (`src/main/flight/dynamic_lpf.c:32`). Default: `src/main/fc/settings.yaml:283`. |
| `gyro_lulu_enabled` / `gyro_lulu_sample_count` | OFF / 3 sampel | bool / sampel | Filter LULU (`src/main/sensors/gyro.c:274-282`). Default: `src/main/fc/settings.yaml:249`, `src/main/fc/settings.yaml:254`. |
| `dynamic_gyro_notch_enabled` | ON | bool | Tiga notch dinamis + FFT (`src/main/flight/dynamic_gyro_notch.c:44`). Default: `src/main/fc/settings.yaml:289`. |
| `dynamic_gyro_notch_q` | 120 (= Q 1,20) | Q × 100 | Q notch dinamis (`src/main/flight/dynamic_gyro_notch.c:43`). Default: `src/main/fc/settings.yaml:295`. |
| `dynamic_gyro_notch_min_hz` | 50 Hz | Hz | Bin awal pencarian FFT, efektif 62,5 Hz (`src/main/flight/gyroanalyse.c:83`). Default: `src/main/fc/settings.yaml:302`. Deskripsi setting di baris 301 menyebut "default 150", tetapi nilai sebenarnya 50. |
| `dynamic_gyro_notch_mode` | 2D | enum | 3D mengaktifkan notch sekunder (`src/main/flight/secondary_dynamic_gyro_notch.c:44`). Default: `src/main/fc/settings.yaml:309`. |
| `dynamic_gyro_notch_3d_q` | 200 (= Q 2,00) | Q × 100 | Q notch sekunder (`src/main/flight/secondary_dynamic_gyro_notch.c:43`). Default: `src/main/fc/settings.yaml:315`. |
| `setpoint_kalman_enabled` | ON | bool | Kalman di akhir rantai (`src/main/sensors/gyro.c:517`). Default: `src/main/fc/settings.yaml:328`. |
| `setpoint_kalman_q` | 100 (q = 3) | tanpa satuan (× 0,03) | Noise proses Kalman (`src/main/flight/kalman.c:38`). Default: `src/main/fc/settings.yaml:334`. |
| `rpm_gyro_filter_enabled` | OFF | bool | Bank notch RPM (`src/main/flight/rpm_filter.c:169-178`). Default: `src/main/fc/settings.yaml:1695`. |
| `rpm_gyro_harmonics` | 1 | jumlah | Harmonik per motor (`src/main/flight/rpm_filter.c:109`). Default: `src/main/fc/settings.yaml:1700`. |
| `rpm_gyro_min_hz` | 100 Hz | Hz | Batas bawah notch RPM (`src/main/flight/rpm_filter.c:148`). Default: `src/main/fc/settings.yaml:1707`. Deskripsi di baris 1706 menyebut "default 150". |
| `rpm_gyro_q` | 500 (= Q 5,00) | Q × 100 | Q notch RPM (`src/main/flight/rpm_filter.c:107`). Default: `src/main/fc/settings.yaml:1714`. |
| `motor_poles` | 14 kutub | jumlah | eRPM → RPM (`src/main/sensors/esc_sensor.c:149`). Default: `src/main/fc/settings.yaml:859`. |
| `dterm_lpf_hz` | 110 Hz | Hz | LPF D-term (`src/main/flight/pid.c:332`). Default: `src/main/fc/settings.yaml:2029`. |
| `dterm_lpf_type` | PT2 (efektif BIQUAD) | enum | Lihat [temuan](#temuan-initfilter-selalu-jatuh-ke-biquad). Default: `src/main/fc/settings.yaml:2034`. |
| `d_boost_gyro_delta_lpf_hz` | 80 Hz | Hz | Biquad untuk percepatan gyro di D-boost, bukan untuk sinyal D (`src/main/flight/pid.c:345`). Default: `src/main/fc/settings.yaml:2298`. |
| `gyro_adaptive_filter_min_hz` / `_max_hz` | 50 Hz / 150 Hz | Hz | Rentang mode ADAPTIVE (`src/main/sensors/gyro.c:292`), dipaksa ≤ cutoff utama − 5 Hz dan ≥ cutoff utama + 5 Hz (`src/main/fc/config.c:196-202`). Default: `src/main/fc/settings.yaml:377`, `src/main/fc/settings.yaml:384`. |
| `gyro_adaptive_filter_std_lpf_hz` / `_hpf_hz` | 2 Hz / 10 Hz | Hz | PT1 simpangan baku dan high-pass (`src/main/flight/adaptive_filter.c:124`, `src/main/flight/adaptive_filter.c:76`). Default: `src/main/fc/settings.yaml:391`, `src/main/fc/settings.yaml:398`. |
| `gyro_adaptive_filter_integrator_threshold_high` / `_low` | 4 / −2 | tanpa satuan (deg/s × s) | Ambang langkah ±1 Hz (`src/main/flight/adaptive_filter.c:170-179`). Default: `src/main/fc/settings.yaml:405`, `src/main/fc/settings.yaml:412`. |
| `gyro_adaptive_filter_target` | 3,5 deg/s | deg/s | **Tidak dipakai**, target ditulis tetap di `src/main/flight/adaptive_filter.c:119`. Default: `src/main/fc/settings.yaml:370`. |
| `smith_predictor_delay` | 0 ms (mati) | ms | Smith predictor pada gyro PID (`src/main/flight/smith_predictor.c:57`). Default: `src/main/fc/settings.yaml:2346`. |
| `ez_enabled` | OFF | bool | Jika ON, EzTune menimpa cutoff, Q notch, mode notch, dan Kalman q (`src/main/flight/ez_tune.c:81-107`). Default: `src/main/fc/settings.yaml:1630`. |

## Yang dicek di firmware Anda

Urutan di bawah disusun supaya hasil satu langkah dipakai di langkah berikutnya.

1. **Rekam gyro mentah pada laju loop, motor berputar.**
   - *Apa:* tiga sumbu gyro dalam deg/s, **sebelum** filter software apa pun, setiap iterasi loop kontrol. Rekam juga gyro setelah filter di iterasi yang sama, dan Δt per iterasi dalam µs.
   - *Cara di ESP32:* simpan ke buffer RAM dulu, jangan kirim langsung lewat serial di dalam loop (`printf` di loop akan merusak timing yang sedang diukur). 2000 Hz × 6 float × 4 byte = 48 kB/s, jadi 4 s = 192 kB (perlu PSRAM, atau pakai `int16_t` mentah dari sensor: 2000 × 6 × 2 = 24 kB/s). Setelah rekaman selesai, kirim buffer lewat serial atau Wi-Fi.
   - *Skenario:* (a) **tanpa prop**, quad diikat, throttle 30%, 50%, 70%, masing-masing 3-4 s. (b) **Dengan prop**, quad diikat kuat ke meja berat atau dipegang dengan aman, throttle hover dan sedikit di atasnya. Tanpa prop memperlihatkan ketidakseimbangan motor. Dengan prop menambah ketidakseimbangan prop dan blade-pass.
   - *Pembanding INAV:* INAV memfilter pada 4000 Hz lalu 2000 Hz. `gyro.gyroRaw[]` (`src/main/sensors/gyro.c:570`) adalah titik rekam yang setara.

2. **FFT offline.** Contoh Python untuk satu sumbu (`fs` = laju loop nyata Anda dalam Hz):

   ```python
   import numpy as np
   from scipy.signal import welch
   x = np.loadtxt("gyro_roll.txt")          # deg/s, satu sampel per iterasi
   fs = 2000.0                              # laju loop terukur, Hz
   f, pxx = welch(x - x.mean(), fs=fs, window="hann", nperseg=1024)
   amp = np.sqrt(pxx * 2 * fs / 1024 * 1.5) # perkiraan amplitudo deg/s per bin
   for i in np.argsort(pxx)[-5:][::-1]:
       print(f"{f[i]:7.1f} Hz  {amp[i]:6.2f} deg/s")
   ```

   Dengan `nperseg` = 1024 pada 2000 Hz, resolusi = 2000/1024 = 1,95 Hz per bin, 64 kali lebih halus dari FFT onboard INAV (15,625 Hz). Hanya `numpy`: `np.fft.rfft(x * np.hanning(len(x)))` lalu `np.fft.rfftfreq(len(x), 1/fs)`.

3. **Temukan puncak motor dan pastikan itu bukan alias.**
   - Hitung perkiraan f motor = RPM/60. Jika tidak ada telemetri RPM: RPM ≈ KV × tegangan baterai × (0,75-0,8) × fraksi throttle (kasar). Contoh: 2300KV, 12,6 V, throttle 50% → ≈ 11 000-12 000 RPM → 180-200 Hz.
   - Puncak asli **bergeser naik** saat throttle naik, kira-kira sebanding dengan RPM.
   - **Uji alias:** ubah laju loop (mis. 1000 Hz → 800 Hz) pada throttle yang sama. Puncak asli tetap di frekuensi yang sama. Puncak alias pindah, karena f_alias = |f − k·f_s| berubah dengan f_s. Jika ada puncak di bawah 50 Hz yang pindah saat laju loop diganti, itu alias, dan tidak ada filter software yang bisa memperbaikinya. Perbaikannya: naikkan laju sampel gyro, aktifkan DLPF chip yang sesuai, atau sampel dengan laju tinggi lalu filter sebelum menurunkan laju (seperti INAV: 4000 Hz + PT1 250 Hz).
   - *Pembanding INAV:* puncak di bawah Nyquist PID (1000 Hz) dan di atas ≈ 62,5 Hz dilacak notch dinamis sampai 468,75 Hz.

4. **Hitung cutoff dan delay filter Anda, lalu bandingkan dengan INAV.**
   - Jika Anda punya PT1 dengan koefisien α (atau `beta`, `k`, dsb.) dan periode Δt, balik rumusnya: RC = Δt·(1 − α)/α, **f_c = 1/(2π·RC)**, delay frekuensi rendah = RC. Contoh: α = 0,1 pada 1000 Hz → RC = 0,001 × 0,9/0,1 = 9 ms → f_c = 17,7 Hz. Itu jauh lebih berat dari INAV.
   - Jika Anda memakai DLPF chip MPU6050: `DLPF_CFG` = 3 (42 Hz) menambah ≈ 4,8 ms (datasheet, lihat [bab 01](01-sensor-gyro-acc.md)). Hitung delay ini juga.
   - Jika ada *moving average* N sampel: delay = (N − 1)/2 × Δt. Contoh: N = 8 pada 1000 Hz = 3,5 ms.
   - *Pembanding INAV (default):* delay gyro → P ≈ 3,3 ms di frekuensi rendah (PT1 250 Hz + PT1 60 Hz), fase −41° di 30 Hz dengan satu notch dan Kalman. Untuk D: tambah ≈ 2,05 ms (biquad 110 Hz), total fase ≈ −66° di 30 Hz.
   - *Patokan (rekomendasi penulis, bukan angka INAV):* jika total delay gyro → P Anda di atas ≈ 6 ms, PID yang stabil di quad 5 inch akan sulit dicari. Kurangi filter dan perbaiki sumber getaran (langkah 7).

5. **Pastikan D memakai pengukuran yang sudah difilter, bukan error.**
   - Cari rumus D di kode Anda. Bentuk yang setara INAV: `D = -kD * (gyro_f[n] - gyro_f[n-1]) / dt` dengan `gyro_f` = gyro terfilter (`src/main/flight/pid.c:781-786`).
   - Bentuk yang perlu diganti: `D = kD * (error[n] - error[n-1]) / dt`. Dengan bentuk ini, sentakan stik dari 0 ke 300 deg/s dalam satu iterasi 500 µs memberi lonjakan 300/0,0005 = 600 000 deg/s² di D (*derivative kick*).
   - Pastikan D punya LPF sendiri sesudah turunan (atau pada selisih, seperti INAV). *Pembanding INAV:* biquad 110 Hz Butterworth (efektif, lihat temuan di atas). Jika Anda pakai PT1, cutoff 80-110 Hz pada 1000-2000 Hz adalah kisaran yang sebanding.
   - Hitung rasio noise D: dari FFT langkah 2, ambil amplitudo puncak A (deg/s) di f. Noise D ≈ kD × A × |H_LPF gyro(f)| × |H_LPF D(f)| × 2·sin(πf/f_s)/Δt. Bandingkan dengan output D saat manuver normal. Jika noise D lebih besar dari 20% rentang output motor, motor akan panas dan quad bergetar.

6. **Tambahkan notch jika ada puncak stabil.** Jika FFT memperlihatkan satu puncak dominan yang tidak banyak bergeser (mis. 190-220 Hz saat hover), satu biquad notch statis dengan rumus di [Matematika](#biquad-fungsi-transfer-q-dan-koefisien) sudah banyak membantu. Contoh pada 2000 Hz, f₀ = 200 Hz, Q = 2: ω₀ = 0,6283, cos ω₀ = 0,80902, sin ω₀ = 0,58779, α_q = 0,14695, a₀ = 1,14695. b₀ = b₂ = 1/1,14695 = 0,87188, b₁ = −1,61803/1,14695 = −1,41073, a₁ = −1,41073, a₂ = 0,85305/1,14695 = 0,74376. Gunakan Direct Form I jika nanti f₀ akan diubah saat terbang. *Pembanding INAV:* notch dinamis Q 1,2, tiga buah, 62,5-468,75 Hz.

7. **Kurangi getaran di sumbernya sebelum menambah filter.** Bandingkan amplitudo puncak dari langkah 1-2 sebelum dan sesudah setiap perubahan mekanis: balancing prop, mengganti prop bengkok, mengencangkan baut motor, soft-mount board FC atau IMU. Ukur di throttle yang sama. Setiap pengurangan amplitudo di sumber mengurangi noise D dengan faktor yang sama, tanpa menambah delay sedikit pun.

8. **Pastikan filter Anda dihitung dengan Δt yang benar.** Koefisien filter (α, koefisien biquad) bergantung pada laju sampel. Jika loop ESP32 sebenarnya berjalan 800 Hz padahal koefisien dihitung untuk 1000 Hz, semua cutoff bergeser 20% ke bawah ([bab 00](00-gambaran-besar.md#jitter-juga-menggeser-cutoff-filter)). Ukur laju loop nyata (bab 00, langkah cek 1), lalu hitung ulang koefisien dengan laju itu.
