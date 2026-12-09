# 03 - Estimasi sikap (IMU): Mahony AHRS, quaternion, koreksi acc/mag/GPS

Bab ini membedah bagaimana INAV 9.1.0 mengubah gyro dan akselerometer menjadi **sikap** (*attitude*: roll, pitch, yaw) yang dipakai mode ANGLE, heading hold, dan navigasi. Algoritmanya adalah **Mahony AHRS** (*Attitude and Heading Reference System*, filter komplementer nonlinier dengan koreksi proporsional-integral) yang menyimpan orientasi sebagai **quaternion**. Isinya: kenapa gyro saja dan akselerometer saja sama-sama tidak cukup, bagaimana quaternion diperbarui dari laju gyro, bagaimana error gravitasi dan heading dihitung dan diberi bobot, dan bagaimana quaternion diubah ke sudut dalam *decidegree* (0,1°).

Posisi IMU di dalam satu iterasi loop ada di [urutan kanonik bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi), langkah 5: sesudah rantai filter gyro, sebelum perintah pilot dan PID. Rantai filter yang menghasilkan sinyal gyro masukan IMU dibahas di [02-filter.md](02-filter.md). Pembacaan dan kalibrasi sensor ada di [01-sensor-gyro-acc.md](01-sensor-gyro-acc.md).

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69). Hanya jalur multirotor (quad X) yang dibahas. Fungsi bersama yang punya cabang fixed-wing atau VTOL hanya dijelaskan jalur multirotornya, dengan satu kalimat bahwa cabang lain ada.

## Konsep

### Masalahnya: gyro hanyut, akselerometer berisik

Gyro mengukur **laju putar** (deg/s), bukan sudut. Untuk mendapat sudut, laju harus diintegralkan terhadap waktu. Integral punya dua kelemahan:

1. **Bias menumpuk.** Offset gyro yang tersisa sesudah kalibrasi, misalnya 0,1 deg/s, menjadi 6° per menit setelah diintegralkan. Kalibrasi nol gyro dibahas di [bab 01](01-sensor-gyro-acc.md#kalibrasi-nol-gyro). Offset bergeser lagi dengan suhu.
2. **Error skala dan langkah integrasi menumpuk.** Error sensitivitas 1% berarti setiap putaran 360° meninggalkan error 3,6°. Error ini tidak pernah hilang sendiri karena integrator tidak punya "titik acuan".

Akselerometer kebalikannya. Saat diam, ia mengukur arah gravitasi, jadi kemiringan bisa dihitung langsung tanpa integral, sehingga **tidak hanyut**. Tetapi ia mengukur *semua* percepatan, bukan hanya gravitasi: getaran motor (puluhan sampai ratusan Hz, lihat [bab 02](02-filter.md#kenapa-getaran-merusak-kestabilan)), percepatan saat quad mengubah kecepatan, dan gaya sentripetal saat berbelok. Sudut dari akselerometer saja akan berisik dan salah setiap kali quad berakselerasi.

### Ide filter komplementer

Dua sensor itu saling melengkapi di domain frekuensi: gyro bagus untuk perubahan cepat (frekuensi tinggi) tetapi buruk untuk jangka panjang (frekuensi rendah). Akselerometer kebalikannya. **Filter komplementer** (*complementary filter*) menggabungkan keduanya: sudut dihitung dari integral gyro, lalu ditarik pelan-pelan ke arah sudut akselerometer. Dalam domain Laplace (dengan gain koreksi Kp, satuan 1/s):

θ_est = (s / (s + Kp)) · θ_gyro + (Kp / (s + Kp)) · θ_acc

Gyro lewat high-pass, akselerometer lewat low-pass, dan keduanya punya frekuensi potong (*crossover*) yang sama, f_c = Kp / (2π). Jumlah kedua bobot selalu 1, jadi sudut yang benar lolos tanpa distorsi.

Mahony AHRS adalah versi 3D dari ide ini. Alih-alih mencampur dua sudut, ia menghitung **sumbu dan besar error** antara arah gravitasi yang diukur dan arah gravitasi yang diperkirakan, lalu menambahkan error itu (dikali gain) ke laju gyro sebelum integrasi. Suku I (integral) dari error yang sama memperkirakan bias gyro dan mengurangkannya. Rinciannya ada di [Matematika](#langkah-mahony-error-p-dan-i).

### Apa yang sebenarnya diukur akselerometer di quad yang terbang

Bagian ini fisika umum, bukan kode INAV, tetapi menjelaskan kenapa gain INAV kecil.

Akselerometer mengukur **gaya spesifik** (*specific force*): percepatan kinematik dikurangi gravitasi, dalam kerangka badan. Saat diam di meja, hasilnya 1 g ke atas, dan arah "atas" itulah yang dipakai sebagai acuan. Di udara, gaya yang bekerja pada quad selain gravitasi hanyalah dorongan rotor (searah sumbu Z badan) dan drag. Jadi:

- **Quad yang miring 20° dan sedang berakselerasi mendatar** mengukur gaya spesifik yang hampir lurus sepanjang sumbu Z badan, seolah-olah datar. Jika filter terlalu percaya akselerometer, estimasi sudut ditarik ke 0° padahal quad miring 20°.
- **Norma** percepatan hampir tidak berubah oleh akselerasi mendatar kecil. Contoh: percepatan mendatar 0,5 g menggeser arah vektor sebesar atan(0,5) = 26,6°, tetapi normanya hanya naik ke √1,25 = 1,118 g. Pemeriksaan "|a| ≈ 1 g" saja tidak cukup untuk menolak kasus ini.

Karena itu INAV memakai gain akselerometer yang sangat kecil (konstanta waktu ≈ 5 detik, lihat [Gain INAV](#gain-inav-dari-angka-setting-ke-konstanta-waktu)), mematikan akselerometer saat quad berputar cepat, dan, jika GPS tersedia, mengurangkan percepatan kinematik yang diukur GPS.

### Kenapa quaternion, bukan sudut Euler

Sudut **Euler** (roll, pitch, yaw) mudah dibaca, tetapi buruk sebagai *state* yang diintegralkan:

1. **Gimbal lock.** Pada pitch ±90°, sumbu roll dan yaw berimpit. Turunan sudut Euler dari laju gyro mengandung 1/cos(pitch), yang menjadi tak hingga di ±90°.
2. **Laju gyro bukan turunan sudut Euler.** Jika quad miring 30° roll lalu berputar yaw, gyro sumbu Z badan tidak sama dengan laju yaw di kerangka bumi. Integrasi naif `roll += gx·dt; pitch += gy·dt; yaw += gz·dt` hanya benar saat datar.

**Quaternion** satuan q = (q0, q1, q2, q3) dengan q0² + q1² + q2² + q3² = 1 menyimpan rotasi sebagai sumbu dan sudut: q0 = cos(φ/2), (q1, q2, q3) = sin(φ/2) · sumbu. Tidak ada singularitas, integrasinya hanya perkalian quaternion, dan normalisasi cukup untuk menjaganya tetap valid. INAV menyimpan orientasi di variabel global `orientation` (`src/main/flight/imu.c:96`). Sudut Euler hanya dihitung **sesudahnya**, untuk pemakai yang butuh angka roll/pitch/yaw (`src/main/flight/imu.c:613-637`).

### Di mana IMU berjalan, dan sinyal gyro mana yang dipakai

IMU **tidak** punya task sendiri. Ia dipanggil di dalam `taskMainPidLoop`, tepat sesudah `gyroFilter()`:

```c
// src/main/fc/fc_core.c:955-958
    gyroFilter();

    imuUpdateAccelerometer();
    imuUpdateAttitude(currentTimeUs);
```

Penjaga `#if defined(SITL_BUILD)` di sekitar baris ini (`src/main/fc/fc_core.c:951-962`) hanya ter-compile untuk build simulator SITL. Di board sungguhan, ketiga baris ini dijalankan setiap iterasi PID tanpa syarat.

Akibatnya:

- **Laju IMU = laju PID**, default `looptime` = 500 µs, yaitu 2000 Hz (`src/main/fc/settings.yaml:240`). Asal-usul laju ini ada di [bab 00](00-gambaran-besar.md#laju-gyro-vs-laju-pid-dan-dari-mana-looptime-berasal). Akselerometer juga dibaca dengan laju ini (`src/main/flight/imu.c:916-922`).
- **Sinyal gyro yang dipakai adalah `gyro.gyroADCf[]` yang sudah melewati seluruh rantai filter**: PT1 anti-aliasing 250 Hz di task GYRO, lalu PT1 utama 60 Hz, notch dinamis, dan Kalman di `gyroFilter()` ([bab 02](02-filter.md#rantai-filter-gyro-inav-910-urutan-persis)). Hasil akhir rantai ditulis balik ke `gyro.gyroADCf[axis]` (`src/main/sensors/gyro.c:522`), lalu IMU membacanya lewat `gyroGetMeasuredRotationRate()` (`src/main/flight/imu.c:946`, `src/main/sensors/gyro.c:417-422`). Ini sinyal yang **sama persis** dengan yang dipakai PID (`src/main/flight/pid.c:1245`).
- Delay rantai filter (≈ 3,3 ms di frekuensi rendah, lihat [bab 02](02-filter.md#delay-fase-rantai-default-dengan-angka)) membuat sudut estimasi tertinggal ≈ 3,3 ms dari gerak sebenarnya. Untuk loop sudut mode ANGLE yang bandwidth-nya beberapa Hz, delay ini kecil.

Komentar di kode IMU masih menyebut "1000× per second" dan "At 1 kHz" (`src/main/flight/imu.c:174`, `src/main/flight/imu.c:592`). Dengan default 9.1.0, IMU berjalan 2000 Hz.

### Alur satu update IMU

```mermaid
flowchart TD
    A["gyro.gyroADCf (deg/s, sudah difilter)"] -->|"× π/180"| B["imuMeasuredRotationBF (rad/s)"]
    C["acc.accADCf (g, sudah LPF 15 Hz)"] -->|"× 980,665"| D["imuMeasuredAccelBF (cm/s²)"]
    D --> E{"GPS dipercaya?"}
    E -->|ya| F["+ percepatan dari GPS → compensatedGravityBF"]
    E -->|tidak| G["compensatedGravityBF = acc"]
    F --> H["bobot acc: Gauss(norma a − 1 g) × laju putar"]
    G --> H
    B --> M["imuMahonyAHRSupdate"]
    H --> M
    I["mag (jika ada) / arah GPS (COG)"] --> M
    M --> N["quaternion orientation → rMat"]
    N --> O["attitude.roll/pitch/yaw (decidegree)"]
    O --> P["PID mode ANGLE, heading hold, navigasi"]
```

## Matematika

### Satuan dan skala di jalur IMU

| Besaran | Satuan di kode | Konversi | Rujukan |
|---|---|---|---|
| `gyro.gyroADCf[]` | deg/s | dari LSB × 1/16,4 (MPU, ±2000 deg/s), [bab 01](01-sensor-gyro-acc.md#skala-gyro-dari-lsb-ke-degs) | `src/main/sensors/gyro.c:522` |
| `imuMeasuredRotationBF` | rad/s | × π/180 (`RAD`) | `src/main/sensors/gyro.c:420`, `src/main/common/maths.h:36` |
| `acc.accADCf[]` | g | LSB / `acc_1G` (2048) | `src/main/sensors/acceleration.c:582` |
| `imuMeasuredAccelBF` | cm/s² | × `GRAVITY_CMSS` = 980,665 | `src/main/sensors/acceleration.c:530`, `src/main/sensors/acceleration.h:27` |
| `mag.magADC[]` | tanpa satuan, ≈ 1024 untuk medan penuh setelah kalibrasi | (raw − zero) × 1024 / gain | `src/main/sensors/compass.c:475` |
| `dT` IMU | s | (µs sekarang − µs sebelumnya) × 1e-6 | `src/main/flight/imu.c:942` |
| Gain Kp/Ki (runtime) | 1/s dan 1/s² | setting / 10000 | `src/main/flight/imu.c:168-171` |
| `attitude.values.roll/pitch/yaw` | decidegree (int16), 1800 = 180° | rad × 10 / `RAD` | `src/main/flight/imu.c:97`, `src/main/common/maths.h:54` |
| `gpsSol.groundCourse` | decidegree | / 10 × `RAD` | `src/main/flight/imu.c:817` |
| `gpsSol.groundSpeed`, `gpsSol.velNED[]` | cm/s | | `src/main/flight/imu.c:458`, `src/main/flight/imu.c:708` |

Seluruh matematika Mahony di INAV berjalan dalam **rad/s dan radian**. Konversi deg/s → rad/s terjadi sekali di `gyroGetMeasuredRotationRate()`. Konversi radian → decidegree terjadi sekali di `imuUpdateEulerAngles()`. Semua ambang setting yang ditulis dalam deg/s (`ahrs_acc_ignore_rate`, `ahrs_acc_ignore_slope`, `SPIN_RATE_LIMIT`) dikonversi ke rad/s di tempat pemakaian dengan `DEGREES_TO_RADIANS` (`src/main/flight/imu.c:357`, `src/main/flight/imu.c:500`, `src/main/flight/imu.c:673-677`).

### Quaternion, matriks rotasi, dan arah gravitasi

Perkalian quaternion (produk Hamilton) di INAV:

```c
// src/main/common/quaternion.h:94-105
static inline fpQuaternion_t * quaternionMultiply(fpQuaternion_t * result, const fpQuaternion_t * a, const fpQuaternion_t * b)
{
  fpQuaternion_t p;

  p.q0 = a->q0 * b->q0 - a->q1 * b->q1 - a->q2 * b->q2 - a->q3 * b->q3;
  p.q1 = a->q0 * b->q1 + a->q1 * b->q0 + a->q2 * b->q3 - a->q3 * b->q2;
  p.q2 = a->q0 * b->q2 - a->q1 * b->q3 + a->q2 * b->q0 + a->q3 * b->q1;
  p.q3 = a->q0 * b->q3 + a->q1 * b->q2 - a->q2 * b->q1 + a->q3 * b->q0;

  *result = p;
  return result;
}
```

Memutar vektor v dengan quaternion q dilakukan dengan menyisipkan v sebagai quaternion murni (0, v):

- `quaternionRotateVectorInv(v)` = q ⊗ (0, v) ⊗ q* (`src/main/common/quaternion.h:182-199`). Komentar di `src/main/flight/imu.c:410` dan `src/main/flight/imu.c:444-445` menyatakan ini **badan → bumi** (BF → EF).
- `quaternionRotateVector(v)` = q* ⊗ (0, v) ⊗ q (`src/main/common/quaternion.h:163-180`): **bumi → badan** (EF → BF).

Jadi `orientation` adalah rotasi dari kerangka badan ke kerangka bumi. Matriks rotasi yang setara, R (= `rMat`), dihitung dari q dengan rumus baku (`src/main/flight/imu.c:140-164`):

```
      | 1−2(q2²+q3²)   2(q1q2−q0q3)   2(q1q3+q0q2) |
R  =  | 2(q1q2+q0q3)   1−2(q1²+q3²)   2(q2q3−q0q1) |
      | 2(q1q3−q0q2)   2(q2q3+q0q1)   1−2(q1²+q2²) |
```

Kode menulis `2.0f * (q1q3 - -q0q2)` untuk 2(q1q3 + q0q2); tanda minus ganda itu sama dengan plus.

Karena R memutar badan → bumi, Rᵀ memutar bumi → badan. Sumbu Z bumi (0, 0, 1) dalam kerangka badan adalah Rᵀ·(0,0,1) = **baris ketiga R**: (R20, R21, R22). Inilah arah "atas" yang diperkirakan filter, dilihat dari badan. Saat datar, q = (1, 0, 0, 0), R = I, dan arah ini (0, 0, 1). Akselerometer yang diam dan datar juga membaca (0, 0, +1 g), jadi keduanya bisa langsung dibandingkan. INAV memakai trik ini untuk menghindari satu rotasi quaternion (`src/main/flight/imu.c:519-527`).

Kosinus sudut kemiringan total (sudut antara sumbu Z badan dan sumbu Z bumi) adalah R22 = 1 − 2(q1² + q2²). INAV memakainya untuk status `SMALL_ANGLE` dan kompensasi throttle saat miring (`src/main/flight/imu.c:967-970`, `src/main/fc/fc_core.c:878`).

### Propagasi quaternion dari gyro

Persamaan diferensial orientasi dengan laju badan ω (rad/s):

q̇ = ½ · q ⊗ (0, ω)

Untuk satu langkah Δt dengan ω dianggap konstan, solusi eksaknya adalah mengalikan q dengan quaternion rotasi sebesar |ω|·Δt di sekitar sumbu ω/|ω|:

q(t+Δt) = q(t) ⊗ Δq,  Δq = ( cos(|ω|Δt/2),  sin(|ω|Δt/2) · ω/|ω| )

INAV menulisnya dengan **vektor setengah sudut** θ = ½ · ω · Δt (`src/main/flight/imu.c:564`). Dengan |θ| = |ω|Δt/2:

Δq = ( cos|θ|,  θ · sin|θ| / |θ| )

Kode memulai dari Δq = (0, θ) (`src/main/flight/imu.c:565`, `src/main/common/quaternion.h:42-49`), lalu:

- Jika |θ|⁴ < 24·10⁻⁶ (setara |θ| < 0,070 rad): pakai deret Taylor. Bagian vektor dikali (1 − |θ|²/6) ≈ sin|θ|/|θ|, dan q0 = 1 − |θ|²/2 ≈ cos|θ| (`src/main/flight/imu.c:578-581`). Suku Taylor berikutnya untuk cos adalah |θ|⁴/24, dan syarat itu menjamin suku tersebut < 10⁻⁶, di bawah presisi float.
- Selain itu: pakai `sin_approx`/`cos_approx` (`src/main/flight/imu.c:582-586`).

Batas cabang Taylor dalam laju putar: |ω| < 2 × 0,070 / Δt. Pada Δt = 500 µs, batasnya 280 rad/s ≈ 16 000 deg/s, jauh di atas rentang gyro ±2000 deg/s. **Dalam praktik cabang Taylor selalu dipakai.** Pada 2000 deg/s, satu langkah hanya memutar 2000 × 0,0005 = 1°.

Sesudah perkalian, normanya dikoreksi dengan **satu langkah Newton** untuk 1/√x di sekitar x = 1: 1/√x ≈ (3 − x)/2 (`src/main/flight/imu.c:595-603`). Jika ‖q‖² = 1 + ε, faktor skala (3 − 1 − ε)/2 = 1 − ε/2, dan norma baru = (1 + ε)(1 − ε/2)² ≈ 1 − O(ε²). Karena ε per langkah sangat kecil, ini cukup tanpa `sqrt`.

### Langkah Mahony: error, P, dan I

Untuk akselerometer (roll/pitch), dengan â = acc ternormalisasi (vektor satuan arah "atas" terukur) dan v̂ = (R20, R21, R22) (arah "atas" perkiraan):

e = â × v̂  (`src/main/flight/imu.c:530-531`)

Sifat perkalian silang dua vektor satuan: |e| = sin(sudut antara â dan v̂), dan arah e tegak lurus keduanya, yaitu **sumbu putar** yang memisahkan perkiraan dari ukuran. Untuk error kecil, |e| ≈ sudut error dalam radian. e tidak bersatuan.

Lalu, dengan w_acc = bobot akselerometer (lihat dua bagian berikut):

- **Suku I** (perkiraan bias gyro, rad/s): b ← b + Ki · w_acc · e · Δt (`src/main/flight/imu.c:540-541`), hanya jika |ω| < 20 deg/s (`src/main/flight/imu.c:80`, `src/main/flight/imu.c:536`). Komentar di `src/main/flight/imu.c:75-78` menjelaskan alasannya: pada putaran cepat filter bisa "pusing" dan salah mengira ada bias.
- **Suku P** (rad/s): ω ← ω + Kp · w_acc · e (`src/main/flight/imu.c:546-547`).
- **Batas I** (*anti-windup*): setiap komponen b dijepit ke ±`dcm_i_limit` (`src/main/flight/imu.c:552-555`), dengan `dcm_i_limit` = 2° × (Kp_acc + Kp_mag)/2 (`src/main/flight/imu.c:177`). Dengan default, 0,034907 rad × 0,2 = 0,00698 rad/s = **0,4 deg/s**. Artinya suku I hanya bisa mengoreksi sisa bias gyro maksimum 0,4 deg/s per sumbu. Bias yang lebih besar harus sudah hilang lewat kalibrasi nol gyro.
- ω terkoreksi = ω_gyro + P_acc + P_mag + b (`src/main/flight/imu.c:558`), lalu diintegralkan seperti di bagian sebelumnya.

Koreksi magnetometer dan GPS (bagian di bawah) memakai bentuk yang sama dengan Kp_mag, Ki_mag, dan w_mag, dan berbagi integrator b yang sama (`src/main/flight/imu.c:504-511`).

Ini persis bentuk Mahony asli (ω + Kp·e + Ki∫e, e = ukuran × perkiraan). Perbedaan INAV adalah bobot w_acc yang berubah setiap siklus dan batas I.

### Gain INAV: dari angka setting ke konstanta waktu

Setting disimpan sebagai bilangan bulat × 10000 dan dibagi saat konfigurasi dimuat (`src/main/flight/imu.c:168-171`):

| Setting | Default (`settings.yaml`) | Nilai runtime | Satuan |
|---|---|---|---|
| `ahrs_dcm_kp` | 2000 (`src/main/fc/settings.yaml:1535`) | Kp_acc = 0,2 | 1/s (rad/s per satuan error) |
| `ahrs_dcm_ki` | 50 (`src/main/fc/settings.yaml:1540`) | Ki_acc = 0,005 | 1/s² |
| `ahrs_dcm_kp_mag` | 2000 (`src/main/fc/settings.yaml:1545`) | Kp_mag = 0,2 | 1/s |
| `ahrs_dcm_ki_mag` | 50 (`src/main/fc/settings.yaml:1550`) | Ki_mag = 0,005 | 1/s² |

Nama setting di 9.1.0 adalah `ahrs_dcm_kp`/`ahrs_dcm_ki` (dan `_mag`), bukan `imu_acc_p_gain`/`imu_acc_i_gain`. Deskripsi `ahrs_acc_ignore_slope` masih menyebut nama lama `imu_acc_ignore_rate` (`src/main/fc/settings.yaml:1565`).

**Hanya suku P.** Untuk error kecil θ_e (rad), koreksi P memutar perkiraan ke arah ukuran dengan laju Kp·w·θ_e, jadi dθ_e/dt = −Kp·w·θ_e. Error meluruh eksponensial dengan **konstanta waktu τ = 1/(Kp·w)**. Dengan w = 1:

- Sesudah arming: τ = 1/0,2 = **5 s**. Crossover filter komplementer f_c = 0,2/(2π) = **0,032 Hz**. Di atas ≈ 0,03 Hz sudut praktis berasal dari gyro, di bawahnya dari akselerometer.
- Contoh: sudut estimasi salah 10°, akselerometer bersih. Sesudah 5 s error tinggal 10 × e⁻¹ = 3,7°. Sesudah 15 s, 0,5°.

**Gain cepat saat boot.** Selama belum arming dan `millis()` < 20000, faktor 10 dikalikan ke bobot acc **dan** bobot mag (`src/main/flight/imu.c:270-283`, `src/main/flight/imu.c:899`, `src/main/flight/imu.c:903`). Karena bobot itu mengalikan Kp **dan** Ki (`src/main/flight/imu.c:540`, `src/main/flight/imu.c:546`), keduanya naik 10×: τ = 0,5 s, f_c = 0,32 Hz. Gunanya agar quaternion awal identitas (`src/main/flight/imu.c:202`) cepat menemukan sikap sebenarnya, walaupun board menyala dalam keadaan miring. Nama fungsi `imuGetPGainScaleFactor` menyesatkan, karena faktornya juga mengenai suku I.

**P dan I bersama.** Dengan suku I, dinamika error menjadi orde dua: s² + Kp·s + Ki = 0. Dengan default (0,2 dan 0,005): akar s = −0,171 dan −0,029 /s, atau konstanta waktu **5,9 s** dan **34 s**. Rasio redaman ζ = Kp / (2√Ki) = 0,2 / 0,141 = 1,41 (*overdamped*, tidak berosilasi). Kutub lambat ≈ Ki/Kp = 0,025 /s menentukan seberapa cepat bias gyro dipelajari: **≈ 35-40 detik**, dan dengan gain cepat (×10 keduanya) tetap ≈ 39 s karena rasionya sama. Kesimpulannya, suku I hanya membersihkan sisa bias kecil secara perlahan.

**Batas keterlihatan.** Error akselerometer â × v̂ selalu tegak lurus arah gravitasi, jadi tidak pernah punya komponen di sekitar sumbu vertikal. Bias gyro yaw (saat datar) **tidak bisa** dikoreksi oleh akselerometer. Tanpa magnetometer dan tanpa GPS, yaw adalah integral gyro murni.

### Bobot akselerometer: |a| ≠ 1 g

Bobot pertama adalah lengkung Gauss terhadap selisih norma percepatan dengan 1 g (`src/main/flight/imu.c:639-646`, `src/main/common/maths.c:528-535`):

w_norm = exp( −(|a|/g − 1)² / (2 · 0,2²) )

dengan lebar σ = `MAX_ACC_NEARNESS` = 0,2 (`src/main/flight/imu.c:81`). Nilainya:

| \|a\| | 0,9 g / 1,1 g | 1,2 g | 1,3 g | 1,5 g | 1,74 g | 2,0 g |
|---|---|---|---|---|---|---|
| w_norm | 0,88 | 0,61 | 0,32 | 0,044 | 0,001 | ≈ 0 |

Jika bobot total ≤ 0,001, akselerometer tidak dipakai sama sekali (`useAcc` = false, `src/main/flight/imu.c:901`, `src/main/flight/imu.c:906`). Dengan faktor gain normal 1, ini terjadi untuk |a| > 1,74 g atau |a| < 0,26 g (jatuh bebas). Jadi **ya, akselerometer diabaikan saat momen high-g**, secara mulus, bukan dengan ambang keras.

Seperti dijelaskan di [Konsep](#apa-yang-sebenarnya-diukur-akselerometer-di-quad-yang-terbang), bobot ini tidak menangkap percepatan mendatar sedang. Contoh 0,5 g mendatar: |a| = 1,118 g, w_norm = 0,84, padahal arah vektornya salah 26,6°. Yang melindungi sudut di sini adalah gain kecil: dengan τ = 1/(0,2 × 0,84) = 6 s, akselerasi seperti itu selama 1 s hanya menggeser sudut estimasi 26,6° × (1 − e^(−1/6)) ≈ **4,1°**, dan geseran itu hilang lagi sesudah akselerasi berhenti.

### Bobot akselerometer: laju putar

Bobot kedua bergantung pada besar laju putar total |ω| (ketiga sumbu, termasuk yaw), yang sudah dilewatkan PT1 3 Hz (`src/main/flight/imu.c:85`, `src/main/flight/imu.c:688-690`). Bobot ini **hanya aktif saat armed** dan jika `ahrs_acc_ignore_rate` ≠ 0 (`src/main/flight/imu.c:668`):

|ω|' = |ω|_LPF / (m + 0,001)

w_rate = 1 jika |ω|' ≤ rate − slope, turun linier sampai 0 di |ω|' = rate + slope (`src/main/flight/imu.c:673-676`)

dengan rate = `ahrs_acc_ignore_rate` = 15 deg/s dan slope = `ahrs_acc_ignore_slope` = 5 deg/s (`src/main/fc/settings.yaml:1560`, `src/main/fc/settings.yaml:1566`), dan pengali m:

- **m = 1 tanpa GPS yang dipercaya** (`src/main/flight/imu.c:855`): akselerometer dipakai penuh di bawah 10 deg/s, setengah di 15 deg/s, dan **dimatikan di atas 20 deg/s**.
- **m = 4 dengan GPS yang dipercaya** (`src/main/flight/imu.c:724`), karena percepatan dari GPS sudah dikurangkan: rentangnya menjadi 40-80 deg/s.

Alasannya, saat quad berputar, akselerometer yang tidak tepat di pusat massa ikut mengukur percepatan sentripetal, dan saat berbelok seluruh pesawat mengalami percepatan ke dalam belokan. Komentar panjang di `src/main/flight/imu.c:650-663` menurunkan hitungan ini untuk pesawat. Untuk multirotor, logika yang sama dipakai dengan angka default yang sama.

Bobot total: w_acc = faktor_gain × w_norm × w_rate (`src/main/flight/imu.c:899-900`). Contoh: armed, tanpa GPS, |a| = 1,1 g, quad berbelok yaw 12 deg/s → w_acc = 1 × 0,88 × 0,8 = 0,71, τ = 1/(0,2 × 0,71) = 7 s.

### Koreksi heading: magnetometer

Magnetometer hanya boleh memperbaiki yaw, bukan roll/pitch. INAV mencapainya dengan membuang komponen vertikal (`src/main/flight/imu.c:410-431`):

1. m_EF = q ⊗ m_BF ⊗ q* (badan → bumi).
2. m_EF.z = 0, lalu normalisasi. Ini mengabaikan inklinasi magnet.
3. e_EF = m̂_EF × n̂, dengan n̂ = (cos δ, sin δ, 0) adalah utara magnetik yang sudah diputar sebesar deklinasi, δ = −`mag_declination` (`src/main/flight/imu.c:219-225`).
4. Karena kedua vektor mendatar, e_EF hanya punya komponen Z: **murni koreksi yaw**. Lalu e diputar ke kerangka badan (bumi → badan) supaya bisa ditambahkan ke ω.

Bobot w_mag = Gauss terhadap (|m| − 1024)/1024 dengan σ = `MAX_MAG_NEARNESS` = 0,25 (`src/main/flight/imu.c:82`, `src/main/flight/imu.c:402`). Medan yang ±10% dari nilai kalibrasi mendapat bobot 0,92, ±25% mendapat 0,61, dan +50% (misalnya dekat kabel arus besar) 0,14.

### Koreksi heading multirotor: arah GPS (COG)

Tanpa magnetometer, satu-satunya sumber yaw absolut adalah GPS. *Course over ground* (COG, arah gerak di atas tanah) hanya menunjukkan ke mana quad **bergerak**, bukan ke mana hidungnya menghadap. Quad bisa terbang menyamping. INAV multirotor karena itu **tidak** membandingkan COG dengan arah hidung. Ia membandingkannya dengan **arah kemiringan sumbu dorong**:

- Vektor acuan badan untuk multirotor adalah sumbu Z badan, (0, 0, 1) (`src/main/flight/imu.c:438-439`). Untuk pesawat dan VTOL yang sedang transisi dipakai sumbu X (`src/main/flight/imu.c:440-441`).
- Diputar ke kerangka bumi, komponen mendatar vektor ini menunjuk ke arah quad **memiringkan dorongannya**. Untuk terbang maju dengan kecepatan tetap melawan drag, quad miring ke arah gerak, jadi arah kemiringan ≈ COG.
- Error = COG × arah_kemiringan (keduanya mendatar dan ternormalisasi), diputar ke kerangka badan, sama seperti magnetometer (`src/main/flight/imu.c:478-491`).

Arah kemiringan baru bermakna jika quad memang miring, bergerak cukup cepat, dan tidak sedang bermanuver. Karena itu bobotnya, w_cog, adalah perkalian beberapa faktor:

1. **Bobot relatif terhadap mag**: jika magnetometer dipakai, w_cog dikali `ahrs_gps_yaw_weight`/100 (default 100 = setara mag, `src/main/flight/imu.c:396`, `src/main/fc/settings.yaml:1582`).
2. **Kecepatan**: vektor COG sendiri baru ada jika GPS heading valid, yang mensyaratkan `gpsSol.groundSpeed` ≥ 300 cm/s (3 m/s) (`src/main/io/gps.c:651-656`, `src/main/flight/imu.c:808`). Di atas gerbang itu, v = (kecepatan udara + kecepatan tanah)/2, dalam cm/s. w = 0 di ≤ 400 cm/s (4 m/s), naik linier sampai 1 di ≥ 1000 cm/s (10 m/s) (`src/main/flight/imu.c:458`). Pada multirotor, kecepatan udara = kecepatan tanah, karena estimator angin hanya diperbarui untuk fixed-wing (`src/main/flight/wind_estimator.c:96`), jadi koreksi angin di `src/main/flight/imu.c:451-456` tidak aktif dan `ahrs_gps_yaw_windcomp` tidak berpengaruh.
3. **`imuCalculateMcCogWeight()`** (`src/main/flight/imu.c:352-360`): w_norm dari percepatan yang sudah dilewatkan PT1 3 Hz (seperti di atas, σ = 0,2 g), dikali faktor laju putar yang turun linier dari 1 di 0 deg/s sampai 0 di 4 × `ahrs_acc_ignore_rate` = **60 deg/s**. Faktor ini tidak bergantung pada status arming. Artinya: arah GPS hanya dipercaya saat quad terbang "lurus", dengan percepatan dekat 1 g dan tanpa putaran cepat.
4. **`imuCalculateMcCogAccWeight()`** (`src/main/flight/imu.c:361-368`): sumber kedua, yaitu **arah percepatan dari GPS** (selisih `velNED` antar frame GPS, `src/main/flight/imu.c:713-722`). Saat quad berakselerasi, sumbu dorong miring ke arah percepatan, bukan ke arah kecepatan. Bobotnya w_acc_gps = clamp((a_z/g − 1) × 2, 0, 1), dengan a_z = komponen Z badan dari percepatan terukur (sudah PT1 3 Hz): 0 di a_z ≤ 1 g, 1 di a_z ≥ 1,5 g. Lalu dikali w_rate dengan pengali m = 4 (40-80 deg/s, hanya saat armed). Jika w_acc_gps > w_cog, vektor acuan diganti dengan arah percepatan GPS dan bobotnya dipakai (`src/main/flight/imu.c:466-473`).
5. **Kemiringan**: k = Z bumi dari sumbu Z badan = cos(sudut miring). w dikali 0 jika miring ≤ 10° (k ≥ cos 10° = 0,985), naik linier (dalam kosinus) sampai 1 di ≥ 20° (k ≤ cos 20° = 0,940) (`src/main/flight/imu.c:83-84`, `src/main/flight/imu.c:475`). Di bawah 10° arah kemiringan terlalu berisik untuk dipakai.

Contoh: quad tanpa mag, terbang lurus 8 m/s, miring 15°, tanpa putaran: w_kecepatan = (800 − 400)/600 = 0,67. w_norm ≈ 1. Faktor kemiringan: (0,985 − cos 15°)/(0,985 − 0,940) = (0,985 − 0,966)/0,045 ≈ 0,42. Total w_cog ≈ 0,28, sehingga τ_yaw = 1/(0,2 × 0,28) ≈ 18 s. Saat melayang diam, w_cog = 0 dan yaw berasal dari gyro saja.

Error mag dan error COG dijumlahkan dengan bobot masing-masing, lalu masuk ke I (Ki_mag, hanya < 20 deg/s) dan P (Kp_mag), keduanya dikali faktor gain cepat (`src/main/flight/imu.c:493-511`).

### Dari quaternion ke roll/pitch/yaw dalam decidegree

Dari R (`src/main/flight/imu.c:624-626`):

- roll = atan2(R21, R22)
- pitch = π/2 − acos(−R20), sama dengan asin(−R20)
- yaw = −atan2(R10, R00), tanda dibalik supaya yaw naik searah jarum jam (konvensi kompas)

Setiap sudut dikali 10/`RAD` = 572,96 untuk menjadi decidegree (`src/main/common/maths.h:54`). Yaw negatif ditambah 3600 sehingga rentangnya 0-3599 (`src/main/flight/imu.c:629`). Roll berada di −1800..1800 dan pitch di −900..900. Resolusinya 0,1°, karena disimpan di `int16_t` (`src/main/flight/imu.h:31-39`).

Pemakainya membagi lagi dengan 10: loop sudut mode ANGLE menghitung error dalam derajat, `DECIDEGREES_TO_DEGREES(angleTarget - attitude.raw[axis])` (`src/main/flight/pid.c:691`), dan heading hold membandingkan yaw dalam derajat (`src/main/flight/pid.c:1014`). Loop sudut dibahas di [04-pid.md](04-pid.md).

### Tingkat getaran

Di `accUpdate()`, sebelum LPF akselerometer, INAV menghitung tingkat getaran per sumbu (`src/main/sensors/acceleration.c:594-603`):

1. a_floor = PT1 5 Hz dari a (`ACC_VIBE_FLOOR_FILT_HZ`, `src/main/sensors/acceleration.h:31`).
2. vibe² = PT1 2 Hz dari (a − a_floor)² (`ACC_VIBE_FILT_HZ`, `src/main/sensors/acceleration.h:32`).
3. vibe = √(vibe²): kira-kira **RMS komponen getaran di atas ≈ 5 Hz, dalam g**, dirata-rata dengan jendela ≈ 2 Hz.

Total `accVibe` = √(vibe_x² + vibe_y² + vibe_z²) (`src/main/sensors/acceleration.c:603`). *Clipping* dihitung jika satu sumbu melewati 15,9 g (`src/main/sensors/acceleration.h:30`, `src/main/sensors/acceleration.c:586-592`).

Di 9.1.0, `imuCheckVibrationLevels()` **hanya** menulis nilai ini ke kanal debug `DEBUG_VIBE` (getaran × 100 dan jumlah clipping, `src/main/flight/imu.c:924-936`). Nilai getaran **tidak** mengubah bobot akselerometer di estimator sikap. Satu-satunya pemakai yang mengubah bobot adalah estimator posisi navigasi, yang menurunkan bobot acc dari 1 ke 0,3 saat getaran total naik dari 1 g ke 3 g (`src/main/navigation/navigation_pos_estimator.c:368-369`, `src/main/navigation/navigation_pos_estimator.c:383`). Lihat [07-navigasi-estimasi-posisi.md](07-navigasi-estimasi-posisi.md).

## Bedah kode

### Pemanggil dan masukan

`imuUpdateAccelerometer()` membaca akselerometer lewat `accUpdate()`, yang dibahas di [bab 01](01-sensor-gyro-acc.md#jalur-baca-akselerometer-per-siklus-pid):

```c
// src/main/flight/imu.c:916-922
void imuUpdateAccelerometer(void)
{
    if (sensors(SENSOR_ACC)) {
        accUpdate();
        isAccelUpdatedAtLeastOnce = true;
    }
}
```

Lalu `imuUpdateAttitude()`:

```c
// src/main/flight/imu.c:938-955
void imuUpdateAttitude(timeUs_t currentTimeUs)
{
    /* Calculate dT */
    static timeUs_t previousIMUUpdateTimeUs;
    const float dT = (currentTimeUs - previousIMUUpdateTimeUs) * 1e-6;
    previousIMUUpdateTimeUs = currentTimeUs;

    if (sensors(SENSOR_ACC) && isAccelUpdatedAtLeastOnce) {
        gyroGetMeasuredRotationRate(&imuMeasuredRotationBF);    // Calculate gyro rate in body frame in rad/s
        accGetMeasuredAcceleration(&imuMeasuredAccelBF);  // Calculate accel in body frame in cm/s/s
        imuCheckVibrationLevels();
        imuCalculateEstimatedAttitude(dT);  // Update attitude estimate
    } else {
        acc.accADCf[X] = 0.0f;
        acc.accADCf[Y] = 0.0f;
        acc.accADCf[Z] = 0.0f;
    }
}
```

1. Δt dihitung dari stempel waktu task (`currentTimeUs`), bukan dari `looptime`. Jitter scheduler ikut masuk ke integrasi dengan nilai yang benar.
2. Estimasi hanya berjalan jika akselerometer ada dan sudah dibaca minimal sekali. Tanpa akselerometer, sikap tidak diperbarui sama sekali.
3. Gyro diubah ke rad/s, akselerometer ke cm/s², getaran dicatat, lalu estimasi.

Dua konversi satuan itu:

```c
// src/main/sensors/gyro.c:417-422
void gyroGetMeasuredRotationRate(fpVector3_t *measuredRotationRate)
{
    for (int axis = 0; axis < 3; axis++) {
        measuredRotationRate->v[axis] = DEGREES_TO_RADIANS(gyro.gyroADCf[axis]);
    }
}
```

```c
// src/main/sensors/acceleration.c:528-531
void accGetMeasuredAcceleration(fpVector3_t *measuredAcc)
{
    arm_scale_f32(acc.accADCf, GRAVITY_CMSS, measuredAcc->v, XYZ_AXIS_COUNT);
}
```

`acc.accADCf[]` pada titik ini sudah melewati LPF akselerometer (`acc_lpf_hz` = 15 Hz, tipe BIQUAD, `src/main/sensors/acceleration.c:605-608`, `src/main/sensors/acceleration.c:679-684`). Delay grup biquad Butterworth 15 Hz di frekuensi rendah ≈ √2/(2π·15) = 15 ms. Delay ini tidak berarti untuk koreksi yang konstanta waktunya 5 s.

### Gain runtime dan gain cepat

```c
// src/main/flight/imu.c:166-178
void imuConfigure(void)
{
    imuRuntimeConfig.dcm_kp_acc = imuConfig()->dcm_kp_acc / 10000.0f;
    imuRuntimeConfig.dcm_ki_acc = imuConfig()->dcm_ki_acc / 10000.0f;
    imuRuntimeConfig.dcm_kp_mag = imuConfig()->dcm_kp_mag / 10000.0f;
    imuRuntimeConfig.dcm_ki_mag = imuConfig()->dcm_ki_mag / 10000.0f;
    imuRuntimeConfig.small_angle = imuConfig()->small_angle;
    /* Precompute the Mahony anti-windup clamp.  The PID loop reads this value
     * 1000× per second; the kP gains only change when the user saves settings,
     * so computing it here (called once per save) avoids one add, one multiply,
     * and one divide on every PID cycle. */
    imuRuntimeConfig.dcm_i_limit = DEGREES_TO_RADIANS(2.0f) * (imuRuntimeConfig.dcm_kp_acc + imuRuntimeConfig.dcm_kp_mag) * 0.5f;
}
```

`imuConfigure()` dipanggil dari `activateConfig()` (`src/main/fc/config.c:337`), yaitu saat boot dan setiap kali setting disimpan.

```c
// src/main/flight/imu.c:270-283
static bool imuUseFastGains(void)
{
    return !ARMING_FLAG(ARMED) && millis() < 20000;
}

static float imuGetPGainScaleFactor(void)
{
    if (imuUseFastGains()) {
        return 10.0f;
    }
    else {
        return 1.0f;
    }
}
```

### `imuCalculateEstimatedAttitude`: memilih sumber koreksi

Fungsi ini memutuskan sumber yang dipakai: akselerometer, magnetometer, COG, dan percepatan GPS. `canUseMAG` bernilai benar jika sensor mag terdeteksi dan sehat (`src/main/flight/imu.c:797`). `USE_MAG` didefinisikan per target di `target.h`, misalnya `src/main/target/MATEKF405SE/target.h:69`. `USE_GPS` didefinisikan untuk semua target (`src/main/target/common.h:54`), jadi cabang `#if defined(USE_GPS)` di bawah ini yang ter-compile.

```c
// src/main/flight/imu.c:815-848
    if (canUseCOG) {
        if (gpsHeadingInitialized) {
            float courseOverGround = DECIDEGREES_TO_RADIANS(gpsSol.groundCourse);
            while (courseOverGround >  M_PIf) courseOverGround -= (2.0f * M_PIf);
            while (courseOverGround < -M_PIf) courseOverGround += (2.0f * M_PIf);
            // William Premerlani and Paul Bizard, Direction Cosine Matrix IMU - Eqn. 22-23
            // (Rxx; Ryx) - measured (estimated) heading vector (EF)
            // (-cos(COG), sin(COG)) - reference heading vector (EF)
            vCOG.x = -cos_approx(courseOverGround); // the x axis of accerometer is pointing tail
            vCOG.y = sin_approx(courseOverGround);
            vCOG.z = 0;
            useCOG = true;
        }
        else if (!canUseMAG) {
            // Re-initialize quaternion from known Roll, Pitch and GPS heading
            imuComputeQuaternionFromRPY(attitude.values.roll, attitude.values.pitch, gpsSol.groundCourse);
            gpsHeadingInitialized = true;

            // Force reset of heading hold target
            resetHeadingHoldTarget(DECIDEGREES_TO_DEGREES(attitude.values.yaw));
        }
    } else if (!ARMING_FLAG(ARMED)) {
        if (STATE(AIRPLANE)) {
            gpsHeadingInitialized = false;  // required for fixed wing flight detection to work correctly
        } else if (!sensors(SENSOR_MAG) && STATE(CALIBRATE_MAG)) {
            // When no compass available allow yaw to be set to 0 (North) as required using compass calibration stick command
            DISABLE_STATE(CALIBRATE_MAG);
            beeper(BEEPER_ACTION_SUCCESS);

            // Re-initialize quaternion from known Roll, Pitch with yaw set to 0 (North)
            imuComputeQuaternionFromRPY(attitude.values.roll, attitude.values.pitch, 0);
            gpsHeadingInitialized = true;
        }
    }
```

1. Jika ada GPS heading yang valid (fix dengan ≥ 6 satelit atau `GPS_ESTIMATED_FIX`, **dan** `gpsSol.groundSpeed` ≥ 300 cm/s = 3 m/s, `src/main/io/gps.c:651-656`) dan heading sudah diinisialisasi, COG diubah ke vektor (−cos COG, sin COG, 0). Tanda minus pada X mengikuti konvensi sumbu INAV (komentar di baris 823).
2. Jika heading belum diinisialisasi dan **tidak ada mag**, quaternion langsung disusun ulang dari roll dan pitch saat ini dengan yaw = `gpsSol.groundCourse` (`src/main/flight/imu.c:246-267`), dan target heading hold di-reset. Pada multirotor tanpa mag, ini terjadi pertama kali quad bergerak ≥ 3 m/s dengan fix, bukan saat fix didapat dan bukan saat diam. Sesudah itu yaw hanya terkoreksi saat w_cog > 0 (terbang ≥ 4 m/s dan miring ≥ 10°).
3. Tanpa GPS heading yang valid dan belum armed: cabang ini berjalan setiap kali tidak ada GPS heading valid, termasuk saat GPS punya fix tetapi quad diam atau bergerak < 3 m/s. Cabang `STATE(AIRPLANE)` hanya untuk fixed-wing. Untuk multirotor tanpa sensor mag, perintah stik kalibrasi kompas mengatur yaw = 0 (utara). Ini juga berlaku untuk quad dengan GPS yang sedang diam.

```c
// src/main/flight/imu.c:850-860
    imuCalculateFilters(dT);

    // centrifugal force compensation
    static fpVector3_t vEstcentrifugalAccelBF_velned;
    static fpVector3_t vEstcentrifugalAccelBF_turnrate;
    float acc_ignore_slope_multipiler = 1.0f; // when using gps centrifugal_force_compensation, AccelerometerWeightRateIgnore slope will be multiplied by this value

    if (isGPSTrustworthy()) {
        imuCalculateGPSacceleration(&vCOGAcc, &vEstcentrifugalAccelBF_velned, &acc_ignore_slope_multipiler);
        useCOGAcc = true; //currently only for multicopter
    }
```

`imuCalculateFilters()` menjalankan PT1 3 Hz pada laju putar, percepatan, dan vektor heading (`src/main/flight/imu.c:685-700`). Salinan terfilter ini hanya dipakai untuk **menghitung bobot**, bukan untuk integrasi. GPS dianggap "dipercaya" jika sensor ada, fix, dan ≥ 6 satelit, atau jika status `GPS_ESTIMATED_FIX` aktif (`src/main/flight/imu.c:343-350`, `USE_GPS_FIX_ESTIMATION` didefinisikan di `src/main/target/common.h:59`). Berbeda dengan GPS heading, syarat ini tidak menuntut kecepatan minimum. Dalam kasus itu, percepatan GPS dihitung:

```c
// src/main/flight/imu.c:702-725
static void imuCalculateGPSacceleration(fpVector3_t *vEstAccelEF,fpVector3_t *vEstcentrifugalAccelBF, float *acc_ignore_slope_multipiler)
{
    static rtcTime_t lastGPSNewDataTime = 0;
    static bool lastGPSHeartbeat;
    static fpVector3_t lastGPSvel;

    const fpVector3_t currentGPSvel = {.v = {gpsSol.velNED[X], gpsSol.velNED[Y], gpsSol.velNED[Z]}}; // cm/s gps speed
    const rtcTime_t currenttime = millis();

    // on first gps data acquired, time_delta_ms will be large, vEstcentrifugalAccelBF will be minimal to disable the compensation
    rtcTime_t time_delta_ms = currenttime - lastGPSNewDataTime;
    if (lastGPSHeartbeat != gpsSol.flags.gpsHeartbeat && time_delta_ms > 0) {
        // on new gps frame, update accEF and estimate centrifugal accleration
        vEstAccelEF->x = -(currentGPSvel.x - lastGPSvel.x) / (MS2S(time_delta_ms)); // the x axis of accerometer is pointing backward
        vEstAccelEF->y = (currentGPSvel.y - lastGPSvel.y) / (MS2S(time_delta_ms));
        vEstAccelEF->z = (currentGPSvel.z - lastGPSvel.z) / (MS2S(time_delta_ms));
        // Calculate estimated centrifugal accleration vector in body frame
        quaternionRotateVector(vEstcentrifugalAccelBF, vEstAccelEF, &orientation); // EF -> BF
        lastGPSNewDataTime = currenttime;
        lastGPSvel = currentGPSvel;
    }
    lastGPSHeartbeat = gpsSol.flags.gpsHeartbeat;
    *acc_ignore_slope_multipiler = 4.0f;
}
```

1. Percepatan bumi = selisih kecepatan NED (cm/s) dibagi selang waktu antar frame GPS (s), dalam cm/s². Ia hanya dihitung ulang saat ada frame GPS baru (bit `gpsHeartbeat` berganti, `src/main/io/gps.c:405`), jadi nilainya bertahan di antara frame GPS (biasanya 5-10 Hz).
2. Tanda X dibalik sesuai konvensi sumbu akselerometer INAV (komentar di baris 715).
3. Vektor itu diputar ke kerangka badan untuk kompensasi, dan pengali laju putar diset ke 4.

### Kompensasi gaya inersia

```c
// src/main/flight/imu.c:862-891
    if (STATE(AIRPLANE)) {
        imuCalculateTurnRateacceleration(&vEstcentrifugalAccelBF_turnrate, dT, &acc_ignore_slope_multipiler);
    }

    if (imuConfig()->inertia_comp_method == COMPMETHOD_ADAPTIVE && isGPSTrustworthy() && STATE(AIRPLANE)) {
        //pick the best centrifugal acceleration between velned and turnrate
        fpVector3_t compensatedGravityBF_velned;
        vectorAdd(&compensatedGravityBF_velned, &imuMeasuredAccelBF, &vEstcentrifugalAccelBF_velned);
        float velned_error = fabsf(fast_fsqrtf(vectorNormSquared(&compensatedGravityBF_velned)) - GRAVITY_CMSS);

        fpVector3_t compensatedGravityBF_turnrate;
        vectorAdd(&compensatedGravityBF_turnrate, &imuMeasuredAccelBF, &vEstcentrifugalAccelBF_turnrate);
        float turnrate_error = fabsf(fast_fsqrtf(vectorNormSquared(&compensatedGravityBF_turnrate)) - GRAVITY_CMSS);

        compensatedGravityBF = velned_error > turnrate_error ? compensatedGravityBF_turnrate : compensatedGravityBF_velned;
    }
    else if (((imuConfig()->inertia_comp_method == COMPMETHOD_VELNED) || (imuConfig()->inertia_comp_method == COMPMETHOD_ADAPTIVE)) && isGPSTrustworthy())
    {
        //velned centrifugal force compensation, quad will use this method
        vectorAdd(&compensatedGravityBF, &imuMeasuredAccelBF, &vEstcentrifugalAccelBF_velned);
    }
    else if (STATE(AIRPLANE))
    {
        //turnrate centrifugal force compensation
        vectorAdd(&compensatedGravityBF, &imuMeasuredAccelBF, &vEstcentrifugalAccelBF_turnrate);
    }
    else
    {
        compensatedGravityBF = imuMeasuredAccelBF;
    }
```

Blok `if (STATE(AIRPLANE))` di awal, cabang pertama rantai (`ADAPTIVE` + `STATE(AIRPLANE)`), dan cabang `else if (STATE(AIRPLANE))` hanya untuk fixed-wing. Untuk multirotor dengan default `ahrs_inertia_comp_method` = ADAPTIVE (`src/main/fc/settings.yaml:1577`):

- **GPS dipercaya** → cabang kedua: `compensatedGravityBF` = acc + percepatan dari GPS (keduanya cm/s², kerangka badan). Sisa yang diharapkan adalah gravitasi murni.
- **Tanpa GPS** → cabang terakhir: acc apa adanya.

### Bobot akselerometer dan pemanggilan Mahony

```c
// src/main/flight/imu.c:899-913
    float accWeight = imuGetPGainScaleFactor() * imuCalculateAccelerometerWeightNearness(&compensatedGravityBF);
    accWeight = accWeight * imuCalculateAccelerometerWeightRateIgnore(acc_ignore_slope_multipiler);
    const bool useAcc = (accWeight > 0.001f);

    const float magWeight = imuGetPGainScaleFactor() * 1.0f;
    fpVector3_t measuredMagBF = {.v = {mag.magADC[X], mag.magADC[Y], mag.magADC[Z]}};
    imuMahonyAHRSupdate(dT, &imuMeasuredRotationBF,
                            useAcc ? &compensatedGravityBF : NULL,
                            useMag ? &measuredMagBF : NULL,
                            useCOG ? &vCOG : NULL,
                            useCOGAcc ? &vCOGAcc : NULL,
                            accWeight,
                            magWeight);
    imuUpdateTailSitter();
    imuUpdateEulerAngles();
```

1. w_acc = faktor_gain (10 atau 1) × w_norm × w_rate.
2. Jika w_acc ≤ 0,001, pointer acc diberi `NULL` dan langkah roll/pitch dilewati.
3. `magWeight` hanya berisi faktor gain. Bobot kedekatan medan dihitung di dalam Mahony.
4. Gyro yang diberikan adalah `imuMeasuredRotationBF`, yaitu gyro penuh tanpa PT1 3 Hz.
5. `imuUpdateTailSitter()` hanya mengubah sesuatu pada tailsitter VTOL. Untuk quad, fungsi ini tidak berbuat apa-apa.

Kedua fungsi bobot:

```c
// src/main/flight/imu.c:639-646
static float imuCalculateAccelerometerWeightNearness(fpVector3_t* accBF)
{
    fpVector3_t accBFNorm;
    vectorScale(&accBFNorm, accBF, 1.0f / GRAVITY_CMSS);
    const float accMagnitudeSq = vectorNormSquared(&accBFNorm);
    const float accWeight_Nearness = bellCurve(fast_fsqrtf(accMagnitudeSq) - 1.0f, MAX_ACC_NEARNESS);
    return accWeight_Nearness;
}
```

```c
// src/main/flight/imu.c:665-683
    // Default - don't apply rate/ignore scaling
    float accWeight_RateIgnore = 1.0f;

    if (ARMING_FLAG(ARMED) && imuConfig()->acc_ignore_rate) {
        float rotRateMagnitude = fast_fsqrtf(vectorNormSquared(&imuMeasuredRotationBFFiltered));
        rotRateMagnitude = rotRateMagnitude / (acc_ignore_slope_multipiler + 0.001f);

        if (imuConfig()->acc_ignore_slope) {
            const float rateSlopeMin = DEGREES_TO_RADIANS((imuConfig()->acc_ignore_rate - imuConfig()->acc_ignore_slope));
            const float rateSlopeMax = DEGREES_TO_RADIANS((imuConfig()->acc_ignore_rate + imuConfig()->acc_ignore_slope));

            accWeight_RateIgnore = scaleRangef(constrainf(rotRateMagnitude, rateSlopeMin, rateSlopeMax), rateSlopeMin, rateSlopeMax, 1.0f, 0.0f);
        } else if (rotRateMagnitude > DEGREES_TO_RADIANS(imuConfig()->acc_ignore_rate)) {
            accWeight_RateIgnore = 0.0f;
        }
    }

    return accWeight_RateIgnore;
}
```

`imuMeasuredRotationBFFiltered` dalam rad/s dan ambangnya juga diubah ke rad/s di baris 673-674, jadi satuannya konsisten. Sebaliknya, pembagian `rotRateMagnitude / (m + 0,001)` berarti ambang efektif menjadi `rate × (m + 0,001)`, bukan tepat `rate × m`, tetapi selisihnya 0,1%.

```c
// src/main/flight/imu.c:352-368
static float imuCalculateMcCogWeight(void)
{
    //used when flying stright. 1G acceleration
    float wCoG = imuCalculateAccelerometerWeightNearness(&imuMeasuredAccelBFFiltered);
    float rotRateMagnitude = fast_fsqrtf(vectorNormSquared(&imuMeasuredRotationBFFiltered));
    const float rateSlopeMax = DEGREES_TO_RADIANS((imuConfig()->acc_ignore_rate)) * 4.0f;
    wCoG *= scaleRangef(constrainf(rotRateMagnitude, 0.0f, rateSlopeMax), 0.0f, rateSlopeMax, 1.0f, 0.0f);
    return wCoG;
}
static float imuCalculateMcCogAccWeight(void)
{
    fpVector3_t accBFNorm;
    vectorScale(&accBFNorm, &imuMeasuredAccelBFFiltered, 1.0f / GRAVITY_CMSS);
    float wCoGAcc = constrainf((accBFNorm.z - 1.0f) * 2.0f, 0.0f, 1.0f); //z direction is verified via SITL
    wCoGAcc = wCoGAcc * imuCalculateAccelerometerWeightRateIgnore(4.0f); //reduce weight when fast angular rate, gps acc is considered lagging
    return wCoGAcc;
}
```

### `imuMahonyAHRSupdate`: awal

```c
// src/main/flight/imu.c:370-389
static void imuMahonyAHRSupdate(float dt, const fpVector3_t * gyroBF, const fpVector3_t * accBF, const fpVector3_t * magBF, const fpVector3_t * vCOG, const fpVector3_t * vCOGAcc, float accWScaler, float magWScaler)
{
    STATIC_FASTRAM fpVector3_t vGyroDriftEstimate = { 0 };

    /* Opt 5: snapshot prevOrientation every 100 PID cycles instead of every cycle.
     * The snapshot is only used by the fault-recovery path in
     * imuCheckAndResetOrientationQuaternion(), which should never fire in normal
     * flight.  Copying 4 floats 1000×/s just to support a near-zero-probability
     * reset path is wasteful; 100 ms staleness is a safe recovery point. */
    static uint8_t prevOrientationSnapshotCount = 0;
    static fpQuaternion_t prevOrientation = { .q0 = 1.0f };  // identity quaternion safe default
    if (++prevOrientationSnapshotCount >= 100) {
        prevOrientationSnapshotCount = 0;
        prevOrientation = orientation;
    }

    fpVector3_t vRotation = *gyroBF;

    /* Calculate general spin rate (rad/s) */
    const float spin_rate_sq = vectorNormSquared(&vRotation);
```

1. `vGyroDriftEstimate` adalah integrator I (perkiraan bias gyro, rad/s), statis, satu untuk ketiga sumbu, dan dipakai bersama oleh koreksi acc dan mag/COG.
2. Salinan quaternion untuk pemulihan error diambil setiap 100 panggilan. Komentarnya menyebut 100 ms (anggapan 1 kHz). Pada 2000 Hz, jaraknya 50 ms.
3. `spin_rate_sq` dihitung dari gyro mentah (belum dikoreksi), dalam (rad/s)².

### Langkah 1: yaw dari magnetometer

Blok yaw dijalankan jika setidaknya satu dari mag, COG, atau percepatan GPS diberikan (`src/main/flight/imu.c:393-396`).

```c
// src/main/flight/imu.c:401-433
        if (magBF && vectorNormSquared(magBF) > 0.01f) {
            wMag *= bellCurve((fast_fsqrtf(vectorNormSquared(magBF)) - 1024.0f) / 1024.0f, MAX_MAG_NEARNESS);
            fpVector3_t vMag;

            // For magnetometer correction we make an assumption that magnetic field is perpendicular to gravity (ignore Z-component in EF).
            // This way magnetic field will only affect heading and wont mess roll/pitch angles

            // (hx; hy; 0) - measured mag field vector in EF (assuming Z-component is zero)
            // This should yield direction to magnetic North (1; 0; 0)
            quaternionRotateVectorInv(&vMag, magBF, &orientation);    // BF -> EF

            // Ignore magnetic inclination
            vMag.z = 0.0f;

            // We zeroed out vMag.z -  make sure the whole vector didn't go to zero
            if (vectorNormSquared(&vMag) > 0.01f) {
                // Normalize to unit vector
                vectorNormalize(&vMag, &vMag);

#ifdef USE_SIMULATOR
            if (ARMING_FLAG(SIMULATOR_MODE_HITL) || ARMING_FLAG(SIMULATOR_MODE_SITL)) {
                imuSetMagneticDeclination(0);
            }
#endif

                // Reference mag field vector heading is Magnetic North in EF. We compute that by rotating True North vector by declination and assuming Z-component is zero
                // magnetometer error is cross product between estimated magnetic north and measured magnetic north (calculated in EF)
                vectorCrossProduct(&vMagErr, &vMag, &vCorrectedMagNorth);

                // Rotate error back into body frame
                quaternionRotateVector(&vMagErr, &vMagErr, &orientation);
            }
        }
```

1. Bobot Gauss terhadap norma medan, dengan acuan 1024.
2. Vektor medan diputar ke kerangka bumi, komponen Z dibuang. Jika sisa mendatarnya terlalu kecil (medan hampir vertikal), koreksi dilewati.
3. Blok `#ifdef USE_SIMULATOR` ter-compile di semua target, tetapi kondisinya hanya benar di mode simulator. Di board sungguhan, ia tidak berbuat apa-apa.
4. Error = ukuran × acuan, di kerangka bumi, lalu diputar ke kerangka badan.

### Langkah 1: yaw dari arah GPS

```c
// src/main/flight/imu.c:435-445
            fpVector3_t vCoGlocal = { .v = { 0.0f, 0.0f, 0.0f } };
            fpVector3_t vForward = { .v = { 0.0f, 0.0f, 0.0f } };
            //vForward as trust vector
            if (STATE(MULTIROTOR) && (!isMixerTransitionMixing)){
                vForward.z = 1.0f;
            } else {
                vForward.x = 1.0f;
            }
            fpVector3_t vHeadingEF;
            // Rotate Forward vector from BF to EF - will yield Heading vector in Earth frame
            quaternionRotateVectorInv(&vHeadingEF, &vForward, &orientation);
```

```c
// src/main/flight/imu.c:446-461
            if (vCOG) {
                vCoGlocal = *vCOG;
                float airSpeed = gpsSol.groundSpeed;
    #if defined(USE_WIND_ESTIMATOR)
                // remove wind elements in vCoGlocal for better heading estimation
                if (isEstimatedWindSpeedValid() && imuConfig()->gps_yaw_windcomp) {
                    vectorScale(&vCoGlocal, &vCoGlocal, gpsSol.groundSpeed);
                    vCoGlocal.x += getEstimatedWindSpeed(X);
                    vCoGlocal.y -= getEstimatedWindSpeed(Y);
                    airSpeed = fast_fsqrtf(vectorNormSquared(&vCoGlocal));
                }
    #endif
                wCoG *= scaleRangef(constrainf((airSpeed+gpsSol.groundSpeed) / 2.0f, 400.0f, 1000.0f), 400.0f, 1000.0f, 0.0f, 1.0f);
            } else { //vCOG is not avaliable and vCOGAcc is avaliable, set the weight of vCOG to zero
                wCoG = 0.0f;
            }
```

`gpsSol.groundSpeed` dalam cm/s, sehingga 400 dan 1000 adalah 4 m/s dan 10 m/s. Cabang `USE_WIND_ESTIMATOR` tidak aktif pada multirotor (lihat Matematika).

```c
// src/main/flight/imu.c:462-477
            if (STATE(MULTIROTOR)) {
                //when multicopter`s orientation or speed is changing rapidly. less weight on gps heading
                wCoG *= imuCalculateMcCogWeight();
                //handle acc based vector
                if (vCOGAcc) {
                    float wCoGAcc = imuCalculateMcCogAccWeight();//stronger weight on acc if body frame z axis greate than 1G
                    if (wCoGAcc > wCoG){
                        //when copter is accelerating use gps acc vector instead of gps speed vector
                        wCoG = wCoGAcc;
                        vCoGlocal = *vCOGAcc;
                    }
                }
                //scale according to multirotor`s tilt angle
                wCoG *= scaleRangef(constrainf(vHeadingEF.z, COS20DEG, COS10DEG), COS20DEG, COS10DEG, 1.0f, 0.0f);
                // Inverted flight relies on the existing tilt scaling(scaleRangef); there is no extra handling here
            }
```

```c
// src/main/flight/imu.c:478-491
            vHeadingEF.z = 0.0f;

            // We zeroed out vHeadingEF.z -  make sure the whole vector didn't go to zero
            if (vectorNormSquared(&vHeadingEF) > 0.01f  && vectorNormSquared(&vCoGlocal) > 0.01f) {
                // Normalize to unit vector
                vectorNormalize(&vHeadingEF, &vHeadingEF);
                vectorNormalize(&vCoGlocal, &vCoGlocal);

                // error is cross product between reference heading and estimated heading (calculated in EF)
                vectorCrossProduct(&vCoGErr, &vCoGlocal, &vHeadingEF);

                // Rotate error back into body frame
                quaternionRotateVector(&vCoGErr, &vCoGErr, &orientation);
            }
```

*Catatan penulis:* hanya `vHeadingEF.z` yang dinolkan. Jika acuan berasal dari `vCOGAcc` (percepatan GPS), komponen Z-nya (percepatan vertikal GPS) tidak dinolkan sebelum perkalian silang, sehingga error bisa punya komponen di luar sumbu yaw yang ikut menggeser roll/pitch dengan gain Kp_mag. Komponen Z itu adalah Δv_down/Δt dari GPS (`src/main/flight/imu.c:717`), dalam konvensi NED (Z ke bawah), sedangkan kerangka bumi IMU memakai Z ke atas (`src/main/flight/imu.c:69-73`). Gerbang bobotnya (miring > 10° dan a_z badan > 1 g, penuh di ≥ 20° dan ≥ 1,5 g) justru kasus *punch-out* atau menanjak agresif, saat percepatan vertikal GPS besar. Perkiraan penulis: pada 1,5 g dan miring 20°, percepatan mendatar ≈ 1,5 × sin 20° = 0,51 g dan vertikal ≈ 1,5 × cos 20° − 1 = 0,41 g, sehingga z ternormalisasi ≈ 0,63. Kebocoran ke roll/pitch ≈ Kp_mag × 0,63 ≈ 0,126 rad/s ≈ **7 deg/s**, sementara bobot akselerometer pada 1,5 g hanya ≈ 0,044, sehingga hampir tidak ada yang menahannya. Angka ini belum diverifikasi dengan log. Jalur COG kecepatan tidak punya masalah ini karena Z-nya selalu 0 (`src/main/flight/imu.c:825`).

### Langkah 1: P dan I untuk heading

```c
// src/main/flight/imu.c:493-511
        fpVector3_t vErr = { .v = { 0.0f, 0.0f, 0.0f } };
        vectorScale(&vMagErr, &vMagErr, wMag);
        vectorScale(&vCoGErr, &vCoGErr, wCoG);
        vectorAdd(&vErr, &vMagErr, &vCoGErr);
        // Compute and apply integral feedback if enabled
        if (imuRuntimeConfig.dcm_ki_mag > 0.0f) {
            // Stop integrating if spinning beyond the certain limit
            if (spin_rate_sq < sq(DEGREES_TO_RADIANS(SPIN_RATE_LIMIT))) {
                fpVector3_t vTmp;

                // integral error scaled by Ki
                vectorScale(&vTmp, &vErr, imuRuntimeConfig.dcm_ki_mag * magWScaler * dt);
                vectorAdd(&vGyroDriftEstimate, &vGyroDriftEstimate, &vTmp);
            }
        }

        // Calculate kP gain and apply proportional feedback
        vectorScale(&vErr, &vErr, imuRuntimeConfig.dcm_kp_mag * magWScaler);
        vectorAdd(&vRotation, &vRotation, &vErr);
```

### Langkah 2: roll dan pitch dari akselerometer

```c
// src/main/flight/imu.c:516-548
    if (accBF) {
        fpVector3_t vEstGravity, vAcc, vErr;

        /* Opt 1: imuComputeRotationMatrix() is called at the END of every
         * imuMahonyAHRSupdate() and keeps rMat in sync with orientation.
         * Rotating the constant unit-gravity vector {0,0,1} from EF to BF by
         * the current orientation quaternion yields exactly the third row of rMat
         * (rMat[2][0..2]).  Reading those three floats replaces a quaternionRotateVector()
         * call that costs 2× quaternionMultiply = ~32 multiplies + 24 adds. */
        vEstGravity.x = rMat[2][0];
        vEstGravity.y = rMat[2][1];
        vEstGravity.z = rMat[2][2];

        // Error is sum of cross product between estimated direction and measured direction of gravity
        vectorNormalize(&vAcc, accBF);
        vectorCrossProduct(&vErr, &vAcc, &vEstGravity);

        // Compute and apply integral feedback if enabled
        if (imuRuntimeConfig.dcm_ki_acc > 0.0f) {
            // Stop integrating if spinning beyond the certain limit
            if (spin_rate_sq < sq(DEGREES_TO_RADIANS(SPIN_RATE_LIMIT))) {
                fpVector3_t vTmp;

                // integral error scaled by Ki
                vectorScale(&vTmp, &vErr, imuRuntimeConfig.dcm_ki_acc * accWScaler * dt);
                vectorAdd(&vGyroDriftEstimate, &vGyroDriftEstimate, &vTmp);
            }
        }

        // Calculate kP gain and apply proportional feedback
        vectorScale(&vErr, &vErr, imuRuntimeConfig.dcm_kp_acc * accWScaler);
        vectorAdd(&vRotation, &vRotation, &vErr);
    }
```

1. Arah "atas" perkiraan dibaca langsung dari baris ketiga `rMat` (lihat [Matematika](#quaternion-matriks-rotasi-dan-arah-gravitasi)). `rMat` selalu sinkron karena dihitung ulang di akhir setiap update.
2. `accBF` di sini adalah `compensatedGravityBF` dalam cm/s². Normalisasi membuat satuannya hilang, jadi hanya arahnya yang dipakai. Besarnya sudah dipakai untuk bobot.
3. e = â × v̂. I diintegralkan (Ki × w × Δt) hanya jika berputar < 20 deg/s, lalu P (Kp × w) ditambahkan ke laju.

### Anti-windup dan integrasi

```c
// src/main/flight/imu.c:549-558
    // Anti wind-up
    /* Opt 4: dcm_i_limit is computed once in imuConfigure() (called on settings save),
     * not recomputed each PID cycle.  The kP gains do not change at runtime. */
    const float i_limit = imuRuntimeConfig.dcm_i_limit;
    vGyroDriftEstimate.x = constrainf(vGyroDriftEstimate.x, -i_limit, i_limit);
    vGyroDriftEstimate.y = constrainf(vGyroDriftEstimate.y, -i_limit, i_limit);
    vGyroDriftEstimate.z = constrainf(vGyroDriftEstimate.z, -i_limit, i_limit);

    // Apply gyro drift correction
    vectorAdd(&vRotation, &vRotation, &vGyroDriftEstimate);
```

```c
// src/main/flight/imu.c:560-567
    // Integrate rate of change of quaternion
    fpVector3_t vTheta;
    fpQuaternion_t deltaQ;

    vectorScale(&vTheta, &vRotation, 0.5f * dt);
    quaternionInitFromVector(&deltaQ, &vTheta);
    const float thetaMagnitudeSq = vectorNormSquared(&vTheta);

```

```c
// src/main/flight/imu.c:569-604
    if (thetaMagnitudeSq >= 1e-20f) {
        // Calculate quaternion delta:
        // Theta is a axis/angle rotation. Direction of a vector is axis, magnitude is angle/2.
        // Proper quaternion from axis/angle involves computing sin/cos, but the formula becomes numerically unstable as Theta approaches zero.
        // For near-zero cases we use the first 3 terms of the Taylor series expansion for sin/cos. We check if fourth term is less than machine precision -
        // then we can safely use the "low angle" approximated version without loss of accuracy.
        /* Opt 2: original condition was "thetaMagnitudeSq < sqrt(24e-6)".
         * Squaring both sides (both are non-negative) gives an equivalent
         * condition without a sqrt() call: thetaMagnitudeSq² < 24e-6. */
        if (thetaMagnitudeSq * thetaMagnitudeSq < 24.0e-6f) {
            quaternionScale(&deltaQ, &deltaQ, 1.0f - thetaMagnitudeSq / 6.0f);
            deltaQ.q0 = 1.0f - thetaMagnitudeSq / 2.0f;
        }
        else {
            const float thetaMagnitude = fast_fsqrtf(thetaMagnitudeSq);
            quaternionScale(&deltaQ, &deltaQ, sin_approx(thetaMagnitude) / thetaMagnitude);
            deltaQ.q0 = cos_approx(thetaMagnitude);
        }

        // Calculate final orientation and renormalize
        quaternionMultiply(&orientation, &orientation, &deltaQ);
        /* Opt 3: first-order Newton renormalization avoids sqrt() and 4 divides.
         * At 1 kHz the quaternion norm drifts by < 1e-6 per step, so normSq = 1 + ε
         * with |ε| ≪ 1.  The identity 1/sqrt(x) ≈ (3-x)/2 is accurate to O(ε²) ≈ 1e-12
         * — well within float precision.  imuCheckAndResetOrientationQuaternion() below
         * catches any catastrophic norm deviation that this approximation cannot correct. */
        {
            const float normSq = orientation.q0 * orientation.q0 + orientation.q1 * orientation.q1
                               + orientation.q2 * orientation.q2 + orientation.q3 * orientation.q3;
            const float scale = (3.0f - normSq) * 0.5f;
            orientation.q0 *= scale;
            orientation.q1 *= scale;
            orientation.q2 *= scale;
            orientation.q3 *= scale;
        }
    }
```

1. θ = ½·ω·Δt (radian, setengah sudut).
2. Jika rotasi praktis nol (|θ|² < 10⁻²⁰), quaternion tidak diubah.
3. Cabang Taylor dan cabang sin/cos seperti di [Matematika](#propagasi-quaternion-dari-gyro). Komentar "Opt 2" menjelaskan bahwa syarat aslinya |θ|² < √(24·10⁻⁶) dikuadratkan agar tidak perlu `sqrt`.
4. `orientation ⊗ deltaQ`: perkalian **dari kanan**, karena ω diukur di kerangka badan.
5. Normalisasi satu langkah Newton.

### Validasi quaternion

```c
// src/main/flight/imu.c:606-610
    // Check for invalid quaternion and reset to previous known good one
    imuCheckAndResetOrientationQuaternion(&prevOrientation, accBF);

    // Pre-compute rotation matrix from quaternion
    imuComputeRotationMatrix();
```

```c
// src/main/flight/imu.c:297-311
static bool imuValidateQuaternion(const fpQuaternion_t * quat)
{
    const float check = fabsf(quat->q0) + fabsf(quat->q1) + fabsf(quat->q2) + fabsf(quat->q3);

    if (!isnan(check) && !isinf(check)) {
        return true;
    }

    const float normSq = quaternionNormSqared(&orientation);
    if (normSq > (1.0f - 1e-6f) && normSq < (1.0f + 1e-6f)) {
        return true;
    }

    return false;
}
```

Jika quaternion berisi NaN atau tak hingga, INAV kembali ke salinan terakhir yang valid, atau, jika salinan itu juga rusak, menyusun quaternion dari akselerometer saja (`src/main/flight/imu.c:285-295`, `src/main/flight/imu.c:313-341`). *Catatan penulis:* `imuValidateQuaternion()` langsung mengembalikan `true` jika jumlah |q| hingga, jadi pemeriksaan norma di baris 305-308 hanya tercapai untuk NaN/tak hingga, dan saat itu memeriksa `orientation`, bukan argumen `quat`. Komentar di baris 315 menyebut "zero quaternion", tetapi quaternion nol tidak terdeteksi. Dalam praktik, normalisasi Newton tidak bisa menghasilkan nol dari quaternion yang hampir satuan.

### Matriks rotasi dan sudut Euler

```c
// src/main/flight/imu.c:140-164
STATIC_UNIT_TESTED void imuComputeRotationMatrix(void)
{
    float q1q1 = orientation.q1 * orientation.q1;
    float q2q2 = orientation.q2 * orientation.q2;
    float q3q3 = orientation.q3 * orientation.q3;

    float q0q1 = orientation.q0 * orientation.q1;
    float q0q2 = orientation.q0 * orientation.q2;
    float q0q3 = orientation.q0 * orientation.q3;
    float q1q2 = orientation.q1 * orientation.q2;
    float q1q3 = orientation.q1 * orientation.q3;
    float q2q3 = orientation.q2 * orientation.q3;

    rMat[0][0] = 1.0f - 2.0f * q2q2 - 2.0f * q3q3;
    rMat[0][1] = 2.0f * (q1q2 + -q0q3);
    rMat[0][2] = 2.0f * (q1q3 - -q0q2);

    rMat[1][0] = 2.0f * (q1q2 - -q0q3);
    rMat[1][1] = 1.0f - 2.0f * q1q1 - 2.0f * q3q3;
    rMat[1][2] = 2.0f * (q2q3 + -q0q1);

    rMat[2][0] = 2.0f * (q1q3 + -q0q2);
    rMat[2][1] = 2.0f * (q2q3 - -q0q1);
    rMat[2][2] = 1.0f - 2.0f * q1q1 - 2.0f * q2q2;
}
```

```c
// src/main/flight/imu.c:613-637
STATIC_UNIT_TESTED void imuUpdateEulerAngles(void)
{
#ifdef USE_SIMULATOR
	if ((ARMING_FLAG(SIMULATOR_MODE_HITL) && !SIMULATOR_HAS_OPTION(HITL_USE_IMU)) || (ARMING_FLAG(SIMULATOR_MODE_SITL) && imuUpdated)) {
		imuComputeQuaternionFromRPY(attitude.values.roll, attitude.values.pitch, attitude.values.yaw);
		imuComputeRotationMatrix();
	}
	else
#endif
	{
		/* Compute pitch/roll angles */
		attitude.values.roll = RADIANS_TO_DECIDEGREES(atan2_approx(rMat[2][1], rMat[2][2]));
		attitude.values.pitch = RADIANS_TO_DECIDEGREES((0.5f * M_PIf) - acos_approx(-rMat[2][0]));
		attitude.values.yaw = RADIANS_TO_DECIDEGREES(-atan2_approx(rMat[1][0], rMat[0][0]));
	}

    if (attitude.values.yaw < 0) attitude.values.yaw += 3600;

    /* Update small angle state */
    if (calculateCosTiltAngle() > smallAngleCosZ) {
        ENABLE_STATE(SMALL_ANGLE);
    } else {
        DISABLE_STATE(SMALL_ANGLE);
    }
}
```

1. `USE_SIMULATOR` didefinisikan untuk semua target (`src/main/target/common.h:181`), jadi cabang `#ifdef` inilah yang ter-compile. Kondisinya hanya benar di mode HITL/SITL. Di board sungguhan, `else` menjalankan blok rumus di baris 622-627.
2. Rumus roll/pitch/yaw seperti di [Matematika](#dari-quaternion-ke-rollpitchyaw-dalam-decidegree).
3. `SMALL_ANGLE` aktif jika cos(kemiringan) > cos(`small_angle`), default 25° (`src/main/flight/imu.c:182`, `src/main/fc/settings.yaml:1555`). Status ini dipakai untuk menolak arming saat quad miring.

```c
// src/main/flight/imu.c:967-970
float calculateCosTiltAngle(void)
{
    return 1.0f - 2.0f * sq(orientation.q1) - 2.0f * sq(orientation.q2);
}
```

### Getaran

```c
// src/main/sensors/acceleration.c:594-603
    // Calculate vibration levels
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        // filter accel at 5hz
        const float accFloorFilt = pt1FilterApply(&accVibeFloorFilter[axis], acc.accADCf[axis]);

        // calc difference from this sample and 5hz filtered value, square and filter at 2hz
        const float accDiff = acc.accADCf[axis] - accFloorFilt;
        acc.accVibeSq[axis] = pt1FilterApply(&accVibeFilter[axis], accDiff * accDiff);
    }
    acc.accVibe = fast_fsqrtf(acc.accVibeSq[X] + acc.accVibeSq[Y] + acc.accVibeSq[Z]);
```

```c
// src/main/flight/imu.c:924-936
void imuCheckVibrationLevels(void)
{
    fpVector3_t accVibeLevels;

    accGetVibrationLevels(&accVibeLevels);
    const uint32_t accClipCount = accGetClipCount();

    DEBUG_SET(DEBUG_VIBE, 0, accVibeLevels.x * 100);
    DEBUG_SET(DEBUG_VIBE, 1, accVibeLevels.y * 100);
    DEBUG_SET(DEBUG_VIBE, 2, accVibeLevels.z * 100);
    DEBUG_SET(DEBUG_VIBE, 3, accClipCount);
    // DEBUG_VIBE values 4-7 are used by NAV estimator
}
```

Untuk melihat nilai ini di INAV, set `debug_mode = VIBE` lalu rekam blackbox. Kanal 0-2 = getaran × 100 (jadi 100 = 1 g RMS), kanal 3 = jumlah clipping.

## Setting terkait

Semua default dari `src/main/fc/settings.yaml` 9.1.0. Daftar lengkap ada di [`docs/Settings.md` INAV](https://github.com/iNavFlight/inav/blob/9.1.0/docs/Settings.md).

| Setting CLI | Default | Satuan | Yang diubah di kode |
|---|---|---|---|
| `ahrs_dcm_kp` | 2000 (= Kp 0,2) | 1/s × 10000 | P koreksi acc (`src/main/flight/imu.c:168`, `src/main/flight/imu.c:546`) dan batas I (`src/main/flight/imu.c:177`). Default: `src/main/fc/settings.yaml:1535`. |
| `ahrs_dcm_ki` | 50 (= Ki 0,005) | 1/s² × 10000 | I koreksi acc (`src/main/flight/imu.c:169`, `src/main/flight/imu.c:540`). Default: `src/main/fc/settings.yaml:1540`. |
| `ahrs_dcm_kp_mag` | 2000 (= Kp 0,2) | 1/s × 10000 | P koreksi mag/COG (`src/main/flight/imu.c:170`, `src/main/flight/imu.c:510`) dan batas I. Default: `src/main/fc/settings.yaml:1545`. |
| `ahrs_dcm_ki_mag` | 50 (= Ki 0,005) | 1/s² × 10000 | I koreksi mag/COG (`src/main/flight/imu.c:171`, `src/main/flight/imu.c:504`). Default: `src/main/fc/settings.yaml:1550`. |
| `ahrs_acc_ignore_rate` | 15 deg/s | deg/s | Pusat rentang penurunan bobot acc (`src/main/flight/imu.c:673-677`) dan batas 4× untuk bobot COG (`src/main/flight/imu.c:357`). 0 mematikan penurunan bobot ini. Default: `src/main/fc/settings.yaml:1560`. |
| `ahrs_acc_ignore_slope` | 5 deg/s | deg/s | Setengah lebar rentang (`src/main/flight/imu.c:673-674`). 0 = ambang keras. Default: `src/main/fc/settings.yaml:1566`. |
| `ahrs_inertia_comp_method` | ADAPTIVE | enum | Multirotor dengan GPS: kompensasi VELNED (`src/main/flight/imu.c:878-882`). Default: `src/main/fc/settings.yaml:1577`. |
| `ahrs_gps_yaw_weight` | 100 % | % dari bobot mag | Bobot COG jika mag ada (`src/main/flight/imu.c:396`). Default: `src/main/fc/settings.yaml:1582`. |
| `ahrs_gps_yaw_windcomp` | ON | bool | Koreksi angin COG (`src/main/flight/imu.c:451`). Tidak berpengaruh pada multirotor karena estimasi angin hanya untuk fixed-wing. Default: `src/main/fc/settings.yaml:1572`. |
| `small_angle` | 25° | derajat | Ambang `SMALL_ANGLE` untuk arming (`src/main/flight/imu.c:182`, `src/main/flight/imu.c:632`). Default: `src/main/fc/settings.yaml:1555`. |
| `acc_lpf_hz` | 15 Hz | Hz | LPF akselerometer sebelum IMU (`src/main/sensors/acceleration.c:668-684`). Default: `src/main/fc/settings.yaml:468`. |
| `acc_lpf_type` | BIQUAD | enum | PT1 atau biquad untuk LPF acc (`src/main/sensors/acceleration.c:670`). Default: `src/main/fc/settings.yaml:473`. |
| `acc_notch_hz` | 0 Hz (mati) | Hz | Notch acc opsional (`src/main/sensors/acceleration.c:610-614`). Default: `src/main/fc/settings.yaml:456`. |
| `mag_declination` | 0 | format dddmm (derajat × 100 + menit) | Utara magnetik acuan (`src/main/flight/imu.c:194-200`). Default: `src/main/fc/settings.yaml:572`. |
| `looptime` | 500 µs | µs | Laju IMU = laju PID = 2000 Hz. Default: `src/main/fc/settings.yaml:240`. |

Konstanta yang tidak bisa diubah: `SPIN_RATE_LIMIT` 20 deg/s, `MAX_ACC_NEARNESS` 0,2 g, `MAX_MAG_NEARNESS` 0,25, cos 10° dan cos 20°, `IMU_ROTATION_LPF` 3 Hz (`src/main/flight/imu.c:80-85`), gain cepat 10× selama 20 s pertama sebelum arming (`src/main/flight/imu.c:270-283`).

## Yang dicek di firmware Anda

Kode ESP32 Anda belum tersedia, jadi pemeriksaan di bawah ditulis umum. Semua angka lulus/gagal di bagian [Prosedur uji](#prosedur-uji-dengan-log-serial) adalah **rekomendasi penulis**, bukan angka dari INAV. Angka pembanding INAV selalu ditandai dengan rujukan kodenya.

### Pemeriksaan kode

1. **Algoritma apa yang dipakai?** Cari di kode Anda:
   - `atan2(ay, az)` atau `atan2(ax, sqrt(ay*ay+az*az))` yang **langsung** dipakai sebagai sudut untuk PID → sudut akselerometer mentah. Ini tidak akan pernah stabil di quad yang bergetar: setiap getaran 0,2 g mendatar menjadi error ±11° (atan 0,2).
   - `angle = a*(angle + gyro*dt) + (1-a)*accAngle` → filter komplementer per sumbu (Euler). Bisa jalan untuk hover, tetapi salah saat yaw sambil miring (lihat uji 5).
   - Variabel `q0..q3`, `Kp`, `Ki`, `integralFB`/`exInt` → Mahony. `beta` dan gradien → Madgwick. Keduanya setara INAV secara konsep.
   - *Pembanding INAV:* Mahony berbasis quaternion, koreksi P+I (`src/main/flight/imu.c:370-611`).

2. **Bobot gyro vs akselerometer, dinyatakan sebagai konstanta waktu.** Ubah gain Anda ke τ (detik) supaya bisa dibandingkan:
   - Komplementer `a` pada laju loop f (Hz): τ = a / ((1 − a)·f). Contoh umum a = 0,98 pada 1000 Hz → τ = 0,98/(0,02 × 1000) = **0,049 s**. Itu 100× lebih percaya akselerometer daripada INAV.
   - Mahony: τ = 1/Kp. Implementasi `MahonyAHRS` yang populer di Arduino memakai `twoKpDef = 2*0.5`, yaitu Kp = 0,5 → τ = 2 s, 2,5× lebih percaya akselerometer daripada INAV saat terbang. Kp = 2 → τ = 0,5 s, setara gain cepat boot INAV.
   - Madgwick: langkah koreksi pada q̇ besarnya β, apa pun besar error-nya. Karena |q̇| = |ω|/2, itu setara laju koreksi ≈ 2β rad/s. β = 0,1 berarti ≈ 11,5 deg/s. Perkiraan penulis: β ≈ 0,01 (≈ 1 deg/s koreksi) setara INAV pada error ≈ 5° (0,2 × sin 5° = 0,017 rad/s).
   - *Pembanding INAV:* τ = 5 s saat armed (f_c = 0,032 Hz), 0,5 s selama 20 s pertama sebelum arming (`src/main/flight/imu.c:168`, `src/main/flight/imu.c:270-283`).
   - Jika τ Anda < 0,5 s saat terbang, getaran dan akselerasi akan bocor ke sudut. Ini bisa menjelaskan quad yang "goyang" di mode ANGLE padahal rate mode stabil. *Perkiraan penulis:* single-rotor Anda yang stabil mungkin jarang berakselerasi mendatar atau bergetar lebih sedikit di akselerometer, sehingga gain yang sama tidak terlihat bermasalah di sana.

3. **Apakah akselerometer diabaikan saat high-g atau berputar cepat?**
   - Cari pemeriksaan norma: `if (fabs(norm - 1.0) > X)` atau bobot Gauss. *Pembanding INAV:* bobot Gauss σ = 0,2 g, praktis 0 di luar 0,26-1,74 g (`src/main/flight/imu.c:639-646`, `src/main/flight/imu.c:901`).
   - Cari pemeriksaan laju putar. *Pembanding INAV:* tanpa GPS, bobot acc 1 → 0 antara 10 dan 20 deg/s laju putar total yang sudah dilewatkan PT1 3 Hz, hanya saat armed (`src/main/flight/imu.c:665-683`).
   - Jika tidak ada keduanya, akselerometer menarik sudut setiap kali quad bermanuver.

4. **Satuan dan Δt.**
   - Gyro dalam rad/s sebelum masuk Mahony/Madgwick (INAV: `src/main/sensors/gyro.c:420`). Salah satuan deg/s ↔ rad/s membuat sudut gyro 57× terlalu besar atau kecil. Uji 3 menangkap ini.
   - Δt adalah waktu **terukur** (`micros()` atau `esp_timer_get_time()`) antar update, bukan konstanta. *Pembanding INAV:* `src/main/flight/imu.c:941-943`.
   - Update IMU dijalankan untuk **setiap** sampel gyro yang dipakai PID, dengan gyro yang sama. *Pembanding INAV:* IMU 2000 Hz di task PID, memakai `gyro.gyroADCf` yang sama dengan PID (`src/main/fc/fc_core.c:955-958`). Jika IMU Anda berjalan 100 Hz dan hanya mengambil satu sampel gyro sesaat, getaran di atas 50 Hz akan ter-alias ke sudut.
   - Quaternion dinormalisasi setiap update (INAV: `src/main/flight/imu.c:595-603`).

5. **Batas suku I.** Jika Anda punya suku I (Mahony `integralFB`), apakah dibatasi, dan apakah dihentikan saat berputar cepat? *Pembanding INAV:* ±0,4 deg/s per sumbu, dihentikan di atas 20 deg/s (`src/main/flight/imu.c:177`, `src/main/flight/imu.c:536`, `src/main/flight/imu.c:552-555`). I tanpa batas bisa "belajar" bias palsu sebesar puluhan deg/s sesudah manuver panjang.

6. **Sudut awal.** Saat boot, apakah quaternion dimulai dari identitas dengan gain kecil? Jika ya dan board menyala miring 10°, dengan τ = 5 s sudut baru benar (< 0,5°) sesudah ≈ 15 s. *Pembanding INAV:* gain 10× selama 20 s pertama sebelum arming (`src/main/flight/imu.c:270-283`), atau isi quaternion awal dari akselerometer seperti `imuResetOrientationQuaternion()` (`src/main/flight/imu.c:285-295`).

7. **Satuan keluaran.** Pastikan PID sudut menerima derajat (atau radian) yang konsisten. INAV menyimpan decidegree lalu membaginya dengan 10 sebelum dipakai (`src/main/flight/imu.c:624-626`, `src/main/flight/pid.c:691`).

### Prosedur uji dengan log serial

**Persiapan.** Tambahkan satu baris log ke serial, **didesimasi** (jangan dikirim setiap iterasi loop): mis. setiap 20 ms (50 Hz), dari loop yang sama atau dari task lain yang membaca variabel bersama. Format CSV:

```
t_ms,roll_deg,pitch_deg,yaw_deg,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g,acc_weight
```

Pada 115200 baud, satu baris ≈ 80 karakter × 50 Hz = 4000 byte/s, masih di bawah ≈ 11 500 byte/s kapasitas port. `acc_weight` adalah bobot akselerometer yang benar-benar dipakai di iterasi itu (0 jika kode Anda tidak punya bobot). **Motor mati dan prop dilepas** untuk semua uji di bawah. Rekam ke file di PC (`pio device monitor > log.csv`, `screen -L`, atau sejenisnya).

Perlengkapan: meja datar, satu ganjal/bidang miring 30° (ukur dengan busur derajat atau aplikasi inklinometer ponsel yang ditempel di frame), dan spidol untuk menandai arah hidung di meja.

| Uji | Cara | Yang diukur dari log | Lulus (rekomendasi penulis) | Kalau gagal, kemungkinan penyebab |
|---|---|---|---|---|
| **1. Diam** | Nyalakan di meja datar, jangan disentuh 60 s. Buang 20 s pertama. | Roll/pitch: nilai rata-rata dan simpangan puncak-ke-puncak. Yaw: selisih awal-akhir per menit. | Roll/pitch rata-rata dalam ±1° dari 0, puncak-ke-puncak < 0,3°. Yaw bergeser < 2°/menit. | Offset lebih besar: kalibrasi acc ([bab 01](01-sensor-gyro-acc.md#kalibrasi-akselerometer-6-posisi)). Yaw hanyut: bias gyro Z, kalibrasi nol gyro ([bab 01](01-sensor-gyro-acc.md#kalibrasi-nol-gyro)). Noise besar: estimasi terlalu percaya acc (cek 2). |
| **2. Miring 30°, tahan** | Dari datar, letakkan di ganjal 30° (roll), tahan 30 s. Ulangi untuk roll ke sisi lain, pitch hidung naik, pitch hidung turun. | Rata-rata 10 s terakhir di ganjal, dibanding 30°. | \|sudut − 30°\| < 1,5° di keempat arah. Tanda sesuai yang diharapkan PID Anda (miring kanan → tanda roll yang sama dengan perintah stik roll kanan). Sumbu lain tetap dalam ±1°. | Error sama besar di semua arah: skala acc (gain kalibrasi). Error hanya satu arah: offset acc. Roll/pitch tertukar atau tanda salah: orientasi sensor ([bab 01](01-sensor-gyro-acc.md#orientasi-dua-tahap)). |
| **3. Miring cepat** | Dari datar, miringkan ke ganjal 30° dalam < 0,5 s, lalu diam. | Sudut 0,1 s sesudah gerakan berhenti, dan sudut 5 s sesudahnya. | Sudut 0,1 s sesudah berhenti sudah 30 ± 2°, dan tidak berubah lebih dari 1° dalam 5 s berikutnya. | Sudut naik pelan seperti eksponensial menuju 30°: integrasi gyro tidak bekerja atau skala gyro salah, sehingga sudut datang dari acc. Overshoot (mis. 35° lalu turun ke 30°): skala gyro terlalu besar. Error ≈ 57× atau 1/57×: tertukar deg/s dan rad/s. |
| **4. Guncang** | Di meja datar, pegang dan geser quad maju-mundur dan kiri-kanan **tanpa memiringkan**, ±5 cm, ≈ 3 Hz, selama 10 s. Lalu letakkan diam 10 s. | Simpangan roll/pitch maksimum selama guncangan, dan sudut 5 s sesudah diam. | Selama guncangan \|roll\|, \|pitch\| < 3°. 5 s sesudah diam < 0,5°. | Simpangan > 10°: τ terlalu kecil atau sudut acc mentah dipakai (cek 1, 2). Tidak kembali ke 0 sesudah diam: suku I belajar bias palsu (cek 5). |
| **5a. Putar yaw datar** | Tandai arah hidung. Putar quad di meja 360° searah jarum jam dengan ≈ 90-180 deg/s, 5 putaran, kembali tepat ke tanda. Ulangi berlawanan arah. | Yaw akhir − yaw awal. Roll/pitch selama dan sesudah putaran. | \|Δyaw\| < 9° sesudah 1800° (error skala < 0,5%). Roll/pitch tetap dalam ±1°. | Δyaw sebanding dengan sudut putar: skala gyro Z salah (datasheet MPU6050 menyebut toleransi sensitivitas awal ±3%, yaitu sampai 54° per 1800°). Roll/pitch ikut bergeser: sumbu gyro tidak sejajar sumbu acc, atau koreksi acc terlalu kuat saat berputar. |
| **5b. Putar yaw sambil miring** | Letakkan di ganjal 30° (roll). Putar ganjal beserta quad 360° di sekitar sumbu vertikal, ≈ 90 deg/s. | √(roll² + pitch²) sepanjang putaran. | Kemiringan total tetap 30 ± 2° sepanjang putaran, berpindah mulus dari roll ke pitch dan kembali. | Kemiringan total turun atau naik selama berputar: integrasi Euler naif per sumbu (bukan quaternion/DCM), atau akselerometer ditarik saat berputar tanpa bobot laju putar. |

Uji 3 dan 5 adalah yang paling cepat menunjukkan kesalahan integrasi gyro. Uji 4 paling cepat menunjukkan bobot akselerometer yang terlalu besar. Jika uji 1-5 lulus di meja tetapi quad tetap tidak stabil di mode ANGLE, ulangi uji 1 dan 4 dengan **motor menyala** (quad diikat, prop terpasang, throttle hover): simpangan yang muncul hanya dengan motor menyala adalah getaran yang bocor lewat akselerometer. Bandingkan RMS getaran Anda (hitung seperti INAV: PT1 5 Hz, kuadrat selisih, PT1 2 Hz, akar, `src/main/sensors/acceleration.c:594-603`). Patokan penulis: getaran per sumbu < 0,3 g RMS pada hover adalah build yang bersih. Estimator posisi INAV mulai menurunkan bobot acc di 1 g total (`src/main/navigation/navigation_pos_estimator.c:368`).
