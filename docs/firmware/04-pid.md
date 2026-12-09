# 04 - PID: loop sudut, loop rate, P/I/D/CD, anti-windup, TPA, heading hold, Smith predictor

Bab ini membedah pengendali PID multirotor INAV 9.1.0: bagaimana posisi stik menjadi target laju putar, bagaimana mode ANGLE menambahkan loop sudut di luar loop laju, bagaimana tiap suku P, I, D dan "FF" dihitung, dan dengan konstanta apa angka bulat di setting (`mc_p_roll = 40` dan seterusnya) diubah menjadi gain fisik. Bab ini juga membahas lapisan anti-windup yang membuat I tidak "meledak" saat motor jenuh, TPA, heading hold, dan Smith predictor. Inilah inti jawaban atas pertanyaan "kenapa INAV stabil".

Posisi PID di dalam satu iterasi loop ada di [urutan kanonik bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi), langkah 10: sesudah rantai filter gyro ([02-filter.md](02-filter.md)), IMU ([03-estimasi-sikap-imu.md](03-estimasi-sikap-imu.md)), dan perintah pilot, sebelum mixer ([05-mixer.md](05-mixer.md)). Urutan itu tidak diulang di sini.

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69). Hanya jalur multirotor (quad X) yang dibahas. Fungsi bersama yang punya cabang fixed-wing hanya dijelaskan jalur multirotornya, dengan satu kalimat bahwa cabang lain ada.

## Konsep

### Istilah yang dipakai

- **PID** (*Proportional-Integral-Derivative*): pengendali yang keluarannya adalah jumlah tiga suku. P sebanding dengan error sekarang, I sebanding dengan jumlah (integral) error di masa lalu, D sebanding dengan laju perubahan.
- **Setpoint** atau **target**: nilai yang diinginkan. Di loop laju, setpoint adalah laju putar yang diinginkan dalam deg/s (`rateTarget`).
- **Rate loop** (loop laju): PID yang membandingkan laju putar target dengan laju putar terukur gyro.
- **Angle loop** (loop sudut, *self-level*): pengendali yang membandingkan sudut target dengan sudut estimasi IMU, lalu menghasilkan target laju untuk rate loop.
- **Kaskade** (*cascade*): dua pengendali bertumpuk, keluaran pengendali luar menjadi setpoint pengendali dalam.
- **Windup**: I terus menumpuk saat aktuator (motor) sudah tidak bisa memberi lebih, sehingga ketika kondisi kembali normal I yang terlalu besar menyebabkan *overshoot* panjang. **Anti-windup** adalah mekanisme yang mencegahnya.
- **Saturasi**: motor sudah di batas atas atau bawah, sehingga koreksi tambahan tidak bisa dijalankan.
- **TPA** (*Throttle PID Attenuation*): pengurangan gain P dan D saat throttle tinggi.
- **Feedforward** (FF): suku yang dihitung dari setpoint saja, tanpa menunggu error. Di multirotor INAV, suku ini berbentuk **Control Derivative** (CD), turunan setpoint. Lihat [Empat suku](#empat-suku-rate-loop-multirotor).
- **ACRO** atau mode rate: tidak ada loop sudut, stik langsung menjadi target laju. **ANGLE**: stik menjadi target sudut. **HORIZON**: campuran keduanya.

### Kenapa kaskade: loop sudut di luar, loop laju di dalam

Quad adalah sistem dengan dua integrator: torsi motor menghasilkan **percepatan** sudut, percepatan diintegralkan menjadi **laju**, laju diintegralkan menjadi **sudut**. Gyro mengukur laju secara langsung, cepat, dan bersih, sedangkan sudut hanya tersedia sebagai estimasi IMU yang lebih lambat dan lebih berisik ([bab 03](03-estimasi-sikap-imu.md)).

Kaskade memanfaatkan struktur ini:

1. **Loop dalam (rate)** menutup loop pada sinyal yang paling cepat dan paling dekat ke aktuator: laju gyro. Ia bekerja pada bandwidth puluhan Hz dan menolak gangguan (angin, *propwash*, perbedaan motor) sebelum gangguan itu sempat menjadi error sudut. Integrator I di loop ini menghilangkan error laju tetap, misalnya akibat pusat massa yang tidak di tengah.
2. **Loop luar (angle)** hanya perlu memerintahkan "putar dengan laju sekian ke arah sudut target". Di INAV ia murni P (ditambah PT1), karena loop dalam sudah menjadi plant yang cepat dan "patuh". Bandwidth-nya beberapa Hz.

Dengan memisahkan keduanya, gain loop dalam bisa disetel sekali di mode ACRO, lalu loop sudut cukup satu gain. Pada PID sudut satu tingkat, satu set gain harus sekaligus menangani penolakan gangguan cepat dan pelacakan sudut lambat. Akibatnya di [Yang dicek di firmware Anda](#yang-dicek-di-firmware-anda).

Di INAV, loop laju **selalu** berjalan untuk ketiga sumbu, dalam mode apa pun. Loop sudut hanya ditambahkan untuk roll dan pitch saat mode ANGLE, HORIZON, atau ANGLEHOLD aktif (`src/main/flight/pid.c:1280-1300`). Yaw selalu laju, ditambah heading hold opsional di depannya.

### Diagram kaskade

```mermaid
flowchart LR
    S["Stik RC 1000-2000 µs"] -->|"deadband, expo<br/>fc_core.c:180-199"| RC["rcCommand ±500"]
    RC -->|"PT3 interpolasi RC<br/>rc_smoothing.c"| RCs["rcCommand halus"]
    RCs -->|"ACRO: ×rate×10/500"| RT["rateTarget (deg/s)"]
    RCs -->|"ANGLE: ×max_angle/500"| AT["angleTarget (decidegree)"]
    IMU["attitude.raw (decidegree)<br/>bab 03"] --> AE
    AT --> AE["error sudut (deg)"]
    AE -->|"× P_level/6,56 (1/s)<br/>batas ±rate×10, PT1 15 Hz"| RT
    HH["heading hold (yaw)<br/>error × P/30, batas 90 deg/s"] -.-> RT
    RT --> RL["rate loop per sumbu<br/>P + I + D + CD"]
    G["gyro.gyroADCf (deg/s)<br/>bab 02"] -->|"Smith predictor (default mati)"| RL
    RL -->|"batas ±500 (yaw ±400)"| AX["axisPID"]
    AX --> MX["mixer → motor<br/>05-mixer.md"]
    MX -.->|"motorMixRange (iterasi sebelumnya)"| RL
```

Panah putus-putus dari mixer kembali ke rate loop adalah umpan balik saturasi untuk anti-windup: `motorMixRange` dihitung oleh `mixTable()` di iterasi sebelumnya, lalu dibaca oleh `pidController()` di iterasi berikutnya (`src/main/flight/pid.c:1316`, `src/main/fc/fc_core.c:993-995`).

### Controller mana yang dipakai multirotor

`pid_type` default `AUTO` (`src/main/fc/settings.yaml:2324`). `pidInit()` memilih `PID_TYPE_PID` untuk semua platform selain pesawat, kapal, dan rover, lalu memasang `pidApplyMulticopterRateController` sebagai fungsi rate loop (`src/main/flight/pid.c:1392-1411`). Cabang `PID_TYPE_PIFF` (`pidApplyFixedWingRateController`, `src/main/flight/pid.c:844-896`) hanya untuk fixed-wing dan tidak dibahas. Bank gain yang dipakai adalah `bank_mc` (`src/main/flight/pid.c:1432-1434`).

### Empat suku rate loop multirotor

Keluaran rate loop multirotor per sumbu adalah (`src/main/flight/pid.c:934`):

`output = P + D + I + CD`, dibatasi ±500 untuk roll/pitch dan ±400 untuk yaw (`src/main/flight/pid.c:935`, `src/main/flight/pid.c:1505-1510`).

- **P pada error**: `P = kP · (rateTarget − gyroRate)` (`src/main/flight/pid.c:739`). Untuk yaw ada PT1 opsional `yaw_lpf_hz`, default 0 Hz yang berarti mati (`src/main/flight/pid.c:1381-1389`, `src/main/fc/settings.yaml:2039`).
- **I dengan anti-windup**: integral error laju, yang laju pertumbuhannya diredam oleh empat mekanisme dan nilainya dibatasi oleh dua batas. Lihat bagian berikut.
- **D pada pengukuran** (*derivative on measurement*): turunan gyro, bukan turunan error, lalu dikalikan faktor **D-boost** (`src/main/flight/pid.c:781-786`). Karena tidak memakai setpoint, D tidak melonjak saat stik disentak (*derivative kick*). LPF D-term (efektif biquad 110 Hz) dibahas di [bab 02](02-filter.md#rantai-d-term) dan tidak diulang.
- **CD (Control Derivative), yang di setting bernama "FF"**: field `FF` di bank multirotor diisi oleh setting `mc_cd_roll/pitch/yaw` (`src/main/fc/settings.yaml:1879`), dan dipakai sebagai `kCD`, sedangkan `kFF` dipaksa 0 (`src/main/flight/pid.c:596-597`). Jadi pada multirotor INAV 9.1.0 **tidak ada feedforward yang sebanding dengan setpoint**. Yang ada adalah suku yang sebanding dengan **turunan setpoint** (seberapa cepat stik digerakkan), difilter PT3 30 Hz (`src/main/flight/pid.c:923-929`). Efeknya mirip feedforward ala Betaflight: motor bereaksi saat stik mulai bergerak, sebelum error laju terbentuk.

Brief tugas menyebut "Feedforward (FF)". Kode 9.1.0 untuk multirotor tidak punya FF sebanding setpoint; yang ada adalah CD di atas. Bab ini mendokumentasikan CD.

### Anti-windup: tujuh lapis

I adalah suku yang paling berbahaya di quad: ia mengingat. Jika error besar bertahan lama karena motor jenuh (flip, *punch-out*, quad tersangkut di tanah), I menumpuk ratusan unit, dan setelah kondisi normal I itu membuat quad berbelok sendiri sampai I habis. INAV memasang beberapa lapis pertahanan di rate loop multirotor:

1. **I-term relax** (`mc_iterm_relax = RP`, `src/main/fc/settings.yaml:2264`): saat setpoint berubah cepat (stik digerakkan), laju pertumbuhan I dikurangi sampai nol. Alasannya, error selama manuver yang disengaja adalah keterlambatan respons, bukan gangguan tetap yang perlu dikoreksi I (`src/main/flight/pid.c:898-912`).
2. **Antigravity** (`src/main/flight/pid.c:939-941`): pengali laju I saat throttle berubah cepat. Dengan default `antigravity_gain = 1` (`src/main/fc/settings.yaml:2301`), pengalinya selalu tepat 1, jadi **nonaktif** secara default (lihat [Matematika](#antigravity-default-nonaktif)).
3. **antiWindupScaler dari `motorMixRange`**: laju pertumbuhan I dikalikan faktor 0 sampai 1 yang turun saat koreksi roll/pitch/yaw memakan lebih dari 50% rentang throttle (`iterm_windup = 50`, `src/main/fc/settings.yaml:2068`; `src/main/flight/pid.c:1316`).
4. **Back-calculation** (`kT`): jika keluaran PID terpotong oleh batas ±500, selisih antara keluaran terpotong dan tak terpotong ditarik balik ke I (`src/main/flight/pid.c:944`, `src/main/flight/pid.c:600-601`).
5. **Batas mutlak I**: |I| ≤ 33% × batas jumlah PID, yaitu 165 untuk roll/pitch dan 132 untuk yaw (`pid_iterm_limit_percent = 33`, `src/main/fc/settings.yaml:2074`; `src/main/flight/pid.c:946-949`).
6. **Pembekuan besaran I saat jenuh** (`applyItermLimiting`): saat mixer jenuh (`motorMixRange ≥ 1`) atau state `ANTI_WINDUP` aktif, |I| tidak boleh melebihi nilai yang dimilikinya tepat sebelum kondisi itu mulai (`src/main/flight/pid.c:791-798`, `src/main/flight/pid.c:1140-1149`).
7. **Reset I** saat tidak di-arm, atau saat throttle rendah tanpa airmode (`src/main/fc/fc_core.c:769-791`).

Brief menyebut "iterm freezing at saturation". Di 9.1.0 flag `itermFreezeActive` hanya diisi untuk fixed-wing dan selalu `false` di multirotor (`src/main/flight/pid.c:1151-1167`), dan rate loop multirotor bahkan tidak membacanya. Pembekuan saat jenuh di multirotor dijalankan oleh lapis 3 dan 6 di atas.

### TPA multirotor

Pada throttle tinggi, setiap motor berputar lebih cepat dan perubahan perintah motor yang sama menghasilkan perubahan dorong yang lebih besar (dorong ∝ RPM², jadi d(dorong)/d(RPM) naik dengan RPM). Gain loop efektif naik, dan quad yang stabil di hover bisa berosilasi saat *punch-out*. TPA menurunkan kP, kD, dan kCD secara linear di atas `tpa_breakpoint`. kI tidak ikut diturunkan (`src/main/flight/pid.c:594`). Default `tpa_rate = 0` (`src/main/fc/settings.yaml:1391`), jadi TPA **mati** secara default.

### Heading hold pada yaw

Yaw selalu dikendalikan oleh rate loop. Heading hold adalah loop P di depan rate loop yaw yang mempertahankan arah hadap. Ia aktif jika mode `HEADING HOLD` (kotak `BOXHEADINGHOLD`) dinyalakan dan stik yaw di tengah, atau jika navigasi meminta kendali heading otomatis (`src/main/flight/pid.c:984-1004`, `src/main/fc/fc_core.c:722-731`). Tanpa mode itu, target heading terus disamakan dengan heading sekarang (`src/main/flight/pid.c:1240-1242`) dan yaw murni rate loop.

### Smith predictor

Gyro yang sampai ke PID sudah tertunda oleh rantai filter (sekitar 3,8 ms di 30 Hz pada jalur P, lihat [bab 02](02-filter.md#delay-fase-rantai-default-dengan-angka)). Smith predictor di INAV mencoba "menebak" nilai gyro sekarang dengan menambahkan perubahan gyro selama selang delay yang dikonfigurasi. Ia diterapkan pada `gyroRate` sebelum P dan D (`src/main/flight/pid.c:1271-1273`). Default `smith_predictor_delay = 0` ms (`src/main/fc/settings.yaml:2346`), sehingga **nonaktif** (`src/main/flight/smith_predictor.c:57-65`).

### Kapan gain dihitung ulang

`updatePIDCoefficients()` dipanggil oleh task AUX pada 100 Hz (`src/main/fc/fc_tasks.c:326-328`, `src/main/fc/fc_tasks.c:712-717`, `src/main/flight/pid.h:56`), bukan oleh task PID. Ia menghitung ulang kP, kI, kD, kCD, kT hanya jika faktor TPA berubah atau ada permintaan perubahan gain (`src/main/flight/pid.c:567-576`). Akibatnya TPA berubah bertangga setiap 10 ms. Rate loop sendiri (2000 Hz) hanya memakai gain yang sudah jadi.

## Matematika

### Satuan dan skala di jalur PID

| Besaran | Variabel di kode | Satuan dan rentang | Rujukan |
|---|---|---|---|
| Kanal stik mentah | `rxGetChannelValue(axis)` | µs, 1000 sampai 2000, tengah 1500 | `src/main/rx/rx.h:30-32` |
| Defleksi stik | `stickDeflection` | tanpa satuan, ±500 | `src/main/fc/fc_core.c:194` |
| Perintah stik sesudah expo | `rcCommand[ROLL/PITCH/YAW]` | tanpa satuan, ±500 | `src/main/fc/rc_curves.c:56-60` |
| Target laju | `pidState[axis].rateTarget` | deg/s, ±(rate × 10), dipotong ±1800 deg/s | `src/main/flight/pid.c:440-444`, `src/main/flight/pid.h:24` |
| Target sudut | `angleTarget` | decidegree (0,1°), ±`max_angle_inclination` | `src/main/flight/pid.c:417-421` |
| Sudut estimasi | `attitude.raw[axis]` | decidegree | [bab 03](03-estimasi-sikap-imu.md#dari-quaternion-ke-rollpitchyaw-dalam-decidegree) |
| Laju terukur | `pidState[axis].gyroRate` | deg/s, gyro sudah difilter | `src/main/flight/pid.c:1245` |
| Keluaran PID | `axisPID[axis]` | "unit mixer" (int16), ±500 roll/pitch, ±400 yaw | `src/main/flight/pid.c:131`, `src/main/flight/pid.c:1505-1510` |
| Perintah motor | `motor[i]` | skala µs PWM, idle 1080 sampai 2000 | `src/main/flight/mixer.c:60`, `src/main/flight/mixer.c:111` |

**Apa itu "unit mixer".** Mixer mengalikan `axisPID` dengan bobot motor lalu menambahkannya ke throttle dalam skala µs (`src/main/flight/mixer.c:520-522`, `src/main/flight/mixer.c:537-540`, `src/main/flight/mixer.c:628`). Preset Quad X memakai bobot roll, pitch, dan yaw ±1,0 (`configurator/js/model.js:89-94`). Jadi **1 unit `axisPID` = ±1 µs pada perintah setiap motor**. Dengan `throttle_idle = 8` % (`src/main/fc/settings.yaml:1122`) dan `min_command = 1000` µs (`src/main/fc/settings.yaml:839`), idle adalah 1000 + 1000 × 8% = 1080 µs (`src/main/flight/mixer.c:111`), dan rentang throttle yang dipakai mixer adalah 2000 − 1080 = 920 µs (`src/main/flight/mixer.c:591-608`). Rincian mixer dan saturasinya ada di [05-mixer.md](05-mixer.md).

### Dari stik ke `rcCommand`: deadband dan expo

Untuk roll dan pitch, `getAxisRcCommand()` mengurangi 1500 µs, memotong ke ±500, menerapkan deadband yang diskala ulang, lalu memanggil `rcLookup()` (`src/main/fc/fc_core.c:194-198`). Deadband default 2 (tanpa satuan, `src/main/fc/settings.yaml:1794`) membuat |d| < 2 menjadi 0 dan meregangkan sisanya kembali ke ±500 (`src/main/common/maths.c:156-166`).

`rcLookup(d, expo)` dengan t = d/100 menghitung `(2500 + expo·(t² − 25))·t/25` (`src/main/fc/rc_curves.c:58-59`). Dengan E = expo/100 dan d dalam ±500, ini disederhanakan menjadi:

rcCommand = d · [(1 − E) + E · (d/500)²]

Ini kurva expo kubik klasik: dekat tengah kemiringannya (1 − E), di ujung tetap ±500. Default `rc_expo = 70` (tanpa satuan, `src/main/fc/settings.yaml:1420`) dan `rc_yaw_expo = 20` (`src/main/fc/settings.yaml:1426`). Tanda yaw dibalik (`src/main/fc/fc_core.c:404`).

`rcCommand` roll/pitch/yaw hanya dihitung ulang saat paket RX baru tiba (`src/main/fc/fc_core.c:397-410`), lalu dihaluskan oleh PT3 interpolasi RC setiap iterasi (`src/main/fc/rc_smoothing.c:143-145`). Dengan `rc_filter_auto = ON` dan `rc_filter_smoothing_factor = 30` (`src/main/fc/settings.yaml:742`, `src/main/fc/settings.yaml:747`), cutoff dihitung dari laju paket RX: f = nyquist + (30 − 1)·(f_rx/10 − nyquist)/99, minimal 15 Hz (`src/main/fc/rc_smoothing.c:118-131`, `src/main/fc/rc_smoothing.c:51`). Untuk RX 50 Hz hasilnya 19 Hz, untuk 150 Hz hasilnya 57 Hz. Penghalusan ini penting untuk suku CD, karena tanpa itu setpoint berupa tangga yang turunannya berupa paku.

*Rate dynamics* (`src/main/flight/rate_dynamics.c:49-84`) dipanggil setiap iterasi (`src/main/fc/fc_core.c:420-428`), tetapi dengan default (`sensitivity` 100 %, `weight` 0 %, `src/main/fc/settings.yaml:1488-1523`) syarat di `src/main/flight/rate_dynamics.c:50-55` salah, sehingga fungsi ini tidak mengubah apa pun.

### Dari `rcCommand` ke target laju (ACRO)

`pidRcCommandToRate()` (`src/main/flight/pid.c:440-444`):

rateTarget [deg/s] = rcCommand / 500 × (rate × 10)

Setting `roll_rate`, `pitch_rate`, `yaw_rate` disimpan dalam satuan 10 deg/s. Default 20, artinya 200 deg/s pada stik penuh (`src/main/fc/settings.yaml:1434-1446`). Contoh dengan expo 70 % dan rate 200 deg/s:

| Defleksi d (tanpa satuan) | rcCommand (tanpa satuan) | rateTarget |
|---|---|---|
| 50 | 15 | 6,0 deg/s |
| 100 | 33 | 13,2 deg/s |
| 250 | 119 | 47,6 deg/s |
| 400 | 299 | 119,6 deg/s |
| 500 | 500 | 200 deg/s |

(Tabel mengabaikan deadband 2. Dengan deadband, d = 250 menjadi 248 dan rcCommand 117.)

Hasilnya lalu dipotong ke ±1800 deg/s (`GYRO_SATURATION_LIMIT`, `src/main/flight/pid.h:24`, `src/main/flight/pid.c:1261`).

### Loop sudut (ANGLE)

Target sudut: `angleTarget [decidegree] = rcCommand/500 × max_angle_inclination` (`src/main/flight/pid.c:417-421`). Default 450 decidegree = 45° untuk roll dan pitch (`src/main/fc/settings.yaml:2017`, `src/main/fc/settings.yaml:2023`). Kurva expo yang sama ikut berlaku, karena `rcCommand` sudah melewati `rcLookup`.

Lalu `pidLevel()` (`src/main/flight/pid.c:691-702`):

e_θ [deg] = (angleTarget − attitude.raw) / 10

rateTarget [deg/s] = clamp( e_θ × P_level / 6,56 , ±rate × 10 )

`FP_PID_LEVEL_P_MULTIPLIER` didefinisikan sebagai `1.0f / 6.56f` (`src/main/flight/pid.h:46`). Makro itu tidak berkurung, tetapi di `src/main/flight/pid.c:702` ia muncul sebagai `P * 1.0f / 6.56f` yang dievaluasi kiri ke kanan, jadi hasilnya benar. Satuannya (deg/s)/deg = 1/s, seperti kata komentar di pid.h.

Dengan default `mc_p_level = 20` (tanpa satuan, `src/main/fc/settings.yaml:1909`):

- K_level = 20/6,56 = **3,05 per detik**. Error 10° menghasilkan target 30,5 deg/s.
- Jika loop laju dianggap ideal (gyro mengikuti target seketika), sudut mengikuti dθ/dt = K_level·(θ_target − θ): orde satu dengan konstanta waktu τ = 1/3,05 = **0,33 s**. Respons 63% dalam 0,33 s, 95% dalam ≈ 1 s.
- Target laju dipotong ke ±rate × 10 = ±200 deg/s, yang tercapai pada error 65,6°. Karena error maksimum dari stik adalah 45° + sudut sekarang, pemotongan ini jarang terjadi di mode ANGLE.

Target laju lalu dihaluskan PT1 dengan cutoff `mc_i_level = 15` Hz (`src/main/fc/settings.yaml:1915`, `src/main/flight/pid.c:715-718`). Field I pada bank `PID_LEVEL` dipakai sebagai frekuensi filter, bukan gain integral. Loop sudut INAV **tidak punya I dan tidak punya D**: koreksi error tetap dilakukan oleh I di loop laju, dan peredaman oleh D di loop laju.

HORIZON mencampur: `rateTarget = (1 − h)·angleRate + h·stickRate`, dengan h = defleksi stik terbesar / (`mc_d_level`/100), dipotong ke 1 (`src/main/flight/pid.c:611-630`, `src/main/flight/pid.c:721-722`). Default `mc_d_level = 75` % (`src/main/fc/settings.yaml:1921`).

### Rate loop: bentuk kontinu dan bentuk kode

Dalam waktu kontinu, dengan r = rateTarget dan ω = gyroRate (keduanya deg/s), e = r − ω:

u = kP·e + kI·∫e dt − kD·(dω/dt)·b + kCD·LPF₃₀(dr/dt) + kT·∫(u_sat − u) dt

dengan b faktor D-boost. Bentuk diskret di kode, per iterasi dengan Δt terukur:

| Suku | Kode | Rujukan |
|---|---|---|
| P | `rateError * kP` | `src/main/flight/pid.c:739` |
| D | `LPF(prevGyro − gyro) × kD × (1/Δt) × dBoost` | `src/main/flight/pid.c:781-786` |
| CD | `PT3₃₀(r − r_prev) × kCD`, dengan kCD sudah dibagi looptime | `src/main/flight/pid.c:923-929`, `src/main/flight/pid.c:596` |
| I | `I += e_relax·kI·s·Δt + (u_sat − u)·kT·s·Δt` | `src/main/flight/pid.c:943-944` |

s = antiWindupScaler. Integrasi I adalah Euler maju dengan Δt terukur (`src/main/fc/fc_core.c:927-928`). D memakai 1/Δt terukur (`src/main/flight/pid.c:1225`). Tetapi koefisien semua filter (LPF D-term, PT3 CD, PT1 relax) dan pembagi kCD dihitung dari `looptime` yang dikonfigurasi (`src/main/flight/pid.c:325`, `src/main/flight/pid.c:596`). Ini konsisten selama periode nyata dekat `looptime`, yang dibahas di [bab 00](00-gambaran-besar.md#periode-nyata-sedikit-lebih-panjang-dari-looptime).

### Skala gain internal dan satuannya

Setting P, I, D, FF disimpan sebagai bilangan bulat `uint16_t` (`src/main/flight/pid.h:82-87`) dan dibagi konstanta di `src/main/flight/pid.h:41-47` saat `updatePIDCoefficients()` (`src/main/flight/pid.c:593-596`). Komentar di pid.h menyebut skala ini disamakan dengan "LuxFloat" Cleanflight 1.13 (`src/main/flight/pid.h:38-40`).

| Suku | Rumus kode | Satuan gain internal | Roll/pitch default | Nilai internal | Yaw default | Nilai internal |
|---|---|---|---|---|---|---|
| P | kP = P / 31 | unit mixer per (deg/s) | P = 40 (tanpa satuan) | 1,290 | P = 85 (tanpa satuan) | 2,742 |
| I | kI = I / 4 | unit mixer per (deg/s · s), yaitu per derajat error terakumulasi | I = 30 (tanpa satuan) | 7,5 | I = 45 (tanpa satuan) | 11,25 |
| D | kD = D / 1905 | unit mixer per (deg/s²) | D = 23 (tanpa satuan) | 0,01207 | D = 0 (tanpa satuan) | 0 |
| CD ("FF") | kCD = FF / 7270 / looptime_s | unit mixer per (deg/s²) laju setpoint | FF = 60 (tanpa satuan) | 0,008253 (16,51 per deg/s per iterasi 500 µs) | FF = 60 (tanpa satuan) | sama |
| Level P | P × 1/6,56 | (deg/s) per deg = 1/s | 20 (tanpa satuan) | 3,05 1/s | - | - |
| Heading P | P / 30 | (deg/s) per deg = 1/s | - | - | 60 (tanpa satuan) | 2,0 1/s |

Default diambil dari `src/main/fc/settings.yaml:1837-1921` dan `src/main/fc/settings.yaml:2149`. Roll dan pitch punya default identik.

**Arti angka, dengan default roll:**

- **P**: error laju 10 deg/s menghasilkan 12,9 unit, yaitu ±12,9 µs pada tiap motor. Error 100 deg/s menghasilkan 129 unit, sekitar 14% dari rentang throttle 920 µs.
- **I**: error tetap 10 deg/s selama 1 s menambah I sebesar 10 × 7,5 × 1 = 75 unit. Batas I 165 unit (lihat di bawah) tercapai setelah 2,2 s pada error itu. Cara lain membacanya: setiap 1° sudut yang "tertinggal" (integral error laju) menambah 7,5 unit.
- **D**: gyro yang berakselerasi 1000 deg/s² menghasilkan D = −12,1 unit (melawan akselerasi). Pada 500 µs, itu berarti gyro berubah hanya 0,5 deg/s per iterasi. Getaran 50 Hz beramplitudo 10 deg/s punya amplitudo akselerasi 2π·50·10 = 3142 deg/s², jadi D berayun ±37,9 unit sebelum redaman LPF D-term. Ini sebabnya D paling sensitif terhadap getaran dan LPF D-term diperlukan ([bab 02](02-filter.md#rantai-d-term)).
- **CD**: stik dari tengah ke penuh dalam 100 ms (setpoint 0 ke 200 deg/s, laju 2000 deg/s²) menghasilkan CD ≈ 16,5 unit selama stik bergerak, setelah PT3 30 Hz menyesuaikan.

**Bentuk "ideal" PID.** Ditulis sebagai u = kP·(e + (1/Ti)·∫e + Td·de/dt):

- Ti = kP/kI = 1,290/7,5 = **0,172 s** (roll/pitch), 0,244 s (yaw).
- Td = kD/kP = 0,01207/1,290 = **9,4 ms** (roll/pitch). Td ini setara dengan delay rantai filter pada jalur D (≈ 6,1 ms di 30 Hz, [bab 02](02-filter.md#delay-fase-rantai-default-dengan-angka)). Analisis: D yang lebih besar akan banyak "terbuang" untuk melawan delay filternya sendiri, yang menjadi salah satu alasan D tidak bisa dinaikkan sembarangan.

### Back-calculation: kT

`kT = 2 / (kP/kI + kD/kP)` (`src/main/flight/pid.c:601`), yaitu kT = 1/Tt dengan Tt = (Ti + Td)/2, rata-rata aritmetika waktu integral dan waktu derivatif. Hanya dihitung jika P dan I bukan nol (`src/main/flight/pid.c:600`).

- Roll/pitch: Tt = (0,172 + 0,0094)/2 = 90,7 ms, kT = **11,03 per detik**.
- Yaw: Tt = 0,244/2 = 121,9 ms, kT = **8,21 per detik**.

Suku `(u_sat − u)·kT·Δt` hanya bukan nol saat keluaran melewati ±500 (atau ±400 untuk yaw). Selisih itu mengurangi I dengan konstanta waktu Tt, sehingga I berhenti mendorong ke arah yang sudah terpotong. Aturan praktis literatur anti-windup menempatkan Tt di antara Td dan Ti. Nilai INAV memenuhinya (analisis, bukan klaim kode).

### antiWindupScaler dari saturasi mixer

`antiWindupScaler = clamp((1 − m)·W, 0, 1)` (`src/main/flight/pid.c:1316`), dengan W = 1/(1 − iterm_windup/100) (`src/main/flight/pid.c:1358`) dan m = `motorMixRange` = rentang koreksi roll/pitch/yaw dibagi rentang throttle (`src/main/flight/mixer.c:611`). Default `iterm_windup = 50` % memberi W = 2:

| m (tanpa satuan) | Faktor laju I |
|---|---|
| ≤ 0,5 | 1 (I normal) |
| 0,75 | 0,5 |
| ≥ 1 (mixer jenuh) | 0 (I berhenti tumbuh) |

Contoh: hanya roll yang bekerja, `axisPID[ROLL] = 230` unit → rpyMix ±230 → rentang 460 → m = 460/920 = 0,5. I mulai diperlambat di atas 230 unit dan berhenti total pada 460 unit. Faktor ini juga mengalikan suku back-calculation (`src/main/flight/pid.c:944`). `m` berasal dari `mixTable()` iterasi sebelumnya, jadi tertinggal satu iterasi (500 µs).

### I-term relax

`applyItermRelax()` (`src/main/flight/pid.c:898-912`) untuk roll dan pitch (default `RP`):

HPF = |r − PT1₁₅(r)|, faktor = max(0, 1 − HPF / 40 deg/s)

dengan PT1 cutoff `mc_iterm_relax_cutoff = 15` Hz (`src/main/fc/settings.yaml:2270`, `src/main/flight/pid.c:335-337`) dan ambang 40 deg/s (`src/main/flight/pid.h:49`).

- **Setpoint berupa ramp** dengan kemiringan a (deg/s²): PT1 tertinggal a·τ dengan τ = 1/(2π·15) = 10,6 ms. Laju I menjadi nol jika a·10,6 ms ≥ 40 deg/s, yaitu a ≥ 3770 deg/s². Stik penuh dalam 100 ms (2000 deg/s²) memotong laju I sebesar 2000·0,0106/40 = 53%.
- **Setpoint berupa tangga** 200 deg/s: HPF mulai 200 deg/s dan meluruh dengan τ = 10,6 ms. Laju I nol selama ≈ τ·ln(5) = 17 ms, lalu pulih penuh dalam beberapa puluh ms.

Yaw tidak terkena relax kecuali `mc_iterm_relax = RPY` (`src/main/flight/pid.c:901`).

### Batas I

`itermLimit = pidSumLimit × pid_iterm_limit_percent / 100` (`src/main/flight/pid.c:946-949`). Default 33 %: **165 unit** untuk roll/pitch (500 × 0,33) dan **132 unit** untuk yaw (400 × 0,33). Ini batas keras, selalu aktif.

Di atasnya, `applyItermLimiting()` (`src/main/flight/pid.c:791-798`) membekukan **besaran**: selama `itermLimitActive` salah, ia terus mencatat |I| ke `errorGyroIfLimit`. Begitu aktif (mixer jenuh, `src/main/flight/mixer.c:153-156`, atau state `ANTI_WINDUP`), I dipotong ke catatan terakhir itu. I masih boleh mengecil, dan boleh tumbuh lagi sampai catatan tersebut, tetapi tidak melewatinya.

### Antigravity default nonaktif

`iTermAntigravityGain = scaleRangef(|thrHPF|·accelerator, 0, 1000, 1, antigravity_gain)` (`src/main/flight/pid.c:541-542`). `scaleRangef` adalah interpolasi linear tanpa pemotongan (`src/main/common/maths.c:228-232`): hasilnya 1 + (x/1000)·(gain − 1). Dengan default `antigravity_gain = 1` (`src/main/fc/settings.yaml:2301`), hasilnya selalu tepat 1, berapa pun x. Antigravity hanya aktif jika gain > 1. Nilainya dihitung di task AUX 100 Hz.

### D-boost

`applyDBoost()` (`src/main/flight/pid.c:745-765`). Misalkan g = |biquad₈₀(Δω/Δt)| (percepatan gyro, deg/s²) dan a = |Δr/Δt| (percepatan setpoint, deg/s²):

- Jika g ≥ a (gangguan dari luar lebih dominan): b = 1 + (d_boost_max − 1)·g/7500 = 1 + 0,25·g/7500.
- Jika a > g (pilot sedang menggerakkan stik): b = 1 + (d_boost_min − 1)·a/A = 1 − 0,5·a/A, dengan A = rate × 10 × 10 = 2000 deg/s² untuk rate 200 deg/s (`src/main/flight/pid.c:1376`).
- b lalu dihaluskan PT1 7 Hz dan dipotong ke [0,5; 1,25] (`src/main/flight/pid.c:761-762`, `src/main/flight/pid.c:153`).

Default: `d_boost_min = 0,5`, `d_boost_max = 1,25`, `d_boost_max_at_acceleration = 7500` deg/s², `d_boost_gyro_delta_lpf_hz = 80` Hz (`src/main/fc/settings.yaml:2277-2298`). Jadi D naik sampai 25% saat quad diguncang (*propwash*), dan turun sampai 50% saat pilot menggerakkan stik cepat agar respons tidak "direm" oleh D. D-boost **aktif secara default**.

### Rumus TPA multirotor

`calculateMultirotorTPAFactor()` (`src/main/flight/pid.c:496-510`), dengan T = `rcCommand[THROTTLE]` (µs, tanpa filter, `src/main/flight/pid.c:525`), B = `tpa_breakpoint` (µs), R = `tpa_rate` (%), T_max = 2000 µs:

- T < B atau R = 0: faktor 1.
- B ≤ T < T_max: faktor = (100 − R·(T − B)/(T_max − B)) / 100.
- T ≥ T_max: faktor = (100 − min(R, 100)) / 100.

Contoh: R = 50 %, B = 1500 µs. Pada T = 1750 µs faktor = 1 − 0,5·0,5 = 0,75, sehingga kP roll turun dari 1,290 ke 0,968 unit per deg/s. Yaw tidak terkena kecuali `tpa_on_yaw = ON` (`src/main/flight/pid.c:592`, `src/main/fc/settings.yaml:1411`).

**Temuan:** `tpa_rate` boleh sampai 200 % (`src/main/fc/settings.yaml:1394`), tetapi pemotongan ke 100 hanya ada di cabang T ≥ T_max (`src/main/flight/pid.c:506`). Di cabang tengah (`src/main/flight/pid.c:504`), R = 200 % dan B = 1500 µs memberi faktor 0 pada T = 1750 µs dan negatif di atasnya (−0,996 pada T = 1999 µs). Gain P, D, dan CD multirotor menjadi negatif, yaitu umpan balik positif. Default R = 0, jadi ini hanya relevan jika pengguna memasang R > 100.

### Heading hold

`pidHeadingHold()` (`src/main/flight/pid.c:1009-1058`):

e [deg, bulat] = wrap±180(yaw − target), rate = clamp(e·P/30, ±heading_hold_rate_limit), lalu PT1 2 Hz

Dengan default `nav_mc_heading_p = 60` (tanpa satuan, `src/main/fc/settings.yaml:2149`) dan `heading_hold_rate_limit = 90` deg/s (`src/main/fc/settings.yaml:2092`): gain 2,0 (deg/s)/deg, dan target laju jenuh pada error ≥ 45°. Error dibulatkan ke derajat penuh karena disimpan di `int16_t` (`src/main/flight/pid.c:1014`). Komentar panjang di kode menyebut default "40 dan 40 dps" (`src/main/flight/pid.c:1038`), yang sudah tidak sesuai dengan default 9.1.0.

### Smith predictor

`applySmithPredictor()` (`src/main/flight/smith_predictor.c:37-54`), dengan N = delay_ms·1000/looptime_µs sampel (`src/main/flight/smith_predictor.c:59`):

y[n] = x[n] + s·(x[n] − PT1₅₀(x[n − N]))

Jika s = 1 dan PT1 diabaikan, y[n] = 2·x[n] − x[n − N], yaitu ekstrapolasi linear N sampel ke depan: "jika gyro naik 5 deg/s dalam N sampel terakhir, anggap ia akan naik 5 deg/s lagi". Itulah yang dikompensasi: delay murni antara gerak sebenarnya dan gyro yang terlihat PID. Default `smith_predictor_strength = 0,5`, `smith_predictor_lpf_hz = 50` Hz, `smith_predictor_delay = 0` ms (`src/main/fc/settings.yaml:2339-2353`). Contoh jika diaktifkan dengan delay 2 ms pada looptime 500 µs: N = 4 sampel.

Analisis: ini bukan Smith predictor klasik yang memakai model plant. INAV memakai sinyal terukur itu sendiri sebagai "model", sehingga ia berperilaku seperti filter *lead* yang memperkuat derau frekuensi tinggi. PT1 50 Hz pada cabang tertunda membatasi penguatan itu.

### Satu iterasi lengkap dengan angka

Kondisi: mode ACRO, default 9.1.0, `looptime` 500 µs, stik roll di d = 250 (setengah), RX stabil sehingga PT3 interpolasi sudah konvergen. Gyro roll sekarang 40,0 deg/s, gyro roll iterasi lalu 39,5 deg/s (berakselerasi 1000 deg/s²). I roll saat ini 20 unit. Mixer iterasi lalu m = 0,3.

1. Deadband: d = 250 → 248 (`src/main/common/maths.c:161`). Expo: rcCommand = 117 (`src/main/fc/rc_curves.c:59`).
2. rateTarget = 117/500 × 200 = **46,8 deg/s** (`src/main/flight/pid.c:443`). Sama dengan iterasi lalu, jadi Δr = 0.
3. Error laju e = 46,8 − 40,0 = 6,8 deg/s (`src/main/flight/pid.c:919`).
4. P = 6,8 deg/s × 1,290 unit per deg/s = **8,77 unit** (`src/main/flight/pid.c:739`).
5. D: Δ = 39,5 − 40,0 = −0,5 deg/s (`src/main/flight/pid.c:781`). LPF D-term pada akselerasi konstan meloloskan Δ ini (gain DC 1). D-boost: g = 1000 deg/s² ≥ a = 0, jadi b = 1 + 0,25·1000/7500 = 1,033 (anggap PT1 7 Hz sudah konvergen). D = −0,5 × 0,01207 × 2000 × 1,033 = **−12,48 unit** (`src/main/flight/pid.c:786`).
6. CD = PT3(0) × 16,51 = **0 unit** (`src/main/flight/pid.c:929`).
7. Keluaran = 8,77 − 12,48 + 20 + 0 = 16,30 unit, di dalam ±500, jadi u_sat = u (`src/main/flight/pid.c:934-935`).
8. Relax: setpoint diam, HPF = 0, faktor 1. antiWindupScaler = clamp(0,7·2) = 1. I += 6,8 × 7,5 × 1 × 0,0005 = 0,0255 → **20,03 unit**. Back-calculation 0. Di bawah batas 165 (`src/main/flight/pid.c:943-949`).
9. `axisPID[ROLL]` = 16 (float ke int16 dipotong ke arah nol, `src/main/flight/pid.c:955`).
10. Mixer: dua motor kiri +16 µs, dua motor kanan −16 µs (tanda menurut preset Quad X), di atas perintah throttle ([05-mixer.md](05-mixer.md)).

Perhatikan bahwa D (−12,5) hampir membatalkan P (+8,8) dan I (+20): quad sedang berakselerasi menuju target, dan D mengerem sebelum laju melewati target. Itulah peredaman yang mencegah *overshoot*.

## Bedah kode

### Pemilihan rate controller di `pidInit`

```c
// src/main/flight/pid.c:1392-1414
    if (pidProfile()->pidControllerType == PID_TYPE_AUTO) {
        if (
            currentMixerConfig.platformType == PLATFORM_AIRPLANE ||
            currentMixerConfig.platformType == PLATFORM_BOAT ||
            currentMixerConfig.platformType == PLATFORM_ROVER
        ) {
            usedPidControllerType = PID_TYPE_PIFF;
        } else {
            usedPidControllerType = PID_TYPE_PID;
        }
    } else {
        usedPidControllerType = pidProfile()->pidControllerType;
    }

    assignFilterApplyFn(pidProfile()->dterm_lpf_type, pidProfile()->dterm_lpf_hz, &dTermLpfFilterApplyFn);

    if (usedPidControllerType == PID_TYPE_PIFF) {
        pidControllerApplyFn = pidApplyFixedWingRateController;
    } else if (usedPidControllerType == PID_TYPE_PID) {
        pidControllerApplyFn = pidApplyMulticopterRateController;
    } else {
        pidControllerApplyFn = nullRateController;
    }
```

- Baris 1392-1401: dengan `pid_type = AUTO`, platform multirotor mendapat `PID_TYPE_PID`.
- Baris 1406: fungsi apply LPF D-term dipasang. Temuan bab 02 berlaku di sini: hasilnya selalu biquad ([bab 02](02-filter.md#temuan-initfilter-selalu-jatuh-ke-biquad)).
- Baris 1410-1411: rate controller multirotor adalah `pidApplyMulticopterRateController`. Baris 1408-1409 untuk fixed-wing.

Bagian lain `pidInit()` yang dipakai rate loop multirotor:

```c
// src/main/flight/pid.c:1355-1358
    itermRelax = pidProfile()->iterm_relax;

    yawLpfHz = pidProfile()->yaw_lpf_hz;
    motorItermWindupPoint = 1.0f / (1.0f - (pidProfile()->itermWindupPointPercent / 100.0f));
```

- Baris 1358: W = 1/(1 − 0,5) = 2 untuk default `iterm_windup` 50 %.

```c
// src/main/flight/pid.c:1371-1390
    for (uint8_t axis = FD_ROLL; axis <= FD_YAW; axis++) {

    #ifdef USE_D_BOOST
        // Rate * 10 * 10. First 10 is to convert stick to DPS. Second 10 is to convert target to acceleration.
        // We assume, max acceleration is when pilot deflects the stick fully in 100ms
        pidState[axis].dBoostTargetAcceleration = currentControlProfile->stabilized.rates[axis] * 10 * 10;
    #endif

        pidState[axis].axis = axis;
        pidState[axis].pidSumLimit = getPidSumLimit(axis);
        if (axis == FD_YAW) {
            if (yawLpfHz) {
                pidState[axis].ptermFilterApplyFn = (filterApply4FnPtr) pt1FilterApply4;
            } else {
                pidState[axis].ptermFilterApplyFn = (filterApply4FnPtr) nullFilterApply4;
            }
        } else {
            pidState[axis].ptermFilterApplyFn = (filterApply4FnPtr) nullFilterApply4;
        }
    }
```

- Baris 1376: target percepatan D-boost = rate × 100 deg/s² (2000 deg/s² untuk rate 200 deg/s). Dihitung sekali saat init.
- Baris 1380: batas jumlah PID (500 roll/pitch, 400 yaw untuk multirotor, `src/main/flight/pid.c:1505-1510`).
- Baris 1381-1389: hanya yaw yang bisa punya LPF pada suku P, dan hanya jika `yaw_lpf_hz` > 0 Hz.

### Inisialisasi filter PID

```c
// src/main/flight/pid.c:323-353
bool pidInitFilters(void)
{
    const uint32_t refreshRate = getLooptime();

    if (refreshRate == 0) {
        return false;
    }

    for (int axis = 0; axis < 3; ++ axis) {
        initFilter(pidProfile()->dterm_lpf_type, &pidState[axis].dtermLpfState, pidProfile()->dterm_lpf_hz, refreshRate);
    }

    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        pt1FilterInit(&windupLpf[i], pidProfile()->iterm_relax_cutoff, US2S(refreshRate));
    }

#ifdef USE_ANTIGRAVITY
    pt1FilterInit(&antigravityThrottleLpf, pidProfile()->antigravityCutoff, US2S(TASK_PERIOD_HZ(TASK_AUX_RATE_HZ)));
#endif

#ifdef USE_D_BOOST
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        biquadFilterInitLPF(&pidState[axis].dBoostGyroLpf, pidProfile()->dBoostGyroDeltaLpfHz, getLooptime());
    }
#endif

    if (pidProfile()->controlDerivativeLpfHz) {
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            pt3FilterInit(&pidState[axis].rateTargetFilter, pt3FilterGain(pidProfile()->controlDerivativeLpfHz, US2S(refreshRate)));
        }
    }
```

- Baris 325-329: semua filter memakai `looptime` yang dikonfigurasi (µs), bukan Δt terukur. `looptime = 0` mematikan PID.
- Baris 331-333: LPF D-term per sumbu ([bab 02](02-filter.md#rantai-d-term)).
- Baris 335-337: PT1 15 Hz untuk I-term relax.
- Baris 343-346: biquad 80 Hz pada percepatan gyro untuk D-boost.
- Baris 349-353: PT3 untuk turunan setpoint (CD), cutoff `mc_cd_lpf_hz = 30` Hz (`src/main/fc/settings.yaml:2327`). Jika 0 Hz, PT3 ini tidak diinisialisasi.

Smith predictor diinisialisasi di baris 355-377, dibahas di [Smith predictor](#smith-predictor-di-kode).

### Gain: `updatePIDCoefficients`

Bagian TPA (fixed-wing di baris 555-562, tidak dibahas):

```c
// src/main/flight/pid.c:553-576
    float tpaFactor=1.0f;
    float iTermFactor=1.0f;  // Separate factor for I-term scaling
    if(usedPidControllerType == PID_TYPE_PIFF){ // Fixed wing TPA calculation
        if(currentControlProfile->throttle.apa_pow>0 && pitotGetValidForAirspeed()){
            tpaFactor = calculateFixedWingAirspeedTPAFactor();
            iTermFactor = calculateFixedWingAirspeedITermFactor();  // Less aggressive I-term scaling
        }else{
            tpaFactor = calculateFixedWingTPAFactor(calculateTPAThtrottle());
            iTermFactor = tpaFactor;  // Use same factor for throttle-based TPA
        }
    } else {
        tpaFactor = calculateMultirotorTPAFactor(calculateTPAThtrottle());
        iTermFactor = tpaFactor;  // Multirotor uses same factor
    }
    if (tpaFactor != tpaFactorprev) {
        pidGainsUpdateRequired = true;
    }
    tpaFactorprev = tpaFactor;


    // If nothing changed - don't waste time recalculating coefficients
    if (!pidGainsUpdateRequired) {
        return;
    }
```

- Baris 564-565: multirotor memakai TPA berbasis throttle.
- Baris 567-576: gain dihitung ulang hanya jika faktor TPA berubah atau `schedulePidGainsUpdate()` dipanggil (perubahan setting atau penyetelan saat terbang).

Perhitungan gain (cabang fixed-wing di baris 582-590, tidak dibahas):

```c
// src/main/flight/pid.c:581-606
    for (int axis = 0; axis < 3; axis++) {
        if (usedPidControllerType == PID_TYPE_PIFF) {
            // Airplanes - scale PIDs according to TPA (I-term scaled less aggressively)
            pidState[axis].kP  = pidBank()->pid[axis].P / FP_PID_RATE_P_MULTIPLIER  * tpaFactor;
            pidState[axis].kI  = pidBank()->pid[axis].I / FP_PID_RATE_I_MULTIPLIER  * iTermFactor;  // Less aggressive scaling
            pidState[axis].kD  = pidBank()->pid[axis].D / FP_PID_RATE_D_MULTIPLIER * tpaFactor;
            pidState[axis].kFF = pidBank()->pid[axis].FF / FP_PID_RATE_FF_MULTIPLIER * tpaFactor;
            pidState[axis].kCD = 0.0f;
            pidState[axis].kT  = 0.0f;
        }
        else {
            const float axisTPA = (axis == FD_YAW && (!currentControlProfile->throttle.dynPID_on_YAW)) ? 1.0f : tpaFactor;
            pidState[axis].kP  = pidBank()->pid[axis].P / FP_PID_RATE_P_MULTIPLIER * axisTPA;
            pidState[axis].kI  = pidBank()->pid[axis].I / FP_PID_RATE_I_MULTIPLIER;
            pidState[axis].kD  = pidBank()->pid[axis].D / FP_PID_RATE_D_MULTIPLIER * axisTPA;
            pidState[axis].kCD = (pidBank()->pid[axis].FF / FP_PID_RATE_D_FF_MULTIPLIER * axisTPA) / (getLooptime() * 0.000001f);
            pidState[axis].kFF = 0.0f;

            // Tracking anti-windup requires P/I/D to be all defined which is only true for MC
            if ((pidBank()->pid[axis].P != 0) && (pidBank()->pid[axis].I != 0) && (usedPidControllerType == PID_TYPE_PID)) {
                pidState[axis].kT = 2.0f / ((pidState[axis].kP / pidState[axis].kI) + (pidState[axis].kD / pidState[axis].kP));
            } else {
                pidState[axis].kT = 0;
            }
        }
    }
```

- Baris 592: yaw tidak terkena TPA kecuali `tpa_on_yaw`.
- Baris 593-595: kP, kI, kD dari konstanta 31, 4, 1905. kI tidak dikali TPA.
- Baris 596: field FF menjadi kCD: dibagi 7270, dikali TPA, lalu dibagi looptime dalam detik. Pembagian ini membuat kCD × (Δr per iterasi) setara dengan (FF/7270) × dr/dt.
- Baris 597: kFF = 0. Tidak ada feedforward sebanding setpoint di multirotor.
- Baris 600-601: kT dari kP, kI, kD. Jika P atau I nol, back-calculation mati.

Konstantanya:

```c
// src/main/flight/pid.h:41-47
#define FP_PID_RATE_FF_MULTIPLIER   31.0f
#define FP_PID_RATE_P_MULTIPLIER    31.0f
#define FP_PID_RATE_I_MULTIPLIER    4.0f
#define FP_PID_RATE_D_MULTIPLIER    1905.0f
#define FP_PID_RATE_D_FF_MULTIPLIER   7270.0f
#define FP_PID_LEVEL_P_MULTIPLIER   1.0f / 6.56f       // Level P gain units is [1/sec] and angle error is [deg] => [deg/s]
#define FP_PID_YAWHOLD_P_MULTIPLIER 80.0f
```

`FP_PID_RATE_FF_MULTIPLIER` hanya dipakai fixed-wing (`src/main/flight/pid.c:587`). `FP_PID_YAWHOLD_P_MULTIPLIER` tidak dipakai di mana pun di 9.1.0. Heading hold memakai pembagi literal 30 (`src/main/flight/pid.c:1053`).

Fungsi TPA:

```c
// src/main/flight/pid.c:496-510
static float calculateMultirotorTPAFactor(uint16_t throttle)
{
    float tpaFactor;

    // TPA should be updated only when TPA is actually set
    if (currentControlProfile->throttle.dynPID == 0 || throttle < currentControlProfile->throttle.pa_breakpoint) {
        tpaFactor = 1.0f;
    } else if (throttle < getMaxThrottle()) {
        tpaFactor = (100 - (uint16_t)currentControlProfile->throttle.dynPID * (throttle - currentControlProfile->throttle.pa_breakpoint) / (float)(getMaxThrottle() - currentControlProfile->throttle.pa_breakpoint)) / 100.0f;
    } else {
        tpaFactor = (100 - constrain(currentControlProfile->throttle.dynPID, 0, 100)) / 100.0f;
    }

    return tpaFactor;
}
```

- Baris 501: TPA mati jika `tpa_rate` = 0 atau throttle di bawah breakpoint.
- Baris 504: penurunan linear. Tidak ada pemotongan R ke 100 di sini (lihat temuan di [Rumus TPA multirotor](#rumus-tpa-multirotor)).
- Baris 506: di throttle maksimum, R dipotong ke 0-100.

Throttle yang dipakai TPA:

```c
// src/main/flight/pid.c:512-528
static float calculateTPAThtrottle(void)
{
    uint16_t tpaThrottle = 0;
    static const fpVector3_t vDown = { .v = { 0.0f, 0.0f, 1.0f } };

    if (usedPidControllerType == PID_TYPE_PIFF && (currentControlProfile->throttle.fixedWingTauMs > 0)) { //fixed wing TPA with filtering
        fpVector3_t vForward = { .v = { HeadVecEFFiltered.x, -HeadVecEFFiltered.y, -HeadVecEFFiltered.z } };
        float groundCos = vectorDotProduct(&vForward, &vDown);
        int16_t throttleAdjustment =  currentControlProfile->throttle.tpa_pitch_compensation * groundCos * 90.0f / 1.57079632679f; //when 1deg pitch up, increase throttle by pitch(deg)_to_throttle. cos(89 deg)*90/(pi/2)=0.99995,cos(80 deg)*90/(pi/2)=9.9493,
        uint16_t throttleAdjusted = rcCommand[THROTTLE] + constrain(throttleAdjustment, -1000, 1000);
        tpaThrottle = pt1FilterApply(&fixedWingTpaFilter, constrain(throttleAdjusted, 1000, 2000));
    }
    else {
        tpaThrottle = rcCommand[THROTTLE]; //multirotor TPA without filtering
    }
    return tpaThrottle;
}
```

- Baris 517-523: fixed-wing dengan filter, tidak berlaku untuk quad.
- Baris 524-526: multirotor memakai `rcCommand[THROTTLE]` (µs) tanpa filter.

`updatePIDCoefficients()` juga menghitung `stickPosition` (`src/main/flight/pid.c:549-551`), tetapi field itu tidak dibaca di mana pun di 9.1.0.

### `pidController`: awal dan heading hold

```c
// src/main/flight/pid.c:1223-1242
void FAST_CODE pidController(float dT)
{
    const float dT_inv = 1.0f / dT;

    if (!pidFiltersConfigured) {
        return;
    }

    bool canUseFpvCameraMix = STATE(MULTIROTOR);
    uint8_t headingHoldState = getHeadingHoldState();

    // In case Yaw override is active, we engage the Heading Hold state
    if (isFlightAxisAngleOverrideActive(FD_YAW)) {
        headingHoldState = HEADING_HOLD_ENABLED;
        headingHoldTarget = DECIDEGREES_TO_DEGREES(getFlightAxisAngleOverride(FD_YAW, 0));
    }

    if (headingHoldState == HEADING_HOLD_UPDATE_HEADING) {
        updateHeadingHoldTarget(DECIDEGREES_TO_DEGREES(attitude.values.yaw));
    }
```

- Baris 1223: `dT` adalah Δt terukur dari `taskMainPidLoop` (`src/main/fc/fc_core.c:927-928`, `src/main/fc/fc_core.c:993`).
- Baris 1225: 1/Δt dihitung sekali per iterasi, dipakai D dan D-boost.
- Baris 1227-1229: PID tidak berjalan sampai filter siap.
- Baris 1232: status heading hold dibaca sekali per iterasi.
- Baris 1235-1238: override yaw dari *programming framework*, default tidak aktif.
- Baris 1240-1242: jika heading hold tidak aktif, target heading terus disamakan dengan heading sekarang (derajat), sehingga saat mode dinyalakan tidak ada lompatan.

### Langkah 2: target laju per sumbu

```c
// src/main/flight/pid.c:1244-1274
    for (int axis = 0; axis < 3; axis++) {
        pidState[axis].gyroRate = gyro.gyroADCf[axis];

        // Step 2: Read target
        float rateTarget;

        if (axis == FD_YAW && headingHoldState == HEADING_HOLD_ENABLED) {
            rateTarget = pidHeadingHold(dT);
        } else {
#ifdef USE_PROGRAMMING_FRAMEWORK
            rateTarget = pidRcCommandToRate(getRcCommandOverride(rcCommand, axis), currentControlProfile->stabilized.rates[axis]);
#else
            rateTarget = pidRcCommandToRate(rcCommand[axis], currentControlProfile->stabilized.rates[axis]);
#endif
        }

        // Limit desired rate to something gyro can measure reliably
        pidState[axis].rateTarget = constrainf(rateTarget, -GYRO_SATURATION_LIMIT, +GYRO_SATURATION_LIMIT);

#ifdef USE_ADAPTIVE_FILTER
        adaptiveFilterPushRate(axis, pidState[axis].rateTarget, currentControlProfile->stabilized.rates[axis]);
#endif

#ifdef USE_GYRO_KALMAN
        gyroKalmanUpdateSetpoint(axis, pidState[axis].rateTarget);
#endif

#ifdef USE_SMITH_PREDICTOR
        pidState[axis].gyroRate = applySmithPredictor(axis, &pidState[axis].smithPredictor, pidState[axis].gyroRate);
#endif
    }
```

- Baris 1245: gyro terfilter (deg/s) dari [bab 02](02-filter.md).
- Baris 1250-1251: yaw dengan heading hold aktif memakai keluaran `pidHeadingHold()`.
- Baris 1253-1254: cabang `USE_PROGRAMMING_FRAMEWORK` yang ter-compile (`src/main/target/common.h:173`). `getRcCommandOverride()` mengembalikan `rcCommand[axis]` jika tidak ada flag override logika (`src/main/programming/logic_condition.c:1147-1148`). Cabang `#else` di baris 1255-1256 tidak dipakai.
- Baris 1261: target dipotong ±1800 deg/s.
- Baris 1263-1269: target diteruskan ke filter adaptif dan Kalman gyro ([bab 02](02-filter.md)). Keduanya tidak mengubah `rateTarget`.
- Baris 1271-1273: Smith predictor mengubah `gyroRate` (bukan `gyro.gyroADCf`), jadi hanya PID yang melihat gyro yang diprediksi. IMU tetap memakai gyro asli.

Target di sini selalu target ACRO. Untuk roll/pitch di mode ANGLE, target ini ditimpa di langkah 3 (kecuali HORIZON yang mencampurnya).

### Stik ke `rcCommand` ke deg/s

```c
// src/main/fc/fc_core.c:180-199
int16_t FAST_CODE getAxisRcCommand(int16_t rawData, int16_t rate, int16_t deadband)
{
    int16_t stickDeflection = 0;

#if defined(SITL_BUILD) // Workaround due to strange bug in GCC > 10.2 https://gcc.gnu.org/bugzilla/show_bug.cgi?id=108914
    const int16_t value = rawData - PWM_RANGE_MIDDLE;
    if (value < -500) {
        stickDeflection = -500;
    } else if (value > 500) {
        stickDeflection = 500;
    } else {
        stickDeflection = value;
    }
#else
    stickDeflection = constrain(rawData - PWM_RANGE_MIDDLE, -500, 500);
#endif

    stickDeflection = applyDeadbandRescaled(stickDeflection, deadband, -500, 500);
    return rcLookup(stickDeflection, rate);
}
```

- Baris 184-192: hanya untuk build SITL. Di board sungguhan yang dipakai adalah baris 194.
- Baris 194: µs → defleksi ±500.
- Baris 197-198: deadband diskala ulang, lalu expo.

```c
// src/main/fc/rc_curves.c:56-60
int16_t rcLookup(int32_t stickDeflection, uint8_t expo)
{
    float tmpf = stickDeflection / 100.0f;
    return lrintf((2500.0f + (float)expo * (tmpf * tmpf - 25.0f)) * tmpf / 25.0f);
}
```

- Baris 58: t = defleksi/100, rentang ±5.
- Baris 59: kurva expo kubik, diturunkan di [Matematika](#dari-stik-ke-rccommand-deadband-dan-expo). Dibulatkan ke integer.

```c
// src/main/fc/fc_core.c:395-411
        {
            static int16_t cachedCmd[3] = {0, 0, 0};
            if (isRXDataNew) {
                cachedCmd[ROLL]  = getAxisRcCommand(rxGetChannelValue(ROLL),
                    FLIGHT_MODE(MANUAL_MODE) ? currentControlProfile->manual.rcExpo8 : currentControlProfile->stabilized.rcExpo8,
                    rcControlsConfig()->deadband);
                cachedCmd[PITCH] = getAxisRcCommand(rxGetChannelValue(PITCH),
                    FLIGHT_MODE(MANUAL_MODE) ? currentControlProfile->manual.rcExpo8 : currentControlProfile->stabilized.rcExpo8,
                    rcControlsConfig()->deadband);
                cachedCmd[YAW]   = -getAxisRcCommand(rxGetChannelValue(YAW),
                    FLIGHT_MODE(MANUAL_MODE) ? currentControlProfile->manual.rcYawExpo8 : currentControlProfile->stabilized.rcYawExpo8,
                    rcControlsConfig()->yaw_deadband);
            }
            rcCommand[ROLL]  = cachedCmd[ROLL];
            rcCommand[PITCH] = cachedCmd[PITCH];
            rcCommand[YAW]   = cachedCmd[YAW];
        }
```

- Baris 397: hanya saat RX baru. Di antara paket, nilai lama dipakai lagi.
- Baris 399, 402, 405: expo stabilized dipakai di semua mode selain MANUAL (MANUAL hanya untuk fixed-wing).
- Baris 404: tanda yaw dibalik.

```c
// src/main/flight/pid.c:440-444
float FAST_CODE pidRcCommandToRate(int16_t stick, uint8_t rate)
{
    const float maxRateDPS = rate * 10.0f;
    return scaleRangef((float) stick, -500.0f, 500.0f, -maxRateDPS, maxRateDPS);
}
```

- Baris 442: rate × 10 = deg/s pada stik penuh.
- Baris 443: interpolasi linear ±500 → ±deg/s maksimum.

### Langkah 3: loop sudut

```c
// src/main/flight/pid.c:1276-1300
    // Step 3: Run control for ANGLE_MODE, HORIZON_MODE and ANGLEHOLD_MODE
    const float horizonRateMagnitude = FLIGHT_MODE(HORIZON_MODE) ? calcHorizonRateMagnitude() : 0.0f;
    angleHoldIsLevel = false;

    for (uint8_t axis = FD_ROLL; axis <= FD_PITCH; axis++) {
        if (FLIGHT_MODE(ANGLE_MODE) || FLIGHT_MODE(HORIZON_MODE) || FLIGHT_MODE(ANGLEHOLD_MODE) || isFlightAxisAngleOverrideActive(axis)) {
            // If axis angle override, get the correct angle from Logic Conditions
            float angleTarget = getFlightAxisAngleOverride(axis, computePidLevelTarget(axis));

            //apply 45 deg offset for tailsitter when isMixerTransitionMixing is activated
            if (STATE(TAILSITTER) && isMixerTransitionMixing && axis == FD_PITCH){
                angleTarget += DEGREES_TO_DECIDEGREES(45);
            }

            if (STATE(AIRPLANE)) {  // update anglehold mode
                updateAngleHold(&angleTarget, axis);
            }

            // Apply the Level PID controller
            pidLevel(angleTarget, &pidState[axis], axis, horizonRateMagnitude, dT);
            canUseFpvCameraMix = false;     // FPVANGLEMIX is incompatible with ANGLE/HORIZON
        } else {
            restartAngleHoldMode = true;
        }
    }
```

- Baris 1277: faktor HORIZON hanya dihitung jika HORIZON aktif.
- Baris 1280: hanya roll dan pitch. Yaw tidak pernah punya loop sudut di sini.
- Baris 1283: target sudut dari stik, kecuali ada override.
- Baris 1286-1292: tailsitter dan pesawat, tidak berlaku untuk quad.
- Baris 1295: `pidLevel()` menimpa `rateTarget`.

Target sudut untuk multirotor:

```c
// src/main/flight/pid.c:646-654
    // Limit max bank angle for multirotor during Nav mode Angle controlled position adjustment
    uint16_t maxBankAngle = STATE(MULTIROTOR) && navConfig()->general.flags.user_control_mode == NAV_GPS_ATTI && isAdjustingPosition() ?
                            DEGREES_TO_DECIDEGREES(navConfig()->mc.max_bank_angle) : pidProfile()->max_angle_inclination[axis];

#ifdef USE_PROGRAMMING_FRAMEWORK
    float angleTarget = pidRcCommandToAngle(getRcCommandOverride(rcCommand, axis), maxBankAngle);
#else
    float angleTarget = pidRcCommandToAngle(rcCommand[axis], maxBankAngle);
#endif
```

- Baris 647-648: batas sudut adalah `max_angle_inclination` (decidegree), kecuali saat navigasi mode `NAV_GPS_ATTI` sedang menggeser posisi, yang memakai `nav_mc_bank_angle` ([07-navigasi-estimasi-posisi.md](07-navigasi-estimasi-posisi.md)).
- Baris 650-651: cabang yang ter-compile.

Baris 656-684 hanya untuk `STATE(AIRPLANE)`. Untuk quad fungsi ini langsung mengembalikan `angleTarget` (`src/main/flight/pid.c:686`).

```c
// src/main/flight/pid.c:417-421
static float FAST_CODE pidRcCommandToAngle(int16_t stick, int16_t maxInclination)
{
    stick = constrain(stick, -500, 500);
    return scaleRangef((float) stick, -500.0f, 500.0f, (float) -maxInclination, (float) maxInclination);
}
```

- Baris 419-420: ±500 → ±`max_angle_inclination` decidegree.

```c
// src/main/flight/pid.c:689-726
static void pidLevel(const float angleTarget, pidState_t *pidState, flight_dynamics_index_t axis, float horizonRateMagnitude, float dT)
{
    float angleErrorDeg = DECIDEGREES_TO_DEGREES(angleTarget - attitude.raw[axis]);

    // Soaring mode deadband inactive if pitch/roll stick not centered to allow RC stick adjustment
    if (FLIGHT_MODE(SOARING_MODE) && axis == FD_PITCH && calculateRollPitchCenterStatus() == CENTERED) {
        angleErrorDeg = DECIDEGREES_TO_DEGREES((float)angleFreefloatDeadband(DEGREES_TO_DECIDEGREES(navConfig()->fw.soaring_pitch_deadband), FD_PITCH));
        if (!angleErrorDeg) {
            pidState->errorGyroIf = 0.0f;
            pidState->errorGyroIfLimit = 0.0f;
        }
    }

    float angleRateTarget = constrainf(angleErrorDeg * (pidBank()->pid[PID_LEVEL].P * FP_PID_LEVEL_P_MULTIPLIER), -currentControlProfile->stabilized.rates[axis] * 10.0f, currentControlProfile->stabilized.rates[axis] * 10.0f);

    // Apply simple LPF to angleRateTarget to make response less jerky
    // Ideas behind this:
    //  1) Attitude is updated at gyro rate, rateTarget for ANGLE mode is calculated from attitude
    //  2) If this rateTarget is passed directly into gyro-base PID controller this effectively doubles the rateError.
    //     D-term that is calculated from error tend to amplify this even more. Moreover, this tend to respond to every
    //     slightest change in attitude making self-leveling jittery
    //  3) Lowering LEVEL P can make the effects of (2) less visible, but this also slows down self-leveling.
    //  4) Human pilot response to attitude change in RATE mode is fairly slow and smooth, human pilot doesn't
    //     compensate for each slightest change
    //  5) (2) and (4) lead to a simple idea of adding a low-pass filter on rateTarget for ANGLE mode damping
    //     response to rapid attitude changes and smoothing out self-leveling reaction
    if (pidBank()->pid[PID_LEVEL].I) {
        // I8[PIDLEVEL] is filter cutoff frequency (Hz). Practical values of filtering frequency is 5-10 Hz
        angleRateTarget = pt1FilterApply4(&pidState->angleFilterState, angleRateTarget, pidBank()->pid[PID_LEVEL].I, dT);
    }

    // P[LEVEL] defines self-leveling strength (both for ANGLE and HORIZON modes)
    if (FLIGHT_MODE(HORIZON_MODE)) {
        pidState->rateTarget = (1.0f - horizonRateMagnitude) * angleRateTarget + horizonRateMagnitude * pidState->rateTarget;
    } else {
        pidState->rateTarget = angleRateTarget;
    }
}
```

- Baris 691: error sudut dalam derajat. `attitude.raw` adalah sudut dalam decidegree dari IMU ([bab 03](03-estimasi-sikap-imu.md#dari-quaternion-ke-rollpitchyaw-dalam-decidegree)).
- Baris 694-700: mode SOARING, hanya untuk fixed-wing.
- Baris 702: P sudut: error (deg) × P_level/6,56 (1/s) → deg/s, dipotong ke ±rate × 10.
- Baris 704-714: komentar yang menjelaskan alasan PT1: sudut diperbarui setiap iterasi, dan meneruskan setiap perubahan kecil langsung ke loop laju membuat self-level gelisah.
- Baris 715-718: PT1 dengan cutoff = field I bank LEVEL (15 Hz). `pt1FilterApply4` menghitung koefisien dari Δt terukur (`src/main/common/filter.c:93-102`).
- Baris 721-725: HORIZON mencampur, ANGLE menimpa penuh.

### Langkah 4: pembatas laju setpoint dan antiWindupScaler

```c
// src/main/flight/pid.c:1315-1327
    // Prevent strong Iterm accumulation during stick inputs
    antiWindupScaler = constrainf((1.0f - getMotorMixRange()) * motorItermWindupPoint, 0.0f, 1.0f);

    for (int axis = 0; axis < 3; axis++) {
        // Apply setpoint rate of change limits
        pidApplySetpointRateLimiting(&pidState[axis], axis, dT);

        // Step 4: Run gyro-driven control
        checkItermLimitingActive(&pidState[axis]);
        checkItermFreezingActive(&pidState[axis], axis);

        pidControllerApplyFn(&pidState[axis], dT, dT_inv);
    }
```

- Baris 1316: antiWindupScaler dari `motorMixRange` iterasi sebelumnya.
- Baris 1320: pembatas percepatan setpoint.
- Baris 1323-1324: flag pembatas I.
- Baris 1326: rate controller multirotor.

```c
// src/main/flight/pid.c:729-736
static void FAST_CODE pidApplySetpointRateLimiting(pidState_t *pidState, flight_dynamics_index_t axis, float dT)
{
    const uint32_t axisAccelLimit = (axis == FD_YAW) ? pidProfile()->axisAccelerationLimitYaw : pidProfile()->axisAccelerationLimitRollPitch;

    if (axisAccelLimit > AXIS_ACCEL_MIN_LIMIT) {
        pidState->rateTarget = rateLimitFilterApply4(&pidState->axisAccelFilter, pidState->rateTarget, (float)axisAccelLimit, dT);
    }
}
```

```c
// src/main/common/filter.c:183-194
float rateLimitFilterApply4(rateLimitFilter_t *filter, float input, float rate_limit, float dT)
{
    if (rate_limit > 0) {
        const float rateLimitPerSample = rate_limit * dT;
        filter->state = constrainf(input, filter->state - rateLimitPerSample, filter->state + rateLimitPerSample);
    }
    else {
        filter->state = input;
    }

    return filter->state;
}
```

- Batas percepatan setpoint dalam deg/s². Default roll/pitch 0 (mati), yaw 10000 deg/s² (`src/main/fc/settings.yaml:2080`, `src/main/fc/settings.yaml:2085`). Pembatas hanya aktif jika batasnya > 50 deg/s² (`src/main/flight/pid.h:34`). Untuk yaw default, target laju boleh berubah paling banyak 10000 × 0,0005 = 5 deg/s per iterasi, jadi 0 ke 200 deg/s butuh 20 ms.

```c
// src/main/flight/pid.c:1140-1149
void FAST_CODE checkItermLimitingActive(pidState_t *pidState)
{
    bool shouldActivate = false;

    if (usedPidControllerType == PID_TYPE_PID) {
        shouldActivate = mixerIsOutputSaturated(); //just in case, since it is already managed by itermWindupPointPercent
    }

    pidState->itermLimitActive = STATE(ANTI_WINDUP) || shouldActivate;
}
```

- Baris 1144-1146: untuk multirotor, pembatas I aktif saat mixer jenuh (`motorMixRange ≥ 1`, `src/main/flight/mixer.c:153-156`).
- Baris 1148: atau saat state `ANTI_WINDUP` aktif.

State `ANTI_WINDUP` diatur di `fc_core.c` (dengan default `airmode_type = STICK_CENTER`, `src/main/fc/settings.yaml:1820`):

```c
// src/main/fc/fc_core.c:769-791
    if (FLIGHT_MODE(MANUAL_MODE) || !ARMING_FLAG(ARMED)) {
        DISABLE_STATE(ANTI_WINDUP);
        pidResetErrorAccumulators();
    }
    else if (rcControlsConfig()->airmodeHandlingType == STICK_CENTER) {
        if (throttleIsLow) {
            if (STATE(AIRMODE_ACTIVE)) {
                if ((rollPitchStatus == CENTERED) || (ifMotorstopFeatureEnabled() && !STATE(FIXED_WING_LEGACY))) {
                    ENABLE_STATE(ANTI_WINDUP);
                }
                else {
                    DISABLE_STATE(ANTI_WINDUP);
                }
            }
            else {
                DISABLE_STATE(ANTI_WINDUP);
                pidResetErrorAccumulators();
            }
        }
        else {
            DISABLE_STATE(ANTI_WINDUP);
        }
    }
```

- Baris 769-772: tidak di-arm: I direset setiap iterasi.
- Baris 774-777: throttle rendah dengan airmode, dan stik roll/pitch di tengah: anggap di tanah, bekukan besaran I.
- Baris 783-786: throttle rendah tanpa airmode: I direset.
- Baris 788-790: throttle di atas rendah: pembekuan dilepas.

Rantai `else if` ini berlanjut untuk `airmode_type` lain (`STICK_CENTER_ONCE`, `THROTTLE_THRESHOLD`) di `src/main/fc/fc_core.c:792-820`.

`checkItermFreezingActive()` (`src/main/flight/pid.c:1151-1167`) selalu memberi `false` untuk multirotor, dan rate controller multirotor tidak membaca flag itu.

### Rate controller multirotor

```c
// src/main/flight/pid.c:914-935
static void FAST_CODE NOINLINE pidApplyMulticopterRateController(pidState_t *pidState, float dT, float dT_inv)
{

    const float rateTarget = getFlightAxisRateOverride(pidState->axis, pidState->rateTarget);

    const float rateError = rateTarget - pidState->gyroRate;
    const float newPTerm = pTermProcess(pidState, rateError, dT);
    const float newDTerm = dTermProcess(pidState, rateTarget, dT, dT_inv);

    const float rateTargetDelta = rateTarget - pidState->previousRateTarget;
    const float rateTargetDeltaFiltered = pt3FilterApply(&pidState->rateTargetFilter, rateTargetDelta);

    /*
     * Compute Control Derivative
     */
    const float newCDTerm = rateTargetDeltaFiltered * pidState->kCD;

    const uint16_t limit = pidState->pidSumLimit;

    // TODO: Get feedback from mixer on available correction range for each axis
    const float newOutput = newPTerm + newDTerm + pidState->errorGyroIf + newCDTerm;
    const float newOutputLimited = constrainf(newOutput, -limit, +limit);
```

- Baris 917: override laju dari *programming framework*, default mengembalikan `rateTarget` apa adanya (`src/main/programming/logic_condition.c:1210-1216`).
- Baris 919: error laju (deg/s).
- Baris 920-921: P dan D.
- Baris 923-929: CD = PT3₃₀(Δr per iterasi) × kCD.
- Baris 931: batas jumlah 500 atau 400 unit.
- Baris 934: keluaran mentah = P + D + I (lama) + CD. I yang dipakai adalah I iterasi sebelumnya.
- Baris 935: keluaran dipotong.

```c
// src/main/flight/pid.c:937-955
    float itermErrorRate = applyItermRelax(pidState->axis, rateTarget, rateError);

#ifdef USE_ANTIGRAVITY
    itermErrorRate *= iTermAntigravityGain;
#endif

    pidState->errorGyroIf += (itermErrorRate * pidState->kI * antiWindupScaler * dT)
                             + ((newOutputLimited - newOutput) * pidState->kT * antiWindupScaler * dT);

    if (pidProfile()->pidItermLimitPercent != 0){
        float itermLimit = limit * pidProfile()->pidItermLimitPercent * 0.01f;
        pidState->errorGyroIf = constrainf(pidState->errorGyroIf, -itermLimit, +itermLimit);
    }


    // Don't grow I-term if motors are at their limit
    applyItermLimiting(pidState);

    axisPID[pidState->axis] = newOutputLimited;
```

- Baris 937: laju I dikurangi oleh I-term relax.
- Baris 939-941: dikali antigravity (selalu 1 dengan default).
- Baris 943: integrasi Euler: e_relax × kI × s × Δt.
- Baris 944: back-calculation: (u_sat − u) × kT × s × Δt. Nol jika tidak terpotong.
- Baris 946-949: batas keras ±33% dari batas jumlah.
- Baris 953: pembekuan besaran saat jenuh atau ANTI_WINDUP.
- Baris 955: hasil untuk mixer. `axisPID` adalah `int16_t` (`src/main/flight/pid.c:131`), jadi pecahan dibuang.

```c
// src/main/flight/pid.c:957-966
#ifdef USE_BLACKBOX
    axisPID_P[pidState->axis] = newPTerm;
    axisPID_I[pidState->axis] = pidState->errorGyroIf;
    axisPID_D[pidState->axis] = newDTerm;
    axisPID_F[pidState->axis] = newCDTerm;
    axisPID_Setpoint[pidState->axis] = rateTarget;
#endif

    pidState->previousRateTarget = rateTarget;
    pidState->previousRateGyro = pidState->gyroRate;
```

- Baris 961: blackbox mencatat CD di kolom "F".
- Baris 965-966: simpan target dan gyro untuk CD, D, dan D-boost iterasi berikutnya.

### Suku P

```c
// src/main/flight/pid.c:738-742
static float FAST_CODE pTermProcess(pidState_t *pidState, float rateError, float dT) {
    float newPTerm = rateError * pidState->kP;

    return pidState->ptermFilterApplyFn(&pidState->ptermLpfState, newPTerm, yawLpfHz, dT);
}
```

- Baris 739: P pada error.
- Baris 741: `nullFilterApply4` (tanpa filter) untuk roll/pitch, dan untuk yaw selama `yaw_lpf_hz` = 0 Hz.

### Suku D dan D-boost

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

Penjelasan baris per baris sudah ada di [bab 02](02-filter.md#suku-d). Yang penting di bab ini:

- Baris 781: **D pada pengukuran**. `rateTarget` tidak muncul, jadi sentakan stik tidak menghasilkan lonjakan D. Respons terhadap stik ditangani P dan CD.
- Baris 786: kD × (1/Δt) mengubah selisih per iterasi menjadi turunan per detik. Karena 1/Δt terukur, D tetap benar walau periode iterasi bergeser.
- Untuk yaw default (D = 0, tanpa satuan), baris 777-779 melewati semuanya, termasuk D-boost.

```c
// src/main/flight/pid.c:745-765
static float FAST_CODE applyDBoost(pidState_t *pidState, float currentRateTarget, float dT, float dT_inv) {

    float dBoost = 1.0f;

    const float dBoostGyroDelta = (pidState->gyroRate - pidState->previousRateGyro) * dT_inv;
    const float dBoostGyroAcceleration = fabsf(biquadFilterApply(&pidState->dBoostGyroLpf, dBoostGyroDelta));
    const float dBoostRateAcceleration = fabsf((currentRateTarget - pidState->previousRateTarget) * dT_inv);

    if (dBoostGyroAcceleration >= dBoostRateAcceleration) {
        //Gyro is accelerating faster than setpoint, we want to smooth out
        dBoost = scaleRangef(dBoostGyroAcceleration, 0.0f, dBoostMaxAtAlleceleration, 1.0f, dBoostMax);
    } else {
        //Setpoint is accelerating, we want to boost response
        dBoost = scaleRangef(dBoostRateAcceleration, 0.0f, pidState->dBoostTargetAcceleration, 1.0f, dBoostMin);
    }

    dBoost = pt1FilterApply4(&pidState->dBoostLpf, dBoost, D_BOOST_LPF_HZ, dT);
    dBoost = constrainf(dBoost, dBoostMin, dBoostMax);

    return dBoost;
}
```

- Baris 749-750: percepatan gyro (deg/s²) melewati biquad 80 Hz, lalu nilai mutlak.
- Baris 751: percepatan setpoint (deg/s²), tanpa filter. Karena `rcCommand` sudah dihaluskan PT3, nilainya mulus.
- Baris 753-759: memilih penguatan (gangguan) atau pelemahan (stik).
- Baris 761-762: PT1 7 Hz lalu potong ke [0,5; 1,25].

### I-term relax dan pembekuan besaran

```c
// src/main/flight/pid.c:898-912
static float FAST_CODE applyItermRelax(const int axis, float currentPidSetpoint, float itermErrorRate)
{
    if (itermRelax) {
        if (axis < FD_YAW || itermRelax == ITERM_RELAX_RPY) {

            const float setpointLpf = pt1FilterApply(&windupLpf[axis], currentPidSetpoint);
            const float setpointHpf = fabsf(currentPidSetpoint - setpointLpf);

            const float itermRelaxFactor = MAX(0, 1 - setpointHpf / MC_ITERM_RELAX_SETPOINT_THRESHOLD);
            return itermErrorRate * itermRelaxFactor;
        }
    }

    return itermErrorRate;
}
```

- Baris 901: roll dan pitch selalu, yaw hanya jika `RPY`.
- Baris 903-904: HPF setpoint = |setpoint − PT1₁₅(setpoint)|.
- Baris 906-907: faktor linear 1 → 0 saat HPF 0 → 40 deg/s.

```c
// src/main/flight/pid.c:791-798
static void FAST_CODE applyItermLimiting(pidState_t *pidState) {
    if (pidState->itermLimitActive) {
        pidState->errorGyroIf = constrainf(pidState->errorGyroIf, -pidState->errorGyroIfLimit, pidState->errorGyroIfLimit);
    } else
    {
        pidState->errorGyroIfLimit = fabsf(pidState->errorGyroIf);
    }
}
```

- Baris 792-793: saat aktif, potong ke catatan terakhir.
- Baris 796: saat tidak aktif, catat |I| sekarang.

### Saturasi dari mixer

```c
// src/main/flight/mixer.c:148-156
float getMotorMixRange(void)
{
    return motorMixRange;
}

bool mixerIsOutputSaturated(void)
{
    return motorMixRange >= 1.0f;
}
```

```c
// src/main/flight/mixer.c:610-623
    #define THROTTLE_CLIPPING_FACTOR    0.33f
    motorMixRange = (float)rpyMixRange / (float)throttleRange;
    if (motorMixRange > 1.0f) {
        for (int i = 0; i < motorCount; i++) {
            rpyMix[i] /= motorMixRange;
        }

        // Allow some clipping on edges to soften correction response
        throttleMin = throttleMin + (throttleRange / 2) - (throttleRange * THROTTLE_CLIPPING_FACTOR / 2);
        throttleMax = throttleMin + (throttleRange / 2) + (throttleRange * THROTTLE_CLIPPING_FACTOR / 2);
    } else {
        throttleMin = MIN(throttleMin + (rpyMixRange / 2), throttleMin + (throttleRange / 2) - (throttleRange * THROTTLE_CLIPPING_FACTOR / 2));
        throttleMax = MAX(throttleMax - (rpyMixRange / 2), throttleMin + (throttleRange / 2) + (throttleRange * THROTTLE_CLIPPING_FACTOR / 2));
    }
```

- Baris 611: m = rentang rpyMix / rentang throttle.
- Baris 612-615: jika m > 1, koreksi semua motor diskala turun agar muat. Inilah "jenuh". Sisanya dibahas di [05-mixer.md](05-mixer.md).

### Heading hold di kode

```c
// src/main/flight/pid.c:984-1004
static uint8_t getHeadingHoldState(void)
{
    // Don't apply heading hold if overall tilt is greater than maximum angle inclination
    if (calculateCosTiltAngle() < headingHoldCosZLimit) {
        return HEADING_HOLD_DISABLED;
    }

    int navHeadingState = navigationGetHeadingControlState();
    // NAV will prevent MAG_MODE from activating, but require heading control
    if (navHeadingState != NAV_HEADING_CONTROL_NONE) {
        // Apply maghold only if heading control is in auto mode
        if (navHeadingState == NAV_HEADING_CONTROL_AUTO) {
            return HEADING_HOLD_ENABLED;
        }
    }
    else if (ABS(rcCommand[YAW]) == 0 && FLIGHT_MODE(HEADING_MODE)) {
        return HEADING_HOLD_ENABLED;
    }

    return HEADING_HOLD_UPDATE_HEADING;
}
```

- Baris 987-988: heading hold dimatikan jika kemiringan total melewati batas. `headingHoldCosZLimit` = cos(45°)·cos(45°) = 0,5 untuk default (`src/main/flight/pid.c:1350-1351`), artinya kemiringan > 60°.
- Baris 991-998: navigasi bisa meminta kendali heading otomatis.
- Baris 999-1000: mode HEADING HOLD aktif dan stik yaw tepat di tengah (sesudah deadband).
- Baris 1003: selain itu, target heading hanya diperbarui.

```c
// src/main/flight/pid.c:1009-1021
float pidHeadingHold(float dT)
{
    float headingHoldRate;

    /* Convert absolute error into relative to current heading */
    int16_t error = DECIDEGREES_TO_DEGREES(attitude.values.yaw) - headingHoldTarget;

    /* Convert absolute error into relative to current heading */
    if (error > 180) {
        error -= 360;
    } else if (error < -180) {
        error += 360;
    }
```

- Baris 1014: `attitude.values.yaw` dalam decidegree (0-3599) diubah ke derajat, lalu disimpan sebagai `int16_t`.
- Baris 1017-1021: error dibungkus ke ±180°, jadi heading hold selalu memutar lewat jalan terpendek.

```c
// src/main/flight/pid.c:1053-1057
    headingHoldRate = error * pidBank()->pid[PID_HEADING].P / 30.0f;
    headingHoldRate = constrainf(headingHoldRate, -pidProfile()->heading_hold_rate_limit, pidProfile()->heading_hold_rate_limit);
    headingHoldRate = pt1FilterApply4(&headingHoldRateFilter, headingHoldRate, HEADING_HOLD_ERROR_LPF_FREQ, dT);

    return headingHoldRate;
```

- Baris 1053: P/30 (deg/s per deg).
- Baris 1054: batas `heading_hold_rate_limit` (deg/s).
- Baris 1055: PT1 2 Hz (`src/main/flight/pid.h:36`).

### Smith predictor di kode

```c
// src/main/flight/smith_predictor.c:56-66
void smithPredictorInit(smithPredictor_t *predictor, float delay, float strength, uint16_t filterLpfHz, uint32_t looptime) {
    if (delay > 0.1f) {
        predictor->enabled = true;
        predictor->samples = (delay * 1000) / looptime;
        predictor->idx = 0;
        predictor->smithPredictorStrength = strength;
        pt1FilterInit(&predictor->smithPredictorFilter, filterLpfHz, US2S(looptime));
    } else {
        predictor->enabled = false;
    }
}
```

- Baris 57: aktif hanya jika delay > 0,1 ms. Default 0 ms, jadi mati.
- Baris 59: jumlah sampel = delay (ms) × 1000 / looptime (µs). Disimpan di `uint8_t`, buffer maksimum 64 sampel (`src/main/flight/smith_predictor.h:33-39`).

```c
// src/main/flight/smith_predictor.c:37-54
float FAST_CODE applySmithPredictor(uint8_t axis, smithPredictor_t *predictor, float sample) {
    UNUSED(axis);
    if (predictor->enabled) {
        predictor->data[predictor->idx] = sample;

        predictor->idx++;
        if (predictor->idx > predictor->samples) {
            predictor->idx = 0;
        }

        // filter the delayed data to help reduce the overall noise this prediction adds
        float delayed = pt1FilterApply(&predictor->smithPredictorFilter, predictor->data[predictor->idx]);
        float delayCompensatedSample = predictor->smithPredictorStrength * (sample - delayed);

        sample += delayCompensatedSample;
    }
    return sample;
}
```

- Baris 40-45: buffer cincin dengan panjang N + 1. Setelah `idx` dinaikkan, `data[idx]` adalah sampel N iterasi yang lalu.
- Baris 48: cabang tertunda difilter PT1.
- Baris 49-51: tambahkan s × (sekarang − tertunda) ke sampel sekarang.

Inisialisasi untuk ketiga sumbu dengan setting yang sama: `src/main/flight/pid.c:355-377`.

## Setting terkait

Semua default dari INAV 9.1.0. Daftar lengkap ada di `docs/Settings.md` INAV. "Tanpa satuan" berarti angka bulat yang dibagi konstanta internal (lihat [Skala gain internal](#skala-gain-internal-dan-satuannya)).

| CLI | Default | Satuan | Efek di kode |
|---|---|---|---|
| `mc_p_roll` / `mc_p_pitch` | 40 / 40 (`src/main/fc/settings.yaml:1861`, `src/main/fc/settings.yaml:1837`) | tanpa satuan, /31 → unit mixer per deg/s | kP (`src/main/flight/pid.c:593`) |
| `mc_i_roll` / `mc_i_pitch` | 30 / 30 (`src/main/fc/settings.yaml:1867`, `src/main/fc/settings.yaml:1843`) | tanpa satuan, /4 → unit mixer per deg | kI (`src/main/flight/pid.c:594`) |
| `mc_d_roll` / `mc_d_pitch` | 23 / 23 (`src/main/fc/settings.yaml:1873`, `src/main/fc/settings.yaml:1849`) | tanpa satuan, /1905 → unit mixer per deg/s² | kD (`src/main/flight/pid.c:595`) |
| `mc_cd_roll` / `mc_cd_pitch` / `mc_cd_yaw` | 60 / 60 / 60 (`src/main/fc/settings.yaml:1879`, `src/main/fc/settings.yaml:1855`, `src/main/fc/settings.yaml:1903`) | tanpa satuan, /7270 → unit mixer per deg/s² setpoint | kCD (`src/main/flight/pid.c:596`) |
| `mc_p_yaw` / `mc_i_yaw` / `mc_d_yaw` | 85 / 45 / 0 (`src/main/fc/settings.yaml:1885-1897`) | tanpa satuan, skala sama | `src/main/flight/pid.c:593-595` |
| `mc_p_level` | 20 (`src/main/fc/settings.yaml:1909`) | tanpa satuan, /6,56 → 1/s | P sudut (`src/main/flight/pid.c:702`) |
| `mc_i_level` | 15 (`src/main/fc/settings.yaml:1915`) | Hz | PT1 pada target laju ANGLE (`src/main/flight/pid.c:715-718`) |
| `mc_d_level` | 75 (`src/main/fc/settings.yaml:1921`) | % defleksi stik | transisi HORIZON (`src/main/flight/pid.c:617`) |
| `max_angle_inclination_rll` / `_pit` | 450 / 450 (`src/main/fc/settings.yaml:2017`, `src/main/fc/settings.yaml:2023`) | decidegree (45°) | `src/main/flight/pid.c:647-648` |
| `roll_rate` / `pitch_rate` / `yaw_rate` | 20 / 20 / 20 (`src/main/fc/settings.yaml:1434-1446`) | 10 deg/s (200 deg/s) | `src/main/flight/pid.c:442`, batas loop sudut `src/main/flight/pid.c:702` |
| `rc_expo` / `rc_yaw_expo` | 70 / 20 (`src/main/fc/settings.yaml:1420`, `src/main/fc/settings.yaml:1426`) | % | `src/main/fc/rc_curves.c:59` |
| `deadband` / `yaw_deadband` | 2 / 2 (`src/main/fc/settings.yaml:1794`, `src/main/fc/settings.yaml:1799`) | µs defleksi | `src/main/fc/fc_core.c:197` |
| `rc_filter_auto` / `rc_filter_smoothing_factor` / `rc_filter_lpf_hz` | ON / 30 / 50 (`src/main/fc/settings.yaml:742`, `src/main/fc/settings.yaml:747`, `src/main/fc/settings.yaml:735`) | - / % / Hz | PT3 interpolasi RC (`src/main/fc/rc_smoothing.c:118-145`) |
| `mc_cd_lpf_hz` | 30 (`src/main/fc/settings.yaml:2327`) | Hz | PT3 turunan setpoint (`src/main/flight/pid.c:349-353`) |
| `dterm_lpf_hz` / `dterm_lpf_type` | 110 / PT2 (`src/main/fc/settings.yaml:2029`, `src/main/fc/settings.yaml:2034`) | Hz / - | efektif biquad 110 Hz, [bab 02](02-filter.md#rantai-d-term) |
| `yaw_lpf_hz` | 0 (`src/main/fc/settings.yaml:2039`) | Hz, 0 = mati | LPF suku P yaw (`src/main/flight/pid.c:1381-1386`) |
| `mc_iterm_relax` / `mc_iterm_relax_cutoff` | RP / 15 (`src/main/fc/settings.yaml:2264`, `src/main/fc/settings.yaml:2270`) | - / Hz | `src/main/flight/pid.c:898-912` |
| `iterm_windup` | 50 (`src/main/fc/settings.yaml:2068`) | % rentang throttle | W di `src/main/flight/pid.c:1358`, dipakai `src/main/flight/pid.c:1316` |
| `pid_iterm_limit_percent` | 33 (`src/main/fc/settings.yaml:2074`) | % batas jumlah PID | `src/main/flight/pid.c:946-949` |
| `airmode_type` | STICK_CENTER (`src/main/fc/settings.yaml:1820`) | - | state `ANTI_WINDUP` (`src/main/fc/fc_core.c:773-791`) |
| `rate_accel_limit_roll_pitch` / `_yaw` | 0 / 10000 (`src/main/fc/settings.yaml:2080`, `src/main/fc/settings.yaml:2085`) | deg/s² | `src/main/flight/pid.c:729-736` |
| `d_boost_min` / `d_boost_max` | 0,5 / 1,25 (`src/main/fc/settings.yaml:2277`, `src/main/fc/settings.yaml:2284`) | pengali (tanpa satuan) | `src/main/flight/pid.c:755-762` |
| `d_boost_max_at_acceleration` | 7500 (`src/main/fc/settings.yaml:2291`) | deg/s² | `src/main/flight/pid.c:755` |
| `d_boost_gyro_delta_lpf_hz` | 80 (`src/main/fc/settings.yaml:2298`) | Hz | `src/main/flight/pid.c:345` |
| `antigravity_gain` / `_accelerator` / `_cutoff_lpf_hz` | 1 / 1 / 15 (`src/main/fc/settings.yaml:2301`, `src/main/fc/settings.yaml:2308`, `src/main/fc/settings.yaml:2315`) | pengali / pengali / Hz | gain 1 = mati (`src/main/flight/pid.c:542`) |
| `tpa_rate` / `tpa_breakpoint` / `tpa_on_yaw` | 0 / 1500 / OFF (`src/main/fc/settings.yaml:1391`, `src/main/fc/settings.yaml:1397`, `src/main/fc/settings.yaml:1411`) | % / µs / - | `src/main/flight/pid.c:496-510`, `src/main/flight/pid.c:592` |
| `heading_hold_rate_limit` | 90 (`src/main/fc/settings.yaml:2092`) | deg/s | `src/main/flight/pid.c:1054` |
| `nav_mc_heading_p` | 60 (`src/main/fc/settings.yaml:2149`) | tanpa satuan, /30 → 1/s | `src/main/flight/pid.c:1053` |
| `smith_predictor_delay` / `_strength` / `_lpf_hz` | 0 / 0,5 / 50 (`src/main/fc/settings.yaml:2346`, `src/main/fc/settings.yaml:2339`, `src/main/fc/settings.yaml:2353`) | ms / pengali / Hz | `src/main/flight/smith_predictor.c:56-66` |
| `pid_type` | AUTO (`src/main/fc/settings.yaml:2324`) | - | `src/main/flight/pid.c:1392-1404` |
| `looptime` | 500 (`src/main/fc/settings.yaml:240`) | µs | koefisien filter PID dan kCD (`src/main/flight/pid.c:325`, `src/main/flight/pid.c:596`) |

## Yang dicek di firmware Anda

Kode firmware ESP32 Anda belum tersedia, jadi daftar ini generik. Setiap butir menyebut besaran yang bisa diukur, nilai INAV sebagai pembanding, dan cara mengukurnya.

### INAV vs PID hobi yang naif

"PID naif" di sini adalah pola yang sering muncul di firmware buatan sendiri: satu PID per sumbu pada **sudut** (sudut dari filter komplementer, stik langsung menjadi sudut target), D dihitung dari **error**, I tanpa batas, dan `dt` berupa konstanta yang diasumsikan.

Kolom "Gejala di udara" adalah **analisis saya**, bukan isi kode INAV. Pita frekuensi adalah perkiraan untuk quad 5-7 inci dan bisa bergeser dengan ukuran frame.

| Aspek | INAV 9.1.0 | PID naif | Gejala di udara (analisis) |
|---|---|---|---|
| Struktur | Kaskade: P sudut (3,05 1/s) → PID laju per sumbu di 2000 Hz (`src/main/flight/pid.c:1280-1327`) | Satu PID pada sudut | Penolakan gangguan hanya secepat loop sudut. Menaikkan P agar quad "kaku" membuat goyangan lambat **2-8 Hz** setelah stik dilepas atau saat angin. Menurunkannya membuat quad "melayang" dan hanyut. Tidak ada satu set gain yang memuaskan keduanya. |
| Sinyal umpan balik dalam | Gyro terfilter (deg/s), delay ≈ 3,8 ms pada jalur P ([bab 02](02-filter.md#delay-fase-rantai-default-dengan-angka)) | Sudut estimasi (D dari selisih sudut) | Selisih sudut per iterasi berisik dan tertunda oleh filter komplementer. D besar menghasilkan dengung **50-200 Hz** dan motor panas, D kecil tidak meredam. |
| D | Pada pengukuran: −kD·dω/dt (`src/main/flight/pid.c:781`) | Pada error: kD·de/dt | **Kick** di setiap perubahan setpoint. Jika setpoint berupa tangga per paket RX (50 Hz), D menghasilkan paku pada **laju paket RX** dan harmoniknya, terdengar sebagai "tik-tik" atau buzz saat stik bergerak, dan sentakan tajam saat stik disentak. |
| I | Relax, antiWindupScaler, back-calculation, batas 165 unit, beku saat jenuh, reset saat tidak di-arm (`src/main/flight/pid.c:937-953`, `src/main/fc/fc_core.c:769-791`) | `I += e·dt` tanpa batas | **Windup**: setelah flip, punch-out, atau tertahan di tanah sebelum lepas landas, quad terus berbelok ke satu arah **0,2-2 s** sampai I habis (*bounce-back*). Saat lepas landas dari tanah miring, quad bisa terbalik karena I menumpuk selama di tanah. |
| dt | Δt terukur untuk I dan D (`src/main/fc/fc_core.c:927-928`, `src/main/flight/pid.c:1225`) | Konstanta | Jika loop sebenarnya lebih lambat dari asumsi (misalnya terhambat I2C, `printf`, Wi-Fi), I dan D salah skala sebanding rasio Δt, dan jitter berubah menjadi derau pada D. Gain yang "pas" di meja menjadi salah saat terbang. |
| Laju loop | 2000 Hz PID, gyro 4000 Hz ([bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi)) | Sering 100-500 Hz, kadang tidak tetap | Delay tambahan per iterasi menurunkan margin fase loop laju. Gejala: osilasi **15-40 Hz** yang muncul saat P atau D dinaikkan sedikit. |
| Feedforward | CD: turunan setpoint, PT3 30 Hz (`src/main/flight/pid.c:923-929`) | Tidak ada | Respons stik lamban, tertinggal, terasa "karet". Bukan sumber ketidakstabilan, tetapi pilot cenderung menaikkan P untuk menutupinya, yang lalu memicu osilasi. |
| Yaw | Rate loop P 85, I 45 (tanpa satuan), D 0, batas 400 unit (`src/main/flight/pid.c:1505-1510`) | Tidak ada loop, atau loop sudut dari gyro yang diintegralkan | Yaw hanyut pelan atau berputar sendiri saat throttle berubah (torsi reaksi berubah). Dengan loop sudut dari integral gyro, hanyut bias gyro menjadi putaran pelan. |
| Saturasi | Mixer menskala turun koreksi dan memberi tahu PID (`src/main/flight/mixer.c:611-615`, `src/main/flight/pid.c:1316`) | Motor dipotong per motor | Pada throttle penuh atau nol, koreksi satu sumbu hilang sebagian dan sumbu lain ikut terganggu. Gejala: quad "melompat" atau berguling saat punch-out atau saat throttle diturunkan cepat. |

### Pemeriksaan kode

1. **Apakah pengendali berkaskade (sudut → laju) atau satu PID sudut?**
   - Cari di kode: apakah ada variabel target laju (deg/s) yang dibandingkan langsung dengan gyro (deg/s)? Jika PID Anda membandingkan sudut dengan sudut dan D-nya adalah gyro, itu setara kaskade dengan loop dalam hanya P, tanpa I laju.
   - Nilai INAV: loop sudut P saja, 3,05 (deg/s)/deg, dipotong ±200 deg/s, PT1 15 Hz. Loop laju PID penuh.
   - Uji: terbangkan mode laju saja (ACRO) dengan loop sudut dimatikan dan setel loop laju sampai stabil. Baru tambahkan loop sudut. Jika tidak bisa terbang di ACRO, masalahnya di loop laju, bukan di IMU.
2. **Apakah D pada pengukuran?**
   - Cari: `d = (error - prevError)/dt` berarti D pada error. INAV: `d = (prevGyro - gyro)/dt` (`src/main/flight/pid.c:781`).
   - Uji: log suku D pada ≥ 500 Hz sambil menyentak stik dari tengah ke penuh. D pada error menghasilkan paku sebesar kD × Δsetpoint/dt pada satu sampel. D pada pengukuran tidak.
3. **Apakah ada batas I, dan pembekuan saat motor jenuh?**
   - Nilai INAV: |I| ≤ 33% dari batas keluaran (165 dari 500), laju I diskala 1 → 0 saat koreksi memakai 50% → 100% rentang throttle, I direset saat tidak di-arm dan saat throttle rendah tanpa airmode.
   - Hitung di kode Anda: rentang keluaran PID maksimum dibagi rentang motor. Jika I bisa melebihi sepertiga rentang koreksi, tambahkan batas.
   - Uji: pegang quad di tanah (aman, tanpa baling-baling) dengan throttle di atas idle dan miringkan 20° selama 3 s. Log I. INAV akan berhenti di 165 unit. Tanpa batas, I terus naik.
   - Cek juga: apakah I direset sebelum arm dan selama throttle nol? Jika tidak, I menumpuk dari getaran saat quad di meja.
4. **Apakah dt diukur atau diasumsikan?**
   - Ukur: toggle GPIO di awal setiap iterasi dan lihat dengan logic analyzer atau osiloskop, atau simpan selisih `esp_timer_get_time()` (µs) ke buffer RAM dan cetak sesudahnya. Laporkan rata-rata, minimum, maksimum, dan standar deviasi.
   - Nilai INAV: periode 500 µs, Δt terukur dipakai untuk I dan D. Jika jitter Anda > 10% periode (> 50 µs pada 2000 Hz, > 250 µs pada 400 Hz), ukur dt setiap iterasi dan pakai di I dan D. Jika gyro dibaca lewat I2C, satu pembacaan 14 byte memakan ≈ 390 µs ([bab 01](01-sensor-gyro-acc.md)), yang sendirian sudah mendekati seluruh periode 500 µs.
   - Cek juga: koefisien LPF Anda dihitung dari dt yang mana. Jika dari dt asumsi dan loop sebenarnya 30% lebih lambat, cutoff efektif turun 30% dan delay naik.
5. **Apakah gain roll dan pitch sama pada frame simetris?**
   - Nilai INAV default: roll dan pitch identik, P 40, I 30, D 23, CD 60 (semua tanpa satuan, `src/main/fc/settings.yaml:1837-1879`).
   - Jika gain Anda berbeda jauh antara roll dan pitch pada frame X simetris, kemungkinan ada masalah lain yang "ditambal" gain: urutan atau arah motor di mixer salah, sumbu sensor tertukar, atau satu motor/ESC lebih lemah. Cek dengan uji langkah yang sama pada kedua sumbu: waktu naik dan overshoot harus mirip (beda < 20%).
   - Untuk membandingkan gain Anda dengan INAV, ubah ke satuan fisik: berapa µs perintah motor per deg/s error (INAV: 1,29 µs per deg/s untuk P), per derajat error terakumulasi (INAV: 7,5 µs untuk I), dan per deg/s² (INAV: 0,0121 µs untuk D).
6. **Apakah ada loop laju yaw?**
   - Nilai INAV: yaw selalu rate loop, P 2,74 µs per deg/s, I 11,25 µs per deg, tanpa D, batas keluaran 400 µs, target 200 deg/s pada stik penuh, pembatas percepatan 10000 deg/s².
   - Uji: hover, lalu naikkan dan turunkan throttle cepat tanpa menyentuh yaw. Ukur yaw dari gyro. Dengan rate loop dan I, laju yaw kembali ke 0 deg/s dalam beberapa ratus ms. Tanpa loop, quad berputar mengikuti perubahan torsi.

### Pemeriksaan tambahan

- **Satuan keluaran PID.** Pastikan Anda tahu satuan keluaran PID Anda dalam µs motor atau persen throttle, dan batasnya. INAV: ±500 µs roll/pitch, ±400 µs yaw, dengan rentang throttle 920 µs.
- **Kurva stik.** INAV: rate 200 deg/s pada stik penuh, expo 70 %. Jika stik Anda langsung linear ke 500 deg/s atau lebih, tengah stik akan terlalu sensitif dan pilot memicu osilasi sendiri.
- **Penghalusan setpoint.** INAV menghaluskan `rcCommand` dengan PT3 sekitar 19 Hz untuk RX 50 Hz. Jika setpoint Anda berupa tangga per paket RX dan Anda punya suku turunan setpoint, tambahkan filter.
- **Urutan dalam satu iterasi.** Baca gyro, filter, hitung PID, mixer, tulis motor, dalam satu iterasi dengan periode tetap ([bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi)). Ukur waktu dari pembacaan gyro sampai penulisan motor: di INAV, keduanya ada dalam satu task PID.

### Prosedur uji dengan log

1. Tambahkan log biner ke RAM (bukan `printf` di dalam loop) dengan kolom: waktu (µs), dt (µs), setpoint laju (deg/s), gyro (deg/s), P, I, D, keluaran, dan empat perintah motor. Laju log ≥ 500 Hz.
2. Uji langkah di ACRO: sentak stik roll ke 50% lalu lepaskan, ulangi untuk pitch. Ukur waktu naik ke 90% setpoint, overshoot (%), dan frekuensi osilasi sesudahnya (Hz).
3. Bandingkan dengan pola: overshoot dengan osilasi 2-8 Hz → loop sudut atau I terlalu kuat. Osilasi 15-40 Hz → P atau D laju terlalu tinggi, atau delay loop terlalu besar. Derau 50-200 Hz pada D dan motor → filter D atau getaran ([bab 02](02-filter.md)). Belokan lambat setelah manuver → windup I.
4. Ubah satu hal per percobaan, dan catat dt rata-rata serta maksimum setiap kali.
