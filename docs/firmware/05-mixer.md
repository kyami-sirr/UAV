# 05 - Mixer: matriks Quad X, desaturasi, airmode, throttle, idle, dan batas motor

Bab ini membedah **mixer** motor multirotor INAV 9.1.0: fungsi yang mengubah tiga keluaran PID (`axisPID[ROLL/PITCH/YAW]`) dan satu perintah throttle menjadi empat perintah motor. Mixer adalah tempat terakhir di mana firmware masih "berpikir" dalam sumbu roll/pitch/yaw. Sesudahnya yang ada hanya angka per motor. Karena itu kesalahan di sini (urutan motor, tanda bobot, cara memotong nilai yang melewati batas) tidak bisa diperbaiki oleh tuning PID mana pun, dan sering terasa sebagai "quad tidak stabil".

Posisi mixer di dalam satu iterasi ada di [urutan kanonik bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi), langkah 11: sesudah PID (langkah 10, [04-pid.md](04-pid.md)) dan sebelum tulis motor (langkah 12, [06-output-motor.md](06-output-motor.md)). Kompensasi throttle saat miring dan pembatas daya ada di langkah 9, sebelum PID. Urutan itu tidak diulang di sini.

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69). Hanya jalur multirotor (quad X) yang dibahas. `mixTable()` punya cabang untuk pesawat (MANUAL passthrough), motor reversibel (3D), VTOL (*transition mixing*), dan *turtle mode*. Cabang-cabang itu disebut satu kalimat saja dan tidak dibedah.

## Konsep

### Istilah yang dipakai

- **Mixer** (pencampur): fungsi yang mengubah perintah per sumbu (roll, pitch, yaw, throttle) menjadi perintah per motor. Di INAV namanya `mixTable()` (`src/main/flight/mixer.c:489`).
- **Motor mix table** / **mmix**: tabel bobot per motor. Tiap motor punya empat angka: bobot throttle, roll, pitch, yaw (`src/main/flight/mixer.h:60-65`). Di CLI diatur dengan perintah `mmix` (`docs/Mixer.md:42`).
- **Bobot** (*weight*): seberapa besar dan ke arah mana satu motor harus berubah untuk satu unit perintah sumbu. +1 artinya motor dipercepat, −1 diperlambat.
- **rpyMix**: bagian perintah motor yang berasal dari roll/pitch/yaw saja, sebelum throttle ditambahkan (`src/main/flight/mixer.c:537-540`).
- **Saturasi**: perintah motor yang dihitung melewati batas bawah (idle) atau batas atas (2000 µs), sehingga motor tidak bisa menjalankannya.
- **Clipping** (pemotongan): memotong nilai yang melewati batas ke batas itu, per motor, tanpa mengubah motor lain.
- **Desaturasi**: mengubah **seluruh set** perintah motor (menggeser throttle dan/atau mengecilkan koreksi) agar semua motor muat di dalam batas, sehingga **perbandingan** antar motor tetap benar.
- **Airmode**: mode di mana mixer tetap bekerja penuh saat stik throttle di posisi paling bawah, sehingga quad tetap bisa dikendalikan sikapnya walau throttle nol. Tanpa airmode, throttle rendah berarti motor berhenti atau idle rata, tanpa koreksi.
- **Idle** (`throttle_idle`): perintah motor terendah saat armed dan berputar, default 1080 µs.
- **Motor stop**: saat armed dan stik throttle di bawah, motor benar-benar dihentikan (bukan idle).
- **`motorMixRange`**: rentang koreksi rpyMix dibagi rentang throttle, tanpa satuan. ≥ 1 berarti mixer jenuh. Angka ini dibaca PID untuk anti-windup ([04-pid.md](04-pid.md#antiwindupscaler-dari-saturasi-mixer)).
- **Props in / props out**: arah putar baling-baling. *Props in*: baling-baling depan berputar ke arah dalam (ke arah badan) dilihat dari depan. Default mixer INAV Quad X mengasumsikan *props in* (diturunkan di [Penomoran motor dan arah putar](#penomoran-motor-dan-arah-putar)).

### Apa yang dikerjakan mixer, dan kenapa ia menentukan stabilitas

PID ([04-pid.md](04-pid.md)) menghasilkan tiga angka: "saya butuh torsi roll sekian, pitch sekian, yaw sekian". Quad tidak punya aktuator roll. Ia hanya punya empat motor. Mixer menerjemahkan torsi yang diminta menjadi **selisih** kecepatan antar motor:

- **Roll** (miring kanan): motor kiri dipercepat, motor kanan diperlambat.
- **Pitch** (hidung turun, konvensi INAV): motor belakang dipercepat, motor depan diperlambat (`docs/Mixer.md:33`).
- **Yaw**: torsi yaw di quad tidak berasal dari dorongan, tetapi dari **torsi reaksi** (*drag torque*) baling-baling. Baling-baling yang berputar searah jarum jam (CW) mendorong badan berputar berlawanan arah jarum jam (CCW), dan sebaliknya. Untuk yaw, dua motor yang berputar searah dipercepat dan dua lainnya diperlambat.
- **Throttle**: semua motor naik bersama.

Pada quad X dengan bobot ±1, keempat pola ini **saling tegak lurus** (ortogonal): menaikkan roll tidak mengubah total dorongan, pitch, atau yaw. Itulah sebabnya PID tiap sumbu bisa dituning terpisah. Sifat ini hanya berlaku selama **tidak ada motor yang terpotong**. Begitu satu motor menyentuh batas, sumbu-sumbu mulai saling mengganggu. Bagian [Kenapa desaturasi penting](#kenapa-desaturasi-penting-clipping-merusak-sumbu-lain) menunjukkan angkanya.

### Tabel mixer default firmware kosong

Firmware INAV 9.1.0 **tidak** membawa tabel Quad X. Semua bobot direset ke nol (`src/main/flight/mixer_profile.c:61-68`). Bobot ±1 Quad X datang dari preset Configurator (`configurator/js/model.js:81-96`) atau dari perintah CLI `mmix`. Dengan tabel kosong, `computeMotorCount()` menghitung 0 motor (`src/main/flight/mixer.c:124-136`), dan tidak ada motor yang ditulis. Brief tugas menyebut "default QUADX mixer table". Di 9.1.0 tabel itu hanya ada di Configurator, dan bab ini memakai preset tersebut.

### Penomoran motor dan arah putar

Preset Quad X Configurator (`configurator/js/model.js:89-94`). Urutan argumen `MotorMixRule` adalah throttle, roll, pitch, yaw (`configurator/js/motorMixRule.js:5`). Nomor motor = nomor pin output motor (`docs/Mixer.md:42`).

| Motor | Posisi | Throttle | Roll | Pitch | Yaw (bobot) | Arah putar yang dituntut (dilihat dari atas) |
|---|---|---|---|---|---|---|
| M1 | belakang kanan (REAR_R) | 1 | −1 | +1 | −1 | CW |
| M2 | depan kanan (FRONT_R) | 1 | −1 | −1 | +1 | CCW |
| M3 | belakang kiri (REAR_L) | 1 | +1 | +1 | +1 | CCW |
| M4 | depan kiri (FRONT_L) | 1 | +1 | −1 | −1 | CW |

```
              DEPAN
   M4 FRONT_L        M2 FRONT_R
     (CW)              (CCW)
          \          /
           \        /
            [  FC  ]
           /        \
          /          \
     (CCW)              (CW)
   M3 REAR_L         M1 REAR_R
            BELAKANG
```

Dari mana arah putar itu? Bukan dari kode firmware: firmware tidak tahu arah putar fisik. Ia diturunkan dari tiga fakta yang bisa dicek:

1. Stik yaw ke kanan menghasilkan `rcCommand[YAW]` **negatif**, karena INAV membalik tandanya (`src/main/fc/fc_core.c:404-406`). Saat loop laju bekerja, `axisPID[YAW]` untuk "putar hidung ke kanan" juga negatif.
2. Mixer memakai `−motorYawMultiplier × input[YAW] × bobot_yaw` (`src/main/flight/mixer.c:540`), dengan `motorYawMultiplier = 1` pada default (`src/main/flight/mixer.c:233-237`). Jadi untuk `input[YAW]` negatif, motor dengan bobot yaw **+1** (M2, M3) dipercepat. Dokumentasi INAV menyatakan hal yang sama: bobot yaw positif berarti motor dipercepat untuk permintaan yaw searah jarum jam dilihat dari atas (`docs/Mixer.md:34`).
3. Fisika: badan berputar CW jika baling-baling yang berputar **CCW** dipercepat (torsi reaksi berlawanan arah putar baling-baling).

Maka M2 dan M3 harus berputar CCW, M1 dan M4 CW: konfigurasi *props in*. Jika quad Anda *props out*, INAV menyediakan `motor_direction_inverted = ON`, yang membuat `motorYawMultiplier = −1` dan membalik seluruh kolom yaw (`src/main/flight/mixer.c:233-237`, `src/main/fc/settings.yaml:1234-1238`).

### Kenapa urutan motor atau arah baling-baling yang salah terasa seperti "tidak stabil"

Bagian ini adalah **analisis saya** atas akibat fisik, bukan isi kode INAV. Kodenya sendiri tidak memeriksa apakah tabel cocok dengan perangkat keras.

| Kesalahan | Akibat pada loop | Yang dirasakan |
|---|---|---|
| Dua motor satu sisi tertukar dengan sisi lain (misalnya M1↔M3) | Tanda roll terbalik untuk pasangan itu. Koreksi roll memperbesar error: umpan balik positif. | Quad langsung terbalik ke satu sisi begitu lepas dari tanah, dalam < 0,5 s. Ini bukan osilasi, ini *flip* seketika. |
| Depan dan belakang tertukar (M1↔M2, M3↔M4) | Tanda pitch terbalik. | Terbalik ke depan/belakang saat lepas landas. |
| Satu motor saja salah posisi (misalnya M2↔M4, diagonal) | Roll benar untuk sebagian, pitch dan yaw tercampur. Koreksi satu sumbu bocor ke sumbu lain. | Bergoyang tidak teratur, hanyut diagonal, kadang berputar yaw. Terasa seperti "PID jelek" dan tidak membaik dengan tuning. |
| Semua arah putar terbalik dari yang diasumsikan tabel (*props out* dengan tabel *props in*) | Tanda yaw terbalik: koreksi yaw memperbesar laju yaw. | Quad berputar yaw makin cepat begitu lepas landas, atau putaran yaw melambat lalu "kabur". Roll/pitch bisa tampak normal. |
| Satu motor berputar terbalik dengan baling-baling yang benar untuk arah sebaliknya | Motor itu memberi dorongan jauh lebih kecil atau negatif. | Pojok itu jatuh, quad terbalik ke arah motor tersebut. |
| Board diputar 90° tetapi tabel tidak | Roll dan pitch tertukar dengan salah satu tandanya terbalik. | Sangat goyang, cenderung berputar spiral (*toilet bowl* parah) atau terbalik. |

Single-rotor ESP32 Anda tidak punya alokasi semacam ini: tidak ada selisih antar motor yang harus bertanda benar. Karena itu kesalahan tabel mixer adalah kandidat penyebab yang **khas quad** dan harus dicek sebelum tuning (lihat [Yang dicek di firmware Anda](#yang-dicek-di-firmware-anda)).

### Kenapa desaturasi penting: clipping merusak sumbu lain

Bayangkan throttle tinggi dan PID meminta roll besar. Motor kiri harus naik di atas 2000 µs. Ada dua pilihan:

1. **Clipping per motor** (pola naif): motor kiri dipotong ke 2000 µs, motor lain dibiarkan. Selisih kiri-kanan mengecil, jadi roll yang terjadi lebih kecil dari yang diminta. Lebih buruk lagi, jika permintaan juga berisi yaw atau pitch, pemotongan hanya mengenai sebagian motor, sehingga **sumbu yang tidak diminta ikut bergerak**. Contoh nyata dengan angka ada di [Matematika](#clipping-membuat-sumbu-saling-bocor): permintaan roll 300 dan yaw 150 unit tanpa pitch menghasilkan pitch 75 unit yang tidak diminta, dan yaw hanya 75 unit.
2. **Desaturasi**: geser throttle untuk semua motor (atau kecilkan seluruh koreksi secara proporsional) sehingga tidak ada motor yang terpotong. Total dorongan berubah sedikit (quad naik atau turun sesaat), tetapi **arah** torsi tetap tepat: roll, pitch, dan yaw tetap dalam perbandingan yang diminta PID.

Prinsipnya: **sikap lebih penting daripada ketinggian.** Perkiraan kualitatif (analisis saya, bukan dari kode): kehilangan 50 µs throttle selama 20 ms hampir tidak terasa sebagai perubahan ketinggian, sedangkan kehilangan otoritas roll selama 20 ms di tengah koreksi bisa membuat quad miring beberapa derajat dan memicu osilasi. Pada throttle rendah (turun cepat, *propwash*), tanpa desaturasi motor yang harus diperlambat sudah di idle dan tidak bisa turun lagi, sehingga koreksi hanya setengah. Quad terasa "lembek" dan bergoyang saat turun.

### Bagaimana INAV 9.1.0 melakukannya

INAV memakai satu algoritma (warisan Cleanflight, komentar "Initial mixer concept by bdoiron74", `src/main/flight/mixer.c:530`), yang **selalu aktif** apa pun setting airmode:

1. Hitung `rpyMix` tiap motor dan rentangnya R = maks − min (`src/main/flight/mixer.c:536-546`).
2. `motorMixRange = R / 920` (`src/main/flight/mixer.c:611`).
3. Jika R ≤ 920 µs: **geser throttle**. Throttle dibatasi ke sebuah jendela sehingga motor terendah tidak di bawah idle. Di sisi atas, jendela hanya menjamin motor tertinggi ≤ 2000 µs untuk R sampai ≈ 308 µs. Untuk R yang lebih besar, batas atas throttle tetap diturunkan, tetapi tidak cukup jauh, sehingga motor teratas bisa terpotong. Komentar "Allow some clipping on edges" (`src/main/flight/mixer.c:617`) hanya ada di cabang jenuh (langkah 4), dan dari kode tidak bisa dipastikan apakah clipping di cabang ini disengaja. Rumusnya di [Matematika](#jendela-throttle-penurunan-dari-kode).
4. Jika R > 920 µs: **skala turun** semua rpyMix dengan faktor yang sama agar rentangnya 920 µs (`src/main/flight/mixer.c:612-615`), lalu batasi throttle ke jendela [1388, 1999] µs.
5. Tambahkan throttle, lalu potong tiap motor ke [1080, 2000] µs (`src/main/flight/mixer.c:628-634`).

Hasilnya **asimetris**: INAV menjaga otoritas penuh di throttle rendah (throttle diangkat sampai 308 µs di atas idle), tetapi di throttle tinggi otoritas satu sumbu dibatasi sekitar 154 unit (selisih ≈ 309 µs antar sisi), dan sisa permintaan terpotong di motor teratas. Ini dibahas dengan angka di [Contoh numerik](#contoh-numerik-quad-x-lengkap).

### Airmode di INAV 9.1.0: bukan cabang di mixer

Di beberapa firmware lain, airmode adalah cabang di dalam mixer. Di INAV 9.1.0 **tidak**: `mixTable()` tidak membaca status airmode sama sekali. Airmode hanya memengaruhi **apakah mixer dijalankan** saat stik throttle di bawah:

- `getMotorStatus()` mengembalikan `MOTOR_STOPPED_USER` jika stik throttle rendah (kanal RC mentah < `min_check` 1100 µs) **dan** airmode tidak aktif (`src/main/flight/mixer.c:677-700`, `src/main/fc/rc_controls.c:114-132`).
- Jika motor "stop", `mixTable()` keluar lebih awal dan semua motor diisi `motorValueWhenStopped` (`src/main/flight/mixer.c:502-509`). Dengan `motorstop_on_low = ON` (default) nilainya `min_command` 1000 µs, motor benar-benar berhenti. Dengan `OFF` nilainya idle 1080 µs, rata untuk keempat motor (`src/main/flight/mixer.c:256-260`). Dalam kedua kasus **tidak ada koreksi sikap**.
- Tanpa airmode, I-term juga direset selama throttle rendah (`src/main/fc/fc_core.c:783-786`).
- Pengangkatan throttle di langkah 3 (`src/main/flight/mixer.c:621`) berjalan **setiap kali mixer berjalan**, dengan atau tanpa airmode, misalnya saat stik throttle sedikit di atas `min_check` dan `rcCommand[THROTTLE]` mendekati idle. Airmode hanya memperluasnya ke daerah stik throttle rendah: dengan airmode aktif, `mixTable()` tetap berjalan walau stik di bawah `min_check`, sehingga throttle diangkat dari 1080 µs secukupnya agar koreksi muat. **Itulah efek airmode yang sebenarnya.**

Default 9.1.0: fitur `AIRMODE` dinyalakan oleh `createDefaultConfig()` (`src/main/fc/config.c:296`), dan `airmode_type = STICK_CENTER` (`src/main/fc/settings.yaml:1818-1822`), yang membuat airmode aktif terus selama fitur menyala (`src/main/fc/rc_modes.c:71-76`). Jadi pada konfigurasi default, mixer **selalu** berjalan saat armed, dan motor berputar di idle 1080 µs dengan otoritas penuh walau stik throttle di bawah. Dengan `STICK_CENTER`, saat stik throttle rendah I-term dibekukan (`ANTI_WINDUP`) jika stik roll/pitch di tengah **atau** `motorstop_on_low` menyala (`src/main/fc/fc_core.c:774-778`). Karena `motorstop_on_low = ON` secara default, pada konfigurasi default I dibekukan setiap kali stik throttle rendah, apa pun posisi stik lain. Alasannya: quad kemungkinan masih di tanah, dan I yang menumpuk di tanah membuat quad terbalik saat lepas landas.

### Prioritas yaw

INAV 9.1.0 **tidak** memberi prioritas khusus pada yaw di dalam mixer. Saat jenuh, roll, pitch, dan yaw diskala dengan faktor yang sama (`src/main/flight/mixer.c:613-615`). Satu-satunya perlakuan khusus yaw ada di PID: batas `axisPID[YAW]` ±400 unit, dibanding ±500 untuk roll/pitch (`src/main/flight/pid.c:1505-1510`). Akibatnya yaw paling banyak memakan 800 dari 920 µs rentang throttle. Brief tugas menyebut "yaw authority priority". Yang ada di kode hanya batas ±400 ini.

Catatan fisik (analisis saya): torsi yaw per µs jauh lebih kecil daripada torsi roll/pitch per µs, karena yaw berasal dari torsi hambat baling-baling, bukan dari dorongan × lengan. Maka permintaan yaw besar (misalnya saat quad melawan putaran) cepat memenuhi rentang motor dan, lewat penskalaan bersama, ikut mengecilkan roll dan pitch. Batas ±400 membatasi efek itu.

### Throttle: dari stik ke `mixerThrottleCommand`

1. Stik throttle mentah (1000-2000 µs) dipotong ke [`min_check`, 2000] = [1100, 2000] µs, diskala ke 0-1000, lalu dilewatkan kurva throttle (`src/main/fc/rc_controls.c:134-143`). Kurva memetakan 0-1000 ke [idle, 2000] = [1080, 2000] µs (`src/main/fc/rc_curves.c:39-54`). Dengan `thr_mid = 50` dan `thr_expo = 0` (`src/main/fc/settings.yaml:1370-1381`) kurvanya linear. Jadi `rcCommand[THROTTLE]` **sudah** di [1080, 2000] µs dan stik paling bawah = idle.
2. Navigasi (althold, poshold, RTH) bisa menimpa `rcCommand[THROTTLE]` ([07-navigasi-estimasi-posisi.md](07-navigasi-estimasi-posisi.md)).
3. Kompensasi throttle saat miring, opsional (`src/main/fc/fc_core.c:864-884`).
4. Pembatas arus/daya, default mati (`src/main/flight/power_limits.c:138-148`).
5. Di mixer: `throttle_scale` (default 1,0) dan kompensasi tegangan baterai (fitur `THR_VBAT_COMP`, default mati) (`src/main/flight/mixer.c:589-604`).

### Kompensasi throttle saat miring

Saat quad miring θ, hanya komponen cos θ dari dorongan yang melawan gravitasi. Agar tidak turun, dorongan harus dikali 1/cos θ. INAV melakukannya di `applyThrottleTiltCompensation()` (`src/main/fc/fc_core.c:864-884`), **hanya** jika navigasi memintanya (mode yang mengatur ketinggian sendiri, kekuatan 100%) atau jika `throttle_tilt_comp_str` > 0 % dan mode ANGLE/HORIZON aktif. Default `throttle_tilt_comp_str = 0` (`src/main/fc/settings.yaml:3939-3944`), jadi pada ACRO/ANGLE manual default **tidak ada** kompensasi.

### Idle dan batas motor

- **Idle**: `min_command + (2000 − min_command) × throttle_idle / 100` = 1000 + 1000 × 8 % = **1080 µs** (`src/main/flight/mixer.c:108-115`). Batas atas `getMaxThrottle()` = **2000 µs**, konstanta, bukan setting (`src/main/flight/mixer.c:60`, `src/main/flight/mixer.c:727-739`).
- **Armed dan terbang**: setiap motor dipotong ke [1080, 2000] µs (`src/main/flight/mixer.c:633`). Motor tidak pernah turun di bawah idle selama mixer berjalan. Ini penting: motor yang berhenti di udara butuh waktu puluhan ms untuk berputar lagi, dan selama itu pojok tersebut tidak punya kendali.
- **Failsafe**: batas bawah diturunkan ke `min_command` 1000 µs (`src/main/flight/mixer.c:630-631`).
- **Disarmed**: `motor_disarmed[]` = `min_command` 1000 µs (`src/main/flight/mixer.c:249`, `src/main/flight/mixer.c:263-265`).

## Matematika

### Satuan

| Besaran | Variabel | Satuan dan rentang | Rujukan |
|---|---|---|---|
| Keluaran PID | `axisPID[axis]` | unit mixer (int16), ±500 roll/pitch, ±400 yaw | `src/main/flight/pid.c:1505-1510` |
| Bobot | `currentMixer[i].roll/pitch/yaw/throttle` | tanpa satuan (float), Quad X ±1 | `src/main/flight/mixer.h:60-65` |
| Pengali skala | `mixerScale` | tanpa satuan, 1,0 (0,5 jika motor reversibel) | `src/main/flight/mixer.c:66`, `src/main/flight/mixer.c:224-226` |
| Koreksi per motor | `rpyMix[i]` | µs (int16) | `src/main/flight/mixer.c:537-540` |
| Throttle | `mixerThrottleCommand` | µs, 1080 sampai 2000 | `src/main/flight/mixer.c:590` |
| Rentang throttle | `throttleRange` | µs, 920 | `src/main/flight/mixer.c:608` |
| Rasio jenuh | `motorMixRange` | tanpa satuan | `src/main/flight/mixer.c:611` |
| Perintah motor | `motor[i]` | µs (int16), 1080 sampai 2000 | `src/main/flight/mixer.c:628-634` |
| Nilai DShot | `motorValue` | langkah DShot, 48 sampai 2047 (0 = berhenti) | `src/main/flight/mixer.c:403-412`, `src/main/flight/mixer.h:31-33` |

**1 unit `axisPID` = 1 µs pada setiap motor**, tepat, jika tiga syarat terpenuhi: bobot ±1 (Quad X), `mixerScale = 1` (tanpa fitur `REVERSIBLE_MOTORS`, `src/main/flight/mixer.c:224-226`), dan `motorMixRange ≤ 1` (tidak ada penskalaan turun, `src/main/flight/mixer.c:612-615`). Jika `motorMixRange > 1`, 1 unit = 1/`motorMixRange` µs. Satuan µs ini adalah skala PWM. Untuk protokol PWM/OneShot/Multishot nilai `motor[i]` diteruskan apa adanya ke driver (`src/main/flight/mixer.c:443`). Untuk DShot nilainya diubah ke langkah DShot: 1 µs ≈ 2 langkah (lihat [Konversi ke DShot](#konversi-ke-dshot)).

### Mixer sebagai perkalian matriks

Untuk satu motor i (`src/main/flight/mixer.c:537-540`, `src/main/flight/mixer.c:628`):

`rpyMix_i = (p · P_i + r · R_i − s · y · Y_i) · mixerScale`

`motor_i = rpyMix_i + clamp(T · throttle_i, Tmin, Tmax)`, lalu dipotong ke [1080, 2000] µs.

dengan r, p, y = `axisPID[ROLL/PITCH/YAW]` (unit), T = throttle (µs), s = `motorYawMultiplier` (+1 default). Untuk Quad X default (s = 1, mixerScale = 1) dalam bentuk matriks:

```
| m1 |   | 1 |       | −1  +1  +1 |   | r |
| m2 | = | 1 | · T + | −1  −1  −1 | · | p |
| m3 |   | 1 |       | +1  +1  −1 |   | y |
| m4 |   | 1 |       | +1  −1  +1 |
```

Kolom ketiga adalah −Y_i (kolom yaw tabel dikali −1 oleh kode). Kolom-kolom matriks 4×3 ini saling ortogonal, dan tiap kolom punya jumlah kuadrat 4 dan jumlah 0. Dua akibat yang berguna:

1. **Throttle tidak mengubah torsi.** Jumlah tiap kolom 0, jadi menambah T yang sama ke semua motor tidak menggeser roll/pitch/yaw.
2. **Torsi yang benar-benar dihasilkan bisa dihitung balik dari perintah motor.** Untuk sumbu a dengan kolom w: `a_terkirim = ¼ · Σ w_i · motor_i`. Selama tidak ada motor terpotong, hasilnya tepat sama dengan a yang diminta. Rumus ini dipakai di tabel-tabel di bawah ("terkirim"), dan bisa Anda pakai di ESP32 untuk memeriksa mixer Anda dari log motor.

Sebagai model fisik (analisis, bukan isi kode): torsi roll ≈ (L/√2) · Σ R_i · ΔF_i, dengan L jarak motor ke pusat dan ΔF_i perubahan dorongan motor i. Selama ΔF_i kira-kira sebanding dengan perubahan µs di sekitar titik hover, "unit terkirim" di atas sebanding dengan torsi.

### Jendela throttle: penurunan dari kode

Notasi: R = `rpyMixRange` (µs), Rt = `throttleRange` = 2000 − 1080 = 920 µs, c = Rt × 0,33 / 2 = 151,8 µs (`src/main/flight/mixer.c:610`). Pembagian R/2 dan Rt/2 adalah pembagian bilangan bulat. Hasil akhir disimpan di `int16_t`, jadi dipotong ke arah nol.

**Kasus R ≤ 920 µs** (`src/main/flight/mixer.c:621-622`):

- `Tmin = min(1080 + R/2, 1080 + 460 − 151,8)` = min(1080 + R/2, 1388) µs.
- `Tmax = max(2000 − R/2, Tmin + 460 + 151,8)`. Perhatikan: baris 622 memakai `throttleMin` yang **sudah diperbarui** di baris 621, jadi `Tmax = max(2000 − R/2, Tmin + 611,8)`.

Dari situ ada tiga daerah:

| R (µs) | Tmin (µs) | Tmax (µs) | Akibat |
|---|---|---|---|
| 0 - 308 | 1080 + R/2 | 2000 − R/2 | Desaturasi sempurna. Throttle digeser sehingga semua motor muat, di bawah dan di atas. |
| 308 - 616 | 1080 + R/2 | 1691 + R/2 | Bawah tetap sempurna. Di atas, throttle boleh sampai 1691 + R/2, jadi motor tertinggi bisa mencapai 1691 + R > 2000: **clipping atas sampai R − 308 µs**. |
| 616 - 920 | 1388 | 1999 | Throttle diangkat paling banyak ke 1388. Motor terendah = 1388 − R/2 < 1080 jika R > 616: **clipping bawah sampai R/2 − 308 µs**. Clipping atas tetap terjadi pada throttle tinggi. |

Batas 308 µs: 2000 − R/2 = 1080 + R/2 + 611,8 → R = 308,2. Batas 616 µs: 1080 + R/2 = 1388,2 → R = 616,4.

**Kasus R > 920 µs** (`src/main/flight/mixer.c:612-619`): semua rpyMix dibagi `motorMixRange` = R/920 sehingga rentangnya menjadi 920 µs. Lalu `Tmin = 1080 + 460 − 151,8` = 1388 µs, dan `Tmax = Tmin + 460 + 151,8` = 1999 µs (lagi-lagi memakai `Tmin` yang baru).

Komentar kode menyebut tujuan "allow some clipping on edges". Jika maksudnya jendela simetris di tengah ±151,8 µs, `Tmax` seharusnya 1080 + 460 + 151,8 = 1691 µs. Karena `Tmax` dihitung dari `Tmin` yang sudah diperbarui, nilainya 1999 µs. Apakah itu disengaja tidak bisa dipastikan dari kode. Yang pasti di 9.1.0: untuk R ≤ 308 µs, batas atas `Tmax = 2000 − R/2` dan tidak ada clipping atas. Untuk 308 < R ≤ 616 µs, `Tmax = 1691 + R/2`. Jika throttle di bawah `Tmax` (seperti Contoh 3), throttle tidak diturunkan dan INAV sama dengan mixer naif. Jika throttle di atas `Tmax`, throttle **memang diturunkan** ke `Tmax`, motor sisi bawah berada di ≈ 1691 µs, dan motor sisi atas di 2000 µs. Akibatnya otoritas satu sumbu di sisi atas dibatasi ≈ 154 unit (selisih 309 µs), bukan desaturasi penuh. Contoh pada throttle 2000 µs: R = 400 µs (roll 200 unit) → INAV 1691/1691/2000/2000 µs (roll terkirim 154,5 unit), naif 1800/1800/2000/2000 µs (100 unit). R = 320 µs → throttle diturunkan 149 µs ke 1851 µs. Untuk R > 616 µs, `Tmax` = 1999 µs dan praktis tidak ada penurunan.

**Asumsi simetris.** Rumus memakai R/2 di kedua sisi, artinya mengasumsikan rpyMix simetris terhadap nol (komentar "assumption: symetrical about zero", `src/main/flight/mixer.c:532`). Pada Quad X, jumlah keempat rpyMix selalu 0, tetapi maks dan min tidak selalu sama besar. Contoh: r = p = y = 100 unit memberi rpyMix (+100, −300, +100, +100) µs. R = 400 µs, tetapi motor terendah ada 300 µs di bawah throttle, bukan 200. Pada throttle 1300 µs (di dalam jendela [1280, 1891] µs), M2 = 1000 µs terpotong ke 1080, dan roll/pitch/yaw terkirim masing-masing 80 unit, bukan 100.

### `motorMixRange` dan anti-windup

`motorMixRange = R / 920` (`src/main/flight/mixer.c:611`). Ia **tidak** bergantung pada posisi throttle. Akibatnya (analisis dari rumus di atas): pada throttle tinggi, motor atas sudah terpotong mulai R ≈ 308 µs (m ≈ 0,33), tetapi `mixerIsOutputSaturated()` baru benar pada m ≥ 1, yaitu R ≥ 920 µs (`src/main/flight/mixer.c:153-156`). PID mengurangi laju I mulai m > 0,5 dengan default `iterm_windup = 50` % ([04-pid.md](04-pid.md#antiwindupscaler-dari-saturasi-mixer)). Jadi pada R antara 308 dan 460 µs di throttle tinggi, ada clipping tanpa pengurangan laju I sama sekali.

### Contoh numerik Quad X lengkap

Semua contoh memakai default 9.1.0: idle 1080 µs, maks 2000 µs, Rt = 920 µs, bobot preset Quad X, `mixerScale = 1`, tanpa failsafe. Nilai dihitung dengan menjalankan ulang baris `src/main/flight/mixer.c:530-645` dalam C, termasuk pemotongan int16. "Naif" adalah mixer yang menambahkan throttle apa adanya lalu memotong tiap motor ke [1080, 2000] µs. "Ideal" adalah desaturasi penuh (geser throttle sejauh perlu, skala jika R > 920 µs). Kolom "ideal" adalah **pembanding konseptual**, bukan perilaku INAV.

`throttle` di tabel adalah `rcCommand[THROTTLE]` (µs). Dengan kurva linear default, 1500 µs setara stik throttle mentah ≈ 1512 µs (`src/main/fc/rc_controls.c:139-142`, `src/main/fc/rc_curves.c:39-54`).

**Contoh 1: hover, roll sedang.** Throttle 1500 µs, `axisPID` roll +100 unit, pitch 0, yaw 0.

- rpyMix = (−100, −100, +100, +100) µs. R = 200 µs, `motorMixRange` = 0,217.
- Jendela: Tmin = min(1180, 1388) = 1180, Tmax = max(1900, 1791) = 1900 µs. Throttle 1500 µs di dalam jendela, tidak digeser.

| Motor | rpyMix (µs) | Sebelum potong (µs) | INAV akhir (µs) | DShot |
|---|---|---|---|---|
| M1 REAR_R | −100 | 1400 | 1400 | 847 |
| M2 FRONT_R | −100 | 1400 | 1400 | 847 |
| M3 REAR_L | +100 | 1600 | 1600 | 1247 |
| M4 FRONT_L | +100 | 1600 | 1600 | 1247 |

Terkirim: roll 100 unit, rata-rata 1500 µs. Tidak ada saturasi. INAV, naif, dan ideal identik. Selama motor tidak menyentuh batas, **jenis mixer tidak penting**.

**Contoh 2: stik throttle paling bawah, roll sedang, dengan dan tanpa airmode.** Throttle 1080 µs (stik < 1100 µs), roll +150 unit.

- Dengan airmode aktif (default): mixer berjalan. R = 300 µs, Tmin = min(1230, 1388) = 1230, Tmax = max(1850, 1841) = 1850 µs. Throttle **diangkat** dari 1080 ke 1230 µs.
- Tanpa airmode (fitur `AIRMODE` mati) dan `motorstop_on_low = ON` (default): `getMotorStatus()` = `MOTOR_STOPPED_USER`, semua motor 1000 µs = berhenti (`src/main/flight/mixer.c:503-505`, `src/main/flight/mixer.c:256-257`).
- Tanpa airmode dan `motorstop_on_low = OFF`: semua motor 1080 µs (`src/main/flight/mixer.c:258-259`).

| Motor | rpyMix (µs) | INAV + airmode (µs) | INAV tanpa airmode, motorstop ON (µs) | tanpa airmode, motorstop OFF (µs) | Naif (µs) |
|---|---|---|---|---|---|
| M1 REAR_R | −150 | 1080 | 1000 (berhenti) | 1080 | 1080 (1080 − 150 = 930, dipotong) |
| M2 FRONT_R | −150 | 1080 | 1000 (berhenti) | 1080 | 1080 (dipotong) |
| M3 REAR_L | +150 | 1380 | 1000 (berhenti) | 1080 | 1230 |
| M4 FRONT_L | +150 | 1380 | 1000 (berhenti) | 1080 | 1230 |
| **Roll terkirim** | | **150 unit** | 0 | 0 | 75 unit |
| **Rata-rata** | | 1230 µs | 1000 µs | 1080 µs | 1155 µs |

Dengan airmode, INAV mengirim seluruh roll yang diminta dan membayarnya dengan dorongan rata-rata +150 µs di atas idle. Mixer naif hanya mengirim separuh, karena sisi yang harus turun sudah di idle. Tanpa airmode, tidak ada kendali sama sekali selama stik throttle di bawah.

**Contoh 3: throttle tinggi, jenuh di atas.** Throttle 1900 µs, roll +300 unit.

- R = 600 µs, `motorMixRange` = 0,652. Tmin = min(1380, 1388) = 1380, Tmax = max(1700, 1991,8) = 1991 µs. Throttle 1900 µs di dalam jendela, **tidak diturunkan**.

| Motor | rpyMix (µs) | Sebelum potong (µs) | INAV akhir (µs) | Naif (µs) | Ideal (µs) |
|---|---|---|---|---|---|
| M1 REAR_R | −300 | 1600 | 1600 | 1600 | 1400 |
| M2 FRONT_R | −300 | 1600 | 1600 | 1600 | 1400 |
| M3 REAR_L | +300 | 2200 | **2000** | 2000 | 2000 |
| M4 FRONT_L | +300 | 2200 | **2000** | 2000 | 2000 |
| **Roll terkirim** | | | **200 unit** | 200 unit | 300 unit |
| **Rata-rata** | | | 1800 µs | 1800 µs | 1700 µs |

Di sini INAV **sama dengan mixer naif**: ia mempertahankan dorongan dan kehilangan sepertiga roll. Desaturasi ideal akan menurunkan throttle 200 µs. Inilah konsekuensi dari jendela atas di [Matematika](#jendela-throttle-penurunan-dari-kode). Untuk roll sampai 154 unit (R ≤ 308 µs), INAV masih menurunkan throttle dan tidak ada clipping.

**Contoh 4: jenuh penuh (R > 920 µs), dua kasus throttle.** Roll +500 unit (batas PID), pitch 0, yaw 0. R = 1000 µs, `motorMixRange` = 1,087. rpyMix diskala ke ±460 µs. Jendela [1388, 1999] µs.

| Motor | rpyMix mentah → diskala (µs) | Throttle 1100: INAV (µs) | Throttle 1100: naif (µs) | Throttle 1900: INAV (µs) | Throttle 1900: naif (µs) |
|---|---|---|---|---|---|
| M1 REAR_R | −500 → −460 | 1080 (928 dipotong) | 1080 | 1440 | 1400 |
| M2 FRONT_R | −500 → −460 | 1080 (928 dipotong) | 1080 | 1440 | 1400 |
| M3 REAR_L | +500 → +460 | 1848 | 1600 | 2000 (2360 dipotong) | 2000 |
| M4 FRONT_L | +500 → +460 | 1848 | 1600 | 2000 (2360 dipotong) | 2000 |
| **Roll terkirim** | | **384 unit** | 260 unit | **280 unit** | 300 unit |
| **Rata-rata** | | 1464 µs | 1340 µs | 1720 µs | 1700 µs |

Pada throttle rendah, INAV mengangkat throttle ke 1388 µs dan memberi 48% lebih banyak roll daripada naif. Pada throttle tinggi, INAV memberi **sedikit lebih sedikit** roll daripada naif (280 vs 300 unit), karena ia mengecilkan koreksi lalu tetap memotong sisi atas. Desaturasi ideal di kedua kasus: ±460 µs di sekitar 1540 µs → 1080/2000 µs, roll 460 unit.

### Clipping membuat sumbu saling bocor

Contoh 3 dan 4 hanya berisi satu sumbu, jadi clipping "hanya" mengecilkan roll. Bahaya sebenarnya muncul saat dua sumbu diminta sekaligus. Throttle 1850 µs, roll +300 unit, yaw +150 unit, pitch 0:

| Motor | rpyMix (µs) | Sebelum potong (µs) | INAV akhir = naif (µs) | Ideal (µs) |
|---|---|---|---|---|
| M1 REAR_R | −150 | 1700 | 1700 | 1400 |
| M2 FRONT_R | −450 | 1400 | 1400 | 1100 |
| M3 REAR_L | +150 | 2000 | 2000 | 1700 |
| M4 FRONT_L | +450 | 2300 | **2000** | 2000 |

Terkirim, dihitung dengan `¼ Σ w_i · motor_i`:

| Sumbu | Diminta (unit) | INAV/naif (unit) | Ideal (unit) |
|---|---|---|---|
| Roll | 300 | 225 | 300 |
| Pitch | 0 | **75** | 0 |
| Yaw | 150 | 75 | 150 |
| Rata-rata throttle | 1850 µs | 1775 µs | 1550 µs |

Hanya satu motor (M4) yang terpotong 300 µs, tetapi akibatnya: roll kurang 25%, yaw kurang 50%, dan muncul **pitch 75 unit yang tidak diminta siapa pun** (hidung turun, karena M4 di depan kehilangan dorongan, dan pitch positif di INAV berarti hidung turun, `docs/Mixer.md:33`). Di iterasi berikutnya PID pitch melihat error dan melawan, yang menambah permintaan, yang menambah clipping. Inilah mekanisme di balik goyangan saat *punch-out* atau saat berbelok tajam dengan throttle tinggi. Desaturasi ideal mengirim semuanya dengan tepat dengan mengorbankan 300 µs throttle sesaat.

Pada R ≤ 920 µs, INAV tidak menskala. Di sisi atas, begitu R > 308 µs, INAV sama dengan mixer naif selama throttle ≤ `Tmax` (seperti contoh ini). Di atas `Tmax` ia menurunkan throttle, tetapi otoritas satu sumbu dibatasi ≈ 154 unit, bukan desaturasi penuh. Di sisi bawah INAV jauh lebih baik daripada naif. Mixer ESP32 Anda sebaiknya setidaknya sebaik INAV di sisi bawah. Jika Anda menulis mixer dari nol, desaturasi penuh (ideal) mudah dan lebih baik di kedua sisi (lihat [Yang dicek](#3-clipping-vs-desaturasi)).

### Kompensasi throttle saat miring

Dari `src/main/fc/fc_core.c:878-881`:

`f = 1 / clamp(cos θ, 0,6, 1)`, `f' = 1 + (f − 1) · S/100`, `T' = idle + (T − idle) · f'`, lalu dibatasi ke [idle, 2000] µs.

θ adalah kemiringan total. cos θ = 1 − 2q1² − 2q2² dari quaternion IMU (`src/main/flight/imu.c:967-970`, [03-estimasi-sikap-imu.md](03-estimasi-sikap-imu.md)). Batas 0,6 membatasi kompensasi pada θ = acos 0,6 = 53,1°, f maksimum 1,667. Contoh: S = 100 %, θ = 30°, T = 1500 µs: f = 1/0,866 = 1,155, T' = 1080 + 420 × 1,155 = 1565 µs. Kompensasi dikalikan pada bagian **di atas idle**, dengan asumsi dorongan kira-kira sebanding dengan µs di atas idle (pendekatan, dorongan nyata lebih dekat ke kuadrat RPM).

### Konversi ke DShot

Untuk DShot non-reversibel (`src/main/flight/mixer.c:403-412`, `src/main/flight/mixer.c:268-291`):

- Jika `motor[i]` < idle 1080 µs: kirim 0 (`DSHOT_DISARM_COMMAND`, motor berhenti).
- Selain itu: `d = 48 + (2047 − 48) · (motor[i] − 1000) / 1000`, dipotong ke [48, 2047], disimpan sebagai int16 (dipotong ke arah nol).

Kemiringannya 1999 langkah per 1000 µs = **1,999 langkah DShot per µs**, jadi 1 unit `axisPID` ≈ 2 langkah DShot. Idle 1080 µs → 48 + 1999 × 0,08 = 207,9 → **207**. 1500 µs → 1047. 2000 µs → 2047. Rentang input dihitung dari `min_command` 1000 µs, bukan dari idle, jadi DShot 48-206 tidak pernah dipakai saat armed.

## Bedah kode

### Tabel default kosong dan preset Configurator

```c
// src/main/flight/mixer_profile.c:61-68
        for (int j = 0; j < MAX_SUPPORTED_MOTORS; j++)
        {
            RESET_CONFIG(motorMixer_t, &instance[i].MotorMixers[j],
                         .throttle = 0,
                         .roll = 0,
                         .pitch = 0,
                         .yaw = 0);
        }
```

Semua motor di semua profil mixer direset ke bobot 0. Tidak ada preset Quad X di firmware.

```js
// configurator/js/model.js:81-96
    {
        id: 3,
        name: 'Quad X',
        model: 'quad_x',
        image: 'quad_x',
        enabled: true,
        legacy: true,
        platform: PLATFORM.MULTIROTOR,
        motorMixer: [
            new MotorMixRule(1.0, -1.0, 1.0, -1.0),          // REAR_R
            new MotorMixRule(1.0, -1.0, -1.0, 1.0),          // FRONT_R
            new MotorMixRule(1.0, 1.0, 1.0, 1.0),            // REAR_L
            new MotorMixRule(1.0, 1.0, -1.0, -1.0),          // FRONT_L
        ],
        servoMixer: []
    }, // 3
```

- Baris 83-88: preset "Quad X", platform multirotor.
- Baris 90-93: satu `MotorMixRule(throttle, roll, pitch, yaw)` per motor, urutan M1 sampai M4. Komentar menyebut posisi. Configurator mengirim tabel ini lewat MSP, dan firmware menyimpannya di `mixerProfiles[].MotorMixers[]`.

### Jumlah motor dan pemuatan tabel

```c
// src/main/flight/mixer.c:117-138
static void computeMotorCount(void)
{
    static bool firstRun = true;
    if (!firstRun) {
        return;
    }
    motorCount = 0;
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        bool isMotorUsed = false;
        for(int j = 0; j< MAX_MIXER_PROFILE_COUNT; j++){
            if (mixerMotorMixersByIndex(j)[i].throttle != 0.0f) {
                isMotorUsed = true;
            }
        }
        // check if done
        if (!isMotorUsed) {
            break;
        }
        motorCount++;
    }
    firstRun = false;
}
```

- Baris 119-122: hanya dihitung sekali sejak boot.
- Baris 124-136: motor ke-i dipakai jika bobot throttle-nya ≠ 0 di salah satu profil mixer. Perhitungan **berhenti pada motor pertama yang tidak dipakai**. Jadi tabel harus berurutan dari M1 tanpa lubang. Jika M3 berbobot throttle 0, M4 juga tidak dihitung.

```c
// src/main/flight/mixer.c:706-710
void loadPrimaryMotorMixer(void) {
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        currentMixer[i] = *primaryMotorMixer(i);
    }
}
```

Tabel profil aktif disalin ke `currentMixer[]` di RAM cepat. `mixTable()` hanya membaca `currentMixer[]`.

### `mixerInit`: skala dan tanda yaw

```c
// src/main/flight/mixer.c:219-238
void mixerInit(void)
{
    computeMotorCount();
    loadPrimaryMotorMixer();
    // in 3D mode, mixer gain has to be halved
    if (feature(FEATURE_REVERSIBLE_MOTORS)) {
        mixerScale = 0.5f;
    }

    throttleDeadbandLow = PWM_RANGE_MIDDLE - rcControlsConfig()->mid_throttle_deadband;
    throttleDeadbandHigh = PWM_RANGE_MIDDLE + rcControlsConfig()->mid_throttle_deadband;

    mixerResetDisarmedMotors();

    if (currentMixerConfig.motorDirectionInverted) {
        motorYawMultiplier = -1;
    } else {
        motorYawMultiplier = 1;
    }
}
```

- Baris 221-222: hitung motor, muat tabel.
- Baris 224-226: dengan fitur `REVERSIBLE_MOTORS` (3D), `mixerScale = 0,5`, karena setengah rentang dipakai untuk arah mundur. Untuk quad biasa `mixerScale` tetap 1,0 dari deklarasinya (`src/main/flight/mixer.c:66`).
- Baris 228-229: deadband throttle tengah untuk mode 3D. Tidak dipakai pada quad biasa.
- Baris 233-237: `motor_direction_inverted` membalik seluruh kolom yaw lewat `motorYawMultiplier`. Ini satu-satunya "saklar arah putar" di INAV.

### Idle, nilai disarmed, dan nilai saat stop

```c
// src/main/flight/mixer.c:108-115
int getThrottleIdleValue(void)
{
    if (!throttleIdleValue) {
        throttleIdleValue = motorConfig()->mincommand + (((getMaxThrottle() - motorConfig()->mincommand) / 100.0f) * currentBatteryProfile->motor.throttleIdle);
    }

    return throttleIdleValue;
}
```

Idle dihitung sekali lalu disimpan. `throttleIdle` adalah persen (`src/main/fc/settings.yaml:1120-1125`). Dengan default: 1000 + (2000 − 1000)/100 × 8 = 1080 µs. Hasil float dipotong ke `int`.

```c
// src/main/flight/mixer.c:240-266
void mixerResetDisarmedMotors(void)
{
    getThrottleIdleValue();

    if (feature(FEATURE_REVERSIBLE_MOTORS)) {
        motorZeroCommand = reversibleMotorsConfig()->neutral;
        throttleRangeMin = throttleDeadbandHigh;
        throttleRangeMax = getMaxThrottle();
    } else {
        motorZeroCommand = motorConfig()->mincommand;
        throttleRangeMin = throttleIdleValue;
        throttleRangeMax = getMaxThrottle();
    }

    reversibleMotorsThrottleState = MOTOR_DIRECTION_FORWARD;

    if (ifMotorstopFeatureEnabled()) {
        motorValueWhenStopped = motorZeroCommand;
    } else {
        motorValueWhenStopped = throttleIdleValue;
    }

    // set disarmed motor values
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        motor_disarmed[i] = motorZeroCommand;
    }
}
```

- Baris 248-251 (cabang non-reversibel): `motorZeroCommand` = `min_command` 1000 µs, batas bawah throttle = idle, batas atas = 2000 µs.
- Baris 256-260: nilai saat "motor stop" adalah 1000 µs (berhenti) jika `motorstop_on_low` ON, atau idle jika OFF.
- Baris 263-265: nilai disarmed = 1000 µs untuk semua motor.

### `mixTable`: keluar awal saat disarmed atau motor stop

```c
// src/main/flight/mixer.c:489-509
void FAST_CODE mixTable(void)
{
#ifdef USE_DSHOT
    if (FLIGHT_MODE(TURTLE_MODE)) {
        applyTurtleModeToMotors();
        return;
    }
#endif
#ifdef USE_DEV_TOOLS
    bool isDisarmed = !ARMING_FLAG(ARMED) || systemConfig()->groundTestMode;
#else
    bool isDisarmed = !ARMING_FLAG(ARMED);
#endif
    bool motorStopIsActive = getMotorStatus() != MOTOR_RUNNING && !isDisarmed;
    if (isDisarmed || motorStopIsActive) {
        for (int i = 0; i < motorCount; i++) {
            motor[i] = isDisarmed ? motor_disarmed[i] : motorValueWhenStopped;
        }
        mixerThrottleCommand = motor[0];
        return;
    }
```

- Baris 491-496: *turtle mode* (membalik quad yang terbalik di tanah, hanya DShot) memakai fungsi lain dan keluar. Tidak dibahas.
- Baris 500: `USE_DEV_TOOLS` dikomentari di `src/main/target/common.h:45`, jadi cabang `#else` ini yang ter-compile.
- Baris 502-509: jika disarmed, motor = `motor_disarmed[]`. Jika armed tetapi `getMotorStatus()` bukan `MOTOR_RUNNING`, motor = `motorValueWhenStopped`. PID tetap dihitung di iterasi ini, tetapi hasilnya dibuang.

```c
// src/main/flight/mixer.c:671-704
motorStatus_e getMotorStatus(void)
{
    if (STATE(NAV_MOTOR_STOP_OR_IDLE)) {
        return MOTOR_STOPPED_AUTO;
    }

    const bool fixedWingOrAirmodeNotActive = STATE(FIXED_WING_LEGACY) || !STATE(AIRMODE_ACTIVE);

    if (throttleStickIsLow() && fixedWingOrAirmodeNotActive) {
        if ((navConfig()->general.flags.nav_overrides_motor_stop == NOMS_OFF_ALWAYS) && failsafeIsActive()) {
            // If we are in failsafe and user was holding stick low before it was triggered and nav_overrides_motor_stop is set to OFF_ALWAYS
            // and either on a plane or on a quad with inactive airmode - stop motor
            return MOTOR_STOPPED_USER;

        } else if (!failsafeIsActive()) {
            // If user is holding stick low, we are not in failsafe and either on a plane or on a quad with inactive
            // airmode - we need to check if we are allowing navigation to override MOTOR_STOP

            switch (navConfig()->general.flags.nav_overrides_motor_stop) {
                case NOMS_ALL_NAV:
                    return navigationInAutomaticThrottleMode() ? MOTOR_RUNNING : MOTOR_STOPPED_USER;

                case NOMS_AUTO_ONLY:
                    return navigationIsFlyingAutonomousMode() ? MOTOR_RUNNING : MOTOR_STOPPED_USER;

                case NOMS_OFF:
                default:
                    return MOTOR_STOPPED_USER;
            }
        }
    }

    return MOTOR_RUNNING;
}
```

- Baris 673-675: navigasi bisa meminta motor stop/idle (misalnya sesudah mendarat).
- Baris 677: untuk multirotor, `fixedWingOrAirmodeNotActive` = airmode **tidak** aktif. Bagian `STATE(FIXED_WING_LEGACY)` hanya untuk pesawat.
- Baris 679: motor bisa stop hanya jika stik throttle rendah **dan** airmode tidak aktif. Dengan airmode aktif fungsi ini langsung ke baris 703.
- Baris 689-699: `nav_overrides_motor_stop` (default `ALL_NAV`, `src/main/fc/settings.yaml:2702-2706`) menjaga motor tetap berputar saat navigasi mengatur throttle.

Definisi "stik throttle rendah":

```c
// src/main/fc/rc_controls.c:114-132
throttleStatus_e FAST_CODE NOINLINE calculateThrottleStatus(throttleStatusType_e type)
{
    int value = rxGetChannelValue(THROTTLE);    // THROTTLE_STATUS_TYPE_RC
    if (type == THROTTLE_STATUS_TYPE_COMMAND) {
        value = rcCommand[THROTTLE];
    }

    bool midThrottle = value > (reversibleMotorsConfig()->deadband_low) && value < (reversibleMotorsConfig()->deadband_high);
    if ((feature(FEATURE_REVERSIBLE_MOTORS) && midThrottle) || (!feature(FEATURE_REVERSIBLE_MOTORS) && (value < rxConfig()->mincheck))) {
        return THROTTLE_LOW;
    }

    return THROTTLE_HIGH;
}

bool throttleStickIsLow(void)
{
    return calculateThrottleStatus(feature(FEATURE_REVERSIBLE_MOTORS) ? THROTTLE_STATUS_TYPE_COMMAND : THROTTLE_STATUS_TYPE_RC) == THROTTLE_LOW;
}
```

Untuk quad non-3D, rendah berarti kanal throttle **mentah** < `min_check` (1100 µs, `src/main/fc/settings.yaml:693-698`), bukan `rcCommand`.

Status airmode untuk multirotor:

```c
// src/main/fc/rc_modes.c:70-108
static void processAirmodeMultirotor(void) {
    if ((rcControlsConfig()->airmodeHandlingType == STICK_CENTER) || (rcControlsConfig()->airmodeHandlingType == STICK_CENTER_ONCE)) {
        if (feature(FEATURE_AIRMODE) || IS_RC_MODE_ACTIVE(BOXAIRMODE)) {
            ENABLE_STATE(AIRMODE_ACTIVE);
        } else {
            DISABLE_STATE(AIRMODE_ACTIVE);
        }
    } else if (rcControlsConfig()->airmodeHandlingType == THROTTLE_THRESHOLD) {

        if (!ARMING_FLAG(ARMED)) {
            /*
             * Disarm disables airmode immediately
             */
            DISABLE_STATE(AIRMODE_ACTIVE);
        } else if (
            !STATE(AIRMODE_ACTIVE) &&
            rcCommand[THROTTLE] > rcControlsConfig()->airmodeThrottleThreshold &&
            (feature(FEATURE_AIRMODE) || IS_RC_MODE_ACTIVE(BOXAIRMODE))
        ) {
            /*
             * Airmode is allowed to be active only after ARMED and then THROTTLE goes above
             * activation threshold
             */
            ENABLE_STATE(AIRMODE_ACTIVE);
        } else if (
            STATE(AIRMODE_ACTIVE) &&
            !feature(FEATURE_AIRMODE) &&
            !IS_RC_MODE_ACTIVE(BOXAIRMODE)
        ) {
            /*
             *  When user disables BOXAIRMODE, turn airmode off as well
             */
            DISABLE_STATE(AIRMODE_ACTIVE);
        }

    } else {
        DISABLE_STATE(AIRMODE_ACTIVE);
    }
}
```

- Baris 71-76: `STICK_CENTER` (default) dan `STICK_CENTER_ONCE`: airmode aktif selama fitur `AIRMODE` menyala atau kotak mode AIRMODE aktif, termasuk saat disarmed.
- Baris 77-104: `THROTTLE_THRESHOLD`: airmode baru aktif sesudah arm dan throttle sekali melewati `airmode_throttle_threshold` (1150 µs default, `src/main/fc/settings.yaml:1823-1828`), lalu tetap aktif sampai disarm. Ini perilaku ala Betaflight, mencegah quad "melompat" di tanah karena I-term atau koreksi saat throttle masih nol.

### `mixTable`: masukan

```c
// src/main/flight/mixer.c:511-528
    int16_t input[3];   // RPY, range [-500:+500]
    // Allow direct stick input to motors in passthrough mode on airplanes
    if (STATE(FIXED_WING_LEGACY) && FLIGHT_MODE(MANUAL_MODE)) {
        // Direct passthru from RX
        input[ROLL] = rcCommand[ROLL];
        input[PITCH] = rcCommand[PITCH];
        input[YAW] = rcCommand[YAW];
    }
    else {
        input[ROLL] = axisPID[ROLL];
        input[PITCH] = axisPID[PITCH];
        input[YAW] = axisPID[YAW];
        if(isMixerTransitionMixing){
            input[ROLL] = input[ROLL] * (currentMixerConfig.transition_PID_mmix_multiplier_roll / 1000.0f);
            input[PITCH] = input[PITCH] * (currentMixerConfig.transition_PID_mmix_multiplier_pitch / 1000.0f);
            input[YAW] = input[YAW] * (currentMixerConfig.transition_PID_mmix_multiplier_yaw / 1000.0f);
        }
    }
```

- Baris 513-518: passthrough MANUAL hanya untuk pesawat (`FIXED_WING_LEGACY`). Tidak berlaku untuk quad.
- Baris 520-522: masukan adalah `axisPID[]` dari [04-pid.md](04-pid.md), int16, ±500/±400 unit.
- Baris 523-527: pengali transisi VTOL. `isMixerTransitionMixing` hanya benar jika kotak mode MIXER TRANSITION aktif (`src/main/flight/mixer_profile.c:213-215`), jadi tidak berlaku untuk quad biasa.

### `mixTable`: rpyMix dan rentangnya

```c
// src/main/flight/mixer.c:530-546
    // Initial mixer concept by bdoiron74 reused and optimized for Air Mode
    int16_t rpyMix[MAX_SUPPORTED_MOTORS];
    int16_t rpyMixMax = 0; // assumption: symetrical about zero.
    int16_t rpyMixMin = 0;

    // motors for non-servo mixes
    for (int i = 0; i < motorCount; i++) {
        rpyMix[i] =
            (input[PITCH] * currentMixer[i].pitch +
            input[ROLL] * currentMixer[i].roll +
            -motorYawMultiplier * input[YAW] * currentMixer[i].yaw) * mixerScale;

        if (rpyMix[i] > rpyMixMax) rpyMixMax = rpyMix[i];
        if (rpyMix[i] < rpyMixMin) rpyMixMin = rpyMix[i];
    }

    int16_t rpyMixRange = rpyMixMax - rpyMixMin;
```

- Baris 532-533: maks dan min mulai dari 0, jadi `rpyMixMax ≥ 0` dan `rpyMixMin ≤ 0` selalu.
- Baris 537-540: matriks di [Matematika](#mixer-sebagai-perkalian-matriks). Yaw dikali `−motorYawMultiplier`. Perkalian int16 × float menghasilkan float, lalu disimpan ke int16 (dipotong ke arah nol).
- Baris 542-543: catat maks dan min.
- Baris 546: R = maks − min, dalam µs.

### `mixTable`: perintah throttle

`if (feature(FEATURE_REVERSIBLE_MOTORS))` di `src/main/flight/mixer.c:558-588` hanya untuk mode 3D. Cabang `#ifdef USE_PROGRAMMING_FRAMEWORK` di baris 551-557 hanya aktif jika logika pemrograman menimpa throttle. Untuk quad biasa, yang berjalan adalah isi blok `else` (`src/main/flight/mixer.c:589-604`):

```c
// src/main/flight/mixer.c:590-603
        mixerThrottleCommand = rcCommand[THROTTLE];
        throttleRangeMin = throttleIdleValue;
        throttleRangeMax = getMaxThrottle();

        // Throttle scaling to limit max throttle when battery is full
#ifdef USE_PROGRAMMING_FRAMEWORK
        mixerThrottleCommand = ((mixerThrottleCommand - throttleRangeMin) * getThrottleScale(currentBatteryProfile->motor.throttleScale)) + throttleRangeMin;
#else
        mixerThrottleCommand = ((mixerThrottleCommand - throttleRangeMin) * currentBatteryProfile->motor.throttleScale) + throttleRangeMin;
#endif
        // Throttle compensation based on battery voltage
        if (feature(FEATURE_THR_VBAT_COMP) && isAmperageConfigured() && feature(FEATURE_VBAT)) {
            mixerThrottleCommand = MIN(throttleRangeMin + (mixerThrottleCommand - throttleRangeMin) * calculateThrottleCompensationFactor(), throttleRangeMax);
        }
```

- Baris 590: throttle = `rcCommand[THROTTLE]`, sudah di [1080, 2000] µs dari kurva throttle, sudah melewati kompensasi miring dan pembatas daya.
- Baris 591-592: rentang throttle [idle, 2000] µs.
- Baris 595-596: `USE_PROGRAMMING_FRAMEWORK` didefinisikan untuk semua target (`src/main/target/common.h:173`), jadi baris 596 yang ter-compile. `getThrottleScale()` mengembalikan `throttle_scale` kecuali logika pemrograman menimpanya (`src/main/programming/logic_condition.c:1139-1145`). Dengan 1,0 baris ini tidak mengubah apa pun.
- Baris 601-603: kompensasi tegangan baterai, butuh fitur `THR_VBAT_COMP`, sensor arus, dan `VBAT`. Default mati.

### `mixTable`: desaturasi

```c
// src/main/flight/mixer.c:606-623
    throttleMin = throttleRangeMin;
    throttleMax = throttleRangeMax;
    throttleRange = throttleMax - throttleMin;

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

- Baris 606-608: jendela awal [1080, 2000] µs, Rt = 920 µs.
- Baris 611: `motorMixRange` = R/Rt. Disimpan di variabel statis dan dibaca PID di iterasi **berikutnya** ([04-pid.md](04-pid.md#antiwindupscaler-dari-saturasi-mixer)).
- Baris 612-615: R > 920 µs: semua rpyMix dibagi faktor yang sama. Perbandingan roll:pitch:yaw dipertahankan (kecuali pembulatan int16).
- Baris 618-619: jendela throttle saat jenuh: [1388, 1999] µs, lihat [Matematika](#jendela-throttle-penurunan-dari-kode).
- Baris 621: batas bawah throttle dinaikkan R/2 agar motor terendah tetap ≥ idle, tetapi paling banyak ke 1388 µs. **Ini pengangkatan throttle ala airmode.**
- Baris 622: batas atas throttle diturunkan R/2 agar motor tertinggi ≤ 2000 µs, tetapi tidak di bawah `throttleMin` baru + 611,8 µs.

### `mixTable`: menjumlahkan dan memotong

```c
// src/main/flight/mixer.c:625-645
    // Now add in the desired throttle, but keep in a range that doesn't clip adjusted
    // roll/pitch/yaw. This could move throttle down, but also up for those low throttle flips.
    for (int i = 0; i < motorCount; i++) {
        motor[i] = rpyMix[i] + constrain(mixerThrottleCommand * currentMixer[i].throttle, throttleMin, throttleMax);

        if (failsafeIsActive()) {
            motor[i] = constrain(motor[i], motorConfig()->mincommand, getMaxThrottle());
        } else {
            motor[i] = constrain(motor[i], throttleRangeMin, throttleRangeMax);
        }

        //stop motors
        if (currentMixer[i].throttle <= 0.0f) {
            motor[i] = motorZeroCommand;
        }
        //spin stopped motors only in mixer transition mode
        if (isMixerTransitionMixing && currentMixer[i].throttle <= -1.05f && currentMixer[i].throttle >= -2.0f && !feature(FEATURE_REVERSIBLE_MOTORS)) {
            motor[i] = -currentMixer[i].throttle * 1000;
            motor[i] = constrain(motor[i], throttleRangeMin, throttleRangeMax);
        }
    }
```

- Baris 628: motor = rpyMix + throttle yang dibatasi jendela. Bobot throttle 1,0, jadi `mixerThrottleCommand × 1` (float, lalu dipotong ke int32 oleh `constrain`, `src/main/common/maths.c:168-176`).
- Baris 630-634: potong akhir per motor: [1000, 2000] µs saat failsafe, [1080, 2000] µs saat normal. Jika jendela throttle tidak cukup (lihat tiga daerah di Matematika), di sinilah clipping terjadi.
- Baris 637-639: motor berbobot throttle ≤ 0 dimatikan. Tidak terjadi pada Quad X.
- Baris 641-644: motor yang hanya berputar saat transisi VTOL. Tidak berlaku.

### Rasio jenuh untuk PID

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

`getMotorMixRange()` dipakai `src/main/flight/pid.c:1316` untuk `antiWindupScaler`. `mixerIsOutputSaturated()` dipakai sebagai salah satu syarat `itermLimitActive`, yang membekukan besaran I (`src/main/flight/pid.c:1140-1149`). Keduanya membaca nilai dari `mixTable()` iterasi sebelumnya, karena `pidController()` dipanggil sebelum `mixTable()` (`src/main/fc/fc_core.c:993-995`).

### Kompensasi throttle saat miring

```c
// src/main/fc/fc_core.c:864-884
static void applyThrottleTiltCompensation(void)
{
    if (STATE(MULTIROTOR)) {
        int16_t thrTiltCompStrength = 0;

        if (navigationRequiresThrottleTiltCompensation()) {
            thrTiltCompStrength = 100;
        }
        else if (systemConfig()->throttle_tilt_compensation_strength && (FLIGHT_MODE(ANGLE_MODE) || FLIGHT_MODE(HORIZON_MODE))) {
            thrTiltCompStrength = systemConfig()->throttle_tilt_compensation_strength;
        }

        if (thrTiltCompStrength) {
            const int throttleIdleValue = getThrottleIdleValue();
            float tiltCompFactor = 1.0f / constrainf(calculateCosTiltAngle(), 0.6f, 1.0f);  // max tilt about 50 deg
            tiltCompFactor = 1.0f + (tiltCompFactor - 1.0f) * (thrTiltCompStrength / 100.f);

            rcCommand[THROTTLE] = setDesiredThrottle(throttleIdleValue + (rcCommand[THROTTLE] - throttleIdleValue) * tiltCompFactor, false);
        }
    }
}
```

- Baris 866: hanya multirotor.
- Baris 869-874: kekuatan 100 % jika navigasi membutuhkannya (`NAV_REQUIRE_THRTILT`, `src/main/navigation/navigation.c:4696-4699`), atau `throttle_tilt_comp_str` % di ANGLE/HORIZON.
- Baris 878: f = 1/cos θ, dengan cos θ dibatasi ≥ 0,6.
- Baris 879: campur f dengan 1 sesuai kekuatan.
- Baris 881: kalikan bagian di atas idle, lalu `setDesiredThrottle(..., false)` membatasi ke [idle, 2000] µs:

```c
// src/main/flight/mixer.c:660-669
uint16_t setDesiredThrottle(uint16_t throttle, bool allowMotorStop)
{
    const uint16_t throttleIdleValue = getThrottleIdleValue();

    if (allowMotorStop && throttle < throttleIdleValue) {
        ENABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
        return throttle;
    }
    return constrain(throttle, throttleIdleValue, getMaxThrottle());
}
```

Dengan `allowMotorStop = false`, hasilnya selalu di [1080, 2000] µs.

```c
// src/main/flight/imu.c:967-970
float calculateCosTiltAngle(void)
{
    return 1.0f - 2.0f * sq(orientation.q1) - 2.0f * sq(orientation.q2);
}
```

Elemen (3,3) matriks rotasi dari quaternion: cos sudut antara sumbu z badan dan vertikal.

### Pembatas daya, default mati

```c
// src/main/flight/power_limits.c:138-148
void powerLimiterApply(int16_t *throttleCommand) {

#ifdef USE_ADC
    if (!activeCurrentLimit && !activePowerLimit) {
        return;
    }
#else
    if (!activeCurrentLimit) {
        return;
    }
#endif
```

`USE_POWER_LIMITS` didefinisikan di `src/main/target/common.h:143`. Semua `limit_*` default 0 (`src/main/fc/settings.yaml:1180-1225`), sehingga batas aktif 0 (`src/main/flight/power_limits.c:83`, `src/main/flight/power_limits.c:99`) dan fungsi keluar di baris 141-143 tanpa mengubah throttle. Jika diaktifkan, ia menurunkan `rcCommand[THROTTLE]` dengan pengendali PI pada arus/daya, sebelum mixer.

### Serah terima ke output

Di `writeMotors()`, untuk DShot tanpa fitur `REVERSIBLE_MOTORS`, yang berjalan adalah isi `else` di `src/main/flight/mixer.c:402-413`:

```c
// src/main/flight/mixer.c:403-412
                motorValue = handleOutputScaling(
                    motor[i],
                    throttleIdleValue,
                    DSHOT_DISARM_COMMAND,
                    motorConfig()->mincommand,
                    getMaxThrottle(),
                    DSHOT_MIN_THROTTLE,
                    DSHOT_MAX_THROTTLE,
                    true
                );
```

Argumennya: masukan `motor[i]`, ambang stop = idle, nilai stop = 0, rentang masukan [`min_command`, 2000] µs, rentang keluaran [48, 2047]. `handleOutputScaling()`:

```c
// src/main/flight/mixer.c:268-291
static uint16_t handleOutputScaling(
    int16_t input,          // Input value from the mixer
    int16_t stopThreshold,  // Threshold value to check if motor should be rotating or not
    int16_t onStopValue,    // Value sent to the ESC when min rotation is required - on motor_stop it is STOP command, without motor_stop it's a value that keeps rotation
    int16_t inputScaleMin,  // Input range - min value
    int16_t inputScaleMax,  // Input range - max value
    int16_t outputScaleMin, // Output range - min value
    int16_t outputScaleMax, // Output range - max value
    bool moveForward        // If motor should be rotating FORWARD or BACKWARD
)
{
    int16_t value;
    if ((moveForward && input < stopThreshold) || (!moveForward && input > stopThreshold)) {
        //Send motor stop command
        value = onStopValue;
    }
    else {
        //Scale input to protocol output values
        value = scaleRangef(input, inputScaleMin, inputScaleMax, outputScaleMin, outputScaleMax);
        value = constrain(value, outputScaleMin, outputScaleMax);
    }

    return value;
}
```

- Baris 280-282: di bawah `stopThreshold` (idle 1080 µs) kirim `onStopValue` = 0, perintah DShot "berhenti".
- Baris 286-287: skala linear [1000, 2000] µs → [48, 2047], dipotong. Fungsi ini di dalam `#if !defined(SITL_BUILD)`, yang ter-compile untuk semua target perangkat keras.

Untuk PWM/OneShot/Multishot non-reversibel, `motorValue = motor[i]` apa adanya (`src/main/flight/mixer.c:443`), lalu `pwmWriteMotor(i, motorValue)` (`src/main/flight/mixer.c:447`). Bagaimana driver mengubah µs ke lebar pulsa OneShot125 atau frame DShot, dan kapan frame dikirim, ada di [06-output-motor.md](06-output-motor.md).

## Setting terkait

Daftar lengkap ada di `docs/Settings.md` INAV. Yang memengaruhi mixer multirotor:

| Setting (CLI) | Default 9.1.0 | Satuan | Yang diubah di kode |
|---|---|---|---|
| `mmix <n> <thr> <roll> <pitch> <yaw>` | tabel kosong (`src/main/flight/mixer_profile.c:61-68`) | bobot tanpa satuan | `currentMixer[]` (`src/main/flight/mixer.c:706-710`), dipakai di `src/main/flight/mixer.c:537-540` dan `src/main/flight/mixer.c:628`. Preset Quad X: `configurator/js/model.js:89-94` |
| `throttle_idle` | 8 (`src/main/fc/settings.yaml:1122`) | % dari (2000 − `min_command`) | Idle 1080 µs (`src/main/flight/mixer.c:111`). Batas bawah mixer (`src/main/flight/mixer.c:591`, `src/main/flight/mixer.c:633`), dasar kurva throttle (`src/main/fc/rc_curves.c:41`), ambang stop DShot (`src/main/flight/mixer.c:405`) |
| `min_command` | 1000 (`src/main/fc/settings.yaml:839`) | µs | Nilai disarmed dan stop (`src/main/flight/mixer.c:249`), dasar rumus idle, titik nol skala DShot (`src/main/flight/mixer.c:407`) |
| `motorstop_on_low` | ON (`src/main/fc/settings.yaml:1258`) | bool | Nilai motor saat stik rendah tanpa airmode: 1000 µs (ON) atau idle (OFF) (`src/main/flight/mixer.c:256-260`) |
| fitur `AIRMODE` (`feature AIRMODE`) | menyala (`src/main/fc/config.c:296`) | bool | Mengaktifkan `AIRMODE_ACTIVE` (`src/main/fc/rc_modes.c:72-76`), yang mencegah motor stop (`src/main/flight/mixer.c:677-679`) |
| `airmode_type` | STICK_CENTER (`src/main/fc/settings.yaml:1820`) | enum | Kapan airmode aktif (`src/main/fc/rc_modes.c:70-108`) dan kapan I dibekukan/direset (`src/main/fc/fc_core.c:773-820`) |
| `airmode_throttle_threshold` | 1150 (`src/main/fc/settings.yaml:1825`) | µs | Hanya untuk `THROTTLE_THRESHOLD` (`src/main/fc/rc_modes.c:86`) |
| `min_check` | 1100 (`src/main/fc/settings.yaml:695`) | µs | Ambang "stik throttle rendah" (`src/main/fc/rc_controls.c:122`) dan titik nol kurva throttle (`src/main/fc/rc_controls.c:137-140`) |
| `thr_mid`, `thr_expo` | 50, 0 (`src/main/fc/settings.yaml:1372`, `src/main/fc/settings.yaml:1378`) | % | Bentuk kurva stik → `rcCommand[THROTTLE]` (`src/main/fc/rc_curves.c:39-54`) |
| `throttle_scale` | 1.0 (`src/main/fc/settings.yaml:1116`) | faktor | Mengecilkan bagian throttle di atas idle (`src/main/flight/mixer.c:596`) |
| `motor_direction_inverted` | OFF (`src/main/fc/settings.yaml:1236`) | bool | `motorYawMultiplier = −1`, membalik kolom yaw (`src/main/flight/mixer.c:233-237`). Untuk *props out* |
| `platform_type` | MULTIROTOR (`src/main/fc/settings.yaml:1241`) | enum | Status `MULTIROTOR` (`src/main/flight/mixer.c:181-183`) |
| `throttle_tilt_comp_str` | 0 (`src/main/fc/settings.yaml:3941`) | % | Kekuatan kompensasi miring di ANGLE/HORIZON (`src/main/fc/fc_core.c:872-879`) |
| `nav_overrides_motor_stop` | ALL_NAV (`src/main/fc/settings.yaml:2704`) | enum | Navigasi menjaga motor tetap berputar (`src/main/flight/mixer.c:689-699`) |
| `thr_comp_weight` dan fitur `THR_VBAT_COMP` | 1, fitur mati (`src/main/fc/settings.yaml:1044`) | faktor | Kompensasi tegangan baterai (`src/main/flight/mixer.c:601-603`, `src/main/sensors/battery.c:506-509`) |
| `limit_cont_current`, `limit_burst_current`, `limit_cont_power`, ... | 0 = mati (`src/main/fc/settings.yaml:1183`) | dA, dW, s | Pembatas daya sebelum mixer (`src/main/flight/power_limits.c:138-148`) |
| `motor_pwm_protocol` | ONESHOT125 (`src/main/fc/settings.yaml:851`) | enum | Memilih cabang DShot atau analog di `writeMotors()` (`src/main/flight/mixer.c:375`). Rincian di [06-output-motor.md](06-output-motor.md) |

Batas atas 2000 µs **bukan** setting: konstanta `MAX_THROTTLE` (`src/main/flight/mixer.c:60`).

## Yang dicek di firmware Anda

Kode firmware ESP32 Anda belum tersedia, jadi daftar ini generik. Setiap butir menyebut besaran yang bisa diukur, nilai INAV sebagai pembanding, dan uji bangku yang konkret.

**Semua uji di bawah adalah uji tanpa baling-baling (*props off*).** Lepas keempat baling-baling sebelum menyalakan motor. Pakai baterai dengan pembatas arus atau catu daya bangku jika ada. Jangan pernah melakukan uji arah motor atau uji miring dengan baling-baling terpasang: satu tanda yang salah membuat quad melompat dan berputar di tangan Anda.

Siapkan dulu satu alat bantu yang dipakai semua uji: **log perintah motor**. Simpan empat nilai `motor[i]` (dalam µs atau langkah DShot) plus throttle dan keluaran PID ke buffer RAM pada ≥ 100 Hz, lalu cetak lewat serial sesudah uji (jangan `printf` di dalam loop). Atau ukur lebar pulsa langsung di pin motor dengan logic analyzer.

### 1. Urutan motor dan arah putar

- **Cetak matriks mix Anda** saat boot, satu baris per motor: nomor pin/kanal, posisi fisik, bobot throttle/roll/pitch/yaw, dan tanda yang benar-benar dipakai di kode (termasuk tanda minus pada yaw jika ada, seperti `src/main/flight/mixer.c:540`). Bandingkan baris per baris dengan [tabel INAV](#penomoran-motor-dan-arah-putar). Jika urutan motor Anda berbeda (misalnya M1 = depan kiri), itu boleh, asalkan **bobot mengikuti posisi**: motor kiri roll +1, motor belakang pitch +1, motor CCW (dilihat dari atas) bobot yaw efektif yang membuatnya naik saat stik yaw kanan.
- **Uji urutan.** Dalam mode uji motor saat disarmed (buat fungsi uji khusus di firmware Anda): nyalakan satu motor saja pada ≈ 1150 µs (atau DShot ≈ 350) selama 2 s, bergiliran M1 sampai M4. Catat motor fisik mana yang berputar. Harus sama dengan posisi di tabel Anda.
- **Uji arah putar.** Saat satu motor berputar pelan, tempelkan selotip kecil di bel motor atau sentuh ringan dengan secarik kertas, atau rekam dengan kamera ponsel *slow motion*. Catat CW/CCW dilihat dari **atas**. Untuk tabel INAV *props in*: M1 CW, M2 CCW, M3 CCW, M4 CW. Setiap motor yang terbalik: tukar dua dari tiga kabel motor (ESC analog/BLHeli) atau balik arah di konfigurasi ESC.
- **Hasil lulus**: 4 dari 4 motor di posisi dan arah yang cocok dengan tabel. Tidak ada "hampir benar".

### 2. Tanda yaw (dan tanda roll/pitch)

- **Uji stik yaw**, armed, props off, mode laju (ACRO) atau ANGLE, throttle di ≈ 1500 µs (pada throttle lebih rendah jendela throttle mengangkat throttle dan memotong motor bawah, sehingga hasilnya tidak simetris). Gerakkan stik yaw penuh ke kanan selama 1 s sambil quad diam di meja. Gyro membaca 0, jadi PID yaw meminta putar kanan penuh. INAV: motor yang **naik** adalah yang berputar **CCW** (M2 dan M3 pada *props in*). Dengan `axisPID[YAW]` jenuh di 400 unit dan throttle 1500 µs, INAV memberi 1100/1900/1900/1100 µs (M1-M4): ±400 µs, simetris. Di firmware Anda: catat dua motor yang naik, lalu cocokkan dengan hasil uji arah putar. Jika yang naik adalah motor CW, tanda yaw Anda terbalik: quad akan berputar sendiri begitu lepas landas.
- **Uji putar tangan** (memeriksa tanda gyro yaw sekaligus): armed, props off, throttle ≈ 1500 µs, stik di tengah. Putar quad di meja searah jarum jam (dilihat dari atas) ≈ 90 deg/s. Loop laju harus melawan: motor **CW** (M1, M4) naik. INAV dengan P yaw ≈ 2,74 µs per deg/s ([04-pid.md](04-pid.md#yang-dicek-di-firmware-anda)) memberi ≈ 2,74 × 90 ≈ 250 µs: motor CW ≈ 1750 µs, motor CCW ≈ 1250 µs pada throttle 1500 µs. Jika motor CCW yang naik, salah satu dari tanda gyro Z atau tanda mix yaw terbalik.
- **Uji miring (roll/pitch)**, mode ANGLE, armed, props off, throttle ≈ 1300 µs. Pegang quad dan miringkan **sisi kanan ke bawah** ≈ 20°, tahan 2 s. Motor di sisi yang **rendah** harus naik: M1 dan M2 (kanan). Ulangi untuk kiri ke bawah (M3, M4 naik), hidung ke bawah (M2, M4 depan naik), hidung ke atas (M1, M3 belakang naik). Besar yang diharapkan di INAV: P sudut 3,05 (deg/s)/deg × 20° = 61 deg/s target laju, × P laju 1,29 µs per deg/s ≈ **79 µs** per motor saat quad diam, lalu bertambah perlahan oleh I sampai batas 165 µs ([04-pid.md](04-pid.md)). Jika motor di sisi **tinggi** yang naik, quad akan terbalik ke sisi itu saat lepas landas.
- **Hasil lulus**: 6 dari 6 arah (yaw kanan, yaw kiri, 4 arah miring) menghasilkan pasangan motor yang benar, dan dua motor lainnya turun dengan besar yang sama (selisih naik vs turun < 10 µs). Kriteria simetri ini hanya berlaku jika tidak ada motor yang menyentuh batas, karena itu uji yaw dilakukan pada throttle ≈ 1500 µs. Selama tidak ada clipping, throttle tidak mengubah selisih ini (jumlah kolom 0).

### 3. Clipping vs desaturasi

- **Baca kode mixer Anda.** Cari `constrain`/`min`/`max` per motor. Jika setiap motor dipotong sendiri-sendiri tanpa ada langkah yang menggeser throttle atau mengecilkan semua koreksi bersama, mixer Anda **naif**. INAV: geser throttle ke jendela (`src/main/flight/mixer.c:621-622`), skala semua koreksi jika R > 920 µs (`src/main/flight/mixer.c:612-615`), baru potong per motor (`src/main/flight/mixer.c:633`).
- **Uji fungsi mixer secara offline** (tanpa motor sama sekali): panggil fungsi mixer Anda dari tes kecil dengan masukan tetap, lalu bandingkan dengan tabel di [Contoh numerik](#contoh-numerik-quad-x-lengkap). Sebelumnya, ubah satuan Anda ke µs: 1 unit INAV = 1 µs pada rentang 920 µs.

  | Masukan (throttle µs; roll, pitch, yaw unit) | INAV M1/M2/M3/M4 (µs) | Naif (µs) |
  |---|---|---|
  | 1500; 100, 0, 0 | 1400/1400/1600/1600 | sama |
  | 1080; 150, 0, 0 | 1080/1080/1380/1380 | 1080/1080/1230/1230 |
  | 1900; 300, 0, 0 | 1600/1600/2000/2000 | sama |
  | 1100; 500, 0, 0 | 1080/1080/1848/1848 | 1080/1080/1600/1600 |
  | 1850; 300, 0, 150 | 1700/1400/2000/2000 | sama |

- **Ukur kebocoran sumbu.** Untuk setiap hasil, hitung `¼ Σ w_i · motor_i` per sumbu (rumus di [Matematika](#mixer-sebagai-perkalian-matriks)). Pada masukan terakhir, pitch terkirim harus 0 untuk desaturasi ideal. INAV dan mixer naif memberi 75 unit. Jika mixer Anda memberi pitch ≠ 0 pada masukan tanpa pitch, sumbu Anda saling bocor saat jenuh.
- **Target untuk ESP32** (rekomendasi, bukan perilaku INAV): paling tidak tiru sisi bawah INAV (angkat throttle agar motor terendah ≥ idle). Lebih baik lagi desaturasi penuh: jika R ≤ rentang, `T' = clamp(T, idle − min(rpyMix), 2000 − max(rpyMix))`; jika R > rentang, skala semua rpyMix dengan rentang/R lalu tengahkan. Kolom "ideal" di contoh numerik adalah hasil rumus ini.

### 4. Idle throttle

- **Ukur**: armed, props off, stik throttle paling bawah, stik lain di tengah. Ukur perintah motor di log atau lebar pulsa di pin. INAV: **1080 µs** (8 % di atas 1000 µs), DShot **207**, keempat motor sama, dan motor **berputar** (airmode default aktif). Disarmed: 1000 µs / DShot 0.
- **Ukur ambang putar nyata tiap motor**: props off, naikkan perintah satu motor dari 1000 µs dengan langkah 5 µs, tunggu 1 s tiap langkah, catat nilai pertama di mana motor berputar stabil (tanpa tersendat). Ulangi untuk keempat motor. Idle Anda harus **di atas nilai terbesar** dengan margin ≥ 20-30 µs. Jika idle Anda di bawah ambang salah satu motor, motor itu berhenti setiap kali mixer menurunkannya ke idle saat koreksi, dan pojok itu kehilangan kendali beberapa puluh ms saat menyala ulang.
- **Cek batas bawah mixer**: apakah mixer Anda pernah mengirim nilai di bawah idle saat armed dan throttle tidak nol? Di INAV tidak pernah (`src/main/flight/mixer.c:633`). Uji: masukan 1100 µs; roll 500 unit ke fungsi mixer. Nilai minimum yang keluar harus ≥ idle.
- **Cek DShot**: jika Anda memakai DShot, pastikan nilai < 48 hanya dipakai untuk "berhenti" (0) dan perintah khusus, bukan sebagai throttle. INAV mengirim 0 jika perintah < idle, selain itu ≥ 207 (`src/main/flight/mixer.c:280-287`).

### 5. Otoritas roll/pitch di throttle nol dan penuh

Ini uji paling penting untuk mixer, karena di kedua ujung itulah perbedaan mixer muncul.

- **Persiapan**: armed, props off, mode ACRO, quad diam di meja. Agar hasilnya bisa dibandingkan angka per angka, buat mode uji yang **menyuntikkan nilai tetap** ke masukan mixer (roll = +300 unit, pitch = yaw = 0) menggantikan keluaran PID, lalu set throttle lewat stik.
- **Throttle nol** (stik paling bawah): INAV dengan airmode → 1080/1080/1680/1680 µs (throttle diangkat ke 1380 µs, roll terkirim 300 unit). INAV tanpa airmode → 1000 µs semua (motor stop). Mixer naif → 1080/1080/1380/1380 µs (roll terkirim 150 unit). Catat selisih kiri-kanan di firmware Anda dan hitung roll terkirim = ¼ × (M3 + M4 − M1 − M2).
- **Throttle penuh** (stik paling atas, 2000 µs): INAV → R = 600 µs, throttle dibatasi ke 1991 µs → 1691/1691/2000/2000 µs (roll terkirim 154 unit). Desaturasi ideal → 1400/1400/2000/2000 µs (300 unit). Mixer naif → 1700/1700/2000/2000 µs (150 unit).
- **Hasil lulus**: roll terkirim di throttle nol ≥ 90 % dari yang disuntikkan (≥ 270 unit dari 300). Jika di bawah 60 %, firmware Anda tidak punya pengangkatan throttle ala airmode, dan quad akan bergoyang atau terbalik saat throttle diturunkan cepat (turun, *propwash*), justru di saat quad paling butuh koreksi. Di throttle penuh, INAV sendiri hanya memberi ≈ 51 %, jadi hasil di bawah itu tidak lebih buruk dari INAV, tetapi desaturasi penuh memberi 100 %.
- **Cek tanpa suntikan** (dengan PID nyata): di throttle nol, gerakkan stik roll penuh selama 1 s. Dengan quad diam, PID meminta laju penuh dan keluarannya naik ke ratusan unit. INAV + airmode: sisi kiri naik ratusan µs di atas idle, sisi kanan tetap 1080 µs. Jika di firmware Anda keempat motor tetap di idle saat stik throttle di bawah, berarti PID/mixer dimatikan di throttle nol (seperti INAV tanpa airmode), dan Anda tidak punya kendali sikap saat throttle dipotong di udara.
