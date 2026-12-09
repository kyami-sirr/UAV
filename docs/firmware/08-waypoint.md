# 08 - Waypoint: model misi, FSM misi, protokol MSP, dan jalur upload Configurator

Bab ini membedah cara INAV 9.1.0 menerbangkan **misi waypoint** pada multirotor: bentuk data satu langkah misi, *state machine* (FSM) yang memindahkan quad dari satu titik ke titik berikutnya, arti setiap aksi (terbang lewat, diam di titik, mendarat, lompat), cara misi diunggah lewat MSP dan disimpan ke EEPROM, serta pesan MSP mana yang dibaca UI selama terbang. Dua kebutuhan pemilik dipakai sebagai benang merah: **"bergerak"** (terbang melewati titik-titik) dan **"diam di titik itu"** (hold di satu titik, berbatas waktu atau tanpa batas). Bagian MSP ditulis cukup rinci untuk membangun klien sendiri (UI berbasis peta) langsung dari bab ini.

Bab ini **tidak** mengulang cara quad terbang di antara dua titik. Kaskade posisi → kecepatan → percepatan → sudut, controller ketinggian, laju 50 Hz, dan estimator posisi sudah dibedah di [07-navigasi-estimasi-posisi.md](07-navigasi-estimasi-posisi.md). Di sini FSM misi hanya **memilih titik target** dan batas kecepatan, lalu menyerahkannya ke controller bab 07. Posisi kode navigasi di dalam satu iterasi ada di [urutan kanonik bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi).

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69), kecuali path yang diawali `configurator/`, yang relatif terhadap root repo ini (Configurator di cabang `main-custom`, commit fbd430cf). Hanya jalur multirotor (quad X) yang dibahas. Fungsi bersama yang punya cabang fixed-wing hanya dijelaskan jalur multirotornya, dengan satu kalimat bahwa cabang lain ada.

## Konsep

### Istilah yang dipakai

| Istilah | Arti di bab ini |
|---|---|
| Waypoint (WP) | Satu **langkah** misi. Tidak selalu sebuah titik: beberapa aksi (JUMP, SET_POI, SET_HEAD) tidak punya posisi sama sekali. |
| Misi (*mission*) | Daftar WP berurutan yang diakhiri WP ber-*flag* `0xA5` (`NAV_WP_FLAG_LAST`). |
| WP geo / non-geo | WP geo punya lat/lon dan didatangi (WAYPOINT, POSHOLD_TIME, LAND). WP non-geo hanya mengubah keadaan lalu langsung diproses ke langkah berikutnya (JUMP, SET_POI, SET_HEAD). RTH menyerahkan kendali ke FSM RTH. |
| Nomor WP vs indeks WP | **Nomor** dipakai di protokol MSP dan dimulai dari 1. **Indeks** dipakai di dalam firmware dan dimulai dari 0. Nomor = indeks + 1. |
| FSM | *Finite state machine*, mesin keadaan. Navigasi INAV adalah satu tabel keadaan (`navFSM[]`) dengan fungsi *onEntry* dan tabel transisi per *event*. |
| *Event* | Hasil yang dikembalikan fungsi *onEntry* (SUCCESS, TIMEOUT, SWITCH_TO_…), yang memilih keadaan berikutnya dari tabel transisi. |
| Box / mode box | Mode penerbangan yang diaktifkan saklar RC lewat tab Modes. Misi diaktifkan box **NAV WP**. |
| MSP | *MultiWii Serial Protocol*, protokol biner permintaan-jawaban antara Configurator/GCS dan FC. Versi 2 (MSPv2) memakai kode 16 bit dan CRC-8/DVB-S2. |
| GCS | *Ground control station*, stasiun darat (Configurator, aplikasi peta, atau UI buatan pemilik). |
| *Hold* | Quad mempertahankan posisi XY dan ketinggian di satu titik (controller posisi bab 07 dengan target diam). |
| Titik asal GPS (*GPS origin*) | Titik nol kerangka lokal NEU (utara-timur-atas) dalam cm. Semua lat/lon WP diubah ke cm relatif terhadap titik ini sebelum dipakai controller. |

### Model misi: daftar langkah, bukan daftar titik

Satu WP di firmware adalah struct `navWaypoint_t` 19 byte di RAM, yang di jalur MSP dikirim sebagai 21 byte (ditambah nomor WP dan urutan field yang berbeda, lihat [Bedah kode, Protokol MSP](#protokol-msp-tata-letak-byte)):

| Field | Tipe | Satuan dan arti |
|---|---|---|
| `lat`, `lon` | int32 | Derajat × 10⁷ (1 LSB = 10⁻⁷° ≈ 1,11 cm di arah utara). |
| `alt` | int32 | cm. Relatif terhadap titik nol ketinggian atau absolut di atas permukaan laut, ditentukan bit 0 `p3` ([Mode ketinggian](#mode-ketinggian-wp-relatif-atau-absolut)). |
| `p1`, `p2`, `p3` | int16 | Parameter yang artinya tergantung aksi (tabel di bawah). `p3` adalah bitfield. |
| `action` | uint8 | Kode aksi 1-8 (`src/main/navigation/navigation.h:519-527`). |
| `flag` | uint8 | `0xA5` = WP terakhir misi, `0x48` = pakai posisi home sebagai lat/lon, selain itu 0. |

Struct ini ada di `src/main/navigation/navigation.h:549-556`. Kapasitasnya `NAV_MAX_WAYPOINTS` = **120** slot untuk semua target yang memakai `common.h` (`src/main/target/common.h:162`). Nilai cadangan 15 di `src/main/navigation/navigation.h:236-238` hanya berlaku jika target tidak mendefinisikannya, dan firmware menolak kompilasi jika nilainya ≥ 254 (`src/main/navigation/navigation.c:116`), karena nomor 254 dan 255 dipakai sebagai WP khusus di MSP. Klien sebaiknya tidak menulis angka 120 secara tetap, tetapi membaca byte 1 dari `MSP_WP_GETINFO` (`src/main/fc/fc_msp.c:1503`).

Daftar 120 slot ini dipakai bersama oleh **semua** misi dalam satu berkas multi-misi ([Multi-misi](#multi-misi)), sehingga 120 adalah total WP semua misi, bukan per misi.

### Aksi untuk multirotor

| Kode | Nama di firmware | Nama di Configurator | p1 | p2 | p3 | Yang terjadi |
|---|---|---|---|---|---|---|
| 1 | `NAV_WP_ACTION_WAYPOINT` | WAYPOINT | Kecepatan menuju WP ini, cm/s (0 = `nav_auto_speed`) | tidak dipakai multirotor | bit 0 = mode ketinggian | Terbang ke titik, lalu **langsung** lanjut. Tidak berhenti, kecuali WP terakhir. |
| 3 | `NAV_WP_ACTION_HOLD_TIME` | POSHOLD_TIME | **Lama hold, detik** | Kecepatan menuju WP ini, cm/s | bit 0 = mode ketinggian | Terbang ke titik, hold p1 detik, lalu lanjut. |
| 4 | `NAV_WP_ACTION_RTH` | RTH | diabaikan di 9.1.0 | tidak dipakai | tidak dipakai | Keluar dari misi ke FSM RTH (pulang, lalu mendarat sesuai `nav_rth_allow_landing`). |
| 5 | `NAV_WP_ACTION_SET_POI` | SET_POI | tidak dipakai | tidak dipakai | tidak dipakai | Non-geo. Sejak langkah ini, hidung quad menghadap titik lat/lon POI (*point of interest*) selama perjalanan. |
| 6 | `NAV_WP_ACTION_JUMP` | JUMP | Nomor WP tujuan (1-based di MSP) | Jumlah ulang (−1 = tanpa batas) | dipakai firmware sebagai penghitung | Non-geo. Lompat ke WP tujuan p2 kali, lalu lanjut ke langkah sesudah JUMP. |
| 7 | `NAV_WP_ACTION_SET_HEAD` | SET_HEAD | Heading tetap 0-359°, atau −1 untuk membatalkan | tidak dipakai | tidak dipakai | Non-geo. Sejak langkah ini hidung quad dikunci ke heading p1. |
| 8 | `NAV_WP_ACTION_LAND` | LAND | Kecepatan menuju WP ini, cm/s | tidak dipakai multirotor | bit 0 = mode ketinggian | Terbang ke titik, turun, mendarat, disarm (jika `nav_disarm_on_landing` ON). |

Sumber per kolom: arti p1/p2 untuk kecepatan dari `getActiveSpeed` (`src/main/navigation/navigation.c:4297-4308`), lama hold dari `src/main/navigation/navigation.c:2139-2143`, JUMP dari `src/main/navigation/navigation.c:1983-1996`, SET_POI dan SET_HEAD dari `src/main/navigation/navigation.c:1998-2016`, RTH dari `src/main/navigation/navigation.c:2018-2020`, LAND dari `src/main/navigation/navigation.c:2103-2104`.

**POSHOLD_UNLIM (kode 2) tidak ada di 9.1.0.** Enum firmware melompat dari 1 ke 3 (`src/main/navigation/navigation.h:520-521`), dan `setWaypoint` hanya menerima tujuh kode di atas (`src/main/navigation/navigation.c:3985`). Configurator masih mengenal kode 2 di tabel tipenya (`configurator/js/mwnp.js:8`) dan masih bisa membacanya dari berkas `.mission` (`configurator/tabs/mission_control.js:4298-4299`), walaupun pilihannya di menu sudah dikomentari (`configurator/tabs/mission_control.html:442`). Jika WP berkode 2 diunggah, firmware **diam-diam membuangnya**: WP itu tidak disimpan, penghitung WP tidak naik, sehingga semua WP sesudahnya juga ditolak (nomornya tidak lagi "berikutnya") dan misi tidak pernah valid. Cara INAV 9.1.0 untuk "diam di titik tanpa batas waktu" adalah: jadikan titik itu **WP terakhir** tanpa aksi RTH/LAND ([Titik terakhir](#apa-yang-terjadi-di-wp-terakhir)).

**Tidak ada aksi TAKEOFF.** Enum aksi tidak memilikinya (`src/main/navigation/navigation.h:519-527`). Misi dimulai dari posisi dan ketinggian quad saat box NAV WP diaktifkan, jadi praktiknya quad lepas landas dulu dengan mode lain.

### FSM misi sekilas

Delapan keadaan WP (`src/main/navigation/navigation_private.h:282-289`), dengan transisi utama dari tabel `navFSM[]` (`src/main/navigation/navigation.c:757-917`):

```
            box NAV WP aktif + syarat terpenuhi
                          |
                          v
                  +---------------+  misi kosong/tidak valid -> IDLE
                  |  INITIALIZE   |
                  +---------------+
                          | SUCCESS
                          v
   +------------> +---------------+  JUMP/SET_POI/SET_HEAD: ubah indeks/heading,
   |              |  PRE_ACTION   | <---+ proses ulang langsung (loop di tempat)
   |              +---------------+-----+
   |                 | SUCCESS       | RTH --> FSM RTH (keluar misi)
   |                 v               | WP terakhir non-geo --> FINISHED
   |              +---------------+
   |              |  IN_PROGRESS  |  terbang ke titik, cek "tercapai" tiap tick
   |              +---------------+  posisi hilang > nav_position_timeout --> EMERGENCY_LANDING
   |                 | SUCCESS (tercapai)
   |                 v
   |              +---------------+---- LAND --------> +-----------+
   |              |   REACHED     |                    | RTH_LAND  | --> FINISHED
   |              +---------------+---- HOLD_TIME ---> +-----------+
   |                 | WAYPOINT          |
   |                 |                   v
   |                 |            +---------------+
   |                 |            |   HOLD_TIME   |  tunggu p1 detik (atau ketinggian)
   |                 |            +---------------+
   |                 v                   | SUCCESS
   |              +---------------+ <----+
   +--------------|     NEXT      |  indeks++ ; jika WP terakhir --> FINISHED
                  +---------------+
                                        +---------------+
                                        |   FINISHED    |  hold di titik terakhir, tanpa batas
                                        +---------------+
```

Semua keadaan WP memasang flag `NAV_CTL_ALT | NAV_CTL_POS | NAV_CTL_YAW` (controller ketinggian, posisi, dan heading aktif) dan **tidak** memasang `NAV_RC_POS`/`NAV_RC_ALT`/`NAV_RC_YAW` (misalnya `src/main/navigation/navigation.c:796`). Artinya stik pilot tidak menggeser target selama misi. Untuk mengambil alih, pilot mematikan box NAV WP.

### Kapan dan seberapa sering FSM berjalan

Ada dua laju yang berbeda:

1. **Controller** (posisi, ketinggian, heading) dijalankan setiap iterasi task PID lewat `applyWaypointNavigationAndAltitudeHold()` (`src/main/fc/fc_core.c:983`) dan memperbarui keluarannya pada laju publikasi estimator 50 Hz ([07](07-navigasi-estimasi-posisi.md#di-mana-dan-seberapa-sering-semuanya-berjalan)).
2. **FSM** hanya maju di `updateWaypointsAndNavigationMode()`, yang dipanggil **hanya jika ada data RX baru** (`src/main/fc/fc_core.c:977-980`). Data RX baru ditandai setiap kali task RX berjalan (`src/main/fc/fc_core.c:1061-1065`), dan task RX berjalan saat frame RC lengkap tiba atau, tanpa frame, paling lambat setiap 100 ms (`src/main/rx/rx.c:429-431`, `src/main/rx/rx.c:465`). Jadi laju FSM = laju frame RC (misalnya ≈ 50-150 Hz untuk CRSF, ≈ 70-110 Hz untuk SBUS; angka umum protokol, bukan dari INAV), dengan batas bawah 10 Hz.

Di dalam FSM, keadaan dengan `timeoutMs = 10` diproses ulang lewat *event* TIMEOUT jika sudah ≥ 10 ms sejak proses terakhir (`src/main/navigation/navigation.c:2653-2656`). Karena FSM sendiri hanya dipanggil per frame RC, periode nyata pengecekan "WP tercapai" = max(10 ms, periode frame RC). Pengaruhnya dihitung di [Matematika](#resolusi-waktu-tick-fsm).

### Memulai misi: box, syarat arming, syarat aktivasi

Urutannya:

1. **Siapkan misi di FC**: unggah lewat MSP, atau muat dari EEPROM (MSP `MSP_WP_MISSION_LOAD`, perintah stik, atau `nav_wp_load_on_boot`). Misi valid jika WP terakhirnya ber-flag `0xA5` (`src/main/navigation/navigation.c:4002`, `src/main/navigation/navigation.c:4466-4469`).
2. **Arming**, dengan saklar NAV WP **mati**. `navigationIsBlockingArming` (`src/main/navigation/navigation.c:4764-4822`) menolak arming jika:
   - Mode navigasi apa pun dipetakan ke saklar (atau failsafe memakai RTH) tetapi estimasi posisi belum sehat: posisi dan ketinggian ≥ USABLE dan home sudah diset (`src/main/navigation/navigation.c:4759-4762`, `src/main/navigation/navigation.c:4774-4783`). Dengan default `ALLOW_BYPASS`, menahan stik yaw ke kanan saat arming melewati cek ini.
   - Box navigasi sedang aktif saat arming (`src/main/navigation/navigation.c:4786-4788`). Saklar NAV WP harus mati saat arming.
   - WP pertama lebih jauh dari `nav_wp_max_safe_distance` = 100 m dari posisi sekarang (`src/main/navigation/navigation.c:4791-4795`). Bisa dilewati dengan yaw kanan.
   - Ada JUMP yang tidak sah ([Bedah kode, Syarat arming](#syarat-arming-dari-misi)).
3. **Lepas landas** dengan mode lain (ANGLE, ALTHOLD, POSHOLD).
4. **Nyalakan saklar NAV WP.** Saat armed, `selectNavEventFromBoxModeInput` mengirim `SWITCH_TO_WAYPOINT` hanya jika (`src/main/navigation/navigation.c:4652`): misi valid, estimasi posisi dan kecepatan **TRUSTED** dan heading ≥ USABLE (`src/main/navigation/navigation.c:4461-4464`), ketinggian ≥ USABLE (`src/main/navigation/navigation.c:4451-4454`), dan home sudah diset (`GPS_FIX_HOME`). Box NAV WP hanya muncul di daftar mode jika FC punya kemampuan posisi (`src/main/fc/fc_msp_box.c:235-238`).

Jika saklar NAV WP dinyalakan tetapi misi tidak valid, INAV **menjalankan RTH** sebagai cadangan (`src/main/navigation/navigation.c:4626`, `src/main/navigation/navigation.c:4634-4637`). Jika misi terputus (pilot pindah ke RTH atau MANUAL), saklar NAV WP harus dimatikan lalu dinyalakan lagi sebelum misi bisa aktif kembali (`src/main/navigation/navigation.c:4617-4624`), supaya misi tidak tiba-tiba berlanjut sendiri.

Dari mana misi dilanjutkan diatur `nav_wp_mission_restart` (default `RESUME`): dari WP aktif terakhir. `START` selalu dari WP pertama, dan `SWITCH` bergantian ([Bedah kode, INITIALIZE](#initialize-reset-dan-titik-mulai)).

### Apa yang terjadi di WP terakhir

Jika WP terakhir adalah WAYPOINT atau POSHOLD_TIME (bukan RTH/LAND), sesudah titik itu tercapai (dan, untuk POSHOLD_TIME, sesudah waktu hold habis) FSM masuk `NAV_STATE_WAYPOINT_FINISHED` (`src/main/navigation/navigation.c:2167-2173`). Keadaan ini memasang `NAV_CTL_HOLD` dan `NAV_AUTO_WP_DONE` (`src/main/navigation/navigation.c:903`), tidak punya transisi SUCCESS, dan hanya memproses ulang dirinya setiap 10 ms (`src/main/navigation/navigation.c:908`). Target posisi tetap titik WP terakhir, jadi **quad hold di titik itu tanpa batas waktu** sampai pilot mengganti mode, failsafe aktif, baterai habis, atau GPS hilang lebih lama dari `nav_position_timeout` (lalu pendaratan darurat, `src/main/navigation/navigation.c:2189-2191`).

Ini sekaligus jawaban kebutuhan "diam di titik itu" tanpa batas: misi berakhir dengan WP biasa di titik tujuan. Bahkan WP WAYPOINT biasa pun dianggap titik hold jika ia WP terakhir (`src/main/navigation/navigation.c:4277-4279`), sehingga, jika `nav_mc_wp_slowdown` dimatikan, controller kecepatan tetap tidak memaksa kecepatan jelajah penuh menjelang titik itu ([07, posisi → kecepatan](07-navigasi-estimasi-posisi.md#posisi--kecepatan)).

### Mode ketinggian WP: relatif atau absolut

INAV 9.1.0 memilih mode ketinggian dari **bit 0 `p3`** (`NAV_WP_ALTMODE`, `src/main/navigation/navigation.h:540-547`), bukan dari `flag`:

- **bit 0 = 0 (relatif, default)**: `alt` dalam cm di atas titik nol Z. Titik nol Z adalah ketinggian GPS saat arming pertama sejak FC menyala, karena dengan default `inav_reset_altitude = FIRST_ARM` ketinggian origin terus di-reset selama belum pernah armed (`src/main/navigation/navigation_pos_estimator.c:135-141`, `src/main/navigation/navigation_pos_estimator.c:220-222`).
- **bit 0 = 1 (absolut, AMSL)**: `alt` dalam cm di atas permukaan laut (MSL), dan firmware mengurangkan ketinggian origin (`src/main/navigation/navigation_geo.c:129-133`).

Bit 1-4 (`NAV_WP_USER1..4`) adalah flag pengguna untuk logika programmable, tidak dipakai FSM. Configurator menamai bit 0 "ALT_TYPE" (`configurator/js/mwnp.js:17-23`). Klien harus memastikan bit lain `p3` nol jika tidak dipakai, dan harus memakai p3 = 0 untuk JUMP, karena firmware memakai p3 JUMP sebagai penghitung ([JUMP](#pre_action-aksi-non-geo-dan-jump)).

### Multi-misi

`USE_MULTI_MISSION` aktif untuk semua target (`src/main/target/common.h:164`). Hingga 9 misi (`nav_wp_multi_mission_index` max 9, `src/main/fc/settings.yaml:2618-2624`) disimpan **berurutan** di 120 slot yang sama. Setiap misi diakhiri WP ber-flag `0xA5`. Akhir seluruh berkas dikenali dari dua slot berurutan yang sama-sama `0xA5`, dengan slot kedua beraksi RTH (`src/main/navigation/navigation.c:4117-4128`). Pola ini terbentuk otomatis saat menyimpan ke EEPROM, karena slot sesudah WP terakhir diisi nilai default `RTH` + `0xA5` oleh `getWaypoint` (`src/main/navigation/navigation.c:3822-3830`).

Pemilihan misi hanya bekerja lewat **jalur EEPROM**: `loadNonVolatileWaypointList` menghitung jumlah misi lalu memuat misi ke-`nav_wp_multi_mission_index` dengan mengatur `startWpIndex` dan `waypointCount` ke rentang misi itu (`src/main/navigation/navigation.c:4149-4158`, `src/main/navigation/navigation.c:4053-4084`). Unggahan MSP langsung tidak menghitung misi: WP nomor 1 me-reset `multiMissionCount` ke 0 (`src/main/navigation/navigation.c:4016-4027`). Akibatnya, bacaan penulis dari kode: jika berkas multi-misi diunggah lewat MSP tanpa disimpan dan dimuat ulang, yang terbang hanya misi pertama, karena `isLastMissionWaypoint` berhenti di flag `0xA5` pertama (`src/main/navigation/navigation.c:4262-4263`). Saat armed, misi bisa diganti dengan box MISSION CHANGE + saklar NAV WP, atau fungsi adjustment, selama mode WP belum aktif (`src/main/navigation/navigation.c:4086-4115`).

Untuk UI yang hanya butuh satu misi, abaikan multi-misi: unggah satu misi, simpan, dan biarkan indeks misi = 1.

### Interaksi dengan failsafe

Failsafe RC (sinyal RC hilang) mengikuti `failsafe_procedure`, default **LAND** (`src/main/fc/settings.yaml:885-887`): sesudah `failsafe_delay` = 5 ds = 0,5 s, quad melakukan pendaratan darurat **di tempat**, bukan pulang (`src/main/flight/failsafe.c:467-471`). Selama misi, `failsafe_mission_delay` mengubah ini (`src/main/flight/failsafe.c:343-351`):

| `failsafe_mission_delay` | Perilaku selama mode WP |
|---|---|
| 0 (default) | Tidak ada penundaan: prosedur failsafe langsung berlaku, misi berhenti. |
| 1 … 600 s | Misi berlanjut selama N detik sesudah failsafe, baru prosedur failsafe berlaku. |
| −1 | Prosedur failsafe tidak pernah aktif selama misi: misi berjalan sampai selesai. |

Jika prosedur failsafe "melewati navigasi" (DROP), FSM dipaksa ke IDLE (`src/main/navigation/navigation.c:4513-4515`, `src/main/flight/failsafe.c:182-187`). Untuk quad misi jarak jauh, pertimbangkan `failsafe_procedure = RTH` atau `failsafe_mission_delay = -1` dengan WP terakhir LAND/RTH, karena default LAND di tempat bisa menurunkan quad jauh dari pilot.

Kehilangan **GPS** (bukan RC) ditangani FSM misi sendiri: jika estimasi posisi tidak lagi USABLE selama lebih dari `nav_position_timeout` = 5 s (`src/main/fc/settings.yaml:2584-2586`, `src/main/navigation/navigation.c:2783-2797`), atau heading hilang, keadaan IN_PROGRESS, HOLD_TIME, dan FINISHED berpindah ke pendaratan darurat (`src/main/navigation/navigation.c:2073-2076`, `src/main/navigation/navigation.c:2119-2121`, `src/main/navigation/navigation.c:2189-2191`). Sebelum timeout itu, FSM hanya menunggu.

### Heading dan kecepatan per aksi

| Aksi / keadaan | Heading (hidung quad) | Kecepatan horizontal |
|---|---|---|
| WAYPOINT, menuju titik | Ke arah WP, dihitung ulang tiap tick FSM (`src/main/navigation/navigation.c:2048`). Jika SET_HEAD aktif: heading tetap. Jika SET_POI aktif: ke arah POI (`src/main/navigation/navigation.c:2050-2061`). | `p1` cm/s jika 50 ≤ p1 ≤ `nav_max_auto_speed`; `nav_max_auto_speed` jika p1 lebih besar; selain itu `nav_auto_speed` = 500 cm/s (`src/main/navigation/navigation.c:4294-4308`). Diperlambat cos² error heading jika `nav_mc_wp_slowdown` ON. |
| POSHOLD_TIME, menuju titik | Sama dengan WAYPOINT. | Sama, tetapi dari **`p2`**, karena p1 adalah waktu (`src/main/navigation/navigation.c:4299-4302`). |
| POSHOLD_TIME, saat hold | Dibekukan pada target heading terakhir (keadaan HOLD_TIME tidak mengubah yaw, `src/main/navigation/navigation.c:2115-2146`). | 0: target posisi = titik WP. |
| LAND, menuju titik | Sama dengan WAYPOINT. | Dari `p1`, aturan sama dengan WAYPOINT. |
| LAND, saat turun | Dibekukan. | XY hold di titik WP. Turun 200 cm/s di atas 20 m, menurun linier ke 50 cm/s di 5 m dan di bawahnya (`src/main/navigation/navigation.c:1871-1885`). |
| RTH | Diatur FSM RTH. | `nav_auto_speed` (keadaan RTH tidak berflag `NAV_AUTO_WP`, `src/main/navigation/navigation.c:4294-4296`). |
| JUMP, SET_POI, SET_HEAD | Tidak ada gerak. Diproses dalam tick yang sama dengan WP berikutnya. | - |
| FINISHED (WP terakhir) | Dibekukan. | 0: hold di titik terakhir. |
| Laju naik/turun antar WP | - | Target ketinggian bergerak linier sepanjang lintasan ([Profil ketinggian](#profil-ketinggian-antar-wp)), dibatasi `nav_mc_auto_climb_rate` = 500 cm/s (`src/main/fc/settings.yaml:2842-2844`, [07](07-navigasi-estimasi-posisi.md#kaskade-ketinggian-dengan-angka)). |

Heading SET_HEAD dan SET_POI berlaku sampai SET_HEAD dengan p1 di luar 0-359 (biasanya −1) membatalkannya, atau sampai misi dimulai ulang dari WP pertama (`src/main/navigation/navigation.c:1940-1946`).

## Matematika

### Lat/lon ke cm lokal

`geoConvertGeodeticToLocal` (`src/main/navigation/navigation_geo.c:122-141`) memakai pendekatan bumi datar di sekitar origin:

```
x_utara_cm = (lat − lat₀) × 1,113195
y_timur_cm = (lon − lon₀) × 1,113195 × cos(lat₀)
```

dengan lat/lon dalam 10⁻⁷ derajat. Konstanta 1,113195 cm per 10⁻⁷° (`src/main/navigation/navigation_private.h:20`) = 111 319,5 m per derajat (keliling bumi di khatulistiwa 40 075 km / 360°) × 10⁻⁷ × 100 cm/m. `cos(lat₀)` dihitung sekali saat origin diset (`origin->scale`, `src/main/navigation/navigation_geo.c:115`), karena garis bujur menyempit ke arah kutub.

Contoh di Jakarta (lat₀ ≈ −6,2°, cos = 0,99415). Dua WP pada contoh hex di bawah berselisih Δlat = −1000 dan Δlon = +1000 (dalam 10⁻⁷°):

- x = −1000 × 1,113195 = **−1113,2 cm** (ke selatan)
- y = +1000 × 1,113195 × 0,99415 = **+1106,7 cm** (ke timur)
- jarak = √(1113,2² + 1106,7²) = **1569,7 cm**, arah = atan2(y, x) = **135,2°** (tenggara)

Galat pendekatan datar tumbuh dengan kuadrat jarak dan tidak relevan untuk misi quad beberapa km. Satu LSB lat = 1,1 cm, jauh di bawah akurasi GPS (≈ 100-250 cm), jadi resolusi int32 tidak pernah menjadi batas.

### Kapan WP dianggap tercapai

`isWaypointReached` (`src/main/navigation/navigation.c:3045-3068`) memakai dua syarat, mana saja yang lebih dulu:

1. **Masuk radius**: jarak horizontal d ≤ `nav_wp_radius` = 100 cm.
2. **Terlewat**: |β_sekarang − β₀| > 100°, dengan β_sekarang = arah dari quad ke WP dan β₀ = arah lintasan saat WP diaktifkan (`relativeBearingTargetAngle = 10000` centiderajat).

β₀ adalah arah dari WP sebelumnya ke WP ini (atau dari posisi quad, untuk WP pertama), disimpan saat aktivasi (`src/main/navigation/navigation.c:4222-4231`). Selama quad berada "di depan" WP, β_sekarang ≈ β₀. Begitu quad melewati garis tegak lurus lintasan di WP, β_sekarang berbalik mendekati β₀ + 180°. Ambang 100° (bukan 90°) memberi marjin 10° agar penyimpangan kecil ke samping tidak langsung dihitung "terlewat". Syarat ini penting untuk quad yang meleset ke samping lebih dari radius 1 m karena angin: tanpa syarat 2, quad akan berbalik dan berputar-putar mengejar lingkaran 1 m.

**Ketinggian tidak ikut diperiksa** secara default (`nav_wp_enforce_altitude` = 0, `src/main/fc/settings.yaml:2601-2603`). Jika di-set ke t cm, WP WAYPOINT yang tercapai secara XY tetapi |z − z_WP| ≥ t dialihkan ke HOLD_TIME dan menunggu ketinggian (`src/main/navigation/navigation.c:2091-2092`, `src/main/navigation/navigation.c:2124-2134`, `src/main/navigation/navigation.c:3070-3073`).

### Profil ketinggian antar WP

Saat WP diaktifkan, firmware mencatat jarak awal D = `wpInitialDistance` dan ketinggian awal z₀ = ketinggian estimasi quad saat itu (`src/main/navigation/navigation.c:1977-1980`). Setiap tick, target ketinggian adalah (`src/main/navigation/navigation.c:2044-2046`, dengan `scaleRangef` di `src/main/common/maths.c:228-232`):

```
d' = clamp(d, 0,1·D, D)
z_target = z₀ + (z_WP − z₀) × (D − d') / (0,9·D)
```

Jadi target naik/turun **linier terhadap jarak yang sudah ditempuh**, dan mencapai z_WP saat sisa jarak 10 % dari D. Laju naik yang diminta = (z_WP − z₀)/(0,9·D) × v. Contoh: leg 100 m dari 20 m ke 50 m dengan v = 500 cm/s → 3000/9000 × 500 = **167 cm/s**, di bawah batas `nav_mc_auto_climb_rate` 500 cm/s, jadi quad mengikuti garis miring dengan rapi. Leg 10 m dengan beda 30 m meminta 1667 cm/s: laju naik dipotong 500 cm/s oleh controller ketinggian, quad tiba di XY lebih dulu, dan karena ketinggian tidak diperiksa (enforce = 0), WP dianggap tercapai sebelum ketinggiannya benar. Untuk leg pendek dengan beda tinggi besar, set `nav_wp_enforce_altitude` atau sisipkan WP antara.

### Kecepatan dan perlambatan saat berbelok

Kecepatan leg (cm/s) dipilih per WP aktif:

```
v_wp = p (p1, atau p2 untuk POSHOLD_TIME)
v = v_wp                    jika 50 ≤ v_wp ≤ nav_max_auto_speed (1000)
v = nav_max_auto_speed      jika v_wp > nav_max_auto_speed
v = nav_auto_speed (500)    jika v_wp < 50 (termasuk 0)
```

Lalu target kecepatan dari controller posisi dikalikan faktor heading (`src/main/navigation/navigation_multicopter.c:471-482`), jika `nav_mc_wp_slowdown` ON:

```
e = clamp(yaw_target − yaw, −90°, +90°)
f = clamp(cos²(e), 0,05, 1)
```

| Error heading | 10° | 30° | 45° | 60° | ≥ 77,1° |
|---|---|---|---|---|---|
| f | 0,97 | 0,75 | 0,50 | 0,25 | 0,05 |

cos²(e) = 0,05 di e = acos(√0,05) = 77,1°. Artinya di setiap WP, saat target heading melompat ke arah leg berikutnya, quad hampir berhenti (5 % kecepatan) sampai hidungnya berputar mendekati arah baru. Ini yang membuat sudut misi tajam terlihat "berhenti-putar-jalan". Dengan SET_HEAD atau SET_POI, target heading tidak lagi arah lintasan, sehingga begitu hidung terkunci, f = 1 dan tidak ada perlambatan.

Satu efek samping yang perlu diketahui: heading target dihitung dari posisi quad ke titik WP setiap tick. Dekat WP, simpangan samping kecil memutar arah itu banyak. Contoh: 150 cm sebelum WP dengan simpangan samping 50 cm, arah ke WP sudah berbeda atan(50/150) = **18,4°** dari arah lintasan. Karena keadaan HOLD_TIME membekukan heading terakhir, heading saat hold di POSHOLD_TIME bisa beberapa puluh derajat dari arah datang.

### Resolusi waktu tick FSM

Cek "tercapai" dan habisnya waktu hold hanya terjadi per tick FSM, dengan periode T = max(10 ms, periode frame RC) ([Konsep](#kapan-dan-seberapa-sering-fsm-berjalan)). Jarak yang ditempuh per tick pada 500 cm/s:

| Sumber tick | T | Jarak per tick |
|---|---|---|
| CRSF 150 Hz | 10 ms (dibatasi `timeoutMs`) | 5 cm |
| CRSF 50 Hz | 20 ms | 10 cm |
| Tanpa frame RC (fallback task RX) | 100 ms | 50 cm |

Semua masih di bawah radius 100 cm, dan syarat "terlewat" menangkap sisanya. Waktu hold POSHOLD_TIME terlambat paling banyak satu tick: hold 10 s berakhir antara 10,000 dan 10,000 + T s sesudah WP tercapai (`src/main/navigation/navigation.c:2141`). Hold dihitung sejak syarat "tercapai" terpenuhi, bukan sejak quad benar-benar diam, jadi sebagian awal hold dipakai untuk mengerem dari kecepatan jelajah.

### Checksum MSP v2: CRC-8/DVB-S2

Configurator memakai MSPv2 (`protocolVersion: 2`, `configurator/js/msp.js:115`, dipaksa lagi di `configurator/js/serial_backend.js:423`). Checksum MSPv2 adalah CRC-8 dengan polinom 0xD5, nilai awal 0, tanpa refleksi dan tanpa XOR akhir (`src/main/common/crc.c:58-69`, `configurator/js/msp.js:514-524`). Rumus per byte b:

```
crc = crc XOR b
ulangi 8 kali: crc = (crc & 0x80) ? ((crc << 1) XOR 0xD5) & 0xFF : (crc << 1) & 0xFF
```

dihitung atas byte **flag, cmd (2 byte LE), size (2 byte LE), payload**, tidak termasuk `$X<`. Nilai uji standar CRC-8/DVB-S2: CRC dari ASCII `"123456789"` = **0xBC**. Implementasi klien yang benar harus menghasilkan 0xBC untuk string itu (penulis menguji skrip Python yang dipakai untuk contoh di bawah dengan nilai ini).

Contoh lengkap dan tata letak byte ada di [Bedah kode, contoh hex](#contoh-hex-lengkap).

## Bedah kode

### Struct, aksi, dan flag

```c
// src/main/navigation/navigation.h:519-527
typedef enum {
    NAV_WP_ACTION_WAYPOINT  = 0x01,
    NAV_WP_ACTION_HOLD_TIME = 0x03,
    NAV_WP_ACTION_RTH       = 0x04,
    NAV_WP_ACTION_SET_POI   = 0x05,
    NAV_WP_ACTION_JUMP      = 0x06,
    NAV_WP_ACTION_SET_HEAD  = 0x07,
    NAV_WP_ACTION_LAND      = 0x08
} navWaypointActions_e;
```

- 520-526: kode aksi. Perhatikan **tidak ada 0x02**: kode POSHOLD_UNLIM milik MultiWii lama tidak didukung.

```c
// src/main/navigation/navigation.h:535-556
typedef enum {
    NAV_WP_FLAG_HOME = 0x48,
    NAV_WP_FLAG_LAST = 0xA5
} navWaypointFlags_e;

/* A reminder that P3 is a bitfield */
typedef enum {
    NAV_WP_ALTMODE = (1<<0),
    NAV_WP_USER1 = (1<<1),
    NAV_WP_USER2 = (1<<2),
    NAV_WP_USER3 = (1<<3),
    NAV_WP_USER4 = (1<<4)
} navWaypointP3Flags_e;

typedef struct {
    int32_t lat;
    int32_t lon;
    int32_t alt;
    int16_t p1, p2, p3;
    uint8_t action;
    uint8_t flag;
} navWaypoint_t;
```

- 536: `0x48` (huruf 'H'): WP memakai lat/lon home. Dicek di `mapWaypointToLocalPosition` (`src/main/navigation/navigation.c:4208-4211`). Lat = lon = 0 juga berarti home.
- 537: `0xA5`: WP terakhir misi.
- 540-547: p3 adalah bitfield. Bit 0 = mode ketinggian.
- 549-556: tipe bertanda. lat/lon/alt int32, p1-p3 **int16 bertanda** (karena JUMP p2 = −1 dan SET_HEAD p1 = −1 bermakna), action dan flag uint8.

### Tabel FSM dan mesin pemrosesnya

Satu entri tabel, untuk keadaan pertama:

```c
// src/main/navigation/navigation.c:757-771
    [NAV_STATE_WAYPOINT_INITIALIZE] = {
        .persistentId = NAV_PERSISTENT_ID_WAYPOINT_INITIALIZE,
        .onEntry = navOnEnteringState_NAV_STATE_WAYPOINT_INITIALIZE,
        .timeoutMs = 0,
        .stateFlags = NAV_CTL_ALT | NAV_CTL_POS | NAV_CTL_YAW | NAV_REQUIRE_ANGLE | NAV_REQUIRE_MAGHOLD | NAV_REQUIRE_THRTILT | NAV_AUTO_WP,
        .mapToFlightModes = NAV_WP_MODE | NAV_ALTHOLD_MODE,
        .mwState = MW_NAV_STATE_PROCESS_NEXT,
        .mwError = MW_NAV_ERROR_NONE,
        .onEvent = {
            [NAV_FSM_EVENT_SUCCESS]                        = NAV_STATE_WAYPOINT_PRE_ACTION,
            [NAV_FSM_EVENT_ERROR]                          = NAV_STATE_IDLE,
            [NAV_FSM_EVENT_SWITCH_TO_IDLE]                 = NAV_STATE_IDLE,
            [NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED]    = NAV_STATE_WAYPOINT_FINISHED,
        }
    },
```

- 759: `onEntry` dipanggil setiap kali keadaan dimasuki, termasuk "dimasuki ulang" lewat TIMEOUT.
- 760: `timeoutMs = 0`: keadaan ini tidak diproses ulang. Keadaan yang harus memeriksa sesuatu berulang (IN_PROGRESS, HOLD_TIME, FINISHED) memakai 10.
- 761: flag kendali: ketinggian, posisi, heading aktif; butuh ANGLE, *heading hold* (MAGHOLD), dan kompensasi throttle miring; `NAV_AUTO_WP` menandai keadaan misi.
- 762: keadaan ini menyalakan flight mode `NAV_WP_MODE` dan `NAV_ALTHOLD_MODE` (yang dilaporkan ke Configurator dan OSD).
- 763-764: angka kompatibel MultiWii yang dikirim di `MSP_NAV_STATUS` ([Telemetri](#telemetri-untuk-ui-selama-misi)).
- 765-770: tabel transisi. *Event* yang tidak ada di tabel diabaikan.

Ringkasan transisi yang relevan (dari `src/main/navigation/navigation.c:757-917`):

| Keadaan | timeoutMs | `mwState` / `mwError` | SUCCESS → | *Event* lain |
|---|---|---|---|---|
| INITIALIZE | 0 | PROCESS_NEXT / NONE | PRE_ACTION | ERROR → IDLE, FINISHED |
| PRE_ACTION | 10 | PROCESS_NEXT / NONE | IN_PROGRESS | SWITCH_TO_RTH → RTH, FINISHED, JUMP → dirinya |
| IN_PROGRESS | 10 | WP_ENROUTE / NONE | REACHED | EMERGENCY_LANDING, ganti mode, JUMP |
| REACHED | 10 | PROCESS_NEXT / NONE | NEXT | HOLD_TIME, RTH_LAND, FINISHED, JUMP |
| HOLD_TIME | 10 | HOLD_TIMED / NONE | NEXT | EMERGENCY_LANDING, ganti mode, JUMP |
| RTH_LAND | 10 | LAND_IN_PROGRESS / LANDING | FINISHED | EMERGENCY_LANDING, ganti mode |
| NEXT | 0 | PROCESS_NEXT / NONE | PRE_ACTION | FINISHED |
| FINISHED | 10 | WP_ENROUTE / **FINISH** | (tidak ada) | ganti mode, JUMP |

Pemroses FSM:

```c
// src/main/navigation/navigation.c:2642-2672
static void navProcessFSMEvents(navigationFSMEvent_t injectedEvent)
{
    const timeMs_t currentMillis = millis();
    navigationFSMState_t previousState = NAV_STATE_UNDEFINED;
    static timeMs_t lastStateProcessTime = 0;

    /* Process new injected event if event defined,
     * otherwise process timeout event if defined */
    if (injectedEvent != NAV_FSM_EVENT_NONE && navFSM[posControl.navState].onEvent[injectedEvent] != NAV_STATE_UNDEFINED) {
        /* Update state */
        previousState = navSetNewFSMState(navFSM[posControl.navState].onEvent[injectedEvent]);
    } else if ((navFSM[posControl.navState].timeoutMs > 0) && (navFSM[posControl.navState].onEvent[NAV_FSM_EVENT_TIMEOUT] != NAV_STATE_UNDEFINED) &&
            ((currentMillis - lastStateProcessTime) >= navFSM[posControl.navState].timeoutMs)) {
        /* Update state */
        previousState = navSetNewFSMState(navFSM[posControl.navState].onEvent[NAV_FSM_EVENT_TIMEOUT]);
    }

    if (previousState) {    /* If state updated call new state's entry function */
        while (navFSM[posControl.navState].onEntry) {
            navigationFSMEvent_t newEvent = navFSM[posControl.navState].onEntry(previousState);

            if ((newEvent != NAV_FSM_EVENT_NONE) && (navFSM[posControl.navState].onEvent[newEvent] != NAV_STATE_UNDEFINED)) {
                previousState = navSetNewFSMState(navFSM[posControl.navState].onEvent[newEvent]);
            }
            else {
                break;
            }
        }

        lastStateProcessTime = currentMillis;
    }
```

- 2650-2652: *event* yang disuntikkan dari luar (dari saklar mode, atau dari MSP `MSP2_INAV_SET_WP_INDEX`) diproses jika ada di tabel keadaan sekarang. Setiap tick, `selectNavEventFromBoxModeInput` menyuntikkan `SWITCH_TO_WAYPOINT` selama saklar NAV WP aktif, tetapi keadaan WP selain IDLE tidak punya entri untuk *event* itu, jadi *event* itu diabaikan dan FSM jatuh ke cabang TIMEOUT.
- 2653-2656: TIMEOUT: jika `timeoutMs` > 0 dan sudah lewat, keadaan "dimasuki ulang".
- 2659-2668: **rantai onEntry**: selama `onEntry` mengembalikan *event* yang punya transisi, keadaan baru langsung dimasuki dalam panggilan yang sama. Contoh: REACHED → NEXT → PRE_ACTION → IN_PROGRESS terjadi dalam satu tick. *Event* `NAV_FSM_EVENT_NONE` menghentikan rantai.
- 2671: `lastStateProcessTime` hanya diperbarui jika keadaan berubah atau diproses ulang.

### INITIALIZE: reset dan titik mulai

```c
// src/main/navigation/navigation.c:1922-1955
static navigationFSMEvent_t navOnEnteringState_NAV_STATE_WAYPOINT_INITIALIZE(navigationFSMState_t previousState)
{
    UNUSED(previousState);

    if (!posControl.waypointCount || !posControl.waypointListValid) {
        return NAV_FSM_EVENT_ERROR;
    }

    // Prepare controllers
    resetPositionController();
    resetAltitudeController(false);     // Make sure surface tracking is not enabled - WP uses global altitude, not AGL

#ifdef USE_FW_AUTOLAND
    if (previousState != NAV_STATE_FW_LANDING_ABORT) {
        posControl.fwLandState.landAborted = false;
    }
#endif

    if (posControl.activeWaypointIndex == posControl.startWpIndex || posControl.wpMissionRestart) {
        /* Use p3 as the volatile jump counter, allowing embedded, rearmed jumps
        Using p3 minimises the risk of saving an invalid counter if a mission is aborted */
        setupJumpCounters();
        posControl.activeWaypointIndex = posControl.startWpIndex;
        wpHeadingControl.mode = NAV_WP_HEAD_MODE_NONE;
    }

    if (navConfig()->general.flags.waypoint_mission_restart == WP_MISSION_SWITCH) {
        posControl.wpMissionRestart = posControl.activeWaypointIndex > posControl.startWpIndex ? !posControl.wpMissionRestart : false;
    } else {
        posControl.wpMissionRestart = navConfig()->general.flags.waypoint_mission_restart == WP_MISSION_START;
    }

    return NAV_FSM_EVENT_SUCCESS;   // will switch to NAV_STATE_WAYPOINT_PRE_ACTION
}
```

- 1926-1928: misi kosong atau tanpa flag `0xA5` → ERROR → IDLE.
- 1930-1932: reset controller posisi dan ketinggian (bab 07). Komentar 1932: misi memakai ketinggian global, bukan AGL (jarak ke tanah).
- 1940-1945: mulai dari WP pertama jika indeks aktif memang di awal, atau jika `wpMissionRestart` diset. Di sini penghitung JUMP disiapkan (`setupJumpCounters`, p3 ← p2, `src/main/navigation/navigation.c:3730-3737`) dan mode heading direset ke "arah WP".
- 1947-1952: `wpMissionRestart` untuk aktivasi **berikutnya**: START → selalu true; RESUME (default) → false, sehingga indeks aktif dipertahankan saat misi terputus lalu dilanjutkan; SWITCH → bergantian. FINISHED dan aksi RTH memaksa true (`src/main/navigation/navigation.c:2186`, `src/main/navigation/navigation.c:2019`), jadi misi yang sudah selesai selalu mulai dari awal lagi.

### PRE_ACTION: aksi non-geo dan JUMP

```c
// src/main/navigation/navigation.c:1968-1996
static navigationFSMEvent_t navOnEnteringState_NAV_STATE_WAYPOINT_PRE_ACTION(navigationFSMState_t previousState)
{
    /* A helper function to do waypoint-specific action */
    UNUSED(previousState);

    switch ((navWaypointActions_e)posControl.waypointList[posControl.activeWaypointIndex].action) {
        case NAV_WP_ACTION_HOLD_TIME:
        case NAV_WP_ACTION_WAYPOINT:
        case NAV_WP_ACTION_LAND:
            calculateAndSetActiveWaypoint(&posControl.waypointList[posControl.activeWaypointIndex]);
            posControl.wpInitialDistance = calculateDistanceToDestination(&posControl.activeWaypoint.pos);
            posControl.wpInitialAltitude = posControl.actualState.abs.pos.z;
            posControl.wpAltitudeReached = false;
            return NAV_FSM_EVENT_SUCCESS;       // will switch to NAV_STATE_WAYPOINT_IN_PROGRESS

        case NAV_WP_ACTION_JUMP:
            // We use p3 as the volatile jump counter (p2 is the static value)
            if (posControl.waypointList[posControl.activeWaypointIndex].p3 != -1) {
                if (posControl.waypointList[posControl.activeWaypointIndex].p3 == 0) {
                    resetJumpCounter();
                    return nextForNonGeoStates();
                }
                else
                {
                    posControl.waypointList[posControl.activeWaypointIndex].p3--;
                }
            }
            posControl.activeWaypointIndex = posControl.waypointList[posControl.activeWaypointIndex].p1 + posControl.startWpIndex;
            return NAV_FSM_EVENT_NONE; // re-process the state passing to the next WP
```

- 1973-1981: untuk WP geo: hitung posisi lokal WP, pasang sebagai target, catat jarak awal dan ketinggian awal untuk [profil ketinggian](#profil-ketinggian-antar-wp), lalu SUCCESS → IN_PROGRESS.
- 1983-1996: **JUMP**. p1 = indeks tujuan (sudah dikurangi 1 saat diunggah), p2 = jumlah ulang statis, p3 = penghitung yang berkurang. p3 = −1 (dari p2 = −1) berarti lompat tanpa batas. Saat p3 mencapai 0, penghitung di-reset ke p2 (supaya JUMP yang bersarang bisa dipakai lagi) dan misi lanjut ke langkah sesudah JUMP. Mengembalikan `NAV_FSM_EVENT_NONE` membuat keadaan ini diproses ulang oleh TIMEOUT 10 ms berikutnya dengan indeks baru (komentar di `src/main/navigation/navigation.c:782`).

Satu JUMP dengan p2 = n menghasilkan n kali lompat, jadi bagian misi yang diulang diterbangkan **n + 1 kali** total.

```c
// src/main/navigation/navigation.c:1998-2024
        case NAV_WP_ACTION_SET_POI:
            if (STATE(MULTIROTOR)) {
                wpHeadingControl.mode = NAV_WP_HEAD_MODE_POI;
                mapWaypointToLocalPosition(&wpHeadingControl.poi_pos,
                                           &posControl.waypointList[posControl.activeWaypointIndex], GEO_ALT_RELATIVE);
            }
            return nextForNonGeoStates();

        case NAV_WP_ACTION_SET_HEAD:
            if (STATE(MULTIROTOR)) {
                if (posControl.waypointList[posControl.activeWaypointIndex].p1 < 0 ||
                    posControl.waypointList[posControl.activeWaypointIndex].p1 > 359) {
                    wpHeadingControl.mode = NAV_WP_HEAD_MODE_NONE;
                } else {
                    wpHeadingControl.mode = NAV_WP_HEAD_MODE_FIXED;
                    wpHeadingControl.heading = DEGREES_TO_CENTIDEGREES(posControl.waypointList[posControl.activeWaypointIndex].p1);
                }
            }
            return nextForNonGeoStates();

        case NAV_WP_ACTION_RTH:
            posControl.wpMissionRestart = true;
            return NAV_FSM_EVENT_SWITCH_TO_RTH;
    };

    UNREACHABLE();
}
```

- 1999-2003: **SET_POI**: simpan posisi lokal POI, mode heading = POI. Hanya multirotor.
- 2008-2016: **SET_HEAD**: p1 0-359 → heading tetap dalam centiderajat (× 100), di luar itu → batal.
- 2004, 2017: `nextForNonGeoStates` (`src/main/navigation/navigation.c:1957-1966`): jika langkah non-geo ini yang terakhir, misi selesai; jika bukan, indeks++ dan proses ulang.
- 2018-2020: **RTH**: tandai misi agar dimulai ulang lain kali, lalu serahkan ke FSM RTH. Misi tidak kembali sesudah RTH.

### IN_PROGRESS: menuju titik

Fungsi ini hanya bekerja jika estimasi posisi dan heading ≥ USABLE (`src/main/navigation/navigation.c:2031`). Jika tidak, ia menunggu, dan pindah ke pendaratan darurat sesudah `nav_position_timeout` atau jika heading hilang sama sekali (`src/main/navigation/navigation.c:2073-2076`). Inti untuk WP geo:

```c
// src/main/navigation/navigation.c:2036-2063
                if (isWaypointReached(&posControl.activeWaypoint.pos, &posControl.activeWaypoint.bearing)) {
                    return NAV_FSM_EVENT_SUCCESS;   // will switch to NAV_STATE_WAYPOINT_REACHED
                }
                else {
                    fpVector3_t tmpWaypoint;
                    tmpWaypoint.x = posControl.activeWaypoint.pos.x;
                    tmpWaypoint.y = posControl.activeWaypoint.pos.y;
                    /* Use linear climb/descent between WPs arriving at WP altitude when within 10% of total distance to WP */
                    tmpWaypoint.z = scaleRangef(constrainf(posControl.wpDistance, 0.1f * posControl.wpInitialDistance, posControl.wpInitialDistance),
                                                posControl.wpInitialDistance, 0.1f * posControl.wpInitialDistance,
                                                posControl.wpInitialAltitude, posControl.activeWaypoint.pos.z);

                    setDesiredPosition(&tmpWaypoint, 0, NAV_POS_UPDATE_XY | NAV_POS_UPDATE_Z | NAV_POS_UPDATE_BEARING);

                    if(STATE(MULTIROTOR)) {
                        switch (wpHeadingControl.mode) {
                            case NAV_WP_HEAD_MODE_NONE:
                                break;
                            case NAV_WP_HEAD_MODE_FIXED:
                                setDesiredPosition(NULL, wpHeadingControl.heading, NAV_POS_UPDATE_HEADING);
                                break;
                            case NAV_WP_HEAD_MODE_POI:
                                setDesiredPosition(&wpHeadingControl.poi_pos, 0, NAV_POS_UPDATE_BEARING);
                                break;
                        }
                    }
                    return NAV_FSM_EVENT_NONE;      // will re-process state in >10ms
                }
```

- 2036-2038: tercapai → SUCCESS → REACHED.
- 2041-2046: target XY = titik WP (tetap); target Z = [profil linier](#profil-ketinggian-antar-wp).
- 2048: pasang target, dan heading = arah ke WP (`NAV_POS_UPDATE_BEARING`, dihitung di `setDesiredPosition`, `src/main/navigation/navigation.c:3509-3511`).
- 2050-2061: timpa heading jika SET_HEAD (tetap) atau SET_POI (arah ke POI; hanya heading yang dipakai dari POI, XY tidak diubah).
- 2062: `NAV_FSM_EVENT_NONE` → diproses ulang tick berikutnya.

Yang terjadi sesudah `setDesiredPosition` (target posisi → kecepatan dibatasi `getActiveSpeed` → percepatan → sudut) adalah controller bab 07, dimulai dari [Controller posisi XY: pintu masuk](07-navigasi-estimasi-posisi.md#controller-posisi-xy-pintu-masuk).

### `isWaypointReached`

```c
// src/main/navigation/navigation.c:3045-3068
bool isWaypointReached(const fpVector3_t *waypointPos, const int32_t *waypointBearing)
{
    posControl.wpDistance = calculateDistanceToDestination(waypointPos);

    // Check if waypoint was missed based on bearing to waypoint exceeding given angular limit relative to initial waypoint bearing.
    // Default angular limit = 100 degs with a reduced limit of 60 degs used if fixed wing waypoint turn smoothing option active
    uint16_t relativeBearingTargetAngle = 10000;

    if (STATE(AIRPLANE) && posControl.flags.wpTurnSmoothingActive) {
        // If WP mode turn smoothing CUT option used waypoint is reached when start of turn is initiated
        if (navConfig()->fw.wp_turn_smoothing == WP_TURN_SMOOTHING_CUT) {
            posControl.flags.wpTurnSmoothingActive = false;
            return true;
        }
        relativeBearingTargetAngle = 6000;
    }


    if (ABS(wrap_18000(calculateBearingToDestination(waypointPos) - *waypointBearing)) > relativeBearingTargetAngle) {
        return true;
    }

    return posControl.wpDistance <= (navConfig()->general.waypoint_radius);
}
```

- 3047: jarak disimpan di `wpDistance` (dipakai profil ketinggian dan OSD).
- 3051: ambang "terlewat" 100° untuk multirotor.
- 3053-3060: cabang fixed-wing (*turn smoothing*), tidak berlaku untuk multirotor karena `STATE(AIRPLANE)` salah.
- 3063-3065: syarat terlewat. `wrap_18000` membungkus selisih ke ±180°.
- 3067: syarat radius, `nav_wp_radius` dalam cm.

β₀ diset di sini:

```c
// src/main/navigation/navigation.c:4222-4237
void calculateAndSetActiveWaypointToLocalPosition(const fpVector3_t *pos)
{
    // Calculate bearing towards waypoint and store it in waypoint bearing parameter (this will further be used to detect missed waypoints)
    if (isWaypointNavTrackingActive() && !(posControl.activeWaypoint.pos.x == pos->x && posControl.activeWaypoint.pos.y == pos->y)) {
        posControl.activeWaypoint.bearing = calculateBearingBetweenLocalPositions(&posControl.activeWaypoint.pos, pos);
    } else {
        posControl.activeWaypoint.bearing = calculateBearingToDestination(pos);
    }
    posControl.activeWaypoint.nextTurnAngle = -1;     // no turn angle set (-1), will be set by WP mode as required
    posControl.flags.wpTurnSmoothingActive = false;   // a freshly activated WP (e.g. JUMP target) must not inherit the previous WP's smoothing-reached state

    posControl.activeWaypoint.pos = *pos;

    // Set desired position to next waypoint (XYZ-controller)
    setDesiredPosition(&posControl.activeWaypoint.pos, posControl.activeWaypoint.bearing, NAV_POS_UPDATE_XY | NAV_POS_UPDATE_Z | NAV_POS_UPDATE_HEADING);
}
```

- 4225-4229: saat misi berjalan, β₀ = arah dari target lama (WP sebelumnya) ke WP baru, jadi "terlewat" diukur terhadap **garis lintasan**, bukan terhadap posisi quad saat itu. Untuk WP pertama, `NAV_WP_MODE` belum menyala (`src/main/navigation/navigation.c:4315-4324`), sehingga β₀ = arah dari posisi quad.
- 4236: target heading awal = β₀.

### REACHED dan HOLD_TIME

```c
// src/main/navigation/navigation.c:2081-2113
static navigationFSMEvent_t navOnEnteringState_NAV_STATE_WAYPOINT_REACHED(navigationFSMState_t previousState)
{
    UNUSED(previousState);

    if (navConfig()->general.waypoint_enforce_altitude) {
        posControl.wpAltitudeReached = isWaypointAltitudeReached();
    }

    switch ((navWaypointActions_e)posControl.waypointList[posControl.activeWaypointIndex].action) {
        case NAV_WP_ACTION_WAYPOINT:
            if (navConfig()->general.waypoint_enforce_altitude && !posControl.wpAltitudeReached) {
                return NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_HOLD_TIME;
            } else {
                return NAV_FSM_EVENT_SUCCESS;   // NAV_STATE_WAYPOINT_NEXT
            }

        case NAV_WP_ACTION_JUMP:
        case NAV_WP_ACTION_SET_HEAD:
        case NAV_WP_ACTION_SET_POI:
        case NAV_WP_ACTION_RTH:
            UNREACHABLE();

        case NAV_WP_ACTION_LAND:
            return NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_RTH_LAND;

        case NAV_WP_ACTION_HOLD_TIME:
            // Save the current time for the time the waypoint was reached
            posControl.wpReachedTime = millis();
            return NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_HOLD_TIME;
    }

    UNREACHABLE();
}
```

- 2085-2087: dengan `nav_wp_enforce_altitude` > 0, catat apakah ketinggian sudah dalam toleransi.
- 2090-2095: WAYPOINT langsung ke NEXT, kecuali ketinggian dipaksa dan belum tercapai: dipinjamkan keadaan HOLD_TIME untuk menunggu ketinggian.
- 2103-2104: LAND → RTH_LAND.
- 2106-2109: POSHOLD_TIME: catat waktu tercapai (ms) → HOLD_TIME.

```c
// src/main/navigation/navigation.c:2115-2146
static navigationFSMEvent_t navOnEnteringState_NAV_STATE_WAYPOINT_HOLD_TIME(navigationFSMState_t previousState)
{
    UNUSED(previousState);

    /* If position sensors unavailable - land immediately (wait for timeout on GPS) */
    if (posControl.flags.estHeadingStatus == EST_NONE || checkForPositionSensorTimeout()) {
        return NAV_FSM_EVENT_SWITCH_TO_EMERGENCY_LANDING;
    }

    if (navConfig()->general.waypoint_enforce_altitude && !posControl.wpAltitudeReached) {
        // Adjust altitude to waypoint setting
        setDesiredPosition(&posControl.activeWaypoint.pos, 0, NAV_POS_UPDATE_Z);

        posControl.wpAltitudeReached = isWaypointAltitudeReached();

        if (posControl.wpAltitudeReached) {
            posControl.wpReachedTime = millis();
        } else {
            return NAV_FSM_EVENT_NONE;
        }
    }

    timeMs_t currentTime = millis();

    if (posControl.waypointList[posControl.activeWaypointIndex].p1 <= 0 ||
        posControl.waypointList[posControl.activeWaypointIndex].action == NAV_WP_ACTION_WAYPOINT ||
        (posControl.wpReachedTime != 0 && currentTime - posControl.wpReachedTime >= (timeMs_t)posControl.waypointList[posControl.activeWaypointIndex].p1*1000L)) {
        return NAV_FSM_EVENT_SUCCESS;
    }

    return NAV_FSM_EVENT_NONE;      // will re-process state in >10ms
}
```

- 2119-2121: GPS hilang lebih dari timeout → pendaratan darurat.
- 2124-2135: tunggu ketinggian jika dipaksa. Waktu hold baru dimulai saat ketinggian tercapai (2130).
- 2139-2143: selesai jika: p1 ≤ 0 (hold 0 detik), atau aksi ini sebenarnya WAYPOINT (yang hanya meminjam keadaan ini untuk ketinggian), atau sudah p1 × 1000 ms. **p1 dalam detik**, int16, jadi maksimum 32 767 s ≈ 9,1 jam.
- Selama keadaan ini, target posisi tetap titik WP (diset saat aktivasi), dan flag `NAV_CTL_HOLD` (`src/main/navigation/navigation.c:843`) memberi tahu controller bahwa ini titik hold.

### LAND (RTH_LAND) dan NEXT

```c
// src/main/navigation/navigation.c:2148-2165
static navigationFSMEvent_t navOnEnteringState_NAV_STATE_WAYPOINT_RTH_LAND(navigationFSMState_t previousState)
{
#ifdef USE_FW_AUTOLAND
    if (posControl.fwLandState.landAborted) {
        return NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED;
    }
#endif

    const navigationFSMEvent_t landEvent = navOnEnteringState_NAV_STATE_RTH_LANDING(previousState);

    if (landEvent == NAV_FSM_EVENT_SUCCESS) {
        // Landing controller returned success - invoke RTH finish states and finish the waypoint
        navOnEnteringState_NAV_STATE_RTH_FINISHING(previousState);
        navOnEnteringState_NAV_STATE_RTH_FINISHED(previousState);
    }

    return landEvent;
}
```

- 2150-2154: cabang fixed-wing autoland, tidak berlaku untuk multirotor.
- 2156: memakai ulang pendaratan RTH (`src/main/navigation/navigation.c:1808-1890`): laju turun dari `nav_land_maxalt_vspd` = 200 cm/s di atas `nav_land_slowdown_maxalt` = 20 m, menurun linier ke `nav_land_minalt_vspd` = 50 cm/s di `nav_land_slowdown_minalt` = 5 m (`src/main/navigation/navigation.c:1875-1885`). Catatan bacaan kode: ketinggian acuan rampa itu adalah `homeTmpWaypoint.z` (target home RTH, `src/main/navigation/navigation.c:1867`), bukan ketinggian WP LAND, jadi jika titik LAND jauh lebih tinggi atau lebih rendah dari home, perlambatan terjadi pada ketinggian yang salah.
- 2158-2162: saat pendeteksi pendaratan menyala, panggil langkah selesai RTH. Disarm sendiri dilakukan oleh pendeteksi pendaratan jika `nav_disarm_on_landing` ON (`src/main/navigation/navigation.c:3558-3562`).

```c
// src/main/navigation/navigation.c:2167-2179
static navigationFSMEvent_t navOnEnteringState_NAV_STATE_WAYPOINT_NEXT(navigationFSMState_t previousState)
{
    UNUSED(previousState);

    if (isLastMissionWaypoint()) {      // Last waypoint reached
        return NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED;
    }
    else {
        // Waypoint reached, do something and move on to next waypoint
        posControl.activeWaypointIndex++;
        return NAV_FSM_EVENT_SUCCESS;   // will switch to NAV_STATE_WAYPOINT_PRE_ACTION
    }
}
```

```c
// src/main/navigation/navigation.c:4259-4264
/* Checks if active waypoint is last in mission */
bool isLastMissionWaypoint(void)
{
    return FLIGHT_MODE(NAV_WP_MODE) && (posControl.activeWaypointIndex >= (posControl.startWpIndex + posControl.waypointCount - 1) ||
            (posControl.waypointList[posControl.activeWaypointIndex].flag == NAV_WP_FLAG_LAST));
}
```

- 4262: terakhir jika indeks sudah di ujung rentang misi yang dimuat…
- 4263: …atau WP ini ber-flag `0xA5`. Syarat kedua inilah yang membuat multi-misi berhenti di akhir misinya sendiri.

### FINISHED: hold tanpa batas

```c
// src/main/navigation/navigation.c:2181-2194
static navigationFSMEvent_t navOnEnteringState_NAV_STATE_WAYPOINT_FINISHED(navigationFSMState_t previousState)
{
    UNUSED(previousState);

    clearJumpCounters();
    posControl.wpMissionRestart = true;

    /* If position sensors unavailable - land immediately (wait for timeout on GPS) */
    if (posControl.flags.estHeadingStatus == EST_NONE || checkForPositionSensorTimeout()) {
        return NAV_FSM_EVENT_SWITCH_TO_EMERGENCY_LANDING;
    }

    return NAV_FSM_EVENT_NONE;      // will re-process state in >10ms
}
```

- 2185: penghitung JUMP dinolkan.
- 2186: aktivasi berikutnya mulai dari WP pertama.
- 2189-2191: satu-satunya jalan keluar otomatis: pendaratan darurat jika posisi/heading hilang.
- 2193: tidak ada SUCCESS. Keadaan ini menunggu selamanya, dengan target posisi titik terakhir.

```c
// src/main/navigation/navigation.c:4266-4283
/* Checks if Nav hold position is active */
bool isNavHoldPositionActive(void)
{
    /* If the current Nav state isn't flagged as a hold point (NAV_CTL_HOLD) then
     * waypoints are assumed to be hold points by default unless excluded as defined here */

    if (navGetCurrentStateFlags() & NAV_CTL_HOLD) {
        return true;
    }

    // No hold required for basic WP type unless it's the last mission waypoint
    if (FLIGHT_MODE(NAV_WP_MODE)) {
        return posControl.waypointList[posControl.activeWaypointIndex].action != NAV_WP_ACTION_WAYPOINT || isLastMissionWaypoint();
    }

    // No hold required for Trackback WPs or for fixed wing autoland WPs not flagged as hold points (returned above if they are)
    return !FLIGHT_MODE(NAV_FW_AUTOLAND) && !posControl.flags.rthTrackbackActive;
}
```

- 4272-4274: FINISHED dan HOLD_TIME berflag `NAV_CTL_HOLD`.
- 4277-4279: selama misi, WP selain WAYPOINT dan WP terakhir dianggap titik hold. Untuk WP WAYPOINT di tengah misi, controller kecepatan bab 07 boleh menahan kecepatan jelajah penuh sampai dekat titik jika `nav_mc_wp_slowdown` OFF (`src/main/navigation/navigation_multicopter.c:524-534`).

### Kecepatan leg dan perlambatan heading

```c
// src/main/navigation/navigation.c:4285-4313
float getActiveSpeed(void)
{
    /* Currently only applicable for multicopter */

    // Speed limit for modes where speed manually controlled
    if (posControl.flags.isAdjustingPosition || FLIGHT_MODE(NAV_COURSE_HOLD_MODE)) {
        return navConfig()->general.max_manual_speed;
    }

    uint16_t waypointSpeed = navConfig()->general.auto_speed;

    if (navGetStateFlags(posControl.navState) & NAV_AUTO_WP) {
        if (posControl.waypointCount > 0 && (posControl.waypointList[posControl.activeWaypointIndex].action == NAV_WP_ACTION_WAYPOINT || posControl.waypointList[posControl.activeWaypointIndex].action == NAV_WP_ACTION_HOLD_TIME || posControl.waypointList[posControl.activeWaypointIndex].action == NAV_WP_ACTION_LAND)) {
            float wpSpecificSpeed = 0.0f;
            if(posControl.waypointList[posControl.activeWaypointIndex].action == NAV_WP_ACTION_HOLD_TIME)
                wpSpecificSpeed = posControl.waypointList[posControl.activeWaypointIndex].p2; // P1 is hold time
            else
                wpSpecificSpeed = posControl.waypointList[posControl.activeWaypointIndex].p1; // default case

            if (wpSpecificSpeed >= 50.0f && wpSpecificSpeed <= navConfig()->general.max_auto_speed) {
                waypointSpeed = wpSpecificSpeed;
            } else if (wpSpecificSpeed > navConfig()->general.max_auto_speed) {
                waypointSpeed = navConfig()->general.max_auto_speed;
            }
        }
    }

    return waypointSpeed;
}
```

- 4290-4292: jika pilot sedang menggeser posisi (bukan di misi, karena keadaan WP tidak berflag `NAV_RC_POS`), batasnya kecepatan manual.
- 4296: hanya keadaan `NAV_AUTO_WP` yang memakai kecepatan per WP.
- 4299-4302: POSHOLD_TIME memakai p2, yang lain p1.
- 4304-4308: < 50 cm/s diabaikan (dianggap "tidak diset"), > maksimum dipotong.

```c
// src/main/navigation/navigation_multicopter.c:471-482
static float getVelocityHeadingAttenuationFactor(void)
{
    // In WP mode scale velocity if heading is different from bearing
    if (navConfig()->mc.slowDownForTurning && (navGetCurrentStateFlags() & NAV_AUTO_WP)) {
        const int32_t headingError = constrain(wrap_18000(posControl.desiredState.yaw - posControl.actualState.yaw), -9000, 9000);
        const float velScaling = cos_approx(CENTIDEGREES_TO_RADIANS(headingError));

        return constrainf(velScaling * velScaling, 0.05f, 1.0f);
    } else {
        return 1.0f;
    }
}
```

- 475: error heading dibatasi ±90°.
- 478: f = cos², minimum 0,05. Rumus dan tabel di [Matematika](#kecepatan-dan-perlambatan-saat-berbelok).

### Mode ketinggian: dari p3 ke z lokal

```c
// src/main/navigation/navigation.c:4204-4220
static void mapWaypointToLocalPosition(fpVector3_t * localPos, const navWaypoint_t * waypoint, geoAltitudeConversionMode_e altConv)
{
    gpsLocation_t wpLLH;

    /* Default to home position if lat & lon = 0 or HOME flag set
     * Applicable to WAYPOINT, HOLD_TIME & LANDING WP types */
    if ((waypoint->lat == 0 && waypoint->lon == 0) || waypoint->flag == NAV_WP_FLAG_HOME) {
        wpLLH.lat = GPS_home.lat;
        wpLLH.lon = GPS_home.lon;
    } else {
        wpLLH.lat = waypoint->lat;
        wpLLH.lon = waypoint->lon;
    }
    wpLLH.alt = waypoint->alt;

    geoConvertGeodeticToLocal(localPos, &posControl.gpsOrigin, &wpLLH, altConv);
}
```

- 4208-4211: lat = lon = 0 atau flag `0x48` → pakai posisi home. Ini cara Configurator membuat "WP di home".
- 4217: `alt` dipakai apa adanya; konversinya diatur `altConv`.

```c
// src/main/navigation/navigation.c:4239-4257
geoAltitudeConversionMode_e waypointMissionAltConvMode(geoAltitudeDatumFlag_e datumFlag)
{
    return ((datumFlag & NAV_WP_MSL_DATUM) == NAV_WP_MSL_DATUM) ? GEO_ALT_ABSOLUTE : GEO_ALT_RELATIVE;
}

static void calculateAndSetActiveWaypoint(const navWaypoint_t * waypoint)
{
    fpVector3_t localPos;
    mapWaypointToLocalPosition(&localPos, waypoint, waypointMissionAltConvMode(waypoint->p3));
    calculateAndSetActiveWaypointToLocalPosition(&localPos);

    if (navConfig()->fw.wp_turn_smoothing) {
        fpVector3_t posNextWp;
        if (getLocalPosNextWaypoint(&posNextWp)) {
            int32_t bearingToNextWp = calculateBearingBetweenLocalPositions(&posControl.activeWaypoint.pos, &posNextWp);
            posControl.activeWaypoint.nextTurnAngle = wrap_18000(bearingToNextWp - posControl.activeWaypoint.bearing);
        }
    }
}
```

- 4241: `p3 & NAV_WP_MSL_DATUM` (= 1, `src/main/navigation/navigation.h:732-735`) → absolut, selain itu relatif.
- 4247: p3 WP diteruskan sebagai flag datum.
- 4250-4256: hanya untuk *turn smoothing* fixed-wing (`nav_fw_wp_turn_smoothing`, default OFF).

```c
// src/main/navigation/navigation_geo.c:122-141
bool geoConvertGeodeticToLocal(fpVector3_t *pos, const gpsOrigin_t *origin, const gpsLocation_t *llh, geoAltitudeConversionMode_e altConv)
{
    if (origin->valid) {
        pos->x = (llh->lat - origin->lat) * DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR;
        pos->y = (llh->lon - origin->lon) * (DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR * origin->scale);

        // If flag GEO_ALT_RELATIVE, than llh altitude is already relative to origin
        if (altConv == GEO_ALT_RELATIVE) {
            pos->z = llh->alt;
        } else {
            pos->z = llh->alt - origin->alt;
        }
        return true;
    }

    pos->x = 0.0f;
    pos->y = 0.0f;
    pos->z = 0.0f;
    return false;
}
```

- 125-126: rumus [lat/lon → cm](#latlon-ke-cm-lokal).
- 129-133: relatif: z = alt. Absolut: z = alt − alt origin.
- 137-140: tanpa origin GPS valid, hasilnya (0, 0, 0) dan false. Pemanggil di jalur WP tidak memeriksa nilai balik ini, tetapi misi tidak bisa diaktifkan tanpa home (`GPS_FIX_HOME`), dan home hanya diset sesudah origin ada.

### Aktivasi dari saklar

```c
// src/main/navigation/navigation.c:4610-4627
        static bool waypointWasActivated = false;
        bool canActivateWaypoint = isWaypointMissionValid();
        bool wpRthFallbackIsActive = false;

        if (IS_RC_MODE_ACTIVE(BOXMANUAL) || posControl.flags.wpMissionPlannerActive) {
            canActivateWaypoint = false;
        } else {
            if (waypointWasActivated && !FLIGHT_MODE(NAV_WP_MODE)) {
                canActivateWaypoint = false;

                if (!IS_RC_MODE_ACTIVE(BOXNAVWP)) {
                    canActivateWaypoint = true;
                    waypointWasActivated = false;
                }
            }

            wpRthFallbackIsActive = IS_RC_MODE_ACTIVE(BOXNAVWP) && !canActivateWaypoint;
        }
```

- 4611: syarat dasar: misi valid dan tidak kosong.
- 4614-4615: MANUAL atau WP mission planner aktif → tidak bisa.
- 4617-4624: sesudah terputus, saklar harus kembali OFF dulu.
- 4626: saklar ON tetapi tidak bisa aktif → cadangan RTH.

```c
// src/main/navigation/navigation.c:4645-4656
        // Pilot-activated waypoint mission. Fall-back to RTH if no mission loaded.
        // Also check multimission mission change status before activating WP mode.
#ifdef USE_MULTI_MISSION
        if (updateWpMissionChange() && IS_RC_MODE_ACTIVE(BOXNAVWP)) {
#else
        if (IS_RC_MODE_ACTIVE(BOXNAVWP)) {
#endif
            if (FLIGHT_MODE(NAV_WP_MODE) || (canActivateWaypoint && canActivateNavigation && canActivateAltHold && STATE(GPS_FIX_HOME))) {
                waypointWasActivated = true;
                return NAV_FSM_EVENT_SWITCH_TO_WAYPOINT;
            }
        }
```

- 4647-4651: `USE_MULTI_MISSION` didefinisikan untuk semua target (`src/main/target/common.h:164`), jadi baris 4648 yang dikompilasi dan cabang `#else` mati. `updateWpMissionChange` menahan aktivasi selama pilot sedang mengganti misi.
- 4652: misi sudah berjalan, atau semua syarat sensor terpenuhi.

### Syarat arming dari misi

```c
// src/main/navigation/navigation.c:4773-4795
    // Apply extra arming safety only if pilot has any of GPS modes configured
    if ((isUsingNavigationModes() || failsafeMayRequireNavigationMode()) && !navigationPositionEstimateIsHealthy()) {
        if (navConfig()->general.flags.extra_arming_safety == NAV_EXTRA_ARMING_SAFETY_ALLOW_BYPASS &&
            (STATE(NAV_EXTRA_ARMING_SAFETY_BYPASSED) || checkStickPosition(YAW_HI))) {
            if (usedBypass) {
                *usedBypass = true;
            }
            return NAV_ARMING_BLOCKER_NONE;
        }
        return NAV_ARMING_BLOCKER_MISSING_GPS_FIX;
    }

    // Don't allow arming if any of NAV modes is active
    if (!ARMING_FLAG(ARMED) && navBoxModesEnabled) {
        return NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE;
    }

    // Don't allow arming if first waypoint is farther than configured safe distance
    if ((posControl.waypointCount > 0) && (navConfig()->general.waypoint_safe_distance != 0)) {
        if (distanceToFirstWP() > METERS_TO_CENTIMETERS(navConfig()->general.waypoint_safe_distance) && !checkStickPosition(YAW_HI)) {
            return NAV_ARMING_BLOCKER_FIRST_WAYPOINT_TOO_FAR;
        }
    }
```

- 4774-4783: mode navigasi dipakai tetapi posisi belum sehat → tolak, kecuali *bypass* yaw kanan.
- 4791-4795: WP pertama terlalu jauh (m → cm lewat `METERS_TO_CENTIMETERS`).

```c
// src/main/navigation/navigation.c:4797-4819
    /*
     * Don't allow arming if any of JUMP waypoint has invalid settings
     * First WP can't be JUMP
     * Can't jump to immediately adjacent WPs (pointless)
     * Can't jump beyond WP list
     * Only jump to geo-referenced WP types
     */
    if (posControl.waypointCount) {
        for (uint8_t wp = posControl.startWpIndex; wp < posControl.waypointCount + posControl.startWpIndex; wp++){
            if (posControl.waypointList[wp].action == NAV_WP_ACTION_JUMP){
                if (wp == posControl.startWpIndex || posControl.waypointList[wp].p1 >= posControl.waypointCount ||
                (posControl.waypointList[wp].p1 > (wp - posControl.startWpIndex - 2) && posControl.waypointList[wp].p1 < (wp - posControl.startWpIndex + 2)) || posControl.waypointList[wp].p2 < -1) {
                    return NAV_ARMING_BLOCKER_JUMP_WAYPOINT_ERROR;
                }

                    /* check for target geo-ref sanity */
                uint16_t target = posControl.waypointList[wp].p1 + posControl.startWpIndex;
                if (!(posControl.waypointList[target].action == NAV_WP_ACTION_WAYPOINT || posControl.waypointList[target].action == NAV_WP_ACTION_HOLD_TIME || posControl.waypointList[target].action == NAV_WP_ACTION_LAND)) {
                    return NAV_ARMING_BLOCKER_JUMP_WAYPOINT_ERROR;
                }
            }
        }
    }
```

JUMP ditolak jika: ia WP pertama; tujuannya di luar misi; tujuannya WP itu sendiri atau tetangga langsungnya (indeks wp−1, wp, wp+1, lompatan tanpa makna); p2 < −1; atau tujuannya bukan WP geo (WAYPOINT, POSHOLD_TIME, LAND). Semua indeks di sini sudah 0-based.

### Penyimpanan di RAM: `setWaypoint` dan `getWaypoint`

`setWaypoint` (`src/main/navigation/navigation.c:3947-4014`) punya tiga cabang menurut nomor: 0 = home (hanya armed + GCS NAV), 255 = target langsung mode GCS (hanya saat armed di POSHOLD dengan box GCS NAV, `src/main/navigation/navigation.c:3875-3882`), dan 1…120 = misi. Cabang misi hanya diambil jika **mode WP tidak aktif** (`src/main/navigation/navigation.c:3983`):

```c
// src/main/navigation/navigation.c:3985-4012
        if (wpData->action == NAV_WP_ACTION_WAYPOINT || wpData->action == NAV_WP_ACTION_JUMP || wpData->action == NAV_WP_ACTION_RTH || wpData->action == NAV_WP_ACTION_HOLD_TIME || wpData->action == NAV_WP_ACTION_LAND || wpData->action == NAV_WP_ACTION_SET_POI || wpData->action == NAV_WP_ACTION_SET_HEAD ) {
            // Only allow upload next waypoint (continue upload mission) or first waypoint (new mission)
            static int8_t nonGeoWaypointCount = 0;

            if (wpNumber == (posControl.waypointCount + 1) || wpNumber == 1) {
                if (wpNumber == 1) {
                    resetWaypointList();
                }
                posControl.waypointList[wpNumber - 1] = *wpData;
                if(wpData->action == NAV_WP_ACTION_SET_POI || wpData->action == NAV_WP_ACTION_SET_HEAD || wpData->action == NAV_WP_ACTION_JUMP) {
                    nonGeoWaypointCount += 1;
                    if(wpData->action == NAV_WP_ACTION_JUMP) {
                        posControl.waypointList[wpNumber - 1].p1 -= 1; // make index (vice WP #)
                    }
                }

                posControl.waypointCount = wpNumber;
                posControl.waypointListValid = (wpData->flag == NAV_WP_FLAG_LAST);
                posControl.geoWaypointCount = posControl.waypointCount - nonGeoWaypointCount;
                if (posControl.waypointListValid) {
                    nonGeoWaypointCount = 0;
                    // If active WP index is bigger than total mission WP number, reset active WP index (Mission Upload mid flight with interrupted mission) if RESUME is enabled
                    if (posControl.activeWaypointIndex > posControl.waypointCount) {
                        posControl.activeWaypointIndex = 0;
                    }
                }
            }
        }
```

- 3985: hanya tujuh kode aksi sah. Kode lain diabaikan tanpa pesan.
- 3989-3992: hanya WP nomor 1 (mulai misi baru, me-reset seluruh daftar) atau tepat nomor berikutnya. Unggahan harus **berurutan 1, 2, 3, …**. Nomor yang meloncat atau diulang diabaikan.
- 3996-3998: JUMP: nomor WP tujuan (1-based) diubah menjadi indeks (0-based).
- 4001-4002: jumlah WP = nomor ini, misi valid **hanya jika WP ini ber-flag `0xA5`**. Selama unggahan berlangsung, misi tidak valid.
- 4006-4009: jika misi lama terputus di indeks yang lebih besar dari panjang misi baru, indeks resume di-reset ke 0.
- 3987, 3995, 4005: catatan kecil: `nonGeoWaypointCount` statis hanya di-reset saat misi selesai diunggah, bukan saat WP nomor 1. Unggahan yang terputus di tengah membuat jumlah WP geo pada unggahan berikutnya salah. Angka itu hanya dipakai OSD ("TO WP x/y", `src/main/io/osd.c:6176`), tidak dipakai navigasi.

`getWaypoint` (`src/main/navigation/navigation.c:3820-3873`) mengisi nilai default dulu:

```c
// src/main/navigation/navigation.c:3822-3830
    /* Default waypoint to send */
    wpData->action = NAV_WP_ACTION_RTH;
    wpData->lat = 0;
    wpData->lon = 0;
    wpData->alt = 0;
    wpData->p1 = 0;
    wpData->p2 = 0;
    wpData->p3 = 0;
    wpData->flag = NAV_WP_FLAG_LAST;
```

lalu, untuk nomor 1…120 yang ada di misi:

```c
// src/main/navigation/navigation.c:3866-3871
        if (wpNumber <= getWaypointCount()) {
            *wpData = posControl.waypointList[wpNumber - 1 + (ARMING_FLAG(ARMED) ? posControl.startWpIndex : 0)];
            if(wpData->action == NAV_WP_ACTION_JUMP) {
                wpData->p1 += 1; // make WP # (vice index)
            }
        }
```

- 3867: saat armed, nomor dihitung relatif terhadap awal misi yang sedang dimuat (`startWpIndex`, multi-misi).
- 3868-3870: JUMP dikembalikan ke nomor 1-based.
- Nomor di luar misi menghasilkan default `RTH` + `0xA5` di koordinat 0. Nomor 0 = home (`src/main/navigation/navigation.c:3833-3839`). Nomor 255 = posisi quad sekarang (`src/main/navigation/navigation.c:3841-3849`). Nomor 254 = target posisi sekarang jika navigasi aktif (`src/main/navigation/navigation.c:3850-3863`).

### EEPROM: simpan dan muat

```c
// src/main/navigation/navigation.c:4179-4193
bool saveNonVolatileWaypointList(void)
{
    if (ARMING_FLAG(ARMED) || !posControl.waypointListValid)
        return false;

    for (int i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        getWaypoint(i + 1, nonVolatileWaypointListMutable(i));
    }
#ifdef USE_MULTI_MISSION
    navConfigMutable()->general.waypoint_multi_mission_index = 1;    // reset selected mission to 1 when new entries saved
#endif
    saveConfigAndNotify();

    return true;
}
```

- 4181-4182: hanya saat **disarm** dan misi valid.
- 4184-4186: tulis **semua** 120 slot dari `getWaypoint`. Slot sesudah misi berisi default RTH + `0xA5`, yang menjadi penanda akhir berkas multi-misi.
- 4190: `saveConfigAndNotify` menulis seluruh konfigurasi ke EEPROM (misi adalah parameter group `PG_WAYPOINT_MISSION_STORAGE`, `src/main/navigation/navigation.c:118-120`).

```c
// src/main/navigation/navigation.c:4149-4177
    for (int i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        setWaypoint(i + 1, nonVolatileWaypointList(i));
#ifdef USE_MULTI_MISSION
        /* count up number of missions and exit after last multi mission */
        if (checkMissionCount(i)) {
            break;
        }
    }
    posControl.totalMultiMissionWpCount = posControl.waypointCount;
    loadSelectedMultiMission(navConfig()->general.waypoint_multi_mission_index);

    /* Mission sanity check failed - reset the list
     * Also reset if no selected mission loaded (shouldn't happen) */
    if (!posControl.waypointListValid || !posControl.waypointCount) {
#else
        // check this is the last waypoint
        if (nonVolatileWaypointList(i)->flag == NAV_WP_FLAG_LAST) {
            break;
        }
    }

    // Mission sanity check failed - reset the list
    if (!posControl.waypointListValid) {
#endif
        resetWaypointList();
    }

    return posControl.waypointListValid;
}
```

- 4149-4150: muat dengan memanggil `setWaypoint` untuk setiap slot, jadi aturan "berurutan" dan "kode sah" juga berlaku di sini.
- 4151-4158: cabang multi-misi (yang dikompilasi). `checkMissionCount` menghitung misi dan berhenti di penanda akhir berkas, lalu misi terpilih dimuat. Cabang `#else` 4163-4171 mati.
- 4162-4174: gagal → kosongkan daftar.
- Muat ditolak saat armed (`src/main/navigation/navigation.c:4133-4136`). Muat otomatis saat boot jika `nav_wp_load_on_boot` ON (`src/main/navigation/navigation.c:5119-5121`), default OFF: **sesudah FC dinyalakan ulang, misi di EEPROM tidak aktif** sampai dimuat (MSP, stik THR_LO + PIT_HI + ROL_HI di `src/main/fc/rc_controls.c:276-280`, atau CLI).

### Multi-misi: memilih rentang

```c
// src/main/navigation/navigation.c:4053-4084
void loadSelectedMultiMission(uint8_t missionIndex)
{
    uint8_t missionCount = 1;
    posControl.waypointCount = 0;
    posControl.geoWaypointCount = 0;

    for (int i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        if (missionCount == missionIndex) {
            /* store details of selected mission: start wp index, mission wp count, geo wp count */
            if (!(posControl.waypointList[i].action == NAV_WP_ACTION_SET_POI ||
                    posControl.waypointList[i].action == NAV_WP_ACTION_SET_HEAD ||
                        posControl.waypointList[i].action == NAV_WP_ACTION_JUMP)) {
                posControl.geoWaypointCount++;
            }
            // mission start WP
            if (posControl.waypointCount == 0) {
                posControl.waypointCount = 1;   // start marker only, value unimportant (but not 0)
                posControl.startWpIndex = i;
            }
            // mission end WP
            if (posControl.waypointList[i].flag == NAV_WP_FLAG_LAST) {
                posControl.waypointCount = i - posControl.startWpIndex + 1;
                break;
            }
        } else if (posControl.waypointList[i].flag == NAV_WP_FLAG_LAST) {
            missionCount++;
        }
    }

    posControl.loadedMultiMissionIndex = posControl.multiMissionCount ? missionIndex : 0;
    posControl.activeWaypointIndex = posControl.startWpIndex;
}
```

- 4058-4080: jelajahi slot, hitung flag `0xA5` untuk menemukan misi ke-`missionIndex`, catat indeks awalnya (`startWpIndex`) dan panjangnya.
- 4082-4083: indeks aktif = awal misi terpilih.

```c
// src/main/navigation/navigation.c:4117-4128
bool checkMissionCount(int8_t waypoint)
{
    if (nonVolatileWaypointList(waypoint)->flag == NAV_WP_FLAG_LAST) {
        posControl.multiMissionCount += 1;  // count up no missions in multi mission WP file
        if (waypoint != NAV_MAX_WAYPOINTS - 1) {
            return (nonVolatileWaypointList(waypoint + 1)->flag == NAV_WP_FLAG_LAST &&
                    nonVolatileWaypointList(waypoint + 1)->action ==NAV_WP_ACTION_RTH);
            // end of multi mission file if successive NAV_WP_FLAG_LAST and default action (RTH)
        }
    }
    return false;
}
```

### Protokol MSP: tata letak byte

Kode pesan (`src/main/msp/msp_protocol.h:116-118`, `src/main/msp/msp_protocol.h:249`, `src/main/msp/msp_protocol.h:252`, `src/main/msp/msp_protocol.h:268`, `src/main/msp/msp_protocol_v2_inav.h:132`):

| Pesan | Kode (des / hex) | Arah | Payload permintaan | Payload jawaban |
|---|---|---|---|---|
| `MSP_WP_MISSION_LOAD` | 18 / 0x0012 | GCS → FC | 1 byte (ID misi, cadangan, isi 0) | kosong |
| `MSP_WP_MISSION_SAVE` | 19 / 0x0013 | GCS → FC | 1 byte (ID misi, cadangan, isi 0) | kosong |
| `MSP_WP_GETINFO` | 20 / 0x0014 | FC → GCS | kosong | 4 byte |
| `MSP_WP` | 118 / 0x0076 | FC → GCS | 1 byte nomor WP | 21 byte |
| `MSP_NAV_STATUS` | 121 / 0x0079 | FC → GCS | kosong | 7 byte |
| `MSP_SET_WP` | 209 / 0x00D1 | GCS → FC | 21 byte | kosong |
| `MSP2_INAV_SET_WP_INDEX` | 8737 / 0x2221 | GCS → FC | 1 byte indeks 0-based | kosong |

Handler `MSP_SET_WP`:

```c
// src/main/fc/fc_msp.c:3082-3113
    case MSP_SET_WP:
        if (dataSize == 21) {

            const uint8_t msp_wp_no = sbufReadU8(src);     // get the waypoint number
            navWaypoint_t msp_wp;
            msp_wp.action = sbufReadU8(src);    // action
            msp_wp.lat = sbufReadU32(src);      // lat
            msp_wp.lon = sbufReadU32(src);      // lon
            msp_wp.alt = sbufReadU32(src);      // to set altitude (cm)
            msp_wp.p1 = sbufReadU16(src);       // P1
            msp_wp.p2 = sbufReadU16(src);       // P2
            msp_wp.p3 = sbufReadU16(src);       // P3
            msp_wp.flag = sbufReadU8(src);      // future: to set nav flag
            setWaypoint(msp_wp_no, &msp_wp);

#ifdef USE_FW_AUTOLAND
            static uint8_t mmIdx = 0, fwAppraochStartIdx = 8;
#ifdef USE_SAFE_HOME
            fwAppraochStartIdx = MAX_SAFE_HOMES;
#endif
            if (msp_wp_no == 0) {
                mmIdx = 0;
            } else if (msp_wp.flag == NAV_WP_FLAG_LAST) {
                mmIdx++;
            }
            resetFwAutolandApproach(fwAppraochStartIdx + mmIdx);
#endif
        } else {
            return MSP_RESULT_ERROR;
        }

        break;
```

- 3083: ukuran harus tepat 21 byte, selain itu jawaban error (`$X!`).
- 3085-3094: urutan baca: nomor, aksi, lat, lon, alt, p1, p2, p3, flag. Semua little-endian (`sbufWriteU16` menulis byte rendah dulu, `src/main/common/streambuf.c:35-39`, pembacaan simetris).
- 3095: `setWaypoint`. **Jawaban tetap ACK walaupun `setWaypoint` mengabaikan WP itu** (mode WP aktif, kode aksi tidak sah, nomor tidak berurutan). Klien wajib memverifikasi dengan `MSP_WP_GETINFO` atau membaca ulang.
- 3097-3108: hanya untuk konfigurasi autoland fixed-wing (`USE_FW_AUTOLAND` aktif untuk semua target di `src/main/target/common.h:146`, tetapi tidak memengaruhi multirotor).

Handler `MSP_WP` (permintaan 1 byte, dijawab dengan susunan yang sama dengan `MSP_SET_WP`):

```c
// src/main/fc/fc_msp.c:1924-1938
static void mspFcWaypointOutCommand(sbuf_t *dst, sbuf_t *src)
{
    const uint8_t msp_wp_no = sbufReadU8(src);    // get the wp number
    navWaypoint_t msp_wp;
    getWaypoint(msp_wp_no, &msp_wp);
    sbufWriteU8(dst, msp_wp_no);      // wp_no
    sbufWriteU8(dst, msp_wp.action);  // action (WAYPOINT)
    sbufWriteU32(dst, msp_wp.lat);    // lat
    sbufWriteU32(dst, msp_wp.lon);    // lon
    sbufWriteU32(dst, msp_wp.alt);    // altitude (cm)
    sbufWriteU16(dst, msp_wp.p1);     // P1
    sbufWriteU16(dst, msp_wp.p2);     // P2
    sbufWriteU16(dst, msp_wp.p3);     // P3
    sbufWriteU8(dst, msp_wp.flag);    // flags
}
```

Tata letak 21 byte `MSP_SET_WP` (permintaan) = `MSP_WP` (jawaban):

| Offset | Ukuran | Tipe (LE) | Field | Satuan dan arti |
|---|---|---|---|---|
| 0 | 1 | uint8 | `wp_no` | Nomor WP 1…120 (0 = home, 254/255 khusus). Untuk `MSP_WP` digemakan kembali. |
| 1 | 1 | uint8 | `action` | 1 WAYPOINT, 3 POSHOLD_TIME, 4 RTH, 5 SET_POI, 6 JUMP, 7 SET_HEAD, 8 LAND. |
| 2 | 4 | int32 | `lat` | Derajat × 10⁷, bertanda (selatan negatif). |
| 6 | 4 | int32 | `lon` | Derajat × 10⁷, bertanda (barat negatif). |
| 10 | 4 | int32 | `alt` | cm. Relatif atau absolut menurut bit 0 p3. |
| 14 | 2 | int16 | `p1` | WAYPOINT/LAND: kecepatan cm/s. POSHOLD_TIME: detik. JUMP: nomor WP tujuan (1-based). SET_HEAD: derajat 0-359 atau −1. |
| 16 | 2 | int16 | `p2` | POSHOLD_TIME: kecepatan cm/s. JUMP: jumlah ulang (−1 = tanpa batas). |
| 18 | 2 | int16 | `p3` | Bitfield. Bit 0: 0 = relatif, 1 = absolut (AMSL). Bit 1-4: flag pengguna. JUMP: kirim 0. |
| 20 | 1 | uint8 | `flag` | `0xA5` WP terakhir, `0x48` pakai home, selain itu 0. |

Catatan: `MSP_WP` menulis p1-p3 dengan `sbufWriteU16` dan Configurator membacanya dengan `getInt16` (`configurator/js/msp/MSPHelper.js:462-474`). Nilai negatif (−1) selamat bolak-balik karena keduanya 16 bit komplemen dua.

`MSP_WP_GETINFO`:

```c
// src/main/fc/fc_msp.c:1501-1506
    case MSP_WP_GETINFO:
        sbufWriteU8(dst, 0);                        // Reserved for waypoint capabilities
        sbufWriteU8(dst, NAV_MAX_WAYPOINTS);        // Maximum number of waypoints supported
        sbufWriteU8(dst, isWaypointListValid());    // Is current mission valid
        sbufWriteU8(dst, getWaypointCount());       // Number of waypoints in current mission
        break;
```

| Offset | Tipe | Arti |
|---|---|---|
| 0 | uint8 | Cadangan (0). |
| 1 | uint8 | Kapasitas WP (`NAV_MAX_WAYPOINTS`, 120). |
| 2 | uint8 | Misi valid (1) atau tidak (0). |
| 3 | uint8 | Jumlah WP misi. Saat disarm dengan multi-misi dimuat dari EEPROM: total semua misi (`src/main/navigation/navigation.c:4034-4043`). |

Simpan dan muat EEPROM:

```c
// src/main/fc/fc_msp.c:3380-3393
#ifdef NAV_NON_VOLATILE_WAYPOINT_STORAGE
    case MSP_WP_MISSION_LOAD:
        sbufReadU8Safe(NULL, src);    // Mission ID (reserved)
        if ((dataSize != 1) || (!loadNonVolatileWaypointList(false)))
            return MSP_RESULT_ERROR;
        break;

    case MSP_WP_MISSION_SAVE:
        sbufReadU8Safe(NULL, src);    // Mission ID (reserved)
        if ((dataSize != 1) || (!saveNonVolatileWaypointList()))
            return MSP_RESULT_ERROR;
        break;
#endif

```

- Ukuran payload harus tepat 1 byte, dan fungsi intinya harus berhasil (disarm, misi valid untuk simpan), selain itu error.

Lompat WP saat terbang (ada di 9.1.0):

```c
// src/main/fc/fc_msp.c:3814-3823
    case MSP2_INAV_SET_WP_INDEX:
        // Jump to waypoint N during an active WP mission.
        // Payload: U8  wp_index  (0-based, relative to mission start waypoint)
        if (dataSize == 1) {
            uint8_t wpIndex;
            if (sbufReadU8Safe(&wpIndex, src) && navSetActiveWaypointIndex(wpIndex)) {
                break;
            }
        }
        return MSP_RESULT_ERROR;
```

Indeks 0-based relatif terhadap awal misi. Diterima hanya jika armed, mode WP aktif, dan indeks di dalam misi (`src/main/navigation/navigation.c:3895-3917`). Handler itu langsung menyuntikkan *event* `SWITCH_TO_WAYPOINT_JUMP`, yang membawa FSM ke PRE_ACTION untuk indeks baru (`src/main/navigation/navigation.c:788`, `src/main/navigation/navigation.c:810`, `src/main/navigation/navigation.c:835`). Ini berguna untuk tombol "terbang ke titik ini" di UI peta. Configurator sendiri tidak memakainya.

### Framing MSP v2 di firmware

```c
// src/main/msp/msp_serial.c:221-256
        case MSP_HEADER_V2_NATIVE:
            mspPort->inBuf[mspPort->offset++] = c;
            mspPort->checksum2 = crc8_dvb_s2(mspPort->checksum2, c);
            if (mspPort->offset == sizeof(mspHeaderV2_t)) {
                mspHeaderV2_t * hdrv2 = (mspHeaderV2_t *)&mspPort->inBuf[0];

                // Check for potential buffer overflow
                if (hdrv2->size > MSP_PORT_INBUF_SIZE) {
                    mspPort->c_state = MSP_IDLE;
                }
                else {
                    mspPort->dataSize = hdrv2->size;
                    mspPort->cmdMSP = hdrv2->cmd;
                    mspPort->cmdFlags = hdrv2->flags;
                    mspPort->offset = 0;                // re-use buffer
                    mspPort->c_state = mspPort->dataSize > 0 ? MSP_PAYLOAD_V2_NATIVE : MSP_CHECKSUM_V2_NATIVE;
                }
            }
            break;

        case MSP_PAYLOAD_V2_NATIVE:
            mspPort->checksum2 = crc8_dvb_s2(mspPort->checksum2, c);
            mspPort->inBuf[mspPort->offset++] = c;

            if (mspPort->offset == mspPort->dataSize) {
                mspPort->c_state = MSP_CHECKSUM_V2_NATIVE;
            }
            break;

        case MSP_CHECKSUM_V2_NATIVE:
            if (mspPort->checksum2 == c) {
                mspPort->c_state = MSP_COMMAND_RECEIVED;
            } else {
                mspPort->c_state = MSP_IDLE;
            }
            break;
```

- 221-239: 5 byte header v2 (`flags` uint8, `cmd` uint16, `size` uint16, struct packed di `src/main/msp/msp_serial.h:77-81`) dikumpulkan sambil di-CRC. Ukuran > 192 byte (`MSP_PORT_INBUF_SIZE`, `src/main/msp/msp_serial.h:59`) ditolak.
- 241-248: payload, ikut di-CRC.
- 250-256: byte terakhir harus sama dengan CRC. Jika salah, frame dibuang **tanpa jawaban**. Klien harus memakai timeout dan kirim ulang.
- Awalan `$X<` dikenali di `src/main/msp/msp_serial.c:88-133`. Jawaban memakai `$X>`, atau `$X!` untuk error (`src/main/msp/msp_serial.c:306`), dengan CRC yang dihitung dengan cara sama (`src/main/msp/msp_serial.c:373-382`).

Susunan frame:

| Offset | Ukuran | Isi |
|---|---|---|
| 0 | 1 | `$` (0x24) |
| 1 | 1 | `X` (0x58) |
| 2 | 1 | `<` (0x3C) ke FC, `>` (0x3E) jawaban, `!` (0x21) jawaban error |
| 3 | 1 | flag, isi 0 |
| 4 | 2 | cmd, uint16 LE |
| 6 | 2 | size payload, uint16 LE |
| 8 | size | payload |
| 8 + size | 1 | CRC-8/DVB-S2 atas offset 3 … 7 + size |

### Jalur upload Configurator

Satu WP dikemas oleh `extractBuffer`:

```js
// configurator/js/waypointCollection.js:260-286
    self.extractBuffer = function(waypointId) {
        let buffer = [];
        let waypoint = self.getWaypoint(waypointId);
        buffer.push(waypoint.getNumber());    // sbufReadU8(src);    // number
        buffer.push(waypoint.getAction());    // sbufReadU8(src);    // action
        buffer.push(BitHelper.specificByte(waypoint.getLat(), 0));    // sbufReadU32(src);      // lat
        buffer.push(BitHelper.specificByte(waypoint.getLat(), 1));
        buffer.push(BitHelper.specificByte(waypoint.getLat(), 2));
        buffer.push(BitHelper.specificByte(waypoint.getLat(), 3));
        buffer.push(BitHelper.specificByte(waypoint.getLon(), 0));    // sbufReadU32(src);      // lon
        buffer.push(BitHelper.specificByte(waypoint.getLon(), 1));
        buffer.push(BitHelper.specificByte(waypoint.getLon(), 2));
        buffer.push(BitHelper.specificByte(waypoint.getLon(), 3));
        buffer.push(BitHelper.specificByte(waypoint.getAlt(), 0));    // sbufReadU32(src);      // to set altitude (cm)
        buffer.push(BitHelper.specificByte(waypoint.getAlt(), 1));
        buffer.push(BitHelper.specificByte(waypoint.getAlt(), 2));
        buffer.push(BitHelper.specificByte(waypoint.getAlt(), 3));
        buffer.push(BitHelper.lowByte(waypoint.getP1())); //sbufReadU16(src);       // P1 speed or landing
        buffer.push(BitHelper.highByte(waypoint.getP1()));
        buffer.push(BitHelper.lowByte(waypoint.getP2())); //sbufReadU16(src);       // P2
        buffer.push(BitHelper.highByte(waypoint.getP2()));
        buffer.push(BitHelper.lowByte(waypoint.getP3())); //sbufReadU16(src);       // P3
        buffer.push(BitHelper.highByte(waypoint.getP3()));
        buffer.push(waypoint.getEndMission()); //sbufReadU8(src);      // future: to set nav flag

        return buffer;
    }
```

- 263-283: urutan dan ukuran persis sama dengan tabel di atas, lat/lon/alt sebagai 4 byte LE, p1-p3 sebagai 2 byte LE.
- 283: `getEndMission()` adalah byte flag (`0xA5` untuk WP terakhir).

Pengiriman berantai:

```js
// configurator/js/msp/MSPHelper.js:3223-3241
    self.saveWaypoints = function (callback) {
        let waypointId = 0;
        let startTime = new Date().getTime();
        sendWaypoint();

        function sendWaypoint() {
            waypointId++;
            if (waypointId < FC.MISSION_PLANNER.get().length) {
                MSP.send_message(MSPCodes.MSP_SET_WP, FC.MISSION_PLANNER.extractBuffer(waypointId), false, sendWaypoint);
            }
            else {
                MSP.send_message(MSPCodes.MSP_SET_WP, FC.MISSION_PLANNER.extractBuffer(waypointId), false, endMission);
            }
        };

        function endMission() {
            MSP.send_message(MSPCodes.MSP_WP_GETINFO, false, false, callback);
        }
    };
```

- 3228-3236: kirim WP nomor 1, tunggu jawaban, kirim nomor 2, …, sampai WP terakhir. Satu WP satu pesan, tidak ada *pipelining*.
- 3238-3240: sesudah WP terakhir, minta `MSP_WP_GETINFO` untuk membaca status valid dan jumlah WP dari FC. Configurator menampilkannya (`updateTotalInfo`, `configurator/tabs/mission_control.js:4592-4601`) tetapi tidak menolak jika tidak cocok.

Tombol "Save to FC" dan "Save Eeprom":

```js
// configurator/tabs/mission_control.js:4550-4580
    function sendWaypointsToFC(saveEeprom) {
        FC.MISSION_PLANNER.reinit();
        FC.MISSION_PLANNER.copy(mission);
        FC.MISSION_PLANNER.update(false, true, true);
        let saveChainer = new MSPChainerClass();
        saveChainer.setChain([
            mspHelper.saveWaypoints,
            mspHelper.saveFwApproach,
            function () {
                GUI.log(i18n.getMessage('endSendPoint'));
                if (saveEeprom) {
                    $('#saveEepromMissionButton').removeClass('disabled');
                    GUI.log(i18n.getMessage('eeprom_saved_ok'));
                    MSP.send_message(MSPCodes.MSP_WP_MISSION_SAVE, [0], false, setMissionIndex);
                } else {
                    $('#saveMissionButton').removeClass('disabled');
                }
                mission.setMaxWaypoints(FC.MISSION_PLANNER.getMaxWaypoints());
                mission.setValidMission(FC.MISSION_PLANNER.getValidMission());
                mission.setCountBusyPoints(FC.MISSION_PLANNER.getCountBusyPoints());
                multimission.setMaxWaypoints(mission.getMaxWaypoints());
                updateTotalInfo();
                mission.reinit();
                mission.copy(FC.MISSION_PLANNER);
                mission.update(false, true);
                refreshLayers();
                $('#MPeditPoint').fadeOut(300);
                updateLocationButtonsVisibility();
            }
        ]);
        saveChainer.execute();
```

- 4553: penomoran ulang menjadi 1-based dan p1 JUMP +1 sebelum dikirim (`configurator/js/waypointCollection.js:171-176`).
- 4556: unggah semua WP ke RAM FC.
- 4557: konfigurasi autoland fixed-wing, tidak relevan untuk multirotor.
- 4560-4563: jika "Save Eeprom": kirim `MSP_WP_MISSION_SAVE` dengan payload `[0]`. Log "tersimpan" ditulis sebelum jawaban FC datang (4562).
- Sesudah itu `setMissionIndex` menulis `nav_wp_multi_mission_index` dan `MSP_EEPROM_WRITE` (`configurator/tabs/mission_control.js:4582-4589`), jadi EEPROM ditulis dua kali.

Unduh dari FC (`MSP_WP_GETINFO` lalu `MSP_WP` nomor 1 … n):

```js
// configurator/js/msp/MSPHelper.js:3207-3221
    self.loadWaypoints = function (callback) {
        FC.MISSION_PLANNER.reinit();
        let waypointId = 0;
        let startTime = new Date().getTime();
        MSP.send_message(MSPCodes.MSP_WP_GETINFO, false, false, loadWaypoint);

        function loadWaypoint() {
            waypointId++;
            if (waypointId < FC.MISSION_PLANNER.getCountBusyPoints()) {
                MSP.send_message(MSPCodes.MSP_WP, [waypointId], false, loadWaypoint);
            } else {
                MSP.send_message(MSPCodes.MSP_WP, [waypointId], false, callback);
            }
        };
    };
```

Unduh dari EEPROM menambahkan `MSP_WP_MISSION_LOAD [0]` di depan rantai (`configurator/tabs/mission_control.js:4504-4508`).

Encoder MSPv2 Configurator:

```js
// configurator/js/msp.js:442-462
            case this.constants.PROTOCOL_V2:
                length = payloadLength + 9;
                buffer = new ArrayBuffer(length);
                view = new Uint8Array(buffer);
                view[0] = this.symbols.BEGIN;
                view[1] = this.symbols.PROTO_V2;
                view[2] = this.symbols.TO_MWC;
                view[3] = 0; // flag: reserved, set to 0
                view[4] = code & 0xFF;  // code lower byte
                view[5] = (code & 0xFF00) >> 8; // code upper byte
                view[6] = payloadLength & 0xFF; // payloadLength lower byte
                view[7] = (payloadLength & 0xFF00) >> 8; // payloadLength upper byte
                for (let ii = 0; ii < payloadLength; ii++) {
                    view[8+ii] = data[ii];
                }
                checksum = 0;
                for (let ii = 3; ii < length-1; ii++) {
                    checksum = this._crc8_dvb_s2(checksum, view[ii]);
                }
                view[length-1] = checksum;
                break;
```

- 449: flag 0.
- 450-453: cmd dan size LE.
- 457-460: CRC mulai dari offset 3 (flag) sampai sebelum byte terakhir.

### Contoh hex lengkap

Misi dua langkah di sekitar Jakarta, keduanya ketinggian relatif 50 m:

1. WP 1, WAYPOINT, lat −6,2000000°, lon 106,8166667°, alt 5000 cm, p1 = 0 (pakai `nav_auto_speed`), p2 = 0, p3 = 0 (relatif), flag 0.
2. WP 2, POSHOLD_TIME, lat −6,2001000°, lon 106,8167667°, alt 5000 cm, **p1 = 10 s hold**, **p2 = 300 cm/s**, p3 = 0, **flag 0xA5** (terakhir).

Nilai int32: −62 000 000 = 0xFC4DF480 → LE `80 F4 4D FC`; 1 068 166 667 = 0x3FAAEE0B → LE `0B EE AA 3F`; 5000 = 0x00001388 → LE `88 13 00 00`.

**Frame 1: `MSP_SET_WP` WP 1 (WAYPOINT), 30 byte:**

```
24 58 3C 00 D1 00 15 00 01 01 80 F4 4D FC 0B EE AA 3F 88 13 00 00 00 00 00 00 00 00 00 E6
```

| Byte | Arti |
|---|---|
| `24 58 3C` | `$X<` |
| `00` | flag |
| `D1 00` | cmd 209 (`MSP_SET_WP`) |
| `15 00` | size 21 |
| `01` | wp_no 1 |
| `01` | action 1 (WAYPOINT) |
| `80 F4 4D FC` | lat −62 000 000 |
| `0B EE AA 3F` | lon 1 068 166 667 |
| `88 13 00 00` | alt 5000 cm |
| `00 00` | p1 0 |
| `00 00` | p2 0 |
| `00 00` | p3 0 |
| `00` | flag 0 |
| `E6` | CRC-8/DVB-S2 atas `00 D1 00 15 00 01 … 00` |

**Frame 2: `MSP_SET_WP` WP 2 (POSHOLD_TIME), 30 byte:**

```
24 58 3C 00 D1 00 15 00 02 03 98 F0 4D FC F3 F1 AA 3F 88 13 00 00 0A 00 2C 01 00 00 A5 61
```

| Byte | Arti |
|---|---|
| `02` | wp_no 2 |
| `03` | action 3 (POSHOLD_TIME) |
| `98 F0 4D FC` | lat −62 001 000 |
| `F3 F1 AA 3F` | lon 1 068 167 667 |
| `88 13 00 00` | alt 5000 cm |
| `0A 00` | p1 = 10 s |
| `2C 01` | p2 = 300 cm/s |
| `00 00` | p3 0 |
| `A5` | flag WP terakhir |
| `61` | CRC |

Jawaban FC untuk tiap `MSP_SET_WP` (ACK, payload kosong): `24 58 3E 00 D1 00 00 00 77`. Jawaban untuk ukuran payload salah: `24 58 21 00 D1 00 00 00 77` (CRC sama, karena `$X` dan arah tidak ikut di-CRC).

Frame lain yang dipakai klien:

| Permintaan | Frame |
|---|---|
| `MSP_WP_GETINFO` | `24 58 3C 00 14 00 00 00 6F` |
| `MSP_WP` nomor 2 | `24 58 3C 00 76 00 01 00 02 34` |
| `MSP_WP_MISSION_SAVE` `[0]` | `24 58 3C 00 13 00 01 00 00 6F` |
| `MSP_NAV_STATUS` | `24 58 3C 00 79 00 00 00 F2` |
| `MSP2_INAV_SET_WP_INDEX` indeks 1 | `24 58 3C 00 21 22 01 00 01 F0` |

Jawaban `MSP_WP` nomor 2 sesudah unggahan di atas: `24 58 3E 00 76 00 15 00 02 03 98 F0 4D FC F3 F1 AA 3F 88 13 00 00 0A 00 2C 01 00 00 A5 F5`.

Semua CRC di atas dihitung penulis dengan skrip Python yang mengimplementasikan rumus `src/main/common/crc.c:58-69` dan lolos uji `"123456789"` → 0xBC. Klien sebaiknya mengulang contoh ini sebagai *unit test*.

Hasil misi contoh: quad terbang ke WP 1 pada 500 cm/s, langsung berbelok (melambat cos² sampai hidung menghadap 135°), terbang 15,7 m ke WP 2 pada 300 cm/s (≈ 5,2 s plus percepatan dan perlambatan), hold 10 s, lalu karena WP 2 adalah WP terakhir dan bukan RTH/LAND, masuk FINISHED dan **tetap hold di WP 2** tanpa batas.

### Urutan unggah yang aman untuk klien

Dari aturan `setWaypoint` dan handler MSP di atas:

1. Pastikan mode WP tidak aktif (`MSP2_INAV_STATUS` box NAV WP mati), atau unggahan diabaikan.
2. Kirim `MSP_SET_WP` nomor 1 … n **berurutan**, satu per satu, tunggu ACK (`$X>` cmd 209) tiap pesan. Timeout dan kirim ulang pesan yang sama jika tidak ada jawaban (CRC salah tidak dijawab). Mengirim ulang nomor yang sama sesudah diterima tidak merusak (nomor itu bukan lagi "berikutnya", jadi diabaikan), kecuali nomor 1, yang me-reset daftar.
3. WP terakhir (dan hanya itu, untuk satu misi) ber-flag `0xA5`.
4. Kirim `MSP_WP_GETINFO`. Lulus jika byte 2 = 1 dan byte 3 = n. Jika tidak, mulai lagi dari nomor 1.
5. Opsional: baca ulang `MSP_WP` 1 … n dan bandingkan byte per byte (JUMP p1 kembali 1-based).
6. Untuk menyimpan agar bertahan setelah mati listrik: disarm, kirim `MSP_WP_MISSION_SAVE [0]`, tunggu ACK (`$X!` = gagal). Ingat `nav_wp_load_on_boot` default OFF.

### Telemetri untuk UI selama misi

Pesan yang membawa indeks WP aktif dan keadaan navigasi adalah **`MSP_NAV_STATUS` (121)**:

```c
// src/main/fc/fc_msp.c:990-997
    case MSP_NAV_STATUS:
        sbufWriteU8(dst, NAV_Status.mode);
        sbufWriteU8(dst, NAV_Status.state);
        sbufWriteU8(dst, NAV_Status.activeWpAction);
        sbufWriteU8(dst, NAV_Status.activeWpNumber);
        sbufWriteU8(dst, NAV_Status.error);
        //sbufWriteU16(dst,  (int16_t)(target_bearing/100));
        sbufWriteU16(dst, getHeadingHoldTarget());
```

Isinya diisi setiap tick FSM:

```c
// src/main/navigation/navigation.c:2674-2708
    /* Update public system state information */
    NAV_Status.mode = MW_GPS_MODE_NONE;

    if (ARMING_FLAG(ARMED)) {
        navigationFSMStateFlags_t navStateFlags = navGetStateFlags(posControl.navState);

        if (navStateFlags & NAV_AUTO_RTH) {
            NAV_Status.mode = MW_GPS_MODE_RTH;
        }
        else if (navStateFlags & NAV_AUTO_WP) {
            NAV_Status.mode = MW_GPS_MODE_NAV;
        }
        else if (navStateFlags & NAV_CTL_EMERG) {
            NAV_Status.mode = MW_GPS_MODE_EMERG;
        }
        else if (navStateFlags & NAV_CTL_POS) {
            NAV_Status.mode = MW_GPS_MODE_HOLD;
        }
    }

    NAV_Status.state = navFSM[posControl.navState].mwState;
    NAV_Status.error = navFSM[posControl.navState].mwError;

    NAV_Status.flags = 0;
    if (posControl.flags.isAdjustingPosition)   NAV_Status.flags |= MW_NAV_FLAG_ADJUSTING_POSITION;
    if (posControl.flags.isAdjustingAltitude)   NAV_Status.flags |= MW_NAV_FLAG_ADJUSTING_ALTITUDE;

    NAV_Status.activeWpIndex = posControl.activeWaypointIndex - posControl.startWpIndex;
    NAV_Status.activeWpNumber = NAV_Status.activeWpIndex + 1;

    NAV_Status.activeWpAction = 0;
    if ((posControl.activeWaypointIndex >= 0) && (posControl.activeWaypointIndex < NAV_MAX_WAYPOINTS)) {
        NAV_Status.activeWpAction = posControl.waypointList[posControl.activeWaypointIndex].action;
    }
}
```

Tata letak 7 byte jawaban:

| Offset | Tipe | Field | Arti |
|---|---|---|---|
| 0 | uint8 | `mode` | 0 NONE, 1 HOLD, 2 RTH, 3 NAV (misi WP), 15 EMERG (`src/main/navigation/navigation.h:604-610`). Selalu 0 saat disarm (2677). |
| 1 | uint8 | `state` | `MW_NAV_STATE_*` dari tabel FSM (`src/main/navigation/navigation.h:612-629`): 5 WP_ENROUTE, 6 PROCESS_NEXT, 4 HOLD_TIMED, 9 LAND_IN_PROGRESS, dst. |
| 2 | uint8 | `activeWpAction` | Kode aksi WP aktif (1-8), 0 jika tidak ada. |
| 3 | uint8 | `activeWpNumber` | Nomor WP aktif, **1-based, relatif terhadap awal misi** (2701-2702). Menghitung langkah non-geo juga. |
| 4 | uint8 | `error` | `MW_NAV_ERROR_*` (`src/main/navigation/navigation.h:631-644`): 0 NONE, 4 FINISH (misi selesai), 11 LANDING. |
| 5 | int16 LE | heading target | Target *heading hold*, derajat (`src/main/flight/pid.c:980-982`). |

Cara membaca keadaan misi untuk UI:

| UI menampilkan | Kondisi pada `MSP_NAV_STATUS` |
|---|---|
| Terbang ke WP k | mode = 3, state = 5, error = 0, number = k |
| Hold di WP k (POSHOLD_TIME) | mode = 3, state = 4, number = k |
| Mendarat di WP k (LAND) | mode = 3, state = 9, error = 11 |
| Misi selesai, hold di WP terakhir | mode = 3, state = 5, **error = 4** |
| Misi berhenti / pilot ambil alih | mode ≠ 3 |

FINISHED dan IN_PROGRESS sama-sama melapor state = 5 (`src/main/navigation/navigation.c:798`, `src/main/navigation/navigation.c:905`); pembedanya hanya error = 4 (`src/main/navigation/navigation.c:906`). `activeWpNumber` tetap menyimpan nilai terakhir sesudah mode WP mati (indeks dipertahankan untuk RESUME), jadi selalu periksa `mode` dulu.

Pesan pelengkap: posisi dan kecepatan dari `MSP_RAW_GPS` (lat/lon 10⁻⁷°, alt m, kecepatan cm/s, arah decidegree, `src/main/fc/fc_msp.c:974-983`), jarak dan arah ke home dari `MSP_COMP_GPS` (`src/main/fc/fc_msp.c:985-989`), dan status armed + box aktif dari `MSP2_INAV_STATUS` (`src/main/fc/fc_msp.c:495-514`, bit box NAV WP menyala jika flight mode `NAV_WP_MODE` aktif, `src/main/fc/fc_msp_box.c:413`). Configurator `main-custom` tidak meminta `MSP_NAV_STATUS` sama sekali (kodenya tidak ada di `configurator/js/msp/MSPCodes.js`), jadi UI baru perlu menambahkannya sendiri. Laju polling 5-10 Hz sudah cukup: FSM berubah paling cepat per frame RC, dan WP berganti paling cepat beberapa kali per detik.

## Setting terkait

Semua default dari `src/main/fc/settings.yaml` 9.1.0. Daftar lengkap ada di [`docs/Settings.md` INAV](https://github.com/iNavFlight/inav/blob/9.1.0/docs/Settings.md).

| Setting CLI | Default | Satuan | Yang diubah di kode |
|---|---|---|---|
| `nav_wp_radius` | 100 | cm | Radius "tercapai" (`src/main/navigation/navigation.c:3067`). Default: `src/main/fc/settings.yaml:2595-2597`. |
| `nav_wp_enforce_altitude` | 0 (mati) | cm | Toleransi ketinggian yang wajib dicapai sebelum lanjut (`src/main/navigation/navigation.c:2085-2092`, `src/main/navigation/navigation.c:3072`). Default: `src/main/fc/settings.yaml:2601-2603`. |
| `nav_wp_max_safe_distance` | 100 | m | Jarak maksimum WP pertama saat arming, 0 = mati (`src/main/navigation/navigation.c:4791-4795`). Default: `src/main/fc/settings.yaml:2607-2609`. |
| `nav_wp_mission_restart` | RESUME | enum START/RESUME/SWITCH | Titik mulai sesudah misi terputus (`src/main/navigation/navigation.c:1947-1952`). Default: `src/main/fc/settings.yaml:2613-2615`. |
| `nav_wp_multi_mission_index` | 1 | indeks 1-9 | Misi yang dimuat dari EEPROM (`src/main/navigation/navigation.c:4158`). Default: `src/main/fc/settings.yaml:2618-2620`. |
| `nav_wp_load_on_boot` | OFF | bool | Muat misi dari EEPROM saat boot (`src/main/navigation/navigation.c:5119-5121`). Default: `src/main/fc/settings.yaml:2590-2592`. |
| `nav_auto_speed` | 500 | cm/s | Kecepatan leg jika p1/p2 < 50 cm/s (`src/main/navigation/navigation.c:4294`). Default: `src/main/fc/settings.yaml:2642-2644`. |
| `nav_max_auto_speed` | 1000 | cm/s | Batas atas kecepatan per WP (`src/main/navigation/navigation.c:4304-4308`). Default: `src/main/fc/settings.yaml:2654-2656`. |
| `nav_mc_wp_slowdown` | ON | bool | Perlambatan cos² saat heading belum lurus, dan tidak memaksa kecepatan penuh di WP tengah (`src/main/navigation/navigation_multicopter.c:474`, `src/main/navigation/navigation_multicopter.c:529`). Default: `src/main/fc/settings.yaml:2928-2930`. |
| `nav_mc_auto_climb_rate` | 500 | cm/s | Batas laju naik/turun antar WP ([07](07-navigasi-estimasi-posisi.md#kaskade-ketinggian-dengan-angka)). Default: `src/main/fc/settings.yaml:2842-2844`. |
| `nav_position_timeout` | 5 | s | Lama GPS boleh hilang sebelum pendaratan darurat, 0 = tidak pernah (`src/main/navigation/navigation.c:2785-2786`). Default: `src/main/fc/settings.yaml:2584-2586`. |
| `nav_extra_arming_safety` | ALLOW_BYPASS | enum | Tolak arming tanpa posisi sehat, bisa di-*bypass* yaw kanan (`src/main/navigation/navigation.c:4774-4783`). Default: `src/main/fc/settings.yaml:2574-2576`. |
| `nav_disarm_on_landing` | ON | bool | Disarm otomatis sesudah mendarat, termasuk WP LAND (`src/main/navigation/navigation.c:3560-3562`). Default: `src/main/fc/settings.yaml:2547-2549`. |
| `nav_land_maxalt_vspd` / `nav_land_minalt_vspd` | 200 / 50 | cm/s | Laju turun WP LAND di atas/bawah rampa (`src/main/navigation/navigation.c:1875-1885`). Default: `src/main/fc/settings.yaml:2672-2674`, `src/main/fc/settings.yaml:2666-2668`. |
| `nav_land_slowdown_maxalt` / `nav_land_slowdown_minalt` | 2000 / 500 | cm | Batas rampa laju turun (`src/main/navigation/navigation.c:1879-1882`). Default: `src/main/fc/settings.yaml:2684-2686`, `src/main/fc/settings.yaml:2678-2680`. |
| `inav_reset_altitude` | FIRST_ARM | enum | Kapan titik nol Z (acuan alt relatif) dikunci (`src/main/navigation/navigation_pos_estimator.c:135-141`). Default: `src/main/fc/settings.yaml:2431-2433`. |
| `failsafe_procedure` | LAND | enum | Prosedur failsafe RC, termasuk selama misi (`src/main/flight/failsafe.c:467-483`). Default: `src/main/fc/settings.yaml:885-887`. |
| `failsafe_delay` | 5 | ds (0,1 s) | Tunda sebelum failsafe tahap 2 (0,5 s). Default: `src/main/fc/settings.yaml:865-867`. |
| `failsafe_mission_delay` | 0 | s, −1 = tidak pernah | Tunda failsafe khusus selama misi (`src/main/flight/failsafe.c:343-351`). Default: `src/main/fc/settings.yaml:919-921`. |
| `nav_rth_allow_landing` | ALWAYS | enum | Apakah RTH (termasuk aksi WP RTH) mendarat di home. Default: `src/main/fc/settings.yaml:2743-2745`. |

## Yang dicek di firmware Anda

Untuk stabilitas tidak ada pemeriksaan baru di bab ini: misi hanya memindahkan target posisi, dan quad yang tidak bisa hold stabil (bab 07) juga tidak akan bisa menerbangkan misi. Bagian ini adalah daftar **minimum yang Anda butuhkan jika membangun logika misi sendiri** di ESP32, diturunkan dari FSM INAV. Semua angka lulus/gagal adalah rekomendasi penulis kecuali yang ditandai dengan rujukan kode INAV.

### 1. Model data

- [ ] Simpan WP sebagai lat/lon int32 10⁻⁷°, alt int32 cm, p1-p3 int16 **bertanda**, action/flag uint8, sama dengan INAV (`src/main/navigation/navigation.h:549-556`), supaya bisa memakai Configurator/UI yang sama lewat MSP. *Uji*: kirim JUMP p2 = −1, baca balik, harus −1 (bukan 65535).
- [ ] Ubah lat/lon ke cm lokal sekali saat WP diaktifkan, dengan cos(lat₀) dihitung sekali (`src/main/navigation/navigation_geo.c:115`, `src/main/navigation/navigation_geo.c:125-126`). *Uji*: dua titik berselisih 1000 LSB lat dan 1000 LSB lon di lat −6,2° harus menghasilkan (−1113,2, +1106,7) cm, jarak 1569,7 cm ± 1 cm.
- [ ] Mode ketinggian dari bit 0 p3: relatif terhadap ketinggian saat arming pertama, atau absolut AMSL. *Uji*: misi relatif 50 m, arming di dataran 300 m dpl → quad naik ke 350 m dpl, bukan ke 50 m dpl.

### 2. FSM minimum

Tujuh keadaan cukup untuk "bergerak" dan "diam di titik itu":

| Keadaan | Masuk | Kerja tiap tick | Keluar |
|---|---|---|---|
| INIT | Mode misi dinyalakan | Validasi misi, pilih indeks awal | Valid → PRE; tidak valid → keluar (RTH atau hold) |
| PRE | Indeks baru | Non-geo: ubah heading/indeks, ulangi. Geo: simpan target, jarak awal D, ketinggian awal z₀, arah lintasan β₀ | → ENROUTE |
| ENROUTE | | Target XY = WP, Z = profil linier, heading = arah ke WP | Tercapai → ARRIVED |
| ARRIVED | | | WAYPOINT → NEXT; HOLD → HOLD; LAND → LAND |
| HOLD | | Target = WP, heading beku, hitung waktu | Waktu habis → NEXT |
| NEXT | | | Terakhir → DONE; selain itu indeks++ → PRE |
| DONE | | Hold di WP terakhir **tanpa batas** | Hanya pilot/failsafe/GPS hilang |

- [ ] **Laju tick FSM ≥ 10 Hz** dan terpisah dari loop posisi. *Pembanding INAV*: maju per frame RC dengan minimum 10 Hz (`src/main/rx/rx.c:465`), dan keadaan aktif diproses ulang setiap ≥ 10 ms (`src/main/navigation/navigation.c:2653-2656`). Ukur: log `t_ms` setiap kali FSM dievaluasi selama 60 s, hitung selisih maksimum. Lulus: < 100 ms.
- [ ] Rantai transisi dalam satu tick (REACHED → NEXT → PRE → ENROUTE tanpa menunggu tick berikutnya), atau setidaknya pastikan tidak ada tick di mana target posisi kosong/nol. *Uji*: log target XY tiap tick di pergantian WP. Gagal jika ada satu baris target = (0, 0).

### 3. Keputusan "tercapai"

- [ ] Radius 2D: d ≤ 100 cm (*pembanding INAV* `nav_wp_radius`, `src/main/fc/settings.yaml:2595-2597`). Dengan GPS biasa (CEP ≈ 150-250 cm), radius < 100 cm bisa tidak pernah terpenuhi saat angin. Rekomendasi penulis: 100-300 cm.
- [ ] Syarat **terlewat**: |arah_ke_WP − β₀| > 100° (`src/main/navigation/navigation.c:3051`, `src/main/navigation/navigation.c:3063-3065`). Tanpa ini, quad yang meleset 1,5 m ke samping akan berputar mengelilingi WP. *Uji* (di simulasi atau lapangan): geser target 3 m ke samping lintasan sesaat sebelum tiba. Lulus: WP tetap dianggap tercapai saat quad melewatinya, tanpa putaran balik.
- [ ] Ketinggian tidak ikut syarat, kecuali Anda sengaja memakai toleransi (INAV default 0). Jika dipakai, tahan posisi XY sambil menunggu ketinggian, jangan lanjut ke leg berikutnya.

### 4. Hold di titik ("diam di titik itu")

- [ ] Target hold = **koordinat WP**, bukan posisi saat "tercapai" (INAV: target tetap titik WP, `src/main/navigation/navigation.c:2041-2042`). *Uji*: hold 30 s, log `est_n, est_e`. Lulus (rekomendasi penulis): rata-rata posisi dalam 100 cm dari WP, bukan dalam 100 cm dari titik masuk radius.
- [ ] Hitung waktu hold sejak tercapai, dalam ms, dengan p1 detik (`src/main/navigation/navigation.c:2141`). *Uji*: p1 = 10 → durasi hold di log 10,0-10,1 s.
- [ ] Bekukan heading saat hold. Rekomendasi penulis: juga bekukan target heading saat jarak < 2 × radius, karena arah ke WP berputar cepat di dekat titik (18° untuk simpangan 50 cm di 150 cm, [Matematika](#kecepatan-dan-perlambatan-saat-berbelok)).
- [ ] WP terakhir tanpa RTH/LAND → DONE, hold tanpa batas (`src/main/navigation/navigation.c:2181-2194`). Jangan disarm, jangan kembali ke ANGLE.

### 5. Kecepatan, ketinggian, heading

- [ ] Kecepatan per WP dari p1 (p2 untuk hold), abaikan < 50 cm/s, potong di batas maksimum (`src/main/navigation/navigation.c:4294-4308`). Default yang aman untuk quad pertama (rekomendasi penulis): 300-500 cm/s.
- [ ] Profil ketinggian linier terhadap jarak, tiba di alt WP pada 10 % jarak tersisa (`src/main/navigation/navigation.c:2044-2046`), dan laju naik dibatasi (INAV 500 cm/s). *Uji*: leg 100 m, 20 → 50 m, 500 cm/s: log `z_target` harus naik ≈ 167 cm/s, bukan melompat.
- [ ] Perlambatan saat berbelok: kalikan kecepatan dengan max(cos²(error heading), 0,05) (`src/main/navigation/navigation_multicopter.c:475-478`). Tanpa ini, quad dengan yaw lambat akan terbang menyamping ke leg baru. *Uji*: misi L 90°, log kecepatan dan yaw. Lulus: kecepatan turun < 50 cm/s di belokan dan naik lagi sesudah error yaw < 30°.

### 6. Keselamatan

- [ ] Tolak aktivasi misi tanpa posisi dan kecepatan terpercaya, heading valid, dan home tersimpan (`src/main/navigation/navigation.c:4652`). Angka yang bisa diukur di ESP32 (rekomendasi penulis, karena INAV memakai EPH estimator, bukan angka GPS mentah): ≥ 8 satelit, hAcc < 250 cm, home tersimpan.
- [ ] Tolak arming jika WP pertama > 100 m dari quad (`src/main/navigation/navigation.c:4791-4795`). Ini menangkap misi yang dibuat di lokasi lain.
- [ ] Saklar misi harus OFF saat arming (`src/main/navigation/navigation.c:4786-4788`), dan setelah misi terputus, saklar harus OFF-ON untuk melanjutkan (`src/main/navigation/navigation.c:4617-4624`).
- [ ] GPS hilang selama misi: tunggu paling lama 5 s, lalu mendarat di tempat (`src/main/fc/settings.yaml:2584-2586`). *Uji*: cabut antena GPS saat hold (ketinggian rendah, siap ambil alih). Lulus: mulai turun dalam 5-6 s.
- [ ] Tentukan perilaku RC hilang selama misi secara eksplisit (INAV default: mendarat di tempat sesudah 0,5 s, `src/main/fc/settings.yaml:865-867`, `src/main/fc/settings.yaml:885-887`; `failsafe_mission_delay` mengubahnya).

### 7. Protokol (jika ESP32 Anda bicara MSP ke UI)

- [ ] Terima `MSP_SET_WP` hanya jika payload tepat 21 byte, hanya berurutan dari nomor 1, dan hanya saat misi tidak berjalan (`src/main/fc/fc_msp.c:3083`, `src/main/navigation/navigation.c:3983-3992`). Lebih baik dari INAV: jawab **error** (`$X!`) jika WP ditolak, jangan ACK diam-diam.
- [ ] CRC-8/DVB-S2 lulus uji `"123456789"` → 0xBC, dan kedua frame `MSP_SET_WP` contoh di [Bedah kode](#contoh-hex-lengkap) menghasilkan CRC `E6` dan `61`.
- [ ] `MSP_WP_GETINFO` jujur: byte 2 valid hanya jika WP terakhir ber-flag `0xA5`, byte 3 = jumlah WP.
- [ ] `MSP_NAV_STATUS` 7 byte dengan susunan INAV, supaya UI yang sama bisa membaca FC INAV dan FC ESP32 Anda. *Uji*: selama misi dua WP, polling 5 Hz harus menunjukkan number 1 → 2, state 5 → 4 (hold) → 5 dengan error 4 (selesai).
- [ ] Simpan misi ke flash hanya saat disarm, dan muat otomatis saat boot jika Anda ingin misi bertahan (INAV default tidak memuat otomatis).
