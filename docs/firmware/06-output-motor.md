# 06 - Output motor: dari `motor[]` ke pin ESC (PWM, OneShot, Multishot, DShot, timer, DMA, dan latensi)

Bab ini membedah langkah terakhir loop kontrol INAV 9.1.0: bagaimana angka `motor[i]` hasil mixer (dalam µs PWM) berubah menjadi sinyal listrik di pin motor, kapan sinyal itu benar-benar keluar, dan berapa lama ESC menunggu sebelum motor mendapat perintah baru. Bagian ini sering dianggap "cuma kirim PWM", padahal **protokol dan laju update ESC menambah delay murni ke dalam loop umpan balik**. Delay itu memakan *phase margin* yang sama dengan filter ([02-filter.md](02-filter.md#delay-fase-rantai-default-dengan-angka)). Firmware ESP32 yang mengirim PWM servo 50 Hz ke ESC bisa tidak stabil walaupun PID dan filternya benar. Bab ini menunjukkan angkanya.

Posisi bab ini di dalam satu iterasi ada di [urutan kanonik bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi), langkah 12 (tulis motor, di akhir task PID) dan langkah 13 (kirim frame DShot, di *realtime callback* scheduler). Urutan itu tidak diulang di sini. Bagaimana `motor[i]` dihitung, termasuk skala ulang ke rentang DShot 48-2047 di `writeMotors()`, ada di [05-mixer.md](05-mixer.md#konversi-ke-dshot). Bab ini mulai dari nilai yang sudah diskalakan itu.

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69), kecuali path yang diawali `configurator/`, yang relatif terhadap root repo ini. Hanya jalur multirotor (quad X) yang dibahas. Contoh register timer dan DMA memakai STM32F4 (driver *stdperiph*, `cmake/stm32f4.cmake:48`). F7/H7 memakai `timer_impl_hal.c` dengan logika yang sama, dan tidak dibedah. Keluaran servo (pesawat) hanya disebut sekilas.

## Konsep

### Istilah yang dipakai

- **ESC** (*Electronic Speed Controller*): papan yang menerima perintah throttle dari flight controller dan mengatur arus tiga fase ke motor *brushless*. Firmware ESC (BLHeli_S, BLHeli_32, AM32, dll.) terpisah dari INAV.
- **Protokol motor**: cara perintah throttle dikodekan di kabel sinyal. INAV 9.1.0 mengenal STANDARD, ONESHOT125, MULTISHOT, BRUSHED, DSHOT150, DSHOT300, dan DSHOT600 (`src/main/fc/settings.yaml:29-30`).
- **Protokol analog**: nilai throttle dikodekan sebagai **lebar pulsa**. STANDARD (pulsa 1000-2000 µs), ONESHOT125 (125-250 µs), dan MULTISHOT (5-25 µs). ESC mengukur lebar pulsa dengan timer-nya sendiri.
- **DShot** (*Digital Shot*): protokol digital. Setiap frame berisi 16 bit: 11 bit nilai throttle, 1 bit permintaan telemetri, dan 4 bit *checksum* (CRC). Angka di belakang nama (150/300/600) adalah laju bit dalam kbit/s.
- **Timer**: periferal mikrokontroler yang menghitung naik pada frekuensi tetap. **ARR** (*auto-reload register*) menentukan periode. **CCR** (*capture/compare register*) menentukan kapan keluaran berubah dari tinggi ke rendah dalam satu periode, jadi CCR = lebar pulsa dalam tick. **Prescaler** membagi clock dasar timer.
- **Preload**: CCR yang ditulis CPU tidak langsung dipakai, tetapi disalin ke register aktif pada awal periode berikutnya. Ini mencegah pulsa terpotong, tetapi menambah tunggu sampai awal periode berikutnya.
- **DMA** (*Direct Memory Access*): periferal yang menyalin data dari RAM ke register tanpa CPU. DShot memakai DMA untuk mengisi CCR bit demi bit.
- **Laju update ESC**: berapa kali per detik ESC menerima perintah baru (Hz). Berbeda dari laju loop PID.
- **Latensi keluaran**: waktu dari saat firmware menulis nilai motor sampai ESC selesai menerima nilai itu.
- **ZOH** (*zero-order hold*): nilai ditahan konstan sampai nilai berikutnya datang. Sistem yang mengirim sampel tiap T detik lalu menahannya menambah delay rata-rata T/2.
- **eRPM** (*electrical RPM*): putaran medan listrik motor, sama dengan RPM mekanik × jumlah pasangan kutub.
- **Konstanta waktu motor** (τ_m): waktu yang dibutuhkan putaran motor+baling-baling untuk mencapai ≈ 63% dari perubahan yang diminta.

### Jalur dari `motor[]` ke pin

```mermaid
flowchart LR
    A["mixTable()<br/>motor[i] µs 1000-2000"] --> B["writeMotors()<br/>mixer.c:369"]
    B -->|"analog: nilai µs apa adanya"| C["pwmWriteStandard()<br/>tulis CCR"]
    B -->|"DShot: skala ke 0 / 48-2047"| D["pwmWriteDigital()<br/>simpan nilai"]
    C --> E["timer bebas-jalan<br/>pulsa tiap periode"]
    D --> F["scheduler realtime callback<br/>pwmCompleteMotorUpdate()"]
    F -->|"gerbang laju lewat"| G["prepareDshotPacket()<br/>+ buffer DMA"]
    G --> H["DMA mengisi CCR<br/>16 bit per frame"]
    E --> ESC["ESC"]
    H --> ESC
```

Dua jalur ini berbeda secara mendasar:

- **Analog**: CPU menulis CCR langsung di dalam task PID (`src/main/drivers/pwm_output.c:207-212`). Timer berjalan sendiri dengan periode tetap dan mengeluarkan satu pulsa per periode. Nilai baru dipakai pada awal periode berikutnya karena preload (`src/main/drivers/timer_impl_stdperiph.c:228`).
- **DShot**: task PID hanya **menyimpan** nilai (`src/main/drivers/pwm_output.c:424-429`). Pengiriman terjadi di luar task PID, di *realtime callback* scheduler, dan dibatasi oleh gerbang waktu sendiri (`src/main/drivers/pwm_output.c:530-533`).

### Protokol default 9.1.0: ONESHOT125, bukan DShot

Default `motor_pwm_protocol` adalah **ONESHOT125** (`src/main/fc/settings.yaml:851`). Configurator biasanya dipakai untuk menggantinya ke DShot, tetapi nilai bawaan firmware adalah OneShot125. Laju update tiap protokol **ditetapkan di kode**, tidak bisa diatur (`src/main/drivers/pwm_output.c:625-650`):

| Protokol | Jenis | Laju update ESC | Bentuk sinyal |
|---|---|---|---|
| STANDARD | analog | 400 Hz tetap | pulsa 1000-2000 µs |
| ONESHOT125 (default) | analog | 1000 Hz tetap | pulsa 125-250 µs |
| MULTISHOT | analog | 2000 Hz tetap | pulsa 5-25 µs |
| BRUSHED | analog (motor sikat) | `motor_pwm_rate`, default 16000 Hz | duty cycle 0-100% |
| DSHOT150 | digital | paling cepat 4000 Hz | frame 16 bit, 150 kbit/s |
| DSHOT300 | digital | paling cepat 8000 Hz | frame 16 bit, 300 kbit/s |
| DSHOT600 | digital | paling cepat 16000 Hz | frame 16 bit, 600 kbit/s |

Tiga hal di 9.1.0 berbeda dari yang sering diasumsikan:

- **PWM standar di INAV 400 Hz, bukan 490 Hz.** Brief tugas menyebut 490 Hz. Kode 9.1.0 mengembalikan 400 untuk `PWM_TYPE_STANDARD` (`src/main/drivers/pwm_output.c:630-631`), dan tidak ada setting untuk mengubahnya.
- **`motor_pwm_rate` hanya berlaku untuk motor brushed.** Deskripsinya sendiri berkata begitu (`src/main/fc/settings.yaml:844`), dan kodenya hanya membacanya di cabang `PWM_TYPE_BRUSHED` (`src/main/drivers/pwm_output.c:627-628`). Default 16000 Hz (`src/main/fc/settings.yaml:845`) tidak berpengaruh pada quad brushless.
- **Deskripsi `motor_pwm_protocol` menyebut ONESHOT42 dan DSHOT1200** (`src/main/fc/settings.yaml:850`), tetapi tabel nilai yang sah hanya tujuh protokol di atas (`src/main/fc/settings.yaml:29-30`). Dua nama itu tidak ada di 9.1.0.

### Analog vs digital: apa yang sebenarnya dibawa sinyal

Pada protokol analog, **informasinya adalah waktu**. ESC mengukur berapa lama pin tinggi. Konsekuensinya:

- ESC baru tahu nilainya **setelah sisi turun pulsa**. Pulsa STANDARD 1500 µs berarti ESC menunggu 1,5 ms hanya untuk membaca satu angka.
- Clock FC dan clock ESC tidak sama persis, jadi 1500 µs di FC bisa terbaca 1490 atau 1510 di ESC. Karena itu ESC analog perlu **kalibrasi endpoint**: ESC diajari bahwa 1000 µs = nol dan 2000 µs = penuh. Di INAV endpoint itu adalah `min_command` 1000 µs (`src/main/fc/settings.yaml:839`) dan `MAX_THROTTLE` 2000 µs (`src/main/flight/mixer.c:60`). Untuk OneShot125 keduanya dibagi delapan: 125 µs dan 250 µs (diturunkan di [Matematika](#skala-analog-dari-µs-ke-tick-timer)).
- Gangguan listrik di kabel menggeser sisi turun pulsa dan langsung menjadi kesalahan throttle, tanpa ada yang mendeteksinya.

Pada DShot, **informasinya adalah bit**. Setiap bit punya periode tetap. Bit 1 tinggi lebih lama daripada bit 0. ESC hanya perlu membedakan "pendek" dan "panjang", jadi:

- Tidak perlu kalibrasi. Nilai 48 selalu berarti throttle minimum dan 2047 selalu penuh (`src/main/flight/mixer.h:32-33`).
- Frame yang rusak ditolak oleh CRC 4 bit, sehingga ESC memakai nilai sebelumnya, bukan nilai yang salah.
- Waktu kirim tidak bergantung pada nilai throttle. Frame DShot300 selalu 53,3 µs, baik untuk throttle 10% maupun 100%.

### Kapan menulis, kapan mengirim: keluaran tidak sinkron dengan loop PID

Ini jawaban langsung untuk pertanyaan "apakah tulis motor sinkron dengan loop PID?":

- **Penulisan nilai sinkron**: `writeMotors()` dipanggil sekali di setiap iterasi task PID, sesudah `mixTable()` ([00, langkah 12](00-gambaran-besar.md#urutan-kanonik-satu-iterasi)). Pada default `looptime` 500 µs, itu 2000 kali per detik.
- **Pengiriman ke ESC tidak sinkron.**
  - *Analog*: timer berjalan bebas dengan periodenya sendiri (1000 µs untuk OneShot125). Fasenya tidak dikunci ke loop PID. CCR yang ditulis CPU baru dipakai di awal periode timer berikutnya, yang bisa jatuh kapan saja antara 0 dan 1 periode setelah penulisan. Karena loop PID (2000 Hz) lebih cepat daripada OneShot125 (1000 Hz), kira-kira setiap nilai kedua ditimpa sebelum sempat keluar.
  - *DShot*: frame dikirim oleh `pwmCompleteMotorUpdate()`, yang dipanggil scheduler setiap kali tidak ada task yang perlu jalan, dan sesudah setiap kali task GYRO atau PID jalan (`src/main/scheduler/scheduler.c:314-317`). Task realtime hanya dipilih jika sudah lewat jadwal, dan pemilihan itu selalu menyalakan `forcedRealTimeTask` (`src/main/scheduler/scheduler.c:258-265`). Fungsi itu hanya mengirim jika sudah lewat lebih dari `1000000 / laju` µs sejak frame terakhir (`src/main/drivers/pwm_output.c:530-533`). Jadi frame keluar dengan laju DShot sendiri (≤ 8000 Hz untuk DSHOT300) dan setiap nilai PID dikirim beberapa kali berturut-turut.

INAV tidak berusaha menyelaraskan frame dengan akhir task PID. Delay tambahannya kecil untuk DShot (puluhan µs, lihat [Matematika](#delay-tambahan-per-protokol)), jadi itu tidak masalah. Untuk PWM lambat, ketidaksinkronan ini yang membuat delay-nya besar.

### Bidirectional DShot: tidak ada di 9.1.0

*Bidirectional DShot* adalah varian di mana ESC membalas setiap frame dengan eRPM lewat kabel sinyal yang sama, dan eRPM itu dipakai filter RPM. Brief tugas meminta bagian ini. **INAV 9.1.0 tidak punya dekoder bidirectional DShot**: makro `USE_DSHOT_TELEMETRY` tidak pernah didefinisikan. Fakta ini sudah ditetapkan dan diperiksa di [02-filter.md](02-filter.md#filter-rpm). Yang ada di 9.1.0:

- **Bit telemetri** di setiap frame DShot. Jika bit ini 1, ESC diminta mengirim satu paket telemetri lewat **kabel serial terpisah** (port `FUNCTION_ESCSERIAL`, 115200 baud, frame 10 byte, `src/main/sensors/esc_sensor.c:55-57`). Driver ESC sensor meminta satu motor per giliran (`src/main/sensors/esc_sensor.c:252-259`) lewat `pwmRequestMotorTelemetry()` (`src/main/drivers/pwm_output.c:443-455`). Bit itu dikosongkan lagi sesudah satu frame (`src/main/drivers/pwm_output.c:564`).
- Satu paket 10 byte pada 115200 baud (10 bit per byte termasuk start/stop) butuh 100 / 115200 s ≈ 868 µs. Dengan empat motor bergiliran, setiap motor diperbarui paling cepat sekitar sekali per 3,5 ms, atau sekali per 50 ms jika ESC tidak menjawab (`src/main/sensors/esc_sensor.c:55`, `src/main/sensors/esc_sensor.c:262-266`).
- Sinyal ke ESC **tetap satu arah**: frame DShot tidak pernah dibalik, dan pin tidak pernah dijadikan input.

### Sisi ESC dan motor

*Bagian ini pengetahuan umum tentang ESC dan motor brushless, bukan kode INAV.*

**Konstanta waktu motor.** Perintah throttle tidak langsung menjadi dorongan. ESC menaikkan tegangan rata-rata ke motor, lalu motor+baling-baling harus berakselerasi melawan inersianya sendiri. Di sekitar titik kerja ω₀, torsi hambat baling-baling Q = k·ω² bisa dilinearkan: dQ/dω = 2k·ω₀. Persamaan geraknya menjadi J·dδω/dt = K·δu − 2k·ω₀·δω, sistem orde satu dengan

  τ_m = J / (2·k·ω₀)

dengan J inersia rotor+baling-baling (kg·m²), k konstanta torsi hambat (N·m·s²), dan ω₀ kecepatan sudut kerja (rad/s). Akibatnya:

- Baling-baling lebih besar/berat (J besar) → motor lebih lambat.
- Pada throttle rendah (ω₀ kecil) τ_m **lebih besar**. Itu sebabnya quad paling sulit dikendalikan saat turun dengan throttle rendah (*prop wash*).
- Untuk quad 3-7 inci, τ_m biasanya berorde 10-50 ms. Angka pastinya harus diukur dengan baling-baling terpasang di rig uji, karena tanpa baling-baling J dan k jauh lebih kecil.

Untuk τ_m = 25 ms, keterlambatan fase motor saja di 30 Hz adalah atan(2π·30·0,025) = atan(4,71) ≈ **78°**. Itu sudah jauh lebih besar daripada seluruh rantai filter gyro default (≈ 41°, [02-filter.md](02-filter.md#delay-fase-rantai-default-dengan-angka)). Motor adalah sumber delay terbesar di loop. Inilah alasan tiap milidetik tambahan dari protokol keluaran penting: margin fase yang tersisa sesudah motor sudah tipis.

**Kenapa protokol dan laju update penting untuk stabilitas.** Keluaran ke ESC adalah *sample-and-hold*: ESC memakai satu nilai sampai nilai berikutnya datang. Sistem *sample-and-hold* dengan periode T menambah delay rata-rata T/2, plus waktu yang dibutuhkan ESC untuk membaca satu nilai (lebar pulsa atau durasi frame). Delay murni τ menggeser fase −360·f·τ derajat di frekuensi f, tanpa mengubah penguatan. Loop berosilasi di frekuensi tempat total keterlambatan fase mencapai 180° selagi penguatan loop masih ≥ 1. Jadi delay keluaran langsung menurunkan frekuensi tertinggi di mana PID masih bisa bekerja tanpa berosilasi.

**Apa yang dilakukan ESC servo 50 Hz pada quad.** ESC mobil/pesawat lama dan library "servo" Arduino memakai pulsa 1000-2000 µs dengan periode 20 ms (50 Hz). Akibatnya pada quad (angka diturunkan di [Matematika](#delay-tambahan-per-protokol)):

1. **Delay rata-rata ≈ 11,5 ms**, terburuk ≈ 22 ms. Di 30 Hz itu ≈ 124° keterlambatan fase, lebih dari tiga kali seluruh rantai filter gyro INAV. Ditambah ≈ 78° motor, totalnya sudah melewati 180° sebelum filter apa pun dihitung. Loop laju yang di INAV bisa bekerja sampai puluhan Hz terpaksa diturunkan ke beberapa Hz.
2. **Nyquist 25 Hz.** Perintah hanya disampel 50 kali per detik. Koreksi apa pun di atas 25 Hz tidak bisa diwakili, dan noise D-term di atas 25 Hz terlipat (*alias*) menjadi gerakan frekuensi rendah.
3. **Tangga 20 ms.** Loop PID 2000 Hz menghitung 40 nilai baru per satu pulsa. 39 di antaranya dibuang. Motor melihat perintah berbentuk tangga dengan anak tangga 20 ms. Itu hampir sama dengan τ_m, sehingga setiap anak tangga adalah gangguan step yang sempat terlihat di sikap quad.
4. ESC yang memang dirancang untuk 50 Hz sering juga memfilter atau membatasi laju perubahan throttle di dalam firmware-nya, yang menambah delay lagi. Ini bergantung pada ESC dan harus dicek di datasheet-nya.

Satu rotor tunggal yang stabil dengan sinyal yang sama tidak membantah ini: stabil-tidaknya bergantung pada seberapa cepat loop yang harus ditutup. Loop sikap quad adalah sistem yang tidak stabil secara alami dan harus dikoreksi puluhan kali per detik. Itu membutuhkan bandwidth jauh lebih tinggi daripada mengatur kecepatan satu motor.

### Keluaran mati secara default: fitur `PWM_OUTPUT_ENABLE`

Pada konfigurasi bawaan firmware, pin motor **tidak** mengeluarkan sinyal. `pwmMotorConfig()` dipanggil dengan `enableOutput = feature(FEATURE_PWM_OUTPUT_ENABLE)` (`src/main/drivers/pwm_mapping.c:412`). Jika fitur itu mati, pin dijadikan GPIO open-drain dan ditarik rendah (`src/main/drivers/pwm_output.c:189-196`). Timer tetap dikonfigurasi, tetapi tidak terhubung ke pin. Fitur ini tidak ada di `DEFAULT_FEATURES` (`src/main/fc/config.c:80-81`, `src/main/target/common.h:47`). Fitur ini bit 28 (`src/main/fc/config.h:63`), dan **tidak ada yang menyalakannya otomatis**. `configurator/js/fc.js:643` hanya tabel nama fitur. Pengguna harus mencentang "Enable motor and servo output" di tab Outputs Configurator (`configurator/tabs/outputs.html:11`, label di `configurator/locale/en/messages.json:942-946`), atau mengetik `feature PWM_OUTPUT_ENABLE` di CLI (nama fitur di `src/main/fc/cli.c:167`) lalu `save`. Tab Setup hanya mencetak peringatan merah di log (`configurator/tabs/setup.js:71-73`). Ini pengaman agar servo dan ESC tidak menerima sinyal langsung setelah flashing.

Yang perlu diperhatikan: **arming tidak diblokir**. Init keluaran tetap dianggap berhasil, karena `src/main/fc/fc_init.c:324-329` hanya menandai `ARMING_DISABLED_PWM_OUTPUT_ERROR` jika init timer gagal, bukan jika pin dimatikan. Quad bisa di-arm, dan motornya diam saja. Sensor telemetri ESC juga menolak mulai jika fitur ini mati (`src/main/sensors/esc_sensor.c:211`).

## Matematika

### Satuan

| Besaran | Satuan | Sumber |
|---|---|---|
| `motor[i]` | µs PWM, rentang [1000, 2000], idle 1080 | [05-mixer.md](05-mixer.md#satuan) |
| Nilai DShot | langkah 0-2047; 0 = stop, 48-2047 = throttle | `src/main/flight/mixer.h:31-33` |
| CCR, ARR | tick timer | `src/main/drivers/pwm_output.c:296-312` |
| Clock timer DShot | Hz (3, 6, 12 MHz) | `src/main/drivers/pwm_output.c:52-54` |
| Interval update DShot | µs, bilangan bulat | `src/main/drivers/pwm_output.c:420` |

### Skala analog: dari µs ke tick timer

`motorConfigPwm()` (`src/main/drivers/pwm_output.c:296-312`) menerima dua parameter waktu: `sMin` (lebar pulsa untuk nilai 1000) dan `sLen` (tambahan lebar pulsa untuk 1000 langkah berikutnya), keduanya dalam detik. Dengan f_t frekuensi tick timer:

  pulseScale = sLen · f_t / 1000  (tick per µs-perintah)
  pulseOffset = sMin · f_t − 1000 · pulseScale  (tick)
  CCR = round(value · pulseScale + pulseOffset)

Substitusi `value` = 1000 memberi CCR = sMin · f_t, jadi lebar pulsa = sMin. `value` = 2000 memberi sMin + sLen. Rumusnya linear:

  lebar_pulsa(value) = sMin + sLen · (value − 1000) / 1000

| Protokol | sMin | sLen | 1000 µs → | 2000 µs → | 1 µs perintah = |
|---|---|---|---|---|---|
| STANDARD | 1 ms | 1 ms | 1000 µs | 2000 µs | 1 µs pulsa |
| ONESHOT125 | 125 µs | 125 µs | 125 µs | 250 µs | 0,125 µs pulsa |
| MULTISHOT | 5 µs | 20 µs | 5 µs | 25 µs | 0,02 µs pulsa |

(`src/main/drivers/pwm_output.c:660`, `src/main/drivers/pwm_output.c:664`, `src/main/drivers/pwm_output.c:676`.)

**Prescaler.** Timer STM32 16 bit, jadi periode dalam tick harus ≤ 65535. Kode memilih prescaler terkecil yang memenuhi itu: prescaler = ⌈(f_dasar / laju) / 65536⌉ (`src/main/drivers/pwm_output.c:299`), lalu f_t = f_dasar / prescaler dan periode = f_t / laju (`src/main/drivers/pwm_output.c:300-301`). Pada STM32F405 (SYSCLK 168 MHz, `src/main/target/system_stm32f4xx.c:47`), timer di bus APB1 (TIM2-TIM5) berjalan 84 MHz dan TIM1/TIM8 168 MHz (`src/main/drivers/timer_stm32f4xx.c:103-108`). Untuk timer 84 MHz:

| Protokol | Laju | Prescaler | f_t | Periode (tick) | Tick per 1 µs perintah | CCR di 1000 / 2000 |
|---|---|---|---|---|---|---|
| STANDARD | 400 Hz | 4 | 21 MHz | 52500 | 21 | 21000 / 42000 |
| ONESHOT125 | 1000 Hz | 2 | 42 MHz | 42000 | 5,25 | 5250 / 10500 |
| MULTISHOT | 2000 Hz | 1 | 84 MHz | 42000 | 1,68 | 420 / 2100 |

Pada ketiga protokol, satu langkah perintah (1 µs) ≥ 1,68 tick, jadi **timer tidak mengurangi resolusi**. Batas resolusi analog INAV adalah `motor[]` itu sendiri: bilangan bulat µs (`src/main/flight/mixer.c:63`), 1000 langkah dari 1000 ke 2000, 920 langkah dari idle 1080 ke 2000.

### DShot: bit timing dan durasi frame

Timer DShot dijalankan dengan clock 3, 6, atau 12 MHz (`src/main/drivers/pwm_output.c:52-54`) dan periode 20 tick (`DSHOT_MOTOR_BITLENGTH`, `src/main/drivers/pwm_output.c:59`). Satu periode timer = satu bit. Bit 0 tinggi selama 7 tick, bit 1 selama 14 tick (`src/main/drivers/pwm_output.c:57-58`). Buffer DMA 18 entri: 16 bit data + 2 entri nol sebagai jeda antar frame (`src/main/drivers/pwm_output.c:61`).

  t_bit = 20 / f_t,  t_tinggi(0) = 7 / f_t = 35% t_bit,  t_tinggi(1) = 14 / f_t = 70% t_bit
  t_frame = 16 · t_bit,  t_DMA = 18 · t_bit

| Protokol | f_t | t_bit | Tinggi bit 0 | Tinggi bit 1 | Frame 16 bit | Frame + jeda (18 bit) | Interval minimum | Bagian waktu terpakai |
|---|---|---|---|---|---|---|---|---|
| DSHOT150 | 3 MHz | 6,667 µs | 2,333 µs | 4,667 µs | 106,7 µs | 120,0 µs | 250 µs | 48% |
| DSHOT300 | 6 MHz | 3,333 µs | 1,167 µs | 2,333 µs | 53,3 µs | 60,0 µs | 125 µs | 48% |
| DSHOT600 | 12 MHz | 1,667 µs | 0,583 µs | 1,167 µs | 26,7 µs | 30,0 µs | 62 µs | 48% |

Interval minimum = 1000000 / laju update dalam aritmetika bilangan bulat (`src/main/drivers/pwm_output.c:420`): 1000000 / 16000 = 62,5 terpotong menjadi 62 µs. Gerbangnya memakai `<=` (`src/main/drivers/pwm_output.c:531`), jadi jarak antar frame paling sedikit interval + 1 µs, ditambah jeda sampai scheduler memanggil fungsi itu lagi. Di scope, laju DSHOT300 yang terukur akan sedikit di bawah 8000 Hz dan sedikit bergetar (*jitter*).

Rasio 35%/70% adalah pilihan INAV. Spesifikasi DShot yang umum beredar memakai sekitar 37,5%/75% (pengetahuan umum, bukan dari kode INAV). ESC membedakan dengan ambang di tengah, jadi keduanya bekerja. Saat mengukur dengan logic analyzer, pakai rasio INAV ini sebagai pembanding.

### Paket DShot: 11 bit + telemetri + CRC

`prepareDshotPacket()` (`src/main/drivers/pwm_output.c:397-414`) menyusun 16 bit, dikirim MSB dulu (`src/main/drivers/pwm_output.c:391`):

  d = (nilai << 1) | telemetri   (12 bit)
  crc = (d ⊕ (d >> 4) ⊕ (d >> 8)) & 0xF
  paket = (d << 4) | crc

Jadi bit 15-5 adalah nilai 11 bit (0-2047), bit 4 adalah permintaan telemetri, dan bit 3-0 adalah XOR tiga *nibble* dari d. CRC ini bentuk **tidak dibalik**. Bidirectional DShot (yang tidak ada di 9.1.0) memakai CRC yang dibalik, jadi ESC bisa membedakan keduanya.

Contoh, dihitung dengan rumus di atas:

| `motor[i]` | Nilai DShot ([05](05-mixer.md#konversi-ke-dshot)) | Telemetri | d (12 bit) | CRC | Paket hex | Bit di kabel (MSB dulu) |
|---|---|---|---|---|---|---|
| 1500 µs | 1047 | 0 | 0x82E | 0xE ⊕ 0x2 ⊕ 0x8 = 0x4 | 0x82E4 | 1000 0010 1110 0100 |
| 1080 µs (idle) | 207 | 0 | 0x19E | 0xE ⊕ 0x9 ⊕ 0x1 = 0x6 | 0x19E6 | 0001 1001 1110 0110 |
| disarmed | 0 | 0 | 0x000 | 0x0 | 0x0000 | 0000 0000 0000 0000 |

Baris terakhir penting: "motor stop" DShot **bukan** tidak ada sinyal. Itu 16 pulsa pendek (35%) yang terus dikirim. ESC yang tidak menerima frame sama sekali akan menganggap sinyal hilang.

Nilai 1-47 dicadangkan untuk perintah khusus (beeper, arah putar). INAV mengirimnya hanya lewat antrean perintah saat motor tidak berputar (`src/main/io/beeper.c:347-354`, `src/main/drivers/pwm_output.c:483-518`).

### Laju update vs loop 2 kHz: berapa kali satu nilai PID dikirim

Loop PID default menulis nilai baru tiap 500 µs. Jumlah pengiriman per nilai:

| Protokol | Periode keluaran | Nilai PID per pengiriman / pengiriman per nilai PID |
|---|---|---|
| Servo 50 Hz (bukan INAV) | 20000 µs | 40 nilai dihitung, 1 dikirim |
| STANDARD | 2500 µs | 5 nilai dihitung, 1 dikirim |
| ONESHOT125 | 1000 µs | 2 nilai dihitung, 1 dikirim |
| MULTISHOT | 500 µs | ≈ 1 : 1, tetapi fase bergeser pelan karena timer tidak dikunci ke loop |
| DSHOT150 | ≥ 251 µs | tiap nilai dikirim 1-2 kali |
| DSHOT300 | ≥ 126 µs | tiap nilai dikirim 3-4 kali |
| DSHOT600 | ≥ 63 µs | tiap nilai dikirim 7-8 kali |

Nilai yang ditimpa sebelum keluar (baris analog) adalah *decimation* tanpa filter anti-aliasing. Komponen perintah di atas setengah laju keluaran terlipat ke frekuensi rendah. Untuk OneShot125 batas itu 500 Hz, di atas hampir semua isi sinyal D-term sesudah LPF 110 Hz ([02-filter.md](02-filter.md)). Untuk servo 50 Hz batasnya 25 Hz, tepat di pita kontrol.

### Delay tambahan per protokol

Delay yang dihitung di sini adalah delay **di atas** delay ZOH loop PID sendiri (rata-rata 250 µs pada 2000 Hz, yang ada di semua kasus).

**Analog.** CCR yang ditulis pada waktu acak dipakai di awal periode timer berikutnya, lalu ESC baru tahu nilainya di sisi turun pulsa, lalu nilai itu ditahan selama satu periode T. Umur rata-rata nilai yang sedang dipakai ESC, dikurangi bagian yang sudah dihitung di ZOH PID:

  τ_rata ≈ T/2 + t_pulsa,  τ_terburuk ≈ T + t_pulsa

**DShot.** Sama, dengan T diganti interval frame I dan t_pulsa diganti durasi frame 16 bit:

  τ_rata ≈ I/2 + t_frame,  τ_terburuk ≈ I + t_frame

Model delay di atas adalah turunan bab ini dari perilaku kode (preload CCR, gerbang laju DShot), bukan rumus yang ada di INAV. Untuk DShot, suku I/2 cenderung pesimistis: callback berjalan tepat sesudah task PID, jadi jika gerbang sudah lewat, frame keluar segera dan tunggunya mendekati nol.

Keterlambatan fase di 30 Hz (frekuensi pembanding yang sama dengan bab 02): φ = 360 · 30 · τ = 10,8° per ms.

| Protokol | T atau I | t_pulsa / t_frame (tengah rentang) | τ rata-rata | τ terburuk (pulsa maksimum) | φ rata-rata di 30 Hz | Dalam periode loop 500 µs |
|---|---|---|---|---|---|---|
| Servo 50 Hz (bukan INAV) | 20000 µs | 1500 µs | 11500 µs | 22000 µs | 124° | 23 |
| STANDARD 400 Hz | 2500 µs | 1500 µs | 2750 µs | 4500 µs | 29,7° | 5,5 |
| ONESHOT125 1000 Hz | 1000 µs | 187,5 µs | 688 µs | 1250 µs | 7,4° | 1,4 |
| MULTISHOT 2000 Hz | 500 µs | 15 µs | 265 µs | 525 µs | 2,9° | 0,5 |
| DSHOT150 | 250 µs | 106,7 µs | 232 µs | 357 µs | 2,5° | 0,46 |
| DSHOT300 | 125 µs | 53,3 µs | 116 µs | 178 µs | 1,25° | 0,23 |
| DSHOT600 | 62 µs | 26,7 µs | 58 µs | 89 µs | 0,62° | 0,12 |

Untuk analog, lebar pulsa bergantung throttle. Kolom "tengah rentang" dan τ rata-rata memakai perintah 1500 µs. Kolom τ terburuk memakai periode penuh ditambah pulsa maksimum (2000 µs untuk STANDARD dan servo, 250 µs untuk ONESHOT125, 25 µs untuk MULTISHOT). Untuk DShot, durasi frame tidak bergantung throttle.

Angka DShot di atas mengasumsikan scheduler memanggil `pwmCompleteMotorUpdate()` cukup sering. Callback itu tidak dipanggil jika scheduler sedang menjalankan task non-realtime (`src/main/scheduler/scheduler.c:314`), jadi task lambat (misalnya OSD atau serial) bisa menunda satu frame. Untuk analog, jitter seperti itu tidak menambah delay karena timer mengeluarkan pulsa sendiri.

### Dibandingkan dengan anggaran fase bab 02

[Bab 02](02-filter.md#delay-fase-rantai-default-dengan-angka) menghitung, di 30 Hz, gyro → suku P ≈ −41° (3,8 ms) dan jalur D ≈ −66° (6,1 ms). Bab 02 sengaja tidak menghitung pengiriman ke ESC. Dengan tabel di atas:

| Rantai di 30 Hz | Filter jalur D (bab 02) | + keluaran | Total | Keluaran sebagai % dari filter |
|---|---|---|---|---|
| INAV default, ONESHOT125 | 66,1° | 7,4° | 73,5° | 11% |
| INAV dengan DSHOT300 | 66,1° | 1,25° | 67,4° | 2% |
| STANDARD 400 Hz | 66,1° | 29,7° | 95,8° | 45% |
| Servo 50 Hz | 66,1° | 124° | 190° | 188% |

Baris servo 50 Hz sudah melewati 180° di 30 Hz bahkan sebelum motor (≈ 78° untuk τ_m = 25 ms, pengetahuan umum di atas) dan dinamika badan quad dihitung. Dengan servo 50 Hz, frekuensi di mana delay keluaran saja sudah memakan 45° margin adalah 45 / (360 · 0,0115) ≈ **10,9 Hz**. Untuk DSHOT300 frekuensi itu ≈ 1080 Hz, jauh di luar pita kontrol. Artinya: dengan DShot atau OneShot125, delay keluaran bisa diabaikan dibandingkan filter dan motor. Dengan servo 50 Hz, delay keluaran menjadi batas utama, dan tidak ada tuning PID yang bisa mengembalikannya. Suku D hanya bisa memberi fase maju (*phase lead*) sampai 90°, sedangkan 124° hilang hanya di pengiriman.

### Resolusi perintah

| Jalur | Langkah dari idle ke penuh | Pembatas |
|---|---|---|
| INAV analog (semua protokol) | 920 (1080 → 2000 µs) | `motor[]` bilangan bulat µs, timer ≥ 1,68 tick per langkah |
| INAV DShot | 920 nilai berbeda dari 1841 kode (207 → 2047) | `motor[]` µs, kemiringan ≈ 2 langkah DShot per µs ([05](05-mixer.md#konversi-ke-dshot)) |

DShot di INAV tidak menambah resolusi efektif dibandingkan analog, karena masukannya tetap µs bulat. Keunggulan DShot ada di ketepatan (tanpa kalibrasi, tanpa jitter pengukuran pulsa di ESC) dan di delay, bukan di jumlah langkah.

## Bedah kode

### Setting protokol dan laju

```yaml
// src/main/fc/settings.yaml:843-853
      - name: motor_pwm_rate
        description: "Output frequency (in Hz) for motor pins.  Applies only to brushed motors. "
        default_value: 16000
        field: motorPwmRate
        min: 50
        max: 32000
      - name: motor_pwm_protocol
        description: "Protocol that is used to send motor updates to ESCs. Possible values - STANDARD, ONESHOT125, ONESHOT42, MULTISHOT, DSHOT150, DSHOT300, DSHOT600, DSHOT1200, BRUSHED"
        default_value: "ONESHOT125"
        field: motorPwmProtocol
        table: motor_pwm_protocol
```

- `motor_pwm_rate`: 16000 Hz, hanya untuk brushed (dibahas di [Konsep](#protokol-default-910-oneshot125-bukan-dshot)).
- `motor_pwm_protocol`: default ONESHOT125. Nilainya disimpan ke `motorConfig()->motorPwmProtocol`.

Tabel protokol mana yang DShot:

```c
// src/main/drivers/pwm_mapping.c:72-80
static const motorProtocolProperties_t motorProtocolProperties[] = {
    [PWM_TYPE_STANDARD]     = { .usesHwTimer = true,    .isDSHOT = false },
    [PWM_TYPE_ONESHOT125]   = { .usesHwTimer = true,    .isDSHOT = false },
    [PWM_TYPE_MULTISHOT]    = { .usesHwTimer = true,    .isDSHOT = false },
    [PWM_TYPE_BRUSHED]      = { .usesHwTimer = true,    .isDSHOT = false },
    [PWM_TYPE_DSHOT150]     = { .usesHwTimer = true,    .isDSHOT = true },
    [PWM_TYPE_DSHOT300]     = { .usesHwTimer = true,    .isDSHOT = true },
    [PWM_TYPE_DSHOT600]     = { .usesHwTimer = true,    .isDSHOT = true },
};
```

Semua protokol memakai timer perangkat keras. Hanya tiga yang ditandai `isDSHOT`. `isMotorProtocolDigital()` sama dengan `isMotorProtocolDshot()` (`src/main/drivers/pwm_output.c:438-441`), dan keduanya membaca salinan protokol saat init, bukan konfigurasi yang bisa berubah saat jalan (`src/main/drivers/pwm_output.c:431-436`). Mengganti protokol lewat CLI baru berlaku setelah reboot.

### `pwmMotorPreconfigure`: memilih fungsi tulis

Dipanggil sekali saat init dari `pwmInitMotors()` (`src/main/drivers/pwm_mapping.c:394`):

```c
// src/main/drivers/pwm_output.c:589-620
void pwmMotorPreconfigure(void)
{
    // Keep track of initial motor protocol
    initMotorProtocol = motorConfig()->motorPwmProtocol;

#ifdef BRUSHED_MOTORS
    initMotorProtocol = PWM_TYPE_BRUSHED;   // Override proto
#endif

    // Protocol-specific configuration
    switch (initMotorProtocol) {
        default:
            motorWritePtr = pwmWriteNull;
            break;

        case PWM_TYPE_STANDARD:
        case PWM_TYPE_BRUSHED:
        case PWM_TYPE_ONESHOT125:
        case PWM_TYPE_MULTISHOT:
            motorWritePtr = pwmWriteStandard;
            break;

#ifdef USE_DSHOT
        case PWM_TYPE_DSHOT600:
        case PWM_TYPE_DSHOT300:
        case PWM_TYPE_DSHOT150:
            motorConfigDigitalUpdateInterval(getEscUpdateFrequency());
            motorWritePtr = pwmWriteDigital;
            break;
#endif
    }
}
```

- Baris 592: protokol disalin ke `initMotorProtocol`. Semua fungsi lain memakai salinan ini.
- Baris 604-609: keempat protokol analog memakai fungsi yang sama, `pwmWriteStandard`. Perbedaannya hanya di skala timer.
- Baris 612-617: DShot memakai `pwmWriteDigital` dan mengatur interval update dari `getEscUpdateFrequency()`.
- Baris 600-602: protokol yang tidak dikenal menulis ke `pwmWriteNull`, yang tidak melakukan apa-apa (`src/main/drivers/pwm_output.c:201-205`).

### `getEscUpdateFrequency`: laju yang ditetapkan kode

```c
// src/main/drivers/pwm_output.c:625-650
uint32_t getEscUpdateFrequency(void) {
    switch (initMotorProtocol) {
        case PWM_TYPE_BRUSHED:
            return motorConfig()->motorPwmRate;

        case PWM_TYPE_STANDARD:
            return 400;

        case PWM_TYPE_MULTISHOT:
            return 2000;

        case PWM_TYPE_DSHOT150:
            return 4000;

        case PWM_TYPE_DSHOT300:
            return 8000;

        case PWM_TYPE_DSHOT600:
            return 16000;

        case PWM_TYPE_ONESHOT125:
        default:
            return 1000;

    }
}
```

- Baris 627-628: satu-satunya tempat `motor_pwm_rate` dibaca.
- Baris 630-643: angka tetap. Untuk analog, angka ini menjadi frekuensi timer (periode pulsa). Untuk DShot, angka ini menjadi batas atas laju frame lewat `motorConfigDigitalUpdateInterval()` (baris 615 di atas).
- Baris 645-647: OneShot125 dan semua nilai lain jatuh ke 1000 Hz.

Fungsi ini juga dipakai untuk header blackbox `motor_pwm_rate` (`src/main/blackbox/blackbox.c:1998`). Jadi di log blackbox, field bernama `motor_pwm_rate` berisi laju protokol ini, bukan setting `motor_pwm_rate`.

### `pwmMotorConfig`: parameter tiap protokol

```c
// src/main/drivers/pwm_output.c:652-685
bool pwmMotorConfig(const timerHardware_t *timerHardware, uint8_t motorIndex, bool enableOutput)
{
    switch (initMotorProtocol) {
    case PWM_TYPE_BRUSHED:
        motors[motorIndex].pwmPort = motorConfigPwm(timerHardware, 0.0f, 0.0f, getEscUpdateFrequency(), enableOutput);
        break;

    case PWM_TYPE_ONESHOT125:
        motors[motorIndex].pwmPort = motorConfigPwm(timerHardware, 125e-6f, 125e-6f, getEscUpdateFrequency(), enableOutput);
        break;

    case PWM_TYPE_MULTISHOT:
        motors[motorIndex].pwmPort = motorConfigPwm(timerHardware, 5e-6f, 20e-6f, getEscUpdateFrequency(), enableOutput);
        break;

#ifdef USE_DSHOT
    case PWM_TYPE_DSHOT600:
    case PWM_TYPE_DSHOT300:
    case PWM_TYPE_DSHOT150:
        motors[motorIndex].pwmPort = motorConfigDshot(timerHardware, getDshotHz(initMotorProtocol), enableOutput);
        break;
#endif

    case PWM_TYPE_STANDARD:
        motors[motorIndex].pwmPort = motorConfigPwm(timerHardware, 1e-3f, 1e-3f, getEscUpdateFrequency(), enableOutput);
        break;

    default:
        motors[motorIndex].pwmPort = NULL;
        break;
    }

    return (motors[motorIndex].pwmPort != NULL);
}
```

- Baris 659-661: OneShot125, `sMin` = `sLen` = 125 µs.
- Baris 663-665: Multishot, 5 µs + 20 µs.
- Baris 675-677: STANDARD, 1 ms + 1 ms.
- Baris 668-672: DShot memakai fungsi konfigurasi lain, dengan clock timer dari `getDshotHz()`.
- Baris 655-657: brushed memakai `sLen` = 0, yang di `motorConfigPwm` berarti skala penuh satu periode (duty 0-100%).

Fungsi ini dipanggil untuk tiap motor dari `pwmInitMotors()`:

```c
// src/main/drivers/pwm_mapping.c:409-417
    // Finally initialize individual motor outputs
    for (int idx = 0; idx < motorCount; idx++) {
        const timerHardware_t *timHw = timOutputs->timMotors[idx];
        if (!pwmMotorConfig(timHw, idx, feature(FEATURE_PWM_OUTPUT_ENABLE))) {
            pwmInitError = PWM_INIT_ERROR_TIMER_INIT_FAILED;
            LOG_ERROR(PWM, "Timer allocation failed for motor %d", idx);
            return;
        }
    }
```

Jika satu motor gagal mendapat timer, init berhenti dengan `PWM_INIT_ERROR_TIMER_INIT_FAILED`. Kegagalan init keluaran memblokir arming ([00](00-gambaran-besar.md), `src/main/fc/fc_init.c:328`).

### `motorConfigPwm`: prescaler dan skala analog

```c
// src/main/drivers/pwm_output.c:296-312
static pwmOutputPort_t * motorConfigPwm(const timerHardware_t *timerHardware, float sMin, float sLen, uint32_t motorPwmRateHz, bool enableOutput)
{
    const uint32_t baseClockHz = timerGetBaseClockHW(timerHardware);
    const uint32_t prescaler = ((baseClockHz / motorPwmRateHz) + 0xffff) / 0x10000; /* rounding up */
    const uint32_t timerHz = baseClockHz / prescaler;
    const uint32_t period = timerHz / motorPwmRateHz;

    pwmOutputPort_t * port = pwmOutConfig(timerHardware, OWNER_MOTOR, timerHz, period, 0, enableOutput);

    if (port) {
        port->pulseScale = ((sLen == 0) ? period : (sLen * timerHz)) / 1000.0f;
        port->pulseOffset = (sMin * timerHz) - (port->pulseScale * 1000);
        port->configured = true;
    }

    return port;
}
```

- Baris 298: clock dasar timer (84 atau 168 MHz di F405, lihat [Matematika](#skala-analog-dari-µs-ke-tick-timer)).
- Baris 299: prescaler terkecil sehingga periode ≤ 65535 tick. `+ 0xffff` lalu dibagi `0x10000` adalah pembulatan ke atas.
- Baris 300-301: frekuensi tick dan periode dalam tick.
- Baris 306: `pulseScale` dalam tick per µs-perintah. `sLen == 0` (brushed) berarti seluruh periode dibagi 1000.
- Baris 307: `pulseOffset` agar nilai 1000 menghasilkan tepat `sMin`.

Konfigurasi register timer STM32F4:

```c
// src/main/drivers/timer_impl_stdperiph.c:58-69
void impl_timerConfigBase(TCH_t * tch, uint16_t period, uint32_t hz)
{
    TIM_TypeDef * tim = tch->timCtx->timDef->tim;
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;

    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = (period - 1) & 0xffff; // AKA TIMx_ARR
    TIM_TimeBaseStructure.TIM_Prescaler = lrintf((float)timerGetBaseClock(tch) / hz + 0.01f) - 1;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(tim, &TIM_TimeBaseStructure);
}
```

- Baris 64: ARR = periode − 1, karena counter menghitung 0 sampai ARR.
- Baris 65: register prescaler = clock dasar / f_t − 1. `+ 0.01f` melindungi dari pembulatan float.

Mode keluaran PWM dan preload CCR, untuk keempat kanal:

```c
// src/main/drivers/timer_impl_stdperiph.c:225-242
    switch (tch->timHw->channelIndex) {
        case 0:
            TIM_OC1Init(tch->timHw->tim, &TIM_OCInitStructure);
            TIM_OC1PreloadConfig(tch->timHw->tim, TIM_OCPreload_Enable);
            break;
        case 1:
            TIM_OC2Init(tch->timHw->tim, &TIM_OCInitStructure);
            TIM_OC2PreloadConfig(tch->timHw->tim, TIM_OCPreload_Enable);
            break;
        case 2:
            TIM_OC3Init(tch->timHw->tim, &TIM_OCInitStructure);
            TIM_OC3PreloadConfig(tch->timHw->tim, TIM_OCPreload_Enable);
            break;
        case 3:
            TIM_OC4Init(tch->timHw->tim, &TIM_OCInitStructure);
            TIM_OC4PreloadConfig(tch->timHw->tim, TIM_OCPreload_Enable);
            break;
    }
```

`TIM_OCMode_PWM1` (`src/main/drivers/timer_impl_stdperiph.c:210`): pin tinggi selama counter < CCR, rendah sisanya, jadi pulsa mulai di awal setiap periode. `TIM_OCPreload_Enable`: CCR baru disalin ke register aktif saat counter kembali ke nol. Inilah yang membuat keluaran analog menunggu sampai periode berikutnya.

### Pin dimatikan jika `PWM_OUTPUT_ENABLE` mati

```c
// src/main/drivers/pwm_output.c:189-196
    if (enableOutput) {
        IOConfigGPIOAF(io, IOCFG_AF_PP, timHw->alternateFunction);
    }
    else {
        // If PWM outputs are disabled - configure as GPIO and drive low
        IOConfigGPIO(io, IOCFG_OUT_OD);
        IOLo(io);
    }
```

- Baris 190: fitur aktif, pin dihubungkan ke kanal timer (*alternate function*).
- Baris 194-195: fitur mati, pin menjadi GPIO open-drain yang ditarik rendah. Timer tetap berjalan, tetapi tidak ada yang keluar ke ESC.

### Jalur tulis: `writeMotors` → `pwmWriteMotor`

`writeMotors()` memanggil `pwmWriteMotor(i, motorValue)` untuk tiap motor (`src/main/flight/mixer.c:447`). Untuk analog non-reversibel, `motorValue = motor[i]` (`src/main/flight/mixer.c:443`). Untuk DShot, nilai sudah diskalakan ke 0 atau 48-2047 (`src/main/flight/mixer.c:403-412`, dibedah di [05](05-mixer.md#serah-terima-ke-output)).

```c
// src/main/drivers/pwm_output.c:207-219
static void pwmWriteStandard(uint8_t index, uint16_t value)
{
    if (motors[index].pwmPort) {
        *(motors[index].pwmPort->ccr) = lrintf((value * motors[index].pwmPort->pulseScale) + motors[index].pwmPort->pulseOffset);
    }
}

void pwmWriteMotor(uint8_t index, uint16_t value)
{
    if (motorWritePtr && index < MAX_MOTORS && pwmMotorsEnabled) {
        motorWritePtr(index, value);
    }
}
```

- Baris 216: penjaga. `pwmMotorsEnabled` dimatikan oleh `pwmDisableMotors()` (`src/main/drivers/pwm_output.c:231-234`), misalnya saat *passthrough* ESC.
- Baris 210 (analog): satu-satunya kerja CPU per motor adalah satu perkalian float, satu pembulatan, dan satu tulis register. Tidak ada tunggu. Nilai berlaku di awal periode timer berikutnya.

Untuk DShot:

```c
// src/main/drivers/pwm_output.c:418-429
static void motorConfigDigitalUpdateInterval(uint16_t motorPwmRateHz)
{
    digitalMotorUpdateIntervalUs = 1000000 / motorPwmRateHz;
    digitalMotorLastUpdateUs = 0;
}

static void pwmWriteDigital(uint8_t index, uint16_t value)
{
    // Just keep track of motor value, actual update happens in pwmCompleteMotorUpdate()
    // DSHOT and some other digital protocols use 11-bit throttle range [0;2047]
    motors[index].value = constrain(value, 0, 2047);
}
```

- Baris 420: interval dalam µs. 1000000 / 8000 = 125 untuk DSHOT300.
- Baris 428: nilai hanya disimpan dan dipotong ke 11 bit. Tidak ada yang keluar ke pin pada saat ini.

### DShot: konstanta clock dan bit

```c
// src/main/drivers/pwm_output.c:52-61
#define MOTOR_DSHOT600_HZ     12000000
#define MOTOR_DSHOT300_HZ     6000000
#define MOTOR_DSHOT150_HZ     3000000


#define DSHOT_MOTOR_BIT_0       7
#define DSHOT_MOTOR_BIT_1       14
#define DSHOT_MOTOR_BITLENGTH   20

#define DSHOT_DMA_BUFFER_SIZE   18 /* resolution + frame reset (2us) */
```

- Baris 52-54: clock timer untuk tiap kecepatan. 20 tick per bit membuat laju bit 150, 300, atau 600 kbit/s.
- Baris 57-58: lebar tinggi bit 0 dan bit 1 dalam tick (35% dan 70% dari 20).
- Baris 61: 18 entri per frame. Komentar "resolution + frame reset (2us)" tidak tepat untuk semua kecepatan: dua bit nol berlangsung 13,3 µs pada DSHOT150, 6,7 µs pada DSHOT300, dan 3,3 µs pada DSHOT600.

```c
// src/main/drivers/pwm_output.c:315-326
uint32_t getDshotHz(motorPwmProtocolTypes_e pwmProtocolType)
{
    switch (pwmProtocolType) {
        case(PWM_TYPE_DSHOT600):
            return MOTOR_DSHOT600_HZ;
        case(PWM_TYPE_DSHOT300):
            return MOTOR_DSHOT300_HZ;
        default:
        case(PWM_TYPE_DSHOT150):
            return MOTOR_DSHOT150_HZ;
    }
}
```

Protokol DShot yang tidak dikenal jatuh ke DSHOT150 (baris 322-324).

### `motorConfigDshot`: timer satu bit per periode, plus DMA

```c
// src/main/drivers/pwm_output.c:341-348
static pwmOutputPort_t * motorConfigDshot(const timerHardware_t * timerHardware, uint32_t dshotHz, bool enableOutput)
{
    // Try allocating new port
    pwmOutputPort_t * port = pwmOutConfig(timerHardware, OWNER_MOTOR, dshotHz, DSHOT_MOTOR_BITLENGTH, 0, enableOutput);

    if (!port) {
        return NULL;
    }
```

Baris 344: frekuensi tick = clock DShot dan periode = 20 tick. Satu periode timer adalah satu bit DShot.

Untuk target tanpa `USE_DSHOT_DMAR` (sebagian besar target, misalnya `MATEKF405`), setiap motor punya aliran DMA sendiri:

```c
// src/main/drivers/pwm_output.c:366-370
    if (timerPWMConfigChannelDMA(port->tch, port->dmaBuffer, sizeof(port->dmaBuffer[0]), DSHOT_DMA_BUFFER_SIZE)) {
        // Only mark as DSHOT channel if DMA was set successfully
        ZERO_FARRAY(port->dmaBuffer);
        port->configured = true;
    }
```

Buffer dinolkan sekali di sini (baris 368). `loadDmaBufferDshot()` hanya menulis entri 0-15, jadi entri 16-17 tetap nol selamanya dan menjadi jeda antar frame. Target dengan `USE_DSHOT_DMAR` (misalnya `src/main/target/MATEKF405TE/target.h:176`) memakai satu aliran DMA *burst* per timer yang mengisi keempat CCR sekaligus (`src/main/drivers/pwm_output.c:351-364`). Logika frame-nya sama.

DMA dikonfigurasi untuk menyalin dari buffer RAM ke CCR kanal itu (STM32F4):

```c
// src/main/drivers/timer_impl_stdperiph.c:328-332
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)impl_timerCCR(tch);
    DMA_InitStructure.DMA_BufferSize = dmaBufferElementCount;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
```

- Baris 328: tujuan DMA adalah alamat CCR.
- Baris 330-331: alamat tujuan tetap, alamat sumber naik satu entri tiap transfer.
- Baris 332: mode normal: berhenti setelah 18 entri, tidak berulang.

### `prepareDshotPacket`: menyusun 16 bit

```c
// src/main/drivers/pwm_output.c:397-414
static uint16_t prepareDshotPacket(const uint16_t value, bool requestTelemetry)
{
    uint16_t packet = (value << 1) | (requestTelemetry ? 1 : 0);

    // compute checksum
    int csum = 0;
    int csum_data = packet;
    for (int i = 0; i < 3; i++) {
        csum ^=  csum_data;   // xor data by nibbles
        csum_data >>= 4;
    }
    csum &= 0xf;

    // append checksum
    packet = (packet << 4) | csum;

    return packet;
}
```

- Baris 399: nilai 11 bit digeser satu ke kiri, bit telemetri di LSB. Hasilnya 12 bit.
- Baris 402-408: XOR dari `csum_data`, `csum_data >> 4`, dan `csum_data >> 8`, lalu ambil 4 bit bawah. Sama dengan XOR tiga nibble.
- Baris 411: geser 4 ke kiri dan tempel CRC. Contoh numeriknya di [Matematika](#paket-dshot-11-bit--telemetri--crc).

### `loadDmaBufferDshot`: dari bit ke lebar pulsa

```c
// src/main/drivers/pwm_output.c:388-394
static void loadDmaBufferDshot(timerDMASafeType_t *dmaBuffer, uint16_t packet)
{
    for (int i = 0; i < 16; i++) {
        dmaBuffer[i] = (packet & 0x8000) ? DSHOT_MOTOR_BIT_1 : DSHOT_MOTOR_BIT_0;  // MSB first
        packet <<= 1;
    }
}
```

Setiap bit paket menjadi satu nilai CCR: 14 tick untuk bit 1, 7 tick untuk bit 0, mulai dari bit 15. DMA lalu menyalin satu entri ke CCR setiap periode timer, sehingga setiap periode keluar dengan lebar pulsa bit yang benar.

### `pwmCompleteMotorUpdate`: gerbang laju dan mulai DMA

```c
// src/main/drivers/pwm_output.c:521-542
void pwmCompleteMotorUpdate(void) {
    // This only makes sense for digital motor protocols
    if (!isMotorProtocolDigital()) {
        return;
    }

    int motorCount = getMotorCount();
    timeUs_t currentTimeUs = micros();

    // Enforce motor update rate
    if ((digitalMotorUpdateIntervalUs == 0) || ((currentTimeUs - digitalMotorLastUpdateUs) <= digitalMotorUpdateIntervalUs)) {
        return;
    }

    digitalMotorLastUpdateUs = currentTimeUs;

#ifdef USE_DSHOT
    if (isMotorProtocolDshot()) {

        if (!executeDShotCommands()) {
            return;
        }
```

- Baris 523-525: untuk OneShot125 (default) fungsi ini langsung keluar. Keluaran analog sudah ditangani timer.
- Baris 531-533: gerbang laju. Selama belum lewat lebih dari `digitalMotorUpdateIntervalUs` sejak frame terakhir, tidak ada yang dikirim.
- Baris 535: cap waktu dicatat **sebelum** `executeDShotCommands()`. Jika ada perintah DShot (misalnya beeper) yang sedang menunggu jeda, baris 540-542 keluar tanpa mengirim frame. Itu hanya terjadi saat motor tidak berputar (`src/main/io/beeper.c:348`).

Lanjutan untuk target tanpa DMAR:

```c
// src/main/drivers/pwm_output.c:558-573
        // Generate DMA buffers
        for (int index = 0; index < motorCount; index++) {
            if (motors[index].pwmPort && motors[index].pwmPort->configured) {
                uint16_t packet = prepareDshotPacket(motors[index].value, motors[index].requestTelemetry);
                loadDmaBufferDshot(motors[index].pwmPort->dmaBuffer, packet);
                timerPWMPrepareDMA(motors[index].pwmPort->tch, DSHOT_DMA_BUFFER_SIZE);
                motors[index].requestTelemetry = false;
            }
        }

        // Start DMA on all timers
        for (int index = 0; index < motorCount; index++) {
            if (motors[index].pwmPort && motors[index].pwmPort->configured) {
                timerPWMStartDMA(motors[index].pwmPort->tch);
            }
        }
```

- Baris 559-566: untuk tiap motor, susun paket dari nilai terakhir yang disimpan `pwmWriteDigital`, isi buffer DMA, siapkan DMA. Bit telemetri dikosongkan setelah dipakai sekali (baris 564).
- Baris 569-573: mulai DMA. Keempat motor mulai hampir bersamaan, sehingga keempat frame keluar paralel di pin masing-masing.

Persiapan dan mulai DMA di STM32F4:

```c
// src/main/drivers/timer_impl_stdperiph.c:515-529
void impl_timerPWMPrepareDMA(TCH_t * tch, uint32_t dmaBufferElementCount)
{
    // Make sure we terminate any DMA transaction currently in progress
    // Clear the flag as well, so even if DMA transfer finishes while within ATOMIC_BLOCK
    // the resulting IRQ won't mess up the DMA state
    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        TIM_DMACmd(tch->timHw->tim, lookupDMASourceTable[tch->timHw->channelIndex], DISABLE);
        DMA_Cmd(tch->dma->ref, DISABLE);
        DMA_CLEAR_FLAG(tch->dma, DMA_IT_TCIF);
    }

    DMA_SetCurrDataCounter(tch->dma->ref, dmaBufferElementCount);
    DMA_Cmd(tch->dma->ref, ENABLE);
    tch->dmaState = TCH_DMA_READY;
}
```

- Baris 520-524: transaksi DMA yang mungkin masih berjalan dihentikan dulu, dalam blok atomik. Jika frame sebelumnya belum selesai, frame itu terpotong. Dengan interval ≥ 2 × durasi frame (tabel di Matematika), ini tidak terjadi saat operasi normal.
- Baris 526-528: hitungan transfer diisi ulang (18), DMA diaktifkan, kanal ditandai siap.

```c
// src/main/drivers/timer_impl_stdperiph.c:556-559
    if (dmaSources) {
        TIM_SetCounter(tch->timHw->tim, 0);
        TIM_DMACmd(tch->timHw->tim, dmaSources, ENABLE);
    }
```

Counter timer di-reset ke 0, lalu permintaan DMA dari event *compare* (`TIM_DMA_CC1-4`) diaktifkan. Setiap kali counter melewati CCR, DMA menyalin entri berikutnya ke CCR, yang berlaku di periode berikutnya karena preload. Setelah 18 transfer, interupsi *transfer complete* mematikan DMA (`src/main/drivers/timer_impl_stdperiph.c:280-284`).

### Siapa yang memanggil `pwmCompleteMotorUpdate`

```c
// src/main/scheduler/scheduler.c:314-323
    if (!selectedTask || forcedRealTimeTask) {
        // Execute system real-time callbacks and account for them to SYSTEM account
        const timeUs_t currentTimeBeforeTaskCall = micros();
        taskRunRealtimeCallbacks(currentTimeBeforeTaskCall);
        selectedTask = &cfTasks[TASK_SYSTEM];
        const timeUs_t taskExecutionTime = micros() - currentTimeBeforeTaskCall;
        selectedTask->movingSumExecutionTime += taskExecutionTime - selectedTask->movingSumExecutionTime / TASK_MOVING_SUM_COUNT;
        selectedTask->totalExecutionTime += taskExecutionTime;   // time consumed by scheduler + task
        selectedTask->maxExecutionTime = MAX(selectedTask->maxExecutionTime, taskExecutionTime);
    }
```

Baris 314: callback realtime dijalankan jika (a) tidak ada task yang perlu jalan (scheduler sedang menganggur dan memutar `while(true)` di `main()`), atau (b) task yang baru saja jalan adalah task realtime. Task GYRO dan PID keduanya `TASK_PRIORITY_REALTIME` (`src/main/fc/fc_tasks.c:476-487`). Task realtime hanya pernah dipilih lewat jalur "terlambat dari jadwal", yang selalu menyalakan `forcedRealTimeTask` (`src/main/scheduler/scheduler.c:258-265`). Jadi callback jalan **setiap kali** task GYRO atau PID jalan, dan setelah task PID menulis motor, callback dipanggil di panggilan `scheduler()` yang sama. Jika gerbang laju sudah lewat, frame baru keluar segera setelah task PID selesai (sisa task sesudah `writeMotors()` hanya deteksi mendarat dan blackbox, `src/main/fc/fc_core.c:1024-1032`). Jika belum, frame keluar di panggilan berikutnya yang melewati gerbang, paling lambat sekitar satu interval kemudian.

Isi callback-nya (`src/main/fc/fc_core.c:1037-1052`): `pwmCompleteMotorUpdate()` (baris 1046) lalu `escSensorUpdate()` (baris 1050), yang mengurus permintaan telemetri ESC serial.

### DMA sirkular saat menulis EEPROM

```c
// src/main/config/config_eeprom.c:325-330
#if !defined(SITL_BUILD) && defined(USE_DSHOT)
    // Enable circular DMA so hardware keeps repeating zero-throttle DShot
    // packets during flash writes (which block the CPU for 20-200ms).
    // Without this, ESCs lose signal and may spin up or reboot.
    pwmSetMotorDMACircular(true);
#endif
```

Menulis flash memblokir CPU 20-200 ms (komentar baris 326-328). Selama itu scheduler tidak jalan, jadi `pwmCompleteMotorUpdate()` tidak dipanggil dan ESC DShot tidak menerima frame. INAV memuat paket throttle nol ke buffer DMA dan mengubah DMA menjadi sirkular (`src/main/drivers/pwm_output.c:241-289`), sehingga perangkat keras terus mengulang frame "stop" tanpa CPU. Untuk analog ini tidak perlu, karena timer terus mengeluarkan pulsa terakhir.

## Setting terkait

Daftar lengkap ada di `docs/Settings.md` INAV. Yang memengaruhi keluaran motor multirotor:

| Setting (CLI) | Default 9.1.0 | Satuan | Yang diubah di kode |
|---|---|---|---|
| `motor_pwm_protocol` | ONESHOT125 (`src/main/fc/settings.yaml:851`) | enum | Fungsi tulis (`src/main/drivers/pwm_output.c:599-619`), parameter timer (`src/main/drivers/pwm_output.c:654-682`), laju update (`src/main/drivers/pwm_output.c:625-650`). Dibaca sekali saat init (`src/main/drivers/pwm_output.c:592`), berlaku setelah reboot |
| `motor_pwm_rate` | 16000 (`src/main/fc/settings.yaml:845`) | Hz | Hanya untuk BRUSHED (`src/main/drivers/pwm_output.c:627-628`). Tidak berpengaruh pada ESC brushless |
| `min_command` | 1000 (`src/main/fc/settings.yaml:839`) | µs | Pulsa saat disarmed untuk analog, endpoint bawah kalibrasi ESC analog, titik nol skala DShot (`src/main/flight/mixer.c:407`). Lihat [05](05-mixer.md#setting-terkait) |
| `throttle_idle` | 8 (`src/main/fc/settings.yaml:1122`) | % dari (2000 − `min_command`) | Idle 1080 µs (`src/main/flight/mixer.c:111`), ambang "stop" DShot (`src/main/flight/mixer.c:405`) |
| fitur `PWM_OUTPUT_ENABLE` | mati (tidak ada di `src/main/target/common.h:47`) | bool | Mati: pin motor GPIO rendah, tidak ada sinyal (`src/main/drivers/pwm_output.c:189-196`, `src/main/drivers/pwm_mapping.c:412`) |
| `dshot_beeper_enabled` | ON (`src/main/fc/settings.yaml:4231`) | bool | Motor dipakai sebagai beeper saat tidak berputar, lewat perintah DShot (`src/main/io/beeper.c:348-354`) |
| `dshot_beeper_tone` | 1 (`src/main/fc/settings.yaml:4238`) | nomor perintah 1-5 | Nilai perintah DShot yang dikirim sebagai nada (`src/main/io/beeper.c:353`) |
| `motor_poles` | 14 (`src/main/fc/settings.yaml:859`) | jumlah kutub | Hanya untuk eRPM → RPM dari telemetri ESC serial, lihat [02](02-filter.md#filter-rpm) |
| `MAX_THROTTLE` (konstanta, bukan setting) | 2000 (`src/main/flight/mixer.c:60`) | µs | Endpoint atas analog dan masukan atas skala DShot (`src/main/flight/mixer.c:408`, `src/main/flight/mixer.c:735`) |

Tidak ada setting untuk laju PWM analog, laju frame DShot, atau rasio bit DShot. Semuanya konstanta kode.

## Yang dicek di firmware Anda

Kode firmware ESP32 Anda belum tersedia, jadi daftar ini generik. Setiap butir menyebut besaran yang bisa diukur, nilai INAV sebagai pembanding, dan cara mengukurnya.

**Semua uji di bawah adalah uji tanpa baling-baling (*props off*).** Lepas keempat baling-baling sebelum menyalakan ESC. Pakai catu daya bangku dengan pembatas arus jika ada.

Alat yang dibutuhkan: logic analyzer murah (8 kanal, 24 MS/s, dengan PulseView/sigrok) atau scope 2 kanal. 24 MS/s memberi resolusi 42 ns, cukup untuk membedakan bit DShot600 (0,583 µs vs 1,167 µs). Pasang probe di pin sinyal ESC (bukan di kabel motor) dengan ground bersama.

### 1. Protokol dan laju update yang benar-benar keluar di pin

- **Ukur**, untuk satu motor, armed tanpa baling-baling, throttle tetap:
  - Analog: periode antar sisi naik (µs) → laju (Hz), dan lebar pulsa (µs).
  - DShot: lebar satu bit (µs), lebar tinggi bit 0 dan bit 1 (µs), durasi frame 16 bit (µs), dan jarak antar awal frame (µs).
- **Pembanding INAV:**

  | Protokol | Periode / jarak frame | Lebar pulsa atau bit |
  |---|---|---|
  | ONESHOT125 (default INAV) | 1000 µs | 125 µs (disarmed) sampai 250 µs (penuh), idle 135 µs |
  | STANDARD | 2500 µs | 1000-2000 µs, idle 1080 µs |
  | DSHOT300 | ≥ 126 µs, terukur sedikit di bawah 8000 Hz | bit 3,333 µs, tinggi 1,167 / 2,333 µs, frame 53,3 µs |
  | DSHOT600 | ≥ 63 µs | bit 1,667 µs, tinggi 0,583 / 1,167 µs, frame 26,7 µs |

- **Gagal jika** periodenya 20000 µs (50 Hz). Itu PWM servo. Ganti ke paling tidak OneShot125 1000 Hz atau DShot300 (alasan di [Konsep](#sisi-esc-dan-motor)). Pastikan dulu ESC Anda mendukung protokol itu (BLHeli_S/BLHeli_32/AM32 mendukung OneShot125 dan DShot. ESC mobil/pesawat umumnya hanya PWM 50-490 Hz. Ini pengetahuan umum, cek manual ESC Anda).
- **Untuk DShot**: dekode satu frame dengan tangan dari layar logic analyzer saat throttle tetap. Hitung nilai 11 bit dan CRC dengan rumus di [Matematika](#paket-dshot-11-bit--telemetri--crc). Saat disarmed frame harus 0x0000 (16 pulsa pendek), bukan pin diam. Saat throttle tengah, bandingkan dengan 0x82E4 (nilai 1047). CRC yang salah berarti ESC membuang semua frame Anda.

### 2. Apakah keluaran diperbarui setiap loop, dan berapa delay-nya

- **Ukur delay tulis → pin.** Naikkan satu GPIO cadangan tepat sesudah firmware Anda menulis nilai motor (sesudah `ledc_set_duty`/`ledc_update_duty` atau sesudah memulai transmisi RMT). Rekam GPIO itu dan pin motor bersamaan. Ukur waktu dari sisi naik GPIO ke **akhir** pulsa atau frame pertama yang membawa nilai baru.
- **Pembanding INAV**: DSHOT300 rata-rata ≈ 116 µs, terburuk ≈ 178 µs. ONESHOT125 rata-rata ≈ 690 µs, terburuk ≈ 1250 µs. Servo 50 Hz terburuk ≈ 22000 µs.
- **Uji "setiap loop"**: buat perintah motor berubah tiap iterasi (misalnya throttle uji yang naik 1 µs tiap loop, berbentuk gergaji 1100 → 1200 µs), lalu hitung berapa nilai berbeda yang muncul di pin per detik. INAV DSHOT300 meneruskan semua 2000 nilai per detik (tiap nilai muncul di 3-4 frame). ONESHOT125 meneruskan sekitar 1000 per detik. Jika jumlahnya 50 per detik, 39 dari 40 nilai PID Anda dibuang.
- **Uji sinkron**: pada scope, picu (*trigger*) pada GPIO loop dan lihat posisi pulsa motor. Jika posisinya bergeser pelan dari iterasi ke iterasi, keluaran tidak sinkron (sama seperti INAV). Itu tidak masalah selama laju keluaran ≥ laju loop. Jika keluaran sinkron tetapi hanya tiap iterasi ke-N, hitung N × periode loop sebagai T di tabel delay.

### 3. Kalibrasi ESC dan endpoint (hanya protokol analog)

- **Ukur lebar pulsa** saat disarmed, idle, dan throttle penuh (stik penuh, armed, props off, sebentar saja). **Pembanding INAV**: 1000 µs, 1080 µs, 2000 µs untuk STANDARD (OneShot125: 125, 135, 250 µs). Selisih > 5 µs dari angka yang Anda maksud di kode berarti skala timer/LEDC Anda salah.
- **Kalibrasi**: ESC analog harus diajari endpoint yang sama dengan yang dikirim firmware Anda. Prosedur umum (pengetahuan umum, cek manual ESC Anda): props off, kirim pulsa maksimum, sambungkan baterai, tunggu nada, kirim pulsa minimum, tunggu nada konfirmasi. Kalibrasi keempat ESC dengan firmware Anda sendiri, bukan dengan servo tester, agar endpoint-nya cocok dengan clock ESP32 Anda.
- **Uji titik mulai berputar** per motor: disarmed-test mode, naikkan perintah satu motor dari 1000 µs dengan langkah 2 µs tiap 200 ms, catat µs saat motor mulai berputar. Ulangi untuk keempat motor. Sebaran > ≈ 10 µs berarti kalibrasi tidak seragam. Pada idle INAV (1080 µs) motor yang start-nya paling tinggi harus tetap berputar dengan andal. Jika satu motor berhenti di idle sementara yang lain berputar, mixer kehilangan satu motor saat throttle rendah dan quad berguling di setiap descent.
- **DShot tidak perlu kalibrasi.** Jika Anda memakai DShot, cukup pastikan idle Anda di sekitar nilai 207 (setara idle INAV, [05](05-mixer.md#konversi-ke-dshot)) dan semua motor berputar di nilai itu.

### 4. Resolusi perintah motor

- **Hitung langkah efektif** dari idle sampai penuh di firmware Anda. **Pembanding INAV**: 920 langkah (µs bulat), baik analog maupun DShot.
- Untuk **LEDC** (PWM perangkat keras ESP32), jumlah langkah di rentang pulsa = 2^bit × (rentang pulsa / periode). *Pengetahuan umum ESP32, cek datasheet varian Anda:*

  | Laju | Resolusi LEDC | Rentang pulsa | Langkah dari 1000 ke 2000 (atau 125 ke 250) |
  |---|---|---|---|
  | 50 Hz | 8 bit | 1000 µs dari 20000 µs | 12,8 |
  | 50 Hz | 10 bit | 1000 µs dari 20000 µs | 51 |
  | 50 Hz | 16 bit | 1000 µs dari 20000 µs | 3277 |
  | 400 Hz | 10 bit | 1000 µs dari 2500 µs | 410 |
  | 400 Hz | 14 bit | 1000 µs dari 2500 µs | 6554 |
  | 1000 Hz (OneShot125) | 10 bit | 125 µs dari 1000 µs | 128 |
  | 1000 Hz (OneShot125) | 16 bit | 125 µs dari 1000 µs | 8192 |

  Target: ≥ 1000 langkah. Servo 50 Hz dengan resolusi 8-10 bit (sering jadi default library Arduino) hanya memberi 13-51 langkah: satu langkah 8-2% dari rentang throttle. PID dengan keluaran sehalus apa pun akan dikuantisasi menjadi lompatan kasar, dan itu terlihat sebagai getaran.
- **Batas resolusi LEDC**: laju × 2^bit tidak boleh melebihi clock sumber LEDC (umumnya 80 MHz APB pada ESP32). Contoh: 1000 Hz × 2^16 = 65,5 MHz masih muat. 2000 Hz × 2^16 = 131 MHz tidak muat, maksimal 15 bit.
- **Periksa juga tipe variabel**: jika perintah motor Anda disimpan sebagai `uint8_t` atau persen bulat (0-100), resolusinya 100-255 langkah, berapa pun resolusi LEDC-nya.

### 5. LEDC atau RMT untuk DShot di ESP32

*Panduan umum ESP32, bukan dari kode INAV. Nama fungsi dan contoh bergantung versi ESP-IDF/Arduino core Anda.*

- **LEDC** cocok untuk protokol analog (OneShot125, Multishot, PWM 400 Hz). Seperti preload CCR di INAV, duty baru LEDC umumnya baru dipakai di awal periode berikutnya, jadi delay rata-ratanya sama dengan rumus analog di atas (T/2 + lebar pulsa). LEDC tidak bisa membuat DShot dengan andal, karena DShot butuh lebar pulsa berbeda di setiap periode 3,3 µs, dan CPU tidak bisa memperbarui duty secepat itu.
- **RMT** (*Remote Control Transceiver*) cocok untuk DShot. RMT mengirim deret pasangan (level, durasi) dari memori tanpa CPU, persis peran DMA+timer di INAV. Dengan clock 80 MHz, satu tick 12,5 ns. DSHOT300: bit = 267 tick, tinggi bit 0 = 93 tick (35%), tinggi bit 1 = 187 tick (70%) kalau mengikuti rasio INAV. ESP-IDF punya contoh encoder DShot untuk RMT (`examples/peripherals/rmt/dshot_esc` di ESP-IDF v5.x). Pakai empat kanal RMT, satu per motor, dan mulai keempatnya berurutan dalam satu fungsi agar frame keluar hampir bersamaan, seperti `src/main/drivers/pwm_output.c:569-573`.
- **MCPWM** adalah alternatif untuk analog jika kanal LEDC dipakai hal lain. Pengukurannya sama dengan butir 1.
- Jangan memulai transmisi RMT baru sebelum frame sebelumnya selesai. Di INAV, interval ≥ 2 × durasi frame hanyalah akibat dari laju tetap per protokol (`src/main/drivers/pwm_output.c:531`), bukan penjaga yang disengaja. Penjaga sebenarnya adalah `impl_timerPWMPrepareDMA()` yang menghentikan transfer yang masih berjalan sebelum frame baru dimulai (`src/main/drivers/timer_impl_stdperiph.c:520-524`), dengan risiko frame lama terpotong. Di ESP32, kirim frame paling cepat tiap 125 µs untuk DSHOT300, atau sekali per iterasi loop 2000 Hz (500 µs), yang sudah cukup.
- Jika firmware Anda berhenti menulis lama (misalnya menulis flash/NVS, atau WiFi memblokir task), ESC DShot kehilangan sinyal. INAV mengatasi ini dengan DMA sirkular saat menulis EEPROM (`src/main/config/config_eeprom.c:325-330`). Di ESP32, setara-nya adalah mode *loop* RMT yang mengulang frame "stop", atau jangan menulis flash saat armed.

### 6. Anggaran delay total gyro → motor

Jumlahkan, dalam ms, untuk firmware Anda: delay filter gyro dan D-term (bab 02, INAV ≈ 6,1 ms di jalur D), ZOH loop (setengah periode loop, INAV 0,25 ms), dan delay keluaran (tabel di [Matematika](#delay-tambahan-per-protokol), INAV ONESHOT125 ≈ 0,69 ms, DSHOT300 ≈ 0,12 ms). Kalikan total dengan 10,8°/ms untuk mendapat keterlambatan fase di 30 Hz. INAV default: (6,1 + 0,25 + 0,69) × 10,8 ≈ 76°. Jika total Anda jauh di atas itu dan sebagian besar berasal dari keluaran motor, perbaiki keluaran motor dulu sebelum menyentuh PID atau filter.
