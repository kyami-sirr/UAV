# 01 - Sensor gyro dan akselerometer: baca, skala, orientasi, kalibrasi

Bab ini membedah jalur dari chip IMU (*inertial measurement unit*, chip yang berisi gyro dan akselerometer) sampai angka `gyro.gyroADCf[]` dalam deg/s dan `acc.accADCf[]` dalam g. Isinya: bagaimana data dibaca lewat SPI, bagaimana angka mentah diubah menjadi satuan fisik, bagaimana orientasi chip dan board dikoreksi, dan bagaimana kalibrasi nol gyro serta kalibrasi 6 posisi akselerometer bekerja.

Bab ini berhenti tepat sebelum filter. Yang terjadi sesudah `gyroUpdateAndCalibrate()` (filter anti-aliasing, LPF utama, notch) dibahas di [02-filter.md](02-filter.md). Posisi langkah-langkah ini di dalam satu iterasi loop ada di [urutan kanonik bab 00](00-gambaran-besar.md#urutan-kanonik-satu-iterasi), langkah 1. Laju task GYRO (4000 Hz) dan asal-usulnya dibahas di [bab 00](00-gambaran-besar.md#laju-gyro-vs-laju-pid-dan-dari-mana-looptime-berasal) dan tidak diulang di sini.

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69). Hanya jalur multirotor (quad X) yang dibahas.

## Konsep

### Driver yang dibedah: MPU6000 lewat SPI

INAV 9.1.0 punya driver untuk MPU6000, MPU6500 (juga ICM20602/20608/20601/20689 yang kompatibel), MPU9250, BMI160, BMI088, BMI270, ICM42605, ICM45686, dan LSM6DXX (`src/main/sensors/gyro.c:147-253`). Bab ini membedah **MPU6000** karena tiga alasan:

1. Jalur bacanya paling sederhana: satu kali *burst read* (membaca banyak register berurutan dalam satu transaksi) 14 byte mengambil akselerometer, suhu, dan gyro sekaligus. Tidak ada FIFO, tidak ada *bank switching* register (ICM42605), tidak ada upload *config blob* saat init (BMI270).
2. Peta registernya sama dengan **MPU6050**, chip I2C murah yang sering dipakai di build ESP32. Jadi semua nilai register di bab ini (`SMPLRT_DIV`, `CONFIG`, `GYRO_CONFIG`) bisa langsung dibandingkan dengan firmware ESP32 Anda. Bedanya hanya bus (lihat [I2C dan MPU6050](#i2c-dan-mpu6050-di-build-esp32)).
3. MPU6000 dan MPU6500 memakai fungsi baca bersama di `accgyro_mpu.c`, jadi satu bedah mencakup keluarga MPU dan ICM206xx.

**Perbedaan dari yang mungkin diharapkan:** INAV 9.1.0 **tidak punya driver MPU6050**. Tidak ada `accgyro_mpu6050.c`, dan pilihan `acc_hardware` tidak memuat MPU6050 (`src/main/fc/settings.yaml:4-5`).

### Siapa memanggil siapa

```
init():   sensorsAutodetect()
            gyroInit()  -> gyroDetect() -> mpu6000GyroDetect()   (pasang fungsi driver)
                        -> gyroDev[0].initFn = mpu6000AccAndGyroInit (tulis register)
            accInit()   -> mpu6000AccDetect(), acc_1G
          gyroStartCalibration()                                (mulai kalibrasi nol)

task GYRO (4000 Hz): taskGyro -> gyroUpdate -> gyroUpdateAndCalibrate
            readFn = mpuGyroReadScratchpad   (SPI burst 14 byte: acc+suhu+gyro)
            - offset nol -> orientasi sensor -> orientasi board -> x skala -> deg/s

task PID (2000 Hz):  ... gyroFilter() ; imuUpdateAccelerometer() -> accUpdate()
            readFn = mpuAccReadScratchpad    (TANPA transaksi bus: ambil dari buffer)
            kalibrasi 6 posisi -> offset/gain -> orientasi -> / acc_1G -> g
```

`gyroInit()` dan `accInit()` dipanggil dari `sensorsAutodetect()` (`src/main/sensors/initialisation.c:51-55`). `gyroStartCalibration()` dipanggil di akhir init (`src/main/fc/fc_init.c:653`). Akselerometer diproses di task PID, tepat setelah `gyroFilter()`:

```c
// src/main/fc/fc_core.c:955-958
    gyroFilter();

    imuUpdateAccelerometer();
    imuUpdateAttitude(currentTimeUs);
```

`imuUpdateAccelerometer()` hanya memanggil `accUpdate()` jika sensor ACC ada (`src/main/flight/imu.c:916-922`).

### Deteksi dan fungsi driver

Gyro selalu dideteksi otomatis (`GYRO_AUTODETECT`, `src/main/sensors/gyro.c:315`). Tidak ada setting `gyro_hardware`. `gyroDetect()` mencoba setiap driver yang di-compile untuk target, berurutan, dengan `FALLTHROUGH` (`src/main/sensors/gyro.c:147-158`). Untuk MPU6000, detektor memasang fungsi-fungsi driver ke struct `gyroDev_t`:

```c
// src/main/drivers/accgyro/accgyro_mpu6000.c:202-213
    // Magic number for ACC detection to indicate that we have detected MPU6000 gyro
    mpuContextData_t * ctx = busDeviceGetScratchpadMemory(gyro->busDev);
    ctx->chipMagicNumber = 0x6860;

    gyro->initFn = mpu6000AccAndGyroInit;
    gyro->readFn = mpuGyroReadScratchpad;
    gyro->intStatusFn = gyroCheckDataReady;
    gyro->temperatureFn = mpuTemperatureReadScratchpad;
    gyro->scale = 1.0f / 16.4f;     // 16.4 dps/lsb scalefactor
    gyro->gyroAlign = gyro->busDev->param;

    return true;
```

Baris per baris:
- `chipMagicNumber = 0x6860`: penanda di memori *scratchpad* bus (buffer kecil milik perangkat bus). Detektor akselerometer nanti memeriksa angka ini untuk tahu bahwa chip yang sama sudah ditemukan sebagai gyro (`src/main/drivers/accgyro/accgyro_mpu6000.c:135-138`). Gyro dan acc adalah satu chip, satu perangkat bus.
- `initFn`: fungsi yang menulis register konfigurasi (dibahas di bawah).
- `readFn = mpuGyroReadScratchpad`: fungsi baca per sampel.
- `intStatusFn = gyroCheckDataReady`: dipasang, tetapi **tidak pernah dipanggil** (lihat [data-ready vs polling](#data-ready-interrupt-vs-polling)).
- `scale = 1.0f / 16.4f`: faktor skala (deg/s) per LSB (*least significant bit*, satu langkah angka mentah). Dijelaskan di [Matematika](#skala-gyro-dari-lsb-ke-degs).
- `gyroAlign = busDev->param`: orientasi chip terhadap board. Nilainya dari definisi target, bukan dari setting CLI.

### Jalur baca: SPI, satu burst 14 byte

Perangkat bus didaftarkan per target. Untuk MPU6000:

```c
// src/main/target/common_hardware.c:32-34
    #if defined(USE_IMU_MPU6000)
        BUSDEV_REGISTER_SPI(busdev_mpu6000,     DEVHW_MPU6000,      MPU6000_SPI_BUS,    MPU6000_CS_PIN,     NONE,  DEVFLAGS_NONE,  IMU_MPU6000_ALIGN);
    #endif
```

Argumen kelima (`NONE`) adalah pin IRQ: **tidak ada pin interupsi** yang didaftarkan untuk gyro. Argumen terakhir (`IMU_MPU6000_ALIGN`) menjadi `busDev->param`, yaitu orientasi chip. Contoh: MATEKF405 memakai `CW270_DEG` (`src/main/target/MATEKF405/target.h:48`) di bus SPI1 (`src/main/target/MATEKF405/target.h:42`).

Fungsi baca yang dipakai setiap sampel gyro:

```c
// src/main/drivers/accgyro/accgyro_mpu.c:76-95
static bool mpuUpdateSensorContext(busDevice_t * busDev, mpuContextData_t * ctx)
{
    ctx->lastReadStatus = busReadBuf(busDev, MPU_RA_ACCEL_XOUT_H, ctx->accRaw, 6 + 2 + 6);
    return ctx->lastReadStatus;
}

bool mpuGyroReadScratchpad(gyroDev_t *gyro)
{
    busDevice_t * busDev = gyro->busDev;
    mpuContextData_t * ctx = busDeviceGetScratchpadMemory(busDev);

    if (mpuUpdateSensorContext(busDev, ctx)) {
        gyro->gyroADCRaw[X] = (float) int16_val_big_endian(ctx->gyroRaw, 0);
        gyro->gyroADCRaw[Y] = (float) int16_val_big_endian(ctx->gyroRaw, 1);
        gyro->gyroADCRaw[Z] = (float) int16_val_big_endian(ctx->gyroRaw, 2);
        return true;
    }

    return false;
}
```

- `mpuUpdateSensorContext` membaca `6 + 2 + 6 = 14` byte mulai dari register `MPU_RA_ACCEL_XOUT_H` (0x3B, `src/main/drivers/accgyro/accgyro_mpu.h:92`). Register 0x3B-0x40 adalah acc X/Y/Z, 0x41-0x42 suhu, 0x43-0x48 gyro X/Y/Z. Satu transaksi mengisi seluruh struct `mpuContextData_t`.
- Hasil baca (sukses/gagal) disimpan di `ctx->lastReadStatus`.
- Tiga angka gyro diambil dari `ctx->gyroRaw` dengan `int16_val_big_endian`: byte tinggi dulu, lalu byte rendah, digabung menjadi `int16_t` bertanda (`src/main/common/maths.h:215`). Lalu disimpan sebagai `float` di `gyroADCRaw[]`. Masih dalam LSB mentah.

Tata letak buffer-nya:

```c
// src/main/drivers/accgyro/accgyro_mpu.h:142-149
typedef struct __attribute__ ((__packed__)) mpuContextData_s {
    uint16_t    chipMagicNumber;
    uint8_t     lastReadStatus;
    uint8_t     __padding;
    uint8_t     accRaw[6];  // MPU_RA_ACCEL_XOUT_H
    uint8_t     tempRaw[2]; // MPU_RA_TEMP_OUT_H
    uint8_t     gyroRaw[6]; // MPU_RA_GYRO_XOUT_H
} mpuContextData_t;
```

Urutan field persis mengikuti urutan register di chip, jadi `busReadBuf(..., ctx->accRaw, 14)` mengisi `accRaw`, `tempRaw`, dan `gyroRaw` sekaligus. Atribut `packed` memastikan tidak ada celah di antara field.

**Akselerometer tidak membaca bus sama sekali.** `mpuAccReadScratchpad` hanya menyalin `ctx->accRaw` dari burst gyro terakhir (`src/main/drivers/accgyro/accgyro_mpu.c:97-109`). Suhu juga begitu (`src/main/drivers/accgyro/accgyro_mpu.c:111-122`). Biaya bus per siklus PID hanya satu burst 14 byte, dan acc yang dipakai PID adalah sampel dari pembacaan gyro yang paling baru.

Di lapisan bus, untuk SPI alamat register diberi bit 7 = 1 (`reg | 0x80`), yaitu bit "baca" pada protokol SPI MPU:

```c
// src/main/drivers/bus.c:344-354
        case BUSTYPE_SPI:
#ifdef USE_SPI
            if (dev->flags & DEVFLAGS_USE_RAW_REGISTERS) {
                return spiBusReadBuffer(dev, reg, data, length);
            }
            else {
                return spiBusReadBuffer(dev, reg | 0x80, data, length);
            }
#else
            return false;
#endif
```

`spiBusReadBuffer` menurunkan CS (*chip select*), mengirim 1 byte alamat, lalu menerima `length` byte, lalu menaikkan CS (`src/main/drivers/bus_busdev_spi.c:169-189`). Transfernya **blocking dan polling**, tanpa DMA (*direct memory access*). CPU menunggu flag TXE/RXNE untuk setiap byte:

```c
// src/main/drivers/bus_spi.c:231-246
    while (len--) {
        uint8_t b = in ? *(in++) : 0xFF;
        while (SPI_I2S_GetFlagStatus(instance, SPI_I2S_FLAG_TXE) == RESET) {
            if ((spiTimeout--) == 0)
                return spiTimeoutUserCallback(instance);
        }
        SPI_I2S_SendData(instance, b);
        spiTimeout = 1000;
        while (SPI_I2S_GetFlagStatus(instance, SPI_I2S_FLAG_RXNE) == RESET) {
            if ((spiTimeout--) == 0)
                return spiTimeoutUserCallback(instance);
        }
        b = SPI_I2S_ReceiveData(instance);
        if (out)
            *(out++) = b;
    }
```

Ini aman karena burst-nya sangat pendek (lihat [Matematika: waktu baca](#waktu-baca-per-sampel-spi-vs-i2c)).

Kecepatan SPI: saat init `BUS_SPEED_INITIALIZATION`, lalu `BUS_SPEED_FAST` untuk baca data (`src/main/drivers/accgyro/accgyro_mpu6000.c:77`, `src/main/drivers/accgyro/accgyro_mpu6000.c:114`). Di STM32F4, bus SPI1 memetakan level ini ke:

```c
// src/main/drivers/bus_spi.c:64-70
static const uint32_t spiDivisorMapFast[] = {
    SPI_BaudRatePrescaler_256,    // SPI_CLOCK_INITIALIZATON      328.125 KBits/s
    SPI_BaudRatePrescaler_128,    // SPI_CLOCK_SLOW               656.25 KBits/s
    SPI_BaudRatePrescaler_8,      // SPI_CLOCK_STANDARD           10.5 MBits/s
    SPI_BaudRatePrescaler_4,      // SPI_CLOCK_FAST               21.0 MBits/s
    SPI_BaudRatePrescaler_2       // SPI_CLOCK_ULTRAFAST          42.0 MBits/s
};
```

Jadi register konfigurasi ditulis pada 328 kHz, dan data dibaca pada 21 MHz. Alasannya dari datasheet MPU6000 (bukan dari kode INAV): register konfigurasi hanya boleh diakses SPI maksimal 1 MHz, sedangkan register data sensor boleh dibaca sampai 20 MHz. 21 MHz sedikit di atas angka datasheet itu, dan dalam praktik chip tetap bekerja.

### Data-ready interrupt vs polling

Banyak firmware menunggu sinyal *data-ready* (pin INT chip naik saat sampel baru siap) sebelum membaca. Di INAV 9.1.0 mekanisme ini **mati total**:

```c
// src/main/drivers/accgyro/accgyro.c:74-84
bool gyroCheckDataReady(gyroDev_t* gyro)
{
    bool ret;
    if (gyro->dataReady) {
        ret = true;
        gyro->dataReady = false;
    } else {
        ret = false;
    }
    return ret;
}
```

- `gyroCheckDataReady` hanya membaca dan menghapus flag `dataReady`.
- Di seluruh `src/`, tidak ada kode yang menulis `dataReady = true`, dan tidak ada yang memanggil `intStatusFn` (dicek dengan grep `dataReady` dan `intStatusFn`. Selain baris di atas, hanya ada deklarasi di `src/main/drivers/accgyro/accgyro.h:44` dan `src/main/drivers/accgyro/accgyro.h:52`).
- Pin IRQ tidak didaftarkan (`NONE` di `src/main/target/common_hardware.c:33`).

Jadi gyro dibaca dengan **polling berbasis waktu**: task GYRO dijalankan scheduler setiap 250 µs, lalu langsung membaca register tanpa bertanya apakah sampel baru sudah siap. Ini cocok dengan fakta bab 00 bahwa 9.1.0 tidak punya *gyro sync*.

Konsekuensinya: jam chip (8 kHz internal, dibagi menjadi 4000 Hz) dan jam MCU tidak tersinkron. Kadang task membaca sampel yang sama dua kali, kadang melompati satu sampel. Pada 4000 Hz, efeknya kecil karena PID hanya berjalan 2000 Hz dan ada PT1 anti-aliasing di laju gyro penuh (lihat [bab 02](02-filter.md)).

### Konfigurasi chip: full-scale, DLPF, dan laju sampel

`mpu6000AccAndGyroInit` memilih konfigurasi lalu menulis register:

```c
// src/main/drivers/accgyro/accgyro_mpu6000.c:74-75
    const gyroFilterAndRateConfig_t * config = mpuChooseGyroConfig(gyro->lpf, 1000000 / gyro->requestedSampleIntervalUs);
    gyro->sampleRateIntervalUs = 1000000 / config->gyroRateHz;
```

`gyro->lpf` diset `GYRO_LPF_256HZ` dan `requestedSampleIntervalUs` diset 250 µs oleh `gyroInit()` (`src/main/sensors/gyro.c:328-331`). Jadi yang diminta adalah LPF 256 Hz dan 1000000 / 250 = 4000 Hz. `mpuChooseGyroConfig` mencari baris yang cocok di tabel MPU (`src/main/drivers/accgyro/accgyro_mpu.c:46-53`, sudah dikutip di bab 00) memakai `chooseGyroConfig`:

```c
// src/main/drivers/accgyro/accgyro.c:51-64
    // Choose closest supported LPF value
    for (i = 1; i < count; i++) {
        if (ABS(desiredLpf - configs[i].gyroLpf) < ABS(desiredLpf - selectedLpf)) {
            selectedLpf = configs[i].gyroLpf;
            candidate = &configs[i];
        }
    }

    // Now find the closest update rate
    for (i = 0; i < count; i++) {
        if ((configs[i].gyroLpf == selectedLpf) && (ABS(desiredRateHz - candidate->gyroRateHz) > ABS(desiredRateHz - configs[i].gyroRateHz))) {
            candidate = &configs[i];
        }
    }
```

Dua tahap: pertama pilih LPF yang paling dekat dengan yang diminta, lalu di antara baris dengan LPF itu pilih laju yang paling dekat. Hasilnya baris `{ GYRO_LPF_256HZ, 4000, { MPU_DLPF_256HZ, 1 } }`: nilai register `CONFIG` = `MPU_DLPF_256HZ` (0x00, `src/main/drivers/accgyro/accgyro_mpu.h:136`) dan `SMPLRT_DIV` = 1. Laju aktual dikembalikan lewat `sampleRateIntervalUs = 1000000 / 4000 = 250` µs.

Penulisan registernya:

```c
// src/main/drivers/accgyro/accgyro_mpu6000.c:97-112
    // Accel Sample Rate 1kHz
    // Gyroscope Output Rate =  1kHz when the DLPF is enabled
    busWrite(busDev, MPU_RA_SMPLRT_DIV, config->gyroConfigValues[1]);
    delayMicroseconds(15);

    // Gyro +/- 2000 DPS Full Scale
    busWrite(busDev, MPU_RA_GYRO_CONFIG, INV_FSR_2000DPS << 3);
    delayMicroseconds(15);

    // Accel +/- 16 G Full Scale
    busWrite(busDev, MPU_RA_ACCEL_CONFIG, INV_FSR_16G << 3);
    delayMicroseconds(15);

    // Accel and Gyro DLPF Setting
    busWrite(busDev, MPU_RA_CONFIG, config->gyroConfigValues[0]);
    delayMicroseconds(1);
```

| Register | Alamat | Nilai yang ditulis | Arti |
|---|---|---|---|
| `SMPLRT_DIV` | 0x19 (`src/main/drivers/accgyro/accgyro_mpu.h:58`) | 1 | Laju output = laju internal / (1 + 1) |
| `GYRO_CONFIG` | 0x1B | `INV_FSR_2000DPS << 3` = 3 << 3 = 0x18 | Full-scale ±2000 deg/s |
| `ACCEL_CONFIG` | 0x1C | `INV_FSR_16G << 3` = 3 << 3 = 0x18 | Full-scale ±16 g |
| `CONFIG` | 0x1A (`src/main/drivers/accgyro/accgyro_mpu.h:59`) | 0x00 (`DLPF_CFG` = 0) | DLPF (*digital low-pass filter* di dalam chip) mode 256 Hz |

`INV_FSR_2000DPS` dan `INV_FSR_16G` adalah anggota keempat (indeks 3) dari enum masing-masing (`src/main/drivers/accgyro/accgyro_mpu.h:155`, `src/main/drivers/accgyro/accgyro_mpu.h:175`).

Kenapa pilihan ini:
- **±2000 deg/s** adalah range terbesar chip. Quad bisa flip atau berputar yaw lebih dari 1000 deg/s. Kalau gyro *clip* (angka mentok di 32767), PID melihat laju yang salah persis saat paling dibutuhkan. Harganya resolusi: 1 LSB = 0,061 deg/s, masih jauh di bawah noise sensor.
- **DLPF 256 Hz** adalah mode dengan bandwidth tertinggi dan delay terkecil. Menurut datasheet MPU6000 (bukan dari kode INAV): `DLPF_CFG` = 0 memberi bandwidth gyro 256 Hz, delay 0,98 ms, dan laju sampel internal 8 kHz. Mode lain (188 Hz ke bawah) menurunkan laju internal menjadi 1 kHz dan menambah delay. INAV memilih menyaring sendiri di software, karena filter software bisa diatur dan delay-nya bisa dihitung.
- **`SMPLRT_DIV` = 1** membagi 8 kHz menjadi 4 kHz, sesuai laju task GYRO.
- **Akselerometer**: komentar di kode menyebut laju sampel acc 1 kHz (`src/main/drivers/accgyro/accgyro_mpu6000.c:97-98`). Jadi dari 2 kali `accUpdate()` per milidetik (task PID 2000 Hz), rata-rata separuhnya membaca nilai acc yang sama. Untuk acc ini tidak masalah, karena acc hanya dipakai estimator sikap dan disaring 15 Hz (lihat [Setting terkait](#setting-terkait)).

Setelah register ditulis, `mpuGyroRead` dipanggil sekali untuk tes. Jika byte rendah X dan Y sama-sama 0xFF (bus mengembalikan semua bit 1, tanda chip tidak menjawab), firmware berhenti di `failureMode(FAILURE_GYRO_INIT_FAILED)` (`src/main/drivers/accgyro/accgyro_mpu6000.c:116-120`).

Faktor skala akselerometer di-set oleh `initFn` acc:

```c
// src/main/drivers/accgyro/accgyro_mpu6000.c:123-126
static void mpu6000AccInit(accDev_t *acc)
{
    acc->acc_1G = 512 * 4;
}
```

`acc_1G` = 512 * 4 = 2048 LSB per g, sesuai full-scale ±16 g (lihat Matematika).

### Urutan pengolahan gyro per sampel

Inti lapisan sensor ada di `gyroUpdateAndCalibrate()`. Bagian pertama:

```c
// src/main/sensors/gyro.c:430-439
#ifndef USE_IMU_FAKE // fixes Test Unit compilation error
    if (!gyroConfig()->init_gyro_cal_enabled) {
        // marks that the gyro calibration has ended
        gyroCalibration[0].params.state = ZERO_CALIBRATION_DONE;
        // pass the calibration values
        gyroDev->gyroZero[X] = gyroConfig()->gyro_zero_cal[X];
        gyroDev->gyroZero[Y] = gyroConfig()->gyro_zero_cal[Y];
        gyroDev->gyroZero[Z] = gyroConfig()->gyro_zero_cal[Z];
    }
#endif
```

- Blok ini berada di dalam `if (gyroDev->readFn(gyroDev)) {` (`src/main/sensors/gyro.c:428`). `readFn` (untuk MPU6000: `mpuGyroReadScratchpad`) membaca bus. Jika gagal, fungsi keluar dengan `false` (`src/main/sensors/gyro.c:465-468`) dan nilai gyro sebelumnya tetap dipakai.
- Komentar `range: +/- 8192` (`src/main/sensors/gyro.c:427`) sudah usang. Dengan ±2000 deg/s dan 16,4 LSB/(deg/s), range mentahnya ±32768.
- `USE_IMU_FAKE` hanya didefinisikan untuk target simulator SITL (`src/main/target/SITL/target.h:66`), jadi blok `#ifndef USE_IMU_FAKE` di sini dan di `gyroStartCalibration` selalu ikut di-compile di board sungguhan.
- Jika `init_gyro_cal = OFF`, kalibrasi saat boot dilewati. Status kalibrasi langsung ditandai `DONE`, dan offset nol diambil dari setting `gyro_zero_x/y/z`. Blok ini dijalankan setiap sampel, tetapi efeknya sama setiap kali.

Bagian kedua, jalur normal setelah kalibrasi selesai:

```c
// src/main/sensors/gyro.c:441-464
        if (zeroCalibrationIsCompleteV(gyroCal)) {
            float gyroADCtmp[XYZ_AXIS_COUNT];

            //Apply zero calibration with CMSIS DSP
            arm_sub_f32(gyroDev->gyroADCRaw, gyroDev->gyroZero, gyroADCtmp, 3);

            // Apply sensor alignment
            applySensorAlignment(gyroADCtmp, gyroADCtmp, gyroDev->gyroAlign);
            applyBoardAlignment(gyroADCtmp);

            // Convert to deg/s and store in unified data
            arm_scale_f32(gyroADCtmp, gyroDev->scale, gyroADCf, 3);

            return true;
        } else {
            performGyroCalibration(gyroDev, gyroCal);

            // Reset gyro values to zero to prevent other code from using uncalibrated data
            gyroADCf[X] = 0.0f;
            gyroADCf[Y] = 0.0f;
            gyroADCf[Z] = 0.0f;

            return false;
        }
```

Urutan pada jalur normal (baris 441-454):
1. `arm_sub_f32`: kurangi offset nol, `tmp = gyroADCRaw - gyroZero`. Masih dalam LSB, masih di sumbu chip.
2. `applySensorAlignment`: putar dari sumbu chip ke sumbu board (90°/180°/270°, atau dibalik).
3. `applyBoardAlignment`: putar dari sumbu board ke sumbu frame (sudut bebas dari setting `align_board_*`).
4. `arm_scale_f32`: kalikan dengan `scale` (1/16,4), hasilnya deg/s, ditulis ke `gyro.gyroADCf[]`.

Urutan ini penting. Offset dikurangi **sebelum** rotasi, karena offset adalah sifat tiap sumbu fisik chip. Skala dikalikan **setelah** rotasi. Karena skala sama untuk ketiga sumbu, posisinya tidak mengubah hasil.

Jalur kalibrasi (baris 455-463): sampel diserahkan ke `performGyroCalibration`, lalu `gyroADCf` **dipaksa nol** dan fungsi mengembalikan `false`. Akibatnya `gyroUpdate()` keluar sebelum filter (`src/main/sensors/gyro.c:561-563`). Selama kalibrasi, semua pemakai gyro (PID, estimator sikap) melihat laju 0.

Sesudah itu, `gyroUpdate()` menyalin nilai deg/s ke `gyro.gyroRaw[]` untuk blackbox dan menjalankan PT1 anti-aliasing (`src/main/sensors/gyro.c:565-578`). Itu wilayah [bab 02](02-filter.md). Estimator sikap memakai rad/s: `gyroGetMeasuredRotationRate` mengalikan dengan π/180 (`src/main/sensors/gyro.c:417-422`).

### Orientasi: dua tahap

**Tahap 1, orientasi sensor (`sensor_align_e`).** Ini adalah delapan pilihan rotasi kelipatan 90° di sekitar sumbu Z, dengan atau tanpa membalik board:

```c
// src/main/drivers/sensor.h:26-36
typedef enum {
    ALIGN_DEFAULT = 0,                                      // driver-provided alignment
    CW0_DEG = 1,
    CW90_DEG = 2,
    CW180_DEG = 3,
    CW270_DEG = 4,
    CW0_DEG_FLIP = 5,
    CW90_DEG_FLIP = 6,
    CW180_DEG_FLIP = 7,
    CW270_DEG_FLIP = 8
} sensor_align_e;
```

Nilainya ditentukan oleh pembuat board di `target.h` (mis. `IMU_MPU6000_ALIGN`), karena tergantung bagaimana chip disolder di PCB. Di 9.1.0 tidak ada setting CLI untuk mengubahnya (tidak ada `align_gyro`/`align_acc` di `settings.yaml`). Implementasinya:

```c
// src/main/sensors/boardalignment.c:121-140
    case CW0_DEG:
        dest[X] = x;
        dest[Y] = y;
        dest[Z] = z;
        break;
    case CW90_DEG:
        dest[X] = y;
        dest[Y] = -x;
        dest[Z] = z;
        break;
    case CW180_DEG:
        dest[X] = -x;
        dest[Y] = -y;
        dest[Z] = z;
        break;
    case CW270_DEG:
        dest[X] = -y;
        dest[Y] = x;
        dest[Z] = z;
        break;
```

```c
// src/main/sensors/boardalignment.c:141-160
    case CW0_DEG_FLIP:
        dest[X] = -x;
        dest[Y] = y;
        dest[Z] = -z;
        break;
    case CW90_DEG_FLIP:
        dest[X] = y;
        dest[Y] = x;
        dest[Z] = -z;
        break;
    case CW180_DEG_FLIP:
        dest[X] = x;
        dest[Y] = -y;
        dest[Z] = -z;
        break;
    case CW270_DEG_FLIP:
        dest[X] = -y;
        dest[Y] = -x;
        dest[Z] = -z;
        break;
```

Untuk `ALIGN_DEFAULT` (0) dan nilai yang tidak dikenal, cabang `default:` jatuh ke `CW0_DEG` (identitas).

**Tahap 2, orientasi board (`align_board_roll/pitch/yaw`).** Ini untuk FC yang dipasang miring atau diputar sembarang sudut terhadap frame. Matriks rotasinya dihitung sekali dari setting (dalam *decidegree*, 0,1°):

```c
// src/main/sensors/boardalignment.c:59-74
void initBoardAlignment(void)
{
    standardBoardAlignment=isBoardAlignmentStandard(boardAlignment());
    fp_angles_t rotationAngles;
    
    rotationAngles.angles.roll  = DECIDEGREES_TO_RADIANS(boardAlignment()->rollDeciDegrees );
    rotationAngles.angles.pitch = DECIDEGREES_TO_RADIANS(boardAlignment()->pitchDeciDegrees);
    rotationAngles.angles.yaw   = DECIDEGREES_TO_RADIANS(boardAlignment()->yawDeciDegrees  );

    rotationMatrixFromAngles(&boardRotMatrix, &rotationAngles);
    fp_angles_t tailSitter_rotationAngles;
    tailSitter_rotationAngles.angles.roll  = DECIDEGREES_TO_RADIANS(0);
    tailSitter_rotationAngles.angles.pitch = DECIDEGREES_TO_RADIANS(900);
    tailSitter_rotationAngles.angles.yaw   = DECIDEGREES_TO_RADIANS(0);
    rotationMatrixFromAngles(&tailRotMatrix, &tailSitter_rotationAngles);
}
```

Matriks kedua (`tailRotMatrix`, pitch 90°) hanya untuk tailsitter dan tidak dipakai quad. `initBoardAlignment()` dipanggil saat init (`src/main/fc/fc_init.c:500`). Penerapan per sampel:

```c
// src/main/sensors/boardalignment.c:98-110
void applyBoardAlignment(float *vec)
{
    if (standardBoardAlignment && (!STATE(TAILSITTER))) {
        return;
    }

    fpVector3_t fpVec = { .v = { vec[X], vec[Y], vec[Z] } };
    rotationMatrixRotateVector(&fpVec, &fpVec, &boardRotMatrix);
    applyTailSitterAlignment(&fpVec);
    vec[X] = lrintf(fpVec.x);
    vec[Y] = lrintf(fpVec.y);
    vec[Z] = lrintf(fpVec.z);
}
```

- Jika ketiga sudut nol (dan bukan *tailsitter*, mode khusus pesawat VTOL yang tidak relevan untuk quad), fungsi langsung keluar. Untuk board standar, tahap 2 tidak memakan waktu CPU sama sekali.
- Jika tidak nol, vektor diputar dengan `boardRotMatrix`, lalu **dibulatkan ke bilangan bulat** dengan `lrintf`. Untuk gyro, vektor ini masih dalam LSB, jadi pembulatan ini menambah kuantisasi ±0,5 LSB = ±0,03 deg/s. Efeknya bisa diabaikan, tetapi menarik: hasilnya diperlakukan seolah masih angka mentah chip.
- `applyTailSitterAlignment` tidak melakukan apa pun jika state `TAILSITTER` mati (`src/main/sensors/boardalignment.c:90-96`). Untuk quad, state ini mati.

Ada juga `updateBoardAlignment()` (`src/main/sensors/boardalignment.c:76-88`) yang menambah koreksi roll/pitch dari luar dan langsung membangun ulang matriks.

### Kalibrasi nol gyro

Gyro MEMS punya *bias* (*zero-rate offset*): angka tidak nol saat diam. Bias ini berbeda per chip, berubah dengan suhu, dan bisa puluhan deg/s. Datasheet MPU6000 menyebut toleransi awal ±20 deg/s. Kalibrasi nol mengukurnya saat board diam, lalu menguranginya dari setiap sampel.

Kalibrasi dimulai di tiga tempat:
1. Saat boot, di akhir `init()` (`src/main/fc/fc_init.c:653`).
2. Dengan stick command throttle rendah + yaw kiri + pitch bawah + roll tengah:

```c
// src/main/fc/rc_controls.c:262-266
    // GYRO calibration
    if (rcSticks == THR_LO + YAW_LO + PIT_LO + ROL_CE) {
        gyroStartCalibration();
        return;
    }
```

   Stick command hanya diproses saat **tidak armed** (dan tidak di CLI/CMS):

```c
// src/main/fc/rc_controls.c:251-258
    /* Disable stick commands when armed, in CLI mode or CMS is active */
    bool disableStickCommands = ARMING_FLAG(ARMED) || cliMode;
#ifdef USE_CMS
    disableStickCommands = disableStickCommands || cmsInMenu;
#endif
    if (disableStickCommands) {
        return;
    }
```

3. Tidak ada kalibrasi gyro saat arming. Arming justru **diblokir** selama kalibrasi berjalan (lihat di bawah).

Fungsi pemulainya:

```c
// src/main/sensors/gyro.c:353-366
void gyroStartCalibration(void)
{
    if (!gyro.initialized) {
        return;
    }

#ifndef USE_IMU_FAKE // fixes Test Unit compilation error
    if (!gyroConfig()->init_gyro_cal_enabled) {
        return;
    }
#endif

    zeroCalibrationStartV(&gyroCalibration[0], CALIBRATING_GYRO_TIME_MS, CALIBRATING_GYRO_MORON_THRESHOLD, false);
}
```

Parameternya dari `sensors.h`:

```c
// src/main/sensors/sensors.h:44-46
#define CALIBRATING_GYRO_TIME_MS            2000
#define CALIBRATING_ACC_TIME_MS             500
#define CALIBRATING_GYRO_MORON_THRESHOLD    32
```

Jadi gyro dikalibrasi dengan **jendela waktu 2000 ms**, **ambang standar deviasi 32 LSB**, dan `allowFailure = false` (tidak boleh gagal: jika gerak, ulangi). Nama `MORON_THRESHOLD` adalah lelucon lama dari era MultiWii: ambang untuk "orang yang menggoyang quad saat kalibrasi".

Setiap sampel mentah (sebelum offset dan rotasi, dalam LSB) masuk ke kalkulator:

```c
// src/main/sensors/gyro.c:383-412
STATIC_UNIT_TESTED void performGyroCalibration(gyroDev_t *dev, zeroCalibrationVector_t *gyroCalibration)
{
    fpVector3_t v;

    // Consume gyro reading
    v.v[X] = dev->gyroADCRaw[X];
    v.v[Y] = dev->gyroADCRaw[Y];
    v.v[Z] = dev->gyroADCRaw[Z];

    zeroCalibrationAddValueV(gyroCalibration, &v);

    // Check if calibration is complete after this cycle
    if (zeroCalibrationIsCompleteV(gyroCalibration)) {
        zeroCalibrationGetZeroV(gyroCalibration, &v);
        dev->gyroZero[X] = v.v[X];
        dev->gyroZero[Y] = v.v[Y];
        dev->gyroZero[Z] = v.v[Z];

#ifndef USE_IMU_FAKE // fixes Test Unit compilation error
        setGyroCalibration(dev->gyroZero);
#endif

        LOG_DEBUG(GYRO, "Gyro calibration complete (%d, %d, %d)", (int16_t) dev->gyroZero[X], (int16_t) dev->gyroZero[Y], (int16_t) dev->gyroZero[Z]);
        schedulerResetTaskStatistics(TASK_SELF); // so calibration cycles do not pollute tasks statistics
    } else {
        dev->gyroZero[X] = 0;
        dev->gyroZero[Y] = 0;
        dev->gyroZero[Z] = 0;
    }
}
```

- Sampel `gyroADCRaw` dikumpulkan sebagai vektor 3 sumbu.
- Selama belum selesai, `gyroZero` dibuat 0.
- Saat selesai, rata-rata disalin ke `gyroZero` dan juga ke konfigurasi lewat `setGyroCalibration` (`src/main/fc/config.c:526-531`), yaitu ke `gyro_zero_x/y/z` setelah dipotong ke `int16_t`. Nilai ini baru tersimpan permanen jika konfigurasi disimpan (`save`). Nilai inilah yang dipakai jika `init_gyro_cal = OFF`.
- Statistik waktu eksekusi task di-reset agar siklus kalibrasi tidak mengotori angka di CLI `tasks`.

Mesin kalibrasinya generik (dipakai juga oleh acc dan baro). Saat start, timer dimulai **pada saat pemanggilan**, bukan pada sampel pertama:

```c
// src/main/common/calibration.c:112-126
void zeroCalibrationStartV(zeroCalibrationVector_t * s, timeMs_t window, float threshold, bool allowFailure)
{
    // Reset parameters and state
    s->params.state = ZERO_CALIBRATION_IN_PROGRESS;
    s->params.startTimeMs = millis();
    s->params.windowSizeMs = window;
    s->params.stdDevThreshold = threshold;
    s->params.allowFailure = allowFailure;

    s->params.sampleCount = 0;
    for (int i = 0; i < 3; i++) {
        s->val[i].accumulatedValue = 0;
        devClear(&s->val[i].stdDev);
    }
}
```

Lalu setiap sampel:

Badan `zeroCalibrationAddValueV` (`src/main/common/calibration.c:138`), bagian pengumpulan:

```c
// src/main/common/calibration.c:140-150
    if (s->params.state != ZERO_CALIBRATION_IN_PROGRESS) {
        return;
    }

    // Add value
    for (int i = 0; i < 3; i++) {
        s->val[i].accumulatedValue += v->v[i];
        devPush(&s->val[i].stdDev, v->v[i]);
    }

    s->params.sampleCount++;
```

Bagian keputusan, di akhir fungsi yang sama:

```c
// src/main/common/calibration.c:152-186
    // Check if calibration is complete
    if ((millis() - s->params.startTimeMs) > s->params.windowSizeMs) {
        bool needRecalibration = false;
        
        for (int i = 0; i < 3 && !needRecalibration; i++) {
            const float stddev = devStandardDeviation(&s->val[i].stdDev);
            //debug[i] = stddev;
            if (stddev > s->params.stdDevThreshold) {
                needRecalibration = true;
            }
        }

        if (needRecalibration) {
            if (!s->params.allowFailure) {
                // If deviation is too big - restart calibration
                s->params.startTimeMs = millis();
                s->params.sampleCount = 0;
                for (int i = 0; i < 3; i++) {
                    s->val[i].accumulatedValue = 0;
                    devClear(&s->val[i].stdDev);
                }
            }
            else {
                // We are allowed to fail
                s->params.state = ZERO_CALIBRATION_FAIL;
            }
        }
        else {
            // All seems ok - calculate average value
            s->val[0].accumulatedValue = s->val[0].accumulatedValue / s->params.sampleCount;
            s->val[1].accumulatedValue = s->val[1].accumulatedValue / s->params.sampleCount;
            s->val[2].accumulatedValue = s->val[2].accumulatedValue / s->params.sampleCount;
            s->params.state = ZERO_CALIBRATION_DONE;
        }
    }
```

Logikanya:
1. Setiap sampel menambah jumlah (`accumulatedValue`) dan memperbarui standar deviasi berjalan per sumbu (`devPush`).
2. Selama `millis() - startTimeMs` belum **lebih dari** 2000 ms, kumpulkan terus.
3. Setelah 2000 ms lewat, hitung standar deviasi ketiga sumbu. Jika **salah satu** di atas 32 LSB, board dianggap bergerak.
4. Bergerak + `allowFailure = false` (kasus gyro): **semua dibuang, timer di-reset, mulai lagi dari nol.** Tidak ada batas jumlah percobaan. Selama board terus bergerak, kalibrasi tidak pernah selesai.
5. Tidak bergerak: offset = jumlah / banyak sampel, status `DONE`.

Jumlah sampel tidak tetap. Ia adalah banyaknya pemanggilan selama jendela 2000 ms. Pada 4000 Hz kira-kira 8000 sampel per sumbu, dikurangi sampel yang hilang selama sisa `init()` setelah `gyroStartCalibration()` (timer sudah berjalan, task GYRO belum). Versi skalar (dipakai baro) me-reset timer pada sampel pertama (`src/main/common/calibration.c:64-69`), tetapi versi vektor tidak.

Standar deviasi dihitung dengan algoritma Welford (rata-rata dan jumlah kuadrat selisih yang diperbarui per sampel, stabil secara numerik dan tanpa menyimpan semua sampel):

```c
// src/main/common/maths.c:193-215
void devPush(stdev_t *dev, float x)
{
    dev->m_n++;
    if (dev->m_n == 1) {
        dev->m_oldM = dev->m_newM = x;
        dev->m_oldS = 0.0f;
    } else {
        dev->m_newM = dev->m_oldM + (x - dev->m_oldM) / dev->m_n;
        dev->m_newS = dev->m_oldS + (x - dev->m_oldM) * (x - dev->m_newM);
        dev->m_oldM = dev->m_newM;
        dev->m_oldS = dev->m_newS;
    }
}

float devVariance(stdev_t *dev)
{
    return ((dev->m_n > 1) ? dev->m_newS / (dev->m_n - 1) : 0.0f);
}

float devStandardDeviation(stdev_t *dev)
{
    return fast_fsqrtf(devVariance(dev));
}
```

**Apa yang terjadi jika board bergerak.** Selama kalibrasi belum `DONE`:
- `gyroADCf` = 0, jadi PID dan IMU tidak menerima rotasi apa pun (`src/main/sensors/gyro.c:458-461`).
- `gyroIsCalibrationComplete()` bernilai false (`src/main/sensors/gyro.c:368-381`), sehingga `areSensorsCalibrating()` true (`src/main/fc/fc_core.c:173-175`), dan arming diblokir:

```c
// src/main/fc/fc_core.c:208-211
        if (areSensorsCalibrating()) {
            ENABLE_ARMING_FLAG(ARMING_DISABLED_SENSORS_CALIBRATING);
            calibratingFinishedBeep = false;
        }
```

Jadi quad yang diguncang saat boot tidak bisa di-arm sampai ia diam 2 detik penuh. Inilah perilaku yang aman. Kalibrasi dengan board bergerak akan menghasilkan offset salah, dan offset salah di mode rate berarti quad berputar sendiri (lihat [Matematika](#kenapa-offset-salah-membuat-quad-berputar-sendiri)).

### Kalibrasi akselerometer 6 posisi

Akselerometer punya dua kesalahan utama per sumbu: *offset* (angka tidak nol saat percepatan nol) dan *gain* (1 g tidak persis terbaca 2048 LSB). INAV mengukurnya dengan meletakkan board diam di 6 posisi: atas, bawah, dan keempat sisi. Di setiap posisi, gravitasi (1 g) jatuh ke satu sumbu, ke arah positif atau negatif.

**Memulai satu posisi.** Lewat tombol di Configurator (MSP, `src/main/fc/fc_msp.c:2831`) atau stick command throttle tinggi + yaw kiri + pitch bawah + roll tengah (`src/main/fc/rc_controls.c:343-347`):

```c
// src/main/sensors/acceleration.c:365-393
void accStartCalibration(void)
{
    int positionIndex = getPrimaryAxisIndex(accADC);

    // Fail if we can't detect the side
    if (positionIndex < 0) {
        return;
    }

    // Fail if we have accelerometer fully calibrated and are NOT starting with TOP-UP position
    if (STATE(ACCELEROMETER_CALIBRATED) && positionIndex != 0) {
        return;
    }

    // Top+up and first calibration cycle, reset everything
    if (positionIndex == 0) {
        for (int axis = 0; axis < 6; axis++) {
            calibratedPosition[axis] = false;
            accSamples[axis][X] = 0;
            accSamples[axis][Y] = 0;
            accSamples[axis][Z] = 0;
        }

        DISABLE_STATE(ACCELEROMETER_CALIBRATED);
    }

    // Tolerate 5% variance in accelerometer readings
    zeroCalibrationStartV(&zeroCalibration, CALIBRATING_ACC_TIME_MS, acc.dev.acc_1G * 0.05f, true);
}
```

- `getPrimaryAxisIndex` menentukan posisi board sekarang dari bacaan acc (lihat di bawah). Jika tidak jelas, kalibrasi tidak dimulai.
- Jika acc sudah terkalibrasi, kalibrasi baru hanya boleh dimulai dari posisi 0 (atas menghadap ke atas). Posisi 0 juga **menghapus** semua data lama.
- Setiap posisi dikumpulkan selama 500 ms (`CALIBRATING_ACC_TIME_MS`, `src/main/sensors/sensors.h:45`). Ambang standar deviasinya `acc_1G * 0.05` = 2048 × 0,05 = 102,4 LSB (0,05 g), dan kali ini `allowFailure = true`.

**Mengenali posisi:**

```c
// src/main/sensors/acceleration.c:341-363
static int getPrimaryAxisIndex(float accADCData[3])
{
    // Work on a copy so we don't mess with accADC data
    float sample[3];

    applySensorAlignment(sample, accADCData, acc.dev.accAlign);

    // Tolerate up to atan(1 / 1.5) = 33 deg tilt (in worst case 66 deg separation between points)
    if ((ABS(sample[Z]) / 1.5f) > ABS(sample[X]) && (ABS(sample[Z]) / 1.5f) > ABS(sample[Y])) {
        //Z-axis
        return (sample[Z] > 0) ? 0 : 1;
    }
    else if ((ABS(sample[X]) / 1.5f) > ABS(sample[Y]) && (ABS(sample[X]) / 1.5f) > ABS(sample[Z])) {
        //X-axis
        return (sample[X] > 0) ? 2 : 3;
    }
    else if ((ABS(sample[Y]) / 1.5f) > ABS(sample[X]) && (ABS(sample[Y]) / 1.5f) > ABS(sample[Z])) {
        //Y-axis
        return (sample[Y] > 0) ? 4 : 5;
    }
    else
        return -1;
}
```

Sampel diputar dulu dengan orientasi sensor saja (tidak dengan orientasi board). Satu sumbu dianggap dominan jika nilainya lebih dari 1,5 kali nilai kedua sumbu lain. Artinya board boleh miring sampai atan(1/1,5) = 33,7° dari posisi ideal. Indeks: 0 = Z+ (atas menghadap ke atas), 1 = Z−, 2 = X+, 3 = X−, 4 = Y+, 5 = Y−.

**Mengumpulkan sampel per posisi** (dipanggil dari `accUpdate()` setiap siklus PID):

```c
// src/main/sensors/acceleration.c:419-450
    fpVector3_t v;
    int positionIndex = getPrimaryAxisIndex(accADC);

    // Check if sample is usable
    if (positionIndex < 0) {
        return;
    }

    if (!calibratedPosition[positionIndex]) {
        v.v[X] = accADC[X];
        v.v[Y] = accADC[Y];
        v.v[Z] = accADC[Z];

        zeroCalibrationAddValueV(&zeroCalibration, &v);

        if (zeroCalibrationIsCompleteV(&zeroCalibration)) {
            if (zeroCalibrationIsSuccessfulV(&zeroCalibration)) {
                zeroCalibrationGetZeroV(&zeroCalibration, &v);

                accSamples[positionIndex][X] = v.v[X];
                accSamples[positionIndex][Y] = v.v[Y];
                accSamples[positionIndex][Z] = v.v[Z];

                calibratedPosition[positionIndex] = true;
            }
            else {
                calibratedPosition[positionIndex] = false;
            }

            beeperConfirmationBeeps(2);
        }
    }
```

- Sampel adalah `accADC` mentah (LSB, sumbu chip, sebelum offset/gain), karena `performAcclerationCalibration()` dipanggil sebelum `applyAccelerationZero()` (`src/main/sensors/acceleration.c:572-575`).
- Jika board diputar ke posisi lain selama jendela 500 ms, sampel tetap masuk ke kalkulator yang sama. Tetapi karena `positionIndex` dihitung ulang, hasilnya disimpan ke posisi tempat board berada **saat jendela selesai**. Ambang 0,05 g biasanya menangkap perpindahan seperti ini.
- Gagal (goyang di atas 0,05 g): posisi ditandai belum dikalibrasi. Berhasil: rata-rata disimpan di `accSamples[posisi]`. Keduanya diakhiri 2 bunyi beep.

**Menghitung offset (setelah keenam posisi lengkap):**

Blok ini ada di dalam `if (allOrientationsHaveCalibrationDataCollected()) {` (`src/main/sensors/acceleration.c:452`):

```c
// src/main/sensors/acceleration.c:457-473
        /* Calculate offset */
        sensorCalibrationResetState(&calState);

        for (int axis = 0; axis < 6; axis++) {
            sensorCalibrationPushSampleForOffsetCalculation(&calState, accSamples[axis]);
        }

        if (!sensorCalibrationSolveForOffset(&calState, accTmp)) {
            accTmp[X] = 0.0f;
            accTmp[Y] = 0.0f;
            accTmp[Z] = 0.0f;
            calFailed = true;
        }

        accelerometerConfigMutable()->accZero.raw[X] = lrintf(accTmp[X]);
        accelerometerConfigMutable()->accZero.raw[Y] = lrintf(accTmp[Y]);
        accelerometerConfigMutable()->accZero.raw[Z] = lrintf(accTmp[Z]);
```

**Menghitung gain:**

```c
// src/main/sensors/acceleration.c:475-511
        /* Not we can offset our accumulated averages samples and calculate scale factors and calculate gains */
        sensorCalibrationResetState(&calState);

        for (int axis = 0; axis < 6; axis++) {
            float accSample[3];

            accSample[X] = accSamples[axis][X] - accelerometerConfig()->accZero.raw[X];
            accSample[Y] = accSamples[axis][Y] - accelerometerConfig()->accZero.raw[Y];
            accSample[Z] = accSamples[axis][Z] - accelerometerConfig()->accZero.raw[Z];

            sensorCalibrationPushSampleForScaleCalculation(&calState, axis / 2, accSample, acc.dev.acc_1G);
        }

        if (!sensorCalibrationSolveForScale(&calState, accTmp)) {
            accTmp[X] = 1.0f;
            accTmp[Y] = 1.0f;
            accTmp[Z] = 1.0f;
            calFailed = true;
        }

        for (int axis = 0; axis < 3; axis++) {
            accelerometerConfigMutable()->accGain.raw[axis] = lrintf(accTmp[axis] * 4096);
        }

        if (calFailed) {
            // If failed - don't save and also invalidate the calibration data for all positions
            for (int axis = 0; axis < 6; axis++) {
                calibratedPosition[axis] = false;
            }
        }
        else {
            // saveConfigAndNotify will trigger eepromREAD and in turn call back the accelerometer gain validation
            // that will set ENABLE_STATE(ACCELEROMETER_CALIBRATED) if all is good
            saveConfigAndNotify();
            //Recompute all coeffs
            updateAccCoefficients();
        }
```

- Offset dihitung dengan *sphere fit* (mencocokkan bola) dari 6 titik. Rumusnya di [Matematika](#kalibrasi-acc-6-posisi-offset-dari-sphere-fit).
- Offset dibulatkan dan disimpan sebagai `acczero_x/y/z` (LSB).
- Setiap sampel dikurangi offset, lalu gain dihitung sehingga panjang vektor terkoreksi = 1 g. Gain disimpan sebagai `accgain_x/y/z` = gain × 4096 (jadi 4096 berarti gain 1,0).
- Jika berhasil, `saveConfigAndNotify()` menyimpan ke EEPROM. Pembacaan ulang konfigurasi memanggil `accSetCalibrationValues()` (`src/main/fc/config.c:334`). Fungsi ini menyalakan state `ACCELEROMETER_CALIBRATED` jika nilainya bukan default:

```c
// src/main/sensors/acceleration.c:652-662
void accSetCalibrationValues(void)
{
    if (!ARMING_FLAG(SIMULATOR_MODE_SITL) &&
        ((accelerometerConfig()->accZero.raw[X] == 0) && (accelerometerConfig()->accZero.raw[Y] == 0) && (accelerometerConfig()->accZero.raw[Z] == 0) &&
        (accelerometerConfig()->accGain.raw[X] == 4096) && (accelerometerConfig()->accGain.raw[Y] == 4096) &&(accelerometerConfig()->accGain.raw[Z] == 4096))) {
        DISABLE_STATE(ACCELEROMETER_CALIBRATED);
    }
    else {
        ENABLE_STATE(ACCELEROMETER_CALIBRATED);
    }
}
```

Jika acc belum terkalibrasi dan ada mode yang butuh acc (ANGLE, HORIZON, mode navigasi, failsafe selain DROP, dan lainnya, `src/main/fc/fc_core.c:130-143`), arming diblokir dengan `ARMING_DISABLED_ACCELEROMETER_NOT_CALIBRATED` (`src/main/fc/fc_core.c:292-297`).

**Temuan: validasi hasil tidak pernah gagal.** `calFailed` dimaksudkan menangkap hasil NaN/Inf dari solver. Tetapi pemeriksaannya memakai `&&`:

```c
// src/main/common/maths.c:492-502
bool sensorCalibrationValidateResult(const float result[3])
{
    // Validate that result is not INF and not NAN
    for (int i = 0; i < 3; i++) {
        if (isnan(result[i]) && isinf(result[i])) {
            return false;
        }
    }

    return true;
}
```

Sebuah angka tidak mungkin NaN **dan** Inf sekaligus, jadi kondisi itu tidak pernah benar dan fungsi selalu mengembalikan `true`. Jika matriks singular (mis. keenam posisi diambil hampir sama), NaN bisa lolos. `lrintf(NaN)` lalu disimpan sebagai offset/gain. Dalam praktik ini jarang terjadi, karena `getPrimaryAxisIndex` memaksa keenam posisi berbeda.

### Jalur baca akselerometer per siklus PID

```c
// src/main/sensors/acceleration.c:564-583
    if (!acc.dev.readFn(&acc.dev)) {
        return;
    }
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        accADC[axis] = acc.dev.ADCRaw[axis];
        DEBUG_SET(DEBUG_ACC, axis, accADC[axis]);
    }

    if (!ARMING_FLAG(SIMULATOR_MODE_SITL)) {
        performAcclerationCalibration();
        applyAccelerationZero();
    }

    applySensorAlignment(accADC, accADC, acc.dev.accAlign);
    applyBoardAlignment(accADC);

    // Calculate acceleration readings in G's
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        acc.accADCf[axis] = (float)accADC[axis] / acc.dev.acc_1G;
    }
```

1. `readFn` menyalin 3 angka dari scratchpad (hasil burst gyro terakhir).
2. Kalibrasi 6 posisi (jika sedang berjalan), lalu koreksi offset dan gain. `SIMULATOR_MODE_SITL` hanya aktif di simulator. Di board sungguhan cabang ini selalu jalan.
3. Orientasi sensor, lalu orientasi board. Sama dengan gyro.
4. Bagi dengan `acc_1G` (2048): satuan menjadi g.

Koreksi offset dan gain:

```c
// src/main/sensors/acceleration.c:515-523
static void applyAccelerationZero(void)
{
    float tmp[XYZ_AXIS_COUNT];

    //Apply zero
    arm_sub_f32(accADC, fAccZero, tmp, XYZ_AXIS_COUNT);
    //Apply gain
    arm_mult_f32(tmp, fAccGain, accADC, XYZ_AXIS_COUNT);
}
```

dengan koefisien dari setting:

```c
// src/main/sensors/acceleration.c:113-122
static void updateAccCoefficients(void) {

    for (uint8_t i = 0; i < XYZ_AXIS_COUNT; i++) {
        //Float zero
        fAccZero[i] = (float)accelerometerConfig()->accZero.raw[i];
        //Float gain
        fAccGain[i] = (float)accelerometerConfig()->accGain.raw[i] / 4096.0f;
    }

}
```

Sesudah itu `accUpdate()` menghitung *clipping* (|a| > 15,9 g pada sumbu mana pun, `src/main/sensors/acceleration.h:30`, `src/main/sensors/acceleration.c:586-592`) dan tingkat getaran (PT1 5 Hz dan 2 Hz, `src/main/sensors/acceleration.c:594-603`), lalu menjalankan LPF acc (`src/main/sensors/acceleration.c:605-614`). LPF acc memakai Δt = `looptime` karena `accInit` menerima `getLooptime()` (`src/main/sensors/initialisation.c:55`, `src/main/sensors/acceleration.c:676`). Pemakaian acc oleh estimator sikap dibahas di [bab 03](03-estimasi-sikap-imu.md).

### I2C dan MPU6050 di build ESP32

INAV mendukung IMU di I2C hanya untuk beberapa chip, mis. MPU6500 jika target mendefinisikan `MPU6500_I2C_BUS` (`src/main/target/common_hardware.c:36-42`). Jalurnya sama: `busReadBuf` memilih cabang I2C (`src/main/drivers/bus.c:356-361`). Kecepatan bus I2C diatur `i2c_speed`, default 400 kHz (`src/main/fc/settings.yaml:3924-3928`). Deskripsi setting itu sendiri memperingatkan bahwa clock I2C yang lebih rendah mungkin butuh `looptime` lebih besar.

MPU6050 (hanya I2C, maksimum 400 kHz menurut datasheet) punya peta register yang sama dengan MPU6000. Perbedaannya untuk loop kontrol:

| | MPU6000 di INAV (SPI) | MPU6050 di ESP32 (I2C 400 kHz) |
|---|---|---|
| Clock bus | 21 MHz (F4 SPI1, `src/main/drivers/bus_spi.c:68`) | 400 kHz |
| Waktu burst 14 byte, hanya waktu bit | ≈ 5,7 µs | ≈ 390 µs |
| Waktu baca gyro saja (6 byte) | ≈ 2,7 µs | ≈ 205 µs |
| Laju sampel maksimum chip | 8 kHz (DLPF 256 Hz) | 8 kHz jika DLPF mati, 1 kHz jika DLPF aktif (datasheet) |
| Burst 14 byte maksimum per detik, jika bus 100% sibuk | ~175.000 | ~2.580 |

Perhitungannya ada di [Matematika](#waktu-baca-per-sampel-spi-vs-i2c). Intinya: dengan I2C 400 kHz, laju 4000 Hz seperti INAV **mustahil** secara fisik (390 µs > 250 µs). Pada loop 1000 Hz, satu burst 14 byte sudah memakan ~39% periode jika ditunggu secara blocking.

Satu jebakan saat menyalin urutan init INAV ke MPU6050: INAV menulis `BIT_I2C_IF_DIS` ke `USER_CTRL` (`src/main/drivers/accgyro/accgyro_mpu6000.c:90-92`) untuk mematikan antarmuka I2C MPU6000 (agar SPI bersih). Menurut register map MPU6050, bit ini harus selalu ditulis 0 pada MPU6050, karena I2C adalah satu-satunya antarmukanya. Jangan salin baris ini.

## Matematika

### Skala gyro: dari LSB ke deg/s

ADC gyro 16 bit bertanda memetakan range penuh ±FS ke ±2^15 LSB:

$$ S = \frac{2^{15}}{FS} = \frac{32768}{2000\ \text{deg/s}} = 16{,}384\ \text{LSB per deg/s} $$

Datasheet membulatkannya menjadi 16,4. INAV memakai angka datasheet (`src/main/drivers/accgyro/accgyro_mpu6000.c:210`):

$$ \omega_\text{deg/s} = (r - z)\cdot k,\qquad k = \frac{1}{16{,}4} = 0{,}06098\ \frac{\text{deg/s}}{\text{LSB}} $$

dengan `r` = `gyroADCRaw` (LSB), `z` = `gyroZero` (LSB), `k` = `gyroDev->scale`. Perkalian ini adalah `arm_scale_f32(gyroADCtmp, gyroDev->scale, ...)` (`src/main/sensors/gyro.c:452`).

Akibat angka-angka ini:
- Resolusi: 1 LSB = 0,061 deg/s.
- Laju maksimum yang terbaca: 32767 / 16,4 = 1998 deg/s.
- Selisih 16,4 vs 16,384 = 0,1% kesalahan skala. Ini tidak berarti apa-apa untuk PID (setara mengubah gain 0,1%).

Untuk estimator sikap: ω (rad/s) = ω (deg/s) × π/180 (`src/main/sensors/gyro.c:420`).

Pilihan FS lain di chip MPU (dari datasheet, untuk membandingkan dengan kode Anda):

| `FS_SEL` (bit 4:3 `GYRO_CONFIG`) | Range | LSB per deg/s | k (deg/s per LSB) |
|---|---|---|---|
| 0 (nilai saat power-on) | ±250 deg/s | 131 | 0,00763 |
| 1 | ±500 deg/s | 65,5 | 0,01527 |
| 2 | ±1000 deg/s | 32,8 | 0,03049 |
| 3 (INAV) | ±2000 deg/s | 16,4 | 0,06098 |

Jika register diset ke satu baris tetapi kode membagi dengan angka dari baris lain, semua laju salah dengan faktor tetap. Contoh: register FS_SEL = 3 tetapi kode membagi 131 berarti laju terbaca 8 kali terlalu kecil, setara dengan semua gain PID dikali 1/8. Kebalikannya, FS_SEL = 0 tetapi kode membagi 16,4: laju 8 kali terlalu besar, dan sensor sudah mentok di 250 deg/s.

### Skala akselerometer: dari LSB ke g

Dengan FS ±16 g: `acc_1G` = 2^15 / 16 = 2048 LSB per g, sama dengan `512 * 4` di `src/main/drivers/accgyro/accgyro_mpu6000.c:125`. Rumus lengkap per sumbu (sebelum rotasi):

$$ a_\text{g} = \frac{(r - z_a)\cdot G}{2048},\qquad G = \frac{\texttt{accgain}}{4096} $$

dengan `z_a` = `acczero` (LSB) dan `accgain` = 4096 untuk gain 1,0 (`src/main/sensors/acceleration.c:117-119`, `src/main/sensors/acceleration.c:582`). Ke cm/s²: kalikan dengan `GRAVITY_CMSS` = 980,665 (`src/main/sensors/acceleration.h:27`, `src/main/sensors/acceleration.c:530`).

### Rotasi orientasi sensor

Setiap opsi `CWxx` adalah matriks permutasi bertanda. Dari kode `applySensorAlignment` (`src/main/sensors/boardalignment.c:119-161`):

$$
\text{CW90}: \begin{bmatrix}x'\\y'\\z'\end{bmatrix} = \begin{bmatrix}0&1&0\\-1&0&0\\0&0&1\end{bmatrix}\begin{bmatrix}x\\y\\z\end{bmatrix},\qquad
\text{CW180\_FLIP}: \begin{bmatrix}x'\\y'\\z'\end{bmatrix} = \begin{bmatrix}1&0&0\\0&-1&0\\0&0&-1\end{bmatrix}\begin{bmatrix}x\\y\\z\end{bmatrix}
$$

Varian tanpa FLIP adalah rotasi murni di sekitar Z (determinan +1). Varian FLIP adalah rotasi 180° di sekitar sumbu X atau Y, digabung dengan rotasi Z. Semua varian FLIP juga mempertahankan determinan +1, jadi tidak ada yang menjadi cermin. Ini penting: frame tetap *right-handed* (aturan tangan kanan), sehingga gyro dan acc tetap konsisten satu sama lain.

### Rotasi orientasi board

`rotationMatrixFromAngles` membangun matriks dari sudut roll φ, pitch θ, yaw ψ (dalam radian, dari decidegree: `DECIDEGREES_TO_RADIANS(a) = a/10 × π/180`, `src/main/common/maths.h:53`):

```c
// src/main/common/maths.c:235-261
void rotationMatrixFromAngles(fpMat3_t * rmat, const fp_angles_t * angles)
{
    float cosx, sinx, cosy, siny, cosz, sinz;
    float coszcosx, sinzcosx, coszsinx, sinzsinx;

    cosx = cos_approx(angles->angles.roll);
    sinx = sin_approx(angles->angles.roll);
    cosy = cos_approx(angles->angles.pitch);
    siny = sin_approx(angles->angles.pitch);
    cosz = cos_approx(angles->angles.yaw);
    sinz = sin_approx(angles->angles.yaw);

    coszcosx = cosz * cosx;
    sinzcosx = sinz * cosx;
    coszsinx = sinx * cosz;
    sinzsinx = sinx * sinz;

    rmat->m[0][X] = cosz * cosy;
    rmat->m[0][Y] = -cosy * sinz;
    rmat->m[0][Z] = siny;
    rmat->m[1][X] = sinzcosx + (coszsinx * siny);
    rmat->m[1][Y] = coszcosx - (sinzsinx * siny);
    rmat->m[1][Z] = -sinx * cosy;
    rmat->m[2][X] = (sinzsinx) - (coszcosx * siny);
    rmat->m[2][Y] = (coszsinx) + (sinzcosx * siny);
    rmat->m[2][Z] = cosy * cosx;
}
```

Jika dikalikan, elemen-elemen ini persis sama dengan

$$ M = R_x(\varphi)\,R_y(\theta)\,R_z(\psi) $$

dengan $R_x, R_y, R_z$ matriks rotasi standar. Contoh: baris 0 dari $R_x R_y R_z$ adalah $[\cos\theta\cos\psi,\ -\cos\theta\sin\psi,\ \sin\theta]$, sama dengan `m[0][X..Z]`.

Tetapi `rotationMatrixRotateVector` mengalikan dengan **transpos** M. Perhatikan indeksnya: `r.x` memakai kolom 0 (`m[0][0]`, `m[1][0]`, `m[2][0]`):

```c
// src/main/common/vector.h:58-68
static inline fpVector3_t * rotationMatrixRotateVector(fpVector3_t * result, const fpVector3_t * a, const fpMat3_t * rmat)
{
    fpVector3_t r;

    r.x = rmat->m[0][0] * a->x + rmat->m[1][0] * a->y + rmat->m[2][0] * a->z;
    r.y = rmat->m[0][1] * a->x + rmat->m[1][1] * a->y + rmat->m[2][1] * a->z;
    r.z = rmat->m[0][2] * a->x + rmat->m[1][2] * a->y + rmat->m[2][2] * a->z;

    *result = r;
    return result;
}
```

Jadi rotasi board yang diterapkan adalah

$$ v' = M^\top v = R_z(-\psi)\,R_y(-\theta)\,R_x(-\varphi)\,v $$

yaitu kebalikan dari rotasi pemasangan board: "board diputar ψ, maka bacaannya diputar balik −ψ". Cek dengan yaw 90° (`align_board_yaw = 900` decidegree): $R_z(-90°)$ memberi $(x', y', z') = (y, -x, z)$, sama persis dengan `CW90_DEG`. Kedua mekanisme konsisten.

### Kalibrasi gyro: rata-rata dan uji gerak

Untuk sumbu i dan N sampel selama jendela T = 2000 ms:

$$ z_i = \frac{1}{N}\sum_{n=1}^{N} r_{i,n},\qquad
s_i = \sqrt{\frac{1}{N-1}\sum_{n=1}^{N}(r_{i,n}-\bar r_i)^2} $$

Diterima jika $s_i \le 32$ LSB untuk ketiga sumbu (`src/main/common/calibration.c:156-162`). Pembagi $N-1$ (standar deviasi sampel) ada di `devVariance` (`src/main/common/maths.c:209`).

Dalam satuan fisik: 32 LSB × 0,061 = **1,95 deg/s** standar deviasi. Sebagai pembanding dari datasheet MPU6000: kerapatan noise gyro 0,005 deg/s/√Hz. Pada bandwidth 256 Hz, itu ≈ 0,005 × √256 = 0,08 deg/s rms ≈ 1,3 LSB. Jadi ambangnya ~25 kali noise diam. Ambang ini tidak terpicu oleh noise atau getaran meja, tetapi terpicu jika quad diangkat atau disenggol.

Presisi offset yang dihasilkan: kesalahan baku rata-rata = $s/\sqrt N$ ≈ 1,3 / √8000 ≈ 0,015 LSB, jauh di bawah 1 LSB. Kesalahan yang tersisa didominasi oleh perubahan bias karena suhu setelah kalibrasi, bukan oleh noise.

Laju N: $N \approx T \cdot f_\text{gyro} = 2\ \text{s} \times 4000\ \text{Hz} = 8000$ sampel.

### Kenapa offset salah membuat quad berputar sendiri

PID menghitung `rateError = rateTarget - gyroRate` (`src/main/flight/pid.c:848`). Misalkan sisa bias gyro b (deg/s): gyro membaca ω_ukur = ω_nyata + b. Di mode rate dengan stick di tengah, rateTarget = 0. Suku I mendorong error rata-rata ke nol, jadi dalam keadaan tunak ω_ukur = 0, sehingga

$$ \omega_\text{nyata} = -b $$

Quad **berputar terus** dengan laju −b. Bias 1 deg/s berarti 60° per menit pada sumbu itu. Bias 20 deg/s (toleransi awal chip tanpa kalibrasi) berarti satu putaran penuh setiap 18 detik. Di mode angle, estimator sikap mengintegrasikan bias menjadi kemiringan palsu yang hanya dikoreksi pelan oleh acc (dibahas di [bab 03](03-estimasi-sikap-imu.md)).

### Kalibrasi acc 6 posisi: offset dari sphere fit

Saat diam, akselerometer ideal mengukur vektor gravitasi dengan panjang tetap. Jadi keenam titik rata-rata $s_k$ (k = 1..6) berada di permukaan bola dengan pusat $b$ (offset) dan jari-jari $R$:

$$ \lVert s_k - b\rVert^2 = R^2 $$

Diuraikan:

$$ s_k\!\cdot\! s_k = 2\,b\!\cdot\! s_k + (R^2 - \lVert b\rVert^2) $$

Ini **linear** terhadap $\beta = [2b_x,\ 2b_y,\ 2b_z,\ R^2-\lVert b\rVert^2]^\top$, dengan baris regresi $x_k = [s_{k,x}, s_{k,y}, s_{k,z}, 1]$ dan target $y_k = \lVert s_k\rVert^2$. Solusi kuadrat terkecil memenuhi persamaan normal $X^\top X\,\beta = X^\top y$. Kode menjumlahkan persis dua matriks itu:

```c
// src/main/common/maths.c:392-419
void sensorCalibrationPushSampleForOffsetCalculation(sensorCalibrationState_t * state, float sample[3])
{
    state->XtX[0][0] += sample[0] * sample[0];
    state->XtX[0][1] += sample[0] * sample[1];
    state->XtX[0][2] += sample[0] * sample[2];
    state->XtX[0][3] += sample[0];

    state->XtX[1][0] += sample[1] * sample[0];
    state->XtX[1][1] += sample[1] * sample[1];
    state->XtX[1][2] += sample[1] * sample[2];
    state->XtX[1][3] += sample[1];

    state->XtX[2][0] += sample[2] * sample[0];
    state->XtX[2][1] += sample[2] * sample[1];
    state->XtX[2][2] += sample[2] * sample[2];
    state->XtX[2][3] += sample[2];

    state->XtX[3][0] += sample[0];
    state->XtX[3][1] += sample[1];
    state->XtX[3][2] += sample[2];
    state->XtX[3][3] += 1;

    float squareSum = (sample[0] * sample[0]) + (sample[1] * sample[1]) + (sample[2] * sample[2]);
    state->XtY[0] += sample[0] * squareSum;
    state->XtY[1] += sample[1] * squareSum;
    state->XtY[2] += sample[2] * squareSum;
    state->XtY[3] += squareSum;
}
```

- `XtX[i][j]` += $x_{k,i}\,x_{k,j}$, dengan $x_{k,3} = 1$.
- `XtY[i]` += $x_{k,i}\cdot\lVert s_k\rVert^2$ (`squareSum`).

Lalu sistem 4×4 diselesaikan dengan dekomposisi LU (`sensorCalibration_gaussLR`, substitusi maju dan mundur, `src/main/common/maths.c:434-490`), dan offset = β/2:

```c
// src/main/common/maths.c:504-514
bool sensorCalibrationSolveForOffset(sensorCalibrationState_t * state, float result[3])
{
    float beta[4];
    sensorCalibration_SolveLGS(state->XtX, beta, state->XtY);

    for (int i = 0; i < 3; i++) {
        result[i] = beta[i] / 2;
    }

    return sensorCalibrationValidateResult(result);
}
```

Dengan 6 titik dan 4 parameter, fit ini *overdetermined* (persamaan lebih banyak dari parameter), jadi noise kecil di tiap posisi dirata-ratakan.

### Kalibrasi acc 6 posisi: gain per sumbu

Setelah offset dikurangi, $u_k = s_k - b$. Kita cari gain $g_j$ per sumbu sehingga vektor terkoreksi punya panjang 1 g:

$$ \sum_{j\in\{x,y,z\}} \left(\frac{u_{k,j}}{1G}\right)^2 g_j^2 = 1 $$

Ini linear terhadap $\beta_j = g_j^2$. Kode mengelompokkan 6 sampel menjadi 3 pasang (`axis / 2`: posisi 0-1, 2-3, 4-5) dan menjumlahkan tiap pasang menjadi satu persamaan:

```c
// src/main/common/maths.c:421-432
void sensorCalibrationPushSampleForScaleCalculation(sensorCalibrationState_t * state, int axis, float sample[3], int target)
{
    for (int i = 0; i < 3; i++) {
        float scaledSample = (float)sample[i] / (float)target;
        state->XtX[axis][i] += scaledSample * scaledSample;
        state->XtX[3][i] += scaledSample * scaledSample;
    }

    state->XtX[axis][3] += 1;
    state->XtY[axis] += 1;
    state->XtY[3] += 1;
}
```

Dengan $A_{pj} = \sum_{k\in\text{pasang }p}(u_{k,j}/1G)^2$, sistem 4×4 yang terbentuk adalah:

$$
\begin{aligned}
\textstyle\sum_j A_{pj}\,\beta_j + 2\,\beta_3 &= 2 \qquad (p = 0,1,2)\\
\textstyle\sum_j \big(\sum_p A_{pj}\big)\beta_j + 0\cdot\beta_3 &= 6
\end{aligned}
$$

Baris ke-4 adalah jumlah tiga baris pertama, kecuali koefisien $\beta_3$. Mengurangkan keduanya memberi $6\beta_3 = 0$, jadi $\beta_3 = 0$. Sisanya adalah sistem 3×3 eksak: **untuk setiap pasang posisi yang berlawanan, rata-rata kuadrat panjang vektor terkoreksi = 1 g²**. Gain = $\sqrt{\beta_j}$ (`src/main/common/maths.c:516-526`), disimpan × 4096.

Contoh angka: sumbu Z membaca +2100 LSB saat atas dan −1990 LSB saat bawah, sumbu lain ≈ 0. Offset Z = (2100 + (−1990)) / 2 = 55 LSB. Setelah offset: ±2045 LSB. Gain Z = 2048 / 2045 = 1,0015, disimpan `accgain_z` = 4102.

### Waktu baca per sampel: SPI vs I2C

**SPI (MPU6000, INAV):** 1 byte alamat + 14 byte data = 15 byte = 120 clock. Pada 21 MHz: 120 / 21×10⁶ = **5,7 µs** waktu bit murni. Polling per byte menambah sedikit overhead, jadi realistisnya beberapa µs lebih. Gyro saja (1 + 6 byte = 56 clock) = 2,7 µs. Pemakaian bus pada 4000 Hz: 4000 × 120 bit = 480 kbit/s, yaitu 2,3% kapasitas 21 Mbit/s.

**I2C 400 kHz (MPU6050):** setiap byte = 8 bit + 1 ACK = 9 clock. Burst read register:
- START + alamat-tulis (9) + nomor register (9) + repeated START + alamat-baca (9) = 27 clock
- 14 byte data × 9 = 126 clock
- STOP, plus START/repeated START ≈ 2-3 clock

Total ≈ 155 clock × 2,5 µs = **≈ 390 µs**. Gyro saja: 27 + 54 + ~2 ≈ 83 clock ≈ **205 µs**. Laju burst maksimum teoretis jika bus 100% sibuk: 1 / 390 µs ≈ 2580 per detik. Itu sebelum overhead driver I2C ESP-IDF, yang menambah puluhan sampai ratusan µs per transaksi, tergantung API (*blocking* dengan FreeRTOS, atau polling).

| Laju loop | Periode | % periode untuk burst 14 byte I2C 400 kHz | % untuk SPI 21 MHz |
|---|---|---|---|
| 500 Hz | 2000 µs | 20% | 0,3% |
| 1000 Hz | 1000 µs | 39% | 0,6% |
| 2000 Hz | 500 µs | 78% | 1,1% |
| 4000 Hz | 250 µs | 156% (mustahil) | 2,3% |

## Bedah kode

Bagian ini merangkum jejak lengkap satu sampel gyro dan satu sampel acc. Setiap fungsi sudah dikutip di Konsep. Di sini urutannya ditulis dengan nomor baris, supaya bisa diikuti langsung di source.

### Init (sekali, saat boot)

1. `sensorsAutodetect()` memanggil `gyroInit()` (`src/main/sensors/initialisation.c:51`).
2. `gyroInit()` mengosongkan struct `gyro`, mendeteksi chip (`src/main/sensors/gyro.c:315`), lalu mengisi permintaan LPF 256 Hz dan periode 250 µs (`src/main/sensors/gyro.c:328-330`).
3. `initFn` = `mpu6000AccAndGyroInit`: memilih baris tabel (`src/main/drivers/accgyro/accgyro_mpu6000.c:74-75`), reset chip dan delay 2 × 150 ms (`src/main/drivers/accgyro/accgyro_mpu6000.c:79-84`), clock PLL dari gyro Z (`src/main/drivers/accgyro/accgyro_mpu6000.c:86-88`), lalu menulis register (`src/main/drivers/accgyro/accgyro_mpu6000.c:97-112`), dan menaikkan SPI ke FAST (`src/main/drivers/accgyro/accgyro_mpu6000.c:114`).
4. `gyro.targetLooptime` = laju aktual dari driver (`src/main/sensors/gyro.c:334`), lalu filter disiapkan (`src/main/sensors/gyro.c:336`).
5. `accInit(getLooptime())` (`src/main/sensors/initialisation.c:55`): deteksi acc lewat magic number, `acc_1G` = 2048 (`src/main/sensors/acceleration.c:306-307`), filter acc dan koefisien offset/gain (`src/main/sensors/acceleration.c:310-311`).
6. `initBoardAlignment()` (`src/main/fc/fc_init.c:500`).
7. `gyroStartCalibration()` (`src/main/fc/fc_init.c:653`): jendela 2000 ms dimulai.

### Satu sampel gyro (task GYRO, setiap 250 µs)

| # | Apa | Satuan sesudahnya | Rujukan |
|---|---|---|---|
| 1 | `taskGyro` → `gyroUpdate()` | | `src/main/fc/fc_core.c:855` |
| 2 | `readFn` → SPI burst 14 byte dari 0x3B, `reg \| 0x80` | byte | `src/main/drivers/accgyro/accgyro_mpu.c:78`, `src/main/drivers/bus.c:350` |
| 3 | big-endian → `int16_t` → `float` | LSB (sumbu chip) | `src/main/drivers/accgyro/accgyro_mpu.c:88-90` |
| 4a | (kalibrasi) kumpulkan sampel, keluarkan 0 | deg/s = 0 | `src/main/sensors/gyro.c:455-463` |
| 4b | kurangi `gyroZero` | LSB (sumbu chip) | `src/main/sensors/gyro.c:445` |
| 5 | orientasi sensor (`CWxx`) | LSB (sumbu board) | `src/main/sensors/gyro.c:448` |
| 6 | orientasi board (`align_board_*`), dibulatkan | LSB (sumbu frame) | `src/main/sensors/gyro.c:449`, `src/main/sensors/boardalignment.c:107-109` |
| 7 | × 1/16,4 | deg/s | `src/main/sensors/gyro.c:452` |
| 8 | salin ke `gyroRaw`, PT1 anti-aliasing | deg/s | `src/main/sensors/gyro.c:570-577` (bab 02) |

### Satu sampel acc (task PID, setiap 500 µs)

| # | Apa | Satuan sesudahnya | Rujukan |
|---|---|---|---|
| 1 | `imuUpdateAccelerometer()` → `accUpdate()` | | `src/main/fc/fc_core.c:957`, `src/main/flight/imu.c:919` |
| 2 | salin dari scratchpad (tanpa bus) | LSB (sumbu chip) | `src/main/drivers/accgyro/accgyro_mpu.c:101-105` |
| 3 | kalibrasi 6 posisi (jika aktif) | | `src/main/sensors/acceleration.c:573` |
| 4 | (r − acczero) × accgain/4096 | LSB terkoreksi | `src/main/sensors/acceleration.c:520-522` |
| 5 | orientasi sensor + board | LSB (sumbu frame) | `src/main/sensors/acceleration.c:577-578` |
| 6 | ÷ 2048 | g | `src/main/sensors/acceleration.c:582` |
| 7 | deteksi clip, getaran, LPF, notch | g | `src/main/sensors/acceleration.c:586-614` |

Catatan: jalur acc memakai `accADC[]` statis (`src/main/sensors/acceleration.c:74`) sebagai buffer kerja, termasuk untuk `getPrimaryAxisIndex(accADC)` saat stick/MSP memulai kalibrasi. Pada saat itu `accADC` berisi nilai **sesudah** koreksi dan rotasi dari siklus terakhir, bukan nilai mentah (`src/main/sensors/acceleration.c:367`). `getPrimaryAxisIndex` lalu menerapkan `accAlign` **sekali lagi** (`src/main/sensors/acceleration.c:346`). Jadi jalur *start* melihat orientasi sensor dua kali plus orientasi board. Sebaliknya, jalur *pengumpulan* melihat nilai mentah + orientasi sensor satu kali, karena `accADC` baru diisi ulang dari chip (`src/main/sensors/acceleration.c:568`) sebelum `performAcclerationCalibration()` (`src/main/sensors/acceleration.c:573`) dan baru dirotasi sesudahnya (`src/main/sensors/acceleration.c:577-578`). Akibatnya:

- **Aman** hanya untuk orientasi sensor tanpa FLIP (`CW0/90/180/270_DEG`) **dan** `align_board_roll/pitch` = 0. Rotasi Z yang diterapkan dua kali tidak mengubah tanda Z, jadi indeks 0 ("Top+up") tetap terbaca benar.
- **Salah** untuk target dengan `*_FLIP` (40 file `target.h` di 9.1.0, mis. `src/main/target/MATEKF405SE/target.h:47` `CW0_DEG_FLIP`, `src/main/target/TBS_LUCID_H7_V3/target.h:106-107`). Setiap varian FLIP yang diterapkan dua kali membatalkan pembalikan Z, sehingga board yang dipegang atas-menghadap-atas terbaca indeks 1. Hal yang sama terjadi pada board yang dipasang terbalik lewat `align_board_roll/pitch`, karena jalur start ikut melihat rotasi board sedangkan jalur pengumpulan tidak.
- Dampaknya ada di gerbang start (`src/main/sensors/acceleration.c:374-389`). Jika acc sudah terkalibrasi, start dari posisi atas ditolak. Kalibrasi ulang hanya bisa dimulai saat board dipegang **terbalik**, dan data lama di-reset di posisi itu. Klasifikasi saat pengumpulan tetap benar, jadi sampel yang tersimpan tidak salah tempat.

Ini kejanggalan laten kedua di INAV 9.1.0, setelah validasi NaN/Inf di atas.

## Setting terkait

Semua default dari `src/main/fc/settings.yaml` di 9.1.0. Daftar lengkap: [docs/Settings.md INAV](../../inav-src/docs/Settings.md).

| Setting CLI | Default | Satuan | Efek di kode |
|---|---|---|---|
| `init_gyro_cal` | `ON` | (on/off) | `OFF`: kalibrasi boot dilewati, offset diambil dari `gyro_zero_*` (`src/main/sensors/gyro.c:431-438`). Default: `src/main/fc/settings.yaml:339-343`. |
| `gyro_zero_x/y/z` | 0 | LSB mentah gyro (1 LSB = 0,061 deg/s) | Offset nol jika `init_gyro_cal = OFF`. Ditimpa otomatis setiap kalibrasi selesai (`src/main/fc/config.c:526-531`). Default: `src/main/fc/settings.yaml:344-361`. |
| `align_board_roll` / `_pitch` / `_yaw` | 0 | decidegree (0,1°), rentang −1800..3600 | Matriks rotasi board (`src/main/sensors/boardalignment.c:64-68`). Semua nol = rotasi dilewati (`src/main/sensors/boardalignment.c:100-102`). Default: `src/main/fc/settings.yaml:958-975`. |
| `acc_hardware` | `AUTO` | (pilihan) | Chip acc yang dideteksi (`src/main/sensors/acceleration.c:302`). Default: `src/main/fc/settings.yaml:462-465`. |
| `acczero_x/y/z` | 0 | LSB mentah acc (2048 LSB = 1 g) | Offset acc (`src/main/sensors/acceleration.c:117`). Ditulis oleh kalibrasi 6 posisi (`src/main/sensors/acceleration.c:471-473`). Default: `src/main/fc/settings.yaml:482-499`. |
| `accgain_x/y/z` | 4096 | gain × 4096 (4096 = 1,0), rentang 1..8192 | Gain acc (`src/main/sensors/acceleration.c:119`). Ditulis oleh kalibrasi (`src/main/sensors/acceleration.c:495-497`). Default: `src/main/fc/settings.yaml:500-517`. |
| `acc_lpf_hz` | 15 Hz | Hz | LPF acc pada laju PID, Δt = `looptime` (`src/main/sensors/acceleration.c:668-687`). Default: `src/main/fc/settings.yaml:466-470`. |
| `acc_lpf_type` | `BIQUAD` | (pilihan) | Jenis LPF acc (`src/main/sensors/acceleration.c:670-686`). Default: `src/main/fc/settings.yaml:471-475`. |
| `acc_notch_hz` | 0 (mati) | Hz | Notch acc (`src/main/sensors/acceleration.c:699-705`). Default: `src/main/fc/settings.yaml:452-456`. |
| `i2c_speed` | `400KHZ` | kHz | Clock bus I2C, hanya relevan untuk sensor I2C. Default: `src/main/fc/settings.yaml:3924-3928`. |

Yang **bukan** setting, tetapi konstanta yang di-compile:
- Full-scale gyro ±2000 deg/s dan acc ±16 g (`src/main/drivers/accgyro/accgyro_mpu6000.c:103`, `src/main/drivers/accgyro/accgyro_mpu6000.c:107`).
- Skala gyro 1/16,4 deg/s per LSB (`src/main/drivers/accgyro/accgyro_mpu6000.c:210`), `acc_1G` = 2048 LSB/g (`src/main/drivers/accgyro/accgyro_mpu6000.c:125`).
- DLPF chip 256 Hz dan laju gyro 4000 Hz (`src/main/sensors/gyro.c:328-330`, `src/main/fc/config.h:32`).
- Orientasi chip (`IMU_*_ALIGN` di `target.h`, `src/main/target/common_hardware.c:33`).
- Jendela kalibrasi gyro 2000 ms, ambang 32 LSB (1,95 deg/s), jendela acc 500 ms (`src/main/sensors/sensors.h:44-46`), ambang acc 0,05 g (`src/main/sensors/acceleration.c:392`).

## Yang dicek di firmware Anda

Kode firmware ESP32 Anda belum tersedia, jadi daftar ini generik. Setiap butir menyebut apa yang diukur, angka INAV sebagai pembanding, dan cara mengukurnya di ESP32.

1. **Jenis bus dan waktu baca per sampel (µs).**
   - *Pembanding INAV:* SPI 21 MHz, burst 14 byte ≈ 6 µs, blocking (`src/main/drivers/bus_spi.c:68`, `src/main/drivers/accgyro/accgyro_mpu.c:78`).
   - *Cara ukur:* bungkus fungsi baca IMU dengan `int64_t t0 = esp_timer_get_time();` ... `dt = esp_timer_get_time() - t0;`. Kumpulkan 1000 nilai ke array (tanpa `printf` di dalam loop), lalu cetak min/rata-rata/maks. Atau toggle GPIO di awal dan akhir baca, lalu ukur dengan logic analyzer. Logic analyzer di pin SCL/SDA juga menunjukkan clock I2C yang sebenarnya.
   - *Angka harapan:* MPU6050 di I2C 400 kHz, burst 14 byte: ≥ 390 µs (batas fisik). Jika terukur ≈ 1,5 ms, bus jalan di 100 kHz (default banyak contoh Arduino `Wire`). Jika I2C Anda di 100 kHz, waktunya 4 kali lipat: ≈ 1,55 ms untuk 14 byte.
   - *Patokan (rekomendasi penulis, bukan angka INAV):* waktu baca maks ≤ 25% periode loop. Pada loop 1000 Hz itu ≤ 250 µs, sehingga I2C 400 kHz hanya muat untuk baca gyro saja (6 byte, ~205 µs), tidak untuk burst 14 byte.

2. **Laju sampel gyro ≥ laju loop.**
   - *Pembanding INAV:* gyro 4000 Hz = 2 kali PID 2000 Hz (`src/main/drivers/accgyro/accgyro_mpu.c:48`, `src/main/fc/settings.yaml:240`).
   - *Cara cek register:* baca `CONFIG` (0x1A) dan `SMPLRT_DIV` (0x19) setelah init. Laju internal = 8000 Hz jika `DLPF_CFG` (bit 2:0) = 0 atau 7, selain itu 1000 Hz. Laju output = laju internal / (1 + `SMPLRT_DIV`). Contoh: `DLPF_CFG` = 3 (42 Hz, setting umum di contoh MPU6050) dan `SMPLRT_DIV` = 0 memberi 1000 Hz, plus delay DLPF ≈ 4,8 ms (datasheet). Delay ini besar untuk loop rate.
   - *Cara cek empiris:* selama 10 detik dengan motor berputar (tanpa propeller), hitung berapa kali triple gyro (x, y, z) mentah **persis sama** dengan sampel sebelumnya. Persentase sampel kembar ≈ 1 − (laju gyro / laju loop) jika laju gyro < laju loop. Target: ~0%. Jika 50%, laju gyro hanya separuh laju loop, dan suku D melihat beda 0 lalu lonjakan, berselang-seling.

3. **Full-scale dan faktor skala cocok satu sama lain.**
   - *Pembanding INAV:* `GYRO_CONFIG` = 0x18 (±2000 deg/s) dengan skala 1/16,4 (`src/main/drivers/accgyro/accgyro_mpu6000.c:103`, `src/main/drivers/accgyro/accgyro_mpu6000.c:210`). `ACCEL_CONFIG` = 0x18 (±16 g) dengan 2048 LSB/g (`src/main/drivers/accgyro/accgyro_mpu6000.c:107`, `src/main/drivers/accgyro/accgyro_mpu6000.c:125`).
   - *Cara cek:* baca balik register 0x1B dan 0x1C, lalu cocokkan dengan pembagi di kode (tabel di [Matematika](#skala-gyro-dari-lsb-ke-degs)). Lalu uji fisik: putar board tepat 90° dalam ~1 detik di atas meja, integrasikan gyro (Σ ω·Δt) pada sumbu itu. Hasil harus 90° ± 5°. Jika 11° atau 720°, skalanya salah 8 kali.
   - *Uji clip:* putar board dengan cepat menggunakan tangan. Jika nilai mentok tepat di 250 atau 500 deg/s, FS terlalu kecil untuk quad. INAV memakai 2000 deg/s.

4. **Kalibrasi gyro saat boot, dengan uji gerak.**
   - *Pembanding INAV:* jendela 2000 ms (≈ 8000 sampel pada 4000 Hz), standar deviasi per sumbu ≤ 32 LSB = 1,95 deg/s. Jika gagal, ulangi tanpa batas, dan arming diblokir selama itu (`src/main/sensors/sensors.h:44-46`, `src/main/common/calibration.c:164-173`, `src/main/fc/fc_core.c:208-211`). Selama kalibrasi, gyro dilaporkan 0.
   - *Cara cek kode:* cari loop kalibrasi di `setup()`. Jumlah sampel? Ada uji standar deviasi atau max−min? Apa yang terjadi jika uji gagal: diulang, atau offset tetap dipakai? Apakah arming dicegah sampai kalibrasi lulus?
   - *Uji fisik:* goyang board selama boot. Firmware yang benar harus menolak arming atau mengulang kalibrasi. Lalu boot dalam keadaan diam, tunggu 10 detik, dan rata-ratakan gyro terkalibrasi selama 10 detik. Hasilnya harus |rata-rata| < 0,1 deg/s per sumbu (≈ 2 LSB pada ±2000 deg/s). Sisa 1 deg/s berarti quad di mode rate berputar 60° per menit dengan stick di tengah ([Matematika](#kenapa-offset-salah-membuat-quad-berputar-sendiri)).
   - *Urutan:* pastikan offset dikurangi **sebelum** rotasi orientasi, dan dalam LSB sumbu chip, seperti INAV (`src/main/sensors/gyro.c:445-449`). Jika offset dihitung di sumbu frame tetapi dikurangi di sumbu chip (atau sebaliknya), hasilnya salah sumbu.

5. **Orientasi benar untuk ketiga sumbu.** Kesalahan tanda di satu sumbu membuat umpan balik PID menjadi positif: quad langsung terbalik saat lepas landas, atau berosilasi makin besar. Kesalahan ini tidak bisa diperbaiki dengan tuning.
   - *Pembanding INAV:* acc membaca Z = +1 g saat board datar dengan sisi atas menghadap ke atas. Itu posisi indeks 0, "Top+up" (`src/main/sensors/acceleration.c:349-351`, `src/main/sensors/acceleration.c:379`). Gyro dan acc diputar dengan rotasi yang **sama** (`src/main/sensors/gyro.c:448-449`, `src/main/sensors/acceleration.c:577-578`). Semua rotasi `CWxx` adalah rotasi sejati (determinan +1), jadi frame tetap *right-handed*.
   - *Uji 1, acc (statis):* datar → (0, 0, +1 g). Miringkan ke tiap sisi 90° → hanya satu sumbu bernilai ±1 g. Catat tanda tiap sumbu untuk hidung turun dan sisi kanan turun.
   - *Uji 2, gyro vs acc konsisten (tanpa perlu tahu konvensi):* mulai dari datar, rol pelan 90°. Untuk frame right-handed, vektor gravitasi di frame body berubah menurut $\dot f = -\omega \times f$. Dengan f = (0, 0, 1): $\dot f_y = +\omega_x$ dan $\dot f_x = -\omega_y$. Jadi selama rol, **tanda gyro X harus sama dengan tanda perubahan acc Y**. Selama pitch, **tanda gyro Y harus berlawanan dengan tanda perubahan acc X**. Integral gyro harus ≈ 90°. Jika satu aturan dilanggar, salah satu sumbu terbalik tanda atau dua sumbu tertukar. Filter komplementer atau Mahony akan melawan dirinya sendiri, dan sudut di mode angle akan melayang.
   - *Uji 3, yaw:* putar 90° searah jarum jam dilihat dari atas. Integral gyro Z harus ≈ ±90° dan tandanya cocok dengan arah yang diharapkan mixer Anda.
   - *Uji 4, tanda terhadap mixer (props off, motor menyala pelan, mode rate):* miringkan frame dengan tangan ke kanan. Motor di sisi yang **turun** harus menambah putaran, untuk melawan gerakan. Ulangi untuk hidung turun dan yaw. Ini menguji rantai penuh gyro → PID (`rateError = target − gyro`, `src/main/flight/pid.c:848`) → mixer. Jika motor sisi yang naik yang bertambah cepat, tanda sumbu itu terbalik.

6. **Baca acc dan gyro dari sampel yang sama.**
   - *Pembanding INAV:* acc, suhu, dan gyro dibaca dalam **satu** burst 14 byte (`src/main/drivers/accgyro/accgyro_mpu.c:78`), dan acc diambil dari buffer itu tanpa transaksi bus kedua (`src/main/drivers/accgyro/accgyro_mpu.c:97-109`).
   - *Cara cek:* jika kode Anda memanggil `Wire.requestFrom` dua kali (acc dan gyro terpisah) atau tiga kali (per sumbu), waktu bus naik (setiap transaksi I2C punya overhead alamat ≈ 27 clock ≈ 68 µs pada 400 kHz) dan sampel acc/gyro tidak lagi dari saat yang sama. Gabungkan menjadi satu burst dari 0x3B.

7. **Bus I2C tidak dipakai bersama secara konkuren.** INAV membaca gyro hanya dari task GYRO, satu transaksi pada satu waktu. Di ESP32, jika barometer, magnetometer, atau OLED berbagi bus I2C yang sama dengan IMU dan diakses dari task FreeRTOS lain, baca IMU bisa tertahan beberapa ms (transaksi I2C OLED bisa 20+ ms). *Cara ukur:* dari butir 1, lihat waktu baca **maksimum**. Jika maks jauh di atas rata-rata (mis. rata-rata 400 µs, maks 5000 µs), ada perebutan bus. Pindahkan IMU ke bus sendiri atau ke SPI.
