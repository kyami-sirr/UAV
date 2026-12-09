# 00 - Gambaran besar: arsitektur, main loop, dan timing

Bab ini adalah peta untuk semua bab berikutnya. Isinya: folder mana yang penting, bagaimana INAV 9.1.0 membagi kerja menjadi *task* (tugas terjadwal), bagaimana *scheduler* (penjadwal) memilih task berikutnya, seberapa cepat loop gyro dan loop PID berjalan, dan **urutan satu iterasi kontrol dari baca gyro sampai tulis motor**. Urutan itu ada di [Urutan kanonik satu iterasi](#urutan-kanonik-satu-iterasi). Bab 02, 04, 05, dan 06 merujuk ke sana dan tidak menulis ulang urutannya.

Semua path relatif terhadap `inav-src/` (INAV 9.1.0, commit e519b69). Hanya jalur multirotor (quad X) yang dibahas.

## Konsep

### Peta source tree (hanya yang dipakai dokumentasi ini)

| Folder / file | Isi | Bab yang membahas |
|---|---|---|
| `src/main/main.c` | `main()`: init lalu loop tanpa akhir yang memanggil scheduler | 00 |
| `src/main/fc/` | "flight controller core": `fc_init.c` (urutan init), `fc_tasks.c` (daftar task), `fc_core.c` (isi task gyro, PID, RX), `config.c`, `settings.yaml` (semua setting CLI dan default-nya) | 00, 09 |
| `src/main/scheduler/` | scheduler kooperatif (`scheduler.c`, `scheduler.h`) | 00 |
| `src/main/sensors/` | lapisan sensor yang tidak bergantung chip: `gyro.c`, `acceleration.c`, `barometer.c`, ... | 01, 02 |
| `src/main/drivers/accgyro/` | driver per chip IMU (MPU6000, ICM42605, BMI270, ...) | 01 |
| `src/main/common/filter.c` | implementasi filter (PT1, biquad, ...) | 02 |
| `src/main/flight/` | `pid.c`, `mixer.c`, `imu.c` (estimasi sikap), filter dinamis (`dynamic_gyro_notch.c`, `rpm_filter.c`, ...) | 02, 03, 04, 05 |
| `src/main/drivers/pwm_output.c` | keluaran motor (PWM analog, OneShot, DShot) | 06 |
| `src/main/navigation/` | estimator posisi dan controller navigasi | 07, 08 |
| `src/main/rx/` | penerima RC | 00 (sekilas) |
| `src/main/target/common.h` | konstanta umum semua board | 00 |

### Dari reset sampai loop

`main()` hanya melakukan dua hal: memanggil `init()` sekali, lalu memanggil `scheduler()` terus-menerus tanpa henti:

```c
// src/main/main.c:72-78
    while (true) {
#if defined(SITL_BUILD)
        serialProxyProcess();
#endif
        scheduler();
        processLoopback();
    }
```

Baris `while (true)` adalah satu-satunya "main loop" di INAV. Tidak ada RTOS (*real-time operating system*, sistem operasi yang bisa menyela satu tugas untuk menjalankan tugas lain). Setiap putaran, `scheduler()` memilih **paling banyak satu** task, menjalankannya sampai selesai, lalu kembali. `serialProxyProcess()` dan `processLoopback()` hanya aktif di build simulator (SITL) atau loopback, jadi pada board sungguhan loop ini praktis `scheduler(); scheduler(); ...`.

Urutan `init()` yang relevan (dicek dari `src/main/fc/fc_init.c`):

1. Konfigurasi dibaca dari EEPROM: `ensureEEPROMContainsValidData()` dan `readEEPROM()` (`src/main/fc/fc_init.c:239-241`).
2. Keluaran motor dan servo disiapkan lebih dulu, sebelum sensor: `pwmMotorAndServoInit()` (`src/main/fc/fc_init.c:324`). Kalau gagal, arming diblokir (`src/main/fc/fc_init.c:328`).
3. Deteksi sensor (`src/main/fc/fc_init.c:531`). Tanpa gyro, firmware berhenti di `failureMode` (`src/main/fc/fc_init.c:533`). Di dalamnya `gyroInit()` menentukan laju sampel gyro (dibahas di bawah).
4. Filter PID disiapkan (`pidInitFilters()`, `src/main/fc/fc_init.c:540`), lalu IMU (`src/main/fc/fc_init.c:542`), failsafe (`src/main/fc/fc_init.c:550`), RX (`src/main/fc/fc_init.c:552`), navigasi (`src/main/fc/fc_init.c:598`).
5. `motorControlEnable = true` lalu `fcTasksInit()` mendaftarkan task ke scheduler (`src/main/fc/fc_init.c:719-721`). Task filter RPM ditambahkan sesudahnya jika telemetri ESC aktif (`src/main/fc/fc_init.c:731-734`).

Urutan ini penting karena `fcTasksInit()` memakai `getGyroLooptime()`, yang baru bernilai benar setelah driver gyro selesai init di langkah 3.

### Task dan prioritasnya

*Task* di INAV adalah satu fungsi C plus metadata: periode yang diinginkan (`desiredPeriod`, dalam µs) dan prioritas statis (`staticPriority`). Tabel prioritas:

```c
// src/main/scheduler/scheduler.h:22-30
typedef enum {
    TASK_PRIORITY_IDLE = 0,     // Disables dynamic scheduling, task is executed only if no other task is active this cycle
    TASK_PRIORITY_LOW = 1,
    TASK_PRIORITY_MEDIUM = 3,
    TASK_PRIORITY_MEDIUM_HIGH = 4,
    TASK_PRIORITY_HIGH = 5,
    TASK_PRIORITY_REALTIME = 18,
    TASK_PRIORITY_MAX = 255
} cfTaskPriority_e;
```

Nilai prioritas ini tanpa satuan (unitless). Makna `REALTIME = 18` bukan "18 kali lebih penting"; task realtime memakai jalur khusus di scheduler (dibahas di bawah). Untuk task biasa, angka ini adalah *kenaikan* prioritas dinamis per periode yang terlewat.

Dua task kontrol inti didefinisikan di `cfTasks[]`:

```c
// src/main/fc/fc_tasks.c:476-487
    [TASK_PID] = {
        .taskName = "PID",
        .taskFunc = taskMainPidLoop,
        .desiredPeriod = TASK_PERIOD_US(1000),
        .staticPriority = TASK_PRIORITY_REALTIME,
    },
    [TASK_GYRO] = {
        .taskName = "GYRO",
        .taskFunc = taskGyro,
        .desiredPeriod = TASK_PERIOD_US(TASK_GYRO_LOOPTIME),
        .staticPriority = TASK_PRIORITY_REALTIME,
    },
```

Periode di tabel ini (1000 µs untuk PID, `TASK_GYRO_LOOPTIME` untuk gyro) hanya nilai awal. `fcTasksInit()` langsung menimpanya dengan nilai dari konfigurasi dan dari driver gyro:

```c
// src/main/fc/fc_tasks.c:348-356
void fcTasksInit(void)
{
    schedulerInit();

    rescheduleTask(TASK_PID, getLooptime());
    setTaskEnabled(TASK_PID, true);

    rescheduleTask(TASK_GYRO, getGyroLooptime());
    setTaskEnabled(TASK_GYRO, true);
```

Task yang aktif pada quad multirotor biasa, dengan periode dan prioritasnya (semua dari `src/main/fc/fc_tasks.c`):

| Task | Fungsi | Periode default | Prioritas | Rujukan |
|---|---|---|---|---|
| GYRO | `taskGyro` | 250 µs (4000 Hz), lalu diganti laju sampel nyata dari driver | REALTIME (18) | `src/main/fc/fc_tasks.c:482-487`, `src/main/fc/fc_tasks.c:355` |
| PID | `taskMainPidLoop` | `looptime`, default 500 µs (2000 Hz) | REALTIME (18) | `src/main/fc/fc_tasks.c:476-481`, `src/main/fc/fc_tasks.c:352` |
| SYSTEM | `taskSystem` (hitung beban CPU) | 100 ms (10 Hz) | HIGH (5) | `src/main/fc/fc_tasks.c:470-475` |
| RX | `taskUpdateRxMain`, dipicu event oleh `taskUpdateRxCheck` | fallback 100 ms (10 Hz) | HIGH (5) | `src/main/fc/fc_tasks.c:527-533` |
| AUX | `taskUpdateAux` (update koefisien PID, LPF gyro dinamis) | 10 ms (100 Hz) | HIGH (5) | `src/main/fc/fc_tasks.c:712-717`, `src/main/flight/pid.h:56` |
| BATTERY | `taskUpdateBattery` | 20 ms (50 Hz) | MEDIUM (3) | `src/main/fc/fc_tasks.c:513-518` |
| BEEPER | `beeperUpdate` | 10 ms (100 Hz) | MEDIUM (3) | `src/main/fc/fc_tasks.c:496-501` |
| GPS | `taskProcessGPS` (jika fitur GPS aktif) | 20 ms (50 Hz) | MEDIUM (3) | `src/main/fc/fc_tasks.c:536-541` |
| COMPASS | `taskUpdateCompass` (jika ada magnetometer) | 100 ms (10 Hz) | MEDIUM (3) | `src/main/fc/fc_tasks.c:545-550` |
| BARO | `taskUpdateBaro` (jika ada barometer) | 50 ms (20 Hz), bisa diubah driver | MEDIUM (3) | `src/main/fc/fc_tasks.c:563-568`, `src/main/fc/fc_tasks.c:205-208` |
| RPM | `rpmFilterUpdateTask` (hanya jika telemetri ESC aktif) | 2 ms (500 Hz) | LOW (1) | `src/main/fc/fc_tasks.c:705-710`, `src/main/flight/rpm_filter.h:46` |
| SERIAL | `taskHandleSerial` (MSP, CLI) | 10 ms (100 Hz) | LOW (1) | `src/main/fc/fc_tasks.c:488-493` |
| TEMPERATURE | `taskUpdateTemperature` | 10 ms (100 Hz) | LOW (1) | `src/main/fc/fc_tasks.c:520-525` |
| TELEMETRY | `taskTelemetry` (jika fitur telemetri aktif) | 2 ms (500 Hz) | IDLE (0) | `src/main/fc/fc_tasks.c:608-613` |

Catatan kecil: komentar task RPM menulis "300Hz", tetapi konstanta yang dipakai `RPM_FILTER_UPDATE_RATE_HZ` bernilai 500 Hz (`src/main/flight/rpm_filter.h:46`). Kode yang berlaku, yaitu 500 Hz.

Hal yang sengaja **tidak** menjadi task: akselerometer, estimasi sikap (attitude), estimator posisi, dan controller navigasi. Semuanya dipanggil dari dalam task PID (lihat urutan kanonik). Jadi laju mereka sama dengan laju PID.

### Bagaimana scheduler memilih task

Antrean task diurutkan menurut prioritas statis, dari besar ke kecil. `queueAdd` menyisipkan task baru tepat sebelum task pertama yang prioritasnya **lebih kecil**:

```c
// src/main/scheduler/scheduler.c:79-93
STATIC_UNIT_TESTED bool queueAdd(cfTask_t *task)
{
    if ((taskQueueSize >= TASK_COUNT) || queueContains(task)) {
        return false;
    }
    for (int ii = 0; ii <= taskQueueSize; ++ii) {
        if (taskQueueArray[ii] == NULL || taskQueueArray[ii]->staticPriority < task->staticPriority) {
            memmove(&taskQueueArray[ii+1], &taskQueueArray[ii], sizeof(task) * (taskQueueSize - ii));
            taskQueueArray[ii] = task;
            ++taskQueueSize;
            return true;
        }
    }
    return false;
}
```

Karena perbandingannya `<` (bukan `<=`), task dengan prioritas sama masuk **di belakang** task yang sudah ada. `fcTasksInit()` mengaktifkan PID lebih dulu (`src/main/fc/fc_tasks.c:353`), lalu GYRO (`src/main/fc/fc_tasks.c:356`). Hasilnya: antrean dimulai dengan PID, lalu GYRO, lalu task HIGH, dan seterusnya. Urutan ini nanti menentukan siapa yang menang jika keduanya terlambat bersamaan.

Setiap pemanggilan `scheduler()` membaca waktu sekali (`src/main/scheduler/scheduler.c:215`), lalu menelusuri seluruh antrean. Ada tiga jenis task:

**1. Task realtime** (prioritas statis `TASK_PRIORITY_REALTIME`, yaitu GYRO dan PID):

```c
// src/main/scheduler/scheduler.c:259-265
            //realtime tasks take absolute priority. Any RT tasks that is overdue, should be execute immediately
            if (((timeDelta_t)(currentTimeUs - task->lastExecutedAt)) > task->desiredPeriod) {
                selectedTaskDynamicPriority = task->dynamicPriority;
                selectedTask = task;
                waitingTasks++;
                forcedRealTimeTask = true;
            }
```

Task realtime tidak ikut adu prioritas dinamis. Begitu waktu sejak eksekusi terakhir **melebihi** periodenya, task itu langsung dipilih dan `forcedRealTimeTask` dinyalakan. Jika dua task realtime sama-sama terlambat, yang menang adalah yang **terakhir** ditemukan dalam penelusuran, karena `selectedTask` ditimpa. Dengan urutan antrean di atas, GYRO ditemukan setelah PID, jadi **GYRO dijalankan lebih dulu**. Putaran `scheduler()` berikutnya PID masih terlambat (waktu eksekusi terakhirnya belum diperbarui), jadi PID yang jalan. Inilah sebabnya pada iterasi yang sama, data gyro selalu dibaca sebelum PID memakainya.

**2. Task biasa berbasis waktu** (semua yang lain kecuali RX):

```c
// src/main/scheduler/scheduler.c:279-285
            // Task is time-driven, dynamicPriority is last execution age (measured in desiredPeriods)
            // Task age is calculated from last execution
            task->taskAgeCycles = ((timeDelta_t)(currentTimeUs - task->lastExecutedAt)) / task->desiredPeriod;
            if (task->taskAgeCycles > 0) {
                task->dynamicPriority = 1 + task->staticPriority * task->taskAgeCycles;
                waitingTasks++;
            }
```

`taskAgeCycles` adalah berapa periode penuh yang sudah lewat (pembagian bilangan bulat). Prioritas dinamisnya `1 + staticPriority × taskAgeCycles`. Contoh: SERIAL (LOW = 1, periode 10 ms) yang sudah terlambat 3 periode mendapat 1 + 1×3 = 4. BATTERY (MEDIUM = 3, periode 20 ms) yang terlambat 1 periode juga mendapat 1 + 3×1 = 4. Jadi task berprioritas rendah tetap akan jalan jika menunggu cukup lama. Ini mencegah *starvation* (task yang tidak pernah kebagian jatah).

**3. Task berbasis event** (punya `checkFunc`, yaitu RX): `checkFunc` dipanggil setiap putaran. Jika ia mengembalikan `true` (frame RC baru lengkap), task diberi prioritas `1 + staticPriority` dan naik terus selama menunggu (`src/main/scheduler/scheduler.c:240-254`). Untuk RX, `checkFunc` adalah `rxUpdateCheck`, yang menandai data perlu diproses ketika frame lengkap masuk (`src/main/rx/rx.c:412-418`) atau ketika batas waktu update terlewati (`src/main/rx/rx.c:429-431`), lalu mengembalikan tanda itu (`src/main/rx/rx.c:433`, `src/main/rx/rx.c:442`).

Pemilihan akhir untuk task non-realtime:

```c
// src/main/scheduler/scheduler.c:288-291
        if (!forcedRealTimeTask && task->dynamicPriority > selectedTaskDynamicPriority) {
            selectedTaskDynamicPriority = task->dynamicPriority;
            selectedTask = task;
        }
```

Begitu ada task realtime yang dipaksa, tidak ada task biasa yang bisa merebut giliran di putaran itu.

Eksekusi task terpilih:

```c
// src/main/scheduler/scheduler.c:299-312
    if (selectedTask) {
        // Found a task that should be run
        selectedTask->taskLatestDeltaTime = (timeDelta_t)(currentTimeUs - selectedTask->lastExecutedAt);
        selectedTask->lastExecutedAt = currentTimeUs;
        selectedTask->dynamicPriority = 0;

        // Execute task
        const timeUs_t currentTimeBeforeTaskCall = micros();
        selectedTask->taskFunc(currentTimeBeforeTaskCall);
        const timeUs_t taskExecutionTime = micros() - currentTimeBeforeTaskCall;
        selectedTask->movingSumExecutionTime += taskExecutionTime - selectedTask->movingSumExecutionTime / TASK_MOVING_SUM_COUNT;
        selectedTask->totalExecutionTime += taskExecutionTime;   // time consumed by scheduler + task
        selectedTask->maxExecutionTime = MAX(selectedTask->maxExecutionTime, taskExecutionTime);
    } 
```

Baris demi baris:
- `taskLatestDeltaTime` diisi dengan jarak waktu sejak eksekusi sebelumnya. Inilah nilai yang nanti dibaca task PID sebagai `dT` (Δt).
- `lastExecutedAt = currentTimeUs`: titik acuan periode berikutnya adalah **waktu nyata saat task ini dimulai**, bukan `lastExecutedAt + desiredPeriod`. Artinya scheduler tidak mengejar ketertinggalan. Jika PID terlambat 30 µs, periode berikutnya dihitung dari titik terlambat itu. Kesalahan fase tidak menumpuk menjadi ledakan beberapa eksekusi beruntun, tetapi periode rata-rata selalu sedikit lebih panjang dari `desiredPeriod`.
- Fungsi task dipanggil dan **dibiarkan selesai**. Waktu eksekusinya dicatat (rata-rata bergerak dan maksimum). Statistik ini bisa dilihat dengan perintah CLI `tasks` (`src/main/fc/cli.c:4975`).

Setelah task realtime (atau ketika tidak ada task yang perlu jalan), scheduler menjalankan *realtime callbacks*:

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

Isi callback itu, antara lain, pengiriman frame DShot ke ESC:

```c
// src/main/fc/fc_core.c:1037-1052
void taskRunRealtimeCallbacks(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);

#ifdef USE_SDCARD
    afatfs_poll();
#endif

#ifdef USE_DSHOT
    pwmCompleteMotorUpdate();
#endif

#ifdef USE_ESC_SENSOR
    escSensorUpdate(currentTimeUs);
#endif
}
```

Komentar di atas fungsi itu menjelaskan alasannya: fungsi ini dipanggil seperti busy-loop, jadi setiap isinya harus mengatur jadwalnya sendiri dan tidak boleh berat.

**Konsekuensi terpenting: scheduler ini kooperatif (non-preemptive).** Task realtime tidak bisa menyela task yang sedang berjalan. Jika SERIAL sedang memproses perintah MSP selama 200 µs tepat ketika PID jatuh tempo, PID menunggu sampai SERIAL selesai. Jadi *jitter* (variasi Δt dari satu iterasi ke iterasi berikutnya) loop PID dibatasi oleh waktu eksekusi terlama task lain, plus waktu penelusuran antrean. INAV menjaga jitter kecil dengan disiplin, bukan dengan interupsi: setiap task harus pendek. Kolom `max/us` di perintah `tasks` menunjukkan seberapa lama tiap task pernah berjalan.

### Laju gyro vs laju PID, dan dari mana `looptime` berasal

Ada **dua** laju terpisah:

**Laju task GYRO.** Konstanta awalnya:

```c
// src/main/fc/config.h:32
#define TASK_GYRO_LOOPTIME 250 // Task gyro always runs at 4kHz
```

250 µs berarti 4000 Hz. Nilai ini dikirim ke driver sebagai laju yang *diminta*. Driver lalu melaporkan laju yang *benar-benar* bisa dipenuhi chip, dan nilai itulah yang menjadi `gyro.targetLooptime`:

```c
// src/main/sensors/gyro.c:328-334
    gyroDev[0].lpf = GYRO_LPF_256HZ;
    gyroDev[0].requestedSampleIntervalUs = TASK_GYRO_LOOPTIME;
    gyroDev[0].sampleRateIntervalUs = TASK_GYRO_LOOPTIME;
    gyroDev[0].initFn(&gyroDev[0]);

    // initFn will initialize sampleRateIntervalUs to actual gyro sampling rate (if driver supports it). Calculate target looptime using that value
    gyro.targetLooptime = gyroDev[0].sampleRateIntervalUs;
```

`getGyroLooptime()` hanya mengembalikan `gyro.targetLooptime` (`src/main/fc/config.c:186-189`). Untuk MPU6000/MPU6500, tabel laju yang didukung adalah:

```c
// src/main/drivers/accgyro/accgyro_mpu.c:46-53
static const gyroFilterAndRateConfig_t mpuGyroConfigs[] = {
    { GYRO_LPF_256HZ,   8000,   { MPU_DLPF_256HZ,   0  } },
    { GYRO_LPF_256HZ,   4000,   { MPU_DLPF_256HZ,   1  } },
    { GYRO_LPF_256HZ,   2000,   { MPU_DLPF_256HZ,   3  } },
    { GYRO_LPF_256HZ,   1000,   { MPU_DLPF_256HZ,   7  } },
    { GYRO_LPF_256HZ,    666,   { MPU_DLPF_256HZ,   11 } },
    { GYRO_LPF_256HZ,    500,   { MPU_DLPF_256HZ,   15 } },
};
```

Permintaan 4000 Hz cocok persis dengan baris kedua, jadi task GYRO berjalan pada 4000 Hz (periode 250 µs). Laju gyro **tidak** punya setting CLI di 9.1.0. Ia ditentukan oleh `TASK_GYRO_LOOPTIME` dan kemampuan chip.

**Laju task PID.** `getLooptime()` hanya mengembalikan `gyroConfig()->looptime` (`src/main/fc/config.c:181-184`), yang default-nya:

```yaml
// src/main/fc/settings.yaml:238-241
      - name: looptime
        description: "This is the main loop time (in us). Changing this affects PID effect with some PID controllers (see PID section for details). A very conservative value of 3500us/285Hz should work for everyone. Setting it to zero does not limit loop time, so it will go as fast as possible."
        default_value: 500
        max: 9000
```

Jadi default PID: 500 µs, yaitu 2000 Hz. Dengan default ini, **task GYRO jalan dua kali untuk setiap satu kali task PID**. Hanya sampel gyro terakhir yang dipakai PID. Sampel yang lain hanya ikut melewati filter anti-aliasing di task GYRO (lihat langkah 1 urutan kanonik).

Batas bawah periode berasal dari `rescheduleTask`:

```c
// src/main/scheduler/scheduler.c:160-169
void rescheduleTask(cfTaskId_e taskId, timeDelta_t newPeriodUs)
{
    if (taskId == TASK_SELF) {
        cfTask_t *task = currentTask;
        task->desiredPeriod = MAX(SCHEDULER_DELAY_LIMIT, newPeriodUs);  // Limit delay to 100us (10 kHz) to prevent scheduler clogging
    } else if (taskId < TASK_COUNT) {
        cfTask_t *task = &cfTasks[taskId];
        task->desiredPeriod = MAX(SCHEDULER_DELAY_LIMIT, newPeriodUs);  // Limit delay to 100us (10 kHz) to prevent scheduler clogging
    }
}
```

Komentarnya menulis "100us (10 kHz)", tetapi nilai `SCHEDULER_DELAY_LIMIT` di 9.1.0 adalah 10 µs (`src/main/target/common.h:62`). Yang berlaku, yaitu 10 µs.

**Perbedaan dari yang mungkin diharapkan:** di 9.1.0 tidak ada lagi *gyro sync* (menjalankan loop dari interupsi data-ready gyro). MSP masih mengirim angka 1 di tempat bekas `gyroSyncDenominator` hanya demi kompatibilitas (`src/main/fc/fc_msp.c:1324`). Task GYRO dan PID dijadwalkan murni berdasarkan waktu `micros()`.

**Jebakan `looptime = 0`:** deskripsi setting mengatakan nol berarti "secepat mungkin". Di kode 9.1.0, `pidInitFilters()` langsung keluar dengan `false` jika `looptime` bernilai 0, sehingga `pidFiltersConfigured` tidak pernah `true`:

```c
// src/main/flight/pid.c:323-329
bool pidInitFilters(void)
{
    const uint32_t refreshRate = getLooptime();

    if (refreshRate == 0) {
        return false;
    }
```

dan `pidController()` keluar di baris pertamanya:

```c
// src/main/flight/pid.c:1227-1229
    if (!pidFiltersConfigured) {
        return;
    }
```

Jadi `looptime = 0` mematikan PID. Jangan pakai.

### Urutan kanonik satu iterasi

Ini adalah urutan resmi yang dirujuk bab lain. Asumsinya quad multirotor dengan default 9.1.0: gyro 4000 Hz (250 µs) dan PID 2000 Hz (500 µs).

**Di task GYRO (setiap 250 µs):**

1. **Baca gyro dan kalibrasi.** `taskGyro` memanggil `gyroUpdate()` (`src/main/fc/fc_core.c:855`). Di dalamnya `gyroUpdateAndCalibrate()` memanggil `readFn` driver (`src/main/sensors/gyro.c:428`), mengurangi offset nol (`src/main/sensors/gyro.c:445`), menerapkan orientasi sensor dan board (`src/main/sensors/gyro.c:448-449`), lalu mengalikan dengan skala sehingga satuan menjadi deg/s (`src/main/sensors/gyro.c:451-452`). Selama kalibrasi berjalan, nilainya dipaksa nol (`src/main/sensors/gyro.c:458-461`).
2. **Filter anti-aliasing pada laju gyro penuh.** Satu-satunya filter yang berjalan 4000 Hz adalah PT1 `gyro_anti_aliasing_lpf_hz` (default 250 Hz). Hasilnya ditulis ke `gyro.gyroADCf[]`:

```c
// src/main/sensors/gyro.c:565-578
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        // At this point gyro.gyroADCf contains unfiltered gyro value [deg/s]
        float gyroADCf = gyro.gyroADCf[axis];

        // Set raw gyro for blackbox purposes
        gyro.gyroRaw[axis] = gyroADCf;

        /*
         * First gyro LPF is the only filter applied with the full gyro sampling speed
         */
        gyroADCf = gyroLpfApplyFn((filter_t *) &gyroLpfState[axis], gyroADCf);

        gyro.gyroADCf[axis] = gyroADCf;
    }
```

**Di task PID (setiap 500 µs), fungsi `taskMainPidLoop`:**

3. **Hitung Δt nyata.** `cycleTime` diambil dari `taskLatestDeltaTime` scheduler (dalam µs), lalu diubah ke detik:

```c
// src/main/fc/fc_core.c:927-928
    cycleTime = getTaskDeltaTime(TASK_SELF);
    dT = (float)cycleTime * 0.000001f;
```

4. **Rantai filter gyro pada laju PID.** `gyroFilter()` (`src/main/fc/fc_core.c:955`) memproses tiap sumbu, berurutan: filter RPM (`src/main/sensors/gyro.c:480-482`), filter LULU (`src/main/sensors/gyro.c:487`), LPF utama `gyro_main_lpf_hz` (`src/main/sensors/gyro.c:495`), dynamic notch pertama (`src/main/sensors/gyro.c:502-505`), dynamic notch kedua (`src/main/sensors/gyro.c:512`), dan Kalman (`src/main/sensors/gyro.c:517-519`). Hasilnya ditulis balik ke `gyro.gyroADCf[]` (`src/main/sensors/gyro.c:522`). Rinciannya ada di [02-filter.md](02-filter.md).
5. **Akselerometer dan estimasi sikap.** `imuUpdateAccelerometer()` membaca accelerometer (`src/main/fc/fc_core.c:957`, `src/main/flight/imu.c:916-922`), lalu `imuUpdateAttitude()` memperbarui sudut (`src/main/fc/fc_core.c:958`). Lihat [03-estimasi-sikap-imu.md](03-estimasi-sikap-imu.md).
6. **Perintah pilot dan failsafe.** `processPilotAndFailSafeActions(dT)` (`src/main/fc/fc_core.c:964`) mengisi `rcCommand[]` untuk roll, pitch, yaw, dan throttle. Nilai stik roll/pitch/yaw hanya dihitung ulang jika RX membawa data baru (`src/main/fc/fc_core.c:397-410`). Rate dynamics diterapkan setiap iterasi (`src/main/fc/fc_core.c:420-428`).
7. **Status arming, dicek tiap iterasi ke-10.** Pada 2000 Hz hasilnya 200 Hz (`src/main/fc/fc_core.c:966-971`).
8. **Interpolasi RC, navigasi, dan estimator posisi.** Ketiganya berjalan di dalam task PID (`src/main/fc/fc_core.c:973-983`). Lihat [07-navigasi-estimasi-posisi.md](07-navigasi-estimasi-posisi.md).
9. **Kompensasi throttle saat miring dan pembatas daya** (`src/main/fc/fc_core.c:986-990`).
10. **PID.** `pidController(dT)` (`src/main/fc/fc_core.c:993`). Ia membaca gyro yang sudah difilter, `pidState[axis].gyroRate = gyro.gyroADCf[axis]` (`src/main/flight/pid.c:1245`). Lalu ia menjalankan loop sudut untuk mode ANGLE/HORIZON (`src/main/flight/pid.c:1280-1300`) dan akhirnya rate controller per sumbu (`src/main/flight/pid.c:1318-1327`). Hasilnya ada di `axisPID[]` (`src/main/flight/pid.c:955`). Lihat [04-pid.md](04-pid.md).
11. **Mixer.** `mixTable()` (`src/main/fc/fc_core.c:995`) menggabungkan `axisPID[]` dan throttle menjadi `motor[i]` (`src/main/flight/mixer.c:628`). Lihat [05-mixer.md](05-mixer.md).
12. **Tulis motor.** `writeMotors()` (`src/main/fc/fc_core.c:1010-1012`) mengubah skala `motor[i]` lalu memanggil `pwmWriteMotor()` (`src/main/flight/mixer.c:447`). Untuk protokol analog (PWM/OneShot/Multishot), nilai langsung ditulis ke register compare timer (`src/main/drivers/pwm_output.c:207-211`). Untuk DShot, nilai hanya disimpan (`src/main/drivers/pwm_output.c:424-429`).
13. **Kirim DShot (hanya untuk DShot).** Setelah task realtime selesai, scheduler memanggil `taskRunRealtimeCallbacks()` (`src/main/scheduler/scheduler.c:314-317`). Fungsi itu memanggil `pwmCompleteMotorUpdate()` (`src/main/fc/fc_core.c:1045-1047`), yang mengirim frame DMA jika interval protokol sudah lewat (`src/main/drivers/pwm_output.c:530-535`). Lihat [06-output-motor.md](06-output-motor.md).
14. **Sisa iterasi:** deteksi mendarat (`src/main/fc/fc_core.c:1024-1026`) dan blackbox (`src/main/fc/fc_core.c:1028-1032`).

Inti urutannya untuk bab lain: **baca gyro (+PT1 anti-aliasing, 4 kHz) → rantai filter gyro (2 kHz) → IMU → rcCommand → navigasi → PID → mixer → tulis motor (→ kirim DShot di realtime callback)**.

Bagian inti task PID, langsung dari kode:

```c
// src/main/fc/fc_core.c:955-958
    gyroFilter();

    imuUpdateAccelerometer();
    imuUpdateAttitude(currentTimeUs);
```

```c
// src/main/fc/fc_core.c:992-995
    // Calculate stabilisation
    pidController(dT);

    mixTable();
```

```c
// src/main/fc/fc_core.c:1004-1013
#ifdef USE_SIMULATOR
    if (!ARMING_FLAG(SIMULATOR_MODE_HITL)) {
        if (isServoOutputEnabled()) {
            writeServos();
        }

        if (motorControlEnable) {
            writeMotors();
        }
    }
```

Cabang `#ifdef USE_SIMULATOR` ini yang selalu ter-compile, karena `USE_SIMULATOR` didefinisikan tanpa syarat untuk semua target (`src/main/target/common.h:181`). Cabang `#else` (`src/main/fc/fc_core.c:1014-1022`) tidak pernah dipakai. Penjaga `!ARMING_FLAG(SIMULATOR_MODE_HITL)` tidak berpengaruh di luar mode simulator HITL, jadi saat terbang normal `writeServos()` dan `writeMotors()` dipanggil seperti biasa, tetap dengan syarat `isServoOutputEnabled()` dan `motorControlEnable`.

### Diagram jalur data

```mermaid
flowchart LR
    subgraph GYRO["Task GYRO, REALTIME, 4000 Hz (250 µs)"]
        A["readFn driver<br/>(raw ADC)"] --> B["- offset nol<br/>+ alignment<br/>x skala -> deg/s"]
        B --> C["PT1 anti-aliasing<br/>gyro_anti_aliasing_lpf_hz = 250 Hz"]
    end
    C -->|"gyro.gyroADCf[]<br/>(sampel terakhir)"| D
    subgraph PID["Task PID, REALTIME, 2000 Hz (looptime 500 µs)"]
        D["gyroFilter():<br/>RPM -> LULU -> LPF utama 60 Hz<br/>-> dyn notch 1 & 2 -> Kalman"] --> E["IMU:<br/>acc + attitude"]
        E --> F["rcCommand<br/>(pilot / failsafe)"]
        F --> G["navigasi +<br/>estimator posisi"]
        G --> H["pidController(dT)<br/>angle -> rate P, I, D"]
        H -->|"axisPID[]"| I["mixTable()"]
        I -->|"motor[]"| J["writeMotors()"]
    end
    RX["Task RX (event)<br/>frame RC baru"] -.->|"isRXDataNew"| F
    J -->|"PWM/OneShot:<br/>tulis CCR timer"| ESC["ESC / motor"]
    J -->|"DShot:<br/>simpan nilai"| K["realtime callback:<br/>pwmCompleteMotorUpdate()"]
    K -->|"frame DMA"| ESC
```

## Matematika

### Kenapa loop harus tetap dan bebas jitter

Komponen D (derivative) pada PID memperkirakan turunan terhadap waktu dengan beda hingga (*finite difference*). Di INAV:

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

Baris per baris:
- `delta = previousRateGyro - gyroRate`: beda dua nilai gyro berturutan (deg/s). Tandanya negatif dari "baru minus lama" karena INAV memakai *derivative on measurement* (turunan dari pengukuran, bukan dari error). Akibatnya perubahan setpoint mendadak tidak menimbulkan lonjakan D.
- `delta` difilter oleh LPF D-term (`dterm_lpf_hz`).
- `delta * (kD * dT_inv)`: dikali gain D dan dibagi Δt, karena `dT_inv = 1.0f / dT` (`src/main/flight/pid.c:1225`). Skala `kD` dibahas di [04-pid.md](04-pid.md).

Dalam notasi buku teks, untuk iterasi ke-k:

$$D_k = K_D \cdot \frac{\omega_{k-1} - \omega_k}{\Delta t_k} \approx -K_D \frac{d\omega}{dt}$$

dengan ω laju sudut (deg/s) dan Δt dalam detik.

**Dari mana jitter menjadi noise.** Misalkan laju sudut berubah dengan percepatan sudut tetap a (deg/s²), sehingga ω(t) = a·t. Dua sampel gyro yang dipakai sebenarnya berjarak waktu Δt_s, tetapi firmware membaginya dengan Δt_c:

$$D_k = -K_D \cdot \frac{a \cdot \Delta t_s}{\Delta t_c} = -K_D \cdot a \cdot \frac{\Delta t_s}{\Delta t_c}$$

Nilai yang benar adalah −K_D·a. Jadi kesalahan relatifnya **(Δt_s / Δt_c) − 1**.

*Kasus A: firmware membagi dengan Δt konstan.* Ini pola umum firmware buatan sendiri, misalnya `dt = 0.002` ditulis keras. Δt_c = Δt_nom, sedangkan Δt_s = Δt_nom + j dengan j jitter. Kesalahannya j/Δt_nom. Contoh angka: loop nominal 2000 Hz (Δt_nom = 500 µs) dengan jitter ±100 µs memberi kesalahan D ±100/500 = **±20%** dari nilai yang benar. Pada manuver sedang dengan a = 5000 deg/s², kesalahan estimasi turunan bisa ±1000 deg/s² per iterasi, berganti-ganti acak mengikuti jitter. Karena variasinya acak dari iterasi ke iterasi, kesalahan ini berupa noise pita lebar (*broadband*). Lalu noise itu dikalikan K_D dan dikirim ke motor sebagai getaran.

*Kasus B: INAV.* Δt_c adalah Δt nyata yang diukur scheduler (`src/main/fc/fc_core.c:927-928`). Jadi kesalahan kasus A **sudah dikompensasi**. Sisa masalahnya halus: `gyroRate` adalah sampel terakhir yang dibaca task GYRO. Jarak waktu antar sampel yang dipakai (Δt_s) adalah kelipatan periode gyro (250 µs) dan bergantung pada fase task GYRO terhadap task PID. Δt_s tidak selalu sama dengan Δt_c. Kesalahan ini paling besar satu periode gyro. Ini kesimpulan dari membaca kode, bukan angka yang diukur INAV. INAV meredamnya dengan tiga cara: laju gyro dua kali laju PID, LPF D-term (default 110 Hz, `src/main/fc/settings.yaml:2029`), dan prioritas REALTIME yang menjaga fase tetap stabil.

### Jitter juga menggeser cutoff filter

Filter PT1 di INAV menghitung koefisien `alpha` **sekali** saat init, dengan Δt nominal:

```c
// src/main/common/filter.c:47-64
static float FAST_CODE pt1ComputeRC(const float f_cut)
{
    return 1.0f / (2.0f * M_PIf * f_cut);
}

// f_cut = cutoff frequency
void pt1FilterInitRC(pt1Filter_t *filter, float tau, float dT)
{
    filter->state = 0.0f;
    filter->RC = tau;
    filter->dT = dT;
    filter->alpha = filter->dT / (filter->RC + filter->dT);
}

void pt1FilterInit(pt1Filter_t *filter, float f_cut, float dT)
{
    pt1FilterInitRC(filter, pt1ComputeRC(f_cut), dT);
}
```

```c
// src/main/common/filter.c:80-84
float FAST_CODE NOINLINE pt1FilterApply(pt1Filter_t *filter, float input)
{
    filter->state = filter->state + filter->alpha * (input - filter->state);
    return filter->state;
}
```

Jadi $\alpha = \dfrac{\Delta t}{RC + \Delta t}$ dengan $RC = \dfrac{1}{2\pi f_c}$. LPF utama gyro diinisialisasi dengan `getLooptime()` (`src/main/sensors/gyro.c:285`), begitu juga LPF D-term (`src/main/flight/pid.c:332`). Untuk `gyro_main_lpf_hz` = 60 Hz dan Δt = 500 µs:

- RC = 1 / (2π · 60 Hz) = 2.6526 ms
- α = 0.5 ms / (2.6526 ms + 0.5 ms) = 0.1586 (tanpa satuan)

`pt1FilterApply` memakai α yang tetap ini setiap kali dipanggil, berapa pun Δt sebenarnya. Untuk α kecil, konstanta waktu efektif dalam detik sebanding dengan Δt nyata. Akibatnya cutoff efektif kira-kira:

$$f_{c,\text{efektif}} \approx f_c \cdot \frac{\Delta t_\text{nom}}{\Delta t_\text{nyata}}$$

Jika loop terus-menerus berjalan 750 µs dan bukan 500 µs, LPF 60 Hz berperilaku seperti ≈ 60 · 500/750 = **40 Hz**. Delay fase bertambah dan margin stabilitas berkurang. Jika Δt melompat-lompat, cutoff ikut melompat-lompat. Ini alasan kedua kenapa loop harus tetap.

### Periode nyata sedikit lebih panjang dari `looptime`

Task realtime dipilih ketika `currentTimeUs - lastExecutedAt > desiredPeriod` (`src/main/scheduler/scheduler.c:260`), dan `lastExecutedAt` di-reset ke waktu mulai (`src/main/scheduler/scheduler.c:302`). Jadi:

$$\Delta t_\text{PID} = \text{looptime} + \delta, \quad \delta > 0$$

dengan δ adalah waktu sejak tenggat terlewati sampai scheduler sempat memeriksa lagi. Nilainya paling sedikit 1 µs (karena `>`, bukan `>=`), dan bisa sampai durasi task lain yang sedang berjalan. Laju PID nyata karena itu sedikit di bawah 2000 Hz. INAV tidak berusaha membuatnya tepat 2000 Hz. Ia mengukur Δt dan memakainya (langkah 3 urutan kanonik).

## Bedah kode

### `taskGyro`: pemicu baca sensor

```c
// src/main/fc/fc_core.c:848-862
void FAST_CODE taskGyro(timeUs_t currentTimeUs) {
    UNUSED(currentTimeUs);
    // getTaskDeltaTime() returns delta time frozen at the moment of entering the scheduler. currentTime is frozen at the very same point.
    // To make busy-waiting timeout work we need to account for time spent within busy-waiting loop
    const timeDelta_t currentDeltaTime = getTaskDeltaTime(TASK_SELF);

    /* Update actual hardware readings */
    gyroUpdate();

#ifdef USE_OPFLOW
    if (sensors(SENSOR_OPFLOW)) {
        opflowGyroUpdateCallback(currentDeltaTime);
    }
#endif
}
```

- `getTaskDeltaTime(TASK_SELF)` mengambil Δt task gyro, hanya untuk optical flow. Pada quad tanpa optical flow nilainya tidak dipakai.
- `gyroUpdate()` melakukan langkah 1 dan 2 urutan kanonik.
- Fungsi ini diberi atribut `FAST_CODE` agar ditempatkan di memori yang cepat diakses (pada MCU yang mendukung). Tujuannya waktu eksekusi singkat dan konsisten.

### `taskMainPidLoop`: awal fungsi

```c
// src/main/fc/fc_core.c:924-928
void taskMainPidLoop(timeUs_t currentTimeUs)
{

    cycleTime = getTaskDeltaTime(TASK_SELF);
    dT = (float)cycleTime * 0.000001f;
```

`cycleTime` disimpan sebagai variabel global (`src/main/fc/fc_core.c:112`). Komentar di deklarasinya mengakui bahwa nilainya "can differ a little and is taken into account in the PID loop". Konversi `* 0.000001f` mengubah µs ke detik. Jadi `dT` dalam detik, dan semua integrator/derivator di PID memakai detik.

Sisa awal fungsi menghitung waktu terbang dan waktu arming. Di dalamnya ada cabang khusus fixed-wing (*launch*) yang tidak relevan untuk quad (`src/main/fc/fc_core.c:930-936`).

### Rate controller multirotor: dari gyro ke `axisPID`

```c
// src/main/flight/pid.c:914-921
static void FAST_CODE NOINLINE pidApplyMulticopterRateController(pidState_t *pidState, float dT, float dT_inv)
{

    const float rateTarget = getFlightAxisRateOverride(pidState->axis, pidState->rateTarget);

    const float rateError = rateTarget - pidState->gyroRate;
    const float newPTerm = pTermProcess(pidState, rateError, dT);
    const float newDTerm = dTermProcess(pidState, rateTarget, dT, dT_inv);
```

`rateError = rateTarget - gyroRate`, dengan keduanya dalam deg/s. P dan D dihitung dari error dan gyro. Lalu I diintegrasikan dengan `dT` nyata:

```c
// src/main/flight/pid.c:943-944
    pidState->errorGyroIf += (itermErrorRate * pidState->kI * antiWindupScaler * dT)
                             + ((newOutputLimited - newOutput) * pidState->kT * antiWindupScaler * dT);
```

Baris ini memakai `dT` yang sama dengan langkah 3. Jadi integrator juga tahan terhadap variasi Δt, setara dengan kasus B di Matematika. Rinciannya di [04-pid.md](04-pid.md).

Di akhir, nilai gyro sekarang disimpan untuk D iterasi berikutnya:

```c
// src/main/flight/pid.c:965-966
    pidState->previousRateTarget = rateTarget;
    pidState->previousRateGyro = pidState->gyroRate;
```

### Mixer ke motor

Untuk tiap motor, mixer menjumlahkan kontribusi roll/pitch/yaw (`rpyMix`) dengan throttle yang sudah dibatasi:

```c
// src/main/flight/mixer.c:628
        motor[i] = rpyMix[i] + constrain(mixerThrottleCommand * currentMixer[i].throttle, throttleMin, throttleMax);
```

`writeMotors()` lalu memanggil driver untuk tiap motor:

```c
// src/main/flight/mixer.c:447
        pwmWriteMotor(i, motorValue);
```

Untuk DShot, driver hanya menyimpan nilai:

```c
// src/main/drivers/pwm_output.c:424-429
static void pwmWriteDigital(uint8_t index, uint16_t value)
{
    // Just keep track of motor value, actual update happens in pwmCompleteMotorUpdate()
    // DSHOT and some other digital protocols use 11-bit throttle range [0;2047]
    motors[index].value = constrain(value, 0, 2047);
}
```

Pengiriman sebenarnya dibatasi oleh laju protokol:

```c
// src/main/drivers/pwm_output.c:521-535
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
```

`digitalMotorUpdateIntervalUs = 1000000 / getEscUpdateFrequency()` (`src/main/drivers/pwm_output.c:420`). Untuk protokol default `ONESHOT125` (analog), `getEscUpdateFrequency()` mengembalikan 1000 Hz (`src/main/drivers/pwm_output.c:645-647`). Artinya pada setting default, nilai motor dihitung 2000 Hz, tetapi timer mengeluarkan pulsa 1000 Hz. Detailnya di [06-output-motor.md](06-output-motor.md).

### RX: dipicu event, dipakai oleh PID

```c
// src/main/fc/fc_core.c:1054-1065
bool taskUpdateRxCheck(timeUs_t currentTimeUs, timeDelta_t currentDeltaTime)
{
    UNUSED(currentDeltaTime);

    return rxUpdateCheck(currentTimeUs, currentDeltaTime);
}

void taskUpdateRxMain(timeUs_t currentTimeUs)
{
    processRx(currentTimeUs);
    isRXDataNew = true;
}
```

`taskUpdateRxMain` menyalakan `isRXDataNew`. Task PID memakainya untuk menghitung ulang `rcCommand` (`src/main/fc/fc_core.c:397`) dan update mode navigasi (`src/main/fc/fc_core.c:977-980`), lalu mematikannya lagi. Jadi frame RC (biasanya puluhan sampai ratusan Hz, tergantung protokol) diambil sampelnya oleh loop PID. Kalau `rc_filter_frequency` aktif, ada interpolasi di antaranya (`src/main/fc/fc_core.c:973-975`).

## Setting terkait

Semua default dari `src/main/fc/settings.yaml` di 9.1.0. Daftar lengkap: [docs/Settings.md INAV](../../inav-src/docs/Settings.md).

| Setting CLI | Default | Satuan | Efek di kode |
|---|---|---|---|
| `looptime` | 500 µs (2000 Hz), maks 9000 µs | µs | Periode task PID (`src/main/fc/fc_tasks.c:352`). Juga Δt nominal untuk LPF utama gyro (`src/main/sensors/gyro.c:285`) dan LPF D-term (`src/main/flight/pid.c:325-332`). Nilai 0 mematikan PID (`src/main/flight/pid.c:327-329`). Default: `src/main/fc/settings.yaml:240`. |
| `gyro_anti_aliasing_lpf_hz` | 250 Hz | Hz | PT1 pada laju gyro penuh (4000 Hz), Δt = `getGyroLooptime()` (`src/main/sensors/gyro.c:272`). Default: `src/main/fc/settings.yaml:244`. |
| `gyro_main_lpf_hz` | 60 Hz | Hz | PT1 pada laju PID (2000 Hz) (`src/main/sensors/gyro.c:285`). Default: `src/main/fc/settings.yaml:260`. |
| `gyro_filter_mode` | `STATIC` | (pilihan) | `OFF` mematikan LPF utama (`src/main/sensors/gyro.c:284-288`). Default: `src/main/fc/settings.yaml:266`. |
| `dterm_lpf_hz` | 110 Hz | Hz | LPF pada beda gyro untuk D, Δt = `looptime` (`src/main/flight/pid.c:332`). Default: `src/main/fc/settings.yaml:2029`. |
| `motor_pwm_protocol` | `ONESHOT125` | (pilihan) | Laju update ESC: 1000 Hz untuk OneShot125, 8000 Hz untuk DSHOT300 (`src/main/drivers/pwm_output.c:625-647`). Default: `src/main/fc/settings.yaml:851`. |

Yang **bukan** setting, tetapi konstanta yang di-compile:
- Laju task gyro: 250 µs, yaitu 4000 Hz (`src/main/fc/config.h:32`). Nilai akhirnya disesuaikan dengan kemampuan chip (`src/main/sensors/gyro.c:334`).
- Batas bawah periode task: 10 µs (`src/main/target/common.h:62`).
- Laju task AUX: 100 Hz (`src/main/flight/pid.h:56`).

## Yang dicek di firmware Anda

Kode firmware ESP32 Anda belum tersedia, jadi daftar ini generik. Setiap butir menyebut apa yang diukur, angka INAV sebagai pembanding, dan cara mengukurnya di ESP32.

1. **Periode loop kontrol nyata (Hz) dan jitter-nya (µs).**
   - *Pembanding INAV:* PID 2000 Hz (500 µs), gyro 4000 Hz (250 µs) (`src/main/fc/settings.yaml:240`, `src/main/fc/config.h:32`). Di FC INAV sungguhan, perintah CLI `tasks` menampilkan `rate/hz` dan `max/us` per task (`src/main/fc/cli.c:4331-4345`).
   - *Cara ukur A (paling jujur):* di awal setiap iterasi loop kontrol, toggle satu GPIO bebas (`gpio_set_level(PIN, lvl ^= 1)`). Pasang logic analyzer atau scope. Frekuensi gelombang kotak = laju loop / 2. Ukur lebar pulsa minimum dan maksimum: (maks − min) adalah jitter puncak-ke-puncak.
   - *Cara ukur B (tanpa alat):* simpan `esp_timer_get_time()` (µs) setiap iterasi ke ring buffer 2000 entri. **Jangan `printf` di dalam loop.** Setelah 10 detik, hitung Δt rata-rata, minimum, maksimum, dan standar deviasi, lalu kirim lewat serial.
   - *Kondisi uji:* motor berputar (props off), WiFi/Bluetooth dalam kondisi sama seperti saat terbang, telemetri aktif.
   - *Patokan (rekomendasi penulis, bukan angka INAV):* rata-rata dalam ±1% dari nominal, jitter puncak-ke-puncak di bawah 10% periode (≤ 50 µs pada 2000 Hz). Jika jitter > 20% periode, hitung dampaknya dengan rumus kasus A di Matematika.

2. **Apakah D dan I memakai Δt terukur atau konstanta.** Cari di kode: `dt = 0.00x`, `/ LOOP_TIME`, atau `* 1000` di dalam rumus PID. INAV memakai Δt terukur (`src/main/fc/fc_core.c:927-928`) untuk D (`src/main/flight/pid.c:786`) dan I (`src/main/flight/pid.c:943`). Jika firmware Anda memakai konstanta, kesalahan D = jitter/periode. Contoh: jitter 100 µs pada loop 500 µs berarti ±20% noise D.

3. **WiFi, Bluetooth, `delay()`, dan `Serial.print` di dalam loop kontrol.** Grep source untuk `delay(`, `vTaskDelay(`, `Serial.print`, `printf`, `WiFi.`, `esp_now_send`, `server.handleClient`, `udp.` di fungsi yang dipanggil per iterasi. Uji A/B: ukur Δt maks (butir 1) dengan radio mati dan menyala. Jika Δt maks naik lebih dari 50 µs saat radio menyala, ada gangguan. *Pembanding INAV:* komunikasi (SERIAL/MSP) adalah task LOW 100 Hz (`src/main/fc/fc_tasks.c:488-493`) dan telemetri IDLE (`src/main/fc/fc_tasks.c:608-613`). Tidak ada yang memblokir. Catatan untuk FreeRTOS: `vTaskDelay(1)` menunggu 1 tick. Periksa `CONFIG_FREERTOS_HZ` di `sdkconfig`: 1000 Hz berarti 1 tick = 1 ms, 100 Hz berarti 10 ms. Loop yang dipacu `vTaskDelay` tidak bisa lebih cepat dari laju tick. Gunakan timer `esp_timer` periodik, atau interupsi data-ready gyro + `xTaskNotifyGive`.

4. **Core pinning dan prioritas task kontrol.** Cek apakah loop kontrol dibuat dengan `xTaskCreatePinnedToCore(..., core, ...)` dan di core mana. Stack WiFi/BT ESP-IDF punya task sendiri berprioritas tinggi. Cek core-nya di `sdkconfig`/menuconfig, di bagian WiFi/Bluetooth (task core affinity). Pada Arduino-ESP32, `loop()` berjalan di core yang ditentukan `ARDUINO_RUNNING_CORE`. Ukur: cetak `xPortGetCoreID()` sekali dari task kontrol saat boot. Kontrol dan radio sebaiknya berada di core berbeda, dan prioritas task kontrol harus di atas semua task aplikasi lain di core itu. *Pembanding INAV:* GYRO dan PID adalah satu-satunya task REALTIME (`src/main/fc/fc_tasks.c:476-487`). Task lain tidak pernah merebut giliran ketika keduanya jatuh tempo (`src/main/scheduler/scheduler.c:288`).

5. **Laju sampel gyro vs laju loop.** Baca register konfigurasi IMU Anda (mis. MPU6050: `SMPLRT_DIV` 0x19 dan `CONFIG`/DLPF 0x1A). Laju output = gyro rate / (1 + SMPLRT_DIV). Pada MPU6050, gyro rate internal 1 kHz jika DLPF aktif dan 8 kHz jika DLPF mati. Jika laju output < laju loop, loop membaca sampel yang sama dua kali, sehingga `delta` D = 0 lalu melompat. Ini noise D yang buruk. *Pembanding INAV:* gyro 4000 Hz, dua kali laju PID 2000 Hz, dengan PT1 anti-aliasing 250 Hz di laju gyro (`src/main/sensors/gyro.c:575`).

6. **Urutan operasi dan latensi gyro→motor (µs).** Pastikan satu iterasi menjalankan baca gyro → filter → PID → mixer → tulis motor **berurutan dan berdekatan**, seperti [urutan kanonik](#urutan-kanonik-satu-iterasi). Jangan sampai PID memakai gyro dari iterasi lain, atau motor ditulis oleh task terpisah dengan laju berbeda. Ukur: GPIO A naik tepat sebelum baca gyro, GPIO B naik tepat setelah tulis LEDC/MCPWM/RMT. Selisihnya adalah latensi komputasi, yang seharusnya jauh di bawah satu periode loop (< 500 µs pada 2000 Hz).

7. **Laju update sinyal ESC (Hz).** Ukur frekuensi sinyal di pin motor dengan scope. *Pembanding INAV:* default OneShot125 1000 Hz. DShot300 8000 Hz batas atas pengiriman (`src/main/drivers/pwm_output.c:625-647`). Jika ESP32 Anda mengirim PWM servo 50 Hz (periode 20 ms) ke ESC, motor hanya menerima perintah baru tiap 20 ms. Itu 40 kali lebih lambat dari loop 2000 Hz, dan itu delay besar di dalam loop kontrol. Rinciannya di [06-output-motor.md](06-output-motor.md).
