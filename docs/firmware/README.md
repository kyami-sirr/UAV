# Bedah Firmware INAV

Dokumentasi mendalam berbahasa Indonesia yang membedah firmware flight controller INAV.

Versi yang dibedah: INAV 9.1.0, commit e519b69.

## Urutan membaca

1. [00 - Gambaran besar](00-gambaran-besar.md)
2. [01 - Sensor gyro dan akselerometer](01-sensor-gyro-acc.md)
3. [02 - Filter](02-filter.md)
4. [03 - Estimasi sikap (IMU)](03-estimasi-sikap-imu.md)
5. [04 - PID](04-pid.md)
6. [05 - Mixer](05-mixer.md)
7. [06 - Output motor](06-output-motor.md)
8. [07 - Navigasi dan estimasi posisi](07-navigasi-estimasi-posisi.md)
9. [08 - Waypoint](08-waypoint.md)
10. [09 - Setting penting](09-setting-penting.md)
11. [10 - Checklist pembanding](10-checklist-pembanding.md)

## Cara membaca rujukan kode

Semua path relatif terhadap `inav-src/` (checkout INAV 9.1.0). Path yang diawali `configurator/` merujuk ke fork INAV Configurator.

**Rujukan satu baris (inline)**: path dan nomor baris di dalam backtick, misalnya `src/main/flight/pid.c:1234` atau rentang `src/main/flight/pid.c:1234-1250`.

**Kutipan kode**: blok ```` ```c ```` yang baris pertamanya adalah komentar `// path:baris` atau `// path:awal-akhir`, diikuti persis baris sumber tersebut (maksimal 40 baris). Contoh:

````
```c
// src/main/flight/pid.c:1234-1236
<tiga baris sumber, persis sama>
```
````

Semua rujukan dicek otomatis:

```
python3 docs/firmware/tools/check_refs.py docs/firmware/*.md
```

## Glosarium

