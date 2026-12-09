# Desain: Dokumentasi bedah firmware INAV

Tanggal: 2026-12-09

## Intent / kenapa

Pemilik ingin **memahami secara mendalam apa yang membuat drone stabil** dengan membedah firmware INAV,
lalu memakai pemahaman itu untuk **membandingkan dengan firmware buatannya sendiri**
(quad ESP32 yang tidak stabil vs single-rotor ESP32 yang stabil). Tampilan configurator tidak dipersoalkan.
Hasilnya adalah kumpulan file Markdown yang mudah dibaca.

## Goals

1. Satu set dokumen `.md` yang menjelaskan **sangat dalam** (konsep, rumus, bedah kode C baris demi baris,
   alasan desain) jalur dari sensor ke motor, ditambah navigasi dan waypoint.
2. Tiap dokumen memuat: konsep → rumus/matematika → bedah kode (file:baris) → setting yang memengaruhinya
   (nama CLI, default, efek) → "apa yang harus dicek di firmware Anda".
3. Bab penutup: **checklist pembanding** berisi hal yang wajib ada di firmware stabil. Kalau kode pemilik
   tersedia, checklist ini diisi menjadi perbandingan nyata.

## Non-goals

- Tidak menulis ulang `docs/Settings.md` INAV (referensi semua setting sudah ada). Cukup setting yang relevan, ditaut ke sana.
- Tidak membahas fixed-wing, rover, boat, VTOL, OSD, LED, VTX, blackbox internals, atau programming framework.
  Fokus pada multirotor.
- Tidak ada eksperimen SITL (approach 3). Bisa ditambah belakangan.
- Tidak mengubah firmware.

## Anti-goals

- Dokumen yang hanya memparafrasekan kode tanpa menjelaskan *kenapa*.
- Nomor baris yang tidak cocok dengan kode (karena versinya tidak dikunci).
- Klaim tentang perilaku firmware yang tidak bisa ditunjukkan di kode.

## Constraints

- Sumber: **INAV firmware tag `9.1.0`** (rilis terbaru, 2026-07-09), di-clone ke `revers-CleanFlight/inav-src/` (hanya baca).
  Semua rujukan berbentuk `src/main/flight/pid.c:123` pada tag itu.
- Fokus multirotor (quad X).
- Bahasa Indonesia. Istilah teknis tetap dalam bahasa Inggris dengan penjelasan saat pertama muncul.
- Rumus ditulis dalam Markdown biasa/LaTeX inline (`$...$`). Diagram berupa ASCII atau Mermaid.

## Approaches (dipilih: 1)

1. **Mengikuti jalur data, dari sensor sampai motor.** ← DIPILIH. Satu cerita utuh tentang kenapa drone stabil.
2. Satu dokumen per file kode. Lengkap tapi ceritanya terpotong. Ditolak.
3. Approach 1 + eksperimen SITL. Paling kuat tapi besar. Ditunda.

## Struktur dokumen (`docs/firmware/`)

| File | Isi |
|---|---|
| `README.md` | Peta isi, urutan baca, cara membaca rujukan kode, glosarium |
| `00-gambaran-besar.md` | Arsitektur, loop utama, scheduler, timing (gyro/PID loop rate), alur satu siklus |
| `01-sensor-gyro-acc.md` | Driver gyro/acc, sampling, alignment/orientasi board, kalibrasi |
| `02-filter.md` | LPF, notch dinamis + analisis FFT gyro, RPM filter, filter D-term, kenapa getaran merusak kestabilan |
| `03-estimasi-sikap-imu.md` | Complementary filter/Mahony, quaternion, koreksi acc & mag |
| `04-pid.md` | Rate loop & angle loop, P/I/D/FF, I-term relax, anti-windup, TPA, rates |
| `05-mixer.md` | Mixer quad X, saturasi, airmode, prioritas yaw |
| `06-output-motor.md` | DShot/PWM/OneShot, idle, kenapa protokol ESC penting |
| `07-navigasi-estimasi-posisi.md` | Estimator posisi (GPS + baro + acc), tahan ketinggian & posisi multicopter |
| `08-waypoint.md` | Mission & state machine waypoint, aksi WP (WAYPOINT, POSHOLD_TIME, POSHOLD_UNLIM, RTH, LAND, JUMP); **cara misi masuk/keluar FC**: pesan MSP waypoint (format byte), batas jumlah WP, penyimpanan misi, telemetri yang dibaca UI. Sisi configurator (`js/waypoint*.js`, `tabs/mission_control.js` di `configurator/`) ikut dibedah |
| `09-setting-penting.md` | Setting kunci per bab: nama CLI, default, satuan, efek di kode |
| `10-checklist-pembanding.md` | Checklist firmware stabil + tabel perbandingan dengan firmware pemilik (jika kodenya ada) |

## Panggilan saya (bisa dikoreksi)

- Bahasa Indonesia, lokasi `docs/firmware/`, versi dikunci ke tag 9.1.0.
- Panjang mengikuti isi. Tidak ada batas halaman.
- **Kode firmware pemilik belum ada (dikonfirmasi 2026-12-09).** Semua bagian "apa yang harus dicek di firmware Anda" ditulis generik
  untuk firmware quad buatan sendiri di ESP32. Bab 10 berisi checklist + tabel perbandingan dengan kolom pemilik kosong,
  diisi nanti saat kodenya tersedia.
- Bab 08 mencakup protokol MSP waypoint karena proyek berikutnya adalah UI yang mengutamakan waypoint.
- Kalau fitur yang disebut di tabel ternyata tidak ada atau bernama lain di 9.1.0, tulis sesuai kode yang benar-benar ada.

## Diserahkan ke penulis

- Pembagian sub-bagian dalam tiap bab, pilihan potongan kode yang dikutip (pendek, dengan rujukan baris).
- Diagram mana yang perlu.

## Sesudah ini

Proyek berikutnya, dibahas terpisah setelah dokumen selesai: **UI baru yang lebih user-friendly, mengutamakan
waypoint** (memetakan rute di peta, terbang antar titik, atau diam di titik).
