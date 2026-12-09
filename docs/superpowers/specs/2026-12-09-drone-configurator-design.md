# Desain: Drone Configurator (fork INAV Configurator)

Tanggal: 2026-12-09

## Intent / kenapa

Pemilik proyek membangun drone quad dengan misi **waypoint** yang stabil seperti DJI.
Quad buatannya sendiri (ESP32 + ESP-FC + sensor murah) tidak stabil. Rencananya:

- **Otak terbang:** FC STM32 dengan firmware **INAV** (stabil, waypoint sudah jadi).
- **Komunikasi:** ESP32 dengan firmware **DroneBridge for ESP32** (WiFi ke UART, meneruskan MSP).
- **UI:** aplikasi desktop dengan tampilan sendiri. Pengguna awam bisa **flash firmware ke STM32
  dan ESP32 langsung dari aplikasi**, tanpa web flasher, karena "kebanyakan orang tidak mengerti".

Tujuan sampingan: belajar, dengan membedah kode yang sudah terbukti jalan.

## Goals

1. Aplikasi desktop hasil fork **INAV Configurator** (Electron + Vite + electron-forge, jQuery, GPL-3.0).
2. **Flash STM32/INAV** dari aplikasi. Fitur ini sudah ada (`tabs/firmware_flasher.*`) dan dipertahankan.
3. **Flash ESP32/DroneBridge** dari aplikasi. Fitur baru:
   pilih port serial → pilih/unduh firmware DroneBridge → flash → progress dan hasil.
4. **Connect lewat WiFi** ke DroneBridge (TCP). Fitur ini sudah ada (`js/main/tcp.js`).
   Dibuat mudah: satu tombol/preset "Connect via DroneBridge" dengan IP/port default yang bisa diubah.
5. Semua fitur INAV yang ada (setup, PID, mixer, ports, mission control untuk waypoint, dll.) tetap jalan.
6. **Wizard "Sambungkan ESP32 ↔ FC"** (satu alur klik):
   setel DroneBridge (pin TX/RX, baud, mode MSP/transparent, SSID/password WiFi) lewat API HTTP-nya,
   dan aktifkan MSP di UART yang dipilih pada INAV lewat MSP (seperti yang dilakukan tab Ports), dengan baud yang sama.
   Wizard menanyakan nomor UART FC dan pin ESP32 yang dipakai kabel, lalu memverifikasi dengan connect TCP + baca versi FC.
7. **Tampilan diganti** (branding, warna, layout). Detail visualnya diputuskan di fase terpisah (lihat di bawah).

## Non-goals

- Tidak menulis firmware flight controller sendiri.
- Tidak port INAV ke ESP32.
- Tidak membuat protokol komunikasi baru. Tetap MSP apa adanya.
- Tidak ada versi website.
- Tidak memperbaiki stabilitas quad ESP-FC yang lama. Itu urusan terpisah.
- Tidak menambah fitur pin remap di INAV. Pin INAV dikunci per target saat compile.

## Anti-goals (gagal walau "jalan")

- Flash yang bisa membuat board tidak bisa dipakai tanpa pesan jelas cara pulihnya.
- Pengguna awam harus membuka terminal, menginstal Python/esptool, atau web flasher.
- Fitur INAV asli rusak karena ganti tampilan.

## Constraints

- **Hanya untuk pemilik sendiri, hanya Linux.** Tidak perlu installer bertanda tangan, auto-update, Windows/macOS,
  atau rilis publik. Lisensi fork tetap GPL-3.0 (kewajiban publikasi source baru berlaku kalau disebarkan).
- Linux: akses serial butuh grup `dialout` dan DFU STM32 butuh udev rule. Aplikasi mendeteksi kalau akses ditolak
  dan menampilkan perintah perbaikannya.
- Upstream aktif (v9.1.x, update Desember 2026). Fork harus bisa menarik update upstream,
  jadi perubahan dibuat seminimal dan seterpisah mungkin (file baru > mengubah file lama).
- Flash ESP32 tanpa dependensi eksternal di mesin pengguna, jadi pakai **esptool-js** (library resmi Espressif).
  Catatan: esptool-js memakai Web Serial API. Di Electron, ini perlu handler `select-serial-port`
  di session, atau adapter transport ke `serialport` yang sudah dipakai INAV. Builder memilih salah satu.

## Approaches (dipilih: 1)

1. **Fork INAV Configurator, ganti tampilan, tambah flash ESP32.** ← DIPILIH.
   Paling cepat, risikonya kecil, dan flash STM32/MSP/waypoint/TCP sudah jadi. Kekurangannya: GPL-3 dan kode lama besar.
2. **Aplikasi baru dari nol.** Paling dalam belajarnya, tapi butuh berbulan-bulan dan flash STM32 rawan. Ditolak.
3. **Aplikasi baru, contek modul bertahap.** Jalan tengah, tapi lebih lambat dari 1. Bisa jadi jalur nanti.

Website dicoret karena pemilik tidak mau.

## Keputusan yang sudah diambil

- Firmware: INAV (STM32) + DroneBridge (ESP32). Komunikasi MSP, lewat USB atau TCP/WiFi.
- Basis UI: fork INAV Configurator.
- Flash kedua chip dari dalam aplikasi.

## Panggilan saya (bisa dikoreksi)

- Flash ESP32 menjadi **tab baru** "ESP32 / DroneBridge", di samping tab Firmware Flasher yang ada.
  Tujuannya supaya file upstream tidak banyak berubah.
- Firmware DroneBridge diambil dari **GitHub Releases DroneBridge/ESP32** (online), hanya online (keputusan pemilik 2026-12-09).
  Varian chip (ESP32 / S3 / C3) dideteksi otomatis oleh esptool-js, dan file yang cocok dipilih.
- Bahasa UI: ikuti i18n INAV yang ada. Tambah string Bahasa Indonesia untuk fitur baru.
- Board ESP32 yang didukung: DevKit biasa (CP210x/CH340) + ESP32-S3/C3. Aplikasi menampilkan instruksi
  "tahan tombol BOOT" bila gagal masuk bootloader.
- Flash ESP32 default **update** (hanya partisi aplikasi, setting DroneBridge tetap). Opsi **"hapus total"**
  untuk instalasi pertama/pemulihan, dengan peringatan bahwa setting hilang.
- FC memakai **target INAV resmi** dari rilis INAV (tidak ada build khusus). Flasher STM32 tidak diubah.
- Urutan kerja: (a) fork + build jalan apa adanya → (b) tab flash ESP32 → (c) preset connect DroneBridge
  → (d) wizard sambungkan ESP32 ↔ FC → (e) ganti tampilan.

## Fase tampilan (belum diputuskan)

Bentuk tampilan baru (warna, layout, tab mana yang disembunyikan untuk pengguna awam) diputuskan
bersama pemilik lewat mockup **sebelum** fase (e). Fase (a)–(d) tidak bergantung pada ini.

## Diserahkan ke builder

- Cara integrasi esptool-js di Electron (Web Serial vs adapter serialport).
- Struktur kode tab baru mengikuti pola `tabs/*.html` + `tabs/*.js` yang ada.
- Detail API setting DroneBridge (endpoint, format JSON). Verifikasi di versi DroneBridge terbaru;
  kalau tidak ada API yang stabil, fallback: tulis setting saat flash, atau buka halaman web DroneBridge di dalam aplikasi.
- Cara memetakan aset release DroneBridge ke varian chip. Cek format asetnya di release terbaru.
- Tes: ikuti `npm test` yang ada. Tambah tes unit untuk logika pemilihan file firmware.
  Flash nyata diuji manual di hardware.
