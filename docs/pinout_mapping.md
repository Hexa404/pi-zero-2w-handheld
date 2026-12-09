# Pemetaan Pinout & Arsitektur Hardware GamePi Zero 2 W (Layar 5", 16 Tombol, Tanpa ADC)

Dokumen ini adalah acuan resmi alokasi pinout GPIO Raspberry Pi Zero 2 W, koneksi periferal, jalur daya, dan pemetaan 16 tombol kontrol.

---

## 1. Ringkasan Arsitektur Sistem (Murni Zero-Overhead)

* **SBC**: Raspberry Pi Zero 2 W (Quad-Core Cortex-A53, 512 MB RAM).
* **OS**: RetroPie (boot langsung ke EmulationStation, tanpa desktop GUI).
* **Layar**: Monitor 5" TFT LCD (Controller Board `ZCD-630A-4.3D_V4.0`, IC AMT630A).
* **Jalur Video**: Pad `TV` di bawah Raspberry Pi disolder ke pin `AV1`/`AV2` board layar + GND bersama (Composite NTSC 60Hz, 800 x 480 / 480 x 272).
* **Audio**: Audio PWM Mono (GPIO 18) -> Mini Amplifier HW-104 (PAM8403, suplai 5V) -> 1 Speaker (1.5W 4 Ohm).
* **Input Digital (16 Tombol)**: Langsung ke pin GPIO dan GND tanpa resistor eksternal (menggunakan internal pull-up kernel `gpio-keys`, 0% CPU).
  * 4 Tombol D-Pad (Up, Down, Left, Right)
  * 4 Tombol Aksi Depan (A, B, X, Y)
  * 2 Tombol Bahu Atas (L1, R1)
  * 2 Tombol Trigger Bodi Belakang (L2, R2 - Switch Gateron Low Profile Red)
  * 4 Tombol Kapsul Hitam Depan (Select, Hotkey, Menu, Start)
* **Sensor Baterai / ADC**: **TIDAK DIGUNAKAN** (Sistem murni mengandalkan indikator fisik modul baterai/charger, tanpa daemon I2C background).
* **Port USB Eksternal**: Solder langsung ke test pad `PP22` (D+), `PP23` (D-), 5V, dan GND.

---

## 2. Tabel Pemetaan Lengkap Header 40-Pin GPIO (16 Tombol)

| Pin Fisik | Nama Pin / Fungsi BCM | Terhubung Ke | Konfigurasi / Mode | Keterangan |
| :---: | :---: | :---: | :---: | :---: |
| **Pin 1** | 3V3 Power | **Bebas (Cadangan)** | Suplai Daya 3.3V | ADC ditiadakan, pin bebas |
| **Pin 2** | 5V Power | Suplai Daya Utama (+5V) | Suplai Daya 5V | Dari saklar geser powerbank |
| **Pin 3** | GPIO 2 (SDA) | **Bebas (Cadangan)** | GPIO Bebas | I2C dimatikan |
| **Pin 4** | 5V Power | Suplai HW-104 (+5V) | Suplai Daya 5V | Rail daya 5V audio |
| **Pin 5** | GPIO 3 (SCL) | **Bebas (Cadangan)** | GPIO Bebas | I2C dimatikan |
| **Pin 6** | GND | Ground Sistem | Ground | Ground bersama |
| **Pin 7** | GPIO 4 | **Tombol Belakang L2** | Input Active-Low (Pull-Up Internal) | Switch Gateron bodi belakang kiri (keycode 18 / KEY_E) |
| **Pin 8** | GPIO 14 (TXD) | **Bebas (Cadangan)** | UART Serial TX | Dibiarkan untuk keperluan debugging |
| **Pin 9** | GND | Ground Sistem | Ground | Ground bersama |
| **Pin 10** | GPIO 15 (RXD) | **Bebas (Cadangan)** | UART Serial RX | Dibiarkan untuk keperluan debugging |
| **Pin 11** | GPIO 17 | **Tombol Aksi A** | Input Active-Low (Pull-Up Internal) | Tombol bulat depan kanan (keycode 44 / KEY_Z) |
| **Pin 12** | GPIO 18 (PWM) | Modul HW-104 (Input L) | Audio PWM Mono | Driver `audremap,pins_18_19` |
| **Pin 13** | GPIO 27 | **Tombol Aksi B** | Input Active-Low (Pull-Up Internal) | Tombol bulat depan bawah (keycode 45 / KEY_X) |
| **Pin 14** | GND | Modul HW-104 (Input GND) | Ground Audio | Ground bersama |
| **Pin 15** | GPIO 22 | **Tombol Aksi X** | Input Active-Low (Pull-Up Internal) | Tombol bulat depan atas (keycode 30 / KEY_A) |
| **Pin 16** | GPIO 23 | **Tombol Aksi Y** | Input Active-Low (Pull-Up Internal) | Tombol bulat depan kiri (keycode 31 / KEY_S) |
| **Pin 17** | 3V3 Power | **Bebas (Cadangan 3.3V)** | Suplai Daya 3.3V | Rail 3.3V Raspi |
| **Pin 18** | GPIO 24 | **Tombol Bahu L1** | Input Active-Low (Pull-Up Internal) | Tombol bahu atas kiri (keycode 16 / KEY_Q) |
| **Pin 19** | GPIO 10 (SPI_MOSI)| **Bebas (Cadangan)** | GPIO Bebas | SPI dimatikan |
| **Pin 20** | GND | Ground Sistem | Ground | Ground bersama |
| **Pin 21** | GPIO 9 (SPI_MISO) | **Bebas (Cadangan)** | GPIO Bebas | SPI dimatikan |
| **Pin 22** | GPIO 25 | **Tombol Bahu R1** | Input Active-Low (Pull-Up Internal) | Tombol bahu atas kanan (keycode 17 / KEY_W) |
| **Pin 23** | GPIO 11 (SPI_SCLK)| **Bebas (Cadangan)** | GPIO Bebas | SPI dimatikan |
| **Pin 24** | GPIO 8 (SPI_CE0)  | **Tombol Depan MENU** | Input Active-Low (Pull-Up Internal) | Kapsul hitam kanan atas 1 (keycode 1 / KEY_ESC) |
| **Pin 25** | GND | Ground Sistem | Ground | Ground bersama |
| **Pin 26** | GPIO 7 (SPI_CE1)  | **Tombol Depan HOTKEY**| Input Active-Low (Pull-Up Internal) | Kapsul hitam kiri atas 2 (keycode 56 / KEY_LEFTALT) |
| **Pin 27** | GPIO 0 (ID_SD)    | **Terlarang (ID EEPROM)**| Reserved | Jangan hubungkan kabel ke pin ini |
| **Pin 28** | GPIO 1 (ID_SC)    | **Terlarang (ID EEPROM)**| Reserved | Jangan hubungkan kabel ke pin ini |
| **Pin 29** | GPIO 5 | **Tombol D-Pad UP** | Input Active-Low (Pull-Up Internal) | Arah atas (keycode 103 / KEY_UP) |
| **Pin 30** | GND | Titik Ground 16 Tombol | Ground | Daisy-chain ground tombol |
| **Pin 31** | GPIO 6 | **Tombol D-Pad DOWN** | Input Active-Low (Pull-Up Internal) | Arah bawah (keycode 108 / KEY_DOWN) |
| **Pin 32** | GPIO 12 | **Tombol D-Pad RIGHT**| Input Active-Low (Pull-Up Internal) | Arah kanan (keycode 106 / KEY_RIGHT) |
| **Pin 33** | GPIO 13 | **Tombol D-Pad LEFT** | Input Active-Low (Pull-Up Internal) | Arah kiri (keycode 105 / KEY_LEFT) |
| **Pin 34** | GND | Ground Sistem | Ground | Ground bersama |
| **Pin 35** | GPIO 19 | **Bebas (Cadangan)** | GPIO Bebas | I2S tidak dipakai |
| **Pin 36** | GPIO 16 | **Tombol Depan START**| Input Active-Low (Pull-Up Internal) | Kapsul hitam kanan atas 2 (keycode 28 / KEY_ENTER) |
| **Pin 37** | GPIO 26 | **Tombol Depan SELECT**| Input Active-Low (Pull-Up Internal) | Kapsul hitam kiri atas 1 (keycode 54 / KEY_RIGHTSHIFT) |
| **Pin 38** | GPIO 20 | **Tombol Belakang R2** | Input Active-Low (Pull-Up Internal) | Switch Gateron bodi belakang kanan (keycode 19 / KEY_R) |
| **Pin 39** | GND | Ground Sistem | Ground | Ground bersama |
| **Pin 40** | GPIO 21 | **Bebas (Cadangan)** | GPIO Bebas | I2S tidak dipakai |

---

## 3. Aturan Pengkabelan Tombol (Daisy-Chain GND)

* Setiap tombol hanya membutuhkan **2 kabel**:
  1. Kabel sinyal langsung ke pin GPIO Raspberry Pi terkait.
  2. Kabel ground disambungkan secara beranting (**daisy-chain**) dari satu tombol ke tombol lainnya, lalu berujung pada satu titik pin GND di header Raspberry Pi (misal Pin 30).
* **TIDAK PERLU RESISTOR**: Internal pull-up diaktifkan otomatis oleh driver `gpio-keys`.
