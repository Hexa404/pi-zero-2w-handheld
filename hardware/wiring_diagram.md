# Panduan Pengkabelan Lengkap (Wiring Diagram) GamePi Zero 2 W
## Layar 5" Composite, 16 Tombol Direct GPIO, Audio PWM Mono (HW-104), Tanpa ADC

Dokumen ini adalah acuan resmi jalur penyolderan perangkat keras untuk GamePi Zero 2 W versi **Ultra-Minimalist (Murni Hardware Native, Tanpa ADC ADS1115)**.

---

## 1. Peta Header 40-Pin Raspberry Pi Zero 2 W (Tampak Atas)

```text
       [BARIS ATAS - PIN GENAP]
Pin 02 : 5V Power       ------> Input Daya 5V Raspi (dari saklar utama)
Pin 04 : 5V Power       ------> Suplai +5V Modul HW-104 (PAM8403)
Pin 06 : GND            ------> Ground Bersama
Pin 08 : GPIO 14 (TX)   ------> [BEBAS / UART Serial Debug]
Pin 10 : GPIO 15 (RX)   ------> [BEBAS / UART Serial Debug]
Pin 12 : GPIO 18 (PWM)  ------> Ke Input Audio L Modul HW-104 (Sinyal Suara)
Pin 14 : GND            ------> Ground Bersama
Pin 16 : GPIO 23 (Y)    ------> Tombol Aksi Y (Kaki Sinyal)
Pin 18 : GPIO 24 (L1)   ------> Tombol Bahu Kiri L1 (Kaki Sinyal)
Pin 20 : GND            ------> Ground Bersama
Pin 22 : GPIO 25 (R1)   ------> Tombol Bahu Kanan R1 (Kaki Sinyal)
Pin 24 : GPIO 08 (MENU) ------> Tombol Kapsul Kanan Atas 1 (MENU)
Pin 26 : GPIO 07 (HOTK) ------> Tombol Kapsul Kiri Atas 2 (HOTKEY)
Pin 28 : ID_SC          ------> [DILARANG DIGUNAKAN / EEPROM ID]
Pin 30 : GND            ------> Ground Bersama (Titik Ground 16 Tombol)
Pin 32 : GPIO 12 (RGT)  ------> Tombol D-Pad RIGHT (Kaki Sinyal)
Pin 34 : GND            ------> Ground Bersama
Pin 36 : GPIO 16 (STR)  ------> Tombol Kapsul Kanan Atas 2 (START)
Pin 38 : GPIO 20 (R2)   ------> Switch Belakang R2 (Gateron Red)
Pin 40 : GPIO 21        ------> [BEBAS / Cadangan]
---------------------------------------------------------------------
Pin 01 : 3.3V Power     ------> [BEBAS / Cadangan 3.3V - Tidak Dipakai]
Pin 03 : GPIO 02 (SDA)  ------> [BEBAS / Cadangan I2C - Tidak Dipakai]
Pin 05 : GPIO 03 (SCL)  ------> [BEBAS / Cadangan I2C - Tidak Dipakai]
Pin 07 : GPIO 04 (L2)   ------> Switch Belakang L2 (Gateron Red)
Pin 09 : GND            ------> Ground Bersama
Pin 11 : GPIO 17 (A)    ------> Tombol Aksi A (Kaki Sinyal)
Pin 13 : GPIO 27 (B)    ------> Tombol Aksi B (Kaki Sinyal)
Pin 15 : GPIO 22 (X)    ------> Tombol Aksi X (Kaki Sinyal)
Pin 17 : 3.3V Power     ------> [BEBAS / Cadangan 3.3V]
Pin 19 : GPIO 10 (MOSI) ------> [BEBAS / Cadangan SPI]
Pin 21 : GPIO 09 (MISO) ------> [BEBAS / Cadangan SPI]
Pin 23 : GPIO 11 (SCLK) ------> [BEBAS / Cadangan SPI]
Pin 25 : GND            ------> Ground Bersama
Pin 27 : ID_SD          ------> [DILARANG DIGUNAKAN / EEPROM ID]
Pin 29 : GPIO 05 (UP)   ------> Tombol D-Pad UP (Kaki Sinyal)
Pin 31 : GPIO 06 (DWN)  ------> Tombol D-Pad DOWN (Kaki Sinyal)
Pin 33 : GPIO 13 (LFT)  ------> Tombol D-Pad LEFT (Kaki Sinyal)
Pin 35 : GPIO 19        ------> [BEBAS / Cadangan]
Pin 37 : GPIO 26 (SEL)  ------> Tombol Kapsul Kiri Atas 1 (SELECT)
Pin 39 : GND            ------> Ground Bersama
       [BARIS BAWAH - PIN GANJIL]
```

---

## 2. Checklist Murni Solder (Point-to-Point)

### A. 16 Tombol Digital (Direct GPIO + Daisy-Chain GND):
* **D-Pad:**
  * `UP`    -> Pin 29 (GPIO 5)
  * `DOWN`  -> Pin 31 (GPIO 6)
  * `LEFT`  -> Pin 33 (GPIO 13)
  * `RIGHT` -> Pin 32 (GPIO 12)
* **Tombol Aksi Depan:**
  * `A`     -> Pin 11 (GPIO 17)
  * `B`     -> Pin 13 (GPIO 27)
  * `X`     -> Pin 15 (GPIO 22)
  * `Y`     -> Pin 16 (GPIO 23)
* **Tombol Bahu Atas (Putih):**
  * `L1`    -> Pin 18 (GPIO 24)
  * `R1`    -> Pin 22 (GPIO 25)
* **Switch Belakang (Gateron Low Profile):**
  * `L2`    -> Pin 7 (GPIO 4)
  * `R2`    -> Pin 38 (GPIO 20)
* **4 Tombol Kapsul Hitam Depan:**
  * `SELECT`-> Pin 37 (GPIO 26)
  * `HOTKEY`-> Pin 26 (GPIO 7)
  * `MENU`  -> Pin 24 (GPIO 8)
  * `START` -> Pin 36 (GPIO 16)
* **Ground 16 Tombol:**
  * Kaki ke-2 dari seluruh 16 tombol digabung beranting (daisy-chain) menjadi 1 kawat, lalu disolder ke **Pin 30 (GND)**.

### B. Layar 5" Composite (Board ZCD-630A-4.3D):
* **Sinyal Video:** Test Pad **`TV`** (bawah PCB Raspi) -> Pin **`AV1`** (atau `AV2`) board layar.
* **Daya Layar:** Pin **`DC_IN`** layar -> Rail **+5V** utama (setelah saklar on/off).
* **Ground Layar:** Pin **`GND`** layar -> Rail **GND** bersama.

### C. Audio PWM Mono (Modul HW-104 / PAM8403) & 1 Speaker (Dengan Filter RC Optimal):
* **Rangkaian Pembagi Tegangan + Filter Low-Pass (antara Pin 12 GPIO 18 dan Input L HW-104):**
  * `R1 = 680 Ohm` (atau `1 kOhm`) seri dari **Pin 12 (GPIO 18)** ke titik tengah (`Node_Audio`).
  * `R2 = 100 Ohm` (atau `150 Ohm` jika `R1 = 1 kOhm`) dari `Node_Audio` ke **GND (Pin 14)**.
  * `C1 = 100 nF` (kode `104`, keramik/mylar) paralel dengan `R2` dari `Node_Audio` ke **GND (Pin 14)** (cutoff ~18,2 kHz).
  * Sambungkan `Node_Audio` -> Input **`L`** modul HW-104.
  * Jumper Input **`R`** modul HW-104 langsung ke **`GND`** input HW-104 (agar tidak menjadi antena noise).
* **Daya HW-104 (dengan Decoupling):**
  * Pin **`+5V`** HW-104 -> Rail **+5V** utama (atau Pin 4 header).
  * Pin **`GND`** HW-104 -> Rail **GND** bersama (atau Pin 6 header).
  * Tambahkan Elco `470 uF` (10V/16V) + keramik `100 nF` paralel di kaki `+5V` dan `GND` modul HW-104.
* **Ke 1 Speaker:**
  * Output **`L+`** HW-104 -> Kutub positif (+) Speaker (1.5W 4 Ohm).
  * Output **`L-`** HW-104 -> Kutub negatif (-) Speaker (1.5W 4 Ohm).
  *(Output `R+` dan `R-` dibiarkan kosong).*

### D. Daya Utama 5V (Baterai & Saklar DPDT):
* Baterai LiPo 3.7V -> Modul Charger/Booster 5V -> Saklar Geser DPDT.
* Output Saklar (+5V) dicabang ke:
  1. Test Pad **`PP1`** Raspi (atau Pin 2 header).
  2. Pin **`DC_IN`** board layar.
  3. Pin **`+5V`** HW-104.
* Ground Bersama (GND) dihubungkan ke Test Pad **`PP6`** Raspi dan seluruh GND modul.

### E. Port USB-A Eksternal (Opsional):
* Pin 1 USB (5V) -> Rail +5V Utama
* Pin 2 USB (D-) -> Test Pad **`PP23`** Raspi
* Pin 3 USB (D+) -> Test Pad **`PP22`** Raspi
* Pin 4 USB (GND) -> Ground bersama
