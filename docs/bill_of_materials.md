# Bill of Materials (BOM) & Hardware Checklist

Project: Handheld Retro Console (Raspberry Pi Zero 2 W)
Status: On Hold (Menunggu pengadaan komponen hardware)

---

## 1. Komponen Inti (Core SBC)
*   **Raspberry Pi Zero 2 W**:
    *   Prosesor: Quad-core 64-bit ARM Cortex-A53 @ 1 GHz
    *   RAM: 512 MB LPDDR2
    *   Konektivitas: Wi-Fi 2.4 GHz 802.11 b/g/n, Bluetooth 4.2 BLE
    *   Status: Sudah dimiliki / direncanakan.

---

## 2. Layar / Display (Target Pembelian)
*   **Layar 3.5 inch HDMI IPS**:
    *   Interface: HDMI (Native Hardware Video Output, 60 FPS murni, 0% beban CPU).
    *   Tipe Panel: IPS (Viewing angle lebar, warna tajam tanpa inversi).
    *   Resolusi Rekomendasi: 480 x 320 atau 800 x 480 piksel.
    *   Fitur Wajib/Disarankan: Memiliki audio jack 3.5 mm atau terminal speaker onboard.
    *   Aksesori Sambungan: Kabel Ribbon Flat FPC Mini-HDMI to HDMI atau PCB U-Shape Adapter.
    *   Estimasi Harga: Rp250.000 s/d Rp350.000.
    *   Status: Target Belanja (Saving up).

---

## 3. Sistem Audio (Jika Belum Terintegrasi di Layar)
*   **Modul I2S DAC Mono Amplifier (MAX98357A)**:
    *   Daya: 3W Class-D amplifier.
    *   Komunikasi: I2S Digital Audio (GPIO 18, 19, 21).
*   **Mini Speaker**:
    *   Impedansi: 8 Ohm, 1W s/d 2W (diameter 20 mm - 28 mm, profil tipis).
    *   Status: Opsional (hanya jika layar tidak membawa audio).

---

## 4. Input & Tombol Kontrol
*   **Direct GPIO Tactile Switches / Silicone Membrane**:
    *   D-Pad: Atas, Bawah, Kiri, Kanan (4 switch).
    *   Action Buttons: A, B, X, Y (4 switch).
    *   Shoulder Buttons: L, R (2 switch).
    *   System Buttons: Start, Select (2 switch).
    *   Metode: Active-Low (terhubung ke GND dengan software internal pull-up).
*   **Analog Stick (Opsional)**:
    *   PSP 1000/2000 slider stick atau Nintendo Switch Joy-Con stick + ADC I2C (ADS1115).
    *   Status: Belum dibeli.

---

## 5. Manajemen Daya & Baterai
*   **Baterai**: LiPo / Li-ion 3.7V Flat Pouch (1500 mAh s/d 2500 mAh) dengan proteksi PCM onboard.
*   **Power Boost & Charger**: Modul 5V Boost Converter dengan arus output kontinu minimal 2A (misal modul terintegrasi IP5306 atau TP4056 + booster terpisah).
*   **Safe Shutdown Handshake**:
    *   GPIO 3: Trigger shutdown.
    *   GPIO 4: Status sinyal power cut-off.
    *   Status: Belum dibeli.

---

## 6. Casing & Mekanikal
*   **3D Printed Enclosure**: Didesain menggunakan FreeCAD (parametric workflow) di folder `enclosure/`.
*   Form factor target: Horizontal (ala GBA/PSP) dengan ventilasi pasif untuk Pi Zero 2 W.

