# Carte Waveshare ESP32-S3-Touch-LCD-7 & Interface K1

Ce document résume les caractéristiques de la carte **Waveshare ESP32-S3-Touch-LCD-7** (dalle RGB 800×480) et l'affectation complète des broches GPIO dans **Quansheng_ESP32_io**.

![Brochage Waveshare ESP32-S3-Touch-LCD-7 et interface K1](images/waveshare_pinout.png)

---

## 1. Caractéristiques matérielles

- **MCU** : ESP32-S3 dual-core 240 MHz, 320 Ko SRAM interne.
- **Mémoire Flash** : **8 Mo** (table `partitions.csv` : `app0` 3 Mo + `app1` 3 Mo + `spiffs/LittleFS` 1,9 Mo + `nvs` + `coredump`).
- **PSRAM** : **8 Mo OPI** (indispensable pour le framebuffer 800×480×2 = 750 Ko, le `canvas`, le `bgCache` et les tampons TLS/SSTV/FT8).
- **USB** : Port **USB natif** (Hardware CDC/JTAG, `ARDUINO_USB_CDC_ON_BOOT=1`) utilisé pour la console série (`115200` bauds) et le flashage, afin de ne **jamais** envoyer de logs sur UART2 (GPIO43/44).
- **Écran** : Dalle RGB 7" 800×480 (ST7262), bus parallèle 16 bits RGB565.
- **Tactile** : Contrôleur capacitif **GT911** sur I2C (`0x5D` ou `0x14`).
- **Extension I2C** : **CH422G** (`0x24` / `0x38`) pilotant les signaux auxiliaires (`EXIO1..EXIO5`).

---

## 2. Tableau complet des GPIO utilisés

### Liaison série & pilotage du Quansheng UV-K5 (Prise K1)
| Signal | GPIO | Direction | Câblage vers prise K1 / Interface |
| :--- | :---: | :---: | :--- |
| **UART2 TX** | `GPIO 43` | ESP → Poste | Via résistance 330 Ω → corps du jack 3,5 mm (RX poste) |
| **UART2 RX** | `GPIO 44` | Poste → ESP | Liaison directe ← anneau du jack 2,5 mm (TX poste) |
| **PTT (Alternat)** | `GPIO 13` | ESP → Poste | Via R9 (4,7 kΩ) → Q1 (2N2222) → met RX/PTT à la masse |
| **Audio RX** | `GPIO 6` | Poste → ESP | ADC1 continu 19,2 kHz ← diviseur + centrage 1,65 V ← pointe jack 3,5 mm |
| **Audio TX** | `GPIO 11` | ESP → Poste | PWM/PDM → filtre passe-bas 2 cellules + P1 + C4 → pointe jack 2,5 mm |

> **Important :** Placer le commutateur matériel de la carte Waveshare sur **UART2** pour router `GPIO 43/44` vers le bornier UART2.

### Bus I2C & Extension CH422G
| Signal | GPIO / Reg | Rôle |
| :--- | :---: | :--- |
| **I2C SDA** | `GPIO 8` | Données I2C (CH422G + GT911 + RTC éventuelle) |
| **I2C SCL** | `GPIO 9` | Horloge I2C |
| **TP_INT** | `GPIO 4` | Interruption tactile GT911 (forcée à `0` au reset → adresse `0x5D`) |
| **CH422G EXIO1** | bit `0x02` | `TP_RST` — Reset matériel du contrôleur tactile GT911 |
| **CH422G EXIO2** | bit `0x04` | `LCD_BL` — Rétroéclairage de la dalle 7" |
| **CH422G EXIO3** | bit `0x08` | `LCD_RST` — Reset de la dalle LCD |
| **CH422G EXIO4** | bit `0x10` | `SD_CS` — Chip Select carte microSD (non utilisé avec PTT sur GPIO13) |
| **CH422G EXIO5** | bit `0x20` | `USB_SEL` — `0` = USB natif actif (par défaut), `1` = CAN actif |

### Bus RGB 16 bits (Dalle 800×480)
| Signal | GPIO |
| :--- | :--- |
| **HSYNC / VSYNC / DE / PCLK** | `46` / `3` / `5` / `7` |
| **B3..B7** | `14, 38, 18, 17, 10` |
| **G2..G7** | `39, 0, 45, 48, 47, 21` |
| **R3..R7** | `1, 2, 42, 41, 40` |
