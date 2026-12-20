# Quansheng_ESP32_io — Station Tactile ESP32-S3 pour Quansheng UV-K5

**Auteur du projet :** **Jean-Luc — F4GSC** (version firmware `10.34`)  
**Cible matérielle :** Waveshare **ESP32-S3-Touch-LCD-7** (800×480, Flash 8 Mo, PSRAM OPI)

Ce projet pilote un portatif **Quansheng UV-K5** (ou Baofeng UV-5R / Retevis RT5R selon câblage K1) depuis un écran tactile 7 pouces, avec démodulateurs/modulateurs numériques embarqués et interface web complète.

![Interface VFO Quansheng_ESP32](images/image1.png)

https://github.com/espressif/arduino-esp32



https://egzumer.github.io/uvtools/?firmwareURL=https://github.com/egzumer/uv-k5-firmware-custom/releases/download/v0.22/egzumer_v0.22.packed.bin

avec

UV-K5_OEFW-K5EXT10.packed.bin



---

## 1. Fonctionnalités principales

- **VFO A/B & Mémoires** : réglage fréquences, pas, décalage relais, CTCSS/DCS, puissance, squelch, INV, SPLIT, scan et éditeur web `/memoires`.
- **APRS (144,800 MHz)** : démodulateur Bell 202 (1200 Bd), émission, carte de France / départements / Europe, télémétrie, iGate et suivi de ballons.
- **SSTV (144,500 / 433,400 MHz)** : réception auto (Robot 36/72, Martin, Scottie, PD90) et émission d'images déposées depuis la page web.
- **RTTY (144,600 MHz)** : décodeur et émetteur Baudot ITA2 (45,45 / 50 / 75 Bd).
- **FT8 (144,174 MHz)** : réception synchronisée sur l'heure NTP par tranches de 15 s.
- **Satellites (SGP4)** : poursuite temps réel, correction Doppler automatique sur le poste, globe 3D / vue du ciel, alarme Morse au lever.
- **Analyseur de spectre** : balayage rapide du Quansheng (`k5spectre.h`).
- **Météo & Page Web** : serveur HTTP embarqué (`http://quansheng-esp32.local` ou IP), mise à jour OTA, journal `/journal`.

---

## 2. Arborescence PlatformIO (`Quansheng_ESP32_io`)

```text
Quansheng_ESP32_io/
├── platformio.ini          # Config ESP32-S3, USB CDC, PSRAM OPI, partitions.csv
├── partitions.csv          # Table 8 Mo : 2x 3 Mo OTA + 1,9 Mo LittleFS/SPIFFS
├── src/
│   ├── main.cpp            # Programme principal (migré de Quansheng_ESP32.ino)
│   ├── k5orbite.cpp        # Calculs orbitaux SGP4
│   ├── ft8/                # Bibliothèque FT8 (decode/encode/LDPC/kiss_fft)
│   └── sgp4/               # Bibliothèque SGP4 (prédiction satellites)
├── include/
│   ├── config/             # secrets_exemple.h (Wi-Fi / OTA)
│   ├── gfx/                # ecran.h, tactile.h, police.h, police_mini.h, icone192.h
│   ├── dsp/                # audio.h, aprs.h, rtty.h, ft8.h, sstv*.h
│   ├── radio/              # radio.h, quansheng.h, k5*.h, memoires*.h, trace*.h
│   ├── geo/                # carte*.h, deps.h, pays.h, terre.h, osm.h, prop.h
│   └── net/                # horloge.h, meteo.h, agenda.h, igate.h, igsta.h
├── web_flasher/            # Flasher Web Chrome (ESP Web Tools)
└── images/                 # Captures et schémas techniques
```

---

## 3. Compilation avec PlatformIO

1. Copier `include/config/secrets_exemple.h` vers `include/config/secrets.h` et renseigner vos identifiants Wi-Fi / mot de passe OTA (optionnel pour compiler).
2. Compiler :
   ```bash
   pio run
   ```
3. Téléverser par câble USB (port **USB natif**, USB CDC activé) :
   ```bash
   pio run -t upload
   ```

---

## 4. Flasher Web Chrome (`web_flasher/`)

Le dossier [web_flasher/](web_flasher/index.html) permet de flasher directement la carte depuis Google Chrome ou Microsoft Edge (Web Serial / ESP Web Tools) :
- [web_flasher/index.html](web_flasher/index.html) / [style.css](web_flasher/style.css) / [app.js](web_flasher/app.js)
- [web_flasher/manifest/manifest.json](web_flasher/manifest/manifest.json)
- `web_flasher/firmware/` : `bootloader.bin`, `partitions.bin`, `boot_app0.bin`, `firmware.bin`.

Pour tester en local :
```bash
cd web_flasher && python3 -m http.server 8080
```
Puis ouvrir `http://localhost:8080` dans Chrome.

---

## 5. Guides techniques détaillés

- [waveshare.md](waveshare.md) — Carte **Waveshare ESP32-S3-Touch-LCD-7**, GPIO et câblage K1
- [tns.md](tns.md) — **Traitement numérique du signal** (CW, RTTY, APRS, FT8, SSTV, audio)
- [gfx.md](gfx.md) — **Graphisme** (`ecran.h`, `esp_lcd`, PSRAM, cache, polices)
- [touch.md](touch.md) — **Tactile capacitif** (`tactile.h`, GT911, CH422G, anti-HF)
