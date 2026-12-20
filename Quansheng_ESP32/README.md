# Quansheng_ESP32_io — Station Tactile ESP32-S3 pour Quansheng UV-K5

**Auteur du projet :** **Jean-Luc — F4GSC** (version firmware `10.34`)  
**Cible matérielle :** Waveshare **ESP32-S3-Touch-LCD-7** (800×480, Flash 8 Mo, PSRAM OPI)

Ce projet pilote un portatif **Quansheng UV-K5** (ou Baofeng UV-5R / Retevis RT5R selon câblage K1) depuis un écran tactile 7 pouces, avec démodulateurs/modulateurs numériques embarqués et interface web complète.

![Interface VFO Quansheng_ESP32](images/image1.png)

---

## 1. Flashage du portatif Quansheng UV-K5 (Firmware poste)

Le portatif Quansheng UV-K5 doit être flashé avec le firmware modifié intégrant les commandes étendues (`UV-K5_OEFW-K5EXT10.packed.bin`) :

1. **Télécharger le binaire du poste :**  
   [Télécharger UV-K5_OEFW-K5EXT10.packed.bin](https://f4goh.github.io/waveshare_esp32s3_touch_lcd_7/Quansheng_ESP32/firmware_poste/UV-K5_OEFW-K5EXT10.packed.bin)
2. **Flasher le poste via navigateur (Chrome / Edge) :**  
   Ouvrir [UVTools](https://egzumer.github.io/uvtools/), cliquer sur **Select firmware file** pour sélectionner le fichier `UV-K5_OEFW-K5EXT10.packed.bin` téléchargé, puis cliquer sur **Flash firmware**.

---

## 2. Flasher Web ESP32-S3 (Installation directe par navigateur)

Vous pouvez flasher directement la carte **Waveshare ESP32-S3-Touch-LCD-7** sans compiler, depuis Google Chrome ou Microsoft Edge (Web Serial / ESP Web Tools) :

- **Accès au Flasher Web en ligne :**  
  [https://f4goh.github.io/waveshare_esp32s3_touch_lcd_7/](https://f4goh.github.io/waveshare_esp32s3_touch_lcd_7/)

1. Connecter la carte **Waveshare ESP32-S3-Touch-LCD-7** sur le port **USB natif**.
2. Ouvrir le [Flasher Web Quansheng_ESP32](https://f4goh.github.io/waveshare_esp32s3_touch_lcd_7/) et cliquer sur **Installer le firmware**.
3. Sélectionner le port série de l'ESP32-S3 et laisser l'écriture complète se dérouler (table de partitions 8 Mo + PSRAM OPI + USB CDC).

---

## 3. Fonctionnalités principales

- **VFO A/B & Mémoires** : réglage fréquences, pas, décalage relais, CTCSS/DCS, puissance, squelch, INV, SPLIT, scan et éditeur web `/memoires`.
- **APRS (144,800 MHz)** : démodulateur Bell 202 (1200 Bd), émission, carte de France / départements / Europe, télémétrie, iGate et suivi de ballons.
- **SSTV (144,500 / 433,400 MHz)** : réception auto (Robot 36/72, Martin, Scottie, PD90) et émission d'images déposées depuis la page web.
- **RTTY (144,600 MHz)** : décodeur et émetteur Baudot ITA2 (45,45 / 50 / 75 Bd).
- **FT8 (144,174 MHz)** : réception synchronisée sur l'heure NTP par tranches de 15 s.
- **Satellites (SGP4)** : poursuite temps réel, correction Doppler automatique sur le poste, globe 3D / vue du ciel, alarme Morse au lever.
- **Analyseur de spectre** : balayage rapide du Quansheng (`k5spectre.h`).
- **Météo & Page Web** : serveur HTTP embarqué (`http://quansheng-esp32.local` ou IP), mise à jour OTA, journal `/journal`.

---

## 4. Arborescence PlatformIO (`Quansheng_ESP32_io`)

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
└── images/                 # Captures et schémas techniques
```

---

## 5. Compilation avec PlatformIO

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

## 6. Guides techniques détaillés

- [waveshare.md](waveshare.md) — Carte **Waveshare ESP32-S3-Touch-LCD-7**, GPIO et câblage K1
- [tns.md](tns.md) — **Traitement numérique du signal** (CW, RTTY, APRS, FT8, SSTV, audio)
- [gfx.md](gfx.md) — **Graphisme** (`ecran.h`, `esp_lcd`, PSRAM, cache, polices)
- [touch.md](touch.md) — **Tactile capacitif** (`tactile.h`, GT911, CH422G, anti-HF)

