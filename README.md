# Waveshare ESP32-S3-Touch-LCD-7

Documentation complète en français de la carte de développement **Waveshare ESP32-S3-Touch-LCD-7** (et de sa variante sans tactile **ESP32-S3-LCD-7**), basée sur la documentation officielle Waveshare.

![Waveshare ESP32-S3-Touch-LCD-7](images/esp32-s3-touch-lcd-7-overview.webp)

---

## 1. Présentation & Versions

La **ESP32-S3-Touch-LCD-7** est une carte de développement HMI (Interface Homme-Machine) conçue par Waveshare autour d'un module **ESP32-S3N16R8** (Wi-Fi 2,4 GHz + Bluetooth 5 LE, 16 Mo Flash, 8 Mo PSRAM) couplé à un écran IPS 7 pouces **800 × 480** à interface RGB 16 bits. Elle intègre de nombreuses interfaces industrielles et embarquées (CAN, RS485, I²C, lecteur microSD/TF, gestion batterie Li-ion 3,7 V) permettant de faire tourner fluidement des interfaces graphiques comme **LVGL**.

| SKU | Modèle | Écran tactile |
| :---: | :--- | :--- |
| **27078** | **ESP32-S3-Touch-LCD-7** | Oui (tactile capacitif 5 points, verre trempé) |
| **30406** | **ESP32-S3-LCD-7** | Non |

![Comparaison des versions](images/esp32-s3-touch-lcd-7-versions.webp)

---

## 2. Caractéristiques techniques (Specs)

### Paramètres principaux

| Paramètre | Spécification |
| :--- | :--- |
| **Processeur** | Xtensa 32-bit LX7 dual-core, jusqu'à **240 MHz** |
| **Mémoire interne** | 512 Ko SRAM, 384 Ko ROM |
| **Flash** | **16 Mo** (module ESP32-S3N16R8) |
| **PSRAM** | **8 Mo OPI** (indispensable pour les framebuffers RGB 800×480) |
| **Connectivité sans fil** | Wi-Fi 2,4 GHz (802.11 b/g/n) + Bluetooth 5 (LE), antenne intégrée |
| **Alimentation** | USB Type-C **5 V** (ou batterie Li-ion 3,7 V via connecteur PH2.0) |
| **Consommation typique** | **5 V / 450 mA** |
| **Température de fonctionnement** | 0 ℃ à 65 ℃ |

### Écran & Tactile

| Paramètre | Spécification |
| :--- | :--- |
| **Taille** | 7 pouces |
| **Résolution** | **800 × 480** pixels |
| **Couleurs** | 65K (RGB565) |
| **Interface d'affichage** | Bus parallèle **RGB** 16 bits |
| **Dalle** | **IPS**, angle de vision **170°** |
| **Luminosité** | **345 cd/m²** |
| **Tactile** *(version Touch)* | Capacitif **5 points**, verre trempé, bus **I²C** + broche d'interruption |

### Interfaces & Dimensions

| Paramètre | Spécification |
| :--- | :--- |
| **Interfaces de communication** | **CAN**, **RS485**, **I²C**, **USB** (natif + USB-UART), **UART**, **TF/microSD** |
| **Dimensions (L × l)** | Sans tactile : **164 × 97 mm** <br> Avec tactile : **192,96 × 110,76 mm** |

---

## 3. Ressources matérielles & Dimensions

![Ressources matérielles de la carte](images/esp32-s3-touch-lcd-7-hardware-resources.webp)

1. **ESP32-S3N16R8** : module SoC Wi-Fi / Bluetooth, 240 MHz, 16 Mo Flash + 8 Mo PSRAM.
2. **Connecteur écran 7"** (nappe LCD).
3. **Connecteur tactile** (nappe tactile).
4. **Lecteur de carte TF / microSD**.
5. **Port USB Type-C (`USB`)** — *USB natif de l'ESP32-S3 (voir section 4)*.
6. **Port USB TO UART Type-C (`UART`)** — *Pont USB-Série vers UART1 (voir section 4)*.
7. **Connecteur `UART2`** — *Les ports 6 et 7 partagent le même UART, sélectionné par le commutateur 15*.
8. **Connecteur Sensor** — Câble recommandé : `HY2.0 3P vers Dupont mâle 3P 10 cm`.
9. **Connecteur CAN** — Câble recommandé : `HY2.0 2P vers Dupont mâle 2P 10 cm`.
10. **Connecteur I2C** — Câble recommandé : `HY2.0 4P vers Dupont mâle 4P 10 cm`.
11. **Connecteur RS485** — Câble recommandé : `HY2.0 2P vers Dupont mâle 2P 10 cm`.
12. **Connecteur batterie Lithium 3,7 V (PH2.0)**.
13. **Sélecteur résistance de terminaison CAN** (120 Ω).
14. **Sélecteur résistance de terminaison RS485** (120 Ω).
15. **Commutateur `UART selection`** : bascule entre **UART1** (port USB-UART) et **UART2** (bornier externe).
16. **Bouton `BOOT`** : maintenir appuyé pour entrer en mode téléversement (bootloader).
17. **Bouton `RESET`** : redémarre le microcontrôleur.
18. **Sélecteur de niveau I²C** : **3,3 V** ou **5 V**.
19. **LED `DONE`** : charge de la batterie lithium terminée.
20. **LED `CHG`** : batterie lithium en cours de charge.
21. **LED `PWR`** : indicateur d'alimentation.

### Plans & Dimensions

| Version avec tactile (`ESP32-S3-Touch-LCD-7`) | Version sans tactile (`ESP32-S3-LCD-7`) |
| :---: | :---: |
| ![Dimensions avec tactile](images/esp32-s3-touch-lcd-7-dimensions-touch.webp) | ![Dimensions sans tactile](images/esp32-s3-lcd-7-dimensions-no-touch.webp) |

---

## 4. Les deux connecteurs USB-C : bien comprendre la différence !

> [!IMPORTANT]
> C'est la source d'erreur **numéro 1** sur cette carte : les deux prises USB-C ne font **pas** la même chose et ne réagissent pas aux mêmes réglages logiciels.

La carte possède **deux ports USB-C** côte à côte (repères **5** et **6** sur le schéma ci-dessus) :

| Caractéristique | Port **`USB`** (Repère **5**) | Port **`UART`** / `USB TO UART` (Repère **6**) |
| :--- | :--- | :--- |
| **Connexion matérielle** | **USB natif** direct vers l'ESP32-S3 (`GPIO19` = D-, `GPIO20` = D+) | Passe par une **puce pont USB-Série** reliée à `UART0` (`TXD0`/`RXD0`) |
| **Nom du port (Linux / Windows)** | `/dev/ttyACM0` (ou `USB JTAG/serial debug unit`) | `/dev/ttyUSB0` (ou `USB-Enhanced-SERIAL`) |
| **Flashage (Upload)** | Oui (via USB CDC/JTAG natif) | Oui (via UART classique), **si switch 15 sur `UART1`** |
| **Logs de boot ROM / Crash (Panic)** | Souvent **absents** si le firmware plante avant l'init USB | **Toujours visibles** dès la mise sous tension |
| **Réglage `USB CDC On Boot`** | Doit être **activé (`Enabled`)** pour que `Serial` sorte dessus | Doit être **désactivé (`Disabled`)** pour que `Serial` sorte dessus |
| **Dépendance matérielle** | **Partagé avec le bus CAN** (`CH422G EXIO5 = 0` pour USB, `1` pour CAN) | **Partagé avec `UART2`** via l'interrupteur **15** (`UART1` / `UART2`) |
| **Fonctions avancées** | USB OTG, HID (clavier/souris), MSC, débogage JTAG matériel | Série pure uniquement |

### Les 4 pièges classiques à éviter

1. **« Je ne vois aucun `Serial.println()` dans le moniteur série ! »**
   - Si vous êtes branché sur **`USB` (5)** : vérifiez que **`USB CDC On Boot` est activé** (`-DARDUINO_USB_CDC_ON_BOOT=1`). Sans ça, `Serial` écrit sur l'UART matériel et rien ne sort sur l'USB natif.
   - Si vous êtes branché sur **`UART` (6)** : vérifiez que **`USB CDC On Boot` est désactivé** (`-DARDUINO_USB_CDC_ON_BOOT=0`). Si `CDC On Boot` est activé, `Serial` est redirigé vers la prise `USB` (5) et la prise `UART` (6) n'affichera que les 3 lignes du bootloader ROM !

2. **« Le port `UART` (6) ne répond pas du tout lors du flashage ! »**
   - Vérifiez la position du **commutateur 15 (`UART selection`)** : il doit être sur **`UART1`**. S'il est sur **`UART2`**, l'UART est redirigé vers le bornier externe (repère 7) et le port USB-UART est déconnecté de l'ESP32-S3.

3. **« Le port `USB` (5) a disparu après avoir flashé mon programme ! »**
   - Deux causes possibles :
     - Votre code utilise le **bus CAN** et a mis `EXIO5` du `CH422G` à `1` (`HIGH`) → cela déconnecte physiquement les broches `GPIO19/20` du port USB pour les affecter au transceiver CAN.
     - Votre code a planté (bootloop / panic) avant d'initialiser la pile USB native.
   - **Solution pour re-flasher :** maintenez le bouton **`BOOT` (16)**, appuyez brièvement sur **`RESET` (17)**, puis relâchez **`BOOT`**. Le port USB natif réapparaîtra en mode bootloader, ou utilisez simplement le port **`UART` (6)**.

4. **Lequel choisir ?**
   - Pour **débuter / déboguer** (voir les crashs, flasher sans prise de tête) : utilisez le port **`UART` (6)** avec le switch **15** sur `UART1` et `USB CDC On Boot = Disabled`.
   - Pour **utiliser le port `UART2` en parallèle** (ex. GPS, module radio, autre périphérique série sur le bornier 7), faire du **JTAG**, de l'**USB HID/OTG**, ou simplement n'avoir qu'un câble : utilisez le port **`USB` (5)** avec `USB CDC On Boot = Enabled`.

---

## 5. Brochage (Pinout) des interfaces

> [!NOTE]
> Plusieurs signaux de contrôle (rétroéclairage, reset tactile, sélection USB/CAN, CS carte SD) ne sont pas reliés directement à l'ESP32-S3 mais pilotés via l'extenseur d'E/S I²C **`CH422G`**.

### Écran LCD (Bus RGB 16 bits)

| ESP32-S3 / CH422G | Signal LCD | Description |
| :--- | :--- | :--- |
| `GPIO0` | `G3` | Vert bit 3 |
| `GPIO1` | `R3` | Rouge bit 3 |
| `GPIO2` | `R4` | Rouge bit 4 |
| `GPIO3` | `VSYNC` | Synchronisation verticale |
| `GPIO5` | `DE` | Data Enable |
| `GPIO7` | `PCLK` | Pixel Clock |
| `GPIO10` | `B7` | Bleu bit 7 |
| `GPIO14` | `B3` | Bleu bit 3 |
| `GPIO17` | `B6` | Bleu bit 6 |
| `GPIO18` | `B5` | Bleu bit 5 |
| `GPIO21` | `G7` | Vert bit 7 |
| `GPIO38` | `B4` | Bleu bit 4 |
| `GPIO39` | `G2` | Vert bit 2 |
| `GPIO40` | `R7` | Rouge bit 7 |
| `GPIO41` | `R6` | Rouge bit 6 |
| `GPIO42` | `R5` | Rouge bit 5 |
| `GPIO45` | `G4` | Vert bit 4 |
| `GPIO46` | `HSYNC` | Synchronisation horizontale |
| `GPIO47` | `G6` | Vert bit 6 |
| `GPIO48` | `G5` | Vert bit 5 |
| `CH422G EXIO2` | `DISP` | Activation du rétroéclairage (Backlight) |

### Écran tactile capacitif (I²C)

| ESP32-S3 / CH422G | Signal | Description |
| :--- | :--- | :--- |
| `GPIO4` | `TP_IRQ` | Interruption tactile |
| `GPIO8` | `TP_SDA` | Données I²C |
| `GPIO9` | `TP_SCL` | Horloge I²C |
| `CH422G EXIO1` | `TP_RST` | Reset matériel du contrôleur tactile |

### Bus I²C

| ESP32-S3 | Signal | Description |
| :--- | :--- | :--- |
| `GPIO8` | `SDA` | Données I²C (partagé : CH422G, tactile, connecteur externe I2C) |
| `GPIO9` | `SCL` | Horloge I²C |

### USB & CAN (multiplexés)

| ESP32-S3 / CH422G | Signal | Description |
| :--- | :--- | :--- |
| `GPIO19` | `USB_DN` / `CANRX` | USB D- (si `EXIO5 = 0`) ou CAN RX (si `EXIO5 = 1`) |
| `GPIO20` | `USB_DP` / `CANTX` | USB D+ (si `EXIO5 = 0`) ou CAN TX (si `EXIO5 = 1`) |
| `CH422G EXIO5` | `USB_SEL` / `CAN_SEL` | `0` (LOW) = mode **USB** ; `1` (HIGH) = mode **CAN** |

### Carte TF / microSD

| ESP32-S3 / CH422G | Signal | Description |
| :--- | :--- | :--- |
| `GPIO11` | `MOSI` | SPI MOSI |
| `GPIO12` | `SCK` | SPI Clock |
| `GPIO13` | `MISO` | SPI MISO |
| `CH422G EXIO4` | `SD_CS` | Chip Select carte TF (actif à l'état bas) |

### RS485

| ESP32-S3 | Signal | Description |
| :--- | :--- | :--- |
| `GPIO15` | `RS485_TXD` | Émission RS485 (contrôle TX/RX automatique) |
| `GPIO16` | `RS485_RXD` | Réception RS485 |

---

## 6. Utilisation avec Arduino IDE

### 1. Installer le support ESP32
1. Ouvrez **Arduino IDE** (version 2.x recommandée).
2. Allez dans **Fichier > Préférences** et ajoutez l'URL suivante dans *URL de gestionnaire de cartes supplémentaires* :
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
3. Ouvrez **Outils > Type de carte > Gestionnaire de cartes**, recherchez **`esp32`** (par *Espressif Systems*) et installez-le.

### 2. Configurer le menu Outils
Sélectionnez **`ESP32S3 Dev Module`** dans **Outils > Type de carte > esp32**, puis appliquez ces paramètres :

| Option | Valeur recommandée | Remarque |
| :--- | :--- | :--- |
| **Board** | `ESP32S3 Dev Module` | |
| **USB CDC On Boot** | **`Enabled`** *(si câble sur port `USB`)* <br> **`Disabled`** *(si câble sur port `UART`)* | Crucial pour `Serial.print()` (voir section 4) |
| **CPU Frequency** | `240MHz (WiFi)` | |
| **Flash Mode** | `QIO 80MHz` | |
| **Flash Size** | `16MB (128Mb)` | Module ESP32-S3N16R8 |
| **Partition Scheme** | `16M Flash (3MB APP/9.9MB FATFS)` *(ou `Huge APP`)* | Selon la taille de votre code / LVGL |
| **PSRAM** | **`OPI PSRAM`** | Obligatoire pour l'écran 800×480 |
| **Upload Mode** | `UART0 / Hardware CDC` | Fonctionne sur les deux ports |
| **Port** | `/dev/ttyACM0` *(port `USB`)* ou `/dev/ttyUSB0` *(port `UART`)* | |

### 3. Bibliothèques recommandées
Pour piloter facilement la dalle RGB + le tactile + le `CH422G` :
- **`ESP32_Display_Panel`** (Espressif) + **`ESP32_IO_Expander`** (gère directement la carte Waveshare `ESP32-S3-Touch-LCD-7` et le `CH422G`)
- ou **`LovyanGFX`** / **`Arduino_GFX`** (GFX Library for Arduino) combiné avec **`lvgl`** (v8.3 ou v9.x).

---

## 7. Utilisation avec PlatformIO

### 1. Exemple de fichier `platformio.ini`

Créez un projet PlatformIO (sous VS Code ou CLI) et utilisez la configuration suivante :

```ini
[env:waveshare_esp32s3_touch_lcd_7]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino

; Mémoire : 16 Mo Flash QIO + 8 Mo PSRAM OPI (ESP32-S3N16R8)
board_build.arduino.memory_type = qio_opi
board_build.flash_size = 16MB
board_build.psram_type = opi
; Optionnel : table de partitions pour 16 Mo Flash
board_build.partitions = default_16MB.csv

monitor_speed = 115200
upload_speed = 921600

build_flags =
    -DBOARD_HAS_PSRAM
    ; --- Choix du port USB pour Serial ---
    ; Mettez 1 si vous utilisez le port USB natif (repère 5, ttyACM0)
    ; Mettez 0 si vous utilisez le port USB-TO-UART (repère 6, ttyUSB0)
    -DARDUINO_USB_MODE=1
    -DARDUINO_USB_CDC_ON_BOOT=1
```

> [!TIP]
> Si vous préférez utiliser le port **`UART` (repère 6)** pour flasher et lire les logs (avec le switch 15 sur `UART1`), passez simplement `-DARDUINO_USB_CDC_ON_BOOT=0` dans `build_flags`.
>
> Si vous avez une variante avec 8 Mo de Flash, remplacez `board_build.flash_size = 16MB` par `8MB` et adaptez `board_build.partitions`.

### 2. Commandes PlatformIO (CLI)

```bash
# Compiler le projet
pio run

# Compiler et téléverser sur la carte
pio run -t upload

# Ouvrir le moniteur série (115200 bauds)
pio device monitor
```

### 3. Vérification rapide (`src/main.cpp`)

```cpp
#include <Arduino.h>

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Waveshare ESP32-S3-Touch-LCD-7 prête !");
    Serial.printf("Flash : %u Mo | PSRAM libre : %u octets\n",
                  ESP.getFlashChipSize() / (1024 * 1024),
                  ESP.getFreePsram());
}

void loop() {
    delay(1000);
}
```
