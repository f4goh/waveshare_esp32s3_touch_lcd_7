# Traitement Numérique du Signal (TNS) — Quansheng_ESP32_io

Ce document décrit la chaîne de traitement numérique du signal (TNS) implémentée dans `include/dsp/` (`audio.h`, `aprs.h`, `rtty.h`, `ft8.h`, `sstv.h`) et `include/radio/k5spectre.h`.

![Chaîne TNS](images/tns_pipeline.png)

---

## 1. Acquisition audio RX (`audio.h`)

- **Broche** : `GPIO 6` (`ADC1` continu via pilote `esp_adc/adc_continuous.h`).
- **Fréquence d'échantillonnage ADC** : `AU_ADC_RATE = 19 200 Hz` (12 bits, centrage matériel à 1,65 V).
- **Distribution temps réel** :
  - **19 200 Hz** → envoyé directement au décodeur **SSTV** (`sstvSample()`).
  - **9 600 Hz** (moyenne de 2 échantillons consécutifs) → envoyé à :
    - **APRS** (`aprsDemodSample()`)
    - **RTTY** (`rttySample()`)
    - **FT8** (`ft8EtRttySample()`, décimation interne vers 200 Hz)
    - **Analyseur spectral audio** (`FFT 1024 points` avec fenêtre de Hann, spectre `0 – 4,8 kHz` en dB).

### Mesure de niveau et rapport signal/bruit
`audio.h` calcule en continu la valeur crête à crête (`auVpp`), la moyenne DC (`auMoy`), la saturation ADC (`auSature`), ainsi que le pic spectral (`auPicHz`, `auPicDb`).

---

## 2. Synthèse audio TX (`audio.h`, `sstv.h`)

- **Broche** : `GPIO 11` suivie d'un filtre passe-bas RC à 2 cellules vers l'entrée micro de la prise K1.
- **Tonalité 1750 Hz & CW (Morse)** :
  - Générée par la PWM matérielle **LEDC** (`AU_LEDC_CH = 0`, résolution 10 bits `AU_SQ_BITS = 10`).
  - L'amplitude est modulée par le rapport cyclique via `asinf(niveau / 100) / π` (le fondamental d'un signal carré étant proportionnel à $\sin(\pi D)$).
  - Le signal d'alarme satellite en **CW (Morse)** utilise `auTxStart()` / `auTxStop()` avec temporisation point/trait.
- **Modulations AFSK / SSTV (I2S PDM)** :
  - `SsMod` dans `sstv.h` pilote l'interface **I2S PDM** à haute fréquence sur `GPIO 11` pour générer des sinusoïdes pures à phase continue (APRS Bell 202, RTTY Baudot, SSTV).

---

## 3. Démodulateurs et Modulateurs par mode

### APRS (`aprs.h`) — 1200 bauds Bell 202
- **Fréquences** : Mark `1200 Hz`, Space `2200 Hz` (144,800 MHz).
- **Démodulation** : filtre passe-bande Biquad, corrélateur à retard / discriminateur de fréquence à `9 600 Hz` (8 échantillons par bit), boucle de récupération d'horloge (PLL) et décodage NRZI.
- **Trame AX.25** : détection des drapeaux `0x7E`, dé-stuffing (suppression du `0` après cinq `1`), vérification **CRC-16 CCITT**, décodage MIC-E / Position / Télémétrie / Météo.

### RTTY (`rtty.h`) — Baudot ITA2
- **Configurations** : `45,45 Bd / 170 Hz` (`2125 / 2295 Hz`), tonalités basses (`1275 / 1445 Hz`), inversé, `75 Bd`, et météo `50 Bd / 450 Hz` (RX seule).
- **Démodulation** : deux filtres passe-bande Biquad accordés sur `RTTY_MARK` et `RTTY_SPACE` + détection d'enveloppe, comparateur, machine à états start/5 bits/stop et table Baudot `LTRS` / `FIGS`.

### SSTV (`sstv.h`)
- **Modes** : Robot 36, Robot 72, Martin M1/M2, Scottie S1/S2, PD 90.
- **Démodulation** : détection automatique du code **VIS** (Vertical Interval Signaling), mesure instantanée de fréquence (1200 Hz sync, 1500–2300 Hz luminance/chrominance YCrCb/RGB) à `19 200 Hz`, tracé ligne par ligne en PSRAM.

### FT8 (`ft8.h` + `src/ft8/`) — 144,174 MHz
- **Synchronisation** : tranches de `15 s` calées sur l'horloge NTP (`horloge.h`).
- **Traitement** : décimation du flux `9 600 Hz` vers `200 Hz` (bande passante utile centrée), FFT glissante (`kiss_fft`), synchronisation sur les séquences de Costas 7×7 et décodage **LDPC** (`src/ft8/decode.c`).
