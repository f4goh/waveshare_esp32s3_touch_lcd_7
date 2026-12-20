# Gestion du Tactile Capacitif — `tactile.h` (`touch.md`)

La dalle tactile capacitive **GT911** est gérée dans [include/gfx/tactile.h](include/gfx/tactile.h) par scrutation I2C.

---

## 1. Connexion matérielle & Initialisation

- **Bus I2C** : `SDA = GPIO 8`, `SCL = GPIO 9`.
- **Interruption (`PIN_TP_INT`)** : `GPIO 4`.
- **Reset (`TP_RST`)** : piloté par **`EXIO1`** (bit `0x02`) de l'extension I2C **CH422G** (`exioSet(0x02, ...)`).
- **Sélection d'adresse I2C** :
  Au démarrage (`touchInit(id)`), `GPIO 4` est maintenu à `LOW` pendant le front de reset sur `EXIO1`, ce qui force l'adresse I2C `0x5D` (avec repli automatique sur `0x14`). Le contrôleur renvoie normalement l'identifiant `"911"`.

---

## 2. Lecture & Robustesse aux perturbations HF

La fonction `bool touchRead(int &x, int &y)` lit le registre de statut `0x814E` puis les coordonnées à partir de `0x814F` (jusqu'à 5 points simultanés stockés dans `gtXs[]` / `gtYs[]`).

### Protections intégrées pour l'émission radio :
1. **Rotation 180°** : si `ECRAN_ROT180 == 1`, les coordonnées brutes sont inversées (`px = LCD_W - 1 - px`, `py = LCD_H - 1 - py`).
2. **Anti-blocage HF (150 ms)** : pendant une émission VHF/UHF, des perturbations peuvent couper momentanément la lecture I2C ; si aucune mesure fraîche n'arrive pendant `150 ms`, le doigt est considéré levé (`down = false`).
3. **Réinitialisation automatique** : après `30` lectures I2C en échec consécutives, `touchInit()` est rappelé automatiquement.
4. **Multi-touch de secours (`gtN`, `gtXs`, `gtYs`)** : permet à l'alternat (PTT) tactile de rester commandable même si un point parasite occupe le premier rang pendant l'émission.
