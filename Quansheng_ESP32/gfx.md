# Graphisme & Affichage LCD — `ecran.h` (`gfx.md`)

Le moteur graphique est entièrement implémenté dans [include/gfx/ecran.h](include/gfx/ecran.h) sans bibliothèque graphique externe, en s'appuyant directement sur le pilote **`esp_lcd_panel_rgb`** d'ESP-IDF.

![Écran graphique SAT RS-44](images/image6.png)

---

## 1. Architecture mémoire en PSRAM (800×480 RGB565)

Un écran `800 × 480` en 16 bits (`RGB565`) occupe `768 000 octets` (~750 Ko). `ecran.h` alloue trois tampons en **PSRAM** (`MALLOC_CAP_SPIRAM`) :
1. **`fb`** : framebuffer matériel lu en continu par le contrôleur DMA LCD (`esp_lcd_rgb_panel_get_frame_buffer`).
2. **`canvas`** : image de travail hors-écran où toutes les primitives dessinent.
3. **`bgCache`** : fond d'écran dégradé précalculé par `buildBackground()`.

> **`bounce_buffer_size_px = LCD_W * 10`** est configuré dans `lcdInit()` pour éviter tout scintillement DMA lorsque le Wi-Fi est actif.
> **`ECRAN_ROT180 = 1`** retourne l'affichage à 180° (carte montée tête en bas).

---

## 2. Système de cache par page (`gMode`)

Pour garantir une fluidité maximale malgré les 750 Ko par image, `ecran.h` utilise un mode de dessin à deux passes :
- `gMode = 0` : tout dessiner (éléments fixes + variables).
- `gMode = 1` (`drawStatic()`) : construction du cache de page (fonds de boutons, cadres, grilles).
- `gMode = 2` (`drawDynamic()`) : dessin par-dessus le cache uniquement des valeurs variables (fréquences, S-mètre, horloge, boutons actifs).

---

## 3. Principales fonctions graphiques

| Fonction | Rôle |
| :--- | :--- |
| `lcdInit()` | Initialise le bus RGB 16 bits (`ST7262`, PCLK 16 MHz) et alloue `canvas` / `bgCache` en PSRAM. |
| `lcdFlush()` | Recopie `canvas` vers `fb` en une seule opération `memcpy`. |
| `lcdFlushRows(y0, y1)` | Recopie partielle des lignes `y0..y1-1` (rafraîchissement rapide). |
| `RGB(0xRRGGBB)` | Macro `constexpr` convertissant une couleur 24 bits en `uint16_t` RGB565. |
| `fillRect(...)` / `roundRect(...)` | Rectangles pleins et rectangles à coins arrondis anticrénelés avec mélange alpha. |
| `drawText(...)` | Affichage de texte avec les polices lissées **Inter** et **DSEG7** (`police.h`, `police_mini.h`). |

### Palette de couleurs standard (`ecran.h`)
- `C_FOND` (`0x0D1015`), `C_LCD` (`0x07090C`), `C_AMBRE` (`0xFFB224`), `C_AMBRE2` (`0xA9741A`), `C_VERT` (`0x46D483`), `C_ROUGE` (`0xFF5A4E`), `C_TEXTE` (`0xE8EAED`), `C_GRIS` (`0x8A919B`).
