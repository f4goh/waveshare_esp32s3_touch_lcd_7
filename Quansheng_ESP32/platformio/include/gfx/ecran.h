// ecran.h – affichage sur l'écran 7" 800x480 (ESP32-S3-Touch-LCD-7, dalle RGB ST7262)
// Dessin dans une image de travail (canvas, en PSRAM), recopiée d'un coup par lcdFlush().
// Pilote esp_lcd (inclus dans le support ESP32 d'Arduino), sans bibliothèque externe.
// Rendu lissé : rectangles arrondis anticrénelés, dégradés tramés, ombres douces,
// police Inter et chiffres DSEG7 (police.h), avec mélange alpha.
#pragma once
#include <esp_lcd_panel_rgb.h>
#include <esp_lcd_panel_ops.h>
#include <esp_idf_version.h>
#include <esp_heap_caps.h>
#include <math.h>
#include "police.h"
#include "police_mini.h"                              // très petite police (taille 9) : noms sur la carte

static const int LCD_W = 800, LCD_H = 480;
#define ECRAN_ROT180 1   // 1 = image tournée de 180° (carte montée tête en bas), 0 = sens d'origine
static esp_lcd_panel_handle_t lcdPanel = nullptr;
static uint16_t *fb = nullptr;       // image affichée (lue en continu par la dalle)
static uint16_t *canvas = nullptr;   // image de travail
static uint16_t *bgCache = nullptr;  // fond d'écran (dégradé) précalculé

// couleurs : écrites en 0xRRGGBB, converties en RGB565
static constexpr uint16_t RGB(uint32_t c) {
  return (uint16_t)(((c >> 8) & 0xF800) | ((c >> 5) & 0x07E0) | ((c >> 3) & 0x001F));
}
static const uint16_t C_FOND   = RGB(0x0D1015);
static const uint16_t C_LCD    = RGB(0x07090C);   // vitre de l'afficheur
static const uint16_t C_BORD   = RGB(0x262B33);
static const uint16_t C_AMBRE  = RGB(0xFFB224);
static const uint16_t C_AMBRE2 = RGB(0xA9741A);   // ambre atténué (ligne inactive, infos)
static const uint16_t C_ETEINT = RGB(0x16181B);   // segments éteints
static const uint16_t C_ROUGE  = RGB(0xFF5A4E);
static const uint16_t C_VERT   = RGB(0x46D483);
static const uint16_t C_GRIS   = RGB(0x8A919B);
static const uint16_t C_TEXTE  = RGB(0xE8EAED);
static const uint16_t C_BOUTON = RGB(0x2A2F37);
static const uint16_t C_BOUTON2= RGB(0x3A404A);
static const uint16_t C_SEL    = RGB(0x3A2A0C);   // ligne choisie (ambre très sombre)

static void buildBackground();

// Mode de dessin (mise en cache des pages, pour un affichage rapide sur l'ESP32) :
//   0 = tout dessiner ; 1 = construction du cache : seulement les éléments fixes (fonds de boutons,
//   cadres, cases) ; 2 = par-dessus le cache : seulement le contenu variable (textes, chiffres,
//   boutons allumés ou enfoncés).
static int gMode = 0;
static inline bool drawStatic() { return gMode != 2; }
static inline bool drawDynamic() { return gMode != 1; }

// ---------------------------------------------------------------- initialisation
bool lcdInit() {
  if (!psramFound()) return false;   // l'image (750 Ko) doit être en PSRAM : Outils › PSRAM › Enabled
  esp_lcd_rgb_panel_config_t cfg = {};
  cfg.clk_src = LCD_CLK_SRC_DEFAULT;
  cfg.timings.pclk_hz = 16 * 1000 * 1000;
  cfg.timings.h_res = LCD_W;
  cfg.timings.v_res = LCD_H;
  cfg.timings.hsync_pulse_width = 4;
  cfg.timings.hsync_back_porch = 8;
  cfg.timings.hsync_front_porch = 8;
  cfg.timings.vsync_pulse_width = 4;
  cfg.timings.vsync_back_porch = 8;
  cfg.timings.vsync_front_porch = 8;
  cfg.timings.flags.pclk_active_neg = 1;
  cfg.data_width = 16;               // 16 bits RGB565 (la profondeur suit data_width)
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
  cfg.bits_per_pixel = 16;           // champ supprimé dans ESP-IDF 6 (support ESP32 Arduino 4.x)
#endif
  cfg.num_fbs = 1;
  cfg.bounce_buffer_size_px = LCD_W * 10;   // évite le scintillement avec le Wi-Fi
  cfg.hsync_gpio_num = GPIO_NUM_46;
  cfg.vsync_gpio_num = GPIO_NUM_3;
  cfg.de_gpio_num = GPIO_NUM_5;
  cfg.pclk_gpio_num = GPIO_NUM_7;
  cfg.disp_gpio_num = GPIO_NUM_NC;
  // B3..B7, G2..G7, R3..R7
  const int pins[16] = {14, 38, 18, 17, 10, 39, 0, 45, 48, 47, 21, 1, 2, 42, 41, 40};
  for (int i = 0; i < 16; i++) cfg.data_gpio_nums[i] = (gpio_num_t)pins[i];
  cfg.flags.fb_in_psram = 1;
  if (esp_lcd_new_rgb_panel(&cfg, &lcdPanel) != ESP_OK) return false;
  esp_lcd_panel_reset(lcdPanel);
  esp_lcd_panel_init(lcdPanel);
  void *buf = nullptr;
  if (esp_lcd_rgb_panel_get_frame_buffer(lcdPanel, 1, &buf) != ESP_OK || !buf) return false;
  fb = (uint16_t *)buf;
  canvas = (uint16_t *)heap_caps_malloc(LCD_W * LCD_H * 2, MALLOC_CAP_SPIRAM);
  if (!canvas) return false;
  memset(canvas, 0, LCD_W * LCD_H * 2);
  bgCache = (uint16_t *)heap_caps_malloc(LCD_W * LCD_H * 2, MALLOC_CAP_SPIRAM);
  if (!bgCache) return false;
  buildBackground();
  return true;
}

void lcdFlush() {                       // image de travail -> écran
  if (fb && canvas) memcpy(fb, canvas, LCD_W * LCD_H * 2);
}

// recopie seulement les lignes logiques y0..y1-1
void lcdFlushRows(int y0, int y1) {
  if (!fb || !canvas) return;
#if ECRAN_ROT180
  int p0 = LCD_H - y1, p1 = LCD_H - y0;
#else
  int p0 = y0, p1 = y1;
#endif
  memcpy(fb + p0 * LCD_W, canvas + p0 * LCD_W, (p1 - p0) * LCD_W * 2);
}

// ---------------------------------------------------------------- dessin de base
static inline int mapIdx(int x, int y) {
#if ECRAN_ROT180
  return (LCD_H - 1 - y) * LCD_W + (LCD_W - 1 - x);
#else
  return y * LCD_W + x;
#endif
}

void fillRect(int x, int y, int w, int h, uint16_t c) {
  if (!canvas) return;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > LCD_W) w = LCD_W - x;
  if (y + h > LCD_H) h = LCD_H - y;
  if (w <= 0 || h <= 0) return;
#if ECRAN_ROT180
  x = LCD_W - x - w;
  y = LCD_H - y - h;
#endif
  for (int j = 0; j < h; j++) {
    uint16_t *p = canvas + (y + j) * LCD_W + x;
    for (int i = 0; i < w; i++) p[i] = c;
  }
}

// pixel mélangé (a = 0..255)
static inline void blendPx(int x, int y, uint16_t c, int a) {
  if (!canvas || a <= 0 || x < 0 || y < 0 || x >= LCD_W || y >= LCD_H) return;
  uint16_t &d = canvas[mapIdx(x, y)];
  if (a >= 255) { d = c; return; }
  int r = ((c >> 11) * a + (d >> 11) * (255 - a)) / 255;
  int g = (((c >> 5) & 63) * a + ((d >> 5) & 63) * (255 - a)) / 255;
  int b = ((c & 31) * a + (d & 31) * (255 - a)) / 255;
  d = (r << 11) | (g << 5) | b;
}

static void fillRectA(int x, int y, int w, int h, uint16_t c, int a) {
  if (a >= 255) { fillRect(x, y, w, h, c); return; }
  for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) blendPx(x + i, y + j, c, a);
}

// trame de Bayer 4x4 : dégradés sans marches malgré les 16 bits
static const uint8_t BAYER[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
static inline uint16_t dither(int x, int y, int r, int g, int b) {
  int t = BAYER[y & 3][x & 3];
  r = min(255, r + (t >> 1)); g = min(255, g + (t >> 2)); b = min(255, b + (t >> 1));
  return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

// couverture d'un pixel par un rectangle arrondi (0..255)
static inline int rrCover(int px, int py, int x, int y, int w, int h, int r) {
  float cx = px + 0.5f, cy = py + 0.5f, dx = 0, dy = 0;
  if (cx < x + r) dx = x + r - cx; else if (cx > x + w - r) dx = cx - (x + w - r);
  if (cy < y + r) dy = y + r - cy; else if (cy > y + h - r) dy = cy - (y + h - r);
  if (dx == 0 || dy == 0) {
    if (cx < x || cy < y || cx > x + w || cy > y + h) return 0;
    return 255;
  }
  float d = r - sqrtf(dx * dx + dy * dy) + 0.5f;
  return d <= 0 ? 0 : d >= 1 ? 255 : (int)(d * 255);
}

// rectangle arrondi lissé, dégradé vertical tramé de top à bot (0xRRGGBB), opacité a
void rrectGrad(int x, int y, int w, int h, int r, uint32_t top, uint32_t bot, int a = 255) {
  if (w <= 0 || h <= 0) return;
  r = min(r, min(w, h) / 2);
  for (int j = 0; j < h; j++) {
    int k = h > 1 ? j * 256 / (h - 1) : 0;
    int cr = (((top >> 16) & 255) * (256 - k) + ((bot >> 16) & 255) * k) >> 8;
    int cg = (((top >> 8) & 255) * (256 - k) + ((bot >> 8) & 255) * k) >> 8;
    int cb = ((top & 255) * (256 - k) + (bot & 255) * k) >> 8;
    bool corner = j < r || j >= h - r;
    for (int i = 0; i < w; i++) {
      int cov = a;
      if (corner && (i < r || i >= w - r)) cov = rrCover(x + i, y + j, x, y, w, h, r) * a / 255;
      if (!cov) continue;
      uint16_t c = dither(x + i, y + j, cr, cg, cb);
      if (cov >= 255 && x + i >= 0 && y + j >= 0 && x + i < LCD_W && y + j < LCD_H) canvas[mapIdx(x + i, y + j)] = c;
      else blendPx(x + i, y + j, c, cov);
    }
  }
}

void rrect(int x, int y, int w, int h, int r, uint32_t c, int a = 255) { rrectGrad(x, y, w, h, r, c, c, a); }

// contour arrondi d'épaisseur t (le centre n'est pas touché)
void rrectLine(int x, int y, int w, int h, int r, int t, uint16_t c, int a = 255) {
  for (int j = 0; j < h; j++)
    for (int i = 0; i < w; i++) {
      bool edge = j < r + t || j >= h - r - t || i < r + t || i >= w - r - t;
      if (!edge) { i = w - r - t - 1; continue; }
      int out = rrCover(x + i, y + j, x, y, w, h, r);
      int in = rrCover(x + i, y + j, x + t, y + t, w - 2 * t, h - 2 * t, max(0, r - t));
      int cov = (out - in) * a / 255;
      if (cov > 0) blendPx(x + i, y + j, c, cov);
    }
}

// ombre douce sous un rectangle arrondi
// (seule la bande autour de l'objet est calculée : l'intérieur sera recouvert)
void softShadow(int x, int y, int w, int h, int r, int depth = 4) {
  for (int i = depth; i >= 1; i--) {
    int lx = x - i + 2, ly = y + i + 1, lw = w + 2 * i - 4, lh = h + i, rr = r + i;
    for (int py = ly; py < ly + lh; py++) {
      bool inside = py > y + 2 && py < y + h - 2;
      for (int px = lx; px < lx + lw; px++) {
        if (inside && px > x + 2 && px < x + w - 2) { px = x + w - 3; continue; }
        int cov = rrCover(px, py, lx, ly, lw, lh, rr);
        if (cov) blendPx(px, py, 0x0000, cov * 34 / 255);
      }
    }
  }
}

// triangle plein lissé (sommets en pixels), suréchantillonné 4x4
void triAA(float x0, float y0, float x1, float y1, float x2, float y2, uint16_t c) {
  int minx = floorf(fminf(x0, fminf(x1, x2))), maxx = ceilf(fmaxf(x0, fmaxf(x1, x2)));
  int miny = floorf(fminf(y0, fminf(y1, y2))), maxy = ceilf(fmaxf(y0, fmaxf(y1, y2)));
  auto edge = [](float ax, float ay, float bx, float by, float px, float py) { return (bx - ax) * (py - ay) - (by - ay) * (px - ax); };
  float area = edge(x0, y0, x1, y1, x2, y2);
  if (area == 0) return;
  for (int py = miny; py < maxy; py++)
    for (int px = minx; px < maxx; px++) {
      int n = 0;
      for (int sy = 0; sy < 4; sy++)
        for (int sx = 0; sx < 4; sx++) {
          float qx = px + (sx + 0.5f) / 4, qy = py + (sy + 0.5f) / 4;
          float a = edge(x1, y1, x2, y2, qx, qy), b = edge(x2, y2, x0, y0, qx, qy), d = edge(x0, y0, x1, y1, qx, qy);
          if ((area > 0 && a >= 0 && b >= 0 && d >= 0) || (area < 0 && a <= 0 && b <= 0 && d <= 0)) n++;
        }
      if (n) blendPx(px, py, c, n * 255 / 16);
    }
}

// compatibilité : cadre simple et triangle ▶
void frame(int x, int y, int w, int h, int t, uint16_t c) { rrectLine(x, y, w, h, 6, t, c); }
void triangle(int x, int y, int h, uint16_t c) { if (drawDynamic()) triAA(x, y - h / 2.0f, x, y + h / 2.0f, x + h * 0.8f, y, c); }

static void buildBackground() {           // dégradé vertical du fond, calculé une fois
  uint16_t *save = canvas;
  canvas = bgCache;
  for (int y = 0; y < LCD_H; y++) {
    int k = y * 256 / LCD_H;
    int r = (0x16 * (256 - k) + 0x08 * k) >> 8, g = (0x1A * (256 - k) + 0x0A * k) >> 8, b = (0x21 * (256 - k) + 0x0D * k) >> 8;
    for (int x = 0; x < LCD_W; x++) canvas[mapIdx(x, y)] = dither(x, y, r, g, b);
  }
  canvas = save;
}

void clearScreen() { if (canvas && bgCache) memcpy(canvas, bgCache, LCD_W * LCD_H * 2); }

// ---------------------------------------------------------------- texte
static uint32_t nextCp(const char *&p) {               // décodage UTF-8 (1 à 3 octets)
  uint8_t c = (uint8_t)*p++;
  if (c < 0x80) return c;
  if ((c & 0xE0) == 0xC0 && *p) return ((c & 0x1F) << 6) | ((uint8_t)*p++ & 0x3F);
  if ((c & 0xF0) == 0xE0 && p[0] && p[1]) { uint32_t v = ((c & 0x0F) << 12) | (((uint8_t)p[0] & 0x3F) << 6) | ((uint8_t)p[1] & 0x3F); p += 2; return v; }
  return '?';
}

static const FGlyph *fglyph(const FFont &f, uint32_t cp) {
  static const uint16_t SYM[6] = {0, 0x25B2, 0x25BC, 0x25C0, 0x25B6, 0x2713};   // \x01..\x05 : ▲ ▼ ◀ ▶ ✓
  if (cp >= 1 && cp <= 5) cp = SYM[cp];
  int lo = 0, hi = f.n - 1;
  while (lo <= hi) {
    int m = (lo + hi) / 2;
    if (f.g[m].cp == cp) return &f.g[m];
    if (f.g[m].cp < cp) lo = m + 1; else hi = m - 1;
  }
  return nullptr;
}

// taille 2, 3, 4 (héritée de l'ancienne police) -> Inter 18, 26, 34 px
static const FFont &fontFor(int s) { return s == 9 ? FONT_MINI : s == 1 ? FONT_P : FONTS[s <= 2 ? 0 : s == 3 ? 1 : 2]; }   // 1 : petite police
int fontCap(int s) { return fontFor(s).cap; }

static int drawGlyph(const FFont &f, const FGlyph *g, int x, int base, uint16_t c, int alpha = 255) {
  const uint8_t *d = f.data + g->off;
  for (int i = 0; i < g->w * g->h; i++) {
    uint8_t a = (i & 1) ? (d[i >> 1] & 0x0F) : (d[i >> 1] >> 4);
    if (a) blendPx(x + g->xo + i % g->w, base + g->yo + i / g->w, c, a * 17 * alpha / 255);
  }
  return g->adv;
}

int textWidthF(const FFont &f, const char *str) {
  int w = 0;
  for (const char *p = str; *p;) { const FGlyph *g = fglyph(f, nextCp(p)); w += g ? g->adv : f.cap / 2; }
  return w;
}
int textWidth(const char *str, int s) { return textWidthF(fontFor(s), str); }

// texte : y = haut des capitales ; renvoie la largeur
int text(int x, int y, const char *str, int s, uint16_t c) {
  if (!drawDynamic()) return textWidth(str, s);
  const FFont &f = fontFor(s);
  int x0 = x, base = y + f.cap;
  for (const char *p = str; *p;) {
    const FGlyph *g = fglyph(f, nextCp(p));
    x += g ? drawGlyph(f, g, x, base, c) : f.cap / 2;
  }
  return x - x0;
}

void textC(int x, int y, int w, int h, const char *str, int s, uint16_t c) {
  text(x + (w - textWidth(str, s)) / 2, y + (h - fontCap(s)) / 2, str, s, c);
}

// ---------------------------------------------------------------- fréquence (DSEG7, aspect afficheur LCD)
// h = 62 ou 38 ; y = haut des chiffres. Segments éteints en fond, léger halo autour des chiffres allumés.
// xs/ws (facultatifs) reçoivent la position et la largeur de chaque caractère (pour le toucher).
int freq7(int x, int y, int h, const char *s, uint16_t on, int *xs = nullptr, int *ws = nullptr, bool halo = true) {
  const FFont &f = FONTS[h >= 50 ? 3 : 4];
  if (!drawDynamic()) return 0;
  int base = y + f.cap, x0 = x, i = 0;
  for (const char *p = s; *p; p++, i++) {
    const FGlyph *g8 = fglyph(f, *p == '.' ? '.' : '8');
    const FGlyph *g = fglyph(f, *p);
    int adv = g8 ? g8->adv : f.cap / 2;
    if (xs) xs[i] = x;
    if (ws) ws[i] = adv;
    if (g8 && *p != '.') drawGlyph(f, g8, x, base, C_ETEINT);            // segments éteints
    if (g && *p != ' ') {
      if (halo) {                                                       // halo doux
        static const int8_t O[4][2] = {{-2, 0}, {2, 0}, {0, -2}, {0, 2}};
        for (auto &o : O) drawGlyph(f, g, x + o[0], base + o[1], on, 40);
      }
      drawGlyph(f, g, x, base, on);
    }
    x += adv;
  }
  return x - x0;
}

// ---------------------------------------------------------------- éléments d'interface
// touche en relief : ombre portée, flanc inférieur plus sombre (épaisseur de la touche),
// face en dégradé, reflet en haut ; le contour reste de la couleur du bouton (pas d'arête claire)
// enfoncée : la face descend sur le flanc, sans ombre ni reflet
void key3d(int x, int y, int w, int h, int r, uint32_t top, uint32_t bot, uint32_t side, uint32_t hi, bool pressed) {
  const int L = h >= 40 ? 6 : 4;                                          // épaisseur du flanc
  if (!pressed) { softShadow(x, y, w, h, r, 7); softShadow(x, y + 1, w, h, r, 4); }   // ombre plus dense
  rrect(x, y, w, h, r, side);                                             // corps (contour et flanc)
  if (pressed) { rrectGrad(x + 1, y + L - 1, w - 2, h - L, r - 1, bot, top); return; }
  rrectGrad(x + 1, y + 1, w - 2, h - L - 1, r - 1, top, bot);            // face
  rrectGrad(x + 3, y + 2, w - 6, (h - L) / 2 - 1, r - 2, hi, top, 150);  // reflet
}

// bouton : relief, coins arrondis ; sel = allumé (ambre) ; pressed = enfoncé
void button(int x, int y, int w, int h, const char *label, bool sel = false, bool off = false, int s = 2, bool pressed = false) {
  if (gMode == 1) { sel = false; pressed = false; }              // le cache garde l'état normal
  bool body = gMode == 0 || gMode == 1 || sel || pressed;
  uint16_t fg = sel ? RGB(0x1E1404) : off ? RGB(0x5A616B) : C_TEXTE;
  int d = pressed ? 2 : -2;                                       // texte centré sur la face
  if (body) {
    if (sel) key3d(x, y, w, h, 10, 0xFFC85A, 0xE8930F, 0x9A5A04, 0xFFE9B8, pressed);
    else key3d(x, y, w, h, 10, 0x6A7380, 0x3A414B, 0x0A0C0F, 0x9AA4B2, pressed);   // gris : même relief que les boutons colorés
  }
  if (!drawDynamic()) return;
  if ((label[0] == 1 || label[0] == 2) && !label[1]) {                   // grande flèche ▲ / ▼
    float cx = x + w / 2.0f, cy = y + h / 2.0f + d, hw = s * 3.2f, hh = s * 2.2f;
    if (label[0] == 1) triAA(cx - hw, cy + hh / 2, cx + hw, cy + hh / 2, cx, cy - hh / 2, fg);
    else triAA(cx - hw, cy - hh / 2, cx + hw, cy - hh / 2, cx, cy + hh / 2, fg);
    return;
  }
  textC(x, y + d, w, h, label, s, fg);
}

// case de valeur creusée (SQL, CTCSS…)
void insetBox(int x, int y, int w, int h, bool dyn = false) {
  if (dyn ? !drawDynamic() : !drawStatic()) return;
  rrect(x, y, w, h, 9, 0x050608);
  rrectGrad(x + 1, y + 1, w - 2, h - 2, 8, 0x0B0D10, 0x15181D);
  rrectLine(x, y, w, h, 9, 1, RGB(0x2E333B), 160);
}

// cadre de l'afficheur : bordure fine (4 px) en relief, arête claire sur les quatre côtés
// (le bas aussi brillant que le haut), ombre portée, puis vitre sombre (ou fond de pavé si vitre = false)
void lcdFrame(int x, int y, int w, int h, bool vitre = true) {
  if (!drawStatic()) return;
  softShadow(x, y, w, h, 14, 7);
  rrect(x, y, w, h, 14, 0xC9D0D8);                                       // arête éclairée (tout le tour)
  rrectGrad(x + 1, y + 1, w - 2, h - 2, 13, 0x6A717C, 0x4E555F);         // bordure métallique
  rrect(x + 4, y + 4, w - 8, h - 8, 10, 0x000000);                       // gorge sombre
  if (vitre) {
    rrectGrad(x + 5, y + 5, w - 10, h - 10, 9, 0x0E1216, 0x050608);      // vitre
    rrectGrad(x + 6, y + 6, w - 12, (h - 12) / 3, 8, 0x1A2026, 0x0E1216, 60);   // reflet
  } else rrectGrad(x + 5, y + 5, w - 10, h - 10, 9, 0x15181D, 0x0B0D10); // fond du pavé
}

// barre de progression arrondie
void progressBar(int x, int y, int w, int h, int pct) {
  if (!drawDynamic()) return;
  insetBox(x, y, w, h, true);
  int fw = (w - 6) * constrain(pct, 0, 100) / 100;
  if (fw > 8) rrectGrad(x + 3, y + 3, fw, h - 6, (h - 6) / 2, 0xFFC453, 0xD98208);
}
