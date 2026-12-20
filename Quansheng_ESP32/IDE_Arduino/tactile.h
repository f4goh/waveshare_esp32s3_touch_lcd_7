// tactile.h – dalle tactile GT911 de l'ESP32-S3-Touch-LCD-7 (I2C SDA 8 / SCL 9, INT GPIO4,
// remise à zéro par EXIO1 du CH422G). Lecture par scrutation, un seul point utilisé.
#pragma once
#include <Wire.h>

void exioSet(uint8_t mask, bool on);     // défini dans le programme principal (CH422G)

static uint8_t gtAddr = 0;               // 0x5D ou 0x14 selon l'état de INT au démarrage
static const int PIN_TP_INT = 4;

static bool gtRead(uint16_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(gtAddr);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((int)gtAddr, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static void gtWrite(uint16_t reg, uint8_t v) {
  Wire.beginTransmission(gtAddr);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF); Wire.write(v);
  Wire.endTransmission();
}

// renvoie true si le contrôleur répond ; id = « 911 » normalement
bool touchInit(char *id) {
  pinMode(PIN_TP_INT, OUTPUT);
  digitalWrite(PIN_TP_INT, LOW);         // INT à 0 pendant le reset -> adresse 0x5D
  exioSet(0x02, false); delay(20);
  exioSet(0x02, true);  delay(10);
  pinMode(PIN_TP_INT, INPUT);
  delay(60);
  const uint8_t addrs[2] = {0x5D, 0x14};
  for (uint8_t a : addrs) {
    gtAddr = a;
    uint8_t b[4] = {0};
    if (gtRead(0x8140, b, 4)) {
      for (int i = 0; i < 4; i++) id[i] = (b[i] >= 32 && b[i] < 127) ? b[i] : 0;
      id[4] = 0;
      gtWrite(0x814E, 0);
      return true;
    }
  }
  gtAddr = 0;
  return false;
}

// tous les points posés (jusqu'à 5), en coordonnées écran : sert à l'alternat, qui doit rester
// commandable même si un faux point (perturbation HF pendant l'émission) occupe le premier rang
static uint8_t gtN = 0;
static int gtXs[5], gtYs[5];

// lit le premier point ; renvoie true tant que le doigt est posé (x, y en coordonnées écran).
// Robuste aux perturbations de l'émission : sans mesure fraîche pendant 150 ms, le doigt est
// considéré levé ; après 30 lectures I2C en échec, le contrôleur est réinitialisé.
bool touchRead(int &x, int &y) {
  static bool down = false;
  static int lx = 0, ly = 0;
  static uint32_t tFresh = 0;
  static uint16_t errs = 0;
  if (!gtAddr) return false;
  uint32_t now = millis();
  uint8_t st;
  if (!gtRead(0x814E, &st, 1)) {
    if (++errs >= 30) { errs = 0; char id[5]; touchInit(id); }
    if (now - tFresh > 150) { down = false; gtN = 0; }
    x = lx; y = ly; return down;
  }
  errs = 0;
  if (!(st & 0x80)) {                     // pas de nouvelle mesure : état précédent, avec délai de garde
    if (down && now - tFresh > 150) { down = false; gtN = 0; }
    x = lx; y = ly; return down;
  }
  tFresh = now;
  int n = st & 0x0F;
  if (n > 0 && n <= 5) {
    uint8_t p[40];                        // 8 octets par point à partir de 0x814F
    if (gtRead(0x814F, p, 8 * n)) {
      for (int i = 0; i < n; i++) {
        int px = p[8 * i + 1] | (p[8 * i + 2] << 8), py = p[8 * i + 3] | (p[8 * i + 4] << 8);
#if ECRAN_ROT180
        px = LCD_W - 1 - px; py = LCD_H - 1 - py;
#endif
        gtXs[i] = px; gtYs[i] = py;
      }
      gtN = n; lx = gtXs[0]; ly = gtYs[0];
    }
    down = true;
  } else {
    down = false; gtN = 0;
  }
  gtWrite(0x814E, 0);
  x = lx; y = ly;
  return down;
}
