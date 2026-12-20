// radio.h – protocole de clonage UV-5R / Retevis RT5R (même logique que BaofengRig PC v5.17)
//
// Une « session » : séquence magique, identification, lectures de début de session
// (0x1E80, 0x1EC0, 0x1FC0), puis lectures de blocs de 0x40 octets.
// Les écritures sont DIFFÉRÉES : write_block() les met en attente (les relectures en tiennent
// compte), commit() les envoie en fin de session sans aucune lecture après elles ; la radio
// enregistre et redémarre. Une nouvelle session vérifie ensuite que tout a été gardé.
// (Un RT5R ignore les écritures suivies de lectures dans la même session.)
#pragma once
#include <Arduino.h>

void logf(const char *fmt, ...);
void traceByte(uint8_t dir, uint8_t b);   // trace.h : journal hexadécimal (0 envoyé, 1 reçu)
void hexdump(const char *label, const uint8_t *b, size_t n);
void uartDiag(const char *quand);         // .ino : état réel de la réception série (diagnostic)

HardwareSerial Radio(1);

static const uint8_t ACK = 0x06;
// REPRISE_SESSION : après un échange interrompu, ou si la séquence magique reste sans réponse,
// le poste est sans doute resté en mode clonage (il ignore alors la séquence magique jusqu'à ce
// qu'on l'éteigne). On lui donne l'ACK qu'il attend, puis on tente une lecture directe.
#ifndef REPRISE_SESSION
#define REPRISE_SESSION 1
#endif
static char radioFw[20] = "";
static char radioIdent[40] = "";     // réponse d'identification (8 octets)        // version du micrologiciel lue en 0x1EF0 (ex. « BFB297 »)
#ifndef MAGIC_ORIGINE
#define MAGIC_ORIGINE 0      // 1 : essayer aussi la séquence des premiers UV-5R (jamais pour un RT5R)
#endif
static const uint8_t MAGIC_291[7]  = {0x50, 0xBB, 0xFF, 0x20, 0x12, 0x07, 0x25}; // BFB291+ (RT5R)
static const uint8_t MAGIC_ORIG[7] = {0x50, 0xBB, 0xFF, 0x01, 0x25, 0x98, 0x4D}; // premiers UV-5R

// adresses (mêmes noms que le programme PC)
static const uint16_t BLOCK_BASE = 0x0F00, READ_SIZE = 0x40;
static const int VFO_A_OFS = 0x08, VFO_B_OFS = 0x28, VFO_SIZE = 24, VFO_REGION = 0x40;
static const uint16_t SETTINGS_BASE = 0x0E00, SET_AREA = 0x80;
static const int SQL_OFS = 0x20, DISPLAYAB_OFS = 0x4A, WORKMODE_OFS = 0x4C, MRCHA_OFS = 0x76;
static const uint16_t CH_BASE = 0x0000, NAME_BASE = 0x1000, AREA = 0x800;
static const int BF_NB_CH = 128, BF_NAME_LEN = 7;          // Baofeng : 128 canaux, noms de 7 caractères
static const int NB_CH = 200, NAME_LEN = 10;                // tailles maximales (Quansheng : 200 canaux, 10 caractères)
// poste piloté (choisi dans Outils) et vitesse de la liaison
enum { M_BAOFENG = 0, M_QUANSHENG = 1 };
static int modele = M_BAOFENG;
static uint32_t radioBaud = 9600;
static inline int nbCh() { return modele == M_QUANSHENG ? 200 : BF_NB_CH; }
static inline int nameLen() { return modele == M_QUANSHENG ? 10 : BF_NAME_LEN; }
static inline int chNum(int c) { return modele == M_QUANSHENG ? c + 1 : c; }   // numéro affiché par le poste

// ---------------------------------------------------------------- erreurs, progression
static char radioErr[160] = "";
// progression du travail en cours (0-100 %) et étape, affichées par la barre de l'écran
static volatile int progPct = 0;
static const char *volatile progLbl = "";
static int pLo = 0, pHi = 100;
static void phase(const char *lbl, int lo, int hi) { progLbl = lbl; pLo = lo; pHi = hi; progPct = lo; }
static void phaseFrac(float f) { if (f > 1) f = 1; int v = pLo + (int)((pHi - pLo) * f); if (v > progPct) progPct = v; }
static volatile bool radioCancel = false;

static bool fail(const char *fmt, ...) {
  va_list ap; va_start(ap, fmt);
  vsnprintf(radioErr, sizeof(radioErr), fmt, ap);
  va_end(ap);
  return false;
}

// ---------------------------------------------------------------- octets
static volatile uint32_t noiseBytes = 0;   // octets parasites ignorés (voir rdAck)
static inline int rxRead() {                 // lecture d'un octet reçu, notée dans la trace
  int c = Radio.read();
  if (c >= 0) traceByte(1, (uint8_t)c);
  return c;
}
static inline void rxDrain(bool noise = false) {
  while (Radio.available()) { rxRead(); if (noise) noiseBytes = noiseBytes + 1; }
}
static int rdByte(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (Radio.available()) return rxRead();
    vTaskDelay(1);
  }
  return -1;
}

static size_t rdBytes(uint8_t *b, size_t n, uint32_t ms) {
  size_t got = 0; uint32_t t0 = millis();
  while (got < n && millis() - t0 < ms) {
    if (Radio.available()) { b[got++] = rxRead(); t0 = millis(); }
    else vTaskDelay(1);
  }
  return got;
}

// Squelch ouvert (SQL 0) : le souffle du haut-parleur passe sur la ligne de données du poste
// et ajoute des octets parasites. On les ignore en attendant l'ACK, on cherche l'en-tête de
// lecture au milieu du bruit, et chaque bloc est lu deux fois (identiques) avant d'être utilisé.

static bool rdAck(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (Radio.available()) {
      int c = rxRead();
      if (c == ACK) return true;
      noiseBytes = noiseBytes + 1;
    } else vTaskDelay(1);
  }
  return false;
}

// Envoi des commandes. Une commande (« S » + adresse + taille, ou « X » + adresse + 16 octets)
// part d'un seul bloc, sans pause entre ses octets : le poste rejette une commande dont les
// octets arrivent espacés (v2.3 à v2.9 : pause de 1,5 ms après chaque octet -> « en-tête de
// lecture introuvable à 0x1E80 »). ESPACE_TRAME_US : pause facultative APRÈS une commande entière.
#ifndef ESPACE_TRAME_US
#define ESPACE_TRAME_US 0
#endif
static volatile uint32_t espaceUs = ESPACE_TRAME_US;   // réglable depuis la page web
static void pauseApres() {
  uint32_t us = espaceUs;
  if (us >= 2000) vTaskDelay(pdMS_TO_TICKS(us / 1000));
  else if (us) delayMicroseconds(us);
}
static void txBytes(const uint8_t *b, size_t n) {
  for (size_t i = 0; i < n; i++) traceByte(0, b[i]);
  Radio.write(b, n);
  Radio.flush();                       // attend la fin du dernier octet sur la ligne
  pauseApres();
}
static void txByte(uint8_t b) { txBytes(&b, 1); }

static void quiet(uint32_t ms, bool prog = false) {   // silence sur la liaison (la radio redémarre)
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    vTaskDelay(pdMS_TO_TICKS(50));
    if (prog) phaseFrac((float)(millis() - t0) / ms);
  }
  rxDrain();
}

// ---------------------------------------------------------------- session
struct Pending { uint16_t addr; uint8_t d[16]; };

class Session {
 public:
  static int lastOk;                       // 0 = BFB291+, 1 = origine, -1 = inconnu
  Pending pend[300];
  int nPend = 0;
  bool strict = false;                     // lecture double imposée (avant une écriture)
  bool broken = false;                     // le dernier échange s'est mal terminé

  // Ouverture d'une session. Le RT5R répond à la séquence BFB291+ ; la séquence d'origine
  // (premiers UV-5R) n'est essayée que si MAGIC_ORIGINE vaut 1 : envoyée à un RT5R, elle
  // peut le bloquer jusqu'à ce qu'on l'éteigne.
  bool open(bool again = false) {
    int tries = again ? 5 : 4;
    uartDiag("ouverture");
#if REPRISE_SESSION
    if (broken && resume()) { broken = false; return true; }   // session précédente interrompue
#endif
    for (int i = 0; i < tries; i++) {
      if (radioCancel) return fail("commande annulée");
      if (ident(MAGIC_291)) { lastOk = 0; broken = false; return startSession(); }
#if REPRISE_SESSION
      if (i == 0 && resume()) { broken = false; return true; }   // poste resté en mode clonage
#endif
#if MAGIC_ORIGINE
      quiet(2000);
      if (ident(MAGIC_ORIG)) { lastOk = 1; return startSession(); }
#endif
      quiet(2000);                         // la radio a besoin de ~2 s après un échec
    }
    char why[100];
    strncpy(why, radioErr, sizeof(why) - 1); why[sizeof(why) - 1] = 0;
    uartDiag("échec");
    return fail("aucune réponse de la radio (%s). Radio allumée ? Jacks enfoncés ? Commutateur sur UART2 ?", why);
  }

  // lecture de 0x40 octets, écritures en attente comprises
  bool readBlock(uint16_t addr, uint8_t *d) {
    if (!readStable(addr, d)) return false;
    for (int i = 0; i < nPend; i++)
      if (pend[i].addr >= addr && pend[i].addr < addr + READ_SIZE) memcpy(d + (pend[i].addr - addr), pend[i].d, 16);
    return true;
  }

  bool readArea(uint16_t base, uint16_t size, uint8_t *d, bool progress = false) {
    for (uint16_t i = 0; i < size; i += READ_SIZE) {
      if (!readBlock(base + i, d + i)) return false;
      if (progress) phaseFrac((float)(i + READ_SIZE) / size);
    }
    return true;
  }

  void writeBlock(uint16_t addr, const uint8_t *d) {
    for (int i = 0; i < nPend; i++) if (pend[i].addr == addr) { memcpy(pend[i].d, d, 16); return; }
    if (nPend < 300) { pend[nPend].addr = addr; memcpy(pend[nPend].d, d, 16); nPend++; }
  }

  // met en attente les blocs de 16 octets qui ont changé ; renvoie leur nombre
  int writeChanges(uint16_t base, const uint8_t *old, const uint8_t *nw, uint16_t size) {
    int k = 0;
    for (uint16_t i = 0; i < size; i += 16)
      if (memcmp(old + i, nw + i, 16)) { writeBlock(base + i, nw + i); k++; }
    return k;
  }

  // envoie les écritures, puis vérifie après redémarrage (2e essai en session séparée)
  bool commit() {
    if (!nPend) return true;
    sortPending();
    logf("Envoi : écriture de %d bloc(s)…\n", nPend);
    if (!sendAll()) return false;
    if (verify()) return true;
    logf("La radio n'a rien enregistré : nouvel essai, session d'envoi séparée…\n");
    phase("NOUVEL ESSAI", 50, 60);
    quiet(8000, true);
    if (!open(true)) return false;
    if (!sendAll()) return false;
    if (verify()) return true;
    return fail("la radio n'a pas conservé les données (écriture refusée ou perdue au redémarrage)");
  }

 private:
  bool first = true;

  bool startSession() {
    first = true;
    static const uint16_t AUX[3] = {0x1E80, 0x1EC0, 0x1FC0};
    uint8_t tmp[64];
    for (uint16_t a : AUX) {
      if (!readRaw(a, tmp)) return false;
      if (a == 0x1EC0) {                         // version du micrologiciel (texte en 0x1EF0)
        int k = 0;
        for (int i = 0x30; i < 0x40 && k < 19; i++) if (tmp[i] >= 32 && tmp[i] < 127) radioFw[k++] = tmp[i];
        while (k > 0 && radioFw[k - 1] == ' ') k--;
        radioFw[k] = 0;
      }
    }
    return true;
  }

  // Si une session a été interrompue (redémarrage de la carte pendant un échange), le poste
  // attend encore des commandes et ignore la séquence magique : on essaie une lecture directe.
  bool resume() {
    rxDrain(true);
    txByte(ACK);                                 // au cas où le poste attend l'ACK d'un bloc envoyé
    vTaskDelay(pdMS_TO_TICKS(150));
    rxDrain(true);                               // son propre ACK éventuel
    uint8_t cmd[4] = {'S', 0x1E, 0x80, (uint8_t)READ_SIZE};
    txBytes(cmd, 4);
    uint8_t h[4] = {0}, d[READ_SIZE];
    uint32_t t0 = millis();
    bool found = false;
    while (!found && millis() - t0 < 600) {
      if (!Radio.available()) { vTaskDelay(1); continue; }
      h[0] = h[1]; h[1] = h[2]; h[2] = h[3]; h[3] = rxRead();
      found = h[0] == 'X' && h[1] == 0x1E && h[2] == 0x80 && h[3] == READ_SIZE;
    }
    if (!found || rdBytes(d, READ_SIZE, 1000) != READ_SIZE) { vTaskDelay(pdMS_TO_TICKS(100)); rxDrain(); return false; }
    txByte(ACK);
    first = false;
    logf("Poste resté en mode clonage : session reprise sans l'éteindre.\n");
    return true;
  }


  bool ident(const uint8_t *magic) {
    rxDrain();
    logf("[%lu ms] séquence magique envoyée\n", (unsigned long)millis());
    for (int i = 0; i < 7; i++) { traceByte(0, magic[i]); Radio.write(magic[i]); Radio.flush(); vTaskDelay(pdMS_TO_TICKS(10)); }
    if (!rdAck(1000)) return fail("pas d'ACK au handshake");
    txByte(0x02);
    uint8_t id[12]; size_t n = 0;
    while (n < 12) {
      int c = rdByte(1000);
      if (c < 0) break;
      id[n++] = (uint8_t)c;
      if (c == 0xDD) break;
    }
    if (n != 8 && n != 12) return fail("identifiant inattendu (%u octets)", (unsigned)n);
    txByte(ACK);
    if (!rdAck(1000)) return fail("pas d'ACK après l'identification");
    hexdump("Radio identifiée : ", id, n);
    int k = 0;
    for (size_t i = 0; i < n && k < 36; i++) k += snprintf(radioIdent + k, sizeof(radioIdent) - k, "%02X ", id[i]);
    return true;
  }

  // un bloc n'est accepté que lu deux fois à l'identique (parmi 10 lectures au plus) :
  // protège des octets parasites (squelch ouvert)
  bool readStable(uint16_t addr, uint8_t *d) {
    static uint8_t cand[10][READ_SIZE];
    if (!noiseBytes && !strict) {              // liaison propre : une seule lecture (moins de trafic)
      uint32_t n0 = noiseBytes;
      if (!readRaw(addr, cand[0])) return false;
      if (noiseBytes == n0) { memcpy(d, cand[0], READ_SIZE); return true; }
      // des parasites sont apparus pendant cette lecture : on passe en lecture double
      if (!readRaw(addr, cand[1])) return false;
      if (!memcmp(cand[0], cand[1], READ_SIZE)) { memcpy(d, cand[1], READ_SIZE); return true; }
      memcpy(cand[0], cand[1], READ_SIZE);
    } else if (!readRaw(addr, cand[0])) return false;
    for (int k = 1; k < 10; k++) {
      if (!readRaw(addr, cand[k])) return false;
      for (int j = 0; j < k; j++)
        if (!memcmp(cand[j], cand[k], READ_SIZE)) { memcpy(d, cand[k], READ_SIZE); return true; }
    }
    return fail("lecture instable à 0x%04X : parasites sur la ligne (squelch ouvert ? volume ?)", addr);
  }

  bool readRaw(uint16_t addr, uint8_t *d) {
    for (int k = 0; k < 4; k++) {
      if (readRawOnce(addr, d)) return true;
      if (radioCancel) return false;
      // échange perturbé : le poste a envoyé son bloc et attend notre ACK ; on le lui donne,
      // on récupère le sien, puis on redemande le même bloc
      vTaskDelay(pdMS_TO_TICKS(150));
      rxDrain(true);
      txByte(ACK);
      rdAck(400);
      vTaskDelay(pdMS_TO_TICKS(30));
      rxDrain(true);
      first = true;                              // l'ACK du poste vient d'être lu
    }
    return false;
  }

  bool readRawOnce(uint16_t addr, uint8_t *d) {
    if (radioCancel) return fail("commande annulée");
    uint8_t cmd[4] = {'S', (uint8_t)(addr >> 8), (uint8_t)addr, (uint8_t)READ_SIZE};
    txBytes(cmd, 4);
    if (!first && !rdAck(1000)) return fail("pas d'ACK avant la lecture 0x%04X", addr);
    first = false;
    // en-tête « X adresse 40 », cherché au milieu d'éventuels parasites
    uint8_t h[4] = {0};
    uint32_t t0 = millis();
    bool found = false;
    int nb = 0;
    uint32_t last = t0;
    while (!found && millis() - t0 < 1000) {
      if (!Radio.available()) {
        if (nb && millis() - last > 120) break;      // le poste a fini d'envoyer : en-tête manqué
        vTaskDelay(1); continue;
      }
      last = millis();
      h[0] = h[1]; h[1] = h[2]; h[2] = h[3]; h[3] = rxRead();
      found = h[0] == 'X' && h[1] == cmd[1] && h[2] == cmd[2] && h[3] == READ_SIZE;
      if (!found && ++nb > 3) noiseBytes = noiseBytes + 1;
    }
    if (!found) return fail("en-tête de lecture introuvable à 0x%04X", addr);
    if (rdBytes(d, READ_SIZE, 1000) != READ_SIZE) return fail("lecture incomplète à 0x%04X", addr);
    // le poste se tait après ses 64 octets : tout octet qui suit est un parasite arrivé
    // au milieu du bloc (qui est donc décalé) -> compté, pour imposer une lecture double
    vTaskDelay(pdMS_TO_TICKS(4));
    rxDrain(true);
    txByte(ACK);
    vTaskDelay(pdMS_TO_TICKS(50));
    return true;
  }

  bool writeRaw(uint16_t addr, const uint8_t *d) {
    uint8_t cmd[4] = {'X', (uint8_t)(addr >> 8), (uint8_t)addr, 0x10};
    uint8_t fr[20];
    memcpy(fr, cmd, 4); memcpy(fr + 4, d, 16);
    txBytes(fr, 20);
    vTaskDelay(pdMS_TO_TICKS(50));
    if (!rdAck(1000)) return fail("pas d'ACK après l'écriture 0x%04X", addr);
    return true;
  }

  void sortPending() {
    for (int i = 1; i < nPend; i++)
      for (int j = i; j > 0 && pend[j].addr < pend[j - 1].addr; j--) { Pending t = pend[j]; pend[j] = pend[j - 1]; pend[j - 1] = t; }
  }

  bool sendAll() {
    phase("ÉCRITURE", 50, 60);
    for (int i = 0; i < nPend; i++) {
      if (!writeRaw(pend[i].addr, pend[i].d)) return false;
      phaseFrac((float)(i + 1) / nPend);
    }
    return true;                            // fin de session : plus aucune lecture
  }

  bool verify() {
    logf("Attente du redémarrage de la radio, puis vérification…\n");
    phase("REDÉMARRAGE DU POSTE", 60, 90);
    quiet(8000, true);
    phase("VÉRIFICATION", 90, 99);
    if (!open(true)) return false;
    bool ok = true;
    uint8_t got[READ_SIZE];
    int lastBase = -1;
    for (int i = 0; i < nPend; i++) {
      int base = pend[i].addr - pend[i].addr % READ_SIZE;
      if (base == lastBase) continue;
      lastBase = base;
      if (!readStable(base, got)) return false;
      phaseFrac((float)(i + 1) / nPend);
      for (int k = 0; k < nPend; k++)
        if (pend[k].addr >= base && pend[k].addr < base + READ_SIZE &&
            memcmp(got + (pend[k].addr - base), pend[k].d, 16)) ok = false;
    }
    if (ok) logf("Données confirmées par la radio après redémarrage.\n");
    return ok;
  }
};
int Session::lastOk = -1;

// ---------------------------------------------------------------- codages
static bool digitsToInt(const uint8_t *b, int n, uint32_t &v) {
  v = 0;
  for (int i = 0; i < n; i++) { if (b[i] > 9) return false; v = v * 10 + b[i]; }
  return true;
}
static void intToDigits(uint32_t v, uint8_t *b, int n) {
  for (int i = n - 1; i >= 0; i--) { b[i] = v % 10; v /= 10; }
}
static bool lbcdToInt(const uint8_t *b, uint32_t &v) {     // BCD little-endian, 4 octets
  v = 0;
  for (int i = 3; i >= 0; i--) {
    uint8_t hi = b[i] >> 4, lo = b[i] & 0x0F;
    if (hi > 9 || lo > 9) return false;
    v = v * 100 + hi * 10 + lo;
  }
  return true;
}
static void intToLbcd(uint32_t v, uint8_t *b) {
  for (int i = 0; i < 4; i++) { uint8_t two = v % 100; v /= 100; b[i] = ((two / 10) << 4) | (two % 10); }
}

// fréquences en pas de 10 Hz (145,775 MHz = 14577500)
static bool inBand(uint32_t f) {
  return (f >= 13600000 && f <= 17400000) || (f >= 40000000 && f <= 52000000);
}
static bool isUhf(uint32_t f) { return f >= 40000000; }

// réglage d'une ligne (VFO) ; raw = les 24 octets d'origine, conservés pour les champs inconnus
struct Vfo {
  bool ok = false;
  uint32_t f = 0;          // 10 Hz
  uint32_t off = 600;      // kHz
  uint8_t sftd = 0;        // 0 simplex, 1 relais +, 2 relais −
  uint16_t tx = 0, rx = 0; // tons (0 = aucun, >= 0x258 CTCSS en 1/10 Hz, sinon DCS conservé)
  bool low = false, narrow = false;
  int8_t step = -1;        // pas du VFO dans le poste (index du menu STEP), -1 = inconnu
  uint8_t raw[24];
  bool haveRaw = false;
};

static Vfo decodeVfo(const uint8_t *r) {
  Vfo v;
  memcpy(v.raw, r, 24); v.haveRaw = true;
  uint32_t f, o;
  if (!digitsToInt(r, 8, f)) return v;
  v.f = f;
  v.ok = inBand(f);
  if (digitsToInt(r + 8, 6, o)) v.off = o;
  v.rx = r[14] | (r[15] << 8);
  v.tx = r[16] | (r[17] << 8);
  v.sftd = (r[20] >> 4) & 3;
  if (v.sftd > 2) v.sftd = 0;
  v.low = r[23] & 0x80;
  v.narrow = r[23] & 0x40;
  v.step = (r[22] >> 4) & 7;
  return v;
}

static void buildVfo(const uint8_t *base, const Vfo &v, uint8_t *out) {
  memcpy(out, base, 24);
  out[23] = (out[23] & 0x3F) | (v.low ? 0x80 : 0) | (v.narrow ? 0x40 : 0);
  intToDigits(v.f, out, 8);
  if (v.sftd) intToDigits(v.off, out + 8, 6);
  out[14] = v.rx & 0xFF; out[15] = v.rx >> 8;
  out[16] = v.tx & 0xFF; out[17] = v.tx >> 8;
  out[18] = (out[18] & 0xFE) | (isUhf(v.f) ? 1 : 0);
  out[20] = (out[20] & 0xCF) | (v.sftd << 4);
  if (v.step >= 0) out[22] = (out[22] & 0x8F) | ((v.step & 7) << 4);   // pas (menu 1 STEP)
}

// bandes amateur (région 1) : 144-146 MHz et 430-440 MHz, en 10 Hz
static bool hamBand(uint32_t f) { return (f >= 14400000 && f <= 14600000) || (f >= 43000000 && f <= 44000000); }

// pas du poste (menu 1 STEP), en 10 Hz : BFB291 et suivants, ou premiers micrologiciels (d'après CHIRP)
static const uint32_t RSTEP291[8] = {250, 500, 625, 1000, 1250, 2000, 2500, 5000};
static const uint32_t RSTEPOLD[6] = {250, 500, 625, 1000, 1250, 2500};
static bool fw291() {                     // « BFB297 » -> 297 ; inconnu : liste BFB291 (RT5R et UV-5R récents)
  const char *p = strstr(radioFw, "BFB");
  if (!p) return true;
  return atoi(p + 3) >= 291 || atoi(p + 3) == 0;
}
static int radioStepIdx(uint32_t st) {    // index du poste pour un pas, -1 s'il ne le propose pas
  const uint32_t *t = fw291() ? RSTEP291 : RSTEPOLD;
  int n = fw291() ? 8 : 6;
  for (int i = 0; i < n; i++) if (t[i] == st) return i;
  return -1;
}
static uint32_t radioStepVal(int idx) {   // pas du poste (10 Hz) pour un index, 0 si inconnu
  if (idx < 0) return 0;
  if (fw291()) return idx < 8 ? RSTEP291[idx] : 0;
  return idx < 6 ? RSTEPOLD[idx] : 0;
}

static uint32_t txFreq(const Vfo &v) {
  if (v.sftd == 1) return v.f + v.off * 100;
  if (v.sftd == 2) return v.f - v.off * 100;
  return v.f;
}

// « La fréquence … » : renvoie un message d'erreur, ou nullptr si valide
static const char *checkFreq(uint32_t f) {
  if (!inBand(f)) return "hors bandes (136-174 / 400-520 MHz)";
  return nullptr;                         // toute fréquence saisie est acceptée (au 10 Hz près), sans tenir compte du pas
}

// passage d'une bande à l'autre : la zone 174-400 MHz est sautée ; 0 au-delà des bandes
static uint32_t bandJump(uint32_t oldF, int64_t nw) {
  if (nw > 0 && inBand((uint32_t)nw)) return (uint32_t)nw;
  if (nw > 17400000 && nw < 40000000) {
    uint32_t frac = nw % 100000;                     // on garde les kHz
    return nw > oldF ? 40000000 + frac : 17300000 + frac;
  }
  return 0;
}

static const uint16_t CTCSS[50] = {670, 693, 719, 744, 770, 797, 825, 854, 885, 915, 948, 974, 1000, 1035, 1072,
  1109, 1148, 1188, 1230, 1273, 1318, 1365, 1413, 1462, 1514, 1567, 1598, 1622, 1655, 1679, 1713, 1738, 1773,
  1799, 1835, 1862, 1899, 1928, 1966, 1995, 2035, 2065, 2107, 2181, 2257, 2291, 2336, 2418, 2503, 2541};

static void toneLabel(uint16_t v, char *out) {
  if (v == 0 || v == 0xFFFF) strcpy(out, "AUCUN");
  else if (v >= 0x258) sprintf(out, "%u.%u", v / 10, v % 10);
  else strcpy(out, "DCS");
}

// ton suivant / précédent dans la liste CTCSS (un DCS conservé passe à la liste)
static uint16_t toneStep(uint16_t v, int dir) {
  int idx = -1;                                       // -1 = aucun
  if (v >= 0x258 && v != 0xFFFF) {
    idx = 0;
    while (idx < 49 && CTCSS[idx] < v) idx++;
    if (CTCSS[idx] != v && dir > 0) idx--;           // ton hors liste : on part du plus proche
  }
  idx += dir;
  if (idx < -1) idx = 49;
  if (idx > 49) idx = -1;
  return idx < 0 ? 0 : CTCSS[idx];
}
