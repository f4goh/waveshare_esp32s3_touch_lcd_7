// quansheng.h – Quansheng UV-K5 / UV-K5(8) : protocole de programmation et codage des réglages
//
// Même câble (K1) et même liaison série que le Baofeng, mais un autre protocole :
//  - pas de mode « clonage » : le poste répond en fonctionnement normal ;
//  - trame : AB CD, longueur (2 octets), charge utile + CRC16 (XMODEM) brouillés par un
//    OU exclusif sur 16 octets, DC BA ; la réponse a la même forme ;
//  - 0x0514 bonjour (réponse 0x0515 : version du micrologiciel),
//    0x051B lecture de la mémoire (réponse 0x051C), 0x051D écriture (réponse 0x051E),
//    0x05DD redémarrage (le poste relit sa mémoire : nécessaire après une écriture).
//  - vitesse d'origine : 38400 bauds.
// Carte mémoire (micrologiciel d'origine et dérivés) :
//  0x0000 200 canaux x 16 octets   0x0C80 VFO : 7 bandes x (A, B) x 16 octets
//  0x0D60 attributs des canaux (1 octet : scan liste 1 bit 7, bande bits 0-2, 0xFF = libre)
//  0x0E70 squelch (+1), double veille (+0x0C)   0x0E80 canal affiché / mémoire / VFO de A et B
//  0x0EA8 ligne active (+3)   0x0F50 noms des canaux (16 octets, 10 caractères)
#pragma once
#include "radio.h"
#include "memoires.h"

static const uint16_t K5_CH = 0x0000, K5_VFO = 0x0C80, K5_ATTR = 0x0D60, K5_SET = 0x0E70,
                      K5_SCR = 0x0E80, K5_SET2 = 0x0EA8, K5_NAME = 0x0F50;
static const int K5_NB = 200, K5_NAME_LEN = 10;
static char k5Fw[24] = "";

static const uint8_t K5_XOR[16] = {0x16, 0x6C, 0x14, 0xE6, 0x2E, 0x91, 0x0D, 0x40,
                                   0x21, 0x35, 0xD5, 0x40, 0x13, 0x03, 0xE9, 0x80};
static const uint8_t K5_TS[4] = {0x6A, 0x39, 0x57, 0x64};   // horodatage de la session (repris à chaque commande)

static inline uint32_t get32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

// bandes du micrologiciel (10 Hz) : 50, 108, 136, 174, 350, 400, 470 MHz
static int k5Band(uint32_t f) {
  static const uint32_t LO[7] = {5000000, 10800000, 13600000, 17400000, 35000000, 40000000, 47000000};
  for (int b = 6; b > 0; b--) if (f >= LO[b]) return b;
  return 0;
}
static uint16_t k5VfoAddr(int line, int band) { return K5_VFO + band * 0x20 + line * 0x10; }

// ---------------------------------------------------------------- trames
static uint8_t k5Rx[300];
static uint8_t k5Raw[24];            // premiers octets reçus après la dernière commande (diagnostic)
static int k5RawN = 0;

static uint16_t k5Crc(const uint8_t *d, int n) {
  uint16_t crc = 0;
  for (int i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

static void k5Send(const uint8_t *pl, int n) {
  static uint8_t f[300];
  f[0] = 0xAB; f[1] = 0xCD; f[2] = n & 0xFF; f[3] = n >> 8;
  memcpy(f + 4, pl, n);
  uint16_t c = k5Crc(pl, n);
  f[4 + n] = c & 0xFF; f[5 + n] = c >> 8;
  for (int i = 0; i < n + 2; i++) f[4 + i] ^= K5_XOR[i & 15];
  f[6 + n] = 0xDC; f[7 + n] = 0xBA;
  rxDrain(true);
  k5RawN = 0;
  txBytes(f, n + 8);
}

// réponse désembrouillée dans k5Rx ; renvoie sa longueur, ou -1
static int k5Recv(uint32_t ms) {
  uint32_t t0 = millis();
  int prev = -1;
  for (;;) {                                         // en-tête AB CD (octets parasites ignorés)
    int32_t left = (int32_t)ms - (int32_t)(millis() - t0);
    if (left <= 0) return -1;
    int c = rdByte(left);
    if (c < 0) return -1;
    if (k5RawN < (int)sizeof(k5Raw)) k5Raw[k5RawN++] = c;
    if (prev == 0xAB && c == 0xCD) break;
    if (prev >= 0) noiseBytes = noiseBytes + 1;
    prev = c;
  }
  uint8_t h[2];
  if (rdBytes(h, 2, 100) != 2) return -1;
  int n = h[0] | (h[1] << 8);
  if (n <= 0 || n > (int)sizeof(k5Rx)) return -1;
  if ((int)rdBytes(k5Rx, n, 200) != n) return -1;
  uint8_t ft[4];
  if (rdBytes(ft, 4, 100) != 4 || ft[2] != 0xDC || ft[3] != 0xBA) return -1;
  for (int i = 0; i < n; i++) k5Rx[i] ^= K5_XOR[i & 15];
  return n;
}

static volatile bool k5EnBootloader = false;        // dernier essai : le poste annonçait son bootloader
static bool k5Hello() {
  uint8_t p[8] = {0x14, 0x05, 0x04, 0x00, K5_TS[0], K5_TS[1], K5_TS[2], K5_TS[3]};
  k5EnBootloader = false;
  for (int t = 1; t <= 3; t++) {
    k5Send(p, 8);
    int n = k5Recv(800);
    if (n >= 2 && k5Rx[0] == 0x18 && k5Rx[1] == 0x05) {   // annonce 0x0518 : mode programmation
      k5EnBootloader = true;
      logf("Quansheng : le poste est en mode programmation (bootloader) : l'éteindre puis le rallumer sans PTT.\n");
      return fail("Quansheng en mode programmation (écran noir, lampe allumée) : l'éteindre puis le rallumer sans PTT");
    }
    if (n >= 4 && k5Rx[0] == 0x15 && k5Rx[1] == 0x05) {
      int k = 0;
      for (int i = 4; i < n && i < 20 && k < 23; i++) {
        char c = k5Rx[i];
        if (!c || (uint8_t)c == 0xFF) break;
        if (c >= 32 && c < 127) k5Fw[k++] = c;
      }
      k5Fw[k] = 0;
      logf("Quansheng : micrologiciel %s\n", k5Fw);
      return true;
    }
    if (!k5RawN) logf("Quansheng : rien reçu sur RXESP32 (essai %d/3)\n", t);
    else {
      char l[100]; int k = 0;
      for (int i = 0; i < k5RawN && k < 90; i++) k += snprintf(l + k, sizeof(l) - k, "%02X ", k5Raw[i]);
      logf("Quansheng : réponse illisible (essai %d/3), %d octet(s) : %s\n", t, k5RawN, l);
    }
    if (radioCancel) break;
    vTaskDelay(pdMS_TO_TICKS(250));
  }
  if (!k5RawN) return fail("aucune réponse du Quansheng à %lu bauds : rien reçu (câble, jacks enfoncés, poste allumé ?)", (unsigned long)radioBaud);
  return fail("réponse illisible du Quansheng à %lu bauds (vitesse ?) : voir le journal", (unsigned long)radioBaud);
}

// ---------------------------------------------------------------- commandes étendues (0x06xx)
// Firmware modifié (app/extcmd.c) : changement de fréquence immédiat, état, touches, sous-tons,
// sans écriture EEPROM ni redémarrage. Détectées à l'ouverture de session (0x0601) ; le firmware
// d'origine ne répond pas à ces commandes (k5ExtVer reste à 0 et tout passe par l'EEPROM).
// Format : comme les commandes d'origine, horodatage de session puis paramètres ;
// réponse ID + 1 : statut (octet 4) puis données (octet 8).
static const int K5X_AUCUNE = -1, K5X_OK = 0, K5X_PARAM = 1, K5X_HORS = 2, K5X_OCCUPE = 3, K5X_DIFFERE = 4;
static const uint8_t K5_FREQ_AFFICHAGE = 0x01, K5_FREQ_COMPLET = 0x02;
static const uint8_t K5_TON_RX = 0x01, K5_TON_TX = 0x02;
static volatile uint8_t k5ExtVer = 0;               // version du protocole étendu, 0 : firmware d'origine
static volatile bool k5ExtSondee = false;           // false : poste pas encore interrogé (version inconnue)
static uint16_t k5ExtCmds[16];                      // commandes annoncées par le poste
static int k5ExtNb = 0;
static volatile uint32_t k5ExtRttUs = 0;            // durée du dernier aller-retour (µs)
static int k5ExtN = 0;                              // longueur des données de la dernière réponse

// renvoie le statut (0 à 4), ou K5X_AUCUNE sans réponse ; données de la réponse en k5Rx + 8
static int k5Ext(uint16_t id, const uint8_t *par, int n, uint32_t ms = 150) {
  uint8_t p[8 + 64];
  if (n < 0 || n > 64) return K5X_PARAM;
  p[0] = id & 0xFF; p[1] = id >> 8; p[2] = 4 + n; p[3] = 0;
  memcpy(p + 4, K5_TS, 4);
  if (n) memcpy(p + 8, par, n);
  uint32_t t0 = micros(), m0 = millis();
  k5Send(p, 8 + n);
  for (;;) {                                         // autres trames (rares) ignorées
    int32_t left = (int32_t)ms - (int32_t)(millis() - m0);
    if (left <= 0) return K5X_AUCUNE;
    int r = k5Recv(left);
    if (r < 0) return K5X_AUCUNE;
    if (r >= 8 && (k5Rx[0] | (k5Rx[1] << 8)) == id + 1) {
      k5ExtRttUs = micros() - t0;
      k5ExtN = r - 8;
      return k5Rx[4];
    }
  }
}

static int8_t k5UsbEnv = 0;                         // mode de réception envoyé au poste (0x060D) : 0 normal, 1 BLU USB
static int8_t k5GainEnv = 0, k5AgcEnv = 0;          // gain et AGC envoyés au poste (0x0611) : gain 0 normal, 1 max, 2 -10 dB, 3 -20 dB ; AGC 0 auto, 1 tardif, 2 précoce, 3 arrêt
static void k5ExtSonde() {                          // 0x0601 : version et liste des commandes
  k5ExtVer = 0; k5ExtNb = 0; k5UsbEnv = 0; k5GainEnv = 0; k5AgcEnv = 0;          // nouvelle session : poste redémarré, mode normal
  // 3 essais quel que soit le nom annoncé : un firmware modifié peut porter un numéro « officiel »
  // (ex. 2.01.36, pour être accepté par le bootloader) ; le firmware d'origine ne répond simplement pas
  int essais = 3, st = K5X_AUCUNE;
  for (int e = 0; e < essais && st != K5X_OK; e++) { if (e) delay(60); st = k5Ext(0x0601, nullptr, 0, 400); }
  k5ExtSondee = true;
  if (st == K5X_OK && k5ExtN >= 2) {
    k5ExtNb = min((int)k5Rx[9], min(16, (k5ExtN - 2) / 2));
    for (int i = 0; i < k5ExtNb; i++) k5ExtCmds[i] = k5Rx[10 + 2 * i] | (k5Rx[11 + 2 * i] << 8);
    k5ExtVer = k5Rx[8] ? k5Rx[8] : 1;
    logf("Quansheng : commandes étendues v%d (%d commandes, %lu µs).\n", k5ExtVer, k5ExtNb, (unsigned long)k5ExtRttUs);
  } else logf("Quansheng : firmware %s sans commandes étendues (%s ; réglages par l'EEPROM et redémarrage).\n", k5Fw,
              st == K5X_AUCUNE ? "pas de réponse à 0x0601" : "0x0601 refusée");
}

// fréquences en pas de 10 Hz (comme partout dans le programme) ; 0 : inchangée
static int k5SetFreq(uint32_t rx, uint32_t tx, uint8_t drapeaux = 0) {
  uint8_t p[12] = {0};
  put32(p, rx); put32(p + 4, tx); p[8] = drapeaux;
  return k5Ext(0x0603, p, 12);
}

// sous-ton en mémoire vive : type 0 aucun, 1 CTCSS (code : rang 0-49 de CTCSS[]), 2 DCS, 3 DCS inversé
static int k5SetTone(uint8_t sens, uint8_t type, uint8_t code) {
  uint8_t p[3] = {sens, type, code};
  return k5Ext(0x0609, p, 3);
}
static int k5CtcssRang(uint16_t dixiemesHz) {      // 670 -> 0 ; -1 si absent de la liste
  for (int i = 0; i < 50; i++) if (CTCSS[i] == dixiemesHz) return i;
  return -1;
}

struct K5Etat { uint32_t rx = 0, tx = 0; uint16_t rssi = 0; uint8_t bruit = 0, parasites = 0;
                uint16_t batCv = 0; uint8_t fonction = 0; bool sqlOuvert = false, doubleVeille = false, enAttente = false; };
static bool k5Etat(K5Etat &e) {                     // 0x0605 : état complet en une requête
  if (k5Ext(0x0605, nullptr, 0) != K5X_OK || k5ExtN < 16) return false;
  const uint8_t *d = k5Rx + 8;
  e.rx = get32(d); e.tx = get32(d + 4); e.rssi = d[8] | (d[9] << 8);
  e.bruit = d[10]; e.parasites = d[11]; e.batCv = d[12] | (d[13] << 8);
  e.fonction = d[14]; e.sqlOuvert = d[15] & 1; e.doubleVeille = d[15] & 2; e.enAttente = d[15] & 4;
  return true;
}

// touches : '0'-'9', 'M' menu, 'U' haut, 'D' bas, 'E' exit, '*', 'F', 'a' latérale 1, 'b' latérale 2
// firmware K5EXT2 : ton joué sur le haut-parleur du poste, sans émettre (0x060B PLAY_TONE)
static bool k5ExtA(uint16_t id) { for (int i = 0; i < k5ExtNb && i < 16; i++) if (k5ExtCmds[i] == id) return true; return false; }
static int k5Ton(uint16_t hz, uint16_t ms, uint8_t nb, uint16_t silence) {
  uint8_t p[7] = {(uint8_t)hz, (uint8_t)(hz >> 8), (uint8_t)ms, (uint8_t)(ms >> 8), nb, (uint8_t)silence, (uint8_t)(silence >> 8)};
  return k5Ext(0x060B, p, 7);
}
// firmware K5EXT3 : réception BLU (USB) ; 0 = normal (FM ou AM selon le canal), 1 = BLU
static int k5Modul(uint8_t m) { return k5Ext(0x060D, &m, 1); }
// firmware K5EXT6 : gain de réception (0 normal, 1 max, 2 environ -10 dB, 3 environ -20 dB) et AGC
// (0 automatique, 1 tardif, 2 précoce, 3 arrêt : gain fixe)
static int k5GainEnvoyer(uint8_t g, uint8_t a) { uint8_t p[2] = {g, a}; return k5Ext(0x0611, p, 2); }
static int k5Touches(const char *s, bool longues) {
  uint8_t p[2 + 15]; int n = 0;
  for (; *s && n < 15; s++) {
    char c = *s; int k;
    if (c >= '0' && c <= '9') k = c - '0';
    else if (c == 'M') k = 10; else if (c == 'U') k = 11; else if (c == 'D') k = 12; else if (c == 'E') k = 13;
    else if (c == '*') k = 14; else if (c == 'F') k = 15; else if (c == 'a') k = 23; else if (c == 'b') k = 22;
    else return K5X_PARAM;
    p[2 + n++] = k;
  }
  if (!n) return K5X_PARAM;
  p[0] = longues ? 1 : 0; p[1] = n;
  return k5Ext(0x0607, p, 2 + n);
}

// ouverture de session (0x0514) : une seule fois. Le poste garde l'horodatage de la session jusqu'à
// son redémarrage ; elle n'est refaite qu'après 0x05DD ou si une lecture / écriture reste sans
// réponse (poste éteint et rallumé entre-temps). Chaque nouvelle session détecte les commandes
// étendues (firmware remplacé entre-temps).
static bool k5SessionOk = false;
static bool k5Session() {
  if (k5SessionOk) return true;
  if (!k5Hello()) return false;
  k5SessionOk = true;
  k5ExtSonde();
  return true;
}
static void k5Reprise(int t) {                          // 1er essai sans réponse : session peut-être perdue
  if (t == 1 && k5SessionOk) { k5SessionOk = false; logf("Quansheng : pas de réponse, session rouverte.\n"); k5Session(); }
}

static bool k5Read(uint16_t addr, uint8_t *d, int len) {           // len <= 0x80
  uint8_t p[12] = {0x1B, 0x05, 0x08, 0x00, (uint8_t)addr, (uint8_t)(addr >> 8), (uint8_t)len, 0,
                   K5_TS[0], K5_TS[1], K5_TS[2], K5_TS[3]};
  for (int t = 1; t <= 3; t++) {
    k5Send(p, 12);
    int n = k5Recv(600);
    if (n >= 8 + len && k5Rx[0] == 0x1C && k5Rx[1] == 0x05 && (k5Rx[4] | (k5Rx[5] << 8)) == addr) {
      memcpy(d, k5Rx + 8, len);
      return true;
    }
    if (radioCancel) break;
    k5Reprise(t);
  }
  k5SessionOk = false;
  return fail("Quansheng : lecture impossible en 0x%04X", addr);
}

static bool k5Write(uint16_t addr, const uint8_t *d, int len) {    // len <= 0x80
  uint8_t p[12 + 0x80];
  p[0] = 0x1D; p[1] = 0x05; p[2] = len + 8; p[3] = 0;
  p[4] = addr; p[5] = addr >> 8; p[6] = len; p[7] = 1;
  memcpy(p + 8, K5_TS, 4);
  memcpy(p + 12, d, len);
  for (int t = 1; t <= 3; t++) {
    k5Send(p, 12 + len);
    int n = k5Recv(600);
    if (n >= 6 && k5Rx[0] == 0x1E && k5Rx[1] == 0x05 && (k5Rx[4] | (k5Rx[5] << 8)) == addr) return true;
    if (radioCancel) break;
    k5Reprise(t);
  }
  k5SessionOk = false;
  return fail("Quansheng : écriture refusée en 0x%04X", addr);
}

// 0x0527 : niveau reçu, en fonctionnement normal (réponse 0x0528 : RSSI du BK4819 sur 9 bits,
// registre 0x67, au pas de 0,5 dB ; puis indicateurs de bruit et de parasites). dBm = RSSI / 2 - 160.
static volatile int16_t k5RssiDbm = -999;          // -999 : inconnu
static volatile uint32_t k5RssiMs = 0;             // instant de la dernière mesure valable
static volatile uint8_t k5Bruit = 127;              // indicateur de bruit du BK4819 (0 à 127) : bas avec une porteuse FM
static const int K5_BRUIT_PORTEUSE = 50;           // en dessous : vrai signal ; au-dessus : bruit ou brouillage
static volatile uint32_t k5RepMs = 0;              // instant de la dernière réponse (valable ou non)
static bool k5Rssi() {
  uint8_t p[4] = {0x27, 0x05, 0x00, 0x00};
  k5Send(p, 4);
  int n = k5Recv(150);
  if (n >= 8 && k5Rx[0] == 0x28 && k5Rx[1] == 0x05) {
    int r = (k5Rx[4] | (k5Rx[5] << 8)) & 0x1FF;
    // récepteur en veille (économiseur de batterie : RSSI 0, bruit 127, parasites 255) ou pas
    // encore stabilisé à son réveil (parasites 255) : mesure sans valeur, ignorée
    // en BLU (0x060D, récepteur toujours en marche) les indicateurs de bruit et de parasites, faits pour
    // la FM, restent au maximum : seul le RSSI compte (sinon toutes les mesures étaient rejetées et le
    // S-mètre restait figé sur la dernière valeur)
    bool valable = r > 0 && n > 7 && (k5UsbEnv || (k5Rx[7] != 0xFF && k5Rx[6] != 0x7F));
    k5RepMs = millis();
    if (valable) { k5RssiDbm = r / 2 - 160; k5Bruit = k5Rx[6]; k5RssiMs = millis(); }
    static int nDiag = 0; static uint32_t tDiag = 0;          // diagnostic : 40 mesures dans le journal, une toutes les 2 s
    if (nDiag < 40 && millis() - tDiag > 2000) {
      tDiag = millis(); nDiag++;
      char l[80]; int k = 0;
      for (int i = 0; i < n && i < 12 && k < 70; i++) k += snprintf(l + k, sizeof(l) - k, "%02X ", k5Rx[i]);
      logf("S-m\xC3\xA8tre %d/40 : %s-> RSSI %d, %d dBm, bruit %d, parasites %d%s\n", nDiag, l, r, r / 2 - 160, n > 6 ? k5Rx[6] : -1, n > 7 ? k5Rx[7] : -1, !valable ? " : ignor\xC3\xA9" "e (veille)" : k5Rx[6] >= K5_BRUIT_PORTEUSE ? " : pas de porteuse (bruit ou brouillage)" : " : porteuse");
    }
    k5RssiMs = millis();
    return true;
  }
  static int nBad = 0;                                         // réponse inattendue : la montrer (5 fois au plus)
  if (nBad < 5) {
    nBad++;
    char l[80]; int k = 0;
    for (int i = 0; i < n && i < 12 && k < 70; i++) k += snprintf(l + k, sizeof(l) - k, "%02X ", k5Rx[i]);
    logf("S-m\xC3\xA8tre : r\xC3\xA9ponse inattendue (%d octets) : %s\n", n, n > 0 ? l : "rien");
  }
  return false;
}

// 0x0529 : état de la batterie (réponse 0x052A : tension en 10 mV, puis courant de charge)
static volatile int k5BatCv = -1;                   // tension en centièmes de volt (-1 : inconnue)
static volatile bool k5BatNouv = false;
static bool k5Batterie() {
  uint8_t p[4] = {0x29, 0x05, 0x00, 0x00};
  k5Send(p, 4);
  int n = k5Recv(200);
  static int nDiag = 0;                                 // diagnostic : les 6 premières réponses au journal
  if (nDiag < 6) {
    nDiag++;
    char l[80]; int k = 0;
    for (int i = 0; i < n && i < 12 && k < 70; i++) k += snprintf(l + k, sizeof(l) - k, "%02X ", k5Rx[i]);
    logf("Batterie %d/6 : %s\n", nDiag, n > 0 ? l : "pas de r\xC3\xA9ponse");
  }
  if (n >= 6 && k5Rx[0] == 0x2A && k5Rx[1] == 0x05) {
    int v = k5Rx[4] | (k5Rx[5] << 8);
    if (v < 400 || v > 1000) return false;              // hors plage (5 à 10 V attendus) : ignorée
    if (k5BatCv < 0) logf("Quansheng : batterie %d,%02d V\n", v / 100, v % 100);
    k5BatCv = v; k5BatNouv = true;
    return true;
  }
  return false;
}
// pourcentage approché d'une batterie Li-ion 2 éléments (7,4 V), à vide
static int k5BatPct(int cv) {
  static const int T[][2] = {{840, 100}, {810, 85}, {790, 70}, {770, 55}, {750, 40}, {730, 25}, {710, 12}, {690, 5}, {660, 0}};
  if (cv >= T[0][0]) return 100;
  for (int i = 1; i < 9; i++)
    if (cv >= T[i][0]) return T[i][1] + (cv - T[i][0]) * (T[i - 1][1] - T[i][1]) / (T[i - 1][0] - T[i][0]);
  return 0;
}

static void k5Reboot() {
  uint8_t p[4] = {0xDD, 0x05, 0x00, 0x00};
  k5SessionOk = false;                                  // le poste redémarre : nouvelle session ensuite
  k5Send(p, 4);
}

static bool k5ReadArea(uint16_t base, int size, uint8_t *d, bool progress = false) {
  for (int o = 0; o < size; o += 0x80) {
    int l = min(0x80, size - o);
    if (!k5Read(base + o, d + o, l)) return false;
    if (progress) phaseFrac((float)(o + l) / size);
  }
  return true;
}

// écrit les lignes de 16 octets modifiées puis les relit : renvoie le nombre de lignes écrites, -1 si échec
static int k5WriteChanges(uint16_t base, const uint8_t *old, const uint8_t *nw, int size) {
  int n = 0;
  for (int o = 0; o < size; o += 16) {
    int l = min(16, size - o);
    if (!memcmp(old + o, nw + o, l)) continue;
    uint8_t chk[16];
    if (!k5Write(base + o, nw + o, l) || !k5Read(base + o, chk, l)) return -1;
    if (memcmp(chk, nw + o, l)) { fail("Quansheng : vérification fausse en 0x%04X", base + o); return -1; }
    n++;
  }
  return n;
}

// ---------------------------------------------------------------- codage des réglages
// tons : type 0 aucun, 1 CTCSS (code = rang dans la liste des 50), 2 DCS, 3 DCS inversé.
// Un DCS lu est représenté par la valeur 1 (« DCS ») et conservé tel quel à l'écriture.
static uint16_t k5Tone(uint8_t type, uint8_t code) {
  if (type == 1 && code < 50) return CTCSS[code];
  if (type == 2 || type == 3) return 1;
  return 0;
}
static void k5SetTone(uint16_t v, uint8_t &type, uint8_t &code) {
  if (v == 0 || v == 0xFFFF) { type = 0; code = 0; return; }
  if (v >= 0x258) {
    int i = 0;
    while (i < 49 && CTCSS[i] < v) i++;
    type = 1; code = i;
    return;
  }
  if (type != 2 && type != 3) { type = 0; code = 0; }   // DCS conservé, sinon aucun
}

static bool k5RecValid(const uint8_t *r) { uint32_t f = get32(r); return f != 0xFFFFFFFF && f != 0; }

static Vfo k5DecodeVfo(const uint8_t *r) {
  Vfo v;
  memcpy(v.raw, r, 16); v.haveRaw = true;
  if (!k5RecValid(r)) return v;
  v.f = get32(r);
  v.ok = inBand(v.f);
  uint8_t sh = r[11] & 0x0F;
  v.sftd = sh <= 2 ? sh : 0;
  if (v.sftd) v.off = (get32(r + 4) + 50) / 100;              // 10 Hz -> kHz
  v.rx = k5Tone(r[10] & 0x0F, r[8]);
  v.tx = k5Tone(r[10] >> 4, r[9]);
  v.narrow = r[12] & 0x02;
  v.low = ((r[12] >> 2) & 3) == 0;
  return v;
}

// fréquence, décalage, tons, largeur, puissance ; le reste (pas, modulation, DTMF…) est conservé
static void k5Build(const uint8_t *old, uint32_t rx, uint32_t tx, uint16_t rxt, uint16_t txt,
                    bool narrow, bool low, uint8_t *r) {
  bool valid = k5RecValid(old);
  if (valid) memcpy(r, old, 16);
  else { memset(r, 0, 16); r[14] = 4; }                         // pas 12,5 kHz
  put32(r, rx);
  put32(r + 4, tx > rx ? tx - rx : rx - tx);
  r[11] = (r[11] & 0xF0) | (tx == rx ? 0 : tx > rx ? 1 : 2);
  uint8_t rt = valid ? r[10] & 0x0F : 0, tt = valid ? r[10] >> 4 : 0, rc = valid ? r[8] : 0, tc = valid ? r[9] : 0;
  k5SetTone(rxt, rt, rc);
  k5SetTone(txt, tt, tc);
  r[8] = rc; r[9] = tc; r[10] = (tt << 4) | rt;
  r[12] = (r[12] & 0xF0) | (narrow ? 0x02 : 0) | (low ? 0 : 0x08);   // puissance 0 basse, 2 haute ; pas d'inversion
}
static void k5BuildVfo(const uint8_t *old, const Vfo &v, uint8_t *r, uint32_t txExact = 0) {
  k5Build(old, v.f, txExact ? txExact : txFreq(v), v.rx, v.tx, v.narrow, v.low, r);
}

static bool k5DecodeChannel(const uint8_t *r, uint8_t attr, const uint8_t *nm, Mem &m) {
  m = Mem();
  if ((attr & 7) > 6 || !k5RecValid(r)) return false;
  m.used = true;
  m.rx = get32(r);
  uint32_t o = get32(r + 4);
  uint8_t sh = r[11] & 0x0F;
  m.tx = sh == 1 ? m.rx + o : sh == 2 ? m.rx - o : m.rx;
  m.rxtone = k5Tone(r[10] & 0x0F, r[8]);
  m.txtone = k5Tone(r[10] >> 4, r[9]);
  m.narrow = r[12] & 0x02;
  m.low = ((r[12] >> 2) & 3) == 0;
  m.scan = attr & 0x80;
  int k = 0;
  for (int i = 0; i < K5_NAME_LEN; i++) {
    uint8_t c = nm[i];
    if (c == 0 || c == 0xFF) break;
    m.nom[k++] = (c >= 32 && c < 127) ? c : ' ';
  }
  m.nom[k] = 0;
  while (k > 0 && m.nom[k - 1] == ' ') m.nom[--k] = 0;
  return true;
}

// canal : 16 octets, attribut, nom ; un canal libre est effacé (0xFF)
static void k5EncodeChannel(const Mem &m, const uint8_t *old, uint8_t oldAttr, uint8_t *r, uint8_t &attr, uint8_t *nm) {
  if (!m.used) { memset(r, 0xFF, 16); memset(nm, 0xFF, 16); attr = 0xFF; return; }
  bool valid = (oldAttr & 7) <= 6 && k5RecValid(old);
  static const uint8_t VIDE[16] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  k5Build(valid ? old : VIDE, m.rx, m.txNone ? m.rx : m.tx, m.rxtone, m.txtone, m.narrow, m.low, r);
  attr = (m.scan ? 0x80 : 0) | (valid ? (oldAttr & 0x70) : 0) | k5Band(m.rx);
  memset(nm, 0, 16);
  int n = strlen(m.nom);
  for (int i = 0; i < K5_NAME_LEN && i < n; i++) {
    char c = m.nom[i];
    if (c >= 'a' && c <= 'z') c -= 32;
    nm[i] = c;
  }
}
