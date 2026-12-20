// aprs.h – APRS sur 144,800 MHz (ou 432,500 MHz) : réception (AFSK 1200 bauds, AX.25) et balise de position
//
// Réception : les échantillons de GPIO6 (9600 par seconde, tâche audio de audio.h) passent par
//   un filtre passe-bande 1200-2200 Hz, puis un démodulateur à retard (produit du signal par
//   lui-même retardé d'un demi-bit : négatif à 1200 Hz, positif à 2200 Hz), un passe-bas, une
//   boucle de phase numérique (8 échantillons par bit), le décodage NRZI et HDLC (fanions 0x7E,
//   bits de bourrage). Une trame n'est gardée que si son CRC (FCS AX.25) est juste.
// Émission : la trame est modulée en AFSK à phase continue (1200 / 2200 Hz) par le périphérique
//   I2S en mode PDM sur GPIO11 : flux sigma-delta à 48 000 échantillons par seconde envoyé par
//   DMA, sans interruption ni calcul en temps réel ; le filtre RC de l'interface rend le signal
//   analogique. Fanions de préambule pendant 350 ms (montée de l'émetteur), puis la trame.
#pragma once
#include "deps.h"
void setStatus(const String &s, uint16_t c);           // Quansheng_ESP32.ino                                    // contours des départements (page Départements)
#include <driver/i2s_pdm.h>
#include <math.h>
#include <new>

// ================================================================ réception
// struct Biquad : dans audio.h (mesure du niveau)
static volatile uint32_t aprsFlagMs = 0;              // dernier fanion entendu (canal occupé)
static volatile uint32_t aprsNbOk = 0, aprsNbCrc = 0;

// trames reçues, de la tâche audio vers la boucle principale (8 places, en PSRAM)
struct AprsTrame { uint16_t n; uint8_t d[340]; };
static AprsTrame *aprsRing = nullptr;
static volatile uint8_t aprsHead = 0, aprsTail = 0;

static uint16_t crcX25(const uint8_t *d, int n) {
  uint16_t c = 0xFFFF;
  for (int i = 0; i < n; i++) { c ^= d[i]; for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0x8408 : c >> 1; }
  return c ^ 0xFFFF;
}

// Deux démodulateurs tournent en parallèle sur les mêmes échantillons, chacun avec sa boucle de
// phase et son décodeur HDLC ; une trame décodée par les deux n'est gardée qu'une fois.
//  - « retard » : produit du signal par lui-même retardé d'un demi-bit (négatif à 1200 Hz,
//    positif à 2200 Hz), puis passe-bas ; très bon quand le 2200 Hz est fort
//  - « corrélateurs » : énergie à 1200 et à 2200 Hz sur la durée d'un bit, chacune avec son propre
//    contrôle de gain ; très bon quand le 2200 Hz est affaibli (désaccentuation du récepteur)
static uint16_t dmDerCrc = 0; static uint32_t dmDerMs = 0;   // anti-doublon

struct Hdlc {
  uint8_t shift = 0, cur = 0; int bits = 0, ones = 0, n = 0; bool in = false;
  uint8_t buf[340];
  uint8_t sampled = 0, actual = 0; int phase = 0;
  uint32_t nBits = 0, bitFanion = 0; int suite = 0;    // fanions consécutifs (préambule)
  bool plausible() {                                   // adresses AX.25 lisibles : vraie trame abîmée
    for (int i = 0; i < 14; i++) {
      if (i == 6 || i == 13) continue;
      if (buf[i] & 1) return false;
      char c = buf[i] >> 1;
      if (!(c == ' ' || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return false;
    }
    return true;
  }
  void fin() {
    if (n < 18) return;                                // adresses (14) + contrôle + PID + FCS au minimum
    uint16_t fcs = buf[n - 2] | (buf[n - 1] << 8);
    if (crcX25(buf, n - 2) != fcs) {                   // le souffle (squelch ouvert) forme aussi des
      if (plausible()) aprsNbCrc = aprsNbCrc + 1;      // « trames » au hasard : non comptées
      return;
    }
    uint32_t now = millis();
    if (fcs == dmDerCrc && now - dmDerMs < 1500) return;   // déjà reçue par l'autre démodulateur
    dmDerCrc = fcs; dmDerMs = now;
    aprsNbOk = aprsNbOk + 1;
    if (!aprsRing) return;
    uint8_t h = aprsHead, nh = (h + 1) & 7;
    if (nh == aprsTail) return;                        // file pleine : trame perdue
    aprsRing[h].n = n - 2;
    memcpy(aprsRing[h].d, buf, n - 2);
    __sync_synchronize();
    aprsHead = nh;
  }
  inline void bitRecu(uint8_t b) {
    shift = (shift >> 1) | (b << 7);
    nBits++;
    if (shift == 0x7E) {                               // fanion : fin de trame et début de la suivante
      if (in) fin();
      in = true; n = 0; bits = 0; ones = 0;
      // canal occupé : au moins 3 fanions à la suite (préambule d'une vraie émission) ; un fanion
      // isolé apparaît au hasard dans le souffle
      suite = nBits - bitFanion == 8 ? suite + 1 : 1;
      bitFanion = nBits;
      if (suite >= 3) aprsFlagMs = millis();
      return;
    }
    if (b) { if (++ones >= 7) { in = false; return; } }   // 7 « 1 » : abandon
    else { if (ones == 5) { ones = 0; return; } ones = 0; } // 0 de bourrage
    if (!in) return;
    cur = (cur >> 1) | (b << 7);
    if (++bits == 8) { bits = 0; if (n < (int)sizeof(buf)) buf[n++] = cur; else in = false; }
  }
  inline void echantillon(bool haut) {               // boucle de phase : 8 échantillons par bit
    sampled = (sampled << 1) | (haut ? 1 : 0);
    if ((sampled ^ (sampled >> 1)) & 1) { if (phase < 32) phase += 3; else phase -= 3; }   // recalage
    phase += 8;
    if (phase >= 64) {                                 // milieu du bit : vote sur 3 échantillons
      phase -= 64;
      actual <<= 1;
      uint8_t t = sampled & 7;
      if (t == 7 || t == 6 || t == 5 || t == 3) actual |= 1;
      bitRecu(((actual ^ (actual >> 1)) & 1) ? 0 : 1);   // NRZI : pas de changement = 1
    }
  }
};
static Hdlc *dmH = nullptr;                            // deux décodeurs (PSRAM)

static Biquad dmBp, dmLp;
static bool dmInit = false;
static float dmDc = 2048, dmFifo[4] = {0};
static int dmIdx = 0;
static float dmMi[8], dmMq[8], dmSi[8], dmSq[8];
static float dmCm[8], dmSm[8], dmCs[48], dmSs[48];
static int dmW = 0, dmPm = 0, dmPs = 0;
static float dmPkM = 0, dmVaM = 0, dmPkS = 0, dmVaS = 0;
static inline float dmAgc(float in, float &pk, float &va) {   // gain automatique (attaque rapide, déclin lent)
  const float A = 0.70f, D = 0.0004f;
  pk = in >= pk ? in * A + pk * (1 - A) : in * D + pk * (1 - D);
  va = in <= va ? in * A + va * (1 - A) : in * D + va * (1 - D);
  return pk > va ? (in - 0.5f * (pk + va)) / (pk - va) : 0;
}

static void aprsDemodSample(int v) {
  if (!dmInit) {
    if (!dmH) {
      dmH = (Hdlc *)heap_caps_calloc(2, sizeof(Hdlc), MALLOC_CAP_SPIRAM);
      if (!dmH) return;
      new (&dmH[0]) Hdlc(); new (&dmH[1]) Hdlc();
    }
    dmBp.init(true, 1700, 1.0f, AU_RX_RATE); dmLp.init(false, 900, 0.707f, AU_RX_RATE); dmDc = v;
    for (int i = 0; i < 8; i++) { float a = 2 * (float)M_PI * 1200 * i / AU_RX_RATE; dmCm[i] = cosf(a); dmSm[i] = sinf(a); }
    for (int i = 0; i < 48; i++) { float a = 2 * (float)M_PI * 2200 * i / AU_RX_RATE; dmCs[i] = cosf(a); dmSs[i] = sinf(a); }   // 11 périodes
    dmInit = true;
  }
  float x = v - dmDc; dmDc += 0.0005f * (v - dmDc);   // composante continue (environ 0,8 Hz)
  x = dmBp.run(x);
  // démodulateur à retard (4 échantillons = un demi-bit)
  float d = x * dmFifo[dmIdx]; dmFifo[dmIdx] = x; dmIdx = (dmIdx + 1) & 3;
  dmH[0].echantillon(dmLp.run(d) > 0);
  // corrélateurs sur un bit (8 échantillons)
  dmMi[dmW] = x * dmCm[dmPm]; dmMq[dmW] = x * dmSm[dmPm]; dmSi[dmW] = x * dmCs[dmPs]; dmSq[dmW] = x * dmSs[dmPs];
  dmPm = (dmPm + 1) & 7; if (++dmPs == 48) dmPs = 0; dmW = (dmW + 1) & 7;
  float mi = 0, mq = 0, si = 0, sq = 0;
  for (int i = 0; i < 8; i++) { mi += dmMi[i]; mq += dmMq[i]; si += dmSi[i]; sq += dmSq[i]; }
  float am = sqrtf(mi * mi + mq * mq), as = sqrtf(si * si + sq * sq);
  dmH[1].echantillon(dmAgc(am, dmPkM, dmVaM) - dmAgc(as, dmPkS, dmVaS) > 0);
}

// ================================================================ stations entendues
struct AprsSta {
  char nom[12];
  float lat, lon; bool pos;
  char symT, symC;
  char com[48];
  char via[12];
  char chemin[48];                                   // relais qui ont répété la dernière trame, dans l'ordre
  int32_t altM; bool alt;                            // altitude transmise (m)
  int16_t solM; bool sol; uint8_t solEssais;         // altitude du sol (Open-Meteo), si pas transmise
  float solLat, solLon;                              // position pour laquelle solM a été obtenue
  char dep[4]; uint8_t depEtat, depEssais;           // département (geo.api.gouv.fr) ; état 0 à chercher, 1 connu, 2 aucun
  float depLat, depLon;                              // position pour laquelle dep a été obtenu
  time_t quand; uint32_t ms;
  uint16_t n;
};
static const int APRS_NSTA = 60;
static AprsSta *aprsSta = nullptr;
static int aprsNb = 0;
static volatile uint32_t aprsSeq = 0;                  // nouvelle station ou mise à jour (redessin)
static char aprsDerniere[160] = "";                    // dernière trame, en texte
static bool aprsRxVoulu = true;                        // réglage : réception en tâche de fond
static int aprsBalMin = 0;                             // réglage : balise toutes les n minutes (0 = arrêt)
static uint32_t aprsProchaine = 0;                     // millis() de la prochaine balise automatique
static uint8_t aprsTxPhase = 0;                        // 0 repos, 1 attente canal libre, 2 émission
static uint32_t aprsTxT = 0;
static bool aprsTxDemande = false;
struct ChPt { float la, lo; char nom[12]; bool connu; };   // point du chemin d'une trame
static char aprsSel[12] = "";                          // station choisie (chemin sur la carte)
static char aprsSel2[12] = "";                         // 2e station (ligne entre les deux)
static int aprsHaut = 0;                               // défilement de la liste
// réglages de la balise (page Réglage)
static int aprsSsid = 10;                              // SSID (10 : station fixe)
static int aprsChemin = 1;                             // 0 aucun, 1 WIDE2-1, 2 WIDE1-1, 3 WIDE1-1,WIDE2-1
static const char *APRS_CHEMINS[4] = {"aucun", "WIDE2-1", "WIDE1-1", "WIDE1-1,WIDE2-1"};
static int aprsPreMs = 350;                            // préambule (fanions) : montée de l'émetteur
static int aprsSymIdx = 0;                             // symbole de la balise
struct AprsSym { char t, c; const char *nom; };
static const AprsSym APRS_SYMS[] = {{'/', '-', "Maison"}, {'/', '>', "Voiture"}, {'/', '[', "Piéton"}, {'/', 'y', "Antenne Yagi"},
                                    {'/', 'R', "Camping-car"}, {'/', 'b', "Vélo"}, {'/', 'Y', "Voilier"}, {'/', 'k', "Camion"}};
static const int APRS_NSYMS = sizeof(APRS_SYMS) / sizeof(APRS_SYMS[0]);
static int aprsAltStation = -1;                        // altitude envoyée (m), -1 : aucune
static char aprsMsg[68] = "";                          // message saisi (page APRS) : commentaire de la balise, ou message
static char aprsDest[10] = "";                         // destinataire : vide = commentaire de la balise, sinon message APRS
static bool aprsTxMsg = false, aprsTxMsgDemande = false;                         // émission en cours : message adressé (sinon balise)
static int aprsMsgNo = 0;                              // numéro des messages envoyés {n}
static char aprsRecuDe[10] = "", aprsRecuTxt[68] = "";  // dernier message reçu pour moi
static void aprsMoi(char *o, int n) {                  // « F4GSC-10 » (indicatif sans suffixe, SSID)
  int k = 0; for (const char *c = gCall; *c && *c != '-' && *c != '/' && k < 9 && k < n - 4; c++) o[k++] = toupper(*c);
  o[k] = 0; if (aprsSsid) snprintf(o + k, n - k, "-%d", aprsSsid);
}
static bool aprsFreqAppliquer = false;
static bool aprsBas = false;                           // puissance en mode APRS : basse (L) ou haute (H)
static char aprsDernier[10] = "";                     // indicatif de la dernière station reçue                 // VHF / UHF choisi : poste à régler dès qu'il est libre
static uint32_t aprsFreq = 14480000;                   // fréquence APRS (10 Hz) : 144,800 (VHF) ou 432,500 MHz (UHF)
static bool aprsMode = false;                          // poste mis sur 144,800 MHz par le programme
static Vfo aprsSauve;                                  // réglage d'avant le mode APRS

static void aprsInit() {
  if (!aprsRing) aprsRing = (AprsTrame *)heap_caps_calloc(8, sizeof(AprsTrame), MALLOC_CAP_SPIRAM);
  if (!aprsSta) aprsSta = (AprsSta *)heap_caps_calloc(APRS_NSTA, sizeof(AprsSta), MALLOC_CAP_SPIRAM);
}

static void ax25Adr(const uint8_t *a, char *out) {    // « F4GSC-10 »
  int k = 0;
  for (int i = 0; i < 6; i++) { char c = a[i] >> 1; if (c != ' ') out[k++] = c; }
  int ssid = (a[6] >> 1) & 15;
  if (ssid) k += sprintf(out + k, "-%d", ssid);
  out[k] = 0;
}

static float base91(const char *p, int n) {
  float v = 0;
  for (int i = 0; i < n; i++) { int c = (uint8_t)p[i] - 33; if (c < 0 || c > 90) return -1; v = v * 91 + c; }
  return v;
}

// position non compressée « 4610.92N/00132.58W- » ; les espaces (position imprécise) valent 0
static bool aprsPosTexte(const char *p, int n, float &lat, float &lon, char &st, char &sc) {
  if (n < 19) return false;
  char b[20]; memcpy(b, p, 19); b[19] = 0;
  for (int i = 0; i < 19; i++) if (b[i] == ' ') b[i] = '0';
  if (!isdigit(b[0]) || b[4] != '.' || (b[7] != 'N' && b[7] != 'S') || b[14] != '.' || (b[17] != 'E' && b[17] != 'W')) return false;
  lat = (b[0] - '0') * 10 + (b[1] - '0') + atof(b + 2) / 60;
  lon = (b[9] - '0') * 100 + (b[10] - '0') * 10 + (b[11] - '0') + atof(b + 12) / 60;
  if (b[7] == 'S') lat = -lat;
  if (b[17] == 'W') lon = -lon;
  st = p[8]; sc = p[18];
  return fabsf(lat) <= 90 && fabsf(lon) <= 180;
}
// position compressée : table, 4 car. latitude, 4 car. longitude (base 91), symbole
static int32_t aprsAltComp = INT32_MIN;               // altitude d'une position compressée (m)
static bool aprsPosComp(const char *p, int n, float &lat, float &lon, char &st, char &sc) {
  if (n < 13) return false;
  float a = base91(p + 1, 4), o = base91(p + 5, 4);
  if (a < 0 || o < 0) return false;
  lat = 90 - a / 380926.0f; lon = -180 + o / 190463.0f;
  st = p[0]; sc = p[9];
  if (p[10] != ' ' && ((((uint8_t)p[12] - 33) >> 3) & 3) == 2) {   // octets cs : altitude (source GGA)
    int cs = ((uint8_t)p[10] - 33) * 91 + ((uint8_t)p[11] - 33);
    aprsAltComp = (int32_t)lroundf(powf(1.002f, cs) * 0.3048f);
  }
  return fabsf(lat) <= 90 && fabsf(lon) <= 180;
}
// Mic-E : latitude dans l'adresse de destination, longitude dans les 3 premiers octets
static bool aprsMicE(const char *dest, const char *p, int n, float &lat, float &lon, char &st, char &sc) {
  if (n < 8 || strlen(dest) < 6) return false;      // 3 octets de longitude, 3 de vitesse/cap, symbole, table
  int dg[6];
  for (int i = 0; i < 6; i++) {
    char c = dest[i];
    if (c >= '0' && c <= '9') dg[i] = c - '0';
    else if (c >= 'A' && c <= 'J') dg[i] = c - 'A';
    else if (c >= 'P' && c <= 'Y') dg[i] = c - 'P';
    else if (c == 'K' || c == 'L' || c == 'Z') dg[i] = 0;
    else return false;
  }
  lat = dg[0] * 10 + dg[1] + (dg[2] * 10 + dg[3] + (dg[4] * 10 + dg[5]) / 100.0f) / 60;
  if (dest[3] < 'P') lat = -lat;                     // nord : P à Z en 4e position
  int d = (uint8_t)p[0] - 28;
  if (dest[4] >= 'P') d += 100;
  if (d >= 180 && d <= 189) d -= 80; else if (d >= 190 && d <= 199) d -= 190;
  int m = (uint8_t)p[1] - 28; if (m >= 60) m -= 60;
  int h = (uint8_t)p[2] - 28;
  lon = d + (m + h / 100.0f) / 60;
  if (dest[5] >= 'P') lon = -lon;                    // ouest : P à Z en 6e position
  sc = p[6]; st = p[7];
  return fabsf(lat) <= 90 && fabsf(lon) <= 180;
}

static void aprsNettoie(char *dst, const char *src, int n, int max) {   // commentaire imprimable
  int k = 0;
  for (int i = 0; i < n && k < max - 1; i++) { char c = src[i]; if (c >= 32 && c < 127) dst[k++] = c; }
  while (k > 0 && dst[k - 1] == ' ') k--;
  dst[k] = 0;
  char *s = dst; while (*s == ' ') s++;
  if (s != dst) memmove(dst, s, strlen(s) + 1);
}

// altitude dans le commentaire : « /A=001234 » (pieds) ou Mic-E « xyz} » (base 91, m − 10 000) ;
// le jeton est retiré du commentaire
static bool aprsAltitude(char *com, int32_t &m, bool micE) {
  char *a = strstr(com, "/A=");
  if (a && strlen(a) >= 9) {
    bool ok = true; for (int i = 3; i < 9; i++) if (!isdigit((uint8_t)a[i]) && !(i == 3 && a[i] == '-')) ok = false;
    if (ok) { m = (int32_t)lroundf(atol(a + 3) * 0.3048f); memmove(a, a + 9, strlen(a + 9) + 1); return true; }
  }
  if (micE) {
    char *b = strchr(com, '}');
    if (b && b - com >= 3) {
      float v = base91(b - 3, 3);
      if (v >= 0) { m = (int32_t)v - 10000; memmove(b - 3, b + 1, strlen(b + 1) + 1); return true; }
    }
  }
  return false;
}

static void aprsTraite(const uint8_t *d, int n) {
  if (n < 16) return;
  char dest[12], src[12], dg[12], chemin[80] = "", via[12] = "", utilises[48] = "";
  ax25Adr(d, dest); ax25Adr(d + 7, src);
  int i = 14; bool fin = d[13] & 1;
  while (!fin && i + 7 <= n) {
    ax25Adr(d + i, dg);
    bool repete = d[i + 6] & 0x80;
    if (strlen(chemin) + strlen(dg) + 3 < sizeof(chemin)) { strcat(chemin, ","); strcat(chemin, dg); if (repete) strcat(chemin, "*"); }
    if (repete) strncpy(via, dg, sizeof(via) - 1);
    // relais réellement passés : indicatifs marqués « répété » (pas les alias WIDEn-N, RELAY…)
    if (repete && strcmp(dg, src) && strncmp(dg, "WIDE", 4) && strncmp(dg, "RELAY", 5) && strncmp(dg, "TRACE", 5) && strlen(utilises) + strlen(dg) + 2 < sizeof(utilises)) {
      if (utilises[0]) strcat(utilises, ",");
      strcat(utilises, dg);
    }
    fin = d[i + 6] & 1; i += 7;
  }
  if (i + 2 > n || d[i] != 0x03 || d[i + 1] != 0xF0) return;   // trame UI, sans couche 3
  const char *info = (const char *)d + i + 2; int il = n - i - 2;
  if (il < 1) return;
  { char t[100]; aprsNettoie(t, info, il, sizeof(t));
    snprintf(aprsDerniere, sizeof(aprsDerniere), "%s>%s%s:%s", src, dest, chemin, t);
    logf("APRS : %s\n", aprsDerniere); }

  char nom[12]; strncpy(nom, src, sizeof(nom)); nom[11] = 0;
  float lat = 0, lon = 0; char st = '/', sc = ' '; bool pos = false;
  aprsAltComp = INT32_MIN;
  bool micE = info[0] == '`' || info[0] == '\'' || info[0] == 0x1C || info[0] == 0x1D;
  const char *com = ""; int cl = 0;
  char t0 = info[0];
  if (t0 == '!' || t0 == '=' || t0 == '/' || t0 == '@') {
    const char *p = info + ((t0 == '/' || t0 == '@') ? 8 : 1);
    int pl = il - (p - info);
    if (pl > 0 && isdigit((uint8_t)p[0])) { pos = aprsPosTexte(p, pl, lat, lon, st, sc); com = p + 19; cl = pl - 19; }
    else if (pl > 0) { pos = aprsPosComp(p, pl, lat, lon, st, sc); com = p + 13; cl = pl - 13; }
  } else if (t0 == ';' && il >= 31) {                // objet : nom de 9 caractères
    aprsNettoie(nom, info + 1, 9, sizeof(nom));
    const char *p = info + 18; int pl = il - 18;
    if (isdigit((uint8_t)p[0])) { pos = aprsPosTexte(p, pl, lat, lon, st, sc); com = p + 19; cl = pl - 19; }
    else { pos = aprsPosComp(p, pl, lat, lon, st, sc); com = p + 13; cl = pl - 13; }
  } else if (t0 == '`' || t0 == '\'' || t0 == 0x1C || t0 == 0x1D) {
    pos = aprsMicE(dest, info + 1, il - 1, lat, lon, st, sc); com = info + 9; cl = il - 9;
  } else if (t0 == '>') { com = info + 1; cl = il - 1; }   // état
  else if (t0 == ':') {                                    // message : « :DEST     :texte{n} »
    com = info; cl = il;
    if (il >= 11 && info[10] == ':') {
      char dst[10]; int k = 0; for (int j = 1; j < 10 && info[j] != ' '; j++) dst[k++] = toupper(info[j]); dst[k] = 0;
      char moi[16]; aprsMoi(moi, sizeof(moi));
      char base[12]; int b = 0; for (const char *c = gCall; *c && *c != '-' && *c != '/' && b < 9; c++) base[b++] = toupper(*c); base[b] = 0;
      if (!strcmp(dst, moi) || !strcmp(dst, base)) {
        char t[68]; aprsNettoie(t, info + 11, il - 11, sizeof(t));
        char *acc = strchr(t, '{'); if (acc) *acc = 0;   // numéro du message retiré
        if (!strncmp(t, "ack", 3) || !strncmp(t, "rej", 3)) logf("APRS : %s a %s votre message %s\n", src, t[0] == 'a' ? "accus\xC3\xA9 r\xC3\xA9" "ception de" : "refus\xC3\xA9", t + 3);
        else {
          strncpy(aprsRecuDe, src, 9); aprsRecuDe[9] = 0; strncpy(aprsRecuTxt, t, 67); aprsRecuTxt[67] = 0;
          logf("APRS : message de %s pour vous : %s\n", src, t);
          setStatus(String("MESSAGE APRS DE ") + src + " : " + t, C_VERT);
        }
      }
    }
  }
  else if (t0 == 'T') { com = "télémesure"; cl = strlen(com); }
  else { com = info; cl = il; }
  if (cl < 0) cl = 0;

  if (!aprsSta) return;
  int k = -1;
  for (int j = 0; j < aprsNb; j++) if (!strcmp(aprsSta[j].nom, nom)) { k = j; break; }
  if (k < 0) {
    if (aprsNb < APRS_NSTA) k = aprsNb++;
    else { k = 0; for (int j = 1; j < aprsNb; j++) if (aprsSta[j].ms < aprsSta[k].ms) k = j; }   // la plus ancienne
    memset(&aprsSta[k], 0, sizeof(AprsSta));
    strncpy(aprsSta[k].nom, nom, sizeof(aprsSta[k].nom) - 1);
  }
  AprsSta &s = aprsSta[k];
  if (pos) { s.lat = lat; s.lon = lon; s.pos = true; s.symT = st; s.symC = sc; }
  if (cl > 0) {
    char c2[100]; int k2 = 0;                          // copie brute du commentaire
    for (int i = 0; i < cl && k2 < (int)sizeof(c2) - 1; i++) c2[k2++] = com[i];
    c2[k2] = 0;
    int32_t m;
    if (aprsAltitude(c2, m, micE)) { s.altM = m; s.alt = true; }
    aprsNettoie(s.com, c2, strlen(c2), sizeof(s.com));
  }
  if (aprsAltComp != INT32_MIN) { s.altM = aprsAltComp; s.alt = true; }
  strncpy(s.via, via, sizeof(s.via) - 1); s.via[sizeof(s.via) - 1] = 0;
  strncpy(s.chemin, utilises, sizeof(s.chemin) - 1); s.chemin[sizeof(s.chemin) - 1] = 0;
  s.quand = time(nullptr); s.ms = millis(); s.n++;
  strncpy(aprsDernier, s.nom, 9); aprsDernier[9] = 0;     // dernière station reçue (surlignée)
  aprsSeq++;
}

// ---- altitude du sol aux positions des stations (et de la mienne) : Open-Meteo, modèle de
// terrain Copernicus 90 m, jusqu'à 20 positions par requête, dans la tâche réseau
static int16_t aprsSolMoi = 0; static bool aprsSolMoiOk = false; static float aprsSolMoiLat = 0, aprsSolMoiLon = 0;
static bool solABesoin(const AprsSta &s) {
  return s.pos && s.solEssais < 3 && (!s.sol || fabsf(s.lat - s.solLat) > 0.002f || fabsf(s.lon - s.solLon) > 0.003f);
}
static void solTravail() {
  if (!aprsSta) return;
  char noms[21][12]; float la[21], lo[21]; int n = 0;
  float hla, hlo; bool moi = locVersPos(gLoc, hla, hlo) && (!aprsSolMoiOk || fabsf(hla - aprsSolMoiLat) > 1e-4f || fabsf(hlo - aprsSolMoiLon) > 1e-4f);
  if (moi) { strcpy(noms[n], "\x01"); la[n] = hla; lo[n] = hlo; n++; }
  for (int i = 0; i < aprsNb && n < 21; i++) {
    AprsSta &s = aprsSta[i];
    if (!solABesoin(s)) continue;
    s.solEssais++;
    strncpy(noms[n], s.nom, 11); noms[n][11] = 0; la[n] = s.lat; lo[n] = s.lon; n++;
  }
  if (!n) return;
  String url = "http://api.open-meteo.com/v1/elevation?latitude=";
  for (int i = 0; i < n; i++) { url += (i ? "," : ""); url += String(la[i], 4); }
  url += "&longitude=";
  for (int i = 0; i < n; i++) { url += (i ? "," : ""); url += String(lo[i], 4); }
  String js; int c = httpGet(url.c_str(), js);
  int k = js.indexOf("\"elevation\"");
  if (c != 200 || k < 0) { logf("APRS : altitude du sol non reçue (%d)\n", c); return; }
  const char *p = js.c_str() + js.indexOf('[', k) + 1;
  for (int i = 0; i < n; i++) {
    char *fin; float v = strtof(p, &fin);
    if (fin == p) break;
    p = fin; while (*p == ',' || *p == ' ') p++;
    if (noms[i][0] == 1) { aprsSolMoi = (int16_t)lroundf(v); aprsSolMoiOk = true; aprsSolMoiLat = la[i]; aprsSolMoiLon = lo[i]; continue; }
    for (int j = 0; j < aprsNb; j++) if (!strcmp(aprsSta[j].nom, noms[i])) {
      aprsSta[j].solM = (int16_t)lroundf(v); aprsSta[j].sol = true; aprsSta[j].solLat = la[i]; aprsSta[j].solLon = lo[i];
      aprsSta[j].solEssais = 0;
    }
  }
  logf("APRS : altitude du sol reçue pour %d position(s)\n", n);
  aprsSeq++;
}
// ---- département français aux positions des stations : geo.api.gouv.fr (commune la plus proche du
// point, code du département). En mer ou hors de France : « — ». Mobiles : redemandé après 2 km.
// stations entendues par département (gardé en mémoire flash, effacé par la page Départements)
static uint16_t depCompte[DEP_NB] = {};                // indicatifs différents entendus par département
static const int DEP_NVUS = 600;
static uint32_t depVus[DEP_NVUS]; static int depNVus = 0;   // déjà comptés : empreinte (indicatif, département)
static int16_t *depVuX = nullptr, *depVuY = nullptr;   // dernière position de chacun (pas de 0,002°), INT16_MIN : inconnue
static char (*depVuNom)[10] = nullptr;
static int16_t *depVuD = nullptr;                      // département de chaque station comptée (-1 : inconnu)
static volatile uint32_t depListeVer = 0;              // change à chaque station comptée (liste des indicatifs)                 // indicatif (cartes) ; ces tableaux sont en PSRAM
static bool depPosInit() {
  if (depVuX) return true;
  depVuX = (int16_t *)ps_malloc(DEP_NVUS * 2); depVuY = (int16_t *)ps_malloc(DEP_NVUS * 2);
  depVuNom = (char (*)[10])ps_malloc(DEP_NVUS * 10); depVuD = (int16_t *)ps_malloc(DEP_NVUS * 2);
  if (!depVuX || !depVuY || !depVuNom || !depVuD) { free(depVuX); free(depVuY); free(depVuNom); free(depVuD); depVuX = depVuY = depVuD = nullptr; depVuNom = nullptr; return false; }
  for (int j = 0; j < DEP_NVUS; j++) { depVuX[j] = depVuY[j] = INT16_MIN; depVuNom[j][0] = 0; depVuD[j] = -1; }
  return true;
}
static volatile bool depPosSale = false;
static volatile bool depSale = false;
static int depFond = 0;
static int depTri = 0;                                 // liste de droite : 0 par nombre de stations, 1 par numéro                                // fond de la page Départements (0 Nuit, 1 Mer, 2 Blanc, 3 Gris)
static int depPageAvant = -1;                          // page à rétablir après une copie demandée par le web
static volatile uint8_t depCapEtat = 0;                // copie d'écran : 0 rien, 1 à prendre, 2 prise (à envoyer), 3 envoi
static int depEspagne(float la, float lo);
static bool depDans(int d, float la, float lo);
static void depReparer();
static int depIndex(const char *code) {
  for (int i = 0; i < DEP_NB; i++) if (!strcmp(DEPS[i].code, code)) return i;
  return -1;
}
// compte un indicatif dans un département, une seule fois (empreinte indicatif + département)
static void depCompter(const char *nom, const char *dep, float la = NAN, float lo = NAN) {
  int d = depIndex(dep); if (d < 0 || !depPosInit()) return;
  uint32_t h = 2166136261u; for (const char *q = nom; *q; q++) h = (h ^ (uint8_t)*q) * 16777619u;
  h = (h ^ (uint32_t)(d + 1)) * 16777619u; if (!h) h = 1;
  int16_t x = isnan(lo) ? INT16_MIN : (int16_t)lroundf((lo + 5.5f) / 0.002f), y = isnan(la) ? INT16_MIN : (int16_t)lroundf((la - 41.0f) / 0.002f);
  for (int j = 0; j < depNVus; j++) if (depVus[j] == h) {      // déjà compté : position mise à jour (mobiles)
    if (x != INT16_MIN && (x != depVuX[j] || y != depVuY[j])) { depVuX[j] = x; depVuY[j] = y; strncpy(depVuNom[j], nom, 9); depVuNom[j][9] = 0; depPosSale = true; }
    if (depVuD[j] != d) { depVuD[j] = d; depListeVer++; }
    return;
  }
  if (depNVus < DEP_NVUS) { depVus[depNVus] = h; depVuX[depNVus] = x; depVuY[depNVus] = y; depVuD[depNVus] = d; strncpy(depVuNom[depNVus], nom, 9); depVuNom[depNVus][9] = 0; depNVus++; depPosSale = true; }
  depListeVer++;
  if (depCompte[d] < 65535) depCompte[d]++;
  depSale = true;
}
// positions des stations comptées : fichier /depvus.bin (LittleFS), à côté du cumul gardé en préférences
static void depPosCharge() {
  if (!depPosInit()) return;
  File f = LittleFS.open("/depvus.bin", "r"); if (!f) return;
  uint32_t n = 0; f.read((uint8_t *)&n, 4);
  for (uint32_t j = 0; j < n && j < DEP_NVUS; j++) {
    uint32_t h; int16_t x, y; char nm[10];
    if (f.read((uint8_t *)&h, 4) != 4 || f.read((uint8_t *)&x, 2) != 2 || f.read((uint8_t *)&y, 2) != 2 || f.read((uint8_t *)nm, 10) != 10) break;
    nm[9] = 0;
    for (int k = 0; k < depNVus; k++) if (depVus[k] == h) { depVuX[k] = x; depVuY[k] = y; memcpy(depVuNom[k], nm, 10); break; }
  }
  f.close();
  for (int k = 0; k < depNVus; k++) {                  // département de chacune : retrouvé par l'empreinte
    depVuD[k] = -1;
    if (!depVuNom[k][0]) continue;
    uint32_t h0 = 2166136261u; for (const char *q = depVuNom[k]; *q; q++) h0 = (h0 ^ (uint8_t)*q) * 16777619u;
    for (int d = 0; d < DEP_NB; d++) { uint32_t h = (h0 ^ (uint32_t)(d + 1)) * 16777619u; if (!h) h = 1; if (h == depVus[k]) { depVuD[k] = d; break; } }
  }
  depListeVer++;
  depReparer();
}
// réparation (v8.97) : une station en France comptée par erreur dans une province espagnole voisine
// (contours de la frontière qui se chevauchent) est retirée ; elle sera recomptée dans son département
static void depReparer() {
  if (!depVuX) return;
  int retirees = 0;
  for (int j = 0; j < depNVus; j++) {
    if (depVuX[j] == INT16_MIN || !depVuNom[j][0]) continue;
    float la = 41 + depVuY[j] * 0.002f, lo = -5.5f + depVuX[j] * 0.002f;
    if (la < 41.2f || la > 51.2f || lo < -5.3f || lo > 9.7f) continue;       // hors de la zone France : rien à revoir
    for (int d = 0; d < DEP_NB; d++) {
      if (DEPS[d].code[0] != 'E') continue;
      uint32_t h = 2166136261u; for (const char *q = depVuNom[j]; *q; q++) h = (h ^ (uint8_t)*q) * 16777619u;
      h = (h ^ (uint32_t)(d + 1)) * 16777619u; if (!h) h = 1;
      if (h != depVus[j]) continue;
      bool aussiFrance = false;                        // le point est aussi dans un département français :
      for (int f = 0; f < DEP_NB && !aussiFrance; f++) if (DEPS[f].code[0] != 'E') aussiFrance = depDans(f, la, lo);
      if (aussiFrance && depCompte[d]) {               // zone de chevauchement de la frontière, compté à tort
        depCompte[d]--; retirees++;
        for (int k = j; k + 1 < depNVus; k++) { depVus[k] = depVus[k + 1]; depVuX[k] = depVuX[k + 1]; depVuY[k] = depVuY[k + 1]; depVuD[k] = depVuD[k + 1]; memcpy(depVuNom[k], depVuNom[k + 1], 10); }
        depNVus--; j--;
      }
      break;
    }
  }
  if (retirees) { depSale = depPosSale = true; logf("D\xC3\xA9partements : %d station(s) pr\xC3\xA8s de la fronti\xC3\xA8re recompt\xC3\xA9" "e(s)\n", retirees); }
}
static void depPosSauve() {
  if (!depVuX) return;
  File f = LittleFS.open("/depvus.bin", "w"); if (!f) return;
  uint32_t n = depNVus; f.write((uint8_t *)&n, 4);
  for (int j = 0; j < depNVus; j++) { f.write((uint8_t *)&depVus[j], 4); f.write((uint8_t *)&depVuX[j], 2); f.write((uint8_t *)&depVuY[j], 2); f.write((uint8_t *)depVuNom[j], 10); }
  f.close();
}
static bool depABesoin(const AprsSta &s) {
  if (!s.pos || s.depEssais >= 3) return false;
  if (s.depEtat == 0) return true;
  return fabsf(s.lat - s.depLat) > 0.018f || fabsf(s.lon - s.depLon) > 0.026f;
}
// province espagnole contenant le point (contours de deps.h, règle pair-impair), sans réseau ; -1 sinon
static bool depDans(int d, float la, float lo) {        // point dans le département / la province d (pair-impair)
  int qx = (int)lroundf((lo + 5.5f) / 0.002f), qy = (int)lroundf((la - 41.0f) / 0.002f);
  bool dedans = false;
  for (int r = DEPS[d].anneau; r < DEPS[d].anneau + DEPS[d].nAnneaux; r++) {
    int a0 = DEP_ANNEAUX[r].deb, m = DEP_ANNEAUX[r].n;
    for (int i = 0, j = m - 1; i < m; j = i++) {
      int xi = DEP_PTS[a0 + i][0], yi = DEP_PTS[a0 + i][1], xj = DEP_PTS[a0 + j][0], yj = DEP_PTS[a0 + j][1];
      if ((yi > qy) != (yj > qy) && qx < (float)(xj - xi) * (qy - yi) / (float)(yj - yi) + xi) dedans = !dedans;
    }
  }
  return dedans;
}
// province espagnole contenant le point (contours de deps.h), sans réseau ; -1 sinon
static int depEspagne(float la, float lo) {
  for (int d = 0; d < DEP_NB; d++) if (DEPS[d].code[0] == 'E' && depDans(d, la, lo)) return d;
  return -1;
}
// département ou province d'un point, sans réseau, dans les contours simplifiés de deps.h : celui qui le
// contient (France d'abord), sinon le plus proche à moins de 15 km (station en bord de mer, position
// arrondie) ; -1 sinon. Sert quand geo.api.gouv.fr ne répond pas, ou ne trouve pas de commune.
static int depLocal(float la, float lo, bool franceSeule = false) {
  for (int d = 0; d < DEP_NB; d++) if ((!franceSeule || DEPS[d].code[0] != 'E') && depDans(d, la, lo)) return d;
  float qx = (lo + 5.5f) / 0.002f, qy = (la - 41.0f) / 0.002f, kx = cosf(la * (float)M_PI / 180);
  float best = 1e18f; int bd = -1;
  for (int d = 0; d < DEP_NB; d++) {
    if (franceSeule && DEPS[d].code[0] == 'E') continue;
    for (int r = DEPS[d].anneau; r < DEPS[d].anneau + DEPS[d].nAnneaux; r++) {
      int a0 = DEP_ANNEAUX[r].deb, m = DEP_ANNEAUX[r].n;
      for (int i = 0; i < m; i++) {
        float ax = DEP_PTS[a0 + i][0], ay = DEP_PTS[a0 + i][1], bx = DEP_PTS[a0 + (i + 1) % m][0], by = DEP_PTS[a0 + (i + 1) % m][1];
        float ux = (bx - ax) * kx, uy = by - ay, vx = (qx - ax) * kx, vy = qy - ay;
        float l2 = ux * ux + uy * uy, t = l2 > 0 ? fminf(1, fmaxf(0, (vx * ux + vy * uy) / l2)) : 0;
        float dx = vx - t * ux, dy = vy - t * uy, d2 = dx * dx + dy * dy;
        if (d2 < best) { best = d2; bd = d; }
      }
    }
  }
  const float MAX = 15.0f / 111.2f / 0.002f;          // 15 km en pas de 0,002° de latitude
  return best <= MAX * MAX ? bd : -1;
}
static void depAffecte(AprsSta &s, int d, float la, float lo, const char *source) {
  char ancien[4]; strcpy(ancien, s.dep);
  strcpy(s.dep, DEPS[d].code); s.depEtat = 1; s.depLat = la; s.depLon = lo; s.depEssais = 0;
  depCompter(s.nom, s.dep, la, lo);
  if (strcmp(ancien, s.dep)) logf("APRS : %s, %s %s (%s)%s\n", s.nom, DEPS[d].code[0] == 'E' ? "province" : "d\xC3\xA9partement", DEPS[d].code, DEPS[d].nom, source);
}
static void depTravail() {
  if (!aprsSta) return;
  int fait = 0;
  for (int i = 0; i < aprsNb && fait < 5; i++) {
    if (!depABesoin(aprsSta[i])) continue;
    AprsSta &s = aprsSta[i];
    float la = s.lat, lo = s.lon;
    bool enFrance = !(la < 41.2f || la > 51.2f || lo < -5.3f || lo > 9.7f);
    if (!enFrance) {                                   // hors de la zone France : contours seulement (Espagne…)
      int d = depLocal(la, lo);
      if (d >= 0) depAffecte(s, d, la, lo, "");
      else { s.dep[0] = 0; s.depEtat = 2; s.depLat = la; s.depLon = lo; s.depEssais = 0; }
      aprsSeq++; continue;
    }
    // en France : la commune donnée par geo.api.gouv.fr prime (frontières exactes) ; à défaut (pas de
    // réponse, ou point en mer), les contours de deps.h
    fait++; s.depEssais++;
    char url[140];
    snprintf(url, sizeof(url), "https://geo.api.gouv.fr/communes?lat=%.4f&lon=%.4f&fields=codeDepartement&format=json", la, lo);
    String js; int c = httpGet(url, js);
    int k = c == 200 ? js.indexOf("\"codeDepartement\":\"") : -1;
    char code[4] = ""; int d = -1;
    if (k >= 0) {
      const char *p = js.c_str() + k + 19; int n = 0;
      while (p[n] && p[n] != '"' && n < 3) { code[n] = p[n]; n++; }
      code[n] = 0; d = depIndex(code);
    }
    if (d >= 0) depAffecte(s, d, la, lo, "");
    else if (c != 200 && s.depEssais < 3) { logf("APRS : d\xC3\xA9partement de %s non re\xC3\xA7u (%d), nouvel essai\n", s.nom, c); continue; }
    else {
      int dl = depLocal(la, lo);
      if (dl >= 0) depAffecte(s, dl, la, lo, c == 200 ? ", d'apr\xC3\xA8s les contours (pas de commune au point)" : ", d'apr\xC3\xA8s les contours (pas de r\xC3\xA9ponse en ligne)");
      else { s.dep[0] = 0; s.depEtat = 2; s.depLat = la; s.depLon = lo; s.depEssais = 0;
             logf("APRS : %s : aucun d\xC3\xA9partement (%.4f, %.4f : en mer, ou hors de France)\n", s.nom, la, lo); }
    }
  }
  if (fait) aprsSeq++;
}
// texte d'altitude : transmise, sinon celle du sol (même présentation « 12 m »), sinon vide
static void aprsAltTexte(const AprsSta &s, char *out, int n) {
  if (s.alt) snprintf(out, n, "%ld m", (long)s.altM);
  else if (s.sol) snprintf(out, n, "%d m", s.solM);
  else out[0] = 0;
}
static bool aprsAltVal(const AprsSta &s, long &m) { if (s.alt) { m = s.altM; return true; } if (s.sol) { m = s.solM; return true; } return false; }

static const char *aprsSymbole(char t, char c) {
  if (t != '/' && t != '\\' && !isalnum((uint8_t)t)) return "";
  switch (c) {
    case '-': return "Maison"; case '>': return "Voiture"; case 'k': case 'u': return "Camion";
    case 'v': return "Fourgon"; case 'j': return "4x4"; case 'R': return "Camping-car"; case '[': return "Piéton";
    case 'b': return "Vélo"; case '<': return "Moto"; case '#': return "Relais APRS"; case '&': return "Passerelle";
    case '_': return "Météo"; case 'Y': return "Voilier"; case 's': return "Bateau"; case '^': return "Avion";
    case 'O': return "Ballon"; case 'r': return "Relais"; case 'y': return "Yagi"; case 'a': return "Ambulance";
    case 'f': return "Pompiers"; case 'U': return "Bus"; case 'X': return "Hélicoptère"; case 'h': return "Hôpital";
    case 'n': return "Nœud"; case 'l': return "Portable"; case '$': return "Téléphone"; default: return "";
  }
}

static bool aprsDistCap(const AprsSta &s, float &km, float &cap) {
  float la, lo;
  if (!s.pos || !locVersPos(gLoc, la, lo)) return false;
  float p1 = la * (float)M_PI / 180, p2 = s.lat * (float)M_PI / 180, dl = (s.lon - lo) * (float)M_PI / 180;
  float a = sinf((p2 - p1) / 2), b = sinf(dl / 2);
  km = 2 * 6371.0f * asinf(sqrtf(a * a + cosf(p1) * cosf(p2) * b * b));
  cap = atan2f(sinf(dl) * cosf(p2), cosf(p1) * sinf(p2) - sinf(p1) * cosf(p2) * cosf(dl)) * 180 / (float)M_PI;
  if (cap < 0) cap += 360;
  return true;
}
static const char *aprsCardinal(float cap) {
  static const char *R[8] = {"N", "NE", "E", "SE", "S", "SO", "O", "NO"};
  return R[((int)((cap + 22.5f) / 45)) & 7];
}

// ================================================================ émission (balise)
static uint8_t aprsTxBuf[200];
static int aprsTxLen = 0;
static volatile int aprsTxEtat = 0;                    // 0 repos, 1 modulation en cours, 2 terminée, 3 erreur
static const int APRS_FS = 48000, APRS_SPB = APRS_FS / 1200;   // 40 échantillons par bit
static int16_t aprsSin[256];

static int ax25AdrPose(uint8_t *f, const char *call, int ssid, bool dernier, bool dest) {
  char c[8] = "      ";
  int k = 0;
  for (const char *p = call; *p && *p != '-' && *p != '/' && k < 6; p++) c[k++] = toupper(*p);
  for (int i = 0; i < 6; i++) f[i] = (uint8_t)(c[i] ? c[i] : ' ') << 1;
  f[6] = (dest ? 0xE0 : 0x60) | ((ssid & 15) << 1) | (dernier ? 1 : 0);
  return 7;
}
static void aprsCoord(char *out, float v, bool lat) {   // « 4610.92N » / « 00132.58W »
  float a = fabsf(v); int d = (int)a; float m = (a - d) * 60;
  if (m >= 59.995f) { d++; m = 0; }
  if (lat) sprintf(out, "%02d%05.2f%c", d, m, v >= 0 ? 'N' : 'S');
  else sprintf(out, "%03d%05.2f%c", d, m, v >= 0 ? 'E' : 'W');
}
// trame : APZBRG (logiciel expérimental), source indicatif-10, chemin WIDE2-1, position du locator
static bool aprsConstruit(char *texte, int tl) {
  float la, lo;
  if (!locVersPos(gLoc, la, lo)) return false;
  char sLa[12], sLo[12]; aprsCoord(sLa, la, true); aprsCoord(sLo, lo, false);
  char info[100];
  char loc6[8]; strncpy(loc6, gLoc, 6); loc6[6] = 0;
  const AprsSym &sy = APRS_SYMS[constrain(aprsSymIdx, 0, APRS_NSYMS - 1)];
  if (aprsTxMsg && aprsDest[0]) {                     // message adressé : « :DEST     :texte{n} »
    aprsMsgNo = aprsMsgNo % 99 + 1;
    snprintf(info, sizeof(info), ":%-9.9s:%.67s{%d", aprsDest, aprsMsg, aprsMsgNo);
  } else {                                             // balise : position et commentaire (saisi, ou par défaut)
    char comDef[40]; snprintf(comDef, sizeof(comDef), "Quansheng_ESP32 %s", loc6);
    int il0 = snprintf(info, sizeof(info), "!%s%c%s%c%.43s", sLa, sy.t, sLo, sy.c, aprsMsg[0] ? aprsMsg : comDef);
    if (aprsAltStation >= 0 && il0 < (int)sizeof(info) - 12) snprintf(info + il0, sizeof(info) - il0, " /A=%06ld", lroundf(aprsAltStation / 0.3048f));
  }
  // chemin : liste d'alias WIDEn-N
  const char *ch[2] = {nullptr, nullptr}; int nch = 0;
  if (aprsChemin == 1) ch[nch++] = "WIDE2-1";
  else if (aprsChemin == 2) ch[nch++] = "WIDE1-1";
  else if (aprsChemin == 3) { ch[nch++] = "WIDE1-1"; ch[nch++] = "WIDE2-1"; }
  uint8_t *f = aprsTxBuf; int n = 0;
  n += ax25AdrPose(f + n, "APZBRG", 0, false, true);
  n += ax25AdrPose(f + n, gCall, aprsSsid, nch == 0, false);
  for (int i = 0; i < nch; i++) n += ax25AdrPose(f + n, ch[i], atoi(strchr(ch[i], '-') + 1), i == nch - 1, false);
  f[n++] = 0x03; f[n++] = 0xF0;
  int il = strlen(info); memcpy(f + n, info, il); n += il;
  uint16_t c = crcX25(f, n); f[n++] = c & 0xFF; f[n++] = c >> 8;
  aprsTxLen = n;
  char moi[16]; aprsMoi(moi, sizeof(moi));
  snprintf(texte, tl, "%s>APZBRG%s%s:%s", moi, nch ? "," : "", nch ? APRS_CHEMINS[aprsChemin] : "", info);
  return true;
}

struct AprsMod {                                       // modulateur AFSK à phase continue
  i2s_chan_handle_t tx = nullptr;
  int16_t buf[480]; int k = 0;
  uint32_t ph = 0; bool aigu = false; int ones = 0; int16_t amp = 0;
  bool ok = true;
  void vide() {
    if (!k) return;
    size_t w = 0;
    if (i2s_channel_write(tx, buf, k * 2, &w, 1000) != ESP_OK) ok = false;
    k = 0;
  }
  void unBit(int b) {                                  // NRZI : un 0 change de fréquence
    if (!b) aigu = !aigu;
    uint32_t inc = (uint32_t)((aigu ? 2200.0 : 1200.0) * 4294967296.0 / APRS_FS);
    for (int i = 0; i < APRS_SPB; i++) {
      buf[k++] = (int16_t)(((int32_t)aprsSin[ph >> 24] * amp) >> 15);
      ph += inc;
      if (k == 480) vide();
    }
  }
  void fanion() { for (int i = 0; i < 8; i++) unBit((0x7E >> i) & 1); ones = 0; }
  void octet(uint8_t v) {
    for (int i = 0; i < 8; i++) {
      int b = (v >> i) & 1;
      unBit(b);
      if (b) { if (++ones == 5) { unBit(0); ones = 0; } } else ones = 0;
    }
  }
};

static void aprsTxTache(void *) {
  static bool table = false;
  if (!table) { for (int i = 0; i < 256; i++) aprsSin[i] = (int16_t)lroundf(32767 * sinf(i * 2 * (float)M_PI / 256)); table = true; }
  AprsMod *m = (AprsMod *)heap_caps_malloc(sizeof(AprsMod), MALLOC_CAP_INTERNAL);
  bool ok = false;
  if (m) {
    new (m) AprsMod();
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 4; cc.dma_frame_num = 240; cc.auto_clear = true;
    if (i2s_new_channel(&cc, &m->tx, nullptr) == ESP_OK) {
      i2s_pdm_tx_config_t pc = {};
#ifdef I2S_PDM_TX_SLOT_DAC_DEFAULT_CONFIG
      pc.clk_cfg = I2S_PDM_TX_CLK_DAC_DEFAULT_CONFIG(APRS_FS);
      pc.slot_cfg = I2S_PDM_TX_SLOT_DAC_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
#else
      pc.clk_cfg = I2S_PDM_TX_CLK_DEFAULT_CONFIG(APRS_FS);
      pc.slot_cfg = I2S_PDM_TX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
#endif
      pc.gpio_cfg.clk = I2S_GPIO_UNUSED;               // pas de broche libre pour l'horloge : inutile ici
      pc.gpio_cfg.dout = (gpio_num_t)PIN_AUDIO_TX;
#if SOC_I2S_PDM_MAX_TX_LINES > 1
      pc.gpio_cfg.dout2 = I2S_GPIO_UNUSED;
#endif
      if (i2s_channel_init_pdm_tx_mode(m->tx, &pc) == ESP_OK && i2s_channel_enable(m->tx) == ESP_OK) {
        m->amp = (int16_t)(26000L * constrain(auNiveau, 5, 100) / 100);
        int nPre = aprsPreMs * 1200 / 8 / 1000;        // préambule (fanions), réglable
        for (int i = 0; i < nPre && m->ok; i++) m->fanion();
        for (int i = 0; i < aprsTxLen && m->ok; i++) m->octet(aprsTxBuf[i]);
        for (int i = 0; i < 4 && m->ok; i++) m->fanion();
        m->vide();
        int16_t z[240] = {0};
        for (int i = 0; i < 6; i++) { size_t w; i2s_channel_write(m->tx, z, sizeof(z), &w, 1000); }   // vidage du DMA
        vTaskDelay(pdMS_TO_TICKS(30));
        ok = m->ok;
        i2s_channel_disable(m->tx);
      }
      i2s_del_channel(m->tx);
    }
    heap_caps_free(m);
  }
  pinMode(PIN_AUDIO_TX, INPUT);                        // repos : sortie haute impédance
  aprsTxEtat = ok ? 2 : 3;
  vTaskDelete(nullptr);
}
