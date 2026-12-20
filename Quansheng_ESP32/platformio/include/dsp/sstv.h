// sstv.h – réception SSTV (images analogiques en FM, 144,500 MHz en VHF ou 433,400 MHz en UHF)
//
// Le son du poste (GPIO6) est lu à 19 200 Hz. Démodulation de fréquence : filtre passe-bande,
// mélange avec un oscillateur à 1 900 Hz (I/Q), passe-bas, puis écart de phase d'un échantillon
// au suivant -> fréquence instantanée, rangée dans un tampon circulaire (PSRAM).
// Détection : en-tête VIS (1 900 Hz, coupure 1 200 Hz, 1 900 Hz, bit de départ 1 200 Hz, 7 bits
// de code + parité à 1 100 / 1 300 Hz, bit d'arrêt) -> mode. Ensuite, chaque ligne est recalée
// sur son top de synchro (1 200 Hz) cherché autour de la position attendue ; une droite ajustée
// sur les tops trouvés corrige l'inclinaison de l'image (horloges différentes).
// Fréquence -> luminosité : 1 500 Hz = noir, 2 300 Hz = blanc.
#pragma once
#include <math.h>

static const int SS_FS = 19200;
static const int SS_W = 320, SS_H = 256;

// types : 0 Martin (G B R), 1 Scottie (G B, synchro, R), 2 Robot 36, 3 Robot 72, 4 PD
struct SstvMode { const char *nom; uint8_t vis, type; uint16_t lignes; float sync, porch, scan, sep; };
static const SstvMode SSTV_MODES[] = {
  {"Robot 36",   8, 2, 240, 9.0f,  3.0f,  88.0f,   4.5f},
  {"Robot 72",  12, 3, 240, 9.0f,  3.0f,  138.0f,  4.5f},
  {"Martin M1", 44, 0, 256, 4.862f, 0.572f, 146.432f, 0.572f},
  {"Martin M2", 40, 0, 256, 4.862f, 0.572f, 73.216f,  0.572f},
  {"Scottie S1", 60, 1, 256, 9.0f, 1.5f, 138.240f, 1.5f},
  {"Scottie S2", 56, 1, 256, 9.0f, 1.5f, 88.064f,  1.5f},
  {"Scottie DX", 76, 1, 256, 9.0f, 1.5f, 345.6f,   1.5f},
  {"PD 90",     99, 4, 256, 20.0f, 2.08f, 170.240f, 0.0f},
};
static const int SSTV_NMODES = sizeof(SSTV_MODES) / sizeof(SSTV_MODES[0]);

// durée d'une « ligne » (deux lignes d'image en PD) et position du top de synchro de la ligne n
static float ssLigneMs(const SstvMode &m) {
  switch (m.type) {
    case 0: return m.sync + m.porch + 3 * m.scan + 3 * m.sep;
    case 1: return 2 * (m.sep + m.scan) + m.sync + m.porch + m.scan;
    case 2: return m.sync + m.porch + m.scan + m.sep + 1.5f + m.scan / 2;
    case 3: return m.sync + m.porch + m.scan + 2 * (m.sep + 1.5f + m.scan / 2);
    default: return m.sync + m.porch + 4 * m.scan;
  }
}

// ---- état partagé avec la boucle principale
static volatile uint8_t sstvEtat = 0;                  // 0 attente d'une image, 1 réception
static volatile int sstvModeIdx = -1;
static volatile int sstvLigne = 0;                     // lignes d'image décodées
static volatile uint32_t sstvSeq = 0;                  // à chaque ligne (redessin)
static volatile int sstvFreqMoy = 0;                   // fréquence moyenne des 50 dernières ms (Hz)
static volatile float sstvPente = 0;                   // inclinaison corrigée (ms par ligne)
static uint32_t sstvFreq = 14450000;                   // fréquence SSTV (10 Hz) : 144,500 (VHF) ou 433,400 MHz (UHF, IARU R1)
static bool sstvMode = false, sstvVoulu = true;        // poste sur 144,500 MHz ; décodeur voulu
static Vfo sstvSauve;                                  // réglage d'avant le mode SSTV
static char sstvDiag[96] = "";
static uint16_t *sstvImg = nullptr;                    // image RGB565, 320 × 256 (PSRAM)
static time_t sstvDebut = 0;
static bool sstvVoirRx = false;                       // cadre de gauche : image reçue (vrai) ou image à émettre

// ---- démodulation
static int16_t *ssRing = nullptr;                      // fréquence par échantillon (Hz)
static const uint32_t SS_RING = 65536, SS_MASK = SS_RING - 1;   // 3,4 s
static volatile uint32_t ssN = 0;                      // nombre d'échantillons écrits
static Biquad ssBp, ssLi, ssLq, ssLi2, ssLq2;        // passe-bas du 4e ordre sur I et Q
static float ssDc = 2048, ssPi = 0, ssPq = 0, ssF = 1900;
static uint32_t ssPh = 0;
static float *ssSin = nullptr;                         // table du sinus (PSRAM : la RAM interne est rare)
static bool ssInit = false;

// moyenne de la fréquence entre deux instants (échantillons, fractionnaires)
static float ssMoy(double a, double b) {
  int32_t i0 = (int32_t)ceil(a), i1 = (int32_t)floor(b);
  if (i1 < i0) i1 = i0;
  float s = 0; int n = 0;
  for (int32_t i = i0; i <= i1; i++) { s += ssRing[(uint32_t)i & SS_MASK]; n++; }
  return n ? s / n : 1900;
}
static inline uint8_t ssLum(float f) {
  float v = (f - 1500) * (255.0f / 800);
  return v < 0 ? 0 : v > 255 ? 255 : (uint8_t)v;
}
static inline uint16_t ssRgb(int r, int g, int b) {
  r = r < 0 ? 0 : r > 255 ? 255 : r; g = g < 0 ? 0 : g > 255 ? 255 : g; b = b < 0 ? 0 : b > 255 ? 255 : b;
  return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

// ---- détection du VIS (sur des blocs de 5 ms)
static const int SS_BLK = SS_FS / 200;                 // 96 échantillons
static float *ssBlk = nullptr; static int ssNb = 0;    // derniers blocs (800 ms), PSRAM
static float ssAcc = 0; static int ssAccN = 0;
static uint32_t ssVisFin = 0;                          // > 0 : bits du VIS attendus jusqu'à cet échantillon
static uint32_t ssVisDebut = 0;                        // début du bit de départ

// ---- réception d'une image
static double ssT0 = 0;                                // échantillon du 1er top de synchro attendu
static double ssL = 0;                                 // durée d'une ligne (échantillons)
static int ssLn = 0, ssPerdus = 0;                     // ligne en cours, tops manqués d'affilée
static double ssSn = 0, ssSs = 0, ssSnn = 0, ssSns = 0; static int ssK = 0;   // droite des tops trouvés
static uint8_t *ssY0 = nullptr, *ssCr = nullptr;       // Robot 36 : ligne paire en attente (PSRAM)

static void ssDemarre(int mi, uint32_t t0) {
  const SstvMode &m = SSTV_MODES[mi];
  sstvModeIdx = mi; sstvEtat = 1; sstvLigne = 0; ssLn = 0; ssPerdus = 0; ssK = 0;
  ssSn = ssSs = ssSnn = ssSns = 0;
  ssL = ssLigneMs(m) * SS_FS / 1000.0;
  ssT0 = t0 + (m.type == 1 ? (m.sync + 2 * (m.sep + m.scan)) * SS_FS / 1000.0 : 0);   // Scottie : top au milieu de la ligne
  if (sstvImg) for (int i = 0; i < SS_W * SS_H; i++) sstvImg[i] = 0;
  sstvDebut = time(nullptr);
  snprintf(sstvDiag, sizeof(sstvDiag), "%s : réception", m.nom);
  sstvSeq++;
}

// top de synchro de la ligne n : cherché autour de la position attendue
static double ssTop(const SstvMode &m, double attendu) {
  int lg = (int)(m.sync * SS_FS / 1000), marge = (int)(ssL * 0.015) + SS_FS * 4 / 1000;
  int32_t a = (int32_t)attendu - marge, b = (int32_t)attendu + marge;
  int best = -1, bestN = 0, n = 0;
  for (int32_t i = a; i < a + lg; i++) n += ssRing[(uint32_t)i & SS_MASK] < 1350;
  for (int32_t i = a; i <= b; i++) {
    if (n >= bestN) { bestN = n; best = i; }          // la dernière : fin de la zone à 1 200 Hz (le bit
                                                      // d'arrêt du VIS précède parfois la 1re synchro)
    n += (ssRing[(uint32_t)(i + lg) & SS_MASK] < 1350) - (ssRing[(uint32_t)i & SS_MASK] < 1350);
  }
  return bestN > lg * 0.6f ? (double)best : -1;
}

static void ssLigneImage(int y, const uint8_t *r, const uint8_t *g, const uint8_t *b) {
  if (!sstvImg || y < 0 || y >= SS_H) return;
  for (int x = 0; x < SS_W; x++) sstvImg[y * SS_W + x] = ssRgb(r[x], g[x], b[x]);
}
static void ssLigneYuv(int y, const uint8_t *Y, const uint8_t *cr, const uint8_t *cb) {
  if (!sstvImg || y < 0 || y >= SS_H) return;
  for (int x = 0; x < SS_W; x++) {
    float yy = Y[x], v = cr[x] - 128.0f, u = cb[x] - 128.0f;
    sstvImg[y * SS_W + x] = ssRgb((int)(yy + 1.402f * v), (int)(yy - 0.344f * u - 0.714f * v), (int)(yy + 1.772f * u));
  }
}
static void ssScan(double t, float ms, int n, uint8_t *out) {   // n points sur ms à partir de t
  double px = ms * SS_FS / 1000.0 / n;
  for (int x = 0; x < n; x++) out[x] = ssLum(ssMoy(t + x * px, t + (x + 1) * px - 1));
}
static void ssDouble(uint8_t *v) { for (int x = SS_W - 1; x >= 0; x--) v[x] = v[x / 2]; }   // 160 -> 320

// décode la ligne ssLn dès que ses échantillons sont arrivés
static void ssLignes() {
  const SstvMode &m = SSTV_MODES[sstvModeIdx];
  const double ms0 = SS_FS / 1000.0;
  for (;;) {
    double ms = ms0;
    // position attendue du top : droite ajustée sur les tops déjà trouvés (pente libre dès 4 tops)
    double p = ssL, o = ssT0;
    if (ssK >= 4) { p = (ssSns - ssSn * ssSs / ssK) / (ssSnn - ssSn * ssSn / ssK); o = (ssSs - p * ssSn) / ssK; }
    else if (ssK >= 1) o = (ssSs - ssL * ssSn) / ssK;
    double attendu = o + p * ssLn;
    double finLigne = attendu + (m.type == 1 ? (m.sync + m.porch + m.scan) * ms : ssL) + ssL * 0.02 + 6 * ms0;
    if ((double)ssN < finLigne) return;                // pas encore tout reçu
    double top = ssTop(m, attendu);
    if (top >= 0 && ssK >= 6 && fabs(top - attendu) > SS_FS * 0.002) top = -1;   // top aberrant (> 2 ms) : ignoré
    double s = attendu;
    if (top >= 0) {
      ssPerdus = 0;
      ssSn += ssLn; ssSs += top; ssSnn += (double)ssLn * ssLn; ssSns += ssLn * top; ssK++;
      if (ssK >= 4) {
        p = (ssSns - ssSn * ssSs / ssK) / (ssSnn - ssSn * ssSn / ssK); o = (ssSs - p * ssSn) / ssK;
        sstvPente = (float)((p - ssL) / ms0);
      }
      // durée réelle d'une ligne (horloges différentes) : position du top lissée et échelle
      // du temps dans la ligne, une fois assez de tops trouvés
      if (ssK >= 12) { s = o + p * ssLn; ms = ms0 * p / ssL; } else s = top;
    } else {
      if (ssK >= 12) ms = ms0 * p / ssL;
      if (++ssPerdus > 20) {                     // plus de synchro : fin de l'image
        snprintf(sstvDiag, sizeof(sstvDiag), "%s : signal perdu à la ligne %d", m.nom, sstvLigne);
        sstvEtat = 0; sstvSeq++; return;
      }
    }
    uint8_t A[SS_W], B[SS_W], C[SS_W], D[SS_W];
    double t = s + (m.sync + m.porch) * ms;
    switch (m.type) {
      case 0:                                          // Martin : vert, bleu, rouge
        ssScan(t, m.scan, SS_W, A); t += (m.scan + m.sep) * ms;
        ssScan(t, m.scan, SS_W, B); t += (m.scan + m.sep) * ms;
        ssScan(t, m.scan, SS_W, C);
        ssLigneImage(ssLn, C, A, B); sstvLigne = ssLn + 1; break;
      case 1: {                                        // Scottie : G et B avant le top, R après
        double g0 = s - (2 * m.scan + 2 * m.sep) * ms + m.sep * ms, b0 = s - m.scan * ms;
        ssScan(g0, m.scan, SS_W, A); ssScan(b0, m.scan, SS_W, B); ssScan(t, m.scan, SS_W, C);
        ssLigneImage(ssLn, C, A, B); sstvLigne = ssLn + 1; break; }
      case 2: {                                        // Robot 36 : Y, puis R-Y (paire) ou B-Y (impaire)
        ssScan(t, m.scan, SS_W, A);
        double tc = t + (m.scan + m.sep + 1.5f) * ms;
        ssScan(tc, m.scan / 2, SS_W / 2, B); ssDouble(B);
        float sep = ssMoy(t + m.scan * ms + 1 * ms, t + (m.scan + m.sep) * ms - 1 * ms);
        bool impaire = sep > 1900;                      // séparateur 2 300 Hz : B-Y
        if (!impaire) { memcpy(ssY0, A, SS_W); memcpy(ssCr, B, SS_W); }
        else { ssLigneYuv(ssLn - 1, ssY0, ssCr, B); ssLigneYuv(ssLn, A, ssCr, B); sstvLigne = ssLn + 1; }
        break; }
      case 3: {                                        // Robot 72 : Y, R-Y, B-Y
        ssScan(t, m.scan, SS_W, A); t += (m.scan + m.sep + 1.5f) * ms;
        ssScan(t, m.scan / 2, SS_W, B); t += (m.scan / 2 + m.sep + 1.5f) * ms;
        ssScan(t, m.scan / 2, SS_W, C);
        ssLigneYuv(ssLn, A, B, C); sstvLigne = ssLn + 1; break; }
      default:                                         // PD : Y pair, R-Y, B-Y, Y impair (2 lignes)
        ssScan(t, m.scan, SS_W, A); t += m.scan * ms;
        ssScan(t, m.scan, SS_W, B); t += m.scan * ms;
        ssScan(t, m.scan, SS_W, C); t += m.scan * ms;
        ssScan(t, m.scan, SS_W, D);
        ssLigneYuv(2 * ssLn, A, B, C); ssLigneYuv(2 * ssLn + 1, D, B, C); sstvLigne = 2 * ssLn + 2; break;
    }
    sstvSeq++;
    ssLn++;
    int total = m.type == 4 ? m.lignes / 2 : m.lignes;
    if (ssLn >= total) {
      snprintf(sstvDiag, sizeof(sstvDiag), "%s : image reçue (%d lignes)", m.nom, sstvLigne);
      sstvEtat = 0; sstvSeq++; return;
    }
  }
}

// VIS : 30 ms par bit après le bit de départ ; 1 100 Hz = 1, 1 300 Hz = 0, parité paire
static void ssVisLire() {
  const double b = SS_FS * 0.030;
  int code = 0, un = 0;
  for (int i = 0; i < 8; i++) {
    double c = ssVisDebut + b * (i + 1.5);
    float f = ssMoy(c - b * 0.3, c + b * 0.3);
    int bit = f < 1200 ? 1 : 0;
    if (i < 7) code |= bit << i;
    un += bit;
  }
  ssVisFin = 0;
  if (un & 1) { snprintf(sstvDiag, sizeof(sstvDiag), "VIS %d : parité fausse", code); sstvSeq++; return; }
  for (int i = 0; i < SSTV_NMODES; i++)
    if (SSTV_MODES[i].vis == code) { ssDemarre(i, ssVisDebut + (uint32_t)(b * 10)); return; }
  snprintf(sstvDiag, sizeof(sstvDiag), "VIS %d : mode non pris en charge", code); sstvSeq++;
}

static void ssBloc(float f) {                          // un bloc de 5 ms : recherche de l'en-tête
  if (ssNb == 160) { memmove(ssBlk, ssBlk + 1, 159 * sizeof(float)); ssNb = 159; }
  ssBlk[ssNb++] = f;
  if (sstvEtat || ssVisFin || ssNb < 40) return;
  // bit de départ (≥ 20 ms à 1 200 Hz) après au moins 150 ms à 1 900 Hz
  for (int i = ssNb - 4; i < ssNb; i++) if (fabsf(ssBlk[i] - 1200) > 70) return;
  int ok = 0; for (int i = ssNb - 36; i < ssNb - 6; i++) ok += fabsf(ssBlk[i] - 1900) < 80;
  if (ok < 24) return;
  // début exact du bit de départ : passage sous 1 550 Hz
  uint32_t i = ssN - 1, lim = ssN - SS_FS / 20;
  while (i > lim && ssRing[(i - 1) & SS_MASK] < 1550) i--;
  ssVisDebut = i;
  ssVisFin = i + (uint32_t)(SS_FS * 0.300) + SS_FS / 100;
  ssNb = 0;
}

static void sstvSample(int v) {
  if (!ssRing || !ssSin || !ssBlk || !ssY0) return;
  if (!ssInit) {
    ssBp.init(true, 1700, 0.8f, SS_FS); ssLi.init(false, 1100, 0.541f, SS_FS); ssLq.init(false, 1100, 0.541f, SS_FS);
    ssLi2.init(false, 1100, 1.307f, SS_FS); ssLq2.init(false, 1100, 1.307f, SS_FS);   // Butterworth 4e ordre
    for (int i = 0; i < 256; i++) ssSin[i] = sinf(i * 2 * (float)M_PI / 256);
    ssDc = v; ssInit = true;
  }
  float x = v - ssDc; ssDc += 0.0003f * (v - ssDc);
  x = ssBp.run(x);
  float c = ssSin[((ssPh >> 24) + 64) & 255], sn = ssSin[ssPh >> 24];
  ssPh += (uint32_t)(1900.0 * 4294967296.0 / SS_FS);
  float I = ssLi2.run(ssLi.run(x * c)), Q = ssLq2.run(ssLq.run(-x * sn));
  float dphi = atan2f(ssPi * Q - ssPq * I, ssPi * I + ssPq * Q);
  ssPi = I; ssPq = Q;
  float f = 1900 + dphi * (SS_FS / (2 * (float)M_PI));
  if (f < 900) f = 900; if (f > 2700) f = 2700;
  ssF += 0.5f * (f - ssF);                             // léger lissage
  ssRing[ssN & SS_MASK] = (int16_t)ssF;
  ssN = ssN + 1;
  ssAcc += ssF;
  if (++ssAccN == SS_BLK) {
    float m = ssAcc / SS_BLK; ssAcc = 0; ssAccN = 0;
    static float moy = 1900; moy += 0.1f * (m - moy); sstvFreqMoy = (int)moy;
    ssBloc(m);
  }
  if (ssVisFin && ssN >= ssVisFin) ssVisLire();
  if (sstvEtat == 1 && (ssN & 63) == 0) ssLignes();
}

static bool sstvInit() {
  if (!ssRing) ssRing = (int16_t *)heap_caps_calloc(SS_RING, sizeof(int16_t), MALLOC_CAP_SPIRAM);
  if (!sstvImg) sstvImg = (uint16_t *)heap_caps_calloc(SS_W * SS_H, sizeof(uint16_t), MALLOC_CAP_SPIRAM);
  if (!ssSin) ssSin = (float *)heap_caps_calloc(256, sizeof(float), MALLOC_CAP_SPIRAM);
  if (!ssBlk) ssBlk = (float *)heap_caps_calloc(160, sizeof(float), MALLOC_CAP_SPIRAM);
  if (!ssY0) ssY0 = (uint8_t *)heap_caps_calloc(SS_W, 1, MALLOC_CAP_SPIRAM);
  if (!ssCr) ssCr = (uint8_t *)heap_caps_calloc(SS_W, 1, MALLOC_CAP_SPIRAM);
  return ssRing && sstvImg && ssSin && ssBlk && ssY0 && ssCr;
}

// ================================================================ émission
// L'image (mire de test ou dernière image reçue) est envoyée dans le mode choisi : en-tête VIS,
// puis les lignes ; la fréquence (1 500 à 2 300 Hz) est produite à phase continue par l'I2S en
// mode PDM sur GPIO11 (48 000 échantillons par seconde, DMA), comme la balise APRS.
#include <miniz.h>
#include "sstv_mire.h"
#include "sstv_ars.h"
#include "sstv_fun.h"
static uint16_t *sstvTxImg = nullptr;                  // image à émettre (RGB565, PSRAM)
static int sstvTxH = 256;                              // lignes utiles de cette image
static int sstvTxMode = 0;                             // mode d'émission (index de SSTV_MODES)
static int sstvTxSrc = 2;                              // 0 mire de test, 1 dernière image reçue, 2 carte QSL (défaut), 3 QSL fun, 4 image de la page web
static const int SSTV_NSRC = 5;
static const char *SSTV_SOURCES[SSTV_NSRC] = {"Mire de test", "Dernière image reçue", "Carte QSL F4GSC", "QSL fun : le clocher-antenne", "Image envoyée par la page web"};
// image envoyée depuis la page web (/sstv) : 320 × 256 en RGB565, gardée en PSRAM et dans le fichier
// /sstv_perso.rgb (elle survit au redémarrage)
static const char *SSTV_PERSO_FIC = "/sstv_perso.rgb";
static uint16_t *sstvPerso = nullptr;
static bool sstvPersoOk = false;
static uint32_t sstvPersoVer = 0;
static int sstvPersoH = 256;                           // lignes utiles : 240 (Robot) ou 256 (Martin, Scottie, PD)
static volatile int sstvTxEtat = 0;                    // 0 repos, 1 émission, 2 terminée, 3 erreur
static volatile int sstvTxLigne = 0;
static volatile bool sstvTxStop = false;

static float sstvDureeS(int mi) {                      // durée de l'émission (s)
  const SstvMode &m = SSTV_MODES[mi];
  int n = m.type == 4 ? m.lignes / 2 : m.lignes;
  return 0.2f + 0.91f + (n * ssLigneMs(m) + (m.type == 1 ? m.sync : 0)) / 1000 + 0.3f;
}

static bool sstvTxPrepare() {                          // image source -> sstvTxImg
  if (!sstvTxImg) sstvTxImg = (uint16_t *)heap_caps_malloc(SS_W * SS_H * 2, MALLOC_CAP_SPIRAM);
  if (!sstvTxImg) return false;
  if (sstvTxSrc == 1 && sstvImg && sstvModeIdx >= 0) {
    memcpy(sstvTxImg, sstvImg, SS_W * SS_H * 2);
    sstvTxH = SSTV_MODES[sstvModeIdx].lignes;
    return true;
  }
  if (sstvTxSrc == 4) {
    if (!sstvPersoOk || !sstvPerso) return false;
    memcpy(sstvTxImg, sstvPerso, SS_W * SS_H * 2);
    sstvTxH = sstvPersoH;
    return true;
  }
  tinfl_decompressor *d = (tinfl_decompressor *)heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM);
  if (!d) return false;
  tinfl_init(d);
  const uint8_t *zip = sstvTxSrc == 2 ? SSTV_ARS_ZIP : sstvTxSrc == 3 ? SSTV_FUN_ZIP : SSTV_MIRE_ZIP;
  size_t inN = sstvTxSrc == 2 ? sizeof(SSTV_ARS_ZIP) : sstvTxSrc == 3 ? sizeof(SSTV_FUN_ZIP) : sizeof(SSTV_MIRE_ZIP), outN = SS_W * SS_H * 2;
  tinfl_status st = tinfl_decompress(d, zip, &inN, (uint8_t *)sstvTxImg, (uint8_t *)sstvTxImg, &outN, TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
  heap_caps_free(d);
  sstvTxH = 256;
  return st == TINFL_STATUS_DONE && outN == (size_t)SS_W * SS_H * 2;
}

// spectre de l'image émise : temps passé sur chaque fréquence (pas de 10 Hz, 1000 à 2500 Hz)
static const int SSTV_SPEC_F0 = 1000, SSTV_SPEC_PAS = 10, SSTV_SPEC_N = 151;
static float sstvSpec[SSTV_SPEC_N];
static int sstvSpecCle = -1;                           // mode et image pour lesquels il est calculé
struct SsMod {                                         // ton à phase continue, durées fractionnaires
  i2s_chan_handle_t tx = nullptr;
  int16_t buf[480]; int k = 0;
  uint32_t ph = 0; double acc = 0; int16_t amp = 0; bool ok = true;
  bool sec = false; float *spec = nullptr;            // sec : calcul du spectre seul, sans son
  void vide() { if (!k) return; size_t w = 0; if (i2s_channel_write(tx, buf, k * 2, &w, 1000) != ESP_OK) ok = false; k = 0; }
  void ton(float f, float ms) {
    if (spec && amp) { int b = (int)lroundf((f - SSTV_SPEC_F0) / SSTV_SPEC_PAS); if (b >= 0 && b < SSTV_SPEC_N) spec[b] += ms; }
    if (sec) return;
    acc += ms * 48.0; int n = (int)acc; acc -= n;
    uint32_t inc = (uint32_t)(f * (4294967296.0 / 48000));
    while (n-- > 0) {
      buf[k++] = amp ? (int16_t)(((int32_t)aprsSin[ph >> 24] * amp) >> 15) : 0;
      ph += inc;
      if (k == 480) vide();
    }
  }
  void scan(const uint8_t *v, int n, float ms) { for (int i = 0; i < n; i++) ton(1500 + v[i] * (800.0f / 255), ms / n); }
};

static void ssTxRgb(int y, int lignes, uint8_t *R, uint8_t *G, uint8_t *B) {   // ligne y (sur lignes) de l'image
  int sy = y * sstvTxH / lignes; if (sy >= sstvTxH) sy = sstvTxH - 1;
  const uint16_t *p = sstvTxImg + sy * SS_W;
  for (int x = 0; x < SS_W; x++) { uint16_t c = p[x]; R[x] = ((c >> 11) & 31) * 255 / 31; G[x] = ((c >> 5) & 63) * 255 / 63; B[x] = (c & 31) * 255 / 31; }
}
static void ssTxYuv(const uint8_t *R, const uint8_t *G, const uint8_t *B, uint8_t *Y, uint8_t *U, uint8_t *V) {
  for (int x = 0; x < SS_W; x++) {
    float y = 0.299f * R[x] + 0.587f * G[x] + 0.114f * B[x];
    float v = (R[x] - y) * 0.713f + 128, u = (B[x] - y) * 0.564f + 128;
    Y[x] = (uint8_t)constrain(y, 0.0f, 255.0f); V[x] = (uint8_t)constrain(v, 0.0f, 255.0f); U[x] = (uint8_t)constrain(u, 0.0f, 255.0f);
  }
}

// en-tête VIS, lignes de l'image et fin (300 ms à 1500 Hz) ; reel : émission (sinon spectre seul)
static void ssTxCorps(SsMod *m, uint8_t *L, const SstvMode &M, bool reel) {
  uint8_t *R = L, *G = L + SS_W, *B = L + 2 * SS_W, *Y = L + 3 * SS_W, *U = L + 4 * SS_W, *V = L + 5 * SS_W;
  uint8_t *Y2 = L + 6 * SS_W, *U2 = L + 7 * SS_W, *V2 = L + 8 * SS_W;
  // en-tête VIS
  m->ton(1900, 300); m->ton(1200, 10); m->ton(1900, 300); m->ton(1200, 30);
  int par = 0;
  for (int i = 0; i < 7; i++) { int b = (M.vis >> i) & 1; par ^= b; m->ton(b ? 1100 : 1300, 30); }
  m->ton(par ? 1100 : 1300, 30); m->ton(1200, 30);
  if (M.type == 1) m->ton(1200, M.sync);        // Scottie : top de départ
  int n = M.type == 4 ? M.lignes / 2 : M.lignes;
  for (int y = 0; y < n && m->ok && !(reel && sstvTxStop); y++) {
    if (reel) sstvTxLigne = M.type == 4 ? 2 * y : y;
    switch (M.type) {
      case 0:                                    // Martin : G B R
        ssTxRgb(y, M.lignes, R, G, B);
        m->ton(1200, M.sync); m->ton(1500, M.porch);
        m->scan(G, SS_W, M.scan); m->ton(1500, M.sep); m->scan(B, SS_W, M.scan); m->ton(1500, M.sep);
        m->scan(R, SS_W, M.scan); m->ton(1500, M.sep); break;
      case 1:                                    // Scottie : G B, top, R
        ssTxRgb(y, M.lignes, R, G, B);
        m->ton(1500, M.sep); m->scan(G, SS_W, M.scan); m->ton(1500, M.sep); m->scan(B, SS_W, M.scan);
        m->ton(1200, M.sync); m->ton(1500, M.porch); m->scan(R, SS_W, M.scan); break;
      case 2: {                                  // Robot 36 : Y, puis R-Y (paire) ou B-Y (impaire)
        ssTxRgb(y, M.lignes, R, G, B); ssTxYuv(R, G, B, Y, U, V);
        m->ton(1200, M.sync); m->ton(1500, M.porch); m->scan(Y, SS_W, M.scan);
        uint8_t c[SS_W / 2]; const uint8_t *s = (y & 1) ? U : V;
        for (int i = 0; i < SS_W / 2; i++) c[i] = (s[2 * i] + s[2 * i + 1]) / 2;
        m->ton((y & 1) ? 2300 : 1500, M.sep); m->ton(1900, 1.5f); m->scan(c, SS_W / 2, M.scan / 2); break; }
      case 3:                                    // Robot 72 : Y, R-Y, B-Y
        ssTxRgb(y, M.lignes, R, G, B); ssTxYuv(R, G, B, Y, U, V);
        m->ton(1200, M.sync); m->ton(1500, M.porch); m->scan(Y, SS_W, M.scan);
        m->ton(1500, M.sep); m->ton(1900, 1.5f); m->scan(V, SS_W, M.scan / 2);
        m->ton(2300, M.sep); m->ton(1900, 1.5f); m->scan(U, SS_W, M.scan / 2); break;
      default:                                   // PD : Y pair, R-Y, B-Y (moyennes), Y impair
        ssTxRgb(2 * y, M.lignes, R, G, B); ssTxYuv(R, G, B, Y, U, V);
        ssTxRgb(2 * y + 1, M.lignes, R, G, B); ssTxYuv(R, G, B, Y2, U2, V2);
        for (int x = 0; x < SS_W; x++) { V[x] = (V[x] + V2[x]) / 2; U[x] = (U[x] + U2[x]) / 2; }
        m->ton(1200, M.sync); m->ton(1500, M.porch);
        m->scan(Y, SS_W, M.scan); m->scan(V, SS_W, M.scan); m->scan(U, SS_W, M.scan); m->scan(Y2, SS_W, M.scan); break;
    }
  }
  m->ton(1500, 300);
}

// spectre de l'image qui serait émise (mode et image choisis), sans rien émettre
static bool sstvSpectreCalcule() {
  if (!sstvTxPrepare()) return false;
  SsMod *m = (SsMod *)heap_caps_malloc(sizeof(SsMod), MALLOC_CAP_SPIRAM);
  uint8_t *L = (uint8_t *)heap_caps_malloc(SS_W * 9, MALLOC_CAP_SPIRAM);
  bool ok = m && L;
  if (ok) {
    new (m) SsMod();
    m->sec = true; m->amp = 1; m->spec = sstvSpec;
    memset(sstvSpec, 0, sizeof(sstvSpec));
    ssTxCorps(m, L, SSTV_MODES[sstvTxMode], false);
  }
  if (m) heap_caps_free(m);
  if (L) heap_caps_free(L);
  return ok;
}

static void sstvTxTache(void *) {
  static bool table = false;
  if (!table) { for (int i = 0; i < 256; i++) aprsSin[i] = (int16_t)lroundf(32767 * sinf(i * 2 * (float)M_PI / 256)); table = true; }
  SsMod *m = (SsMod *)heap_caps_malloc(sizeof(SsMod), MALLOC_CAP_INTERNAL);
  uint8_t *L = (uint8_t *)heap_caps_malloc(SS_W * 9, MALLOC_CAP_SPIRAM);   // R G B Y U V (et une 2e ligne Y U V)
  bool ok = false;
  if (m && L) {
    new (m) SsMod();
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 6; cc.dma_frame_num = 240; cc.auto_clear = true;
    if (i2s_new_channel(&cc, &m->tx, nullptr) == ESP_OK) {
      i2s_pdm_tx_config_t pc = {};
#ifdef I2S_PDM_TX_SLOT_DAC_DEFAULT_CONFIG
      pc.clk_cfg = I2S_PDM_TX_CLK_DAC_DEFAULT_CONFIG(48000);
      pc.slot_cfg = I2S_PDM_TX_SLOT_DAC_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
#else
      pc.clk_cfg = I2S_PDM_TX_CLK_DEFAULT_CONFIG(48000);
      pc.slot_cfg = I2S_PDM_TX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
#endif
      pc.gpio_cfg.clk = I2S_GPIO_UNUSED;
      pc.gpio_cfg.dout = (gpio_num_t)PIN_AUDIO_TX;
#if SOC_I2S_PDM_MAX_TX_LINES > 1
      pc.gpio_cfg.dout2 = I2S_GPIO_UNUSED;
#endif
      if (i2s_channel_init_pdm_tx_mode(m->tx, &pc) == ESP_OK && i2s_channel_enable(m->tx) == ESP_OK) {
        m->amp = 0; m->ton(1900, 200);                // montée de l'émetteur
        m->amp = (int16_t)(26000L * constrain(auNiveau, 5, 100) / 100);
        ssTxCorps(m, L, SSTV_MODES[sstvTxMode], true);
        m->vide();
        int16_t z[240] = {0};
        for (int i = 0; i < 8; i++) { size_t w; i2s_channel_write(m->tx, z, sizeof(z), &w, 1000); }
        vTaskDelay(pdMS_TO_TICKS(30));
        ok = m->ok;
        i2s_channel_disable(m->tx);
      }
      i2s_del_channel(m->tx);
    }
  }
  if (m) heap_caps_free(m);
  if (L) heap_caps_free(L);
  pinMode(PIN_AUDIO_TX, INPUT);
  sstvTxEtat = ok ? 2 : 3;
  vTaskDelete(nullptr);
}
