// ft8.h – FT8 en réception (page « FT8 », touche des modes de la page principale) pour le Quansheng
// UV-K5 avec le firmware modifié (K5EXT3 ou plus : réception BLU USB, commande 0x060D).
//
// Le poste est réglé en USB sur la fréquence FT8 choisie (50,313 / 144,174 / 432,174 MHz) ; le son du
// haut-parleur arrive sur l'ADC de la carte (tâche audio, 9 600 Hz). Les échantillons sont pris au
// passage (macro autour de audio.h dans le .ino : audio.h n'est pas modifié) et rangés dans un anneau.
// Une tâche FT8 découpe le temps en tranches de 15 s alignées sur l'heure UTC (NTP), calcule la chute
// d'eau (FFT de 3 072 points, 2 × 2 suréchantillonnages) puis décode à la fin de chaque tranche avec
// ft8_lib (Kārlis Goba, licence MIT, dossier src/ft8 : recherche Costas, LDPC, CRC, messages).
// Validé sur PC avec les enregistrements de test de ft8_lib ramenés à 9 600 Hz et 12 bits : autant de
// décodages qu'à 12 000 Hz. Rapport S/B : estimé sur la chute d'eau (tons du message réencodé contre
// la médiane du bruit), ramené à 2 500 Hz comme WSJT-X (écart type environ 2 dB sur les essais).
#pragma once
extern "C" {
#include "src/ft8/decode.h"
#include "src/ft8/encode.h"
#include "src/ft8/message.h"
#include "src/ft8/monitor.h"
}
#include <sys/time.h>

static const uint32_t FT8_FREQ[] = {5031300, 14417400, 43217400};   // 10 Hz (fréquence du poste, USB)
static const char *const FT8_BANDE_L[] = {"50,313", "144,174", "432,174"};
static const int FT8_NB = 3;
static const int FT8_SR = 9600;                         // échantillons par seconde (tâche audio)
static const int FT8_RING = 1 << 16;                    // 6,8 s d'avance (pendant le décodage)
static const int FT8_NL = 120;                          // messages gardés

struct Ft8Ligne { time_t slot; int8_t snr; int8_t dt10; uint16_t hz; char msg[36]; };

// ft8Rx (échantillons pris) et ft8ForceRtty (rttyRxOn mis seulement pour le FT8) : déclarés dans le .ino
// ft8Mode : mode FT8 (page, poste en USB), déclaré dans le .ino (touches des modes)
static int ft8Bande = 1;
static bool ft8Lu = false;
static int16_t *ft8Ring = nullptr;
static volatile uint32_t ft8W = 0;
static Ft8Ligne *ft8L = nullptr;
static volatile int ft8N = 0;                           // messages au total (anneau de FT8_NL)
static volatile uint32_t ft8Gen = 0;
static volatile int ft8DernierNb = -1;                  // décodages de la dernière tranche
static volatile uint32_t ft8DernierMs = 0;              // durée du dernier décodage
static volatile time_t ft8DernierSlot = 0;
static char ft8Err[96] = "";
static TaskHandle_t ft8Tache = nullptr;
static portMUX_TYPE ft8Mux = portMUX_INITIALIZER_UNLOCKED;

// tâche audio : un échantillon (0 à 4095) — appelé par audio.h à la place de rttySample (macro du .ino)
static void ft8Sample(int v) { if (ft8Ring) { ft8Ring[ft8W & (FT8_RING - 1)] = (int16_t)v; ft8W = ft8W + 1; } }
static void ft8EtRttySample(int v) {
  if (ft8Rx) ft8Sample(v);
  if (!ft8ForceRtty) rttySample(v);
}

// ---------------------------------------------------------------- indicatifs abrégés (hachage)
struct Ft8H { char cs[12]; uint32_t h; };
static Ft8H *ft8Ht = nullptr;                           // 256 indicatifs, en PSRAM (la RAM interne sert au TLS)
static void ft8HAjout(const char *c, uint32_t h) {
  if (!ft8Ht) return;
  int i = (((h >> 12) & 0x3FF) * 23) % 256, n = 0;
  while (ft8Ht[i].cs[0] && n++ < 256) {
    if ((ft8Ht[i].h & 0x3FFFFF) == h && !strcmp(ft8Ht[i].cs, c)) { ft8Ht[i].h &= 0x3FFFFF; return; }
    i = (i + 1) % 256;
  }
  if (n >= 256) return;
  strncpy(ft8Ht[i].cs, c, 11); ft8Ht[i].cs[11] = 0; ft8Ht[i].h = h;
}
static bool ft8HCherche(ftx_callsign_hash_type_t t, uint32_t h, char *c) {
  if (!ft8Ht) { c[0] = 0; return false; }
  int sh = t == FTX_CALLSIGN_HASH_10_BITS ? 12 : t == FTX_CALLSIGN_HASH_12_BITS ? 10 : 0;
  int i = (((h >> (12 - sh)) & 0x3FF) * 23) % 256, n = 0;
  while (ft8Ht[i].cs[0] && n++ < 256) {
    if (((ft8Ht[i].h & 0x3FFFFF) >> sh) == h) { strcpy(c, ft8Ht[i].cs); return true; }
    i = (i + 1) % 256;
  }
  c[0] = 0; return false;
}
static void ft8HVieillir() {                            // indicatifs oubliés après 10 tranches sans eux
  if (!ft8Ht) return;
  for (int i = 0; i < 256; i++) if (ft8Ht[i].cs[0]) {
    uint8_t age = ft8Ht[i].h >> 24;
    if (age > 10) { ft8Ht[i].cs[0] = 0; ft8Ht[i].h = 0; }
    else ft8Ht[i].h = ((uint32_t)(age + 1) << 24) | (ft8Ht[i].h & 0x3FFFFF);
  }
}
static ftx_callsign_hash_interface_t ft8Hif = {ft8HCherche, ft8HAjout};

// ---------------------------------------------------------------- décodage d'une tranche
static float ft8Snr(const monitor_t *mon, const ftx_candidate_t *c, const ftx_message_t *m, float bruitLin) {
  const ftx_waterfall_t *wf = &mon->wf; uint8_t tons[79]; ft8_encode(m->payload, tons);
  double S = 0; int ns = 0;
  for (int k = 0; k < 79; k++) {
    int b = c->time_offset + k; if (b < 0 || b >= wf->num_blocks) continue;
    int idx = ((b * wf->time_osr + c->time_sub) * wf->freq_osr + c->freq_sub) * wf->num_bins + c->freq_offset + tons[k];
    S += powf(10, WF_ELEM_MAG(wf->mag[idx]) / 10); ns++;
  }
  if (!ns) return -30;
  S = S / ns - bruitLin; if (S < bruitLin * 0.01) S = bruitLin * 0.01;
  float e = 10 * log10f(S / bruitLin) - 10 * log10f(2500.0f / (1.5f / (mon->symbol_period * 2)));
  return 0.72f * e - 3.5f;                               // ajusté sur les enregistrements de test (WSJT-X)
}
static void ft8Decoder(monitor_t *mon, time_t slot) {
  uint32_t t0 = millis();
  const ftx_waterfall_t *wf = &mon->wf;
  static uint32_t *hist = nullptr;                      // bruit : médiane des niveaux de la chute d'eau (PSRAM)
  static ftx_candidate_t *cand = nullptr;
  if (!hist) hist = (uint32_t *)heap_caps_malloc(256 * 4, MALLOC_CAP_SPIRAM);
  if (!cand) cand = (ftx_candidate_t *)heap_caps_malloc(140 * sizeof(ftx_candidate_t), MALLOC_CAP_SPIRAM);
  if (!hist || !cand) return;
  memset(hist, 0, 256 * 4);
  int tot = wf->num_blocks * wf->block_stride;
  for (int i = 0; i < tot; i += 3) hist[wf->mag[i]]++;
  uint32_t moitie = tot / 6, cumul = 0; int med = 0;
  for (; med < 255 && cumul + hist[med] < moitie; med++) cumul += hist[med];
  float bruitLin = powf(10, WF_ELEM_MAG(med) / 10);
  int nc = ftx_find_candidates(wf, 140, cand, 10);
  uint16_t vus[50]; int nd = 0;
  for (int k = 0; k < nc && nd < 50; k++) {
    ftx_message_t m; ftx_decode_status_t st;
    vTaskDelay(1);                                      // décodage long (2 s) : le cœur 0 respire (chien de garde)
    if (!ftx_decode_candidate(wf, &cand[k], 25, &m, &st)) continue;
    bool dbl = false; for (int j = 0; j < nd; j++) if (vus[j] == m.hash) dbl = true;
    if (dbl) continue;
    vus[nd++] = m.hash;
    char txt[FTX_MAX_MESSAGE_LENGTH]; ftx_message_offsets_t off;
    if (ftx_message_decode(&m, &ft8Hif, txt, &off) != FTX_MESSAGE_RC_OK) continue;
    Ft8Ligne L;
    L.slot = slot;
    L.hz = (uint16_t)lroundf((mon->min_bin + cand[k].freq_offset + (float)cand[k].freq_sub / wf->freq_osr) / mon->symbol_period);
    float ts = (cand[k].time_offset + (float)cand[k].time_sub / wf->time_osr) * mon->symbol_period;
    L.dt10 = (int8_t)constrain(lroundf((ts - 0.65f) * 10), -99, 99);
    L.snr = (int8_t)constrain(lroundf(ft8Snr(mon, &cand[k], &m, bruitLin)), -30, 40);
    strncpy(L.msg, txt, sizeof(L.msg) - 1); L.msg[sizeof(L.msg) - 1] = 0;
    portENTER_CRITICAL(&ft8Mux);
    ft8L[ft8N % FT8_NL] = L; ft8N = ft8N + 1;
    portEXIT_CRITICAL(&ft8Mux);
  }
  ft8HVieillir();
  ft8DernierNb = nd; ft8DernierMs = millis() - t0; ft8DernierSlot = slot;
  ft8Gen = ft8Gen + 1;
  if (nd) logf("FT8 : %d message(s) \xC3\xA0 %02d:%02d:%02d UTC (d\xC3\xA9" "codage %lu ms).\n", nd,
               (int)(slot / 3600 % 24), (int)(slot / 60 % 60), (int)(slot % 60), (unsigned long)ft8DernierMs);
}

// ---------------------------------------------------------------- tâche FT8
static void ft8TacheFn(void *) {
  static monitor_t mon;
  monitor_config_t cfg = {200, 3000, FT8_SR, 2, 2, FTX_PROTOCOL_FT8};
  monitor_init(&mon, &cfg);
  float *frame = (float *)heap_caps_malloc(mon.block_size * sizeof(float), MALLOC_CAP_SPIRAM);
  time_t slot = 0; uint32_t pos = 0; bool actif = false, fait = false;
  for (;;) {
    if (!ft8Rx || !heureConnue()) { slot = 0; vTaskDelay(pdMS_TO_TICKS(100)); continue; }
    struct timeval tv; gettimeofday(&tv, nullptr);
    uint32_t w = ft8W;
    double now = tv.tv_sec + tv.tv_usec / 1e6;
    time_t s = (time_t)(floor(now / 15) * 15);
    if (s != slot) {                                    // nouvelle tranche : départ à son début
      slot = s; fait = false;
      double dans = now - (double)s;
      actif = dans < 5.0;                               // début encore dans l'anneau (6,8 s) : pris, même après un décodage
      pos = w - (uint32_t)lround(dans * FT8_SR);
      monitor_reset(&mon);
    }
    if (actif && !fait) {
      if ((uint32_t)(w - pos) > (uint32_t)(FT8_RING - mon.block_size)) { actif = false; continue; }   // retard : tranche perdue
      while ((int32_t)(w - pos) >= mon.block_size && mon.wf.num_blocks < mon.wf.max_blocks) {
        for (int i = 0; i < mon.block_size; i++) frame[i] = (ft8Ring[(pos + i) & (FT8_RING - 1)] - 2048) / 2048.0f;
        monitor_process(&mon, frame);
        pos += mon.block_size;
        vTaskDelay(1);
      }
      if (mon.wf.num_blocks >= mon.wf.max_blocks) { ft8Decoder(&mon, slot); fait = true; }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------------------------------------------------------------- carte des stations FT8
// Les messages qui portent un locator (« CQ F1ABC JN18 », « F4GSC F1ABC JN18 ») placent la station qui
// émet (l'indicatif juste avant le locator) au centre de son carré de 4 caractères ; ses messages
// suivants (reports, 73) la rafraîchissent. Carte azimutale équidistante centrée sur le QTH : les
// distances et les directions depuis la station sont justes ; pays de pays.h (couleurs de la vue de
// l'espace), cercles de distance, points colorés selon l'ancienneté.
struct Ft8Sta { char call[12]; char grid[5]; float la, lo, km, az; time_t vu; int8_t snr; uint16_t n; int16_t dep; };   // dep : index de DEPS (centre du carré), -1 hors France et Espagne
static const int FT8_NS = 150;
static Ft8Sta *ft8S = nullptr;
static int ft8SN = 0, ft8VuN = 0;
static bool ft8Carte = false;                           // page FT8 : carte (sinon liste)
static int ft8Zoom = 2;                                 // rayon affiché : 250, 500, 1 000, 2 000, 4 000, 10 000 km
static const int FT8_ZR[] = {250, 500, 1000, 2000, 4000, 10000};
static int ft8Choisie = -1;                             // station touchée
// deux cadres comme la page SAT : carte à gauche (cadre 6..322), tableau et volume à droite (cadre 328..794)
static const int FC_X0 = 14, FC_Y0 = 52, FC_W = 300, FC_H = 338;   // zone de la carte, dans le cadre de gauche
static const int FT_X0 = 342, FT_NL = 14;                 // tableau : colonne de gauche, lignes affichées
static int ft8Ordre[FT_NL];                             // stations des lignes du tableau (toucher : choisir)
static uint16_t *ft8Img = nullptr; static int ft8ImgZoom = -1; static float ft8ImgLa = 999, ft8ImgLo = 999;

static bool ft8Locator(const char *g) {                 // carré de 4 caractères (« RR73 » n'en est pas un)
  return strlen(g) == 4 && g[0] >= 'A' && g[0] <= 'R' && g[1] >= 'A' && g[1] <= 'R' && isdigit((unsigned char)g[2]) && isdigit((unsigned char)g[3]) && strcmp(g, "RR73");
}
static void ft8DistAz(float la1, float lo1, float la2, float lo2, float &km, float &az) {
  const float D = (float)M_PI / 180; float f1 = la1 * D, f2 = la2 * D, dl = (lo2 - lo1) * D;
  float c = sinf(f1) * sinf(f2) + cosf(f1) * cosf(f2) * cosf(dl);
  km = 6371.0f * acosf(fmaxf(-1, fminf(1, c)));
  az = atan2f(sinf(dl) * cosf(f2), cosf(f1) * sinf(f2) - sinf(f1) * cosf(f2) * cosf(dl)) / D;
  if (az < 0) az += 360;
}
static void ft8StaNote(const Ft8Ligne &L) {             // un message : station placée ou rafraîchie
  char m[36]; strncpy(m, L.msg, 35); m[35] = 0;
  char *tok[8]; int nt = 0;
  for (char *p = strtok(m, " "); p && nt < 8; p = strtok(nullptr, " ")) tok[nt++] = p;
  if (nt < 2) return;
  int ig = -1; for (int i = 1; i < nt; i++) if (ft8Locator(tok[i])) ig = i;
  const char *call = ig > 0 ? tok[ig - 1] : (nt >= 2 && strcmp(tok[0], "CQ") ? tok[1] : nullptr);   // sans locator : celui qui émet
  if (!call || call[0] == '<' || !strcmp(call, "CQ") || strlen(call) < 3 || strlen(call) > 11) return;
  int k = -1; for (int i = 0; i < ft8SN; i++) if (!strcmp(ft8S[i].call, call)) { k = i; break; }
  if (k < 0) {
    if (ig < 0) return;                                 // jamais vue avec un locator : pas de place sur la carte
    if (ft8SN < FT8_NS) k = ft8SN++;
    else { k = 0; for (int i = 1; i < ft8SN; i++) if (ft8S[i].vu < ft8S[k].vu) k = i; }   // la plus ancienne remplacée
    memset(&ft8S[k], 0, sizeof(Ft8Sta)); strcpy(ft8S[k].call, call);
  }
  Ft8Sta &S = ft8S[k];
  if (ig > 0) {
    const char *g = tok[ig]; strcpy(S.grid, g);
    S.lo = (g[0] - 'A') * 20 - 180 + (g[2] - '0') * 2 + 1;
    S.la = (g[1] - 'A') * 10 - 90 + (g[3] - '0') + 0.5f;
    ft8DistAz(k5QthLat, k5QthLon, S.la, S.lo, S.km, S.az);
    S.dep = depLocal(S.la, S.lo);                       // département du centre du carré (approché)
  }
  S.vu = L.slot; S.snr = L.snr; S.n++;
}
// fond : 2 France (images de la carte APRS), 3 départements (contours de la page APRS Départements)
static uint8_t ft8Fond = 2;
static int ft8ZMax() { return ft8Fond == 2 ? 1 : 3; }   // France : 2 échelles ; départements : 250 à 2 000 km
// fond « France » : images IGN de la carte APRS (carte_img.h), sans réseau : France entière, ou 200 km
// autour du QTH quand l'image locale correspond au locator ; même projection que la carte APRS,
// réduite pour tenir dans la zone de la carte FT8
static int ft8FrZ() { return ft8Zoom == 0 && CARTE_NZ > 1 && !strcasecmp(gLoc, CARTE_IMG_LOC) ? 1 : 0; }
static float ft8FrF() { return 294.0f / (CY1 - CY0 + 1); }   // échelle fixe : la France entière tient en 300 px
static void ft8FrXY(float la, float lo, float &x, float &y) {   // coordonnées dans l'image de la carte FT8
  CProj p = carteBase(ft8FrZ()); float f = ft8FrF();
  x = FC_W / 2.0f + (lo - p.lon0) * p.k * p.s * f; y = FC_H / 2.0f - (la - p.lat0) * p.s * f;
}
static void ft8FranceImage() {
  const int z = ft8FrZ(); const CarteImg &im = CARTE_IMG[z];
  const uint16_t MER = RGB(0x102230);
  const float inv = 1.0f / ft8FrF(), cx = FC_X0 + FC_W / 2.0f, cy = FC_Y0 + FC_H / 2.0f;
  int32_t dx = (int32_t)(inv * 65536);
  for (int y = FC_Y0; y < FC_Y0 + FC_H; y++) {
    int ry = (int)floorf(im.h / 2 + 0.5f + (y - cy) * inv);
    const uint8_t *L = (ry >= 0 && ry < im.h) ? carteLigneImg(z, ry) : nullptr;
    int32_t rx = (int32_t)((im.w / 2 + 0.5f + (FC_X0 - cx) * inv) * 65536);
    for (int x = FC_X0; x < FC_X0 + FC_W; x++, rx += dx) {
      int ix = rx >> 16;
      canvas[mapIdx(x, y)] = (L && rx >= 0 && ix < im.w) ? im.pal[L[ix] & 127] : MER;
    }
  }
}
static char ft8CarteErr[80] = "";
// fond « départements » : départements de France et provinces d'Espagne (contours de deps.h, ceux de la
// page APRS Départements) sur les pays, projection équirectangulaire centrée sur le QTH, sans réseau
static float ft8Kmpp() { return FT8_ZR[ft8Zoom] / (FC_H / 2.0f - 6); }
static void ft8DepXY(float la, float lo, float &x, float &y) {
  // centre de la vue : milieu de la France, rapproché du QTH juste assez pour qu'il reste visible
  const float ky = 111.2f / ft8Kmpp(), kx = cosf(k5QthLat * (float)M_PI / 180) * CK_SX * ky;
  const float mx = (FC_W / 2.0f - 24) / kx, my = (FC_H / 2.0f - 30) / ky;
  const float clo = constrain(2.4f, k5QthLon - mx, k5QthLon + mx), cla = constrain(46.6f, k5QthLat - my, k5QthLat + my);
  x = FC_W / 2.0f + (lo - clo) * kx; y = FC_H / 2.0f - (la - cla) * ky;
}
static uint8_t ft8DepLarg[DEP_NB];                      // largeur à l'écran (numéro affiché si assez large)
static void ft8DepsDessiner(uint16_t *img) {            // remplissage par lignes (pair-impair), puis limites
  static const int NP = sizeof(DEP_PTS) / sizeof(DEP_PTS[0]);
  float *px = (float *)heap_caps_malloc(NP * 4, MALLOC_CAP_SPIRAM), *py = (float *)heap_caps_malloc(NP * 4, MALLOC_CAP_SPIRAM);
  if (px && py) {
    for (int i = 0; i < NP; i++) ft8DepXY(41 + DEP_PTS[i][1] * 0.002f, -5.5f + DEP_PTS[i][0] * 0.002f, px[i], py[i]);
    for (int d = 0; d < DEP_NB; d++) {
      const DepInfo &dp = DEPS[d];
      float y0 = 1e9f, y1 = -1e9f, x0 = 1e9f, x1 = -1e9f;
      for (int r = dp.anneau; r < dp.anneau + dp.nAnneaux; r++)
        for (int i = DEP_ANNEAUX[r].deb; i < DEP_ANNEAUX[r].deb + DEP_ANNEAUX[r].n; i++) {
          y0 = fminf(y0, py[i]); y1 = fmaxf(y1, py[i]); x0 = fminf(x0, px[i]); x1 = fmaxf(x1, px[i]); }
      ft8DepLarg[d] = (uint8_t)fmaxf(0, fminf(255, x1 - x0));
      if (x1 < 0 || x0 >= FC_W || y1 < 0 || y0 >= FC_H) continue;   // hors de la vue
      const uint16_t c = sgMix(dp.coul, 0.62f);         // atténué : les stations ressortent
      for (int y = max((int)ceilf(y0 - 0.5f), 0); y <= min((int)floorf(y1 - 0.5f), FC_H - 1); y++) {
        float yc = y + 0.5f, xi[128]; int n = 0;
        for (int r = dp.anneau; r < dp.anneau + dp.nAnneaux; r++) {
          int a0 = DEP_ANNEAUX[r].deb, m = DEP_ANNEAUX[r].n;
          for (int i = 0; i < m; i++) {
            int a = a0 + i, b = a0 + (i + 1) % m;
            if ((py[a] <= yc) != (py[b] <= yc) && n < 128) xi[n++] = px[a] + (yc - py[a]) * (px[b] - px[a]) / (py[b] - py[a]);
          }
        }
        std::sort(xi, xi + n);
        for (int i = 0; i + 1 < n; i += 2) {
          int xa = max((int)ceilf(xi[i] - 0.5f), 0), xb = min((int)floorf(xi[i + 1] - 0.5f), FC_W - 1);
          for (int x = xa; x <= xb; x++) img[y * FC_W + x] = c;
        }
      }
      if ((d & 15) == 15) vTaskDelay(1);                // laisse respirer les autres tâches
    }
    const uint16_t bord = RGB(0x0A0E12);
    for (int r = 0; r < (int)(sizeof(DEP_ANNEAUX) / sizeof(DEP_ANNEAUX[0])); r++) {
      int a0 = DEP_ANNEAUX[r].deb, m = DEP_ANNEAUX[r].n;
      for (int i = 0; i < m; i++) {
        int a = a0 + i, b = a0 + (i + 1) % m;
        float ax = px[a], ay = py[a], bx = px[b], by = py[b];
        if ((ax < 0 && bx < 0) || (ax >= FC_W && bx >= FC_W) || (ay < 0 && by < 0) || (ay >= FC_H && by >= FC_H)) continue;
        int n = (int)ceilf(fmaxf(fabsf(bx - ax), fabsf(by - ay))) + 1;
        for (int k = 0; k <= n; k++) {
          int x = (int)floorf(ax + (bx - ax) * k / n), y = (int)floorf(ay + (by - ay) * k / n);
          if (x >= 0 && x < FC_W && y >= 0 && y < FC_H) img[y * FC_W + x] = bord;
        }
      }
    }
  } else snprintf(ft8CarteErr, sizeof(ft8CarteErr), "m\xC3\xA9moire PSRAM insuffisante pour les d\xC3\xA9partements : pays seuls");
  heap_caps_free(px); heap_caps_free(py);
}
static void ft8DepsNumeros() {                          // numéros des départements assez larges (pas les provinces)
  for (int d = 0; d < DEP_NB; d++) {
    if (DEPS[d].code[0] == 'E' || ft8DepLarg[d] < 18) continue;
    float x, y; ft8DepXY(41 + DEPS[d].ly * 0.002f, -5.5f + DEPS[d].lx * 0.002f, x, y);
    int w = textWidth(DEPS[d].code, 9);
    if (x - w / 2 < 2 || x + w / 2 > FC_W - 2 || y < 8 || y > FC_H - 26) continue;
    uint32_t c = DEPS[d].coul; int lum = (((c >> 16) & 255) * 30 + ((c >> 8) & 255) * 59 + (c & 255) * 11) / 100 * 62 / 100;
    text(FC_X0 + (int)x - w / 2, FC_Y0 + (int)y - 4, DEPS[d].code, 9, lum < 110 ? RGB(0xE6E8EB) : RGB(0x0C1012));
  }
}
static int ft8ImgFond = -1;
static bool ft8ProjImg(float la, float lo, float &x, float &y) {   // coordonnées dans l'image de la carte
  if (ft8Fond == 2) ft8FrXY(la, lo, x, y); else ft8DepXY(la, lo, x, y);
  return true;
}
static void ft8Destination(float km, float az, float &la, float &lo) {   // point à km et azimut du QTH
  const float D = (float)M_PI / 180, f1 = k5QthLat * D, c = km / 6371.0f, th = az * D;
  float f2 = asinf(sinf(f1) * cosf(c) + cosf(f1) * sinf(c) * cosf(th));
  la = f2 / D; lo = k5QthLon + atan2f(sinf(th) * sinf(c) * cosf(f1), cosf(c) - sinf(f1) * sinf(f2)) / D;
  lo = fmodf(lo + 540, 360) - 180;
}
// image du fond « départements » : mer, puis départements de France et provinces d'Espagne
static void ft8CarteRendre() {
  if (!ft8Img) ft8Img = (uint16_t *)heap_caps_malloc(FC_W * FC_H * 2, MALLOC_CAP_SPIRAM);
  if (!ft8Img) {
    snprintf(ft8CarteErr, sizeof(ft8CarteErr), "m\xC3\xA9moire PSRAM insuffisante pour la carte");
    return;
  }
  ft8CarteErr[0] = 0;
  const uint16_t MER = RGB(0x102230);                   // comme le fond France
  for (int i = 0; i < FC_W * FC_H; i++) ft8Img[i] = MER;
  ft8DepsDessiner(ft8Img);
  ft8ImgZoom = ft8Zoom; ft8ImgFond = ft8Fond; ft8ImgLa = k5QthLat; ft8ImgLo = k5QthLon;
}
static bool ft8StaXY(const Ft8Sta &S, float &x, float &y) {
  if (!ft8ProjImg(S.la, S.lo, x, y)) return false;
  x += FC_X0; y += FC_Y0;
  return x >= FC_X0 + 3 && x < FC_X0 + FC_W - 3 && y >= FC_Y0 + 3 && y < FC_Y0 + FC_H - 3;
}
static void drawFt8Carte() {
  if (!drawDynamic()) return;
  if (ft8Fond == 2) ft8FranceImage();                  // images de la carte APRS, sans réseau
  else if (!ft8Img || ft8ImgZoom != ft8Zoom || ft8ImgFond != ft8Fond || ft8ImgLa != k5QthLat || ft8ImgLo != k5QthLon) ft8CarteRendre();
  if (ft8Img && ft8Fond == 3) for (int j = 0; j < FC_H; j++) {          // ligne par ligne (écran éventuellement tourné de 180°)
    const uint16_t *src = ft8Img + j * FC_W;
    for (int i = 0; i < FC_W; i++) canvas[mapIdx(FC_X0 + i, FC_Y0 + j)] = src[i];
  }
  {                                                     // coins arrondis : la carte suit le cadre
    const int R = 9; const uint16_t V = RGB(0x050608);
    for (int j = 0; j < R; j++) for (int i = 0; i < R; i++) {
      float dx = R - i - 0.5f, dy = R - j - 0.5f;
      if (dx * dx + dy * dy <= R * R) continue;
      canvas[mapIdx(FC_X0 + i, FC_Y0 + j)] = V; canvas[mapIdx(FC_X0 + FC_W - 1 - i, FC_Y0 + j)] = V;
      canvas[mapIdx(FC_X0 + i, FC_Y0 + FC_H - 1 - j)] = V; canvas[mapIdx(FC_X0 + FC_W - 1 - i, FC_Y0 + FC_H - 1 - j)] = V;
    }
  }
  if (ft8Img && ft8Fond == 3 && ft8ImgFond == 3) ft8DepsNumeros();
  int pas = FT8_ZR[ft8Zoom] / (ft8Zoom >= 5 ? 2 : 4); char b[120];
  uint16_t cc = RGB(0xC8D2DC);                         // cercles de distance
  for (int r = pas; r <= FT8_ZR[ft8Zoom] * 1.6f && r < 19000; r += pas) {   // cercles de distance (vrais cercles sur la Terre)
    for (int a = 0; a < 720; a++) {
      float la, lo, x, y; ft8Destination((float)r, a * 0.5f, la, lo);
      if (!ft8ProjImg(la, lo, x, y)) continue;
      x += FC_X0; y += FC_Y0;
      if ((a & 3) < 2 && x >= FC_X0 && x < FC_X0 + FC_W && y >= FC_Y0 && y < FC_Y0 + FC_H - 20) fillRectA((int)x, (int)y, 1, 1, cc, 170);
    }
    float la, lo, x, y; ft8Destination((float)r, 0, la, lo);
    if (ft8ProjImg(la, lo, x, y) && y - 12 > 0) { snprintf(b, sizeof(b), "%d km", r); text(FC_X0 + (int)x + 4, FC_Y0 + (int)y - 12, b, 9, cc); }
  }
  time_t now = time(nullptr);
  for (int i = 0; i < ft8SN; i++) {                     // stations : les plus anciennes d'abord (les récentes dessus)
    const Ft8Sta &S = ft8S[i]; float x, y;
    if (!ft8StaXY(S, x, y)) continue;
    long age = now - S.vu;
    uint16_t c = age < 120 ? C_VERT : age < 900 ? C_AMBRE : RGB(0x9AA3AD);
    discAA(x, y, i == ft8Choisie ? 6 : 4, RGB(0x000000)); discAA(x, y, i == ft8Choisie ? 5 : 3, c);
    if (age < 1800 || i == ft8Choisie) text((int)x + 6, (int)y - 6, S.call, 9, i == ft8Choisie ? C_TEXTE : c);
  }
  { float qx, qy; ft8ProjImg(k5QthLat, k5QthLon, qx, qy); qx += FC_X0; qy += FC_Y0;   // ma station : losange ambre, comme sur la carte APRS
    if (qx > FC_X0 + 7 && qx < FC_X0 + FC_W - 7 && qy > FC_Y0 + 7 && qy < FC_Y0 + FC_H - 27) {
      triAA(qx - 7 * CK_SX, qy, qx, qy - 7, qx + 7 * CK_SX, qy, RGB(0x000000)); triAA(qx - 7 * CK_SX, qy, qx, qy + 7, qx + 7 * CK_SX, qy, RGB(0x000000));
      triAA(qx - 5 * CK_SX, qy, qx, qy - 5, qx + 5 * CK_SX, qy, C_AMBRE); triAA(qx - 5 * CK_SX, qy, qx, qy + 5, qx + 5 * CK_SX, qy, C_AMBRE);
      char moi[16]; { const char *c = APP_CALL; int k = 0; while (c[k] && c[k] != '-' && k < 15) { moi[k] = c[k]; k++; } moi[k] = 0; }
      if (moi[0]) text((int)qx + 8, (int)qy + 2, moi, 9, C_AMBRE);
    } }
  fillRectA(FC_X0, FC_Y0 + FC_H - 20, FC_W, 20, RGB(0x05080B), 200);   // ligne d'informations
  if (ft8Choisie >= 0 && ft8Choisie < ft8SN) {
    const Ft8Sta &S = ft8S[ft8Choisie];
    snprintf(b, sizeof(b), "%s  %s  \xC2\xB7  azimut %.0f\xC2\xB0  \xC2\xB7  %u message(s)", S.call, S.grid, S.az, S.n);
    text(FC_X0 + 6, FC_Y0 + FC_H - 16, b, 9, C_TEXTE);
  } else {
    if (ft8CarteErr[0]) snprintf(b, sizeof(b), "%s", ft8CarteErr);
    else snprintf(b, sizeof(b), "vert < 2 min  \xC2\xB7  ambre < 15 min  \xC2\xB7  losange : vous");
    text(FC_X0 + 6, FC_Y0 + FC_H - 16, b, 9, C_GRIS);
  }
  // tableau à droite : stations placées, les plus récentes d'abord
  static const int TX[] = {FT_X0, FT_X0 + 104, FT_X0 + 198, FT_X0 + 262, FT_X0 + 338, FT_X0 + 408};   // comme la liste APRS
  static const char *const TT[] = {"Station", "D\xC3\xA9partement", "Heure", "Distance", "Signal", "Infos"};
  for (int c = 0; c < 6; c++) text(TX[c], FC_Y0 + 6, TT[c], 9, C_GRIS);
  fillRectA(FT_X0 - 2, FC_Y0 + 20, 782 - FT_X0, 1, RGB(0x3A3F47), 200);
  int ord[FT8_NS], n = 0;
  for (int i = 0; i < ft8SN; i++) ord[n++] = i;
  std::sort(ord, ord + n, [](int a, int b) { return ft8S[a].vu != ft8S[b].vu ? ft8S[a].vu > ft8S[b].vu : ft8S[a].snr > ft8S[b].snr; });
  for (int k = 0; k < FT_NL; k++) ft8Ordre[k] = k < n ? ord[k] : -1;
  if (!n) { text(FT_X0, FC_Y0 + 30, "Aucune station plac\xC3\xA9" "e.", 1, C_GRIS);
            text(FT_X0, FC_Y0 + 50, "Il faut un message avec locator (un CQ).", 9, C_GRIS); }
  for (int k = 0; k < n && k < FT_NL; k++) {
    const Ft8Sta &S = ft8S[ord[k]]; int y = FC_Y0 + 26 + k * 18;
    if (k == FT_NL - 1 && n > FT_NL) { snprintf(b, sizeof(b), "+ %d autres", n - FT_NL + 1); text(TX[0], y + 2, b, 9, C_GRIS); ft8Ordre[k] = -1; break; }
    long age = now - S.vu;
    uint16_t c = age < 120 ? C_VERT : age < 900 ? C_AMBRE : RGB(0x9AA3AD);
    if (ord[k] == ft8Choisie) fillRectA(FT_X0 - 3, y - 2, 782 - FT_X0, 18, RGB(0x4A3A18), 220);
    text(TX[0], y, S.call, 1, c);
    text(TX[1], y + 2, S.dep >= 0 ? DEPS[S.dep].code : "\xE2\x80\x94", 9, S.dep >= 0 ? C_TEXTE : C_GRIS);
    struct tm lt; time_t v = S.vu; localtime_r(&v, &lt);
    snprintf(b, sizeof(b), "%02d:%02d", lt.tm_hour, lt.tm_min); text(TX[2], y + 2, b, 9, C_TEXTE);
    snprintf(b, sizeof(b), "%.0f km", S.km); text(TX[3], y + 2, b, 9, C_TEXTE);
    snprintf(b, sizeof(b), "%+d dB", S.snr);
    text(TX[4], y + 2, b, 9, S.snr >= -5 ? C_VERT : S.snr >= -15 ? C_TEXTE : C_AMBRE);
    text(TX[5], y + 2, S.grid, 9, RGB(0xB8BEC6));        // locator
  }
  snprintf(b, sizeof(b), "%d station(s)  \xC2\xB7  d\xC3\xA9p. : centre du carr\xC3\xA9 locator", n);
  text(FT_X0, FC_Y0 + 26 + FT_NL * 18 + 4, b, 9, C_GRIS);
  drawNiveauAudio(FT_X0, 372, 440, false);            // volume du poste et S/B, comme la page SAT
}


// ---------------------------------------------------------------- marche / arrêt
static void ft8Lire() {
  if (ft8Lu) return;
  ft8Lu = true;
  ft8Bande = constrain(prefs.getUChar("ft8B", 1), 0, FT8_NB - 1);
  ft8Zoom = constrain(prefs.getUChar("ft8Z", 2), 0, 5);
  ft8Fond = prefs.getUChar("ft8F", 2) == 3 ? 3 : 2;   // anciens fonds OSM et pays : France
  if (ft8Zoom > ft8ZMax()) ft8Zoom = ft8ZMax();
  if (fsOk && LittleFS.exists("/osm")) {                // tuiles OpenStreetMap des versions 9.99 à 10.16 : place rendue
    int n = 0;
    for (int passe = 0; passe < 40; passe++) {
      String noms[32]; int k = 0;
      File d = LittleFS.open("/osm"); if (!d) break;
      for (File f = d.openNextFile(); f && k < 32; f = d.openNextFile()) noms[k++] = String("/osm/") + f.name();
      d.close();
      if (!k) break;
      for (int i = 0; i < k; i++) if (LittleFS.remove(noms[i])) n++;
    }
    LittleFS.rmdir("/osm");
    logf("FT8 : cache OpenStreetMap supprim\xC3\xA9 (%d tuiles).\n", n);
  }
}
static bool ft8Preparer() {
  if (!ft8Ring) ft8Ring = (int16_t *)heap_caps_calloc(FT8_RING, sizeof(int16_t), MALLOC_CAP_SPIRAM);
  if (!ft8S) ft8S = (Ft8Sta *)heap_caps_calloc(FT8_NS, sizeof(Ft8Sta), MALLOC_CAP_SPIRAM);
  if (!ft8Ht) ft8Ht = (Ft8H *)heap_caps_calloc(256, sizeof(Ft8H), MALLOC_CAP_SPIRAM);
  if (!ft8S) return false;
  if (!ft8L) ft8L = (Ft8Ligne *)heap_caps_calloc(FT8_NL, sizeof(Ft8Ligne), MALLOC_CAP_SPIRAM);
  if (!ft8Ring || !ft8L) return false;
  if (!ft8Tache && xTaskCreatePinnedToCoreWithCaps(ft8TacheFn, "ft8", 16384, nullptr, 1, &ft8Tache, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
    ft8Tache = nullptr; return false;
  }
  return true;
}
static void ft8AudioMarche(bool m) {
  if (m) {
    ft8Rx = true;
    if (!rttyRxOn) { ft8ForceRtty = true; rttyRxDemarre(); }
  } else {
    ft8Rx = false;
    if (ft8ForceRtty) { rttyRxOn = false; ft8ForceRtty = false; }
  }
}
static void ft8Arreter(bool poste) {                    // poste : le poste redémarre (reprend ses réglages)
  if (!ft8Mode) return;
  ft8Mode = false; ft8AudioMarche(false);
  if (poste) k5Ft8Dem = 2; else k5Ft8Actif = false;
  logf("FT8 : arr\xC3\xAAt.\n");
}
// entrée en APRS, SSTV, RTTY ou SAT : le FT8 est d'abord arrêté (le poste redémarre en VFO, puis il est
// relu) ; la touche est à refaire ensuite, comme après le mode SAT
static bool ft8Refuse() {
  if (ft8Mode) ft8Arreter(true);
  if (k5Ft8Dem != 2 && !k5Ft8Actif) return false;
  setStatus("MODE FT8 ARR\xC3\x8AT\xC3\x89 : R\xC3\x89" "ESSAYER APR\xC3\x88S LA RELECTURE DU POSTE", C_AMBRE);
  return true;
}
static bool ft8Entrer() {
  ft8Lire();
  if (ft8Mode) return true;
  if (modele != M_QUANSHENG) { setStatus("FT8 : POSTE QUANSHENG SEULEMENT", C_AMBRE); return false; }
  if (!form.ok) { setStatus("LIRE D'ABORD LE POSTE (CONNEXION)", C_AMBRE); return false; }
  if (busy()) { setStatus("\xC3\x89" "CHANGE EN COURS : R\xC3\x89" "ESSAYER", C_AMBRE); return false; }
  if (txOn) { setStatus("REPASSER D'ABORD EN R\xC3\x89" "CEPTION", C_AMBRE); return false; }
  if (!heureConnue()) { setStatus("FT8 : HEURE PAS ENCORE CONNUE (R\xC3\x89SEAU)", C_AMBRE); return false; }
  if (k5ExtVer && !k5ExtA(0x060D)) { setStatus("FT8 : PROGRAMMER LE FIRMWARE OEFW-K5EXT10 (BLU) DANS LE POSTE", C_AMBRE); return false; }
  if (satActif()) satQuitter();                         // un mode à la fois
  if (aprsMode) { aprsModeBascule(true); if (aprsMode) return false; }
  if (sstvMode) { sstvModeBascule(true); if (sstvMode) return false; }
  if (rttyMode) { rttyModeBascule(true); if (rttyMode) return false; }
  specOn = false;
  if (!ft8Preparer()) { setStatus("FT8 : M\xC3\x89MOIRE INSUFFISANTE", C_ROUGE); return false; }
  ft8Err[0] = 0;
  k5Ft8Freq = FT8_FREQ[ft8Bande]; k5Ft8Dem = 1;
  ft8Mode = true; ft8AudioMarche(true);
  setStatus(String("\x01" "FT8 : poste en USB sur ") + FT8_BANDE_L[ft8Bande] + " MHz, d\xC3\xA9" "codage toutes les 15 s", C_VERT);
  logf("FT8 : %s MHz USB.\n", FT8_BANDE_L[ft8Bande]);
  return true;
}
// boucle de l'écran : un autre mode lancé pendant le FT8 le remplace (sans redémarrer le poste)
static void ft8Boucle() {
  if (!ft8Mode) return;
  if (aprsMode || sstvMode || rttyMode || satActif() || specOn) ft8Arreter(false);
  static uint32_t vu = 0;
  if (ft8Gen != vu) {                                   // nouvelle tranche : stations placées ou rafraîchies
    vu = ft8Gen;
    int n = ft8N; if (n - ft8VuN > FT8_NL) ft8VuN = n - FT8_NL;
    for (; ft8VuN < n; ft8VuN++) { Ft8Ligne L; portENTER_CRITICAL(&ft8Mux); L = ft8L[ft8VuN % FT8_NL]; portEXIT_CRITICAL(&ft8Mux); if (ft8S) ft8StaNote(L); }
    if (page == P_FT8) needDraw = true;
  }
  static uint32_t tSec = 0;                             // barre de la tranche : une fois par seconde
  if (page == P_FT8 && millis() - tSec > 1000) { tSec = millis(); needDraw = true; }
  if (k5Ft8Msg[0]) { strncpy(ft8Err, (const char *)k5Ft8Msg, sizeof(ft8Err) - 1); k5Ft8Msg[0] = 0; ft8Arreter(false); needDraw = true; }
}


// ---------------------------------------------------------------- page
static void drawFt8Page() {
  ft8Lire();
  char b[96];
  snprintf(b, sizeof(b), "FT8 \xC2\xB7 %s MHz USB", FT8_BANDE_L[ft8Bande]);
  drawHeader(b);
  if (ft8Carte) { lcdFrame(6, 44, 316, 354); lcdFrame(328, 44, 466, 354); }   // comme la page SAT
  else lcdFrame(6, 44, 788, 302);
  if (ft8Carte) drawFt8Carte();
  else if (drawDynamic()) {
    // tranche en cours (UTC) et dernier décodage
    struct timeval tv; gettimeofday(&tv, nullptr);
    int dans = heureConnue() ? (int)(tv.tv_sec % 15) : 0;
    fillRectA(16, 54, 150, 8, RGB(0x1C2630), 255);
    if (ft8Mode) fillRectA(16, 54, 150 * dans / 15, 8, C_AMBRE, 255);
    time_t t = tv.tv_sec;
    snprintf(b, sizeof(b), "%02d:%02d:%02d UTC", (int)(t / 3600 % 24), (int)(t / 60 % 60), (int)(t % 60));
    text(176, 50, b, 1, C_TEXTE);
    if (ft8Err[0]) text(300, 50, ft8Err, 1, C_ROUGE);
    else if (!ft8Mode) text(300, 50, "arr\xC3\xAAt\xC3\xA9 : Retour, puis la touche FT8 de la page principale pour relancer", 1, C_GRIS);
    else if (ft8DernierNb < 0) text(300, 50, "premi\xC3\xA8re tranche en cours\xE2\x80\xA6", 1, C_GRIS);
    else { snprintf(b, sizeof(b), "derni\xC3\xA8re tranche : %d message(s), d\xC3\xA9" "codage %.1f s", (int)ft8DernierNb, ft8DernierMs / 1000.0f); text(300, 50, b, 1, C_GRIS); }
    // en-têtes et messages (les plus récents en haut)
    static const int CX[] = {16, 96, 140, 196, 260};
    static const char *const CT[] = {"UTC", "dB", "DT", "Hz", "Message"};
    for (int c = 0; c < 5; c++) text(CX[c], 72, CT[c], 9, C_GRIS);
    fillRectA(12, 86, 776, 1, RGB(0x2E333B), 255);
    char moi[16]; { const char *c = APP_CALL; int k = 0; while (c[k] && c[k] != '-' && k < 15) { moi[k] = c[k]; k++; } moi[k] = 0; }
    int n = ft8N, rangs = 10;
    for (int r = 0; r < rangs && r < n && r < FT8_NL; r++) {
      Ft8Ligne L;
      portENTER_CRITICAL(&ft8Mux); L = ft8L[(n - 1 - r) % FT8_NL]; portEXIT_CRITICAL(&ft8Mux);
      int y = 92 + r * 22;
      bool pourMoi = moi[0] && strstr(L.msg, moi), cq = !strncmp(L.msg, "CQ ", 3);
      if (pourMoi) fillRectA(12, y - 2, 776, 21, RGB(0x3A1A14), 255);
      else if (r > 0) { Ft8Ligne P; portENTER_CRITICAL(&ft8Mux); P = ft8L[(n - r) % FT8_NL]; portEXIT_CRITICAL(&ft8Mux);
                        if (P.slot != L.slot) fillRectA(12, y - 2, 776, 1, RGB(0x2A3440), 255); }
      uint16_t c = pourMoi ? C_ROUGE : cq ? C_VERT : C_TEXTE;
      snprintf(b, sizeof(b), "%02d%02d%02d", (int)(L.slot / 3600 % 24), (int)(L.slot / 60 % 60), (int)(L.slot % 60)); text(CX[0], y, b, 1, C_GRIS);
      snprintf(b, sizeof(b), "%+d", L.snr); text(CX[1], y, b, 1, c);
      snprintf(b, sizeof(b), "%.1f", L.dt10 / 10.0f); text(CX[2], y, b, 1, C_GRIS);
      snprintf(b, sizeof(b), "%d", L.hz); text(CX[3], y, b, 1, C_GRIS);
      text(CX[4], y, L.msg, 1, c);
    }
    if (!n) textC(12, 150, 776, 40, ft8Mode ? "en attente des premiers messages\xE2\x80\xA6" : "aucun message", 2, C_GRIS);
    text(16, 330, "vert : appel g\xC3\xA9n\xC3\xA9ral (CQ)  \xC2\xB7  rouge : message pour vous", 9, C_GRIS);
  }
  if (!ft8Carte) drawNiveauAudio(16, 352, 768);
  // pas de touche Démarrer / Arrêter : la touche FT8 de la page principale démarre, Retour arrête
  snprintf(b, sizeof(b), "%s MHz", FT8_BANDE_L[ft8Bande]);
  colorBtn(8, 404, 150, 44, b, B_FT8_BANDE, BT_AMBRE, 1);
  btn(162, 404, 100, 44, "Effacer", B_FT8_EFF, false, false, false, 1);
  btn(266, 404, 100, 44, ft8Carte ? "Liste" : "Carte", B_FT8_CARTE, ft8Carte, false, false, 1);
  btn(370, 404, 78, 44, "-", B_FT8_ZM, false, false, !ft8Carte || ft8Zoom >= ft8ZMax(), 3);   // France : 200 km ou France entière   // zoom arrière : rayon plus grand
  btn(452, 404, 78, 44, "+", B_FT8_ZP, false, false, !ft8Carte || ft8Zoom <= 0, 3);   // zoom avant
  if (ft8Carte) {
    addHit(FC_X0, FC_Y0, FC_W, FC_H - 20, B_FT8_ZONE);
    addHit(FT_X0 - 4, FC_Y0 + 24, 782 - FT_X0, FT_NL * 18, B_FT8_LISTE);   // lignes du tableau
    colorBtn(FC_X0 + FC_W - 112, FC_Y0 + 6, 106, 26, ft8Fond == 3 ? "Fond : d\xC3\xA9pts" : "Fond : France", B_FT8_FOND, BT_BLEU, 9);   // après la zone : prioritaire
  }
  rfAgcBtn(536, 404, 78, 44);                           // AGC et gain du poste (k5page.h)
  rfGainBtn(618, 404, 74, 44);
  btn(696, 404, 96, 44, "Retour", B_BACK, false, false, false, 1);
}
static bool ft8Bouton(int id) {
  switch (id) {
    case B_FT8: ft8Entrer(); page = P_FT8; return true;  // ouvre la page et lance le FT8 (sinon la page dit pourquoi)
    case B_FT8_MARCHE: if (ft8Mode) ft8Arreter(true); else ft8Entrer(); return true;
    case B_BACK:                                        // page FT8 : Retour arrête le FT8 (le poste redémarre en VFO)
      if (page != P_FT8) return false;
      ft8Arreter(true); ft8Choisie = -1; page = P_VFO; return true;
    case B_FT8_BANDE:
      ft8Lire(); ft8Bande = (ft8Bande + 1) % FT8_NB; prefs.putUChar("ft8B", ft8Bande);
      if (ft8Mode) { k5Ft8Freq = FT8_FREQ[ft8Bande]; k5Ft8Dem = 1; }
      pageCacheVider(P_FT8);
      return true;
    case B_FT8_EFF: portENTER_CRITICAL(&ft8Mux); ft8N = 0; portEXIT_CRITICAL(&ft8Mux); ft8VuN = 0; ft8SN = 0; ft8Choisie = -1; ft8DernierNb = -1; return true;
    case B_FT8_CARTE: ft8Carte = !ft8Carte; ft8Choisie = -1; pageCacheVider(P_FT8); return true;
    case B_FT8_FOND:
      ft8Fond = ft8Fond == 2 ? 3 : 2; prefs.putUChar("ft8F", ft8Fond); ft8Choisie = -1;
      if (ft8Zoom > ft8ZMax()) ft8Zoom = ft8ZMax();     // France : deux échelles ; départements : quatre
      pageCacheVider(P_FT8); return true;   // France <-> départements
    case B_FT8_ZM: if (ft8Zoom < ft8ZMax()) { ft8Zoom++; prefs.putUChar("ft8Z", ft8Zoom); } pageCacheVider(P_FT8); return true;
    case B_FT8_ZP: if (ft8Zoom > 0) { ft8Zoom--; prefs.putUChar("ft8Z", ft8Zoom); } pageCacheVider(P_FT8); return true;
    case B_FT8_LISTE: {                                 // ligne du tableau touchée : station choisie (encore : aucune)
      int k = (tapY - (FC_Y0 + 24)) / 18;
      if (k >= 0 && k < FT_NL && ft8Ordre[k] >= 0) ft8Choisie = ft8Choisie == ft8Ordre[k] ? -1 : ft8Ordre[k];
      return true;
    }
    case B_FT8_ZONE: {                                  // station la plus proche du doigt (35 px au plus)
      int best = -1; float bd = 35 * 35;
      for (int i = 0; i < ft8SN; i++) { float x, y; if (!ft8StaXY(ft8S[i], x, y)) continue; float d = (x - tapX) * (x - tapX) + (y - tapY) * (y - tapY); if (d < bd) { bd = d; best = i; } }
      ft8Choisie = best; return true;
    }
  }
  return false;
}

// PSRAM rendue pour une grande allocation (copie d'écran…) : image de la carte FT8, hors de la page FT8
// (refaite à la prochaine ouverture de la carte)
static void psramLibererModules() {
  if (page != P_FT8 && ft8Img) { heap_caps_free(ft8Img); ft8Img = nullptr; ft8ImgZoom = -1; }
}
