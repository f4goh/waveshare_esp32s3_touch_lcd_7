// k5spectre.h – analyseur de spectre (page « Spectre », touche à côté de Scan) pour le Quansheng UV-K5
// avec le firmware modifié OEFW-K5EXT10 (commande étendue 0x060F SCAN : le poste balaie lui-même jusqu'à
// 128 points par demande et renvoie le niveau de chaque point, en dB).
//
// Réglages : centre (fréquence du poste, ou déplacé par ◀ ▶ / « Centrer » sur le marqueur), plage de
// balayage (50 kHz à 50 MHz), pas (2,5 à 500 kHz), résolution (filtre du récepteur 25 ou 12,5 kHz),
// vitesse (attente par point 1, 3 ou 8 ms). Affichage : courbe, maximum gardé, chute d'eau (waterfall).
// Toucher la courbe : marqueur (fréquence et niveau). « Régler » met le poste sur le marqueur.
// Pendant le balayage, le son du poste est coupé ; le poste revient sur sa fréquence à chaque fin.
#pragma once

static const uint32_t SPEC_PLAGE[] = {5000, 10000, 20000, 50000, 100000, 200000, 500000, 1000000, 2000000, 5000000};   // 10 Hz
static const char *const SPEC_PLAGE_L[] = {"50 kHz", "100 kHz", "200 kHz", "500 kHz", "1 MHz", "2 MHz", "5 MHz", "10 MHz", "20 MHz", "50 MHz"};
static const uint16_t SPEC_PAS[] = {250, 500, 625, 1000, 1250, 2500, 5000, 10000, 25000, 50000};                        // 10 Hz
static const char *const SPEC_PAS_L[] = {"2,5 kHz", "5 kHz", "6,25 kHz", "10 kHz", "12,5 kHz", "25 kHz", "50 kHz", "100 kHz", "250 kHz", "500 kHz"};
static const uint8_t SPEC_ATT[] = {10, 30, 80};                                                                       // 100 µs
static const char *const SPEC_ATT_L[] = {"rapide", "normale", "pr\xC3\xA9" "cise"};
static const int SPEC_NPL = 10, SPEC_NPS = 10;

static const int SP_X0 = 56, SP_W = 730, SP_Y0 = 54, SP_H = 170;   // courbe : -40 dBm en haut, -140 dBm en bas
static const int SP_WY0 = 244, SP_WH = 80;                           // chute d'eau
static const int SPEC_NMAX = SP_W;                                   // points au plus (un par pixel)

static bool specOn = false;                            // balayage en cours (page Spectre seulement)
static bool specLu = false;
static int specPl = 5, specPs = 4, specAt = 1;          // 2 MHz, 12,5 kHz, normale
static uint8_t specBw = 0;                             // 0 : 25 kHz, 1 : 12,5 kHz
static bool specMax = true;                            // maximum gardé
static volatile uint32_t specCentre = 0;               // 10 Hz ; 0 : fréquence du poste (lue au départ)
static uint32_t specMarq = 0;                          // marqueur (10 Hz), 0 : aucun
static char specErr[96] = "";

// rempli par la tâche radio
static uint8_t *specCour = nullptr, *specAff = nullptr;   // PSRAM (la RAM interne sert au TLS)
static volatile int specAffN = 0;
static volatile uint32_t specAffDebut = 0, specAffPas = 0, specDuree = 0;
static volatile uint32_t specGen = 0;

// pour l'écran
static uint8_t *specCol = nullptr, *specColMax = nullptr;
static bool specMem() {
  if (!specCour) specCour = (uint8_t *)heap_caps_calloc(SPEC_NMAX, 1, MALLOC_CAP_SPIRAM);
  if (!specAff) specAff = (uint8_t *)heap_caps_calloc(SPEC_NMAX, 1, MALLOC_CAP_SPIRAM);
  if (!specCol) specCol = (uint8_t *)heap_caps_calloc(SP_W, 1, MALLOC_CAP_SPIRAM);
  if (!specColMax) specColMax = (uint8_t *)heap_caps_calloc(SP_W, 1, MALLOC_CAP_SPIRAM);
  return specCour && specAff && specCol && specColMax;
}
static uint8_t *specChute = nullptr;                   // SP_WH lignes de SP_W (PSRAM), anneau
static int specChuteHaut = 0, specChuteN = 0;
static uint32_t specVuGen = 0, specCle = 0;

static void specLire() {
  if (specLu) return;
  specLu = true;
  specPl = constrain(prefs.getUChar("spPl", 5), 0, SPEC_NPL - 1);
  specPs = constrain(prefs.getUChar("spPs", 4), 0, SPEC_NPS - 1);
  specAt = constrain(prefs.getUChar("spAt", 1), 0, 2);
  specBw = prefs.getUChar("spBw", 0) ? 1 : 0;
  specMax = prefs.getBool("spMx", true);
}
static void specEnregistrer() {
  prefs.putUChar("spPl", specPl); prefs.putUChar("spPs", specPs); prefs.putUChar("spAt", specAt);
  prefs.putUChar("spBw", specBw); prefs.putBool("spMx", specMax);
}
static int specPoints(int pl, int ps) { return (int)(SPEC_PLAGE[pl] / SPEC_PAS[ps]) + 1; }
static bool specPasValable(int pl, int ps) { int n = specPoints(pl, ps); return n >= 11 && n <= SPEC_NMAX; }
static void specAjusterPas() {                         // plage changée : pas le plus proche qui convient
  while (specPs < SPEC_NPS - 1 && specPoints(specPl, specPs) > SPEC_NMAX) specPs++;
  while (specPs > 0 && specPoints(specPl, specPs) < 11) specPs--;
}
static void specMhz(uint32_t f, char *o, int n) { snprintf(o, n, "%lu.%04lu", (unsigned long)(f / 100000), (unsigned long)(f % 100000 / 10)); }

// ---------------------------------------------------------------- tâche radio
static uint32_t specSansRep = 0;
// K5EXT8 : la demande est acceptée tout de suite (statut 4), le poste balaie au tick suivant et envoie une
// seconde réponse 0x0610 avec les points ; K5EXT4 à 7 répondaient directement avec les points
static int specAttendre(uint32_t ms) {
  uint32_t m0 = millis();
  for (;;) {
    int32_t left = (int32_t)ms - (int32_t)(millis() - m0);
    if (left <= 0) return K5X_AUCUNE;
    int r = k5Recv(left);
    if (r < 0) return K5X_AUCUNE;
    if (r >= 8 && (k5Rx[0] | (k5Rx[1] << 8)) == 0x0610) { k5ExtN = r - 8; return k5Rx[4]; }
  }
}
static bool specTacheActive() { return specOn && page == P_SPEC; }
static void specPas() {
  if (!specTacheActive()) return;
  if (!specMem()) { strcpy(specErr, "m\xC3\xA9moire PSRAM insuffisante"); specOn = false; return; }
  if (k5DopActif || k5DopDemande) { strcpy(specErr, "suivi satellite en cours : l'arr\xC3\xAAter d'abord (page SAT)"); specOn = false; return; }
  if (k5EnEmission()) return;
  if (!k5Session()) { snprintf(specErr, sizeof(specErr), "poste muet : %.70s", radioErr); specOn = false; return; }
  if (!k5ExtA(0x060F)) {
    snprintf(specErr, sizeof(specErr), "firmware %.20s : programmer OEFW-K5EXT10 dans le poste (page web /k5)", k5Fw);
    specOn = false; return;
  }
  if (!specCentre) {                                   // centre : fréquence du poste
    K5Etat e;
    if (k5Etat(e) && e.rx) specCentre = e.rx;
    else { strcpy(specErr, "fr\xC3\xA9quence du poste illisible"); specOn = false; return; }
  }
  const uint32_t pas = SPEC_PAS[specPs];
  int n = min(specPoints(specPl, specPs), SPEC_NMAX);
  uint32_t c = specCentre, demi = (uint32_t)(n - 1) / 2 * pas;
  uint32_t debut = c > demi + 1800000 ? c - demi : 1800000;
  if (debut + (uint32_t)(n - 1) * pas > 130000000) debut = 130000000 - (uint32_t)(n - 1) * pas;
  const uint8_t att = SPEC_ATT[specAt], bw = specBw;
  uint32_t t0 = millis();
  for (int off = 0; off < n;) {
    if (!specTacheActive() || k5EnEmission()) return;
    int k = min(64, n - off);                          // 64 points par demande
    uint8_t p[9]; uint32_t d = debut + (uint32_t)off * pas; uint16_t ps = (uint16_t)pas;
    memcpy(p, &d, 4); memcpy(p + 4, &ps, 2); p[6] = (uint8_t)k; p[7] = att; p[8] = bw;
    k5ExtN = 0;
    uint32_t tc = millis(), lim = 500 + (uint32_t)k * (att / 10 + 8);   // marge : un point coûte l'attente + quelques ms
    int st = k5Ext(0x060F, p, 9, 300);
    if (st == K5X_DIFFERE || st == K5X_AUCUNE) st = specAttendre(lim);   // K5EXT8+ : seconde réponse avec les points (même si l'accusé s'est perdu)
    static bool dureeNotee = false;
    if (st == K5X_OK && k5ExtN >= k && !dureeNotee) { dureeNotee = true; logf("Spectre : %d points mesur\xC3\xA9s en %lu ms par le poste.\n", k, (unsigned long)(millis() - tc)); }
    if (st != K5X_OK || k5ExtN < k) {
      if (st == K5X_AUCUNE) k5Recv(1500);              // réponse en retard : avalée avant la demande suivante
      logf("Spectre : balayage %lu.%05lu MHz, %d points : statut %d, %d octets re\xC3\xA7us.\n", (unsigned long)(d / 100000), (unsigned long)(d % 100000), k, st, k5ExtN);
      if (++specSansRep >= 3) {
        snprintf(specErr, sizeof(specErr), st < 0 ? "pas de r\xC3\xA9ponse du poste au balayage" : "balayage refus\xC3\xA9 par le poste (statut %d)", st);
        specOn = false; specSansRep = 0; k5SessionOk = false;
      }
      return;
    }
    specSansRep = 0;
    memcpy(specCour + off, k5Rx + 8, k);
    off += k;
  }
  memcpy(specAff, specCour, n);
  specAffN = n; specAffDebut = debut; specAffPas = pas; specDuree = millis() - t0;
  specGen = specGen + 1;
}

// ---------------------------------------------------------------- écran
static uint16_t specCouleur(int v) {                   // chute d'eau : -135 dBm noir-bleu ... -60 dBm rouge
  float t = constrain((v - 25) / 75.0f, 0.0f, 1.0f);   // v = dBm + 160
  static const uint32_t P[] = {0x05070C, 0x0B2A6E, 0x0F7FB8, 0x3CCB5A, 0xF5D02A, 0xF2602A, 0xFF2020};
  float u = t * 6; int i = min(5, (int)u); float f = u - i;
  uint32_t a = P[i], b = P[i + 1];
  int r = ((a >> 16) & 255) + (int)((((int)(b >> 16) & 255) - (int)((a >> 16) & 255)) * f);
  int g = ((a >> 8) & 255) + (int)((((int)(b >> 8) & 255) - (int)((a >> 8) & 255)) * f);
  int bl = (a & 255) + (int)((((int)b & 255) - (int)(a & 255)) * f);
  return RGB(((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)bl);
}
static void specColonnes(const uint8_t *v, int n, uint8_t *o) {   // points -> une valeur par pixel
  for (int x = 0; x < SP_W; x++) {
    if (n >= SP_W) {                                   // plusieurs points par pixel : le plus fort
      int i0 = (int)((long)x * n / SP_W), i1 = max(i0 + 1, (int)((long)(x + 1) * n / SP_W));
      uint8_t m = 0; for (int i = i0; i < i1 && i < n; i++) m = max(m, v[i]);
      o[x] = m;
    } else {                                           // entre deux points : interpolation
      float pos = (float)x * (n - 1) / (SP_W - 1); int i = (int)pos; float f = pos - i;
      o[x] = i + 1 < n ? (uint8_t)lroundf(v[i] * (1 - f) + v[i + 1] * f) : v[n - 1];
    }
  }
}
// boucle de l'écran : nouveau balayage -> courbe, maximum, une ligne de chute d'eau
static void specBoucle() {
  if (!specMem()) return;
  {                                                    // erreur ou arrêt venant de la tâche radio : la page se redessine
    static bool onVu = false; static char errVu = 0;
    if ((specOn != onVu || specErr[0] != errVu) && page == P_SPEC) { needDraw = true; pageCacheVider(P_SPEC); }
    onVu = specOn; errVu = specErr[0];
  }
  rfLire();                                            // gain et AGC gardés : envoyés au poste dès la liaison
  if (specGen == specVuGen) return;
  specVuGen = specGen;
  int n = specAffN;
  if (n < 2) return;
  if (!specChute) { specChute = (uint8_t *)heap_caps_calloc(SP_WH * SP_W, 1, MALLOC_CAP_SPIRAM); specChuteN = 0; }
  uint32_t cle = specAffDebut ^ (specAffPas << 8) ^ ((uint32_t)n << 20) ^ ((uint32_t)specBw << 30);
  if (cle != specCle) { specCle = cle; memset(specColMax, 0, SP_W); specChuteN = 0; }   // autre réglage : on repart
  specColonnes(specAff, n, specCol);
  for (int x = 0; x < SP_W; x++) specColMax[x] = max(specColMax[x], specCol[x]);
  if (specChute) {
    specChuteHaut = (specChuteHaut + SP_WH - 1) % SP_WH;
    memcpy(specChute + specChuteHaut * SP_W, specCol, SP_W);
    if (specChuteN < SP_WH) specChuteN++;
  }
  if (page == P_SPEC) needDraw = true;
}
static int specY(int v) { return SP_Y0 + constrain((int)lroundf((-40 - (v - 160)) * SP_H / 100.0f), 0, SP_H - 1); }
static int specPointDe(uint32_t f) {                   // indice du point le plus proche de f
  if (!specAffPas || specAffN < 2) return -1;
  long i = lround(((double)f - specAffDebut) / specAffPas);
  return i < 0 || i >= specAffN ? -1 : (int)i;
}
static int specXDe(uint32_t f) {
  if (!specAffPas || specAffN < 2) return -1;
  double t = ((double)f - specAffDebut) / ((double)specAffPas * (specAffN - 1));
  return t < 0 || t > 1 ? -1 : SP_X0 + (int)lround(t * (SP_W - 1));
}

static void drawSpecPage() {
  specLire();
  if (!specMem()) { drawHeader("Analyseur de spectre"); return; }
  char b[160], f1[16], f2[16];
  drawHeader("Analyseur de spectre");
  lcdFrame(6, 44, 788, 302);
  if (drawDynamic()) {
    int n = specAffN;
    fillRect(SP_X0, SP_Y0, SP_W, SP_H, RGB(0x05080B));
    for (int db = -40; db >= -140; db -= 10) {          // graduations : 10 dB
      int y = specY(db + 160);
      fillRectA(SP_X0, y, SP_W, 1, RGB(0x1C2630), 255);
      snprintf(b, sizeof(b), "%d", db); text(SP_X0 - 6 - textWidth(b, 9), y - fontCap(9) / 2, b, 9, C_GRIS);
    }
    for (int k = 1; k < 10; k++) fillRectA(SP_X0 + k * (SP_W - 1) / 10, SP_Y0, 1, SP_H, RGB(0x1C2630), 255);
    text(10, SP_Y0 + SP_H + 4, "dBm", 9, C_GRIS);
    if (n >= 2) {
      int prev = -1;
      for (int x = 0; x < SP_W; x++) {                 // courbe : aire sombre et trait clair
        int y = specY(specCol[x]);
        fillRectA(SP_X0 + x, y, 1, SP_Y0 + SP_H - y, RGB(0x0F3A24), 255);
        int ya = prev < 0 ? y : prev, y0 = min(ya, y), y1 = max(ya, y);
        fillRectA(SP_X0 + x, y0, 1, y1 - y0 + 2, C_VERT, 255);
        prev = y;
      }
      if (specMax) for (int x = 0; x < SP_W; x++) { int y = specY(specColMax[x]); fillRectA(SP_X0 + x, y, 1, 1, C_AMBRE, 255); }
      int xc = specXDe(specCentre);                    // centre : pointillés
      if (xc >= 0) for (int y = SP_Y0; y < SP_Y0 + SP_H; y += 6) fillRectA(xc, y, 1, 3, RGB(0x6A7480), 255);
      specMhz(specAffDebut, f1, sizeof(f1)); text(SP_X0, SP_Y0 + SP_H + 4, f1, 9, C_GRIS);
      specMhz(specAffDebut + specAffPas * (n - 1), f2, sizeof(f2)); text(SP_X0 + SP_W - textWidth(f2, 9), SP_Y0 + SP_H + 4, f2, 9, C_GRIS);
      specMhz(specAffDebut + specAffPas * ((n - 1) / 2), f1, sizeof(f1)); textC(SP_X0 + SP_W / 2 - 60, SP_Y0 + SP_H + 2, 120, 14, f1, 9, C_GRIS);
      if (specChute) {                                 // chute d'eau : la plus récente en haut
        for (int r = 0; r < specChuteN; r++) {
          const uint8_t *l = specChute + ((specChuteHaut + r) % SP_WH) * SP_W;
          for (int x = 0; x < SP_W; x++) canvas[mapIdx(SP_X0 + x, SP_WY0 + r)] = specCouleur(l[x]);
        }
      }
      int xm = specMarq ? specXDe(specMarq) : -1;      // marqueur
      if (xm >= 0) {
        fillRectA(xm, SP_Y0, 1, SP_H, RGB(0x4FD1FF), 255);
        fillRectA(xm, SP_WY0, 1, SP_WH, RGB(0x4FD1FF), 160);
      }
    }
    fillRectA(SP_X0, SP_WY0 + SP_WH, SP_W, 1, RGB(0x1C2630), 255);
    if (n < 2) textC(SP_X0, SP_WY0, SP_W, SP_WH, specOn ? "balayage\xE2\x80\xA6" : "touche D\xC3\xA9marrer", 1, C_GRIS);
    text(10, SP_WY0 + 4, "chute", 9, C_GRIS); text(10, SP_WY0 + 18, "d'eau", 9, C_GRIS);
    // ligne d'informations
    if (specErr[0]) { text(16, 330, specErr, 1, C_ROUGE); }
    else if (n >= 2) {
      int ip = 0; for (int i = 1; i < n; i++) if (specAff[i] > specAff[ip]) ip = i;
      specMhz(specAffDebut + specAffPas * ip, f1, sizeof(f1));
      int k = snprintf(b, sizeof(b), "Pic %s MHz  %d dBm", f1, (int)specAff[ip] - 160);
      int im = specMarq ? specPointDe(specMarq) : -1;
      if (im >= 0) { specMhz(specMarq, f2, sizeof(f2)); k += snprintf(b + k, sizeof(b) - k, "   \xC2\xB7   Marqueur %s MHz  %d dBm", f2, (int)specAff[im] - 160); }
      text(16, 330, b, 1, C_TEXTE);
      snprintf(b, sizeof(b), "%d points \xC2\xB7 %.1f s", n, specDuree / 1000.0f);
      text(784 - textWidth(b, 9), 333, b, 9, C_GRIS);
    } else text(16, 330, "Plage, pas, r\xC3\xA9solution et vitesse ci-dessous ; toucher la courbe : marqueur", 1, C_GRIS);
  }
  addHit(SP_X0, SP_Y0, SP_W, SP_WY0 + SP_WH - SP_Y0, B_SP_ZONE);
  // rangée 1 : centre, plage, pas, résolution
  btn(8, 352, 44, 44, "\xE2\x97\x80", B_SP_CG, false, true);
  char c[40];
  if (specCentre) { specMhz(specCentre, f1, sizeof(f1)); snprintf(c, sizeof(c), "Centre %s", f1); }
  else strcpy(c, "Centre : poste");
  btn(56, 352, 176, 44, c, B_SP_CPOSTE, false, false, false, 1);
  btn(236, 352, 44, 44, "\xE2\x96\xB6", B_SP_CD, false, true);
  btn(290, 352, 40, 44, "\xE2\x88\x92", B_SP_PLM);
  snprintf(c, sizeof(c), "Plage %s", SPEC_PLAGE_L[specPl]);
  btn(334, 352, 130, 44, c, B_SP_PLP, false, false, false, 1);
  snprintf(c, sizeof(c), "Pas %s", SPEC_PAS_L[specPs]);
  btn(474, 352, 150, 44, c, B_SP_PAS, false, false, false, 1);
  snprintf(c, sizeof(c), "R\xC3\xA9solution %s", specBw ? "12,5 kHz" : "25 kHz");
  btn(628, 352, 164, 44, c, B_SP_BW, specBw == 1, false, false, 1);
  // rangée 2
  colorBtn(8, 404, 124, 44, specOn ? "Arr\xC3\xAAter" : "D\xC3\xA9marrer", B_SP_MARCHE, specOn ? BT_BLEU : BT_VERT);
  snprintf(c, sizeof(c), "Vitesse %s", SPEC_ATT_L[specAt]);
  btn(136, 404, 118, 44, c, B_SP_VIT, false, false, false, 1);
  btn(258, 404, 76, 44, specMax ? "Max : oui" : "Max : non", B_SP_MAX, specMax, false, false, 1);
  btn(338, 404, 76, 44, "Centrer", B_SP_CENTRER, false, false, !specMarq, 1);
  btn(418, 404, 76, 44, "R\xC3\xA9gler", B_SP_REGLER, false, false, !specMarq, 1);
  rfAgcBtn(498, 404, 90, 44);                          // AGC du poste
  rfGainBtn(592, 404, 90, 44);                         // gain du poste
  btn(686, 404, 106, 44, "Retour", B_BACK);
}

static void specChanger() { specEnregistrer(); specErr[0] = 0; pageCacheVider(P_SPEC); }
static bool specBouton(int id) {
  specLire();
  switch (id) {
    case B_SPEC: page = P_SPEC; specErr[0] = 0; return true;
    case B_SP_MARCHE:
      if (specOn) { specOn = false; setStatus("SPECTRE : ARR\xC3\x8AT\xC3\x89", C_GRIS); return true; }
      if (modele != M_QUANSHENG) { setStatus("SPECTRE : POSTE QUANSHENG SEULEMENT", C_AMBRE); return true; }
      if (!form.ok) { setStatus("LIRE D'ABORD LE POSTE (CONNEXION)", C_AMBRE); return true; }
      if (satActif()) { setStatus("SPECTRE : ARR\xC3\x8ATER D'ABORD LE SUIVI SATELLITE", C_AMBRE); return true; }
      if (aprsMode || sstvMode || rttyMode) { setStatus("SPECTRE : QUITTER D'ABORD LE MODE APRS / SSTV / RTTY", C_AMBRE); return true; }
      if (busy()) { setStatus("\xC3\x89" "CHANGE EN COURS : R\xC3\x89" "ESSAYER", C_AMBRE); return true; }
      if (txOn) { setStatus("REPASSER D'ABORD EN R\xC3\x89" "CEPTION", C_AMBRE); return true; }
      specErr[0] = 0; specOn = true;
      setStatus("\x01Spectre : balayage (son du poste coup\xC3\xA9 pendant les mesures)", C_VERT);
      return true;
    case B_SP_CG: case B_SP_CD: {                      // centre déplacé d'un quart de plage
      uint32_t c = specCentre ? specCentre : specAffN ? specAffDebut + specAffPas * ((specAffN - 1) / 2) : 0;
      if (!c) { setStatus("SPECTRE : D\xC3\x89MARRER D'ABORD (CENTRE = FR\xC3\x89QUENCE DU POSTE)", C_AMBRE); return true; }
      uint32_t d = SPEC_PLAGE[specPl] / 4;
      c = id == B_SP_CG ? (c > d + 1800000 ? c - d : 1800000) : min((uint32_t)130000000, c + d);
      specCentre = c; specErr[0] = 0; return true;
    }
    case B_SP_CPOSTE: specCentre = 0; specErr[0] = 0; setStatus("\x01Spectre : centr\xC3\xA9 sur la fr\xC3\xA9quence du poste", C_VERT); return true;
    case B_SP_PLM: if (specPl > 0) { specPl--; specAjusterPas(); specChanger(); } return true;
    case B_SP_PLP: specPl = (specPl + 1) % SPEC_NPL; specAjusterPas(); specChanger(); return true;   // touche : plage suivante (en boucle)
    case B_SP_PAS:                                     // pas suivant qui donne 11 à 730 points
      for (int k = 1; k <= SPEC_NPS; k++) { int p = (specPs + k) % SPEC_NPS; if (specPasValable(specPl, p)) { specPs = p; break; } }
      specChanger(); return true;
    case B_SP_BW: specBw ^= 1; specChanger(); return true;
    case B_SP_VIT: specAt = (specAt + 1) % 3; specChanger(); return true;
    case B_SP_MAX: specMax = !specMax; if (specColMax) memset(specColMax, 0, SP_W); specChanger(); return true;
    case B_SP_ZONE: {                                  // marqueur sous le doigt (arrondi au pas)
      if (specAffN < 2) return true;
      float t = constrain((tapX - SP_X0) / (float)(SP_W - 1), 0.0f, 1.0f);
      specMarq = specAffDebut + specAffPas * (uint32_t)lroundf(t * (specAffN - 1));
      pageCacheVider(P_SPEC);                          // touches Centrer / Régler actives
      return true;
    }
    case B_SP_CENTRER: if (specMarq) { specCentre = specMarq; specErr[0] = 0; } return true;
    case B_SP_REGLER: {                                // poste réglé sur le marqueur (mémoire vive), balayage arrêté pour écouter
      if (!specMarq) return true;
      char f1g[16];
      if (k5Req) { setStatus("POSTE OCCUP\xC3\x89 : R\xC3\x89" "ESSAYER", C_AMBRE); return true; }
      specOn = false;
      k5ReqA = specMarq; k5ReqB = specMarq; k5Req = K5R_FREQ;
      specMhz(specMarq, f1g, sizeof(f1g));
      setStatus(String("\x01Spectre : poste r\xC3\xA9gl\xC3\xA9 sur ") + f1g + " MHz (balayage arr\xC3\xAAt\xC3\xA9 pour \xC3\xA9" "couter)", C_VERT);
      return true;
    }
  }
  return false;
}
