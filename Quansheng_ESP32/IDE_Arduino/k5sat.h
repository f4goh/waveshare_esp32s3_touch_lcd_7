// k5sat.h – mode SAT (écran tactile, touche SAT après RTTY) : réception des satellites avec correction
// de l'effet Doppler, pour le Quansheng UV-K5 avec le firmware modifié (commandes étendues).
//
// Comme APRS, SSTV et RTTY : un mode à la fois ; RX/TX de la page principale en sort. Le réglage du
// poste n'est pas réécrit en entrant : les fréquences corrigées sont envoyées en mémoire vive
// (0x0603, sans EEPROM ni redémarrage) ; à la sortie, le poste redémarre et reprend ses réglages.
// Le calcul (orbite, passages, corrections) est fait par k5outils.h ; cette page l'affiche.
#pragma once
#include "k5page.h"
#include "pays.h"                                      // pays du monde (Natural Earth, domaine public)

static int satBfoX = 468, satBfoW = 40;                // BFO : touches sous la colonne des fréquences (calculé au dessin)
static bool satVueEspace = true;                       // cadre de gauche : vue de l'espace au démarrage / vue du ciel (toucher)

static bool satActif() { return k5DopActif || k5DopDemande == 1 || k5SatApresSonde; }
static int satIndex();
static bool satBlu(int i);

static void satQuitter() {
  k5SatApresSonde = false;                             // vérification du firmware en attente : sans suite
  if (k5DopActif) k5DopDemande = 2;                    // arrêt : le poste redémarre (tâche radio)
  else k5DopDemande = 0;                               // démarrage encore en attente : annulé
  logf("Mode SAT : arrêt demandé.\n");
}

// entrée en APRS, SSTV ou RTTY : un suivi actif est d'abord arrêté (le poste redémarre puis est relu) ;
// la touche est à refaire ensuite. Un démarrage encore en attente est simplement annulé.
static bool satRefuse() {
  if (!k5DopActif && (k5DopDemande == 1 || k5SatApresSonde)) { k5DopDemande = 0; k5SatApresSonde = false; return false; }
  if (!k5DopActif && k5DopDemande != 2) return false;
  if (k5DopDemande != 2) satQuitter();
  setStatus("MODE SAT ARRÊTÉ : RÉESSAYER APRÈS LA RELECTURE DU POSTE", C_AMBRE);
  return true;
}

static bool satEntrer() {
  if (satActif()) return true;
  if (modele != M_QUANSHENG) { setStatus("SAT : POSTE QUANSHENG SEULEMENT (OUTILS)", C_AMBRE); return false; }
  if (satBlu(satIndex()) && k5ExtVer && !k5ExtA(0x060D)) { setStatus("SAT : BLU, PROGRAMMER LE FIRMWARE OEFW-K5EXT10 DANS LE POSTE", C_AMBRE); return false; }
  if (ft8Refuse()) return false;                       // FT8 en cours : arrêté d'abord
  if (busy()) { setStatus("ÉCHANGE EN COURS : RÉESSAYER", C_AMBRE); return false; }
  if (!form.ok) { setStatus("LIRE D'ABORD LE POSTE (CONNEXION)", C_AMBRE); return false; }
  if (!k5ExtVer && k5Req) { setStatus("SAT : POSTE OCCUPÉ (PAGE WEB /K5), RÉESSAYER", C_AMBRE); return false; }
  if (splitOn) { setStatus("DÉSACTIVEZ D'ABORD SPLIT", C_AMBRE); return false; }
  if (invOn) { setStatus("DÉSACTIVEZ D'ABORD INV", C_AMBRE); return false; }
  if (txOn) { setStatus("SAT : REPASSER D'ABORD EN RÉCEPTION", C_AMBRE); return false; }
  // un mode à la fois : le mode en cours rend au poste son réglage d'origine (écriture), le suivi
  // démarre ensuite (la tâche radio attend la fin de l'échange)
  if (aprsMode) { aprsModeBascule(true); if (aprsMode) return false; }
  if (sstvMode) { sstvModeBascule(true); if (sstvMode) return false; }
  if (rttyMode) { rttyModeBascule(true); if (rttyMode) return false; }
  if (k5TleNorad != k5Sat.norad || !k5TleT) { k5TleEssai = 0; k5TleLancer(); }
  if (!k5ExtVer) {                                     // firmware pas encore interrogé, ou pas reconnu :
    k5SatApresSonde = true;                            // nouvelle session (version, commandes étendues),
    k5Req = K5R_SONDE;                                 // puis le suivi démarre s'il est trouvé
    setStatus("\x01SAT : v\xC3\xA9rification du firmware du poste\xE2\x80\xA6", C_AMBRE);
    logf("Mode SAT : %s, v\xC3\xA9rification du firmware du poste.\n", k5Sat.nom);
    return true;
  }
  k5DopDemandeT = millis();
  k5DopDemande = 1;
  logf("Mode SAT : %s, suivi Doppler demandé.\n", k5Sat.nom);
  return true;
}

static int satIndex() {
  for (int i = 0; i < K5_NSATS; i++) if (K5_SATS[i].norad == k5Sat.norad && K5_SATS[i].down == k5Sat.down && K5_SATS[i].up == k5Sat.up) return i;
  return -1;
}
static bool satBlu(int i) { return i >= 0 && !strcmp(K5_MODES[i], "BLU"); }
static void satPrendre(int i) {                        // satellite i de la liste
  if (i < 0 || i >= K5_NSATS) return;
  pageCacheVider(P_SAT);                               // touche « Armer » (SO-50) selon le satellite
  bool autre = K5_SATS[i].norad != k5Sat.norad;
  k5Sat = K5_SATS[i];
  k5SatAEnregistrer = true;
  if (autre) { k5SgpPret = false; k5Pos = K5Pos(); k5TrN = 0; k5TleEssai = 0; k5TleLancer(); }
  if (autre) k5BluDecal = 0;
  if (K5_SATS[i].norad == ISS_NORAD && i != satIssIdx()) { satIssChoix = i; prefs.putUChar("satIss", i); }
  if (satBlu(i) && satActif() && k5ExtVer && !k5ExtA(0x060D)) { satQuitter(); setStatus("SAT : BLU, firmware OEFW-K5EXT10 n\xC3\xA9" "cessaire (suivi arr\xC3\xAAt\xC3\xA9)", C_AMBRE); }
  else if (k5DopActif) k5SatChange = true;
}
static void satChoisir(int dir) {                      // satellite suivant / précédent de la liste
  int i = satIndex();
  i = i < 0 ? (dir > 0 ? 0 : K5_NSATS - 1) : (i + dir + K5_NSATS) % K5_NSATS;
  for (int n = 0; n < K5_NSATS && K5_SATS[i].norad == ISS_NORAD && i != satIssIdx(); n++)   // ISS : une seule fois
    i = (i + dir + K5_NSATS) % K5_NSATS;
  satPrendre(i);
}

// liste : toucher = choisir le satellite (et revenir à la page) ; appui de plus d'une seconde = choisir
// ET régler le poste (le suivi démarre : fréquences corrigées envoyées au poste)
static int satAppuiId = -1; static uint32_t satAppuiT = 0;
static bool satIssMenu = false;                        // menu déroulant des modes de l'ISS ouvert
static void satAppuiSuivre(bool down) {
  if (satAppuiId < 0) return;
  if (down && millis() - satAppuiT >= 1000) {
    satAppuiId = -1; satListe = false; pageCacheVider(P_SAT); needDraw = true;
    if (satActif()) setStatus(String("\x01SAT : poste r\xC3\xA9gl\xC3\xA9 sur ") + satNomAff(k5Sat.nom, k5Sat.norad), C_VERT);
    else if (satEntrer()) setStatus(String("\x01SAT : ") + satNomAff(k5Sat.nom, k5Sat.norad) + ", r\xC3\xA9glage du poste\xE2\x80\xA6", C_VERT);
  } else if (!down) {
    satAppuiId = -1; satListe = false; pageCacheVider(P_SAT); needDraw = true;
  }
}

// ---------------------------------------------------------------- dessin
static void satLigne(float x0, float y0, float x1, float y1, uint16_t c, int a = 255) {
  float dx = x1 - x0, dy = y1 - y0;
  int n = (int)ceilf(fmaxf(fabsf(dx), fabsf(dy))); if (n < 1) n = 1;
  for (int i = 0; i <= n; i++) fillRectA((int)(x0 + dx * i / n), (int)(y0 + dy * i / n), 2, 2, c, a);
}
static void satCercle(float cx, float cy, float r, uint16_t c) {   // cercle rond à l'œil (pixels non carrés)
  int n = (int)(r * 6.3f);
  for (int i = 0; i < n; i++) {
    float t = 6.2832f * i / n;
    fillRectA((int)(cx + r * cosf(t) * CK_SX), (int)(cy + r * sinf(t)), 1, 1, c, 255);
  }
}
// azimut / élévation -> point de la vue du ciel (nord en haut, est à droite, zénith au centre)
static void satPoint(float az, float el, float cx, float cy, float R, float &x, float &y) {
  float r = R * (90 - fmaxf(0, fminf(90, el))) / 90, a = az * (float)M_PI / 180;
  x = cx + r * sinf(a) * CK_SX; y = cy - r * cosf(a);
}
static void satMhz(uint32_t f, char *o, int n) {       // 43680098 -> « 436.80098 »
  snprintf(o, n, "%lu.%05lu", (unsigned long)(f / 100000), (unsigned long)(f % 100000));
}
static void satHm(time_t t, char *o, int n) { struct tm lt; localtime_r(&t, &lt); strftime(o, n, "%H:%M", &lt); }

// ---------------------------------------------------------------- vue de l'espace
// Globe en projection orthographique centré sur le point sous le satellite (Terre sphérique), avec
// continents, jour / nuit, méridiens et parallèles tous les 30°, zone de visibilité, trace au sol
// (±46 min) et la station. L'image du globe est gardée en PSRAM et refaite quand le centre a bougé.
static const float SG_CX = 171, SG_CY = 210, SG_R = 136;
static const int SG_X0 = (int)(SG_CX - SG_R * CK_SX) - 1, SG_Y0 = (int)(SG_CY - SG_R) - 1;
static const int SG_W = (int)(2 * SG_R * CK_SX) + 3, SG_H = (int)(2 * SG_R) + 3;
static uint16_t *sgImg = nullptr;                      // 0 = hors du globe
static float sgLa0 = 999, sgLo0 = 999; static double sgT0 = 0;

// grille des pays décodée une fois en PSRAM (720 x 360 octets : n° de pays, 0 = mer)
static uint8_t *sgPaysG = nullptr;
static bool sgPaysPret() {
  if (sgPaysG) return true;
  sgPaysG = (uint8_t *)heap_caps_malloc(PAYS_W * PAYS_H, MALLOC_CAP_SPIRAM);
  if (!sgPaysG) { psramLiberer(PAYS_W * PAYS_H + 16384); sgPaysG = (uint8_t *)heap_caps_malloc(PAYS_W * PAYS_H, MALLOC_CAP_SPIRAM); }   // caches des autres pages rendus
  if (!sgPaysG) return false;
  for (int r = 0; r < PAYS_H; r++) {
    const uint8_t *q = PAYS_RLE + pgm_read_word(&PAYS_OFF[r]); int c = 0;
    while (c < PAYS_W) { int n = pgm_read_byte(q++), v = pgm_read_byte(q++); memset(sgPaysG + r * PAYS_W + c, v, min(n, PAYS_W - c)); c += n; }
  }
  return true;
}
static inline uint8_t sgPays(int r, int c) {
  if (r < 0) r = 0; if (r >= PAYS_H) r = PAYS_H - 1;
  c %= PAYS_W; if (c < 0) c += PAYS_W;
  return sgPaysG[r * PAYS_W + c];
}
// couleurs des pays (5 teintes vives et contrastées : deux pays voisins jamais de la même couleur)
static const uint32_t SG_PAL[6] = {0x1E64B4, 0xF5C518, 0x3CCB3C, 0xF26A2E, 0xC95AE0, 0x2EC8C8};   // mer, puis 5 teintes vives
static inline uint16_t sgMix(uint32_t c, float k) {    // couleur 0xRRGGBB x k -> RGB565
  int r = (int)(((c >> 16) & 255) * k), g = (int)(((c >> 8) & 255) * k), b = (int)((c & 255) * k);
  if (r > 255) r = 255; if (g > 255) g = 255; if (b > 255) b = 255;
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)) | 1;   // jamais 0 (0 = transparent)
}
static void sgSoleil(double t, float &sx, float &sy, float &sz) {   // direction du Soleil (repère terrestre)
  double j = t / 86400.0 - 10957.5;                    // jours depuis J2000
  double g = (357.529 + 0.98560028 * j) * M_PI / 180, q = 280.459 + 0.98564736 * j;
  double L = (q + 1.915 * sin(g) + 0.020 * sin(2 * g)) * M_PI / 180, e = (23.439 - 0.00000036 * j) * M_PI / 180;
  double ra = atan2(cos(e) * sin(L), cos(L)), de = asin(sin(e) * sin(L));
  double gmst = fmod(280.46061837 + 360.98564736629 * j, 360) * M_PI / 180;
  double ha = ra - gmst;                               // longitude du point subsolaire
  sx = cos(de) * cos(ha); sy = cos(de) * sin(ha); sz = sin(de);
}
static void sgRendre(float la0, float lo0, double t) {
  if (!sgImg) sgImg = (uint16_t *)heap_caps_calloc(SG_W * SG_H, 2, MALLOC_CAP_SPIRAM);
  if (!sgImg) { psramLiberer(SG_W * SG_H * 2 + 16384); sgImg = (uint16_t *)heap_caps_calloc(SG_W * SG_H, 2, MALLOC_CAP_SPIRAM); }
  if (!sgImg || !sgPaysPret()) {                       // dit pourquoi le globe manque (écran et journal)
    static uint32_t tLog = 0;
    if (millis() - tLog > 30000) { tLog = millis(); logf("SAT : vue de l'espace impossible, m\xC3\xA9moire PSRAM insuffisante (plus grand bloc libre %u Ko).\n", (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024)); }
    return;
  }
  const float D = (float)M_PI / 180, f = la0 * D, l = lo0 * D;
  const float Ux = cosf(f) * cosf(l), Uy = cosf(f) * sinf(l), Uz = sinf(f);
  const float Ex = -sinf(l), Ey = cosf(l);
  const float Nx = -sinf(f) * cosf(l), Ny = -sinf(f) * sinf(l), Nz = cosf(f);
  float sx, sy, sz; sgSoleil(t, sx, sy, sz);
  for (int j = 0; j < SG_H; j++) {
    float v = -(SG_Y0 + j + 0.5f - SG_CY) / SG_R;
    for (int i = 0; i < SG_W; i++) {
      float u = (SG_X0 + i + 0.5f - SG_CX) / (SG_R * CK_SX), w = 1 - u * u - v * v;
      if (w <= 0) { sgImg[j * SG_W + i] = 0; continue; }
      float z = sqrtf(w);
      float px = u * Ex + v * Nx + z * Ux, py = u * Ey + v * Ny + z * Uy, pz = v * Nz + z * Uz;
      float la = asinf(fmaxf(-1, fminf(1, pz))) / D, lo = atan2f(py, px) / D;
      int pr = (int)((90 - la) * 2), pc = (int)floorf((lo + 180) * 2);
      uint8_t id = sgPays(pr, pc);
      bool terre = id != 0;
      // frontière : case voisine (droite ou dessous) d'un autre pays
      bool fr = terre && ((sgPays(pr, pc + 1) != id && sgPays(pr, pc + 1)) || (sgPays(pr + 1, pc) != id && sgPays(pr + 1, pc)));
      float jour = px * sx + py * sy + pz * sz;        // > 0 : côté jour ; crépuscule progressif
      float k = jour > 0.1f ? 1.0f : jour < -0.1f ? 0.5f : 0.75f + jour * 2.5f;
      k *= 0.78f + 0.22f * z;                          // assombri vers le bord
      uint32_t c = terre ? SG_PAL[pgm_read_byte(&PAYS_COUL[id]) % 6] : SG_PAL[0];
      float ga = fabsf(la - 30 * roundf(la / 30)), go = fabsf(lo - 30 * roundf(lo / 30)) * cosf(la * D);
      if (ga < 0.45f || go < 0.45f) c = terre ? 0xC8D2C0 : 0x3D6FA6;   // méridiens, parallèles
      sgImg[j * SG_W + i] = sgMix(c, fr ? k * 0.35f : k * (ga < 0.45f || go < 0.45f ? 0.8f : 1.0f));   // frontières plus sombres
    }
  }
  sgLa0 = la0; sgLo0 = lo0; sgT0 = t;
}
// latitude / longitude -> écran ; false si le point est sur la face cachée
static bool sgProj(float la, float lo, float la0, float lo0, float &x, float &y) {
  const float D = (float)M_PI / 180;
  float f0 = la0 * D, f = la * D, dl = (lo - lo0) * D;
  float cc = sinf(f0) * sinf(f) + cosf(f0) * cosf(f) * cosf(dl);
  x = SG_CX + cosf(f) * sinf(dl) * SG_R * CK_SX;
  y = SG_CY - (cosf(f0) * sinf(f) - sinf(f0) * cosf(f) * cosf(dl)) * SG_R;
  return cc > 0;
}
static void sgLatLon(char *o, int n, float la, float lo) {
  snprintf(o, n, "%.1f\xC2\xB0 %c  \xC2\xB7  %.1f\xC2\xB0 %c", fabsf(la), la >= 0 ? 'N' : 'S', fabsf(lo), lo >= 0 ? 'E' : 'O');
}
static void drawSatEspace(const K5Pos &p) {
  bool ok = p.pret && k5SpOk;
  float la0 = ok ? k5SpLa : k5QthLat, lo0 = ok ? k5SpLo : k5QthLon;
  double t = k5Maintenant();
  float dlo = fabsf(lo0 - sgLo0); if (dlo > 180) dlo = 360 - dlo;
  if (!sgImg || fabsf(la0 - sgLa0) > 0.8f || dlo > 0.8f || fabs(t - sgT0) > 300) sgRendre(la0, lo0, t);
  if (!sgImg || !sgPaysG) {
    textC(14, 190, 314, 40, "vue de l'espace : m\xC3\xA9moire insuffisante", 1, C_ROUGE);
    textC(14, 222, 314, 30, "toucher : vue du ciel", 9, C_GRIS);
  } else {
    for (int j = 0; j < SG_H; j++) {
      const uint16_t *src = sgImg + j * SG_W;
      for (int i = 0; i < SG_W; i++) if (src[i]) canvas[mapIdx(SG_X0 + i, SG_Y0 + j)] = src[i];
    }
  }
  satCercle(SG_CX, SG_CY, SG_R + 1, RGB(0x5E9BD8));     // atmosphère
  satCercle(SG_CX, SG_CY, SG_R + 2, RGB(0x2C4A6E));
  if (ok) {
    float h = k5SpH;
    float lam = acosf(6371.0f / (6371.0f + fmaxf(h, 1)));                // zone où le satellite est au-dessus de l'horizon
    satCercle(SG_CX, SG_CY, sinf(lam) * SG_R, RGB(0x46D483));
    int n = k5GtN, m = K5_GT / 2;                      // trace au sol : passé (gris), à venir (ambre)
    float x0, y0; bool v0 = false;
    for (int i = 0; i < n; i++) {
      float x, y; bool v = sgProj(k5GtLa[i], k5GtLo[i], la0, lo0, x, y);
      if (v && v0) satLigne(x0, y0, x, y, i <= m ? RGB(0x9AA3AE) : C_AMBRE, i <= m ? 150 : 255);
      x0 = x; y0 = y; v0 = v;
    }
    float qx, qy;                                      // la station, reliée au satellite s'il est visible
    if (sgProj(k5QthLat, k5QthLon, la0, lo0, qx, qy)) {
      if (p.el > 0) satLigne(SG_CX, SG_CY, qx, qy, C_VERT, 140);
      discAA(qx, qy, 5, RGB(0x000000)); discAA(qx, qy, 4, C_AMBRE);
      text((int)qx + 7, (int)qy - 7, "QTH", 9, C_AMBRE);
    }
    fillRectA((int)SG_CX - 13, (int)SG_CY - 2, 9, 5, RGB(0x6FA8FF), 255);   // le satellite : panneaux et corps
    fillRectA((int)SG_CX + 5, (int)SG_CY - 2, 9, 5, RGB(0x6FA8FF), 255);
    discAA(SG_CX, SG_CY, 5, RGB(0x000000)); discAA(SG_CX, SG_CY, 4, RGB(0xFFFFFF));
    char b[80], ll[48]; sgLatLon(ll, sizeof(ll), la0, lo0);
    snprintf(b, sizeof(b), "%s  \xC2\xB7  %.0f km", ll, h);
    textC(10, 370, 322, 22, b, 1, p.el > 0 ? C_VERT : C_TEXTE);
  } else {
    float qx, qy;
    if (sgProj(k5QthLat, k5QthLon, la0, lo0, qx, qy)) { discAA(qx, qy, 4, C_AMBRE); text((int)qx + 7, (int)qy - 7, "QTH", 9, C_AMBRE); }
    textC(10, 370, 322, 22, "Position : orbite pas encore lue", 1, C_GRIS);
  }
}

// ---------------------------------------------------------------- liste des satellites
// une ligne par choix : mode, descente, montée, passage en cours ou prochain, élévation maximale et
// actuelle ; vert = au-dessus de l'horizon maintenant, ambre = passage dans moins de 15 min
static void satMhz3(uint32_t f, char *o, int n) {      // 43679500 -> « 436.795 »
  if (!f) { snprintf(o, n, "-"); return; }
  snprintf(o, n, "%lu.%03lu", (unsigned long)(f / 100000), (unsigned long)((f / 100) % 1000));
}
static void satBas();
static void satIssZone();
static void satIssEtiquette(int si, char *o, int n);
static void drawSatListe() {
  lcdFrame(6, 44, 788, 354);
  if (!drawDynamic()) return;
  static const int CX[] = {16, 132, 192, 282, 372, 552, 622, 680};
  static const char *const CT[] = {"Satellite", "Mode", "RX (MHz)", "TX (MHz)", "Passage (heure locale)", "\xC3\x89l. max", "\xC3\x89l.", "Remarque"};
  for (int c = 0; c < 8; c++) text(CX[c], 52, CT[c], 9, C_GRIS);
  time_t now = time(nullptr);
  int cur = satIndex();
  char b[48], h1[8], h2[8];
  // dans l'ordre des passages : en cours d'abord, puis par heure de lever ; sans orbite à la fin
  int ord[K5_NSATS]; long long cle[K5_NSATS]; int nb = 0;
  for (int i = 0; i < K5_NSATS; i++) {                 // seulement les satellites gardés par le filtre
    if (!satFiltreGarde(i)) continue;
    ord[nb++] = i;
    cle[i] = k5LTleT[i] && k5L[i].ok && k5L[i].aos ? (long long)k5L[i].aos : (1LL << 62) + i;
  }
  for (int a = 1; a < nb; a++)                         // tri par insertion (stable : ISS dans l'ordre du tableau)
    for (int b = a; b > 0 && cle[ord[b]] < cle[ord[b - 1]]; b--) { int t = ord[b]; ord[b] = ord[b - 1]; ord[b - 1] = t; }
  for (int k = 0; k < nb && k < 11; k++) {
    int i = ord[k], y = 72 + k * 28;
    K5LPass L = k5L[i];
    bool tle = k5LTleT[i] != 0, haut = tle && L.ok && L.el > 0;
    bool bientot = tle && L.ok && !haut && L.aos > now && L.aos - now < 900;
    uint16_t c = haut ? C_VERT : bientot ? C_AMBRE : tle ? C_TEXTE : C_GRIS;
    if (haut) fillRectA(10, y - 2, 780, 26, RGB(0x0E3320), 255);
    else if (i == cur) fillRectA(10, y - 2, 780, 26, C_SEL, 255);
    if (i == cur) fillRectA(10, y - 2, 4, 26, C_AMBRE, 255);
    addHit(10, y - 2, 780, 26, B_SAT_L0 + i);
    text(CX[0], y + 2, satNomAff(K5_SATS[i].nom, K5_SATS[i].norad), 1, i == cur && !haut ? C_AMBRE : c);
    text(CX[1], y + 2, K5_MODES[i], 1, c);
    satMhz3(K5_SATS[i].down, b, sizeof(b)); text(CX[2], y + 2, b, 1, c);
    satMhz3(K5_SATS[i].up, b, sizeof(b)); text(CX[3], y + 2, b, 1, c);
    if (!tle) strcpy(b, k5TleEnCours ? "orbite : lecture\xE2\x80\xA6" : "orbite pas lue");
    else if (!L.ok) strcpy(b, "calcul\xE2\x80\xA6");
    else if (!L.aos) strcpy(b, "aucun passage");
    else {
      satHm(L.aos, h1, sizeof(h1)); satHm(L.los, h2, sizeof(h2));
      if (now >= L.aos && now <= L.los) snprintf(b, sizeof(b), "en cours, fin %s", h2);
      else if (L.aos - now < 3600) snprintf(b, sizeof(b), "%s\xE2\x80\x93%s (%ld min)", h1, h2, (long)(L.aos - now + 59) / 60);
      else {
        struct tm a, n; localtime_r(&L.aos, &a); localtime_r(&now, &n);
        snprintf(b, sizeof(b), "%s%s\xE2\x80\x93%s", a.tm_yday != n.tm_yday ? "demain " : "", h1, h2);
      }
    }
    text(CX[4], y + 2, b, 1, c);
    if (tle && L.ok && L.aos) { snprintf(b, sizeof(b), "%.0f\xC2\xB0", L.elMax); text(CX[5], y + 2, b, 1, c); }
    if (tle && L.ok) { snprintf(b, sizeof(b), "%.0f\xC2\xB0", L.el); text(CX[6], y + 2, b, 1, haut ? C_VERT : C_GRIS); }
    text(CX[7], y + 2, K5_SATS[i].norad == ISS_NORAD ? satIssLib(i) : K5_NOTES[i], 9, haut ? C_VERT : C_GRIS);
  }
  const char *leg = k5ListeErr.length() ? k5ListeErr.c_str()
                  : "par heure de passage  \xC2\xB7  vert : visible du QTH  \xC2\xB7  ambre : dans moins de 15 min  \xC2\xB7  toucher : choisir  \xC2\xB7  appui long (1 s) : r\xC3\xA9gler le poste";
  text(16, 382, leg, 9, k5ListeErr.length() ? C_ROUGE : C_GRIS);
}

static void drawSatPage() {
  char b[140], f1[16], f2[16];
  K5Pos p = k5Pos;
  { int si = satIndex(); snprintf(b, sizeof(b), "SAT \xC2\xB7 %s \xC2\xB7 %s", satNomAff(k5Sat.nom, k5Sat.norad), si >= 0 ? K5_MODES[si] : "FM"); }
  drawHeader(b);
  if (satListe) { drawSatListe(); satBas(); return; }
  lcdFrame(6, 44, 330, 354);                           // vue du ciel
  lcdFrame(342, 44, 452, 354);                         // fréquences et passage
  const float cx = 171, cy = 214, R = 146;
  addHit(6, 44, 330, 354, B_SAT_VUE);                  // toucher le cadre : ciel <-> espace
  if (drawDynamic() && satVueEspace) drawSatEspace(p);
  if (drawDynamic() && !satVueEspace) {
    text(14, 52, "toucher : vue de l'espace", 9, C_GRIS);
    for (int e = 0; e < 90; e += 30) satCercle(cx, cy, R * (90 - e) / 90.0f, RGB(e ? 0x2E343C : 0x4A525C));
    satLigne(cx - R * CK_SX, cy, cx + R * CK_SX, cy, RGB(0x262B33));
    satLigne(cx, cy - R, cx, cy + R, RGB(0x262B33));
    text((int)cx - 5, (int)(cy - R) + 4, "N", 1, C_GRIS);
    text((int)(cx + R * CK_SX) - 14, (int)cy - 16, "E", 1, C_GRIS);
    text((int)cx - 5, (int)(cy + R) - 18, "S", 1, C_GRIS);
    text((int)(cx - R * CK_SX) + 6, (int)cy - 16, "O", 1, C_GRIS);
    text((int)cx + 4, (int)(cy - R / 3) - 14, "60\xC2\xB0", 9, C_GRIS);
    text((int)cx + 4, (int)(cy - R * 2 / 3) - 14, "30\xC2\xB0", 9, C_GRIS);
    int n = k5TrN;
    if (n > 1) {                                       // trajectoire du passage : lever (vert) -> coucher
      float x0, y0, x1, y1;
      satPoint(k5TrAz[0], k5TrEl[0], cx, cy, R, x0, y0);
      discAA(x0, y0, 4, C_VERT);
      for (int i = 1; i < n; i++) {
        satPoint(k5TrAz[i], k5TrEl[i], cx, cy, R, x1, y1);
        satLigne(x0, y0, x1, y1, C_AMBRE2);
        x0 = x1; y0 = y1;
      }
      discAA(x0, y0, 4, C_ROUGE);
    }
    if (p.pret && p.el > 0) {                          // le satellite maintenant
      float x, y; satPoint(p.az, p.el, cx, cy, R, x, y);
      discAA(x, y, 9, RGB(0x0E3320)); discAA(x, y, 7, C_VERT);
    }
    if (p.pret) snprintf(b, sizeof(b), "Az %.0f\xC2\xB0  \xC2\xB7  \xC3\x89l %.1f\xC2\xB0%s", p.az, p.el, p.el > 0 ? "" : "  (sous l'horizon)");
    else snprintf(b, sizeof(b), "Position : orbite pas encore lue");
    textC(10, 370, 322, 22, b, 1, p.pret && p.el > 0 ? C_VERT : C_GRIS);
  }
  if (drawDynamic()) {
    const int X = 358;
    int wn = text(X, 56, satNomAff(k5Sat.nom, k5Sat.norad), 3, C_AMBRE);
    {                                                  // mode de transmission du satellite choisi
      int si = satIndex(); const char *md = si >= 0 ? K5_MODES[si] : "FM";
      uint16_t cm = !strcmp(md, "BLU") ? C_AMBRE : !strcmp(md, "APRS") ? RGB(0x4FB3FF) : !strcmp(md, "SSTV") ? RGB(0xC79BFF) : C_VERT;
      int bw = textWidth(md, 2) + 18, bx = X + wn + 14;
      int yc = 56 + fontCap(3) / 2, by = yc - 14;       // pastille centrée sur la hauteur du nom
      fillRectA(bx, by, bw, 28, cm, 255);
      textC(bx, by, bw, 28, md, 2, RGB(0x0C1012));
      static const char *const DESC[][2] = {{"FM", "phonie FM"}, {"APRS", "APRS 1200 bauds"}, {"SSTV", "image SSTV (r\xC3\xA9" "ception)"}, {"BLU", "BLU, transpondeur lin\xC3\xA9" "aire"}};
      char nr[24]; snprintf(nr, sizeof(nr), "NORAD %lu", (unsigned long)k5Sat.norad);
      int libre = 784 - textWidth(nr, 1) - 10;         // la description seulement si elle tient avant NORAD
      if (k5Sat.norad == ISS_NORAD && si >= 0) {       // ISS : menu déroulant des modes
        char lb[56]; satIssEtiquette(si, lb, sizeof(lb));
        int lw = textWidth(lb, 1) + 20, lx = bx + bw + 8;
        fillRectA(lx, by, lw, 28, satIssMenu ? C_SEL : RGB(0x1A2430), 255);
        fillRectA(lx, by + 27, lw, 1, cm, 255);
        textC(lx, by, lw, 28, lb, 1, cm);
      } else
      for (auto &d : DESC) if (!strcmp(d[0], md)) { if (bx + bw + 8 + textWidth(d[1], 9) < libre) text(bx + bw + 8, yc - fontCap(9) / 2, d[1], 9, cm); break; }
    }
    snprintf(b, sizeof(b), "NORAD %lu", (unsigned long)k5Sat.norad);
    if (k5Sat.norad != ISS_NORAD) text(784 - textWidth(b, 1), 62, b, 1, C_GRIS);   // ISS : place laissée au menu des modes
    satMhz(k5Sat.down, f1, sizeof(f1)); satMhz(k5Sat.up, f2, sizeof(f2));
    char ton[24];
    if (k5Sat.tonUp) snprintf(ton, sizeof(ton), "%u,%u Hz", k5Sat.tonUp / 10, k5Sat.tonUp % 10); else strcpy(ton, "sans ton");
    if (k5Sat.up) snprintf(b, sizeof(b), "RX %s \xC2\xB7 TX %s MHz \xC2\xB7 %s", f1, f2, ton);
    else snprintf(b, sizeof(b), "RX %s MHz  \xC2\xB7  r\xC3\xA9" "ception seule", f1);
    textC(342, 92, 452, 16, b, 1, C_GRIS);           // fréquences nominales, centrées dans le cadre
    // position de « RX » et de « TX » dans cette ligne : D et V s'alignent dessous
    int xNomRx = 342 + (452 - textWidth(b, 1)) / 2, xNomTx = xNomRx;
    { const char *pt = strstr(b, " \xC2\xB7 "); if (pt) { char pre[64]; int n = pt - b + 4; if (n > 63) n = 63; memcpy(pre, b, n); pre[n] = 0; xNomTx = xNomRx + textWidth(pre, 1); } }
    // fréquences corrigées (celles envoyées au poste pendant le suivi)
    // fréquences corrigées (celles envoyées au poste pendant le suivi) : RX et TX en colonnes alignées
    // (libellé, fréquence, MHz, écart), le bloc centré sur la largeur du cadre ; dessous, D et V
    if (p.pret) {
      char fr[16], ft[16], er[20], et[20];
      satMhz(p.rx, fr, sizeof(fr)); snprintf(er, sizeof(er), "%+.2f kHz", ((double)p.rx - k5Sat.down) / 100.0);
      bool aTx = p.tx != 0;
      if (aTx) { satMhz(p.tx, ft, sizeof(ft)); snprintf(et, sizeof(et), "%+.2f kHz", ((double)p.tx - k5Sat.up) / 100.0); }
      const char *LR = "RX corrig\xC3\xA9" "e", *LT = "TX corrig\xC3\xA9" "e";
      const int FX0 = 342, FW = 452;
      int wl = max(textWidth(LR, 2), aTx ? textWidth(LT, 2) : 0);
      int we = max(textWidth(er, 2), aTx ? textWidth(et, 2) : 0), wm = textWidth("MHz", 1);
      int fs = 3, wf = max(textWidth(fr, 3), aTx ? textWidth(ft, 3) : 0);
      if (wl + 10 + wf + 6 + wm + 16 + we > FW - 24) { fs = 2; wf = max(textWidth(fr, 2), aTx ? textWidth(ft, 2) : 0); }
      int tot = wl + 10 + wf + 6 + wm + 16 + we, x0 = FX0 + (FW - tot) / 2;
      int xf = x0 + wl + 10, xm = xf + wf + 6, xe1 = x0 + tot;   // colonnes ; écart aligné à droite
      auto ligne = [&](int y, const char *lib, const char *fq, const char *ec, uint16_t cf) {
        int yb = y + (fs == 3 ? fontCap(3) - fontCap(2) : 0);        // pieds alignés sur la fréquence
        text(x0, yb, lib, 2, C_AMBRE);                 // libellés RX / TX en jaune-orangé
        text(xf + wf - textWidth(fq, fs), y, fq, fs, cf);             // fréquences alignées à droite
        text(xm, yb + fontCap(2) - fontCap(1), "MHz", 1, C_GRIS);
        text(xe1 - textWidth(ec, 2), yb, ec, 2, C_AMBRE);
      };
      // D et V juste sous la ligne des fréquences nominales ; RX / TX corrigées descendues d'une hauteur
      // de la police des fréquences
      char dv[32];                                     // D sous « RX », V sous « TX » (même police)
      snprintf(dv, sizeof(dv), "D (km) %.0f", p.distKm); text(xNomRx, 110, dv, 1, C_GRIS);
      snprintf(dv, sizeof(dv), "V (km/h) %+.0f", p.vrKms * 3600.0); text(xNomTx, 110, dv, 1, C_GRIS);
      int y1 = 114 + fontCap(3) + fontCap(2) * 3 / 2 + 18;   // sous la ligne du passage (D, V, passage au-dessus)
      ligne(y1, LR, fr, er, k5DopActif ? (k5UsbEnv ? C_AMBRE : C_VERT) : C_TEXTE);
      if (satBlu(satIndex())) {                        // BLU : accord dans la bande du transpondeur
        // aligné sur « RX corrigée » : libellé sous le libellé, touches sous la fréquence, décalage sous l'écart
        char ac[24]; snprintf(ac, sizeof(ac), "%+.2f kHz", k5BluDecal / 100.0);
        int yb = y1 + 36 + 14 - fontCap(2) / 2;
        text(x0, yb, "BFO", 2, C_AMBRE);
        text(xe1 - textWidth(ac, 2), yb, ac, 2, C_TEXTE);
        satBfoX = xf; satBfoW = max(34, (xm + wm - xf - 4 * 3) / 5);
      }
      if (aTx) ligne(y1 + 36, LT, ft, et, k5DopActif ? (txOn ? C_ROUGE : C_TEXTE) : C_GRIS);
    } else textC(342, 130, 452, 30, "- - -", 3, C_GRIS);
    // passage en cours ou prochain
    time_t now = time(nullptr);
    if (p.aos && p.los) {
      char h1[8], h2[8]; satHm(p.aos, h1, sizeof(h1)); satHm(p.los, h2, sizeof(h2));
      if (now >= p.aos && now <= p.los) {
        long r = (long)(p.los - now);
        snprintf(b, sizeof(b), "Passage en cours : reste %ld:%02ld", r / 60, r % 60);
        text(xNomRx, 128, b, 1, C_VERT);               // sous D (km), même police
      } else {
        long d = (long)(p.aos - now);
        if (d >= 3600) snprintf(b, sizeof(b), "Prochain passage dans %ld h %02ld", d / 3600, (d % 3600) / 60);
        else snprintf(b, sizeof(b), "Prochain passage dans %ld min %02ld s", d / 60, d % 60);
        text(xNomRx, 128, b, 1, C_AMBRE);
      }
    } else text(xNomRx, 128, p.pret ? "Aucun passage trouv\xC3\xA9" : "Passage : attente de l'orbite", 1, C_GRIS);
    // élévation prévue pendant le passage (lever -> coucher) et, en surimpression, celle du moment
    {
      const int GX0 = 390, GX1 = 778, GY0 = 274, GY1 = 326;
      fillRectA(GX0, GY0, GX1 - GX0, GY1 - GY0, RGB(0x0A0D11), 255);
      for (int e = 0; e <= 90; e += 30) {
        int y = GY1 - e * (GY1 - GY0) / 90;
        fillRectA(GX0, y, GX1 - GX0, 1, e ? RGB(0x20252C) : RGB(0x3A414B), 255);
        char l[8]; snprintf(l, sizeof(l), "%d\xC2\xB0", e);
        if (e == 0 || e == 90 || e == 30 || e == 60) text(GX0 - 6 - textWidth(l, 9), y - 5, l, 9, C_GRIS);
      }
      int n = k5TrN;
      if (p.aos && p.los > p.aos && n > 1) {
        float x0 = 0, y0 = 0; int imax = 0;
        for (int i = 0; i < n; i++) {
          float x = GX0 + (float)i * (GX1 - GX0) / (n - 1), y = GY1 - fmaxf(0, k5TrEl[i]) * (GY1 - GY0) / 90.0f;
          if (i) satLigne(x0, y0, x, y, C_AMBRE2, 255);
          if (k5TrEl[i] > k5TrEl[imax]) imax = i;
          x0 = x; y0 = y;
        }
        char h1[8], h2[8], l[24]; satHm(p.aos, h1, sizeof(h1)); satHm(p.los, h2, sizeof(h2));
        text(GX0, GY1 + 4, h1, 9, C_GRIS);
        text(GX1 - textWidth(h2, 9), GY1 + 4, h2, 9, C_GRIS);
        snprintf(l, sizeof(l), "max %.0f\xC2\xB0", p.elMax);
        float xm = GX0 + (float)imax * (GX1 - GX0) / (n - 1);
        text((int)constrain(xm - textWidth(l, 9) / 2, GX0 + 40, GX1 - 40 - textWidth(l, 9)), GY1 + 4, l, 9, C_AMBRE2);
        if (p.pret && now >= p.aos && now <= p.los) {     // maintenant : trait vertical et point vert
          float xn = GX0 + (float)(now - p.aos) * (GX1 - GX0) / (p.los - p.aos), yn = GY1 - fmaxf(0, p.el) * (GY1 - GY0) / 90.0f;
          fillRectA((int)xn, GY0, 1, GY1 - GY0, RGB(0x2E6B47), 255);
          discAA(xn, yn, 6, RGB(0x0E3320)); discAA(xn, yn, 4.5f, C_VERT);
          snprintf(l, sizeof(l), "%.0f\xC2\xB0", p.el);
          int lx = (int)xn + 8; if (lx + textWidth(l, 1) > GX1 - 2) lx = (int)xn - 8 - textWidth(l, 1);
          text(lx, (int)yn - 18 < GY0 ? GY0 + 2 : (int)yn - 18, l, 1, C_VERT);
        } else if (p.pret) {                           // avant le lever : élévation actuelle (sous l'horizon)
          snprintf(l, sizeof(l), "maintenant %.0f\xC2\xB0", p.el);
          text(GX0 + 6, GY0 + 4, l, 9, C_GRIS);
        }
      } else text(GX0 + 8, GY0 + 18, "Courbe d'\xC3\xA9l\xC3\xA9vation : attente de l'orbite", 1, C_GRIS);
    }
    // S-mètre du poste (signal de la descente)
    {
      const int Y = 346;
      bool q = modele == M_QUANSHENG, fr = sMetreFrais();
      int dbm = sMetreMaj(), ns = fr ? sMetreSegs(dbm) : 0;   // aiguille : monte vite, redescend de 12 dB/s
      bool porteuse = k5UsbEnv || k5Bruit < K5_BRUIT_PORTEUSE;   // BLU : pas d'indicateur de bruit
      uint16_t cS = porteuse ? C_VERT : RGB(0x6E8090), cP = porteuse ? C_ROUGE : RGB(0x8A7A80);
      text(X, Y, "S-m\xC3\xA8tre", 1, C_GRIS);
      int xb = X + 78;
      for (int i = 1; i <= 11; i++) {
        int hs = 6 + i;
        uint16_t c = !q ? RGB(0x34383F) : i <= ns ? (i <= 9 ? cS : cP) : RGB(0x2A2F36);
        fillRectA(xb + (i - 1) * 14, Y + 14 - hs, 11, hs, c, 255);
      }
      char l[40];
      if (!q) strcpy(l, "Quansheng seulement");
      else if (!fr) strcpy(l, "pas de mesure");
      else {
        char sv[12];
        if (dbm < sMetreS9 - 48) strcpy(sv, "S0");
        else if (dbm <= sMetreS9) snprintf(sv, sizeof(sv), "S%d", min(9, (dbm - sMetreS9 + 54) / 6));
        else snprintf(sv, sizeof(sv), "S9+%d", (dbm - sMetreS9) / 10 * 10);
        snprintf(l, sizeof(l), "%s  %d dBm", sv, dbm);
      }
      text(xb + 11 * 14 + 10, Y, l, 1, fr && ns ? cS : C_GRIS);
    }
    // une ligne d'état, seulement en cas de problème (poste, firmware, démarrage, orbite non lue)
    {
      uint16_t c = C_GRIS; b[0] = 0;
      if (modele != M_QUANSHENG) strcpy(b, "Poste Quansheng n\xC3\xA9" "cessaire (Outils).");
      else if (k5SatApresSonde) { strcpy(b, "V\xC3\xA9rification du firmware du poste\xE2\x80\xA6"); c = C_AMBRE; }
      else if (!k5ExtVer && k5ExtSondee && !satActif()) { snprintf(b, sizeof(b), "Firmware %s sans commandes \xC3\xA9tendues : page web /k5.", k5Fw[0] ? k5Fw : "?"); c = C_ROUGE; }
      else if (k5DopDemande == 1 && !k5DopActif) { strcpy(b, k5SgpPret ? "D\xC3\xA9marrage du suivi\xE2\x80\xA6" : "D\xC3\xA9marrage : lecture de l'orbite\xE2\x80\xA6"); c = C_AMBRE; }
      else if (k5TleErr[0]) { snprintf(b, sizeof(b), "Orbite non lue : %s", k5TleErr); c = C_ROUGE; }
      if (b[0]) text(X, 366, b, 9, c);                 // seulement s'il y a un problème
    }
    drawNiveauAudio(X, 380, 428, false);               // volume du poste (son de la descente) : barre et S/B seulement
  }
  satBas();
  satIssZone();
}
// ISS : zone de la touche du menu (à droite de la pastille de mode) et menu déroulant par-dessus la page
static void satIssEtiquette(int si, char *o, int n) {   // texte de la touche du menu
  if (satIssAuto) snprintf(o, n, "Auto \xC2\xB7 %s \x02", satIssLib(si));
  else snprintf(o, n, "%s \x02", satIssLib(si));
}
// mode trouvé par la tâche radio (mode automatique) : appliqué ici (même chemin qu'un choix au menu)
static void satIssAutoBoucle() {
  satIssIdx();                                         // préférences lues (mode automatique ou non)
  int i = k5IssTrouve;
  if (i < 0) return;
  k5IssTrouve = -1;
  if (!satIssAuto || k5Sat.norad != ISS_NORAD || i == satIndex()) return;
  satPrendre(i); pageCacheVider(P_SAT); needDraw = true;
  setStatus(String("\x01SAT : ISS, mode d\xC3\xA9tect\xC3\xA9 : ") + satIssLib(i), C_VERT);
}
static void satIssZone() {
  int si = satIndex();
  if (satListe || k5Sat.norad != ISS_NORAD || si < 0) { satIssMenu = false; return; }
  const int X = 358;
  int wn = textWidth(satNomAff(k5Sat.nom, k5Sat.norad), 3), bw = textWidth(K5_MODES[si], 2) + 18, bx = X + wn + 14;
  int by = 56 + fontCap(3) / 2 - 14;
  char lb[56]; satIssEtiquette(si, lb, sizeof(lb));
  int lx = bx + bw + 8, lw = textWidth(lb, 1) + 20;
  if (!satIssMenu) { addHit(bx, by - 6, lx + lw - bx, 40, B_SAT_ISS); return; }
  addHit(0, 0, 800, 480, B_SAT_ISSF);                  // toucher ailleurs : fermer
  int n = 1, mw = textWidth("Automatique", 1);            // première ligne : détection automatique
  for (int i = 0; i < K5_NSATS; i++) if (K5_SATS[i].norad == ISS_NORAD) { n++; mw = max(mw, textWidth(satIssLib(i), 1)); }
  char f1[16], f2[16], fl[48];
  int w = max(lw, mw + 230), mx = min(lx, 794 - w), my = by + 32, h = 34;
  if (drawDynamic()) {
    fillRectA(mx - 2, my - 2, w + 4, n * h + 4, C_AMBRE, 255);
    fillRectA(mx, my, w, n * h, RGB(0x141C24), 255);
  }
  addHit(mx, my, w, h, B_SAT_ISSA);
  if (drawDynamic()) {
    if (satIssAuto || pressedId == B_SAT_ISSA) fillRectA(mx, my, w, h, C_SEL, 255);
    text(mx + 12, my + h / 2 - fontCap(1) / 2, "Automatique", 1, satIssAuto ? C_AMBRE : C_TEXTE);
    const char *d = "d\xC3\xA9tection pendant le passage";
    text(mx + w - 12 - textWidth(d, 9), my + h / 2 - fontCap(9) / 2, d, 9, satIssAuto ? C_AMBRE : C_GRIS);
  }
  int k = 1;
  for (int i = 0; i < K5_NSATS; i++) {
    if (K5_SATS[i].norad != ISS_NORAD) continue;
    int y = my + k * h; k++;
    addHit(mx, y, w, h, B_SAT_ISS0 + i);
    if (!drawDynamic()) continue;
    bool sel = i == si && !satIssAuto;
    if (sel || pressedId == B_SAT_ISS0 + i) fillRectA(mx, y, w, h, C_SEL, 255);
    if (k > 1) fillRectA(mx + 8, y, w - 16, 1, RGB(0x2A3440), 255);
    text(mx + 12, y + h / 2 - fontCap(1) / 2, satIssLib(i), 1, sel ? C_AMBRE : C_TEXTE);
    satMhz3(K5_SATS[i].down, f1, sizeof(f1));
    if (K5_SATS[i].up && K5_SATS[i].up != K5_SATS[i].down) { satMhz3(K5_SATS[i].up, f2, sizeof(f2)); snprintf(fl, sizeof(fl), "RX %s  TX %s", f1, f2); }
    else snprintf(fl, sizeof(fl), K5_SATS[i].up ? "RX/TX %s" : "RX %s", f1);
    text(mx + w - 12 - textWidth(fl, 9), y + h / 2 - fontCap(9) / 2, fl, 9, sel ? C_AMBRE : C_GRIS);
  }
}
static void satBas() {                                 // touches du bas de la page SAT
  // pas de touche Démarrer / Arrêter : la touche SAT de la page principale démarre le suivi, Retour l'arrête
  if (satListe) {                                      // liste : le filtre à la place des flèches
    static const char *const F[] = {"Tous", "Sans BLU", "BLU seule"};
    char b[40]; snprintf(b, sizeof(b), "Filtre : %s", F[satFiltreLu()]);
    btn(286, 404, 272, 44, b, B_SAT_FILTRE, satFiltreLu() != 0, false, false, 1);
  } else {
    btn(286, 404, 134, 44, "\xE2\x97\x80", B_SAT_PREC);
    btn(424, 404, 134, 44, "\xE2\x96\xB6", B_SAT_SUIV);
  }
  // RX / TX : émission (PTT de la carte) sur la fréquence montante corrigée ; rouge en émission
  colorBtn(8, 404, 150, 44, txOn ? "TX" : "RX", B_SAT_PTT, txOn ? BT_ROUGE : BT_VERT);
  if (!satListe && satBlu(satIndex()) && k5Pos.pret) {   // BLU : accord (−1 kHz, −100 Hz, 0, +100 Hz, +1 kHz)
    static const char *const AC[] = {"\xE2\x88\x92" "1k", "\xE2\x88\x92" "100", "0", "+100", "+1k"};
    int y = 114 + fontCap(3) + fontCap(2) * 3 / 2 + 18 + 36;
    for (int k = 0; k < 5; k++) colorBtn(satBfoX + k * (satBfoW + 3), y, satBfoW, 28, AC[k], B_SAT_ACC0 + k, k == 2 ? BT_AMBRE : BT_BLEU, 1);
  }
  if (k5Sat.norad == 27607 && !satListe)               // SO-50 : armement (74,4 Hz), en haut à droite du cadre de gauche
    btn(236, 50, 96, 26, "Armer 74 Hz", B_SAT_ARMER, k5ArmEtat != 0, false, !k5DopActif, 1);
  // orbite : relue toute seule (vieille, autre satellite) ; plus de touche Orbite
  btn(162, 404, 120, 44, satListe ? "Vue" : "Liste", B_SAT_LISTE, satListe, false, false, 1);
  rfAgcBtn(562, 404, 76, 44);                          // AGC du poste
  rfGainBtn(642, 404, 70, 44);                         // gain du poste
  btn(716, 404, 76, 44, "Retour", B_BACK, false, false, false, 1);
}

// touches de la page SAT et de la page principale ; renvoie true si la touche est traitée ici
static bool satBouton(int id) {
  if (id >= B_SAT_L0 && id < B_SAT_L0 + K5_NSATS) { satPrendre(id - B_SAT_L0); satAppuiId = id; satAppuiT = millis(); needDraw = true; return true; }   // relâché : page SAT (satAppuiSuivre)
  if (id == B_SAT_ISSA) {
    satIssMenu = false; satIssAuto = true; k5IssAuto = true; k5IssRelance = true; prefs.putBool("satIssA", true);
    needDraw = true; pageCacheVider(P_SAT);
    setStatus(k5DopActif ? "\x01SAT : ISS, d\xC3\xA9tection automatique du mode (pendant le passage)" : "\x01SAT : ISS, d\xC3\xA9tection automatique du mode au prochain passage suivi", C_VERT);
    return true;
  }
  if (id >= B_SAT_ISS0 && id < B_SAT_ISS0 + K5_NSATS) {
    satIssAuto = false; k5IssAuto = false; prefs.putBool("satIssA", false);
    satIssMenu = false; satPrendre(id - B_SAT_ISS0); pageCacheVider(P_SAT); needDraw = true;
    setStatus(String("\x01SAT : ISS, ") + satIssLib(id - B_SAT_ISS0) + (k5DopActif ? " (poste r\xC3\xA9gl\xC3\xA9)" : ""), C_VERT);
    return true;
  }
  if (id == B_SAT_ISS) { satIssMenu = true; needDraw = true; return true; }
  if (id == B_SAT_ISSF) { satIssMenu = false; needDraw = true; return true; }
  switch (id) {
    case B_SAT:                                        // ouvre la page et démarre le suivi (sinon la page dit pourquoi)
      if (!satActif()) satEntrer();
      page = P_SAT; return true;
    case B_SAT_VUE: satVueEspace = !satVueEspace; return true;
    case B_BACK:                                       // page SAT : Retour quitte le mode (le poste redémarre en VFO)
      if (page != P_SAT) return false;
      if (txOn) { setStatus("SAT : \xC3\x89MISSION EN COURS", C_AMBRE); return true; }
      if (satActif()) satQuitter();
      satListe = false; page = P_VFO; pageCacheVider(P_SAT); return true;
    case B_SAT_LISTE: satListe = !satListe; pageCacheVider(P_SAT); return true;   // cadres et touches différents
    case B_SAT_FILTRE:                                 // tous -> sans BLU -> BLU seule -> tous
      satFiltre = (satFiltreLu() + 1) % 3; prefs.putUChar("satFil", satFiltre); return true;
    case B_SAT_SUIVI: if (satActif()) satQuitter(); else satEntrer(); return true;
    case B_SAT_PREC: satChoisir(-1); return true;
    case B_SAT_SUIV: satChoisir(+1); return true;
    case B_SAT_ACC0: case B_SAT_ACC0 + 1: case B_SAT_ACC0 + 2: case B_SAT_ACC0 + 3: case B_SAT_ACC0 + 4: {
      static const int16_t D[] = {-100, -10, 0, 10, 100};   // 10 Hz
      int k = id - B_SAT_ACC0;
      int32_t v = k == 2 ? 0 : k5BluDecal + D[k];
      k5BluDecal = max((int32_t)-3000, min((int32_t)3000, v));
      needDraw = true;                                 // la tâche radio recalcule (0,45 s) et renvoie la fréquence
      return true;
    }
    case B_SAT_PTT:                                    // RX <-> TX
      if (txOn) setPtt(false);
      else if (modele != M_QUANSHENG) setStatus("SAT : POSTE QUANSHENG SEULEMENT", C_AMBRE);
      else if (!k5Sat.up) setStatus("SAT : CE SATELLITE EST EN R\xC3\x89" "CEPTION SEULE", C_AMBRE);
      else if (satBlu(satIndex())) setStatus("SAT : BLU EN R\xC3\x89" "CEPTION SEULE (LE POSTE N'\xC3\x89MET PAS EN BLU)", C_AMBRE);
      else if (!k5DopActif) setStatus("SAT : D\xC3\x89MARRER D'ABORD LE SUIVI (FR\xC3\x89QUENCE MONTANTE CORRIG\xC3\x89" "E)", C_AMBRE);
      else setPtt(true);
      return true;
    case B_SAT_ARMER:
      if (k5Sat.norad != 27607) setStatus("SAT : ARMEMENT POUR SO-50 SEULEMENT", C_AMBRE);
      else if (!k5DopActif) setStatus("SAT : D\xC3\x89MARRER D'ABORD LE SUIVI", C_AMBRE);
      else if (!k5ArmEtat) { k5ArmEtat = 1; setStatus("\x01SO-50 : armement (74,4 Hz, 2,5 s)", C_VERT); }
      return true;
    case B_SAT_TLE: k5TleEssai = 0; k5TleLancer(); setStatus("\x01SAT : lecture de l'orbite\xE2\x80\xA6", C_VERT); return true;
  }
  return false;
}
