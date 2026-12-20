// prop.h : suivi de propagation APRS
// Une liste de stations à surveiller (12 au plus, choisies depuis leur Fiche : « Suivre »). À chaque trame
// reçue de l'une d'elles, le niveau (S-mètre du Quansheng, dBm étalonnés) est enregistré avec l'heure dans
// /prop/<indicatif>.bin (LittleFS, 31 jours gardés). Page « Suivi » : la liste avec le signal actuel, et en
// touchant une station, la courbe du signal reçu sur 1 h à 1 mois.
// Les trames reçues par un digipeater sont notées à part (niveau du digipeater, pas de la station) : points gris.
#pragma once

struct PropRec { uint32_t t; int16_t dbm; uint8_t direct; uint8_t r; };   // dbm INT16_MIN : pas de mesure
static const int PROP_N = 12;
static const uint32_t PROP_GARDE = 31UL * 86400UL;
static const size_t PROP_MAX_OCT = 64 * 1024;           // au-delà : fichier recopié sans les mesures trop vieilles
struct PropSta {
  char nom[12];
  uint32_t derT; int16_t derDbm; bool derDirect;        // dernière réception
  int n24; int32_t som24; int nm24;                     // 24 h : réceptions, somme et nombre des niveaux directs
  int16_t moy24;                                        // moyenne 24 h (directs), INT16_MIN : aucune
  uint32_t alerteT; int8_t alerteE;                     // dernière alerte : heure, écart (dB)
};
// alertes : niveau direct au-dessus de la moyenne des 24 h d'au moins +3, +6 ou +9 dB (0 : arrêt)
static const int PROP_SEUILS[4] = {0, 3, 6, 9};
static int propSeuil = 2;                               // index : +6 dB par défaut
static bool propCourriel = true;                        // alerte aussi par courriel (script Google, NOTIF_Google.txt)
static char propAlerteTxt[120] = "";                    // dernière alerte (page Suivi)
static uint32_t propAlertes = 0;
static PropSta propSta[PROP_N]; static int propNb = 0;
static bool propLu = false;
static int propSel = -1;                                // station dont la courbe est affichée (-1 : liste)
static int propFen = 4;                                 // fenêtre de la courbe (index dans PROP_FEN)
static const uint32_t PROP_FEN[9] = {3600, 4 * 3600, 6 * 3600, 12 * 3600, 86400, 2 * 86400, 4 * 86400, 7 * 86400, 30 * 86400};
static const char *const PROP_FEN_NOM[9] = {"1 h", "4 h", "6 h", "12 h", "24 h", "2 j", "4 j", "1 sem", "1 mois"};
static volatile uint32_t propSeq = 0;                   // nouvelle mesure (redessin)
static PropRec *propBuf = nullptr; static int propBufN = 0; static int propBufSta = -1; static uint32_t propBufSeq = 0;

static void propChemin(const char *nom, char *o, int n) {
  snprintf(o, n, "/prop/%s.bin", nom);
  for (char *c = o + 6; *c; c++) if (!isalnum((uint8_t)*c) && *c != '-' && *c != '.') *c = '_';
}
static int propIndex(const char *nom) {
  for (int i = 0; i < propNb; i++) if (!strcmp(propSta[i].nom, nom)) return i;
  return -1;
}
// lit tout le fichier d'une station (PSRAM) ; renvoie le nombre de mesures
static int propLire(const char *nom, PropRec *&buf, int &cap) {
  char ch[48]; propChemin(nom, ch, sizeof(ch));
  File f = LittleFS.open(ch, "r");
  if (!f) return 0;
  int n = f.size() / sizeof(PropRec);
  if (n > cap) {
    PropRec *b = (PropRec *)heap_caps_realloc(buf, (n + 64) * sizeof(PropRec), MALLOC_CAP_SPIRAM);
    if (!b) { f.close(); return 0; }
    buf = b; cap = n + 64;
  }
  n = f.read((uint8_t *)buf, n * sizeof(PropRec)) / sizeof(PropRec);
  f.close();
  return n;
}
static PropRec *propTmp = nullptr; static int propTmpCap = 0;
static void propResume(int k) {                         // dernière réception et chiffres des 24 h
  PropSta &s = propSta[k];
  s.derT = 0; s.derDbm = INT16_MIN; s.derDirect = false; s.n24 = 0; s.som24 = 0; s.nm24 = 0; s.moy24 = INT16_MIN;
  int n = propLire(s.nom, propTmp, propTmpCap);
  uint32_t now = time(nullptr);
  for (int i = 0; i < n; i++) {
    const PropRec &r = propTmp[i];
    if (r.t >= s.derT) { s.derT = r.t; s.derDbm = r.dbm; s.derDirect = r.direct; }
    if (now - r.t < 86400) { s.n24++; if (r.direct && r.dbm != INT16_MIN) { s.som24 += r.dbm; s.nm24++; } }
  }
  if (s.nm24) s.moy24 = (int16_t)(s.som24 / s.nm24);
}
static void propGarderListe() {
  String l; for (int i = 0; i < propNb; i++) { if (i) l += ","; l += propSta[i].nom; }
  prefs.putString("propL", l);
}
static void propLire() {
  if (propLu || !fsOk) return;
  propLu = true;
  if (!LittleFS.exists("/prop")) LittleFS.mkdir("/prop");
  String l = prefs.getString("propL", "");
  propNb = 0;
  int a = 0;
  while (a < (int)l.length() && propNb < PROP_N) {
    int b = l.indexOf(',', a); if (b < 0) b = l.length();
    String x = l.substring(a, b); x.trim(); a = b + 1;
    if (!x.length() || x.length() > 11) continue;
    memset(&propSta[propNb], 0, sizeof(PropSta));
    strcpy(propSta[propNb].nom, x.c_str());
    propResume(propNb); propNb++;
  }
  propFen = constrain((int)prefs.getUChar("propF", 4), 0, 8);
  propSeuil = constrain((int)prefs.getUChar("propA", 2), 0, 3);
  propCourriel = prefs.getBool("propC", true);
}
static bool propSuivie(const char *nom) { propLire(); return propIndex(nom) >= 0; }
static bool propBasculer(const char *nom) {             // Fiche : suivre / ne plus suivre ; true si suivie ensuite
  propLire();
  int k = propIndex(nom);
  if (k >= 0) {                                         // retirée de la liste ; ses mesures restent (fichier)
    for (int i = k; i < propNb - 1; i++) propSta[i] = propSta[i + 1];
    propNb--; propGarderListe(); propSeq++;
    logf("Suivi : %s retir\xC3\xA9" "e de la liste.\n", nom);
    return false;
  }
  if (propNb >= PROP_N) { setStatus("SUIVI : 12 STATIONS AU PLUS (EN RETIRER UNE)", C_AMBRE); return false; }
  memset(&propSta[propNb], 0, sizeof(PropSta));
  strncpy(propSta[propNb].nom, nom, 11);
  propResume(propNb); propNb++; propGarderListe(); propSeq++;
  logf("Suivi : %s ajout\xC3\xA9" "e \xC3\xA0 la liste.\n", nom);
  return true;
}
// fichier trop gros : recopié sans les mesures de plus de 31 jours (et au plus les 7000 dernières)
static void propElaguer(const char *nom) {
  int n = propLire(nom, propTmp, propTmpCap);
  uint32_t lim = (uint32_t)time(nullptr) - PROP_GARDE;
  int d = 0; while (d < n && propTmp[d].t < lim) d++;
  if (n - d > 7000) d = n - 7000;
  char ch[48]; propChemin(nom, ch, sizeof(ch));
  File f = LittleFS.open(ch, "w");
  if (!f) return;
  f.write((const uint8_t *)(propTmp + d), (n - d) * sizeof(PropRec));
  f.close();
  logf("Suivi : %s, %d mesure(s) ancienne(s) retir\xC3\xA9" "e(s).\n", nom, d);
}
// alerte : niveau direct nettement au-dessus de la moyenne des 24 h (au moins 3 mesures) ; une par heure et
// par station, sauf si l'écart grandit encore de 3 dB ; message à l'écran, journal, courriel au choix
static void propSTexte(int dbm, char *o, int n);
static void propAlerte(int k, int dbm, bool direct, time_t now) {
  PropSta &s = propSta[k];
  int seuil = PROP_SEUILS[propSeuil];
  if (!seuil || !direct || dbm == INT16_MIN || s.moy24 == INT16_MIN || s.nm24 < 3) return;
  int e = dbm - s.moy24;
  if (e < seuil) return;
  if (s.alerteT && (uint32_t)now - s.alerteT < 3600 && e < s.alerteE + 3) return;
  s.alerteT = (uint32_t)now; s.alerteE = (int8_t)constrain(e, -128, 127); propAlertes++;
  char sn[16], sm[16]; propSTexte(dbm, sn, sizeof(sn)); propSTexte(s.moy24, sm, sizeof(sm));
  struct tm lt; localtime_r(&now, &lt);
  snprintf(propAlerteTxt, sizeof(propAlerteTxt), "%02d:%02d  %s reçue %s (%d dBm), +%d dB / moyenne 24 h %s",
           lt.tm_hour, lt.tm_min, s.nom, sn, dbm, e, sm);
  setStatus(String("\x01PROPAGATION : ") + (propAlerteTxt + 7), C_VERT);
  logf("Propagation : alerte, %s\n", propAlerteTxt + 7);
  if (propCourriel) {
    char moi[16]; aprsMoi(moi, sizeof(moi));
    char sujet[96], texte[600];
    snprintf(sujet, sizeof(sujet), "APRS propagation : %s +%d dB (%s)", s.nom, e, sn);
    snprintf(texte, sizeof(texte),
      "Alerte de propagation (seuil +%d dB au-dessus de la moyenne des 24 h).\n\n"
      "Station : %s\nNiveau reçu (direct) : %s, %d dBm\nMoyenne des 24 h : %s, %d dBm (%d mesures directes)\n"
      "\xC3\x89" "cart : +%d dB\nRe\xC3\xA7u le %02d/%02d/%04d \xC3\xA0 %02d:%02d par %s.\n\nhttps://aprs.fi/#!call=%s\n",
      seuil, s.nom, sn, dbm, sm, s.moy24, s.nm24, e, lt.tm_mday, lt.tm_mon + 1, lt.tm_year + 1900, lt.tm_hour, lt.tm_min, moi, s.nom);
    notifAjoute(sujet, texte);
  }
}

// trame reçue d'une station (appelée après son décodage) : mesure enregistrée si elle est suivie
static void propNoter(const char *nom, int dbm, const uint8_t *d, int n) {
  propLire();
  int k = propIndex(nom);
  if (k < 0 || !fsOk) return;
  time_t now = time(nullptr);
  if (now < 1700000000) return;                         // heure pas encore connue
  // direct : aucun relais marqué « répété », ou le dernier marqué est la station elle-même (un digipeater
  // qui émet sa propre balise « via » lui-même : c'est bien lui qu'on entend)
  bool direct = true; char src[12], dg[12]; ax25Adr(d + 7, src);
  for (int i = 14, fin = d[13] & 1; !fin && i + 7 <= n; i += 7) {
    if (d[i + 6] & 0x80) { ax25Adr(d + i, dg); direct = !strcmp(dg, src); }
    fin = d[i + 6] & 1;
  }
  PropRec r = {(uint32_t)now, (int16_t)dbm, (uint8_t)direct, 0};
  propAlerte(k, dbm, direct, now);                      // comparée à la moyenne d'avant cette mesure
  char ch[48]; propChemin(nom, ch, sizeof(ch));
  File f = LittleFS.open(ch, "a");
  if (!f) { logf("Suivi : %s non enregistr\xC3\xA9 (fichier).\n", nom); return; }
  f.write((const uint8_t *)&r, sizeof(r));
  size_t taille = f.size();
  f.close();
  if (taille > PROP_MAX_OCT) propElaguer(nom);
  propResume(k); propSeq++;
}

// « Effacer tout » : fichiers de mesures supprimés ; la liste des stations suivies est gardée
static void propEffacerTout() {
  propLire();
  int nf = 0;
  File dir = LittleFS.open("/prop");
  if (dir) {
    String noms[64]; int nn = 0;
    for (File f = dir.openNextFile(); f && nn < 64; f = dir.openNextFile()) {
      String n = f.name(); f.close();
      if (n.endsWith(".bin")) noms[nn++] = n.startsWith("/") ? n : String("/prop/") + n;
    }
    dir.close();
    for (int i = 0; i < nn; i++) if (LittleFS.remove(noms[i])) nf++;
  }
  for (int k = 0; k < propNb; k++) { propResume(k); propSta[k].alerteT = 0; propSta[k].alerteE = 0; }
  propAlerteTxt[0] = 0; propBufSta = -1; propBufN = 0; propSeq++;
  logf("Suivi : toutes les mesures effac\xC3\xA9" "es (%d fichier(s)).\n", nf);
}

// ---------------------------------------------------------------- dessin
static void propSTexte(int dbm, char *o, int n) {       // « S7 », « S9+10 » (échelle du S-mètre)
  if (dbm == INT16_MIN) { snprintf(o, n, "\xE2\x80\x94"); return; }
  if (dbm < sMetreS9 - 48) snprintf(o, n, "S0");
  else if (dbm <= sMetreS9) snprintf(o, n, "S%d", min(9, (dbm - sMetreS9 + 54) / 6));
  else snprintf(o, n, "S9+%d", (dbm - sMetreS9) / 10 * 10);
}
static void propAge(uint32_t t, char *o, int n) {
  uint32_t a = (uint32_t)time(nullptr) - t;
  struct tm lt; time_t tt = t; localtime_r(&tt, &lt);
  if (a < 3600) snprintf(o, n, "%02d:%02d (il y a %lu min)", lt.tm_hour, lt.tm_min, (unsigned long)(a / 60));
  else if (a < 86400) snprintf(o, n, "%02d:%02d (il y a %lu h)", lt.tm_hour, lt.tm_min, (unsigned long)(a / 3600));
  else snprintf(o, n, "%02d/%02d %02d:%02d", lt.tm_mday, lt.tm_mon + 1, lt.tm_hour, lt.tm_min);
}
static void drawPropListe() {
  lcdFrame(6, 44, 788, 352);
  if (!drawDynamic()) { for (int i = 0; i < propNb; i++) addHit(12, 80 + i * 26, 776, 26, B_PROP_L0 + i); return; }
  // colonnes : indicatif, niveau (points S, dBm), direct / relais, dernière réception, réceptions 24 h, tendance
  static const int CX[7] = {22, 140, 196, 284, 374, 560, 620};
  static const char *const T[7] = {"Indicatif", "Signal", "", "Re\xC3\xA7" "ue", "Derni\xC3\xA8re r\xC3\xA9" "ception", "24 h", "Tendance"};
  for (int c = 0; c < 7; c++) if (T[c][0]) text(CX[c], 54, T[c], 1, C_GRIS);
  fillRectA(16, 72, 768, 1, RGB(0x3A3F47), 200);
  if (!propNb) {
    text(22, 96, "Aucune station suivie.", 2, C_TEXTE);
    text(22, 132, "Pour en ajouter une : page APRS, toucher la station dans la liste (Fiche),", 1, C_GRIS);
    text(22, 154, "puis la touche \xC2\xAB Suivre \xC2\xBB. Douze stations au plus.", 1, C_GRIS);
    text(22, 188, "Le niveau est mesur\xC3\xA9 par le S-m\xC3\xA8tre du Quansheng, en mode APRS, \xC3\xA0 chaque trame re\xC3\xA7ue.", 1, C_GRIS);
    text(22, 210, "Une station re\xC3\xA7ue par un digipeater donne le niveau du digipeater : not\xC3\xA9 \xC3\xA0 part (gris).", 1, C_GRIS);
    return;
  }
  uint32_t now = time(nullptr);
  for (int i = 0; i < propNb; i++) {
    const PropSta &s = propSta[i]; int y = 80 + i * 26;
    bool alerte = s.alerteT && now - s.alerteT < 3600;  // alerte dans l'heure : ligne surlignée
    if (alerte) { fillRectA(12, y - 2, 776, 26, RGB(0x1F4A33), 230); fillRectA(12, y - 2, 3, 26, C_VERT, 255); }
    else if (i & 1) fillRectA(12, y - 2, 776, 26, RGB(0x12161B), 200);
    addHit(12, y - 2, 776, 26, B_PROP_L0 + i);
    text(CX[0], y + 3, s.nom, 1, C_AMBRE);
    char b[48];
    bool recent = s.derT && now - s.derT < 3600;
    if (s.derT) {
      uint16_t c = !recent ? C_GRIS : s.derDirect ? C_VERT : RGB(0x9AA3AE);
      propSTexte(s.derDbm, b, sizeof(b)); text(CX[1], y + 3, b, 1, c);
      if (s.derDbm != INT16_MIN) { snprintf(b, sizeof(b), "%d dBm", s.derDbm); text(CX[2], y + 3, b, 1, c); }
      text(CX[3], y + 3, s.derDirect ? "direct" : "digipeater", 1, s.derDirect ? C_TEXTE : C_GRIS);
      propAge(s.derT, b, sizeof(b)); text(CX[4], y + 3, b, 1, recent ? C_TEXTE : C_GRIS);
    } else text(CX[1], y + 3, "pas encore re\xC3\xA7ue", 1, C_GRIS);
    snprintf(b, sizeof(b), "%d", s.n24); text(CX[5], y + 3, b, 1, C_TEXTE);
    // tendance : dernier niveau direct comparé à la moyenne des 24 h (6 dB = 1 point S)
    if (s.derT && s.derDirect && s.derDbm != INT16_MIN && s.moy24 != INT16_MIN && s.nm24 >= 3) {
      int e = s.derDbm - s.moy24;
      const char *fl = e >= 6 ? "\xE2\x96\xB2 en hausse" : e <= -6 ? "\xE2\x96\xBC en baisse" : "= stable";
      snprintf(b, sizeof(b), "%s (%+d dB)", fl, e);
      text(CX[6], y + 3, b, 1, e >= 6 ? C_VERT : e <= -6 ? C_AMBRE : C_TEXTE);
    } else text(CX[6], y + 3, "\xE2\x80\x94", 1, C_GRIS);
  }
  if (propAlerteTxt[0]) { text(22, 376, "Derni\xC3\xA8re alerte :", 1, C_GRIS); text(160, 376, propAlerteTxt, 1, C_VERT); }
  else text(22, 380, "Toucher une station : courbe du signal re\xC3\xA7u. Tendance : dernier niveau / moyenne 24 h.", 9, C_GRIS);
}
// ---- courbes : axes communs (S1 à S9+40, heures locales), une station ou toutes ensemble
static const int PX0 = 66, PX1 = 776, PY0 = 84, PY1 = 326;
static uint32_t pT0 = 0, pW = 3600;
static float propX(uint32_t t) { return PX0 + (float)(int32_t)(t - pT0) * (PX1 - PX0) / pW; }
static float propY(int dbm) {
  int dMin = sMetreS9 - 54, dMax = sMetreS9 + 40, v = constrain(dbm, dMin, dMax);
  return PY1 - (float)(v - dMin) * (PY1 - PY0) / (dMax - dMin);
}
static void propAxes() {
  uint32_t now = time(nullptr); pW = PROP_FEN[propFen]; pT0 = now - pW;
  static const int GR[7] = {-48, -36, -24, -12, 0, 20, 40};      // S1, S3, S5, S7, S9, S9+20, S9+40
  static const char *const GL[7] = {"S1", "S3", "S5", "S7", "S9", "+20", "+40"};
  for (int g = 0; g < 7; g++) {
    float y = propY(sMetreS9 + GR[g]);
    fillRectA(PX0, (int)y, PX1 - PX0, 1, g == 4 ? RGB(0x4A5260) : RGB(0x262B33), 255);
    text(PX0 - 8 - textWidth(GL[g], 9), (int)y - 5, GL[g], 9, g == 4 ? C_TEXTE : C_GRIS);
  }
  static const uint32_t PAS[9] = {600, 1800, 3600, 7200, 4 * 3600, 6 * 3600, 12 * 3600, 86400, 5 * 86400};
  uint32_t pas = PAS[propFen];
  long dec;                                             // décalage de l'heure locale (repères à heure ronde locale)
  { time_t z = now; struct tm l; localtime_r(&z, &l);
    dec = (long)(l.tm_hour * 3600 + l.tm_min * 60 + l.tm_sec) - (long)(now % 86400);
    if (dec > 14 * 3600) dec -= 86400; if (dec < -12 * 3600) dec += 86400; }
  for (uint32_t t = ((pT0 + dec) / pas + 1) * pas - dec; t <= now; t += pas) {
    float x = propX(t);
    fillRectA((int)x, PY0, 1, PY1 - PY0, RGB(0x1E2329), 255);
    char l[16]; time_t z = t; struct tm lt; localtime_r(&z, &lt);
    if (pW <= 86400) snprintf(l, sizeof(l), "%02d:%02d", lt.tm_hour, lt.tm_min);
    else if (pW <= 4 * 86400) snprintf(l, sizeof(l), "%02d/%02d %02dh", lt.tm_mday, lt.tm_mon + 1, lt.tm_hour);
    else snprintf(l, sizeof(l), "%02d/%02d", lt.tm_mday, lt.tm_mon + 1);
    int w = textWidth(l, 9);
    if (x - w / 2 > PX0 - 20 && x + w / 2 < PX1 + 10) text((int)x - w / 2, PY1 + 6, l, 9, C_GRIS);
  }
}
// mesures d'une station : directes reliées (moins de 45 min d'écart) ; relais en gris si demandé
struct PropStat { int nd, nr, nx, vmin, vmax; long som; };
static PropStat propTracer(const PropRec *b, int n, uint16_t coul, bool relais) {
  PropStat st = {0, 0, 0, 9999, -9999, 0};
  uint32_t now = pT0 + pW;
  float px = 0, py = 0; uint32_t pt = 0; bool pv = false;
  for (int i = 0; i < n; i++) {
    const PropRec &r = b[i];
    if (r.t < pT0 || r.t > now + 60) continue;
    float x = propX(r.t);
    if (r.dbm == INT16_MIN) { if (relais) fillRectA((int)x, PY1 - 6, 1, 6, C_AMBRE, 255); st.nx++; continue; }
    float y = propY(r.dbm);
    if (r.direct) {
      if (pv && r.t - pt < 2700) satLigne(px, py, x, y, coul, 210);
      discAA(x, y, pW <= 86400 ? 2.6f : 1.8f, coul);
      px = x; py = y; pt = r.t; pv = true; st.nd++;
      st.vmin = min(st.vmin, (int)r.dbm); st.vmax = max(st.vmax, (int)r.dbm); st.som += r.dbm;
    } else { if (relais) discAA(x, y, 1.8f, RGB(0x8A929C)); st.nr++; }
  }
  return st;
}
static void propFenetres() {
  for (int i = 0; i < 9; i++) btn(8 + i * 87, 356, 82, 40, PROP_FEN_NOM[i], B_PROP_W0 + i, propFen == i, false, false, 1);
}
static void drawPropCourbe() {
  const PropSta &s = propSta[propSel];
  lcdFrame(6, 44, 788, 306);
  propFenetres();
  if (!drawDynamic()) return;
  if (propBufSta != propSel || propBufSeq != propSeq) {   // mesures relues (nouvelle station ou nouvelle mesure)
    static int cap = 0;
    propBufN = propLire(s.nom, propBuf, cap); propBufSta = propSel; propBufSeq = propSeq;
  }
  propAxes();
  PropStat st = propTracer(propBuf, propBufN, C_VERT, true);
  char l[160], a[16], b[16], c[16];
  if (st.nd) {
    propSTexte(st.vmin, a, sizeof(a)); propSTexte(st.vmax, b, sizeof(b)); propSTexte((int)(st.som / st.nd), c, sizeof(c));
    snprintf(l, sizeof(l), "%s  \xC2\xB7  %s  \xC2\xB7  %d mesures directes : min %s, max %s, moy. %s%s", s.nom, PROP_FEN_NOM[propFen], st.nd, a, b, c,
             st.nr ? "  \xC2\xB7  gris : par un digipeater" : "");
  } else snprintf(l, sizeof(l), "%s  \xC2\xB7  %s  \xC2\xB7  aucune mesure directe sur cette p\xC3\xA9riode%s", s.nom, PROP_FEN_NOM[propFen],
                  st.nr ? " (gris : par un digipeater)" : st.nx ? " (traits : re\xC3\xA7ue sans niveau)" : "");
  text(18, 56, l, 1, C_TEXTE);
}
// toutes les stations suivies sur la même courbe : une couleur chacune (mesures directes seulement)
static const uint16_t PROP_COUL[PROP_N] = {
  RGB(0x46D483), RGB(0x4FB3FF), RGB(0xFFB13B), RGB(0xFF6B6B), RGB(0xC79BFF), RGB(0x5FE0D8),
  RGB(0xF2E15A), RGB(0xFF8FD0), RGB(0xA8E05F), RGB(0xFFFFFF), RGB(0xB08A5A), RGB(0x8FA3FF)};
static PropRec *propTous[PROP_N]; static int propTousN[PROP_N], propTousCap[PROP_N]; static uint32_t propTousSeq = 0xFFFFFFFF;
static void drawPropTous() {
  lcdFrame(6, 44, 788, 306);
  propFenetres();
  if (!drawDynamic()) return;
  if (propTousSeq != propSeq) {                         // fichiers relus après chaque nouvelle mesure
    for (int k = 0; k < propNb; k++) propTousN[k] = propLire(propSta[k].nom, propTous[k], propTousCap[k]);
    propTousSeq = propSeq;
  }
  propAxes();
  int x = 18, y = 52;                                   // légende : chaque indicatif dans sa couleur, et ses mesures
  for (int k = 0; k < propNb; k++) {
    PropStat st = propTracer(propTous[k], propTousN[k], PROP_COUL[k], false);
    char l[32]; snprintf(l, sizeof(l), "%s (%d)", propSta[k].nom, st.nd);
    int w = 14 + textWidth(l, 9) + 14;
    if (x + w > 780) { x = 18; y += 14; }
    fillRectA(x, y + 4, 10, 3, PROP_COUL[k], 255);
    text(x + 14, y, l, 9, st.nd ? PROP_COUL[k] : C_GRIS);
    x += w;
  }
}
static void drawPropPage() {
  propLire();
  if (propSel >= propNb || (propSel == -2 && !propNb)) propSel = -1;
  drawHeader(propSel == -1 ? "Suivi de propagation" : propSel == -2 ? "Suivi \xC2\xB7 toutes les stations" : "Suivi \xC2\xB7 courbe du signal re\xC3\xA7u");
  if (propSel == -1) drawPropListe(); else if (propSel == -2) drawPropTous(); else drawPropCourbe();
  if (propSel == -2) btn(8, 404, 190, 44, "Liste", B_PROP_LISTE);
  else if (propSel >= 0) {
    btn(8, 404, 190, 44, "Liste", B_PROP_LISTE);
    btn(204, 404, 190, 44, "Ne plus suivre", B_PROP_RETIRER);
  } else {                                              // alertes : seuil et courriel
    char a[32];
    if (PROP_SEUILS[propSeuil]) snprintf(a, sizeof(a), "Alerte : +%d dB", PROP_SEUILS[propSeuil]); else strcpy(a, "Alerte : arr\xC3\xAAt");
    btn(8, 404, 150, 44, a, B_PROP_SEUIL, propSeuil != 0, false, false, 1);
    btn(162, 404, 150, 44, propCourriel ? "Courriel : oui" : "Courriel : non", B_PROP_COURRIEL, propCourriel, false, false, 1);
    btn(316, 404, 150, 44, "Toutes les courbes", B_PROP_TOUS, false, false, propNb == 0, 1);
    btn(470, 404, 122, 44, "Effacer tout", B_PROP_EFFACER, false, false, false, 1);
  }
  btn(596, 404, 196, 44, "Retour", B_BACK);
}
static bool propBouton(int id) {
  if (id >= B_PROP_L0 && id < B_PROP_L0 + PROP_N) { if (id - B_PROP_L0 < propNb) propSel = id - B_PROP_L0; pageCacheVider(P_PROP); return true; }
  if (id >= B_PROP_W0 && id < B_PROP_W0 + 9) { propFen = id - B_PROP_W0; prefs.putUChar("propF", propFen); return true; }
  if (id == B_PROP_LISTE) { propSel = -1; pageCacheVider(P_PROP); return true; }
  if (id == B_PROP_EFFACER) {                           // deux appuis en 3 s : toutes les mesures effacées
    static uint32_t t1 = 0;
    if (millis() - t1 > 3000) { t1 = millis(); setStatus("SUIVI : APPUYER ENCORE POUR EFFACER TOUTES LES MESURES", C_AMBRE); return true; }
    t1 = 0;
    propEffacerTout();
    setStatus("\x01SUIVI : TOUTES LES MESURES EFFAC\xC3\x89" "ES (STATIONS GARD\xC3\x89" "ES)", C_VERT);
    return true;
  }
  if (id == B_PROP_TOUS) { if (propNb) propSel = -2; pageCacheVider(P_PROP); return true; }
  if (id == B_PROP_SEUIL) { propSeuil = (propSeuil + 1) % 4; prefs.putUChar("propA", propSeuil); return true; }
  if (id == B_PROP_COURRIEL) { propCourriel = !propCourriel; prefs.putBool("propC", propCourriel); return true; }
  if (id == B_PROP_RETIRER) {
    static uint32_t t1 = 0;
    if (millis() - t1 > 3000) { t1 = millis(); setStatus("SUIVI : APPUYER ENCORE POUR NE PLUS SUIVRE CETTE STATION", C_AMBRE); return true; }
    t1 = 0;
    if (propSel >= 0 && propSel < propNb) { char n[12]; strcpy(n, propSta[propSel].nom); propBasculer(n); }
    propSel = -1; pageCacheVider(P_PROP); return true;
  }
  return false;
}
// redessin : nouvelle mesure, et chaque minute (âges, « il y a … »)
static void propBoucle() {
  static uint32_t vs = 0, tm = 0;
  if (page != P_PROP || padOpen || dlgOpen || kbOpen) return;
  if (propSeq != vs || millis() - tm > 60000) { vs = propSeq; tm = millis(); needDraw = true; }
}
