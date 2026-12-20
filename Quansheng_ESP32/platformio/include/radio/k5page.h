// k5page.h – Quansheng : page web /k5 (atelier EEPROM / firmware, satellites, télécommande),
// fichiers (LittleFS), écran. Inclus juste avant setupWeb() : tout le programme est déjà déclaré.
//
// Fichiers : /k5/eeprom_<date>_<firmware>.bin        sauvegardes de l'EEPROM (8 Ko)
//            /k5/origine_<firmware>_<date>.bin        toute première sauvegarde, jamais effacée
//            /k5/avant_restauration_<date>_<fw>.bin   état gardé avant chaque restauration
//            /k5/fw/<nom>.bin                         firmwares déposés (officiel, compilé…)
// Aucune écriture en flash pendant un échange avec le poste (voir flushBackups).
#pragma once
#include "k5outils.h"

static bool k5LiaisonLibre() {
  return modele == M_QUANSHENG && !busy() && !txOn && !passerelle && !traceOn;
}
static void k5Redemarrer() { k5Restart(); }

static String k5DernierJob = "";                       // compte rendu du dernier travail (page web)
static bool k5SatAEnregistrer = false;
static int k5Relire = 0;                               // après un travail : 1 relire le poste, 2 et ses canaux

// ---------------------------------------------------------------- fichiers
static String k5Propre(const String &s, int max = 40) {    // nom de fichier sûr
  String r;
  for (unsigned i = 0; i < s.length() && (int)r.length() < max; i++) {
    char c = s[i];
    r += (isalnum((unsigned char)c) || c == '.' || c == '-' || c == '_') ? c : '_';
  }
  return r.length() ? r : String("x");
}

static bool k5OrigineExiste() {
  File d = LittleFS.open("/k5");
  if (!d) return false;
  for (File f = d.openNextFile(); f; f = d.openNextFile())
    if (String(f.name()).startsWith("origine_")) return true;
  return false;
}

static void k5EcrireEeprom() {                          // boucle principale, poste libre
  k5EeAEcrire = false;
  if (!fsOk || !k5Ee) return;
  char ts[24]; stamp(ts);
  String fw = k5Propre(k5EeFw[0] ? String(k5EeFw) : String("inconnu"), 20);
  LittleFS.mkdir("/k5");
  bool premiere = String(k5EePrefixe) == "eeprom" && !k5OrigineExiste();
  String nom = String("/k5/") + k5EePrefixe + "_" + ts + "_" + fw + ".bin";
  File f = LittleFS.open(nom, "w", true);
  bool ok = f && f.write(k5Ee, K5_EE) == (size_t)K5_EE;
  if (f) f.close();
  logf(ok ? "EEPROM enregistrée : %s\n" : "EEPROM : enregistrement impossible (%s)\n", nom.c_str());
  if (ok && premiere) {
    String o = String("/k5/origine_") + fw + "_" + ts + ".bin";
    File g = LittleFS.open(o, "w", true);
    if (g) { g.write(k5Ee, K5_EE); g.close(); logf("Première sauvegarde : copie gardée à part (%s).\n", o.c_str()); }
  }
}

static String k5ListeJson(const char *dir) {
  String j = "[";
  File d = LittleFS.open(dir);
  bool prem = true;
  if (d) for (File f = d.openNextFile(); f; f = d.openNextFile()) {
    if (f.isDirectory()) continue;
    j += String(prem ? "" : ",") + "{\"n\":\"" + f.name() + "\",\"t\":" + String((unsigned long)f.size()) + "}";
    prem = false;
  }
  return j + "]";
}

static bool k5NomValide(const String &n) { return n.length() && n.indexOf('/') < 0 && n.indexOf("..") < 0; }

// charge un fichier entier en PSRAM ; renvoie sa taille ou -1
static int k5Charger(const String &chemin, uint8_t *buf, int max) {
  File f = LittleFS.open(chemin, "r");
  if (!f) return -1;
  int n = f.size();
  if (n > max) { f.close(); return -1; }
  int lu = f.read(buf, n);
  f.close();
  return lu == n ? n : -1;
}

// ---------------------------------------------------------------- satellites : réglage gardé
static void k5SatCharger() {
  Preferences p;
  if (!p.begin("k5sat", true)) return;
  if (p.getBytesLength("sat") == sizeof(K5Sat)) p.getBytes("sat", &k5Sat, sizeof(K5Sat));
  k5PasRx = p.getUInt("pasrx", 25); k5PasTx = p.getUInt("pastx", 25);
  p.end();
  k5Sat.nom[sizeof(k5Sat.nom) - 1] = 0;
}
static void k5SatEnregistrer() {
  Preferences p;
  if (!p.begin("k5sat", false)) return;
  p.putBytes("sat", &k5Sat, sizeof(K5Sat));
  p.putUInt("pasrx", k5PasRx); p.putUInt("pastx", k5PasTx);
  p.end();
}

// ---------------------------------------------------------------- TLE (tâche réseau de meteo.h)
static uint32_t k5TleEssai = 0;
// priorité au mode SAT demandé : tant que l'orbite du satellite n'est pas lue, le réseau lui est réservé
// (iGate, stations d'Internet et orbites de la liste attendent) ; nouvel essai toutes les 20 s
static bool k5Prioritaire() {
  return (k5DopDemande == 1 || k5DopActif || page == P_SAT) && !(k5SgpPret && k5TleNorad == k5Sat.norad);
}
// deux sources : Celestrak (texte TLE), puis en secours tle.ivanstanojevic.me (JSON, mêmes éléments, repris
// de Celestrak) ; un second essai de Celestrak avant le secours (poignée de main TLS ratée, -1)
static bool k5TleRetenir(uint32_t norad, const String &nom, const String &l1, const String &l2, const char *source) {
  if (!l1.startsWith("1 ") || !l2.startsWith("2 ") || l1.length() < 60 || l1.length() >= 130 || l2.length() < 60 || l2.length() >= 130) return false;
  strncpy(k5Tle[0], nom.length() ? nom.c_str() : k5Sat.nom, 24); k5Tle[0][24] = 0;
  strcpy(k5Tle[1], l1.c_str()); strcpy(k5Tle[2], l2.c_str());
  k5TleNorad = norad; k5TleT = time(nullptr); k5TleErr[0] = 0;
  k5TleNouv = true;
  logf("Doppler : TLE de %s lu (%s).\n", k5Tle[0], source);
  return true;
}
static String k5JsonChamp(const String &js, const char *cle) {   // "cle" : "valeur" (valeur sans guillemet)
  String k = String("\"") + cle + "\"";
  int a = js.indexOf(k.c_str()); if (a < 0) return String();
  a += k.length();
  while (a < (int)js.length() && (js[a] == ' ' || js[a] == ':' || js[a] == '\t' || js[a] == '\n' || js[a] == '\r')) a++;
  if (a >= (int)js.length() || js[a] != '"') return String();
  int b = js.indexOf('"', a + 1); if (b < 0) return String();
  return js.substring(a + 1, b);
}
static volatile bool k5TleCourantDem = false, k5ListeDem = false;
static void k5TleCourant();
static String k5ListeErr;
// orbites de la liste : une requête par satellite (Celestrak, sinon le secours), recopiées pour l'ISS
static void k5ListeTravail() {
  int lus = 0, err = 0;
  for (int i = 0; i < K5_NL; i++) {
    if (k5TleCourantDem) { k5TleCourantDem = false; k5TleCourant(); }   // le satellite choisi passe avant la liste
    int j0 = -1;
    for (int j = 0; j < i; j++) if (K5_SATS[j].norad == K5_SATS[i].norad) { j0 = j; break; }
    if (j0 >= 0) { if (k5LTleT[j0]) { memcpy(k5LTle[i], k5LTle[j0], sizeof(k5LTle[i])); k5LTleT[i] = k5LTleT[j0]; } continue; }
    if (k5LTleT[i] && time(nullptr) - k5LTleT[i] < 12 * 3600) continue;
    char url[120]; String l1, l2;
    snprintf(url, sizeof(url), "https://celestrak.org/NORAD/elements/gp.php?CATNR=%lu&FORMAT=TLE", (unsigned long)K5_SATS[i].norad);
    String corps; int code = httpGet(url, corps);
    if (code == 200) {
      int a = 0;
      while (a < (int)corps.length()) {
        int b = corps.indexOf('\n', a); if (b < 0) b = corps.length();
        String x = corps.substring(a, b); x.trim(); a = b + 1;
        if (x.startsWith("1 ")) l1 = x; else if (x.startsWith("2 ")) l2 = x;
      }
    }
    if (l1.length() < 60 || l2.length() < 60) {
      snprintf(url, sizeof(url), "https://tle.ivanstanojevic.me/api/tle/%lu", (unsigned long)K5_SATS[i].norad);
      String js; if (httpGet(url, js) == 200) { l1 = k5JsonChamp(js, "line1"); l2 = k5JsonChamp(js, "line2"); }
    }
    if (l1.startsWith("1 ") && l2.startsWith("2 ") && l1.length() >= 60 && l1.length() < 130 && l2.length() >= 60 && l2.length() < 130) {
      k5LTleT[i] = 0;                                  // la tâche radio ne lit pas une orbite à moitié écrite
      strcpy(k5LTle[i][0], l1.c_str()); strcpy(k5LTle[i][1], l2.c_str());
      k5L[i] = K5LPass();
      k5LTleT[i] = time(nullptr); lus++;
    } else { err++; logf("Liste SAT : orbite de %s non lue (%d).\n", K5_SATS[i].nom, code); }
  }
  k5ListeErr = err ? String(err) + " orbite(s) non lue(s)" : String();
  if (lus) logf("Liste SAT : %d orbite(s) lue(s).\n", lus);
}
static void k5TleCourant();
static void k5TleTravail() {                           // appelé par la tâche réseau (k5TleEnCours)
  if (k5TleCourantDem) { k5TleCourantDem = false; k5TleCourant(); }
  if (k5ListeDem) { k5ListeDem = false; k5ListeTravail(); }
  k5TleEnCours = false;
}
static void k5TleCourant() {
  char url[120], err1[48] = "";
  uint32_t norad = k5Sat.norad;
  bool ok = false;
  for (int essai = 0; essai < 2 && !ok; essai++) {
    snprintf(url, sizeof(url), "https://celestrak.org/NORAD/elements/gp.php?CATNR=%lu&FORMAT=TLE", (unsigned long)norad);
    String corps;
    int code = httpGet(url, corps);
    String l[3]; int n = 0, a = 0;
    while (code == 200 && n < 3 && a < (int)corps.length()) {
      int b = corps.indexOf('\n', a); if (b < 0) b = corps.length();
      String x = corps.substring(a, b); x.trim();
      if (x.length()) l[n++] = x;
      a = b + 1;
    }
    ok = n == 3 && k5TleRetenir(norad, l[0], l[1], l[2], "Celestrak");
    if (!ok) {
      if (code == 200) snprintf(err1, sizeof(err1), "Celestrak : r\xC3\xA9ponse inattendue");
      else snprintf(err1, sizeof(err1), "Celestrak : %d%s%.24s", code, tlsErr[0] ? " " : "", tlsErr);
      logf("Doppler : TLE non lu (%s), essai %d/2 (Wi-Fi %d dBm, RAM interne libre %u Ko, plus grand bloc %u Ko).\n", err1, essai + 1,
           (int)WiFi.RSSI(), (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024), (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024));
      if (code > 0) break;                             // le serveur a répondu : inutile de réessayer
      delay(1500);
    }
  }
  if (!ok) {                                           // secours
    snprintf(url, sizeof(url), "https://tle.ivanstanojevic.me/api/tle/%lu", (unsigned long)norad);
    String js;
    int code = httpGet(url, js);
    ok = code == 200 && k5TleRetenir(norad, k5JsonChamp(js, "name"), k5JsonChamp(js, "line1"), k5JsonChamp(js, "line2"), "tle.ivanstanojevic.me");
    if (!ok) {
      snprintf(k5TleErr, sizeof(k5TleErr), "%.40s ; secours : %d", err1, code);
      logf("Doppler : TLE non lu (%s).\n", k5TleErr);
    }
  }
}
static void k5TleLancer() {
  // orbite déjà lue pour la liste des satellites (moins de 12 h) : prise aussitôt, sans Internet
  for (int i = 0; i < K5_NL; i++)
    if (K5_SATS[i].norad == k5Sat.norad && k5LTleT[i] && time(nullptr) - k5LTleT[i] < 12 * 3600) {
      char n[24]; snprintf(n, sizeof(n), "%s", K5_SATS[i].norad == 25544 ? "ISS" : K5_SATS[i].nom);
      if (k5TleRetenir(k5Sat.norad, String(n), String(k5LTle[i][0]), String(k5LTle[i][1]), "liste des satellites")) { k5TleEssai = millis(); return; }
    }
  if (k5TleEnCours) { k5TleCourantDem = true; return; }   // lecture de la liste en cours : ce satellite d'abord
  if (WiFi.status() != WL_CONNECTED || !tacheReseau()) return;
  k5TleEssai = millis();
  k5TleCourantDem = true;
  k5TleEnCours = true;
  xTaskNotifyGive(meteoTask);
}
static uint32_t k5ListeEssai = 0;
static void k5ListeLancer() {                          // orbites de la liste manquantes ou de plus de 12 h
  if (k5Prioritaire()) return;                         // l'orbite du satellite choisi d'abord
  bool vieux = false;
  for (int i = 0; i < K5_NL; i++) if (!k5LTleT[i] || time(nullptr) - k5LTleT[i] > 12 * 3600) vieux = true;
  if (!vieux || k5TleEnCours || WiFi.status() != WL_CONNECTED || !tacheReseau()) return;
  if (k5ListeEssai && millis() - k5ListeEssai < 300000) return;
  k5ListeEssai = millis();
  k5ListeDem = true;
  k5TleEnCours = true;
  xTaskNotifyGive(meteoTask);
}

// ---------------------------------------------------------------- travaux terminés
static void k5JobFini(JobType t, bool ok) {
  const char *quoi = t == J_K5_SAUVER ? "Sauvegarde de l'EEPROM" : t == J_K5_RESTAURER ? "Restauration de l'EEPROM" : "Programmation du firmware";
  k5DernierJob = String(quoi) + (ok ? " : réussie." : String(" : ÉCHEC – ") + radioErr);
  if (!ok) return;                                     // erreur : fenêtre habituelle de jobFinished
  if (t == J_K5_SAUVER) setStatus("EEPROM SAUVEGARDÉE (PAGE WEB /K5)", C_VERT);
  else if (t == J_K5_RESTAURER) { setStatus("EEPROM RESTAURÉE : RELECTURE", C_VERT); k5Relire = 2; }
  else if (k5FlashRallumer) {
    setStatus("FIRMWARE PROGRAMMÉ : ÉTEINDRE ET RALLUMER LE POSTE", C_VERT);
    k5DernierJob = "Programmation du firmware : réussie. Éteindre puis rallumer le poste (sans PTT), puis Lire.";
  } else { setStatus("FIRMWARE PROGRAMMÉ : RELECTURE", C_VERT); k5Relire = 1; }
}

// ---------------------------------------------------------------- boucle principale
static bool satListe = false;                          // page SAT : liste des satellites affichée
// filtre de la liste (et du bip de lever) : 0 tous, 1 sans la BLU, 2 BLU seulement (gardé en mémoire)
static int satFiltre = -1;
static int satFiltreLu() { if (satFiltre < 0) satFiltre = constrain((int)prefs.getUChar("satFil", 0), 0, 2); return satFiltre; }
// ISS : un seul satellite à l'écran (liste, flèches, alertes) ; le mode (répéteur FM, phonie, simplex,
// APRS, SSTV) se choisit dans le menu déroulant de la page SAT. satIssIdx() : ligne du tableau retenue.
static const uint32_t ISS_NORAD = 25544;
static int satIssChoix = -1;
static bool satIssAuto = true;                           // mode de l'ISS détecté automatiquement (sinon choisi au menu)
static int satIssIdx() {
  if (satIssChoix < 0) {
    satIssAuto = prefs.getBool("satIssA", true); k5IssAuto = satIssAuto;
    int d = -1;
    for (int i = 0; i < K5_NSATS; i++) if (K5_SATS[i].norad == ISS_NORAD) { if (d < 0) d = i; if (!strcmp(K5_SATS[i].nom, "ISS phonie")) d = i; }
    int v = prefs.getUChar("satIss", 255);
    satIssChoix = v < K5_NSATS && K5_SATS[v].norad == ISS_NORAD ? v : d;
  }
  return satIssChoix;
}
static const char *satNomAff(const char *nom, uint32_t norad) { return norad == ISS_NORAD ? "ISS" : nom; }
static const char *satIssLib(int i) {                    // libellé du mode ISS dans le menu
  const char *n = K5_SATS[i].nom;
  if (!strcmp(n, "ISS FM")) return "R\xC3\xA9p\xC3\xA9teur FM (V/U)";
  if (!strcmp(n, "ISS phonie")) return "Phonie \xC3\xA9quipage";
  if (!strcmp(n, "ISS simplex")) return "Simplex 145.800";
  if (!strcmp(n, "ISS APRS")) return "APRS 145.825";
  if (!strcmp(n, "ISS SSTV")) return "SSTV (\xC3\xA9" "coute)";
  return n;
}
// gain de réception et AGC du poste (firmware K5EXT6) : touche « Gain » dans la barre du bas des pages
// de modes (APRS, SSTV, RTTY, SAT, Spectre), avant Retour ; elle ouvre un panneau (AGC, gain). Gardés.
static const char *const RF_GAIN_L[] = {"normal", "max +4 dB", "\xE2\x88\x92" "10 dB", "\xE2\x88\x92" "20 dB"};   // par rapport au réglage d'origine
static const char *const RF_GAIN_C[] = {"normal", "max", "-10 dB", "-20 dB"};   // petite police : pas de signe −   // touche du bas (court)
static const char *const RF_AGC_L[] = {"auto", "lent", "rapide", "arr\xC3\xAAt"};
static const char *const RF_GAIN_D[] = {"gain d'origine du poste (r\xC3\xA9" "f\xC3\xA9rence)", "gain maximum : pr\xC3\xA9" "ampli \xC3\xA0 fond, environ +4 dB, signaux faibles",
                                        "gain r\xC3\xA9" "duit d'environ 10 dB", "gain r\xC3\xA9" "duit d'environ 20 dB : \xC3\xA9metteur fort proche"};
static const char *const RF_AGC_D[] = {"AGC automatique (r\xC3\xA9glage du poste)", "AGC lent : r\xC3\xA9" "duit le gain plus tard (seuils 100 / 72 dB), signaux faibles",
                                       "AGC rapide : r\xC3\xA9" "duit le gain plus t\xC3\xB4t (seuils 68 / 40 dB), signaux forts", "AGC arr\xC3\xAAt\xC3\xA9 : gain fixe (valeur Gain)"};
static bool rfLu = false; static int rfMenuPage = -1;   // rfMenu : Quansheng_ESP32.ino
static void rfLire() {
  if (rfLu) return;
  rfLu = true;
  int g = prefs.getUChar("rfG", 255), a = prefs.getUChar("rfA", 255);
  if (g == 255) { int o = prefs.getUChar("k5Gain", 0) & 3; g = o; a = o ? 3 : 0; }   // réglage de la V9.90 (0 auto, 1-3 fixe)
  k5GainVoulu = g & 3; k5AgcVoulu = a & 3;
}
static int rfMenuX = 300;                              // panneau : 1 AGC, 2 gain (rfMenu = ouvert)
static uint8_t rfMenuType = 1;
// deux touches séparées dans la barre du bas : « AGC … » et « Gain … » ; chacune ouvre ses 4 choix
static void rfAgcBtn(int x, int y, int w, int h) {
  rfLire();
  char l[24]; snprintf(l, sizeof(l), "AGC %s", RF_AGC_L[k5AgcVoulu]);
  btn(x, y, w, h, l, B_RF_AGC, k5AgcVoulu != 0 || (rfMenu && rfMenuType == 1), false, false, 9);
  if (rfMenu && rfMenuType == 1 && page == rfMenuPage) rfMenuX = x;
}
static void rfGainBtn(int x, int y, int w, int h) {
  rfLire();
  char l[24]; snprintf(l, sizeof(l), "Gain %s", RF_GAIN_C[k5GainVoulu]);   // AGC arrêté : la touche AGC le dit
  btn(x, y, w, h, l, B_RF, k5GainVoulu != 0 || (rfMenu && rfMenuType == 2), false, false, 9);
  if (rfMenu && rfMenuType == 2 && page == rfMenuPage) rfMenuX = x;
}
static void rfMenuDessin() {                           // panneau sur une ligne, dans la partie droite de l'écran
  if (!rfMenu) return;                                 // (x 342 à 792 : n'empiète pas sur le cadre de gauche)
  if (page != rfMenuPage) { rfMenu = false; return; }
  const bool ag = rfMenuType == 1;
  const int X = 342, W = 450, H = 50, Y = 404 - H - 8;
  addHit(0, 0, 800, 480, B_RF_FERME);
  if (drawDynamic()) {
    fillRectA(X - 2, Y - 2, W + 4, H + 4, C_AMBRE, 255);
    fillRectA(X, Y, W, H, RGB(0x141C24), 255);
    text(X + 8, Y + H / 2 - fontCap(2) / 2, ag ? "AGC" : "Gain", 2, C_AMBRE);
  }
  uint8_t cur = ag ? k5AgcVoulu : k5GainVoulu;
  for (int k = 0; k < 4; k++)
    colorBtn(X + 62 + k * 97, Y + 6, 92, H - 12, ag ? RF_AGC_L[k] : RF_GAIN_L[k], (ag ? B_RF_A0 : B_RF_G0) + k, k == cur ? BT_AMBRE : BT_BLEU, 1);
}
static bool rfBouton(int id) {
  if (id == B_RF || id == B_RF_AGC) {
    uint8_t t = id == B_RF_AGC ? 1 : 2;
    rfLire(); rfMenu = !(rfMenu && rfMenuType == t); rfMenuType = t; rfMenuPage = page; return true;
  }
  if (id == B_RF_FERME) { rfMenu = false; return true; }
  bool ag = id >= B_RF_A0 && id < B_RF_A0 + 4, ga = id >= B_RF_G0 && id < B_RF_G0 + 4;
  if (!ag && !ga) return false;
  if (ag) k5AgcVoulu = id - B_RF_A0; else k5GainVoulu = id - B_RF_G0;
  rfMenu = false;                                      // choix fait : panneau fermé
  prefs.putUChar("rfG", k5GainVoulu); prefs.putUChar("rfA", k5AgcVoulu);
  pageCacheVider(page);                                // touche « Gain » allumée ou non
  if (k5ExtVer && (!k5ExtA(0x0611) || k5ExtVer < 6)) setStatus("GAIN / AGC : PROGRAMMER LE FIRMWARE OEFW-K5EXT10 DANS LE POSTE", C_AMBRE);
  else setStatus(String("\x01") + (ag ? RF_AGC_D[k5AgcVoulu] : RF_GAIN_D[k5GainVoulu]) + (k5SessionOk ? "" : " (envoy\xC3\xA9 \xC3\xA0 la prochaine liaison)"), C_VERT);
  return true;
}
static bool satFiltreGarde(int i) {
  if (K5_SATS[i].norad == ISS_NORAD && i != satIssIdx()) return false;   // ISS : le mode choisi seulement
  bool blu = !strcmp(K5_MODES[i], "BLU"); int f = satFiltreLu();
  return f == 0 || (f == 1 && !blu) || (f == 2 && blu);
}
// un satellite se lève au QTH (élévation > 0) : message à l'écran, journal, et compteur lu par le
// programme PC (page /sat/lever) qui fait le bip ; une fois par passage et par satellite (ISS : une fois)
static void k5LeverVerifier() {
  time_t now = time(nullptr);
  if (now < (time_t)K5_HEURE_MIN) return;
  for (int i = 0; i < K5_NL; i++) {
    bool premier = true;
    for (int j = 0; j < i; j++) if (K5_SATS[j].norad == K5_SATS[i].norad) { premier = false; break; }
    if (!premier || !k5LTleT[i] || !satFiltreGarde(i)) continue;
    K5LPass L = k5L[i];
    if (!L.ok || !L.aos || now < L.aos || now >= L.los || k5Annonce[i] == L.aos) continue;
    k5Annonce[i] = L.aos;
    const char *nom = K5_SATS[i].norad == 25544 ? "ISS" : K5_SATS[i].nom;
    struct tm lt; localtime_r(&L.los, &lt);
    snprintf(k5LeverTxt, sizeof(k5LeverTxt), "%s visible du QTH : \xC3\xA9l. max %.0f\xC2\xB0, jusqu'\xC3\xA0 %02d:%02d",
             nom, L.elMax, lt.tm_hour, lt.tm_min);
    k5LeverSeq++;
    setStatus(String("\x01SAT : ") + k5LeverTxt, C_VERT);
    logf("SAT : %s\n", k5LeverTxt);
  }
}
// bip de 1750 Hz au lever du satellite choisi : son envoyé par la carte sur sa sortie audio (vers le
// poste), SANS passer en émission (PTT jamais actionné) ; trois bips de 0,3 s. Désactivé par défaut.
// alarme au lever du satellite suivi : « SAT » en morse (k5outils.h : MORSE_SAT), par la sortie audio de
// la carte (ampli BF) ou par le haut-parleur du poste (firmware K5EXT2 ou plus, commande 0x060B).
// Réglage : page Réglages, onglet Poste (non / par la carte / par le poste).
static bool satBip1750 = false, satBip1750Lu = false;   // alarme en marche (préférences « satB17 », gardées)
static uint8_t satBipPar = 0;                          // 0 : par la sortie audio de la carte, 1 : par le haut-parleur du poste
static bool satBip1750Lire() { if (!satBip1750Lu) { satBip1750Lu = true; satBip1750 = prefs.getBool("satB17", false); satBipPar = prefs.getUChar("satB17p", 0); } return satBip1750; }
static bool satBipPoste() { satBip1750Lire(); return satBipPar == 1 && k5ExtVer && k5ExtA(0x060B); }
static int satAlarmeEtat() { return !satBip1750Lire() ? 0 : satBipPar == 1 ? 2 : 1; }   // 0 non, 1 carte, 2 poste
static void k5BipJouer();
static void satAlarmeRegler(int sens) {                // Réglages : non -> carte -> poste
  int e = (satAlarmeEtat() + sens + 3) % 3;
  satBip1750 = e != 0; if (e) satBipPar = e == 2 ? 1 : 0;
  prefs.putBool("satB17", satBip1750); prefs.putUChar("satB17p", satBipPar);
  if (e) k5BipJouer();                                 // essai tout de suite
}
static int k5BipEtape = 0;                             // alarme par la carte : 1 en cours
static void k5BipJouer() {
  if (satBipPoste()) {
    if (k5Req == K5R_AUCUNE) { k5Req = K5R_TON; return; }
    logf("SAT : alarme du poste report\xC3\xA9" "e (demande en cours).\n");
  }
  if (txOn || auTxOn || aprsTxPhase) { logf("SAT : alarme non jou\xC3\xA9" "e (sortie audio occup\xC3\xA9" "e).\n"); return; }
  k5BipEtape = 1;
}
static void k5Bip1750Boucle() {
  static time_t aosVu = 0; static uint32_t tFin = 0; static int pos = -1; static bool son = false;
  int &etape = k5BipEtape;
  time_t now = time(nullptr);
  if (!etape) {
    if (!satBip1750Lire() || !k5SgpPret || !k5Pos.aos || k5TleNorad != k5Sat.norad) return;
    if (now < k5Pos.aos || now >= k5Pos.los || aosVu == k5Pos.aos) return;
    aosVu = k5Pos.aos;
    logf("SAT : %s au-dessus du QTH, alarme (SAT en morse).\n", k5Sat.nom);
    setStatus(String("\x01SAT : ") + satNomAff(k5Sat.nom, k5Sat.norad) + " au-dessus du QTH", C_VERT);
    k5BipJouer();
    return;
  }
  if (txOn) { auTxStop(); etape = 0; pos = -1; son = false; return; }   // émission demandée entre-temps : on se retire
  const char *m = MORSE_SAT;
  if (pos < 0) { pos = 0; son = false; tFin = millis(); }
  if ((int32_t)(millis() - tFin) < 0) return;
  if (son) {                                           // fin du symbole : silence
    auTxStop(); son = false;
    uint16_t g = morseApres(m, pos);
    pos++;
    if (!m[pos]) { etape = 0; pos = -1; return; }
    if (m[pos] == ' ') pos++;
    tFin = millis() + g;
  } else {                                             // symbole suivant
    auTxStart(MORSE_HZ, auNiveau); son = true;
    tFin = millis() + morseDuree(m[pos]);
  }
}
static void k5Boucle() {
  k5Bip1750Boucle();
  static bool init = false;
  if (!init) { init = true; k5SatCharger(); }
  k5QthLat = METEO_LAT; k5QthLon = METEO_LON;
  static uint32_t tPage = 0;                           // page SAT : rafraîchie chaque seconde
  if (page == P_SAT && millis() - tPage > 1000 && !padOpen && !dlgOpen && !kbOpen && !ddOpen && !edOpen) { tPage = millis(); needDraw = true; }
  k5ListeVue = page == P_SAT && satListe;
  k5ListeLancer();                                     // orbites de la liste : manquantes ou de plus de 12 h
  k5LeverVerifier();
  if (busy()) return;
  if (k5EeAEcrire && !k5LiaisonUtilisee()) k5EcrireEeprom();
  if (k5SatAEnregistrer) { k5SatAEnregistrer = false; k5SatEnregistrer(); }
  // orbite : à la demande, puis toutes les 12 h pendant le suivi (essai toutes les 2 min au plus)
  bool tleVieux = k5TleNorad != k5Sat.norad || !k5TleT || time(nullptr) - k5TleT > 12 * 3600;
  if (tleVieux && (k5DopActif || k5DopDemande == 1 || page == P_SAT) && (!k5TleEssai || millis() - k5TleEssai > (k5Prioritaire() ? 20000u : 120000u))) k5TleLancer();
  // SO-50 : 2,5 s de porteuse avec le ton 74,4 Hz pour armer le répéteur
  static uint32_t armT0 = 0;
  if (k5ArmEtat == 2) {
    if (!armT0) { setPtt(true); armT0 = millis(); if (!txOn) { armT0 = 0; k5ArmEtat = 3; } }
    else if (millis() - armT0 > 2500) { setPtt(false); armT0 = 0; k5ArmEtat = 3; logf("SO-50 : porteuse d'armement envoyée (74,4 Hz).\n"); }
  }
  if (k5DopRelire) { k5DopRelire = false; k5Relire = 1; }
  if (k5Relire) {                                      // jobFinished est terminé : relecture du poste
    nextCmd = k5Relire == 2 ? "Relecture après restauration" : "Relecture du poste";
    startJob(J_READ, k5Relire == 2 ? AF_CHANS : AF_NONE);
    k5Relire = 0;
    return;
  }
  static uint32_t tSt = 0;                             // en-tête : état du suivi toutes les 3 s
  if (k5DopActif && millis() - tSt > 3000 && !txOn && page != P_SAT) {   // la page SAT montre déjà tout
    tSt = millis();
    char m[96];
    if (k5Pos.pret) snprintf(m, sizeof(m), "\x01" "DOPPLER %s : ÉL %.0f°  RX %lu.%04lu", k5Sat.nom, k5Pos.el,
                             (unsigned long)(k5Pos.rx / 100000), (unsigned long)(k5Pos.rx % 100000 / 10));
    else snprintf(m, sizeof(m), "\x01" "DOPPLER %s : ATTENTE DE L'ORBITE", k5Sat.nom);
    setStatus(m, C_VERT);
  }
  if (k5DopMsg[0]) { setStatus(String("\x01") + "DOPPLER : " + k5DopMsg, C_ROUGE); logf("Doppler : %s\n", k5DopMsg); k5DopMsg[0] = 0; }
}

// ---------------------------------------------------------------- page web
static const char PAGE_K5[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Quansheng – atelier</title>
<style>body{font-family:sans-serif;background:#16181c;color:#e8e6e1;margin:16px;max-width:900px}
h1{font-size:20px;color:#f2a623}h2{font-size:16px;color:#f2a623;margin-top:24px;border-top:1px solid #333;padding-top:12px}
button,label.b{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px;padding:8px 12px;margin:3px;font-size:14px;cursor:pointer;display:inline-block}
button.r{background:#7d2f2f}button.v{background:#2f7d3a}input,select{background:#0c0d0f;color:#e8e6e1;border:1px solid #555;padding:6px;border-radius:4px}
pre,.box{background:#0c0d0f;border:1px solid #333;padding:10px;white-space:pre-wrap}table{border-collapse:collapse}td{padding:3px 8px}
.p{height:14px;background:#333;border-radius:7px;overflow:hidden}.p div{height:100%;background:#f2a623;width:0}
a{color:#f2a623}.g{color:#9aa}.kp button{width:66px}</style></head><body>
<h1>Quansheng UV-K5 – atelier et satellites</h1>
<div class="box" id="poste">…</div>
<div id="job" style="display:none"><p id="jl"></p><div class="p"><div id="jp"></div></div>
<button class="r" onclick="g('/k5/annuler')">Annuler</button></div><p id="jr" class="g"></p>

<h2>1. Sauvegarde de l'EEPROM (canaux, réglages, étalonnage)</h2>
<p class="g">Le bootloader du poste ne permet pas de relire le firmware : on garde l'EEPROM (8 Ko, lue deux fois) et le
fichier du firmware (section 2). Faites une sauvegarde avant toute programmation. La toute première est gardée à part (origine_…).</p>
<button class="v" onclick="g('/k5/sauver')">Sauvegarder l'EEPROM du poste</button>
<table id="ee"></table>
<p>Restaurer : <select id="zone"><option value="1">réglages et canaux (sans l'étalonnage)</option>
<option value="0">tout (y compris l'étalonnage)</option><option value="2">étalonnage seul</option></select>
<span class="g">— l'étalonnage est propre à CE poste : ne jamais restaurer celui d'un autre.</span></p>

<h2>2. Firmware</h2>
<p class="g">Déposez le firmware officiel Quansheng de votre poste (pour pouvoir revenir en arrière) et le firmware
modifié (firmware.packed.bin ou firmware.bin). Formats acceptés : fichier « emballé » (officiel, .packed.bin) ou image brute.</p>
<label class="b">Déposer un firmware…<input type="file" accept=".bin" style="display:none" onchange="dep(this.files[0])"></label>
<span id="dr"></span><table id="fw"></table>
<details><summary>Comment programmer</summary><ol>
<li>Sauvegardez l'EEPROM (section 1).</li><li>Éteignez le poste. Cliquez « Programmer » : l'ESP32 attend le bootloader 3 min.</li>
<li>Appuyez sur PTT et maintenez-le, allumez le poste (LED allumée, écran noir), relâchez PTT.</li>
<li>La programmation dure environ 25 s, puis le poste redémarre. Le bootloader n'est jamais modifié :
en cas d'échec, recommencez (ou reprogrammez le firmware officiel).</li></ol></details>

<h2>3. Satellites : suivi Doppler</h2>
<p class="g">Nécessite le firmware modifié (commandes étendues). Couper la double veille du poste. Le ton de montée est
appliqué au début du suivi ; à l'arrêt, le poste redémarre et reprend ses réglages.</p>
<p><select id="sp" onchange="pre()"></select> NORAD <input id="sn" size="6"> nom <input id="snom" size="10"><br>
descente <input id="sd" size="10"> MHz montée <input id="su" size="10"> MHz (0 : réception seule)
ton <input id="st" size="5"> Hz pas <input id="spas" size="4"> Hz <button onclick="sat()">Appliquer</button></p>
<div class="box" id="dop">…</div>
<button class="v" onclick="g('/k5/doppler?on=1')">Démarrer le suivi</button><button onclick="g('/k5/doppler?on=0')">Arrêter</button>
<button onclick="g('/k5/tle')">Relire l'orbite (TLE)</button>
<button onclick="if(confirm('Émettre 2,5 s avec 74,4 Hz sur la montée de SO-50 ?'))g('/k5/armer')">Armer SO-50</button>

<h2>4. Commandes directes (essais)</h2>
<p>RX <input id="frx" size="10"> TX <input id="ftx" size="10"> MHz <button onclick="g('/k5/freq?rx='+frx.value+'&tx='+(ftx.value||frx.value))">Régler</button>
<button onclick="g('/k5/etatposte')">État du poste</button><button onclick="g('/k5/mesure')">Mesurer le temps de réponse</button></p>
<div class="kp" id="kp"></div><p><label><input type="checkbox" id="kl"> appui long</label></p>
<pre id="rep">…</pre>
<p><a href="/">Page principale</a> · <a href="/journal" target="_blank">Journal</a></p><p style="height:40px"></p>
<div id="ar" style="position:fixed;left:0;right:0;bottom:0;background:#2a2e35;border-top:1px solid #555;padding:9px 16px;display:none"></div>
<script>
const $=id=>document.getElementById(id);
function g(u){fetch(u).then(r=>r.text()).then(t=>{const a=$('ar');a.textContent=t;a.style.display='block';maj();liste();});}
function mhz(f){return (f/100000).toFixed(5);}
function hm(t){if(!t)return'—';const d=new Date(t*1000);return d.toLocaleTimeString().slice(0,5);}
function maj(){fetch('/k5/etat.json').then(r=>r.json()).then(e=>{
$('poste').textContent=(e.q?'':'Poste choisi : Baofeng (choisir Quansheng dans Outils). ')+'Firmware : '+(e.fw||'?')+
(e.ext?'  ·  commandes étendues v'+e.ext+' ('+e.cmds+')':'  ·  sans commandes étendues')+(e.bl?'  ·  bootloader '+e.bl:'');
$('job').style.display=e.job?'block':'none';$('jl').textContent=e.job+' – '+e.lbl+' '+e.pct+' %';$('jp').style.width=e.pct+'%';
if(e.fin)$('jr').textContent=e.fin;
const s=e.sat,p=e.pos;let d='Satellite '+s.nom+' (NORAD '+s.norad+')  ·  orbite : '+(e.tle?e.tle:'non lue')+(e.tleErr?'  ('+e.tleErr+')':'')+'\n';
if(p.pret)d+='Azimut '+p.az.toFixed(0)+'°  élévation '+p.el.toFixed(1)+'°  distance '+p.dist.toFixed(0)+' km  vitesse radiale '+p.vr.toFixed(3)+' km/s\n'+
'RX corrigée '+mhz(p.rx)+(p.tx?'  TX corrigée '+mhz(p.tx):'')+' MHz\n'+(p.aos?((p.vis?'Passage en cours':'Prochain passage')+' : '+hm(p.aos)+' → '+hm(p.los)+', élévation max '+p.elmax.toFixed(0)+'°'):'');
d+='\nSuivi : '+(e.dop?'ACTIF, '+e.envois+' correction(s)':'arrêté');$('dop').textContent=d;
if(e.rep)$('rep').textContent=e.rep;});}
function ligne(t,f,d){let h='';for(const x of f){const o=x.n.startsWith('origine_');
h+='<tr><td>'+x.n+'</td><td class="g">'+x.t+' o</td><td><a href="/k5/telecharger?d='+d+'&f='+x.n+'">télécharger</a></td>';
h+=d=='ee'?'<td><button onclick="res(\''+x.n+'\')">Restaurer</button></td>':'<td><button class="r" onclick="prog(\''+x.n+'\')">Programmer</button></td>';
h+='<td>'+(o?'':'<button onclick="if(confirm(\'Supprimer '+x.n+' ?\'))g(\'/k5/supprimer?d='+d+'&f='+x.n+'\')">×</button>')+'</td></tr>';}
$(t).innerHTML=h||'<tr><td class="g">aucun fichier</td></tr>';}
function liste(){fetch('/k5/fichiers.json').then(r=>r.json()).then(j=>{ligne('ee',j.ee,'ee');ligne('fw',j.fw,'fw');});}
function res(n){const z=$('zone');if(confirm('Restaurer « '+z.options[z.selectedIndex].text+' » depuis '+n+' ?\nL\'EEPROM actuelle est sauvegardée avant.'))g('/k5/restaurer?f='+n+'&zone='+z.value);}
function prog(n){if(confirm('Programmer '+n+' dans le poste ?\n\nAvez-vous sauvegardé l\'EEPROM ? Après OK : éteindre le poste, PTT appuyé, l\'allumer.'))g('/k5/programmer?f='+n);}
function dep(f){if(!f)return;const fd=new FormData();fd.append('f',f,f.name);$('dr').textContent='envoi…';
fetch('/k5/firmware',{method:'POST',body:fd}).then(r=>r.text()).then(t=>{$('dr').textContent=t;liste();});}
let P=[];function pre(){const s=P[$('sp').value];if(!s)return;$('sn').value=s.norad;$('snom').value=s.nom;$('sd').value=mhz(s.down);$('su').value=s.up?mhz(s.up):0;$('st').value=s.ton/10;}
function sat(){g('/k5/sat?norad='+$('sn').value+'&nom='+encodeURIComponent($('snom').value)+'&down='+$('sd').value+'&up='+$('su').value+'&ton='+$('st').value+'&pas='+$('spas').value);}
fetch('/k5/sats.json').then(r=>r.json()).then(j=>{P=j.pre;$('sp').innerHTML=P.map((s,i)=>'<option value="'+i+'">'+s.nom+'</option>').join('')+'<option value="-1">(personnalisé)</option>';
$('sp').value=-1;$('sn').value=j.cur.norad;$('snom').value=j.cur.nom;$('sd').value=mhz(j.cur.down);$('su').value=j.cur.up?mhz(j.cur.up):0;$('st').value=j.cur.ton/10;$('spas').value=j.pas;});
const K=[['1','1'],['2','2'],['3','3'],['MENU','M'],['4','4'],['5','5'],['6','6'],['▲','U'],['7','7'],['8','8'],['9','9'],['▼','D'],['*','*'],['0','0'],['F','F'],['EXIT','E']];
function tk(c){g('/k5/touches?k='+encodeURIComponent(c)+($('kl').checked?'&long=1':''));}
$('kp').innerHTML=K.map((k,i)=>'<button onclick="tk(\''+k[1]+'\')">'+k[0]+'</button>'+(i%4==3?'<br>':'')).join('');
setInterval(maj,1000);maj();liste();</script></body></html>)HTML";

static uint8_t *k5UpBuf = nullptr;
static size_t k5UpN = 0;
static bool k5UpTrop = false;
static String k5UpNom;
static const size_t K5_UP_MAX = K5_FW_MAX + 64;

static uint32_t k5Mhz(const String &s) {                  // « 436.795 » -> 43679500 (10 Hz)
  double v = s.toDouble();
  return v > 0 && v < 1300 ? (uint32_t)llround(v * 100000.0) : 0;
}

static String k5Json(const char *s) {                      // texte -> chaîne JSON
  String r = "\"";
  for (const char *p = s; *p; p++) {
    char c = *p;
    if (c == '"' || c == '\\') { r += '\\'; r += c; }
    else if ((uint8_t)c < 32) r += ' ';
    else r += c;
  }
  return r + "\"";
}

static void k5WebRoutes() {
  web.on("/k5", []() { web.send_P(200, "text/html; charset=utf-8", PAGE_K5); });

  web.on("/k5/etat.json", []() {
    String j = "{\"q\":" + String(modele == M_QUANSHENG ? 1 : 0) + ",\"fw\":" + k5Json(k5Fw) + ",\"ext\":" + String(k5ExtVer);
    String c; for (int i = 0; i < k5ExtNb; i++) { char h[8]; snprintf(h, sizeof(h), "%s%04X", i ? " " : "", k5ExtCmds[i]); c += h; }
    j += ",\"cmds\":" + k5Json(c.c_str()) + ",\"bl\":" + k5Json(k5BootVer);
    JobType t = jobRunning;
    bool k5job = t == J_K5_SAUVER || t == J_K5_RESTAURER || t == J_K5_FLASHER;
    j += ",\"job\":" + k5Json(k5job ? jobName(t) : "") + ",\"lbl\":" + k5Json(k5job ? (const char *)progLbl : "") + ",\"pct\":" + String(k5job ? (int)progPct : 0);
    j += ",\"fin\":" + k5Json(k5DernierJob.c_str());
    j += ",\"sat\":{\"nom\":" + k5Json(k5Sat.nom) + ",\"norad\":" + String((unsigned long)k5Sat.norad) + "}";
    char tle[48] = "";
    if (k5TleT && k5TleNorad == k5Sat.norad) { long h = (long)(time(nullptr) - k5TleT) / 3600; snprintf(tle, sizeof(tle), "%s, lue il y a %ld h", k5Tle[0], h); }
    j += ",\"tle\":" + k5Json(tle) + ",\"tleErr\":" + k5Json(k5TleErr);
    K5Pos p = k5Pos;
    char b[320];
    snprintf(b, sizeof(b), ",\"pos\":{\"pret\":%s,\"vis\":%s,\"az\":%.1f,\"el\":%.2f,\"dist\":%.0f,\"vr\":%.4f,\"rx\":%lu,\"tx\":%lu,\"aos\":%ld,\"los\":%ld,\"elmax\":%.1f}",
             p.pret ? "true" : "false", p.visible ? "true" : "false", p.az, p.el, p.distKm, p.vrKms,
             (unsigned long)p.rx, (unsigned long)p.tx, (long)p.aos, (long)p.los, p.elMax);
    j += b;
    j += ",\"dop\":" + String(k5DopActif ? "true" : "false") + ",\"envois\":" + String((unsigned long)k5DopEnvois);
    j += ",\"rep\":" + k5Json(k5ReqRep) + "}";
    web.send(200, "application/json", j);
  });

  web.on("/k5/fichiers.json", []() {
    web.send(200, "application/json", "{\"ee\":" + k5ListeJson("/k5") + ",\"fw\":" + k5ListeJson("/k5/fw") + "}");
  });
  web.on("/k5/telecharger", []() {
    String n = web.arg("f");
    if (!k5NomValide(n)) { web.send(400, "text/plain", "nom invalide"); return; }
    File f = LittleFS.open((web.arg("d") == "fw" ? "/k5/fw/" : "/k5/") + n, "r");
    if (!f) { web.send(404, "text/plain", "introuvable"); return; }
    web.sendHeader("Content-Disposition", "attachment; filename=" + n);
    web.streamFile(f, "application/octet-stream");
    f.close();
  });
  web.on("/k5/supprimer", []() {
    String n = web.arg("f");
    if (!k5NomValide(n) || n.startsWith("origine_")) { web.send(200, "text/plain; charset=utf-8", "Suppression refusée."); return; }
    if (busy()) { web.send(200, "text/plain; charset=utf-8", "Échange en cours : réessayer après."); return; }
    bool ok = LittleFS.remove((web.arg("d") == "fw" ? "/k5/fw/" : "/k5/") + n);
    web.send(200, "text/plain; charset=utf-8", ok ? "Supprimé." : "Introuvable.");
  });

  web.on("/k5/sauver", []() {
    if (modele != M_QUANSHENG) { web.send(200, "text/plain; charset=utf-8", "Choisir le poste Quansheng dans Outils."); return; }
    if (k5DopActif) { web.send(200, "text/plain; charset=utf-8", "Arrêter d'abord le suivi Doppler."); return; }
    nextCmd = "Sauvegarde de l'EEPROM";
    bool ok = startJob(J_K5_SAUVER);
    web.send(200, "text/plain; charset=utf-8", ok ? "Lecture de l'EEPROM (environ 8 s)…" : "Poste occupé.");
  });
  web.on("/k5/restaurer", []() {
    String n = web.arg("f");
    int z = web.arg("zone").toInt();
    if (modele != M_QUANSHENG || k5DopActif || busy()) { web.send(200, "text/plain; charset=utf-8", "Poste occupé, ou pas Quansheng."); return; }
    if (!k5NomValide(n) || z < 0 || z > 2) { web.send(400, "text/plain", "paramètre invalide"); return; }
    if (!k5EeNouv && !(k5EeNouv = k5Psram(K5_EE))) { web.send(200, "text/plain; charset=utf-8", "Mémoire insuffisante."); return; }
    if (k5Charger("/k5/" + n, k5EeNouv, K5_EE) != K5_EE) { web.send(200, "text/plain; charset=utf-8", "Fichier illisible ou pas une EEPROM de 8 Ko."); return; }
    if ((z == K5Z_TOUT || z == K5Z_CALIBRATION) && !k5CalibrationOk(k5EeNouv)) {
      web.send(200, "text/plain; charset=utf-8", "Refusé : l'étalonnage de ce fichier est vide ou effacé."); return; }
    k5EeZone = z;
    nextCmd = "Restauration de l'EEPROM";
    bool ok = startJob(J_K5_RESTAURER);
    web.send(200, "text/plain; charset=utf-8", ok ? "Restauration lancée (l'EEPROM actuelle est sauvegardée avant)." : "Poste occupé.");
  });

  web.on("/k5/firmware", HTTP_POST, []() {               // fin de l'envoi : contrôle puis fichier
    if (k5UpTrop || !k5UpBuf || !k5UpN) { web.send(200, "text/plain; charset=utf-8", "Refusé : fichier vide ou trop gros (60 Ko au plus)."); return; }
    if (busy()) { web.send(200, "text/plain; charset=utf-8", "Échange en cours : réessayer après."); return; }
    uint8_t *img = k5Psram(k5UpN);
    if (!img) { web.send(200, "text/plain; charset=utf-8", "Mémoire insuffisante."); return; }
    K5Fw fw; fw.img = img;
    const char *e = k5AnalyserFw(k5UpBuf, k5UpN, fw);
    free(img);
    if (e) { web.send(200, "text/plain; charset=utf-8", String("Refusé : ") + e + "."); return; }
    String nom = k5Propre(k5UpNom);
    if (!nom.endsWith(".bin")) nom += ".bin";
    LittleFS.mkdir("/k5"); LittleFS.mkdir("/k5/fw");
    File f = LittleFS.open("/k5/fw/" + nom, "w", true);
    bool ok = f && f.write(k5UpBuf, k5UpN) == k5UpN;
    if (f) f.close();
    char v[17]; k5FwVersionTxt(fw.ver, v);
    String r = String(ok ? "Gardé : " : "NON gardé (mémoire de fichiers ?) : ") + nom + " – " + (fw.emballe ? "firmware emballé, version " : "image brute, version ") + v + ", " + fw.len + " octets.";
    logf("Firmware déposé : %s\n", r.c_str());
    web.send(200, "text/plain; charset=utf-8", r);
  }, []() {
    HTTPUpload &u = web.upload();
    if (u.status == UPLOAD_FILE_START) {
      if (!k5UpBuf) k5UpBuf = k5Psram(K5_UP_MAX);
      k5UpN = 0; k5UpTrop = false; k5UpNom = u.filename;
    } else if (u.status == UPLOAD_FILE_WRITE && k5UpBuf) {
      if (k5UpN + u.currentSize <= K5_UP_MAX) { memcpy(k5UpBuf + k5UpN, u.buf, u.currentSize); k5UpN += u.currentSize; }
      else k5UpTrop = true;
    }
  });
  web.on("/k5/programmer", []() {
    String n = web.arg("f");
    if (modele != M_QUANSHENG || k5DopActif || busy()) { web.send(200, "text/plain; charset=utf-8", "Poste occupé, suivi Doppler actif, ou pas Quansheng."); return; }
    if (!k5NomValide(n)) { web.send(400, "text/plain", "nom invalide"); return; }
    if (!k5UpBuf) k5UpBuf = k5Psram(K5_UP_MAX);
    if (!k5Fwp.img) k5Fwp.img = k5Psram(K5_UP_MAX);
    int t = k5UpBuf && k5Fwp.img ? k5Charger("/k5/fw/" + n, k5UpBuf, K5_UP_MAX) : -1;
    if (t <= 0) { web.send(200, "text/plain; charset=utf-8", "Fichier illisible."); return; }
    k5UpN = 0;                                           // le tampon d'envoi a servi à la lecture
    const char *e = k5AnalyserFw(k5UpBuf, t, k5Fwp);
    if (e) { k5Fwp.len = 0; web.send(200, "text/plain; charset=utf-8", String("Refusé : ") + e + "."); return; }
    nextCmd = "Programmation du firmware";
    bool ok = startJob(J_K5_FLASHER);
    web.send(200, "text/plain; charset=utf-8", ok ? "En attente du bootloader : poste éteint, PTT appuyé, l'allumer." : "Poste occupé.");
  });
  web.on("/k5/annuler", []() { radioCancel = true; web.send(200, "text/plain; charset=utf-8", "Annulation demandée."); });

  web.on("/k5/sats.json", []() {
    String j = "{\"pre\":[";
    for (int i = 0; i < K5_NSATS; i++)
      j += String(i ? "," : "") + "{\"nom\":" + k5Json(K5_SATS[i].nom) + ",\"norad\":" + K5_SATS[i].norad + ",\"down\":" + K5_SATS[i].down +
           ",\"up\":" + K5_SATS[i].up + ",\"ton\":" + K5_SATS[i].tonUp + "}";
    j += "],\"cur\":{\"nom\":" + k5Json(k5Sat.nom) + ",\"norad\":" + String((unsigned long)k5Sat.norad) + ",\"down\":" + String((unsigned long)k5Sat.down) +
         ",\"up\":" + String((unsigned long)k5Sat.up) + ",\"ton\":" + String(k5Sat.tonUp) + "},\"pas\":" + String((unsigned long)k5PasRx * 10) + "}";
    web.send(200, "application/json", j);
  });
  web.on("/k5/sat", []() {
    if (k5DopActif) { web.send(200, "text/plain; charset=utf-8", "Arrêter le suivi avant de changer de satellite."); return; }
    K5Sat s = k5Sat;
    s.norad = web.arg("norad").toInt();
    s.down = k5Mhz(web.arg("down")); s.up = k5Mhz(web.arg("up"));
    s.tonUp = (uint16_t)lroundf(web.arg("ton").toFloat() * 10);
    String nom = web.arg("nom"); nom.trim();
    strncpy(s.nom, nom.length() ? nom.c_str() : "satellite", sizeof(s.nom) - 1); s.nom[sizeof(s.nom) - 1] = 0;
    int pas = web.arg("pas").toInt();
    if (!s.norad || !s.down || checkFreq(s.down) || (s.up && checkFreq(s.up))) { web.send(200, "text/plain; charset=utf-8", "Refusé : NORAD ou fréquences hors des bandes du poste."); return; }
    if (s.tonUp && k5CtcssRang(s.tonUp) < 0) { web.send(200, "text/plain; charset=utf-8", "Refusé : ton CTCSS non normalisé."); return; }
    bool autre = s.norad != k5Sat.norad;
    k5Sat = s;
    if (pas >= 10 && pas <= 5000) k5PasRx = k5PasTx = pas / 10;
    k5SatAEnregistrer = true;
    if (autre) { k5SgpPret = false; k5Pos = K5Pos(); k5TleEssai = 0; k5TleLancer(); }
    web.send(200, "text/plain; charset=utf-8", String("Satellite : ") + s.nom + (autre ? " (lecture de l'orbite…)" : "."));
  });
  web.on("/sat/lever", []() {                         // programme PC : bip quand un satellite se lève
    web.send(200, "text/plain; charset=utf-8", String((unsigned long)k5LeverSeq) + "\t" + k5LeverTxt);
  });
  web.on("/k5/tle", []() { k5TleEssai = 0; k5TleLancer(); web.send(200, "text/plain; charset=utf-8", "Lecture de l'orbite demandée."); });
  web.on("/k5/doppler", []() {
    bool on = web.arg("on") == "1";
    if (on && modele != M_QUANSHENG) { web.send(200, "text/plain; charset=utf-8", "Choisir le poste Quansheng dans Outils."); return; }
    if (on && (k5TleNorad != k5Sat.norad || !k5TleT)) k5TleLancer();
    k5DopDemande = on ? 1 : 2; k5DopDemandeT = millis();
    web.send(200, "text/plain; charset=utf-8", on ? "Démarrage du suivi demandé." : "Arrêt du suivi demandé.");
  });
  web.on("/k5/armer", []() {
    if (!k5DopActif || k5ArmEtat) { web.send(200, "text/plain; charset=utf-8", "Démarrer d'abord le suivi."); return; }
    k5ArmEtat = 1;
    web.send(200, "text/plain; charset=utf-8", "Armement : ton 74,4 Hz puis 2,5 s de porteuse.");
  });
  auto demande = [](int r, const char *msg) {
    if (k5Req) { web.send(200, "text/plain; charset=utf-8", "Demande précédente en cours."); return; }
    k5Req = r;
    web.send(200, "text/plain; charset=utf-8", msg);
  };
  web.on("/k5/freq", [demande]() {
    uint32_t rx = k5Mhz(web.arg("rx")), tx = k5Mhz(web.arg("tx"));
    if (!rx || checkFreq(rx) || (tx && checkFreq(tx))) { web.send(200, "text/plain; charset=utf-8", "Fréquence hors des bandes du poste."); return; }
    k5ReqA = rx; k5ReqB = tx;
    demande(K5R_FREQ, "Fréquence envoyée.");
  });
  web.on("/k5/touches", [demande]() {
    String k = web.arg("k");
    if (!k.length() || k.length() > 15) { web.send(400, "text/plain", "touches ?"); return; }
    strncpy(k5ReqTxt, k.c_str(), sizeof(k5ReqTxt) - 1); k5ReqTxt[sizeof(k5ReqTxt) - 1] = 0;
    k5ReqLong = web.arg("long") == "1";
    demande(K5R_TOUCHES, "Touches envoyées.");
  });
  web.on("/k5/mesure", [demande]() { demande(K5R_MESURE, "Mesure en cours (20 requêtes)…"); });
  web.on("/k5/etatposte", [demande]() { demande(K5R_ETAT, "Lecture de l'état…"); });
}
