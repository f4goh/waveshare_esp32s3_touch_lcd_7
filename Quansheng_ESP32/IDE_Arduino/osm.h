// osm.h – fond de carte OpenStreetMap (tuiles PNG 256 × 256, projection Mercator « Web ») pour les cartes
// de la carte (FT8, et réutilisable ailleurs).
//
// Règles d'utilisation des tuiles OpenStreetMap respectées : usage personnel léger, application
// identifiée (User-Agent), chaque tuile téléchargée une fois puis gardée dans la mémoire flash
// (LittleFS, dossier /osm), jamais de téléchargement de région d'avance, mention « © OpenStreetMap »
// affichée sur la carte. Décodage PNG : pngle (Kikuchan, licence MIT, dossier src/pngle) avec sa propre
// copie de miniz (noms préfixés : la copie de la ROM de l'ESP32 n'est pas utilisée).
//
// Une tâche réseau (pile en RAM interne : écriture en flash) compose les tuiles demandées dans une
// image écran (RGB565) ; la page dessine cette image. Pixels de l'écran non carrés : CK_SX.
#pragma once
extern "C" {
#include "src/pngle/pngle.h"
}

struct OsmVue { int z; double X0, Y0; float cx, cy; int w, h; };   // monde en pixels au zoom z, centre (X0, Y0)
static double osmMondeX(float lo, int z) { return (lo + 180.0) / 360.0 * 256.0 * (1 << z); }
static double osmMondeY(float la, int z) {
  double f = la * M_PI / 180; if (f > 1.4844) f = 1.4844; if (f < -1.4844) f = -1.4844;   // ±85,05°
  return (1 - log(tan(f) + 1 / cos(f)) / M_PI) / 2 * 256.0 * (1 << z);
}
static void osmVue(OsmVue &v, int z, float la, float lo, int w, int h) {
  v.z = z; v.X0 = osmMondeX(lo, z); v.Y0 = osmMondeY(la, z); v.w = w; v.h = h; v.cx = w / 2.0f; v.cy = h / 2.0f;
}
static void osmVersImage(const OsmVue &v, float la, float lo, float &x, float &y) {   // coordonnées dans l'image
  double mw = 256.0 * (1 << v.z), X = osmMondeX(lo, v.z) - v.X0;
  if (X > mw / 2) X -= mw; if (X < -mw / 2) X += mw;
  x = v.cx + (float)X * CK_SX; y = v.cy + (float)(osmMondeY(la, v.z) - v.Y0);
}
static void osmDepuisImage(const OsmVue &v, float x, float y, float &la, float &lo) {
  double mw = 256.0 * (1 << v.z), X = v.X0 + (x - v.cx) / CK_SX, Y = v.Y0 + (y - v.cy);
  lo = (float)(fmod(fmod(X / mw * 360.0, 360.0) + 360.0, 360.0) - 180.0);   // X = 0 : 180° O
  double n = M_PI * (1 - 2 * Y / mw); la = (float)(atan(sinh(n)) * 180 / M_PI);
}

// ---------------------------------------------------------------- tâche : tuiles -> image
static volatile uint32_t osmDemGen = 0, osmFaitGen = 0;  // demande (page) / composition terminée (tâche)
static OsmVue osmDemVue; static uint16_t *osmDemImg = nullptr;
static volatile int osmTuilesN = 0, osmTuilesOk = 0, osmTuilesNet = 0;
static char osmErr[80] = "";
static volatile bool osmNouveau = false;               // des tuiles sont arrivées : redessiner
static TaskHandle_t osmTache = nullptr;
static bool osmPileExterne = false;                     // pile en PSRAM (RAM interne manquante) : pas de cache en flash
static uint16_t *osmTuile = nullptr;                    // une tuile décodée (256 × 256)
static uint8_t *osmPng = nullptr; static const size_t OSM_PNG_MAX = 120000;

static void osmPngPixel(pngle_t *p, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const uint8_t c[4]) {
  if (x >= 256 || y >= 256) return;
  if (x == 0 && (y & 15) == 0) vTaskDelay(1);           // toutes les 16 lignes : le cœur 0 respire (chien de garde)
  int r = c[0] * 7 / 8, g = c[1] * 7 / 8, b = c[2] * 7 / 8;   // un peu atténuée : les stations ressortent
  osmTuile[y * 256 + x] = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)) | 1;
}
static bool osmDecoder(const uint8_t *png, size_t n) {
  for (int i = 0; i < 256 * 256; i++) osmTuile[i] = RGB(0x404850);   // ce qui ne serait pas décodé se voit
  pngle_t *p = pngle_new(); if (!p) return false;
  pngle_set_draw_callback(p, osmPngPixel);
  bool ok = true;                                       // tout donné ; ce qui n'est pas mangé est redonné
  for (size_t o = 0; o < n && ok;) {
    int r = pngle_feed(p, png + o, n - o);
    if (r < 0) ok = false; else if (r == 0) break; else o += r;
  }
  if (!ok) snprintf(osmErr, sizeof(osmErr), "PNG : %s", pngle_error(p));
  pngle_destroy(p);
  return ok;
}
// adresse du serveur de tuiles : DNS du système, sinon DNS direct (1.1.1.1, 8.8.8.8 : igate.h), gardée 10 min
static IPAddress osmIp; static uint32_t osmIpT = 0;
static bool osmResoudre() {
  if (osmIpT && millis() - osmIpT < 600000 && osmIp != IPAddress(0, 0, 0, 0)) return true;
  IPAddress ip;
  if ((!WiFi.hostByName("tile.openstreetmap.org", ip) || ip == IPAddress(0, 0, 0, 0)) &&
      !igDnsDirect("tile.openstreetmap.org", IPAddress(1, 1, 1, 1), ip) && !igDnsDirect("tile.openstreetmap.org", IPAddress(8, 8, 8, 8), ip)) {
    strcpy(osmErr, "DNS : tile.openstreetmap.org introuvable"); return false;
  }
  osmIp = ip; osmIpT = millis();
  return true;
}
// une tuile -> osmPng ; 0 si échec (cause dans osmErr). Requête HTTP/1.1 écrite à la main sur une
// connexion TLS ouverte vers l'adresse trouvée (nom du serveur passé pour le SNI).
static size_t osmTelecharger(int z, int x, int y) {
  if (WiFi.status() != WL_CONNECTED) { strcpy(osmErr, "pas de Wi-Fi"); return 0; }
  if (!osmResoudre()) return 0;
  WiFiClientSecure sec; sec.setInsecure(); sec.setHandshakeTimeout(15); sec.setTimeout(10000);   // millisecondes (Stream)
  if (!sec.connect(osmIp, 443, "tile.openstreetmap.org", nullptr, nullptr, nullptr)) {
    char e[48] = ""; sec.lastError(e, sizeof(e));
    snprintf(osmErr, sizeof(osmErr), "TLS : %s", e[0] ? e : "connexion refus\xC3\xA9" "e");
    osmIpT = 0; return 0;                                // adresse redemandée la prochaine fois
  }
  sec.printf("GET /%d/%d/%d.png HTTP/1.1\r\nHost: tile.openstreetmap.org\r\n"
             "User-Agent: Quansheng_ESP32/" VERSION " (carte de station radioamateur, cache local)\r\n"
             "Accept: image/png\r\nConnection: close\r\n\r\n", z, x, y);
  uint32_t t0 = millis(); int code = 0; long lg = -1; bool chunk = false;
  while (!sec.available() && sec.connected() && millis() - t0 < 10000) delay(10);   // réponse (souvent 100 à 300 ms)
  String l = sec.readStringUntil('\n');                // « HTTP/1.1 200 OK »
  if (l.length() > 12) code = l.substring(9, 12).toInt();
  while (sec.connected() || sec.available()) {         // en-têtes
    l = sec.readStringUntil('\n'); l.trim();
    if (!l.length()) break;
    String m = l; m.toLowerCase();
    if (m.startsWith("content-length:")) lg = m.substring(15).toInt();
    if (m.startsWith("transfer-encoding:") && m.indexOf("chunked") > 0) chunk = true;
    if (millis() - t0 > 15000) break;
  }
  if (code != 200) { snprintf(osmErr, sizeof(osmErr), code ? "serveur : HTTP %lu" : "pas de r\xC3\xA9ponse du serveur (%lu ms)", code ? (unsigned long)code : (unsigned long)(millis() - t0)); sec.stop(); return 0; }
  size_t n = 0;
  auto lire = [&](size_t voulu) {                       // voulu octets (ou jusqu'à la fermeture)
    size_t fin = min(OSM_PNG_MAX, n + voulu);
    while (n < fin && (sec.connected() || sec.available()) && millis() - t0 < 20000) {
      int a = sec.available();
      if (a > 0) n += sec.read(osmPng + n, min((size_t)a, fin - n)); else delay(5);
    }
  };
  if (chunk) {                                          // morceaux « taille en hexa \r\n données \r\n »
    for (;;) {
      String h = sec.readStringUntil('\n'); h.trim();
      long c = strtol(h.c_str(), nullptr, 16);
      if (c <= 0 || millis() - t0 > 20000) break;
      lire(c); sec.readStringUntil('\n');
    }
  } else lire(lg > 0 ? (size_t)lg : OSM_PNG_MAX);
  sec.stop();
  if (lg > 0 && (long)n != lg) { snprintf(osmErr, sizeof(osmErr), "tuile incompl\xC3\xA8te (%u / %ld)", (unsigned)n, lg); return 0; }
  if (n < 8 || osmPng[1] != 'P') { strcpy(osmErr, "r\xC3\xA9ponse qui n'est pas une image PNG"); return 0; }
  return n;
}
static void osmCacheFaireDeLaPlace() {                  // flash presque pleine : tuiles en cache effacées
  if (!fsOk || LittleFS.totalBytes() - LittleFS.usedBytes() > 400000) return;
  File d = LittleFS.open("/osm"); if (!d) return;
  String noms[64]; int k = 0;
  for (File f = d.openNextFile(); f && k < 64; f = d.openNextFile()) noms[k++] = String("/osm/") + f.name();
  d.close();
  for (int i = 0; i < k; i++) LittleFS.remove(noms[i]);
  logf("Carte OSM : cache des tuiles vid\xC3\xA9 (%d fichiers, flash presque pleine).\n", k);
}
static size_t osmLireOuTelecharger(int z, int x, int y, bool &reseau) {
  char nom[40]; snprintf(nom, sizeof(nom), "/osm/%d_%d_%d.png", z, x, y);
  reseau = false;
  if (fsOk && !osmPileExterne && LittleFS.exists(nom)) {
    File f = LittleFS.open(nom, "r");
    if (f) { size_t n = f.read(osmPng, OSM_PNG_MAX); f.close(); if (n > 8) return n; }
  }
  size_t n = osmTelecharger(z, x, y); reseau = true;
  if (n && fsOk && !osmPileExterne) {
    osmCacheFaireDeLaPlace();
    if (!LittleFS.exists("/osm")) LittleFS.mkdir("/osm");
    File f = LittleFS.open(nom, "w"); if (f) { f.write(osmPng, n); f.close(); }
  }
  return n;
}
// tuile décodée -> pixels de l'image qu'elle couvre (plus proche voisin, pixels écran non carrés).
// Colonnes et lignes calculées une fois par vue (osmGrille) : la copie est ensuite très rapide
// (l'ancienne version calculait chaque pixel pour chaque tuile et bloquait le cœur 0 : chien de garde).
static int16_t *osmColT = nullptr, *osmRowT = nullptr; static uint8_t *osmColP = nullptr, *osmRowP = nullptr;   // PSRAM
static void osmGrille(const OsmVue &v) {
  double mw = 256.0 * (1 << v.z);
  for (int i = 0; i < v.w && i < 800; i++) {
    double X = v.X0 + (i + 0.5 - v.cx) / CK_SX, Xm = fmod(fmod(X, mw) + mw, mw);
    osmColT[i] = (int16_t)floor(Xm / 256); osmColP[i] = (uint8_t)min(255, (int)(Xm - osmColT[i] * 256.0));
  }
  for (int j = 0; j < v.h && j < 480; j++) {
    double Y = v.Y0 + (j + 0.5 - v.cy);
    if (Y < 0 || Y >= mw) { osmRowT[j] = -1; osmRowP[j] = 0; continue; }
    osmRowT[j] = (int16_t)floor(Y / 256); osmRowP[j] = (uint8_t)min(255, (int)(Y - osmRowT[j] * 256.0));
  }
}
static void osmPlacer(const OsmVue &v, uint16_t *img, int tx, int ty, int txOrig) {
  (void)txOrig;
  for (int j = 0; j < v.h && j < 480; j++) {
    if (osmRowT[j] != ty) continue;
    const uint16_t *src = osmTuile + osmRowP[j] * 256; uint16_t *dst = img + j * v.w;
    for (int i = 0; i < v.w && i < 800; i++) if (osmColT[i] == tx) dst[i] = src[osmColP[i]];
  }
}
static void osmTacheFn(void *) {
  uint32_t inactif = millis();
  for (;;) {
    if (osmDemGen == osmFaitGen || !osmDemImg) {
      if (millis() - inactif > 20000) { osmTache = nullptr; vTaskDelete(nullptr); }   // 20 s sans travail : pile rendue (RAM interne : TLS)
      vTaskDelay(pdMS_TO_TICKS(100)); continue;
    }
    inactif = millis();
    uint32_t gen = osmDemGen; OsmVue v = osmDemVue; uint16_t *img = osmDemImg;
    osmGrille(v);
    int n = 1 << v.z;
    int tx0 = (int)floor((v.X0 - v.cx / CK_SX) / 256), tx1 = (int)floor((v.X0 + v.cx / CK_SX) / 256);
    int ty0 = max(0, (int)floor((v.Y0 - v.cy) / 256)), ty1 = min(n - 1, (int)floor((v.Y0 + v.cy) / 256));
    osmTuilesN = (tx1 - tx0 + 1) * (ty1 - ty0 + 1); osmTuilesOk = 0; osmTuilesNet = 0; osmErr[0] = 0;
    logf("Carte OSM : zoom %d, %d tuile(s).\n", v.z, (int)osmTuilesN);
    // du centre vers les bords : la zone utile arrive d'abord
    int cxT = (int)floor(v.X0 / 256), cyT = (int)floor(v.Y0 / 256);
    struct T { int x, y, d; } liste[64]; int nl = 0;
    for (int ty = ty0; ty <= ty1; ty++) for (int tx = tx0; tx <= tx1 && nl < 64; tx++) liste[nl++] = {tx, ty, abs(tx - cxT) + abs(ty - cyT)};
    for (int a = 0; a < nl; a++) for (int b = a + 1; b < nl; b++) if (liste[b].d < liste[a].d) { T t = liste[a]; liste[a] = liste[b]; liste[b] = t; }
    for (int k = 0; k < nl; k++) {
      if (osmDemGen != gen) break;                      // autre vue demandée : on abandonne
      int tx = ((liste[k].x % n) + n) % n, ty = liste[k].y;
      bool net; size_t len = osmLireOuTelecharger(v.z, tx, ty, net);
      if (net) { osmTuilesNet++; vTaskDelay(pdMS_TO_TICKS(150)); }   // politesse envers le serveur
      if (!len) { static uint32_t tLog = 0; if (millis() - tLog > 30000) { tLog = millis(); logf("Carte OSM : tuile %d/%d/%d : %s.\n", v.z, tx, ty, osmErr); } continue; }
      if (!osmDecoder(osmPng, len)) continue;
      if (osmDemGen != gen) break;
      if (k < 3) {                                      // diagnostic : les 3 premières tuiles de chaque vue
        uint16_t vus[16]; int nv = 0;
        for (int p = 0; p < 256 * 256 && nv < 16; p += 997) { uint16_t c = osmTuile[p]; bool d = false; for (int q = 0; q < nv; q++) if (vus[q] == c) d = true; if (!d) vus[nv++] = c; }
        uint16_t c = osmTuile[128 * 256 + 128];
        logf("Carte OSM : tuile %d/%d/%d : %u octets%s, %d couleur(s), centre #%02X%02X%02X.\n", v.z, tx, ty, (unsigned)len, net ? " (r\xC3\xA9seau)" : " (cache)", nv,
             (c >> 8) & 0xF8, (c >> 3) & 0xFC, (c << 3) & 0xF8);
      }
      osmPlacer(v, img, tx, ty, liste[k].x);
      osmTuilesOk++; osmNouveau = true;
      vTaskDelay(pdMS_TO_TICKS(2));                     // laisse respirer le cœur 0 (chien de garde)
    }
    inactif = millis();
    if (osmDemGen == gen) {
      osmFaitGen = gen;
      if (osmTuilesOk < osmTuilesN) logf("Carte OSM : %d tuile(s) sur %d (%s).\n", osmTuilesOk, osmTuilesN, osmErr);
    }
  }
}
// page : composer l'image img (déjà remplie d'un fond de secours) avec les tuiles de la vue v
static bool osmDemander(uint16_t *img, const OsmVue &v) {
  if (!osmTuile) osmTuile = (uint16_t *)heap_caps_malloc(256 * 256 * 2, MALLOC_CAP_SPIRAM);
  if (!osmPng) osmPng = (uint8_t *)heap_caps_malloc(OSM_PNG_MAX, MALLOC_CAP_SPIRAM);
  if (!osmColT) { osmColT = (int16_t *)heap_caps_malloc(800 * 2, MALLOC_CAP_SPIRAM); osmRowT = (int16_t *)heap_caps_malloc(480 * 2, MALLOC_CAP_SPIRAM);
                  osmColP = (uint8_t *)heap_caps_malloc(800, MALLOC_CAP_SPIRAM); osmRowP = (uint8_t *)heap_caps_malloc(480, MALLOC_CAP_SPIRAM); }
  if (!osmTuile || !osmPng || !osmColT || !osmRowT || !osmColP || !osmRowP) {
    snprintf(osmErr, sizeof(osmErr), "PSRAM insuffisante (bloc libre %u Ko)", (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024));
    logf("Carte OSM : %s.\n", osmErr); return false;
  }
  if (!osmTache) {
    // priorité 0 (comme la tâche d'inactivité) : jamais d'accaparement du cœur 0
    if (xTaskCreatePinnedToCore(osmTacheFn, "osm", 12288, nullptr, 0, &osmTache, 0) != pdPASS) {
      osmTache = nullptr;                               // RAM interne trop juste : pile en PSRAM, sans cache en flash
      if (xTaskCreatePinnedToCoreWithCaps(osmTacheFn, "osm", 12288, nullptr, 0, &osmTache, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        osmTache = nullptr;
        snprintf(osmErr, sizeof(osmErr), "t\xC3\xA2" "che impossible (RAM interne %u o)", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        logf("Carte OSM : %s.\n", osmErr); return false;
      }
      osmPileExterne = true;
      logf("Carte OSM : RAM interne juste (%u o) : t\xC3\xA2" "che en PSRAM, tuiles non gard\xC3\xA9" "es en flash.\n", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    }
  }
  osmDemVue = v; osmDemImg = img; osmDemGen = osmDemGen + 1;
  return true;
}
