// meteo.h – prévision météo au QRA locator de la station (Open-Meteo, sans clé), lue en tâche
// de fond toutes les 30 min quand le Wi-Fi est connecté. Affichée autour de l'horloge à aiguilles.
#pragma once
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_heap_caps.h>

static float METEO_LAT = 46.16f, METEO_LON = -1.15f;     // centre du carré du locator (QTH)

// ville la plus proche du QTH (OpenStreetMap / Nominatim) : la prévision est donnée pour elle
static char villeNom[40] = "";
static float villeLat = 0, villeLon = 0;
static volatile bool villeOk = false;       // ville connue pour le QTH actuel
static volatile bool villeNouvelle = false; // à enregistrer (boucle principale)
static char villeSaisie[32] = "";           // commune saisie dans Outils (vide : recherche automatique)
static uint32_t villeEchecT = 0;            // dernier échec : nouvel essai 10 min plus tard

// ---- QRA locator (Maidenhead, 2 à 10 caractères) → latitude / longitude du centre du carré
static void locNorme(const char *in, char *out) {      // « in96FE89mf » → « IN96fe89mf »
  int n = 0;
  for (const char *p = in; *p && n < 10; p++) {
    char c = *p; if (c == ' ') continue;
    int g = n / 2;                                     // groupe : 0 champ, 1 carré, 2 sous-carré, 3 étendu, 4 sous-étendu
    if (g == 0) c = toupper(c); else if (g == 2 || g == 4) c = tolower(c);
    out[n++] = c;
  }
  out[n] = 0;
}
static bool locVersPos(const char *l, float &lat, float &lon) {
  int n = strlen(l);
  if (n < 2 || n > 10 || (n & 1)) return false;
  double lo = -180, la = -90, wLo = 20, wLa = 10;
  for (int g = 0; g * 2 < n; g++) {
    char a = l[g * 2], b = l[g * 2 + 1];
    int x, y, base;
    if (g == 0) { a = toupper(a); b = toupper(b); if (a < 'A' || a > 'R' || b < 'A' || b > 'R') return false; x = a - 'A'; y = b - 'A'; base = 18; }
    else if (g & 1) { if (!isdigit(a) || !isdigit(b)) return false; x = a - '0'; y = b - '0'; base = 10; }
    else { a = tolower(a); b = tolower(b); if (a < 'a' || a > 'x' || b < 'a' || b > 'x') return false; x = a - 'a'; y = b - 'a'; base = 24; }
    if (g > 0) { wLo /= base; wLa /= base; }
    lo += x * wLo; la += y * wLa;
  }
  lon = lo + wLo / 2; lat = la + wLa / 2;
  return true;
}

struct Meteo {
  bool ok = false;
  uint32_t quand = 0;              // millis() de la dernière réussite
  float tNow = 0; int codeNow = -1; bool jour = true;
  int code[3] = {-1, -1, -1};      // aujourd'hui, demain, après-demain
  float tMin[3] = {0, 0, 0}, tMax[3] = {0, 0, 0};
  int hum = -1;                    // humidité relative (%)
  float vent = -1, rafale = -1;    // km/h
  int dirVent = -1;                // degrés (d'où vient le vent)
  float pres = -1, presTend = 0;   // pression au niveau de la mer (hPa) et variation sur 3 h
};

// marées : pleines et basses mers calculées sur la hauteur d'eau horaire (Open-Meteo Marine,
// modèle : marée + effet de la pression, par rapport au niveau moyen ; pas pour la navigation)
struct Maree { float h; float haut; bool pm; int coef; };   // heure depuis minuit aujourd'hui (0..48), hauteur (m), coefficient (PM)
static Maree marees[8];
static int nMarees = 0;
static bool mareeOk = false;
static uint32_t mareeQuand = 0;
static int mareeJour = -1;
static Meteo meteo;
static volatile bool meteoEnCours = false;
static volatile uint32_t meteoSeq = 0;   // change à chaque nouvelle prévision
static uint32_t meteoEssai = 0;

// valeur numérique qui suit "clé": à partir de p
static bool jsonNum(const char *p, const char *cle, float &v) {
  char k[40]; snprintf(k, sizeof(k), "\"%s\":", cle);
  const char *q = strstr(p, k); if (!q) return false;
  v = strtof(q + strlen(k), nullptr); return true;
}
// chaîne "clé":"…" (échappements \uXXXX convertis en UTF-8)
static bool jsonStr(const char *p, const char *cle, char *out, int n) {
  char k[40]; snprintf(k, sizeof(k), "\"%s\":\"", cle);
  const char *q = strstr(p, k); if (!q) return false;
  q += strlen(k); int i = 0;
  while (*q && *q != '"' && i < n - 4) {
    if (*q == '\\' && q[1] == 'u') {
      unsigned u = strtoul(String(q + 2).substring(0, 4).c_str(), nullptr, 16); q += 6;
      if (u < 0x80) out[i++] = u;
      else if (u < 0x800) { out[i++] = 0xC0 | (u >> 6); out[i++] = 0x80 | (u & 63); }
      else { out[i++] = 0xE0 | (u >> 12); out[i++] = 0x80 | ((u >> 6) & 63); out[i++] = 0x80 | (u & 63); }
    } else if (*q == '\\' && q[1]) { out[i++] = q[1]; q += 2; }
    else out[i++] = *q++;
  }
  out[i] = 0;
  return i > 0;
}
// réponse Nominatim (format jsonv2) → nom et position de la localité
static bool villeDecode(const char *js, char *nom, int n, float &la, float &lo) {
  if (strstr(js, "\"error\"")) return false;
  const char *a = strstr(js, "\"address\":{");
  static const char *K[] = {"city", "town", "village", "municipality", "hamlet"};
  bool ok = false;
  if (a) for (auto k : K) if (jsonStr(a, k, nom, n)) { ok = true; break; }
  if (ok && strstr(nom, "France")) ok = false;        // en mer : Nominatim renvoie « France métropolitaine »
  char v[24];
  if (!ok || !jsonStr(js, "lat", v, sizeof(v))) return false;
  la = strtof(v, nullptr);
  if (!jsonStr(js, "lon", v, sizeof(v))) return false;
  lo = strtof(v, nullptr);
  return true;
}

// tableau "clé":[a,b,c]
static int jsonTab(const char *p, const char *cle, float *v, int n) {
  char k[40]; snprintf(k, sizeof(k), "\"%s\":[", cle);
  const char *q = strstr(p, k); if (!q) return 0;
  q += strlen(k); int i = 0;
  while (i < n && *q && *q != ']') { char *e; v[i++] = strtof(q, &e); q = e; while (*q == ',' || *q == ' ') q++; }
  return i;
}

static bool meteoDecode(const char *js, Meteo &m) {
  const char *c = strstr(js, "\"current\":{"), *d = strstr(js, "\"daily\":{");
  if (!c || !d) return false;
  float v;
  if (!jsonNum(c, "temperature_2m", v)) return false; m.tNow = v;
  if (!jsonNum(c, "weather_code", v)) return false; m.codeNow = (int)v;
  if (jsonNum(c, "is_day", v)) m.jour = v > 0.5f;
  if (jsonNum(c, "relative_humidity_2m", v)) m.hum = (int)lroundf(v);
  if (jsonNum(c, "wind_speed_10m", v)) m.vent = v;
  if (jsonNum(c, "wind_gusts_10m", v)) m.rafale = v;
  if (jsonNum(c, "wind_direction_10m", v)) m.dirVent = (int)lroundf(v);
  float t[3];
  if (jsonTab(d, "weather_code", t, 3) < 2) return false;
  for (int i = 0; i < 3; i++) m.code[i] = (int)t[i];
  jsonTab(d, "temperature_2m_max", m.tMax, 3);
  jsonTab(d, "temperature_2m_min", m.tMin, 3);
  if (jsonNum(c, "pressure_msl", v)) {
    m.pres = v;
    const char *h = strstr(js, "\"hourly\":{");             // 3 h avant … maintenant
    float p[4]; int n = h ? jsonTab(h, "pressure_msl", p, 4) : 0;
    if (n >= 2) m.presTend = v - p[0];
  }
  m.ok = true;
  return true;
}

// diagnostic de la dernière recherche (affiché dans Outils, écrit dans le journal)
static char villeDiag[120] = "";
static volatile uint32_t villeDiagSeq = 0;
static void villeNote(const char *m) { strncpy(villeDiag, m, sizeof(villeDiag) - 1); villeDiag[sizeof(villeDiag) - 1] = 0; villeDiagSeq++; }

// dernier échec de connexion sécurisée (texte mbedTLS) et mémoire interne libre à ce moment
static char tlsErr[48] = "";
static uint32_t ramLibre = 0, ramBloc = 0;
// étape en cours de la tâche réseau (affichée dans Infos)
static char reseauTxt[64] = "";
static volatile uint32_t reseauT0 = 0;
static void noteRam() {
  ramLibre = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  ramBloc = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

// GET → code HTTP (ou erreur négative) et corps ; https:// chiffré, http:// en clair (moins de mémoire)
// loc non nul : redirection non suivie, adresse de destination rendue dans *loc
static int httpGet(const char *url, String &corps, String *loc = nullptr) {
  bool tls = !strncmp(url, "https", 5);
  WiFiClientSecure sec; WiFiClient clair;
  if (tls) { sec.setInsecure(); sec.setHandshakeTimeout(15); }   // 15 s au lieu de 120 s
  { const char *h = strstr(url, "://"); h = h ? h + 3 : url; int l = strcspn(h, "/?");
    snprintf(reseauTxt, sizeof(reseauTxt), "%.*s", min(l, 50), h); reseauT0 = millis(); }
  HTTPClient http; http.setTimeout(10000); http.setConnectTimeout(10000);
  http.useHTTP10(true);                                // pas de découpage « chunked »
  http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);  // redirections faites à part (nouvelle connexion)
  http.setUserAgent("Quansheng-ESP32 (station radioamateur F4GSC)");
  noteRam();
  if (tls) tlsErr[0] = 0;
  bool ok = tls ? http.begin(sec, url) : http.begin(clair, url);
  if (!ok) return -100;
  http.addHeader("Accept-Language", "fr");
  const char *cles[] = {"Location"};
  if (loc) http.collectHeaders(cles, 1);
  int code = http.GET();
  if (loc && code >= 300 && code < 400) *loc = http.header("Location");
  else if (code > 0) corps = http.getString();
  else if (tls) { char e[48] = ""; sec.lastError(e, sizeof(e)); if (e[0]) strcpy(tlsErr, e); }
  http.end();
  reseauTxt[0] = 0;
  return code;
}
#define httpsGet httpGet

// 1) OpenStreetMap / Nominatim : le QTH, puis 8 points à ~8 km autour (QTH en mer)
// 2) en secours, BigDataCloud (sans clé) au QTH
static bool villeCherche(float qla, float qlo) {
  static const float D[9][2] = {{0, 0}, {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
  char msg[120]; int code = 0;
  for (int i = 0; i < 9; i++) {
    float la = qla + D[i][0] * 0.07f, lo = qlo + D[i][1] * 0.10f;
    char url[220];
    snprintf(url, sizeof(url), "https://nominatim.openstreetmap.org/reverse?format=jsonv2&lat=%.5f&lon=%.5f"
             "&zoom=10&addressdetails=1&accept-language=fr", la, lo);
    String js; code = httpsGet(url, js);
    if (qla != METEO_LAT || qlo != METEO_LON) return false;       // locator changé entre-temps
    if (code == 200) {
      char nom[40]; float vla, vlo;
      if (villeDecode(js.c_str(), nom, sizeof(nom), vla, vlo)) {
        strncpy(villeNom, nom, sizeof(villeNom) - 1); villeNom[sizeof(villeNom) - 1] = 0;
        villeLat = vla; villeLon = vlo; villeOk = true; villeNouvelle = true;
        snprintf(msg, sizeof(msg), "OpenStreetMap : %s", villeNom); villeNote(msg);
        return true;
      }
    } else break;                                      // erreur réseau / refus : inutile d'insister
    delay(1100);                                       // une requête par seconde au plus
  }
  // secours : BigDataCloud, au QTH puis sur deux couronnes de 8 points (~8 et ~16 km) ;
  // seule une commune est retenue (pas « France métropolitaine » ni la mer)
  int c2 = 0;
  for (int r = 0; r < 17; r++) {
    int k = r == 0 ? 0 : (r - 1) % 8 + 1; float f = r <= 8 ? 1.f : 2.f;
    float la = qla + D[k][0] * 0.07f * f, lo = qlo + D[k][1] * 0.10f * f;
    char url[200];
    snprintf(url, sizeof(url), "http://api.bigdatacloud.net/data/reverse-geocode-client?latitude=%.5f&longitude=%.5f&localityLanguage=fr", la, lo);
    String js; c2 = httpGet(url, js);
    if (c2 != 200) { memmove(url + 5, url + 4, strlen(url + 4) + 1); url[4] = 's'; js = ""; c2 = httpGet(url, js); }
    if (qla != METEO_LAT || qlo != METEO_LON) return false;
    if (c2 != 200) break;
    char nom[40] = "";
    bool ok = jsonStr(js.c_str(), "city", nom, sizeof(nom));
    if (!ok && jsonStr(js.c_str(), "locality", nom, sizeof(nom)) && !strstr(nom, "France") && !strstr(nom, "Océan") && !strstr(nom, "Golfe")) ok = true;
    if (ok) {
      strncpy(villeNom, nom, sizeof(villeNom) - 1); villeNom[sizeof(villeNom) - 1] = 0;
      villeLat = la; villeLon = lo; villeOk = true; villeNouvelle = true;
      snprintf(msg, sizeof(msg), "BigDataCloud : %s (OSM %d)", villeNom, code); villeNote(msg);
      return true;
    }
    delay(300);
  }
  snprintf(msg, sizeof(msg), "ville non trouvée (OSM %d, BDC %d) %s RAM %lu/%lu Ko", code, c2, tlsErr,
           (unsigned long)(ramLibre / 1024), (unsigned long)(ramBloc / 1024));
  villeNote(msg);
  return false;
}

// réponse du géocodage Open-Meteo : homonyme le plus proche du QTH (distance² en degrés, 1e9 si aucun)
static float villeProche(const char *js, float qla, float qlo, char *bnom, int n, float &bla, float &blo) {
  const char *p = strstr(js, "\"results\":[");
  float best = 1e9;
  while (p && (p = strstr(p, "{\"id\":"))) {
    const char *fin = strstr(p + 1, "{\"id\":");
    String un = fin ? String(p).substring(0, fin - p) : String(p);
    float la, lo; char nom[40];
    if (jsonNum(un.c_str(), "latitude", la) && jsonNum(un.c_str(), "longitude", lo) && jsonStr(un.c_str(), "name", nom, sizeof(nom))) {
      float dx = (lo - qlo) * cosf(qla * (float)M_PI / 180), dy = la - qla, d = dx * dx + dy * dy;
      if (d < best) { best = d; strncpy(bnom, nom, n - 1); bnom[n - 1] = 0; bla = la; blo = lo; }
    }
    p = fin;
  }
  return best;
}

// commune saisie → position (géocodage Open-Meteo, sans clé) ; parmi les homonymes,
// celle qui est la plus proche du locator
static int geoRequete(const char *nomQ, String &js) {
  char q[100] = ""; int k = 0;
  for (const char *p = nomQ; *p && k < 90; p++) {
    unsigned char c = *p;
    if (isalnum(c) || c == '-' || c == '.') q[k++] = c;
    else k += snprintf(q + k, sizeof(q) - k, "%%%02X", c);
  }
  q[k] = 0;
  char url[220];
  snprintf(url, sizeof(url), "http://geocoding-api.open-meteo.com/v1/search?name=%s&count=10&language=fr&format=json", q);
  int code = httpGet(url, js);
  if (code != 200) { memmove(url + 5, url + 4, strlen(url + 4) + 1); url[4] = 's'; js = ""; code = httpGet(url, js); }
  return code;
}
static bool villeParNom(float qla, float qlo) {
  // telle que saisie, puis espaces → traits d'union (« Saint Clement » → « Saint-Clement »), puis l'inverse
  char v[3][32]; strcpy(v[0], villeSaisie); strcpy(v[1], villeSaisie); strcpy(v[2], villeSaisie);
  for (char *c = v[1]; *c; c++) if (*c == ' ') *c = '-';
  for (char *c = v[2]; *c; c++) if (*c == '-') *c = ' ';
  char msg[120], bnom[40] = ""; float bla = 0, blo = 0, best = 1e9; int code = 0;
  for (int i = 0; i < 3 && best > 1e8; i++) {
    if (i && !strcmp(v[i], v[i - 1])) continue;
    String js; code = geoRequete(v[i], js);
    if (qla != METEO_LAT || qlo != METEO_LON) return false;
    if (code != 200) break;
    best = villeProche(js.c_str(), qla, qlo, bnom, sizeof(bnom), bla, blo);
  }
  if (code != 200) { snprintf(msg, sizeof(msg), "recherche de « %s » impossible (%d) %s", villeSaisie, code, tlsErr); villeNote(msg); return false; }
  if (!bnom[0]) { snprintf(msg, sizeof(msg), "commune « %s » introuvable", villeSaisie); villeNote(msg); return false; }
  strncpy(villeNom, bnom, sizeof(villeNom) - 1); villeNom[sizeof(villeNom) - 1] = 0;
  villeLat = bla; villeLon = blo; villeOk = true; villeNouvelle = true;
  snprintf(msg, sizeof(msg), "commune saisie : %s (à %.0f km du locator)", villeNom, sqrtf(best) * 111.2f); villeNote(msg);
  return true;
}

// hauteurs horaires « sea_level_height_msl » (null hors mer) → n valeurs, NAN pour null
static int mareeTab(const char *js, float *v, int nmax) {
  const char *h = strstr(js, "\"hourly\":{"); if (!h) return 0;
  const char *q = strstr(h, "\"sea_level_height_msl\":["); if (!q) return 0;
  q += strlen("\"sea_level_height_msl\":[");
  int n = 0;
  while (*q && *q != ']' && n < nmax) {
    while (*q == ' ' || *q == ',') q++;
    if (!strncmp(q, "null", 4)) { v[n++] = NAN; q += 4; }
    else { char *e; v[n++] = strtof(q, &e); if (e == q) break; q = e; }
  }
  return n;
}
// pleines / basses mers : extremums, affinés par une parabole sur 3 points (précision ~10 min)
static int mareeExtremes(const float *v, int n, Maree *out, int nmax) {
  int k = 0;
  for (int i = 1; i < n - 1 && k < nmax; i++) {
    float a = v[i - 1], b = v[i], c = v[i + 1];
    if (isnan(a) || isnan(b) || isnan(c)) continue;
    bool pm = b > a && b >= c, bm = b < a && b <= c;
    if (!pm && !bm) continue;
    float den = a - 2 * b + c, dt = den != 0 ? 0.5f * (a - c) / den : 0;
    if (dt < -1 || dt > 1) dt = 0;
    out[k].h = i + dt; out[k].haut = b - 0.25f * (a - c) * dt; out[k].pm = pm; out[k].coef = -1; k++;
  }
  return k;
}
// hauteurs d'eau horaires près de (lat, lon) ; un point sur terre n'a pas de donnée : essai au large,
// en couronne (~5 puis ~10 km). Rend le nombre de valeurs (0 : rien trouvé, -1 : erreur réseau)
static int mareeLire(float lat, float lon, float *v) {
  static const float D[9][2] = {{0, 0}, {0, -1}, {-1, 0}, {1, 0}, {0, 1}, {-1, -1}, {1, -1}, {-1, 1}, {1, 1}};
  for (int r = 0; r < 17; r++) {
    int k = r == 0 ? 0 : (r - 1) % 8 + 1; float f = r <= 8 ? 1.f : 2.f;
    char url[260];
    snprintf(url, sizeof(url), "http://marine-api.open-meteo.com/v1/marine?latitude=%.3f&longitude=%.3f"
             "&hourly=sea_level_height_msl&timezone=Europe%%2FParis&forecast_days=2",
             lat + D[k][0] * 0.06f * f, lon + D[k][1] * 0.08f * f);
    String js; int code = httpGet(url, js);
    if (code != 200) { memmove(url + 5, url + 4, strlen(url + 4) + 1); url[4] = 's'; js = ""; code = httpGet(url, js); }
    if (code != 200) { char e[90]; snprintf(e, sizeof(e), "marées non reçues (%d) %s", code, tlsErr); villeNote(e); return -1; }
    int n = mareeTab(js.c_str(), v, 48), ok = 0;
    for (int i = 0; i < n; i++) if (!isnan(v[i])) ok++;
    if (ok >= 24) return n;
    delay(200);
  }
  return 0;
}

// coefficient de marée : comme le SHOM, d'après le marnage à Brest (port de référence) ;
// coefficient = demi-marnage / U × 100, U = 3,05 m (unité de hauteur de Brest)
static const float BREST_LAT = 48.33f, BREST_LON = -4.62f, BREST_U = 3.05f;
static void mareeCoefs(Maree *m, int nm) {
  static float v[48];
  int n = mareeLire(BREST_LAT, BREST_LON, v);
  if (n <= 0) return;
  Maree b[10]; int nb = mareeExtremes(v, n, b, 10);
  for (int i = 0; i < nm; i++) {
    if (!m[i].pm) continue;
    int best = -1; float dmin = 3.5f;                 // pleine mer de Brest la plus proche (± 3 h 30)
    for (int j = 0; j < nb; j++) if (b[j].pm && fabsf(b[j].h - m[i].h) < dmin) { dmin = fabsf(b[j].h - m[i].h); best = j; }
    if (best < 0) continue;
    float bas = 0; int nbas = 0;                       // basses mers qui encadrent cette pleine mer
    if (best > 0 && !b[best - 1].pm) { bas += b[best - 1].haut; nbas++; }
    if (best + 1 < nb && !b[best + 1].pm) { bas += b[best + 1].haut; nbas++; }
    if (!nbas) continue;
    float demi = (b[best].haut - bas / nbas) / 2;
    m[i].coef = constrain((int)lroundf(demi / BREST_U * 100), 20, 120);
  }
}

static void mareeTravail(float lat, float lon) {
  static float v[48];
  int n = mareeLire(lat, lon, v);
  if (n < 0) return;
  if (n == 0) {
    villeNote("marées : pas de donnée près de la commune (loin de la mer ?)");
    mareeOk = true; nMarees = 0; mareeQuand = millis();
    return;
  }
  Maree m[8]; int nm = mareeExtremes(v, n, m, 8);
  mareeCoefs(m, nm);
  for (int i = 0; i < nm; i++) marees[i] = m[i];
  nMarees = nm; mareeOk = true; mareeQuand = millis();
  time_t tt = time(nullptr); struct tm lt; localtime_r(&tt, &lt); mareeJour = lt.tm_yday;
  meteoSeq++;
}

static void meteoTravail() {
  float qla = METEO_LAT, qlo = METEO_LON;
  if (!villeOk && (!villeEchecT || millis() - villeEchecT > 600000UL)) {
    bool ok = villeSaisie[0] ? villeParNom(qla, qlo) : villeCherche(qla, qlo);
    if (!ok) villeEchecT = millis();
  }
  float lat = villeOk ? villeLat : qla, lon = villeOk ? villeLon : qlo;
  char url[360];
  snprintf(url, sizeof(url),
    "http://api.open-meteo.com/v1/forecast?latitude=%.2f&longitude=%.2f"
    "&current=temperature_2m,weather_code,is_day,relative_humidity_2m,wind_speed_10m,wind_gusts_10m,wind_direction_10m,pressure_msl"
    "&hourly=pressure_msl&past_hours=3&forecast_hours=1"
    "&daily=weather_code,temperature_2m_max,temperature_2m_min"
    "&timezone=Europe%%2FParis&forecast_days=3", lat, lon);
  String js; int code = httpGet(url, js);
  if (code != 200) { memmove(url + 5, url + 4, strlen(url + 4) + 1); url[4] = 's'; js = ""; code = httpGet(url, js); }
  if (code == 200) {
    Meteo m;
    if (meteoDecode(js.c_str(), m) && qla == METEO_LAT && qlo == METEO_LON) { m.quand = millis(); meteo = m; meteoSeq++; }
  } else { char e[110]; snprintf(e, sizeof(e), "prévision non reçue (Open-Meteo %d) %s RAM %lu/%lu Ko", code, tlsErr,
                                (unsigned long)(ramLibre / 1024), (unsigned long)(ramBloc / 1024)); villeNote(e); }
  // marées : une fois par heure et au changement de jour
  time_t tt = time(nullptr); struct tm lt; localtime_r(&tt, &lt);
  if (!mareeOk || millis() - mareeQuand > 3600000UL || lt.tm_yday != mareeJour) mareeTravail(lat, lon);
  meteoEnCours = false;
}

// ---- graphiques : valeurs horaires d'hier 00:00 à aujourd'hui 23:00 (48) et hauteur d'eau (72, jusqu'à demain)
struct Graphe {
  bool ok = false; uint32_t quand = 0; int jour = -1;  // jour de l'année d'« aujourd'hui »
  float p[48], h[48], v[48], r[48]; int n = 0;         // pression, humidité, vent, rafales
  float mer[72]; int nm = 0;                           // hauteur d'eau (m, NAN : pas de donnée)
};
static Graphe graphe;
static volatile bool grapheEnCours = false;
static volatile uint32_t grapheSeq = 0;
static int jsonTabH(const char *js, const char *cle, float *v, int nmax) {   // "cle":[a,b,null,…] dans "hourly"
  const char *h = strstr(js, "\"hourly\":{"); if (!h) return 0;
  char k[48]; snprintf(k, sizeof(k), "\"%s\":[", cle);
  const char *q = strstr(h, k); if (!q) return 0;
  q += strlen(k); int n = 0;
  while (*q && *q != ']' && n < nmax) {
    while (*q == ' ' || *q == ',') q++;
    if (!strncmp(q, "null", 4)) { v[n++] = NAN; q += 4; }
    else { char *e; v[n++] = strtof(q, &e); if (e == q) break; q = e; }
  }
  return n;
}
static void grapheTravail() {
  float lat = villeOk ? villeLat : METEO_LAT, lon = villeOk ? villeLon : METEO_LON;
  char url[320];
  snprintf(url, sizeof(url), "http://api.open-meteo.com/v1/forecast?latitude=%.2f&longitude=%.2f"
           "&hourly=pressure_msl,relative_humidity_2m,wind_speed_10m,wind_gusts_10m&past_days=1&forecast_days=1"
           "&timezone=Europe%%2FParis", lat, lon);
  String js; int code = httpGet(url, js);
  if (code != 200) { memmove(url + 5, url + 4, strlen(url + 4) + 1); url[4] = 's'; js = ""; code = httpGet(url, js); }
  Graphe g = graphe;
  if (code == 200) {
    g.n = jsonTabH(js.c_str(), "pressure_msl", g.p, 48);
    jsonTabH(js.c_str(), "relative_humidity_2m", g.h, 48);
    jsonTabH(js.c_str(), "wind_speed_10m", g.v, 48);
    jsonTabH(js.c_str(), "wind_gusts_10m", g.r, 48);
  }
  js = "";
  snprintf(url, sizeof(url), "http://marine-api.open-meteo.com/v1/marine?latitude=%.3f&longitude=%.3f"
           "&hourly=sea_level_height_msl&past_days=1&forecast_days=2&timezone=Europe%%2FParis", lat, lon);
  code = httpGet(url, js);
  if (code != 200) { memmove(url + 5, url + 4, strlen(url + 4) + 1); url[4] = 's'; js = ""; code = httpGet(url, js); }
  if (code == 200) g.nm = jsonTabH(js.c_str(), "sea_level_height_msl", g.mer, 72);
  time_t t = time(nullptr); struct tm lt; localtime_r(&t, &lt);
  g.ok = g.n >= 24; g.quand = millis(); g.jour = lt.tm_yday;
  graphe = g; grapheSeq++;
  grapheEnCours = false;
}
static TaskHandle_t meteoTask = nullptr;
static volatile bool agendaEnCours = false;
static void agendaTravail();                           // agenda.h
static volatile bool solEnCours = false;               // altitude du sol des stations APRS demandée
static void solTravail();                              // aprs.h
static void depTravail();                              // aprs.h
static void depEnvoiTravail();                         // Quansheng_ESP32.ino : copie d'écran des départements
static void k5TleTravail();                           // k5page.h : orbite d'un satellite (Celestrak)
static void meteoTache(void *) {                       // tâche réseau permanente, réveillée à la demande
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (meteoEnCours) { logf("Réseau : lecture de la météo\n"); meteoTravail();
                        logf("Réseau : météo %s (pile libre %u o)\n", meteo.ok ? "reçue" : "non reçue", (unsigned)uxTaskGetStackHighWaterMark(nullptr)); }
    if (agendaEnCours) { logf("Réseau : lecture de l'agenda\n"); agendaTravail(); }
    if (solEnCours) { solTravail(); depTravail(); solEnCours = false; }
    depEnvoiTravail();
    if (grapheEnCours) { logf("Réseau : lecture des graphiques\n"); grapheTravail(); }
    if (k5TleEnCours) k5TleTravail();
  }
}
// créée une seule fois ; pile de 16 Ko en PSRAM : la RAM interne reste au TLS (agenda Google en https),
// que mbedTLS ne prend que là (il lui faut ~40 Ko d'un bloc). Cette tâche n'écrit jamais en flash.
static bool tacheReseau() {
  if (!meteoTask) xTaskCreatePinnedToCoreWithCaps(meteoTache, "reseau", 16384, nullptr, 1, &meteoTask, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!meteoTask) xTaskCreatePinnedToCore(meteoTache, "reseau", 16384, nullptr, 1, &meteoTask, 0);   // sinon en RAM interne
  return meteoTask != nullptr;
}

// à appeler souvent : lance une lecture si la prévision a plus de 30 min (nouvel essai après 2 min)
static void meteoBoucle(bool vite = false) {
  if (meteoEnCours || WiFi.status() != WL_CONNECTED) return;
  uint32_t now = millis();
  bool vieille = !meteo.ok || now - meteo.quand > 30UL * 60000;
  if (!vieille) return;
  if (meteoEssai && now - meteoEssai < (vite && !meteo.ok ? 20000UL : 120000UL)) return;
  meteoEssai = now;
  if (!tacheReseau()) return;
  meteoEnCours = true;
  xTaskNotifyGive(meteoTask);
}

// nouvelle position (locator changé) : prévision relue tout de suite
static void meteoPosition(float lat, float lon, bool force = false) {   // force : nouvelle recherche
  if (!force && fabsf(lat - METEO_LAT) < 1e-4f && fabsf(lon - METEO_LON) < 1e-4f) return;
  METEO_LAT = lat; METEO_LON = lon;
  villeOk = false; villeNom[0] = 0; villeEchecT = 0;
  meteo.ok = false; meteoEssai = 0; meteoSeq++;
}
static void villeRestaure(const char *nom, float la, float lo) {    // ville déjà trouvée (mémoire)
  strncpy(villeNom, nom, sizeof(villeNom) - 1); villeLat = la; villeLon = lo; villeOk = true;
}
static const char *dirNom(int d) {
  static const char *N[] = {"N", "NE", "E", "SE", "S", "SO", "O", "NO"};
  return d < 0 ? "" : N[((d + 22) % 360) / 45];
}

// catégories d'icônes (codes WMO)
enum WxCat { WX_SOLEIL, WX_LUNE, WX_ECLAIRCIE, WX_NUAGE, WX_BROUILLARD, WX_BRUINE, WX_PLUIE, WX_AVERSE, WX_NEIGE, WX_ORAGE, WX_INCONNU };
static WxCat wxCat(int c) {
  if (c < 0) return WX_INCONNU;
  if (c <= 1) return WX_SOLEIL;
  if (c == 2) return WX_ECLAIRCIE;
  if (c == 3) return WX_NUAGE;
  if (c == 45 || c == 48) return WX_BROUILLARD;
  if (c >= 51 && c <= 57) return WX_BRUINE;
  if ((c >= 61 && c <= 67)) return WX_PLUIE;
  if (c >= 80 && c <= 82) return WX_AVERSE;
  if ((c >= 71 && c <= 77) || c == 85 || c == 86) return WX_NEIGE;
  if (c >= 95) return WX_ORAGE;
  return WX_NUAGE;
}
static const char *wxNom(WxCat k) {
  static const char *N[] = {"Ensoleillé", "Ciel clair", "Éclaircies", "Couvert", "Brouillard", "Bruine", "Pluie", "Averses", "Neige", "Orage", "—"};
  return N[k];
}
// graphiques : relus à l'ouverture de leur page s'ils ont plus de 30 min (ou d'un autre jour)
static void grapheDemande(bool force = false) {
  if (grapheEnCours || WiFi.status() != WL_CONNECTED) return;
  time_t t = time(nullptr); struct tm lt; localtime_r(&t, &lt);
  if (!force && graphe.ok && millis() - graphe.quand < 30UL * 60000 && graphe.jour == lt.tm_yday) return;
  if (!tacheReseau()) return;
  grapheEnCours = true;
  xTaskNotifyGive(meteoTask);
}
