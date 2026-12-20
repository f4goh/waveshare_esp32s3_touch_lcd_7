// igate.h : iGate APRS (stations reçues sur 144,800 -> Internet, APRS-IS) et balise de la station sur Internet
// Serveur : euro.aprs2.net, port 14580 (réseau T2, serveurs d'Europe). Réception seule : rien n'est renvoyé
// d'Internet vers la radio. Le code d'accès (passcode) est calculé à partir de l'indicatif, comme le font
// les logiciels APRS ; il n'est ni affiché ni envoyé ailleurs qu'au serveur APRS-IS.
#pragma once
#include <WiFiUdp.h>

// serveurs essayés l'un après l'autre : Tier 2 Europe, Tier 2 tous pays, serveurs principaux (APRS-IS)
static const char *const IG_SERVEURS[] = {"euro.aprs2.net", "rotate.aprs2.net", "rotate.aprs.net"};
static const int IG_NSERV = sizeof(IG_SERVEURS) / sizeof(IG_SERVEURS[0]);
static volatile int igServ = 0;                        // serveur en cours (ou le dernier essayé)
static char igDiag[80] = "";                           // dernière erreur de connexion (écran, journal)
static const uint16_t IG_PORT = 14580;
static const uint32_t IG_BAL_MS = 30UL * 60000UL;      // balise sur Internet : toutes les 30 min

static bool igOn = false, igBal = false, igLu = false; // iGate ; balise de la station sur Internet
static volatile int igEtat = 0;                        // 0 arrêté, 1 connexion, 2 attente de vérification, 3 vérifié, 4 refusé, 5 erreur, 6 attente (SAT)
static volatile uint32_t igNb = 0, igNbBal = 0;        // stations envoyées ; balises envoyées
static char igDernier[16] = "";                        // dernière station envoyée
static volatile time_t igDernierT = 0;
static volatile bool igRelancer = false;
static TaskHandle_t igTask = nullptr;

// file d'envoi : écrite par la boucle principale, lue par la tâche iGate (un seul écrivain, un seul lecteur)
static const int IG_QN = 16;
static char (*igQ)[300] = nullptr;
static volatile uint8_t igQt = 0, igQq = 0;

static void igLire() {
  if (igLu) return;
  igLu = true;
  igOn = prefs.getBool("igOn", false);
  igBal = prefs.getBool("igBal", false);
  igRayonIdx = constrain((int)prefs.getUChar("igRay", 3), 0, IG_NRAYONS - 1);
  igVoirIgates = prefs.getBool("igVoirIg", true);
}
static void igGarder() {
  prefs.putBool("igOn", igOn); prefs.putBool("igBal", igBal);
  prefs.putUChar("igRay", igRayonIdx); prefs.putBool("igVoirIg", igVoirIgates);
}
static void igRayonTexte(char *o, int n) {
  int r = IG_RAYONS[igRayonIdx];
  if (r == 0) snprintf(o, n, "aucune"); else if (r < 0) snprintf(o, n, "toute la France"); else snprintf(o, n, "%d km", r);
}
// filtre APRS-IS : stations à moins de r km du QTH (toute la France : 700 km autour du centre)
static void igFiltre(char *o, int n) {
  int r = IG_RAYONS[igRayonIdx]; o[0] = 0;
  if (r == 0) return;
  float la = 46.6f, lo = 2.4f;
  if (r > 0) { float a, b; if (locVersPos(gLoc, a, b)) { la = a; lo = b; } } else r = 700;
  snprintf(o, n, " filter r/%.2f/%.2f/%d", la, lo, r);
}

static int igCode(const char *moi) {                   // code d'accès APRS-IS : indicatif sans SSID, en majuscules
  char c[12]; int n = 0;
  for (const char *p = moi; *p && *p != '-' && n < 10; p++) c[n++] = toupper(*p);
  c[n] = 0;
  uint16_t h = 0x73E2;
  for (int i = 0; i < n; i += 2) { h ^= (uint16_t)c[i] << 8; if (i + 1 < n) h ^= (uint8_t)c[i + 1]; }
  return h & 0x7FFF;
}

static bool igPoser(const char *ligne) {
  if (!igQ) { igQ = (char (*)[300])heap_caps_calloc(IG_QN, 300, MALLOC_CAP_SPIRAM); if (!igQ) return false; }
  uint8_t t = igQt, s = (t + 1) % IG_QN;
  if (s == igQq) return false;                         // file pleine (pas de connexion) : la trame est perdue
  strncpy(igQ[t], ligne, 299); igQ[t][299] = 0;
  igQt = s;
  return true;
}

// trame AX.25 reçue -> ligne APRS-IS « SRC>DEST,CHEMIN,qAR,MOI:info » (règles des iGates)
static void igGate(const uint8_t *d, int n) {
  igLire();
  if (!igOn || igEtat != 3 || n < 16) return;
  char src[12], dest[12], a[12]; ax25Adr(d + 7, src); ax25Adr(d, dest);
  char chemin[100] = ""; int cl = 0;
  int i = 14; bool fin = d[13] & 1;
  while (!fin && i + 7 <= n) {
    ax25Adr(d + i, a);
    if (!strncmp(a, "TCPIP", 5) || !strncmp(a, "TCPXX", 5) || !strcmp(a, "NOGATE") || !strcmp(a, "RFONLY")) return;
    bool rep = d[i + 6] & 0x80;                        // relais qui a déjà réémis la trame : « * »
    cl += snprintf(chemin + cl, sizeof(chemin) - cl, ",%s%s", a, rep ? "*" : "");
    if (cl >= (int)sizeof(chemin)) return;
    fin = d[i + 6] & 1; i += 7;
  }
  if (i + 2 > n || d[i] != 0x03 || d[i + 1] != 0xF0) return;
  int il = n - i - 2; if (il < 1) return;
  const char *info = (const char *)d + i + 2;
  if (info[0] == '?' || info[0] == '}') return;        // requêtes et trames déjà passées par Internet : non
  char inf[256]; int k = 0;
  for (int j = 0; j < il && k < (int)sizeof(inf) - 1; j++) { char c = info[j]; if (c == '\r' || c == '\n') break; inf[k++] = c; }
  inf[k] = 0;
  if (!k) return;
  static uint32_t dH[8], dT[8]; static uint8_t dI = 0; // doublons (même trame par plusieurs relais) : 30 s
  uint32_t h = 2166136261u;
  for (const char *p = src; *p; p++) h = (h ^ (uint8_t)*p) * 16777619u;
  for (int j = 0; j < k; j++) h = (h ^ (uint8_t)inf[j]) * 16777619u;
  for (int j = 0; j < 8; j++) if (dH[j] == h && millis() - dT[j] < 30000) return;
  dH[dI] = h; dT[dI] = millis(); dI = (dI + 1) & 7;
  char moi[16]; aprsMoi(moi, sizeof(moi));
  char l[300]; snprintf(l, sizeof(l), "%s>%s%s,qAR,%s:%s", src, dest, chemin, moi, inf);
  if (igPoser(l)) { strncpy(igDernier, src, sizeof(igDernier) - 1); igDernier[sizeof(igDernier) - 1] = 0; igDernierT = time(nullptr); }
}

// balise de la station directement sur Internet (sans passer par la radio)
static void igBalise() {
  if (aprsTxPhase != 0) return;                        // le tampon d'émission radio est occupé : plus tard
  bool m = aprsTxMsg; aprsTxMsg = false;
  char t[160]; bool ok = aprsConstruit(t, sizeof(t));
  aprsTxMsg = m;
  if (!ok) { logf("iGate : balise Internet non envoy\xC3\xA9" "e (QRA locator invalide).\n"); return; }
  const char *info = strchr(t, ':'); if (!info) return;
  char moi[16]; aprsMoi(moi, sizeof(moi));
  char l[220]; snprintf(l, sizeof(l), "%s>APZBRG,TCPIP*:%s", moi, info + 1);
  if (igPoser(l)) { igNbBal++; logf("iGate : balise sur Internet : %s\n", l); }
}

// adresse IP d'un nom par une requête DNS directe (UDP 53) à un résolveur public, quand le DNS de la box
// échoue : question de type A, réponse lue en sautant les CNAME
static bool igDnsDirect(const char *nom, IPAddress serveur, IPAddress &ip) {
  uint8_t q[300]; int n = 0;
  uint16_t id = (uint16_t)esp_random();
  q[n++] = id >> 8; q[n++] = id; q[n++] = 0x01; q[n++] = 0x00;          // récursion demandée
  q[n++] = 0; q[n++] = 1; for (int i = 0; i < 6; i++) q[n++] = 0;        // une question
  for (const char *p = nom; *p;) {
    const char *f = strchr(p, '.'); int l = f ? f - p : strlen(p);
    if (l < 1 || l > 63 || n + l + 6 > (int)sizeof(q)) return false;
    q[n++] = l; memcpy(q + n, p, l); n += l; p += l; if (*p == '.') p++;
  }
  q[n++] = 0; q[n++] = 0; q[n++] = 1; q[n++] = 0; q[n++] = 1;            // type A, classe IN
  WiFiUDP u;
  if (!u.begin(0)) return false;
  bool ok = false;
  if (u.beginPacket(serveur, 53)) {
    u.write(q, n);
    if (u.endPacket()) {
      uint32_t t0 = millis();
      while (millis() - t0 < 2500 && !ok) {
        int len = u.parsePacket();
        if (len <= 0) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        static uint8_t r[512]; len = u.read(r, sizeof(r));
        if (len < 12 || r[0] != (uint8_t)(id >> 8) || r[1] != (uint8_t)id || (r[3] & 0x0F)) break;
        int an = (r[6] << 8) | r[7], p = 12;
        auto saute = [&](int &p) {                     // nom : étiquettes ou pointeur de compression
          while (p < len) { uint8_t c = r[p]; if (c == 0) { p++; return; } if ((c & 0xC0) == 0xC0) { p += 2; return; } p += c + 1; }
        };
        saute(p); p += 4;                              // question
        for (int i = 0; i < an && p + 10 <= len && !ok; i++) {
          saute(p);
          if (p + 10 > len) break;
          int ty = (r[p] << 8) | r[p + 1], rl = (r[p + 8] << 8) | r[p + 9]; p += 10;
          if (ty == 1 && rl == 4 && p + 4 <= len) { ip = IPAddress(r[p], r[p + 1], r[p + 2], r[p + 3]); ok = true; }
          p += rl;
        }
        break;
      }
    }
  }
  u.stop();
  return ok;
}

static void igTache(void *) {
  WiFiClient c;
  uint32_t tEssai = 0, tRx = 0;
  static char ligne[512]; int ll = 0;
  for (;;) {
    bool voulu = igOn || igBal || IG_RAYONS[igRayonIdx] != 0;
    if (igRelancer) { igRelancer = false; c.stop(); tEssai = 0; }
    if (!c.connected() && k5Prioritaire()) {          // mode SAT demandé : son orbite d'abord, l'iGate ensuite
      igEtat = 6; vTaskDelay(pdMS_TO_TICKS(1000)); continue;
    }
    if (!voulu || WiFi.status() != WL_CONNECTED) {
      if (c.connected()) c.stop();
      igEtat = 0; vTaskDelay(pdMS_TO_TICKS(1000)); continue;
    }
    if (!c.connected()) {
      if (igEtat >= 2 && igEtat <= 3) { logf("iGate : connexion au serveur perdue.\n"); igEtat = 5; }
      if (tEssai && millis() - tEssai < 60000) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
      tEssai = millis(); igEtat = 1;
      bool ok = false;                                 // chaque serveur à son tour : nom -> adresse IP, puis connexion
      for (int k = 0; k < IG_NSERV && !ok; k++) {
        int sv = (igServ + k) % IG_NSERV;
        IPAddress ip;
        if (!WiFi.hostByName(IG_SERVEURS[sv], ip) || ip == IPAddress(0, 0, 0, 0)) {
          // DNS de la box en échec : on demande à Cloudflare (1.1.1.1) puis à Google (8.8.8.8)
          logf("iGate : %s : nom introuvable par le DNS de la box (%s), essai par 1.1.1.1 et 8.8.8.8.\n",
               IG_SERVEURS[sv], WiFi.dnsIP(0).toString().c_str());
          if (!igDnsDirect(IG_SERVEURS[sv], IPAddress(1, 1, 1, 1), ip) && !igDnsDirect(IG_SERVEURS[sv], IPAddress(8, 8, 8, 8), ip)) {
            snprintf(igDiag, sizeof(igDiag), "%s : nom introuvable (DNS box %s et 1.1.1.1)", IG_SERVEURS[sv], WiFi.dnsIP(0).toString().c_str());
            logf("iGate : %s (Wi-Fi %d dBm, RAM interne libre %u Ko, plus grand bloc %u Ko).\n", igDiag, (int)WiFi.RSSI(),
                 (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024), (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024));
            continue;
          }
          logf("iGate : %s = %s (trouv\xC3\xA9 par un DNS public).\n", IG_SERVEURS[sv], ip.toString().c_str());
        }
        if (!c.connect(ip, IG_PORT, 10000)) {
          snprintf(igDiag, sizeof(igDiag), "%s (%s) : pas de r\xC3\xA9ponse", IG_SERVEURS[sv], ip.toString().c_str());
          logf("iGate : %s.\n", igDiag); c.stop(); continue;
        }
        igServ = sv; ok = true;
        snprintf(igDiag, sizeof(igDiag), "%s (%s)", IG_SERVEURS[sv], ip.toString().c_str());
        logf("iGate : connect\xC3\xA9 \xC3\xA0 %s.\n", igDiag);
      }
      if (!ok) { igEtat = 5; continue; }
      c.setNoDelay(true);
      char moi[16]; aprsMoi(moi, sizeof(moi));
      char login[160], filtre[48]; igFiltre(filtre, sizeof(filtre));
      snprintf(login, sizeof(login), "user %s pass %d vers Quansheng_ESP32 %s%s\r\n", moi, igCode(moi), VERSION, filtre);
      c.print(login);
      igEtat = 2; tRx = millis(); ll = 0;
    }
    while (c.available()) {                            // messages du serveur : réponse au login, maintien (« # »)
      int ch = c.read(); if (ch < 0) break;
      if (ch == '\n' || ll >= (int)sizeof(ligne) - 1) {
        ligne[ll] = 0; ll = 0; tRx = millis();
        if (!strncmp(ligne, "# logresp", 9)) {
          bool ok = strstr(ligne, " verified") && !strstr(ligne, "unverified");
          igEtat = ok ? 3 : 4;
          logf("iGate : %s\n", ok ? "connect\xC3\xA9 et v\xC3\xA9rifi\xC3\xA9 (euro.aprs2.net)." : "code refus\xC3\xA9 par le serveur (indicatif ?).");
          if (!ok && !igOn && !igBal) igEtat = 3;     // stations d'Internet seules : la réception marche sans code
        } else if (ligne[0] && ligne[0] != '#') igRecu(ligne);   // station d'Internet (filtre de distance)
      } else if (ch != '\r') ligne[ll++] = (char)ch;
    }
    while (igQ && igQq != igQt && igEtat == 3) {
      c.print(igQ[igQq]); c.print("\r\n");
      if (strstr(igQ[igQq], ",TCPIP*:") == nullptr) igNb++;
      igQq = (igQq + 1) % IG_QN;
    }
    if (millis() - tRx > 120000) { logf("iGate : serveur muet depuis 2 min, reconnexion.\n"); c.stop(); tEssai = 0; continue; }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// appelée par la boucle principale
static void igBoucle() {
  igLire();
  if (!igTask && (igOn || igBal || IG_RAYONS[igRayonIdx] != 0) && WiFi.status() == WL_CONNECTED)
    xTaskCreatePinnedToCore(igTache, "igate", 6144, nullptr, 1, &igTask, 0);
  static uint32_t tBal = 0; static bool balAvant = false;
  if (igBal && !balAvant) tBal = millis() - IG_BAL_MS + 60000;   // première balise une minute après la mise en marche
  balAvant = igBal;
  if (igBal && igEtat == 3 && millis() - tBal >= IG_BAL_MS) { tBal = millis(); igBalise(); }
  static uint32_t tCarte = 0, vCarte = 0;              // stations d'Internet nouvelles : cartes redessinées (5 s au plus)
  if (igStaSeq != vCarte && (page == P_CARTE || page == P_DEPS) && millis() - tCarte > 5000 && !padOpen && !dlgOpen && !kbOpen) {
    vCarte = igStaSeq; tCarte = millis(); needDraw = true;
  }
  static uint32_t tAff = 0;                            // onglet iGate affiché : état rafraîchi toutes les 2 s
  if (page == P_REGL && reglOnglet == 3 && millis() - tAff > 2000 && !padOpen && !dlgOpen && !kbOpen) { tAff = millis(); needDraw = true; }
}

// point d'une station d'Internet : rond bleu, ou losange violet pour un iGate
static void igPoint(float x, float y, bool ig) {
  if (ig) {
    triAA(x - 5 * CK_SX, y, x, y - 5, x + 5 * CK_SX, y, IG_COUL_IG);
    triAA(x - 5 * CK_SX, y, x, y + 5, x + 5 * CK_SX, y, IG_COUL_IG);
  } else { discAA(x, y, 3.6f, RGB(0x101418)); discAA(x, y, 2.6f, IG_COUL); }
}

// panneau « Affichage » des cartes : légende et cases à cocher (chaque symbole, sa signification, et s'il
// est dessiné) ; posé à droite, sur la liste (Départements) ou sur le bord droit de la carte (France)
static void affLire() {
  if (affLu) return;
  affLu = true;
  carteAff = prefs.getUChar("carAff", 0x3F);
  igLire();
}
static const int AFF_N = 6;
static const int AFF_RECUE = AFF_VERT | AFF_AMBRE | AFF_GRIS;   // une seule case : reçue par le poste, tous âges
// panneau : dessiné (mode dynamique) ou seulement ses zones de toucher (fond gardé en mémoire)
static void affPanneauDessin(int x0, int y0, int w, int h) {
  affLire();
  int rh = (h - 30) / AFF_N;
  struct L { uint8_t f; uint16_t c; const char *t; int bit; } li[AFF_N] = {   // f : 0 rond, 1 losange, 2 trait, 3 texte, 4 trois ronds
    {4, C_VERT, "Re\xC3\xA7ue par le poste", AFF_RECUE},
    {0, IG_COUL, "Internet seulement", AFF_NET},
    {1, IG_COUL_IG, "iGates", -1},
    {2, RGB(0xFF3B30), "Trajets", AFF_TRK},
    {3, C_TEXTE, "Noms des stations", AFF_NOMS},
    {1, C_AMBRE, "Ma station", 0},
  };
  if (!drawDynamic()) { for (int i = 0; i < AFF_N; i++) if (li[i].bit != 0) addHit(x0, y0 + 28 + i * rh, w, rh, B_AFF_0 + i); return; }
  fillRectA(x0, y0, w, h, RGB(0x0C1012), 235);
  fillRectA(x0, y0, w, 1, RGB(0x3A414B), 255); fillRectA(x0, y0 + h - 1, w, 1, RGB(0x3A414B), 255);
  fillRectA(x0, y0, 1, h, RGB(0x3A414B), 255); fillRectA(x0 + w - 1, y0, 1, h, RGB(0x3A414B), 255);
  text(x0 + 10, y0 + 6, "Affichage", 1, C_AMBRE);
  for (int i = 0; i < AFF_N; i++) {
    int y = y0 + 28 + i * rh;
    bool on = li[i].bit < 0 ? igVoirIgates : li[i].bit == 0 ? true : (carteAff & li[i].bit) == li[i].bit;
    if (li[i].bit != 0) {                              // case à cocher
      int bx = x0 + 10, by = y + rh / 2 - 8;
      fillRectA(bx, by, 16, 16, on ? C_AMBRE : RGB(0x2A3038), 255);
      fillRectA(bx + 2, by + 2, 12, 12, on ? C_AMBRE : RGB(0x0C1012), 255);   // pleine : cochée
      if (on) fillRectA(bx + 5, by + 5, 6, 6, RGB(0x0C1012), 255);
      addHit(x0, y, w, rh, B_AFF_0 + i);
    }
    float cx = x0 + 42, cy = y + rh / 2;
    uint16_t c = on ? li[i].c : RGB(0x4A515B);
    if (li[i].f == 4) {                                // vert, ambre, gris : l'âge de la réception
      const uint16_t C3[3] = {C_VERT, C_AMBRE, C_GRIS};
      for (int k = 0; k < 3; k++) { float x = cx - 8 + k * 11; discAA(x, cy - 5, 4.6f, RGB(0x101418)); discAA(x, cy - 5, 3.6f, on ? C3[k] : RGB(0x4A515B)); }
      text(x0 + 70, (int)cy - 14, li[i].t, 1, on ? C_TEXTE : C_GRIS);
      text(x0 + 30, (int)cy + 4, "vert < 30 min \xC2\xB7 ambre < 2 h \xC2\xB7 gris au-del\xC3\xA0", 9, C_GRIS);
      continue;
    }
    if (li[i].f == 0) { discAA(cx, cy, 4.6f, RGB(0x101418)); discAA(cx, cy, 3.6f, c); }
    else if (li[i].f == 1) { triAA(cx - 6 * CK_SX, cy, cx, cy - 6, cx + 6 * CK_SX, cy, c); triAA(cx - 6 * CK_SX, cy, cx, cy + 6, cx + 6 * CK_SX, cy, c); }
    else if (li[i].f == 2) fillRectA((int)cx - 7, (int)cy - 1, 14, 3, c, 255);
    else text((int)cx - 8, (int)cy - 4, "F4", 9, c);
    text(x0 + 70, (int)cy - 7, li[i].t, 1, on ? C_TEXTE : C_GRIS);
  }
}
static bool affBouton(int id) {                        // une case du panneau, ou le bouton Affichage
  affLire();
  if (id == B_AFF_OUVRIR) { affPanneau = !affPanneau; return true; }
  int i = id - B_AFF_0;
  if (i < 0 || i >= AFF_N) return false;
  pageCacheVider(P_CARTE); pageCacheVider(P_DEPS); igStaSeq++;   // cartes redessinées en entier (fond compris)
  static const int BITS[AFF_N] = {AFF_RECUE, AFF_NET, -1, AFF_TRK, AFF_NOMS, 0};
  if (BITS[i] < 0) { igVoirIgates = !igVoirIgates; igGarder(); }
  else if (BITS[i] > 0) {                              // case groupée : tout cochée -> tout décochée, sinon tout cochée
    if ((carteAff & BITS[i]) == BITS[i]) carteAff &= ~BITS[i]; else carteAff |= BITS[i];
    prefs.putUChar("carAff", carteAff);
  }
  return true;
}

// onglet « iGate » de la page Réglages
static void igDessin() {
  igLire();
  // réglages : une ligne chacun (petite police), commandes alignées à droite
  static const int RY[4] = {132, 166, 200, 234};      // sous les sous-onglets Paramètres / iGate
  if (drawDynamic()) {
    text(22, RY[0] + 8, "iGate : stations reçues par le poste envoyées sur Internet", 1, C_TEXTE);
    text(22, RY[1] + 8, "Ma balise sur Internet (toutes les 30 min, sans passer par la radio)", 1, C_TEXTE);
    text(22, RY[2] + 8, "Stations d'Internet sur les cartes : rayon autour du QTH", 1, C_TEXTE);
    text(22, RY[3] + 8, "Afficher les iGates sur les cartes (losanges violets)", 1, C_TEXTE);
    char r[24]; igRayonTexte(r, sizeof(r));
    insetBox(560, RY[2], 116, 30, true); textC(560, RY[2], 116, 30, r, 1, C_AMBRE);
  }
  colorBtn(640, RY[0], 140, 30, igOn ? "Marche" : "Arrêt", B_RG_IGON, igOn ? BT_VERT : BT_AMBRE, 1);
  colorBtn(640, RY[1], 140, 30, igBal ? "Marche" : "Arrêt", B_RG_IGBAL, igBal ? BT_VERT : BT_AMBRE, 1);
  btn(682, RY[2], 46, 30, "\xE2\x97\x80", B_RG_IGRAYM, false, false, false, 1);
  btn(734, RY[2], 46, 30, "\xE2\x96\xB6", B_RG_IGRAYP, false, false, false, 1);
  colorBtn(640, RY[3], 140, 30, igVoirIgates ? "Oui" : "Non", B_RG_IGVOIR, igVoirIgates ? BT_VERT : BT_AMBRE, 1);
  for (int k = 0; k < 4; k++) fillRectA(18, RY[k] + 33, 764, 1, RGB(0x2E333B), 140);
  if (drawDynamic()) {
    // état : libellé à gauche (gris), valeur à droite, une ligne chacun
    const int XV = 140; int y = 282;
    char l[120], moi[16]; aprsMoi(moi, sizeof(moi));
    text(22, y, "Identifiant", 1, C_GRIS); snprintf(l, sizeof(l), "%s  \xC2\xB7  serveur %s, port %u", moi, IG_SERVEURS[igServ], IG_PORT); text(XV, y, l, 1, C_TEXTE); y += 22;
    static const char *const ET[] = {"arrêté", "connexion…", "connecté, vérification…", "connecté et vérifié", "code refusé", "injoignable", "en attente : orbite du satellite (SAT) d'abord"};
    int e = igEtat; if (e < 0 || e > 6) e = 0;
    text(22, y, "État", 1, C_GRIS);
    int w = text(XV, y, ET[e], 1, e == 3 ? C_VERT : e >= 4 ? RGB(0xFF8A7A) : C_AMBRE);
    if (e == 5) text(XV + w + 10, y, igDiag, 1, C_GRIS);   // cause : DNS, pas de réponse (nouvel essai chaque minute)
    y += 22;
    text(22, y, "Envoyées", 1, C_GRIS);
    int k = snprintf(l, sizeof(l), "%lu station(s), %lu balise(s)", (unsigned long)igNb, (unsigned long)igNbBal);
    if (igDernier[0] && igDernierT) {
      struct tm t; time_t dt = igDernierT; localtime_r(&dt, &t);
      snprintf(l + k, sizeof(l) - k, "  \xC2\xB7  derni\xC3\xA8re : %s \xC3\xA0 %02d:%02d", igDernier, t.tm_hour, t.tm_min);
    }
    text(XV, y, l, 1, C_TEXTE); y += 22;
    { int nv = 0, ni = 0;
      for (int i = 0; igSta && i < igStaNb; i++) if (millis() - igSta[i].ms < IG_STA_MS) { nv++; if (igSta[i].igate) ni++; }
      text(22, y, "Internet", 1, C_GRIS);
      snprintf(l, sizeof(l), "%d station(s) re\xC3\xA7ue(s) en 3 h, dont %d iGate(s)", nv, ni);
      text(XV, y, l, 1, C_TEXTE); y += 26; }
    text(22, y, "L'iGate demande le poste en mode APRS (144,800 MHz). R\xC3\xA9" "ception seule : rien n'est renvoy\xC3\xA9 vers la radio.", 9, C_GRIS);
  }
  btn(8, 404, 250, 44, "Reconnecter", B_RG_IGRELANCE, false, false, !(igOn || igBal || IG_RAYONS[igRayonIdx] != 0));
}
static bool igBouton(int id) {
  switch (id) {
    case B_RG_IGON: igLire(); igOn = !igOn; igGarder(); logf("iGate : %s.\n", igOn ? "en marche" : "arr\xC3\xAAt\xC3\xA9"); return true;
    case B_RG_IGBAL: igLire(); igBal = !igBal; igGarder(); logf("iGate : balise sur Internet %s.\n", igBal ? "en marche" : "arr\xC3\xAAt\xC3\xA9" "e"); return true;
    case B_RG_IGRELANCE: igRelancer = true; return true;
    case B_RG_IGRAYM: case B_RG_IGRAYP:               // rayon : nouveau filtre au serveur (reconnexion)
      igLire(); igRayonIdx = (igRayonIdx + (id == B_RG_IGRAYP ? 1 : -1) + IG_NRAYONS) % IG_NRAYONS;
      igGarder(); igRelancer = true; igStaSeq++; return true;
    case B_RG_IGVOIR: igLire(); igVoirIgates = !igVoirIgates; igGarder(); igStaSeq++; return true;  // aussi : Affichage des cartes
  }
  return false;
}
