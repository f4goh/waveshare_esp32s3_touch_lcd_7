// agenda.h – événements du jour de l'agenda Google, lus par un petit script Google Apps Script
// (voir AGENDA_Google.txt) dont l'adresse privée est AGENDA_URL dans secrets.h.
// Affichés en bandeau défilant dans la barre d'état de la page principale.
#pragma once
#include "meteo.h"

#ifndef AGENDA_URL
#define AGENDA_URL ""                    // pas d'agenda
#endif

struct AgEv { int16_t deb = -1, fin = -1; char titre[48] = ""; };   // minutes depuis minuit, -1 : journée entière
static const int AG_MAX = 12;
static AgEv agEv[AG_MAX];
static int agN = 0;
static bool agOk = false;
static uint32_t agQuand = 0, agEssai = 0;
static int agJour = -1;                  // jour de l'année de la dernière lecture
static char agDiag[200] = "";
static volatile uint32_t agSeq = 0;

static int hhmm(const char *p) {         // "14:30" → 870 ; "-" → -1
  if (*p == '-' || !isdigit(*p)) return -1;
  return atoi(p) * 60 + atoi(p + 3);
}

// réponse du script : "AGENDA" puis une ligne par événement « début|fin|titre »
static bool agendaDecode(const char *t, AgEv *ev, int &n) {
  if (strncmp(t, "AGENDA", 6)) return false;
  n = 0;
  const char *p = strchr(t, '\n');
  while (p && *++p && n < AG_MAX) {
    const char *e = strchr(p, '\n'); int len = e ? e - p : strlen(p);
    const char *b1 = (const char *)memchr(p, '|', len);
    const char *b2 = b1 ? (const char *)memchr(b1 + 1, '|', len - (b1 + 1 - p)) : nullptr;
    if (b1 && b2) {
      AgEv &a = ev[n];
      a.deb = hhmm(p); a.fin = hhmm(b1 + 1);
      int tl = min((int)(p + len - b2 - 1), (int)sizeof(a.titre) - 1);
      memcpy(a.titre, b2 + 1, tl); a.titre[tl] = 0;
      while (tl > 0 && (a.titre[tl - 1] == '\r' || a.titre[tl - 1] == ' ')) a.titre[--tl] = 0;
      n++;
    }
    p = e;
  }
  return true;
}

// script Google : /exec répond par des redirections (« 302 ») vers script.googleusercontent.com ;
// chacune est suivie sur une connexion neuve (sur la même connexion : « EOF »), 6 au plus.
static char agChemin[96] = "";           // suite des codes et serveurs, pour le journal
static int agendaGet(String &js, char *etapes, int n) {
  String url = AGENDA_URL, loc;
  int code = 0; etapes[0] = 0; agChemin[0] = 0;
  for (int saut = 0; saut < 6; saut++) {
    for (int essai = 0; essai < 2; essai++) {         // un second essai si la connexion a coupé
      loc = ""; js = "";
      code = httpGet(url.c_str(), js, &loc);
      if (code > 0) break;
      delay(2000);
    }
    const char *h = strstr(url.c_str(), "://"); h = h ? h + 3 : url.c_str();
    int hl = strcspn(h, "/?");
    int k = strlen(agChemin);
    snprintf(agChemin + k, sizeof(agChemin) - k, "%s%d %.*s", k ? " > " : "", code, min(hl, 28), h);
    if (code < 300 || code >= 400 || !loc.length()) break;
    if (loc.startsWith("/")) loc = url.substring(0, (h - url.c_str()) + hl) + loc;   // adresse relative
    if (loc.indexOf("accounts.google.") >= 0) {      // page de connexion Google : inutile (et lourde) à charger
      k = strlen(agChemin); snprintf(agChemin + k, sizeof(agChemin) - k, " > accounts.google.com");
      code = -2; break;
    }
    url = loc;
  }
  snprintf(etapes, n, "%d", code);
  return code;
}

static void agendaTravail() {
  String js; char et[24]; int code = agendaGet(js, et, sizeof(et));
  AgEv tmp[AG_MAX]; int n = 0;
  if (code == 200 && agendaDecode(js.c_str(), tmp, n)) {
    for (int i = 0; i < n; i++) agEv[i] = tmp[i];
    agN = n; agOk = true; agQuand = millis();
    time_t now = time(nullptr); struct tm lt; localtime_r(&now, &lt); agJour = lt.tm_yday;
    snprintf(agDiag, sizeof(agDiag), "%d événement(s) aujourd'hui", n);
  } else if (strstr(agChemin, "accounts.google")) snprintf(agDiag, sizeof(agDiag), "Google demande une connexion : régler le déploiement du script sur « Qui a accès : Tout le monde »");
  else if (code == 200) snprintf(agDiag, sizeof(agDiag), "réponse inattendue (%s)", agChemin);
  else snprintf(agDiag, sizeof(agDiag), "non lu, RAM %lu/%lu Ko (%s) %s",   // RAM d'abord : visible sur la page Infos
                (unsigned long)(ramLibre / 1024), (unsigned long)(ramBloc / 1024), agChemin, tlsErr);
  agSeq++;
  agendaEnCours = false;
}

// à appeler souvent : relit l'agenda toutes les 10 min et au changement de jour
static void agendaBoucle() {
  if (!AGENDA_URL[0] || agendaEnCours || WiFi.status() != WL_CONNECTED || time(nullptr) < 1600000000) return;
  uint32_t now = millis();
  time_t t = time(nullptr); struct tm lt; localtime_r(&t, &lt);
  bool vieux = !agOk || now - agQuand > 10UL * 60000 || lt.tm_yday != agJour;
  if (!vieux || (agEssai && now - agEssai < 60000UL)) return;
  agEssai = now;
  if (!tacheReseau()) return;
  agendaEnCours = true;
  xTaskNotifyGive(meteoTask);
}

// événements du jour pas encore terminés, un texte par événement ; rend leur nombre
static int agendaItems(String *out, int max) {
  if (!agOk || !agN) return 0;
  time_t t = time(nullptr); struct tm lt; localtime_r(&t, &lt);
  if (lt.tm_yday != agJour) return 0;
  int m = lt.tm_hour * 60 + lt.tm_min, n = 0;
  for (int i = 0; i < agN && n < max; i++) {
    const AgEv &a = agEv[i];
    if (a.deb >= 0 && a.fin >= 0 && a.fin <= m && a.fin >= a.deb) continue;   // terminé
    char h[24];
    if (a.deb < 0) strcpy(h, "Journée");
    else if (a.deb <= m) snprintf(h, sizeof(h), "Jusqu'à %02d:%02d", a.fin / 60, a.fin % 60);   // en cours
    else snprintf(h, sizeof(h), "%02d:%02d", a.deb / 60, a.deb % 60);
    out[n++] = String(h) + "\t" + a.titre;           // heure, tabulation, titre
  }
  return n;
}

// texte du bandeau : événements du jour pas encore terminés (vide s'il n'y en a plus)
static String agendaTexte() {
  String it[AG_MAX]; int n = agendaItems(it, AG_MAX);
  String s;
  for (int i = 0; i < n; i++) { if (s.length()) s += "     \xC2\xB7     "; it[i].replace("\t", "  "); s += it[i]; }
  return s;
}
