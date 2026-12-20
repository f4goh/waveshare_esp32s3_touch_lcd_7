// igsta.h : stations APRS reçues d'Internet (APRS-IS, filtre de distance autour du QTH), pour les cartes
// Remplie par la tâche iGate (igate.h), lue par le dessin des cartes France et Départements. Les stations
// aussi entendues par la radio sont dessinées comme stations radio (pas en double).
#pragma once

struct IgSta {
  char nom[12];
  float la, lo;
  char symT, symC;
  bool igate;                                          // iGate (vu comme « qAR,INDICATIF » ou symbole &)
  time_t quand; uint32_t ms;
};
static const int IG_NSTA = 400;
static const uint32_t IG_STA_MS = 3UL * 3600000UL;     // effacées après 3 h sans nouvelles
static IgSta *igSta = nullptr;
static volatile int igStaNb = 0;
static volatile uint32_t igStaSeq = 0;                 // change à chaque position reçue (redessin)
static portMUX_TYPE igMux = portMUX_INITIALIZER_UNLOCKED;

// réglages (onglet iGate) : rayon des stations d'Internet et affichage des iGates
static const int IG_RAYONS[] = {0, 50, 100, 200, 300, 500, -1};   // km ; -1 : toute la France
static const int IG_NRAYONS = sizeof(IG_RAYONS) / sizeof(IG_RAYONS[0]);
static int igRayonIdx = 3;                             // 200 km par défaut
static bool igVoirIgates = true;

// cases à cocher « Affichage » des cartes France et Départements (gardées en mémoire, clé carAff)
enum { AFF_VERT = 1, AFF_AMBRE = 2, AFF_GRIS = 4, AFF_NET = 8, AFF_TRK = 16, AFF_NOMS = 32 };
static uint8_t carteAff = 0x3F;
static bool affPanneau = false;                        // panneau Affichage (légende et cases) ouvert
static bool affLu = false;
static void affLire();                                 // igate.h
// station reçue par le poste : à dessiner selon son âge (vert < 30 min, ambre < 2 h, gris au-delà)
static bool affRadio(uint32_t ms) {
  affLire();
  uint32_t age = (millis() - ms) / 60000;
  return carteAff & (age < 30 ? AFF_VERT : age < 120 ? AFF_AMBRE : AFF_GRIS);
}
static bool affNoms() { affLire(); return carteAff & AFF_NOMS; }
static bool affTrajets() { affLire(); return carteAff & AFF_TRK; }
static bool affGris() { affLire(); return carteAff & AFF_GRIS; }

static char (*igNomsIg)[12] = nullptr;                 // iGates repérés (pour marquer leur station)
static int igNbIg = 0;

static bool igEstIgate(const char *nom) {
  for (int i = 0; i < igNbIg; i++) if (!strcmp(igNomsIg[i], nom)) return true;
  return false;
}
static void igNoterIgate(const char *nom) {
  if (!igNomsIg) { igNomsIg = (char (*)[12])heap_caps_calloc(128, 12, MALLOC_CAP_SPIRAM); if (!igNomsIg) return; }
  if (!nom[0] || igEstIgate(nom)) return;
  if (igNbIg < 128) { strncpy(igNomsIg[igNbIg], nom, 11); igNomsIg[igNbIg][11] = 0; igNbIg++; }
  portENTER_CRITICAL(&igMux);
  for (int i = 0; igSta && i < igStaNb; i++) if (!strcmp(igSta[i].nom, nom)) igSta[i].igate = true;
  portEXIT_CRITICAL(&igMux);
}

// ligne APRS-IS « SRC>DEST,CHEMIN:info » -> position dans la table
static void igRecu(const char *l) {
  if (!igSta) { igSta = (IgSta *)heap_caps_calloc(IG_NSTA, sizeof(IgSta), MALLOC_CAP_SPIRAM); if (!igSta) return; }
  const char *gt = strchr(l, '>'), *dp = gt ? strchr(gt, ':') : nullptr;
  if (!gt || !dp || gt - l < 3 || gt - l > 11) return;
  char src[12]; memcpy(src, l, gt - l); src[gt - l] = 0;
  char dest[12] = ""; { const char *e = gt + 1; int k = 0; while (e < dp && *e != ',' && k < 11) dest[k++] = *e++; dest[k] = 0; }
  // iGate qui a envoyé la trame : le jeton qui suit qAR / qAo / qAO / qAr
  const char *q = strstr(gt, ",qA");
  if (q && q < dp) {
    const char *v = strchr(q + 1, ',');
    if (v && v < dp) { char ig[12]; int k = 0; v++; while (v < dp && *v != ',' && k < 11) ig[k++] = *v++; ig[k] = 0;
      if (q[3] == 'R' || q[3] == 'r' || q[3] == 'o' || q[3] == 'O') igNoterIgate(ig); }
  }
  const char *info = dp + 1; int il = strlen(info);
  if (il < 2 || info[0] == '}') return;
  char nom[12]; strncpy(nom, src, sizeof(nom)); nom[11] = 0;
  float la = 0, lo = 0; char st = '/', sc = ' '; bool pos = false;
  char t0 = info[0];
  if (t0 == '!' || t0 == '=' || t0 == '/' || t0 == '@') {
    const char *p = info + ((t0 == '/' || t0 == '@') ? 8 : 1); int pl = il - (p - info);
    if (pl > 0 && isdigit((uint8_t)p[0])) pos = aprsPosTexte(p, pl, la, lo, st, sc);
    else if (pl > 0) pos = aprsPosComp(p, pl, la, lo, st, sc);
  } else if (t0 == ';' && il >= 31) {                  // objet : nom de 9 caractères (« * » vivant, « _ » effacé)
    if (info[10] != '*') return;
    aprsNettoie(nom, info + 1, 9, sizeof(nom));
    const char *p = info + 18; int pl = il - 18;
    pos = isdigit((uint8_t)p[0]) ? aprsPosTexte(p, pl, la, lo, st, sc) : aprsPosComp(p, pl, la, lo, st, sc);
  } else if (t0 == '`' || t0 == '\'') {
    pos = aprsMicE(dest, info + 1, il - 1, la, lo, st, sc);
  }
  if (!pos || (la == 0 && lo == 0)) return;
  // pas d'appel qui prend un verrou (time(), malloc, journal) entre ENTER et EXIT : plantage (assert)
  time_t maintenant = time(nullptr); uint32_t ms = millis(); bool ig = sc == '&' || igEstIgate(nom);
  portENTER_CRITICAL(&igMux);
  int k = -1;
  for (int j = 0; j < igStaNb; j++) if (!strcmp(igSta[j].nom, nom)) { k = j; break; }
  if (k < 0) {
    if (igStaNb < IG_NSTA) k = igStaNb++;
    else { k = 0; for (int j = 1; j < igStaNb; j++) if (igSta[j].ms < igSta[k].ms) k = j; }   // la plus ancienne
    memset(&igSta[k], 0, sizeof(IgSta));
    strncpy(igSta[k].nom, nom, sizeof(igSta[k].nom) - 1);
  }
  IgSta &s = igSta[k];
  s.la = la; s.lo = lo; s.symT = st; s.symC = sc;
  s.igate = s.igate || ig;
  s.quand = maintenant; s.ms = ms;
  portEXIT_CRITICAL(&igMux);
  igStaSeq++;
}

// station d'Internet à dessiner ? (récente, iGates selon le réglage, pas déjà entendue par la radio)
static bool igStaVisible(const IgSta &s) {
  if (IG_RAYONS[igRayonIdx] == 0 || !s.nom[0] || millis() - s.ms > IG_STA_MS) return false;
  affLire();
  if (s.igate ? !igVoirIgates : !(carteAff & AFF_NET)) return false;
  for (int i = 0; aprsSta && i < aprsNb; i++) if (aprsSta[i].pos && !strcmp(aprsSta[i].nom, s.nom)) return false;
  return true;
}
static const uint16_t IG_COUL = RGB(0x4FB3FF), IG_COUL_IG = RGB(0xC79BFF);   // stations d'Internet ; iGates
static void igPoint(float x, float y, bool ig);        // igate.h (après les primitives de dessin)
static void affPanneauDessin(int x0, int y0, int w, int h);   // panneau Affichage des cartes (igate.h)
