// k5orbite.cpp – voir k5orbite.h
#include <Arduino.h>
#include "src/sgp4/Sgp4.h"             // bibliothèque Sgp4 (Hopperpop, MIT) intégrée au croquis : rien à installer
#include "k5orbite.h"

static Sgp4 sgp;

static double jd(double t) { return t / 86400.0 + 2440587.5; }
static double unixDe(double j) { return (j - 2440587.5) * 86400.0; }

bool k5OrbInit(const char *nom, const char *l1, const char *l2, double lat, double lon, double altM) {
  static char a[130], b[130];
  strncpy(a, l1, 129); a[129] = 0;
  strncpy(b, l2, 129); b[129] = 0;
  sgp.site(lat, lon, altM);
  return sgp.init(nom, a, b);
}

void k5OrbPos(double t, double &az, double &el, double &distKm) {
  sgp.findsat(jd(t));
  az = sgp.satAz; el = sgp.satEl; distKm = sgp.satDist;
}

bool k5OrbPassage(double t, double &aos, double &los, double &elMax) {
  passinfo p;
  if (!sgp.initpredpoint((unsigned long)(t - 30 * 60), 0.0)) return false;
  for (int i = 0; i < 4; i++) {
    if (!sgp.nextpass(&p, 20)) return false;
    if (unixDe(p.jdstop) < t) continue;             // passage déjà fini
    aos = unixDe(p.jdstart); los = unixDe(p.jdstop); elMax = p.maxelevation;
    return true;
  }
  return false;
}
