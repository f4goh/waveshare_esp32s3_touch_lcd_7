// k5orbite.h – calcul d'orbite (bibliothèque Sgp4 de Hopperpop, intégrée dans src/sgp4) isolé dans k5orbite.cpp :
// ses noms globaux (none, enter, leave, daylight…) ne se mêlent pas au reste du programme.
#pragma once
bool k5OrbInit(const char *nom, const char *l1, const char *l2, double lat, double lon, double altM);
// position à l'heure UTC unix (secondes, fractions comprises) : azimut, élévation (°), distance (km)
void k5OrbPos(double t, double &az, double &el, double &distKm);
// passage en cours ou prochain au-dessus de 0° : lever, coucher (unix), élévation maximale
bool k5OrbPassage(double t, double &aos, double &los, double &elMax);
