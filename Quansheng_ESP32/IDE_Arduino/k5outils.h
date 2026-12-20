// k5outils.h – Quansheng UV-K5 : atelier (EEPROM, firmware) et suivi Doppler des satellites.
// Partie « poste » : tout ce qui parle au Quansheng, exécuté par la tâche radio (travaux ou
// temps libre). La page web, les fichiers et l'écran sont dans k5page.h.
//
// Sauvegarde : le bootloader du poste ne relit pas son firmware ; on garde donc
//  - l'EEPROM complète (8 Ko : canaux, réglages ET étalonnage propre au poste), lue deux fois ;
//  - le fichier du firmware (officiel Quansheng ou compilé), déposé par la page web, pour pouvoir
//    revenir en arrière à tout moment.
// Programmation : protocole du bootloader (identique à k5prog et aux outils web egzumer) :
//  poste allumé PTT appuyé -> il annonce 0x0518 en boucle ; on répond 0x0530 (version du firmware),
//  puis blocs 0x0519 de 256 octets, chacun confirmé par 0x051A. Le bootloader (0xF000-0xFFFF)
//  n'est jamais écrit : une programmation interrompue se recommence simplement.
#pragma once
#include "quansheng.h"
#include "k5orbite.h"                  // orbite (Sgp4, src/sgp4) dans k5orbite.cpp
#include <sys/time.h>
#include <math.h>

static bool k5LiaisonLibre();          // k5page.h : Quansheng choisi, pas d'échange, d'émission, de passerelle ni de trace
static void k5Redemarrer();            // k5page.h : 0x05DD puis attente du redémarrage

static uint8_t *k5Psram(size_t n) {
  uint8_t *p = (uint8_t *)heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
  return p ? p : (uint8_t *)malloc(n);
}

// ================================================================ EEPROM
static const int K5_EE = 0x2000;                 // 8 Ko (24C64)
static const int K5_CAL = 0x1E00;                // étalonnage du poste : 0x1E00 - 0x1FFF
enum { K5Z_TOUT = 0, K5Z_REGLAGES = 1, K5Z_CALIBRATION = 2 };
static uint8_t *k5Ee = nullptr;                  // dernière lecture complète
static uint8_t *k5EeNouv = nullptr;              // image à restaurer (chargée par la page web)
static int k5EeZone = K5Z_TOUT;
static char k5EeFw[24] = "";                     // firmware du poste lors de la lecture
static volatile bool k5EeAEcrire = false;        // lecture faite : fichier à écrire (boucle principale)
static const char *k5EePrefixe = "eeprom";       // « eeprom » ou « avant_restauration »

static bool k5CalibrationOk(const uint8_t *e) {
  int ff = 0, zz = 0;
  for (int i = K5_CAL; i < K5_EE; i++) { ff += e[i] == 0xFF; zz += e[i] == 0x00; }
  return ff < 400 && zz < 400;                   // zone pleine (effacée) ou vide : suspect
}

// lecture complète deux fois, identique : une sauvegarde ne doit pas contenir d'octet faux
static bool k5LireEepromDouble(uint8_t *dst, int lo, int hi) {
  uint8_t *b2 = k5Psram(K5_EE);
  if (!b2) return fail("mémoire insuffisante");
  int mi = (lo + hi) / 2;
  phase("LECTURE DE L'EEPROM (1/2)", lo, mi);
  bool ok = k5ReadArea(0, K5_EE, dst, true);
  if (ok) { phase("RELECTURE DE CONTRÔLE (2/2)", mi, hi); ok = k5ReadArea(0, K5_EE, b2, true); }
  if (ok && memcmp(dst, b2, K5_EE)) {
    int a = 0; while (a < K5_EE && dst[a] == b2[a]) a++;
    ok = fail("EEPROM : deux lectures différentes (0x%04X) : liaison perturbée, recommencez", a);
  }
  free(b2);
  return ok;
}

static bool k5JobSauver() {
  phase("CONNEXION", 0, 5);
  if (!k5Session()) return false;
  if (!k5Ee && !(k5Ee = k5Psram(K5_EE))) return fail("mémoire insuffisante");
  if (!k5LireEepromDouble(k5Ee, 5, 100)) return false;
  strncpy(k5EeFw, k5Fw, sizeof(k5EeFw) - 1);
  k5EePrefixe = "eeprom";
  k5EeAEcrire = true;
  logf("EEPROM du Quansheng lue deux fois (8 Ko identiques), firmware %s%s.\n", k5Fw,
       k5CalibrationOk(k5Ee) ? "" : " ; ATTENTION : zone d'étalonnage vide ou effacée");
  return true;
}

// restauration : l'EEPROM actuelle est d'abord relue (et gardée), seules les lignes de 16 octets
// différentes sont écrites puis relues, enfin le poste redémarre pour les prendre
static bool k5JobRestaurer() {
  if (!k5EeNouv) return fail("aucune sauvegarde choisie");
  phase("CONNEXION", 0, 3);
  if (!k5Session()) return false;
  if (!k5Ee && !(k5Ee = k5Psram(K5_EE))) return fail("mémoire insuffisante");
  if (!k5LireEepromDouble(k5Ee, 3, 40)) return false;
  strncpy(k5EeFw, k5Fw, sizeof(k5EeFw) - 1);
  k5EePrefixe = "avant_restauration";
  k5EeAEcrire = true;                                  // l'état d'avant est gardé, quoi qu'il arrive
  uint8_t *cible = k5Psram(K5_EE);
  if (!cible) return fail("mémoire insuffisante");
  memcpy(cible, k5Ee, K5_EE);
  int de = k5EeZone == K5Z_CALIBRATION ? K5_CAL : 0, a = k5EeZone == K5Z_REGLAGES ? K5_CAL : K5_EE;
  memcpy(cible + de, k5EeNouv + de, a - de);
  phase("ÉCRITURE ET VÉRIFICATION", 40, 85);
  int n = 0;
  for (int o = 0; o < K5_EE; o += 0x200) {
    int r = k5WriteChanges(o, k5Ee + o, cible + o, 0x200);
    if (r < 0) { free(cible); return false; }
    n += r;
    phaseFrac((float)(o + 0x200) / K5_EE);
  }
  free(cible);
  static const char *Z[] = {"complète", "réglages et canaux", "étalonnage"};
  logf("Restauration %s : %d ligne(s) de 16 octets écrite(s) et vérifiée(s).\n", Z[k5EeZone], n);
  if (n) k5Redemarrer();
  return true;
}

// ================================================================ firmware
static const uint8_t K5_FW_XOR[128] = {
  0x47, 0x22, 0xC0, 0x52, 0x5D, 0x57, 0x48, 0x94, 0xB1, 0x60, 0x60, 0xDB, 0x6F, 0xE3, 0x4C, 0x7C,
  0xD8, 0x4A, 0xD6, 0x8B, 0x30, 0xEC, 0x25, 0xE0, 0x4C, 0xD9, 0x00, 0x7F, 0xBF, 0xE3, 0x54, 0x05,
  0xE9, 0x3A, 0x97, 0x6B, 0xB0, 0x6E, 0x0C, 0xFB, 0xB1, 0x1A, 0xE2, 0xC9, 0xC1, 0x56, 0x47, 0xE9,
  0xBA, 0xF1, 0x42, 0xB6, 0x67, 0x5F, 0x0F, 0x96, 0xF7, 0xC9, 0x3C, 0x84, 0x1B, 0x26, 0xE1, 0x4E,
  0x3B, 0x6F, 0x66, 0xE6, 0xA0, 0x6A, 0xB0, 0xBF, 0xC6, 0xA5, 0x70, 0x3A, 0xBA, 0x18, 0x9E, 0x27,
  0x1A, 0x53, 0x5B, 0x71, 0xB1, 0x94, 0x1E, 0x18, 0xF2, 0xD6, 0x81, 0x02, 0x22, 0xFD, 0x5A, 0x28,
  0x91, 0xDB, 0xBA, 0x5D, 0x64, 0xC6, 0xFE, 0x86, 0x83, 0x9C, 0x50, 0x1C, 0x73, 0x03, 0x11, 0xD6,
  0xAF, 0x30, 0xF4, 0x2C, 0x77, 0xB2, 0x7D, 0xBB, 0x3F, 0x29, 0x28, 0x57, 0x22, 0xD6, 0x92, 0x8B};
static const int K5_FW_MAX = 0xF000;                    // le bootloader occupe 0xF000-0xFFFF

struct K5Fw { uint8_t *img = nullptr; int len = 0; uint8_t ver[16]; bool emballe = false; };
static K5Fw k5Fwp;                                      // firmware chargé pour la programmation

static uint32_t k5Le32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

// Fichier .bin : format « emballé » (firmware officiel Quansheng, firmware.packed.bin compilé :
// brouillé, version de 16 octets en 0x2000, CRC16 à la fin) ou image brute (firmware.bin).
// Renvoie nullptr si l'image est bonne, sinon la raison du refus. out.img doit faire n octets.
static const char *k5AnalyserFw(const uint8_t *f, int n, K5Fw &out) {
  out.len = 0;
  if (n < 0x2012) return "fichier trop petit pour un firmware UV-K5";
  uint16_t crc = k5Crc(f, n - 2);
  out.emballe = (f[n - 2] | (f[n - 1] << 8)) == crc;
  if (out.emballe) {
    int m = n - 2;                                      // sans le CRC
    for (int i = 0, j = 0; i < m; i++) {
      uint8_t b = f[i] ^ K5_FW_XOR[i % 128];
      if (i >= 0x2000 && i < 0x2010) out.ver[i - 0x2000] = b;
      else out.img[j++] = b;
    }
    out.len = m - 16;
  } else {
    memcpy(out.img, f, n);
    out.len = n;
    memset(out.ver, 0, 16); out.ver[0] = '*';           // image brute : version « joker »
  }
  if (out.len > K5_FW_MAX) return "firmware trop gros : il écraserait le bootloader (0xF000)";
  uint32_t sp = k5Le32(out.img), rst = k5Le32(out.img + 4);
  if (sp < 0x20000100 || sp > 0x20004000 || !(rst & 1) || rst >= (uint32_t)out.len)
    return out.emballe ? "contenu inattendu après déchiffrement (autre modèle de poste ?)"
                       : "ni firmware emballé (CRC faux) ni image brute DP32G030 valable";
  return nullptr;
}
static void k5FwVersionTxt(const uint8_t *v, char *out) {   // 16 octets -> texte imprimable
  int k = 0;
  for (int i = 0; i < 16 && v[i]; i++) out[k++] = (v[i] >= 32 && v[i] < 127) ? v[i] : '?';
  out[k] = 0;
}

static char k5BootVer[12] = "";
static volatile bool k5FlashRallumer = false;           // après programmation : le poste reste en bootloader
static bool k5JobFlasher() {
  k5FlashRallumer = false;
  K5Fw &fw = k5Fwp;
  if (!fw.img || fw.len <= 0) return fail("aucun firmware chargé");
  if (radioBaud != 38400) return fail("le bootloader parle à 38400 bauds : choisir cette vitesse dans Outils");
  phase("ATTENTE DU BOOTLOADER (PTT + MISE SOUS TENSION)", 0, 4);
  logf("Programmation : poste éteint, appuyer sur PTT et l'allumer (LED allumée, écran noir). Attente 3 min au plus…\n");
  rxDrain();
  uint32_t t0 = millis();
  bool vu = false;
  while (!vu && millis() - t0 < 180000) {
    if (radioCancel) return fail("programmation annulée (le poste n'a pas été modifié)");
    int n = k5Recv(300);
    vu = n >= 0x1B && k5Rx[0] == 0x18 && k5Rx[1] == 0x05;
    phaseFrac((millis() - t0) / 180000.0f);
  }
  if (!vu) return fail("bootloader non détecté en 3 min (PTT tenu à l'allumage ? câble ?)");
  int k = 0;
  for (int i = 0x14; i < 0x14 + 10 && k < 11; i++) { char c = k5Rx[i]; if (c < 32 || c > 126) break; k5BootVer[k++] = c; }
  k5BootVer[k] = 0;
  char v[17]; k5FwVersionTxt(fw.ver, v);
  logf("Bootloader %s détecté ; firmware à programmer : %s, %d octets.\n", k5BootVer, v, fw.len);
  if (fw.ver[0] != '*' && fw.ver[0] != (uint8_t)k5Rx[0x14])   // 1er chiffre = modèle (2 : UV-K5, 3 : K5(8)/K6…)
    return fail("firmware %s prévu pour un autre modèle (bootloader %s) : rien n'a été écrit", v, k5BootVer);

  uint8_t p[20] = {0x30, 0x05, 0x10, 0x00};
  memcpy(p + 4, fw.ver, 16);
  k5Send(p, sizeof(p));
  k5Recv(1000);                                        // réponse facultative (0x0518)

  const int nb = (fw.len + 0xFF) / 0x100;
  const uint8_t fin = ((fw.len + 0xFF) & ~0xFF) >> 8;  // fin de l'image, en pages de 256 octets
  phase("PROGRAMMATION DU FIRMWARE", 4, 97);
  static uint8_t c[16 + 256];
  uint32_t tp = millis();
  int refus = 0, codeRefus = 0;                        // blocs dont la réponse porte un code non nul (octet 10)
  for (int b = 0; b < nb; b++) {
    const int adr = b * 0x100, l = min(0x100, fw.len - adr);
    const uint8_t h[16] = {0x19, 0x05, 0x0C, 0x01, 0x8A, 0x8D, 0x9F, 0x1D,
                           (uint8_t)(adr >> 8), (uint8_t)adr, fin, 0x00, 0x01, 0x00, 0x00, 0x00};
    memcpy(c, h, 16);
    memset(c + 16, 0, 256);
    memcpy(c + 16, fw.img + adr, l);
    // confirmation : toute trame 0x051A (comme l'outil web egzumer). L'écho de l'adresse n'est pas
    // exigé : selon le bootloader il est dans un ordre d'octets ou l'autre (v8.91 refusait le bloc 0x0100).
    bool ok = false;
    for (int essai = 0; essai < 3 && !ok; essai++) {
      if (essai) logf("Bloc 0x%04X sans confirmation : renvoi.\n", adr);
      k5Send(c, sizeof(c));
      uint32_t ta = millis();
      while (!ok && millis() - ta < 2000) {
        int n = k5Recv(2000 - (millis() - ta));
        if (n < 0) break;
        if (n >= 4 && k5Rx[0] == 0x1A && k5Rx[1] == 0x05) {
          ok = true;
          if (n >= 12 && k5Rx[10] != 0) { refus++; if (!codeRefus) codeRefus = k5Rx[10]; }
          if (b < 2 || (n >= 10 && k5Rx[8] != c[8] && k5Rx[9] != c[9] && b < 4)) {   // diagnostic : premiers blocs
            char hx[3 * 16 + 1]; int k = 0;
            for (int i = 0; i < n && i < 16; i++) k += snprintf(hx + k, sizeof(hx) - k, "%02X ", k5Rx[i]);
            logf("Bootloader : bloc 0x%04X confirmé (%s).\n", adr, hx);
          }
        } else if (n >= 1 && k5Rx[0] != 0x18) {
          logf("Bootloader : réponse inattendue 0x%02X%02X au bloc 0x%04X.\n", k5Rx[1], k5Rx[0], adr);
        }
      }
    }
    if (!ok) return fail("bloc 0x%04X non confirmé : recommencer (le bootloader est intact, le poste se reprogramme)", adr);
    phaseFrac((float)(b + 1) / nb);
  }
  logf("Firmware envoyé : %d blocs de 256 octets en %.1f s ; %d bloc(s) avec un code de refus (octet 10 de la r\xC3\xA9ponse).\n",
       nb, (millis() - tp) / 1000.0f, refus);
  if (refus >= nb / 2)                                 // le bootloader a renvoyé un code d'erreur à (presque) tous les blocs
    return fail("le bootloader a refus\xC3\xA9 %d bloc(s) sur %d (code %d) : le firmware n'a sans doute pas \xC3\xA9t\xC3\xA9 \xC3\xA9" "crit. "
                "Utiliser un outil de flashage sur PC par Outils \xE2\x80\xBA Passerelle USB", refus, nb, codeRefus);
  k5SessionOk = false; k5ExtVer = 0;                    // nouveau firmware : nouvelle session, nouvelle détection
  // selon le bootloader, le poste redémarre seul ou reste en mode programmation (annonces 0x0518)
  phase("REDÉMARRAGE DU POSTE", 97, 100);
  uint32_t tr = millis();
  while (millis() - tr < 4000) {
    int n = k5Recv(4000 - (millis() - tr));
    if (n < 0) break;
    if (n >= 2 && k5Rx[0] == 0x18 && k5Rx[1] == 0x05) { k5FlashRallumer = true; break; }
  }
  quiet(k5FlashRallumer ? 200 : 1000, true);
  if (k5FlashRallumer) logf("Programmation réussie. Le poste reste en mode programmation : l'éteindre puis le rallumer (sans PTT).\n");
  return true;
}

// ================================================================ satellites : suivi Doppler
// Réception : fréquence reçue = descente x (1 - vr / c) ; émission pré-compensée pour que le
// satellite reçoive sa fréquence nominale : montée x (1 + vr / c) ; vr > 0 quand il s'éloigne.
// Corrections envoyées par 0x0603 (immédiat, sans redémarrage) dès que l'écart dépasse le pas.
struct K5Sat { char nom[16]; uint32_t norad; uint32_t down, up; uint16_t tonUp; };   // 10 Hz ; ton en 0,1 Hz (0 : aucun)
static const K5Sat K5_SATS[] = {                       // AMSAT, 2026 : vérifier l'état avant un passage
  {"SO-50", 27607, 43679500, 14585000, 670},           // armer : 2 s de porteuse avec 74,4 Hz
  {"ISS FM", 25544, 43780000, 14599000, 670},          // répéteur V/U, quand il est actif
  {"ISS phonie", 25544, 14580000, 14520000, 0},        // FM voix équipage (ARISS) : écoute 145,800, émission 145,200 (région 1)
  {"ISS simplex", 25544, 14580000, 14580000, 0},       // FM voix en simplex : écoute et émission sur 145,800
  {"ISS APRS", 25544, 14582500, 14582500, 0},
  {"ISS SSTV", 25544, 14580000, 0, 0},                 // réception seule
  {"PO-101", 43678, 14590000, 43750000, 1413},         // Diwata-2 : actif selon un horaire (141,3 Hz)
  {"AO-123", 61781, 43540000, 14585000, 670},          // ASRTU-1
  {"RS-44", 44909, 43564000, 14596500, 0},             // BLU (transpondeur linéaire) : milieu de la bande
  {"AO-7", 7530, 14595000, 43215000, 0},               // BLU, mode B : seulement au soleil
  {"AO-73", 39444, 14596000, 43514000, 0},             // BLU : FUNcube-1, selon un horaire
};
// mode de chaque ligne (même ordre) et remarque courte, pour la liste des satellites
static const char *const K5_MODES[] = {"FM", "FM", "FM", "FM", "APRS", "SSTV", "FM", "FM", "BLU", "BLU", "BLU"};
static const char *const K5_NOTES[] = {"armer 74,4 Hz", "si actif", "\xC3\xA9quipage", "\xC3\xA9quipage", "1200 bd", "\xC3\xA9" "coute",
                                       "selon horaire", "", "\xC3\xA9" "coute", "au soleil", "selon horaire"};
static_assert(sizeof(K5_MODES) / sizeof(K5_MODES[0]) == sizeof(K5_SATS) / sizeof(K5_SATS[0]), "K5_MODES");
static_assert(sizeof(K5_NOTES) / sizeof(K5_NOTES[0]) == sizeof(K5_SATS) / sizeof(K5_SATS[0]), "K5_NOTES");
static const int K5_NSATS = sizeof(K5_SATS) / sizeof(K5_SATS[0]);
static K5Sat k5Sat = K5_SATS[0];
static bool k5SatBlu() {                              // satellite suivi : BLU (transpondeur linéaire) ?
  for (int i = 0; i < (int)(sizeof(K5_SATS) / sizeof(K5_SATS[0])); i++)
    if (K5_SATS[i].norad == k5Sat.norad && K5_SATS[i].down == k5Sat.down && K5_SATS[i].up == k5Sat.up) return !strcmp(K5_MODES[i], "BLU");
  return false;
}
static volatile int32_t k5BluDecal = 0;                // BLU : accord dans la bande du transpondeur (10 Hz), ±30 kHz
static uint32_t k5PasRx = 25, k5PasTx = 25;            // correction dès 250 Hz d'écart (10 Hz)
static float k5QthLat = 46.16f, k5QthLon = -1.15f, k5QthAlt = 0;

// liste des satellites (page SAT, touche Liste) : orbite de chaque satellite (lue par la tâche réseau),
// passage en cours ou prochain et élévation actuelle (calculés par la tâche radio, un satellite à la fois)
static const int K5_NL = sizeof(K5_SATS) / sizeof(K5_SATS[0]);
static char k5LTle[K5_NL][2][130];                   // même taille que k5Tle (Sgp4 lit et retouche en place)
static volatile time_t k5LTleT[K5_NL];                 // 0 : orbite pas lue
struct K5LPass { time_t aos = 0, los = 0; float elMax = 0, el = -90, az = 0; bool ok = false; double tPass = 0, tEl = 0; };
static K5LPass k5L[K5_NL];
static volatile bool k5ListeVue = false;               // liste affichée : calculs plus fréquents
static time_t k5Annonce[K5_NL];                        // lever déjà annoncé (heure du lever)
static volatile uint32_t k5LeverSeq = 0;               // nombre de levers annoncés (programme PC : bip)
static char k5LeverTxt[100] = "";

// TLE : lu par la tâche réseau (k5page.h), pris par la tâche radio (seule à utiliser Sgp4)
static char k5Tle[3][130];
static volatile bool k5TleNouv = false, k5TleEnCours = false;
static volatile uint32_t k5TleNorad = 0;
static volatile time_t k5TleT = 0;                    // heure de lecture
static char k5TleErr[64] = "";

struct K5Pos {                                         // publié pour la page web et l'écran
  bool pret = false, visible = false;
  float az = 0, el = 0, distKm = 0, vrKms = 0;
  uint32_t rx = 0, tx = 0;                             // fréquences corrigées (10 Hz)
  time_t aos = 0, los = 0; float elMax = 0;            // passage en cours ou prochain
};
static K5Pos k5Pos;
static bool k5SgpPret = false;
static volatile bool k5DopActif = false;
static volatile int k5DopDemande = 0;                  // 1 : démarrer, 2 : arrêter
static uint32_t k5DopDemandeT = 0;                     // démarrage demandé à : attente de l'orbite (90 s au plus)
static volatile bool k5SatChange = false;              // autre satellite choisi pendant le suivi : tons à refaire
static volatile bool k5DopRelire = false;              // arrêt fait : relire le poste (boucle principale)
static char k5DopMsg[96] = "";
static uint32_t k5DopRx = 0, k5DopTx = 0;              // dernières fréquences envoyées
static volatile uint32_t k5DopEnvois = 0;
static int k5DopEchecs = 0;
static volatile int k5ArmEtat = 0;                     // SO-50 : 1 ton 74,4 Hz, 2 porteuse (boucle), 3 ton remis

#ifndef K5_HEURE_MIN
#define K5_HEURE_MIN 1.7e9                             // avant : heure pas encore reçue (NTP)
#endif
static double k5Maintenant() {                         // heure UTC en secondes, à la ms
  struct timeval tv; gettimeofday(&tv, nullptr);
  return tv.tv_sec + tv.tv_usec / 1e6;
}
// trajectoire du passage (page SAT : vue du ciel), 48 points du lever au coucher
static const int K5_TR = 48;
static float k5TrAz[K5_TR], k5TrEl[K5_TR];
static volatile int k5TrN = 0;
static void k5Prevoir(double t) {                      // passage en cours ou prochain (élévation > 0°)
  double aos, los, em;
  k5Pos.aos = k5Pos.los = 0; k5Pos.elMax = 0;
  if (!k5OrbPassage(t, aos, los, em)) { k5TrN = 0; return; }
  k5Pos.aos = (time_t)llround(aos); k5Pos.los = (time_t)llround(los); k5Pos.elMax = em;
  for (int i = 0; i < K5_TR; i++) {
    double az, el, d;
    k5OrbPos(aos + (los - aos) * i / (K5_TR - 1), az, el, d);
    k5TrAz[i] = az; k5TrEl[i] = el;
  }
  k5TrN = K5_TR;
}

// vue de l'espace (page SAT) : point sous le satellite et trace au sol (±46 min), calculés ici par la
// tâche radio (l'orbite n'est jamais calculée par deux tâches à la fois) et lus par l'écran
static const int K5_GT = 47;
static float k5GtLa[K5_GT], k5GtLo[K5_GT]; static volatile int k5GtN = 0;
static volatile float k5SpLa = 0, k5SpLo = 0, k5SpH = 0; static volatile bool k5SpOk = false;
static bool k5SousPoint(double az, double el, double d, float &la, float &lo, float &h) {   // Terre sphérique
  if (d <= 0) return false;
  const double RT = 6371.0, D = M_PI / 180;
  double f = k5QthLat * D, l = k5QthLon * D, a = az * D, e = el * D, r0 = RT + k5QthAlt / 1000.0;
  double ox = r0 * cos(f) * cos(l), oy = r0 * cos(f) * sin(l), oz = r0 * sin(f);
  double de = cos(e) * sin(a), dn = cos(e) * cos(a), du = sin(e);
  double sx = ox + d * (-sin(l) * de - sin(f) * cos(l) * dn + cos(f) * cos(l) * du);
  double sy = oy + d * (cos(l) * de - sin(f) * sin(l) * dn + cos(f) * sin(l) * du);
  double sz = oz + d * (cos(f) * dn + sin(f) * du);
  double rs = sqrt(sx * sx + sy * sy + sz * sz);
  la = asin(sz / rs) / D; lo = atan2(sy, sx) / D; h = rs - RT;
  return true;
}

static void k5Calculer() {
  double t = k5Maintenant();
  if (t < K5_HEURE_MIN) return;
  const double dt = 0.5;
  double az, el, d1, d2, d;
  k5OrbPos(t - dt, az, el, d1);
  k5OrbPos(t + dt, az, el, d2);
  k5OrbPos(t, az, el, d);
  const double C = 299792.458, vr = (d2 - d1) / (2 * dt);
  k5Pos.az = az; k5Pos.el = el; k5Pos.distKm = d; k5Pos.vrKms = vr;
  { float la, lo, h; if (k5SousPoint(az, el, d, la, lo, h)) { k5SpLa = la; k5SpLo = lo; k5SpH = h; k5SpOk = true; } }
  static double tGt = 0;                               // trace au sol : toutes les 20 s
  if (!k5GtN || fabs(t - tGt) > 20) {
    tGt = t; int n = 0;
    for (int i = 0; i < K5_GT; i++) {
      double a2, e2, d3; k5OrbPos(t + (i - K5_GT / 2) * 120.0, a2, e2, d3);
      float la, lo, h; if (k5SousPoint(a2, e2, d3, la, lo, h)) { k5GtLa[n] = la; k5GtLo[n] = lo; n++; }
    }
    k5GtN = n;
  }
  k5Pos.visible = k5Pos.el > 0;
  bool blu = k5SatBlu();                               // BLU : réception seule, accord dans la bande
  k5Pos.rx = (uint32_t)llround(((double)k5Sat.down + (blu ? k5BluDecal : 0)) * (1.0 - vr / C));
  k5Pos.tx = k5Sat.up && !blu ? (uint32_t)llround(k5Sat.up * (1.0 + vr / C)) : 0;
  static double tPrev = 0;
  if (!k5Pos.pret || t - tPrev > 60 || (k5Pos.los && t > k5Pos.los)) { tPrev = t; k5Prevoir(t); }
  k5Pos.pret = true;
}

static void k5DopTons(uint16_t tonTx) {                // pas de sous-ton en réception ; ton de montée
  k5SetTone(K5_TON_RX, 0, 0);
  int r = k5CtcssRang(tonTx);
  k5SetTone(K5_TON_TX, r >= 0 ? 1 : 0, r >= 0 ? r : 0);
}

static void k5DopDemarrer() {
  k5DopMsg[0] = 0;
  if (!k5Session()) { snprintf(k5DopMsg, sizeof(k5DopMsg), "poste muet : %.80s", radioErr); return; }
  if (!k5ExtVer) { strcpy(k5DopMsg, "firmware sans commandes étendues : programmer le firmware modifié"); return; }
  if (!k5SgpPret) { strcpy(k5DopMsg, "orbite (TLE) pas encore lue"); return; }
  K5Etat e;
  if (k5Etat(e) && e.doubleVeille) logf("Doppler : double veille active sur le poste ; la couper (menu DUAL WATCH) pour des corrections sans coupure.\n");
  k5DopTons(k5Sat.tonUp);
  k5DopRx = k5DopTx = 0; k5DopEchecs = 0; k5DopEnvois = 0;
  k5DopActif = true;
  logf("Doppler : suivi de %s (descente %lu.%05lu, montée %lu.%05lu MHz).\n", k5Sat.nom,
       (unsigned long)(k5Sat.down / 100000), (unsigned long)(k5Sat.down % 100000),
       (unsigned long)(k5Sat.up / 100000), (unsigned long)(k5Sat.up % 100000));
}

static void k5DopCorriger() {
  if (!k5Pos.pret) return;
  static uint32_t tTout = 0;                           // toutes les 10 s : renvoi complet (poste réglé
  if (millis() - tTout > 10000) { tTout = millis(); k5DopRx = k5DopTx = 0; }   // entre-temps par l'écran…)
  uint32_t rx = k5Pos.rx, tx = k5Pos.tx;
  uint32_t pas = k5UsbEnv ? min(k5PasRx, (uint32_t)5) : k5PasRx;   // BLU : correction dès 50 Hz
  bool envRx = (uint32_t)labs((long)rx - (long)k5DopRx) >= pas;
  bool envTx = tx && (uint32_t)labs((long)tx - (long)k5DopTx) >= k5PasTx;
  if (!envRx && !envTx) return;
  int st = k5SetFreq(envRx ? rx : 0, envTx ? tx : 0);
  if (st == K5X_OK || st == K5X_DIFFERE) {
    if (envRx) k5DopRx = rx;
    if (envTx) k5DopTx = tx;
    k5DopEnvois = k5DopEnvois + 1; k5DopEchecs = 0;
  } else if (++k5DopEchecs >= 3) {                      // poste éteint et rallumé ? nouvelle session
    k5DopEchecs = 0;
    logf("Doppler : pas de réponse du poste, nouvelle session.\n");
    k5SessionOk = false;
    if (k5Session() && k5ExtVer) { k5DopTons(k5Sat.tonUp); k5DopRx = k5DopTx = 0; }
  }
}

// ---------------------------------------------------------------- demandes de la page web
// exécutées par la tâche radio dans son temps libre (jamais pendant un échange ou une émission)
enum { K5R_AUCUNE = 0, K5R_FREQ, K5R_TOUCHES, K5R_MESURE, K5R_ETAT, K5R_SONDE, K5R_TON };
// alarme au lever d'un satellite : « SAT » en morse (S ···  A ·−  T −), 800 Hz, point de 70 ms (17 mots/min)
static const char *const MORSE_SAT = "... .- -";        // espace : fin de lettre
static const uint16_t MORSE_U = 70, MORSE_HZ = 800;
static uint16_t morseDuree(char c) { return c == '-' ? 3 * MORSE_U : MORSE_U; }
static uint16_t morseApres(const char *m, int i) {       // silence après le symbole i : 1 point, 3 en fin de lettre, 0 à la fin
  return m[i + 1] == 0 ? 0 : m[i + 1] == ' ' ? 3 * MORSE_U : MORSE_U;
}
static volatile bool k5SatApresSonde = false;          // mode SAT : démarrer le suivi si la vérification trouve le firmware
static volatile int k5Req = K5R_AUCUNE;
static uint32_t k5ReqA = 0, k5ReqB = 0;
static char k5ReqTxt[20] = "";
static bool k5ReqLong = false;
static char k5ReqRep[160] = "";
static volatile uint32_t k5ReqSeq = 0;                 // réponse nouvelle

static void k5Repondre(const char *fmt, ...) {
  va_list ap; va_start(ap, fmt);
  vsnprintf(k5ReqRep, sizeof(k5ReqRep), fmt, ap);
  va_end(ap);
  k5ReqSeq = k5ReqSeq + 1;
}

static void k5TraiterDemande(int r) {
  if (r == K5R_SONDE) {                                // nouvelle session : version du firmware et commandes étendues
    k5SessionOk = false;
    bool ok = k5Session(), sat = k5SatApresSonde;
    k5SatApresSonde = false;
    if (!ok) { snprintf(k5DopMsg, sizeof(k5DopMsg), "poste muet : %.80s", radioErr); k5Repondre("Poste muet : %.120s", radioErr); return; }
    if (k5ExtVer) {
      k5Repondre("Firmware %s : commandes étendues v%d.", k5Fw, k5ExtVer);
      if (sat && k5SatBlu() && !k5ExtA(0x060D))
        snprintf(k5DopMsg, sizeof(k5DopMsg), "BLU : programmer le firmware OEFW-K5EXT10 dans le poste (page web /k5)");
      else if (sat) { k5DopDemandeT = millis(); k5DopDemande = 1; }
    } else {
      snprintf(k5DopMsg, sizeof(k5DopMsg), "firmware %.20s sans commandes étendues : programmer OEFW-K5EXT10 (page web /k5)", k5Fw);
      k5Repondre("Firmware %s, sans commandes étendues.", k5Fw);
    }
    return;
  }
  if (!k5Session()) { k5Repondre("Poste muet : %.120s", radioErr); return; }
  if (!k5ExtVer && r != K5R_ETAT) { k5Repondre("Firmware sans commandes étendues (d'origine ?)."); return; }
  static const char *ST[] = {"OK", "paramètre refusé", "hors limites", "occupé", "différé (appliqué au tick suivant)"};
  if (r == K5R_FREQ) {
    int st = k5SetFreq(k5ReqA, k5ReqB, K5_FREQ_AFFICHAGE);
    if (st < 0) k5Repondre("Pas de réponse.");
    else k5Repondre("Fréquence : %s en %.1f ms.", ST[st], k5ExtRttUs / 1000.0f);
  } else if (r == K5R_TON) {                           // alarme « SAT » en morse sur le haut-parleur du poste (K5EXT2 ou plus)
    // symboles identiques qui se suivent dans une lettre (les trois points du S) : une seule commande
    // 0x060B (nombre, silence d'un point) ; le poste ne répond plus le temps du son : on attend
    const char *m = MORSE_SAT;
    for (int i = 0; m[i];) {
      if (m[i] == ' ') { i++; continue; }
      int n = 1; while (m[i + n] == m[i] && n < 5) n++;
      uint16_t d = morseDuree(m[i]);
      int st = k5Ton(MORSE_HZ, d, n, MORSE_U);
      if (st != K5X_DIFFERE && st != K5X_OK) { logf("SAT : alarme du poste refus\xC3\xA9" "e (statut %d).\n", st); break; }
      delay(n * d + (n - 1) * MORSE_U + 50 + morseApres(m, i + n - 1));
      i += n;
    }
  } else if (r == K5R_TOUCHES) {
    int st = k5Touches(k5ReqTxt, k5ReqLong);
    k5Repondre(st < 0 ? "Pas de réponse." : "Touches « %s » : %s.", k5ReqTxt, st >= 0 ? ST[st] : "");
  } else if (r == K5R_MESURE) {
    K5Etat e; uint32_t s = 0, mx = 0; int ok = 0;
    for (int i = 0; i < 20; i++) if (k5Etat(e)) { ok++; s += k5ExtRttUs; mx = max(mx, (uint32_t)k5ExtRttUs); }
    k5Repondre("%d/20 réponses : aller-retour moyen %.1f ms, maximum %.1f ms.", ok, ok ? s / 1000.0f / ok : 0.0f, mx / 1000.0f);
  } else if (r == K5R_ETAT) {
    K5Etat e;
    if (!k5ExtVer) k5Repondre("Firmware %s, sans commandes étendues.", k5Fw);
    else if (!k5Etat(e)) k5Repondre("Pas de réponse à l'état (0x0605).");
    else k5Repondre("RX %lu.%05lu  TX %lu.%05lu MHz  RSSI %d dBm  bruit %u  batterie %u,%02u V%s%s",
                    (unsigned long)(e.rx / 100000), (unsigned long)(e.rx % 100000), (unsigned long)(e.tx / 100000), (unsigned long)(e.tx % 100000),
                    e.rssi / 2 - 160, e.bruit, e.batCv / 100, e.batCv % 100, e.sqlOuvert ? "  squelch ouvert" : "",
                    e.doubleVeille ? "  DOUBLE VEILLE" : "");
  }
}

// échange en cours dans la tâche radio (spectre, FT8, gain, BLU…) : posé pendant tout k5RadioRalenti
static volatile bool k5Echange = false;
struct K5EchangeGarde { K5EchangeGarde() { k5Echange = true; } ~K5EchangeGarde() { k5Echange = false; } };
static bool k5LiaisonUtilisee() {                       // la boucle principale ne doit pas lire la liaison
  return k5Echange || k5DopActif || k5DopDemande || k5Req || k5SatApresSonde || k5ArmEtat == 1 || k5ArmEtat == 3;
}

// liste des satellites : un satellite par appel (l'orbite du satellite suivi est remise ensuite)
static void k5ListeCalculer() {
  static int r = 0;
  double t = k5Maintenant(); if (t < K5_HEURE_MIN) return;
  for (int essai = 0; essai < K5_NL; essai++, r = (r + 1) % K5_NL) {
    int i = r;
    bool premier = true;                               // même satellite plus haut (ISS) : recopié
    for (int j = 0; j < i; j++) if (K5_SATS[j].norad == K5_SATS[i].norad) { premier = false; break; }
    if (!premier || !k5LTleT[i]) continue;
    K5LPass &L = k5L[i];
    bool passe = !L.ok || t > L.los || t - L.tPass > 900;
    if (!passe && t - L.tEl < 20) continue;
    char nom[24]; strncpy(nom, K5_SATS[i].nom, sizeof(nom) - 1); nom[sizeof(nom) - 1] = 0;
    if (!k5OrbInit(nom, k5LTle[i][0], k5LTle[i][1], k5QthLat, k5QthLon, k5QthAlt)) { k5LTleT[i] = 0; continue; }
    double az, el, d; k5OrbPos(t, az, el, d);
    L.az = az; L.el = el; L.tEl = t;
    if (passe) {
      double aos, los, em;
      if (k5OrbPassage(t, aos, los, em)) { L.aos = (time_t)llround(aos); L.los = (time_t)llround(los); L.elMax = em; }
      else { L.aos = L.los = 0; L.elMax = 0; }
      L.ok = true; L.tPass = t;
    }
    for (int j = i + 1; j < K5_NL; j++) if (K5_SATS[j].norad == K5_SATS[i].norad) k5L[j] = L;
    if (k5SgpPret) k5OrbInit(k5Tle[0], k5Tle[1], k5Tle[2], k5QthLat, k5QthLon, k5QthAlt);   // orbite du suivi
    r = (r + 1) % K5_NL;
    return;
  }
}

// temps libre de la tâche radio (au moins toutes les 400 ms)
// ISS, mode automatique : pendant un passage suivi, si rien n'est entendu depuis 20 s sur la descente en
// cours, la tâche radio écoute brièvement les autres descentes de l'ISS (437.800 répéteur, 145.800 voix
// et SSTV, 145.825 APRS ; Doppler corrigé) et retient la plus forte qui porte un vrai signal (porteuse).
// Sur 145.800, un signal continu de plus de 40 s est une image SSTV. La page applique le mode trouvé.
static bool k5EnEmission();                            // Quansheng_ESP32.ino (txOn)
static void specPas();                                 // k5spectre.h
static volatile uint8_t k5GainVoulu = 0, k5AgcVoulu = 0;   // gain et AGC de réception choisis (touche « Gain » des pages de modes)
// FT8 (ft8.h) : poste en USB sur la fréquence FT8 (tâche radio)
static volatile uint8_t k5Ft8Dem = 0;                  // 1 régler le poste, 2 arrêt (le poste redémarre)
static volatile bool k5Ft8Actif = false;
static volatile uint32_t k5Ft8Freq = 0;
static volatile char k5Ft8Msg[96] = "";                // refus (affiché par la page FT8)
static volatile bool k5IssAuto = true;
static volatile int k5IssTrouve = -1;                  // ligne du tableau détectée (appliquée par la page)
static volatile bool k5IssRelance = false;             // mode automatique choisi : chercher tout de suite
static volatile uint32_t k5IssRechercheMs = 0;         // dernière recherche (affichage)
static int k5IssLigne(const char *nom) {
  for (int i = 0; i < K5_NSATS; i++) if (K5_SATS[i].norad == 25544 && !strcmp(K5_SATS[i].nom, nom)) return i;
  return -1;
}
static void k5IssAutoPas() {
  static uint32_t tSig = 0, tCont0 = 0, tDernier = 0, tScan = 0, fCour = 0;
  if (!k5IssAuto || !k5DopActif || k5Sat.norad != 25544 || !k5Pos.pret || k5Pos.el < 0 || k5UsbEnv || k5EnEmission()) { tScan = 0; return; }
  uint32_t now = millis();
  if (fCour != k5Sat.down) { fCour = k5Sat.down; tSig = now; tCont0 = 0; }
  if (k5IssRelance) { k5IssRelance = false; tSig = tScan = 0; }
  int cal = fCour < 30000000 ? -21 : -9;               // étalonnage du S-mètre (VHF / UHF)
  bool porteuse = k5RssiMs && now - k5RssiMs < 1500 && k5Bruit < K5_BRUIT_PORTEUSE && k5RssiDbm + cal > -125;
  if (porteuse) { if (!tCont0) tCont0 = now; tSig = tDernier = now; }
  else if (tCont0 && now - tDernier > 3000) tCont0 = 0;
  if (tCont0 && now - tCont0 > 40000 && fCour == 14580000 && strcmp(k5Sat.nom, "ISS SSTV")) {
    tCont0 = 0; k5IssTrouve = k5IssLigne("ISS SSTV"); logf("ISS auto : signal continu sur 145.800, SSTV.\n"); return;
  }
  if ((tSig && now - tSig < 20000) || (tScan && now - tScan < 20000)) return;
  tScan = now; k5IssRechercheMs = now;
  static const uint32_t F[3] = {43780000, 14580000, 14582500};
  static const char *const N[3] = {"ISS FM", "ISS phonie", "ISS APRS"};
  int best = -1, bestDbm = -999;
  for (int k = 0; k < 3; k++) {
    if (F[k] == fCour) continue;
    uint32_t rx = (uint32_t)llround(F[k] * (1.0 - k5Pos.vrKms / 299792.458));
    int st = k5SetFreq(rx, 0);
    if (st != K5X_OK && st != K5X_DIFFERE) break;
    delay(250);
    int c = F[k] < 30000000 ? -21 : -9, vu = 0, mx = -999;
    for (int m = 0; m < 3; m++) {
      k5RssiMs = 0;
      if (k5Rssi() && k5RssiMs && k5Bruit < K5_BRUIT_PORTEUSE) { vu++; mx = max(mx, k5RssiDbm + c); }
      delay(80);
    }
    if (vu >= 2 && mx > -125 && mx > bestDbm) { best = k; bestDbm = mx; }
  }
  k5RssiMs = 0; k5DopRx = 0;                           // retour sur la descente en cours au pas suivant
  if (best >= 0) {
    k5IssTrouve = k5IssLigne(N[best]);
    logf("ISS auto : signal sur %s (%d dBm).\n", N[best], bestDbm);
  }
}

static void k5RadioRalenti() {
  if (k5TleNouv) {                                      // nouvelle orbite : calcul seul, pas de liaison
    k5TleNouv = false;
    k5SgpPret = k5OrbInit(k5Tle[0], k5Tle[1], k5Tle[2], k5QthLat, k5QthLon, k5QthAlt);
    k5Pos = K5Pos();
    logf(k5SgpPret ? "Doppler : orbite de %s prête.\n" : "Doppler : TLE de %s refusé.\n", k5Sat.nom);
  }
  static uint32_t tCalc = 0;
  if (k5SgpPret && (millis() - tCalc >= (k5DopActif ? 450u : 2000u))) { tCalc = millis(); k5Calculer(); }
  static uint32_t tListe = 0;
  if (millis() - tListe >= (k5ListeVue ? 700u : 2500u)) { tListe = millis(); k5ListeCalculer(); }   // toujours : bip au lever
  if (!k5LiaisonLibre()) return;
  K5EchangeGarde garde;                                // le moniteur « hors échange » de la boucle ne lit pas la liaison
  if (k5DopDemande == 1) {                             // orbite pas encore lue : on l'attend (90 s au plus)
    if (k5SgpPret || millis() - k5DopDemandeT > 90000) { k5DopDemande = 0; k5DopDemarrer(); }
  } else if (k5DopDemande == 2) {
    k5DopDemande = 0;
    if (k5DopActif) {
      k5DopActif = false;
      logf("Doppler : arrêt, redémarrage du poste (il reprend ses réglages).\n");
      k5Redemarrer();
      k5UsbEnv = 0; k5GainEnv = 0; k5AgcEnv = 0;       // redémarré : le poste est revenu en mode normal, gain automatique
      k5DopRelire = true;
    }
  }
  if (k5Ft8Dem == 1) {                                 // FT8 : poste réglé (mémoire vive), puis USB (bloc suivant)
    k5Ft8Dem = 0;
    if (!k5Session()) { snprintf((char *)k5Ft8Msg, sizeof(k5Ft8Msg), "poste muet : %.70s", radioErr); return; }
    if (!k5ExtVer || !k5ExtA(0x060D)) { snprintf((char *)k5Ft8Msg, sizeof(k5Ft8Msg), "firmware %.20s : programmer OEFW-K5EXT10 (BLU)", k5Fw); return; }
    int st = k5SetFreq(k5Ft8Freq, k5Ft8Freq, K5_FREQ_AFFICHAGE);
    if (st != K5X_OK && st != K5X_DIFFERE) { snprintf((char *)k5Ft8Msg, sizeof(k5Ft8Msg), "fr\xC3\xA9quence refus\xC3\xA9" "e par le poste (statut %d)", st); return; }
    k5Ft8Actif = true;
    logf("FT8 : poste sur %lu.%05lu MHz.\n", (unsigned long)(k5Ft8Freq / 100000), (unsigned long)(k5Ft8Freq % 100000));
    return;
  } else if (k5Ft8Dem == 2) {                          // FT8 arrêté : le poste redémarre et reprend ses réglages
    k5Ft8Dem = 0; k5Ft8Actif = false;
    logf("FT8 : arr\xC3\xAAt, red\xC3\xA9marrage du poste (il reprend ses r\xC3\xA9glages).\n");
    k5Redemarrer();
    k5UsbEnv = 0; k5GainEnv = 0; k5AgcEnv = 0;
    k5DopRelire = true;
    return;
  }
  if (k5SatChange) {                                   // autre satellite : tons, puis fréquences renvoyées
    k5SatChange = false;
    if (k5DopActif) { k5DopTons(k5Sat.tonUp); k5DopRx = k5DopTx = 0; logf("Doppler : suivi de %s.\n", k5Sat.nom); }
    return;
  }
  if (k5ArmEtat == 1) { k5SetTone(K5_TON_TX, 1, 3); k5ArmEtat = 2; return; }   // 74,4 Hz (rang 3)
  if (k5ArmEtat == 3) { k5DopTons(k5Sat.tonUp); k5ArmEtat = 0; return; }
  {                                                    // BLU : le poste passe en réception USB (K5EXT3)
    int8_t v = ((k5DopActif && k5SatBlu()) || k5Ft8Actif) && k5ExtA(0x060D) ? 1 : 0;   // satellite BLU ou FT8
    static uint32_t tEchec = 0;
    if (v != k5UsbEnv && k5ExtVer && k5ExtA(0x060D) && (!tEchec || millis() - tEchec > 5000)) {
      int st = k5Modul(v);
      tEchec = (st == K5X_OK || st == K5X_DIFFERE) ? 0 : millis();
      if (st == K5X_OK || st == K5X_DIFFERE) { k5UsbEnv = v; k5DopRx = 0; logf(v ? "Doppler : poste en r\xC3\xA9" "ception BLU (USB).\n" : "Doppler : poste en FM.\n"); }
      else logf("Doppler : changement de mode refus\xC3\xA9 (statut %d).\n", st);
      return;
    }
  }
  {                                                    // gain de réception (K5EXT5) : envoyé dès qu'une session existe
    static uint32_t tEchecG = 0;
    if ((k5GainVoulu != k5GainEnv || k5AgcVoulu != k5AgcEnv) && k5SessionOk && k5ExtVer && k5ExtA(0x0611) && !k5EnEmission() && (!tEchecG || millis() - tEchecG > 5000)) {
      uint8_t g = k5GainVoulu, a = k5AgcVoulu;
      int st = k5GainEnvoyer(g, a);
      if (st == K5X_OK) { k5GainEnv = g; k5AgcEnv = a; tEchecG = 0; logf("Quansheng : gain %d (0 normal, 1 max, 2 -10 dB, 3 -20 dB), AGC %d (0 auto, 1 lent, 2 rapide, 3 arr\xC3\xAAt).\n", g, a); }
      else { tEchecG = millis(); logf("Quansheng : gain refus\xC3\xA9 (statut %d).\n", st); }
      return;
    }
  }
  int r = k5Req;
  if (r) { k5TraiterDemande(r); k5Req = K5R_AUCUNE; return; }
  specPas();                                           // analyseur de spectre (page Spectre, k5spectre.h)
  if (k5DopActif && k5ArmEtat == 0) { k5IssAutoPas(); k5DopCorriger(); }
}
