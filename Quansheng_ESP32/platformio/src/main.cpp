/*
  Quansheng_ESP32.ino  –  F4GSC  (anciennement BaofengRig_ESP32)
  Quansheng_ESP32 sur l'écran tactile 7" Waveshare ESP32-S3-Touch-LCD-7, pour Baofeng UV-5R / Retevis RT5R
  (câble K1). Reprend le programme PC BaofengRig v5.17, SANS la partie émission (PTT, 1750 Hz,
  audio, TOT) : réglage des deux lignes (VFO), V/U, INV, squelch, mémoires, sauvegardes.

  Câblage (inchangé) : bornier UART2  TXESP32 = GPIO43 -> 1 kΩ -> RXPoste (corps du jack 3,5 mm)
                                      RXESP32 = GPIO44 <- TXPoste (anneau du jack 2,5 mm)
                                      GND -> corps du jack 2,5 mm
                       commutateur UART sur UART2.

  Arduino IDE (support ESP32 4.0.0) :
    Carte « Waveshare ESP32-S3-Touch-LCD-7 », Flash Size 8MB, PSRAM Enabled,
    Partition Scheme « Custom » (le fichier partitions.csv du dossier est utilisé :
    deux zones de 3 Mo pour la mise à jour par Wi-Fi + 1,9 Mo pour les mémoires et sauvegardes).
    Le PREMIER chargement se fait par câble (nouvelle table de partitions), ensuite par Wi-Fi :
    Outils › Port › « quansheng-esp32 », mot de passe OTA ci-dessous.

  Page web : http://quansheng-esp32.local (ou l'adresse IP) : journal, export / import des mémoires
  (même fichier JSON que le programme PC), sauvegardes.
*/

#include <Arduino.h>
#include <Wire.h>
#include <Network.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <time.h>
#include <stdarg.h>
#include "ecran.h"
#include "tactile.h"
#include "radio.h"
#include "memoires.h"
#include "quansheng.h"
#include "k5outils.h"                 // Quansheng : EEPROM, firmware, suivi Doppler (partie poste)
#include "horloge.h"
#include "meteo.h"
#if __has_include(<soc/rtc_cntl_reg.h>)
#include <soc/rtc_cntl_reg.h>
#endif
#include "trace.h"
#include "trace_page.h"

#define VERSION "10.34"                 // micrologiciel
#define APP_TITRE "2026  V" VERSION        // affiché après « Quansheng », au centre de l'en-tête
static char gCall[12] = "F4GSC";               // indicatif (Outils), à droite de l'en-tête
static char gLoc[12]  = "IN96fe89mf";          // QRA locator (Outils) : position de la météo
#define APP_CALL gCall

// Console (journal, commandes) toujours sur la prise USB native : jamais sur GPIO43/44,
// qui sont reliés au poste (un texte envoyé là à 115200 bauds perturbe le poste).
#include "HWCDC.h"
#if ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
#define CONSOLE HWCDCSerial            // « USB CDC On Boot » activé
#elif ARDUINO_USB_MODE
static HWCDC consoleUsb;               // « USB CDC On Boot » désactivé : console USB quand même
#define CONSOLE consoleUsb
#else
#define CONSOLE Serial
#warning "Outils > USB Mode : choisir Hardware CDC and JTAG (sinon la console part vers le poste)"
#endif

// ---------------------------------------------------------------- à personnaliser
// identifiants Wi-Fi et mot de passe OTA : dans secrets.h (gardé chez soi, jamais partagé).
// Absent : modèle secrets_exemple.h (pas de Wi-Fi) ; le copier en secrets.h et le remplir.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "secrets.h absent : copier secrets_exemple.h en secrets.h et y mettre le réseau Wi-Fi"
#include "secrets_exemple.h"
#endif
#include "mbedtls/platform.h"              // mbedtls_platform_set_calloc_free (TLS en PSRAM)
#include "agenda.h"                    // après secrets.h (AGENDA_URL)
// agenda Google retiré de l'affichage (application simplifiée) : le script Google (AGENDA_URL) sert encore
// aux notifications par courriel et aux copies vers Google Drive. Mettre true pour le retrouver.
static const bool AGENDA_ACTIF = false;
#define rttySample ft8EtRttySample              // FT8 (ft8.h) : échantillons pris au passage, audio.h inchangé
#include "audio.h"
#undef rttySample
#include "aprs.h"                     // après audio.h (échantillons, GPIO11)
#include "igsta.h"                    // stations APRS reçues d'Internet (cartes) : après aprs.h
#include "memoires_page.h"              // page web /memoires (éditeur des canaux)
#include "icone192.h"                 // icône de la page mobile (écran d'accueil du téléphone)
// trajets des stations APRS (avant les prototypes ajoutés par l'IDE Arduino)
static const int TRK_N = 60, TRK_P = 120;              // 60 indicatifs, 120 positions chacun (les plus récentes)
struct AprsTrk { char nom[12]; uint16_t n; float la[TRK_P], lo[TRK_P]; uint32_t t[TRK_P]; };
// télémesure APRS des stations (fiche)
static const int TM_N = 16;
struct Telem {
  char nom[12]; uint32_t vu;                           // dernière trame de cette station (heure Unix)
  bool tOk; char seq[8]; float a[5]; bool aOk[5]; char bits[9]; uint32_t tT; bool b91;   // dernière télémesure
  char parm[13][12], unit[13][10]; float eq[5][3]; bool eqOk; char sens[9], projet[28];  // définitions
  char com[120]; uint32_t tCom;                        // dernier commentaire (texte libre du ballon…)
  bool cv; int cap; float kmh;                         // cap et vitesse de la dernière position
  int32_t alt0, alt1; uint32_t t0, t1;                 // deux dernières altitudes (vitesse verticale)
  bool profil;                                         // définitions d'un profil connu (pas envoyées par la station)
};
static volatile int depCapCible = 0;                   // copie d'écran : page à copier (P_DEPS ou P_CARTE)
static void courbeNote(const char *nom);
static void notifVerifie(const AprsSta &st);
static bool notifAEnvoyer();
static void notifNouvelIndicatif(const char *nom);
static void notifCharge();
static void courbeSauve();
static bool courbeASauver();
static void courbeEfface();
static void courbeCharge();
static void driveAuto();                               // envoi automatique des images APRS vers Google Drive
static void driveCharge();
static int k5BatK = 10000;                             // étalonnage de la batterie du poste (×10000) : mesurée / calculée
static int k5BatBrutCv = -1;                           // tension calculée avant étalonnage (10 mV)
static int vRefMv = 3300;                              // 3,3 V de la carte mesuré au voltmètre (mV) : corrige les tensions affichées
static uint32_t toucheMs = 0;                          // dernier appui sur l'écran (envoi automatique : ne pas déranger)
static bool k5ScanOn = false;                          // Quansheng : scan lancé par la carte (appui long sur ✱), arrêté par EXIT
static int k5ScanAttente = 0;                          // 1 : lancement, 2 : arrêt demandé, réponse du poste attendue
static uint32_t k5ScanSeq = 0; static String k5ScanMsg; static uint32_t k5ScanMsgSeq = 0;
static void k5ScanSuivre();

// Déclarations anticipées (nécessaires hors IDE Arduino)
static int sMetreSegs(int dbm);
static int k5Cal();
static int sMetreMaj();
static bool sMetreFrais();
static uint16_t depCouleur(int i);
static void drawDepListePage();
static void drawCourbePage();
static void drawDepsPage();
static void drawMeteoPage();
static void drawGraphePage();
static void sstvIncruste();
static char depCapErr[80] = "";                       // raison d'une copie impossible (page web)
static void captureEcranLibre();
static void captureFinie();
#include "sstv.h"                     // après aprs.h (filtres)
#include "rtty.h"                     // après sstv.h (modulateur SsMod)
#include "carte.h"
#include "carte_img.h"                // cartes en image (outils/carte_gen.py)
#include <miniz.h>                     // tinfl : décompression deflate de la ROM de l'ESP32
static const char *HOSTNAME  = "quansheng-esp32";   // nom réseau (mDNS, mise à jour par Wi-Fi)

static const int PIN_RADIO_RX = 44, PIN_RADIO_TX = 43;   // bornier UART2 : RXESP32 (<- TXPoste), TXESP32 (-> RXPoste)
static const int PIN_SDA = 8, PIN_SCL = 9;

WebServer web(80);
Preferences prefs;

// ---------------------------------------------------------------- types (avant toute fonction)
enum JobType { J_NONE, J_READ, J_WRITE, J_READCH, J_WRITECH, J_TEST, J_SPLIT, J_WRCHAN,
               J_K5_SAUVER, J_K5_RESTAURER, J_K5_FLASHER };   // Quansheng : atelier (k5outils.h)
enum After { AF_NONE, AF_INV_ON, AF_INV_OFF, AF_MEM, AF_CHANS };   // AF_CHANS : puis lecture des mémoires (Connexion)
enum Page { P_VFO, P_MEM, P_INFO, P_OUTILS, P_APRS, P_SSTV, P_AUDIO, P_CARTE, P_REGL, P_RTTY, P_METEO, P_GRAPHE, P_DEPS, P_DEPLIST, P_SAT, P_DEPCOURBE, P_FICHE, P_PROP, P_SPEC, P_FT8, P_NB };
enum DlgAction { DA_OK, DA_DEL_MEM, DA_READCH, DA_WRITECH, DA_IMPORT };
struct Hit { int16_t x, y, w, h; int id; bool repeat; };
// SPLIT : émission et réception sur deux fréquences quelconques, par le canal 127 du poste
// (mis en mode canal) ; son contenu et l'état du poste sont gardés pour être remis à la fin.
struct SplitSaved { bool ok = false; uint8_t workmode = 0, dab = 0, mrcha = 0; uint8_t ch[16], nm[16]; };
struct JobIn { JobType type = J_NONE; Vfo act, oth; bool othOk = false; int sql = -1; int mic = -1; int tot = -1;   // tot : index du menu 9 (s / 15 - 1), -1 : inchangé
               int splitMode = 0; Mem splitMem; SplitSaved saved; };

// TOT du poste (menu 9) : porté à SSTV_TOT_S en mode SSTV (une image Scottie DX dure 269 s),
// remis à sa valeur d'avant à la fin du mode ; écrit avec le prochain envoi du réglage
static const int SSTV_TOT_S = 300;
static int totDemande = -1;                            // TOT à écrire (s), -1 : rien
static int sstvTotAvant = -1;                          // TOT du poste avant le mode SSTV (s)
static bool sstvTxApres = false;                       // émission SSTV à lancer après l'écriture du TOT
static uint32_t sstvTxAutoAt = 0;
static int sstvBalMin = 0;                             // balise SSTV : intervalle (min), 0 : arrêtée
static uint32_t sstvBalT = 0;                          // dernière émission de la balise
static char gWifiSsid[33] = "", gWifiPass[64] = "";  // Wi-Fi choisi dans Réglage (vide : secrets.h)
static const char *wifiSsid() { return gWifiSsid[0] ? gWifiSsid : WIFI_SSID; }
static const char *wifiPass() { return gWifiSsid[0] ? gWifiPass : WIFI_PASS; }   // réseau choisi : son mot de passe (même vide)
static void wifiRelance() { WiFi.disconnect(); delay(100); WiFi.begin(wifiSsid(), wifiPass()); }
static bool carteDetail = false;                       // carte APRS : grandes villes seules / toutes les communes
void drawHeaderOnly();
static void aprsModeBascule(bool envoi = true);       // modes APRS et SSTV : l'un sort de l'autre
static void sstvModeBascule(bool envoi = true);
static void rttyModeBascule(bool envoi = true);
static void drawSatPage();                            // mode SAT (k5sat.h) : réception satellite, effet Doppler
static bool satActif();
static void satQuitter();
static bool satBouton(int id);
static bool satRefuse();
static bool ft8Refuse();                              // ft8.h : FT8 arrêté d'abord (le poste redémarre)
static int radioTotS = 0;                             // temporisation d'émission du poste (menu 9), 0 : inconnue
static char netDiag[96] = "";
static char netDhcp[96] = "";                        // serveur DHCP et passerelle réellement joints (page Infos)                         // dernier diagnostic Internet (page Infos)

// ---------------------------------------------------------------- journal
String journal;
String consoleOut;                                     // texte à recopier sur la console USB
// passerelle USB <-> poste : la carte sert de câble de programmation (CHIRP, flasheur web…)
static bool passerelle = false;
static int sMetreS9 = -83;                                 // référence du S-mètre : S9 en dBm (-93 IARU V/UHF, -83, -73 HF)
// alternat (PTT) : GPIO13 (contact DAT0/MISO, broche 7 du lecteur microSD ; GPIO12 abîmée) -> R9 -> NPN qui met la ligne RXPoste/PTT à la masse
static const int PIN_PTT = 13;
static const uint32_t TOT_MS = 60000;      // durée maximale d'émission
static bool txOn = false;
static bool k5EnEmission() { return txOn; }
static bool specTacheActive();                       // k5spectre.h
static uint32_t txT0 = 0;
static const int MSG_Y = 452, MSG_H = 28;  // barre de messages en bas de l'écran
static uint32_t passPcRadio = 0, passRadioPc = 0;
SemaphoreHandle_t logMutex = nullptr;

void logf(const char *fmt, ...) {
  char buf[256];
  va_list ap; va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (logMutex) xSemaphoreTake(logMutex, portMAX_DELAY);
  consoleOut += buf;                                   // écrit sur l'USB par loop() (jamais bloquant ici)
  if (consoleOut.length() > 8000) consoleOut.remove(0, consoleOut.length() - 6000);
  journal += buf;
  if (journal.length() > 16000) journal.remove(0, journal.length() - 12000);
  if (logMutex) xSemaphoreGive(logMutex);
}

void hexdump(const char *label, const uint8_t *b, size_t n) {
  char line[128];
  int k = snprintf(line, sizeof(line), "%s", label);
  for (size_t i = 0; i < n && k < 120; i++) k += snprintf(line + k, sizeof(line) - k, "%02X ", b[i]);
  logf("%s\n", line);
}

// ---------------------------------------------------------------- CH422G
// EXIO1 = TP_RST, EXIO2 = rétroéclairage, EXIO3 = LCD_RST, EXIO4 = SD_CS, EXIO5 = USB(0)/CAN(1)
static uint8_t exio = 0x1E;
void ch422Write() {
  Wire.beginTransmission(0x24); Wire.write(0x01); Wire.endTransmission();
  Wire.beginTransmission(0x38); Wire.write(exio); Wire.endTransmission();
}
void exioSet(uint8_t mask, bool on) { if (on) exio |= mask; else exio &= ~mask; ch422Write(); }

// ---------------------------------------------------------------- état du programme
static Vfo form;                 // ligne active, en cours de réglage
static Vfo bandMem[2];           // dernier réglage connu de chaque bande (0 = VHF / ligne A, 1 = UHF / ligne B)
static bool haveBand[2] = {false, false};
static int sqlUI = -1;           // squelch de la radio (0-9), -1 = inconnu
static int micK5 = -1;           // gain du micro du Quansheng (menu MIC, 0-4, EEPROM 0x0E77), -1 = inconnu
static bool dirty = false;       // réglage modifié, pas encore envoyé
// envoi automatique : chaque modification part au poste 1,2 s après la dernière touche
// (les modifications faites pendant un transfert partent ensemble au transfert suivant)
static uint32_t formVer = 0, sentVer = 0, autoAt = 0;
static const uint32_t AUTO_DELAI = 700;       // envoi au poste après la dernière modification (regroupe les appuis rapprochés)
static int autoRetry = 0;
static void changed() { autoRetry = 0; dirty = true; formVer++; autoAt = millis() + AUTO_DELAI; if (!autoAt) autoAt = 1; }
static bool radioRead = false;   // au moins une lecture réussie
static uint8_t lastSets[SET_AREA];
static bool haveSets = false;
static int selDigit = -1;        // chiffre choisi (index dans « 145.775.00 »), -1 = pas
static const int NB_STEPS = 10;
static const uint32_t STEPS[NB_STEPS] = {250, 500, 625, 1000, 1250, 2000, 2500, 5000, 10000, 100000};   // en 10 Hz
static const char *STEP_LBL[NB_STEPS] = {"2,5 k", "5 k", "6,25 k", "10 k", "12,5 k", "20 k", "25 k", "50 k", "100 k", "1 M"};
static int stepIdx = 4;                 // 12,5 k
static bool invOn = false;
static bool splitOn = false;                // SPLIT actif dans le poste
static uint32_t splitTx = 0;                // fréquence d'émission du SPLIT (10 Hz)
static SplitSaved splitSaved, outSaved;
static int padTarget = 0;                   // pavé : 0 = fréquence de réception, 1 = émission (SPLIT)
static Vfo invSaved;
static Page page = P_VFO;
static int memSel = -1, memTop = 0;          // memTop : première ligne affichée de la liste

// message d'état (en-tête)
static String status = "DÉMARRAGE...";
static uint16_t statusCol = C_GRIS;
void setStatus(const String &s, uint16_t c = C_GRIS);

// dialogue et pavé numérique
static bool dlgOpen = false, dlgConfirm = false;
static String dlgTitle, dlgMsg;
static DlgAction dlgAction = DA_OK;
static bool padOpen = false;
static String padTxt;
static Mem *importBuf = memsPsram();
static uint32_t memWebSeq = 0; static int memWebRes = 0; static String memWebMsg;   // page /memoires : dernière lecture / écriture des canaux (2 réussie, 3 échec)

// tâche radio
static JobIn jobIn;
static volatile JobType jobRunning = J_NONE;
static volatile bool jobDone = false, jobOk = false;
static After afterJob = AF_NONE;
static String afterMsg;
// commande envoyée au poste : rappelée dans le message d'état et la barre de progression
static String nextCmd, jobCmd;
static bool connAttente = false;                     // démarrage : en attente du premier échange avec le poste
static Vfo sentForm;                    // dernier réglage reçu par le poste (pour décrire l'envoi)
static int sentSql = -1;
static bool haveSent = false;
static TaskHandle_t radioTask = nullptr;
static uint8_t outFull[READ_SIZE], outSets[SET_AREA];
static uint8_t chBuf[AREA], nmBuf[AREA], chNew[AREA], nmNew[AREA];
static Mem *jobMems = memsPsram();
// canaux modifiés à l'écran : écrits automatiquement dans le poste (seulement eux)
static bool chDirty[NB_CH], jobChDirty[NB_CH];
static uint32_t chAutoAt = 0;
static int chRetry = 0;
static void markCh(int c) { if (c >= 0 && c < NB_CH) { chDirty[c] = true; chAutoAt = millis() + 1500; chRetry = 0; } }
static Session sess;

// écran
static Hit hits[160];                                    // zones de toucher de la page (dernière ajoutée : prioritaire)
static int nHits = 0;
static bool needDraw = true;
static int digitX0[10], digitX1[10];   // position des chiffres de la ligne active

// ---------------------------------------------------------------- sauvegardes (LittleFS)
static bool fsOk = false;

void stamp(char *out) {
  struct tm t;
  if (getLocalTime(&t, 0)) strftime(out, 20, "%Y%m%d_%H%M%S", &t);
  else sprintf(out, "boot%08lu", (unsigned long)millis());
}

void pruneBackups() {
  for (int pass = 0; pass < 5; pass++) {
    File d = LittleFS.open("/sauvegardes");
    if (!d) return;
    int n = 0; String oldest;
    for (File f = d.openNextFile(); f; f = d.openNextFile()) {
      String nm = f.name(); n++;
      if (!oldest.length() || nm < oldest) oldest = nm;
    }
    d.close();
    if (n <= 40) return;
    LittleFS.remove("/sauvegardes/" + oldest);
  }
}

// Aucune écriture en mémoire flash pendant un échange avec le poste : pendant qu'elle écrit,
// la flash bloque les deux cœurs du processeur (jusqu'à quelques centaines de ms) et le poste,
// qui attend la commande suivante, abandonne la session (« en-tête introuvable à 0x0E00 »).
// Les sauvegardes sont donc gardées en mémoire et écrites une fois l'échange terminé.
struct BackupPending { char path[64]; uint8_t *data; size_t len; };
static BackupPending pendingBk[6];
static volatile int nPendingBk = 0;

void backup(const char *prefix, const uint8_t *d, size_t n) {
  if (!fsOk || nPendingBk >= 6) return;
  char ts[24];
  stamp(ts);
  BackupPending &b = pendingBk[nPendingBk];
  snprintf(b.path, sizeof(b.path), "/sauvegardes/%s_%s.bin", ts, prefix);
  b.data = (uint8_t *)heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
  if (!b.data) return;
  memcpy(b.data, d, n);
  b.len = n;
  nPendingBk = nPendingBk + 1;
  logf("Sauvegarde préparée : %s\n", b.path + 13);
}

static void flushBackups() {                           // appelé par loop() quand le poste est libre
  for (int i = 0; i < nPendingBk; i++) {
    File f = LittleFS.open(pendingBk[i].path, "w", true);
    if (f) { f.write(pendingBk[i].data, pendingBk[i].len); f.close(); }
    else logf("Sauvegarde impossible : %s\n", pendingBk[i].path);
    free(pendingBk[i].data);
  }
  if (nPendingBk) { nPendingBk = 0; pruneBackups(); }
}

// ---------------------------------------------------------------- travaux radio (tâche dédiée)
static bool doRead() {
  phase("CONNEXION", 0, 30);
  if (!sess.open()) return false;
  phase("LECTURE", 30, 60);
  if (!sess.readArea(BLOCK_BASE, READ_SIZE, outFull, true)) return false;
  phase("LECTURE", 60, 100);
  if (!sess.readArea(SETTINGS_BASE, SET_AREA, outSets, true)) return false;
  hexdump("VFO A (0x0F08) : ", outFull + VFO_A_OFS, VFO_SIZE);
  hexdump("VFO B (0x0F28) : ", outFull + VFO_B_OFS, VFO_SIZE);
  return true;
}

static bool doWrite() {
  const Vfo &act = jobIn.act;
  phase("CONNEXION", 0, 15);
  if (!sess.open()) return false;
  uint8_t full[READ_SIZE], nw[READ_SIZE];
  phase("LECTURE", 15, 30);
  if (!sess.readArea(BLOCK_BASE, READ_SIZE, full, true)) return false;
  Vfo va = decodeVfo(full + VFO_A_OFS), vb = decodeVfo(full + VFO_B_OFS);
  if (!va.ok) return fail("le VFO A lu dans la radio n'a pas le format attendu : écriture annulée par sécurité");
  backup("vfoa", full, READ_SIZE);
  memcpy(nw, full, READ_SIZE);
  bool uhf = isUhf(act.f);
  int actOfs = uhf ? VFO_B_OFS : VFO_A_OFS, othOfs = uhf ? VFO_A_OFS : VFO_B_OFS;
  const uint8_t *baseAct = !uhf ? va.raw : (vb.ok ? vb.raw : va.raw);
  buildVfo(baseAct, act, nw + actOfs);
  if (jobIn.othOk && isUhf(jobIn.oth.f) != uhf) {
    const uint8_t *baseOth = uhf ? va.raw : (vb.ok ? vb.raw : va.raw);
    buildVfo(baseOth, jobIn.oth, nw + othOfs);
  }
  sess.writeChanges(BLOCK_BASE, full, nw, VFO_REGION);
  uint8_t sets[SET_AREA], ns[SET_AREA];
  phase("LECTURE", 30, 50);
  if (!sess.readArea(SETTINGS_BASE, SET_AREA, sets, true)) return false;
  memcpy(outSets, sets, SET_AREA);
  if (sets[WORKMODE_OFS] <= 1 && sets[SQL_OFS] <= 9) {
    memcpy(ns, sets, SET_AREA);
    ns[WORKMODE_OFS] = 0;                                            // mode fréquence (VFO)
    ns[DISPLAYAB_OFS] = (ns[DISPLAYAB_OFS] & 0x7F) | (uhf ? 0x80 : 0); // curseur sur la ligne de la bande
    if (jobIn.sql >= 0) ns[SQL_OFS] = jobIn.sql;
    if (jobIn.tot >= 0 && jobIn.tot < 40) ns[SQL_OFS + 9] = jobIn.tot;   // temporisation d'émission (menu 9)
    if (ns[SQL_OFS + 14] == 1 || ns[SQL_OFS + 14] == 2) ns[SQL_OFS + 14] = 0;   // annonces vocales (menu VOICE) coupées
    if (memcmp(ns, sets, SET_AREA)) {
      backup("reglages", sets, SET_AREA);
      sess.writeChanges(SETTINGS_BASE, sets, ns, SET_AREA);
      if (ns[WORKMODE_OFS] != sets[WORKMODE_OFS]) logf("Radio repassée en mode fréquence (VFO).\n");
      if (ns[DISPLAYAB_OFS] != sets[DISPLAYAB_OFS]) logf("Curseur de la radio sur la ligne %c.\n", uhf ? 'B' : 'A');
      if (ns[SQL_OFS] != sets[SQL_OFS]) logf("Squelch de la radio : SQL %d -> SQL %d\n", sets[SQL_OFS], ns[SQL_OFS]);
      if (ns[SQL_OFS + 14] != sets[SQL_OFS + 14]) logf("Annonces vocales de la radio (menu VOICE) : coupées.\n");
      if (ns[SQL_OFS + 9] != sets[SQL_OFS + 9]) logf("TOT de la radio (menu 9) : %d s -> %d s\n", (sets[SQL_OFS + 9] + 1) * 15, (ns[SQL_OFS + 9] + 1) * 15);
    }
    memcpy(outSets, ns, SET_AREA);
  } else if (jobIn.sql >= 0) {
    logf("Zone des réglages inattendue : squelch non modifié par sécurité.\n");
  }
  memcpy(outFull, nw, READ_SIZE);
  logf("Envoi puis vérification (environ 15 s)…\n");
  if (!sess.commit()) return false;
  logf("VFO %c réglé sur %lu.%05lu MHz (la radio a redémarré).\n", uhf ? 'B' : 'A',
       (unsigned long)(act.f / 100000), (unsigned long)(act.f % 100000));
  return true;
}

static const uint16_t XB_CH = 127, XB_CH_BLOCK = 0x07C0, XB_NAME_BLOCK = 0x17C0, XB_IN = 0x30;

static bool doSplit() {
  phase("CONNEXION", 0, 15);
  if (!sess.open()) return false;
  uint8_t sets[SET_AREA], chb[READ_SIZE], nmb[READ_SIZE], ns[SET_AREA], nch[READ_SIZE], nnm[READ_SIZE];
  phase("LECTURE", 15, 50);
  if (!sess.readArea(SETTINGS_BASE, SET_AREA, sets, true)) return false;
  if (!sess.readBlock(XB_CH_BLOCK, chb) || !sess.readBlock(XB_NAME_BLOCK, nmb)) return false;
  if (sets[WORKMODE_OFS] > 1 || sets[SQL_OFS] > 9) return fail("zone des réglages inattendue : SPLIT annulé par sécurité");
  memcpy(ns, sets, SET_AREA); memcpy(nch, chb, READ_SIZE); memcpy(nnm, nmb, READ_SIZE);
  outSaved = jobIn.saved;
  if (jobIn.splitMode == 1) {
    if (!outSaved.ok) {                                 // première activation : état à remettre ensuite
      outSaved.ok = true;
      outSaved.workmode = sets[WORKMODE_OFS];
      outSaved.dab = sets[DISPLAYAB_OFS] & 0x80;
      outSaved.mrcha = sets[MRCHA_OFS] & 0x7F;
      memcpy(outSaved.ch, chb + XB_IN, 16);
      memcpy(outSaved.nm, nmb + XB_IN, 16);
      static uint8_t bk[SET_AREA + 2 * READ_SIZE];
      memcpy(bk, sets, SET_AREA); memcpy(bk + SET_AREA, chb, READ_SIZE); memcpy(bk + SET_AREA + READ_SIZE, nmb, READ_SIZE);
      backup("split", bk, sizeof(bk));
    }
    encodeChannel(jobIn.splitMem, chb + XB_IN, nch + XB_IN);
    encodeName("SPLIT", nmb + XB_IN, nnm + XB_IN);
    ns[WORKMODE_OFS] = 1;                                         // mode canal
    ns[DISPLAYAB_OFS] &= 0x7F;                                    // ligne A
    ns[MRCHA_OFS] = (ns[MRCHA_OFS] & 0x80) | XB_CH;               // canal 127
  } else {                                              // fin du SPLIT : état d'avant
    if (outSaved.ok) {
      ns[WORKMODE_OFS] = outSaved.workmode;
      ns[DISPLAYAB_OFS] = (ns[DISPLAYAB_OFS] & 0x7F) | outSaved.dab;
      ns[MRCHA_OFS] = (ns[MRCHA_OFS] & 0x80) | outSaved.mrcha;
      memcpy(nch + XB_IN, outSaved.ch, 16);
      memcpy(nnm + XB_IN, outSaved.nm, 16);
    } else ns[WORKMODE_OFS] = 0;
    outSaved = SplitSaved();
  }
  if (jobIn.sql >= 0) ns[SQL_OFS] = jobIn.sql;
  if (sets[SQL_OFS] <= 9 && (ns[SQL_OFS + 14] == 1 || ns[SQL_OFS + 14] == 2)) ns[SQL_OFS + 14] = 0;   // annonces vocales coupées
  sess.writeChanges(XB_CH_BLOCK, chb, nch, READ_SIZE);
  sess.writeChanges(XB_NAME_BLOCK, nmb, nnm, READ_SIZE);
  sess.writeChanges(SETTINGS_BASE, sets, ns, SET_AREA);
  memcpy(outSets, ns, SET_AREA);
  if (!sess.commit()) return false;
  if (jobIn.splitMode == 1)
    logf("SPLIT : RX %lu.%05lu / TX %lu.%05lu MHz (canal %d).\n", (unsigned long)(jobIn.splitMem.rx / 100000), (unsigned long)(jobIn.splitMem.rx % 100000),
         (unsigned long)(jobIn.splitMem.tx / 100000), (unsigned long)(jobIn.splitMem.tx % 100000), XB_CH);
  else logf("SPLIT désactivé : poste remis dans son état d'avant.\n");
  return true;
}

static bool readChannels(const char *label) {
  logf("%s : lecture des canaux et des noms…\n", label);
  int top = jobIn.type == J_READCH ? 100 : 50;
  phase("LECTURE DES CANAUX", 5, 5 + (top - 5) / 2);
  if (!sess.readArea(CH_BASE, AREA, chBuf, true)) return false;
  phase("LECTURE DES NOMS", 5 + (top - 5) / 2, top);
  return sess.readArea(NAME_BASE, AREA, nmBuf, true);
}

static bool doReadCh() {
  phase("CONNEXION", 0, 5);
  if (!sess.open()) return false;
  if (!readChannels("Lecture")) return false;
  int n = 0;
  for (int i = 0; i < NB_CH; i++) jobMems[i] = Mem();
  for (int i = 0; i < BF_NB_CH; i++) if (decodeChannel(chBuf + 16 * i, nmBuf + 16 * i, jobMems[i])) n++;
  logf("%d canal(aux) lu(s) dans la radio.\n", n);
  return true;
}

static bool doWriteCh() {
  phase("CONNEXION", 0, 5);
  if (!sess.open()) return false;
  if (!readChannels("Préparation")) return false;
  static uint8_t both[2 * AREA];
  memcpy(both, chBuf, AREA); memcpy(both + AREA, nmBuf, AREA);
  backup("memoires", both, 2 * AREA);
  memset(chNew, 0xFF, AREA); memset(nmNew, 0xFF, AREA);
  int n = 0;
  for (int i = 0; i < BF_NB_CH; i++) {
    if (!jobMems[i].used) continue;
    encodeChannel(jobMems[i], chBuf + 16 * i, chNew + 16 * i);
    encodeName(jobMems[i].nom, nmBuf + 16 * i, nmNew + 16 * i);
    n++;
  }
  int a = sess.writeChanges(CH_BASE, chBuf, chNew, AREA);
  int b = sess.writeChanges(NAME_BASE, nmBuf, nmNew, AREA);
  logf("%d mémoire(s), %d bloc(s) à écrire.\n", n, a + b);
  if (!sess.commit()) return false;
  logf("OK : %d mémoire(s) dans la radio.\n", n);
  return true;
}

// écriture des seuls canaux modifiés (blocs de 4 canaux + leurs noms)
static bool doWrChan() {
  phase("CONNEXION", 0, 5);
  if (!sess.open()) return false;
  static uint8_t ob[READ_SIZE], nb[READ_SIZE];
  int nblk = 0, done = 0, todo = 0, nch = 0;
  for (int b = 0; b < BF_NB_CH / 4; b++) for (int k = 0; k < 4; k++) if (jobChDirty[b * 4 + k]) { todo++; break; }
  phase("LECTURE DES CANAUX", 5, 50);
  for (int b = 0; b < BF_NB_CH / 4; b++) {
    bool any = false;
    for (int k = 0; k < 4; k++) any |= jobChDirty[b * 4 + k];
    if (!any) continue;
    for (int area = 0; area < 2; area++) {
      uint16_t base = (area ? NAME_BASE : CH_BASE) + b * READ_SIZE;
      if (!sess.readBlock(base, ob)) return false;
      memcpy(nb, ob, READ_SIZE);
      for (int k = 0; k < 4; k++) {
        int c = b * 4 + k;
        if (!jobChDirty[c]) continue;
        if (!area) nch++;
        if (!jobMems[c].used) memset(nb + 16 * k, 0xFF, 16);
        else if (!area) encodeChannel(jobMems[c], ob + 16 * k, nb + 16 * k);
        else encodeName(jobMems[c].nom, ob + 16 * k, nb + 16 * k);
      }
      nblk += sess.writeChanges(base, ob, nb, READ_SIZE);
    }
    phaseFrac((float)++done / todo);
  }
  logf("Canaux modifiés : %d canal(aux), %d bloc(s) à écrire.\n", nch, nblk);
  phase("ÉCRITURE DES CANAUX", 50, 100);
  if (!sess.commit()) return false;
  logf("OK : canal(aux) écrit(s) dans le poste.\n");
  return true;
}

// test du seuil d'alternat : envoie N fois un octet au poste (au repos), avec un écart donné
static uint8_t testByte = 0x00;
static int testCount = 5, testGapMs = 500;
static bool doTest() {
  phase("TEST ALTERNAT", 0, 100);
  logf("Test : %d x 0x%02X, un toutes les %d ms. Le poste passe-t-il en émission ?\n", testCount, testByte, testGapMs);
  int lowBits = 1;                                     // bit de départ
  for (int b = 0; b < 8; b++) if (!(testByte & (1 << b))) lowBits++; else break;
  logf("  (ligne basse au plus %d bits d'affilée = %d µs par octet)\n", lowBits, lowBits * 104);
  for (int i = 0; i < testCount; i++) {
    traceByte(0, testByte); Radio.write(testByte); Radio.flush();
    logf("[%lu ms] octet %d/%d envoyé\n", (unsigned long)millis(), i + 1, testCount);
    phaseFrac((float)(i + 1) / testCount);
    vTaskDelay(pdMS_TO_TICKS(testGapMs));
  }
  rxDrain();
  return true;
}

// ---------------------------------------------------------------- travaux radio : Quansheng UV-K5(8)
// Pas de mode clonage : bonjour, lectures et écritures de la mémoire, puis redémarrage du poste
// pour qu'il prenne les nouvelles valeurs. Ligne A = VFO A (VHF), ligne B = VFO B (UHF), comme
// pour le Baofeng ; chaque VFO a un enregistrement par bande (k5VfoAddr).
static uint8_t outK5Set[32];          // 0x0E70 (16), 0x0E80 (8), 0x0EA8 (8)
static Vfo outVa, outVb;
static uint8_t k5ChB[K5_NB * 16], k5NmB[K5_NB * 16], k5AtB[K5_NB];

static bool k5ReadSets(uint8_t *s) {
  return k5Read(K5_SET, s, 16) && k5Read(K5_SCR, s + 16, 8) && k5Read(K5_SET2, s + 24, 8);
}
static bool k5SetsOk(const uint8_t *s) {
  return s[1] <= 9 && s[18] >= 200 && s[18] <= 206 && s[21] >= 200 && s[21] <= 206 && s[27] <= 1;
}
static void k5Restart() {
  phase("REDÉMARRAGE DU POSTE", 85, 100);
  k5Reboot();
  quiet(2500, true);
}

// batterie du Quansheng (0x0529 -> 0x052A) : le firmware d'origine renvoie la valeur brute du convertisseur
// (ex. 0x07D8 = 2008), pas des centièmes de volt. Tension = brute × 760 / étalonnage n° 3 du poste
// (EEPROM 0x1F40, 6 mots), comme l'affichage du poste ; une valeur déjà en 10 mV (400 à 1000) est gardée.
static uint16_t k5BatCal3 = 0; static bool k5BatCalLu = false;
static int k5BatI = -1;                                // courant de charge (valeur brute du poste, 0 : pas en charge)
static bool k5BatterieLire() {
  uint8_t p[4] = {0x29, 0x05, 0x00, 0x00};
  k5Send(p, 4);
  int n = k5Recv(200);
  if (n < 6 || k5Rx[0] != 0x2A || k5Rx[1] != 0x05) return false;
  int v = k5Rx[4] | (k5Rx[5] << 8);
  if (n >= 8) k5BatI = k5Rx[6] | (k5Rx[7] << 8);
  if (v > 1000) {
    if (!k5BatCalLu) {
      k5BatCalLu = true; uint8_t c[12];
      if (k5Read(0x1F40, c, 12)) { k5BatCal3 = c[6] | (c[7] << 8); logf("Quansheng : \xC3\xA9talonnage de la batterie %u (brute %d).\n", k5BatCal3, v); }
    }
    if (k5BatCal3 < 500 || k5BatCal3 > 4000) return false;   // étalonnage illisible : tension inconnue
    v = (int)((long)v * 760 / k5BatCal3);
  }
  if (v < 400 || v > 1000) return false;
  k5BatBrutCv = v;
  v = (int)(((long)v * k5BatK + 5000) / 10000);         // étalonnage saisi dans Réglages › Poste
  if (k5BatCv < 0) logf("Quansheng : batterie %d,%02d V\n", v / 100, v % 100);
  k5BatCv = v; k5BatNouv = true;
  return true;
}

static bool qDoRead() {
  phase("CONNEXION", 0, 20);
  if (!k5Session()) return false;
  k5BatterieLire();                                    // état de la batterie (page Infos)
  phase("LECTURE", 20, 100);
  uint8_t *s = outK5Set;
  if (!k5ReadSets(s)) return false;
  phaseFrac(0.6f);
  int ba = (s[18] >= 200 && s[18] <= 206) ? s[18] - 200 : 2, bb = (s[21] >= 200 && s[21] <= 206) ? s[21] - 200 : 5;
  uint8_t ra[16], rb[16];
  if (!k5Read(k5VfoAddr(0, ba), ra, 16) || !k5Read(k5VfoAddr(1, bb), rb, 16)) return false;
  outVa = k5DecodeVfo(ra); outVb = k5DecodeVfo(rb);
  hexdump("VFO A : ", ra, 16);
  hexdump("VFO B : ", rb, 16);
  return true;
}

// enregistrements de VFO identiques hors fréquence, décalage et sens du décalage (octets 0-7, 11 bas)
static bool k5SeulementFrequence(const uint8_t *a, const uint8_t *b) {
  return !memcmp(a + 8, b + 8, 3) && (a[11] & 0xF0) == (b[11] & 0xF0) && !memcmp(a + 12, b + 12, 4);
}

// réglage d'une ligne (+ l'autre ligne si connue) ; txExact : fréquence d'émission du SPLIT
// changement de mode (APRS, SSTV, RTTY, et retour) : pas de raccourci par commande étendue, mais l'écriture
// dans l'EEPROM suivie du redémarrage du poste. Après le raccourci (0x0603, même avec reconfiguration
// complète), le poste restait muet et refusait l'émission, même par son propre PTT, jusqu'à un appui
// sur une flèche.
static volatile bool qEcritureComplete = false;
static bool qWriteLines(const Vfo &act, uint32_t txExact, bool withOther) {
  phase("CONNEXION", 0, 15);
  if (!k5Session()) return false;
  phase("LECTURE", 15, 35);
  uint8_t s[32], ns[32], old[16], nw[16], oo[16], no[16];
  if (!k5ReadSets(s)) return false;
  if (!k5SetsOk(s)) return fail("réglages du Quansheng inattendus : écriture annulée par sécurité");
  int L = isUhf(act.f) ? 1 : 0, band = k5Band(act.f);
  uint16_t a = k5VfoAddr(L, band);
  if (!k5Read(a, old, 16)) return false;
  k5BuildVfo(old, act, nw, txExact);
  bool oth = withOther && jobIn.othOk && isUhf(jobIn.oth.f) != (bool)L;
  int bandO = oth ? k5Band(jobIn.oth.f) : 0;
  uint16_t ao = k5VfoAddr(1 - L, bandO);
  if (oth) { if (!k5Read(ao, oo, 16)) return false; k5BuildVfo(oo, jobIn.oth, no); }
  memcpy(ns, s, 32);
  ns[16 + 3 * L] = ns[16 + 3 * L + 2] = 200 + band;            // ligne en mode fréquence, sur sa bande
  if (oth) ns[16 + 3 * (1 - L)] = ns[16 + 3 * (1 - L) + 2] = 200 + bandO;
  ns[27] = L;                                                   // ligne active
  // double veille (0x0E7C : 0 off, 1 CHAN A, 2 CHAN B) : le micrologiciel en fait la ligne principale,
  // quelle que soit la ligne active ; avec le squelch à 0 il reste même bloqué dessus et n'écoute
  // jamais l'autre. Elle est donc mise sur la ligne écrite (la double veille reste en service).
  if (ns[12] == 1 || ns[12] == 2) ns[12] = 1 + L;
  if (jobIn.sql >= 0) ns[1] = jobIn.sql;
  if (jobIn.mic >= 0 && jobIn.mic <= 4) ns[7] = jobIn.mic;      // gain du micro (page Réglages)
  static uint8_t bk[64];
  memcpy(bk, s, 32); memcpy(bk + 32, old, 16); memcpy(bk + 48, oo, 16);
  backup("k5_vfo", bk, sizeof(bk));
  // firmware à commandes étendues : si seule la fréquence change (même ligne active, même bande,
  // mêmes tons, largeur, puissance et réglages), elle est appliquée tout de suite par 0x0603 et
  // l'EEPROM est mise à jour SANS redémarrage du poste (au lieu de 2,5 s de redémarrage).
  bool complete = qEcritureComplete; qEcritureComplete = false;
  if (!complete && k5ExtVer && !(oth && memcmp(oo, no, 16)) && !memcmp(ns, s, 32) && k5SeulementFrequence(old, nw)) {
    uint32_t tx = txExact ? txExact : txFreq(act), t0 = millis();
    // reconfiguration complète du poste (comme un appui sur une flèche, sans changer la fréquence) : avec
    // le seul réglage rapide des registres de fréquence, le poste restait parfois muet et refusait
    // l'émission après une entrée en APRS ou en SSTV, jusqu'à un appui sur une touche
    int st = k5SetFreq(act.f, tx, K5_FREQ_AFFICHAGE);
    if (st == K5X_OK || st == K5X_DIFFERE) {
      phase("ÉCRITURE", 35, 100);
      if (k5WriteChanges(a, old, nw, 16) < 0) return false;
      memcpy(outK5Set, ns, 32);
      logf("Quansheng : ligne %c sur %lu.%05lu MHz en %lu ms (commande étendue, sans redémarrage).\n", L ? 'B' : 'A',
           (unsigned long)(act.f / 100000), (unsigned long)(act.f % 100000), (unsigned long)(millis() - t0));
      return true;
    }
    logf("Quansheng : commande étendue sans succès (%d), écriture par l'EEPROM.\n", st);
  }
  phase("ÉCRITURE", 35, 85);
  int n = 0, r;
  if ((r = k5WriteChanges(a, old, nw, 16)) < 0) return false; n += r;
  if (oth) { if ((r = k5WriteChanges(ao, oo, no, 16)) < 0) return false; n += r; }
  if ((r = k5WriteChanges(K5_SET, s, ns, 16)) < 0) return false; n += r;
  if ((r = k5WriteChanges(K5_SCR, s + 16, ns + 16, 8)) < 0) return false; n += r;
  if ((r = k5WriteChanges(K5_SET2, s + 24, ns + 24, 8)) < 0) return false; n += r;
  if (s[16 + 3 * L] < 200) logf("Ligne %c repassée en mode fréquence (VFO).\n", L ? 'B' : 'A');
  if (ns[1] != s[1]) logf("Squelch du Quansheng : %d -> %d\n", s[1], ns[1]);
  if (ns[7] != s[7]) logf("Gain du micro du Quansheng : %d -> %d\n", s[7], ns[7]);
  if (ns[12] != s[12]) logf("Double veille du Quansheng : ligne principale %c (au lieu de %c).\n", ns[12] == 2 ? 'B' : 'A', s[12] == 2 ? 'B' : 'A');
  memcpy(outK5Set, ns, 32);
  if (n || complete) k5Restart();                   // changement de mode : redémarrage même sans octet changé
  logf("Quansheng : ligne %c réglée sur %lu.%05lu MHz (%d ligne(s) écrite(s)%s).\n", L ? 'B' : 'A',
       (unsigned long)(act.f / 100000), (unsigned long)(act.f % 100000), n, n ? ", le poste a redémarré" : "");
  return true;
}

static bool qDoWrite() { return qWriteLines(jobIn.act, 0, true); }

// SPLIT : le Quansheng accepte n'importe quel écart d'émission sur le VFO (pas de canal réservé)
static bool qDoSplit() {
  bool ok;
  if (jobIn.splitMode == 1) {
    Vfo v = jobIn.act;
    v.f = jobIn.splitMem.rx;
    ok = qWriteLines(v, jobIn.splitMem.tx, false);
  } else ok = qWriteLines(jobIn.act, 0, false);
  outSaved = SplitSaved();
  outSaved.ok = jobIn.splitMode == 1;
  if (ok && jobIn.splitMode == 1)
    logf("SPLIT : RX %lu.%05lu / TX %lu.%05lu MHz (écart sur le VFO).\n", (unsigned long)(jobIn.splitMem.rx / 100000), (unsigned long)(jobIn.splitMem.rx % 100000),
         (unsigned long)(jobIn.splitMem.tx / 100000), (unsigned long)(jobIn.splitMem.tx % 100000));
  return ok;
}

static bool qReadChannels(int top) {
  int mid = 10 + (top - 10) / 2;
  phase("LECTURE DES CANAUX", 10, mid);
  if (!k5ReadArea(K5_CH, K5_NB * 16, k5ChB, true)) return false;
  if (!k5ReadArea(K5_ATTR, K5_NB, k5AtB)) return false;
  phase("LECTURE DES NOMS", mid, top);
  return k5ReadArea(K5_NAME, K5_NB * 16, k5NmB, true);
}

static bool qDoReadCh() {
  phase("CONNEXION", 0, 10);
  if (!k5Session()) return false;
  if (!qReadChannels(100)) return false;
  int n = 0;
  for (int i = 0; i < NB_CH; i++) {
    jobMems[i] = Mem();
    if (i < K5_NB && k5DecodeChannel(k5ChB + 16 * i, k5AtB[i], k5NmB + 16 * i, jobMems[i])) n++;
  }
  logf("%d canal(aux) lu(s) dans le Quansheng.\n", n);
  return true;
}

// toute la liste (canaux absents effacés) ou seulement les canaux marqués
static bool qWriteChannels(bool onlyDirty) {
  phase("CONNEXION", 0, 10);
  if (!k5Session()) return false;
  if (!qReadChannels(45)) return false;
  static uint8_t nc[K5_NB * 16], nn[K5_NB * 16], na[K5_NB];
  memcpy(nc, k5ChB, sizeof(nc)); memcpy(nn, k5NmB, sizeof(nn)); memcpy(na, k5AtB, sizeof(na));
  int nch = 0;
  for (int i = 0; i < K5_NB; i++) {
    if (onlyDirty && !jobChDirty[i]) continue;
    k5EncodeChannel(jobMems[i], k5ChB + 16 * i, k5AtB[i], nc + 16 * i, na[i], nn + 16 * i);
    nch++;
  }
  static uint8_t bk[K5_NB * 33];
  memcpy(bk, k5ChB, K5_NB * 16); memcpy(bk + K5_NB * 16, k5AtB, K5_NB); memcpy(bk + K5_NB * 17, k5NmB, K5_NB * 16);
  backup("k5_canaux", bk, sizeof(bk));
  phase("ÉCRITURE DES CANAUX", 45, 85);
  int n = 0, r;
  if ((r = k5WriteChanges(K5_CH, k5ChB, nc, sizeof(nc))) < 0) return false; n += r;
  phaseFrac(0.5f);
  if ((r = k5WriteChanges(K5_NAME, k5NmB, nn, sizeof(nn))) < 0) return false; n += r;
  if ((r = k5WriteChanges(K5_ATTR, k5AtB, na, sizeof(na))) < 0) return false; n += r;
  logf("Quansheng : %d canal(aux) traité(s), %d ligne(s) écrite(s) et vérifiée(s).\n", nch, n);
  if (n) k5Restart();
  return true;
}
static bool qDoWriteCh() { return qWriteChannels(false); }
static bool qDoWrChan() { return qWriteChannels(true); }

static bool runJobInner();
static uint32_t traceStopAt = 0;                       // fin d'une capture manuelle (page /trace)
static bool runJob() {
  if (!traceBoot && !trigState) traceStart();          // trace des lignes TXESP32 / RXESP32 (page /trace) ; déclenchement armé : il garde la sienne
  bool ok = runJobInner();
  vTaskDelay(pdMS_TO_TICKS(150));
  if (!traceBoot && !trigState) traceStop();
  return ok;
}

static bool runJobInner() {
  if (jobIn.type == J_TEST) return doTest();
  radioErr[0] = 0;
  radioCancel = false;
  noiseBytes = 0;
  if (jobIn.type == J_K5_SAUVER || jobIn.type == J_K5_RESTAURER || jobIn.type == J_K5_FLASHER) {
    // atelier Quansheng : pas de nouvel essai automatique (lectures doublées, écriture vérifiée,
    // programmation à recommencer par l'utilisateur)
    bool r = jobIn.type == J_K5_SAUVER ? k5JobSauver() : jobIn.type == J_K5_RESTAURER ? k5JobRestaurer() : k5JobFlasher();
    if (!r) logf("ERREUR : %s\n", radioErr);
    return r;
  }
  bool ok = false;
  for (int essai = 1; essai <= 3 && !ok; essai++) {   // un échange perturbé est recommencé (2 fois)
    if (essai > 1) {
      if (radioCancel) break;
      logf("Échange perturbé (%s) : nouvel essai %d/3 dans 3 s…\n", radioErr, essai);
      phase("NOUVEL ESSAI", 0, 5);
      quiet(3000);
      radioErr[0] = 0;
    }
    sess.nPend = 0;
    sess.strict = jobIn.type == J_WRITE || jobIn.type == J_WRITECH || jobIn.type == J_SPLIT || jobIn.type == J_WRCHAN;   // ce qui sera réécrit est lu deux fois
    if (modele == M_QUANSHENG) {
      switch (jobIn.type) {
        case J_READ: ok = qDoRead(); break;
        case J_WRITE: ok = qDoWrite(); break;
        case J_READCH: ok = qDoReadCh(); break;
        case J_WRITECH: ok = qDoWriteCh(); break;
        case J_SPLIT: ok = qDoSplit(); break;
        case J_WRCHAN: ok = qDoWrChan(); break;
        default: break;
      }
      continue;
    }
    switch (jobIn.type) {
      case J_READ: ok = doRead(); break;
      case J_WRITE: ok = doWrite(); break;
      case J_READCH: ok = doReadCh(); break;
      case J_WRITECH: ok = doWriteCh(); break;
      case J_SPLIT: ok = doSplit(); break;
      case J_WRCHAN: ok = doWrChan(); break;
      default: break;
    }
  }
  sess.nPend = 0;
  if (!ok && jobIn.type != J_TEST && modele == M_BAOFENG) sess.broken = true;   // prochain échange : tenter la reprise d'abord
  if (noiseBytes > 20) logf("%lu octet(s) parasite(s) ignoré(s) : squelch ouvert ou volume fort sur le poste ?\n", (unsigned long)noiseBytes);
  if (!ok) logf("ERREUR : %s\n", radioErr);
  return ok;
}

// S-mètre du Quansheng : entre deux commandes, le niveau reçu est demandé au poste (0x0527)
// 2,5 fois par seconde, seulement sur la page principale, hors émission, passerelle et analyseur
static volatile bool sMetreVoulu = false;
static void sMetreSonde() {
  static int echecs = 0; static uint32_t prochain = 0;
  if (modele != M_QUANSHENG || !sMetreVoulu || !radioRead || jobRunning != J_NONE || txOn || passerelle || traceOn) return;
  if ((int32_t)(millis() - prochain) < 0) return;
  static uint32_t tBat = 0;
  if (!tBat || millis() - tBat > 60000) { tBat = millis(); k5BatterieLire(); prochain = millis() + 100; return; }   // batterie : chaque minute
  if (k5Rssi()) echecs = 0;
  else if (++echecs == 3) logf("Quansheng : pas de réponse à la demande de niveau (0x0527) ; S-mètre ralenti.\n");
  prochain = millis() + (echecs >= 3 ? 5000 : 0);
}

void radioTaskFn(void *) {
  for (;;) {
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(specTacheActive() ? 5 : 400))) {   // spectre : balayages enchaînés
      jobOk = runJob();
      jobDone = true;
    } else { sMetreSonde(); k5RadioRalenti(); }        // S-mètre, suivi Doppler, demandes de la page /k5
  }
}

bool busy() { return jobRunning != J_NONE; }

static const char *jobName(JobType t);
bool startJob(JobType t, After af = AF_NONE) {
  if (busy()) { setStatus("COMMANDE EN COURS : PATIENTEZ", C_AMBRE); return false; }
  if (txOn) { setStatus("ÉMISSION EN COURS : PASSEZ EN RX D'ABORD", C_ROUGE); return false; }   // ligne PTT = ligne de données
  jobIn.type = t;
  afterJob = af;
  jobDone = false;
  jobRunning = t;
  progPct = 0; progLbl = "";
  jobCmd = nextCmd.length() ? nextCmd : (t == J_READ && !radioRead) ? String("Connexion au poste") : String(jobName(t));
  nextCmd = ""; connAttente = false;
  bool lecture = t == J_READ || t == J_READCH || t == J_TEST;
  if (!lecture) k5ScanOn = false;                      // écriture : le poste redémarre, le scan s'arrête
  setStatus(String("\x01") + (lecture ? jobCmd + "\xE2\x80\xA6" : "Envoi : " + jobCmd), C_AMBRE);   // \x01 : texte tel quel
  if (!lecture) logf("Envoi au poste : %s\n", jobCmd.c_str());
  xTaskNotifyGive(radioTask);
  return true;
}

// ---------------------------------------------------------------- réglage : contrôle, envoi
static Vfo defaultBand(int b) {
  Vfo v;
  v.f = b ? 43350000 : 14550000;
  v.off = b ? 9400 : 600;
  v.ok = true;
  return v;
}

static int bandOf(const Vfo &v) { return isUhf(v.f) ? 1 : 0; }

static void savePrefsNow() {
  prefs.putBytes("band0", &bandMem[0], sizeof(Vfo));
  prefs.putBytes("band1", &bandMem[1], sizeof(Vfo));
  prefs.putBool("have0", haveBand[0]);
  prefs.putBool("have1", haveBand[1]);
  prefs.putBytes("form", &form, sizeof(Vfo));
  prefs.putInt("pas", stepIdx);
  prefs.putBool("splitOn", splitOn);
  prefs.putUInt("splitTx", splitTx);
  prefs.putBytes("splitSv", &splitSaved, sizeof(splitSaved));
  prefs.putString("call", gCall);
  prefs.putString("loc", gLoc);
  prefs.putString("vSai", villeSaisie);
  prefs.putBool("aRx", aprsRxVoulu);
  prefs.putBool("sRx", sstvVoulu);
  prefs.putInt("sBal", sstvBalMin);
  prefs.putBool("rMode", rttyMode); prefs.putBytes("rSv", &rttySauve, sizeof(Vfo)); prefs.putString("rM0", rttyMsgs[0]); prefs.putString("rM1", rttyMsgs[1]); prefs.putString("rM2", rttyMsgs[2]); prefs.putInt("rSel", rttySel); prefs.putString("rCor", rttyCorr);
  prefs.putUInt("t1750", T1750_DUREE); prefs.putInt("auNiv", auNiveau);
  prefs.putInt("aSsid", aprsSsid); prefs.putInt("aChem", aprsChemin); prefs.putInt("aSym", aprsSymIdx);
  prefs.putInt("aAltS", aprsAltStation); prefs.putInt("aPre", aprsPreMs); prefs.putInt("sS9", sMetreS9); prefs.putInt("vRef", vRefMv); prefs.putInt("kBat", k5BatK);
  prefs.putInt("sTxM", sstvTxMode); prefs.putInt("sTxS2", sstvTxSrc);
  prefs.putInt("aBal", aprsBalMin);
  if (villeOk) { prefs.putString("vSai2", villeSaisie); prefs.putString("vLoc", gLoc); prefs.putString("vNom", villeNom); prefs.putFloat("vLat", villeLat); prefs.putFloat("vLon", villeLon); }
}

static bool prefsPending = false, memsPending = false;
bool busy();
static void savePrefs() { if (busy()) prefsPending = true; else savePrefsNow(); }
static void saveMems() { if (busy()) memsPending = true; else saveMemories(); }

static void loadPrefs() {
  if (prefs.getBytesLength("form") == sizeof(Vfo)) {
    prefs.getBytes("band0", &bandMem[0], sizeof(Vfo));
    prefs.getBytes("band1", &bandMem[1], sizeof(Vfo));
    prefs.getBytes("form", &form, sizeof(Vfo));
    haveBand[0] = prefs.getBool("have0"); haveBand[1] = prefs.getBool("have1");
  } else {
    bandMem[0] = defaultBand(0); bandMem[1] = defaultBand(1); form = bandMem[0];
  }
  stepIdx = constrain(prefs.getInt("pas", 4), 0, NB_STEPS - 1);
  splitOn = prefs.getBool("splitOn", false);
  splitTx = prefs.getUInt("splitTx", 0);
  if (prefs.getBytesLength("splitSv") == sizeof(splitSaved)) prefs.getBytes("splitSv", &splitSaved, sizeof(splitSaved));
  strncpy(gCall, prefs.getString("call", gCall).c_str(), sizeof(gCall) - 1);
  { String l = prefs.getString("loc", gLoc); float la, lo; if (locVersPos(l.c_str(), la, lo)) { strncpy(gLoc, l.c_str(), sizeof(gLoc) - 1); } }
  { float la, lo; if (locVersPos(gLoc, la, lo)) meteoPosition(la, lo); }
  strncpy(villeSaisie, prefs.getString("vSai", "").c_str(), sizeof(villeSaisie) - 1);
  aprsRxVoulu = prefs.getBool("aRx", true);
  sstvVoulu = prefs.getBool("sRx", true);
  T1750_DUREE = constrain((int)prefs.getUInt("t1750", 3000), 500, 6000);
  auNiveau = constrain(prefs.getInt("auNiv", 75), 5, 100);
  aprsSsid = constrain(prefs.getInt("aSsid", 10), 0, 15);
  aprsChemin = constrain(prefs.getInt("aChem", 1), 0, 3);
  aprsSymIdx = constrain(prefs.getInt("aSym", 0), 0, APRS_NSYMS - 1);
  aprsAltStation = constrain(prefs.getInt("aAltS", -1), -1, 5000);
  aprsPreMs = constrain(prefs.getInt("aPre", 350), 150, 1000);
  vRefMv = constrain(prefs.getInt("vRef", 3300), 3000, 3600);
  k5BatK = constrain(prefs.getInt("kBat", 10000), 8000, 12000);
  sMetreS9 = prefs.getInt("sS9", -83); if (sMetreS9 != -93 && sMetreS9 != -83 && sMetreS9 != -73) sMetreS9 = -83;
  sstvTxMode = constrain(prefs.getInt("sTxM", 0), 0, SSTV_NMODES - 1);
  sstvTxSrc = constrain(prefs.getInt("sTxS2", 2), 0, SSTV_NSRC - 1);   // par défaut : carte QSL F4GSC
  sstvMode = prefs.getBool("sMode", false);
  sstvTotAvant = prefs.getInt("sTot", -1);
  sstvFreq = prefs.getUInt("sFrq", 14450000); if (sstvFreq != 43340000) sstvFreq = 14450000;
  carteDetail = prefs.getBool("cDet", false);
  depFond = constrain(prefs.getInt("depFond", 0), 0, 3);
  depTri = prefs.getInt("depTri", 0) ? 1 : 0;
  { size_t l = prefs.getBytesLength("depC"); if (l && l <= sizeof(depCompte)) prefs.getBytes("depC", depCompte, l); }   // (moins long : avant l'Espagne)
  { size_t l = prefs.getBytesLength("depH"); if (l && l <= sizeof(depVus) && !(l % 4)) { prefs.getBytes("depH", depVus, l); depNVus = l / 4; } }
  if (prefs.getBytesLength("sSv") == sizeof(Vfo)) prefs.getBytes("sSv", &sstvSauve, sizeof(Vfo));
  aprsMode = prefs.getBool("aMode", false);
  rttyMode = prefs.getBool("rMode", false); rttyVoulu = rttyMode;
  sstvBalMin = prefs.getInt("sBal", 0); sstvBalT = millis();
  rttyCfgApplique(prefs.getInt("rCfg", 0));
  if (prefs.getBytesLength("rSv") == sizeof(Vfo)) prefs.getBytes("rSv", &rttySauve, sizeof(Vfo));
  rttyFreq = prefs.getUInt("rFrq", 14460000); if (rttyFreq != 43360000) rttyFreq = 14460000;
  {
    const char *cle[3] = {"rM0", "rM1", "rM2"};
    for (int i = 0; i < 3; i++) if (prefs.isKey(cle[i])) { String m = prefs.getString(cle[i], ""); strncpy(rttyMsgs[i], m.c_str(), 120); rttyMsgs[i][120] = 0; }
    if (!prefs.isKey("rM2") && prefs.isKey("rMsg")) {   // ancien message unique : devient « Divers »
      String m = prefs.getString("rMsg", ""); if (m.length()) { strncpy(rttyMsgs[2], m.c_str(), 120); rttyMsgs[2][120] = 0; rttySel = 2; }
    }
    if (prefs.isKey("rSel")) rttySel = constrain(prefs.getInt("rSel", -1), -1, 2);
    String c = prefs.getString("rCor", ""); strncpy(rttyCorr, c.c_str(), 10); rttyCorr[10] = 0;
  }
  { String a = prefs.getString("wSsid", ""), b = prefs.getString("wPass", "");
    strncpy(gWifiSsid, a.c_str(), sizeof(gWifiSsid) - 1); strncpy(gWifiPass, b.c_str(), sizeof(gWifiPass) - 1); }
  aprsFreq = prefs.getUInt("aFrq", 14480000); if (aprsFreq != 43250000) aprsFreq = 14480000;
  if (prefs.getBytesLength("aSv") == sizeof(Vfo)) prefs.getBytes("aSv", &aprsSauve, sizeof(Vfo));
  aprsBalMin = prefs.getInt("aBal", 0);
  aprsBas = prefs.getBool("aBas", false);
  { String m = prefs.getString("aMsg", ""); strncpy(aprsMsg, m.c_str(), 67); aprsMsg[67] = 0;
    String d = prefs.getString("aDst", ""); strncpy(aprsDest, d.c_str(), 9); aprsDest[9] = 0; }
  aprsProchaine = millis() + 120000UL;                 // première balise automatique 2 min après le démarrage
  if (prefs.getString("vLoc", "") == String(gLoc) && prefs.getString("vSai2", "") == String(villeSaisie))
    villeRestaure(prefs.getString("vNom", "").c_str(), prefs.getFloat("vLat", 0), prefs.getFloat("vLon", 0));
  if (!splitSaved.ok) splitOn = false;
  espaceUs = constrain(prefs.getInt("pauseTrame", ESPACE_TRAME_US), 0, 50000);   // (ancien réglage « espace » ignoré)
}

// contrôle du réglage avant envoi (comme get_form) ; renvoie un message, ou "" si valide
static String checkForm(const Vfo &v) {
  const char *e = checkFreq(v.f);
  if (e) return String("FRÉQUENCE ") + e;
  if (v.sftd) {
    if (v.off == 0 || v.off >= 100000) return "ÉCART INVALIDE";
    if (checkFreq(txFreq(v))) return "FRÉQUENCE D'EMISSION HORS BANDE";
  }
  return "";
}

static Mem splitMemFromForm() {
  Mem m;
  m.used = true; strcpy(m.nom, "SPLIT");
  m.rx = form.f; m.tx = splitTx; m.txNone = false;
  m.rxtone = form.rx; m.txtone = form.tx;
  m.scan = false; m.low = form.low; m.narrow = form.narrow;
  return m;
}

static void toneShort(uint16_t v, char *out);
static String fmtFreq(uint32_t f) {                    // 145.775 MHz (zéros inutiles ôtés)
  char b[16]; fmtMhz(f, b);
  int n = strlen(b);
  while (n > 7 && b[n - 1] == '0') b[--n] = 0;
  return String(b) + " MHz";
}
static String toneTxt(uint16_t v) { char b[12]; toneShort(v, b); return v == 0 || v == 0xFFFF ? String("aucun") : String(b); }

// ce qui change dans le poste, en clair (« Puiss. Low · Squelch 3 »)
static String describeVfo(const Vfo &n, int sql) {
  String d;
  auto add = [&](const String &x) { if (d.length()) d += "  \xC2\xB7  "; d += x; };
  const Vfo &o = sentForm;
  bool all = !haveSent || bandOf(n) != bandOf(o);
  if (all || n.f != o.f) add(String(bandOf(n) ? "B  " : "A  ") + fmtFreq(n.f));
  if (all ? n.sftd != 0 : (n.sftd != o.sftd || (n.sftd && n.off != o.off))) {
    char b[24];
    if (n.sftd) sprintf(b, "Décal. %s%lu.%03lu", n.sftd == 1 ? "+" : "\xE2\x88\x92", (unsigned long)(n.off / 1000), (unsigned long)(n.off % 1000));
    else strcpy(b, "Simplex");
    add(b);
  }
  if (all ? n.tx != 0 : n.tx != o.tx) add("CTCSS TX " + toneTxt(n.tx));
  if (all ? n.rx != 0 : n.rx != o.rx) add("CTCSS RX " + toneTxt(n.rx));
  if (!all && n.low != o.low) add(n.low ? "Puiss. Low" : "Puiss. High");
  if (!all && n.narrow != o.narrow) add(n.narrow ? "NFM" : "WFM");
  if (n.step >= 0 && (!haveSent || n.step != o.step)) {
    uint32_t st = radioStepVal(n.step);
    for (int i = 0; i < NB_STEPS; i++) if (STEPS[i] == st) { add(String("Pas ") + STEP_LBL[i]); break; }
  }
  if (haveSent && sql >= 0 && sql != sentSql) add("Squelch " + String(sql));
  return d.length() ? d : String("Réglage ") + fmtFreq(n.f);
}

static void startSplit(int mode) {                    // 1 = activer / mettre à jour, 2 = désactiver
  jobIn.splitMode = mode;
  jobIn.saved = splitSaved;
  jobIn.splitMem = splitMemFromForm();
  jobIn.act = form;
  jobIn.sql = sqlUI;
  jobIn.mic = micK5;
  nextCmd = mode == 1 ? "SPLIT  RX " + fmtFreq(form.f).substring(0, fmtFreq(form.f).length() - 4) + "  \xC2\xB7  TX " + fmtFreq(splitTx) : String("Fin du SPLIT");
  startJob(J_SPLIT);
}

static void sendForm(After af = AF_NONE) {
  String lbl = nextCmd; nextCmd = "";                  // libellé choisi par l'appelant (mode, TOT…), sinon décrit ici
  autoAt = 0;
  if (splitOn) {                                       // SPLIT : le canal 127 porte le réglage
    const char *e = checkFreq(form.f);
    if (!e) e = checkFreq(splitTx);
    if (e) { setStatus(String("SPLIT : FRÉQUENCE ") + e, C_ROUGE); return; }
    sentVer = formVer;
    startSplit(1);
    return;
  }
  String e = checkForm(form);
  if (e.length()) { setStatus(e, C_ROUGE); return; }
  sentVer = formVer;
  int other = 1 - bandOf(form);
  jobIn.act = form;
  jobIn.oth = bandMem[other];
  jobIn.othOk = haveBand[other] && bandMem[other].ok && !checkFreq(bandMem[other].f) && bandOf(bandMem[other]) == other;
  jobIn.sql = sqlUI;
  jobIn.mic = micK5;
  jobIn.tot = totDemande > 0 ? totDemande / 15 - 1 : -1;
  if (af == AF_INV_ON) nextCmd = "INV : écoute de l'entrée " + fmtFreq(form.f);
  else if (af == AF_INV_OFF) nextCmd = "Fin INV : " + fmtFreq(form.f);
  else if (af == AF_MEM) nextCmd = "Canal " + String(chNum(memSel)) + (mems[memSel].nom[0] ? String(" ") + mems[memSel].nom : String("")) + "  \xE2\x86\x92  " + fmtFreq(form.f);
  else nextCmd = lbl.length() ? lbl : describeVfo(form, sqlUI);
  startJob(J_WRITE, af);
}

static void doReadCmd() { startJob(J_READ); }

// Mode APRS : le réglage en cours est mis de côté (gardé aussi après un redémarrage), le poste
// reçoit 144,800 MHz en simplex, sans CTCSS ni DCS, en bande large ; l'arrêt du mode renvoie
// le réglage d'origine.
static void aprsModeBascule(bool envoi) {
  if (busy()) { setStatus("ÉCHANGE EN COURS : RÉESSAYER", C_AMBRE); return; }
  if (splitOn) { setStatus("DÉSACTIVEZ D'ABORD SPLIT", C_AMBRE); return; }
  if (invOn) { setStatus("DÉSACTIVEZ D'ABORD INV", C_AMBRE); return; }
  if (aprsMode && aprsTxPhase) { setStatus("APRS : BALISE EN COURS D'ÉMISSION, RÉESSAYER", C_AMBRE); return; }
  if (!aprsMode) {
    if (satRefuse()) return;                          // mode SAT : arrêté d'abord (le poste redémarre)
    if (ft8Refuse()) return;                          // mode FT8 : de même (sinon poste en BLU, son au FT8)
    if (!form.ok) { setStatus("LIRE D'ABORD LE POSTE (CONNEXION)", C_AMBRE); return; }
    if (sstvMode) { sstvModeBascule(false); if (sstvMode) return; }   // on sort du mode SSTV
    if (rttyMode) { rttyModeBascule(false); if (rttyMode) return; }   // ou du mode RTTY
    sstvVoulu = false; rttyVoulu = false;
    aprsSauve = form;
    form.f = aprsFreq;                                 // 144,800 ou 432,500 MHz (unité : 10 Hz)
    form.sftd = 0; form.tx = 0; form.rx = 0; form.narrow = false; form.low = aprsBas;   // puissance choisie pour l'APRS
    aprsMode = true; aprsRxVoulu = true;
    logf("Mode APRS : %s mis de côté, poste sur %s.\n", fmtFreq(aprsSauve.f).c_str(), fmtFreq(aprsFreq).c_str());
  } else {
    aprsMode = false;
    if (aprsSauve.ok) { form = aprsSauve; logf("Fin du mode APRS : retour sur %s.\n", fmtFreq(form.f).c_str()); }
  }
  prefs.putBool("aMode", aprsMode);
  prefs.putBytes("aSv", &aprsSauve, sizeof(Vfo));
  if (!envoi) return;
  formVer++;
  nextCmd = aprsMode ? String("Mode APRS  \xC2\xB7  ") + fmtFreq(aprsFreq) : String("Phonie  \xC2\xB7  ") + fmtFreq(form.f);
  qEcritureComplete = true; sendForm();   // changement de mode : écriture EEPROM et redémarrage du poste
  savePrefs();
}


// V/U : la ligne de l'autre bande devient active (chaque bande garde son réglage), envoi immédiat
static void toggleBand() {
  if (busy()) return;
  if (splitOn) { setStatus("DÉSACTIVEZ D'ABORD SPLIT", C_AMBRE); return; }
  if (invOn) { setStatus("DÉSACTIVEZ D'ABORD INV", C_AMBRE); return; }
  int cur = bandOf(form), other = 1 - cur;
  if (inBand(form.f)) { bandMem[cur] = form; haveBand[cur] = true; }
  form = haveBand[other] ? bandMem[other] : defaultBand(other);
  selDigit = -1;
  logf("V/U : passage sur la ligne %s.\n", other ? "B (UHF)" : "A (VHF)");
  savePrefs();
  sendForm();
}

static void suggestOffset() {
  if (form.sftd && (form.off == 0 || form.off == 600 || form.off == 9400)) form.off = isUhf(form.f) ? 9400 : 600;
}

static void applyTuned(uint32_t oldF, uint32_t nw) {
  if (!nw) { setStatus("LIMITE DE BANDE (136-174 / 400-520 MHZ)", C_ROUGE); return; }
  if (isUhf(oldF) != isUhf(nw)) {
    // la fréquence change de bande : la ligne de la bande quittée garde son réglage
    bandMem[bandOf(form)] = form; haveBand[bandOf(form)] = true;
    setStatus(isUhf(nw) ? "PASSAGE EN UHF (LIGNE B)" : "PASSAGE EN VHF (LIGNE A)");
  }
  form.f = nw;
  form.ok = true;
  suggestOffset();
  changed();
}

static const uint32_t PLACE10[10] = {10000000, 1000000, 100000, 0, 10000, 1000, 0, 0, 0, 0};   // en 10 Hz

// pas choisi à l'écran -> menu STEP du poste (Baofeng) ; 100 k / 1 M (ou 20 k / 50 k sur les premiers
// micrologiciels) n'existent pas dans le poste : ils ne servent alors qu'aux flèches
static void applyStepToRadio() {
  if (modele != M_BAOFENG) return;
  int ri = radioStepIdx(STEPS[stepIdx]);
  if (ri < 0) { setStatus(String("PAS ") + STEP_LBL[stepIdx] + " : FLÈCHES SEULEMENT (ABSENT DU POSTE)", C_AMBRE); return; }
  if (form.step == ri) return;
  form.step = ri;
  changed();
}
// pas lu dans le poste -> liste « Pas » de l'écran
static void stepFromRadio(const Vfo &v) {
  uint32_t st = radioStepVal(v.step);
  for (int i = 0; i < NB_STEPS; i++) if (STEPS[i] == st) { stepIdx = i; return; }
}

static void tune(int d) {
  uint32_t f = form.f;
  if (selDigit >= 0 && PLACE10[selDigit]) {
    uint32_t place = PLACE10[selDigit];
    int64_t nw = (int64_t)f + d * (int64_t)place;
    if (place == 10000000 && !(nw > 0 && inBand((uint32_t)nw))) {
      nw = (int64_t)f + d * 30000000LL;                   // centaines : 1xx <-> 4xx MHz
      applyTuned(f, nw > 0 && inBand((uint32_t)nw) ? (uint32_t)nw : 0);
    } else applyTuned(f, bandJump(f, nw));
  } else {
    uint32_t st = STEPS[stepIdx];
    int64_t nw = ((int64_t)((f + st / 2) / st) + d) * st;
    applyTuned(f, bandJump(f, nw));
  }
}

// INV : écoute sur l'entrée du relais (RX et TX permutés) ; second appui : retour
static void doInv() {
  if (busy()) return;
  if (splitOn) { setStatus("DÉSACTIVEZ D'ABORD SPLIT", C_AMBRE); return; }
  if (!invOn) {
    String e = checkForm(form);
    if (e.length()) { setStatus(e, C_ROUGE); return; }
    if (!form.sftd) { setStatus("INV : SEULEMENT EN MODE RELAIS", C_AMBRE); return; }
    invSaved = form;
    form.f = txFreq(invSaved);
    form.sftd = invSaved.sftd == 2 ? 1 : 2;
    sendForm(AF_INV_ON);
  } else {
    Vfo cur = form;
    form = invSaved;
    invSaved = cur;                          // remis en place si l'envoi échoue
    sendForm(AF_INV_OFF);
  }
}

// ---------------------------------------------------------------- mémoires : actions
static int memList[NB_CH], memN = 0;
static void buildMemList() { memN = 0; for (int i = 0; i < NB_CH; i++) if (mems[i].used) memList[memN++] = i; }

static void memToForm(const Mem &m) {
  uint32_t off;
  int md = memMode(m, off);
  Vfo v = haveBand[isUhf(m.rx)] ? bandMem[isUhf(m.rx)] : defaultBand(isUhf(m.rx));
  v.f = m.rx; v.ok = true;
  v.sftd = md == 1 ? 1 : md == 2 ? 2 : 0;
  if (v.sftd) v.off = off;
  v.tx = m.txtone; v.rx = m.rxtone;
  v.low = m.low; v.narrow = m.narrow;
  if (inBand(form.f)) { bandMem[bandOf(form)] = form; haveBand[bandOf(form)] = true; }
  form = v;
  selDigit = -1;
}

static void memToRadio() {
  if (memSel < 0 || !mems[memSel].used || busy()) return;
  const Mem &m = mems[memSel];
  uint32_t off;
  int md = memMode(m, off);
  if ((md == 1 || md == 2) && (off == 0 || off >= 100000)) {
    setStatus("ÉCART DU CANAL NON PROGRAMMABLE EN VFO", C_ROUGE); return;
  }
  if (invOn) { setStatus("DÉSACTIVEZ D'ABORD INV", C_AMBRE); return; }
  if (splitOn) { setStatus("DÉSACTIVEZ D'ABORD SPLIT", C_AMBRE); return; }
  memToForm(m);
  afterMsg = "CANAL " + String(chNum(memSel)) + (m.nom[0] ? String(" ") + m.nom : String("")) + " PROGRAMMÉ DANS LE POSTE";
  logf("Canal %d %s -> poste : %lu.%05lu MHz%s\n", memSel, m.nom, (unsigned long)(m.rx / 100000),
       (unsigned long)(m.rx % 100000), md == 3 ? " (RX seul : programmé en simplex)" : "");
  savePrefs();
  page = P_VFO;
  sendForm(AF_MEM);
}

// éditeur de canal (appui court sur une ligne) et clavier du nom
static bool edOpen = false, kbOpen = false;
static int edCh = -1;
static Mem edMem;
static uint32_t edOff = 600;                // éditeur : écart relais en kHz

static void edInitOff() {                   // écart du canal s'il est en relais, sinon celui du VFO ou par défaut
  if (!edMem.txNone && edMem.tx != edMem.rx) { edOff = (uint32_t)((edMem.tx > edMem.rx ? edMem.tx - edMem.rx : edMem.rx - edMem.tx) / 100); return; }
  int b = isUhf(edMem.rx);
  edOff = (haveBand[b] && bandMem[b].off) ? bandMem[b].off : (b ? 9400 : 600);
}
static String kbTxt;
static int kbCible = 0;                      // clavier : 0 nom du canal, 1 indicatif, 2 locator, 3 commune

static void openEditor(int c) {
  if (c < 0 || c >= NB_CH || !mems[c].used) return;
  edCh = c; edMem = mems[c]; edOpen = true; kbOpen = false;
  edInitOff();
  memSel = c;
  needDraw = true;
}

static void editorOk() {
  const char *e = checkFreq(edMem.rx);
  if (e) { setStatus(String("RÉCEPTION : FRÉQUENCE ") + e, C_ROUGE); return; }
  if (!edMem.txNone && (e = checkFreq(edMem.tx))) { setStatus(String("ÉMISSION : FRÉQUENCE ") + e, C_ROUGE); return; }
  edMem.used = true;
  bool same = !memcmp(&edMem, &mems[edCh], sizeof(Mem));
  edOpen = false;
  if (same) { setStatus("CANAL INCHANGÉ"); return; }
  bool nouveau = !mems[edCh].used;
  mems[edCh] = edMem;
  saveMems();
  buildMemList();
  markCh(edCh);
  memSel = edCh;
  if (nouveau) for (int i = 0; i < memN; i++) if (memList[i] == edCh) memTop = max(0, i - 3);
  logf("Canal %d modifié : %s %lu.%05lu MHz\n", edCh, edMem.nom, (unsigned long)(edMem.rx / 100000), (unsigned long)(edMem.rx % 100000));
  setStatus("CANAL " + String(chNum(edCh)) + (nouveau ? " AJOUTÉ" : " MODIFIÉ") + " : ÉCRITURE DANS LE POSTE", C_VERT);
}

static void memFromVfo() {
  String e = checkForm(form);
  if (e.length()) { setStatus(e, C_ROUGE); return; }
  int free = -1;
  int lim = modele == M_QUANSHENG ? nbCh() : BF_NB_CH - 1;          // Baofeng : 127 réservé au SPLIT
  for (int i = 0; i < lim; i++) if (!mems[i].used) { free = i; break; }
  if (free < 0) { setStatus("LES 127 CANAUX SONT UTILISÉS", C_ROUGE); return; }
  Mem m;
  m.used = true;
  m.rx = form.f;
  m.tx = splitOn ? splitTx : txFreq(form);             // SPLIT : la fréquence d'émission choisie
  m.txNone = false;
  m.rxtone = form.rx; m.txtone = form.tx;
  m.low = form.low; m.narrow = form.narrow; m.scan = true;
  // le réglage du VFO est proposé dans l'éditeur : nom à saisir, OK = ajouté et écrit dans le poste
  edCh = free; edMem = m; edOpen = true; kbOpen = true; kbTxt = "";
  edInitOff();
  needDraw = true;
}

static void openDialog(const String &title, const String &msg, bool confirm, DlgAction a = DA_OK) {
  dlgOpen = true; dlgTitle = title; dlgMsg = msg; dlgConfirm = confirm; dlgAction = a;
}

// ---------------------------------------------------------------- fin d'un travail radio
static int readTries = 1;            // lecture automatique du démarrage : 3 essais
static int pendModele = -1;            // choix fait pendant un échange : appliqué dès qu'il est arrêté
static uint32_t pendVit = 0;
static uint32_t bootRetryAt = 0;       // lecture automatique du démarrage : prochain essai
static String radioInfo[12];
static int nInfo = 0;

static void describeSets(const uint8_t *s) {
  nInfo = 0;
  if (s[WORKMODE_OFS] > 1 || s[SQL_OFS] > 9) { radioInfo[nInfo++] = "RÉGLAGES INATTENDUS"; return; }
  static const char *ST[] = {"2.5", "5", "6.25", "10", "12.5", "20", "25", "50"};
  bool mr = s[WORKMODE_OFS] == 1, lb = s[DISPLAYAB_OFS] & 0x80;
  if (radioFw[0]) radioInfo[nInfo++] = String("\x01Micrologiciel : ") + radioFw + "    identifiant : " + radioIdent;   // \x01 : texte affiché tel quel
  radioInfo[nInfo++] = String("MODE : ") + (mr ? "CANAL " + String(s[MRCHA_OFS] & 0x7F) : String("FRÉQUENCE (VFO)")) +
                       "  LIGNE " + (lb ? "B" : "A");
  radioInfo[nInfo++] = "SQUELCH (MENU 0) : " + String(s[SQL_OFS]);
  if (s[SQL_OFS + 1] < 8) radioInfo[nInfo++] = String("PAS (MENU 1) : ") + ST[s[SQL_OFS + 1]] + " KHZ";
  if (s[SQL_OFS + 4] <= 10) radioInfo[nInfo++] = "VOX (MENU 4) : " + (s[SQL_OFS + 4] ? String(s[SQL_OFS + 4]) : String("OFF"));
  if (s[SQL_OFS + 8] <= 1) radioInfo[nInfo++] = String("BIP (MENU 8) : ") + (s[SQL_OFS + 8] ? "ON" : "OFF");
  if (s[SQL_OFS + 9] < 40) { radioInfo[nInfo++] = "TOT (MENU 9) : " + String((s[SQL_OFS + 9] + 1) * 15) + " S"; radioTotS = (s[SQL_OFS + 9] + 1) * 15; }
}

static String k5LignePoste() {                         // poste, micrologiciel puis batterie
  String l = String("\x01Poste : Quansheng UV-K5(8)    micrologiciel : ") + (k5Fw[0] ? k5Fw : "?");
  int cv = k5BatCv;
  if (cv > 0) l += "    batterie : " + String(cv / 100) + "," + String(cv % 100 + 100).substring(1) + " V (\xE2\x89\x88 " + String(k5BatPct(cv)) + " %)";
  else l += "    batterie : ?";
  return l;
}
static void describeK5(const uint8_t *s) {
  nInfo = 0;
  radioInfo[nInfo++] = k5LignePoste();
  bool lb = s[27] == 1;
  uint8_t scr = s[16 + (lb ? 3 : 0)];
  radioInfo[nInfo++] = String("MODE : ") + (scr < 200 ? "CANAL " + String(scr + 1) : String("FRÉQUENCE (VFO)")) + "  LIGNE " + (lb ? "B" : "A");
  if (s[1] <= 9) radioInfo[nInfo++] = "SQUELCH : " + String(s[1]);
  if (s[12] <= 2) radioInfo[nInfo++] = String("DOUBLE VEILLE : ") + (s[12] == 0 ? "OFF" : s[12] == 1 ? "A" : "B");
  if (s[5] <= 1) radioInfo[nInfo++] = "VOX : " + (s[5] ? String(s[6]) : String("OFF"));
  if (s[7] <= 4) radioInfo[nInfo++] = "GAIN MICRO : " + String(s[7]);
  radioInfo[nInfo++] = "\x01Vitesse de la liaison : " + String((unsigned long)radioBaud) + " bauds";
}

static String statusShort(const String &e) {
  int cut = e.indexOf(" (");
  if (cut < 0) cut = e.indexOf(". ");
  String r = cut > 0 ? e.substring(0, cut) : e;
  return r.length() > 26 ? r.substring(0, 26) : r;
}

static String niceStatus(const String &u);
static void k5JobFini(JobType t, bool ok);            // k5page.h
static void jobFinished() {
  JobType t = jobRunning;
  bool ok = jobOk;
  if (t == J_READCH || t == J_WRITECH) {               // résultat pour la page web /memoires
    int n = 0; for (int i = 0; i < NB_CH; i++) n += jobMems[i].used;
    memWebRes = ok ? 2 : 3;
    memWebMsg = !ok ? radioErr : t == J_READCH ? String(n) + " canal(aux) lu(s) dans le poste" : String(n) + " canal(aux) \xC3\xA9" "crit(s) dans le poste et confirm\xC3\xA9" "(s)";
    memWebSeq++;
  }
  jobRunning = J_NONE;
  if (t == J_K5_SAUVER || t == J_K5_RESTAURER || t == J_K5_FLASHER) k5JobFini(t, ok);
  if (!ok) {
    String e = radioErr; e.toUpperCase();
    int cut = e.indexOf(" (");                        // court dans l'en-tête, complet dans une fenêtre
    if (cut < 0) cut = e.indexOf(". ");
    setStatus(cut > 0 ? e.substring(0, cut) : e, C_ROUGE);
    bool retry = t == J_WRITE && afterJob == AF_NONE && autoRetry < 2;   // envoi : 2 nouveaux essais
    if (t == J_WRCHAN) {                                         // canaux remis en attente
      for (int i = 0; i < NB_CH; i++) if (jobChDirty[i]) chDirty[i] = true;
      retry = ++chRetry <= 2;
      chAutoAt = retry ? millis() + 10000 : 0;                   // sinon : à la prochaine modification
      if (retry) setStatus(statusShort(e) + " - NOUVEL ESSAI DANS 10 S", C_ROUGE);
    } else if (retry) { autoRetry++; autoAt = millis() + 10000; setStatus(statusShort(e) + " - NOUVEL ESSAI DANS 10 S", C_ROUGE); }
    else if (pendModele >= 0 || pendVit) setStatus("ÉCHANGE ARRÊTÉ", C_AMBRE);
    else if (t == J_READ && !radioRead) { if (readTries >= 3) setStatus("POSTE ABSENT OU ÉTEINT : TOUCHER CONNEXION", C_ROUGE); }
    else if (t == J_WRITE && afterJob == AF_NONE) { }   // envoi automatique : le message suffit, pas de fenêtre
    else openDialog("ERREUR", e, false);
    if (afterJob == AF_INV_ON) form = invSaved;                 // retour au réglage normal
    if (afterJob == AF_INV_OFF) { Vfo n = form; form = invSaved; invSaved = n; }
    if (t == J_WRITE || t == J_SPLIT) dirty = true;
    if (statusCol == C_ROUGE && status.length() && status[0] != 1 && status[0] != 2)   // pouce baissé rouge + commande
      status = String("\x02") + jobCmd + "  \xC2\xB7  " + niceStatus(status);
    if (t == J_WRITE && sstvTxApres && !retry) { sstvTxApres = false; logf("SSTV : TOT non écrit, émission annulée.\n"); }
    if (t == J_SPLIT) { splitOn = splitSaved.ok; autoAt = 0; }
    afterJob = AF_NONE;
    needDraw = true;
    return;
  }
  if (t == J_READ) {
    bool q = modele == M_QUANSHENG;
    Vfo va, vb;
    bool setsOk, lineB, memMode;
    if (q) {
      va = outVa; vb = outVb;
      describeK5(outK5Set);
      setsOk = k5SetsOk(outK5Set);
      if (outK5Set[1] <= 9) sqlUI = outK5Set[1];
      micK5 = outK5Set[7] <= 4 ? outK5Set[7] : -1;
      lineB = outK5Set[27] == 1;
      memMode = outK5Set[16 + (lineB ? 3 : 0)] < 200;
    } else {
      va = decodeVfo(outFull + VFO_A_OFS); vb = decodeVfo(outFull + VFO_B_OFS);
      memcpy(lastSets, outSets, SET_AREA); haveSets = true;
      describeSets(outSets);
      setsOk = outSets[WORKMODE_OFS] <= 1 && outSets[SQL_OFS] <= 9;
      if (setsOk) sqlUI = outSets[SQL_OFS];
      lineB = setsOk && (outSets[DISPLAYAB_OFS] & 0x80);
      memMode = setsOk && outSets[WORKMODE_OFS] == 1;
      if (splitOn && !(setsOk && outSets[WORKMODE_OFS] == 1 && (outSets[MRCHA_OFS] & 0x7F) == 127)) {
        splitOn = false; splitSaved = SplitSaved();      // mode ou canal changé sur le poste
        logf("Le poste n'est plus en SPLIT (changé sur le poste).\n");
      }
    }
    const Vfo &act = (lineB && vb.ok) ? vb : va;
    const Vfo &oth = (&act == &vb) ? va : vb;
    if (q && splitOn) {                                // SPLIT du Quansheng : écart du VFO encore en place ?
      int64_t d = (int64_t)txFreq(act) - (int64_t)splitTx;
      if (!act.ok || memMode || act.f != form.f || d > 100 || d < -100) {
        splitOn = false; splitSaved = SplitSaved();
        logf("Le poste n'est plus en SPLIT (changé sur le poste).\n");
      }
    }
    if (!splitOn) {                                  // en SPLIT, l'écran garde le réglage du SPLIT
      if (oth.ok) { bandMem[bandOf(oth)] = oth; haveBand[bandOf(oth)] = true; }
      if (act.ok) { bandMem[bandOf(act)] = act; haveBand[bandOf(act)] = true; form = act; if (!q) stepFromRadio(act); }
    }
    invOn = false;
    sentForm = form; sentSql = sqlUI; haveSent = act.ok && !splitOn;
    dirty = false;
    autoAt = 0;
    sentVer = formVer;
    radioRead = true;
    selDigit = -1;
    savePrefs();
    if (!act.ok) setStatus("VFO ILLISIBLE : COMPAREZ AVEC LE POSTE", C_ROUGE);
    else if (splitOn) setStatus("\x01OK : " + jobCmd + " (Split actif)", C_VERT);
    else if (setsOk && memMode) setStatus("MODE CANAL (VFO AU 1ER RÉGLAGE)", C_AMBRE);
    else if ((va.ok && isUhf(va.f)) || (vb.ok && !isUhf(vb.f))) setStatus("VHF/UHF INVERSÉES (A/B AU 1ER RÉGLAGE)", C_AMBRE);
    else setStatus("\x01OK : " + jobCmd, C_VERT);       // pouce levé + « Connexion au poste »
    logf("Lu : ligne A %s, ligne B %s, SQL %d\n", va.ok ? "ok" : "illisible", vb.ok ? "ok" : "illisible", sqlUI);
    if (afterJob == AF_CHANS) {                       // Connexion : les mémoires ensuite
      afterJob = AF_NONE;
      needDraw = true;
      nextCmd = String("Mémoires du ") + (modele == M_QUANSHENG ? "Quansheng" : "Baofeng");
      startJob(J_READCH);
      return;
    }
  } else if (t == J_WRITE) {
    if (modele == M_QUANSHENG) describeK5(outK5Set);
    else { memcpy(lastSets, outSets, SET_AREA); haveSets = true; describeSets(outSets); }
    int b = bandOf(form);
    bandMem[b] = form; haveBand[b] = true;
    dirty = formVer != sentVer;
    if (dirty) autoAt = millis() + 300;            // modifié pendant le transfert : nouvel envoi
    savePrefs();
    sentForm = jobIn.act; sentSql = jobIn.sql; haveSent = true;
    if (jobIn.tot >= 0 && totDemande > 0 && jobIn.tot == totDemande / 15 - 1) totDemande = -1;   // TOT écrit
    if (sstvTxApres) { sstvTxApres = false; sstvTxAutoAt = millis() + 3000; }   // le poste redémarre : 3 s
    if (afterJob == AF_INV_ON) invOn = true;
    else if (afterJob == AF_INV_OFF) invOn = false;
    setStatus("\x01OK : " + jobCmd, C_VERT);
  } else if (t == J_READCH) {
    memcpy(mems, jobMems, sizeof(mems));
    memset(chDirty, 0, sizeof(chDirty)); chAutoAt = 0;   // la liste est celle du poste
    saveMems();
    buildMemList();
    memSel = -1; memTop = 0;
    setStatus(String(memN) + " CANAL(AUX) LU(S) DANS LE POSTE", C_VERT);
  } else if (t == J_WRITECH) {
    setStatus("MÉMOIRES ÉCRITES ET CONFIRMÉES", C_VERT);
  } else if (t == J_WRCHAN) {
    int n = 0; for (int i = 0; i < NB_CH; i++) n += jobChDirty[i];
    chRetry = 0;
    setStatus("\x01OK : " + jobCmd, C_VERT);
  } else if (t == J_TEST) {
    setStatus("TEST TERMINÉ");
  } else if (t == J_SPLIT) {
    if (modele == M_QUANSHENG) describeK5(outK5Set);
    else { memcpy(lastSets, outSets, SET_AREA); haveSets = true; describeSets(outSets); }
    splitSaved = outSaved;
    splitOn = jobIn.splitMode == 1;
    dirty = formVer != sentVer;
    if (dirty) autoAt = millis() + 300;
    if (!splitOn) changed();                          // fin du SPLIT : le VFO reçoit le réglage affiché
    savePrefs();
    haveSent = false;                                 // prochain envoi : réglage complet décrit
    setStatus("\x01OK : " + jobCmd, C_VERT);
  }
  afterJob = AF_NONE;
  needDraw = true;
}

// ---------------------------------------------------------------- dessin
static uint32_t statusT = 0;                // heure du dernier message (le bandeau agenda attend 10 s)
void setStatus(const String &s, uint16_t c) {
  // une même erreur répétée (nouveaux essais, poste absent) garde l'heure de sa première apparition :
  // le bandeau de l'agenda revient 10 s après elle au lieu d'être sans cesse repoussé
  static String errPrec; static uint32_t errT = 0;
  uint32_t t = millis();
  if (c == C_ROUGE) { if (s == errPrec) t = errT; else { errPrec = s; errT = t; } }
  status = s; statusCol = c; statusT = t; needDraw = true;
}

void addHit(int x, int y, int w, int h, int id, bool rep = false) {
  if (nHits < 160) hits[nHits++] = {(int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, id, rep};
}

static void satAppuiSuivre(bool down);           // k5sat.h
static int satAlarmeEtat();                      // k5page.h : alarme au lever d'un satellite
static void satAlarmeRegler(int sens);
static bool rfMenu = false;                      // panneau gain / AGC ouvert (k5page.h)
static int pressedId = -1;          // bouton sous le doigt (dessiné enfoncé)
static int tapX = 0, tapY = 0;      // dernier point touché

void btn(int x, int y, int w, int h, const char *lbl, int id, bool sel = false, bool rep = false, bool off = false, int s = 2) {
  button(x, y, w, h, lbl, sel, off, s, id == pressedId);
  addHit(x, y, w, h, id, rep);
}

// identifiants des zones tactiles
enum {
  B_DOWN = 1, B_UP, B_STEP, B_PAD, B_VU, B_INV, B_SQLM, B_SQLP, B_MODE, B_OFF, B_POW, B_WIDTH, B_TOMEM,
  B_TXL, B_TXR, B_RXL, B_RXR, B_INFO, B_READ, B_IMPORT, B_CONNECT, B_PASS, B_PASS_STOP, B_PTT, B_WRITE, B_MEMS, B_LINEA, B_LINEB,
  B_BACK, B_PGUP, B_PGDN, B_TORADIO, B_TOVFO, B_DEL, B_RDCH, B_WRCH, B_SCANALL,
  B_DLG_YES, B_DLG_NO, B_PAD_OK, B_PAD_CANCEL, B_PAD_BS,
  B_RELM, B_RELP, B_DD_OFF, B_DD_STEP, B_DD_POW, B_DD_MOD, B_DDCLOSE, B_OUTILS, B_APRS, B_SSTV,
  B_SPLIT, B_SPLITTX, B_DD_SQL, B_SLIDER, B_DD_MODELE, B_DD_VIT,
  B_ED_NOM, B_ED_RX, B_ED_TX, B_ED_SIMPLEX, B_ED_RXONLY, B_ED_SHM, B_ED_SHP, B_ED_OFF, B_ED_TXL, B_ED_TXR, B_ED_RXL, B_ED_RXR,
  B_ED_HIGH, B_ED_LOW, B_ED_WFM, B_ED_NFM, B_ED_SCAN, B_ED_OK, B_ED_CANCEL,
  B_KB_BS, B_KB_OK, B_KB_CANCEL, B_KB_SPACE,
  B_DDOPT = 80,           // + n° d'option de la liste ouverte
  B_DIGIT = 100,          // + index du chiffre
  B_PADKEY = 200,         // + caractère
  B_MEMROW = 300,         // + canal
  B_MEMSCAN = 500,        // + canal
  B_KBKEY = 900,          // + caractère du clavier (nom du canal)
  B_MINIKEY = 700,        // + chiffre ('0'..'9') du petit pavé
  B_CLK_UP = 1200,        // + champ (0 jour … 5 secondes) : réglage de l'horloge
  B_CLK_DN = 1210,
  B_CLK_OK = 1220, B_CLK_CANCEL, B_CLK_SET, B_CLK_NTP,
  B_TONE = 1300,          // + 0 (aucun) … 50 : choix du ton CTCSS dans la grille
  B_TONE_CANCEL = 1360, B_DD_CTX, B_DD_CRX, B_CLOCK, B_CALL, B_LOC, B_VILLE, B_VILLE_AUTO, B_AU_TX, B_AU_PTT, B_AU_MOINS, B_AU_PLUS, B_APRS_RX, B_APRS_BAL, B_APRS_TX, B_APRS_AUDIO, B_APRS_MODE, B_APRS_CARTE, B_CARTE_MOINS, B_CARTE_PLUS, B_CARTE_LISTE, B_APRS_HAUT, B_APRS_BAS, B_CARTE_ZONE, B_SSTV_MODE, B_SSTV_RX, B_SSTV_EFF, B_1750, B_REGL, B_SSTV_TX, B_SSTV_MM, B_SSTV_MP, B_SSTV_IM, B_SSTV_IP, B_REGL_AUDIO, B_CARTE_DET, B_APRS_FREQ, B_SSTV_FREQ, B_AU_F = 1400, B_APRS_L0 = 1460, B_RG_M = 1900, B_RG_P = 1930,
  B_RTTY = 1500, B_RTTY_TX, B_RTTY_FREQ, B_RTTY_EFF, B_RTTY_MSG, B_SSTV_BAL, B_RTTY_CFG, B_METEO, B_METEO_MAJ, B_AGENDA_MAJ, B_METEO_HOR, B_GRAPHE, B_GR_MAJ, B_GR_H0, B_GR_H1, B_GR_H2, B_GR_H3, B_RG_WSSID, B_RG_WPASS, B_KB_MIN, B_KB_SYM, B_SSTV_IMG, B_SMETRE, B_ED_TXV, B_ED_RXV, B_RTTY_S0, B_RTTY_S1, B_RTTY_S2, B_RTTY_S3, B_RTTY_COR, B_APRS_DEPS, B_DEP_EFF, B_DEP_CARTE, B_DEP_MOINS, B_DEP_PLUS, B_DEP_ENV, B_DEP_ZONE, B_DEP_FOND, B_DEP_TRI, B_APRS_MSG, B_APRS_DEST, B_APRS_ENV, B_DL_HAUT, B_DL_BAS, B_DL_DEPS, B_DEP_LISTE, B_APRS_PUIS, B_SAT, B_SAT_SUIVI, B_SAT_PREC, B_SAT_SUIV, B_SAT_ARMER, B_SAT_TLE, B_APRS_EFF, B_DEP_COURBE, B_CRB_DUREE, B_SCAN, B_RG_T0, B_RG_T1, B_RG_T2, B_RG_T3, B_RG_WRELANCE, B_RG_WSECRETS, B_FICHE_CARTE, B_RG_VREF, B_RG_VBAT, B_FICHE_EFFTRK, B_SAT_VUE, B_SAT_LISTE, B_SAT_FILTRE, B_RG_IGON, B_RG_IGBAL, B_RG_IGRELANCE, B_RG_IGRAYM, B_RG_IGRAYP, B_RG_IGVOIR, B_AFF_OUVRIR, B_AFF_0, B_AFF_7 = B_AFF_0 + 7, B_RG_ALT, B_PROP, B_FICHE_SUIVRE, B_PROP_LISTE, B_PROP_RETIRER, B_PROP_SEUIL, B_PROP_COURRIEL, B_PROP_TOUS, B_PROP_EFFACER, B_SAT_PTT, B_SAT_B1750, B_SAT_ACC0, B_SAT_ACC4 = B_SAT_ACC0 + 4, B_SAT_ISS, B_SAT_ISSF, B_SAT_ISSA, B_SAT_ISS0, B_SAT_ISS9 = B_SAT_ISS0 + 15, B_SPEC, B_SP_MARCHE, B_SP_CG, B_SP_CD, B_SP_CPOSTE, B_SP_PLM, B_SP_PLP, B_SP_PAS, B_SP_BW, B_SP_VIT, B_SP_MAX, B_SP_CENTRER, B_SP_REGLER, B_SP_ZONE, B_RF, B_RF_AGC, B_RF_FERME, B_RF_A0, B_RF_A3 = B_RF_A0 + 3, B_RF_G0, B_RF_G3 = B_RF_G0 + 3, B_FT8, B_FT8_MARCHE, B_FT8_BANDE, B_FT8_EFF, B_FT8_CARTE, B_FT8_ZM, B_FT8_ZP, B_FT8_ZONE, B_FT8_FOND, B_FT8_LISTE,
  B_DEP_L0 = 1800,        // + ligne de la liste de droite (page Départements)
  B_SAT_L0 = 2100,        // + ligne de la liste des satellites (page SAT)
  B_PROP_L0 = 2200,       // + ligne de la liste du suivi de propagation
  B_PROP_W0 = 2220,       // + fenêtre de la courbe (1 h … 1 mois)
};

static void fmtFreqStr(uint32_t f, char *out) {
  sprintf(out, "%03lu.%03lu.%02lu", (unsigned long)(f / 100000), (unsigned long)((f / 100) % 1000), (unsigned long)(f % 100));
}

static void toneShort(uint16_t v, char *out) {
  if (v == 0 || v == 0xFFFF) strcpy(out, "\xE2\x80\x93");   // « – » : aucun
  else if (v >= 0x258) sprintf(out, "%u.%u", v / 10, v % 10);
  else strcpy(out, "DCS");
}

// message d'état en minuscules accentuées (sigles conservés)
static String niceStatus(const String &u) {
  static const char *KEEP[] = {"VFO", "UHF", "VHF", "SQL", "INV", "OK", "A", "B", "CTCSS", "TX", "RX", "ACK", "UART2", "PC", "VOX", "TOT", "JSON", "OTA", "WFM", "NFM", nullptr};
  String out, word;
  bool first = true;
  auto flush = [&]() {
    if (!word.length()) return;
    bool keep = false;
    for (int i = 0; KEEP[i]; i++) if (word == KEEP[i]) keep = true;
    if (word == "MHZ") { out += "MHz"; word = ""; first = false; return; }
    if (word == "KHZ") { out += "kHz"; word = ""; first = false; return; }
    if (!keep) {
      String w = word; w.toLowerCase();
      // é, è, ê, à… : les majuscules accentuées UTF-8 (C3 8x) deviennent minuscules (C3 Ax)
      for (unsigned i = 0; i + 1 < w.length(); i++)
        if ((uint8_t)w[i] == 0xC3 && (uint8_t)w[i + 1] >= 0x80 && (uint8_t)w[i + 1] < 0xA0) w.setCharAt(i + 1, w[i + 1] + 0x20);
      if (first && w.length()) {
        if ((uint8_t)w[0] == 0xC3 && w.length() > 1 && (uint8_t)w[1] >= 0xA0) w.setCharAt(1, w[1] - 0x20);
        else w.setCharAt(0, toupper(w[0]));
      }
      out += w;
    } else out += word;
    word = ""; first = false;
  };
  for (unsigned i = 0; i < u.length(); i++) {
    char c = u[i];
    if (c == ' ' || c == '(' || c == ')' || c == ':' || c == ',' || c == '-' || c == '.' || c == '\'' || c == '/' || c == '?' || c == '!') {
      flush(); out += c;
      if (c == '.' || c == '?' || c == '!') first = true;           // nouvelle phrase
    }
    else word += c;
  }
  flush();
  return out;
}

// une ligne de l'afficheur ; renvoie la hauteur utilisée
// hors bande amateur : affichage rouge clignotant (la fréquence reste permise)
static uint32_t blinkSeen = 0;                    // dernier affichage d'un élément clignotant
static bool blinkPhase() { blinkSeen = millis(); return (millis() / 400) % 2 == 0; }
static uint16_t hamCol(uint16_t normal, bool out) { return out ? (blinkPhase() ? C_ROUGE : RGB(0x5A1A16)) : normal; }

static int drawLine(const Vfo &v, bool known, int band, bool active, int y) {
  int h = active ? 62 : 38;
  if (!drawDynamic()) return h + (active ? 34 : 26);
  bool horsHam = known && v.ok && (!hamBand(v.f) || !hamBand(splitOn && active ? splitTx : txFreq(v)));
  uint16_t col = hamCol(active ? C_AMBRE : C_AMBRE2, horsHam);
  int cy = y + h / 2;
  if (active) triangle(24, cy, 22, C_AMBRE);
  rrectLine(52, cy - 17, 34, 34, 8, 2, col);
  textC(52, cy - 17, 34, 34, band ? "B" : "A", 3, col);
  char fs[16];
  bool emis = active && txOn && known && v.ok;          // en émission : fréquence émise (décalage compris)
  if (emis) col = RGB(0xFF6A55);
  if (known && v.ok) fmtFreqStr(emis ? (splitOn ? splitTx : txFreq(v)) : v.f, fs); else strcpy(fs, "---.---.--");
  int xs[10], ws[10];
  int fw = freq7(102, y, h, fs, col, xs, ws, active);
  if (active) {
    for (int i = 0; i < 10; i++) {                        // positions des chiffres (pour le toucher)
      digitX0[i] = xs[i]; digitX1[i] = xs[i] + ws[i];
      if (fs[i] == '.') continue;
      if (i == selDigit && PLACE10[i] && drawDynamic()) rrect(xs[i] + 6, y + h + 5, ws[i] - 10, 4, 2, 0xFFB224);   // chiffre choisi
      addHit(xs[i], y - 6, ws[i], h + 12, B_DIGIT + i);
    }
  }
  text(102 + fw + 10, y + h - fontCap(active ? 3 : 2), "MHz", active ? 3 : 2, emis ? col : C_AMBRE2);
  if (!active) addHit(14, y - 6, 580, h + 26, band ? B_LINEB : B_LINEA);
  // infos sous la fréquence
  char info[120] = "", t1[12], t2[12];
  if (horsHam && known && v.ok && hamBand(v.f)) {       // réception dans la bande, émission en dehors (décalage)
    char ft[16]; fmtMhz(splitOn && active ? splitTx : txFreq(v), ft); ft[9] = 0;
    sprintf(info, "TX %s HORS BANDE  \xC2\xB7  ", ft);
  } else if (horsHam) strcpy(info, "HORS BANDE  \xC2\xB7  ");
  if (known && v.ok) {
    char *ip = info + strlen(info);
    if (splitOn && active) { char f[16]; fmtMhz(splitTx, f); f[9] = 0; sprintf(ip, "Split : TX %s", f); }
    else if (v.sftd) sprintf(ip, "Décal. %s%lu.%03lu", v.sftd == 1 ? "+" : "\xE2\x88\x92", (unsigned long)(v.off / 1000), (unsigned long)(v.off % 1000));
    else strcpy(ip, "Simplex");
    toneShort(v.tx, t1); toneShort(v.rx, t2);
    sprintf(info + strlen(info), "  \xC2\xB7  CTCSS %s / %s", t1, t2);
    if (!horsHam) sprintf(info + strlen(info), "  \xC2\xB7  %s  \xC2\xB7  %s", v.low ? "Low" : "High", v.narrow ? "NFM" : "WFM");
  }
  int isz = band == 1 && 102 + textWidth(info, 2) > 440 ? 1 : 2;   // ligne B : laisser la place au S-mètre
  text(102, y + h + (active ? 14 : 9), info, isz, horsHam ? hamCol(C_AMBRE2, true) : active ? C_AMBRE2 : RGB(0x7A5716));
  return h + (active ? 34 : 26);
}

static const char *jobName(JobType t) {
  if (t == J_K5_SAUVER) return "Sauvegarde de l'EEPROM";
  if (t == J_K5_RESTAURER) return "Restauration de l'EEPROM";
  if (t == J_K5_FLASHER) return "Programmation du firmware";
  return t == J_READ ? "Lecture du poste" : t == J_WRITE ? "Envoi au poste" : t == J_READCH ? "Lecture des canaux" : t == J_TEST ? "Test alternat" : t == J_SPLIT ? "SPLIT" : t == J_WRCHAN ? "Écriture du canal" : "Écriture des canaux";
}

// en-tête : titre de la page à gauche, Quansheng au centre, indicatif et version à droite
static void drawHeader(const char *title, const char *sub = nullptr) {
  if (!drawDynamic()) return;
  if (title && *title) {
    int sz = textWidth(title, 3) > 230 ? 2 : 3;     // titre long (liste des mémoires) : plus petit
    text(18, sz == 3 ? 11 : 15, title, sz, C_AMBRE);
  } else {
    char h[12]; heureTexte(h, sizeof(h));
    if (h[0]) {                                     // date puis heure, même taille
      time_t now = time(nullptr); struct tm lt; localtime_r(&now, &lt);
      char d[12]; strftime(d, sizeof(d), "%d/%m/%Y", &lt);
      text(18, 15, d, 2, RGB(0x9AA0A8));
      text(18 + textWidth(d, 2) + 12, 15, h, 2, C_AMBRE2);
      addHit(8, 2, textWidth(d, 2) + 12 + textWidth(h, 2) + 20, 40, B_CLOCK);   // appui long : horloge à aiguilles
    }
  }
  const char *nom = "Quansheng";                 // « Quansheng_ESP32 » est trop long pour le centre de l'en-tête
  int wn = textWidth(nom, 3), wv = textWidth(APP_TITRE, 2), x = (LCD_W - wn - 12 - wv) / 2;
  text(x, 11, nom, 3, C_AMBRE);
  text(x + wn + 12, 15, APP_TITRE, 2, C_AMBRE2);
  int xc = LCD_W - 16 - textWidth(APP_CALL, 2);
  text(xc, 15, APP_CALL, 2, RGB(0x9AA0A8));
  text(xc - 14 - textWidth(gLoc, 2), 15, gLoc, 2, RGB(0x9AA0A8));   // locator (QRA) puis indicatif, sur toutes les pages
}

// barre de messages (bas de l'écran) : message, barre de progression pendant un échange, émission
static bool agDefile = false;                // bandeau agenda en défilement : barre redessinée souvent
static bool posteAlerte() { return !form.ok || busy(); }   // triangle d'alerte de la barre de messages
static void poucePic(int x, int cy, bool bas = false) {   // pouce levé vert (réussi) ou baissé rouge (échec)
  uint32_t c = bas ? 0xF0564A : 0x46D483;
  auto Q = [&](int dx, int dy, int w, int h, int r) { rrect(x + dx, bas ? cy - dy - h : cy + dy, w, h, r, c); };
  Q(0, -2, 6, 13, 2);                                  // manchette
  Q(8, -2, 15, 13, 3);                                 // main
  Q(10, -13, 6, 13, 3);                                // pouce
  for (int k = 0; k < 2; k++) fillRectA(x + 10, bas ? cy - 3 - 4 * k : cy + 2 + 4 * k, 13, 1, RGB(0x0B0D10), 255);   // doigts
}
static void triangleAlerte(int y, int h) {             // à gauche de la barre, clignotant (500 ms)
  if (!((millis() / 500) % 2)) return;
  float cy = y + h / 2.0f;
  triAA(12, cy + 11, 40, cy + 11, 26, cy - 13, RGB(0xFFC400));
  fillRectA(24, (int)cy - 6, 4, 10, RGB(0x101010), 255); fillRectA(24, (int)cy + 6, 4, 3, RGB(0x101010), 255);
}
static void drawMsgBar() {
  if (!drawDynamic()) return;
  const int y = MSG_Y, h = MSG_H;
  fillRectA(0, y, LCD_W, h, RGB(0x0B0D10), 255);
  fillRectA(0, y, LCD_W, 1, RGB(0x2A2F37), 255);
  int right = LCD_W - 10;
  if (dirty && page == P_VFO && !busy()) {          // pas encore reçu par le poste : toucher pour renvoyer
    int w = textWidth("Modifié", 2) + 24;
    rrect(right - w, y + 3, w, h - 6, 11, 0x3A2A0C);
    textC(right - w, y + 3, w, h - 6, "Modifié", 2, C_AMBRE);
    addHit(right - w - 10, y - 4, w + 20, h + 4, B_WRITE);
    right -= w + 10;
  }
  if (busy() || connAttente) {                    // commande envoyée, étape, % (triangle d'alerte à gauche)
    triangleAlerte(y, h);
    int x = 48, pct = constrain((int)progPct, 0, 100), ty = y + (h - fontCap(2)) / 2;
    char pc[8]; snprintf(pc, sizeof(pc), "%d %%", pct);
    text(x, ty, pc, 2, C_AMBRE);                       // pourcentage juste après le triangle
    int xc = x + textWidth("100 %", 2) + 16, wc = right - xc;
    String c = jobCmd, l = c;                          // puis la commande envoyée (mode, fréquence…)
    while (c.length() > 4 && textWidth(l.c_str(), 2) > wc) { c.remove(c.length() - 1); l = c + "\xE2\x80\xA6"; }
    text(xc, ty, l.c_str(), 2, C_TEXTE);
    fillRectA(x, y + h - 4, right - x, 2, RGB(0x2A2F37), 255);   // fin trait de progression
    fillRectA(x, y + h - 4, (right - x) * pct / 100, 2, RGB(0xFFC85A), 255);
    return;
  }
  // bandeau agenda : page principale, sans émission ni message récent ; défile s'il est trop long
  agDefile = false;
  if (page == P_VFO && !txOn && !posteAlerte() && (!status.length() || millis() - statusT > 10000)) {
    String ag = AGENDA_ACTIF ? agendaTexte() : String("");
    if (ag.length()) {
      const char *lbl = "Agenda";
      int lw = textWidth(lbl, 2) + 22, x0 = 8 + lw + 10, room = right - 8 - x0, ty = y + (h - fontCap(2)) / 2;
      int tw = textWidth(ag.c_str(), 2);
      if (tw <= room) text(x0, ty, ag.c_str(), 2, C_TEXTE);
      else {                                           // défilement continu, 40 pixels par seconde
        const int GAP = 80;
        int off = (millis() / 25) % (tw + GAP);
        text(x0 - off, ty, ag.c_str(), 2, C_TEXTE);
        text(x0 - off + tw + GAP, ty, ag.c_str(), 2, C_TEXTE);
        fillRect(0, y + 1, x0 - 4, h - 1, RGB(0x0B0D10));                  // bords masqués
        fillRect(right - 8, y + 1, LCD_W - right + 8, h - 1, RGB(0x0B0D10));
        agDefile = true;
      }
      rrect(8, y + 3, lw, h - 6, 11, 0x0E3A4A);
      textC(8, y + 3, lw, h - 6, lbl, 2, RGB(0x7FD3F0));
      if (dirty && !busy()) {                         // « Modifié » redessiné par-dessus le masque
        int w = textWidth("Modifié", 2) + 24, r0 = LCD_W - 10;
        rrect(r0 - w, y + 3, w, h - 6, 11, 0x3A2A0C);
        textC(r0 - w, y + 3, w, h - 6, "Modifié", 2, C_AMBRE);
      }
      return;
    }
  }
  if (page == P_DEPS && !txOn && millis() - statusT > 6000) return;   // départements : pas de message permanent en bas
  String st;
  uint16_t col = statusCol;
  if (txOn) {
    char b[64];
    snprintf(b, sizeof(b), "ÉMISSION  %lu s   (coupure automatique à %lu s)", (unsigned long)((millis() - txT0) / 1000), (unsigned long)(TOT_MS / 1000));
    st = b; col = C_ROUGE;
  } else st = status.length() && (status[0] == 1 || status[0] == 2) ? status.substring(1) : niceStatus(status);
  bool pouceBas = !txOn && status.length() && status[0] == 2;   // échec d'un échange avec le poste
  if (pouceBas) col = C_ROUGE;
  int room = right - (posteAlerte() ? 48 : 16);
  while (st.length() && textWidth(st.c_str(), 2) > room) {           // trop long : on ôte la fin, proprement
    int sep = st.lastIndexOf("  \xC2\xB7  ");
    if (sep > 8) st = st.substring(0, sep);
    else {
      if (st.endsWith("\xE2\x80\xA6")) st.remove(st.length() - 3);
      while (st.length() && ((uint8_t)st[st.length() - 1] & 0xC0) == 0x80) st.remove(st.length() - 1);   // UTF-8 entier
      st.remove(st.length() - 1); st += "\xE2\x80\xA6";
    }
  }
  int tx0 = 16;
  bool pouce = false;                                  // « OK » (« OK : … », « Lecture OK »…) remplacé par un pouce levé
  if (!txOn && !pouceBas) {
    for (int i = st.indexOf("OK"); i >= 0; i = st.indexOf("OK", i + 1)) {
      char a = i ? st[i - 1] : ' ', b = i + 2 < (int)st.length() ? st[i + 2] : ' ';
      if (isalnum((uint8_t)a) || isalnum((uint8_t)b)) continue;   // « OK » seul, pas dans un mot
      int j = i + 2;
      while (j < (int)st.length() && (st[j] == ' ' || st[j] == ':')) j++;
      st = st.substring(0, i) + st.substring(j); st.trim();
      pouce = true; break;
    }
  }
  if (posteAlerte()) {                                 // poste pas encore lu, ou échange en cours avec lui
    tx0 = 48;
    triangleAlerte(y, h);
  }
  if (pouce || pouceBas) {                             // pouce à la fin du message : place gardée pour lui
    while (st.length() > 3 && textWidth(st.c_str(), 2) > right - tx0 - 40) {
      if (st.endsWith("\xE2\x80\xA6")) st.remove(st.length() - 3);
      while (st.length() && ((uint8_t)st[st.length() - 1] & 0xC0) == 0x80) st.remove(st.length() - 1);
      st.remove(st.length() - 1); st += "\xE2\x80\xA6";
    }
  }
  text(tx0, y + (h - fontCap(2)) / 2, st.c_str(), 2, col);
  if (pouce || pouceBas) poucePic(tx0 + textWidth(st.c_str(), 2) + 12, y + h / 2, pouceBas);
}

// bouton coloré, enfoncé sous le doigt : vert (RX), rouge (TX), bleu (fonction active) ou jaune-orangé (comme le titre Quansheng)
enum { BT_VERT, BT_ROUGE, BT_AMBRE, BT_BLEU };
static void colorBtn(int x, int y, int w, int h, const char *label, int id, int coul, int sz = 2) {
  addHit(x, y, w, h, id);
  if (!drawDynamic()) return;
  bool pr = pressedId == id;
  if (coul == BT_ROUGE) key3d(x, y, w, h, 10, 0xF0564A, 0xB0261C, 0x5E0E09, 0xFF9C92, pr);
  else if (coul == BT_AMBRE) key3d(x, y, w, h, 10, 0xFFC85A, 0xE8930F, 0x9A5A04, 0xFFE9B8, pr);
  else if (coul == BT_BLEU) key3d(x, y, w, h, 10, 0x4A90E8, 0x1F5FB8, 0x0E3366, 0xA8CCFF, pr);
  else key3d(x, y, w, h, 10, 0x4CB85A, 0x237A30, 0x124A19, 0x9BE6A3, pr);
  textC(x, y + (pr ? 2 : -2), w, h, label, sz, coul == BT_AMBRE ? RGB(0x2A1A02) : RGB(0xFFFFFF));
}

// bouton d'alternat : bleu « RX » au repos, rouge « TX » en émission
// alternat : bleu « RX » / rouge « TX » ; jaune-orangé « VFO » en mode APRS, SSTV, RTTY ou SAT (un appui en sort)
static void drawPttButton(int x, int y, int w, int h) {
  if (aprsMode || sstvMode || rttyMode || satActif()) colorBtn(x, y, w, h, "VFO", B_PTT, BT_AMBRE);   // retour au fonctionnement normal (VFO)
  else colorBtn(x, y, w, h, txOn ? "TX" : "RX", B_PTT, txOn ? BT_ROUGE : BT_BLEU, 3);
}
// RX/TX en mode APRS ou SSTV : retour en phonie (réglage d'origine), sans passer en émission
static bool pttQuitteMode() {
  if (aprsMode) { aprsModeBascule(); return true; }
  if (sstvMode) { sstvModeBascule(); return true; }
  if (rttyMode) { rttyModeBascule(); return true; }
  if (satActif()) { satQuitter(); return true; }
  return false;
}

static void drawMiniPad();

// cadre de regroupement : fond légèrement creusé, bord fin, titre à gauche
// cadre de regroupement en relief : plaque surélevée (ombre, dégradé, arête éclairée), titre à gauche
static void groupBox(int x, int y, int w, int h, const char *label) {
  if (drawStatic()) {
    softShadow(x, y, w, h, 12, 4);
    rrect(x, y, w, h, 12, 0x08090C);
    rrectGrad(x + 1, y + 1, w - 2, h - 2, 11, 0x353B44, 0x1E2227);
    rrectGrad(x + 2, y + 2, w - 4, h / 2, 10, 0x4A515C, 0x353B44, 60);   // reflet
  }
  text(x + 12, y + (h - fontCap(2)) / 2, label, 2, RGB(0xB8BEC6));
}

// liste déroulante : case creusée avec la valeur et ▼ ; la toucher ouvre la liste
static int ddOpen = 0, ddX = 0, ddY = 0, ddW = 0;     // liste ouverte (identifiant) et position
static void edValue(int x, int y, int w, int h, const char *v, int id, uint16_t col = C_AMBRE) {
  insetBox(x, y, w, h, true);
  textC(x, y, w, h, v, 3, col);
  addHit(x, y, w, h, id);
}
static void dropBox(int x, int y, int w, int h, const char *val, int id, bool off = false) {
  insetBox(x, y, w, h);
  if (drawDynamic()) {
    int pad = w < 90 ? 8 : 12;                       // case étroite : marges réduites
    text(x + pad, y + (h - fontCap(2)) / 2, val, 2, off ? RGB(0x5A616B) : C_AMBRE);
    float cx = x + w - (w < 90 ? 12 : 16), cy = y + h / 2.0f;
    triAA(cx - 6, cy - 3, cx + 6, cy - 3, cx, cy + 4, off ? RGB(0x5A616B) : C_GRIS);
  }
  if (!off) addHit(x, y, w, h, id);
  if (ddOpen == id) { ddX = x; ddY = y; ddW = w; }
}

static const uint32_t OFFS[] = {600, 1000, 1600, 5000, 7600, 9400};   // écarts relais (kHz)

static const char *MODELES[2] = {"Baofeng UV-5R / RT5R", "Quansheng UV-K5(8)"};
static const uint32_t VITESSES[4] = {4800, 9600, 19200, 38400};

static int ddCount(int id) { return id == B_DD_OFF ? 6 : id == B_DD_STEP ? NB_STEPS : id == B_DD_SQL ? 10 : id == B_DD_VIT ? 4 : 2; }
static void ddLabel(int id, int k, char *out) {
  if (id == B_DD_MODELE) { strcpy(out, MODELES[k]); return; }
  if (id == B_DD_VIT) { sprintf(out, "%lu bauds", (unsigned long)VITESSES[k]); return; }
  if (id == B_DD_OFF) sprintf(out, "%lu,%03lu MHz", (unsigned long)(OFFS[k] / 1000), (unsigned long)(OFFS[k] % 1000));
  else if (id == B_DD_STEP) strcpy(out, STEP_LBL[k]);
  else if (id == B_DD_POW) strcpy(out, k ? "Low" : "High");
  else if (id == B_DD_SQL) sprintf(out, "%d", k);
  else strcpy(out, k ? "NFM" : "WFM");
}
static bool ddCurrent(int id, int k) {
  if (id == B_DD_MODELE) return modele == k;
  if (id == B_DD_VIT) return radioBaud == VITESSES[k];
  if (id == B_DD_OFF) return form.off == OFFS[k];
  if (id == B_DD_STEP) return selDigit < 0 && stepIdx == k;
  if (id == B_DD_POW) return form.low == (k == 1);
  if (id == B_DD_SQL) return sqlUI == k;
  return form.narrow == (k == 1);
}

static void drawDropList() {                          // liste ouverte, au-dessus (ou au-dessous) de la case
  int n = ddCount(ddOpen), cols = n > 7 ? 2 : 1, rows = (n + cols - 1) / cols, ih = 44;
  int iw = cols > 1 ? 90 : max(ddW, 150), w = cols * iw + 12, h = rows * ih + 12;
  int x = min(ddX, LCD_W - 8 - w), y = ddY - h - 6;
  if (y < 46) y = ddY + 46;
  if (y + h > LCD_H - 4) y = LCD_H - 4 - h;
  addHit(0, 0, LCD_W, LCD_H, B_DDCLOSE);              // toucher ailleurs : fermer
  softShadow(x, y, w, h, 12, 6);
  rrectGrad(x, y, w, h, 12, 0x2E333B, 0x1A1D22);
  rrectLine(x, y, w, h, 12, 1, RGB(0x6A717C), 150);
  for (int k = 0; k < n; k++) {
    char l[24];
    ddLabel(ddOpen, k, l);
    int ix = x + 6 + (k / rows) * iw, iy = y + 6 + (k % rows) * ih;
    bool cur = ddCurrent(ddOpen, k);
    if (cur) rrect(ix, iy + 2, iw, ih - 4, 8, 0x3A2A0C);
    text(ix + 12, iy + (ih - fontCap(2)) / 2, l, 2, cur ? C_AMBRE : C_TEXTE);
    addHit(ix, iy, iw, ih, B_DDOPT + k);
  }
}

// ---------------------------------------------------------------- choix du poste et de la vitesse
static uint32_t vitesseDefaut(int m) { return m == M_QUANSHENG ? 38400 : 9600; }
static const char *vitesseCle(int m) { return m == M_QUANSHENG ? "vitQ" : "vitB"; }

static void setVitesse(uint32_t v) {
  if (busy() || v == radioBaud) return;
  radioBaud = v;
  prefs.putUInt(vitesseCle(modele), v);
  Radio.updateBaudRate(v);
  logf("Vitesse de la liaison : %lu bauds.\n", (unsigned long)v);
  setStatus("\x01Vitesse : " + String((unsigned long)v) + " bauds", C_VERT);
  if (modele == M_BAOFENG && v != 9600) setStatus("\x01Vitesse : " + String((unsigned long)v) + " bauds (le Baofeng attend 9600)", C_AMBRE);
}

static void setModele(int m) {
  if (busy() || m == modele) return;
  if (memsPending) { memsPending = false; saveMemories(); }    // mémoires du poste précédent
  modele = m;
  prefs.putInt("modele", m);
  radioBaud = prefs.getUInt(vitesseCle(m), vitesseDefaut(m));
  Radio.updateBaudRate(radioBaud);
  String err;
  if (!loadMemories(err)) logf("%s illisible : %s\n", memFile() + 1, err.c_str());
  buildMemList(); memSel = -1; memTop = 0;
  memset(chDirty, 0, sizeof(chDirty)); chAutoAt = 0;
  splitOn = false; splitSaved = SplitSaved(); invOn = false;
  dirty = false; autoAt = 0; sentVer = formVer;               // rien de l'ancien poste n'est envoyé au nouveau
  for (auto &b : bandMem) b.haveRaw = false;                    // octets d'origine propres à chaque poste
  form.haveRaw = false;
  radioFw[0] = 0; k5Fw[0] = 0; nInfo = 0; radioRead = false; haveSent = false;
  savePrefs();
  logf("Poste choisi : %s, %lu bauds, %d mémoire(s).\n", MODELES[m], (unsigned long)radioBaud, memCount());
  setStatus(String("\x01") + MODELES[m] + " choisi : touchez Connexion", C_AMBRE);
}

// Connexion : réglages puis mémoires du poste choisi
static void doConnect() {
  readTries = 3; bootRetryAt = 0;
  nextCmd = "Connexion au poste";
  page = P_VFO;
  startJob(J_READ, AF_CHANS);
}

static void ddSelect(int k) {
  int id = ddOpen;
  ddOpen = 0;
  if (id == B_DD_MODELE || id == B_DD_VIT) {
    if (busy()) {                                     // échange en cours (ex. lecture du démarrage) : arrêté d'abord
      if (id == B_DD_MODELE) { if (k != modele) pendModele = k; } else if (VITESSES[k] != radioBaud) pendVit = VITESSES[k];
      if (pendModele >= 0 || pendVit) { radioCancel = true; readTries = 3; bootRetryAt = 0; setStatus("ARRÊT DE L'ÉCHANGE EN COURS…", C_AMBRE); }
      return;
    }
    readTries = 3; bootRetryAt = 0;                   // plus de nouvel essai automatique
    if (id == B_DD_MODELE) setModele(k); else setVitesse(VITESSES[k]);
    return;
  }
  if (id == B_DD_OFF) { form.off = OFFS[k]; changed(); }
  else if (id == B_DD_STEP) { selDigit = -1; stepIdx = k; savePrefs(); applyStepToRadio(); }
  else if (id == B_DD_POW) { if (form.low != (k == 1)) { form.low = k == 1; changed(); } }
  else if (id == B_DD_MOD) { if (form.narrow != (k == 1)) { form.narrow = k == 1; changed(); } }
  else if (id == B_DD_SQL) {
    if (sqlUI != k) { sqlUI = k; changed(); }
    if (sqlUI == 0 && modele == M_BAOFENG) setStatus("SQL 0 : SOUFFLE SUR LA LIAISON, BAISSEZ LE VOLUME", C_AMBRE);
  }
}

static void drawOutilsPage() {
  drawHeader("Outils");
  lcdFrame(6, 44, 788, 354);
  // choix du poste et de la vitesse de la liaison (même câble, même interface électrique)
  groupBox(18, 56, 452, 52, "Poste");
  dropBox(102, 62, 360, 40, MODELES[pendModele >= 0 ? pendModele : modele], B_DD_MODELE);
  groupBox(478, 56, 304, 52, "Vitesse");
  char vb[20]; sprintf(vb, "%lu bauds", (unsigned long)(pendVit ? pendVit : radioBaud));
  dropBox(574, 62, 200, 40, vb, B_DD_VIT);
  // date et heure : affichage, réglage à la main, mise à l'heure par Internet
  groupBox(18, 116, 764, 52, "Heure");
  {
    char hl[64];
    if (heureConnue()) {
      time_t now = time(nullptr); struct tm lt, ut; localtime_r(&now, &lt); gmtime_r(&now, &ut);
      char a[24], b[8]; strftime(a, sizeof(a), "%d/%m/%Y  %H:%M:%S", &lt); strftime(b, sizeof(b), "%H:%M", &ut);
      snprintf(hl, sizeof(hl), "%s   UTC %s", a, b);
    } else strcpy(hl, "inconnue");
    insetBox(100, 122, 360, 40, true);
    textC(100, 122, 360, 40, hl, 2, heureConnue() ? C_AMBRE : C_GRIS);
    const char *src = heureSrc == H_NTP ? "NTP" : heureSrc == H_RTC ? (rtcPresent ? "horloge" : "manuel") : "\xE2\x80\x93";
    textC(464, 122, 84, 40, src, 2, C_GRIS);
  }
  btn(552, 121, 110, 42, "Régler", B_CLK_SET);
  btn(668, 121, 108, 42, "NTP", B_CLK_NTP, false, false, WiFi.status() != WL_CONNECTED);
  // station : indicatif et QRA locator (position de la météo)
  groupBox(18, 176, 764, 52, "Station");
  text(118, 182 + (40 - fontCap(2)) / 2, "Indicatif", 2, C_GRIS);
  if (drawDynamic()) edValue(214, 182, 210, 40, gCall, B_CALL); else addHit(214, 182, 210, 40, B_CALL);
  text(446, 182 + (40 - fontCap(2)) / 2, "Locator", 2, C_GRIS);
  if (drawDynamic()) edValue(530, 182, 244, 40, gLoc, B_LOC); else addHit(530, 182, 244, 40, B_LOC);
  // météo : commune saisie (sinon ville la plus proche du locator, cherchée automatiquement)
  groupBox(18, 236, 764, 52, "Météo");
  text(118, 242 + (40 - fontCap(2)) / 2, "Commune", 2, C_GRIS);
  if (drawDynamic()) {
    insetBox(214, 242, 410, 40, true);
    const char *vs = villeSaisie[0] ? villeSaisie : "automatique (locator)";
    textC(214, 242, 410, 40, vs, 2, villeSaisie[0] ? C_AMBRE : C_GRIS);
  }
  addHit(214, 242, 410, 40, B_VILLE);
  btn(632, 241, 142, 42, "Auto", B_VILLE_AUTO, !villeSaisie[0]);
  int y = 298;
  String ip = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("(Wi-Fi non connecté)");
  text(24, y, "Analyseur logique :", 2, C_GRIS); text(220, y, ("http://" + ip + "/trace").c_str(), 2, C_AMBRE); y += 24;
  text(24, y, "Page web :", 2, C_GRIS); text(220, y, ("http://" + ip).c_str(), 2, C_AMBRE);
  if (WiFi.status() == WL_CONNECTED) text(220 + textWidth(("http://" + ip).c_str(), 2) + 24, y, "t\xC3\xA9l\xC3\xA9phone : /mobile", 2, C_TEXTE);
  y += 24;
  text(24, y, "Prévisions :", 2, C_GRIS);
  bool deux = false;
  if (drawDynamic()) {
    char mv[128];
    if (villeOk) snprintf(mv, sizeof(mv), "%s  (%.2f° %s  %.2f° %s)", villeNom, fabsf(villeLat), villeLat < 0 ? "S" : "N", fabsf(villeLon), villeLon < 0 ? "O" : "E");
    else snprintf(mv, sizeof(mv), "%s", villeDiag[0] ? villeDiag : "ville pas encore cherchée");
    uint16_t col = villeOk ? C_AMBRE : RGB(0xFF8A7A);
    if (textWidth(mv, 2) > 560) {                    // long diagnostic : sur deux lignes
      int n = strlen(mv) / 2; while (n > 0 && mv[n] != ' ') n--;
      if (n > 0) { mv[n] = 0; text(220, y, mv, 2, col); text(220, y + 24, mv + n + 1, 2, col); deux = true; }
      else text(220, y, mv, 2, col);
    } else text(220, y, mv, 2, col);
  }
  y += 24;
  char w[64];
  if (WiFi.status() == WL_CONNECTED) snprintf(w, sizeof(w), "Wi-Fi : %s   signal %d dBm", WiFi.SSID().c_str(), (int)WiFi.RSSI());
  else snprintf(w, sizeof(w), "Wi-Fi : non connecté (réseau de secrets.h)");   // nom du réseau jamais affiché
  if (!deux) text(24, y, w, 2, C_TEXTE);
  btn(8, 404, 190, 44, "Connexion", B_CONNECT, false, false, busy());
  btn(204, 404, 190, 44, "Importer", B_IMPORT, false, false, busy());
  btn(400, 404, 190, 44, "Passerelle USB", B_PASS, false, false, busy());
  btn(596, 404, 196, 44, "Retour", B_BACK);
}

// ---- page Réglage : paramètres des modes d'émission (mémorisés)
// ---- page Réglages : trois onglets. Poste (1750 Hz, niveau audio, S-mètre, gain du micro),
// APRS (indicatif, chemin, symbole, altitude, préambule, fréquence, puissance, balise), Wi-Fi.
static const int RG_N = 15;                            // lignes réglables (numéros fixes, rangées par onglet)
static int reglOnglet = 0;                             // 0 Poste, 1 APRS, 2 Wi-Fi, 3 iGate
static void igGate(const uint8_t *d, int n);           // igate.h
static void igBoucle();
static void igDessin();
static bool igBouton(int id);
static bool affBouton(int id);
static void propNoter(const char *nom, int dbm, const uint8_t *d, int n);   // prop.h
static void propBoucle();
static void drawPropPage();
static void drawSpecPage();
static void drawFt8Page();
static bool ft8Bouton(int id);
static bool ft8Mode = false;                      // mode FT8 (ft8.h)
static volatile bool ft8Rx = false, ft8ForceRtty = false;   // FT8 : échantillons pris ; rttyRxOn mis pour lui seul
static void rfMenuDessin();
static bool rfBouton(int id);
static void rfAgcBtn(int x, int y, int w, int h);
static void rfGainBtn(int x, int y, int w, int h);
static bool specBouton(int id);
static bool propBouton(int id);
static bool propSuivie(const char *nom);
static bool propBasculer(const char *nom);
static const int RG_POSTE[7] = {0, 1, 7, 8, 14, 12, 13};
static const int RG_APRS[8] = {2, 3, 4, 5, 6, 9, 10, 11};
static void reglageTexte(int i, char *lib, char *val) {
  switch (i) {
    case 0: strcpy(lib, "1750 Hz : durée de la salve"); sprintf(val, "%lu,%lu s", (unsigned long)(T1750_DUREE / 1000), (unsigned long)(T1750_DUREE % 1000 / 100)); break;
    case 1: strcpy(lib, "Niveau audio émis (1750 Hz, APRS, essais)"); sprintf(val, "%d %%", auNiveau); break;
    case 2: strcpy(lib, "Indicatif et SSID de la balise"); aprsMoi(val, 16); break;
    case 3: strcpy(lib, "Chemin (relais numériques)"); strcpy(val, APRS_CHEMINS[aprsChemin]); break;
    case 4: strcpy(lib, "Symbole de la balise"); strcpy(val, APRS_SYMS[aprsSymIdx].nom); break;
    case 5: strcpy(lib, "Altitude de la station"); if (aprsAltStation < 0) strcpy(val, "non envoyée"); else sprintf(val, "%d m", aprsAltStation); break;
    case 6: strcpy(lib, "Préambule (montée de l'émetteur)"); sprintf(val, "%d ms", aprsPreMs); break;
    case 7: strcpy(lib, "S-mètre (Quansheng) : niveau de S9"); sprintf(val, "S9 = %d dBm", sMetreS9); break;
    case 8: strcpy(lib, "Gain du micro (Quansheng, menu MIC)");
      if (modele != M_QUANSHENG) strcpy(val, "Quansheng seul"); else if (micK5 < 0) strcpy(val, "? (lire le poste)"); else sprintf(val, "%d sur 4", micK5); break;
    case 9: strcpy(lib, "Fréquence APRS"); strcpy(val, aprsFreq == 14480000 ? "VHF 144,800" : "UHF 432,500"); break;
    case 10: strcpy(lib, "Puissance en mode APRS"); strcpy(val, aprsBas ? "Basse (L)" : "Haute (H)"); break;
    case 11: strcpy(lib, "Balise automatique"); if (aprsBalMin) sprintf(val, "toutes les %d min", aprsBalMin); else strcpy(val, "arrêtée"); break;
    case 14: { strcpy(lib, "Alarme au lever d'un satellite (SAT en morse)"); static const char *const A[] = {"non", "par la carte", "par le poste"}; strcpy(val, A[satAlarmeEtat()]); break; }
    case 12: strcpy(lib, "Tension 3,3 V de la carte (mesurée)"); sprintf(val, "%d,%03d V", vRefMv / 1000, vRefMv % 1000); break;
    default: strcpy(lib, "Batterie du poste (toucher : V mesurés)");
      if (modele != M_QUANSHENG) strcpy(val, "Quansheng seul");
      else if (k5BatCv <= 0) strcpy(val, "? (lire le poste)");
      else sprintf(val, "%d,%02d V%s", k5BatCv / 100, k5BatCv % 100, k5BatK != 10000 ? " \xC3\xA9tal." : "");
      break;
  }
}
static void reglagePas(int i, int sens) {
  switch (i) {
    case 0: T1750_DUREE = constrain((int)T1750_DUREE + sens * 500, 500, 6000); break;
    case 1: auTon(auFreq, constrain(auNiveau + sens * 5, 5, 100)); break;
    case 2: aprsSsid = (aprsSsid + sens + 16) % 16; break;
    case 3: aprsChemin = (aprsChemin + sens + 4) % 4; break;
    case 4: aprsSymIdx = (aprsSymIdx + sens + APRS_NSYMS) % APRS_NSYMS; break;
    case 5: aprsAltStation = aprsAltStation < 0 ? (sens > 0 ? 0 : -1) : (aprsAltStation + sens < 0 ? -1 : min(aprsAltStation + sens, 5000)); break;   // pas de 1 m
    case 6: aprsPreMs = constrain(aprsPreMs + sens * 50, 150, 1000); break;
    case 7: { static const int S9[3] = {-93, -83, -73}; int k = sMetreS9 == -93 ? 0 : sMetreS9 == -73 ? 2 : 1; sMetreS9 = S9[(k + sens + 3) % 3]; break; }
    case 8:                                            // gain du micro : écrit dans le poste comme le squelch
      if (modele != M_QUANSHENG) { setStatus("GAIN DU MICRO : QUANSHENG SEULEMENT", C_AMBRE); return; }
      if (micK5 < 0) { setStatus("GAIN DU MICRO INCONNU : LIRE LE POSTE D'ABORD", C_AMBRE); return; }
      { int m = constrain(micK5 + sens, 0, 4); if (m != micK5) { micK5 = m; changed(); nextCmd = "Gain du micro " + String(m); } }
      return;
    case 9:                                            // fréquence APRS (comme la touche de la page APRS)
      if (aprsTxPhase) { setStatus("APRS : BALISE EN COURS D'\xC3\x89MISSION, R\xC3\x89" "ESSAYER", C_AMBRE); return; }
      aprsFreq = aprsFreq == 14480000 ? 43250000 : 14480000;
      prefs.putUInt("aFrq", aprsFreq);
      logf("APRS : fr\xC3\xA9quence %s.\n", fmtFreq(aprsFreq).c_str());
      if (aprsMode) aprsFreqAppliquer = true;
      return;
    case 10:                                           // puissance en mode APRS
      if (aprsTxPhase) { setStatus("APRS : BALISE EN COURS D'\xC3\x89MISSION, R\xC3\x89" "ESSAYER", C_AMBRE); return; }
      aprsBas = !aprsBas; prefs.putBool("aBas", aprsBas);
      logf("APRS : puissance %s.\n", aprsBas ? "basse (L)" : "haute (H)");
      if (aprsMode) aprsFreqAppliquer = true;
      return;
    case 14: satAlarmeRegler(sens); break;              // alarme SAT : non / carte / poste (k5page.h)
    case 12: vRefMv = constrain(vRefMv + sens, 3000, 3600); break;   // pas de 1 mV (appui tenu : défile)
    case 13:                                           // batterie : retouche de l'étalonnage au centième de volt
      if (k5BatBrutCv <= 0) { setStatus("BATTERIE : TENSION PAS ENCORE LUE", C_AMBRE); return; }
      k5BatK = constrain(k5BatK + sens * (int)(1000000L / k5BatBrutCv / 100), 8000, 12000);
      k5BatCv = (int)(((long)k5BatBrutCv * k5BatK + 5000) / 10000); k5BatNouv = true; break;
    default: {                                         // balise automatique : arrêt, 10, 20, 30, 60 min
      static const int BAL[5] = {0, 10, 20, 30, 60};
      int k = 0; for (int j = 0; j < 5; j++) if (BAL[j] == aprsBalMin) k = j;
      aprsBalMin = BAL[(k + sens + 5) % 5];
      aprsProchaine = millis() + 60000UL;              // première balise une minute après le réglage
      break;
    }
  }
  savePrefs();
}
static void drawReglagePage() {
  drawHeader("Réglages");
  lcdFrame(6, 44, 788, 354);
  static const char *ONG[3] = {"Poste", "APRS", "Wi-Fi"};   // APRS : deux sous-onglets, Paramètres (1) et iGate (3)
  bool ongAprs = reglOnglet == 1 || reglOnglet == 3;
  for (int k = 0; k < 3; k++) colorBtn(18 + k * 160, 52, 150, 38, ONG[k], B_RG_T0 + k, (k == 1 ? ongAprs : reglOnglet == k) ? BT_BLEU : BT_AMBRE);
  if (drawDynamic()) text(512, 66, reglOnglet == 0 ? (modele == M_QUANSHENG ? "poste : Quansheng" : "poste : Baofeng") : reglOnglet == 1 ? "mode APRS et balise" : reglOnglet == 2 ? "connexion au réseau" : "APRS sur Internet (iGate)", 1, C_GRIS);
  if (ongAprs) {                                       // sous-onglets de l'onglet APRS
    btn(18, 96, 140, 28, "Paramètres", B_RG_T1, reglOnglet == 1, false, false, 1);
    btn(164, 96, 140, 28, "iGate", B_RG_T3, reglOnglet == 3, false, false, 1);
  }
  fillRectA(18, 96, 764, 1, RGB(0x3A3F47), 220);
  if (reglOnglet < 2) {
    const int *L = reglOnglet == 0 ? RG_POSTE : RG_APRS;
    int n = reglOnglet == 0 ? 7 : 8;
    bool pt = reglOnglet == 1;                         // APRS : petite police, lignes serrées (sous les sous-onglets)
    int Y0 = pt ? 132 : 102, DY = pt ? 33 : 37, H = pt ? 28 : 32, FS = pt ? 1 : 2;
    for (int r = 0; r < n; r++) {
      int i = L[r], y = Y0 + r * DY;
      char lib[64], val[32]; reglageTexte(i, lib, val);
      if (drawDynamic()) {
        text(22, y + (pt ? 8 : 9), lib, FS, C_TEXTE);
        insetBox(470, y + 2, 190, H, true);
        textC(470, y + 2, 190, H, val, FS, C_AMBRE);
      }
      bool cyc = (i >= 2 && i <= 4) || i == 7 || (i >= 9 && i <= 11) || i == 14;   // listes : ◀ ▶
      if (i == 12) addHit(470, y + 2, 190, H, B_RG_VREF);   // toucher la valeur : saisie au pavé
      if (i == 13) addHit(470, y + 2, 190, H, B_RG_VBAT);
      if (i == 5) addHit(470, y + 2, 190, H, B_RG_ALT);    // altitude : saisie au pavé, au mètre
      btn(668, y + 2, 56, H, cyc ? "\xE2\x97\x80" : "\xE2\x88\x92", B_RG_M + i, false, true, false, FS);
      btn(730, y + 2, 56, H, cyc ? "\xE2\x96\xB6" : "+", B_RG_P + i, false, true, false, FS);
      fillRectA(18, y + H + 3, 764, 1, RGB(0x2E333B), 200);
    }
  } else if (reglOnglet == 3) {                        // iGate : APRS-IS (igate.h)
    igDessin();
  } else {                                             // Wi-Fi : état et identifiants (jamais affichés en clair)
    bool co = WiFi.status() == WL_CONNECTED;
    if (drawDynamic()) {
      char l[96]; int y = 110;
      text(22, y, "Connexion", 2, C_GRIS);
      if (co) snprintf(l, sizeof(l), "connectée, signal %d dBm", (int)WiFi.RSSI()); else snprintf(l, sizeof(l), "non connectée");
      text(250, y, l, 2, co ? C_VERT : RGB(0xFF8A7A)); y += 30;
      text(22, y, "Adresse", 2, C_GRIS);
      if (co) snprintf(l, sizeof(l), "http://%s  ·  http://%s.local", WiFi.localIP().toString().c_str(), HOSTNAME); else strcpy(l, "\xE2\x80\x93");
      text(250, y, l, 2, C_AMBRE); y += 30;
      text(22, y, "Réseau utilisé", 2, C_GRIS);
      text(250, y, gWifiSsid[0] ? "réseau enregistré ici" : "réseau de secrets.h", 2, C_TEXTE); y += 30;
      text(22, y, "Mot de passe", 2, C_GRIS);
      text(250, y, gWifiSsid[0] ? (gWifiPass[0] ? "enregistré ici" : "aucun (réseau ouvert)") : "celui de secrets.h", 2, C_TEXTE); y += 30;
      text(22, y, "Le nom du réseau et le mot de passe ne sont jamais affichés.", 1, C_GRIS);
    }
    btn(22, 282, 180, 44, "Réseau…", B_RG_WSSID);
    btn(212, 282, 180, 44, "Mot de passe…", B_RG_WPASS);
    btn(402, 282, 180, 44, "Reconnecter", B_RG_WRELANCE);
    btn(592, 282, 190, 44, "Réseau de secrets.h", B_RG_WSECRETS, false, false, !gWifiSsid[0]);
  }
  if (reglOnglet == 0) btn(8, 404, 250, 44, "Essais audio", B_REGL_AUDIO);
  btn(596, 404, 196, 44, "Retour", B_BACK);
}

// ---- SSTV : image reçue agrandie (×1,35), état du décodeur
// ---- RTTY : poste sur 144,600 ou 433,600 MHz (et retour), comme les modes APRS et SSTV
static void setPtt(bool on);
static void rttyModeBascule(bool envoi) {
  if (busy()) { setStatus("ÉCHANGE EN COURS : RÉESSAYER", C_AMBRE); return; }
  if (splitOn) { setStatus("DÉSACTIVEZ D'ABORD SPLIT", C_AMBRE); return; }
  if (invOn) { setStatus("DÉSACTIVEZ D'ABORD INV", C_AMBRE); return; }
  if (rttyMode && rttyTxEtat == 1) { setStatus("RTTY : ÉMISSION EN COURS", C_AMBRE); return; }
  if (!rttyMode) {
    if (satRefuse()) return;                          // mode SAT : arrêté d'abord (le poste redémarre)
    if (ft8Refuse()) return;                          // mode FT8 : de même (sinon poste en BLU, son au FT8)
    if (!form.ok) { setStatus("LIRE D'ABORD LE POSTE (CONNEXION)", C_AMBRE); return; }
    if (aprsMode) { aprsModeBascule(false); if (aprsMode) return; }
    if (sstvMode) { sstvModeBascule(false); if (sstvMode) return; }
    aprsRxVoulu = false; sstvVoulu = false;
    rttySauve = form;
    form.f = rttyFreq; form.sftd = 0; form.tx = 0; form.rx = 0; form.narrow = false;
    rttyMode = true; rttyVoulu = true;
    logf("Mode RTTY : %s mis de côté, poste sur %s.\n", fmtFreq(rttySauve.f).c_str(), fmtFreq(rttyFreq).c_str());
  } else {
    rttyMode = false; rttyVoulu = false;
    if (rttySauve.ok) { form = rttySauve; logf("Fin du mode RTTY : retour sur %s.\n", fmtFreq(form.f).c_str()); }
  }
  prefs.putBool("rMode", rttyMode);
  prefs.putBytes("rSv", &rttySauve, sizeof(Vfo));
  if (!envoi) return;
  formVer++;
  nextCmd = rttyMode ? String("Mode RTTY  \xC2\xB7  ") + fmtFreq(rttyFreq) : String("Phonie  \xC2\xB7  ") + fmtFreq(form.f);
  qEcritureComplete = true; sendForm();   // changement de mode : écriture EEPROM et redémarrage du poste
  savePrefs();
}
static String rttyDeveloppe(const char *m) {           // repères #C, #M, #L remplacés
  String s(m);
  s.replace("#C", rttyCorr[0] ? String(rttyCorr) : String("???"));
  s.replace("#M", gCall);
  s.replace("#L", String(gLoc).substring(0, 6));
  s.toUpperCase();
  return s;
}
static String rttyTexteAppel() {                       // message choisi, sinon un appel CQ
  if (rttySel >= 0 && rttyMsgs[rttySel][0]) return rttyDeveloppe(rttyMsgs[rttySel]);
  return String("CQ CQ CQ DE ") + gCall + " " + gCall + " " + gCall + " " + String(gLoc).substring(0, 6) + " PSE K";
}
static void rttyTxLance() {
  if (rttyTxEtat == 1) { rttyTxStop = true; setStatus("RTTY : ARRÊT DEMANDÉ", C_AMBRE); return; }
  if (!rttyMode || form.f != rttyFreq) { setStatus("RTTY : ACTIVER D'ABORD LE MODE RTTY (" + fmtFreq(rttyFreq) + ")", C_AMBRE); return; }
  if (busy() || passerelle || txOn || auTxOn || aprsTxPhase || sstvTxEtat == 1) { setStatus("RTTY : POSTE OCCUPÉ", C_AMBRE); return; }
  if (!RTTY_CFG[rttyCfg].tx) { setStatus(String("RTTY : CONFIGURATION « ") + RTTY_CFG[rttyCfg].nom + " » EN RÉCEPTION SEULE", C_AMBRE); return; }
  String t = "\r\n" + rttyTexteAppel() + "\r\n";
  strncpy(rttyTxTexte, t.c_str(), sizeof(rttyTxTexte) - 1); rttyTxTexte[sizeof(rttyTxTexte) - 1] = 0;
  setPtt(true);
  if (!txOn) return;
  rttyTxStop = false; rttyTxEtat = 1;
  if (xTaskCreatePinnedToCore(rttyTxTache, "rttyTX", 4096, nullptr, 3, nullptr, 0) != pdPASS) { rttyTxEtat = 0; setPtt(false); setStatus("RTTY : MÉMOIRE INSUFFISANTE", C_ROUGE); return; }
  logf("RTTY émis : %s\n", rttyTexteAppel().c_str());
}
// niveau du son reçu (crête ; « bon » de 20 à 70 %) et rapport signal / bruit estimé :
// pour régler le volume du poste
static void drawNiveauAudio(int x, int y, int w, bool etat = true) {   // etat : texte « bon / souffle… » après la barre
  if (!drawDynamic()) return;
  bool emet = txOn || aprsTxPhase != 0;                  // pendant notre émission : on mesurerait notre propre son
  bool frais = millis() - auNivMs < 1000 && !emet;
  bool sig = frais && millis() - auNivSigMs < 2000;      // modulation entendue dans les 2 dernières secondes
  bool souffle = frais && !sig && auSouffle;              // seulement du souffle : il ne compte pas
  float p = sig ? fminf(auNivSigPct, 100) : frais ? fminf(auNivPct, 100) : 0; bool ec = sig && auEcrete;
  text(x, y, "Volume", 1, C_GRIS);
  int bx = x + 62, bw = w - 62 - (etat ? 196 : 96), by = y + 3, bh = 12;
  fillRectA(bx, by, bw, bh, RGB(0x0A0D11), 255);
  const char *v; uint16_t c;
  if (emet) { v = "\xC3\xA9mission : pas de mesure"; c = C_GRIS; }
  else if (!frais) { v = "pas de mesure"; c = C_GRIS; }
  else if (souffle) { v = "souffle, pas de signal"; c = RGB(0x6E8090); }
  else if (ec || p > 92) { v = "saturé : baisser"; c = C_ROUGE; }
  else if (p > 70) { v = "fort"; c = C_AMBRE; }
  else if (p >= 20) { v = "bon"; c = C_VERT; }
  else if (p >= 1) { v = "faible : monter"; c = C_AMBRE; }
  else { v = "silence"; c = C_GRIS; }
  if (p > 0) fillRectA(bx, by, max(2, (int)(bw * p / 100)), bh, c, 255);
  char b[40]; snprintf(b, sizeof(b), "%d %% %s", (int)lroundf(p), v);
  if (etat) text(bx + bw + 8, y, b, 1, c);
  float s = auSnrDb;
  if (!frais || isnan(s)) { snprintf(b, sizeof(b), "S/B \xE2\x80\x94"); c = C_GRIS; }
  else { snprintf(b, sizeof(b), "S/B %d dB", (int)lroundf(s)); c = s < 6 ? C_ROUGE : s < 15 ? C_AMBRE : C_VERT; }
  text(x + w - textWidth(b, 1), y, b, 1, c);
}

// version compacte (page principale, 130 × 40) : niveau du haut-parleur du poste, pour régler son
// volume sans saturer l'entrée de l'ESP32 ni un amplificateur extérieur branché sur la même sortie
static void drawNiveauCompact(int x, int y, int w) {
  if (!drawDynamic()) return;
  bool frais = millis() - auNivMs < 1000 && !txOn;
  bool sig = frais && millis() - auNivSigMs < 2000;      // modulation entendue dans les 2 dernières secondes
  bool souffle = frais && !sig && auSouffle;              // seulement du souffle : il ne compte pas
  float p = sig ? fminf(auNivSigPct, 100) : frais ? fminf(auNivPct, 100) : 0; bool ec = sig && auEcrete;
  const char *v; uint16_t c;
  if (txOn) { v = "\xC3\xA9mission"; c = C_GRIS; }
  else if (!frais) { v = "\xE2\x80\x94"; c = C_GRIS; }
  else if (souffle) { v = "souffle"; c = RGB(0x6E8090); }
  else if (ec || p > 92) { v = "satur\xC3\xA9"; c = C_ROUGE; }
  else if (p > 70) { v = "fort"; c = C_AMBRE; }
  else if (p >= 20) { v = "bon"; c = C_VERT; }
  else if (p >= 1) { v = "faible"; c = C_AMBRE; }
  else { v = "silence"; c = C_GRIS; }
  char b[32];
  if (frais) snprintf(b, sizeof(b), "Volume %d %% %s", (int)lroundf(p), v); else snprintf(b, sizeof(b), "Volume %s", v);
  text(x, y, b, 1, c);
  int by = y + 22, bh = 10;
  fillRectA(x, by, w, bh, RGB(0x0A0D11), 255);
  if (p > 0) fillRectA(x, by, max(2, (int)(w * p / 100)), bh, c, 255);
}

static void drawRttyPage() {
  drawHeader(rttyMode ? (String("RTTY \xC2\xB7 ") + fmtFreq(rttyFreq)).c_str() : "RTTY");
  bool tx = rttyTxEtat == 1;
  lcdFrame(6, 44, 788, 268);
  if (drawDynamic()) {                                 // terminal : texte reçu (et émis), le plus récent en bas
    char lig[RT_LIG][RT_COL + 1]; int fin;
    portENTER_CRITICAL(&rttyMux); memcpy(lig, rttyTxt, sizeof(lig)); fin = rttyLig; portEXIT_CRITICAL(&rttyMux);
    const int NL = 11;
    for (int k = 0; k < NL; k++) {
      int i = (fin - (NL - 1) + k + RT_LIG * 2) % RT_LIG;
      text(20, 54 + k * 23, lig[i], 2, k == NL - 1 ? C_AMBRE : C_TEXTE);
    }
    if (!rttyNbCar) text(20, 54, rttyMode ? "En attente de RTTY…" : "Mode RTTY inactif.", 2, C_GRIS);
  }
  // message à émettre : appel CQ, échange, fin, divers (bleu : choisi) ; toucher le texte pour le modifier
  {
    static const char *NM[4] = {"CQ", "REP", "Fin", "Divers"};
    for (int k = 0; k < 4; k++) colorBtn(8 + k * 92, 316, 88, 34, NM[k], B_RTTY_S0 + k, rttySel == k - 1 ? BT_BLEU : BT_AMBRE, 1);
  }
  insetBox(380, 316, 406, 34, true);
  if (drawDynamic()) {
    String m = rttyTexteAppel(); if (rttySel < 0) m += "   (appel automatique)";
    char b[200]; snprintf(b, sizeof(b), "%s", m.c_str());
    while (textWidth(b, 1) > 384 && strlen(b) > 4) { b[strlen(b) - 4] = 0; strcat(b, "…"); }
    text(390, 326, b, 1, C_TEXTE);
  }
  addHit(380, 316, 406, 34, B_RTTY_MSG);
  // configuration (un appui passe à la suivante), correspondant, état
  { char c[64]; snprintf(c, sizeof(c), "Config : %s", RTTY_CFG[rttyCfg].nom); btn(8, 356, 254, 38, c, B_RTTY_CFG, false, false, tx, 1); }
  insetBox(266, 356, 166, 38, true);
  if (drawDynamic()) {
    char c[32]; snprintf(c, sizeof(c), "Corresp. %s", rttyCorr[0] ? rttyCorr : "\xE2\x80\x94");
    textC(266, 356, 166, 38, c, 1, rttyCorr[0] ? C_AMBRE : C_GRIS);
  }
  addHit(266, 356, 166, 38, B_RTTY_COR);
  if (drawDynamic()) {
    char l[120];
    bool cale = millis() - rttyCarMs < 3000;
    snprintf(l, sizeof(l), "%d / %d Hz  \xC2\xB7  niveau %d  \xC2\xB7  %s  \xC2\xB7  %lu car.", (int)RTTY_MARK, (int)RTTY_SPACE,
             (int)rttyNiveau, tx ? "émission" : cale ? "réception" : "écoute", (unsigned long)rttyNbCar);
    text(440, 356, l, 1, tx ? C_ROUGE : cale ? C_VERT : C_GRIS);
  }
  if (!tx) drawNiveauAudio(440, 377, 346);
  // RX / TX : vert en réception, rouge en émission ; puis la fréquence, comme APRS et SSTV
  colorBtn(8, 404, 152, 44, tx ? "TX" : "RX", B_RTTY_TX, tx ? BT_ROUGE : BT_VERT, 3);
  colorBtn(164, 404, 152, 44, rttyFreq == 14460000 ? "VHF 144,600" : "UHF 433,600", B_RTTY_FREQ, BT_AMBRE);
  btn(320, 404, 152, 44, "Message…", B_RTTY_MSG);       // saisir le message à envoyer
  btn(476, 404, 100, 44, "Effacer", B_RTTY_EFF);
  rfAgcBtn(580, 404, 76, 44);                          // AGC et gain du poste (k5page.h)
  rfGainBtn(660, 404, 70, 44);
  btn(734, 404, 58, 44, "Retour", B_BACK, false, false, false, 1);
}

static void sstvModeBascule(bool envoi) {             // poste sur 144,500 MHz (et retour)
  if (busy()) { setStatus("ÉCHANGE EN COURS : RÉESSAYER", C_AMBRE); return; }
  if (splitOn) { setStatus("DÉSACTIVEZ D'ABORD SPLIT", C_AMBRE); return; }
  if (invOn) { setStatus("DÉSACTIVEZ D'ABORD INV", C_AMBRE); return; }
  if (sstvMode && (sstvTxEtat == 1 || sstvTxApres)) { setStatus("SSTV : ARRÊTER D'ABORD L'ÉMISSION", C_AMBRE); return; }
  if (!sstvMode) {
    if (satRefuse()) return;                          // mode SAT : arrêté d'abord (le poste redémarre)
    if (ft8Refuse()) return;                          // mode FT8 : de même (sinon poste en BLU, son au FT8)
    if (!form.ok) { setStatus("LIRE D'ABORD LE POSTE (CONNEXION)", C_AMBRE); return; }
    if (aprsMode) { aprsModeBascule(false); if (aprsMode) return; }   // on sort du mode APRS
    if (rttyMode) { rttyModeBascule(false); if (rttyMode) return; }   // ou du mode RTTY
    aprsRxVoulu = false; rttyVoulu = false;
    sstvSauve = form;
    form.f = sstvFreq;                                 // 144,500 ou 433,400 MHz (unité : 10 Hz)
    form.sftd = 0; form.tx = 0; form.rx = 0; form.narrow = false;
    sstvMode = true; sstvVoulu = true;
    logf("Mode SSTV : %s mis de côté, poste sur %s.\n", fmtFreq(sstvSauve.f).c_str(), fmtFreq(sstvFreq).c_str());
    if (modele != M_QUANSHENG && radioTotS > 0 && radioTotS < SSTV_TOT_S) {
      sstvTotAvant = radioTotS; totDemande = SSTV_TOT_S;
      logf("Mode SSTV : TOT du poste porté de %d s à %d s.\n", radioTotS, SSTV_TOT_S);
    }
  } else {
    sstvMode = false; sstvVoulu = false;
    if (sstvSauve.ok) { form = sstvSauve; logf("Fin du mode SSTV : retour sur %s.\n", fmtFreq(form.f).c_str()); }
    if (sstvTotAvant > 0) { totDemande = sstvTotAvant; logf("Fin du mode SSTV : TOT du poste remis à %d s.\n", sstvTotAvant); sstvTotAvant = -1; }
    sstvTxApres = false;
  }
  prefs.putInt("sTot", sstvTotAvant);
  prefs.putBool("sMode", sstvMode);
  prefs.putBytes("sSv", &sstvSauve, sizeof(Vfo));
  if (!envoi) return;
  formVer++;
  nextCmd = sstvMode ? String("Mode SSTV  \xC2\xB7  ") + fmtFreq(sstvFreq) : String("Phonie  \xC2\xB7  ") + fmtFreq(form.f);
  qEcritureComplete = true; sendForm();   // changement de mode : écriture EEPROM et redémarrage du poste
  savePrefs();
}
static void drawSstvPage() {
  drawHeader(sstvMode ? (String("SSTV \xC2\xB7 ") + fmtFreq(sstvFreq)).c_str() : "SSTV");
  const int IX = 10, IY = 48, IW = 432, IH = 346;      // 320 × 256 agrandi 1,35 fois
  lcdFrame(6, 44, IW + 8, IH + 8);
  lcdFrame(IW + 20, 44, 794 - IW - 20, IH + 8);
  addHit(IX, IY, IW, IH, B_SSTV_IMG);                  // toucher l'image : reçue <-> à émettre
  int x0 = IW + 32, xr = 782;
  bool tx = sstvTxEtat == 1;
  if (drawDynamic()) {
    if (!tx) {                                          // image à émettre et son spectre (mode et image choisis)
      if (sstvTxSrc == 4 && !sstvPersoOk) sstvTxSrc = 2;
      int cle = sstvTxMode + 16 * sstvTxSrc + 64 * (int)(sstvFreq == 14450000) + (sstvTxSrc == 1 ? 128 * (int)(sstvDebut & 0xFFFFF) : 0)
              + (sstvTxSrc == 4 ? 4096 * (int)(sstvPersoVer & 0x7FFF) : 0);
      static int minPrec = -1; int mn = heureConnue() ? (int)(time(nullptr) / 60) : -1;
      if (mn != minPrec) { minPrec = mn; sstvSpecCle = -1; }   // heure incrustée : aperçu refait chaque minute
      if (cle != sstvSpecCle && !(sstvTxSrc == 1 && sstvEtat == 1)) { if (sstvSpectreCalcule()) { sstvSpecCle = cle; sstvIncruste(); } }
    }
    // image : celle à émettre (trait rouge sur la ligne en cours pendant l'émission) ;
    // pendant la réception d'une image, celle qui arrive
    bool recoit = !tx && sstvEtat == 1;
    bool voirRx = !tx && !recoit && sstvVoirRx && sstvImg && sstvModeIdx >= 0;   // image reçue gardée à l'écran
    bool aEmettre = !recoit && !voirRx && sstvTxImg && (tx || sstvSpecCle >= 0);
    const uint16_t *img = aEmettre ? sstvTxImg : sstvImg;
    int nl = aEmettre ? sstvTxH : sstvModeIdx >= 0 ? SSTV_MODES[sstvModeIdx].lignes : SS_H;
    int lt = tx ? sstvTxLigne * nl / SSTV_MODES[sstvTxMode].lignes : -1;
    if (img && canvas)
      for (int y = 0; y < IH; y++) {
        int sy = y * SS_H / IH;
        const uint16_t *src = img + sy * SS_W;
        bool trait = tx && sy == lt;
        for (int x = 0; x < IW; x++) canvas[mapIdx(IX + x, IY + y)] = trait ? RGB(0xFF5A4A) : sy < nl ? src[x * SS_W / IW] : RGB(0x0C1012);
      }
    {                                                   // légende de l'image, en bas à gauche
      char lg[64];
      if (recoit) snprintf(lg, sizeof(lg), "Réception en cours");
      else if (voirRx) {
        struct tm l3; localtime_r(&sstvDebut, &l3);
        snprintf(lg, sizeof(lg), "Reçue %02d:%02d (%s) \xC2\xB7 toucher : image à émettre", l3.tm_hour, l3.tm_min, SSTV_MODES[sstvModeIdx].nom);
      }
      else snprintf(lg, sizeof(lg), "%s : %s", tx ? "Émission" : "À émettre", SSTV_SOURCES[sstvTxSrc]);
      int w = textWidth(lg, 1) + 12;
      fillRectA(IX + 4, IY + IH - 24, w, 20, RGB(0x0C1012), 170);
      text(IX + 10, IY + IH - 22, lg, 1, tx ? C_ROUGE : recoit || voirRx ? C_VERT : C_TEXTE);
    }
    char l[96]; int y = 56;
    // réception
    text(x0, y, "Réception", 2, C_AMBRE);
    if (!sstvMode) text(x0 + 120, y + 2, "mode SSTV inactif", 1, C_GRIS);
    else if (tx) text(x0 + 120, y + 2, "coupée pendant l'émission", 1, C_GRIS);
    else if (sstvEtat == 1 && sstvModeIdx >= 0) {
      const SstvMode &m = SSTV_MODES[sstvModeIdx];
      snprintf(l, sizeof(l), "%s  %d/%d", m.nom, sstvLigne, m.lignes); text(x0 + 120, y, l, 1, C_VERT);
      progressBar(x0, y + 22, xr - x0, 8, sstvLigne * 100 / m.lignes);
    } else text(x0 + 120, y + 2, "en attente d'une image", 1, C_TEXTE);
    y += 36;
    snprintf(l, sizeof(l), "Son : %d Hz", sstvFreqMoy);
    if (sstvEtat == 1 && fabsf(sstvPente) > 0.0001f) snprintf(l + strlen(l), sizeof(l) - strlen(l), "  \xC2\xB7  horloge %+.2f ms/ligne", sstvPente);
    for (char *c = l; *c; c++) if (*c == '.') *c = ',';
    text(x0, y, l, 1, C_GRIS); y += 18;
    if (!tx) drawNiveauAudio(x0, y, xr - x0);
    y += 20;
    if (sstvDiag[0]) {                                 // dernier événement, coupé en lignes
      const char *p = sstvDiag; int w = xr - x0;
      while (*p && y < 166) {
        int n = strlen(p); char t[96];
        while (n > 0) { snprintf(t, sizeof(t), "%.*s", n, p); if (textWidth(t, 1) <= w) break; while (n > 0 && p[n] != ' ') n--; }
        if (n <= 0) n = strlen(p);
        snprintf(t, sizeof(t), "%.*s", n, p); text(x0, y, t, 1, C_TEXTE); y += 18; p += n; while (*p == ' ') p++;
      }
    }
    if (sstvDebut > 1700000000) {
      struct tm lt2; localtime_r(&sstvDebut, &lt2);
      snprintf(l, sizeof(l), "Dernière image : %02d:%02d:%02d", lt2.tm_hour, lt2.tm_min, lt2.tm_sec); text(x0, 170, l, 1, C_GRIS);
    }
    fillRectA(x0, 190, xr - x0, 1, RGB(0x3A3F47), 200);
    // émission
    text(x0, 196, "Émission", 2, C_AMBRE);
    if (tx) { snprintf(l, sizeof(l), "ligne %d / %d", sstvTxLigne, SSTV_MODES[sstvTxMode].lignes); text(x0 + 120, 198, l, 1, C_ROUGE); }
    else if (sstvBalMin && sstvMode) {
      uint32_t ec = (millis() - sstvBalT) / 1000, tot = sstvBalMin * 60;
      int r = ec >= tot ? 0 : (int)(tot - ec);
      snprintf(l, sizeof(l), "balise : prochaine dans %d:%02d", r / 60, r % 60); text(x0 + 120, 198, l, 1, C_AMBRE);
    }
    snprintf(l, sizeof(l), "%s  \xC2\xB7  320 x %d  \xC2\xB7  %d s", SSTV_MODES[sstvTxMode].nom, SSTV_MODES[sstvTxMode].lignes,
             (int)lroundf(sstvDureeS(sstvTxMode)));                    // mode, taille de l'image émise, durée
    insetBox(x0 + 46, 222, xr - x0 - 92, 32, true); textC(x0 + 46, 222, xr - x0 - 92, 32, l, 1, C_TEXTE);
    insetBox(x0 + 46, 258, xr - x0 - 92, 32, true); textC(x0 + 46, 258, xr - x0 - 92, 32, SSTV_SOURCES[sstvTxSrc], 1, C_TEXTE);
    // spectre de l'image émise : temps passé sur chaque fréquence (mode et image choisis)
    if (!tx) {
    }
    const int SY = 296, SH = 98, PB = SY + 60, W = xr - x0;   // tracé de SY+4 à PB
    insetBox(x0, SY, W, SH, true);
    auto fx = [&](int f) { return x0 + 2 + (f - SSTV_SPEC_F0) * (W - 4) / (SSTV_SPEC_PAS * (SSTV_SPEC_N - 1)); };
    static const int MF[6] = {1100, 1200, 1300, 1500, 1900, 2300};
    static const uint32_t MC[6] = {0x8A8F99, 0xF0564A, 0x8A8F99, 0x9AA0AA, 0x46D483, 0xF2F4F7};
    for (int k = 0; k < 6; k++) fillRectA(fx(MF[k]), SY + 3, 1, PB - SY - 3, RGB(MC[k]), 110);
    if (sstvSpecCle >= 0) {
      float sm[SSTV_SPEC_N], mx = 0;                 // lissage léger (le signal émis déborde un peu)
      for (int i = 0; i < SSTV_SPEC_N; i++) {
        float v = 0, wt = 0;
        for (int j = -2; j <= 2; j++) { int q = i + j; if (q < 0 || q >= SSTV_SPEC_N) continue; float c = j == 0 ? 1 : abs(j) == 1 ? 0.5f : 0.2f; v += c * sstvSpec[q]; wt += c; }
        sm[i] = v / wt; if (sm[i] > mx) mx = sm[i];
      }
      int bw = max(2, (W - 4) / (SSTV_SPEC_N - 1) + 1);
      for (int i = 0; i < SSTV_SPEC_N && mx > 0; i++) {
        int h = (int)lroundf(sqrtf(sm[i] / mx) * (PB - SY - 8));
        if (h > 0) fillRectA(fx(SSTV_SPEC_F0 + i * SSTV_SPEC_PAS) - bw / 2, PB - h, bw, h, RGB(0xFFC85A), 230);
      }
    }
    text(x0 + 6, SY + 4, "Spectre émis", 1, C_GRIS);
    static const int LF[4] = {1200, 1500, 1900, 2300};
    for (int k = 0; k < 4; k++) { char t[8]; snprintf(t, sizeof(t), "%d", LF[k]); int tw = textWidth(t, 1); text(fx(LF[k]) - tw / 2, PB + 2, t, 1, k == 0 ? C_ROUGE : C_GRIS); }
    const char *lg = "synchro 1200 \xC2\xB7 noir 1500 \xC2\xB7 VIS 1900 \xC2\xB7 blanc 2300";
    if (textWidth(lg, 1) > W - 8) lg = "synchro \xC2\xB7 noir \xC2\xB7 VIS \xC2\xB7 blanc";
    textC(x0, PB + 18, W, 18, lg, 1, C_TEXTE);
  }
  btn(x0, 222, 40, 32, "\xE2\x97\x80", B_SSTV_MM, false, false, tx);
  btn(xr - 40, 222, 40, 32, "\xE2\x96\xB6", B_SSTV_MP, false, false, tx);
  btn(x0, 258, 40, 32, "\xE2\x97\x80", B_SSTV_IM, false, false, tx);
  btn(xr - 40, 258, 40, 32, "\xE2\x96\xB6", B_SSTV_IP, false, false, tx);
  // RX / TX : vert en réception, rouge en émission (ambre : TOT du poste en cours d'écriture)
  colorBtn(8, 404, 152, 44, tx ? "TX" : sstvTxApres ? "TX (TOT)" : "RX", B_SSTV_TX,
           tx ? BT_ROUGE : sstvTxApres ? BT_AMBRE : BT_VERT, sstvTxApres ? 2 : 3);
  colorBtn(164, 404, 152, 44, sstvFreq == 14450000 ? "VHF 144,500" : "UHF 433,400", B_SSTV_FREQ, BT_AMBRE);   // fréquence SSTV
  {                                                    // balise SSTV : l'image part toute seule à intervalle régulier
    char b[32];
    if (sstvBalMin) {                                  // intervalle et décompte jusqu'à la prochaine image
      uint32_t ec = (millis() - sstvBalT) / 1000, tot = sstvBalMin * 60; int r = ec >= tot ? 0 : (int)(tot - ec);
      snprintf(b, sizeof(b), "%d min \xC2\xB7 %d:%02d", sstvBalMin, r / 60, r % 60);
    } else snprintf(b, sizeof(b), "Balise : arrêt");
    btn(320, 404, 152, 44, b, B_SSTV_BAL, sstvBalMin != 0);
  }
  btn(476, 404, 100, 44, "Effacer", B_SSTV_EFF);
  rfAgcBtn(580, 404, 76, 44);                          // AGC et gain du poste (k5page.h)
  rfGainBtn(660, 404, 70, 44);
  btn(734, 404, 58, 44, "Retour", B_BACK, false, false, false, 1);
}

static void setPtt(bool on);
static void sstvTxLance();
// ---- salve de 1 750 Hz (ouverture d'un relais) : durée fixe, indépendante du doigt (la HF de
// l'émission crée de faux relâchements sur la dalle) ; alternat, puis ton 150 ms plus tard
// (montée de l'émetteur), puis le ton pendant la durée réglée ; un nouvel appui arrête.
static bool ton1750 = false; static uint32_t ton1750T0 = 0;
static const uint32_t T1750_MONTEE = 150;
// ---- essais de l'interface audio (page APRS) : spectre du son reçu, ton émis
static bool auAvecPtt = true;
static uint32_t auTxT0 = 0;
static const int AU_NT = 9;
static const uint16_t AU_TONS[AU_NT] = {300, 600, 1000, 1200, 1750, 2000, 2200, 2400, 2700};
static const uint32_t AU_TX_MAX = 30000;              // essai d'émission limité à 30 s

static bool auEssai = false;                          // ton en cours lancé par les essais audio (pas la salve 1750)
static void auEmission(bool on) {
  if (on == auTxOn) return;
  if (on && (aprsTxPhase || ton1750)) { setStatus(ton1750 ? "SALVE 1750 HZ EN COURS" : "BALISE APRS EN COURS", C_AMBRE); return; }
  if (on) {
    if (auAvecPtt) { setPtt(true); if (!txOn) return; }   // alternat refusé (échange en cours)
    auTxStart(auFreq, auNiveau); auTxT0 = millis();
    if (!auPwmOk) {
      if (auAvecPtt) setPtt(false);
      setStatus("PWM IMPOSSIBLE SUR GPIO11", C_ROUGE); logf("Essai audio : PWM refusée sur GPIO11.\n");
      needDraw = true; return;
    }
    auEssai = true;
    logf("Essai audio : émission %u Hz, niveau %d %%%s.\n", auFreq, auNiveau, auAvecPtt ? "" : " (sans alternat)");
  } else {
    if (!auEssai) return;                              // la salve 1750 Hz se termine seule
    auEssai = false;
    auTxStop();
    if (auAvecPtt && txOn) setPtt(false);
    logf("Essai audio : fin d'émission.\n");
  }
  needDraw = true;
}

static void drawAudioPage() {
  drawHeader("Essais audio");
  // spectre du son reçu (GPIO6) : 0 à 4,8 kHz, -90 à 0 dB
  const int GX = 64, GY = 60, GW = 712, GH = 192;
  lcdFrame(6, 44, 788, 274);
  if (drawDynamic()) {
    const float FMAX = AU_RX_RATE / 2.0f;
    for (int k = 0; k <= 4; k++) {                     // grille : 0 à 4 kHz
      int x = GX + (int)(k * 1000 * GW / FMAX);
      fillRectA(x, GY, 1, GH, RGB(0x2A3038), 255);
      char l[8]; snprintf(l, sizeof(l), "%d k", k); textC(x - 30, GY + GH + 4, 60, 20, l, 2, C_GRIS);
    }
    for (int d = 0; d <= 90; d += 30) {
      int y = GY + d * GH / 90;
      fillRectA(GX, y, GW, 1, RGB(0x2A3038), 255);
      char l[8]; snprintf(l, sizeof(l), "%d", -d); text(GX - 44, y - 8, l, 2, C_GRIS);
    }
    for (uint16_t f : {1200, 1750, 2200}) {           // repères APRS et 1750 Hz
      int x = GX + (int)((float)f * GW / FMAX);
      for (int y = GY; y < GY + GH; y += 6) fillRectA(x, y, 1, 3, f == 1750 ? C_AMBRE : RGB(0x4A7A90), 255);
    }
    if (auSpec && auRxOn && auPicDb > -199) {
      for (int x = 0; x < GW; x++) {                   // maximum des raies de chaque colonne
        int b0 = x * AU_BINS / GW, b1 = max(b0 + 1, (x + 1) * AU_BINS / GW);
        float m = -200; for (int b = b0; b < b1 && b < AU_BINS; b++) m = max(m, auSpec[b]);
        int h = (int)((m + 90) * GH / 90); if (h < 0) h = 0; if (h > GH) h = GH;
        if (h) fillRectA(GX + x, GY + GH - h, 1, h, RGB(0x3FB8D8), 200);
      }
      char l[128], vpp[12], moy[12];
      float kv = vRefMv / 3300.0f;                     // correction : 3,3 V de la carte mesuré (Réglages › Poste)
      snprintf(vpp, sizeof(vpp), "%.3f", auVpp * kv); snprintf(moy, sizeof(moy), "%.3f", auMoy * kv);
      for (char *c = vpp; *c; c++) if (*c == '.') *c = ',';
      for (char *c = moy; *c; c++) if (*c == '.') *c = ',';
      snprintf(l, sizeof(l), "Pic %d Hz  %d dB   \xC2\xB7   %s V crête à crête   \xC2\xB7   repos %s V", (int)lroundf(auPicHz), (int)lroundf(auPicDb), vpp, moy);
      text(24, 290, l, 2, C_TEXTE);
      if (auSature) text(650, 290, "SATURATION", 2, C_ROUGE);
    } else text(24, 290, auRxOn ? "Réception : acquisition…" : "Réception arrêtée", 2, C_GRIS);
  }
  // émission d'un ton d'essai (GPIO11)
  groupBox(8, 322, 784, 70, "Hz");                    // titre court : les 9 boutons tiennent à côté
  for (int i = 0; i < AU_NT; i++) {                   // 9 tons de 300 à 2700 Hz
    char l[8]; snprintf(l, sizeof(l), "%u", AU_TONS[i]);
    btn(46 + i * 54, 334, 50, 48, l, B_AU_F + i, auFreq == AU_TONS[i]);
  }
  btn(536, 334, 48, 48, "\xE2\x88\x92", B_AU_MOINS, false, true);
  if (drawDynamic()) { char l[12]; snprintf(l, sizeof(l), "%d %%", auNiveau); textC(584, 334, 70, 48, l, 2, C_AMBRE); }
  btn(654, 334, 48, 48, "+", B_AU_PLUS, false, true);
  btn(708, 334, 78, 48, "PTT", B_AU_PTT, auAvecPtt);
  char t[64];
  if (auTxOn) snprintf(t, sizeof(t), "Arrêter (%lu s)", (unsigned long)((AU_TX_MAX - min(AU_TX_MAX, millis() - auTxT0)) / 1000));
  else snprintf(t, sizeof(t), "Émettre %u Hz", auFreq);
  btn(8, 404, 392, 44, t, B_AU_TX, auTxOn);
  btn(408, 404, 384, 44, "Retour", B_BACK);
}

// ---- APRS : stations entendues, balise
static const int APRS_BAL[5] = {0, 10, 20, 30, 60};

// trame dont la source est notre indicatif et qu'aucun relais n'a encore répétée
static bool aprsMaTrameDirecte(const uint8_t *d, int n) {
  if (n < 16) return false;
  char src[12], moi[16]; ax25Adr(d + 7, src); aprsMoi(moi, sizeof(moi));
  if (strcmp(src, moi)) return false;
  int i = 14; bool fin = d[13] & 1;
  while (!fin && i + 7 <= n) { if (d[i + 6] & 0x80) return false; fin = d[i + 6] & 1; i += 7; }
  return true;
}

// ---- niveau de réception de chaque station APRS (Quansheng : S-mètre interrogé 2,5 fois par seconde
// en mode APRS). On garde les mesures des 3 dernières secondes ; à chaque trame décodée, la plus forte
// avec porteuse est retenue pour la station (la trame dure de 0,3 à 1 s).
struct SigMes { uint32_t ms; int16_t dbm; bool porteuse; };
static SigMes sigHist[12]; static uint8_t sigI = 0; static uint32_t sigDernier = 0;
struct SigSta { char nom[12]; int16_t dbm; uint32_t ms; };
static SigSta sigSta[APRS_NSTA * 2]; static int sigNb = 0;
static void sigEchantillon() {
  if (modele != M_QUANSHENG || !k5RssiMs || k5RssiMs == sigDernier) return;
  sigDernier = k5RssiMs;
  sigHist[sigI] = {k5RssiMs, (int16_t)(k5RssiDbm + k5Cal()), k5Bruit < K5_BRUIT_PORTEUSE};
  sigI = (sigI + 1) % 12;
}
static int sigNoter(const char *nom) {                // renvoie le niveau retenu (INT16_MIN : aucun)
  if (!nom[0]) return INT16_MIN;
  int best = INT16_MIN; uint32_t now = millis();
  for (int i = 0; i < 12; i++) if (sigHist[i].ms && now - sigHist[i].ms < 3000 && sigHist[i].porteuse && sigHist[i].dbm > best) best = sigHist[i].dbm;
  int k = -1;
  for (int i = 0; i < sigNb; i++) if (!strcmp(sigSta[i].nom, nom)) { k = i; break; }
  if (k < 0) {
    if (sigNb < (int)(sizeof(sigSta) / sizeof(sigSta[0]))) k = sigNb++;
    else { k = 0; for (int i = 1; i < sigNb; i++) if (sigSta[i].ms < sigSta[k].ms) k = i; }
    strncpy(sigSta[k].nom, nom, 11); sigSta[k].nom[11] = 0;
  }
  sigSta[k].dbm = best == INT16_MIN ? INT16_MIN : best; sigSta[k].ms = now;
  return sigSta[k].dbm;
}
// « S7 », « S9+10 » (même échelle que le S-mètre de la page principale) ; « — » si pas de mesure
static void sigTexte(const char *nom, char *o, int n, uint16_t &c) {
  c = C_GRIS; snprintf(o, n, "\xE2\x80\x94");
  for (int i = 0; i < sigNb; i++) if (!strcmp(sigSta[i].nom, nom)) {
    int d = sigSta[i].dbm;
    if (d == INT16_MIN) return;
    if (d < sMetreS9 - 48) snprintf(o, n, "S0");
    else if (d <= sMetreS9) snprintf(o, n, "S%d", min(9, (d - sMetreS9 + 54) / 6));
    else snprintf(o, n, "S9+%d", (d - sMetreS9) / 10 * 10);
    c = d > sMetreS9 ? C_VERT : d >= sMetreS9 - 24 ? C_TEXTE : C_AMBRE;   // fort, moyen (S5 et plus), faible
    return;
  }
}

static void drawAprsPage() {
  drawHeader(aprsMode ? (String("APRS \xC2\xB7 ") + fmtFreq(aprsFreq)).c_str() : "APRS");
  lcdFrame(6, 44, 788, 286);
  if (drawDynamic()) {
    const int CX[6] = {20, 118, 160, 222, 290, 350};    // petite police : 13 lignes
    static const char *T[6] = {"Station", "D\xC3\xA9p.", "Heure", "Distance", "Signal", "Infos"};
    for (int i = 0; i < 6; i++) text(CX[i], 54, T[i], 1, C_GRIS);
    fillRectA(16, 72, 768, 1, RGB(0x3A3F47), 200);
    int ord[APRS_NSTA]; int n = aprsSta ? aprsNb : 0;
    for (int i = 0; i < n; i++) ord[i] = i;
    std::sort(ord, ord + n, [](int a, int b) { return aprsSta[a].ms > aprsSta[b].ms; });   // plus récentes d'abord
    if (aprsHaut > n - 13) aprsHaut = n - 13;
    if (aprsHaut < 0) aprsHaut = 0;
    int y = 80;
    if (!n) text(20, y + 4, aprsRxVoulu ? aprsMode ? "Aucune station entendue pour l'instant (volume du poste à mi-course)." : "Aucune station entendue." : "Réception APRS arrêtée.", 2, C_GRIS);
    for (int r = 0; aprsHaut + r < n && r < 13; r++, y += 19) {
      const AprsSta &st = aprsSta[ord[aprsHaut + r]];
      char l[100];
      bool sel = aprsSel[0] && !strcmp(aprsSel, st.nom);
      bool der = aprsDernier[0] && !strcmp(aprsDernier, st.nom);   // dernière station reçue
      if (sel) fillRectA(12, y - 4, 772, 19, RGB(0x4A3A18), 220);
      else if (der) { fillRectA(12, y - 4, 772, 19, RGB(0x1F4A33), 230); fillRect(12, y - 4, 3, 19, C_VERT); }
      text(CX[0], y, st.nom, 1, C_AMBRE);
      if (st.depEtat == 1) text(CX[1], y, st.dep, 1, C_TEXTE);          // département
      else if (st.depEtat == 2) text(CX[1], y, "\xE2\x80\x94", 1, C_GRIS);
      struct tm lt; localtime_r(&st.quand, &lt);
      if (st.quand > 1700000000) { snprintf(l, sizeof(l), "%02d:%02d", lt.tm_hour, lt.tm_min); text(CX[2], y, l, 1, C_TEXTE); }
      float km, cap;
      if (aprsDistCap(st, km, cap)) {
        snprintf(l, sizeof(l), km < 10 ? "%.1f km" : "%.0f km", km);
        for (char *c = l; *c; c++) if (*c == '.') *c = ',';
        text(CX[3], y, l, 1, C_TEXTE);
      } else text(CX[3], y, "\xE2\x80\x94", 1, C_GRIS);
      { char sg[12]; uint16_t sc; sigTexte(st.nom, sg, sizeof(sg), sc); text(CX[4], y, sg, 1, sc); }   // S-mètre à la réception
      const char *sy = st.pos ? aprsSymbole(st.symT, st.symC) : "";
      char al[16]; aprsAltTexte(st, al, sizeof(al));
      snprintf(l, sizeof(l), "%s%s%s%s%s%s%s", sy, (*sy && al[0]) ? " \xC2\xB7 " : "", al, ((*sy || al[0]) && st.com[0]) ? " \xC2\xB7 " : "", st.com,
               st.chemin[0] ? "  (via " : "", st.chemin[0] ? st.chemin : "");
      if (st.chemin[0]) strncat(l, ")", sizeof(l) - strlen(l) - 1);
      while (strlen(l) > 1 && textWidth(l, 9) > 784 - CX[5] - 10) {   // coupé à la largeur
        int k = strlen(l) - 1; while (k > 0 && (l[k] & 0xC0) == 0x80) k--; l[k] = 0;
      }
      text(CX[5], y + 2, l, 9, RGB(0xB8BEC6));        // très petite police
    }
    if (n > 13) {
      char p[24]; snprintf(p, sizeof(p), "%d-%d / %d", aprsHaut + 1, min(n, aprsHaut + 13), n);
      text(740 - textWidth(p, 1), 54, p, 1, C_GRIS);
    }
  }
  {                                                    // lignes tactiles (avant les boutons)
    int n = aprsSta ? aprsNb : 0;
    for (int r = 0; aprsHaut + r < n && r < 13; r++) addHit(12, 76 + r * 19, 772, 19, B_APRS_L0 + r);
  }
  // message : destinataire (vide = commentaire de la balise) et texte, touche Envoyer, dans un cadre
  if (drawStatic()) {
    rrect(6, 355, 788, 45, 9, 0x6A717C);              // liseré
    rrect(8, 357, 784, 41, 8, 0x0E1216);              // fond du cadre
  }
  if (!aprsTxPhase) {
    if (drawDynamic()) {
      insetBox(12, 359, 150, 37, true);
      text(20, 372, "\xC3\x80 :", 1, C_GRIS);
      text(48, 372, aprsDest[0] ? aprsDest : "balise", 1, aprsDest[0] ? C_AMBRE : C_GRIS);
      insetBox(156, 359, 400, 37, true);
      char m[80]; snprintf(m, sizeof(m), "%s", aprsMsg[0] ? aprsMsg : (aprsDest[0] ? "" : "Quansheng_ESP32 + locator (par d\xC3\xA9" "faut)"));
      while (strlen(m) > 1 && textWidth(m, 1) > 384) { int k = strlen(m) - 1; while (k > 0 && (m[k] & 0xC0) == 0x80) k--; m[k] = 0; }
      text(166, 372, m, 1, aprsMsg[0] ? C_TEXTE : C_GRIS);
    }
    addHit(12, 358, 150, 40, B_APRS_DEST);
    addHit(156, 358, 400, 40, B_APRS_MSG);
    btn(562, 359, 94, 37, aprsBas ? "P : basse" : "P : haute", B_APRS_PUIS, !aprsBas, false, false, 1);   // puissance en mode APRS
    btn(662, 359, 126, 37, "Envoyer", B_APRS_ENV, false, false, false, 2);
  }
  if (drawDynamic() && aprsTxPhase) {                  // pendant la balise seulement (l'intervalle est sur le bouton)
    char e[80], moi[16]; aprsMoi(moi, sizeof(moi));
    snprintf(e, sizeof(e), "Balise %s : %s", moi, aprsTxPhase == 1 ? "attente d'un canal libre\xE2\x80\xA6" : "\xC3\xA9mission\xE2\x80\xA6");
    text(20, 371, e, 2, C_ROUGE);                       // dans le cadre du message
  }
  if (!aprsTxPhase) drawNiveauAudio(16, 337, 768);
  char b[24];
  // RX / TX : vert en réception, rouge pendant la balise (un appui émet la balise) ; puis la fréquence
  // pas de touche RX / TX : l'émission part avec Envoyer (message) ou la balise périodique
  colorBtn(8, 404, 120, 44, aprsFreq == 14480000 ? "VHF 144,800" : "UHF 432,500", B_APRS_FREQ, BT_AMBRE, 1);
  btn(132, 404, 70, 44, "France", B_APRS_CARTE, false, false, false, 1);   // carte des stations, vue de la France
  btn(206, 404, 56, 44, "D\xC3\xA9p.", B_APRS_DEPS, false, false, false, 1);   // carte des départements reçus
  btn(266, 404, 56, 44, "Suivi", B_PROP, false, false, false, 1);   // suivi de propagation : stations choisies, courbes
  btn(326, 404, 72, 44, "Effacer", B_APRS_EFF, false, false, false, 1);   // vide la liste et retire les stations des deux cartes
  if (aprsBalMin) {                                    // intervalle et décompte jusqu'à la prochaine balise
    int32_t r = (int32_t)(aprsProchaine - millis()) / 1000; if (r < 0) r = 0;
    snprintf(b, sizeof(b), "%d min \xC2\xB7 %d:%02d", aprsBalMin, (int)(r / 60), (int)(r % 60));
  } else snprintf(b, sizeof(b), "Balise : arrêt");
  btn(402, 404, 130, 44, b, B_APRS_BAL, aprsBalMin != 0, false, false, 1);
  rfAgcBtn(536, 404, 78, 44);                          // AGC et gain du poste (k5page.h)
  rfGainBtn(618, 404, 74, 44);
  btn(696, 404, 96, 44, "Retour", B_BACK, false, false, false, 1);
}

// ---- trajets des stations APRS qui se déplacent : positions successives, tracées en rouge sur la carte
// France de l'écran et sur la page web /aprs ; gardées dans /trajets.bin (redémarrage), GPX par /trajet.gpx
static AprsTrk *aprsTrk = nullptr;
static bool trkSale = false;
static float trkMetres(float la0, float lo0, float la1, float lo1) {
  float k = cosf(la0 * (float)M_PI / 180), dx = (lo1 - lo0) * 111320.0f * k, dy = (la1 - la0) * 110540.0f;
  return sqrtf(dx * dx + dy * dy);
}
static bool trkPret() {
  if (!aprsTrk) aprsTrk = (AprsTrk *)heap_caps_calloc(TRK_N, sizeof(AprsTrk), MALLOC_CAP_SPIRAM);
  return aprsTrk != nullptr;
}
static AprsTrk *trkDe(const char *nom) {
  if (!aprsTrk) return nullptr;
  for (int i = 0; i < TRK_N; i++) if (aprsTrk[i].n && !strcmp(aprsTrk[i].nom, nom)) return &aprsTrk[i];
  return nullptr;
}
static void trkNote(const AprsSta &s) {                // nouvelle position reçue : ajoutée si la station a bougé (30 m)
  if (!s.pos || !trkPret()) return;
  AprsTrk *t = trkDe(s.nom);
  if (!t) {                                            // place libre, sinon l'indicatif entendu le moins récemment
    int k = -1, vieux = 0;
    for (int i = 0; i < TRK_N && k < 0; i++) if (!aprsTrk[i].n) k = i;
    if (k < 0) for (int i = 1; i < TRK_N; i++) if (aprsTrk[i].t[aprsTrk[i].n - 1] < aprsTrk[vieux].t[aprsTrk[vieux].n - 1]) vieux = i;
    t = &aprsTrk[k >= 0 ? k : vieux];
    memset(t, 0, sizeof(AprsTrk)); strncpy(t->nom, s.nom, sizeof(t->nom) - 1);
  }
  uint32_t maintenant = (uint32_t)time(nullptr);
  if (t->n && trkMetres(t->la[t->n - 1], t->lo[t->n - 1], s.lat, s.lon) < 30) { t->t[t->n - 1] = maintenant; return; }
  if (t->n == TRK_P) {                                 // plein : la plus ancienne position part
    memmove(t->la, t->la + 1, (TRK_P - 1) * sizeof(float)); memmove(t->lo, t->lo + 1, (TRK_P - 1) * sizeof(float));
    memmove(t->t, t->t + 1, (TRK_P - 1) * sizeof(uint32_t)); t->n--;
  }
  t->la[t->n] = s.lat; t->lo[t->n] = s.lon; t->t[t->n] = maintenant; t->n++;
  trkSale = true;
  if (t->n == 2) logf("APRS : %s se d\xC3\xA9place, trajet enregistr\xC3\xA9 (ligne rouge sur la carte).\n", t->nom);
}
static void trkSauve() {
  if (!aprsTrk) return;
  File f = LittleFS.open("/trajets.tmp", "w");
  if (!f) return;
  uint32_t entete[2] = {0x314B5254u, (uint32_t)sizeof(AprsTrk)};   // « TRK1 », taille d'un indicatif
  bool ok = f.write((const uint8_t *)entete, 8) == 8;
  for (int i = 0; ok && i < TRK_N; i++) if (aprsTrk[i].n) ok = f.write((const uint8_t *)&aprsTrk[i], sizeof(AprsTrk)) == sizeof(AprsTrk);
  f.close();
  if (ok) { LittleFS.remove("/trajets.bin"); LittleFS.rename("/trajets.tmp", "/trajets.bin"); }
}
static void trkCharge() {
  File f = LittleFS.open("/trajets.bin", "r");
  if (!f || !trkPret()) return;
  uint32_t entete[2] = {0, 0};
  if (f.read((uint8_t *)entete, 8) != 8 || entete[0] != 0x314B5254u || entete[1] != sizeof(AprsTrk)) { f.close(); return; }
  int n = 0, m = 0;
  while (n < TRK_N && f.read((uint8_t *)&aprsTrk[n], sizeof(AprsTrk)) == sizeof(AprsTrk)) { if (aprsTrk[n].n > TRK_P) aprsTrk[n].n = 0; else if (aprsTrk[n].n >= 2) m++; n++; }
  f.close();
  logf("APRS : %d trajet(s) relu(s).\n", m);
}
static void trkEfface() {                              // tous les trajets : mémoire et fichier, tout de suite
  if (aprsTrk) memset(aprsTrk, 0, TRK_N * sizeof(AprsTrk));
  trkSale = false; if (fsOk) LittleFS.remove("/trajets.bin");
  logf("APRS : trajets effac\xC3\xA9s.\n"); needDraw = true;
}
static void trkEffaceUn(const char *nom) {             // le trajet d'un seul indicatif
  AprsTrk *t = trkDe(nom); if (!t) return;
  memset(t, 0, sizeof(AprsTrk));
  if (fsOk) trkSauve(); trkSale = false;
  logf("APRS : trajet de %s effac\xC3\xA9.\n", nom); needDraw = true;
}

// ---- télémesure APRS : trames « T# », définitions PARM. / UNIT. / EQNS. / BITS. (messages), télémesure
// en base 91 dans le commentaire (« |ssaa…| »), commentaire libre, cap, vitesse, vitesse verticale.
// Toucher une station dans la liste APRS ouvre sa fiche (page P_FICHE) avec les valeurs décodées.
static Telem *telem = nullptr;
static char ficheNom[12] = "";                          // station affichée sur la page Fiche
static Telem *telemDe(const char *nom, bool creer) {
  if (!telem) { if (!creer) return nullptr; telem = (Telem *)heap_caps_calloc(TM_N, sizeof(Telem), MALLOC_CAP_SPIRAM); if (!telem) return nullptr; }
  int libre = -1, vieux = 0;
  for (int i = 0; i < TM_N; i++) {
    if (telem[i].nom[0] && !strcmp(telem[i].nom, nom)) return &telem[i];
    if (!telem[i].nom[0] && libre < 0) libre = i;
    if (telem[i].vu < telem[vieux].vu) vieux = i;
  }
  if (!creer) return nullptr;
  Telem *t = &telem[libre >= 0 ? libre : vieux];
  memset(t, 0, sizeof(Telem)); strncpy(t->nom, nom, sizeof(t->nom) - 1);
  return t;
}
static void telemListe(const char *s, char tab[][12], int nmax, int lmax) {   // « a,b,c » -> champs
  for (int k = 0; k < nmax; k++) tab[k][0] = 0;
  int k = 0, j = 0;
  for (; *s && k < nmax; s++) {
    if (*s == ',') { tab[k][j] = 0; k++; j = 0; continue; }
    if (j < lmax - 1 && (uint8_t)*s >= 32 && (uint8_t)*s < 127) tab[k][j++] = *s;
  }
  if (k < nmax) tab[k][j] = 0;
}
// profils connus, appliqués tant que la station n'envoie pas ses propres définitions (PARM, UNIT, EQNS)
static void telemProfil(Telem *t, const char *dest) {
  if (t->eqOk || t->parm[0][0]) return;
  if (!strncmp(dest, "APELK", 5)) {                    // Skytracker WB8ELK (pico-ballons) : base 91 du commentaire
    static const char *NOM[5] = {"Tension", "Temp.", "Satellites", "Indic. 1", "Indic. 2"};
    static const char *UNI[5] = {"V", "\xC2\xB0" "C", "", "", ""};
    static const float EQ[5][3] = {{0, 0.01f, 0}, {0, 1, -273}, {0, 1, 0}, {0, 1, 0}, {0, 1, 0}};
    for (int k = 0; k < 5; k++) { strncpy(t->parm[k], NOM[k], 11); t->parm[k][11] = 0; strncpy(t->unit[k], UNI[k], 9); t->unit[k][9] = 0;
                                  for (int c = 0; c < 3; c++) t->eq[k][c] = EQ[k][c]; }
    t->eqOk = true; t->profil = true;
    strncpy(t->projet, "Skytracker WB8ELK", sizeof(t->projet) - 1);
  }
}
static void telemTraite(const uint8_t *d, int n) {
  if (n < 16) return;
  char src[12], dest[12]; ax25Adr(d + 7, src); ax25Adr(d, dest);
  int i = 14; bool fin = d[13] & 1;
  while (!fin && i + 7 <= n) { fin = d[i + 6] & 1; i += 7; }
  if (i + 2 > n || d[i] != 0x03 || d[i + 1] != 0xF0) return;
  char info[260]; int il = min(n - i - 2, (int)sizeof(info) - 1);
  if (il < 1) return;
  memcpy(info, d + i + 2, il); info[il] = 0;
  for (int k = 0; k < il; k++) if (info[k] == '\r' || info[k] == '\n') { info[k] = 0; il = k; break; }
  uint32_t now = (uint32_t)time(nullptr);
  char t0 = info[0];
  if (t0 == ':' && il >= 11 && info[10] == ':') {      // message : définitions de télémesure (PARM., UNIT., EQNS., BITS.)
    char dst[10]; int k = 0; for (int j = 1; j < 10 && info[j] != ' '; j++) dst[k++] = toupper(info[j]); dst[k] = 0;
    char *tx = info + 11; char *acc = strchr(tx, '{'); if (acc) *acc = 0;
    bool p = !strncmp(tx, "PARM.", 5), u = !strncmp(tx, "UNIT.", 5), e = !strncmp(tx, "EQNS.", 5), b = !strncmp(tx, "BITS.", 5);
    if (!(p || u || e || b)) return;
    Telem *t = telemDe(dst, true); if (!t) return;
    if (t->profil) { memset(t->parm, 0, sizeof(t->parm)); memset(t->unit, 0, sizeof(t->unit)); memset(t->eq, 0, sizeof(t->eq)); t->eqOk = false; t->profil = false; t->projet[0] = 0; }   // vraies définitions : le profil s'efface
    if (p) telemListe(tx + 5, t->parm, 13, 12);
    else if (u) { char tmp[13][12]; telemListe(tx + 5, tmp, 13, 10); for (int j = 0; j < 13; j++) { strncpy(t->unit[j], tmp[j], 9); t->unit[j][9] = 0; } }
    else if (e) { char tmp[15][12]; telemListe(tx + 5, tmp, 15, 12); for (int j = 0; j < 15; j++) t->eq[j / 3][j % 3] = atof(tmp[j]); t->eqOk = true; }
    else { strncpy(t->sens, tx + 5, 8); t->sens[8] = 0; const char *c = strchr(tx + 5, ','); if (c) { strncpy(t->projet, c + 1, sizeof(t->projet) - 1); t->projet[sizeof(t->projet) - 1] = 0; } }
    logf("APRS : t\xC3\xA9l\xC3\xA9mesure de %s : d\xC3\xA9" "finition %.5s re\xC3\xA7ue.\n", dst, tx);
    return;
  }
  Telem *t = telemDe(src, true); if (!t) return;
  t->vu = now;
  telemProfil(t, dest);
  if (t0 == 'T' && info[1] == '#') {                    // T#seq,a1,a2,a3,a4,a5,bbbbbbbb
    char tab[7][12]; telemListe(info + 2, tab, 7, 12);
    strncpy(t->seq, tab[0], 7); t->seq[7] = 0;
    for (int k = 0; k < 5; k++) { t->aOk[k] = tab[k + 1][0] != 0; t->a[k] = atof(tab[k + 1]); }
    strncpy(t->bits, tab[6], 8); t->bits[8] = 0;
    t->tOk = true; t->b91 = false; t->tT = now;
    return;
  }
  const char *com = nullptr; int cl = 0;
  t->cv = false;
  if (t0 == '!' || t0 == '=' || t0 == '/' || t0 == '@') {
    const char *p = info + ((t0 == '/' || t0 == '@') ? 8 : 1); int pl = il - (p - info);
    if (pl >= 19 && isdigit((uint8_t)p[0])) {
      com = p + 19; cl = pl - 19;
      if (cl >= 7 && isdigit((uint8_t)com[0]) && com[3] == '/' && isdigit((uint8_t)com[4])) {   // ccc/sss
        t->cap = atoi(com) % 360; t->kmh = atoi(com + 4) * 1.852f; t->cv = true; com += 7; cl -= 7;
      }
    } else if (pl >= 13) {                             // position compressée : cap / vitesse en base 91
      com = p + 13; cl = pl - 13;
      uint8_t c = p[10], s = p[11], ty = p[12];
      if (c != ' ' && c >= '!' && c <= 'z' && ((ty - 33) & 0x18) != 0x10) { t->cap = ((c - 33) * 4) % 360; t->kmh = (powf(1.08f, s - 33) - 1) * 1.852f; t->cv = true; }
    }
  } else if (t0 == '`' || t0 == '\'') {                 // Mic-E : vitesse et cap
    if (il >= 9) {
      int sp = (info[4] - 28) * 10 + (info[5] - 28) / 10, dc = ((info[5] - 28) % 10) * 100 + (info[6] - 28);
      if (sp >= 800) sp -= 800; if (dc >= 400) dc -= 400;
      t->cap = dc % 360; t->kmh = sp * 1.852f; t->cv = true;
      com = info + 9; cl = il - 9;
    }
  } else if (t0 == '>') { com = info + 1; cl = il - 1; }
  if (!com || cl <= 0) return;
  char c2[200]; cl = min(cl, (int)sizeof(c2) - 1); memcpy(c2, com, cl); c2[cl] = 0;
  char *b1 = strchr(c2, '|'), *b2 = b1 ? strchr(b1 + 1, '|') : nullptr;   // télémesure base 91 : |ss11223344556677|
  if (b1 && b2) {
    int L = b2 - b1 - 1;
    if (L >= 4 && L <= 14 && L % 2 == 0) {
      snprintf(t->seq, sizeof(t->seq), "%d", (int)base91(b1 + 1, 2));
      int nc = (L - 2) / 2;
      for (int k = 0; k < 5; k++) { t->aOk[k] = k < nc; if (k < nc) t->a[k] = base91(b1 + 3 + 2 * k, 2); }
      t->bits[0] = 0;
      if (nc == 6) { int v = (int)base91(b1 + 13, 2); for (int k = 0; k < 8; k++) t->bits[k] = (v >> k) & 1 ? '1' : '0'; t->bits[8] = 0; }
      t->tOk = true; t->b91 = true; t->tT = now;
      memmove(b1, b2 + 1, strlen(b2 + 1) + 1);
    }
  }
  char *a = strstr(c2, "/A=");                          // altitude : affichée à part
  if (a && strlen(a) >= 9) memmove(a, a + 9, strlen(a + 9) + 1);
  int k = 0; for (char *q = c2; *q; q++) if ((uint8_t)*q >= 32 && (uint8_t)*q < 127) c2[k++] = *q; c2[k] = 0;
  while (k && c2[k - 1] == ' ') c2[--k] = 0;
  char *dbt = c2; while (*dbt == ' ') dbt++;
  if (*dbt) { strncpy(t->com, dbt, sizeof(t->com) - 1); t->com[sizeof(t->com) - 1] = 0; t->tCom = now; }
}
static void telemAltitude() {                           // après chaque trame : altitude des stations (vitesse verticale)
  if (!telem || !aprsSta) return;
  for (int i = 0; i < TM_N; i++) {
    if (!telem[i].nom[0]) continue;
    for (int j = 0; j < aprsNb; j++) if (!strcmp(aprsSta[j].nom, telem[i].nom) && aprsSta[j].alt) {
      Telem &t = telem[i]; uint32_t now = (uint32_t)time(nullptr);
      if (t.t1 && now - t.t1 < 2) { t.alt1 = aprsSta[j].altM; break; }
      if (t.t1 && aprsSta[j].altM == t.alt1) break;
      t.alt0 = t.alt1; t.t0 = t.t1; t.alt1 = aprsSta[j].altM; t.t1 = now;
      break;
    }
  }
}
static float telemValeur(const Telem &t, int k) {      // valeur réelle : a·x² + b·x + c (EQNS), sinon brute
  float x = t.a[k];
  if (!t.eqOk) return x;
  float A = t.eq[k][0], B = t.eq[k][1], C = t.eq[k][2];
  if (A == 0 && B == 0 && C == 0) return x;
  return A * x * x + B * x + C;
}
static String telemResume(const Telem &t) {             // une ligne : « Vbat 3,62 V · Temp -42 C … »
  String r;
  if (!t.tOk) return r;
  for (int k = 0; k < 5; k++) if (t.aOk[k]) {
    char v[48]; float x = telemValeur(t, k);
    snprintf(v, sizeof(v), "%s%s %.*f%s%s", r.length() ? " \xC2\xB7 " : "", t.parm[k][0] ? t.parm[k] : (String("A") + (k + 1)).c_str(),
             fabsf(x - lroundf(x)) < 0.005f ? 0 : 2, x, t.unit[k][0] ? " " : "", t.unit[k]);
    r += v;
  }
  return r;
}

static void drawFichePage() {
  char h[40]; snprintf(h, sizeof(h), "APRS \xC2\xB7 %s", ficheNom);
  drawHeader(h);
  lcdFrame(6, 44, 788, 354);
  if (drawDynamic()) {
    const AprsSta *s = nullptr;
    for (int j = 0; aprsSta && j < aprsNb; j++) if (!strcmp(aprsSta[j].nom, ficheNom)) s = &aprsSta[j];
    Telem *t = telemDe(ficheNom, false);
    uint32_t now = (uint32_t)time(nullptr);
    int y = 54; char l[160];
    auto ligne = [&](const char *lib, const char *val, uint16_t c) { text(20, y, lib, 2, C_GRIS); text(210, y, val, 2, c); y += 24; };
    if (s) {
      unsigned long ag = (millis() - s->ms) / 1000;
      snprintf(l, sizeof(l), "%s  \xC2\xB7  il y a %lu min %02lu s  \xC2\xB7  %u trame(s)%s%s", s->pos ? aprsSymbole(s->symT, s->symC) : "sans position",
               ag / 60, ag % 60, s->n, s->chemin[0] || s->via[0] ? "  \xC2\xB7  via " : "", s->chemin[0] ? s->chemin : s->via);
      ligne("Station", l, C_TEXTE);
      if (s->pos) {
        float km, cap; bool d = aprsDistCap(*s, km, cap);
        snprintf(l, sizeof(l), "%.4f  %.4f", s->lat, s->lon);
        if (d) { char q[48]; snprintf(q, sizeof(q), "   \xC2\xB7   %.1f km, %.0f\xC2\xB0 %s", km, cap, aprsCardinal(cap)); strncat(l, q, sizeof(l) - strlen(l) - 1); }
        if (s->depEtat == 1) { strncat(l, "   \xC2\xB7   d\xC3\xA9p. ", sizeof(l) - strlen(l) - 1); strncat(l, s->dep, sizeof(l) - strlen(l) - 1); }
        ligne("Position", l, C_AMBRE);
      }
      l[0] = 0;
      if (s->alt) snprintf(l, sizeof(l), "%ld m", (long)s->altM);
      if (t && t->t0 && t->t1 > t->t0 && t->t1 - t->t0 < 3600) {
        float vz = (float)(t->alt1 - t->alt0) / (t->t1 - t->t0);
        char q[48]; snprintf(q, sizeof(q), "   \xC2\xB7   %s %.1f m/s", vz > 0.05f ? "mont\xC3\xA9" "e" : vz < -0.05f ? "descente" : "palier", fabsf(vz));
        strncat(l, q, sizeof(l) - strlen(l) - 1);
      }
      if (t && t->cv) { char q[48]; snprintf(q, sizeof(q), "%s%.0f km/h, cap %d\xC2\xB0", l[0] ? "   \xC2\xB7   " : "", t->kmh, t->cap); strncat(l, q, sizeof(l) - strlen(l) - 1); }
      const AprsTrk *tr = trkDe(ficheNom);
      if (tr && tr->n >= 2) { char q[40]; snprintf(q, sizeof(q), "%strajet %d positions", l[0] ? "   \xC2\xB7   " : "", tr->n); strncat(l, q, sizeof(l) - strlen(l) - 1); }
      if (l[0]) ligne("Altitude, vitesse", l, C_TEXTE);
    } else ligne("Station", "plus dans la liste (effac\xC3\xA9" "e ou trop ancienne)", C_GRIS);
    // commentaire : sur deux lignes au plus
    if (t && t->com[0]) {
      const char *c = t->com; int x0 = 210, wmax = 770 - x0;
      text(20, y, "Commentaire", 2, C_GRIS);
      for (int r = 0; r < 2 && *c; r++) {
        char seg[121]; int k = min((int)strlen(c), 120);
        strncpy(seg, c, k); seg[k] = 0;
        while (k > 1 && textWidth(seg, 2) > wmax) {     // coupe à un espace, sinon au caractère
          int j = k - 1; while (j > 0 && c[j] != ' ') j--;
          k = j > 0 ? j : k - 1; seg[k] = 0;
        }
        text(x0, y, seg, 2, C_TEXTE); y += 24; c += k; while (*c == ' ') c++;
      }
    }
    fillRectA(18, y + 2, 764, 1, RGB(0x3A3F47), 220); y += 10;
    // télémesure
    if (t && t->tOk) {
      unsigned long ag = now > t->tT ? now - t->tT : 0;
      snprintf(l, sizeof(l), "T\xC3\xA9l\xC3\xA9mesure%s%s%s  \xC2\xB7  trame n\xC2\xB0 %s  \xC2\xB7  il y a %lu min%s", t->projet[0] ? " : " : "", t->projet,
               t->profil ? " (profil)" : "", t->seq, ag / 60, t->b91 ? "  \xC2\xB7  base 91" : "");
      text(20, y, l, 2, C_AMBRE); y += 26;
      for (int k = 0; k < 5; k++) {
        if (!t->aOk[k]) continue;
        int cx = 20 + (k % 3) * 256, cy = y + (k / 3) * 26;
        char v[64]; float x = telemValeur(*t, k);
        snprintf(v, sizeof(v), "%s : %.*f %s", t->parm[k][0] ? t->parm[k] : (String("Voie ") + (k + 1)).c_str(), fabsf(x - lroundf(x)) < 0.005f ? 0 : 2, x, t->unit[k]);
        text(cx, cy, v, 2, C_TEXTE);
      }
      y += 54;
      if (t->bits[0]) {
        int x = 20;
        for (int k = 0; k < 8 && t->bits[k]; k++) {
          bool on = t->bits[k] == (t->sens[k] ? t->sens[k] : '1');
          char v[24]; snprintf(v, sizeof(v), "%s", t->parm[5 + k][0] ? t->parm[5 + k] : (String("B") + (k + 1)).c_str());
          int w = textWidth(v, 1) + 14;
          if (x + w > 780) break;
          rrect(x, y, w, 20, 6, on ? 0x1F6B3A : 0x2A2E35); text(x + 7, y + 3, v, 1, on ? C_VERT : C_GRIS); x += w + 6;
        }
        y += 26;
      }
      if (!t->eqOk && !t->parm[0][0]) text(20, y, "Valeurs brutes : la station n'a pas (encore) envoy\xC3\xA9 ses d\xC3\xA9" "finitions PARM / UNIT / EQNS.", 1, C_GRIS);
    } else text(20, y, "Pas de t\xC3\xA9l\xC3\xA9mesure re\xC3\xA7ue de cette station (trames T#, d\xC3\xA9" "finitions PARM / UNIT / EQNS, ou commentaire |\xE2\x80\xA6|).", 1, C_GRIS);
  }
  btn(8, 404, 190, 44, "Voir sur la carte", B_FICHE_CARTE, false, false, false, 1);
  { const AprsTrk *tr = trkDe(ficheNom); btn(202, 404, 190, 44, "Effacer le trajet", B_FICHE_EFFTRK, false, false, !(tr && tr->n >= 1), 1); }
  { bool sv = propSuivie(ficheNom); btn(396, 404, 196, 44, sv ? "Suivie (propagation)" : "Suivre (propagation)", B_FICHE_SUIVRE, sv, false, false, 1); }
  btn(596, 404, 196, 44, "Retour", B_BACK);
}

// réception en fond, trames reçues, balise automatique et émission (alternat + modulateur)
static void aprsBoucle() {
  static uint32_t tv = 0;
  if (millis() - tv > 1000) {                          // (re)lance la réception si elle est voulue
    tv = millis();
    if (aprsRxVoulu && (!aprsRxOn || !auTask)) aprsRxDemarre();
    else if (!aprsRxVoulu && aprsRxOn) aprsRxArrete();
  }
  {                                                    // altitude du sol : toutes les 20 s s'il en manque
    static uint32_t ts = 0;
    if (millis() - ts > 20000 && !solEnCours && WiFi.status() == WL_CONNECTED && aprsSta) {
      ts = millis();
      bool besoin = !aprsSolMoiOk;
      for (int i = 0; i < aprsNb && !besoin; i++) besoin = solABesoin(aprsSta[i]) || depABesoin(aprsSta[i]);   // altitude, département
      if (besoin && tacheReseau()) { solEnCours = true; xTaskNotifyGive(meteoTask); }
    }
    static uint32_t vs = 0;
    if (aprsSeq != vs) {
      vs = aprsSeq;
      static uint32_t vuMs = 0;                        // stations reçues depuis le dernier passage : courbe
      uint32_t maintenant = millis();
      for (int i = 0; aprsSta && i < aprsNb; i++) if ((int32_t)(aprsSta[i].ms - vuMs) > 0) { courbeNote(aprsSta[i].nom); trkNote(aprsSta[i]); }
      for (int i = 0; aprsSta && i < aprsNb; i++)       // notifications : stations entendues depuis moins de 30 min
        if (maintenant - aprsSta[i].ms < 1800000UL) notifVerifie(aprsSta[i]);
      vuMs = maintenant;
      if ((page == P_APRS || page == P_CARTE || page == P_DEPS || page == P_DEPLIST || page == P_DEPCOURBE) && !padOpen && !dlgOpen) needDraw = true;
    }
    static uint32_t tdep = 0;                          // départements reçus : sauvegarde au plus toutes les 30 s
    if (aprsFreqAppliquer && !busy() && !aprsTxPhase && !txOn) {   // APRS VHF / UHF : poste mis sur la fréquence
      aprsFreqAppliquer = false;
      if (!aprsMode) aprsModeBascule(true);             // pas encore en mode APRS : il est activé sur cette fréquence
      else if (form.f != aprsFreq || form.low != aprsBas) {
        if (form.f != aprsFreq && inBand(form.f)) { bandMem[bandOf(form)] = form; haveBand[bandOf(form)] = true; }   // la ligne quittée garde son réglage
        form.f = aprsFreq; form.sftd = 0; form.tx = 0; form.rx = 0; form.narrow = false; form.low = aprsBas;
        formVer++; nextCmd = String("Mode APRS  \xC2\xB7  ") + fmtFreq(aprsFreq); sendForm(); savePrefs();
      }
    }
    static uint32_t capT0 = 0;                         // copie demandée : jamais plus de 10 s d'attente
    if (depCapEtat == 1) {
      if (!capT0) { capT0 = millis(); depCapErr[0] = 0; }
      captureEcranLibre();                             // horloge à aiguilles fermée le temps de la copie
      if (page != depCapCible && !padOpen && !dlgOpen && !kbOpen && !edOpen) {   // copie demandée par le web
        depPageAvant = page; page = (Page)depCapCible; needDraw = true;
      }
      if (millis() - capT0 > 10000) {                  // écran occupé (clavier, pavé, fenêtre ouverts…)
        depCapEtat = 0; capT0 = 0;
        snprintf(depCapErr, sizeof(depCapErr), "%s", (padOpen || dlgOpen || kbOpen || edOpen) ? "\xC3\xA9" "cran occup\xC3\xA9 (clavier ou fen\xC3\xAAtre ouverts sur la carte)" : "page non dessin\xC3\xA9" "e \xC3\xA0 temps");
        logf("Copie d'\xC3\xA9" "cran abandonn\xC3\xA9" "e : %s.\n", depCapErr);
        if (depPageAvant >= 0) { page = (Page)depPageAvant; depPageAvant = -1; }
        captureFinie(); needDraw = true;
      }
    } else capT0 = 0;
    if (depCapEtat >= 2 && depPageAvant >= 0) { page = (Page)depPageAvant; depPageAvant = -1; needDraw = true; }
    if (depCapEtat >= 2) captureFinie();
    static uint32_t capT2 = 0;                         // compression / envoi : jamais bloqué plus de 90 s
    if (depCapEtat >= 2) { if (!capT2) capT2 = millis(); else if (millis() - capT2 > 90000) {
      depCapEtat = 0; capT2 = 0; snprintf(depCapErr, sizeof(depCapErr), "compression ou envoi non termin\xC3\xA9 (t\xC3\xA2" "che r\xC3\xA9seau)");
      logf("Copie d'\xC3\xA9" "cran abandonn\xC3\xA9" "e : %s.\n", depCapErr); } }
    else capT2 = 0;
    if (depCapEtat == 2 && tacheReseau()) xTaskNotifyGive(meteoTask);   // copie d'écran des départements à envoyer
    driveAuto();                                       // images APRS vers Google Drive, toutes les N minutes
    k5ScanSuivre();                                    // réponse du poste au lancement / à l'arrêt du scan
    if (depSale && millis() - tdep > 30000) { tdep = millis(); depSale = false; prefs.putBytes("depC", depCompte, sizeof(depCompte));
                                              if (depNVus) prefs.putBytes("depH", depVus, depNVus * 4); }
    if (depPosSale && fsOk && millis() - tdep > 30000) { tdep = millis(); depPosSale = false; depPosSauve(); }   // positions des stations comptées
    { static uint32_t ttrk = 0; if (trkSale && fsOk && millis() - ttrk > 120000) { ttrk = millis(); trkSale = false; trkSauve(); } }   // trajets : toutes les 2 min au plus
    static uint32_t tnot = 0;                          // courriels en attente : tâche réseau réveillée (au plus toutes les 5 s)
    if (notifAEnvoyer() && millis() - tnot > 5000 && tacheReseau()) { tnot = millis(); xTaskNotifyGive(meteoTask); }
    static uint32_t tcrbAff = 0;                       // page Courbe : l'axe du temps avance toutes les 20 s
    if (page == P_DEPCOURBE && millis() - tcrbAff > 20000 && !padOpen && !dlgOpen) { tcrbAff = millis(); needDraw = true; }
    static uint32_t tcrb = 0;                          // courbe des indicatifs : sauvegarde au plus chaque minute
    if (courbeASauver() && millis() - tcrb > 60000) { tcrb = millis(); courbeSauve(); }
  }
  if (sstvTxAutoAt && millis() > sstvTxAutoAt && !busy()) { sstvTxAutoAt = 0; sstvTxLance(); }   // après l'écriture du TOT
  if (sstvTxEtat >= 2) {                               // SSTV : fin d'émission
    bool ok = sstvTxEtat == 2;
    sstvTxEtat = 0;
    if (txOn) setPtt(false);
    setStatus(ok ? (sstvTxStop ? "\x01SSTV : émission arrêtée" : "\x01SSTV : image émise") : "SSTV : ÉCHEC DU MODULATEUR (I2S)", ok ? C_VERT : C_ROUGE);
    logf("SSTV : fin d'émission (%s).\n", ok ? (sstvTxStop ? "arrêtée" : "complète") : "échec");
    needDraw = true;
  }
  {                                                    // triangle d'alerte clignotant (barre de messages)
    static uint32_t tb = 0; static bool avant = false;
    bool al = posteAlerte();
    if ((al && millis() - tb > 500) || (!al && avant)) { tb = millis(); if (!needDraw) drawHeaderOnly(); }
    avant = al;
  }
  {                                                    // RTTY : décodeur, fin d'émission, redessin
    static uint32_t tr = 0;
    if (millis() - tr > 1000) {
      tr = millis();
      if (rttyVoulu && (!rttyRxOn || !auTask)) { ft8ForceRtty = false; rttyRxDemarre(); }
      else if (ft8Rx && (!rttyRxOn || !auTask)) { ft8ForceRtty = !rttyVoulu; rttyRxDemarre(); }   // FT8 : même échantillons (9 600 Hz)
      else if (!rttyVoulu && rttyRxOn && !ft8Rx) rttyRxOn = false;
    }
    if (rttyTxEtat >= 2) {
      bool ok = rttyTxEtat == 2; rttyTxEtat = 0;
      if (txOn) setPtt(false);
      setStatus(ok ? (rttyTxStop ? "\x01RTTY : émission arrêtée" : "") : "RTTY : ÉCHEC DU MODULATEUR (I2S)", ok ? C_VERT : C_ROUGE);
      needDraw = true;
    }
    static uint32_t rv = 0, rd = 0;
    if (page == P_RTTY && (rv != rttyVer || millis() - rd > 1000) && millis() - rd > 250 && !padOpen && !dlgOpen && !kbOpen) { rv = rttyVer; rd = millis(); needDraw = true; }
  }
  if (sstvBalMin && sstvMode && sstvTxEtat == 0 && !sstvTxApres && !busy() && !txOn && sstvEtat != 1 &&
      millis() - sstvBalT >= (uint32_t)sstvBalMin * 60000) {   // balise SSTV (pas pendant une réception)
    sstvBalT = millis();
    logf("Balise SSTV : émission automatique.\n");
    sstvTxLance();
  }
  if (((page == P_SSTV && sstvMode && sstvTxEtat != 1) || (page == P_RTTY && rttyMode && rttyTxEtat != 1) || (page == P_APRS && (aprsMode || aprsRxOn) && !aprsTxPhase)) && !txOn) {   // APRS : dès que la réception tourne
    static uint32_t tn = 0;                            // niveau du son : 3 fois par seconde
    if (millis() - tn > 330) { tn = millis(); if (!padOpen && !dlgOpen && !kbOpen && !ddOpen) needDraw = true; }
  }
  {                                                  // son reçu : la tâche audio doit exister dès qu'un usage la demande
    static uint32_t tv = 0, echVu = 0;
    if ((auRxOn || aprsRxOn || sstvRxOn || rttyRxOn || auNivOn) && !auTask && millis() - tv > 1000) {
      tv = millis();
      if (!auTache()) logf("Audio : tâche de réception non créée (mémoire), nouvel essai.\n");
    }
    if (auAdcEchecs != echVu) { echVu = auAdcEchecs; logf("Audio : démarrage de l'ADC refusé, nouvel essai.\n"); }
    static uint32_t relVu = 0;
    if (auAdcRelances != relVu) { relVu = auAdcRelances; logf("Audio : l'ADC ne donnait plus de données, relancé.\n"); }
  }
  if (k5BatNouv && modele == M_QUANSHENG) {             // nouvelle tension : ligne « Poste » de la page Infos
    k5BatNouv = false;
    if (nInfo > 0 && radioInfo[0].indexOf("Quansheng") >= 0) { radioInfo[0] = k5LignePoste(); if (page == P_INFO) needDraw = true; }
    if (page == P_VFO && !padOpen && !dlgOpen) needDraw = true;   // tension au-dessus du S-mètre
  }
  {                                                  // RTTY : indicatif du correspondant lu dans « DE <indicatif> »
    static uint32_t vu = 0;
    if (rttyMode && rttyVer != vu) {
      vu = rttyVer;
      char lig[RT_LIG][RT_COL + 1]; int fin;
      portENTER_CRITICAL(&rttyMux); memcpy(lig, rttyTxt, sizeof(lig)); fin = rttyLig; portEXIT_CRITICAL(&rttyMux);
      String s = " ";
      for (int k = 2; k >= 0; k--) { s += lig[(fin - k + RT_LIG) % RT_LIG]; s += ' '; }
      int p = s.lastIndexOf(" DE ");
      while (p >= 0) {
        int a = p + 4, b = a;
        while (b < (int)s.length() && (isalnum((unsigned char)s[b]) || s[b] == '/')) b++;
        String c = s.substring(a, b); c.toUpperCase();
        bool chiffre = false, lettre = false;
        for (unsigned i = 0; i < c.length(); i++) { if (isdigit((unsigned char)c[i])) chiffre = true; if (isalpha((unsigned char)c[i])) lettre = true; }
        if (c.length() >= 3 && c.length() <= 10 && chiffre && lettre && c != String(gCall)) {
          if (c != String(rttyCorr)) { strncpy(rttyCorr, c.c_str(), 10); rttyCorr[10] = 0; prefs.putString("rCor", rttyCorr); if (page == P_RTTY) needDraw = true; }
          break;
        }
        p = p > 0 ? s.lastIndexOf(" DE ", p - 1) : -1;
      }
    }
  }
  sMetreVoulu = page == P_VFO || page == P_SAT || aprsMode;   // APRS : niveau de chaque trame reçue (liste)
  if (page == P_VFO || page == P_SAT) {                                   // niveau du haut-parleur : mesure et rafraîchissement
    if (!auNivOn || !auTask) auNivDemarre();
    static int nv = -1; static uint32_t tn = 0;
    bool fr = millis() - auNivMs < 1000 && !txOn;
    bool sg = fr && millis() - auNivSigMs < 2000;
    float pv = sg ? auNivSigPct : auNivPct;
    int k = !fr ? -1 : (sg ? 2000 : auSouffle ? 3000 : 0) + ((auEcrete && sg) || pv > 92 ? 999 : (int)(pv / 4));
    if (k != nv && millis() - tn > 330 && !padOpen && !dlgOpen && !ddOpen && !kbOpen && !edOpen) { nv = k; tn = millis(); needDraw = true; }
  } else auNivOn = false;
  if (page == P_VFO && modele == M_QUANSHENG) {      // S-mètre : redessiné quand son affichage change
    static int vu = -1; static uint32_t td = 0;
    int d = sMetreMaj();
    int v = (k5Bruit < K5_BRUIT_PORTEUSE ? 100000 : 0) + (sMetreFrais() ? sMetreSegs(d) * 1000 + (d < sMetreS9 - 48 ? 0 : d <= sMetreS9 ? (d - sMetreS9 + 54) / 6 : 10 + (d - sMetreS9) / 10) : -2);
    if (v != vu && millis() - td > 300 && !padOpen && !dlgOpen && !ddOpen && !kbOpen) { vu = v; td = millis(); needDraw = true; }
  }
  if (page == P_GRAPHE) { static uint32_t sq = 0, tg = 0; if ((sq != grapheSeq || millis() - tg > 30000) && !padOpen && !dlgOpen) { sq = grapheSeq; tg = millis(); needDraw = true; } }
  if (page == P_METEO) { static uint32_t tm2 = 0; if (millis() - tm2 > 1000) { tm2 = millis(); if (!padOpen && !dlgOpen && !kbOpen) needDraw = true; } }
  if (page == P_APRS && aprsBalMin) { static uint32_t ta = 0; if (millis() - ta > 1000) { ta = millis(); if (!padOpen && !dlgOpen && !kbOpen) needDraw = true; } }
  if (page == P_SSTV && sstvBalMin) { static uint32_t tb = 0; if (millis() - tb > 1000) { tb = millis(); if (!padOpen && !dlgOpen && !kbOpen) needDraw = true; } }
  if (sstvTxEtat == 1 && page == P_SSTV) { static uint32_t tt = 0; if (millis() - tt > 1000) { tt = millis(); if (!padOpen && !dlgOpen) needDraw = true; } }
  {                                                    // SSTV : décodeur en tâche de fond
    static uint32_t tv2 = 0;
    if (millis() - tv2 > 1000) {
      tv2 = millis();
      if (sstvVoulu && (!sstvRxOn || !auTask) && sstvInit()) sstvRxDemarre();
      else if (!sstvVoulu && sstvRxOn) sstvRxOn = false;
    }
    static uint32_t vs2 = 0, td2 = 0; static uint8_t e2 = 0;
    if (sstvEtat != e2) {                               // début ou fin d'une image : journal
      if (e2 == 1 && sstvEtat == 0 && sstvLigne > 16) sstvVoirRx = true;   // image (même partielle) : la garder à l'écran
      e2 = sstvEtat; logf("SSTV : %s\n", sstvDiag);
      if (e2 == 1 && page != P_SSTV) setStatus(String("\x01") + "SSTV : " + sstvDiag, C_VERT);
    }
    if (sstvSeq != vs2 && page == P_SSTV && millis() - td2 > 300 && !padOpen && !dlgOpen) { vs2 = sstvSeq; td2 = millis(); needDraw = true; }
  }
  bool vu = false;
  sigEchantillon();                                    // niveaux du S-mètre des dernières secondes
  static uint32_t tFinTx = 0; static bool niveauAOublier = false;
  if (aprsTxPhase == 2) { tFinTx = millis(); niveauAOublier = true; }   // pendant notre balise, et juste après
  if (niveauAOublier && aprsTxPhase == 0 && millis() - tFinTx > 400) {
    // niveau « Volume » : la crête mesurée pendant notre émission (notre son qui revient sur l'entrée
    // audio) est oubliée ; la prochaine station reçue (par exemple le digipeater qui répète) compte seule
    niveauAOublier = false; auNivSigPct = 0; auNivSigMs = 0;
  }
  while (aprsRing && aprsTail != aprsHead) {
    uint8_t t = aprsTail;
    if (tFinTx && millis() - tFinTx < 1500 && aprsMaTrameDirecte(aprsRing[t].d, aprsRing[t].n)) {
      // notre propre balise captée par le décodeur pendant l'émission (le son envoyé au micro du poste
      // revient sur l'entrée audio) : ignorée. Répétée par un relais (indicatif marqué « * »), elle reste.
      aprsTail = (t + 1) & 7; continue;
    }
    uint32_t sq = aprsSeq;
    aprsTraite(aprsRing[t].d, aprsRing[t].n);
    if (aprsSeq != sq) {                               // niveau reçu pendant la trame : liste APRS et suivi
      int dbm = sigNoter(aprsDernier);
      propNoter(aprsDernier, dbm, aprsRing[t].d, aprsRing[t].n);
    }
    telemTraite(aprsRing[t].d, aprsRing[t].n);        // télémesure, commentaire, cap et vitesse (fiche)
    igGate(aprsRing[t].d, aprsRing[t].n);             // iGate : vers Internet (APRS-IS)
    aprsTail = (t + 1) & 7; vu = true;
  }
  if (vu) telemAltitude();
  igBoucle();
  propBoucle();
  if (vu && (page == P_APRS || page == P_CARTE || page == P_DEPS || page == P_FICHE) && !padOpen && !dlgOpen) needDraw = true;
  if (aprsBalMin && (int32_t)(millis() - aprsProchaine) >= 0) {
    aprsProchaine = millis() + aprsBalMin * 60000UL;
    if (aprsMode) aprsTxDemande = true;                // balise périodique : seulement en mode APRS (sinon rien, sans message)
  }
  if (aprsTxPhase == 0 && aprsTxDemande) {
    aprsTxDemande = false; aprsTxMsg = aprsTxMsgDemande; aprsTxMsgDemande = false;
    if (form.f != aprsFreq) { setStatus("BALISE : ACTIVER D'ABORD LE MODE APRS (" + fmtFreq(aprsFreq) + ")", C_AMBRE); }
    else if (busy() || passerelle || auTxOn || txOn) { setStatus("BALISE APRS REPORTÉE : POSTE OCCUPÉ", C_AMBRE); aprsProchaine = millis() + 60000; }
    else { aprsTxPhase = 1; aprsTxT = millis(); if (page == P_APRS) needDraw = true; }
  }
  if (aprsTxPhase == 1) {                              // canal libre depuis 1,5 s (10 s d'attente au plus)
    bool occupe = aprsRxOn && millis() - aprsFlagMs < 1500;
    if (occupe && millis() - aprsTxT < 10000) return;
    char texte[140];
    if (!aprsConstruit(texte, sizeof(texte))) { setStatus("BALISE : QRA LOCATOR INVALIDE", C_ROUGE); aprsTxPhase = 0; return; }
    setPtt(true);
    if (!txOn) { aprsTxPhase = 0; return; }
    aprsTxEtat = 1;
    if (xTaskCreatePinnedToCore(aprsTxTache, "aprsTX", 4096, nullptr, 3, nullptr, 0) != pdPASS) {
      setPtt(false); setStatus("BALISE : MÉMOIRE INSUFFISANTE", C_ROUGE); aprsTxPhase = 0; return;
    }
    logf("APRS émis : %s\n", texte);
    if (aprsTxMsg) setStatus(String("MESSAGE APRS ENVOY\xC3\x89 \xC3\x80 ") + aprsDest, C_VERT);
    aprsTxPhase = 2; aprsTxT = millis();
    if (page == P_APRS) needDraw = true;
  }
  if (aprsTxPhase == 2 && (aprsTxEtat != 1 || millis() - aprsTxT > 6000)) {
    setPtt(false);
    if (aprsTxEtat == 2) { if (!aprsTxMsg) setStatus(""); }   // pas de message après la balise
    else { setStatus("BALISE : ÉCHEC DU MODULATEUR (I2S)", C_ROUGE); logf("APRS : échec du modulateur (état %d).\n", (int)aprsTxEtat); }
    aprsTxPhase = 0;
    if (page == P_APRS) needDraw = true;
  }
}

// S-mètre en bas à droite du cadre des fréquences : 9 points S (S9 réglable : -83 dBm par défaut, 6 dB par point,
// définition IARU au-dessus de 30 MHz) puis S9+20 et S9+40. Quansheng : niveau lu au poste ;
// Baofeng : grisé (le UV-5R ne transmet pas son niveau reçu)
static int sMetreSegs(int dbm) {                      // référence réglable : S9 = sMetreS9 dBm
  int n = 0, s9 = sMetreS9;
  for (int i = 1; i <= 9; i++) if (dbm >= s9 - 54 + 6 * i) n = i;
  if (dbm >= s9 + 20) n = 10;
  if (dbm >= s9 + 40) n = 11;
  return n;
}
// niveau affiché : monte aussitôt, redescend de 12 dB par seconde (comme une aiguille) ;
// sans mesure valable depuis 1,5 s (récepteur en veille, rien reçu), il retombe vers S0
static float sMetreDisp = -160;
// étalonnage : dBm vrais = RSSI / 2 - 160 + correction. Mesuré par F4GSC au générateur RF, porteuse
// pure : à 145 MHz, 21 dB trop haut (de -136 à -29 dBm, pente exacte) ; à 433 MHz, 9 dB trop
// haut (médiane des 14 points de -119 à -25 dBm). Au-dessous de 300 MHz : valeur VHF.
static const int K5_CAL_VHF = -21, K5_CAL_UHF = -9;
static int k5Cal() { return form.f && form.f < 30000000 ? K5_CAL_VHF : K5_CAL_UHF; }   // f en pas de 10 Hz
static bool sMetreRepond() { return modele == M_QUANSHENG && millis() - k5RepMs < 2000 && k5RepMs; }
static int sMetreMaj() {
  static uint32_t t0 = 0;
  uint32_t now = millis(); float dt = t0 ? (now - t0) / 1000.0f : 0; t0 = now;
  float cible = (k5RssiMs && now - k5RssiMs < 1500) ? (float)(k5RssiDbm + k5Cal()) : -160;
  if (cible > sMetreDisp) sMetreDisp = cible;
  else sMetreDisp = max(cible, sMetreDisp - 12 * dt);
  return (int)lroundf(sMetreDisp);
}
static bool sMetreFrais() { return sMetreRepond(); }
static void drawSMetre(int x, int y) {
  if (!drawDynamic()) return;
  bool q = modele == M_QUANSHENG, frais = sMetreFrais();
  int dbm = (int)lroundf(sMetreDisp), n = frais ? sMetreSegs(dbm) : 0;
  char l[12];
  if (!frais) strcpy(l, "S \xE2\x80\x94");
  else if (dbm < sMetreS9 - 48) strcpy(l, "S0");
  else if (dbm <= sMetreS9) snprintf(l, sizeof(l), "S%d", min(9, (dbm - sMetreS9 + 54) / 6));
  else snprintf(l, sizeof(l), "S9+%d", (dbm - sMetreS9) / 10 * 10);
  // vrai signal (porteuse FM : indicateur de bruit bas) en vert ; énergie sans porteuse
  // (souffle, brouillage de l'écran ou de l'ESP32 proches) en gris bleuté
  bool porteuse = k5Bruit < K5_BRUIT_PORTEUSE;
  uint16_t cS = porteuse ? C_VERT : RGB(0x6E8090), cP = porteuse ? C_ROUGE : RGB(0x8A7A80);
  int xb = x + 50;
  text(xb - 6 - textWidth(l, 1), y, l, 1, frais && n ? (n >= 10 ? cP : cS) : q ? C_GRIS : RGB(0x4A4F57));
  for (int i = 1; i <= 11; i++) {
    int hs = 5 + i;                                    // segments un peu plus hauts vers la droite
    uint16_t c = !q ? RGB(0x34383F) : i <= n ? (i <= 9 ? cS : cP) : RGB(0x2A2F36);
    fillRectA(xb + (i - 1) * 8, y + 16 - hs, 6, hs, c, 255);
  }
  if (q && k5BatCv > 0) {                              // batterie du poste, au-dessus du S-mètre
    char b[40]; bool charge = k5BatI > 0;
    snprintf(b, sizeof(b), "Batt. %d,%02d V%s", k5BatCv / 100, k5BatCv % 100, charge ? " \xC2\xB7 charge" : "");
    int pct = k5BatPct(k5BatCv);
    uint16_t c = charge ? C_VERT : pct <= 15 ? C_ROUGE : pct <= 35 ? C_AMBRE : RGB(0x9AA0A8);
    text(x + 140 - textWidth(b, 1), y - 18, b, 1, c);
  }
  addHit(x, y - 20, 140, 40, B_SMETRE);             // toucher : niveau en dBm, batterie (Quansheng) ou explication (Baofeng)
}

// ---- scan du Quansheng (firmware à commandes étendues) : appui long sur ✱ (mode canal : canaux de la
// liste de scan ; mode fréquence : balayage au pas), EXIT pour l'arrêter. La demande passe par la tâche radio.
static const char *k5ScanDemander(bool marche) {      // nullptr : demande acceptée ; sinon la raison
  if (modele != M_QUANSHENG) return "SCAN : QUANSHENG SEULEMENT (FIRMWARE À COMMANDES ÉTENDUES)";
  if (busy() || txOn || passerelle) return "POSTE OCCUPÉ : RÉESSAYER";
  if (k5Req || k5ScanAttente) return "DEMANDE PRÉCÉDENTE EN COURS";
  strcpy(k5ReqTxt, marche ? "*" : "E"); k5ReqLong = marche;
  k5ScanSeq = k5ReqSeq; k5ScanAttente = marche ? 1 : 2;
  k5Req = K5R_TOUCHES;
  return nullptr;
}
static void k5ScanSuivre() {
  if (!k5ScanAttente || k5ReqSeq == k5ScanSeq) return;
  bool marche = k5ScanAttente == 1, ok = strstr(k5ReqRep, " : OK") != nullptr;
  k5ScanAttente = 0;
  if (ok) {
    k5ScanOn = marche;
    k5ScanMsg = marche ? (sqlUI == 0 ? "Scan lancé (squelch à 0 : il s'arrêtera sur le souffle)" : "Scan lancé") : "Scan arrêté";
    setStatus(marche ? (sqlUI == 0 ? "SCAN LANCÉ · SQUELCH À 0 : IL S'ARRÊTERA SUR LE SOUFFLE" : "SCAN LANCÉ") : "SCAN ARRÊTÉ", sqlUI == 0 && marche ? C_AMBRE : C_VERT);
  } else {
    k5ScanMsg = String(marche ? "Scan non lancé : " : "Arrêt non confirmé : ") + k5ReqRep;
    String e = k5ScanMsg; e.toUpperCase(); setStatus(e, C_ROUGE);
  }
  logf("Quansheng : %s\n", k5ScanMsg.c_str());
  k5ScanMsgSeq++; needDraw = true;
}

static void drawVfoPage() {
  drawHeader("");
  lcdFrame(6, 44, 596, 194);                       // cadre des fréquences
  lcdFrame(610, 44, 184, 194, false);              // cadre du pavé, à droite, même hauteur
  int act = bandOf(form);
  Vfo lineV[2];
  bool known[2];
  for (int b = 0; b < 2; b++) {
    if (b == act) { lineV[b] = form; known[b] = form.ok; }
    else { lineV[b] = bandMem[b]; known[b] = haveBand[b]; }
  }
  int y = 60;
  y += drawLine(lineV[0], known[0], 0, act == 0, y);
  if (drawStatic()) fillRectA(24, y - 3, 560, 1, RGB(0x3A3F47), 200);
  y += 8;
  drawLine(lineV[1], known[1], 1, act == 1, y);
  drawMiniPad();                                   // petit pavé : le toucher l'agrandit
  drawSMetre(452, 216);                            // en bas à droite du cadre des fréquences
  if (invOn && drawDynamic()) {
    int iy = act == 0 ? 62 : 60 + 38 + 26 + 8 + 2;
    rrect(540, iy, 54, 24, 12, 0x12381F);
    textC(540, iy, 54, 24, "INV", 2, C_VERT);
  }

  // rangée 1 : Décalage, Pas (V/U : toucher la ligne A ou B)
  char b1[40];
  groupBox(8, 246, 368, 48, "Décalage");
  btn(114, 250, 44, 40, "\xE2\x88\x92", B_RELM, form.sftd == 2 && !splitOn, false, splitOn, 3);
  btn(162, 250, 44, 40, "+", B_RELP, form.sftd == 1 && !splitOn, false, splitOn, 3);
  if (splitOn) {                                       // SPLIT : case de la fréquence d'émission
    char f[16];
    fmtMhz(splitTx, f); f[9] = 0;
    sprintf(b1, "Émis. %s", f);
    insetBox(212, 250, 158, 40);
    textC(212, 250, 158, 40, b1, 2, C_AMBRE);
    addHit(212, 250, 158, 40, B_SPLITTX);
  } else {
    sprintf(b1, "%lu,%03lu MHz", (unsigned long)(form.off / 1000), (unsigned long)(form.off % 1000));
    dropBox(212, 250, 158, 40, b1, B_DD_OFF, !form.sftd);
  }
  groupBox(384, 246, 218, 48, "Pas");
  dropBox(432, 250, 164, 40, selDigit >= 0 && PLACE10[selDigit] ? "chiffre" : STEP_LBL[stepIdx], B_DD_STEP);
  // flèches sous le pavé, dans un cadre de la même largeur
  lcdFrame(610, 246, 184, 104, false);
  btn(619, 252, 80, 46, "\x02", B_DOWN, false, true, false, 6);
  btn(705, 252, 80, 46, "\x01", B_UP, false, true, false, 6);
  if (modele == M_QUANSHENG) colorBtn(619, 304, 82, 40, k5ScanAttente ? "Scan\xE2\x80\xA6" : k5ScanOn ? "Arr\xC3\xAAt" : "Scan", B_SCAN, k5ScanOn ? BT_BLEU : BT_AMBRE, k5ScanOn ? 1 : 2);
  else btn(619, 304, 82, 40, "Scan", B_SCAN, false, false, true);
  if (modele == M_QUANSHENG) colorBtn(705, 304, 80, 40, "Spectre", B_SPEC, BT_AMBRE, 1);   // analyseur de spectre (firmware K5EXT4)
  else btn(705, 304, 80, 40, "Spectre", B_SPEC, false, false, true, 1);
  // rangée 2 : INV, Split, puissance, modulation, squelch
  // INV et Split : ambre comme la fréquence, bleu quand actifs (grisés si l'autre est actif)
  if (splitOn) btn(8, 300, 76, 50, "INV", B_INV, false, false, true);
  else colorBtn(8, 300, 76, 50, "INV", B_INV, invOn ? BT_BLEU : BT_AMBRE);
  if (invOn) btn(90, 300, 76, 50, "Split", B_SPLIT, false, false, true);
  else colorBtn(90, 300, 76, 50, "Split", B_SPLIT, splitOn ? BT_BLEU : BT_AMBRE);
  groupBox(172, 300, 150, 50, "Puiss.");
  dropBox(236, 305, 80, 40, form.low ? "Low" : "High", B_DD_POW);
  groupBox(328, 300, 140, 50, "Mod.");
  dropBox(382, 305, 80, 40, form.narrow ? "NFM" : "WFM", B_DD_MOD);
  groupBox(474, 300, 128, 50, "SQL");
  sprintf(b1, "%s", sqlUI >= 0 ? String(sqlUI).c_str() : "?");
  dropBox(530, 305, 66, 40, b1, B_DD_SQL);
  // rangée 3 : cadre CTCSS
  char t[12];
  groupBox(8, 356, 784, 50, "CTCSS");
  text(110, 361 + (40 - fontCap(2)) / 2, "TX", 2, C_GRIS);
  auto toneLbl = [](uint16_t v, char *o) { char tt[12]; toneShort(v, tt); if (v == 0 || v == 0xFFFF) strcpy(o, "Aucun"); else if (tt[0] == 'D') strcpy(o, tt); else sprintf(o, "%s Hz", tt); };
  toneLbl(form.tx, b1);
  dropBox(146, 361, 150, 40, b1, B_DD_CTX);
  text(316, 361 + (40 - fontCap(2)) / 2, "RX", 2, C_GRIS);
  toneLbl(form.rx, b1);
  dropBox(352, 361, 150, 40, b1, B_DD_CRX);
  colorBtn(520, 361, 130, 40, "1750 Hz", B_1750, ton1750 ? BT_ROUGE : BT_AMBRE);   // ouverture de relais
  drawNiveauCompact(660, 362, 126);                     // niveau du haut-parleur (réglage du volume)
  // rangée 4 : alternat, pages
  drawPttButton(8, 410, 108, 38);
  static const char *PG[10] = {"APRS", "SSTV", "RTTY", "FT8", "SAT", "Mémoires", "Météo", "Infos", "Outils", "Réglage"};   // modes juste après RX/TX
  static const int PID[10] = {B_APRS, B_SSTV, B_RTTY, B_FT8, B_SAT, B_MEMS, B_METEO, B_INFO, B_OUTILS, B_REGL};
  for (int k = 0; k < 10; k++) {                       // APRS / SSTV / RTTY / FT8 / SAT en bleu quand le mode est actif
    bool actif = (k == 0 && aprsMode) || (k == 1 && sstvMode) || (k == 2 && rttyMode) || (k == 3 && ft8Mode) || (k == 4 && satActif());
    colorBtn(120 + k * 67, 410, 64, 38, PG[k], PID[k], actif ? BT_BLEU : BT_AMBRE, textWidth(PG[k], 2) > 56 ? 1 : 2);
  }
}

static const int MEM_ROWS = 8, MEM_Y0 = 84, MEM_RH = 32;      // lignes visibles de la liste
static const int SL_X = 748, SL_Y = 54, SL_W = 34, SL_H = 288;  // curseur de défilement
static int holdRow = -1;                // ligne tenue (appui long : programmation du poste)
static uint32_t holdT0 = 0;
static int touchY = 0;                  // dernière position verticale du doigt

static void memTitle(char *t) {
  if (memN > MEM_ROWS) sprintf(t, "Mémoires  %d-%d / %d", memTop + 1, min(memN, memTop + MEM_ROWS), memN);
  else sprintf(t, "Mémoires  %d", memN);
}

static void sliderAt(int y) {           // position du doigt sur le curseur -> première ligne
  int maxTop = max(0, memN - MEM_ROWS);
  if (!maxTop) { memTop = 0; return; }
  int thumb = max(40, SL_H * MEM_ROWS / max(memN, 1));
  int pos = constrain(y - SL_Y - thumb / 2, 0, SL_H - thumb);
  memTop = (pos * maxTop + (SL_H - thumb) / 2) / (SL_H - thumb);
}

static void drawMemPage() {
  memTop = constrain(memTop, 0, max(0, memN - MEM_ROWS));
  char ttl[40];
  memTitle(ttl);
  drawHeader(ttl);
  lcdFrame(6, 44, 788, 306);
  static const int CXB[] = {24, 72, 178, 306, 426, 520, 560};   // colonnes (Baofeng : noms de 7 caractères)
  static const int CXQ[] = {24, 72, 204, 324, 436, 526, 562};   // Quansheng : noms de 10 caractères
  const int *CX = modele == M_QUANSHENG ? CXQ : CXB;
  static const char *CT[] = {"Ch", "Nom", "Réception", "Mode", "CTCSS", "P", "M"};
  for (int i = 0; i < 7; i++) text(CX[i], 60, CT[i], 2, C_GRIS);
  textC(640, 56, 70, 20, "Scan", 2, C_GRIS);
  for (int r = 0; r < MEM_ROWS; r++) {
    int k = memTop + r;
    if (k >= memN) break;
    int c = memList[k];
    const Mem &m = mems[c];
    int y = MEM_Y0 + r * MEM_RH;
    bool sel = c == memSel;
    if (sel && drawDynamic()) {
      rrect(16, y, 724, 32, 8, 0x3A2A0C); rrectLine(16, y, 724, 32, 8, 1, C_AMBRE2);
      if (holdRow == c) {                       // appui long en cours : remplissage sur 1 s
        int w = constrain((int)(millis() - holdT0) * 724 / 1000, 0, 724);
        if (w > 16) rrect(16, y, w, 32, 8, 0x7A5410, 150);
      }
    }
    char col[7][16];
    sprintf(col[0], "%d", chNum(c));
    strcpy(col[1], m.nom);
    fmtMhz(m.rx, col[2]); col[2][9] = 0;
    uint32_t off;
    int mm = memMode(m, off);
    if (mm == 0) strcpy(col[3], "Simplex");
    else if (mm == 3) strcpy(col[3], "RX seul");
    else sprintf(col[3], "%s%lu.%03lu", mm == 1 ? "+" : "\xE2\x88\x92", (unsigned long)(off / 1000), (unsigned long)(off % 1000));
    toneShort(m.txtone, col[4]);
    strcpy(col[5], m.low ? "L" : "H");
    strcpy(col[6], m.narrow ? "N" : "W");
    uint16_t fg = isUhf(m.rx) ? C_VERT : C_AMBRE;       // VHF jaune-orangé, UHF vert
    text(CX[0] + 30 - textWidth(col[0], 2), y + 10, col[0], 2, sel ? C_AMBRE : C_GRIS);
    for (int i = 1; i < 7; i++) text(CX[i], y + 10, col[i], 2, fg);
    addHit(12, y, 610, MEM_RH, B_MEMROW + c);
    insetBox(661, y + 3, 28, 26, true);
    if (m.scan) textC(661, y + 3, 28, 26, "\x05", 2, C_VERT);
    addHit(624, y, 104, MEM_RH, B_MEMSCAN + c);
  }
  if (!memN) textC(14, 180, 720, 40, "Liste vide : « Lire la radio » ou import par la page web", 2, C_GRIS);
  // curseur de défilement (toutes les mémoires)
  insetBox(SL_X, SL_Y, SL_W, SL_H, true);
  if (drawDynamic() && memN > 0) {
    int thumb = memN > MEM_ROWS ? max(40, SL_H * MEM_ROWS / memN) : SL_H;
    int maxTop = max(1, memN - MEM_ROWS);
    int ty = SL_Y + (SL_H - thumb) * memTop / maxTop;
    if (memN <= MEM_ROWS) ty = SL_Y;
    int gm = gMode; gMode = 0;                         // poignée : toujours dessinée en entier
    button(SL_X + 2, ty + 2, SL_W - 4, thumb - 4, "", false, false, 2, pressedId == B_SLIDER);
    gMode = gm;
  }
  addHit(SL_X - 14, SL_Y, SL_W + 20, SL_H, B_SLIDER);
  bool s = memSel >= 0 && mems[memSel].used;
  text(18, 368, "Appui court : modifier  \xC2\xB7  appui long (1 s) : programmer le poste", 2, C_GRIS);
  btn(662, 356, 130, 42, "Effacer", B_DEL, false, false, !s);
  btn(8, 404, 190, 44, "Ajouter canal", B_TOMEM);
  btn(204, 404, 190, 44, "Lire la radio", B_RDCH, false, false, busy());
  btn(400, 404, 190, 44, "Scan : tous", B_SCANALL);
  btn(596, 404, 196, 44, "Retour", B_BACK);
}

// découpe un texte en lignes de largeur maximale maxw (pixels, taille 2)
static int wrapLines(const String &txt, int maxw, String *out, int maxLines) {
  int n = 0;
  String m = txt;
  while (m.length() && n < maxLines) {
    int cut = m.length();
    while (cut > 1 && textWidth(m.substring(0, cut).c_str(), 2) > maxw) {
      int sp = m.lastIndexOf(' ', cut - 1);
      cut = sp > 0 ? sp : cut - 1;
    }
    int nl = m.indexOf('\n');
    if (nl >= 0 && nl < cut) cut = nl;
    out[n++] = m.substring(0, cut);
    m = m.substring(cut);
    if (m.startsWith(" ") || m.startsWith("\n")) m = m.substring(1);
  }
  return n;
}

static void drawInfoPage() {
  drawHeader("Infos");
  lcdFrame(6, 44, 788, 354);
  int y = 64;
  String w = WiFi.status() == WL_CONNECTED ? "http://" + WiFi.localIP().toString() + "   ou   http://" + String(HOSTNAME) + ".local"
                                           : String("Wi-Fi non connecté");
  { char t[48]; snprintf(t, sizeof(t), "Quansheng_ESP32 " APP_TITRE "  \xC2\xB7  %s  \xC2\xB7  %s", gCall, gLoc); text(24, y, t, 2, C_GRIS); } y += 22;
  {
    char hl[64];
    if (heureConnue()) {
      time_t now = time(nullptr); struct tm lt, ut; localtime_r(&now, &lt); gmtime_r(&now, &ut);
      char a[24], b[12]; strftime(a, sizeof(a), "%d/%m/%Y %H:%M:%S", &lt); strftime(b, sizeof(b), "%H:%M", &ut);
      snprintf(hl, sizeof(hl), "Heure : %s  (UTC %s)  \xC2\xB7  %s", a, b, heureSrc == H_NTP ? "NTP" : "horloge I2C");
    } else if (WiFi.status() == WL_CONNECTED) snprintf(hl, sizeof(hl), "Heure : inconnue (Wi-Fi connecté, heure Internet NTP pas encore reçue)");
    else snprintf(hl, sizeof(hl), "Heure : inconnue (%s)", rtcPresent ? "horloge pas à l'heure, pas de Wi-Fi" : "pas d'horloge I2C, pas de Wi-Fi");
    text(24, y, hl, 2, C_GRIS); y += 22;
  }
  text(24, y, w.c_str(), 2, C_GRIS); y += 22;
  if (drawDynamic()) {                                 // diagnostic réseau et mémoire
    char d[120];
    unsigned ri = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024,
             rb = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024;
    if (WiFi.status() == WL_CONNECTED)
      snprintf(d, sizeof(d), "Passerelle %s  \xC2\xB7  signal %d dBm%s  \xC2\xB7  RAM interne %u / %u Ko",
               WiFi.gatewayIP().toString().c_str(), (int)WiFi.RSSI(), WiFi.RSSI() < -75 ? " (FAIBLE)" : "", ri, rb);
    else snprintf(d, sizeof(d), "Réseau : Wi-Fi état %d  \xC2\xB7  RAM interne %u / %u Ko", (int)WiFi.status(), ri, rb);
    text(24, y, d, 2, RGB(0x8FD18F)); y += 22;
    if (reseauTxt[0]) snprintf(d, sizeof(d), "Tâche réseau : %s depuis %lu s", reseauTxt, (unsigned long)((millis() - reseauT0) / 1000));
    else snprintf(d, sizeof(d), "Tâche réseau : %s", meteoEnCours ? "météo demandée" : agendaEnCours ? "agenda demandé" : "au repos");
    text(24, y, d, 2, RGB(0x8FD18F)); y += 22;
    if (netDiag[0]) text(24, y, netDiag, 2, strstr(netDiag, "ÉCHEC") ? C_AMBRE : RGB(0x8FD18F));
    else if (WiFi.status() == WL_CONNECTED) text(24, y, "Internet : test dans quelques secondes", 2, RGB(0x8FD18F));
    y += 22;
    bool dhcpOk = netDhcp[0] && strstr(netDhcp, ("DHCP : " + WiFi.gatewayIP().toString() + " ").c_str());
    if (netDhcp[0] && !dhcpOk) text(24, y, netDhcp, 2, C_AMBRE);   // 2e serveur DHCP : on le montre
    else {                                             // sinon : état de l'agenda Google
      char a[220];
      if (!AGENDA_ACTIF) snprintf(a, sizeof(a), "Script Google : %s", AGENDA_URL[0] ? "pr\xC3\xA9sent (notifications, copies vers Drive)" : "absent (AGENDA_URL vide dans secrets.h)");
      else if (!AGENDA_URL[0]) snprintf(a, sizeof(a), "Agenda : pas d'adresse AGENDA_URL dans secrets.h");
      else if (agDiag[0]) snprintf(a, sizeof(a), "Agenda : %s", agDiag);
      else snprintf(a, sizeof(a), "Agenda : lecture en attente (Internet et heure nécessaires)");
      while (textWidth(a, 2) > 750 && strlen(a) > 10) { a[strlen(a) - 4] = 0; strcat(a, "…"); }
      text(24, y, a, 2, agOk || (!AGENDA_ACTIF && AGENDA_URL[0]) ? RGB(0x8FD18F) : C_AMBRE);
    }
  } else y += 66;
  y += 28;
  if (!nInfo) { text(24, y, "Poste pas encore lu", 2, C_AMBRE2); y += 22; }
  for (int i = 0; i < nInfo; i++) {
    const String &l = radioInfo[i];
    text(24, y, l[0] == 1 ? l.c_str() + 1 : niceStatus(l).c_str(), 2, C_AMBRE); y += 22;
  }
  y += 4;
  if (drawDynamic()) fillRectA(24, y, 752, 1, RGB(0x3A3F47), 200); y += 10;
  // fin du journal
  if (logMutex) xSemaphoreTake(logMutex, portMAX_DELAY);
  String j = journal.length() > 2500 ? journal.substring(journal.length() - 2500) : journal;
  if (logMutex) xSemaphoreGive(logMutex);
  static String lines[40]; int n = 0;
  int start = 0;
  while (start < (int)j.length()) {
    int e = j.indexOf('\n', start);
    if (e < 0) e = j.length();
    String part[4];
    int k = wrapLines(j.substring(start, e), 748, part, 4);
    for (int i = 0; i < k; i++) lines[n++ % 40] = part[i];
    start = e + 1;
  }
  int fit = (386 - y) / 21;
  for (int i = max(0, n - fit); i < n; i++) { text(24, y, lines[i % 40].c_str(), 2, RGB(0xC9CDD3)); y += 21; }
  btn(8, 404, 384, 44, "Relire le poste", B_READ, false, false, busy());
  btn(408, 404, 384, 44, "Retour", B_BACK);
}

// panneau flottant (dialogue, pavé)
static void floatPanel(int x, int y, int w, int h) {
  fillRectA(0, 0, LCD_W, LCD_H, 0x0000, 120);           // assombrit l'arrière-plan
  softShadow(x, y, w, h, 18, 8);
  rrectGrad(x, y, w, h, 18, 0x2E333B, 0x1A1D22);
  rrectLine(x, y, w, h, 18, 1, RGB(0x6A717C), 150);
}

// réglage de l'horloge à la main (heure locale)
static bool clkOpen = false;
static bool analogOn = false;                  // horloge à aiguilles plein écran
static bool capHorloge = false;                 // copie d'écran demandée par le web : horloge fermée le temps de la copie
static void captureEcranLibre() { if (analogOn) { analogOn = false; capHorloge = true; needDraw = true; } }
static void captureFinie() { if (capHorloge) { capHorloge = false; analogOn = true; needDraw = true; } }
static bool clkPress = false;                  // appui en cours commencé sur l'heure
static int clkV[6];                              // jour, mois, année, heure, minute, seconde
static const char *CLK_LBL[6] = {"Jour", "Mois", "Année", "Heure", "Min.", "Sec."};
static int clkDays(int m, int y) { static const int d[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31}; return m == 2 && ((y % 4 == 0 && y % 100) || y % 400 == 0) ? 29 : d[m - 1]; }
static void clkOuvrir() {
  time_t now = time(nullptr); struct tm lt; localtime_r(&now, &lt);
  if (!heureConnue() || lt.tm_year < 124) { lt = tm(); lt.tm_mday = 1; lt.tm_mon = 0; lt.tm_year = 126; lt.tm_hour = 12; }
  clkV[0] = lt.tm_mday; clkV[1] = lt.tm_mon + 1; clkV[2] = lt.tm_year + 1900; clkV[3] = lt.tm_hour; clkV[4] = lt.tm_min; clkV[5] = lt.tm_sec;
  clkOpen = true;
}
static void clkPas(int i, int d) {
  static const int lo[6] = {1, 1, 2024, 0, 0, 0}, hi[6] = {31, 12, 2099, 23, 59, 59};
  int h = i == 0 ? clkDays(clkV[1], clkV[2]) : hi[i];
  clkV[i] += d;
  if (clkV[i] > h) clkV[i] = lo[i]; else if (clkV[i] < lo[i]) clkV[i] = h;
  int md = clkDays(clkV[1], clkV[2]); if (clkV[0] > md) clkV[0] = md;
}
static void clkValider() {
  struct tm lt = tm();
  lt.tm_mday = clkV[0]; lt.tm_mon = clkV[1] - 1; lt.tm_year = clkV[2] - 1900; lt.tm_hour = clkV[3]; lt.tm_min = clkV[4]; lt.tm_sec = clkV[5];
  lt.tm_isdst = -1;                              // heure d'été déterminée par le fuseau
  time_t t = mktime(&lt);
  struct timeval tv = {t, 0};
  settimeofday(&tv, nullptr);
  heureSrc = H_RTC;
  bool ok = rtcPresent && rtcEcrire(t);
  if (ok) rtcValide = true;
  clkOpen = false;
  char b[24]; strftime(b, sizeof(b), "%d/%m/%Y %H:%M:%S", &lt);
  logf("Heure réglée à la main : %s%s\n", b, ok ? " (horloge I2C mise à l'heure)" : "");
  setStatus(String(ok ? "HORLOGE MISE À L'HEURE : " : "HEURE RÉGLÉE (PAS D'HORLOGE I2C) : ") + b, ok ? C_VERT : C_AMBRE);
}
static void drawClockSet() {
  const int X = 60, Y = 70, W = 680, H = 340;
  if (drawStatic()) floatPanel(X, Y, W, H);
  textC(X, Y + 10, W, 40, "Mettre à l'heure (heure locale)", 3, C_AMBRE);
  nHits = 0;
  for (int i = 0; i < 6; i++) {
    int cx = X + 24 + i * 106;
    textC(cx, Y + 60, 96, 26, CLK_LBL[i], 2, C_GRIS);
    btn(cx, Y + 90, 96, 48, "\x01", B_CLK_UP + i, false, true, false, 4);
    char v[8]; sprintf(v, i == 2 ? "%04d" : "%02d", clkV[i]);
    insetBox(cx, Y + 146, 96, 52, true);
    textC(cx, Y + 146, 96, 52, v, 3, C_AMBRE);
    btn(cx, Y + 206, 96, 48, "\x02", B_CLK_DN + i, false, true, false, 4);
  }
  btn(X + 24, Y + 274, 300, 50, "Annuler", B_CLK_CANCEL);
  btn(X + W - 324, Y + 274, 300, 50, "Mettre à l'heure", B_CLK_OK, true);
}

static void drawDialog() {
  floatPanel(90, 96, 620, 288);
  String title = niceStatus(dlgTitle);
  textC(90, 112, 620, 34, title.c_str(), 3, dlgTitle == "ERREUR" ? C_ROUGE : C_AMBRE);
  String ls[6];
  int n = wrapLines(niceStatus(dlgMsg), 560, ls, 6);
  for (int i = 0; i < n; i++) textC(90, 164 + i * 26, 620, 20, ls[i].c_str(), 2, C_TEXTE);
  nHits = 0;                                  // seul le dialogue répond
  if (dlgConfirm) { btn(130, 312, 250, 54, "Oui", B_DLG_YES, true, false, false, 3); btn(420, 312, 250, 54, "Non", B_DLG_NO, false, false, false, 3); }
  else btn(275, 312, 250, 54, "OK", B_DLG_NO, true, false, false, 3);
}

// passerelle USB <-> poste : seul cet écran répond
static void drawPasserelle() {
  floatPanel(40, 60, 720, 400);
  textC(40, 74, 720, 36, "Passerelle USB  \xC2\xB7  poste", 3, C_AMBRE);
  nHits = 0;
  char l[96];
  const char *L[] = {
    "Sur le PC, choisir le port COM de la carte (prise USB de la carte)",
    "dans le flasheur web, l'outil Quansheng ou CHIRP.",
    "La carte recopie les octets entre le PC et le poste (prise K1).",
    "Quansheng_ESP32 ne parle plus au poste et ne montre plus son journal sur l'USB."};
  for (int i = 0; i < 4; i++) textC(40, 124 + i * 28, 720, 22, L[i], 2, i < 2 ? C_TEXTE : C_GRIS);
  snprintf(l, sizeof(l), "Vitesse de la liaison avec le poste : %lu bauds", (unsigned long)radioBaud);
  textC(40, 250, 720, 22, l, 2, C_AMBRE);
  snprintf(l, sizeof(l), "Du PC vers le poste : %lu octets      du poste vers le PC : %lu octets",
           (unsigned long)passPcRadio, (unsigned long)passRadioPc);
  textC(40, 290, 720, 22, l, 2, C_TEXTE);
  btn(250, 380, 300, 56, "Arrêter la passerelle", B_PASS_STOP, true, false, false, 3);
}

// alternat : refusé pendant un échange avec le poste ou la passerelle (même ligne que les données)
static void setPtt(bool on) {
  if (on == txOn) return;
  if (on && (busy() || passerelle)) { setStatus("ÉCHANGE EN COURS : ÉMISSION REFUSÉE", C_ROUGE); return; }
  digitalWrite(PIN_PTT, on ? HIGH : LOW);
  txOn = on;
  if (on) { txT0 = millis(); logf("Émission (PTT).\n"); }
  else { logf("Fin d'émission (%lu s).\n", (unsigned long)((millis() - txT0) / 1000)); setStatus("\x01Réception", C_VERT); }
  needDraw = true;
}

static void setPasserelle(bool on) {
  if (on == passerelle) return;
  if (on) setPtt(false);
  if (on && busy()) return;
  while (Radio.available()) Radio.read();
  while (CONSOLE.available()) CONSOLE.read();
  passPcRadio = passRadioPc = 0;
  if (on) { readTries = 3; bootRetryAt = 0; autoAt = 0; chAutoAt = 0; }
#ifdef RTC_CNTL_USB_RESET_DISABLE
  // à l'ouverture du port, CHIRP ou le flasheur basculent DTR / RTS : sur la prise USB native,
  // cela redémarre l'ESP32 (écran noir). Redémarrage par l'USB bloqué pendant la passerelle.
  if (on) SET_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG, RTC_CNTL_USB_RESET_DISABLE);
  else CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG, RTC_CNTL_USB_RESET_DISABLE);
#endif
  logf(on ? "Passerelle USB <-> poste activée (%lu bauds).\n" : "Passerelle USB <-> poste arrêtée (%lu bauds).\n", (unsigned long)radioBaud);
  passerelle = on;
  if (!on) setStatus("PASSERELLE ARRÊTÉE", C_VERT);
  needDraw = true;
}

// éditeur d'un canal

static const int ED_X = 30, ED_Y = 40, ED_W = 740, ED_H = 436;
static void drawEditorBody();
static void drawEditor() { floatPanel(ED_X, ED_Y, ED_W, ED_H); drawEditorBody(); }
// contenu de l'éditeur (le fond assombri et le panneau sont gardés en mémoire, voir drawAll)
static void drawEditorBody() {
  const int X = ED_X, Y = ED_Y, W = ED_W;
  char t[48];
  sprintf(t, mems[edCh].used ? "Canal %d" : "Nouveau canal %d (réglage du VFO)", chNum(edCh));
  textC(X, Y + 8, W, 36, t, 3, C_AMBRE);
  nHits = 0;                                    // seul l'éditeur répond
  const int LX = 50, VX = 190;
  char v[24];
  text(LX, 96 + 14, "Nom", 2, C_GRIS);
  edValue(VX, 96, 260, 44, edMem.nom[0] ? edMem.nom : "\xE2\x80\x93", B_ED_NOM);
  text(470, 96 + 14, "Toucher une case pour changer", 2, RGB(0x7A808A));
  text(LX, 150 + 14, "Réception", 2, C_GRIS);
  fmtMhz(edMem.rx, v); v[9] = 0;
  edValue(VX, 150, 260, 44, v, B_ED_RX);
  text(LX, 204 + 14, "Émission", 2, C_GRIS);
  if (edMem.txNone) strcpy(v, "\xE2\x80\x93"); else { fmtMhz(edMem.tx, v); v[9] = 0; }
  edValue(VX, 204, 160, 44, v, B_ED_TX, edMem.txNone ? C_GRIS : C_AMBRE);
  // relais : − / + appliquent l'écart à la réception ; la case de l'écart se touche pour le changer
  bool rel = !edMem.txNone && edMem.tx != edMem.rx;
  btn(356, 204, 46, 44, "\xE2\x88\x92", B_ED_SHM, rel && edMem.tx < edMem.rx, false, false, 3);
  btn(408, 204, 46, 44, "+", B_ED_SHP, rel && edMem.tx > edMem.rx, false, false, 3);
  sprintf(v, "%lu,%03lu", (unsigned long)(edOff / 1000), (unsigned long)(edOff % 1000));
  edValue(460, 204, 110, 44, v, B_ED_OFF, rel ? C_AMBRE : C_GRIS);
  btn(576, 204, 92, 44, "Simplex", B_ED_SIMPLEX, !edMem.txNone && edMem.tx == edMem.rx);
  btn(674, 204, 92, 44, "RX seul", B_ED_RXONLY, edMem.txNone, false, modele == M_QUANSHENG);   // pas de « RX seul » sur le Quansheng
  text(LX, 258 + 14, "CTCSS TX", 2, C_GRIS);
  btn(VX, 258, 44, 44, "\x03", B_ED_TXL, false, true);
  toneShort(edMem.txtone, v);
  insetBox(VX + 50, 258, 160, 44, true); textC(VX + 50, 258, 160, 44, v, 3, C_AMBRE);
  addHit(VX + 50, 258, 160, 44, B_ED_TXV);              // toucher la valeur : saisie au pavé
  btn(VX + 216, 258, 44, 44, "\x04", B_ED_TXR, false, true);
  text(470, 258 + 14, "RX", 2, C_GRIS);
  btn(500, 258, 44, 44, "\x03", B_ED_RXL, false, true);
  toneShort(edMem.rxtone, v);
  insetBox(550, 258, 150, 44, true); textC(550, 258, 150, 44, v, 3, C_AMBRE);
  addHit(550, 258, 150, 44, B_ED_RXV);
  btn(706, 258, 44, 44, "\x04", B_ED_RXR, false, true);
  text(LX, 312 + 14, "Puissance", 2, C_GRIS);
  btn(VX, 312, 127, 44, "High", B_ED_HIGH, !edMem.low);
  btn(VX + 133, 312, 127, 44, "Low", B_ED_LOW, edMem.low);
  text(470, 312 + 14, "Mod.", 2, C_GRIS);
  btn(530, 312, 107, 44, "WFM", B_ED_WFM, !edMem.narrow);
  btn(643, 312, 107, 44, "NFM", B_ED_NFM, edMem.narrow);
  text(LX, 366 + 14, "Scan", 2, C_GRIS);
  btn(VX, 366, 127, 44, edMem.scan ? "Oui" : "Non", B_ED_SCAN, edMem.scan);
  btn(330, 420, 200, 46, "Annuler", B_ED_CANCEL);
  btn(540, 420, 210, 46, "OK", B_ED_OK, true, false, false, 3);
}

// clavier du nom (7 caractères)
static const char *KB_ROWS[4] = {"1234567890", "AZERTYUIOP", "QSDFGHJKLM", "WXCVBN-/.+"};
static const char *KB_BAUDOT[4] = {"1234567890", "?!:;'\"()&#", "AZERTYUIOP", "$,-/.WXCVB"};   // RTTY : signes du code Baudot
static const char *KB_SYMS[4] = {"1234567890", "@#&!?*+=%$", "-_.,:;/'()", "\"<>[]{}~^|"};
static bool kbMin = false, kbSym = false;            // clavier Wi-Fi : minuscules, symboles
static int kbLmax() { return kbCible == 3 ? 30 : kbCible == 4 ? 32 : kbCible == 5 ? 63 : kbCible == 6 ? 120 : kbCible == 8 ? 67 : kbCible == 9 ? 9 : kbCible ? 10 : nameLen(); }
static void drawKeyboard() {
  const int X = 20, Y = 110, W = 760;
  bool wifi = kbCible == 4 || kbCible == 5 || kbCible == 8, large = kbCible >= 4, sym = wifi || kbCible == 6;   // RTTY : symboles Baudot ; message APRS : texte libre
  if (drawStatic()) floatPanel(X, Y, W, 366);
  insetBox(X + 16, Y + 12, W - 32, 52, true);
  String t = kbTxt;
  if (kbCible == 5 && t.length()) { String m; for (int i = 0; i + 1 < (int)t.length(); i++) m += '*'; t = m + t[t.length() - 1]; }   // mot de passe masqué
  t += "_";
  if (large) { while (t.length() > 4 && textWidth(t.c_str(), 2) > W - 220) t.remove(0, 1); text(X + 190, Y + 12 + 17, t.c_str(), 2, C_AMBRE); }
  else textC(X + 16, Y + 12, W - 32, 52, t.c_str(), 4, C_AMBRE);
  static const char *NOMS[10] = {"", "Indicatif", "Locator", "Commune", "Réseau Wi-Fi", "Mot de passe", "Message RTTY", "Correspondant", "Message APRS", "Destinataire"};
  static const char *MSGN[3] = {"REP", "Fin", "Divers"};
  if (kbCible) text(X + 28, Y + 12 + 17, kbCible == 6 ? MSGN[rttySel < 0 ? 2 : rttySel] : NOMS[kbCible], 2, C_GRIS);
  if (kbCible == 6 && drawDynamic())                    // repères remplacés à l'émission
    textC(X, Y - 30, W, 24, "#C correspondant   \xC2\xB7   #M mon indicatif   \xC2\xB7   #L mon locator", 1, C_TEXTE);
  nHits = 0;
  for (int r = 0; r < 4; r++)
    for (int c = 0; c < 10; c++) {
      char ch = sym && kbSym ? (kbCible == 6 ? KB_BAUDOT[r][c] : KB_SYMS[r][c]) : KB_ROWS[r][c];
      if (wifi && kbMin && !kbSym && ch >= 'A' && ch <= 'Z') ch = ch - 'A' + 'a';
      char l[2] = {ch, 0};
      btn(X + 12 + c * 74, Y + 76 + r * 58, 70, 52, l, B_KBKEY + (uint8_t)ch, false, false, false, 3);
    }
  if (sym) {                                         // Wi-Fi : majuscules / minuscules et symboles ; RTTY : symboles
    btn(X + 12, Y + 312, 86, 46, kbMin ? "ABC" : "abc", B_KB_MIN, false, false, kbSym || !wifi);
    btn(X + 106, Y + 312, 86, 46, kbSym ? "ABC" : "#&?", B_KB_SYM, kbSym);
    btn(X + 200, Y + 312, 150, 46, "Espace", B_KB_SPACE);
    btn(X + 358, Y + 312, 104, 46, "\x03", B_KB_BS, false, true, false, 3);
    btn(X + 470, Y + 312, 130, 46, "Annuler", B_KB_CANCEL);
    btn(X + 608, Y + 312, 140, 46, "OK", B_KB_OK, true, false, false, 3);
    return;
  }
  btn(X + 12, Y + 312, 214, 46, "Espace", B_KB_SPACE);
  btn(X + 234, Y + 312, 140, 46, "\x03", B_KB_BS, false, true, false, 3);
  btn(X + 382, Y + 312, 170, 46, "Annuler", B_KB_CANCEL);
  btn(X + 560, Y + 312, 188, 46, "OK", B_KB_OK, true, false, false, 3);
}

static const int MINI_X = 620, MINI_Y = 52, MINI_KW = 52, MINI_KH = 40, MINI_G = 6;   // petit pavé (cadre de droite)
static const int PAD_X = 318, PAD_Y = 40, PAD_W = 476, PAD_H = 436;                   // grand pavé
static uint32_t padT0 = 0;                    // début de l'agrandissement
static const uint32_t PAD_ANIM = 0;         // plus d'agrandissement animé : les touches pendant l'animation étaient perdues
static const char *PAD_KEYS = "789456123.0\x03";

static void drawMiniPad() {
  for (int i = 0; i < 12; i++) {                     // vraies touches ; un chiffre touché est déjà saisi
    int x = MINI_X + (i % 3) * (MINI_KW + MINI_G), y = MINI_Y + (i / 3) * (MINI_KH + MINI_G);
    char l[2] = {PAD_KEYS[i], 0};
    int id = PAD_KEYS[i] >= '0' && PAD_KEYS[i] <= '9' ? B_MINIKEY + PAD_KEYS[i] : B_PAD;
    btn(x, y, MINI_KW, MINI_KH, l, id, false, false, false, 3);
  }
}

static void drawPad() {
  uint32_t el = millis() - padT0;
  if (el < PAD_ANIM) {                               // agrandissement depuis le petit pavé
    float k = (float)el / PAD_ANIM;
    k = 1 - (1 - k) * (1 - k);                       // ralenti en fin de mouvement
    int mw = 3 * MINI_KW + 2 * MINI_G, mh = 4 * MINI_KH + 3 * MINI_G;
    int x = MINI_X + (PAD_X - MINI_X) * k, y = MINI_Y + (PAD_Y - MINI_Y) * k;
    int w = mw + (PAD_W - mw) * k, h = mh + (PAD_H - mh) * k;
    softShadow(x, y, w, h, 18, 6);
    rrectGrad(x, y, w, h, 18, 0x2E333B, 0x1A1D22);
    rrectLine(x, y, w, h, 18, 1, C_AMBRE2, 200);
    nHits = 0;
    needDraw = true;
    return;
  }
  const int X = PAD_X, Y = PAD_Y;
  if (drawStatic()) floatPanel(X, Y, PAD_W, PAD_H);
  insetBox(X + 16, Y + 16, PAD_W - 32, 60);
  bool ct = padTarget >= 5 && padTarget <= 8;           // CTCSS émission / réception (VFO 5-6, canal 7-8), en Hz
  String t = padTxt.length() ? padTxt + (ct ? " Hz" : padTarget == 9 || padTarget == 10 ? " V" : padTarget == 11 ? " m" : " MHz") : String(padTarget == 1 ? "Émission (SPLIT), en MHz" : padTarget == 2 ? "Réception du canal, en MHz"
                                         : padTarget == 3 ? "Émission du canal, en MHz" : padTarget == 4 ? "Écart relais, en MHz"
                                         : padTarget == 5 || padTarget == 7 ? "CTCSS émission (TX), en Hz"
                                         : padTarget == 6 || padTarget == 8 ? "CTCSS réception (RX), en Hz"
                                         : padTarget == 9 ? "Tension 3,3 V mesurée, en V (ex. 3.297)"
                                         : padTarget == 10 ? "Batterie mesurée, en V (0 : annule)"
                                         : padTarget == 11 ? "Altitude de l'antenne, en m" : "Réception, en MHz");
  double pv = padTxt.toDouble();
  bool padHors = padTarget <= 3 && pv >= 100.0 && !hamBand((uint32_t)llround(pv * 100000.0));
  textC(X + 16, Y + 16, PAD_W - 32, 60, t.c_str(), padTxt.length() ? 4 : 2, padTxt.length() ? hamCol(C_AMBRE, padHors) : C_GRIS);
  nHits = 0;
  for (int i = 0; i < 12; i++) {
    int r = i / 3, c = i % 3;
    char l[2] = {PAD_KEYS[i], 0};
    int id = PAD_KEYS[i] == 3 ? B_PAD_BS : B_PADKEY + PAD_KEYS[i];
    btn(X + 16 + c * 102, Y + 90 + r * 66, 94, 58, l, id, false, false, false, PAD_KEYS[i] == 3 ? 3 : 4);
  }
  btn(X + 328, Y + 90, 132, 124, "OK", B_PAD_OK, true, false, false, 4);
  btn(X + 328, Y + 222, 132, 124, "Annuler", B_PAD_CANCEL, false, false, false, 2);
  if (ct) textC(X, Y + 360, PAD_W, 60, "67.0 \xC3\xA0 254.1 Hz  \xC2\xB7  0 = aucun", 2, C_GRIS);
  else textC(X, Y + 360, PAD_W, 60, "Exemples : 145.775  ou  433.5", 2, C_GRIS);
}

// Pages mises en cache : les éléments fixes sont dessinés une fois, puis chaque image
// = copie du cache + contenu variable (rapide sur l'ESP32).
static uint16_t *pageCache[P_NB] = {};              // une image par page (fond fixe), en PSRAM
static bool pageCacheBon[P_NB] = {};                 // fond à refaire (onglet changé : autres boutons, cadres)
static void pageCacheVider(int p) { if (p >= 0 && p < P_NB) pageCacheBon[p] = false; }
// fond gardé des fenêtres par-dessus la page (grand pavé, clavier, éditeur, horloge plein écran) :
// une seule image d'écran (750 Ko de PSRAM) pour les quatre, qui ne s'affichent jamais ensemble ;
// ovQui dit à laquelle elle appartient (0 personne, 1 pavé, 2 clavier, 3 éditeur, 4 horloge)
static uint16_t *ovBuf = nullptr; static uint8_t ovQui = 0;
static bool ovPrendre(uint8_t qui) {                   // l'image pour « qui » (son contenu sera refait)
  if (!ovBuf) ovBuf = (uint16_t *)heap_caps_malloc(LCD_W * LCD_H * 2, MALLOC_CAP_SPIRAM);
  ovQui = ovBuf ? qui : 0;
  return ovBuf != nullptr;
}
static bool padCacheOk = false;
static bool kbCacheOk = false;                // clavier du nom : page, fenêtre et touches dessinées une fois

static void drawCartePage();
static void drawPage() {
  if (page == P_VFO) drawVfoPage();
  else if (page == P_MEM) drawMemPage();
  else if (page == P_INFO) drawInfoPage();
  else if (page == P_OUTILS) drawOutilsPage();
  else if (page == P_APRS) drawAprsPage();
  else if (page == P_AUDIO) drawAudioPage();
  else if (page == P_CARTE) drawCartePage();
  else if (page == P_REGL) drawReglagePage();
  else if (page == P_RTTY) drawRttyPage();
  else if (page == P_METEO) drawMeteoPage();
  else if (page == P_GRAPHE) drawGraphePage();
  else if (page == P_DEPS) drawDepsPage();
  else if (page == P_DEPLIST) drawDepListePage();
  else if (page == P_DEPCOURBE) drawCourbePage();
  else if (page == P_FICHE) drawFichePage();
  else if (page == P_SAT) drawSatPage();
  else if (page == P_PROP) drawPropPage();
  else if (page == P_SPEC) drawSpecPage();
  else if (page == P_FT8) drawFt8Page();
  else drawSstvPage();
  rfMenuDessin();                                      // panneau gain / AGC par-dessus la page (k5page.h)
  drawMsgBar();
}

// 750 Ko par page : 4 pages en cache au plus (les moins récemment vues libérées), pour laisser la PSRAM
// aux cartes (FT8, OpenStreetMap), au spectre, à la vue de l'espace…
static uint32_t pageCacheVu[P_NB] = {};
static const int PAGE_CACHE_MAX = 4;
static void pageCacheLimiter() {
  for (;;) {
    int n = 0, vieux = -1;
    for (int p = 0; p < P_NB; p++) if (pageCache[p] && p != page) { n++; if (vieux < 0 || pageCacheVu[p] < pageCacheVu[vieux]) vieux = p; }
    if (n < PAGE_CACHE_MAX || vieux < 0) return;
    heap_caps_free(pageCache[vieux]); pageCache[vieux] = nullptr; pageCacheBon[vieux] = false;
  }
}
static void drawPageCached() {
  uint16_t *&c = pageCache[page];
  pageCacheVu[page] = millis();
  if (!c) { pageCacheLimiter(); c = (uint16_t *)heap_caps_malloc(LCD_W * LCD_H * 2, MALLOC_CAP_SPIRAM); }
  if (c && !pageCacheBon[page]) { gMode = 1; clearScreen(); drawPage(); memcpy(c, canvas, LCD_W * LCD_H * 2); pageCacheBon[page] = true; }
  nHits = 0;
  if (c) { memcpy(canvas, c, LCD_W * LCD_H * 2); gMode = 2; }
  else { clearScreen(); gMode = 0; }
  drawPage();
  gMode = 0;
}

// rafraîchit seulement la barre de messages (progression, émission) à partir du cache de la page
void drawHeaderOnly() {
  if (analogOn) return;                             // horloge à aiguilles plein écran : rien à recopier
  if (!canvas || padOpen || dlgOpen || ddOpen || edOpen || kbOpen || !pageCache[page] || !pageCacheBon[page]) { needDraw = true; return; }
  for (int y = MSG_Y; y < LCD_H; y++) {             // barre de messages recopiée du cache
    int idx = mapIdx(0, y);
#if ECRAN_ROT180
    idx -= LCD_W - 1;
#endif
    memcpy(canvas + idx, pageCache[page] + idx, LCD_W * 2);
  }
  gMode = 2;
  int saveHits = nHits;
  drawMsgBar();
  nHits = saveHits;
  gMode = 0;
  lcdFlushRows(MSG_Y, LCD_H);
}

// ---------------------------------------------------------------- horloge à aiguilles (plein écran)
static void polyAA(const float *px, const float *py, int n, uint16_t c) {   // polygone convexe lissé
  float x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9, area = 0;
  for (int i = 0; i < n; i++) { x0 = fminf(x0, px[i]); x1 = fmaxf(x1, px[i]); y0 = fminf(y0, py[i]); y1 = fmaxf(y1, py[i]);
    int j = (i + 1) % n; area += px[i] * py[j] - px[j] * py[i]; }
  float sg = area > 0 ? 1 : -1;
  for (int y = (int)floorf(y0); y < (int)ceilf(y1); y++)
    for (int x = (int)floorf(x0); x < (int)ceilf(x1); x++) {
      int cnt = 0;
      for (int sy = 0; sy < 4; sy++) for (int sx = 0; sx < 4; sx++) {
        float qx = x + (sx + 0.5f) / 4, qy = y + (sy + 0.5f) / 4; bool in = true;
        for (int i = 0; i < n && in; i++) { int j = (i + 1) % n;
          if (sg * ((px[j] - px[i]) * (qy - py[i]) - (py[j] - py[i]) * (qx - px[i])) < 0) in = false; }
        if (in) cnt++;
      }
      if (cnt) blendPx(x, y, c, cnt * 255 / 16);
    }
}
// pixels de la dalle 7" non carrés : 154,9 mm / 800 en largeur, 86,7 mm / 480 en hauteur.
// Les abscisses du cadran sont resserrées de ce rapport pour qu'il soit rond à l'œil.
static const float CK_SX = (86.72f / 480) / (154.88f / 800);            // ≈ 0,933
static void discAA(float cx, float cy, float r, uint16_t c) {
  for (int y = (int)(cy - r - 1); y <= (int)(cy + r + 1); y++)
    for (int x = (int)(cx - r * CK_SX - 1); x <= (int)(cx + r * CK_SX + 1); x++) {
      float ux = (x + 0.5f - cx) / CK_SX;
      float d = sqrtf(ux * ux + (y + 0.5f - cy) * (y + 0.5f - cy));
      float a = r - d + 0.5f; if (a <= 0) continue;
      blendPx(x, y, c, a >= 1 ? 255 : (int)(a * 255));
    }
}
// ---- carte APRS : côtes et frontières (carte.h), villes, cercles de distance, stations entendues
static int carteZoom = 1;                              // 0 France, puis rayon de 200, 75, 25, 10 ou 4 km
static const int CARTE_ZMAX = 5;
static const float CARTE_RAYON[CARTE_ZMAX + 1] = {0, 200, 75, 25, 10, 4};
static const int CX0 = 10, CX1 = 790, CY0 = 48, CY1 = 394;   // zone de dessin
// vue : décalage du centre (en pixels de l'image du zoom, depuis son centre) et facteur de zoom
// continu (pincement à deux doigts, 1 = échelle de l'image)
static float carteVx = 0, carteVy = 0, carteF = 1;
static const float CXC = (CX0 + CX1) / 2.0f, CYC = (CY0 + CY1) / 2.0f;
static CProj carteBase(int z) {                       // projection du zoom z, sans décalage
  CProj p; p.cx = CXC; p.cy = CYC;
  float la, lo; bool home = locVersPos(gLoc, la, lo);
  if (z == 0 || !home) { p.lat0 = 46.3f; p.lon0 = 2.4f; p.s = 33.5f; }
  else { p.lat0 = la; p.lon0 = lo; p.s = ((CY1 - CY0) / 2.0f) / (CARTE_RAYON[z] / 111.2f); }
  p.k = cosf(p.lat0 * (float)M_PI / 180) * CK_SX;   // pixels non carrés de la dalle
  return p;
}
static CProj carteProj() {
  CProj p = carteBase(carteZoom);
  p.s *= carteF; p.cx = CXC - carteVx * carteF; p.cy = CYC - carteVy * carteF;
  return p;
}
static inline void carteXY(const CProj &p, float la, float lo, float &x, float &y) {
  x = p.cx + (lo - p.lon0) * p.k * p.s; y = p.cy - (la - p.lat0) * p.s;
}
static inline bool carteDedans(float x, float y, float m = 0) { return x >= CX0 + m && x <= CX1 - m && y >= CY0 + m && y <= CY1 - m; }
static inline void carteTache(float x, float y, uint16_t c, int a) {    // point lissé sur 4 pixels
  int ix = (int)floorf(x), iy = (int)floorf(y); float fx = x - ix, fy = y - iy;
  const float w[4] = {(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy};
  const int ox[4] = {0, 1, 0, 1}, oy[4] = {0, 0, 1, 1};
  for (int i = 0; i < 4; i++) {
    int px = ix + ox[i], py = iy + oy[i];
    if (px < CX0 || px > CX1 || py < CY0 || py > CY1) continue;
    blendPx(px, py, c, (int)(a * w[i] * 1.6f > 255 ? 255 : a * w[i] * 1.6f));
  }
}
static void carteLigne(float x0, float y0, float x1, float y1, uint16_t c, int a) {
  if ((x0 < CX0 && x1 < CX0) || (x0 > CX1 && x1 > CX1) || (y0 < CY0 && y1 < CY0) || (y0 > CY1 && y1 > CY1)) return;
  float dx = x1 - x0, dy = y1 - y0;
  int n = (int)ceilf(fmaxf(fabsf(dx), fabsf(dy))); if (n < 1) n = 1; if (n > 20000) return;
  for (int i = 0; i <= n; i++) carteTache(x0 + dx * i / n, y0 + dy * i / n, c, a);
}
// image de fond : bandes de 16 lignes décompressées à la demande (tinfl de la ROM), puis posées
// dans la zone de la carte avec le décalage et le facteur de zoom de la vue
static tinfl_decompressor *cInf = nullptr;
static uint8_t *cBande = nullptr; static int cBandeZ = -1, cBandeN = -1;
static const uint8_t *carteLigneImg(int z, int ry) {
  const CarteImg &im = CARTE_IMG[z];
  int b = ry / CARTE_BANDE;
  if (z != cBandeZ || b != cBandeN) {
    if (!cInf) cInf = (tinfl_decompressor *)heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM);
    if (!cBande) cBande = (uint8_t *)heap_caps_malloc(1600 * CARTE_BANDE, MALLOC_CAP_SPIRAM);
    if (!cInf || !cBande) return nullptr;
    tinfl_init(cInf);
    size_t inN = im.ofs[b + 1] - im.ofs[b], outN = (size_t)im.w * CARTE_BANDE;
    tinfl_decompress(cInf, im.zip + im.ofs[b], &inN, cBande, cBande, &outN, TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
    cBandeZ = z; cBandeN = b;
  }
  return cBande + (size_t)(ry % CARTE_BANDE) * im.w;
}
static void carteImage(int z) {
  const CarteImg &im = CARTE_IMG[z];
  const uint16_t MER = RGB(0x102230);
  float inv = 1.0f / carteF;
  float cxr = im.w / 2 + carteVx + 0.5f, cyr = im.h / 2 + carteVy + 0.5f;
  int32_t dx = (int32_t)(inv * 65536);                 // pas en x (virgule fixe 16.16)
  for (int y = CY0; y <= CY1; y++) {
    int ry = (int)floorf(cyr + (y - CYC) * inv);
    const uint8_t *L = (ry >= 0 && ry < im.h) ? carteLigneImg(z, ry) : nullptr;
    int32_t rx = (int32_t)((cxr + (CX0 - CXC) * inv) * 65536);
    for (int x = CX0; x <= CX1; x++, rx += dx) {
      int ix = rx >> 16;
      canvas[mapIdx(x, y)] = (L && rx >= 0 && ix < im.w) ? im.pal[L[ix] & 127] : MER;
    }
  }
}
static bool carteImageOk() { return carteZoom < CARTE_NZ && (carteZoom == 0 || !strcasecmp(gLoc, CARTE_IMG_LOC)); }
// la vue reste dans l'image (ou, sans image, dans deux largeurs d'écran autour du centre)
static void carteBorne() {
  float iw = carteImageOk() ? CARTE_IMG[carteZoom].w : 2 * (CX1 - CX0 + 1), ih = carteImageOk() ? CARTE_IMG[carteZoom].h : 2 * (CY1 - CY0 + 1);
  float mx = iw / 2 - (CX1 - CX0 + 1) / 2.0f / carteF, my = ih / 2 - (CY1 - CY0 + 1) / 2.0f / carteF;
  if (mx < 0) mx = 0; if (my < 0) my = 0;
  carteVx = constrain(carteVx, -mx, mx); carteVy = constrain(carteVy, -my, my);
}
// nouveau zoom (niveau nz, facteur nf) en gardant fixe le point de l'écran (sx, sy)
static void carteZoomVers(int nz, float nf, float sx, float sy) {
  CProj p = carteProj();
  float lo = p.lon0 + (sx - p.cx) / (p.k * p.s), la = p.lat0 - (sy - p.cy) / p.s;
  carteZoom = constrain(nz, 0, CARTE_ZMAX); carteF = nf;
  CProj q = carteBase(carteZoom);
  carteVx = (CXC - sx) / nf + (lo - q.lon0) * q.k * q.s;
  carteVy = (CYC - sy) / nf - (la - q.lat0) * q.s;
  carteBorne();
}
// fin d'un pincement : niveau d'image le plus proche de l'échelle voulue, le reste en facteur
static void carteZoomLibre(float sx, float sy) {
  float S = carteBase(carteZoom).s * carteF;
  int best = carteZoom; float bd = 1e9f;
  for (int z = 0; z <= CARTE_ZMAX; z++) { float d = fabsf(logf(S / carteBase(z).s)); if (d < bd) { bd = d; best = z; } }
  float nf = S / carteBase(best).s;
  if (fabsf(nf - 1) < 0.12f) nf = 1;                 // net : échelle exacte de l'image
  nf = constrain(nf, 0.4f, 2.5f);
  carteZoomVers(best, nf, sx, sy);
}

// ---- chemin d'une trame : station → relais (dans l'ordre) → ma station
static int aprsCherche(const char *nom) {
  for (int i = 0; aprsSta && i < aprsNb; i++) if (!strcmp(aprsSta[i].nom, nom)) return i;
  return -1;
}
static float kmEntre(float la1, float lo1, float la2, float lo2) {
  float p1 = la1 * (float)M_PI / 180, p2 = la2 * (float)M_PI / 180, dl = (lo2 - lo1) * (float)M_PI / 180;
  float a = sinf((p2 - p1) / 2), b = sinf(dl / 2);
  return 2 * 6371.0f * asinf(sqrtf(a * a + cosf(p1) * cosf(p2) * b * b));
}
static int carteChemin(int k, ChPt *pt, int max) {   // points du chemin (position inconnue : connu = false)
  int n = 0;
  const AprsSta &s = aprsSta[k];
  pt[n].la = s.lat; pt[n].lo = s.lon; pt[n].connu = s.pos; strncpy(pt[n].nom, s.nom, 11); pt[n].nom[11] = 0; n++;
  char c[48]; strncpy(c, s.chemin, sizeof(c)); c[47] = 0;
  for (char *t = strtok(c, ","); t && n < max - 1; t = strtok(nullptr, ",")) {
    ChPt &p = pt[n++]; strncpy(p.nom, t, 11); p.nom[11] = 0;
    int j = aprsCherche(t);
    p.connu = j >= 0 && aprsSta[j].pos;
    if (p.connu) { p.la = aprsSta[j].lat; p.lo = aprsSta[j].lon; }
  }
  float la, lo; bool h = locVersPos(gLoc, la, lo);
  pt[n].la = la; pt[n].lo = lo; pt[n].connu = h;
  aprsMoi(pt[n].nom, sizeof(pt[n].nom));
  return n + 1;
}
// station choisie : zoom le plus serré qui montre tout le chemin
static void aprsChoisir(const char *nom) {
  strncpy(aprsSel, nom, sizeof(aprsSel) - 1); aprsSel[sizeof(aprsSel) - 1] = 0;
  int k = aprsCherche(nom); float la, lo;
  if (k < 0 || !locVersPos(gLoc, la, lo)) return;
  ChPt pt[8]; int n = carteChemin(k, pt, 8);
  float d = 0;
  for (int i = 0; i < n; i++) if (pt[i].connu) d = fmaxf(d, kmEntre(la, lo, pt[i].la, pt[i].lo));
  carteZoom = d < 3.4f ? 5 : d < 8.5f ? 4 : d < 21 ? 3 : d < 64 ? 2 : d < 170 ? 1 : 0;
  carteVx = carteVy = 0; carteF = 1;                   // vue centrée sur ma station
}

static void capturePrendre(const char *prefixe, int yInc, int xInc, int taille);
static void drawCartePage() {
  drawHeader("APRS \xC2\xB7 France");
  lcdFrame(6, 44, 788, 354);
  if (drawDynamic()) {
    CProj p = carteProj();
    bool image = carteImageOk();
    if (image) carteImage(carteZoom);                  // côtes IGN, routes, fleuves, villes
    if (carteZoom == 0) {                              // France : les mêmes départements que la page Départements
      // départements reçus teintés de leur couleur (comme la page Départements)
      for (int d = 0; d < DEP_NB; d++) {
        if (!depCompte[d]) continue;
        const DepInfo &dp = DEPS[d];
        float y0 = 1e9f, y1 = -1e9f; static float qx[600], qy[600]; int nq = 0;
        int rb[64], nr = 0;
        for (int r = dp.anneau; r < dp.anneau + dp.nAnneaux && nr < 63; r++) {
          rb[nr++] = nq;
          for (int i = DEP_ANNEAUX[r].deb; i < DEP_ANNEAUX[r].deb + DEP_ANNEAUX[r].n && nq < 600; i++) {
            carteXY(p, 41 + DEP_PTS[i][1] * 0.002f, -5.5f + DEP_PTS[i][0] * 0.002f, qx[nq], qy[nq]);
            y0 = fminf(y0, qy[nq]); y1 = fmaxf(y1, qy[nq]); nq++;
          }
        }
        rb[nr] = nq;
        uint16_t c = depCouleur(d);
        for (int y = max((int)ceilf(y0 - 0.5f), CY0); y <= min((int)floorf(y1 - 0.5f), CY1); y++) {
          float yc = y + 0.5f, xi[96]; int n = 0;
          for (int r = 0; r < nr; r++) for (int i = rb[r]; i < rb[r + 1]; i++) {
            int b = i + 1 < rb[r + 1] ? i + 1 : rb[r];
            if ((qy[i] <= yc) != (qy[b] <= yc) && n < 96) xi[n++] = qx[i] + (yc - qy[i]) * (qx[b] - qx[i]) / (qy[b] - qy[i]);
          }
          std::sort(xi, xi + n);
          for (int i = 0; i + 1 < n; i += 2) {
            int xa = max((int)ceilf(xi[i] - 0.5f), CX0), xb = min((int)floorf(xi[i + 1] - 0.5f), CX1);
            if (xb >= xa) fillRectA(xa, y, xb - xa + 1, 1, c, 110);
          }
        }
      }
      for (int r = 0; r < (int)(sizeof(DEP_ANNEAUX) / sizeof(DEP_ANNEAUX[0])); r++) {
        int a0 = DEP_ANNEAUX[r].deb, m = DEP_ANNEAUX[r].n;
        float qx = 0, qy = 0;
        for (int i = 0; i <= m; i++) {
          int k = a0 + i % m; float x, y;
          carteXY(p, 41 + DEP_PTS[k][1] * 0.002f, -5.5f + DEP_PTS[k][0] * 0.002f, x, y);
          if (i) carteLigne(qx, qy, x, y, RGB(0xA8B0BA), 120);
          qx = x; qy = y;
        }
      }
    }
    // sinon : côtes (bleu) et frontières (gris) en traits
    for (int i = 0; !image && i < CARTE_NSEG; i++) {
      const CarteSeg &sg = CARTE_SEG[i];
      uint16_t c = sg.frontiere ? RGB(0x6A717B) : RGB(0x3FA8C8);
      float px = 0, py = 0;
      for (int j = 0; j < sg.n; j++) {
        int k = (sg.debut + j) * 2;
        float x, y; carteXY(p, CARTE_PTS[k + 1] / 2000.0f + 46, CARTE_PTS[k] / 2000.0f, x, y);
        if (j) carteLigne(px, py, x, y, c, sg.frontiere ? 150 : 230);
        px = x; py = y;
      }
    }
    float hla, hlo; bool home = locVersPos(gLoc, hla, hlo);
    // cercles de distance autour de la station
    if (home && carteZoom > 0) {
      static const int PAS[CARTE_ZMAX + 1] = {0, 50, 25, 10, 5, 2};
      float hx, hy; carteXY(p, hla, hlo, hx, hy);
      for (int r = PAS[carteZoom]; r <= CARTE_RAYON[carteZoom] * 1.6f; r += PAS[carteZoom]) {
        float rp = r / 111.2f * p.s;
        float qx = 0, qy = 0;
        for (int t = 0; t <= 90; t++) {
          float a = t * 2 * (float)M_PI / 90, x = hx + rp * CK_SX * cosf(a), y = hy - rp * sinf(a);
          if (t) carteLigne(qx, qy, x, y, RGB(0x5A616B), 90);
          qx = x; qy = y;
        }
        char l[12]; snprintf(l, sizeof(l), "%d km", r);
        if (carteDedans(hx + 4, hy - rp - 20)) text((int)hx + 4, (int)(hy - rp - 18), l, 2, RGB(0x6A717B));
      }
    }
    // villes (sans chevauchement)
    struct Bx { int x0, y0, x1, y1; } occ[200]; int nOcc = 0;
    auto libre = [&](int x0, int y0, int x1, int y1) {
      for (int i = 0; i < nOcc; i++) if (x0 < occ[i].x1 && x1 > occ[i].x0 && y0 < occ[i].y1 && y1 > occ[i].y0) return false;
      return true;
    };
    // stations d'abord (prioritaires), dessinées après les villes
    int ordre[APRS_NSTA]; int ns = 0;
    if (aprsSta) for (int i = 0; i < aprsNb; i++) if (aprsSta[i].pos) ordre[ns++] = i;
    std::sort(ordre, ordre + ns, [](int a, int b) { return aprsSta[a].ms > aprsSta[b].ms; });
    struct Pt { float x, y; int w; bool ok; } sp[APRS_NSTA];
    for (int i = 0; i < ns; i++) {
      const AprsSta &st = aprsSta[ordre[i]];
      carteXY(p, st.lat, st.lon, sp[i].x, sp[i].y);
      sp[i].ok = carteDedans(sp[i].x, sp[i].y, 4);
      sp[i].w = textWidth(st.nom, 9);                  // très petite police (indicatifs)
      { char a[16]; aprsAltTexte(st, a, sizeof(a)); if (a[0]) sp[i].w += 5 + textWidth(a, 9); }
      if (sp[i].ok && nOcc < 200) occ[nOcc++] = {(int)sp[i].x - 6, (int)sp[i].y - 7, (int)sp[i].x + 10 + sp[i].w, (int)sp[i].y + 7};
    }
    float hx = 0, hy = 0; bool hOk = false;
    if (home) { carteXY(p, hla, hlo, hx, hy); hOk = carteDedans(hx, hy, 4); }
    char moi[16]; aprsMoi(moi, sizeof(moi));
    if (hOk && nOcc < 200) occ[nOcc++] = {(int)hx - 8, (int)hy - 8, (int)hx + 12 + textWidth(moi, 9), (int)hy + 8};
    if (image) {                                       // noms des villes (placés par carte_gen.py)
      const CarteImg &im = CARTE_IMG[carteZoom];
      float ox = im.w / 2 + carteVx, oy = im.h / 2 + carteVy;
      for (int i = CARTE_NOMS_DEB[carteZoom]; i < CARTE_NOMS_DEB[carteZoom + 1]; i++) {
        const CarteNom &v = CARTE_NOMS[i];
        bool grande = v.f & 1;
        if (!grande && !carteDetail) continue;
        float x = CXC + (v.x - ox) * carteF, y = CYC + (v.y - oy) * carteF;
        if (!carteDedans(x, y, 3)) continue;
        int w = textWidth(v.nom, 1);
        int x0 = (v.f & 2) ? (int)x - 5 - w : (v.f & 12) ? (int)x - w / 2 : (int)x + 5;   // à gauche, dessous / dessus, à droite
        int y0 = (int)y - 7 + ((v.f & 4) ? 13 : (v.f & 8) ? -13 : 0);
        if (x0 < CX0 + 2) x0 = CX0 + 2;
        if (x0 + w > CX1 - 2) x0 = CX1 - 2 - w;
        if (nOcc >= 200 || !libre(x0 - 3, y0 - 2, x0 + w + 3, y0 + 16)) continue;
        occ[nOcc++] = {x0 - 3, y0 - 2, x0 + w + 3, y0 + 16};
        discAA(x, y, grande ? 2.5f : 2, grande ? RGB(0xE6E8EB) : RGB(0xAEB4BC));
        fillRectA(x0 - 2, y0 - 2, w + 4, 18, RGB(0x0C1012), 110);
        text(x0, y0, v.nom, 1, grande ? RGB(0xE6E8EB) : RGB(0xAEB4BC));
      }
    }
    for (int i = 0; !image && i < CARTE_NVILLES; i++) {
      const CarteVille &v = CARTE_VILLES[i];
      if ((carteZoom == 0 || !carteDetail) && v.rang > 1) continue;
      float x, y; carteXY(p, v.lat, v.lon, x, y);
      if (!carteDedans(x, y, 3)) continue;
      int w = textWidth(v.nom, 2);
      int x0 = (int)x + 5, y0 = (int)y - 8;
      if (x0 + w > CX1) x0 = (int)x - 5 - w;
      if (!libre(x0 - 8, y0 - 2, x0 + w + 2, y0 + 16) || nOcc >= 80) continue;
      occ[nOcc++] = {x0 - 8, y0 - 2, x0 + w + 2, y0 + 16};
      discAA(x, y, 2, RGB(0x8A919B));
      text(x0, y0, v.nom, 2, RGB(0x7A818B));
    }
    // trajets des stations qui se déplacent : ligne rouge (2 px), point à chaque position
    if (aprsTrk && affTrajets()) for (int i = 0; i < TRK_N; i++) {
      const AprsTrk &t = aprsTrk[i];
      if (t.n < 2) continue;
      float px = 0, py = 0;
      for (int j = 0; j < t.n; j++) {
        float x, y; carteXY(p, t.la[j], t.lo[j], x, y);
        if (j) { carteLigne(px, py, x, y, RGB(0xFF3B30), 255); carteLigne(px, py + 1, x, y + 1, RGB(0xFF3B30), 170); }
        if (carteDedans(x, y, 2)) discAA(x, y, 1.6f, RGB(0xFF6A5E));
        px = x; py = y;
      }
    }
    // ma station : losange ambre
    if (hOk) {
      triAA(hx - 7 * CK_SX, hy, hx, hy - 7, hx + 7 * CK_SX, hy, C_AMBRE);
      triAA(hx - 7 * CK_SX, hy, hx, hy + 7, hx + 7 * CK_SX, hy, C_AMBRE);
      fillRectA((int)hx + 7, (int)hy - 7, textWidth(moi, 9) + 6, 14, RGB(0x0C1012), 170);
      text((int)hx + 10, (int)hy - 4, moi, 9, C_AMBRE);
    }
    // stations comptées dans la page Départements mais plus dans la liste : petits points gris
    for (int j = 0; depVuX && affGris() && j < depNVus; j++) {
      if (depVuX[j] == INT16_MIN) continue;
      bool enListe = false;
      for (int i = 0; i < ns && !enListe; i++) enListe = !strncmp(aprsSta[ordre[i]].nom, depVuNom[j], 9);
      if (enListe) continue;
      float x, y; carteXY(p, 41 + depVuY[j] * 0.002f, -5.5f + depVuX[j] * 0.002f, x, y);
      if (!carteDedans(x, y, 4)) continue;
      discAA(x, y, 3.2f, RGB(0x101418)); discAA(x, y, 2.2f, RGB(0xB8BEC6));
    }
    // stations reçues d'Internet (APRS-IS, igsta.h) : rond bleu, iGate en losange violet ; nom si la place est libre
    for (int i = 0; igSta && i < igStaNb; i++) {
      IgSta s = igSta[i];
      if (!igStaVisible(s)) continue;
      float x, y; carteXY(p, s.la, s.lo, x, y);
      if (!carteDedans(x, y, 4)) continue;
      igPoint(x, y, s.igate);
      int w = textWidth(s.nom, 9), lx = (int)x + 7;
      if (carteZoom > 0 && affNoms() && nOcc < 200 && lx + w < CX1 && libre(lx - 2, (int)y - 7, lx + w + 2, (int)y + 7)) {
        occ[nOcc++] = {lx - 2, (int)y - 7, lx + w + 2, (int)y + 7};
        text(lx, (int)y - 4, s.nom, 9, s.igate ? IG_COUL_IG : IG_COUL);
      }
    }
    // stations : vert < 30 min, ambre < 2 h, gris au-delà
    for (int i = ns - 1; i >= 0; i--) {
      if (!sp[i].ok) continue;
      const AprsSta &st = aprsSta[ordre[i]];
      if (!affRadio(st.ms)) continue;                  // case décochée (Affichage)
      uint32_t age = (millis() - st.ms) / 60000;
      uint16_t c = age < 30 ? C_VERT : age < 120 ? C_AMBRE : C_GRIS;
      discAA(sp[i].x, sp[i].y, 5.5f, RGB(0x101418));
      discAA(sp[i].x, sp[i].y, 4.5f, c);
      if (!affNoms()) continue;
      int lx = (int)sp[i].x + 8; if (lx + sp[i].w > CX1) lx = (int)sp[i].x - 8 - sp[i].w;
      fillRectA(lx - 3, (int)sp[i].y - 7, sp[i].w + 6, 14, RGB(0x0C1012), 170);   // fond pour rester lisible
      int wn = text(lx, (int)sp[i].y - 4, st.nom, 9, C_TEXTE);
      { char a[16]; aprsAltTexte(st, a, sizeof(a)); if (a[0]) text(lx + wn + 5, (int)sp[i].y - 4, a, 9, RGB(0x9AD0E0)); }
    }
    // chemin de la station choisie (une seule station), ou ligne entre deux stations
    int ks = aprsSel[0] ? aprsCherche(aprsSel) : -1, ks2 = aprsSel2[0] ? aprsCherche(aprsSel2) : -1;
    auto anneau = [&](float x, float y, const char *num) {
      if (!carteDedans(x, y, 4)) return;
      for (int t = 0; t < 64; t++) { float a = t * 2 * (float)M_PI / 64;
        carteTache(x + 10 * CK_SX * cosf(a), y + 10 * sinf(a), RGB(0x7FE3FF), 255);
        carteTache(x + 11 * CK_SX * cosf(a), y + 11 * sinf(a), RGB(0x7FE3FF), 255); }
      discAA(x - 13, y - 13, 7, RGB(0x7FE3FF)); textC((int)x - 20, (int)y - 20, 14, 14, num, 1, RGB(0x0C1012));
    };
    if (ks >= 0 && ks2 >= 0) {
      const AprsSta &a = aprsSta[ks], &b = aprsSta[ks2];
      float xa, ya, xb, yb; carteXY(p, a.lat, a.lon, xa, ya); carteXY(p, b.lat, b.lon, xb, yb);
      if (a.pos && b.pos) for (int o = -1; o <= 1; o++) { carteLigne(xa + o * 0.7f, ya, xb + o * 0.7f, yb, RGB(0x7FE3FF), 200); carteLigne(xa, ya + o * 0.7f, xb, yb + o * 0.7f, RGB(0x7FE3FF), 120); }
      if (a.pos) anneau(xa, ya, "1");
      if (b.pos) anneau(xb, yb, "2");
      char l1[120], l2[120];
      if (a.pos && b.pos) {
        float km = kmEntre(a.lat, a.lon, b.lat, b.lon);
        float p1 = a.lat * (float)M_PI / 180, p2 = b.lat * (float)M_PI / 180, dl = (b.lon - a.lon) * (float)M_PI / 180;
        float cap = atan2f(sinf(dl) * cosf(p2), cosf(p1) * sinf(p2) - sinf(p1) * cosf(p2) * cosf(dl)) * 180 / (float)M_PI; if (cap < 0) cap += 360;
        snprintf(l1, sizeof(l1), "1 : %s  > 2 : %s  \xC2\xB7  %.1f km  \xC2\xB7  %.0f\xC2\xB0 %s", a.nom, b.nom, km, cap, aprsCardinal(cap));
        for (char *c = l1; *c; c++) if (*c == '.') *c = ',';
      } else snprintf(l1, sizeof(l1), "1 : %s  \xC2\xB7  2 : %s  \xC2\xB7  position inconnue", a.nom, b.nom);
      if (strstr(a.chemin, b.nom)) snprintf(l2, sizeof(l2), "%s a relayé la dernière trame de %s", b.nom, a.nom);
      else if (strstr(b.chemin, a.nom)) snprintf(l2, sizeof(l2), "%s a relayé la dernière trame de %s", a.nom, b.nom);
      else {
        long ma, mb; bool oa = aprsAltVal(a, ma), ob = aprsAltVal(b, mb);
        if (oa && ob) snprintf(l2, sizeof(l2), "Altitudes : 1 : %ld m  \xC2\xB7  2 : %ld m  \xC2\xB7  écart %ld m", ma, mb, labs(ma - mb));
        else if (oa || ob) snprintf(l2, sizeof(l2), "Altitude : %s %ld m (l'autre : pas encore connue)", oa ? "1 :" : "2 :", oa ? ma : mb);
        else snprintf(l2, sizeof(l2), "Altitudes pas encore connues  \xC2\xB7  toucher ailleurs : effacer");
      }
      int w = max(textWidth(l1, 1), textWidth(l2, 1)) + 16;
      fillRectA(14, 52, w, 44, RGB(0x0C1012), 200);
      text(22, 58, l1, 1, C_TEXTE); text(22, 77, l2, 1, RGB(0x7FE3FF));
    } else if (ks >= 0) {
      ChPt pt[8]; int n = carteChemin(ks, pt, 8);
      float px = 0, py = 0; bool prec = false;
      for (int i = 0; i < n; i++) {
        if (!pt[i].connu) continue;
        float x, y; carteXY(p, pt[i].la, pt[i].lo, x, y);
        if (prec) for (int o = -1; o <= 1; o++) { carteLigne(px + o * 0.7f, py, x + o * 0.7f, y, RGB(0x7FE3FF), 200); carteLigne(px, py + o * 0.7f, x, y + o * 0.7f, RGB(0x7FE3FF), 120); }
        if (i > 0 && i < n - 1 && carteDedans(x, y, 4)) {          // relais : carré cyan et nom
          fillRectA((int)x - 5, (int)y - 5, 11, 11, RGB(0x101418), 255); fillRectA((int)x - 4, (int)y - 4, 9, 9, RGB(0x7FE3FF), 255);
          int w = textWidth(pt[i].nom, 1);
          fillRectA((int)x + 7, (int)y - 9, w + 6, 18, RGB(0x0C1012), 170); text((int)x + 10, (int)y - 6, pt[i].nom, 1, RGB(0x7FE3FF));
        }
        px = x; py = y; prec = true;
      }
      if (pt[0].connu) { float x, y; carteXY(p, pt[0].la, pt[0].lo, x, y); anneau(x, y, "1"); }
      // encadré : station, distance, chemin
      const AprsSta &st = aprsSta[ks];
      char l1[140], l2[120]; float km, cap;
      uint32_t mn = (millis() - st.ms) / 60000;
      char al[48] = "";
      if (st.alt || st.sol) snprintf(al, sizeof(al), "  \xC2\xB7  altitude %ld m", (long)(st.alt ? st.altM : st.solM));
      if (al[0] && aprsSolMoiOk) snprintf(al + strlen(al), sizeof(al) - strlen(al), ", vous %d m", aprsSolMoi);
      char dp[16] = ""; if (st.depEtat == 1) snprintf(dp, sizeof(dp), "  \xC2\xB7  d\xC3\xA9p. %s", st.dep);
      if (aprsDistCap(st, km, cap)) snprintf(l1, sizeof(l1), "%s%s  \xC2\xB7  %.1f km  \xC2\xB7  %.0f\xC2\xB0 %s%s  \xC2\xB7  il y a %lu min", st.nom, dp, km, cap, aprsCardinal(cap), al, (unsigned long)mn);
      else snprintf(l1, sizeof(l1), "%s%s  \xC2\xB7  position inconnue%s  \xC2\xB7  il y a %lu min", st.nom, dp, al, (unsigned long)mn);
      for (char *c = l1 + 1; *c; c++) if (*c == '.' && isdigit((uint8_t)c[-1]) && isdigit((uint8_t)c[1])) *c = ',';   // virgule décimale
      int k2 = snprintf(l2, sizeof(l2), "Chemin : ");
      for (int i = 0; i < n && k2 < (int)sizeof(l2) - 20; i++)
        k2 += snprintf(l2 + k2, sizeof(l2) - k2, "%s%s%s", i ? " > " : "", pt[i].nom, (!pt[i].connu && i > 0 && i < n - 1) ? " (?)" : "");
      if (n == 2) strncat(l2, "  (direct)", sizeof(l2) - strlen(l2) - 1);
      int w = max(textWidth(l1, 1), textWidth(l2, 1)) + 16;
      fillRectA(14, 52, w, 44, RGB(0x0C1012), 200);
      text(22, 58, l1, 1, C_TEXTE); text(22, 77, l2, 1, RGB(0x7FE3FF));
    }
    // légende
    char l[160];
    int hors = 0; for (int i = 0; i < ns; i++) if (!sp[i].ok) hors++;
    String fq = fmtFreq(aprsFreq);                      // fréquence APRS en tête de la légende
    for (int essai = 0; essai < 2; essai++) {
      bool court = essai == 1;
      if (carteZoom == 0) snprintf(l, sizeof(l), "%s  \xC2\xB7  France  \xC2\xB7  %d station(s) placée(s)", fq.c_str(), ns);
      else if (!image) snprintf(l, sizeof(l), "%s  \xC2\xB7  Rayon %.0f km  \xC2\xB7  carte simplifiée%s", fq.c_str(), CARTE_RAYON[carteZoom], court ? "" : " (images d'un autre locator)");
      else snprintf(l, sizeof(l), "%s  \xC2\xB7  Rayon %.0f km autour de %.6s  \xC2\xB7  %d station(s)%s", fq.c_str(), CARTE_RAYON[carteZoom], gLoc, ns - hors, hors && !court ? ", d'autres hors champ" : "");
      if (textWidth(l, 1) <= 760) break;
    }
    fillRectA(12, 374, textWidth(l, 1) + 10, 18, RGB(0x0C1012), 170);   // petite police
    text(16, 377, l, 1, C_GRIS);
    if (depCapEtat == 1 && depCapCible == P_CARTE) capturePrendre("Carte_APRS", 52, 14, 1);   // copie demandée par la page web /carte
  }
  addHit(CX0, CY0, CX1 - CX0, CY1 - CY0, B_CARTE_ZONE);   // toucher une station : son chemin
  if (affPanneau) affPanneauDessin(CX1 - 300, CY0 + 4, 296, 300);   // légende et cases (sur le bord droit)
  btn(8, 404, 120, 44, "Zoom \xE2\x88\x92", B_CARTE_MOINS, false, false, carteZoom == 0);
  btn(132, 404, 120, 44, "Zoom +", B_CARTE_PLUS, false, false, carteZoom == CARTE_ZMAX);
  btn(256, 404, 120, 44, "Détail", B_CARTE_DET, carteDetail);   // grandes villes / toutes les communes
  btn(380, 404, 120, 44, "Liste", B_CARTE_LISTE);
  btn(504, 404, 124, 44, "Affichage", B_AFF_OUVRIR, affPanneau, false, false, 1);   // légende et cases à cocher
  btn(632, 404, 160, 44, "Retour", B_BACK);
}

// ---- page Départements : carte de France des départements, chaque département où une station a
// été entendue est rempli d'une couleur à lui ; à droite, la liste (nombre de stations)
static uint16_t depCouleur(int i) { return RGB(DEPS[i].coul); }   // choisie pour trancher sur les voisins (depgen.py)
// vue : zoom 0 (France entière) à 4, centre (latitude, longitude) ; zone de la carte à gauche
static float depZF = 1; static float depCLa = 45.55f, depCLo = 0.5f; static uint32_t depVue = 1;
static const float DEP_ZF[5] = {1, 1.7f, 2.9f, 4.9f, 8.3f};
static const int DMX0 = 10, DMX1 = 430, DMY0 = 48, DMY1 = 394;   // zone de la carte des départements
static inline float depEchelle() { return 30.6f * depZF; }   // zoom 0 : France et nord de l'Espagne
static inline float depK() { return cosf(46.2f * (float)M_PI / 180) * CK_SX; }
static void depXY(float la, float lo, float &x, float &y) {
  x = (DMX0 + DMX1) / 2.0f + (lo - depCLo) * depK() * depEchelle(); y = (DMY0 + DMY1) / 2.0f - (la - depCLa) * depEchelle();
}
static void depVersPos(float x, float y, float &la, float &lo) {
  lo = depCLo + (x - (DMX0 + DMX1) / 2.0f) / (depK() * depEchelle()); la = depCLa - (y - (DMY0 + DMY1) / 2.0f) / depEchelle();
}
static void depBorne() {                               // centre gardé sur la France
  depZF = constrain(depZF, 1.0f, DEP_ZF[4]);
  if (depZF < 1.01f) { depZF = 1; depCLa = 45.55f; depCLo = 0.5f; }
  depCLa = constrain(depCLa, 36.0f, 51.1f); depCLo = constrain(depCLo, -9.3f, 9.6f); depVue++;
}
static void depLigne(float x0, float y0, float x1, float y1, uint16_t c, int a) {   // trait lissé, limité à la carte
  if ((x0 < DMX0 && x1 < DMX0) || (x0 > DMX1 && x1 > DMX1) || (y0 < DMY0 && y1 < DMY0) || (y0 > DMY1 && y1 > DMY1)) return;
  float dx = x1 - x0, dy = y1 - y0;
  int n = (int)ceilf(fmaxf(fabsf(dx), fabsf(dy))); if (n < 1) n = 1; if (n > 4000) return;
  for (int i = 0; i <= n; i++) {
    float x = x0 + dx * i / n, y = y0 + dy * i / n;
    int ix = (int)floorf(x), iy = (int)floorf(y); float fx = x - ix, fy = y - iy;
    const float w[4] = {(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy};
    for (int k = 0; k < 4; k++) {
      int qx = ix + (k & 1), qy = iy + (k >> 1);
      if (qx < DMX0 || qx > DMX1 || qy < DMY0 || qy > DMY1) continue;
      blendPx(qx, qy, c, (int)fminf(255, a * w[k] * 1.6f));
    }
  }
}
// copie d'écran à envoyer : demandée par « Envoyer », prise à la fin du dessin suivant (avec l'incrustation)
static uint16_t *depCap = nullptr;                     // zone du cadre, RGB565
static const int DCAP_X = 6, DCAP_Y = 44, DCAP_W = 788, DCAP_H = 354;
static uint8_t *depPng = nullptr; static size_t depPngLen = 0;   // dernière copie (PNG), aussi sur /deps.png
static char depCapNom[48] = "";
static bool depCapDrive = true;                       // false : copie pour la page web seulement (pas d'envoi Drive)
static uint32_t depPngVer = 0;                         // numéro de la dernière copie (page web)
// fonds au choix (touche Fond, ou page web /deps) : fond, département non reçu, limites, textes
struct DepFond { const char *nom; uint32_t fond, nonRecu, bord, texte, gris, pale, ambre; bool vitre; };
static const DepFond DEP_FONDS[4] = {
  {"Nuit",     0x12161B, 0x2A2F36, 0x0C1012, 0xE6E8EB, 0x8A919B, 0xB8BEC6, 0xFFC85A, true},
  {"Mer",      0x2E6F9E, 0xEDE6D6, 0x6B6B6B, 0xFFFFFF, 0xD8E6F0, 0xEAF2F8, 0xFFD27A, false},
  {"Blanc",    0xFFFFFF, 0xE3E6EA, 0x7A818B, 0x1A1E23, 0x555B63, 0x3A4048, 0xB06A00, false},
  {"Gris",     0x5A616B, 0x8A919B, 0x2A2F36, 0xFFFFFF, 0xDDE1E5, 0xEEF0F2, 0xFFD27A, false},
};
static int depLegende[30];                             // département de chaque ligne de la liste de droite
static int depListeHaut = 0;                           // première ligne affichée (page Indicatifs par département)
static int depListeDe = -1;                            // département demandé (aller à sa ligne)
// ---- envoi automatique vers Google Drive : images APRS consultables hors de la maison (page du script ?vue=1)
static int driveMin = 0;                               // 0 : arrêté ; sinon toutes les N minutes
static uint8_t driveQuoi = 3;                          // 1 Départements, 2 Indicatifs (5 pages au plus), 4 Stations (France)
static bool depCapRempl = false;                       // copie de l'envoi automatique : nom fixe, remplace l'ancienne
static char depCapNomFixe[40] = "";                    // APRS_Departements.png, APRS_Indicatifs_2.png, APRS_Stations.png
static int depCapIPages = 0;                           // avec la page 1 des indicatifs : nombre de pages (le script efface les autres)
static uint32_t driveDernier = 0; static bool driveForce = false;
static int driveEtape = -1, driveN = 0, driveOk = 0; static bool driveLance = false;
static struct { int8_t cible, page; } driveL[8];
static char driveRes[120] = "";                        // résultat du dernier envoi (page /mobile)
static int driveZ; static float driveF, driveVx, driveVy; static int driveHaut;   // vue de l'écran, remise après l'envoi
static void driveCharge() { driveMin = prefs.getInt("drMin", 0); driveQuoi = prefs.getUChar("drQ", 3); }
// page « Indicatifs par département » : pour chaque département ou province reçu (même ordre que la
// liste de la page Départements), son numéro, son nom, puis les indicatifs entendus ; 3 colonnes.
// Les deux dernières places de la 3e colonne sont gardées : numéro de page, et incrustation des copies.
static const int DL_COLW = 252, DL_X0 = 18, DL_Y0 = 54, DL_PAS = 17, DL_NR = (392 - DL_Y0) / DL_PAS, DL_PARPAGE = DL_NR * 3 - 2;
struct DlLig { int16_t d; char t[48]; };
static DlLig *dlL = nullptr; static int dlN = 0;
static bool dlBasDeColonne(int idx) {                  // dernière place utile d'une colonne
  int r = idx % DL_PARPAGE, c = r / DL_NR, row = r % DL_NR;
  return (c < 2 && row == DL_NR - 1) || (c == 2 && row == DL_NR - 3);
}
static void depListeConstruire() {                     // refaite quand une station est comptée, ou le tri changé
  static uint32_t fait = 0xFFFFFFFF; static int triFait = -1;
  const int MAXL = 900, COLW = DL_COLW;
  if (!dlL) dlL = (DlLig *)ps_malloc(MAXL * sizeof(DlLig));
  if (!dlL || (fait == depListeVer && triFait == depTri)) return;
  fait = depListeVer; triFait = depTri; dlN = 0;
  DlLig *L = dlL; int &nL = dlN;
  int ord[DEP_NB], n = 0;
  for (int d = 0; d < DEP_NB; d++) if (depCompte[d]) ord[n++] = d;
  if (depTri) std::sort(ord, ord + n);
  else std::sort(ord, ord + n, [](int a, int b) { return depCompte[a] != depCompte[b] ? depCompte[a] > depCompte[b] : a < b; });
  for (int k = 0; k < n && nL < MAXL - 2; k++) {
    int d = ord[k];
    if (dlBasDeColonne(nL)) { L[nL].d = -2; L[nL].t[0] = 0; nL++; }   // pas de titre seul en bas de colonne
    L[nL].d = d; snprintf(L[nL].t, sizeof(L[nL].t), "%s %s (%u)", DEPS[d].code, DEPS[d].nom, depCompte[d]); nL++;
    char ligne[48] = ""; int nNoms = 0;
    for (int j = 0; depVuD && j < depNVus && nL < MAXL - 1; j++) {
      if (depVuD[j] != d || !depVuNom[j][0]) continue;
      nNoms++;
      char essai[48]; snprintf(essai, sizeof(essai), "%s%s%s", ligne, ligne[0] ? ", " : "", depVuNom[j]);
      if (textWidth(essai, 9) > COLW - 24) { L[nL].d = -1; strcpy(L[nL].t, ligne); nL++; strcpy(ligne, depVuNom[j]); }
      else strcpy(ligne, essai);
    }
    if (depCompte[d] > nNoms && nL < MAXL - 1) {       // comptées avant la v8.95 : indicatif non gardé
      char essai[48]; snprintf(essai, sizeof(essai), "%s%s+ %u sans indicatif", ligne, ligne[0] ? ", " : "", depCompte[d] - nNoms);
      if (textWidth(essai, 9) > COLW - 24 && ligne[0]) { L[nL].d = -1; strcpy(L[nL].t, ligne); nL++; snprintf(ligne, sizeof(ligne), "+ %u sans indicatif", depCompte[d] - nNoms); }
      else strcpy(ligne, essai);
    }
    if (ligne[0] && nL < MAXL) { L[nL].d = -1; strcpy(L[nL].t, ligne); nL++; }
  }
}
static int depListePages() { depListeConstruire(); return dlN ? (dlN - 1) / DL_PARPAGE + 1 : 1; }
static void capturePrendre(const char *prefixe, int yInc, int xInc, int taille);
static void drawDepListePage() {
  drawHeader("APRS \xC2\xB7 Indicatifs");
  lcdFrame(6, 44, 788, 354);
  const int COLW = DL_COLW, X0 = DL_X0, Y0 = DL_Y0, PAS = DL_PAS, NR = DL_NR, PARPAGE = DL_PARPAGE;
  depListeConstruire();
  DlLig *L = dlL; int nL = dlN;
  if (depListeDe >= 0 && L) {                          // ouvrir sur la page qui contient ce département
    for (int i = 0; i < nL; i++) if (L[i].d == depListeDe) { depListeHaut = i / PARPAGE * PARPAGE; break; }
    depListeDe = -1;
  }
  if (depListeHaut >= nL) depListeHaut = max(0, (nL - 1) / PARPAGE * PARPAGE);
  if (drawDynamic()) {
    if (!L || !nL) text(X0, Y0 + 4, "Aucun d\xC3\xA9partement re\xC3\xA7u pour l'instant.", 2, C_GRIS);
    for (int i = 0; L && i < PARPAGE && depListeHaut + i < nL; i++) {
      const DlLig &g = L[depListeHaut + i];
      int x = X0 + (i / NR) * (COLW + 6), y = Y0 + (i % NR) * PAS;
      if (g.d >= 0) {
        fillRect(x, y + 1, 11, 11, depCouleur(g.d));
        char t[48]; strcpy(t, g.t);
        while (strlen(t) > 1 && textWidth(t, 1) > COLW - 18) { int k = strlen(t) - 1; while (k > 0 && (t[k] & 0xC0) == 0x80) k--; t[k] = 0; }
        text(x + 16, y, t, 1, C_AMBRE);
      } else if (g.d == -1) {
        const char *q = aprsDernier[0] ? strstr(g.t, aprsDernier) : nullptr;   // dernière station reçue : surlignée
        if (q && (q == g.t || q[-1] == ' ') && (q[strlen(aprsDernier)] == 0 || q[strlen(aprsDernier)] == ',')) {
          char av[48]; int k = q - g.t; memcpy(av, g.t, k); av[k] = 0;
          int x1 = x + 16 + textWidth(av, 9), w1 = textWidth(aprsDernier, 9);
          fillRectA(x1 - 2, y, w1 + 4, 15, RGB(0x1F4A33), 240);
        }
        text(x + 16, y + 2, g.t, 9, C_TEXTE);
      }
    }
    for (int c = 1; c < 3; c++) fillRect(X0 + c * (COLW + 6) - 5, 50, 1, 342, RGB(0x3A3F47));
    int np = nL ? (nL - 1) / PARPAGE + 1 : 1, pc = depListeHaut / PARPAGE + 1;
    if (np > 1) {
      char p[24]; snprintf(p, sizeof(p), "page %d / %d", pc, np);
      text(784 - textWidth(p, 9), Y0 + (NR - 1) * PAS + 4, p, 9, C_GRIS);
    }
    if (depCapEtat == 1 && depCapCible == P_DEPLIST) {  // copie demandée par la page web /carte
      char pre[24]; snprintf(pre, sizeof(pre), np > 1 ? "Indicatifs_p%d" : "Indicatifs", pc);
      capturePrendre(pre, Y0 + (NR - 2) * PAS + 1, -1, 9);   // en bas à droite (places gardées), petite police
    }
  }
  btn(8, 404, 190, 44, "\x01", B_DL_HAUT, false, false, depListeHaut == 0, 3);
  btn(204, 404, 190, 44, "\x02", B_DL_BAS, false, false, depListeHaut + PARPAGE >= nL, 3);
  btn(400, 404, 190, 44, "D\xC3\xA9partements", B_DL_DEPS);
  btn(596, 404, 192, 44, "Retour", B_BACK);
}
// ---- courbe « indicatifs reçus en fonction du temps » (page Départements › Courbe)
// Deux séries : barres = nombre d'indicatifs différents entendus chaque heure (7 jours gardés) ;
// trait = cumul des indicatifs différents entendus depuis le début (ou depuis « Effacer »).
static const int AH_N = 168;                           // 7 jours d'heures
static uint8_t ahBins[AH_N];                           // [AH_N-1] = heure de ahHeure
static uint32_t ahHeure = 0;                           // heure (temps Unix / 3600) de la dernière case
static uint32_t ahSet[256]; static int ahNSet = 0;     // indicatifs déjà comptés dans l'heure en cours
static const int IT_MAX = 1200;
static uint32_t *itH = nullptr, *itT = nullptr; static int itN = 0;   // indicatif (empreinte) et 1re réception
static bool ahSale = false, itSale = false;
static int courbeMin = 1440;                           // période montrée, en minutes : 10, 20, 40, 1440 (24 h), 10080 (7 jours)
static const int AM_N = 60;                            // dernière heure, minute par minute (non gardée)
static uint8_t amBins[AM_N]; static uint32_t amMinute = 0;
static uint32_t amSet[128]; static int amNSet = 0;
static void amDecale(uint32_t m) {
  if (!amMinute) { amMinute = m; return; }
  if (m <= amMinute) return;
  uint32_t k = m - amMinute;
  if (k >= (uint32_t)AM_N) memset(amBins, 0, sizeof(amBins));
  else { memmove(amBins, amBins + k, AM_N - k); memset(amBins + AM_N - k, 0, k); }
  amMinute = m; amNSet = 0;
}
static uint32_t empreinte(const char *nom) { uint32_t h = 2166136261u; for (const char *q = nom; *q; q++) h = (h ^ (uint8_t)*q) * 16777619u; return h ? h : 1; }
static void ahDecale(uint32_t h) {                     // fait avancer les cases jusqu'à l'heure h
  if (!ahHeure) { ahHeure = h; return; }
  if (h <= ahHeure) return;
  uint32_t k = h - ahHeure;
  if (k >= (uint32_t)AH_N) memset(ahBins, 0, sizeof(ahBins));
  else { memmove(ahBins, ahBins + k, AH_N - k); memset(ahBins + AH_N - k, 0, k); }
  ahHeure = h; ahNSet = 0; ahSale = true;
}
static bool itInit() {
  if (itH) return true;
  itH = (uint32_t *)ps_malloc(IT_MAX * 4); itT = (uint32_t *)ps_malloc(IT_MAX * 4);
  if (!itH || !itT) { free(itH); free(itT); itH = itT = nullptr; return false; }
  return true;
}
static void courbeNote(const char *nom) {              // une trame de cet indicatif vient d'être reçue
  time_t t = time(nullptr); if (t < 1700000000 || !nom[0]) return;
  uint32_t e = empreinte(nom);
  ahDecale((uint32_t)(t / 3600));
  bool vu = false; for (int i = 0; i < ahNSet && !vu; i++) vu = ahSet[i] == e;
  if (!vu) { if (ahNSet < 256) ahSet[ahNSet++] = e; if (ahBins[AH_N - 1] < 255) ahBins[AH_N - 1]++; ahSale = true; }
  amDecale((uint32_t)(t / 60));                        // minute par minute (périodes de 10 à 40 min)
  bool vum = false; for (int i = 0; i < amNSet && !vum; i++) vum = amSet[i] == e;
  if (!vum) { if (amNSet < 128) amSet[amNSet++] = e; if (amBins[AM_N - 1] < 255) amBins[AM_N - 1]++; }
  if (!itInit()) return;
  for (int i = 0; i < itN; i++) if (itH[i] == e) return;
  if (itN < IT_MAX) { itH[itN] = e; itT[itN] = (uint32_t)t; itN++; itSale = true; notifNouvelIndicatif(nom); }
}
static void courbeCharge() {
  if (prefs.getBytesLength("aHr") == sizeof(ahBins)) { prefs.getBytes("aHr", ahBins, sizeof(ahBins)); ahHeure = prefs.getUInt("aHt", 0); }
  if (!itInit()) return;
  File f = fsOk ? LittleFS.open("/indtemps.bin", "r") : File();
  if (f) {
    uint32_t n = 0; f.read((uint8_t *)&n, 4);
    for (uint32_t i = 0; i < n && itN < IT_MAX; i++) { if (f.read((uint8_t *)&itH[itN], 4) != 4 || f.read((uint8_t *)&itT[itN], 4) != 4) break; itN++; }
    f.close();
  } else if (depVuNom) {                               // première fois : les indicatifs déjà comptés servent de départ
    for (int j = 0; j < depNVus && itN < IT_MAX; j++) if (depVuNom[j][0]) {
      uint32_t e = empreinte(depVuNom[j]); bool vu = false;
      for (int i = 0; i < itN && !vu; i++) vu = itH[i] == e;
      if (!vu) { itH[itN] = e; itT[itN] = 0; itN++; }
    }
    itSale = true;
  }
}
static void courbeSauve() {
  if (ahSale) { ahSale = false; prefs.putBytes("aHr", ahBins, sizeof(ahBins)); prefs.putUInt("aHt", ahHeure); }
  if (itSale && itH && fsOk) {
    itSale = false;
    File f = LittleFS.open("/indtemps.bin", "w");
    if (f) { uint32_t n = itN; f.write((uint8_t *)&n, 4); for (int i = 0; i < itN; i++) { f.write((uint8_t *)&itH[i], 4); f.write((uint8_t *)&itT[i], 4); } f.close(); }
  }
}
static bool courbeASauver() { return ahSale || itSale; }
static void courbeEfface() {                           // avec « Effacer » de la page Départements
  itN = 0; itSale = true; memset(ahBins, 0, sizeof(ahBins)); ahNSet = 0; ahSale = true; memset(amBins, 0, sizeof(amBins)); amNSet = 0;
  if (fsOk) LittleFS.remove("/indtemps.bin");
}
static void drawCourbePage() {
  drawHeader("APRS \xC2\xB7 Indicatifs dans le temps");
  lcdFrame(6, 44, 788, 354);
  if (drawDynamic()) {
    time_t now = time(nullptr);
    const int GX0 = 58, GX1 = 742, GY0 = 86, GY1 = 352;     // zone du graphique
    if (now < 1700000000) { text(24, 70, "Heure inconnue : courbe indisponible (Wi-Fi ou DS3231).", 2, C_GRIS); }
    else {
      ahDecale((uint32_t)(now / 3600)); amDecale((uint32_t)(now / 60));
      bool parMin = courbeMin <= 60;                   // 10 à 40 min : une barre par minute ; sinon par heure
      int pas = parMin ? 60 : 3600, nh = parMin ? courbeMin : courbeMin / 60;
      const uint8_t *bins = parMin ? amBins + AM_N - nh : ahBins + AH_N - nh;
      uint32_t h1 = (uint32_t)(now / pas), h0 = h1 - nh + 1;
      time_t t0 = (time_t)h0 * pas, t1 = now;
      // cumul : indicatifs entendus avant la fenêtre, puis au fil du temps
      int base = 0, maxBar = 1, tot = 0;
      for (int i = 0; i < itN; i++) if ((time_t)itT[i] < t0) base++;
      tot = itN;
      for (int k = 0; k < nh; k++) maxBar = max(maxBar, (int)bins[k]);
      auto graduation = [](int m) {                    // maximum de l'axe : 4 pas de 1, 2 ou 5 × 10^n
        for (int e = 1; e < 100000; e *= 10) for (int p : {1, 2, 5}) if (p * e * 4 >= m) return p * e * 4;
        return 400000; };
      int yMaxB = graduation(maxBar), yMaxC = graduation(max(tot, 1));
      // grille et axes
      for (int g = 0; g <= 4; g++) {
        int y = GY1 - (GY1 - GY0) * g / 4;
        fillRect(GX0, y, GX1 - GX0, 1, RGB(0x2A2F36));
        char l[12]; snprintf(l, sizeof(l), "%d", yMaxB * g / 4); text(GX0 - 8 - textWidth(l, 9), y - 4, l, 9, RGB(0x6FD6B0));
        snprintf(l, sizeof(l), "%d", yMaxC * g / 4); text(GX1 + 8, y - 4, l, 9, RGB(0xFFC85A));
      }
      // barres : indicatifs différents par minute ou par heure
      float bw = (float)(GX1 - GX0) / nh;
      for (int k = 0; k < nh; k++) {
        int v = bins[k]; if (!v) continue;
        int x = GX0 + (int)(k * bw), w = max(1, (int)bw - (bw > 4 ? 2 : 0)), h = (GY1 - GY0) * v / yMaxB;
        fillRect(x + (bw > 4 ? 1 : 0), GY1 - h, w, h, RGB(0x2E9E78));
      }
      // repères de temps
      int rep = courbeMin == 10 ? 2 : courbeMin == 20 ? 5 : courbeMin == 40 ? 10 : 0;   // minutes entre repères
      for (uint32_t h = h0; h <= h1; h++) {
        time_t th = (time_t)h * pas; struct tm lt; localtime_r(&th, &lt);
        int x = GX0 + (int)((h - h0) * bw);
        bool r = parMin ? (lt.tm_min % rep == 0) : courbeMin == 1440 ? (lt.tm_hour % 3 == 0) : (lt.tm_hour == 0);
        if (!r) continue;
        fillRect(x, GY1, 1, 5, RGB(0x6A717C));
        char l[16];
        if (parMin) snprintf(l, sizeof(l), "%02d:%02d", lt.tm_hour, lt.tm_min);
        else if (courbeMin == 1440) snprintf(l, sizeof(l), "%02dh", lt.tm_hour);
        else { static const char *J[7] = {"dim", "lun", "mar", "mer", "jeu", "ven", "sam"}; snprintf(l, sizeof(l), "%s %d", J[lt.tm_wday], lt.tm_mday); }
        text(x - textWidth(l, 9) / 2, GY1 + 8, l, 9, C_GRIS);
      }
      // cumul : trait en escalier (indicatifs nouveaux au fil du temps)
      static uint32_t *tri = nullptr; if (!tri) tri = (uint32_t *)ps_malloc(IT_MAX * 4);
      int nt = 0;
      for (int i = 0; tri && i < itN; i++) if ((time_t)itT[i] >= t0) tri[nt++] = itT[i];
      std::sort(tri, tri + nt);
      auto X = [&](time_t t) { return GX0 + (float)(t - t0) / (float)(t1 - t0 + 1) * (GX1 - GX0); };
      auto Y = [&](int c) { return GY1 - (float)(GY1 - GY0) * c / yMaxC; };
      float px = GX0, py = Y(base); int c = base;
      for (int i = 0; i < nt; i++) {
        float x = X(tri[i]);
        carteLigne(px, py, x, py, RGB(0xFFC85A), 255); c++;
        float y = Y(c); carteLigne(x, py, x, y, RGB(0xFFC85A), 255); px = x; py = y;
      }
      carteLigne(px, py, X(t1), py, RGB(0xFFC85A), 255);
      discAA(X(t1), py, 3.5f, RGB(0xFFC85A));
      // légende
      fillRect(24, 56, 12, 12, RGB(0x2E9E78));
      text(42, 55, parMin ? "indicatifs diff\xC3\xA9rents entendus par minute" : "indicatifs diff\xC3\xA9rents entendus par heure", 1, RGB(0x6FD6B0));
      fillRect(400, 61, 18, 3, RGB(0xFFC85A));
      char l[64]; snprintf(l, sizeof(l), "cumul des indicatifs : %d (+%d sur la p\xC3\xA9riode)", tot, tot - base);
      text(424, 55, l, 1, RGB(0xFFC85A));
    }
  }
  btn(8, 404, 190, 44, courbeMin == 10 ? "10 min" : courbeMin == 20 ? "20 min" : courbeMin == 40 ? "40 min" : courbeMin == 1440 ? "24 h" : "7 jours", B_CRB_DUREE, true);
  btn(204, 404, 190, 44, "France", B_DEP_CARTE);
  btn(400, 404, 190, 44, "D\xC3\xA9partements", B_DL_DEPS);
  btn(596, 404, 192, 44, "Retour", B_BACK);
}
static uint16_t *depSnap = nullptr;                    // dernière image de la zone de la carte (PSRAM)
static const int DSNAP_W = DMX1 - DMX0 + 1, DSNAP_H = DMY1 - DMY0 + 1;
static float depSnapLa = 0, depSnapLo = 0, depSnapZF = 1;
static bool depApercu = false;                         // geste en cours : aperçu rapide
// copie d'écran de la page affichée (Départements ou carte APRS) : incrustation de l'indicatif, du QRA
// locator, de la date et de l'heure, puis copie du cadre (788 × 354) ; compressée et envoyée par le réseau
static void capturePrendre(const char *prefixe, int yInc, int xInc, int taille) {   // xInc < 0 : contre le bord droit
  char moi[16]; aprsMoi(moi, sizeof(moi));
  time_t t = time(nullptr); struct tm lt; localtime_r(&t, &lt);
  char inc[96];
  if (t > 1700000000) snprintf(inc, sizeof(inc), "%s  \xC2\xB7  %.6s  \xC2\xB7  %02d/%02d/%04d  %02d:%02d", moi, gLoc, lt.tm_mday, lt.tm_mon + 1, lt.tm_year + 1900, lt.tm_hour, lt.tm_min);
  else snprintf(inc, sizeof(inc), "%s  \xC2\xB7  %.6s", moi, gLoc);
  int w = textWidth(inc, taille) + 16, h = taille == 9 ? 18 : 22;
  if (xInc < 0) xInc = 786 - w;
  fillRectA(xInc, yInc, w, h, RGB(0x0C1012), 210);
  text(xInc + 8, yInc + 5, inc, taille, RGB(0xFFC85A));
  if (t > 1700000000) snprintf(depCapNom, sizeof(depCapNom), "%s_%s_%04d%02d%02d_%02d%02d.png", prefixe, moi, lt.tm_year + 1900, lt.tm_mon + 1, lt.tm_mday, lt.tm_hour, lt.tm_min);
  else snprintf(depCapNom, sizeof(depCapNom), "%s_%s.png", prefixe, moi);
  for (char *c = depCapNom; *c; c++) if (*c == '/' || *c == ' ') *c = '-';
  if (!depCap) depCap = (uint16_t *)ps_malloc(DCAP_W * DCAP_H * 2);
  if (depCap) {
    for (int y = 0; y < DCAP_H; y++) for (int x = 0; x < DCAP_W; x++) depCap[y * DCAP_W + x] = canvas[mapIdx(DCAP_X + x, DCAP_Y + y)];
    depCapEtat = 2; needDraw = true;                   // redessin sans l'incrustation
  } else { depCapEtat = 0; setStatus("COPIE D'\xC3\x89" "CRAN : M\xC3\x89MOIRE INSUFFISANTE", C_ROUGE); }
}
static void drawDepsPage() {
  drawHeader("APRS \xC2\xB7 D\xC3\xA9partements");
  lcdFrame(6, 44, 788, 354);
  if (drawDynamic()) {
    auto xy = [&](float la, float lo, float &x, float &y) { depXY(la, lo, x, y); };
    static float *px = nullptr, *py = nullptr;        // points projetés (en PSRAM), refaits quand la vue change
    static uint32_t vueFaite = 0;
    static const int NP = sizeof(DEP_PTS) / sizeof(DEP_PTS[0]);
    if (!px) { px = (float *)ps_malloc(NP * sizeof(float)); py = (float *)ps_malloc(NP * sizeof(float)); }
    if (px && py && vueFaite != depVue && !depApercu) {
      vueFaite = depVue;
      for (int i = 0; i < NP; i++) xy(41 + DEP_PTS[i][1] * 0.002f, -5.5f + DEP_PTS[i][0] * 0.002f, px[i], py[i]);
    }
    // les stations de la liste dont le département est connu comptent aussi (même avant le cumul)
    for (int i = 0; aprsSta && i < aprsNb; i++)
      if (aprsSta[i].depEtat == 1) depCompter(aprsSta[i].nom, aprsSta[i].dep, aprsSta[i].lat, aprsSta[i].lon);
    int nRecus = 0; uint32_t nSt = 0;
    for (int d = 0; d < DEP_NB; d++) if (depCompte[d]) { nRecus++; nSt += depCompte[d]; }
    static uint8_t largeur[DEP_NB];                    // largeur à l'écran (pas de numéro si trop petit)
    const DepFond &F = DEP_FONDS[depFond];
    if (!F.vitre) rrect(11, 49, 778, 344, 9, F.fond);   // fond choisi (cadre entier)
    else fillRect(DMX0, DMY0, DMX1 - DMX0 + 1, DMY1 - DMY0 + 1, RGB(F.fond));   // mer
    if (depApercu && depSnap) {
      // geste en cours : la dernière image de la carte, agrandie / déplacée (rapide) ; dessin complet au lâcher
      float r = depSnapZF / depZF, k = depK() * 30.6f * depSnapZF, cxm = (DMX0 + DMX1) / 2.0f, cym = (DMY0 + DMY1) / 2.0f;
      float ox = cxm + (depCLo - depSnapLo) * k, oy = cym - (depCLa - depSnapLa) * 30.6f * depSnapZF;
      uint16_t fond = RGB(F.fond);
      static int16_t sxs[DMX1 - DMX0 + 1];
      for (int x = DMX0; x <= DMX1; x++) sxs[x - DMX0] = (int16_t)lroundf(ox + (x - cxm) * r) - DMX0;
      for (int y = DMY0; y <= DMY1; y++) {
        int sy = (int)lroundf(oy + (y - cym) * r) - DMY0;
        bool ok = sy >= 0 && sy < DSNAP_H;
        for (int x = DMX0; x <= DMX1; x++) {
          int sx = sxs[x - DMX0];
          canvas[mapIdx(x, y)] = (ok && sx >= 0 && sx < DSNAP_W) ? depSnap[sy * DSNAP_W + sx] : fond;
        }
      }
    } else {
      if (px && py) {
        // remplissage par lignes (règle pair-impair : îles et enclaves comprises)
        for (int d = 0; d < DEP_NB; d++) {
          const DepInfo &dp = DEPS[d];
          uint16_t c = depCompte[d] ? depCouleur(d) : RGB(F.nonRecu);
          float y0 = 1e9f, y1 = -1e9f, x0 = 1e9f, x1 = -1e9f;
          for (int r = dp.anneau; r < dp.anneau + dp.nAnneaux; r++)
            for (int i = DEP_ANNEAUX[r].deb; i < DEP_ANNEAUX[r].deb + DEP_ANNEAUX[r].n; i++) {
              y0 = fminf(y0, py[i]); y1 = fmaxf(y1, py[i]); x0 = fminf(x0, px[i]); x1 = fmaxf(x1, px[i]); }
          largeur[d] = (uint8_t)fminf(255, x1 - x0);
          if (x1 < DMX0 || x0 > DMX1 || y1 < DMY0 || y0 > DMY1) continue;   // hors de la vue
          for (int y = max((int)ceilf(y0 - 0.5f), DMY0); y <= min((int)floorf(y1 - 0.5f), DMY1); y++) {
            float yc = y + 0.5f, xi[96]; int n = 0;
            for (int r = dp.anneau; r < dp.anneau + dp.nAnneaux; r++) {
              int a0 = DEP_ANNEAUX[r].deb, m = DEP_ANNEAUX[r].n;
              for (int i = 0; i < m; i++) {
                int a = a0 + i, b = a0 + (i + 1) % m;
                if ((py[a] <= yc) != (py[b] <= yc) && n < 96) xi[n++] = px[a] + (yc - py[a]) * (px[b] - px[a]) / (py[b] - py[a]);
              }
            }
            std::sort(xi, xi + n);
            for (int i = 0; i + 1 < n; i += 2) {
              int xa = max((int)ceilf(xi[i] - 0.5f), DMX0), xb = min((int)floorf(xi[i + 1] - 0.5f), DMX1);
              if (xb >= xa) fillRect(xa, y, xb - xa + 1, 1, c);
            }
          }
        }
        // limites
        for (int r = 0; r < (int)(sizeof(DEP_ANNEAUX) / sizeof(DEP_ANNEAUX[0])); r++) {
          int a0 = DEP_ANNEAUX[r].deb, m = DEP_ANNEAUX[r].n;
          for (int i = 0; i < m; i++) { int a = a0 + i, b = a0 + (i + 1) % m; depLigne(px[a], py[a], px[b], py[b], RGB(F.bord), 150); }
        }
        // numéros des départements reçus (et, en zoom, des autres en gris)
        for (int d = 0; d < DEP_NB; d++) {
          if ((!depCompte[d] && depZF < 2.5f) || largeur[d] < 15) continue;   // trop petits : pas de numéro
          float x, y; xy(41 + DEPS[d].ly * 0.002f, -5.5f + DEPS[d].lx * 0.002f, x, y);
          int w = textWidth(DEPS[d].code, 9);
          if (x - w / 2 < DMX0 + 2 || x + w / 2 > DMX1 - 2 || y < DMY0 + 6 || y > DMY1 - 6) continue;
          uint32_t c = DEPS[d].coul; int lum = (((c >> 16) & 255) * 30 + ((c >> 8) & 255) * 59 + (c & 255) * 11) / 100;
          uint16_t tc = !depCompte[d] ? RGB(F.bord) : lum < 140 ? RGB(0xFFFFFF) : RGB(0x0C1012);   // lisible sur la couleur
          text((int)x - w / 2, (int)y - 4, DEPS[d].code, 9, tc);
        }
      }
      // stations : toutes celles comptées (cumul, points gris cerclés) puis celles de la liste, comme sur
      // la carte France : vert < 30 min, ambre < 2 h, gris au-delà ; indicatifs à partir du zoom x2,9
      auto dansCarte = [](float x, float y, float m) { return x > DMX0 + m && x < DMX1 - m && y > DMY0 + m && y < DMY1 - m; };
      for (int j = 0; depVuX && affGris() && j < depNVus; j++) {
        if (depVuX[j] == INT16_MIN) continue;
        bool enListe = false;
        for (int i = 0; aprsSta && i < aprsNb && !enListe; i++) enListe = aprsSta[i].pos && !strncmp(aprsSta[i].nom, depVuNom[j], 9);
        if (enListe) continue;
        float x, y; xy(41 + depVuY[j] * 0.002f, -5.5f + depVuX[j] * 0.002f, x, y);
        if (!dansCarte(x, y, 3)) continue;
        discAA(x, y, 3.2f, RGB(0x101418)); discAA(x, y, 2.2f, RGB(0xB8BEC6));
        if (depZF >= 2.85f && affNoms() && depVuNom[j][0]) text((int)x + 5, (int)y - 4, depVuNom[j], 9, RGB(F.vitre ? 0xB8BEC6 : F.texte));
      }
      if (aprsTrk && affTrajets()) for (int i = 0; i < TRK_N; i++) {    // trajets des stations qui se déplacent : ligne rouge
        const AprsTrk &t = aprsTrk[i];
        if (t.n < 2) continue;
        float px = 0, py = 0;
        for (int j = 0; j < t.n; j++) {
          float x, y; xy(t.la[j], t.lo[j], x, y);
          if (j) { depLigne(px, py, x, y, RGB(0xFF3B30), 255); depLigne(px, py + 1, x, y + 1, RGB(0xFF3B30), 170); }
          if (dansCarte(x, y, 2)) discAA(x, y, 1.6f, RGB(0xFF6A5E));
          px = x; py = y;
        }
      }
      for (int i = 0; igSta && i < igStaNb; i++) {     // stations reçues d'Internet (bleu ; iGates en violet)
        IgSta s = igSta[i];
        if (!igStaVisible(s)) continue;
        float x, y; xy(s.la, s.lo, x, y);
        if (!dansCarte(x, y, 4)) continue;
        igPoint(x, y, s.igate);
        if (depZF >= 2.85f && affNoms()) text((int)x + 6, (int)y - 4, s.nom, 9, s.igate ? IG_COUL_IG : IG_COUL);
      }
      for (int i = 0; aprsSta && i < aprsNb; i++) {
        if (!aprsSta[i].pos || !affRadio(aprsSta[i].ms)) continue;
        float x, y; xy(aprsSta[i].lat, aprsSta[i].lon, x, y);
        if (!dansCarte(x, y, 4)) continue;
        uint32_t age = (millis() - aprsSta[i].ms) / 60000;
        discAA(x, y, 4.2f, RGB(0x101418)); discAA(x, y, 3.2f, age < 30 ? C_VERT : age < 120 ? C_AMBRE : C_GRIS);
        if (depZF >= 2.85f && affNoms()) text((int)x + 6, (int)y - 4, aprsSta[i].nom, 9, RGB(F.vitre ? 0xE6E8EB : F.texte));
      }
      float hla, hlo;
      if (locVersPos(gLoc, hla, hlo)) {
        float hx, hy; xy(hla, hlo, hx, hy);
        if (hx > DMX0 + 7 && hx < DMX1 - 7 && hy > DMY0 + 7 && hy < DMY1 - 7) {
          triAA(hx - 6 * CK_SX, hy, hx, hy - 6, hx + 6 * CK_SX, hy, C_AMBRE);
          triAA(hx - 6 * CK_SX, hy, hx, hy + 6, hx + 6 * CK_SX, hy, C_AMBRE);
        }
      }
      // image de la carte gardée pour les gestes (pincement, glissé)
      if (!depSnap) depSnap = (uint16_t *)ps_malloc(DSNAP_W * DSNAP_H * 2);
      if (depSnap) {
        for (int y = 0; y < DSNAP_H; y++) for (int x = 0; x < DSNAP_W; x++) depSnap[y * DSNAP_W + x] = canvas[mapIdx(DMX0 + x, DMY0 + y)];
        depSnapLa = depCLa; depSnapLo = depCLo; depSnapZF = depZF;
      }
    }
    if (depZF > 1) { char z[12]; snprintf(z, sizeof(z), "x%.1f", depZF); for (char *c = z; *c; c++) if (*c == '.') *c = ',';
                   text(DMX1 - 4 - textWidth(z, 9), DMY0 + 4, z, 9, RGB(F.gris)); }
    // département de la dernière station reçue (surligné dans la liste, anneau sur la carte)
    int depDernier = -1;
    for (int i = 0; aprsSta && i < aprsNb && aprsDernier[0]; i++)
      if (!strcmp(aprsSta[i].nom, aprsDernier)) {
        if (aprsSta[i].depEtat == 1) depDernier = depIndex(aprsSta[i].dep);
        if (aprsSta[i].pos) { float x, y; xy(aprsSta[i].lat, aprsSta[i].lon, x, y);
          if (x > DMX0 + 9 && x < DMX1 - 9 && y > DMY0 + 9 && y < DMY1 - 9) { discAA(x, y, 8.5f, C_VERT); discAA(x, y, 6.5f, RGB(F.fond)); discAA(x, y, 4.2f, RGB(0x101418)); discAA(x, y, 3.2f, C_VERT); } }
        break;
      }
    // liste à droite : les plus entendus d'abord
    fillRect(436, 50, 1, 342, RGB(F.vitre ? 0x3A3F47 : F.bord));
    char l[64];
    snprintf(l, sizeof(l), "%d d\xC3\xA9p. / prov. \xC2\xB7 %lu indicatif%s", nRecus, (unsigned long)nSt, nSt > 1 ? "s" : "");
    text(446, 54, l, 1, RGB(F.gris));
    int ord[DEP_NB], n = 0;
    for (int d = 0; d < DEP_NB; d++) if (depCompte[d]) ord[n++] = d;
    if (depTri) std::sort(ord, ord + n);               // par numéro (France, puis Espagne)
    else std::sort(ord, ord + n, [](int a, int b) { return depCompte[a] != depCompte[b] ? depCompte[a] > depCompte[b] : a < b; });
    { const char *t = depTri ? "tri : num\xC3\xA9ro" : "tri : stations";   // toucher l'en-tête change le tri
      int w = textWidth(t, 9); fillRectA(784 - w - 10, 51, w + 8, 16, RGB(F.vitre ? 0x2A2F36 : F.bord), 200);
      text(784 - w - 6, 55, t, 9, RGB(F.vitre ? 0xFFC85A : 0xFFFFFF)); }
    if (!n) {
      text(446, 84, "Aucun d\xC3\xA9partement pour l'instant.", 1, RGB(F.gris));
      text(446, 104, "Le d\xC3\xA9partement de chaque station plac\xC3\xA9" "e", 9, RGB(F.gris));
      text(446, 120, "est demand\xC3\xA9 en ligne (Wi-Fi n\xC3\xA9" "cessaire).", 9, RGB(F.gris));
    }
    const int NL = 15, MAXE = NL * 2;                  // (place gardée en bas à droite pour la touche Fond)
    for (int k = 0; k < n && k < MAXE; k++) {
      int d = ord[k], x = 446 + (k / NL) * 174, y = 78 + (k % NL) * 18;
      depLegende[k] = d;                               // toucher la ligne : indicatifs de ce département
      if (depDernier >= 0 && d == depDernier) { fillRectA(x - 4, y - 1, 172, 17, RGB(F.vitre ? 0x1F4A33 : 0xCDEBD6), 230); fillRect(x - 4, y - 1, 3, 17, C_VERT); }
      if (k == MAXE - 1 && n > MAXE) { snprintf(l, sizeof(l), "+ %d autres", n - MAXE + 1); text(x, y + 2, l, 9, RGB(F.gris)); break; }
      if (!F.vitre) fillRect(x - 1, y, 14, 14, RGB(F.bord));   // liseré de la pastille sur fond clair
      fillRect(x, y + 1, 12, 12, depCouleur(d));
      text(x + 17, y + 1, DEPS[d].code, 1, RGB(F.texte));
      snprintf(l, sizeof(l), "%u", depCompte[d]);
      int wc = textWidth(l, 1);
      text(x + 166 - wc, y + 1, l, 1, RGB(F.ambre));
      char nm[40]; strncpy(nm, DEPS[d].nom, sizeof(nm) - 1); nm[sizeof(nm) - 1] = 0;
      bool coupe = false;
      while (strlen(nm) > 1 && textWidth(nm, 9) > 166 - wc - 6 - 48) {
        int j = strlen(nm) - 1; while (j > 0 && (nm[j] & 0xC0) == 0x80) j--; nm[j] = 0; coupe = true;
      }
      if (coupe) { int j = strlen(nm); if (j > 1) { nm[j - 1] = '.'; } }
      text(x + 48, y + 3, nm, 9, RGB(F.pale));          // (place pour « E20 »)
    }
    // copie d'écran : incrustation (indicatif, QRA locator, date et heure), puis copie du cadre
    if (depCapEtat == 1 && depCapCible == P_DEPS) capturePrendre("Departements", DMY1 - 26, 14, 1);
  }
  addHit(DMX0, DMY0, DMX1 - DMX0, DMY1 - DMY0, B_DEP_ZONE);
  addHit(440, 48, 350, 24, B_DEP_TRI);                  // en-tête de la liste : tri par nombre ou par numéro
  for (int k = 0; k < 30; k++) addHit(446 + (k / 15) * 174, 76 + (k % 15) * 18, 170, 18, B_DEP_L0 + k);   // lignes de la liste   // glisser : déplacer ; toucher : centrer
  { char f[24]; snprintf(f, sizeof(f), "Fond : %s", DEP_FONDS[depFond].nom);   // touche Fond (dans le cadre)
    btn(664, 358, 120, 30, f, B_DEP_FOND, false, false, false, 1); }
  btn(538, 358, 120, 30, "Courbe", B_DEP_COURBE, false, false, false, 1);   // indicatifs reçus en fonction du temps
  if (affPanneau) affPanneauDessin(440, 48, 348, 304);   // légende et cases, sur la liste
  btn(440, 358, 94, 30, "Affichage", B_AFF_OUVRIR, affPanneau, false, false, 1);
  btn(8, 404, 127, 44, "Effacer", B_DEP_EFF);
  btn(139, 404, 127, 44, "Zoom \xE2\x88\x92", B_DEP_MOINS, false, false, depZF <= 1);
  btn(270, 404, 127, 44, "Zoom +", B_DEP_PLUS, false, false, depZF >= DEP_ZF[4] - 0.01f);
  btn(401, 404, 127, 44, depCapEtat >= 2 ? "Envoi\xE2\x80\xA6" : "Envoyer", B_DEP_ENV, depCapEtat >= 2);
  btn(532, 404, 127, 44, "France", B_DEP_CARTE);       // carte des stations, vue de la France
  btn(663, 404, 127, 44, "Retour", B_BACK);
}
// ---- envoi de la copie d'écran : PNG (compression deflate de la ROM), puis vers le script Google
// (même adresse que l'agenda, fonction doPost : voir AGENDA_Google.txt), qui l'enregistre dans le
// dossier « BaofengRig » de Google Drive. La dernière copie reste aussi sur la page web /deps.png.
static uint32_t pngCrc(uint32_t c, const uint8_t *p, size_t n) {
  c = ~c;
  while (n--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0 - (c & 1))); }
  return ~c;
}
struct PngSortie { uint8_t *buf; size_t n, cap; bool ok; };
static mz_bool pngPut(const void *p, int len, void *u) {
  PngSortie *o = (PngSortie *)u;
  if (o->n + len > o->cap) { o->ok = false; return MZ_FALSE; }
  memcpy(o->buf + o->n, p, len); o->n += len; return MZ_TRUE;
}
static void psramLibererModules();                     // ft8.h : carte FT8 et tuiles OSM hors de leur page
// PSRAM à libérer pour une grande allocation : caches des autres pages (refaits au besoin), cartes
static void psramLiberer(size_t voulu) {
  if (heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) >= voulu) return;
  for (int p = 0; p < P_NB; p++) if (pageCache[p] && p != page) { heap_caps_free(pageCache[p]); pageCache[p] = nullptr; pageCacheBon[p] = false; }
  psramLibererModules();
  if (ovBuf && !padOpen && !kbOpen && !edOpen && !analogOn) { heap_caps_free(ovBuf); ovBuf = nullptr; ovQui = 0; }   // aucune fenêtre ouverte
  logf("PSRAM lib\xC3\xA9r\xC3\xA9" "e pour %u Ko : plus grand bloc libre %u Ko.\n", (unsigned)(voulu / 1024), (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024));
}
static bool depFairePng() {
  // taille maximale : l'image brute (une carte détaillée, avec trajets, se compresse mal) et une marge
  const size_t CAP = (size_t)DCAP_H * (1 + DCAP_W * 3) + 64 * 1024;
  if (!depPng) psramLiberer(CAP + sizeof(tdefl_compressor) + 64 * 1024);
  if (!depPng) depPng = (uint8_t *)ps_malloc(CAP);
  tdefl_compressor *z = (tdefl_compressor *)ps_malloc(sizeof(tdefl_compressor));
  uint8_t *ligne = (uint8_t *)ps_malloc(1 + DCAP_W * 3);
  bool ok = depPng && z && ligne && depCap;
  if (!ok) logf("Copie d'\xC3\xA9" "cran : m\xC3\xA9moire PSRAM refus\xC3\xA9" "e (%s%s%s%s), plus grand bloc libre %u Ko.\n", depPng ? "" : "image ", z ? "" : "compresseur ",
                ligne ? "" : "ligne ", depCap ? "" : "copie ", (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024));
  if (ok) {
    static const uint8_t SIG[8] = {0x89, 'P', 'N', 'G', 13, 10, 26, 10};
    PngSortie o = {depPng, 0, CAP, true};
    memcpy(o.buf, SIG, 8); o.n = 8;
    auto be32 = [](uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; };
    uint8_t ih[25]; be32(ih, 13); memcpy(ih + 4, "IHDR", 4); be32(ih + 8, DCAP_W); be32(ih + 12, DCAP_H);
    ih[16] = 8; ih[17] = 2; ih[18] = 0; ih[19] = 0; ih[20] = 0; be32(ih + 21, pngCrc(0, ih + 4, 17));
    memcpy(o.buf + o.n, ih, 25); o.n += 25;
    size_t idat = o.n; o.n += 8;                       // longueur et « IDAT » écrits après
    tdefl_init(z, pngPut, &o, TDEFL_WRITE_ZLIB_HEADER | 64);
    for (int y = 0; y < DCAP_H && o.ok; y++) {
      ligne[0] = 1;                                    // filtre PNG « Sub » : écart avec le pixel de gauche (mieux compressé)
      uint8_t pr = 0, pg = 0, pb = 0;
      for (int x = 0; x < DCAP_W; x++) {
        uint16_t c = depCap[y * DCAP_W + x];
        uint8_t r = c >> 11, g = (c >> 5) & 63, b = c & 31;
        r = (r << 3) | (r >> 2); g = (g << 2) | (g >> 4); b = (b << 3) | (b >> 2);
        ligne[1 + x * 3] = r - pr; ligne[2 + x * 3] = g - pg; ligne[3 + x * 3] = b - pb;
        pr = r; pg = g; pb = b;
      }
      if (tdefl_compress_buffer(z, ligne, 1 + DCAP_W * 3, y == DCAP_H - 1 ? TDEFL_FINISH : TDEFL_NO_FLUSH) < 0) o.ok = false;
      if ((y & 31) == 0) vTaskDelay(1);
    }
    ok = o.ok && o.n + 24 < CAP;
    if (!ok) logf("Copie d'\xC3\xA9" "cran : image comprim\xC3\xA9" "e trop grande (%u Ko).\n", (unsigned)(o.n / 1024));
    if (ok) {
      uint32_t ln = o.n - idat - 8;
      be32(o.buf + idat, ln); memcpy(o.buf + idat + 4, "IDAT", 4);
      be32(o.buf + o.n, pngCrc(0, o.buf + idat + 4, ln + 4)); o.n += 4;
      be32(o.buf + o.n, 0); memcpy(o.buf + o.n + 4, "IEND", 4); be32(o.buf + o.n + 8, pngCrc(0, (const uint8_t *)"IEND", 4)); o.n += 12;
      depPngLen = o.n;
    }
  }
  free(z); free(ligne);
  return ok;
}
// ---- notifications par courriel (page web /notif) : quand un département ou un indicatif surveillé est
// reçu (et, au choix, à chaque nouveau département ou nouvel indicatif). Le courriel est envoyé par le
// script Google de l'agenda (paramètre notif : voir NOTIF_Google.txt) à l'adresse Gmail du script :
// aucun mot de passe de messagerie dans la carte.
static String notifDeps, notifInds;                    // listes surveillées : « 64, 40, E20 » et « F1FNY, F5* »
static bool notifOn = false, notifNouvDep = false, notifNouvInd = false;
static bool notifBallon = false; static int notifAltMin = 2000;   // ballons : symbole ballon, ou altitude transmise au moins égale (m, 0 : symbole seul)
static int notifDelaiH = 6;                            // même indicatif : pas plus d'un courriel par période
struct NotifMsg { char sujet[96]; char texte[600]; };
static NotifMsg *notifFile = nullptr; static volatile int notifN = 0;   // à envoyer (tâche réseau)
static const int NOTIF_MAX = 8;
static portMUX_TYPE notifMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t notifH[64], notifT[64]; static int notifHN = 0;          // déjà signalés (empreinte, heure)
static uint8_t notifDepVu[DEP_NB];                     // départements déjà reçus (nouveaux départements)
static bool notifDepInit = false;
static uint32_t notifEnvoyes = 0; static char notifDernier[120] = "";
static volatile int notifEssaiEtat = 0; static char notifEssaiRep[160] = "";   // courriel d'essai : 0 aucun, 1 en cours, 2 envoyé, 3 échec
static void notifCharge() {
  notifOn = prefs.getBool("nOn", false); notifNouvDep = prefs.getBool("nNd", false); notifNouvInd = prefs.getBool("nNi", false);
  notifBallon = prefs.getBool("nBa", false); notifAltMin = prefs.getInt("nAlt", 2000);
  notifDeps = prefs.getString("nDeps", ""); notifInds = prefs.getString("nInds", ""); notifDelaiH = prefs.getInt("nDel", 6);
}
static bool notifDans(const String &liste, const char *mot, bool indicatif) {   // mot dans la liste (indicatif : « F5* », sans SSID)
  String l = liste; l.toUpperCase(); l.replace(";", ","); l.replace(" ", ",");
  char m[16]; strncpy(m, mot, 15); m[15] = 0; for (char *c = m; *c; c++) *c = toupper(*c);
  char base[16]; strcpy(base, m); char *t = strchr(base, '-'); if (t) *t = 0;
  int i = 0;
  while (i < (int)l.length()) {
    int j = l.indexOf(',', i); if (j < 0) j = l.length();
    String e = l.substring(i, j); e.trim(); i = j + 1;
    if (!e.length()) continue;
    if (indicatif && e.endsWith("*")) { if (!strncmp(m, e.c_str(), e.length() - 1)) return true; }
    else if (!strcmp(m, e.c_str())) return true;
    else if (indicatif && e.indexOf('-') < 0 && !strcmp(base, e.c_str())) return true;   // sans SSID : tous les SSID
  }
  return false;
}
static bool notifDejaFait(const char *cle) {           // une fois par indicatif et par raison, sur la période choisie
  uint32_t h = 2166136261u; for (const char *q = cle; *q; q++) h = (h ^ (uint8_t)*q) * 16777619u;
  uint32_t now = millis() / 1000;
  for (int i = 0; i < notifHN; i++) if (notifH[i] == h) {
    if (now - notifT[i] < (uint32_t)notifDelaiH * 3600) return true;
    notifT[i] = now; return false;
  }
  if (notifHN < 64) { notifH[notifHN] = h; notifT[notifHN] = now; notifHN++; }
  else { memmove(notifH, notifH + 1, 63 * 4); memmove(notifT, notifT + 1, 63 * 4); notifH[63] = h; notifT[63] = now; }
  return false;
}
static void notifAjoute(const char *sujet, const char *texte) {
  if (!notifFile) notifFile = (NotifMsg *)ps_malloc(NOTIF_MAX * sizeof(NotifMsg));
  if (!notifFile || notifN >= NOTIF_MAX) return;
  portENTER_CRITICAL(&notifMux);                       // la file est vidée par la tâche réseau
  strncpy(notifFile[notifN].sujet, sujet, 95); notifFile[notifN].sujet[95] = 0;
  strncpy(notifFile[notifN].texte, texte, 599); notifFile[notifN].texte[599] = 0;
  notifN++;
  portEXIT_CRITICAL(&notifMux);
  logf("Notification \xC3\xA0 envoyer : %s\n", sujet);
}
static void notifStation(const AprsSta &st, const char *raison, const char *genre = nullptr) {   // courriel pour cette station
  char moi[16]; aprsMoi(moi, sizeof(moi));
  int d = st.depEtat == 1 ? depIndex(st.dep) : -1;
  char sujet[96], texte[600], dist[48] = "", nom[40];
  if (genre) snprintf(nom, sizeof(nom), "%s %s", genre, st.nom); else snprintf(nom, sizeof(nom), "%s", st.nom);   // « ballon KE2DRJ-1 »
  if (d >= 0) snprintf(sujet, sizeof(sujet), "APRS : %s re\xC3\xA7u (%s %s)", nom, DEPS[d].code, DEPS[d].nom);
  else if (genre && st.alt) snprintf(sujet, sizeof(sujet), "APRS : %s re\xC3\xA7u (%ld m)", nom, (long)st.altM);
  else snprintf(sujet, sizeof(sujet), "APRS : %s re\xC3\xA7u", nom);
  float km, cap;
  if (aprsDistCap(st, km, cap)) snprintf(dist, sizeof(dist), "%.1f km, %.0f\xC2\xB0 %s", km, cap, aprsCardinal(cap));
  time_t t = time(nullptr); struct tm lt; localtime_r(&t, &lt);
  char com[80]; strncpy(com, st.com, 79); com[79] = 0;
  snprintf(texte, sizeof(texte),
    "%s\n\nStation : %s\nD\xC3\xA9partement : %s\nPosition : %.4f, %.4f\nDistance depuis %.6s : %s\nCommentaire : %s\nChemin : %s\nRe\xC3\xA7u le %02d/%02d/%04d \xC3\xA0 %02d:%02d par %s.\n\nhttps://aprs.fi/#!call=%s\n",
    raison, st.nom, d >= 0 ? (String(DEPS[d].code) + " " + DEPS[d].nom).c_str() : "inconnu", st.lat, st.lon, gLoc, dist[0] ? dist : "-", com, st.chemin,
    lt.tm_mday, lt.tm_mon + 1, lt.tm_year + 1900, lt.tm_hour, lt.tm_min, moi, st.nom);
  notifAjoute(sujet, texte);
}
// appelée à chaque nouvelle trame : stations reçues depuis le dernier passage
static void notifVerifie(const AprsSta &st) {
  if (!notifOn) return;
  if (!notifDepInit) { for (int d = 0; d < DEP_NB; d++) notifDepVu[d] = depCompte[d] ? 1 : 0; notifDepInit = true; }
  char cle[24];
  if (notifInds.length() && notifDans(notifInds, st.nom, true)) {
    snprintf(cle, sizeof(cle), "I%s", st.nom);
    if (!notifDejaFait(cle)) notifStation(st, "Indicatif surveill\xC3\xA9 re\xC3\xA7u.");
  }
  if (notifBallon) {                                   // ballons : symbole ballon (/O), ou altitude transmise élevée
    bool symb = st.symT == '/' && st.symC == 'O';
    bool haut = notifAltMin > 0 && st.alt && st.altM >= notifAltMin;
    if (symb || haut) {
      snprintf(cle, sizeof(cle), "B%s", st.nom);
      char r[120];
      if (symb) snprintf(r, sizeof(r), "Ballon (symbole APRS ballon)%s.", st.alt ? (String(", altitude ") + st.altM + " m").c_str() : "");
      else snprintf(r, sizeof(r), "Station en altitude : %ld m (seuil %d m) : ballon, avion ou point haut.", (long)st.altM, notifAltMin);
      if (!notifDejaFait(cle)) notifStation(st, r, symb ? "ballon" : "station en altitude");
    }
  }
  if (st.depEtat == 1) {
    int d = depIndex(st.dep);
    if (d >= 0 && notifDeps.length() && notifDans(notifDeps, st.dep, false)) {
      snprintf(cle, sizeof(cle), "D%s", st.nom);
      if (!notifDejaFait(cle)) notifStation(st, "D\xC3\xA9partement surveill\xC3\xA9 re\xC3\xA7u.");
    }
    if (d >= 0 && notifNouvDep && !notifDepVu[d] && depCompte[d]) {
      notifDepVu[d] = 1; snprintf(cle, sizeof(cle), "N%s", st.dep);
      if (!notifDejaFait(cle)) notifStation(st, "Nouveau d\xC3\xA9partement re\xC3\xA7u (jamais entendu jusqu'ici).");
    }
  }
}
static void notifNouvelIndicatif(const char *nom) {    // indicatif jamais entendu (courbe des indicatifs)
  if (!notifOn || !notifNouvInd) return;
  for (int i = 0; aprsSta && i < aprsNb; i++) if (!strcmp(aprsSta[i].nom, nom)) { notifStation(aprsSta[i], "Nouvel indicatif (jamais entendu jusqu'ici)."); return; }
}
static String urlCode(const char *s) {
  String r; char h[4];
  for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
    if (isalnum(*p) || *p == '-' || *p == '_' || *p == '.' || *p == '~') r += (char)*p;
    else { snprintf(h, sizeof(h), "%%%02X", *p); r += h; }
  }
  return r;
}
static bool notifEnvoie(const char *sujet, const char *texte, String &rep) {   // tâche réseau
  if (!AGENDA_URL[0]) { rep = "pas d'adresse AGENDA_URL"; return false; }
  String u = String(AGENDA_URL) + "?notif=1&sujet=" + urlCode(sujet) + "&texte=" + urlCode(texte), r, l;
  int c = 0;
  for (int saut = 0; saut < 6; saut++) {
    r = ""; l = ""; c = httpGet(u.c_str(), r, &l);
    if (c < 300 || c >= 400 || !l.length()) break;
    u = l;
  }
  r.trim(); rep = String(c) + " " + r.substring(0, 60);
  if (r.startsWith("<")) {                             // page web au lieu de « OK » : son titre et le site qui l'a donnée
    int a = r.indexOf("<title>"), b = a >= 0 ? r.indexOf("</title>", a) : -1;
    String titre = (a >= 0 && b > a) ? r.substring(a + 7, b) : String("sans titre");
    int h0 = u.indexOf("://"), h1 = h0 >= 0 ? u.indexOf('/', h0 + 3) : -1;
    String site = h0 >= 0 ? u.substring(h0 + 3, h1 > 0 ? h1 : u.length()) : String("?");
    rep = String(c) + " page \xC2\xAB " + titre.substring(0, 80) + " \xC2\xBB de " + site;
  }
  if (c < 0) rep += String(" (RAM interne libre ") + (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024) + " Ko, plus grand bloc " + (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024) + " Ko)";
  return c == 200 && r.startsWith("OK");
}
static void notifTravail() {                           // appelée par la tâche réseau
  while (notifN > 0 && notifFile) {
    static NotifMsg m;                                 // copie : la file peut changer pendant l'envoi
    portENTER_CRITICAL(&notifMux); m = notifFile[0]; portEXIT_CRITICAL(&notifMux);
    String rep;
    bool ok = notifEnvoie(m.sujet, m.texte, rep);
    if (!strncmp(m.sujet, "APRS : essai", 12)) {      // résultat du courriel d'essai, pour la page /notif
      snprintf(notifEssaiRep, sizeof(notifEssaiRep), "%s", ok ? "" : rep.c_str());
      notifEssaiEtat = ok ? 2 : 3;
    }
    if (ok) { notifEnvoyes++; snprintf(notifDernier, sizeof(notifDernier), "%s", m.sujet); logf("Notification envoy\xC3\xA9" "e : %s\n", m.sujet); }
    else logf("Notification non envoy\xC3\xA9" "e (%s) : %s\n", rep.c_str(), m.sujet);
    if (ok) setStatus(String("COURRIEL ENVOY\xC3\x89 : ") + m.sujet, C_VERT);
    else setStatus(String("COURRIEL NON ENVOY\xC3\x89 (") + rep + ") : voir NOTIF_Google.txt", C_ROUGE);
    portENTER_CRITICAL(&notifMux);
    for (int i = 1; i < notifN; i++) notifFile[i - 1] = notifFile[i];
    notifN--;
    portEXIT_CRITICAL(&notifMux);
  }
}
static bool notifAEnvoyer() { return notifN > 0; }
static void driveFin(const char *pourquoi) {
  carteZoom = driveZ; carteF = driveF; carteVx = driveVx; carteVy = driveVy; depListeHaut = driveHaut; needDraw = true;
  time_t t = time(nullptr); struct tm lt; localtime_r(&t, &lt);
  if (pourquoi) snprintf(driveRes, sizeof(driveRes), "%02d:%02d : %s", lt.tm_hour, lt.tm_min, pourquoi);
  else snprintf(driveRes, sizeof(driveRes), "%02d:%02d : %d image(s) sur %d envoy\xC3\xA9" "e(s)", lt.tm_hour, lt.tm_min, driveOk, driveN);
  logf("Envoi automatique vers Google Drive : %s\n", driveRes);
  driveEtape = -1; driveLance = false;
}
static void driveAuto() {                              // appelée par la boucle APRS
  uint32_t now = millis();
  if (driveEtape < 0) {
    if ((!driveMin && !driveForce) || !AGENDA_URL[0] || WiFi.status() != WL_CONNECTED || !heureConnue()) return;
    if (!driveForce) {
      if (driveDernier ? now - driveDernier < (uint32_t)driveMin * 60000UL : now < 180000UL) return;   // 3 min après le démarrage
      if (now - toucheMs < 30000) return;              // écran touché il y a moins de 30 s : plus tard
    }
    if (depCapEtat || padOpen || dlgOpen || kbOpen || edOpen || busy() || txOn) return;
    driveN = 0;
    if (driveQuoi & 1) { driveL[driveN].cible = P_DEPS; driveL[driveN].page = 0; driveN++; }
    if (driveQuoi & 2) { int n = min(depListePages(), 5); for (int k = 1; k <= n; k++) { driveL[driveN].cible = P_DEPLIST; driveL[driveN].page = k; driveN++; } }
    if (driveQuoi & 4) { driveL[driveN].cible = P_CARTE; driveL[driveN].page = 0; driveN++; }
    driveForce = false; driveDernier = now;
    if (!driveN) return;
    driveZ = carteZoom; driveF = carteF; driveVx = carteVx; driveVy = carteVy; driveHaut = depListeHaut;
    driveEtape = 0; driveOk = 0; driveLance = false;
  }
  if (depCapEtat) return;                              // image en cours
  if (driveLance) { driveLance = false; driveEtape++; }
  if (driveEtape >= driveN) { driveFin(nullptr); return; }
  if (padOpen || dlgOpen || kbOpen || edOpen || txOn) { driveFin("interrompu (\xC3\xA9" "cran ou \xC3\xA9" "mission en cours)"); return; }
  int c = driveL[driveEtape].cible, pg = driveL[driveEtape].page;
  depCapIPages = 0;
  if (c == P_DEPS) strcpy(depCapNomFixe, "APRS_Departements.png");
  else if (c == P_CARTE) { strcpy(depCapNomFixe, "APRS_Stations.png"); carteZoomVers(0, 1, CXC, CYC); }
  else {
    snprintf(depCapNomFixe, sizeof(depCapNomFixe), "APRS_Indicatifs_%d.png", pg);
    depListeDe = -1; depListeHaut = (pg - 1) * DL_PARPAGE;
    if (pg == 1) depCapIPages = min(depListePages(), 5);
  }
  depCapErr[0] = 0; depCapDrive = true; depCapRempl = true; depCapCible = c; depCapEtat = 1; needDraw = true; driveLance = true;
}
static void depEnvoiTravail() {
  notifTravail();                                      // courriels de notification en attente
  if (depCapEtat != 2) return;
  depCapEtat = 3;
  if (!depFairePng()) { logf("D\xC3\xA9partements : copie d'\xC3\xA9" "cran non compress\xC3\xA9" "e (m\xC3\xA9moire).\n"); setStatus("COPIE D'\xC3\x89" "CRAN : \xC3\x89" "CHEC (M\xC3\x89MOIRE)", C_ROUGE);
    snprintf(depCapErr, sizeof(depCapErr), "image non compress\xC3\xA9" "e (m\xC3\xA9moire), voir le journal"); depCapEtat = 0; return; }
  logf("D\xC3\xA9partements : copie d'\xC3\xA9" "cran %s, PNG de %u octets (aussi sur /deps.png).\n", depCapNom, (unsigned)depPngLen);
  depPngVer++;
  if (!depCapDrive) {                                  // demandée par la page web : rien à envoyer
    setStatus(String("COPIE D'\xC3\x89" "CRAN PR\xC3\x8A" "TE SUR LA PAGE WEB ") + (depCapCible == P_CARTE ? "/carte" : "/deps"), C_VERT); depCapEtat = 0; needDraw = true; return;
  }
  if (!AGENDA_URL[0]) {
    setStatus(String("COPIE D'\xC3\x89" "CRAN PR\xC3\x8A" "TE : http://quansheng-esp32.local/deps.png (pas de script Google)"), C_AMBRE);
    depCapEtat = 0; return;
  }
  // base64 (le script reçoit du texte)
  static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t n64 = (depPngLen + 2) / 3 * 4;
  char *b = (char *)ps_malloc(n64 + 1);
  if (!b) { setStatus("COPIE D'\xC3\x89" "CRAN : M\xC3\x89MOIRE INSUFFISANTE", C_ROUGE); depCapEtat = 0; return; }
  size_t k = 0;
  for (size_t i = 0; i < depPngLen; i += 3) {
    uint32_t v = depPng[i] << 16 | (i + 1 < depPngLen ? depPng[i + 1] << 8 : 0) | (i + 2 < depPngLen ? depPng[i + 2] : 0);
    b[k++] = B64[v >> 18]; b[k++] = B64[(v >> 12) & 63];
    b[k++] = i + 1 < depPngLen ? B64[(v >> 6) & 63] : '='; b[k++] = i + 2 < depPngLen ? B64[v & 63] : '=';
  }
  b[k] = 0;
  const bool rempl = depCapRempl; depCapRempl = false;  // envoi automatique : nom fixe, ancien fichier remplacé
  const char *nomEnvoi = rempl ? depCapNomFixe : depCapNom;
  String url = String(AGENDA_URL) + "?nom=" + nomEnvoi;
  if (rempl) { url += "&rempl=1"; if (depCapIPages) url += String("&ipages=") + depCapIPages; }
  int code = -1; String rep, loc;
  for (int essai = 0; essai < 2 && code <= 0; essai++) {
    WiFiClientSecure sec; sec.setInsecure(); sec.setHandshakeTimeout(15);
    HTTPClient http; http.setTimeout(30000); http.setConnectTimeout(10000); http.useHTTP10(false);   // HTTP/1.1 pour Google
    http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
    const char *cles[] = {"Location"}; 
    if (http.begin(sec, url)) {
      http.collectHeaders(cles, 1);
      http.addHeader("Content-Type", "text/plain");
      code = http.POST((uint8_t *)b, k);
      if (code >= 300 && code < 400) loc = http.header("Location");
      else if (code > 0) rep = http.getString();
      http.end();
    }
  }
  free(b);
  logf("D\xC3\xA9partements : r\xC3\xA9ponse du script %d%s%s\n", code, loc.length() ? " vers " : "", loc.substring(0, 60).c_str());
  // le script a répondu par une redirection (cas normal) : lire sa réponse « OK lien »
  if (code >= 300 && code < 400 && loc.length()) { String r2; int c2 = httpGet(loc.c_str(), r2); if (c2 == 200) { rep = r2; code = 200; } else code = 200, rep = "OK"; }
  rep.trim();
  int verif = 0;                                       // 1 trouvé dans Drive, 2 script sans vérification, 3 absent
  if (!(code == 200 && rep.startsWith("OK"))) {
    // réponse inattendue (401…) alors que le fichier arrive souvent quand même : on demande au script
    // s'il est bien dans Drive (doGet « verif », voir AGENDA_Google.txt)
    String u = String(AGENDA_URL) + "?verif=" + nomEnvoi + (rempl ? "&rempl=1" : ""), r3, l3;
    int c3 = 0;
    for (int saut = 0; saut < 6; saut++) {
      l3 = ""; r3 = ""; c3 = httpGet(u.c_str(), r3, &l3);
      if (c3 < 300 || c3 >= 400 || !l3.length()) break;
      u = l3;
    }
    r3.trim();
    if (c3 == 200 && r3.startsWith("TROUVE")) { verif = 1; rep = "OK " + r3.substring(7); }
    else if (c3 == 200 && r3.startsWith("AGENDA")) verif = 2;
    else if (c3 == 200 && r3.startsWith("ABSENT")) verif = 3;
    logf("D\xC3\xA9partements : v\xC3\xA9rification dans Drive : %d %s\n", c3, r3.substring(0, 80).c_str());
  }
  if (rempl) {                                         // envoi automatique : discret (journal et page /mobile)
    bool ok = (code == 200 && rep.startsWith("OK")) || verif == 1 || verif == 2;
    if (ok) driveOk++;
    logf("Drive (automatique) : %s %s (%d)\n", nomEnvoi, ok ? "envoy\xC3\xA9" : "NON envoy\xC3\xA9", code);
    if (!ok) setStatus(String("ENVOI AUTOMATIQUE VERS DRIVE : \xC3\x89" "CHEC (") + code + ")", C_AMBRE);
  } else if ((code == 200 && rep.startsWith("OK")) || verif == 1) {
    logf("D\xC3\xA9partements : copie envoy\xC3\xA9" "e dans Google Drive (dossier BaofengRig) : %s\n", rep.c_str());
    setStatus(String("OK : copie d'\xC3\xA9" "cran envoy\xC3\xA9" "e (Google Drive, dossier BaofengRig)"), C_VERT);
  } else if (verif == 2) {                             // script sans « verif » : on ne peut pas savoir
    logf("D\xC3\xA9partements : r\xC3\xA9ponse %d, arriv\xC3\xA9" "e non v\xC3\xA9rifiable (ajouter verif au script)\n", code);
    setStatus(String("COPIE ENVOY\xC3\x89" "E (r\xC3\xA9ponse ") + code + ") : v\xC3\xA9rifier dans Google Drive", C_AMBRE);
  } else {
    logf("D\xC3\xA9partements : envoi refus\xC3\xA9 (%d) %s\n", code, rep.substring(0, 120).c_str());
    setStatus(String("COPIE D'\xC3\x89" "CRAN NON ENVOY\xC3\x89" "E (") + code + ") : voir AGENDA_Google.txt (doPost)", C_ROUGE);
  }
  depCapEtat = 0; needDraw = true;
}

// aiguille : de -queue à +longueur, largeur w0 à la base, w1 à la pointe
static void hand(float cx, float cy, float ang, float len, float tail, float w0, float w1, uint16_t c) {
  float s = sinf(ang), co = -cosf(ang), nx = -co, ny = s;              // direction (s, co), normale
  float bx = cx - s * tail, by = cy - co * tail, tx = cx + s * len, ty = cy + co * len;
  float px[5] = { bx + nx * w0 / 2, tx + nx * w1 / 2, tx + s * w1 * 1.2f, tx - nx * w1 / 2, bx - nx * w0 / 2 };
  float py[5] = { by + ny * w0 / 2, ty + ny * w1 / 2, ty + co * w1 * 1.2f, ty - ny * w1 / 2, by - ny * w0 / 2 };
  for (int i = 0; i < 5; i++) px[i] = cx + (px[i] - cx) * CK_SX;      // tracé en mm, puis en pixels
  polyAA(px, py, 5, c);
}
static const int CK_X = 400, CK_Y = 240, CK_R = 234;
static void drawClockFace() {
  clearScreen();
  discAA(CK_X + 3, CK_Y + 6, CK_R, RGB(0x050607));                      // ombre
  for (int y = CK_Y - CK_R - 1; y <= CK_Y + CK_R + 1; y++)              // lunette métal dégradée
    for (int x = CK_X - CK_R - 1; x <= CK_X + CK_R + 1; x++) {
      float dx = (x + 0.5f - CK_X) / CK_SX, dy = y + 0.5f - CK_Y, d = sqrtf(dx * dx + dy * dy);
      float a = CK_R - d + 0.5f; if (a <= 0) continue;
      float t = (dy / CK_R + 1) / 2;                                    // clair en haut, sombre en bas
      int g = d > CK_R - 14 ? (int)(150 - 100 * t) : (d > CK_R - 18 ? 30 : 0);
      uint16_t c;
      if (d > CK_R - 18) c = RGB(((uint32_t)g << 16) | ((uint32_t)(g * 0.97f) << 8) | (uint32_t)(g * 0.9f));
      else { int v = 34 - (int)(d / CK_R * 18); c = RGB(((uint32_t)v << 16) | ((uint32_t)(v + 3) << 8) | (uint32_t)(v + 6)); }
      blendPx(x, y, c, a >= 1 ? 255 : (int)(a * 255));
    }
  float R = CK_R - 26;
  for (int i = 0; i < 60; i++) {                                        // graduations
    float an = i * (float)M_PI / 30;
    bool hr = i % 5 == 0;
    hand(CK_X, CK_Y, an, R, -(R - (hr ? 22 : 10)), hr ? 6 : 2.2f, hr ? 6 : 2.2f, hr ? C_AMBRE : RGB(0x8A9098));
  }
  for (int h = 1; h <= 12; h++) {                                        // chiffres
    float an = h * (float)M_PI / 6, rr = R - 50;
    char b[4]; sprintf(b, "%d", h);
    textC((int)(CK_X + sinf(an) * rr * CK_SX) - 30, (int)(CK_Y - cosf(an) * rr) - 20, 60, 40, b, 3, RGB(0xE6E8EC));
  }
  textC(CK_X - 100, CK_Y - 100, 200, 30, "Quansheng", 2, C_AMBRE);
  textC(CK_X - 100, CK_Y - 72, 200, 26, APP_CALL, 2, RGB(0x9AA0A8));
}

// ---- icônes météo (émoticônes vectorielles, rondes à l'œil comme le cadran)
static void wxPoly(float cx, float cy, const float *ux, const float *uy, int n, uint16_t c) {
  float px[8], py[8];
  for (int i = 0; i < n; i++) { px[i] = cx + ux[i] * CK_SX; py[i] = cy + uy[i]; }
  polyAA(px, py, n, c);
}
static void wxSoleil(float cx, float cy, float r) {
  for (int i = 0; i < 8; i++) {                                         // rayons
    float a = i * (float)M_PI / 4, a1 = a - 0.16f, a2 = a + 0.16f;
    float ux[3] = { sinf(a1) * r * 1.22f, sinf(a) * r * 1.62f, sinf(a2) * r * 1.22f };
    float uy[3] = { -cosf(a1) * r * 1.22f, -cosf(a) * r * 1.62f, -cosf(a2) * r * 1.22f };
    wxPoly(cx, cy, ux, uy, 3, RGB(0xFFB224));
  }
  discAA(cx, cy, r, RGB(0xFFB224));
  discAA(cx - r * 0.12f * CK_SX, cy - r * 0.12f, r * 0.82f, RGB(0xFFD34D));
}
static void wxLune(float cx, float cy, float r) {
  uint16_t fond = canvas ? canvas[mapIdx((int)cx, (int)cy)] : 0;
  discAA(cx, cy, r, RGB(0xF1E6B8));
  discAA(cx + r * 0.45f * CK_SX, cy - r * 0.3f, r * 0.82f, fond);       // croissant
}
static void wxNuage(float cx, float cy, float s, uint16_t c, uint16_t hi) {
  discAA(cx - 0.38f * s * CK_SX, cy + 0.12f * s, 0.30f * s, c);
  discAA(cx + 0.38f * s * CK_SX, cy + 0.14f * s, 0.28f * s, c);
  discAA(cx - 0.02f * s * CK_SX, cy - 0.10f * s, 0.42f * s, c);
  float ux[4] = { -0.38f * s, 0.38f * s, 0.38f * s, -0.38f * s }, uy[4] = { 0.12f * s, 0.12f * s, 0.42f * s, 0.42f * s };
  wxPoly(cx, cy, ux, uy, 4, c);
  discAA(cx - 0.10f * s * CK_SX, cy - 0.20f * s, 0.22f * s, hi);        // reflet
  discAA(cx - 0.02f * s * CK_SX, cy - 0.10f * s, 0.30f * s, c);
}
static void wxGoutte(float cx, float cy, float s) {
  float ux[3] = { 0, 0.09f * s, -0.09f * s }, uy[3] = { -0.2f * s, 0.0f, 0.0f };
  wxPoly(cx, cy, ux, uy, 3, RGB(0x4DA6FF));
  discAA(cx, cy + 0.01f * s, 0.095f * s, RGB(0x4DA6FF));
}
static void wxFlocon(float cx, float cy, float s) {
  for (int i = 0; i < 3; i++) {
    float a = i * (float)M_PI / 3, d = 0.11f * s, w = 0.022f * s;
    float ux[4] = { sinf(a) * d - cosf(a) * w, sinf(a) * d + cosf(a) * w, -sinf(a) * d + cosf(a) * w, -sinf(a) * d - cosf(a) * w };
    float uy[4] = { -cosf(a) * d - sinf(a) * w, -cosf(a) * d + sinf(a) * w, cosf(a) * d + sinf(a) * w, cosf(a) * d - sinf(a) * w };
    wxPoly(cx, cy, ux, uy, 4, RGB(0xFFFFFF));
  }
}
static void wxIcone(float cx, float cy, float s, int code, bool jour) {
  WxCat k = wxCat(code);
  uint16_t blanc = RGB(0xE9EDF2), hi = RGB(0xFFFFFF), gris = RGB(0x9AA3AE), sombre = RGB(0x5C6470);
  switch (k) {
    case WX_SOLEIL: if (jour) wxSoleil(cx, cy, 0.42f * s); else wxLune(cx, cy, 0.5f * s); break;
    case WX_ECLAIRCIE:
    case WX_AVERSE:
      if (jour) wxSoleil(cx + 0.25f * s * CK_SX, cy - 0.25f * s, 0.3f * s); else wxLune(cx + 0.25f * s * CK_SX, cy - 0.28f * s, 0.32f * s);
      wxNuage(cx - 0.05f * s * CK_SX, cy + 0.12f * s, 0.85f * s, blanc, hi);
      if (k == WX_AVERSE) for (int i = 0; i < 3; i++) wxGoutte(cx + (-0.32f + 0.27f * i) * s * CK_SX, cy + 0.75f * s, s);
      break;
    case WX_NUAGE:
      wxNuage(cx + 0.18f * s * CK_SX, cy - 0.16f * s, 0.65f * s, gris, RGB(0xB8C0CA));
      wxNuage(cx - 0.08f * s * CK_SX, cy + 0.08f * s, 0.85f * s, blanc, hi);
      break;
    case WX_BROUILLARD:
      wxNuage(cx, cy - 0.15f * s, 0.75f * s, gris, RGB(0xB8C0CA));
      for (int i = 0; i < 3; i++) {
        float y = cy + (0.28f + 0.16f * i) * s, w = (0.62f - 0.1f * (i & 1)) * s;
        float ux[4] = { -w, w, w, -w }, uy[4] = { -0.04f * s, -0.04f * s, 0.04f * s, 0.04f * s };
        wxPoly(cx + (i & 1 ? 0.08f : -0.05f) * s * CK_SX, y, ux, uy, 4, blanc);
      }
      break;
    case WX_BRUINE:
    case WX_PLUIE:
      wxNuage(cx, cy - 0.12f * s, 0.9f * s, k == WX_PLUIE ? gris : blanc, k == WX_PLUIE ? RGB(0xB8C0CA) : hi);
      for (int i = 0; i < 3; i++) {
        float x = cx + (-0.32f + 0.32f * i) * s * CK_SX, y = cy + (0.62f + 0.06f * (i & 1)) * s;
        if (k == WX_PLUIE) wxGoutte(x, y, s); else discAA(x, y - 0.06f * s, 0.06f * s, RGB(0x4DA6FF));
      }
      break;
    case WX_NEIGE:
      wxNuage(cx, cy - 0.12f * s, 0.9f * s, blanc, hi);
      for (int i = 0; i < 3; i++) wxFlocon(cx + (-0.32f + 0.32f * i) * s * CK_SX, cy + (0.6f + 0.08f * (i & 1)) * s, s);
      break;
    case WX_ORAGE: {
      wxNuage(cx, cy - 0.15f * s, 0.9f * s, sombre, gris);
      float ux1[4] = { 0.02f * s, 0.16f * s, 0.06f * s, -0.14f * s }, uy1[4] = { 0.25f * s, 0.25f * s, 0.52f * s, 0.52f * s };
      float ux2[3] = { -0.04f * s, 0.18f * s, -0.12f * s }, uy2[3] = { 0.48f * s, 0.48f * s, 0.85f * s };
      wxPoly(cx, cy, ux1, uy1, 4, RGB(0xFFC83D)); wxPoly(cx, cy, ux2, uy2, 3, RGB(0xFFC83D));
      break; }
    default: textC((int)cx - 30, (int)cy - 20, 60, 40, "?", 3, RGB(0x6A7078));
  }
}
static void drawMeteo() {
  const int LX = 0, LW = 182, RX = 618, RW = 182;
  if (villeOk) {                                                        // ville la plus proche, puis le locator
    char v[40]; strncpy(v, villeNom, sizeof(v) - 1); v[sizeof(v) - 1] = 0;
    for (int n = strlen(v); textWidth(v, 2) > LW - 8 && n > 3; ) {     // trop long : raccourci
      do n--; while (n > 0 && (v[n] & 0xC0) == 0x80);
      v[n] = 0; strcat(v, ".");
      n = strlen(v) - 1;
    }
    textC(LX, 14, LW, 28, v, 2, C_AMBRE);
    textC(LX, 38, LW, 22, gLoc, 2, RGB(0x6E7682));
  } else textC(LX, 24, LW, 30, gLoc, 2, C_AMBRE);
  if (!meteo.ok) {
    wxIcone(LX + LW / 2, 200, 90, -1, true);
    textC(LX, 270, LW, 30, WiFi.status() == WL_CONNECTED ? "Météo..." : "Pas de Wi-Fi", 2, RGB(0x9AA0A8));
    return;
  }
  wxIcone(LX + LW / 2, 110, 74, meteo.codeNow, meteo.jour);
  char b[32];
  snprintf(b, sizeof(b), "%d°", (int)lroundf(meteo.tNow));
  textC(LX, 158, LW, 40, b, 3, RGB(0xF2F2F2));
  textC(LX, 196, LW, 26, wxNom(wxCat(meteo.codeNow)), 2, RGB(0x9AA0A8));
  const int IX = LX + 40, TX = LX + 60;                                 // colonne des petites icônes, du texte
  int y = 232;                                                          // lignes de 26 pixels
  if (meteo.hum >= 0) {                                                 // humidité : goutte + %
    wxGoutte(IX, y + 12, 62);
    snprintf(b, sizeof(b), "%d %%", meteo.hum);
    text(TX, y, b, 2, RGB(0xE6E8EC)); y += 26;
  }
  if (meteo.pres > 0) {                                                 // pression : petit baromètre + tendance sur 3 h
    discAA(IX, y + 8, 9, RGB(0x9AA0A8)); discAA(IX, y + 8, 7, RGB(0x15181C));
    hand(IX, y + 8, (float)M_PI / 4 + constrain(meteo.presTend, -4.f, 4.f) * 0.3f, 6, 1, 2.2f, 1, RGB(0xFFB224));
    snprintf(b, sizeof(b), "%d hPa", (int)lroundf(meteo.pres));
    text(TX, y, b, 2, RGB(0xE6E8EC));
    const char *tnd = meteo.presTend > 1 ? "\xE2\x96\xB2" : meteo.presTend < -1 ? "\xE2\x96\xBC" : "=";
    text(TX + textWidth(b, 2) + 8, y, tnd, 2, meteo.presTend > 1 ? RGB(0x8FD18F) : meteo.presTend < -1 ? RGB(0xFF9A6A) : RGB(0x9AA0A8));
    y += 26;
  }
  if (meteo.vent >= 0) {                                                // vent : flèche dans le sens du vent
    float a = (meteo.dirVent >= 0 ? meteo.dirVent + 180 : 0) * (float)M_PI / 180, cx = IX, cy = y + 9;
    if (meteo.dirVent >= 0) { hand(cx, cy, a, 3, 11, 3.5f, 3.5f, RGB(0x9AD0FF)); hand(cx, cy, a, 12, -2, 12, 0.1f, RGB(0x9AD0FF)); }
    snprintf(b, sizeof(b), "%d km/h %s", (int)lroundf(meteo.vent), dirNom(meteo.dirVent));
    text(TX, y, b, 2, RGB(0xE6E8EC)); y += 26;
    if (meteo.rafale >= 0) {
      snprintf(b, sizeof(b), "rafales %d", (int)lroundf(meteo.rafale));
      text(TX, y, b, 2, RGB(0x9AA0A8)); y += 26;
    }
  }
  // marées : les 3 prochaines pleines (PM) et basses (BM) mers, hauteur par rapport au niveau moyen
  if (nMarees) {
    time_t tn = time(nullptr); struct tm ln; localtime_r(&tn, &ln);
    float hNow = ln.tm_hour + ln.tm_min / 60.0f + (ln.tm_yday != mareeJour ? 24 : 0);
    int k = 0;
    fillRectA(LX + 16, y + 6, LW - 32, 1, RGB(0x3A4048), 255); y += 12;
    { int c[2], nc = 0;                                  // coefficients des deux prochaines pleines mers
      for (int i = 0; i < nMarees && nc < 2; i++) if (marees[i].pm && marees[i].h >= hNow - 6 && marees[i].coef > 0) c[nc++] = marees[i].coef;
      if (nc) {
        if (nc == 2) snprintf(b, sizeof(b), "Coef. %d \xC2\xB7 %d", c[0], c[1]); else snprintf(b, sizeof(b), "Coef. %d", c[0]);
        uint16_t cc = c[0] >= 100 ? RGB(0xFF9A6A) : c[0] >= 70 ? RGB(0xFFD34D) : RGB(0x9AA0A8);   // grande marée / vive-eau / morte-eau
        textC(LX, y, LW, 24, b, 2, cc); y += 26;
      } }
    for (int i = 0; i < nMarees && k < 3; i++) {
      const Maree &m = marees[i];
      if (m.h < hNow) continue;
      int mn = (int)lroundf(m.h * 60) % 1440;
      char hs[8]; snprintf(hs, sizeof(hs), "%+.1f", m.haut);
      for (char *c = hs; *c; c++) if (*c == '.') *c = ',';
      snprintf(b, sizeof(b), "%s %02d:%02d %s m", m.pm ? "PM" : "BM", mn / 60, mn % 60, hs);
      text(LX + 22, y, b, 2, m.pm ? RGB(0x7FD3F0) : RGB(0x5C8FB8));
      y += 26; k++;
    }
  }
  static const char *J[] = {"Dimanche", "Lundi", "Mardi", "Mercredi", "Jeudi", "Vendredi", "Samedi"};
  time_t now = time(nullptr); struct tm lt; localtime_r(&now, &lt);
  for (int i = 0; i < 3; i++) {
    int y0 = 14 + i * 156;
    const char *lbl = i == 0 ? "Aujourd'hui" : i == 1 ? "Demain" : J[(lt.tm_wday + 2) % 7];
    textC(RX, y0, RW, 26, lbl, 2, RGB(0x9AA0A8));
    wxIcone(RX + RW / 2, y0 + 64, 54, meteo.code[i], true);
    snprintf(b, sizeof(b), "%d° / %d°", (int)lroundf(meteo.tMin[i]), (int)lroundf(meteo.tMax[i]));
    textC(RX, y0 + 116, RW, 30, b, 2, RGB(0xE6E8EC));
  }
}

// ---- page Météo : date et heure, météo détaillée, marées, agenda du jour
static void drawMeteoPage() {
  drawHeader(AGENDA_ACTIF ? "Date, heure, météo et agenda" : "Date, heure et météo");
  const int C1 = 6, W1 = 258, C2 = 270, W2 = 262, C3 = 538, W3 = 256;
  lcdFrame(C1, 44, W1, 354); lcdFrame(C2, 44, W2, 354); lcdFrame(C3, 44, W3, 354);
  char b[96];
  time_t now = time(nullptr); struct tm lt; localtime_r(&now, &lt);
  static const char *JN[] = {"dimanche", "lundi", "mardi", "mercredi", "jeudi", "vendredi", "samedi"};
  static const char *MN[] = {"janvier", "février", "mars", "avril", "mai", "juin", "juillet", "août", "septembre", "octobre", "novembre", "décembre"};
  // -- colonne 1 : date et heure
  if (drawDynamic()) {
    text(C1 + 14, 54, "Date et heure", 2, C_AMBRE);
    if (heureConnue()) {
      snprintf(b, sizeof(b), "%02d:%02d:%02d", lt.tm_hour, lt.tm_min, lt.tm_sec); textC(C1, 90, W1, 46, b, 4, RGB(0xF2F2F2));
      snprintf(b, sizeof(b), "%s %d %s", JN[lt.tm_wday], lt.tm_mday, MN[lt.tm_mon]); textC(C1, 146, W1, 26, b, 2, C_TEXTE);
      snprintf(b, sizeof(b), "%04d", lt.tm_year + 1900); textC(C1, 172, W1, 24, b, 2, C_GRIS);
      struct tm u; gmtime_r(&now, &u);
      snprintf(b, sizeof(b), "UTC %02d:%02d  \xC2\xB7  %s", u.tm_hour, u.tm_min, heureSrc == H_NTP ? "NTP" : rtcPresent ? "horloge" : "manuel");
      textC(C1, 204, W1, 22, b, 1, C_GRIS);
    } else textC(C1, 110, W1, 30, "Heure inconnue", 2, C_AMBRE);
  }
  btn(C1 + 12, 250, W1 - 24, 40, "Régler l'heure", B_CLK_SET);
  btn(C1 + 12, 298, W1 - 24, 40, "Heure par NTP", B_CLK_NTP, false, false, WiFi.status() != WL_CONNECTED);
  btn(C1 + 12, 346, W1 - 24, 40, "Horloge à aiguilles", B_METEO_HOR);
  // -- colonne 2 : météo
  if (drawDynamic()) {
    text(C2 + 14, 54, "Météo", 2, C_AMBRE);
    const char *v = villeOk ? villeNom : gLoc;
    snprintf(b, sizeof(b), "%s", v); while (textWidth(b, 1) > W2 - 100 && strlen(b) > 4) { b[strlen(b) - 4] = 0; strcat(b, "…"); }
    text(C2 + 90, 58, b, 1, C_TEXTE);
    if (meteo.ok) {
      wxIcone(C2 + 56, 118, 56, meteo.codeNow, meteo.jour);
      snprintf(b, sizeof(b), "%d°", (int)lroundf(meteo.tNow)); text(C2 + 112, 92, b, 4, RGB(0xF2F2F2));
      text(C2 + 112, 136, wxNom(wxCat(meteo.codeNow)), 1, C_GRIS);
      int y = 166;
      if (meteo.hum >= 0) { snprintf(b, sizeof(b), "Humidité  %d %%", meteo.hum); text(C2 + 16, y, b, 1, C_TEXTE); y += 20; }
      if (meteo.pres > 0) { snprintf(b, sizeof(b), "Pression  %d hPa  %s", (int)lroundf(meteo.pres), meteo.presTend > 1 ? "en hausse" : meteo.presTend < -1 ? "en baisse" : "stable");
                            text(C2 + 16, y, b, 1, C_TEXTE); y += 20; }
      if (meteo.vent >= 0) { snprintf(b, sizeof(b), "Vent  %d km/h %s", (int)lroundf(meteo.vent), dirNom(meteo.dirVent));
                             if (meteo.rafale >= 0) snprintf(b + strlen(b), sizeof(b) - strlen(b), " \xC2\xB7 rafales %d", (int)lroundf(meteo.rafale));
                             text(C2 + 16, y, b, 1, C_TEXTE); y += 20; }
      static const char *JC[] = {"Dim.", "Lun.", "Mar.", "Mer.", "Jeu.", "Ven.", "Sam."};
      for (int i = 0; i < 3; i++) {                    // trois jours
        int x = C2 + 8 + i * 84, y0 = 236;
        textC(x, y0, 80, 18, i == 0 ? "Auj." : i == 1 ? "Dem." : JC[(lt.tm_wday + 2) % 7], 1, C_GRIS);
        wxIcone(x + 40, y0 + 36, 30, meteo.code[i], true);
        snprintf(b, sizeof(b), "%d° / %d°", (int)lroundf(meteo.tMin[i]), (int)lroundf(meteo.tMax[i])); textC(x, y0 + 58, 80, 18, b, 1, C_TEXTE);
      }
      snprintf(b, sizeof(b), "mise à jour il y a %lu min", (unsigned long)((millis() - meteo.quand) / 60000)); textC(C2, 322, W2, 18, b, 1, C_GRIS);
    } else textC(C2, 140, W2, 30, WiFi.status() == WL_CONNECTED ? (meteoEnCours ? "Lecture en cours…" : "Pas encore reçue") : "Pas de Wi-Fi", 2, C_GRIS);
  }
  btn(C2 + 12, 346, 118, 40, "Commune…", B_VILLE);
  btn(C2 + 136, 346, 114, 40, "Actualiser", B_METEO_MAJ, false, false, meteoEnCours || WiFi.status() != WL_CONNECTED);
  // -- colonne 3 : marées puis agenda
  if (drawDynamic()) {
    text(C3 + 14, 54, "Marées", 2, C_AMBRE);
    int y = 84;
    if (nMarees) {
      float hNow = lt.tm_hour + lt.tm_min / 60.0f + (lt.tm_yday != mareeJour ? 24 : 0);
      int c[2], nc = 0;
      for (int i = 0; i < nMarees && nc < 2; i++) if (marees[i].pm && marees[i].h >= hNow - 6 && marees[i].coef > 0) c[nc++] = marees[i].coef;
      if (nc) { if (nc == 2) snprintf(b, sizeof(b), "Coefficient %d \xC2\xB7 %d", c[0], c[1]); else snprintf(b, sizeof(b), "Coefficient %d", c[0]);
                text(C3 + 16, y, b, 1, c[0] >= 100 ? RGB(0xFF9A6A) : c[0] >= 70 ? RGB(0xFFD34D) : C_GRIS); y += 20; }
      int k = 0;
      for (int i = 0; i < nMarees && k < 4; i++) {
        const Maree &m = marees[i]; if (m.h < hNow) continue;
        int mn = (int)lroundf(m.h * 60) % 1440; char hs[8]; snprintf(hs, sizeof(hs), "%+.1f", m.haut); for (char *q = hs; *q; q++) if (*q == '.') *q = ',';
        snprintf(b, sizeof(b), "%s  %02d:%02d   %s m", m.pm ? "Pleine mer" : "Basse mer", mn / 60, mn % 60, hs);
        text(C3 + 16, y, b, 1, m.pm ? RGB(0x7FD3F0) : RGB(0x5C8FB8)); y += 20; k++;
      }
    } else { text(C3 + 16, y, "Pas encore reçues", 1, C_GRIS); y += 20; }
    if (AGENDA_ACTIF) fillRectA(C3 + 12, 188, W3 - 24, 1, RGB(0x3A3F47), 200);
    if (AGENDA_ACTIF) text(C3 + 14, 196, "Agenda du jour", 2, C_AMBRE);
    String it[6]; int n = AGENDA_ACTIF ? agendaItems(it, 6) : 0; y = 226;
    if (!AGENDA_ACTIF) { }
    else if (!AGENDA_URL[0]) text(C3 + 16, y, "AGENDA_URL absent de secrets.h", 1, C_GRIS);
    else if (!n) text(C3 + 16, y, agOk ? "Plus rien aujourd'hui" : (agendaEnCours ? "Lecture en cours…" : "Pas encore lu"), 1, C_GRIS);
    for (int i = 0; i < n && y < 330; i++) {
      int tab = it[i].indexOf('\t');
      String h = tab >= 0 ? it[i].substring(0, tab) : String(""), t = tab >= 0 ? it[i].substring(tab + 1) : it[i];
      text(C3 + 16, y, h.c_str(), 1, C_AMBRE);
      snprintf(b, sizeof(b), "%s", t.c_str()); while (textWidth(b, 1) > W3 - 36 && strlen(b) > 4) { b[strlen(b) - 4] = 0; strcat(b, "…"); }
      text(C3 + 16, y + 17, b, 1, C_TEXTE); y += 38;
    }
  }
  if (AGENDA_ACTIF) btn(C3 + 12, 346, W3 - 24, 40, "Actualiser l'agenda", B_AGENDA_MAJ, false, false, !AGENDA_URL[0] || agendaEnCours || WiFi.status() != WL_CONNECTED);
  btn(8, 404, 250, 44, "Graphiques", B_GRAPHE);
  btn(596, 404, 196, 44, "Retour", B_BACK);
}

// ---- graphiques : pression, humidité, vent (et rafales), hauteur d'eau avec les coefficients,
// sur les 3, 6, 12 ou 24 dernières heures (valeurs horaires Open-Meteo d'hier 00:00 à maintenant)
static int grFenetre = 24;
static float grCurseur = NAN;          // curseur vertical : heures avant maintenant (NAN : pas de curseur)
static const int GR_X0 = 190, GR_X1 = 778, GR_Y0 = 52, GR_Y1 = 52 + 3 * 84 + 70;
static void grLigne(float x0, float y0, float x1, float y1, uint16_t c) {
  float dx = x1 - x0, dy = y1 - y0; int n = (int)ceilf(fmaxf(fabsf(dx), fabsf(dy))); if (n < 1) n = 1;
  for (int i = 0; i <= n; i++) fillRectA((int)(x0 + dx * i / n), (int)(y0 + dy * i / n) - 1, 2, 3, c, 255);
}
static float grVal(const float *v, int n, float t) {   // valeur interpolée à l'instant t (heures depuis hier 00:00)
  int i = (int)floorf(t); float f = t - i;
  if (i < 0 || i >= n) return NAN;
  if (i + 1 >= n || isnan(v[i + 1])) return v[i];
  if (isnan(v[i])) return v[i + 1];
  return v[i] + (v[i + 1] - v[i]) * f;
}
static void drawGraphePage() {
  char b[96];
  snprintf(b, sizeof(b), "Évolution sur %d h", grFenetre); drawHeader(b);
  lcdFrame(6, 44, 788, 354);
  time_t now = time(nullptr); struct tm lt; localtime_r(&now, &lt);
  float base = graphe.jour == lt.tm_yday ? 24 : 48;    // index de « aujourd'hui 00:00 »
  float tN = base + lt.tm_hour + lt.tm_min / 60.0f, t0 = tN - grFenetre;
  const int PX0 = GR_X0, PX1 = GR_X1;
  bool curOn = !isnan(grCurseur);
  float tC = curOn ? tN - fminf(fmaxf(grCurseur, 0), grFenetre) : tN;   // instant lu à gauche
  auto X = [&](float t) { return PX0 + (t - t0) * (PX1 - PX0) / grFenetre; };
  if (drawDynamic()) {
    if (!graphe.ok) {
      textC(6, 180, 788, 40, WiFi.status() != WL_CONNECTED ? "Pas de Wi-Fi" : grapheEnCours ? "Lecture des données…" : "Données pas encore reçues", 3, C_GRIS);
    } else {
      struct Serie { const char *nom, *unite; const float *v; const float *v2; int n; uint16_t c; int dec; };
      Serie S[4] = {{"Pression", "hPa", graphe.p, nullptr, graphe.n, RGB(0xFFB224), 0},
                    {"Humidité", "%", graphe.h, nullptr, graphe.n, RGB(0x7FD3F0), 0},
                    {"Vent", "km/h", graphe.v, graphe.r, graphe.n, RGB(0x8FD18F), 0},
                    {"Mer", "m", graphe.mer, nullptr, graphe.nm, RGB(0x5C8FB8), 1}};
      for (int k = 0; k < 4; k++) {
        const Serie &se = S[k];
        int y0 = 52 + k * 84, h = 70;
        // échelle : mini / maxi des valeurs visibles (et des rafales pour le vent)
        float mn = 1e9, mx = -1e9;
        for (float t = floorf(t0); t <= tN + 0.01f; t += 0.25f) {
          float a = grVal(se.v, se.n, fmaxf(t, t0)); if (!isnan(a)) { mn = fminf(mn, a); mx = fmaxf(mx, a); }
          if (se.v2) { a = grVal(se.v2, se.n, fmaxf(t, t0)); if (!isnan(a)) { mn = fminf(mn, a); mx = fmaxf(mx, a); } }
        }
        float cur = grVal(se.v, se.n, tC);
        text(16, y0 + 2, se.nom, 2, se.c);
        if (!isnan(cur)) {
          snprintf(b, sizeof(b), se.dec ? "%+.1f %s" : "%.0f %s", cur, se.unite);
          for (char *q = b; *q; q++) if (*q == '.') *q = ',';
          text(16, y0 + 26, b, 2, curOn ? RGB(0xFFFFFF) : RGB(0xF2F2F2));
          float raf = se.v2 ? grVal(se.v2, se.n, tC) : NAN;   // rafales, à droite du vent
          if (!isnan(raf)) { int w = textWidth(b, 2); snprintf(b, sizeof(b), "raf. %.0f", raf); text(16 + w + 8, y0 + 32, b, 1, RGB(0x8FB88F)); }
        }
        if (mn < 1e8) { snprintf(b, sizeof(b), se.dec ? "%.1f … %.1f" : "%.0f … %.0f", mn, mx); for (char *q = b; *q; q++) if (*q == '.') *q = ','; text(16, y0 + 52, b, 1, C_GRIS); }
        fillRectA(PX0, y0, PX1 - PX0, h, RGB(0x0A0D11), 255);
        for (int g = 1; g < 4; g++) fillRectA(PX0, y0 + g * h / 4, PX1 - PX0, 1, RGB(0x1C222A), 255);
        int pas = grFenetre <= 6 ? 1 : grFenetre <= 12 ? 2 : 3;   // traits verticaux aux heures rondes
        for (int hh = (int)ceilf(t0); hh <= (int)tN; hh++) if (((hh % 24) + 24) % pas == 0) fillRectA((int)X(hh), y0, 1, h, RGB(0x1C222A), 255);
        if (mn > 1e8) { textC(PX0, y0, PX1 - PX0, h, "pas de données", 1, C_GRIS); continue; }
        if (mx - mn < (se.dec ? 0.2f : 2)) { float m = (mx + mn) / 2, d = se.dec ? 0.1f : 1; mn = m - d; mx = m + d; }
        float marge = (mx - mn) * 0.1f; mn -= marge; mx += marge;
        auto Y = [&](float a) { return y0 + h - (a - mn) * h / (mx - mn); };
        for (int pass = se.v2 ? 2 : 1; pass >= 1; pass--) {   // rafales (plus pâles) puis la courbe
          const float *v = pass == 2 ? se.v2 : se.v; uint16_t c = pass == 2 ? RGB(0x4F7A4F) : se.c;
          float ts[30]; int nt = 0;                    // début de la fenêtre, heures rondes, maintenant
          ts[nt++] = t0;
          for (int hh = (int)floorf(t0) + 1; hh < tN && nt < 28; hh++) ts[nt++] = hh;
          ts[nt++] = tN;
          float pt = 0, pv = NAN;
          for (int j = 0; j < nt; j++) {
            float a = grVal(v, se.n, ts[j]);
            if (!isnan(a) && !isnan(pv)) grLigne(X(pt), Y(pv), X(ts[j]), Y(a), c);
            pt = ts[j]; pv = a;
          }
          if (!isnan(pv) && pass == 1) { fillRectA((int)X(pt) - 3, (int)Y(pv) - 3, 7, 7, c, 255); }   // point de maintenant
        }
        if (k == 3) {                                  // coefficients des pleines mers visibles
          for (int i = 0; i < nMarees; i++) {
            const Maree &m = marees[i];                 // m.h : heures depuis le jour de mareeJour, 00:00
            float t = base + m.h - (mareeJour == lt.tm_yday ? 0 : 24);
            if (!m.pm || m.coef <= 0 || t < t0 || t > tN) continue;
            float a = grVal(se.v, se.n, t); if (isnan(a)) continue;
            snprintf(b, sizeof(b), "coef %d", m.coef);
            int w = textWidth(b, 1); text((int)X(t) - w / 2, (int)Y(a) + 4, b, 1, RGB(0xFFD34D));
          }
        }
        if (curOn) {                                   // curseur : trait vertical et point sur la courbe
          int xc = (int)X(tC);
          fillRectA(xc - 1, y0, 2, h, RGB(0xFFFFFF), 200);
          float a = grVal(se.v, se.n, tC);
          if (!isnan(a)) { fillRectA(xc - 4, (int)Y(a) - 4, 9, 9, RGB(0xFFFFFF), 255); fillRectA(xc - 2, (int)Y(a) - 2, 5, 5, se.c, 255); }
          if (se.v2) { a = grVal(se.v2, se.n, tC); if (!isnan(a)) fillRectA(xc - 2, (int)Y(a) - 2, 5, 5, RGB(0x4F7A4F), 255); }
        }
      }
      for (int hh = (int)ceilf(t0); hh <= (int)tN; hh++) {   // heures sous le dernier graphique
        int pas = grFenetre <= 6 ? 1 : grFenetre <= 12 ? 2 : 3;
        if (((hh % 24) + 24) % pas) continue;
        snprintf(b, sizeof(b), "%02dh", ((hh % 24) + 24) % 24);
        int w = textWidth(b, 1); text((int)X(hh) - w / 2, 384, b, 1, C_GRIS);
      }
      snprintf(b, sizeof(b), "Open-Meteo, valeurs horaires · lues il y a %lu min", (unsigned long)((millis() - graphe.quand) / 60000));
      text(16, 384, b, 1, RGB(0x6E7682));
      if (curOn) {                                     // heure du curseur, encadrée sous les courbes
        float hc = fmodf(tC, 24); if (hc < 0) hc += 24;
        int hh = (int)hc, mm = (int)roundf((hc - hh) * 60); if (mm == 60) { hh = (hh + 1) % 24; mm = 0; }
        bool hier = tC < base;
        snprintf(b, sizeof(b), "%s%02dh%02d", hier ? "hier " : "", hh, mm);
        int w = textWidth(b, 1) + 12, xc = (int)X(tC);
        int bx = constrain(xc - w / 2, PX0 - 10, PX1 + 10 - w);
        fillRectA(bx, 380, w, 22, RGB(0x3A3F47), 255);
        text(bx + 6, 384, b, 1, RGB(0xFFFFFF));
      }
    }
  }
  static const int FEN[4] = {3, 6, 12, 24};
  for (int i = 0; i < 4; i++) { snprintf(b, sizeof(b), "%d h", FEN[i]); btn(8 + i * 116, 404, 110, 44, b, B_GR_H0 + i, grFenetre == FEN[i]); }
  btn(472, 404, 152, 44, "Actualiser", B_GR_MAJ, false, false, grapheEnCours || WiFi.status() != WL_CONNECTED);
  btn(632, 404, 160, 44, "Retour", B_BACK);
}
static void drawAnalogClock() {
  gMode = 0;
  if (ovQui != 4) {                                   // cadran dessiné une fois (image partagée)
    drawClockFace();
    if (ovPrendre(4)) memcpy(ovBuf, canvas, LCD_W * LCD_H * 2);
  } else memcpy(canvas, ovBuf, LCD_W * LCD_H * 2);
  time_t now = time(nullptr); struct tm lt; localtime_r(&now, &lt);
  char d[24]; static const char *J[] = {"dim.", "lun.", "mar.", "mer.", "jeu.", "ven.", "sam."};
  snprintf(d, sizeof(d), "%s %02d/%02d/%04d", J[lt.tm_wday], lt.tm_mday, lt.tm_mon + 1, lt.tm_year + 1900);
  String ag[AG_MAX]; int nag = AGENDA_ACTIF ? agendaItems(ag, AG_MAX) : 0;
  if (!nag) {
    rrect(CK_X - 92, CK_Y + 62, 184, 40, 8, 0x0B0D10);
    rrectLine(CK_X - 92, CK_Y + 62, 184, 40, 8, 1, RGB(0x3A4048));
    textC(CK_X - 92, CK_Y + 62, 184, 40, d, 2, C_AMBRE2);
  } else {                                             // date + événement du jour (à tour de rôle s'il y en a plusieurs)
    const int BX = CK_X - 94, BY = CK_Y + 36, BW = 188, BH = 92;
    rrect(BX, BY, BW, BH, 8, 0x0B0D10);
    rrectLine(BX, BY, BW, BH, 8, 1, RGB(0x3A4048));
    textC(BX, BY + 2, BW, 28, d, 2, C_AMBRE2);
    fillRectA(BX + 10, BY + 31, BW - 20, 1, RGB(0x2A3038), 255);
    int k = (lt.tm_sec / 4) % nag;
    String e = ag[k], h = e.substring(0, e.indexOf('\t')), ti = e.substring(e.indexOf('\t') + 1);
    if (nag > 1) { char c[12]; snprintf(c, sizeof(c), "   %d/%d", k + 1, nag); h += c; }
    textC(BX, BY + 32, BW, 28, h.c_str(), 2, RGB(0x7FD3F0));
    int room = BW - 14;
    if (textWidth(ti.c_str(), 2) > room) {            // trop long : raccourci proprement (UTF-8 entier)
      while (ti.length() && textWidth((ti + "\xE2\x80\xA6").c_str(), 2) > room) {
        ti.remove(ti.length() - 1);
        while (ti.length() && ((uint8_t)ti[ti.length() - 1] & 0xC0) == 0x80) ti.remove(ti.length() - 1);
        if (ti.length() && ((uint8_t)ti[ti.length() - 1] & 0xC0) == 0xC0) ti.remove(ti.length() - 1);
      }
      ti.trim(); ti += "\xE2\x80\xA6";
    }
    textC(BX, BY + 60, BW, 28, ti.c_str(), 2, RGB(0xF2F2F2));
  }
  float R = CK_R - 26;
  float aS = lt.tm_sec * (float)M_PI / 30;
  float aM = (lt.tm_min + lt.tm_sec / 60.0f) * (float)M_PI / 30;
  float aH = ((lt.tm_hour % 12) + lt.tm_min / 60.0f) * (float)M_PI / 6;
  hand(CK_X + 3, CK_Y + 5, aH, R * 0.55f, 18, 16, 8, RGB(0x050607));   // ombres
  hand(CK_X + 3, CK_Y + 5, aM, R * 0.86f, 20, 12, 5, RGB(0x050607));
  hand(CK_X, CK_Y, aH, R * 0.55f, 18, 16, 8, C_AMBRE);
  hand(CK_X, CK_Y, aM, R * 0.86f, 20, 12, 5, RGB(0xF2F2F2));
  hand(CK_X, CK_Y, aS, R * 0.92f, 44, 4, 2.5f, C_ROUGE);
  discAA(CK_X, CK_Y, 12, C_ROUGE);
  discAA(CK_X, CK_Y, 5, RGB(0x202428));
  drawMeteo();
  nHits = 0;
  addHit(0, 0, LCD_W, LCD_H, B_CLOCK);                                  // n'importe où : retour
}

static uint32_t drawUs = 0, drawUsMax = 0;            // temps de la dernière image et maximum (µs)
static void drawAllInner();
void drawAll() {
  uint32_t t0 = micros();
  drawAllInner();
  drawUs = micros() - t0;
  if (drawUs > drawUsMax) drawUsMax = drawUs;
}
static void drawAllInner() {
  if (!canvas) return;
  if (analogOn) { drawAnalogClock(); lcdFlush(); return; }
  if (!padOpen) padCacheOk = false;
  if (!kbOpen) kbCacheOk = false;
  static bool edCacheOk = false;                     // page assombrie + panneau de l'éditeur
  if (!edOpen || ddOpen) edCacheOk = false;
  if (ovQui != 1) padCacheOk = false;                 // image partagée prise par une autre fenêtre
  if (ovQui != 2) kbCacheOk = false;
  if (ovQui != 3) edCacheOk = false;
  if (padOpen && millis() - padT0 >= PAD_ANIM) {
    if (!padCacheOk) {                               // page + fond du grand pavé, une fois
      drawPageCached();
      if (edOpen) drawEditor();
      if (ovPrendre(1)) { gMode = 1; drawPad(); memcpy(ovBuf, canvas, LCD_W * LCD_H * 2); padCacheOk = true; }
      gMode = 0;
    }
    if (padCacheOk) { memcpy(canvas, ovBuf, LCD_W * LCD_H * 2); gMode = 2; }
    else drawPageCached();
    nHits = 0;
    drawPad();
    gMode = 0;
  } else if (kbOpen && !ddOpen && !dlgOpen && !padOpen && !passerelle) {
    // clavier : le fond (page, fenêtre de modification, touches au repos) est gardé en mémoire ;
    // chaque touche ne redessine que le texte saisi et la touche enfoncée
    if (!kbCacheOk) {
      drawPageCached();
      if (edOpen) drawEditor();
      if (ovPrendre(2)) { gMode = 1; drawKeyboard(); memcpy(ovBuf, canvas, LCD_W * LCD_H * 2); kbCacheOk = true; }
      gMode = 0;
    }
    if (kbCacheOk) { memcpy(canvas, ovBuf, LCD_W * LCD_H * 2); gMode = 2; }
    else { drawPageCached(); if (edOpen) drawEditor(); }
    drawKeyboard();
    gMode = 0;
  } else if (edOpen && !ddOpen) {
    // éditeur d'un canal : le fond (page assombrie, ombre, panneau) est calculé une fois ;
    // chaque appui ne redessine que le contenu de l'éditeur
    if (edCacheOk) memcpy(canvas, ovBuf, LCD_W * LCD_H * 2);
    else {
      drawPageCached();
      floatPanel(ED_X, ED_Y, ED_W, ED_H);
      if (ovPrendre(3)) { memcpy(ovBuf, canvas, LCD_W * LCD_H * 2); edCacheOk = true; }
    }
    drawEditorBody();
    if (clkOpen) drawClockSet();
    if (dlgOpen) drawDialog();
    if (passerelle) drawPasserelle();
  } else {
    drawPageCached();
    if (ddOpen) drawDropList();
    if (edOpen) drawEditor();
    if (kbOpen) drawKeyboard();
    if (clkOpen) drawClockSet();
    if (padOpen) drawPad();
    if (dlgOpen) drawDialog();
    if (passerelle) drawPasserelle();
  }
  lcdFlush();
}

// ---------------------------------------------------------------- actions tactiles
static void edShift(int sg) {               // émission = réception ± écart (refusé hors bande)
  int64_t tx = (int64_t)edMem.rx + sg * (int64_t)edOff * 100;
  if (tx <= 0 || checkFreq((uint32_t)tx)) { setStatus("ÉMISSION HORS BANDE AVEC CET ÉCART", C_ROUGE); return; }
  edMem.tx = (uint32_t)tx; edMem.txNone = false;
}

static void padOk() {
  String s = padTxt; s.trim();
  if (!s.length()) { padOpen = false; return; }
  s.replace(",", ".");
  double v = s.toDouble();
  if (padTarget == 10) {                                // Réglages › Poste : batterie du poste mesurée au voltmètre
    long cv = lround(v * 100.0);
    if (cv == 0) k5BatK = 10000;                       // 0 : étalonnage annulé
    else if (cv < 500 || cv > 900 || k5BatBrutCv <= 0) { setStatus("TENSION DE BATTERIE ENTRE 5,00 ET 9,00 V", C_ROUGE); return; }
    else k5BatK = constrain((int)(cv * 10000L / k5BatBrutCv), 8000, 12000);
    k5BatCv = (int)(((long)k5BatBrutCv * k5BatK + 5000) / 10000); k5BatNouv = true;
    logf("Quansheng : batterie \xC3\xA9talonn\xC3\xA9" "e (facteur %d,%04d) : %d,%02d V.\n", k5BatK / 10000, k5BatK % 10000, k5BatCv / 100, k5BatCv % 100);
    savePrefs(); padOpen = false; padTarget = 0; needDraw = true;
    return;
  }
  if (padTarget == 11) {                                // Réglages › APRS : altitude de la station, au mètre
    long m = lround(v);
    if (m < 0 || m > 5000) { setStatus("ALTITUDE ENTRE 0 ET 5000 M", C_ROUGE); return; }
    aprsAltStation = (int)m; savePrefs();
    padOpen = false; padTarget = 0; needDraw = true;
    return;
  }
  if (padTarget == 9) {                                 // Réglages › Poste : 3,3 V de la carte mesuré
    long mv = v >= 3000 && v <= 3600 ? lround(v) : lround(v * 1000.0);   // « 3297 » (mV) ou « 3.297 » (V)
    if (mv < 3000 || mv > 3600) { setStatus("TENSION ENTRE 3,000 ET 3,600 V", C_ROUGE); return; }
    vRefMv = (int)mv; savePrefs();
    padOpen = false; padTarget = 0; needDraw = true;
    return;
  }
  if (padTarget >= 5 && padTarget <= 8) {               // CTCSS : 0 = aucun, sinon un ton normalisé
    int d = (int)lround(v * 10);
    uint16_t ton = 0;
    if (d != 0) {
      if (d < CTCSS[0] || d > CTCSS[49]) { setStatus("CTCSS ENTRE 67,0 ET 254,1 HZ (0 = AUCUN)", C_ROUGE); return; }
      int k = 0;
      for (int i = 1; i < 50; i++) if (abs(CTCSS[i] - d) < abs(CTCSS[k] - d)) k = i;
      if (CTCSS[k] != d) {
        char m[64]; sprintf(m, "TON NON NORMALIS\xC3\x89 : LE PLUS PROCHE EST %u,%u HZ", CTCSS[k] / 10, CTCSS[k] % 10);
        setStatus(m, C_ROUGE); return;
      }
      ton = CTCSS[k];
    }
    if (padTarget == 5) { form.tx = ton; changed(); }
    else if (padTarget == 6) { form.rx = ton; changed(); }
    else if (padTarget == 7) edMem.txtone = ton;
    else edMem.rxtone = ton;
    padOpen = false; padTarget = 0;
    return;
  }
  if (padTarget == 4) {                                 // canal : écart relais (kHz)
    long k = llround(v * 1000.0);
    if (k <= 0 || k >= 100000) { setStatus("ÉCART RELAIS ENTRE 0,001 ET 99,999 MHZ", C_ROUGE); return; }
    edOff = (uint32_t)k;
    if (!edMem.txNone && edMem.tx != edMem.rx) edShift(edMem.tx > edMem.rx ? +1 : -1);
    padOpen = false; padTarget = 0;
    return;
  }
  uint32_t f = (uint32_t)llround(v * 100000.0);
  const char *e = checkFreq(f);
  if (e) { setStatus(String("FRÉQUENCE ") + e, C_ROUGE); return; }
  if (padTarget == 1) { splitTx = f; changed(); }      // SPLIT : fréquence d'émission
  else if (padTarget == 2) {                            // canal : réception (l'écart d'émission est gardé)
    int64_t tx = (int64_t)edMem.tx - edMem.rx + f;
    edMem.tx = (!edMem.txNone && tx > 0 && !checkFreq((uint32_t)tx)) ? (uint32_t)tx : f;
    edMem.rx = f;
  } else if (padTarget == 3) { edMem.tx = f; edMem.txNone = false; }
  else applyTuned(form.f, f);
  if (!hamBand(f)) setStatus("HORS BANDE AMATEUR (144-146 / 430-440 MHZ)", C_ROUGE);
  else if (!padTarget && !splitOn && !hamBand(txFreq(form))) {   // l'écart du relais fait sortir l'émission de la bande
    char ft[16]; fmtMhz(txFreq(form), ft); ft[9] = 0;
    setStatus(String("\x01\xC3\x89mission hors bande : TX ") + ft + " (d\xC3\xA9" "calage " + (form.sftd == 1 ? "+" : "\xE2\x88\x92") + String(form.off / 1000) + "," + String(form.off % 1000 + 1000).substring(1) + " MHz) : mettre en simplex ou changer le sens", C_ROUGE);
  }
  padOpen = false;
  padTarget = 0;
  selDigit = -1;
}

static void actionInner(int id);
void drawAll();
static void action(int id) {
  bool wasBusy = busy();
  actionInner(id);
  if (!wasBusy && busy()) { needDraw = false; drawAll(); }   // l'écran (ex. Split allumé) avant l'envoi
}

// toucher la carte (sans glisser) : station la plus proche du doigt (30 px)
static void carteToucher(int tx, int ty) {
      CProj p = carteProj(); int best = -1; float bd = 30 * 30;
      for (int i = 0; aprsSta && i < aprsNb; i++) {
        if (!aprsSta[i].pos) continue;
        float x, y; carteXY(p, aprsSta[i].lat, aprsSta[i].lon, x, y);
        float d = (x - tx) * (x - tx) + (y - ty) * (y - ty);
        if (d < bd) { bd = d; best = i; }
      }
      if (best < 0) {
        if (aprsSel[0]) setStatus("\x01Sélection effacée", C_GRIS);
        else setStatus("AUCUNE STATION SOUS LE DOIGT", C_AMBRE);
        aprsSel[0] = aprsSel2[0] = 0; return;
      }
      const char *nom = aprsSta[best].nom;
      if (!strcmp(nom, aprsSel)) { aprsSel[0] = aprsSel2[0] = 0; setStatus("\x01Sélection effacée", C_GRIS); return; }
      if (!aprsSel[0] || aprsSel2[0]) {                // 1re station : son chemin jusqu'à moi
        strncpy(aprsSel, nom, sizeof(aprsSel) - 1); aprsSel[sizeof(aprsSel) - 1] = 0; aprsSel2[0] = 0;
        setStatus(String("\x01") + "1 : " + nom + " \xC2\xB7 toucher une 2e station pour la distance entre les deux", C_VERT);
      } else {                                         // 2e station : ligne entre les deux
        strncpy(aprsSel2, nom, sizeof(aprsSel2) - 1); aprsSel2[sizeof(aprsSel2) - 1] = 0;
        setStatus(String("\x01") + "1 : " + aprsSel + "  \xC2\xB7  2 : " + nom, C_VERT);
      }
}

// SSTV : incrustation en bas de l'image à émettre : date, heure, fréquence, mode, puis « 73 QRO de Jean-Luc »
static void sstvTexteImg(int x, int y, const char *str, uint16_t c) {
  const FFont &f = FONT_P; int base = y + f.cap;
  for (const char *p = str; *p;) {
    const FGlyph *g = fglyph(f, nextCp(p));
    if (!g) { x += f.cap / 2; continue; }
    const uint8_t *d = f.data + g->off;
    for (int i = 0; i < g->w * g->h; i++) {
      uint8_t a = (i & 1) ? (d[i >> 1] & 0x0F) : (d[i >> 1] >> 4);
      int px = x + g->xo + i % g->w, py = base + g->yo + i / g->w;
      if (!a || px < 0 || px >= SS_W || py < 0 || py >= SS_H) continue;
      uint16_t &o = sstvTxImg[py * SS_W + px]; int k = a * 17;
      int r = (((c >> 11) & 31) * k + ((o >> 11) & 31) * (255 - k)) / 255;
      int g6 = (((c >> 5) & 63) * k + ((o >> 5) & 63) * (255 - k)) / 255;
      int b = ((c & 31) * k + (o & 31) * (255 - k)) / 255;
      o = (r << 11) | (g6 << 5) | b;
    }
    x += g->adv;
  }
}
static void sstvIncruste() {
  if (!sstvTxImg) return;
  const int HB = 40, hU = constrain(sstvTxH, HB, SS_H), y0 = hU - HB;   // en bas des lignes utiles (240 en Robot)
  for (int y = y0; y < hU; y++)                         // bandeau sombre (image assombrie à 12 %)
    for (int x = 0; x < SS_W; x++) { uint16_t &o = sstvTxImg[y * SS_W + x]; o = ((o >> 3) & 0x18E3); }
  char l1[80];
  String fq = fmtFreq(sstvFreq);
  if (heureConnue()) {
    time_t t = time(nullptr); struct tm lt; localtime_r(&t, &lt);
    snprintf(l1, sizeof(l1), "%02d/%02d/%04d  %02d:%02d  \xC2\xB7  %s  \xC2\xB7  %s", lt.tm_mday, lt.tm_mon + 1, lt.tm_year + 1900,
             lt.tm_hour, lt.tm_min, fq.c_str(), SSTV_MODES[sstvTxMode].nom);
  } else snprintf(l1, sizeof(l1), "%s  \xC2\xB7  %s", fq.c_str(), SSTV_MODES[sstvTxMode].nom);
  const char *l2 = "73 QRO de Jean-Luc";
  sstvTexteImg((SS_W - textWidthF(FONT_P, l1)) / 2, y0 + 4, l1, 0xFFFF);
  sstvTexteImg((SS_W - textWidthF(FONT_P, l2)) / 2, y0 + 22, l2, 0xFE68);   // jaune-orangé
}

// SSTV : lance l'émission de l'image ; si le TOT du poste (menu 9) est trop court, il est d'abord
// porté à SSTV_TOT_S (envoi au poste, environ 15 s) et l'émission part d'elle-même ensuite
static void sstvTxLance() {
  if (sstvTxEtat == 1) { sstvTxStop = true; setStatus("SSTV : ARRÊT DEMANDÉ", C_AMBRE); return; }
  if (sstvTxApres) { sstvTxApres = false; setStatus("SSTV : ÉMISSION ANNULÉE", C_AMBRE); return; }
  if (form.f != sstvFreq) { setStatus("SSTV : ACTIVER D'ABORD LE MODE SSTV (" + fmtFreq(sstvFreq) + ")", C_AMBRE); return; }
  if (busy() || passerelle || txOn || auTxOn || aprsTxPhase || ton1750) { setStatus("SSTV : POSTE OCCUPÉ", C_AMBRE); return; }
  float d = sstvDureeS(sstvTxMode);
  if (radioTotS > 0 && d > radioTotS - 1) {
    if (modele == M_QUANSHENG || d > SSTV_TOT_S - 1) {
      setStatus(String("TOT DU POSTE ") + radioTotS + " S < " + SSTV_MODES[sstvTxMode].nom + " (" + (int)lroundf(d) + " S) : MENU 9 DU POSTE", C_ROUGE);
      return;
    }
    if (sstvTotAvant < 0) { sstvTotAvant = radioTotS; prefs.putInt("sTot", sstvTotAvant); }
    totDemande = SSTV_TOT_S; sstvTxApres = true;
    logf("SSTV : TOT du poste %d s trop court pour %s (%d s), porté à %d s avant l'émission.\n",
         radioTotS, SSTV_MODES[sstvTxMode].nom, (int)lroundf(d), SSTV_TOT_S);
    nextCmd = String("TOT du poste ") + SSTV_TOT_S + " s";
    sendForm();
    setStatus(String("\x01SSTV : TOT DU POSTE PORTÉ À ") + SSTV_TOT_S + " S, L'IMAGE PARTIRA ENSUITE", C_AMBRE);
    return;
  }
  if (sstvTxSrc == 1 && sstvModeIdx < 0) { setStatus("SSTV : AUCUNE IMAGE REÇUE, MIRE ENVOYÉE", C_AMBRE); sstvTxSrc = 0; }
  if (sstvTxSrc == 4 && !sstvPersoOk) { setStatus("SSTV : PAS D'IMAGE ENVOYÉE PAR LA PAGE WEB, CARTE QSL ENVOYÉE", C_AMBRE); sstvTxSrc = 2; }
  if (!sstvTxPrepare()) { setStatus("SSTV : IMAGE INDISPONIBLE", C_ROUGE); return; }
  sstvIncruste();                                      // date, heure, fréquence, « 73 QRO de Jean-Luc »
  setPtt(true);
  if (!txOn) return;
  sstvTxStop = false; sstvTxLigne = 0; sstvTxEtat = 1;
  if (xTaskCreatePinnedToCore(sstvTxTache, "sstvTX", 4096, nullptr, 3, nullptr, 0) != pdPASS) {
    sstvTxEtat = 0; setPtt(false); setStatus("SSTV : MÉMOIRE INSUFFISANTE", C_ROUGE); return;
  }
  logf("SSTV émis : %s, %s (%d s).\n", SSTV_MODES[sstvTxMode].nom, SSTV_SOURCES[sstvTxSrc], (int)lroundf(d));
}

static void actionInner(int id) {
  if (analogOn) { analogOn = false; return; }          // un appui : retour à l'heure numérique
  if (id == B_CLOCK) return;                           // l'appui long est traité dans la boucle tactile
  if (passerelle) { if (id == B_PASS_STOP) setPasserelle(false); return; }
  if (id == B_DD_CTX) { padOpen = true; padTarget = 5; padTxt = ""; padT0 = millis(); return; }   // CTCSS : saisie au pavé
  if (id >= B_DEP_L0 && id < B_DEP_L0 + 30) {        // ligne de la liste des départements : ses indicatifs
    int k = id - B_DEP_L0, n = 0;
    for (int d = 0; d < DEP_NB; d++) if (depCompte[d]) n++;
    if (k < n && k < 30) { depListeDe = depLegende[k]; page = P_DEPLIST; needDraw = true; }
    return;
  }
  if (id >= B_APRS_L0 && id < B_APRS_L0 + 13 && aprsSta) {   // ligne de la liste : chemin sur la carte
    int ord[APRS_NSTA]; int n = aprsNb;
    for (int i = 0; i < n; i++) ord[i] = i;
    std::sort(ord, ord + n, [](int a, int b) { return aprsSta[a].ms > aprsSta[b].ms; });
    int r = aprsHaut + id - B_APRS_L0;
    if (r < n) { strncpy(ficheNom, aprsSta[ord[r]].nom, sizeof(ficheNom) - 1); ficheNom[sizeof(ficheNom) - 1] = 0; page = P_FICHE; }   // fiche : télémesure…
    needDraw = true; return;
  }
  if (id >= B_RG_M && id < B_RG_M + RG_N) { reglagePas(id - B_RG_M, -1); needDraw = true; return; }
  if (id >= B_RG_P && id < B_RG_P + RG_N) { reglagePas(id - B_RG_P, +1); needDraw = true; return; }
  if (id >= B_AU_F && id < B_AU_F + AU_NT) { auTon(AU_TONS[id - B_AU_F], auNiveau); needDraw = true; return; }
  if (id == B_CALL) { kbOpen = true; kbCible = 1; kbTxt = gCall; kbTxt.toUpperCase(); return; }
  if (id == B_LOC) { kbOpen = true; kbCible = 2; kbTxt = gLoc; kbTxt.toUpperCase(); return; }
  if (id == B_VILLE) { kbOpen = true; kbCible = 3; kbTxt = villeSaisie; kbTxt.toUpperCase(); return; }
  if (id == B_VILLE_AUTO) {                            // retour à la recherche automatique par le locator
    villeSaisie[0] = 0;
    { float la, lo; if (locVersPos(gLoc, la, lo)) meteoPosition(la, lo, true); }
    savePrefs(); villeNote("recherche de la ville…"); return;
  }
  if (id == B_DD_CRX) { padOpen = true; padTarget = 6; padTxt = ""; padT0 = millis(); return; }
  if (clkOpen) {                                       // réglage de l'horloge
    if (id >= B_CLK_UP && id < B_CLK_UP + 6) clkPas(id - B_CLK_UP, +1);
    else if (id >= B_CLK_DN && id < B_CLK_DN + 6) clkPas(id - B_CLK_DN, -1);
    else if (id == B_CLK_OK) clkValider();
    else if (id == B_CLK_CANCEL) clkOpen = false;
    return;
  }
  if (id == B_CLK_SET) { clkOuvrir(); return; }
  if (id == B_CLK_NTP) {
    if (WiFi.status() != WL_CONNECTED) { setStatus("NTP : WI-FI NON CONNECTÉ", C_AMBRE); return; }
    horlogeReseau();                                   // relance l'heure réseau ; l'horloge I2C suit
    setStatus("MISE À L'HEURE PAR INTERNET (NTP) DEMANDÉE…");
    return;
  }
  if (dlgOpen) {
    if (id == B_DLG_YES) {
      dlgOpen = false;
      if (dlgAction == DA_DEL_MEM && memSel >= 0) {
        logf("Mémoire effacée : canal %d\n", memSel);
        mems[memSel] = Mem(); saveMems(); buildMemList(); markCh(memSel); memSel = -1;
        setStatus("CANAL EFFACÉ : ÉCRITURE DANS LE POSTE");
      } else if (dlgAction == DA_READCH) startJob(J_READCH);
      else if (dlgAction == DA_WRITECH) { memcpy(jobMems, mems, sizeof(mems)); startJob(J_WRITECH); }
    } else if (id == B_DLG_NO) dlgOpen = false;
    needDraw = true;
    return;
  }
  if (padOpen) {
    if (id >= B_PADKEY && id < B_PADKEY + 128) {
      char c = id - B_PADKEY;
      if (padTxt.length() < 9 && !(c == '.' && padTxt.indexOf('.') >= 0)) padTxt += c;
    } else if (id == B_PAD_BS) { if (padTxt.length()) padTxt.remove(padTxt.length() - 1); }
    else if (id == B_PAD_OK) padOk();
    else if (id == B_PAD_CANCEL) { padOpen = false; padTarget = 0; }
    needDraw = true;
    return;
  }
  if (kbOpen) {                                       // clavier du nom
    int lmax = kbLmax();
    if (id >= B_KBKEY && id < B_KBKEY + 128) { if ((int)kbTxt.length() < lmax) kbTxt += (char)(id - B_KBKEY); }
    else if (id == B_KB_MIN) kbMin = !kbMin;
    else if (id == B_KB_SYM) kbSym = !kbSym;
    else if (id == B_KB_SPACE) { if ((int)kbTxt.length() < lmax && (!kbCible || kbCible >= 3) && kbCible != 9) kbTxt += ' '; }
    else if (id == B_KB_OK && (kbCible == 4 || kbCible == 5)) {   // Wi-Fi : enregistré puis reconnexion
      if (kbCible == 4) { kbTxt.trim(); strncpy(gWifiSsid, kbTxt.c_str(), sizeof(gWifiSsid) - 1); gWifiSsid[sizeof(gWifiSsid) - 1] = 0; prefs.putString("wSsid", gWifiSsid); }
      else { strncpy(gWifiPass, kbTxt.c_str(), sizeof(gWifiPass) - 1); gWifiPass[sizeof(gWifiPass) - 1] = 0; prefs.putString("wPass", gWifiPass); }
      kbTxt = ""; kbOpen = false; kbCible = 0; kbMin = kbSym = false;
      logf("Wi-Fi : nouveaux identifiants enregistrés, reconnexion.\n");
      wifiRelance();
      setStatus("\x01OK : Wi-Fi enregistré", C_VERT);
    } else if (id == B_KB_OK && kbCible == 6) {          // message RTTY choisi (vide : appel CQ automatique)
      int s = rttySel < 0 ? 2 : rttySel;
      kbTxt.trim(); kbTxt.toUpperCase(); strncpy(rttyMsgs[s], kbTxt.c_str(), 120); rttyMsgs[s][120] = 0;
      const char *cle[3] = {"rM0", "rM1", "rM2"}; prefs.putString(cle[s], rttyMsgs[s]); kbOpen = false; kbCible = 0;
    } else if (id == B_KB_OK && kbCible == 8) {          // message APRS (commentaire de la balise ou message adressé)
      kbTxt.trim(); for (char &c : kbTxt) if (c == '|' || c == '~' || c == '{') c = ' ';   // caractères interdits en APRS
      strncpy(aprsMsg, kbTxt.c_str(), 67); aprsMsg[67] = 0; prefs.putString("aMsg", aprsMsg); kbOpen = false; kbCible = 0; kbMin = kbSym = false;
    } else if (id == B_KB_OK && kbCible == 9) {          // destinataire du message APRS (vide : commentaire de la balise)
      kbTxt.trim(); kbTxt.toUpperCase(); strncpy(aprsDest, kbTxt.c_str(), 9); aprsDest[9] = 0; prefs.putString("aDst", aprsDest); kbOpen = false; kbCible = 0;
    } else if (id == B_KB_OK && kbCible == 7) {          // indicatif du correspondant
      kbTxt.trim(); kbTxt.toUpperCase(); strncpy(rttyCorr, kbTxt.c_str(), 10); rttyCorr[10] = 0;
      prefs.putString("rCor", rttyCorr); kbOpen = false; kbCible = 0;
    }
    else if (id == B_KB_BS) { if (kbTxt.length()) kbTxt.remove(kbTxt.length() - 1); }
    else if (id == B_KB_OK && kbCible == 0) { kbTxt.trim(); strncpy(edMem.nom, kbTxt.c_str(), nameLen()); edMem.nom[nameLen()] = 0; kbOpen = false; }
    else if (id == B_KB_OK && kbCible == 1) {
      kbTxt.trim();
      if (!kbTxt.length()) { setStatus("INDICATIF VIDE", C_ROUGE); }
      else { strncpy(gCall, kbTxt.c_str(), sizeof(gCall) - 1); gCall[sizeof(gCall) - 1] = 0; kbOpen = false; kbCible = 0;
             if (ovQui == 4) ovQui = 0;                                      // cadran redessiné avec l'indicatif
             savePrefs(); setStatus("Indicatif enregistré", C_VERT); }
    } else if (id == B_KB_OK && kbCible == 2) {
      char l[12]; float la, lo;
      locNorme(kbTxt.c_str(), l);
      if (!locVersPos(l, la, lo)) setStatus("LOCATOR INVALIDE (EX. IN96FE89MF)", C_ROUGE);
      else { strcpy(gLoc, l); kbOpen = false; kbCible = 0; meteoPosition(la, lo, true); savePrefs(); villeNote("recherche de la ville…");
             char m[64]; snprintf(m, sizeof(m), "Locator enregistré : %.3f° %s  %.3f° %s", fabsf(la), la < 0 ? "S" : "N", fabsf(lo), lo < 0 ? "O" : "E"); setStatus(m, C_VERT); }
    } else if (id == B_KB_OK && kbCible == 3) {
      kbTxt.trim();
      String t = kbTxt; t.toLowerCase();                 // « ARS-EN-RE » → « Ars-en-re » (la casse n'importe pas)
      for (int i = 0; i < (int)t.length(); i++) if (i == 0 || t[i - 1] == ' ' || t[i - 1] == '-') t.setCharAt(i, toupper(t[i]));
      for (const char *m : {"De", "Des", "Du", "La", "Le", "Les", "En", "Sur", "Sous", "Et", "Aux"})   // petits mots en minuscules
        for (const char *sep : {" ", "-"}) {
          String a = String(sep) + m + sep, b = a; b.toLowerCase(); t.replace(a.c_str(), b.c_str());
        }
      strncpy(villeSaisie, t.c_str(), sizeof(villeSaisie) - 1); villeSaisie[sizeof(villeSaisie) - 1] = 0;
      kbOpen = false; kbCible = 0;
      { float la, lo; if (locVersPos(gLoc, la, lo)) meteoPosition(la, lo, true); }
      savePrefs(); villeNote(villeSaisie[0] ? "recherche de la commune…" : "recherche de la ville…");
    } else if (id == B_KB_CANCEL) { kbOpen = false; kbCible = 0; kbMin = kbSym = false; kbTxt = ""; }
    needDraw = true;
    return;
  }
  if (edOpen) {                                       // éditeur de canal
    switch (id) {
      case B_ED_NOM: kbOpen = true; kbCible = 0; kbTxt = edMem.nom; break;
      case B_ED_RX: padOpen = true; padTarget = 2; padTxt = ""; padT0 = millis() - PAD_ANIM; break;
      case B_ED_TX: padOpen = true; padTarget = 3; padTxt = ""; padT0 = millis() - PAD_ANIM; break;
      case B_ED_SIMPLEX: edMem.tx = edMem.rx; edMem.txNone = false; break;
      case B_ED_SHM: edShift(-1); break;
      case B_ED_SHP: edShift(+1); break;
      case B_ED_OFF: padOpen = true; padTarget = 4; padTxt = ""; padT0 = millis() - PAD_ANIM; break;
      case B_ED_RXONLY: edMem.txNone = !edMem.txNone; if (!edMem.txNone && !edMem.tx) edMem.tx = edMem.rx; break;
      case B_ED_TXV: padOpen = true; padTarget = 7; padTxt = ""; padT0 = millis(); break;
      case B_ED_RXV: padOpen = true; padTarget = 8; padTxt = ""; padT0 = millis(); break;
      case B_ED_TXL: edMem.txtone = toneStep(edMem.txtone, -1); break;
      case B_ED_TXR: edMem.txtone = toneStep(edMem.txtone, +1); break;
      case B_ED_RXL: edMem.rxtone = toneStep(edMem.rxtone, -1); break;
      case B_ED_RXR: edMem.rxtone = toneStep(edMem.rxtone, +1); break;
      case B_ED_HIGH: edMem.low = false; break;
      case B_ED_LOW: edMem.low = true; break;
      case B_ED_WFM: edMem.narrow = false; break;
      case B_ED_NFM: edMem.narrow = true; break;
      case B_ED_SCAN: edMem.scan = !edMem.scan; break;
      case B_ED_OK: editorOk(); break;
      case B_ED_CANCEL: edOpen = false; break;
    }
    needDraw = true;
    return;
  }
  if (ddOpen) {                                       // liste déroulante ouverte
    if (id >= B_DDOPT && id < B_DDOPT + 10) ddSelect(id - B_DDOPT);
    else ddOpen = 0;
    needDraw = true;
    return;
  }
  if (satBouton(id)) { needDraw = true; return; }
  if (specBouton(id)) { needDraw = true; return; }      // analyseur de spectre (k5spectre.h)
  if (rfBouton(id)) { needDraw = true; return; }        // gain et AGC du poste (k5page.h)
  if (ft8Bouton(id)) { needDraw = true; return; }       // FT8 (ft8.h)       // mode SAT (k5sat.h)
  bool b = busy();
  switch (id) {
    case B_DD_OFF: case B_DD_STEP: case B_DD_POW: case B_DD_MOD: ddOpen = id; break;
    case B_RELM: if (!splitOn) { form.sftd = form.sftd == 2 ? 0 : 2; suggestOffset(); changed(); } break;
    case B_RELP: if (!splitOn) { form.sftd = form.sftd == 1 ? 0 : 1; suggestOffset(); changed(); } break;
    case B_OUTILS: page = P_OUTILS; break;
    case B_DD_SQL: ddOpen = id; break;
    case B_DD_MODELE: case B_DD_VIT: ddOpen = id; break;
    case B_CONNECT: if (!b) doConnect(); break;
    case B_PTT: if (!pttQuitteMode()) setPtt(!txOn); break;
    case B_PASS: if (!b) setPasserelle(true); break;
    case B_SPLIT:
      if (b) break;
      if (invOn) { setStatus("DÉSACTIVEZ D'ABORD INV", C_AMBRE); break; }
      if (!splitOn) {
        if (!splitTx || !inBand(splitTx)) {           // émission proposée : l'autre bande
          int o = 1 - bandOf(form);
          splitTx = haveBand[o] ? bandMem[o].f : txFreq(form);
        }
        const char *e = checkFreq(form.f);
        if (!e) e = checkFreq(splitTx);
        if (e) { setStatus(String("SPLIT : FRÉQUENCE ") + e, C_ROUGE); break; }
        sentVer = formVer; autoAt = 0;
        splitOn = true;                                 // pour l'affichage pendant l'envoi
        startSplit(1);
      } else { splitOn = false; startSplit(2); }      // bouton éteint avant l'envoi
      break;
    case B_SPLITTX: padOpen = true; padTarget = 1; padTxt = ""; padT0 = millis(); break;
    case B_APRS: if (!aprsMode) { aprsModeBascule(); if (!aprsMode) break; } page = P_APRS; break;   // ouvre la page et passe en mode APRS
    case B_AU_TX: auEmission(!auTxOn); break;
    case B_AU_PTT: if (!auTxOn) auAvecPtt = !auAvecPtt; else setStatus("ARRÊTER L'ÉMISSION D'ABORD", C_AMBRE); break;
    case B_AU_MOINS: auTon(auFreq, max(5, auNiveau - 5)); break;
    case B_AU_PLUS: auTon(auFreq, min(100, auNiveau + 5)); break;
    case B_RTTY: if (!rttyMode) { rttyModeBascule(); if (!rttyMode) break; } page = P_RTTY; break;   // ouvre la page et passe en mode RTTY
    case B_RTTY_TX: rttyTxLance(); break;
    case B_METEO: page = P_METEO; break;
    case B_GRAPHE: page = P_GRAPHE; grCurseur = NAN; grapheDemande(); break;
    case B_GR_MAJ: grapheDemande(true); break;
    case B_GR_H0: grFenetre = 3; grCurseur = NAN; break;
    case B_GR_H1: grFenetre = 6; grCurseur = NAN; break;
    case B_GR_H2: grFenetre = 12; grCurseur = NAN; break;
    case B_GR_H3: grFenetre = 24; grCurseur = NAN; break;
    case B_METEO_MAJ: meteo.ok = false; meteoEssai = 0; meteoBoucle(true); break;   // nouvelle prévision tout de suite
    case B_AGENDA_MAJ: if (AGENDA_ACTIF) { agOk = false; agEssai = 0; agendaBoucle(); } break;
    case B_METEO_HOR: analogOn = true; break;
    case B_RTTY_CFG:
      if (rttyTxEtat == 1) break;
      rttyCfgApplique((rttyCfg + 1) % RTTY_NCFG); prefs.putInt("rCfg", rttyCfg);
      logf("RTTY : configuration %s.\n", RTTY_CFG[rttyCfg].nom);
      break;
    case B_SSTV_BAL: {                                 // balise SSTV : arrêt, 10, 15, 30, 60 min
      static const int V[5] = {0, 10, 15, 30, 60};
      int k = 0; while (k < 5 && V[k] != sstvBalMin) k++;
      sstvBalMin = V[(k + 1) % 5]; sstvBalT = millis(); savePrefs();
      logf("Balise SSTV : %s.\n", sstvBalMin ? (String(sstvBalMin) + " min").c_str() : "arrêtée");
      break; }
    case B_RTTY_EFF: rttyEfface(); rttyNbCar = 0; break;
    case B_RTTY_MSG:                                   // modifier le message choisi (CQ choisi : « Divers »)
      if (rttySel < 0) rttySel = 2;
      kbOpen = true; kbCible = 6; kbTxt = rttyMsgs[rttySel]; kbTxt.toUpperCase(); return;
    case B_RTTY_S0: case B_RTTY_S1: case B_RTTY_S2: case B_RTTY_S3:
      if (rttyTxEtat == 1) { setStatus("RTTY : \xC3\x89MISSION EN COURS (VFO POUR ARR\xC3\x8ATER)", C_AMBRE); break; }
      rttySel = id - B_RTTY_S0 - 1; prefs.putInt("rSel", rttySel);
      rttyTxLance(); break;                                   // émission immédiate du message choisi
    case B_RTTY_COR: kbOpen = true; kbCible = 7; kbTxt = rttyCorr; return;
    case B_RTTY_FREQ:
      if (busy() || rttyTxEtat == 1) break;
      rttyFreq = rttyFreq == 14460000 ? 43360000 : 14460000;
      prefs.putUInt("rFrq", rttyFreq);
      logf("RTTY : fréquence %s.\n", fmtFreq(rttyFreq).c_str());
      if (rttyMode) { form.f = rttyFreq; formVer++; nextCmd = String("Mode RTTY  \xC2\xB7  ") + fmtFreq(rttyFreq); sendForm(); savePrefs(); }
      break;
    case B_RG_VREF: padOpen = true; padTarget = 9; padTxt = ""; padT0 = millis(); break;
    case B_RG_ALT: padOpen = true; padTarget = 11; padTxt = ""; padT0 = millis(); break;
    case B_RG_VBAT:
      if (modele != M_QUANSHENG || k5BatBrutCv <= 0) { setStatus("BATTERIE : TENSION PAS ENCORE LUE (QUANSHENG)", C_AMBRE); break; }
      padOpen = true; padTarget = 10; padTxt = ""; padT0 = millis(); break;
    case B_RG_T0: case B_RG_T1: case B_RG_T2: case B_RG_T3: reglOnglet = id - B_RG_T0; pageCacheVider(P_REGL); break;   // fond de l'onglet
    case B_RG_IGON: case B_RG_IGBAL: case B_RG_IGRELANCE: case B_RG_IGRAYM: case B_RG_IGRAYP: case B_RG_IGVOIR: igBouton(id); break;
    case B_AFF_OUVRIR: affBouton(id); break;
    case B_PROP: page = P_PROP; break;
    case B_FICHE_SUIVRE: if (ficheNom[0]) { bool s = propBasculer(ficheNom); setStatus(String("\x01SUIVI : ") + ficheNom + (s ? " AJOUT\xC3\x89" "E (PAGE APRS \xE2\x80\xBA SUIVI)" : " RETIR\xC3\x89" "E"), s ? C_VERT : C_AMBRE); } break;
    case B_PROP_LISTE: case B_PROP_RETIRER: case B_PROP_SEUIL: case B_PROP_COURRIEL: case B_PROP_TOUS: case B_PROP_EFFACER: propBouton(id); break;
    case B_RG_WRELANCE: logf("Wi-Fi : reconnexion demand\xC3\xA9" "e.\n"); wifiRelance(); setStatus("Wi-Fi : RECONNEXION\xE2\x80\xA6", C_AMBRE); break;
    case B_RG_WSECRETS:                                // oublie le réseau enregistré : retour à secrets.h
      gWifiSsid[0] = 0; gWifiPass[0] = 0; prefs.remove("wSsid"); prefs.remove("wPass");
      logf("Wi-Fi : r\xC3\xA9seau enregistr\xC3\xA9 oubli\xC3\xA9, retour \xC3\xA0 secrets.h.\n"); wifiRelance();
      setStatus("Wi-Fi : RÉSEAU DE SECRETS.H, RECONNEXION\xE2\x80\xA6", C_AMBRE); break;
    case B_RG_WSSID: kbOpen = true; kbCible = 4; kbTxt = gWifiSsid; return;
    case B_RG_WPASS: kbOpen = true; kbCible = 5; kbTxt = ""; return;
    case B_SSTV: if (!sstvMode) { sstvModeBascule(); if (!sstvMode) break; } page = P_SSTV; break;   // ouvre la page et passe en mode SSTV
    case B_UP: tune(+1); break;
    case B_DOWN: tune(-1); break;
    case B_STEP: if (selDigit >= 0) selDigit = -1; else { stepIdx = (stepIdx + 1) % NB_STEPS; applyStepToRadio(); } savePrefs(); break;
    case B_PAD: padOpen = true; padTxt = ""; padT0 = millis(); break;
    case B_VU: case B_LINEA: case B_LINEB:
      if (b) break;
      if ((id == B_LINEA && bandOf(form) == 0) || (id == B_LINEB && bandOf(form) == 1)) break;
      toggleBand(); break;
    case B_INV: doInv(); break;
    case B_SQLM: if (sqlUI > 0) { sqlUI--; changed(); } else if (sqlUI < 0) { sqlUI = 0; changed(); }
      if (sqlUI == 0) setStatus("SQL 0 : SOUFFLE SUR LA LIAISON, BAISSEZ LE VOLUME", C_AMBRE);
      break;
    case B_SQLP: if (sqlUI < 9) { sqlUI = sqlUI < 0 ? 0 : sqlUI + 1; changed(); } break;
    case B_MODE: form.sftd = form.sftd == 0 ? 2 : form.sftd == 2 ? 1 : 0; suggestOffset(); changed(); break;
    case B_OFF: {
      if (!form.sftd) break;
      static const uint32_t PRE[] = {600, 1600, 7600, 9400};
      int i = 0; while (i < 4 && PRE[i] != form.off) i++;
      form.off = PRE[(i + 1) % 4]; changed(); break;
    }
    case B_POW: form.low = !form.low; changed(); break;
    case B_WIDTH: form.narrow = !form.narrow; changed(); break;
    case B_TOMEM: memFromVfo(); break;
    case B_TXL: form.tx = toneStep(form.tx, -1); changed(); break;
    case B_TXR: form.tx = toneStep(form.tx, +1); changed(); break;
    case B_RXL: form.rx = toneStep(form.rx, -1); changed(); break;
    case B_RXR: form.rx = toneStep(form.rx, +1); changed(); break;
    case B_INFO: page = P_INFO; break;
    case B_READ: if (!b) doReadCmd(); break;
    case B_IMPORT: if (!b) { nextCmd = "Import du poste"; page = P_VFO; doReadCmd(); } break;
    case B_WRITE: if (!b) sendForm(); break;
    case B_MEMS: buildMemList(); page = P_MEM; break;
    case B_FICHE_EFFTRK: trkEffaceUn(ficheNom); setStatus(String("\x01Trajet de ") + ficheNom + " effac\xC3\xA9", C_VERT); break;
    case B_FICHE_CARTE:                                // fiche : la station sur la carte (chemin, distance)
      aprsChoisir(ficheNom); aprsSel2[0] = 0; page = P_CARTE;
      setStatus(String("\x01") + "1 : " + aprsSel + " \xC2\xB7 toucher une 2e station sur la carte pour la distance", C_VERT); break;
    case B_BACK:                                       // le mode APRS / SSTV reste actif (RX/TX en sort)
      page = page == P_AUDIO ? P_REGL : page == P_CARTE || page == P_DEPS || page == P_FICHE || page == P_PROP ? P_APRS : page == P_DEPLIST || page == P_DEPCOURBE ? P_DEPS : page == P_GRAPHE ? P_METEO : P_VFO; break;
    case B_APRS_CARTE: carteZoomVers(0, 1, CXC, CYC); page = P_CARTE; break;
    case B_APRS_EFF: {                                 // deux appuis en 3 s : liste vidée, stations retirées des cartes
      static uint32_t t1 = 0;
      if (millis() - t1 > 3000) { t1 = millis(); setStatus("APRS : APPUYER ENCORE SUR EFFACER POUR VIDER LA LISTE ET LES CARTES", C_AMBRE); break; }
      t1 = 0;
      if (solEnCours) { setStatus("APRS : RECHERCHE EN COURS, R\xC3\x89" "ESSAYER DANS UN INSTANT", C_AMBRE); break; }
      int n = aprsNb;
      aprsNb = 0; aprsHaut = 0; aprsSel[0] = aprsSel2[0] = 0; aprsDernier[0] = 0;
      // positions gardées : retirées des deux cartes (France et Départements) ; le cumul par département,
      // les indicatifs (page Indicatifs) restent : la touche Effacer de la page Départements remet tout à zéro
      int np = 0;
      for (int j = 0; depVuX && j < depNVus; j++) if (depVuX[j] != INT16_MIN) { depVuX[j] = depVuY[j] = INT16_MIN; np++; }
      if (np) depPosSale = true;
      trkEfface();                                     // trajets effacés aussi
      aprsSeq++; depVue++;
      logf("APRS : liste vid\xC3\xA9" "e (%d station(s)), %d position(s) retir\xC3\xA9" "e(s) des cartes.\n", n, np);
      setStatus("APRS : LISTE ET CARTES EFFAC\xC3\x89" "ES", C_VERT); break; }
    case B_APRS_DEPS:                                  // stations encore sans département : nouvel essai
      for (int i = 0; aprsSta && i < aprsNb; i++)
        if (aprsSta[i].pos && aprsSta[i].depEtat != 1) { aprsSta[i].depEtat = 0; aprsSta[i].depEssais = 0; }
      page = P_DEPS; break;
    case B_DEP_CARTE: carteZoomVers(0, 1, CXC, CYC); page = P_CARTE; break;   // carte des stations : France entière
    case B_DEP_ZONE: break;
    case B_DL_DEPS: page = P_DEPS; break;
    case B_DEP_COURBE: page = P_DEPCOURBE; break;
    case B_CRB_DUREE:                                  // 10 min › 20 min › 40 min › 24 h › 7 jours › 10 min…
      courbeMin = courbeMin == 10 ? 20 : courbeMin == 20 ? 40 : courbeMin == 40 ? 1440 : courbeMin == 1440 ? 10080 : 10; break;
    case B_DL_HAUT: depListeHaut = max(0, depListeHaut - DL_PARPAGE); break;
    case B_DL_BAS: depListeHaut += DL_PARPAGE; break;
    case B_DEP_TRI: depTri = !depTri; prefs.putInt("depTri", depTri); break;
    case B_DEP_FOND: depFond = (depFond + 1) % 4; prefs.putInt("depFond", depFond); break;                            // traité par les gestes (boucle tactile)
    case B_DEP_MOINS: {                                // palier inférieur (le zoom à deux doigts est continu)
      float z = 1; for (int i = 0; i < 5; i++) if (DEP_ZF[i] < depZF - 0.05f) z = DEP_ZF[i];
      depZF = z; depBorne(); break; }
    case B_DEP_PLUS:
      if (depZF < DEP_ZF[4] - 0.01f) {
        if (depZF <= 1) { float la, lo; if (locVersPos(gLoc, la, lo)) { depCLa = la; depCLo = lo; } }   // vers ma station
        float z = DEP_ZF[4]; for (int i = 4; i >= 0; i--) if (DEP_ZF[i] > depZF + 0.05f) z = DEP_ZF[i];
        depZF = z; depBorne();
      }
      break;
    case B_DEP_ENV:
      if (depCapEtat) break;
      if (WiFi.status() != WL_CONNECTED) { setStatus("COPIE D'\xC3\x89" "CRAN : PAS DE WI-FI", C_AMBRE); break; }
      depCapDrive = true; depCapRempl = false; depCapCible = P_DEPS; depCapEtat = 1; setStatus("COPIE D'\xC3\x89" "CRAN EN COURS\xE2\x80\xA6", C_AMBRE); break;
    case B_DEP_EFF: {                                  // deux appuis en 3 s : tout effacer
      static uint32_t t1 = 0;
      if (millis() - t1 > 3000) { t1 = millis(); setStatus("D\xC3\x89PARTEMENTS : APPUYER ENCORE SUR EFFACER POUR CONFIRMER", C_AMBRE); break; }
      t1 = 0; trkEfface(); memset(depCompte, 0, sizeof(depCompte)); depNVus = 0; prefs.putBytes("depC", depCompte, sizeof(depCompte)); prefs.remove("depH"); depSale = false; depPosSale = false; depListeVer++; courbeEfface(); if (fsOk) LittleFS.remove("/depvus.bin");
      for (int i = 0; aprsSta && i < aprsNb; i++) { aprsSta[i].dep[0] = 0; aprsSta[i].depEtat = 0; aprsSta[i].depEssais = 0; }   // recompter les stations présentes
      logf("APRS : liste des d\xC3\xA9partements re\xC3\xA7us effac\xC3\xA9" "e.\n"); setStatus("D\xC3\x89PARTEMENTS EFFAC\xC3\x89S", C_VERT); break; }
    case B_REGL: page = P_REGL; break;
    case B_REGL_AUDIO: page = P_AUDIO; break;
    case B_SSTV_MM: if (!sstvTxEtat) sstvTxMode = (sstvTxMode + SSTV_NMODES - 1) % SSTV_NMODES; savePrefs(); break;
    case B_SSTV_MP: if (!sstvTxEtat) sstvTxMode = (sstvTxMode + 1) % SSTV_NMODES; savePrefs(); break;
    case B_SSTV_IM: case B_SSTV_IP:
      if (sstvTxEtat == 1) break;
      do sstvTxSrc = (sstvTxSrc + (id == B_SSTV_IP ? 1 : SSTV_NSRC - 1)) % SSTV_NSRC;
      while ((sstvTxSrc == 1 && sstvModeIdx < 0) || (sstvTxSrc == 4 && !sstvPersoOk));   // image absente : sautée
      savePrefs(); break;
    case B_SSTV_TX: sstvVoirRx = false; sstvTxLance(); break;
    case B_SMETRE:
      if (modele == M_QUANSHENG) {
        char m[200];
        if (k5RssiMs && millis() - k5RssiMs < 1500)
          snprintf(m, sizeof(m), "\x01S-m\xC3\xA8tre : %d dBm, bruit %d (%s)", k5RssiDbm + k5Cal(), k5Bruit, k5Bruit < K5_BRUIT_PORTEUSE ? "porteuse" : "pas de porteuse");
        else snprintf(m, sizeof(m), "\x01S-m\xC3\xA8tre : pas de mesure valable (r\xC3\xA9" "cepteur en veille ?)");
        if (k5BatCv > 0) {                             // batterie : tension, charge estimée, courant de charge (brut)
          char b[96]; snprintf(b, sizeof(b), "  \xC2\xB7  batterie %d,%02d V (\xE2\x89\x88 %d %%), courant de charge %d%s", k5BatCv / 100, k5BatCv % 100,
                               k5BatPct(k5BatCv), k5BatI < 0 ? 0 : k5BatI, k5BatI > 0 ? " (en charge)" : " (pas en charge)");
          strncat(m, b, sizeof(m) - strlen(m) - 1);
        }
        setStatus(m, C_GRIS);
        break;
      }
      setStatus("\x01S-m\xC3\xA8tre : le Baofeng UV-5R ne transmet pas son niveau re\xC3\xA7u (Quansheng seulement)", C_GRIS); break;
    case B_SSTV_IMG: if (sstvTxEtat != 1 && sstvEtat != 1) sstvVoirRx = !sstvVoirRx && sstvModeIdx >= 0; break;
    case B_SCAN: {                                     // scan du Quansheng : lancement / arrêt
      const char *e = k5ScanDemander(!k5ScanOn);
      if (e) setStatus(e, C_AMBRE);
      else setStatus(k5ScanOn ? "ARRÊT DU SCAN…" : "SCAN : DEMANDE ENVOYÉE AU POSTE…", C_AMBRE);
      break;
    }
    case B_1750:
      if (ton1750) { ton1750T0 = millis() - T1750_MONTEE - T1750_DUREE; break; }   // 2e appui : arrêt
      if (busy() || passerelle || txOn || auTxOn || aprsTxPhase) {
        setStatus(busy() ? "1750 HZ : ENVOI DU RÉGLAGE AU POSTE EN COURS, RÉESSAYER" : "1750 HZ IMPOSSIBLE : POSTE OCCUPÉ", C_AMBRE);
        logf("1750 Hz refusé (%s).\n", busy() ? "échange avec le poste" : txOn ? "déjà en émission" : "poste occupé");
        break;
      }
      setPtt(true);
      if (!txOn) { logf("1750 Hz : alternat refusé.\n"); break; }
      ton1750 = true; ton1750T0 = millis();
      setStatus("\x01" "1750 Hz : salve en cours", C_ROUGE);
      logf("1750 Hz : salve d'ouverture du relais (%s).\n", fmtFreq(form.f).c_str());
      break;
    case B_SSTV_MODE: if (sstvMode) { sstvModeBascule(); if (!sstvMode) page = P_VFO; } else sstvModeBascule(); break;   // Quitter SSTV
    case B_SSTV_EFF: if (sstvImg && sstvEtat == 0) { memset(sstvImg, 0, SS_W * SS_H * 2); sstvDiag[0] = 0; sstvModeIdx = -1; sstvDebut = 0; } break;
    case B_CARTE_LISTE: page = P_APRS; break;
    case B_APRS_FREQ:
      if (aprsTxPhase) { setStatus("APRS : BALISE EN COURS D'\xC3\x89MISSION, R\xC3\x89" "ESSAYER", C_AMBRE); break; }
      aprsFreq = aprsFreq == 14480000 ? 43250000 : 14480000;
      prefs.putUInt("aFrq", aprsFreq);
      logf("APRS : fr\xC3\xA9quence %s.\n", fmtFreq(aprsFreq).c_str());
      aprsFreqAppliquer = true;                         // le poste est mis sur cette fréquence dès que possible
      break;
    case B_SSTV_FREQ:
      if (busy() || sstvTxEtat == 1 || sstvTxApres) break;
      sstvFreq = sstvFreq == 14450000 ? 43340000 : 14450000;
      prefs.putUInt("sFrq", sstvFreq);
      logf("SSTV : fréquence %s.\n", fmtFreq(sstvFreq).c_str());
      if (sstvMode) { form.f = sstvFreq; formVer++; nextCmd = String("Mode SSTV  \xC2\xB7  ") + fmtFreq(sstvFreq); sendForm(); savePrefs(); }
      break;
    case B_CARTE_DET: carteDetail = !carteDetail; prefs.putBool("cDet", carteDetail); break;
    case B_CARTE_MOINS: if (carteZoom > 0) carteZoomVers(carteZoom - 1, 1, CXC, CYC); else carteZoomVers(0, 1, CXC, CYC); break;
    case B_CARTE_PLUS: if (carteZoom < CARTE_ZMAX) carteZoomVers(carteZoom + 1, 1, CXC, CYC); break;
    case B_APRS_HAUT: aprsHaut = max(0, aprsHaut - 1); break;
    case B_APRS_BAS: aprsHaut++; break;
    case B_CARTE_ZONE: break;                          // traité par les gestes (boucle tactile)
    case B_APRS_AUDIO: page = P_AUDIO; break;
    case B_APRS_MODE: if (aprsMode) { aprsModeBascule(); if (!aprsMode) page = P_VFO; } else aprsModeBascule(); break;   // Quitter APRS
    case B_APRS_RX: aprsRxVoulu = !aprsRxVoulu; savePrefs(); logf("Réception APRS %s.\n", aprsRxVoulu ? "en marche" : "arrêtée"); break;
    case B_APRS_BAL: {
      int k = 0; for (int i = 0; i < 5; i++) if (APRS_BAL[i] == aprsBalMin) k = i;
      aprsBalMin = APRS_BAL[(k + 1) % 5];
      aprsProchaine = millis() + 60000UL;              // première balise une minute après le réglage
      savePrefs(); break; }
    case B_APRS_TX: if (aprsTxPhase == 0) { aprsTxMsgDemande = false; aprsTxDemande = true; } break;
    case B_APRS_MSG: kbOpen = true; kbCible = 8; kbTxt = aprsMsg; kbMin = true; return;
    case B_APRS_DEST:
      kbOpen = true; kbCible = 9; kbTxt = aprsDest;
      if (!kbTxt.length() && aprsRecuDe[0]) kbTxt = aprsRecuDe;   // proposé : l'auteur du dernier message reçu
      return;
    case B_APRS_PUIS:                                  // puissance en mode APRS : haute / basse
      if (aprsTxPhase) { setStatus("APRS : BALISE EN COURS D'\xC3\x89MISSION, R\xC3\x89" "ESSAYER", C_AMBRE); break; }
      aprsBas = !aprsBas; prefs.putBool("aBas", aprsBas);
      logf("APRS : puissance %s.\n", aprsBas ? "basse (L)" : "haute (H)");
      if (aprsMode) aprsFreqAppliquer = true;          // envoyée au poste dès qu'il est libre
      else setStatus(String("APRS : PUISSANCE ") + (aprsBas ? "BASSE" : "HAUTE") + " (APPLIQU\xC3\x89" "E EN MODE APRS)", C_AMBRE);
      break;
    case B_APRS_ENV:                                   // destinataire : message adressé ; sinon balise avec ce commentaire
      if (aprsTxPhase) break;
      if (aprsDest[0] && !aprsMsg[0]) { setStatus("MESSAGE APRS VIDE", C_AMBRE); break; }
      aprsTxMsgDemande = aprsDest[0] != 0; aprsTxDemande = true; break;
    case B_SLIDER: sliderAt(touchY); break;
    case B_TORADIO: memToRadio(); break;
    case B_TOVFO: if (memSel >= 0 && mems[memSel].used) { memToForm(mems[memSel]); changed(); page = P_VFO;
                    setStatus("CANAL COPIÉ DANS LE VFO"); } break;
    case B_DEL: if (memSel >= 0 && mems[memSel].used)
                  openDialog("EFFACER", "EFFACER LE CANAL " + String(chNum(memSel)) + " " + mems[memSel].nom + " ? IL SERA AUSSI EFFACÉ DANS LE POSTE.", true, DA_DEL_MEM); break;
    case B_RDCH: if (!b) openDialog("LIRE LA RADIO", memN ? "REMPLACER LA LISTE PAR LES CANAUX ENREGISTRÉS DANS LA RADIO ?"
                                                         : "LIRE LES 128 CANAUX DE LA RADIO ?", true, DA_READCH); break;
    case B_WRCH: if (!b) {
        int ns = 0; for (int i = 0; i < NB_CH; i++) ns += mems[i].used && mems[i].scan;
        openDialog("ÉCRIRE DANS LA RADIO", "ÉCRIRE LES " + String(memN) + " MÉMOIRE(S) (" + String(ns) +
                   " DANS LE SCAN) ? LES CANAUX ABSENTS DE LA LISTE SERONT EFFACÉS. SAUVEGARDE AUTOMATIQUE AVANT.", true, DA_WRITECH);
      } break;
    case B_SCANALL: {
      bool all = true; for (int i = 0; i < NB_CH; i++) if (mems[i].used && !mems[i].scan) all = false;
      for (int i = 0; i < NB_CH; i++) if (mems[i].used && mems[i].scan != !all) { mems[i].scan = !all; markCh(i); }
      saveMems(); break;
    }
    default:
      if (id >= B_AFF_0 && id <= B_AFF_7) affBouton(id);   // cases du panneau Affichage des cartes
      else if ((id >= B_PROP_L0 && id < B_PROP_L0 + 12) || (id >= B_PROP_W0 && id < B_PROP_W0 + 9)) propBouton(id);   // suivi
      else if (id >= B_MINIKEY + '0' && id <= B_MINIKEY + '9') {
        padOpen = true; padTxt = String((char)(id - B_MINIKEY)); padT0 = millis();
      } else if (id >= B_DIGIT && id < B_DIGIT + 10) {
        int i = id - B_DIGIT;
        if (!PLACE10[i]) selDigit = -1;                       // 3 derniers chiffres : pas choisi
        else selDigit = selDigit == i ? -1 : i;
      } else if (id >= B_MEMSCAN && id < B_MEMSCAN + NB_CH) {
        int c = id - B_MEMSCAN; mems[c].scan = !mems[c].scan; saveMems(); markCh(c);
      } else if (id >= B_MEMROW && id < B_MEMROW + NB_CH) {
        int c = id - B_MEMROW; memSel = c; holdRow = c; holdT0 = millis();
      }
  }
  needDraw = true;
}

static void pollTouch() {
  static bool wasDown = false;
  static int downId = -1;
  static bool downRep = false;
  static uint32_t tDown = 0, tRep = 0;
  int x, y;
  bool down = touchRead(x, y);
  uint32_t now = millis();
  if (down) { touchY = y; toucheMs = now; }
  // alternat : traité à part, sur n'importe lequel des points posés (un faux point dû à la HF
  // pendant l'émission ne doit pas empêcher le retour en réception)
  {
    static bool pttWas = false;
    bool pttHit = false;
    for (int i = 0; i < nHits && !pttHit; i++) {
      const Hit &h = hits[i];
      if (h.id != B_PTT) continue;
      for (int k = 0; k < gtN; k++)
        if (gtXs[k] >= h.x && gtXs[k] < h.x + h.w && gtYs[k] >= h.y && gtYs[k] < h.y + h.h) { pttHit = true; break; }
    }
    if (!down) pttHit = false;
    if (pttHit && !pttWas) { if (!pttQuitteMode()) setPtt(!txOn); pressedId = B_PTT; needDraw = true; }
    pttWas = pttHit;
  }
  // carte APRS : un doigt glissé = déplacement, deux doigts = zoom, un toucher bref = station
  // départements : glisser déplace la carte (en zoom), un toucher bref centre la vue sur ce point
  {
    static bool dG = false, dBouge = false, dPince = false; static int dX0 = 0, dY0 = 0; static float dLa0 = 0, dLo0 = 0; static uint32_t dTd = 0;
    static float pD0 = 1, pF0 = 1, pLa = 0, pLo = 0;
    bool libre = page == P_DEPS && !padOpen && !dlgOpen && !ddOpen && !edOpen && !kbOpen && !analogOn;
    if (libre && down && !wasDown && x >= DMX0 && x <= DMX1 && y >= DMY0 && y <= DMY1) {
      dG = true; dBouge = dPince = false; depApercu = false; dX0 = x; dY0 = y; dLa0 = depCLa; dLo0 = depCLo; wasDown = down; return;
    }
    if (dG) {
      if (down && libre) {
        if (gtN >= 2) {                                // deux doigts : zoom continu autour de leur milieu
          float dx = gtXs[1] - gtXs[0], dy = gtYs[1] - gtYs[0], d = sqrtf(dx * dx + dy * dy);
          float mx = (gtXs[0] + gtXs[1]) / 2.0f, my = (gtYs[0] + gtYs[1]) / 2.0f;
          if (!dPince) { dPince = dBouge = true; pD0 = fmaxf(d, 20); pF0 = depZF; depVersPos(mx, my, pLa, pLo); }
          if (now - dTd > 25) {
            dTd = now; depApercu = true;
            depZF = constrain(pF0 * d / pD0, 1.0f, DEP_ZF[4]);
            // le point d'abord sous les doigts reste sous leur milieu
            depCLo = pLo - (mx - (DMX0 + DMX1) / 2.0f) / (depK() * depEchelle());
            depCLa = pLa + (my - (DMY0 + DMY1) / 2.0f) / depEchelle();
            depBorne(); needDraw = true;
          }
          wasDown = down; return;
        }
        if (dPince) { wasDown = down; return; }        // après un pincement : pas de glissé parasite
        if (abs(x - dX0) > 8 || abs(y - dY0) > 8) dBouge = true;
        if (dBouge && depZF > 1 && now - dTd > 25) {
          dTd = now; depApercu = true;
          depCLo = dLo0 - (x - dX0) / (depK() * depEchelle()); depCLa = dLa0 + (y - dY0) / depEchelle();
          depBorne(); needDraw = true;
        }
      } else {
        if (!dBouge && depZF > 1) { float la, lo; depVersPos(dX0, dY0, la, lo); depCLa = la; depCLo = lo; depBorne(); }
        dG = false; depApercu = false; needDraw = true;   // au lâcher : dessin complet
      }
      wasDown = down; return;
    }
  }
  {
    static bool cG = false, cBouge = false, cPince = false;
    static int cX0 = 0, cY0 = 0; static float cVx0 = 0, cVy0 = 0, cD0 = 1, cF0 = 1, cMx0 = 0, cMy0 = 0;
    static uint32_t cTd = 0;
    bool libre = page == P_CARTE && !padOpen && !dlgOpen && !ddOpen && !edOpen && !kbOpen && !analogOn;
    bool surPanneau = affPanneau && x >= CX1 - 300 && y >= CY0 + 4 && y < CY0 + 304;   // panneau Affichage : ses cases
    if (libre && down && !wasDown && !surPanneau && x >= CX0 && x <= CX1 && y >= CY0 && y <= CY1) {
      cG = true; cBouge = cPince = false; cX0 = x; cY0 = y; cVx0 = carteVx; cVy0 = carteVy;
      wasDown = down; return;
    }
    if (cG) {
      if (down && libre) {
        if (gtN >= 2) {                                // pincement : facteur de zoom continu
          float dx = gtXs[1] - gtXs[0], dy = gtYs[1] - gtYs[0], d = sqrtf(dx * dx + dy * dy);
          float mx = (gtXs[0] + gtXs[1]) / 2.0f, my = (gtYs[0] + gtYs[1]) / 2.0f;
          if (!cPince) { cPince = cBouge = true; cD0 = fmaxf(d, 20); cF0 = carteF; cMx0 = mx; cMy0 = my; cVx0 = carteVx; cVy0 = carteVy; }
          float f = constrain(cF0 * d / cD0, 0.2f, 5.0f);
          // le point de la carte d'abord sous les deux doigts suit leur milieu
          carteVx = cVx0 + (cMx0 - CXC) / cF0 - (mx - CXC) / f;
          carteVy = cVy0 + (cMy0 - CYC) / cF0 - (my - CYC) / f;
          carteF = f;
        } else if (!cPince) {                          // glissement d'un doigt
          if (abs(x - cX0) + abs(y - cY0) > 10) cBouge = true;
          if (cBouge) { carteVx = cVx0 - (x - cX0) / carteF; carteVy = cVy0 - (y - cY0) / carteF; carteBorne(); }
        }
        if (cBouge && now - cTd > 60) { cTd = now; needDraw = true; }
      } else {                                         // doigts levés
        if (cPince) carteZoomLibre(CXC, CYC);          // niveau d'image le plus proche, centre gardé
        else if (!cBouge) carteToucher(cX0, cY0);
        cG = false; needDraw = true;
      }
      wasDown = down; return;
    }
  }
  // graphiques : le doigt posé ou glissé sur les courbes place le curseur vertical ;
  // un toucher bref sans glisser sur le curseur l'enlève
  {
    static bool gG = false, gBouge = false; static int gX0 = 0; static float gAvant = NAN; static uint32_t gTd = 0;
    bool libre = page == P_GRAPHE && graphe.ok && !padOpen && !dlgOpen && !ddOpen && !edOpen && !kbOpen && !analogOn;
    auto place = [&](int px) {
      float d = (GR_X1 - constrain(px, GR_X0, GR_X1)) * (float)grFenetre / (GR_X1 - GR_X0);
      d = roundf(d * 12) / 12;                         // pas de 5 min
      if (d != grCurseur) { grCurseur = d; if (now - gTd > 40) { gTd = now; needDraw = true; } }
    };
    if (libre && down && !wasDown && x >= GR_X0 - 12 && x <= GR_X1 + 12 && y >= GR_Y0 && y <= GR_Y1) {
      gG = true; gBouge = false; gX0 = x; gAvant = grCurseur; place(x); wasDown = down; return;
    }
    if (gG) {
      if (down && libre) { if (abs(x - gX0) > 8) gBouge = true; place(x); }
      else {
        if (!gBouge && !isnan(gAvant)) {               // toucher bref près du curseur déjà posé : l'enlever
          float xa = GR_X1 - fminf(gAvant, grFenetre) * (GR_X1 - GR_X0) / grFenetre;
          if (fabsf(gX0 - xa) < 14) grCurseur = NAN;
        }
        gG = false; needDraw = true;
      }
      wasDown = down; return;
    }
  }
  // liste APRS : un doigt glissé vers le haut ou le bas fait défiler, un toucher bref ouvre la carte
  {
    static bool lG = false, lBouge = false; static int lY0 = 0, lX0 = 0, lH0 = 0;
    bool libre = page == P_APRS && !padOpen && !dlgOpen && !ddOpen && !edOpen && !kbOpen && !analogOn && !rfMenu;
    if (libre && down && !wasDown && y >= 76 && y < 76 + 13 * 19 && x >= 12 && x < 784) {
      lG = true; lBouge = false; lX0 = x; lY0 = y; lH0 = aprsHaut; wasDown = down; return;
    }
    if (lG) {
      if (down && libre) {
        if (abs(y - lY0) > 12) lBouge = true;
        if (lBouge) {
          int n = aprsSta ? aprsNb : 0, h = constrain(lH0 - (y - lY0) / 19, 0, max(0, n - 13));
          if (h != aprsHaut) { aprsHaut = h; needDraw = true; }
        }
      } else {
        if (!lBouge && libre) { int r = (lY0 - 76) / 19; int n = aprsSta ? aprsNb : 0; if (aprsHaut + r < n) action(B_APRS_L0 + r); }
        lG = false; needDraw = true;
      }
      wasDown = down; return;
    }
  }
  if (down && !wasDown) {
    tapX = x; tapY = y;
    downId = -1; downRep = false;
    for (int i = nHits - 1; i >= 0; i--) {
      const Hit &h = hits[i];
      if (x >= h.x && x < h.x + h.w && y >= h.y && y < h.y + h.h) { downId = h.id; downRep = h.repeat; break; }
    }
    clkPress = downId == B_CLOCK && !analogOn;
    if (downId == B_PTT) downId = -1;                   // déjà traité ci-dessus
    else if (downId >= 0) { pressedId = downId; action(downId); tDown = tRep = now; needDraw = true; }
  } else if (down && clkPress && now - tDown >= 1000) { // appui long sur l'heure : horloge à aiguilles
    clkPress = false;
    if (heureConnue()) { analogOn = true; padOpen = ddOpen = false; needDraw = true; meteoBoucle(true); }
  } else if (down && downId >= 0 && downRep && now - tDown > 450 && now - tRep > 110) {
    tRep = now;
    action(downId);
  } else if (down && downId == B_SLIDER) {             // glissement sur le curseur
    int old = memTop;
    sliderAt(y);
    if (memTop != old) needDraw = true;
  } else if (down && downId >= B_MEMROW && downId < B_MEMROW + NB_CH && holdRow >= 0) {
    if (now - holdT0 >= 1000) {                          // appui long : canal programmé dans le poste
      holdRow = -1;
      memToRadio();
    }
    needDraw = true;
  }
  satAppuiSuivre(down);                                // liste des satellites : appui court / long
  if (!down) {
    if (wasDown && holdRow >= 0 && downId == B_MEMROW + holdRow && now - holdT0 < 1000) openEditor(holdRow);   // appui court
    if (pressedId >= 0 || holdRow >= 0) needDraw = true;
    downId = -1; pressedId = -1; holdRow = -1;
  }
  wasDown = down;
}

// ---------------------------------------------------------------- page web
// page web de la carte APRS : fond OpenStreetMap (Leaflet), chargé par le navigateur
static const char PAGE_APRS[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="fr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Quansheng_ESP32 – APRS · France</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css">
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>
html,body{margin:0;height:100%;font-family:system-ui,sans-serif;background:#16191d;color:#e8eaed}
#t{padding:8px 12px;font-size:14px}#t b{color:#f0a830}#c{position:absolute;top:36px;bottom:0;left:0;right:0}
.lab{background:#16191dcc;color:#fff;border:0;box-shadow:none;font-weight:600;font-size:10px;padding:0 3px}
.lab:before{display:none}
</style></head><body>
<div id="t"><b>Quansheng_ESP32</b> · stations APRS entendues · <span id="e">…</span></div><div id="c"></div>
<script>
const m=L.map('c');L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',{maxZoom:18,
 attribution:'© contributeurs <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a>'}).addTo(m);
const g=L.layerGroup().addTo(m);let premier=true;
const age=s=>s<60?s+' s':s<3600?Math.round(s/60)+' min':Math.floor(s/3600)+' h '+Math.round(s%3600/60)+' min';
const maj=()=>{fetch('/aprs.json').then(r=>r.json()).then(d=>{
 g.clearLayers();const pts=[];
 if(d.moi.ok){const p=[d.moi.lat,d.moi.lon];pts.push(p);
  L.circleMarker(p,{radius:8,color:'#000',weight:1,fillColor:'#f0a830',fillOpacity:1}).addTo(g)
  .bindTooltip(d.moi.nom,{permanent:true,direction:'right',className:'lab'}).bindPopup('<b>'+d.moi.nom+'</b><br>'+d.moi.loc);}
 let n=0;for(const s of d.stations){if(!s.pos)continue;n++;const p=[s.lat,s.lon];pts.push(p);
  const c=s.age<1800?'#46d483':s.age<7200?'#f0a830':'#8a919b';
  if(s.trk){L.polyline(s.trk,{color:'#ff3b30',weight:3,opacity:.85}).addTo(g);for(const q of s.trk)L.circleMarker(q,{radius:2,color:'#ff3b30',weight:1,fillOpacity:1}).addTo(g);}
  L.circleMarker(p,{radius:7,color:'#000',weight:1,fillColor:c,fillOpacity:1}).addTo(g)
  .bindTooltip(s.nom,{permanent:true,direction:'right',className:'lab'})
  .bindPopup('<b>'+s.nom+'</b> '+(s.type||'')+'<br>'+(s.com||'')+'<br>il y a '+age(s.age)+(s.via?' · via '+s.via:'')+
   (s.km>=0?'<br>'+s.km.toFixed(1).replace('.',',')+' km, '+s.cap+'°':'')+(s.dep?' · dép. '+s.dep:'')+(s.alt!==null?'<br>altitude '+s.alt+' m':'')+
   '<br><a href="https://aprs.fi/#!call=a%2F'+encodeURIComponent(s.nom)+'" target="_blank">voir sur aprs.fi</a>'+
   (s.tm?'<br><i>'+s.tm.replace(/</g,'&lt;')+'</i>':'')+(s.trk?'<br>trajet : '+s.trk.length+' positions · <a href="/trajet.gpx?nom='+encodeURIComponent(s.nom)+'">enregistrer (GPX)</a>':''));}
 document.getElementById('e').textContent=n+' station(s) placée(s), mise à jour '+new Date().toLocaleTimeString('fr-FR');
 if(premier){premier=false;if(pts.length>1)m.fitBounds(pts,{padding:[40,40],maxZoom:11});else if(pts.length)m.setView(pts[0],9);else m.setView([46.5,2.5],6);}
}).catch(()=>{document.getElementById('e').textContent='carte injoignable'})}
maj();setInterval(maj,20000);
</script></body></html>)HTML";

// page pour téléphone : cartes APRS (départements et liste, indicatifs page par page, stations),
// avec icône pour l'écran d'accueil Android (menu de Chrome › Ajouter à l'écran d'accueil)
const char PAGE_MOBILE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#16181c"><meta name="mobile-web-app-capable" content="yes">
<link rel="manifest" href="/mobile.webmanifest"><link rel="icon" href="/icone192.png"><link rel="apple-touch-icon" href="/icone192.png">
<title>APRS</title>
<style>
body{margin:0;background:#16181c;color:#e8e6e1;font-family:sans-serif;-webkit-tap-highlight-color:transparent}
header{position:sticky;top:0;background:#16181c;padding:8px 8px 4px;z-index:2}
h1{font-size:18px;color:#f2a623;margin:2px 4px 8px}
.o{display:flex;gap:6px}.o button{flex:1}
button,select,a.b{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:8px;padding:11px 6px;font-size:16px;text-decoration:none;text-align:center}
.o button.on{background:#f2a623;color:#16181c;border-color:#f2a623;font-weight:bold}
.l{display:flex;gap:6px;align-items:center;margin-top:6px}.l>*{flex:1}
#m{font-size:14px;color:#9aa0a8;margin:6px 4px 0;min-height:18px}
#i{display:block;width:100%;height:auto;margin-top:4px;background:#0c0d0f;min-height:120px}
footer{padding:8px;display:flex;gap:6px;flex-wrap:wrap}footer>*{flex:1}
.n{font-size:12px;color:#8a919b;padding:4px 10px 14px}
label{font-size:15px;display:flex;align-items:center;gap:6px;justify-content:center}
details{margin:4px 8px 10px;border:1px solid #3a3f47;border-radius:8px;padding:8px}summary{font-size:16px;color:#f2a623}
.dv label{justify-content:flex-start;margin:8px 0}#dmsg{font-size:14px;margin:8px 0;min-height:18px}
</style></head><body>
<header><h1>APRS · cartes et indicatifs</h1>
<div class="o"><button id="bd" onclick="sel('d')">Départements</button><button id="bi" onclick="sel('i')">Indicatifs</button><button id="bs" onclick="sel('s')">Stations</button></div>
<div class="l" id="lp"><button onclick="pg(-1)">◀</button><span id="pn" style="text-align:center">Page 1 / 1</span><button onclick="pg(1)">▶</button></div>
<div class="l" id="lz"><select id="z" onchange="copie()"><option value="0">France entière</option><option value="-1">vue de l'écran</option><option value="1">200 km</option><option value="2">75 km</option><option value="3">25 km</option><option value="4">10 km</option><option value="5">4 km</option></select></div>
<div id="m"></div></header>
<img id="i" alt="" onclick="window.open(this.src,'_blank')">
<footer><button onclick="copie()">Actualiser</button><a class="b" id="s" href="/deps.png" download>Enregistrer</a>
<label><input type="checkbox" id="au" onchange="auto()"> auto 5 min</label></footer>
<details id="sc" ontoggle="if(this.open)scLit()"><summary>Poste : scan</summary><div class="dv">
<div class="l"><button onclick="scan(1)">Lancer le scan</button><button onclick="scan(0)">Arrêter</button></div>
<div id="smsg" style="font-size:14px;margin:8px 0;min-height:18px"></div>
<div class="n" style="padding:0">Comme un appui long sur ✱ du poste : en mode canal, les canaux cochés « Scan » ; en mode fréquence, balayage au pas. Quansheng avec le firmware à commandes étendues. Le squelch doit être au-dessus de 0.</div>
</div></details>
<details id="dr" ontoggle="if(this.open)drLit()"><summary>Hors de la maison : envoi vers Google Drive</summary><div class="dv">
<label>Envoyer toutes les <select id="dm"><option value="0">arrêt</option><option value="15">15 min</option><option value="30">30 min</option><option value="60">1 h</option><option value="120">2 h</option><option value="360">6 h</option></select></label>
<label><input type="checkbox" id="q1"> Départements (carte et liste)</label><label><input type="checkbox" id="q2"> Indicatifs (5 pages au plus)</label><label><input type="checkbox" id="q4"> Stations (France entière)</label>
<div class="l"><button onclick="drEnr()">Enregistrer</button><button onclick="drMaint()">Envoyer maintenant</button></div>
<div id="dmsg"></div>
<div class="n" style="padding:0">La carte envoie les images au script Google de l'agenda, qui les range dans le dossier « Quansheng_APRS » de votre Drive en remplaçant les précédentes. Partout (4G) : ouvrez l'adresse de votre script suivie de <b>?vue=1</b> (à garder en favori ou sur l'écran d'accueil), ou le dossier dans l'application Drive. Script à compléter : voir DRIVE_APRS_Google.txt.</div>
</div></details>
<div class="n">Toucher l'image pour l'agrandir ; sur Indicatifs, glisser le doigt pour changer de page. Pour une icône sur l'écran d'accueil : menu ⋮ de Chrome › « Ajouter à l'écran d'accueil ». Le téléphone doit être sur le Wi-Fi de la maison.</div>
<script>
var mode='d',page=1,npl=1,v=-1,pre='',T=null,I=document.getElementById('i'),M=document.getElementById('m');
function dit(t,c){M.style.color=c||'#9aa0a8';M.textContent=t;}
function mem(k,x){try{if(x===undefined)return localStorage.getItem(k);localStorage.setItem(k,x);}catch(e){}return null;}
function ui(){['d','i','s'].forEach(function(k){document.getElementById('b'+k).className=mode==k?'on':'';});
document.getElementById('lp').style.display=mode=='i'?'':'none';document.getElementById('lz').style.display=mode=='s'?'':'none';
document.getElementById('pn').textContent='Page '+page+' / '+npl;}
function sel(k){mode=k;page=1;mem('mode',k);ui();copie();}
function pg(d){var p=page+d;if(p<1||p>npl)return;page=p;ui();copie();}
function copie(){v=-1;pre=mode=='s'?'Carte':mode=='d'?'Departements':'Indicatifs';dit('Image en préparation…');
fetch(mode=='s'?'/carte/copie?z='+document.getElementById('z').value:mode=='d'?'/deps/copie':'/liste/copie?p='+page)
.catch(function(){dit('Pas de réponse de la carte : êtes-vous sur le Wi-Fi de la maison ?','#ff8a7a');});}
function maj(){if(document.hidden)return;fetch('/deps/etat').then(function(r){return r.json();}).then(function(e){
if((e.pl||1)!=npl){npl=e.pl||1;if(page>npl)page=npl;ui();}
if(e.ver!=v&&e.ver>0&&pre&&e.nom.indexOf(pre)==0){v=e.ver;I.src='/deps.png?'+v;document.getElementById('s').download=e.nom;
dit('Image de '+new Date().toLocaleTimeString('fr-FR',{hour:'2-digit',minute:'2-digit'}));}
else if(e.etat)dit('Image en préparation…');else if(e.err)dit('Image impossible : '+e.err,'#ff8a7a');
}).catch(function(){dit('Pas de réponse de la carte.','#ff8a7a');});}
function auto(){var on=document.getElementById('au').checked;mem('auto',on?'1':'0');if(T)clearInterval(T);T=on?setInterval(copie,300000):null;}
var x0=null;I.addEventListener('touchstart',function(e){x0=e.touches[0].clientX;},{passive:true});
I.addEventListener('touchend',function(e){if(x0===null||mode!='i')return;var dx=e.changedTouches[0].clientX-x0;x0=null;if(Math.abs(dx)>60)pg(dx<0?1:-1);});
document.addEventListener('visibilitychange',function(){if(!document.hidden)copie();});
var DM=document.getElementById('dmsg'),DT=null;
function ddit(t,c){DM.style.color=c||'#9aa0a8';DM.textContent=t;}
function drAff(j,remplir){if(remplir){document.getElementById('dm').value=j.min;[1,2,4].forEach(function(k){document.getElementById('q'+k).checked=(j.q&k)!=0;});}
if(!j.script){ddit("Pas d'adresse de script Google dans secrets.h : envoi impossible.",'#ff8a7a');return;}
if(j.cours){ddit('Envoi en cours'+(j.n?' : image '+Math.min(j.etape,j.n)+' / '+j.n:'')+'\u2026','#c9c9c9');return;}
var t=j.res?'Dernier envoi '+j.res:'Pas encore d\'envoi.';if(j.min&&j.proch>=0)t+=' · prochain dans '+j.proch+' min';else if(!j.min)t+=' · envoi automatique arrêté';ddit(t,j.res&&j.res.indexOf('NON')<0&&j.res.indexOf('interrompu')<0?'#7fd88f':'#9aa0a8');}
function drLit(remplir){fetch('/drive').then(function(r){return r.json();}).then(function(j){drAff(j,remplir!==false);}).catch(function(){ddit('Pas de réponse de la carte.','#ff8a7a');});
if(DT)clearInterval(DT);DT=setInterval(function(){if(!document.getElementById('dr').open||document.hidden)return;fetch('/drive').then(function(r){return r.json();}).then(function(j){drAff(j,false);});},3000);}
function drEnr(){ddit('');var q=0;[1,2,4].forEach(function(k){if(document.getElementById('q'+k).checked)q+=k;});
fetch('/drive?min='+document.getElementById('dm').value+'&q='+q).then(function(r){return r.json();}).then(function(j){drAff(j,false);DM.textContent='Réglage enregistré ('+new Date().toLocaleTimeString('fr-FR')+'). '+DM.textContent;DM.style.color='#7fd88f';})
.catch(function(){ddit('Pas de réponse de la carte : réglage NON enregistré.','#ff8a7a');});}
function drMaint(){ddit('');drEnrSilence().then(function(){return fetch('/drive?maintenant=1');}).then(function(r){return r.json();}).then(function(j){drAff(j,false);}).catch(function(){ddit('Pas de réponse de la carte.','#ff8a7a');});}
function drEnrSilence(){var q=0;[1,2,4].forEach(function(k){if(document.getElementById('q'+k).checked)q+=k;});return fetch('/drive?min='+document.getElementById('dm').value+'&q='+q);}
var SM=document.getElementById('smsg'),sseq=-1,ST=null;
function sdit(t,c){SM.style.color=c||'#9aa0a8';SM.textContent=t;}
function scAff(j){if(!j.q){sdit('Scan : Quansheng seulement.','#ff8a7a');return;}
 if(j.attente)sdit('Demande envoyée au poste\u2026','#c9c9c9');
 else sdit((j.msg||(j.on?'Scan en cours':'Scan arrêté'))+(j.on?' · en cours':'')+(j.sql==0?' · squelch à 0':''),j.on?'#7fd88f':(j.msg&&/non|NON/.test(j.msg)?'#ff8a7a':'#9aa0a8'));}
function scLit(){fetch('/scan/etat').then(function(r){return r.json();}).then(function(j){sseq=j.seq;scAff(j);}).catch(function(){sdit('Pas de réponse de la carte.','#ff8a7a');});}
function scan(on){sdit('');fetch('/scan?on='+on).then(function(r){return r.text();}).then(function(t){
 if(t!='OK'){sdit(t,'#ff8a7a');return;}sdit('Demande envoyée au poste\u2026','#c9c9c9');
 if(ST)clearInterval(ST);var n=0;ST=setInterval(function(){fetch('/scan/etat').then(function(r){return r.json();}).then(function(j){
  if(!j.attente&&j.seq!=sseq||++n>20){clearInterval(ST);sseq=j.seq;scAff(j);}});},700);}).catch(function(){sdit('Pas de réponse de la carte.','#ff8a7a');});}
mode=mem('mode')||'d';document.getElementById('au').checked=mem('auto')=='1';auto();ui();copie();maj();setInterval(maj,1500);
</script></body></html>
)HTML";
const char MANIFEST_MOBILE[] PROGMEM = R"J({"name":"Quansheng APRS","short_name":"APRS","start_url":"/mobile","scope":"/","display":"standalone",
"background_color":"#16181c","theme_color":"#16181c","icons":[{"src":"/icone192.png","sizes":"192x192","type":"image/png","purpose":"any"}]})J";

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Quansheng_ESP32</title>
<style>body{font-family:sans-serif;background:#16181c;color:#e8e6e1;margin:16px;max-width:900px}
h1{font-size:20px;color:#f2a623}h2{font-size:16px;color:#f2a623;margin-top:22px}
button,label.b{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px;padding:9px 14px;margin:4px;font-size:15px;cursor:pointer;display:inline-block}
pre{background:#0c0d0f;border:1px solid #333;padding:10px;white-space:pre-wrap}#j{height:45vh;overflow:auto}
a{color:#f2a623}</style></head><body><h1>Quansheng_ESP32 – F4GSC</h1>
<pre id="e">…</pre>
<button onclick="go('/lire')">Lire le poste</button><button onclick="go('/regler')">Régler (envoie l'affichage de l'écran)</button>
<h2>Mémoires (même fichier que le programme PC)</h2>
<button onclick="location='/memoires.json'">Exporter</button>
<label class="b">Importer…<input type="file" accept=".json" style="display:none" onchange="imp(this.files[0])"></label>
<span id="m"></span>
<h2>Sauvegardes</h2><div id="s"></div>
<h2>Alternat (PTT) et liaison</h2>
<p><button style="background:#2f7d3a" onclick="fetch('/rx').then(r=>r.text()).then(t=>{alert(t);maj();})">Repasser en réception (RX)</button></p>
<p><a href="/aprs" target="_blank">APRS · France</a> : stations entendues sur un fond OpenStreetMap.</p>
<p><a href="/memoires" target="_blank">Mémoires des canaux</a> : lire les canaux du poste, les modifier dans un tableau, les écrire dans le poste, les sauver sur le PC ou ouvrir un fichier du PC.</p>
<p><a href="/mobile" target="_blank">APRS sur téléphone</a> : départements, indicatifs et stations, page faite pour un téléphone Android (adresse /mobile, icône pour l'écran d'accueil).</p>
<p><a href="/carte" target="_blank">Images des cartes APRS</a> : carte des stations (France ou zoom), carte des départements avec leur liste, ou pages des indicatifs par département, comme à l'écran, à enregistrer sur le PC.</p>
<p><a href="/notif" target="_blank">Notifications APRS</a> : un courriel quand un département ou un indicatif surveillé est reçu.</p>
<p><a href="/deps" target="_blank">Départements reçus</a> : copie de la page Départements, à enregistrer sur le PC (fond au choix).</p>
<p><a href="/k5" target="_blank">Quansheng : atelier et satellites</a> : sauvegarde de l'EEPROM, programmation du firmware, suivi Doppler.</p>
<p><a href="/sstv" target="_blank">Images SSTV</a> : enregistrer l'image reçue ou celle à émettre, envoyer une image à émettre.</p>
<p><a href="/trace" target="_blank">Trace des lignes TXESP32 → RXPoste et TXPoste → RXESP32 (analyseur logique)</a> : prise automatiquement à chaque échange.</p>
<p>Sur le câble K1, la ligne TX de la carte sert aussi d'alternat au poste. Pause après chaque commande
envoyée (0 = aucune) : <input id="esp" size="6"> µs <button onclick="fetch('/espace?us='+document.getElementById('esp').value).then(r=>r.text()).then(t=>{esp.value=t;maj();})">Appliquer</button></p>
<p>Test (poste au repos, antenne ou charge branchée) : envoyer <input id="tn" size="3" value="5"> fois l'octet
0x<input id="to" size="3" value="00"> toutes les <input id="te" size="5" value="500"> ms
<button onclick="if(confirm('Le poste peut passer en émission. Antenne ou charge fictive branchée ?'))fetch('/testptt?n='+tn.value+'&octet='+to.value+'&ecart='+te.value).then(maj)">Envoyer</button></p>
<h2>Journal</h2><button onclick="fetch('/effacer').then(maj)">Effacer le journal</button><pre id="j">…</pre>
<script>
function maj(){fetch('/journal').then(r=>r.text()).then(t=>{const p=document.getElementById('j');
const bas=p.scrollTop+p.clientHeight>=p.scrollHeight-20;p.textContent=t;if(bas)p.scrollTop=p.scrollHeight;});
fetch('/etat').then(r=>r.text()).then(t=>document.getElementById('e').textContent=t);}
function go(u){fetch(u).then(r=>r.text()).then(t=>{document.getElementById('m').textContent='';maj();});}
function imp(f){if(!f)return;if(!confirm('Remplacer la liste des mémoires de l\'ESP32 par celle de '+f.name+' ?'))return;
f.text().then(t=>fetch('/import',{method:'POST',body:t})).then(r=>r.text()).then(t=>{alert(t);maj();});}
function sav(){fetch('/sauvegardes').then(r=>r.text()).then(t=>{document.getElementById('s').innerHTML=t||'aucune';});}
setInterval(maj,1500);maj();sav();fetch('/espace').then(r=>r.text()).then(t=>esp.value=t);</script></body></html>)HTML";

// page web SSTV : images reçue et à émettre (enregistrables), envoi d'une image à émettre.
// Le navigateur met lui-même l'image au format 320 × 256 (recadrée ou avec bandes noires) et
// l'envoie en RGB565 : l'ESP32 n'a aucun format d'image à décoder.
static const char PAGE_SSTV[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Quansheng_ESP32 – images SSTV</title>
<style>body{font-family:sans-serif;background:#16181c;color:#e8e6e1;margin:16px;max-width:1000px}
h1{font-size:20px;color:#f2a623}h2{font-size:16px;color:#f2a623;margin-top:22px}
img,canvas{border:1px solid #444;background:#000;image-rendering:pixelated;width:320px}
select{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px;padding:7px;font-size:15px}
.c{display:inline-block;vertical-align:top;margin:0 18px 12px 0}a,label{color:#f2a623}
button{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px;padding:9px 14px;margin:4px 0;font-size:15px;cursor:pointer}
button:disabled{opacity:.4}#m{color:#9ad49a}</style></head><body><h1>Quansheng_ESP32 – images SSTV</h1>
<div class="c"><h2>Dernière image reçue</h2><img id="r" alt="aucune image reçue"><br><a href="/sstv/recue.bmp" download="sstv_recue.bmp">Enregistrer (BMP)</a></div>
<div class="c"><h2>Image à émettre</h2><img id="e" alt="indisponible"><br><a href="/sstv/emission.bmp" download="sstv_emission.bmp">Enregistrer (BMP)</a>
<br><small>avec l'incrustation (date, heure, fréquence, mode)</small></div>
<h2>Envoyer une image à émettre</h2>
<p>Mode d'émission : <select id="md"></select> &nbsp; image de <b id="tl">320 × 256</b> points</p>
<p><input type="file" accept="image/*" id="f"></p>
<p>ou un lien internet : <input type="url" id="u" placeholder="https://…/image.jpg" style="width:420px;max-width:90%;padding:7px;background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px">
<button id="ub">Charger</button></p>
<p><label><input type="radio" name="m" value="c" checked> recadrer</label>
<label><input type="radio" name="m" value="a"> image entière (bandes noires)</label></p>
<div class="c"><canvas id="c" width="320" height="256"></canvas><br>
<button id="b" disabled>Envoyer à Quansheng_ESP32</button> <span id="m"></span></div>
<p><small>L'image est ramenée à la taille du mode choisi : 320 × 240 points en Robot 36 et Robot 72,
320 × 256 en Martin, Scottie et PD 90. Changer le mode ici le change aussi sur l'écran. Une fois envoyée,
l'image devient « Image envoyée par la page web » dans la page SSTV de l'écran et reste gardée après un
redémarrage ; si le mode est changé ensuite pour un format d'une autre hauteur, elle est étirée : envoyez-la de nouveau.</small></p>
<script>
const R=()=>{r.src='/sstv/recue.bmp?'+Date.now();e.src='/sstv/emission.bmp?'+Date.now();};R();setInterval(R,30000);
let im=null,H=256;const x=c.getContext('2d');
function dessine(){c.height=H;x.fillStyle='#000';x.fillRect(0,0,320,H);if(!im)return;
 const k=(document.querySelector('input[name=m]:checked').value=='c'?Math.max:Math.min)(320/im.width,H/im.height);
 const w=im.width*k,h=im.height*k;x.drawImage(im,(320-w)/2,(H-h)/2,w,h);b.disabled=false;}
function modes(q){fetch('/sstv/mode'+(q||'')).then(r=>r.json()).then(d=>{
 md.innerHTML=d.modes.map((o,i)=>'<option value="'+i+'"'+(i==d.mode?' selected':'')+'>'+o.nom+' ('+o.l+' × '+o.h+', '+o.s+' s)</option>').join('');
 H=d.modes[d.mode].h;tl.textContent='320 × '+H;dessine();if(q)setTimeout(R,800);});}
md.onchange=()=>modes('?m='+md.value);modes();
f.onchange=()=>{if(!f.files[0])return;im=new Image();im.onload=dessine;im.src=URL.createObjectURL(f.files[0]);m.textContent='';};
// image depuis un lien internet : chargée par le navigateur (le site doit autoriser sa lecture : CORS)
ub.onclick=()=>{const a=u.value.trim();if(!a)return;m.textContent='chargement…';b.disabled=true;
 fetch(a,{mode:'cors'}).then(r=>{if(!r.ok)throw 0;return r.blob();}).then(bl=>{im=new Image();
  im.onload=()=>{m.textContent='';dessine();};im.onerror=()=>{m.textContent='ce lien ne donne pas une image';};
  im.src=URL.createObjectURL(bl);})
 .catch(()=>{m.textContent='image inaccessible depuis ce site : enregistrez-la sur l\'ordinateur puis choisissez le fichier';});};
document.querySelectorAll('input[name=m]').forEach(i=>i.onchange=dessine);
b.onclick=()=>{const d=x.getImageData(0,0,320,H).data,o=new Uint8Array(320*H*2);
 for(let i=0,j=0;i<d.length;i+=4,j+=2){const v=((d[i]>>3)<<11)|((d[i+1]>>2)<<5)|(d[i+2]>>3);o[j]=v&255;o[j+1]=v>>8;}
 const fd=new FormData();fd.append('img',new Blob([o]),'image.rgb');b.disabled=true;m.textContent='envoi…';
 fetch('/sstv/image?h='+H,{method:'POST',body:fd}).then(r=>r.text()).then(t=>{m.textContent=t;b.disabled=false;setTimeout(R,1500);})
 .catch(()=>{m.textContent='échec de l\'envoi';b.disabled=false;});};
</script></body></html>)HTML";

// image RGB565 (largeur SS_W) envoyée en BMP 24 bits
static void webBmp565(const uint16_t *img, int w, int h, const char *nom) {
  const uint32_t ligne = w * 3, taille = 54 + ligne * h;
  uint8_t e[54] = {'B', 'M'};
  auto u32 = [&](int o, uint32_t v) { e[o] = v; e[o + 1] = v >> 8; e[o + 2] = v >> 16; e[o + 3] = v >> 24; };
  u32(2, taille); u32(10, 54); u32(14, 40); u32(18, w); u32(22, h);
  e[26] = 1; e[28] = 24; u32(34, ligne * h); u32(38, 2835); u32(42, 2835);
  web.sendHeader("Content-Disposition", String("inline; filename=") + nom);
  web.sendHeader("Cache-Control", "no-store");
  web.setContentLength(taille);
  web.send(200, "image/bmp", "");
  web.sendContent((const char *)e, 54);
  uint8_t *b = (uint8_t *)malloc(ligne);
  if (!b) return;
  for (int y = h - 1; y >= 0; y--) {
    for (int x = 0; x < w; x++) {
      uint16_t c = img[y * SS_W + x];
      b[3 * x] = (c & 31) * 255 / 31; b[3 * x + 1] = ((c >> 5) & 63) * 255 / 63; b[3 * x + 2] = (c >> 11) * 255 / 31;
    }
    web.sendContent((const char *)b, ligne);
  }
  free(b);
}
static uint8_t *sstvUpBuf = nullptr;                    // image en cours de réception par la page web
static size_t sstvUpN = 0;
static bool sstvUpTrop = false;

static String etatTexte() {
  String s;
  s += "Affichage : derni\xC3\xA8re image " + String(drawUs / 1000.0f, 1) + " ms, maxi " + String(drawUsMax / 1000.0f, 1) + " ms\n";
  char f[16];
  for (int b = 0; b < 2; b++) {
    const Vfo &v = bandOf(form) == b ? form : bandMem[b];
    bool k = bandOf(form) == b ? form.ok : haveBand[b];
    s += b ? "Ligne B (UHF) : " : "Ligne A (VHF) : ";
    if (k) { fmtMhz(v.f, f); s += f; s += " MHz"; } else s += "inconnue";
    if (bandOf(form) == b) s += "  <- active";
    s += "\n";
  }
  s += "SQL " + (sqlUI >= 0 ? String(sqlUI) : String("?")) + (dirty ? "   (modifié, pas encore envoyé)" : "") + "\n";
  s += "État : " + (status.length() && status[0] == 1 ? status.substring(1) : status) + "\n";
  s += "Mémoires : " + String(memCount()) + "\n";
  return s;
}

#include "k5page.h"                    // Quansheng : page /k5 (atelier, satellites), fichiers, écran
#include "k5sat.h"
#include "k5spectre.h"                 // Quansheng : analyseur de spectre (firmware K5EXT4, commande 0x060F)
#include "igate.h"                     // iGate APRS : stations reçues et balise vers Internet (APRS-IS)
#include "ft8.h"                       // FT8 en réception (ft8_lib, dossier src/ft8)
#include "prop.h"                      // suivi de propagation : niveau reçu des stations choisies, courbes

void setupWeb() {
  web.on("/", []() { web.send_P(200, "text/html; charset=utf-8", PAGE); });
  web.on("/mobile", []() { web.send_P(200, "text/html; charset=utf-8", PAGE_MOBILE); });
  web.on("/mobile.webmanifest", []() { web.send_P(200, "application/manifest+json", MANIFEST_MOBILE); });
  web.on("/icone192.png", []() { web.sendHeader("Cache-Control", "max-age=86400"); web.send_P(200, "image/png", (const char *)ICONE192, sizeof(ICONE192)); });
  web.on("/ecran.bmp", []() {                          // capture de l'écran (BMP 800 × 480, 24 bits)
    if (!canvas) { web.send(503, "text/plain", "écran indisponible"); return; }
    const uint32_t ligne = LCD_W * 3, taille = 54 + ligne * LCD_H;
    uint8_t h[54] = {'B', 'M'};
    auto u32 = [&](int o, uint32_t v) { h[o] = v; h[o + 1] = v >> 8; h[o + 2] = v >> 16; h[o + 3] = v >> 24; };
    u32(2, taille); u32(10, 54); u32(14, 40); u32(18, LCD_W); u32(22, LCD_H);
    h[26] = 1; h[28] = 24; u32(34, ligne * LCD_H); u32(38, 2835); u32(42, 2835);
    web.sendHeader("Content-Disposition", "inline; filename=quansheng_esp32.bmp");
    web.setContentLength(taille);
    web.send(200, "image/bmp", "");
    web.sendContent((const char *)h, 54);
    uint8_t *b = (uint8_t *)malloc(ligne);
    if (!b) return;
    for (int y = LCD_H - 1; y >= 0; y--) {               // BMP : de la ligne du bas à celle du haut
      for (int x = 0; x < LCD_W; x++) {
        uint16_t c = canvas[mapIdx(x, y)];
        b[3 * x] = (c & 31) * 255 / 31; b[3 * x + 1] = ((c >> 5) & 63) * 255 / 63; b[3 * x + 2] = (c >> 11) * 255 / 31;
      }
      web.sendContent((const char *)b, ligne);
    }
    free(b);
  });
  web.on("/ecran", []() {                              // page de capture : l'écran, un bouton pour rafraîchir
    web.send(200, "text/html; charset=utf-8",
      "<!DOCTYPE html><html><head><meta charset='utf-8'><title>Quansheng_ESP32 - écran</title></head>"
      "<body style='background:#111;color:#ddd;font-family:sans-serif;text-align:center'>"
      "<h3>Quansheng_ESP32 : capture de l'écran</h3><img id='e' src='/ecran.bmp' style='max-width:100%;border:1px solid #444'><br><br>"
      "<button onclick=\"document.getElementById('e').src='/ecran.bmp?'+Date.now()\">Nouvelle capture</button> "
      "<a href='/ecran.bmp' download='quansheng_esp32.bmp' style='color:#fc4'>Enregistrer</a></body></html>");
  });
  web.on("/deps", []() {                               // page web : copie de la page Départements, à enregistrer
    String h = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width'>"
      "<title>Quansheng_ESP32 - d\xC3\xA9partements</title><style>body{background:#111;color:#ddd;font-family:sans-serif;text-align:center}"
      "button,select,a.b{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px;padding:9px 14px;margin:4px;font-size:15px;cursor:pointer;text-decoration:none;display:inline-block}"
      "img{max-width:100%;border:1px solid #444;margin-top:8px}</style></head><body><h3>APRS : d\xC3\xA9partements re\xC3\xA7us</h3>"
      "<div>Fond : <select id='f' onchange='fond()'>";
    for (int i = 0; i < 4; i++) h += String("<option value='") + i + "'" + (i == depFond ? " selected" : "") + ">" + DEP_FONDS[i].nom + "</option>";
    h += "</select> <button onclick='copie()'>Nouvelle copie</button> <a class='b' id='s' href='/deps.png' download>Enregistrer sur le PC</a></div>"
      "<div id='m'></div><img id='i' alt='pas encore de copie : Nouvelle copie'>"
      "<script>let v=-1;const m=document.getElementById('m');"
      "function maj(){fetch('/deps/etat').then(r=>r.json()).then(e=>{if(e.ver!=v){v=e.ver;if(v>0&&e.nom.startsWith('Departements')){document.getElementById('i').src='/deps.png?'+v;"
      "document.getElementById('s').download=e.nom;}}m.textContent=e.etat?'copie en cours\u2026':'';});}"
      "function copie(){fetch('/deps/copie').then(()=>{m.textContent='copie en cours\u2026';});}"
      "function fond(){fetch('/deps/fond?c='+document.getElementById('f').value).then(()=>setTimeout(copie,400));}"
      "maj();setInterval(maj,1500);</script></body></html>";
    web.send(200, "text/html; charset=utf-8", h);
  });
  web.on("/carte", []() {                              // page web : image de la carte APRS (stations), à enregistrer
    web.send(200, "text/html; charset=utf-8",
      "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width'>"
      "<title>Quansheng_ESP32 - carte APRS</title><style>body{background:#111;color:#ddd;font-family:sans-serif;text-align:center}"
      "button,select,a.b{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px;padding:9px 14px;margin:4px;font-size:15px;cursor:pointer;text-decoration:none;display:inline-block}"
      "img{max-width:100%;border:1px solid #444;margin-top:8px}</style></head><body><h3>APRS : cartes</h3>"
      "<div>Carte : <select id='c' onchange='vue()'><option value='s'>stations</option><option value='d'>d\xC3\xA9partements et liste (comme \xC3\xA0 l'\xC3\xA9" "cran)</option><option value='i'>indicatifs par d\xC3\xA9partement</option></select> "
      "<span id='pv' style='display:none'>Page : <select id='pg'><option value='1'>1</option></select></span> "
      "<span id='zv'>Vue : <select id='z'><option value='0'>France enti\xC3\xA8re</option><option value='-1'>celle de l'\xC3\xA9" "cran</option>"
      "<option value='1'>200 km</option><option value='2'>75 km</option><option value='3'>25 km</option><option value='4'>10 km</option><option value='5'>4 km</option></select></span> "
      "<button onclick='copie()'>Nouvelle image</button> <a class='b' id='s' href='/deps.png' download>Enregistrer sur le PC</a></div>"
      "<div id='m'></div><img id='i' alt='image : Nouvelle image'>"
      "<script>let v=-1,pre='Carte';const m=document.getElementById('m'),C=document.getElementById('c');"
      "function vue(){document.getElementById('zv').style.display=C.value=='s'?'':'none';document.getElementById('pv').style.display=C.value=='i'?'':'none';}"
      "let npl=1;function pages(n){if(n==npl)return;npl=n;const P=document.getElementById('pg'),a=P.value;P.innerHTML='';"
      "for(let k=1;k<=n;k++){const o=document.createElement('option');o.value=k;o.textContent=k+' / '+n;P.appendChild(o);}P.value=Math.min(a,n);}"
      "function maj(){fetch('/deps/etat').then(r=>r.json()).then(e=>{pages(e.pl||1);if(e.ver!=v){v=e.ver;if(v>0&&e.nom.startsWith(pre)){document.getElementById('i').src='/deps.png?'+v;"
      "document.getElementById('s').download=e.nom;}}m.textContent=e.etat?'image en cours\u2026':(e.err?'Image impossible : '+e.err:'');});}"
      "function copie(){v=-1;pre=C.value=='s'?'Carte':C.value=='d'?'Departements':'Indicatifs';"
      "fetch(C.value=='s'?'/carte/copie?z='+document.getElementById('z').value:C.value=='d'?'/deps/copie':'/liste/copie?p='+document.getElementById('pg').value)"
      ".then(()=>{m.textContent='image en cours\u2026';});}"
      "maj();setInterval(maj,1500);copie();</script></body></html>");
  });
  web.on("/drive", []() {                              // envoi automatique vers Google Drive (page /mobile)
    if (web.hasArg("min")) {
      driveMin = constrain(web.arg("min").toInt(), 0, 1440); driveQuoi = web.arg("q").toInt() & 7;
      prefs.putInt("drMin", driveMin); prefs.putUChar("drQ", driveQuoi);
      if (driveMin) driveDernier = millis() - (uint32_t)driveMin * 60000UL + 60000UL;   // premier envoi dans 1 min
    }
    if (web.hasArg("maintenant") && driveEtape < 0) driveForce = true;
    long proch = -1;
    if (driveEtape >= 0 || driveForce) proch = 0;
    else if (driveMin && driveDernier) { long r = (long)driveMin * 60 - (long)((millis() - driveDernier) / 1000); proch = r < 0 ? 0 : r / 60 + 1; }
    char b[300];
    snprintf(b, sizeof(b), "{\"min\":%d,\"q\":%d,\"script\":%s,\"cours\":%s,\"etape\":%d,\"n\":%d,\"proch\":%ld,\"res\":\"%s\"}",
      driveMin, driveQuoi, AGENDA_URL[0] ? "true" : "false", (driveEtape >= 0 || driveForce) ? "true" : "false", driveEtape + 1, driveN, proch, driveRes);
    web.send(200, "application/json", b);
  });
  web.on("/notif/etat", []() {                        // pour le programme PC : nombre de courriels envoyés et le dernier
    web.send(200, "text/plain; charset=utf-8", String(notifEnvoyes) + "\t" + notifDernier);
  });
  web.on("/notif/essai", []() {                       // résultat du courriel d'essai (page /notif)
    auto js = [](const char *v) { String r; for (const char *c = v; *c; c++) { if (*c == '"' || *c == '\\') r += '\\'; if ((uint8_t)*c >= 32) r += *c; } return r; };
    web.send(200, "application/json", String("{\"etat\":") + notifEssaiEtat + ",\"rep\":\"" + js(notifEssaiRep) + "\",\"n\":" + notifEnvoyes + ",\"der\":\"" + js(notifDernier) + "\"}");
  });
  web.on("/notif", []() {                              // notifications par courriel : réglages
    if (web.hasArg("enr")) {
      notifOn = web.hasArg("on"); notifNouvDep = web.hasArg("nd"); notifNouvInd = web.hasArg("ni");
      notifDeps = web.arg("deps"); notifInds = web.arg("inds"); notifDeps.trim(); notifInds.trim();
      notifDelaiH = constrain(web.arg("del").toInt(), 1, 48);
      notifBallon = web.hasArg("ba"); notifAltMin = constrain(web.arg("alt").toInt(), 0, 40000);
      prefs.putBool("nBa", notifBallon); prefs.putInt("nAlt", notifAltMin);
      prefs.putBool("nOn", notifOn); prefs.putBool("nNd", notifNouvDep); prefs.putBool("nNi", notifNouvInd);
      prefs.putString("nDeps", notifDeps); prefs.putString("nInds", notifInds); prefs.putInt("nDel", notifDelaiH);
      notifDepInit = false;
      logf("Notifications : %s ; d\xC3\xA9partements \xC2\xAB %s \xC2\xBB ; indicatifs \xC2\xAB %s \xC2\xBB.\n", notifOn ? "activ\xC3\xA9" "es" : "arr\xC3\xAA" "t\xC3\xA9" "es", notifDeps.c_str(), notifInds.c_str());
    }
    if (web.hasArg("essai")) {
      char moi[16]; aprsMoi(moi, sizeof(moi));
      notifEssaiRep[0] = 0; notifEssaiEtat = 1;
      notifAjoute("APRS : essai de notification", (String("Essai envoy\xC3\xA9 par ") + moi + " (" + gLoc + "). Si vous lisez ce courriel, les notifications fonctionnent.").c_str());
    }
    if (web.hasArg("js")) { web.send(200, "text/plain", "OK"); return; }   // appel de la page (fetch) : pas de page en retour
    auto esc = [](String v) { v.replace("&", "&amp;"); v.replace("'", "&#39;"); v.replace("<", "&lt;"); return v; };
    String h = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width'>"
      "<title>Quansheng_ESP32 - notifications</title><style>body{background:#111;color:#ddd;font-family:sans-serif;max-width:640px;margin:auto;padding:10px}"
      "input[type=text],input[type=number]{width:100%;padding:8px;background:#222;color:#eee;border:1px solid #555;border-radius:5px;box-sizing:border-box}"
      "button{background:#2a2e35;color:#e8e6e1;border:1px solid #555;border-radius:6px;padding:9px 14px;margin:6px 4px 0 0;font-size:15px}"
      "label{display:block;margin:12px 0 4px}.n{color:#8a919b;font-size:13px}#m{margin:10px 0;min-height:20px}</style></head><body>"
      "<h3>APRS : notifications par courriel</h3><form id='f' onsubmit='return enr()'>"
      "<label><input type='checkbox' name='on'" + String(notifOn ? " checked" : "") + "> Notifications activ\xC3\xA9" "es</label>"
      "<label>D\xC3\xA9partements surveill\xC3\xA9s <span class='n'>(num\xC3\xA9ros s\xC3\xA9par\xC3\xA9s par des virgules : 64, 40, 2A, E20)</span></label>"
      "<input type='text' name='deps' value='" + esc(notifDeps) + "'>"
      "<label>Indicatifs surveill\xC3\xA9s <span class='n'>(F1FNY = tous ses SSID, F1FNY-9 = celui-l\xC3\xA0, F5* = tous ceux qui commencent par F5)</span></label>"
      "<input type='text' name='inds' value='" + esc(notifInds) + "'>"
      "<label><input type='checkbox' name='nd'" + String(notifNouvDep ? " checked" : "") + "> Aussi \xC3\xA0 chaque nouveau d\xC3\xA9partement (jamais re\xC3\xA7u)</label>"
      "<label><input type='checkbox' name='ni'" + String(notifNouvInd ? " checked" : "") + "> Aussi \xC3\xA0 chaque nouvel indicatif (jamais entendu)</label>"
      "<label><input type='checkbox' name='ba'" + String(notifBallon ? " checked" : "") + "> Aussi pour les ballons, sans conna\xC3\xAEtre leur indicatif : symbole APRS ballon, ou altitude transmise d'au moins "
      "<input type='number' name='alt' min='0' max='40000' step='500' style='width:90px' value='" + String(notifAltMin) + "'> m <span class='n'>(0 : symbole ballon seul)</span></label>"
      "<label>Un seul courriel par station et par raison toutes les <input type='number' name='del' min='1' max='48' style='width:70px' value='" + String(notifDelaiH) + "'> heures</label>"
      "<button type='submit'>Enregistrer</button></form>"
      "<button onclick='essai()'>Envoyer un courriel d'essai</button>"
      "<div id='m'></div>"
      "<p class='n'><span id='c'>Courriels envoy\xC3\xA9s depuis le d\xC3\xA9marrage : " + String(notifEnvoyes) + (notifDernier[0] ? String(" (dernier : ") + notifDernier + ")" : String("")) + ".</span><br>"
      "Les courriels partent de votre compte Google, par le script de l'agenda, vers votre adresse Gmail : "
      "ajouter au script les lignes de NOTIF_Google.txt, puis le red\xC3\xA9ployer.</p>"
      // message effacé avant chaque envoi, puis réponse réelle de la carte (avec l'heure)
      "<script>var m=document.getElementById('m'),t0=0;"
      "function h(){return new Date().toLocaleTimeString('fr-FR');}"
      "function dit(x,c){m.style.color=c;m.textContent=x;}"
      "function enr(){dit('','');var p=new URLSearchParams(new FormData(document.getElementById('f')));p.set('enr','1');p.set('js','1');"
      "dit('Enregistrement\u2026','#c9c9c9');"
      "fetch('/notif?'+p.toString()).then(r=>{if(!r.ok)throw 0;dit('R\u00e9glages enregistr\u00e9s ('+h()+').','#7fd88f');})"
      ".catch(()=>dit('Pas de r\u00e9ponse de la carte : r\u00e9glages NON enregistr\u00e9s ('+h()+').','#ff8a7a'));return false;}"
      "function essai(){dit('','');dit('Envoi du courriel d\\'essai\u2026','#c9c9c9');t0=Date.now();"
      "fetch('/notif?essai=1&js=1').then(r=>{if(!r.ok)throw 0;setTimeout(suit,1000);})"
      ".catch(()=>dit('Pas de r\u00e9ponse de la carte ('+h()+').','#ff8a7a'));}"
      "function suit(){fetch('/notif/essai').then(r=>r.json()).then(j=>{"
      "if(j.etat==2)dit('Courriel d\\'essai envoy\u00e9 ('+h()+') : regardez votre messagerie.','#7fd88f');"
      "else if(j.etat==3)dit('Courriel d\\'essai NON envoy\u00e9 ('+h()+') : '+j.rep,'#ff8a7a');"
      "else if(Date.now()-t0>60000)dit('Pas de r\u00e9sultat apr\u00e8s 60 s : voir le journal de la carte.','#ff8a7a');"
      "else setTimeout(suit,1000);"
      "document.getElementById('c').textContent='Courriels envoy\u00e9s depuis le d\u00e9marrage : '+j.n+(j.der?' (dernier : '+j.der+')':'')+'.';"
      "}).catch(()=>setTimeout(suit,2000));}"
      "</script></body></html>";
    web.send(200, "text/html; charset=utf-8", h);
  });
  web.on("/liste/copie", []() {                        // image d'une page « APRS · Indicatifs » (p = 1, 2…)
    if (!depCapEtat) {
      int pg = web.hasArg("p") ? web.arg("p").toInt() : 1; if (pg < 1) pg = 1;
      depListeDe = -1; depListeHaut = (pg - 1) * DL_PARPAGE;
      depCapErr[0] = 0; depCapDrive = false; depCapRempl = false; depCapCible = P_DEPLIST; depCapEtat = 1; needDraw = true;
    }
    web.send(200, "text/plain", "OK");
  });
  web.on("/carte/copie", []() {                        // image de la carte APRS (sans envoi vers Google Drive)
    if (!depCapEtat) {
      int z = web.hasArg("z") ? web.arg("z").toInt() : 0;
      if (z >= 0 && z <= 5) carteZoomVers(z, 1, CXC, CYC);   // -1 : la vue affichée
      depCapErr[0] = 0; depCapDrive = false; depCapRempl = false; depCapCible = P_CARTE; depCapEtat = 1; needDraw = true;
    }
    web.send(200, "text/plain", "OK");
  });
  web.on("/deps/etat", []() {
    char b[240]; snprintf(b, sizeof(b), "{\"ver\":%lu,\"etat\":%d,\"nom\":\"%s\",\"pl\":%d,\"err\":\"%s\"}", (unsigned long)(depPngLen ? depPngVer : 0), (int)depCapEtat, depCapNom, depListePages(), depCapErr);
    web.send(200, "application/json", b);
  });
  web.on("/deps/copie", []() {                         // nouvelle copie, sans envoi vers Google Drive
    if (!depCapEtat) { depCapErr[0] = 0; depCapDrive = false; depCapRempl = false; depCapCible = P_DEPS; depCapEtat = 1; needDraw = true; }
    web.send(200, "text/plain", "OK");
  });
  web.on("/deps/fond", []() {
    if (web.hasArg("c")) { depFond = constrain(web.arg("c").toInt(), 0, 3); prefs.putInt("depFond", depFond); needDraw = true; }
    web.send(200, "text/plain", "OK");
  });
  web.on("/deps.png", []() {                           // dernière copie d'écran de la page Départements
    if (!depPngLen || depCapEtat == 3) { web.send(404, "text/plain; charset=utf-8", "Pas encore de copie : touche Envoyer de la page D\xC3\xA9partements."); return; }
    web.sendHeader("Content-Disposition", String("inline; filename=") + depCapNom);
    web.send_P(200, "image/png", (const char *)depPng, depPngLen);
  });
  web.on("/aprs.json", []() {                          // stations APRS entendues (page /aprs)
    String j; j.reserve(12000);
    float la = 0, lo = 0; bool h = locVersPos(gLoc, la, lo);
    char b[400];
    char moi[16]; aprsMoi(moi, sizeof(moi));
    snprintf(b, sizeof(b), "{\"moi\":{\"nom\":\"%s\",\"loc\":\"%s\",\"ok\":%s,\"lat\":%.5f,\"lon\":%.5f},\"stations\":[", moi, gLoc, h ? "true" : "false", la, lo);
    j += b;
    auto esc = [](const char *s) { String o; for (; *s; s++) { if (*s == '"' || *s == '\\') o += '\\'; if ((uint8_t)*s >= 32) o += *s; } return o; };
    for (int i = 0; aprsSta && i < aprsNb; i++) {
      const AprsSta &s = aprsSta[i];
      float km = 0, cap = 0; bool d = aprsDistCap(s, km, cap);
      snprintf(b, sizeof(b), "%s{\"nom\":\"%s\",\"pos\":%s,\"lat\":%.5f,\"lon\":%.5f,\"type\":\"%s\",\"com\":\"%s\",\"via\":\"%s\",\"age\":%lu,\"n\":%u,\"km\":%.1f,\"cap\":%.0f,\"alt\":%s,\"dep\":\"%s\"}",
               i ? "," : "", esc(s.nom).c_str(), s.pos ? "true" : "false", s.lat, s.lon, s.pos ? aprsSymbole(s.symT, s.symC) : "",
               esc(s.com).c_str(), esc(s.chemin[0] ? s.chemin : s.via).c_str(), (unsigned long)((millis() - s.ms) / 1000), s.n, d ? km : -1, cap, s.alt ? String(s.altM).c_str() : s.sol ? String(s.solM).c_str() : "null", s.depEtat == 1 ? s.dep : "");
      j += b; j.remove(j.length() - 1);                // objet rouvert : champs ajoutés avant la fermeture
      { Telem *tm = telemDe(s.nom, false);                // télémesure et commentaire : « "tm":"…" » (page /aprs)
        String r = tm ? telemResume(*tm) : String("");
        if (tm && tm->com[0]) r += String(r.length() ? " \xC2\xB7 " : "") + tm->com;
        if (r.length()) j += ",\"tm\":\"" + esc(r.c_str()) + "\""; }
      const AprsTrk *t = trkDe(s.nom);
      if (t && t->n >= 2) {                            // trajet : « "trk":[[lat,lon],…] »
        j += ",\"trk\":[";
        for (int k = 0; k < t->n; k++) { char q[32]; snprintf(q, sizeof(q), "%s[%.5f,%.5f]", k ? "," : "", t->la[k], t->lo[k]); j += q; }
        j += "]";
      }
      j += "}";
    }
    j += "]}";
    web.send(200, "application/json; charset=utf-8", j);
  });
  web.on("/aprs", []() { web.send_P(200, "text/html; charset=utf-8", PAGE_APRS); });
  web.on("/trajet.gpx", []() {                          // trajet d'un indicatif (GPX : Google Earth, OsmAnd, tableur…)
    const AprsTrk *t = trkDe(web.arg("nom").c_str());
    if (!t || t->n < 1) { web.send(404, "text/plain; charset=utf-8", "Pas de trajet enregistr\xC3\xA9 pour cet indicatif."); return; }
    String g = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"Quansheng_ESP32\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n<trk><name>";
    g += t->nom; g += "</name><trkseg>\n";
    for (int k = 0; k < t->n; k++) {
      char q[120]; time_t tt = t->t[k]; struct tm u; gmtime_r(&tt, &u);
      snprintf(q, sizeof(q), "<trkpt lat=\"%.5f\" lon=\"%.5f\"><time>%04d-%02d-%02dT%02d:%02d:%02dZ</time></trkpt>\n", t->la[k], t->lo[k],
               u.tm_year + 1900, u.tm_mon + 1, u.tm_mday, u.tm_hour, u.tm_min, u.tm_sec);
      g += q;
    }
    g += "</trkseg></trk>\n</gpx>\n";
    String n = t->nom; n.replace("/", "-");
    web.sendHeader("Content-Disposition", "attachment; filename=trajet_" + n + ".gpx");
    web.send(200, "application/gpx+xml", g);
  });
  web.on("/sstv", []() { web.send_P(200, "text/html; charset=utf-8", PAGE_SSTV); });
  web.on("/sstv/recue.bmp", []() {
    if (!sstvImg || sstvModeIdx < 0) { web.send(404, "text/plain; charset=utf-8", "aucune image reçue"); return; }
    webBmp565(sstvImg, SS_W, min((int)SSTV_MODES[sstvModeIdx].lignes, SS_H), "sstv_recue.bmp");
  });
  web.on("/sstv/emission.bmp", []() {
    if (sstvTxEtat != 1 && (!sstvTxImg || sstvSpecCle < 0)) {   // pas encore préparée : l'image choisie, incrustée
      if (sstvTxSrc == 4 && !sstvPersoOk) sstvTxSrc = 2;
      if (sstvTxPrepare()) sstvIncruste();
    }
    if (!sstvTxImg) { web.send(503, "text/plain; charset=utf-8", "image indisponible"); return; }
    webBmp565(sstvTxImg, SS_W, min(sstvTxH, SS_H), "sstv_emission.bmp");
  });
  web.on("/sstv/mode", []() {                           // modes d'émission ; ?m=i : change le mode
    if (web.hasArg("m") && sstvTxEtat != 1) {
      int m = web.arg("m").toInt();
      if (m >= 0 && m < SSTV_NMODES) { sstvTxMode = m; savePrefs(); needDraw = true; }
    }
    String j = "{\"mode\":" + String(sstvTxMode) + ",\"modes\":[";
    for (int i = 0; i < SSTV_NMODES; i++)
      j += String(i ? "," : "") + "{\"nom\":\"" + SSTV_MODES[i].nom + "\",\"l\":" + SS_W + ",\"h\":" + SSTV_MODES[i].lignes + ",\"s\":" + String((int)lroundf(sstvDureeS(i))) + "}";
    j += "],\"perso\":{\"ok\":" + String(sstvPersoOk ? "true" : "false") + ",\"h\":" + sstvPersoH + "}}";
    web.send(200, "application/json", j);
  });
  web.on("/sstv/image", HTTP_POST, []() {               // fin de l'envoi : contrôle, fichier, source choisie
    int h = web.arg("h").toInt();
    if (h != 240 && h != SS_H) h = SS_H;
    const size_t N = (size_t)SS_W * h * 2;
    if (sstvTxEtat == 1) { web.send(200, "text/plain; charset=utf-8", "Émission SSTV en cours : réessayez après."); return; }
    if (!sstvUpBuf || sstvUpTrop || sstvUpN != N) { web.send(200, "text/plain; charset=utf-8", "Image refusée (taille inattendue)."); return; }
    if (!sstvPerso) sstvPerso = (uint16_t *)heap_caps_calloc(SS_W * SS_H, 2, MALLOC_CAP_SPIRAM);
    if (!sstvPerso) { web.send(200, "text/plain; charset=utf-8", "Mémoire insuffisante."); return; }
    memset(sstvPerso, 0, SS_W * SS_H * 2);
    memcpy(sstvPerso, sstvUpBuf, N);
    sstvPersoOk = true; sstvPersoVer++; sstvPersoH = h;
    bool garde = false;
    if (fsOk) { File fo = LittleFS.open(SSTV_PERSO_FIC, "w"); if (fo) { garde = fo.write(sstvUpBuf, N) == N; fo.close(); } }
    sstvTxSrc = 4; sstvSpecCle = -1; savePrefs(); needDraw = true;
    logf("SSTV : image %d \xC3\x97 %d re\xC3\xA7ue de la page web (%s).\n", SS_W, h, garde ? "gardée en mémoire de fichiers" : "non gardée après redémarrage");
    setStatus("\x01SSTV : IMAGE DE LA PAGE WEB PR\xC3\x8ATE \xC3\x80 \xC3\x89METTRE", C_VERT);
    web.send(200, "text/plain; charset=utf-8", garde ? "Image reçue : elle sera émise par la page SSTV (source « Image envoyée par la page web »)."
                                                     : "Image reçue (non gardée après un redémarrage : mémoire de fichiers indisponible).");
  }, []() {                                             // réception par morceaux, en PSRAM
    HTTPUpload &u = web.upload();
    const size_t N = (size_t)SS_W * SS_H * 2;            // place pour 256 lignes (240 en Robot)
    if (u.status == UPLOAD_FILE_START) {
      if (!sstvUpBuf) sstvUpBuf = (uint8_t *)heap_caps_malloc(N, MALLOC_CAP_SPIRAM);
      sstvUpN = 0; sstvUpTrop = false;
    } else if (u.status == UPLOAD_FILE_WRITE && sstvUpBuf) {
      if (sstvUpN + u.currentSize <= N) { memcpy(sstvUpBuf + sstvUpN, u.buf, u.currentSize); sstvUpN += u.currentSize; }
      else sstvUpTrop = true;
    }
  });
  web.on("/journal", []() {
    if (logMutex) xSemaphoreTake(logMutex, portMAX_DELAY);
    String j = journal;
    if (logMutex) xSemaphoreGive(logMutex);
    web.send(200, "text/plain; charset=utf-8", j);
  });
  web.on("/effacer", []() { journal = ""; web.send(200, "text/plain", "ok"); });
  web.on("/etat", []() { web.send(200, "text/plain; charset=utf-8", etatTexte()); });
  web.on("/lire", []() { bool ok = startJob(J_READ); web.send(200, "text/plain", ok ? "ok" : "occupé"); });
  web.on("/trace", []() {                               // décodage à la vitesse de la liaison
    String pg = TRACE_PAGE;
    pg.replace("1e6/9600", ("1e6/" + String((unsigned long)radioBaud)).c_str());
    web.send(200, "text/html; charset=utf-8", pg);
  });
  web.on("/trace.bin", []() {
    bool was = traceOn;
    traceOn = false;                                   // figée pendant l'envoi
    int n = traceRing ? 0 : traceN;                    // déclenchement armé : rien de prêt
    uint32_t dur = was ? (uint32_t)(esp_timer_get_time() - traceT0) : traceDurUs;
    if (!dur && n) dur = traceBuf[n - 1] & 0x3FFFFFFF;
    uint8_t hdr[16] = {0};
    uint32_t ta = trigState == 3 ? trigAtUs : 0xFFFFFFFF;
    memcpy(hdr, &n, 4); memcpy(hdr + 4, &dur, 4); hdr[8] = traceInit; hdr[9] = traceFull; memcpy(hdr + 12, &ta, 4);
    web.setContentLength(16 + n * 4);
    web.send(200, "application/octet-stream", "");
    web.sendContent((const char *)hdr, 16);
    if (n) web.sendContent((const char *)traceBuf, n * 4);
    traceOn = was;
  });
  web.on("/trace.hex", []() {                          // octets envoyés / reçus par le programme
    int n = traceRing ? 0 : hexN;
    web.setContentLength(4 + n * 4);
    web.send(200, "application/octet-stream", "");
    web.sendContent((const char *)&n, 4);
    for (int i = 0; i < n; i += 256) web.sendContent((const char *)(hexBuf + i), min(256, n - i) * 4);
  });
  web.on("/trace/trig", []() {                         // déclenchement sur une suite d'octets
    if (web.arg("off").length()) { if (trigActive()) traceStop(); trigState = 0; web.send(200, "text/plain; charset=utf-8", "déclenchement annulé"); return; }
    int n = trigParse(web.arg("pat").c_str());
    if (!n) { web.send(200, "text/plain; charset=utf-8", "suite d'octets vide ou illisible (ex. : AB CD)"); return; }
    trigLen = n;
    trigDir = constrain((int)web.arg("dir").toInt(), 0, 2);
    trigPostMs = constrain((int)web.arg("post").toInt(), 10, 5000);
    trigSeen = 0;
    traceBoot = false; traceStopAt = 0;
    traceStart(true);
    trigAtUs = 0xFFFFFFFF;
    trigState = 1;
    String p;
    for (int i = 0; i < n; i++) { char b[4]; sprintf(b, "%02X ", trigPat[i]); p += b; }
    p.trim();
    logf("Trace : déclenchement armé sur %s (%s), %lu ms gardées après.\n", p.c_str(), trigDir == 0 ? "envoyés" : trigDir == 1 ? "reçus" : "envoyés ou reçus", (unsigned long)trigPostMs);
    web.send(200, "text/plain; charset=utf-8", "armé : attente de " + p);
  });
  web.on("/trace/effacer", []() {
    traceClear();
    logf("Trace effacée.\n");
    web.send(200, "text/plain; charset=utf-8", trigState == 1 ? "trace effacée (déclenchement toujours armé)" : "trace effacée");
  });
  web.on("/trace/etat", []() {
    char j[80];
    snprintf(j, sizeof(j), "{\"etat\":%d,\"t\":%lu}", (int)trigState, (unsigned long)(trigAtUs == 0xFFFFFFFF ? 0 : trigAtUs));
    web.send(200, "application/json", j);
  });
  web.on("/trace/arm", []() {
    if (busy()) { web.send(200, "text/plain; charset=utf-8", "échange en cours : réessayez"); return; }
    int sec = constrain((int)web.arg("s").toInt(), 1, 60);
    traceStart();
    traceStopAt = millis() + sec * 1000UL;
    web.send(200, "text/plain; charset=utf-8", "capture de " + String(sec) + " s en cours…");
  });
  web.on("/rx", []() {                                // secours : fin d'émission depuis le navigateur
    bool was = txOn; setPtt(false);
    web.send(200, "text/plain; charset=utf-8", was ? "Retour en réception." : "Déjà en réception.");
  });
  web.on("/espace", []() {
    if (web.arg("us").length()) { espaceUs = constrain((int)web.arg("us").toInt(), 0, 50000); prefs.putInt("pauseTrame", espaceUs); logf("Pause après chaque commande : %lu µs\n", (unsigned long)espaceUs); }
    web.send(200, "text/plain", String((unsigned long)espaceUs));
  });
  web.on("/testptt", []() {
    testCount = constrain((int)web.arg("n").toInt(), 1, 50);
    testByte = (uint8_t)strtoul(web.arg("octet").c_str(), nullptr, 16);
    testGapMs = constrain((int)web.arg("ecart").toInt(), 1, 5000);
    web.send(200, "text/plain", startJob(J_TEST) ? "ok" : "occupé");
  });
  web.on("/regler", []() { if (!busy()) sendForm(); web.send(200, "text/plain", "ok"); });
  web.on("/memoires.json", []() {
    web.sendHeader("Content-Disposition", "attachment; filename=memoires_esp32.json");
    web.send(200, "application/json; charset=utf-8", memToJson());
  });
  web.on("/import", HTTP_POST, []() {
    if (busy()) { web.send(200, "text/plain; charset=utf-8", "Commande radio en cours : réessayez."); return; }
    String err; int ign;
    int n = parseMemories(web.arg("plain"), importBuf, ign, err);
    if (n <= 0) { web.send(200, "text/plain; charset=utf-8", "Aucune mémoire valide : " + (err.length() ? err : String("liste vide"))); return; }
    memcpy(mems, importBuf, sizeof(mems));
    saveMems(); buildMemList(); memSel = -1; memTop = 0;
    logf("Mémoires importées : %d canal(aux)%s\n", n, ign ? " (lignes ignorées)" : "");
    setStatus(String(n) + " MÉMOIRE(S) IMPORTÉE(S)", C_VERT);
    web.send(200, "text/plain; charset=utf-8", String(n) + " mémoire(s) importée(s)" +
             (ign ? ", " + String(ign) + " ignorée(s) : " + err : String("")) +
             ".\nÀ l'écran : MÉMOIRES › ÉCRIRE DANS LA RADIO pour les programmer dans le poste.");
  });
  web.on("/scan", []() {                               // scan du Quansheng : ?on=1 lance, ?on=0 arrête
    const char *e = k5ScanDemander(web.arg("on") == "1");
    web.send(200, "text/plain; charset=utf-8", e ? String(e) : String("OK"));
  });
  web.on("/scan/etat", []() {
    String m = k5ScanMsg; m.replace("\"", "'");
    web.send(200, "application/json", String("{\"q\":") + (modele == M_QUANSHENG ? "true" : "false") + ",\"on\":" + (k5ScanOn ? "true" : "false") +
      ",\"attente\":" + k5ScanAttente + ",\"seq\":" + k5ScanMsgSeq + ",\"msg\":\"" + m + "\",\"sql\":" + sqlUI + "}");
  });
  web.on("/memoires", []() { web.send_P(200, "text/html; charset=utf-8", PAGE_MEMOIRES); });
  web.on("/mem/etat", []() {                           // page /memoires : poste, échange en cours, dernier résultat
    auto js = [](const String &v) { String r; for (unsigned i = 0; i < v.length(); i++) { char c = v[i]; if (c == '"' || c == '\\') r += '\\'; if ((uint8_t)c >= 32) r += c; } return r; };
    String j = String("{\"modele\":\"") + (modele == M_QUANSHENG ? "Quansheng" : "Baofeng") + "\",\"nb\":" + (modele == M_QUANSHENG ? nbCh() : BF_NB_CH - 1) +
      ",\"nomlen\":" + nameLen() + ",\"occupe\":" + (busy() ? "true" : "false") + ",\"pct\":" + (int)progPct +
      ",\"phase\":\"" + js(progLbl) + "\",\"res\":" + memWebRes + ",\"seq\":" + memWebSeq + ",\"msg\":\"" + js(memWebMsg) + "\"}";
    web.send(200, "application/json", j);
  });
  web.on("/mem/lire", []() {                           // lecture de tous les canaux du poste (comme MÉMOIRES › LIRE)
    if (busy()) { web.send(200, "text/plain; charset=utf-8", "Le poste est d\xC3\xA9j\xC3\xA0 en cours d'\xC3\xA9" "change : r\xC3\xA9" "essayez."); return; }
    if (txOn) { web.send(200, "text/plain; charset=utf-8", "\xC3\x89mission en cours : repassez en r\xC3\xA9" "ception."); return; }
    if (!startJob(J_READCH)) { web.send(200, "text/plain; charset=utf-8", "Lecture impossible maintenant : voir le message sur l'\xC3\xA9" "cran."); return; }
    web.send(200, "text/plain; charset=utf-8", "OK");
  });
  web.on("/mem/ecrire", HTTP_POST, []() {              // le tableau de la page devient la liste et est écrit dans le poste
    if (busy()) { web.send(200, "text/plain; charset=utf-8", "Le poste est d\xC3\xA9j\xC3\xA0 en cours d'\xC3\xA9" "change : r\xC3\xA9" "essayez."); return; }
    if (txOn) { web.send(200, "text/plain; charset=utf-8", "\xC3\x89mission en cours : repassez en r\xC3\xA9" "ception."); return; }
    String err; int ign;
    int n = parseMemories(web.arg("plain"), importBuf, ign, err);
    if (n < 0) { web.send(200, "text/plain; charset=utf-8", "Liste illisible : " + err); return; }
    if (ign) { web.send(200, "text/plain; charset=utf-8", "Rien n'a \xC3\xA9t\xC3\xA9 \xC3\xA9" "crit : " + err + " (" + String(ign) + " canal(aux) refus\xC3\xA9(s))."); return; }
    memcpy(mems, importBuf, sizeof(mems));
    saveMems(); buildMemList(); memSel = -1; memTop = 0;
    memcpy(jobMems, mems, sizeof(mems));
    if (!startJob(J_WRITECH)) { web.send(200, "text/plain; charset=utf-8", "\xC3\x89" "criture impossible maintenant : liste gard\xC3\xA9" "e sur la carte."); return; }
    logf("Page web : %d canal(aux) \xC3\xA0 \xC3\xA9" "crire dans le poste.\n", n);
    web.send(200, "text/plain; charset=utf-8", "OK " + String(n));
  });
  web.on("/sauvegardes", []() {
    String h;
    File d = LittleFS.open("/sauvegardes");
    if (d) for (File f = d.openNextFile(); f; f = d.openNextFile())
      h += "<a href=\"/sauvegarde?f=" + String(f.name()) + "\">" + String(f.name()) + "</a> (" + String(f.size()) + " o)<br>";
    web.send(200, "text/html; charset=utf-8", h);
  });
  web.on("/sauvegarde", []() {
    String n = web.arg("f");
    if (n.indexOf('/') >= 0 || n.indexOf("..") >= 0) { web.send(400, "text/plain", "nom invalide"); return; }
    File f = LittleFS.open("/sauvegardes/" + n, "r");
    if (!f) { web.send(404, "text/plain", "introuvable"); return; }
    web.sendHeader("Content-Disposition", "attachment; filename=" + n);
    web.streamFile(f, "application/octet-stream");
    f.close();
  });
  k5WebRoutes();
  web.begin();
}

static bool netUp = false;
static volatile bool dnsSecours = false;              // adresse reçue : ajouter un DNS de secours
#include <esp_netif.h>
#include <esp_netif_net_stack.h>
#include <lwip/dhcp.h>
#include <lwip/etharp.h>
#include <lwip/tcpip.h>
// qui a donné l'adresse (serveur DHCP) et quel appareil répond pour la passerelle (adresse MAC) :
// un répéteur ou un 2e serveur DHCP sur le réseau se voit ici
static void netDhcpLire() {
  esp_netif_t *n = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
  if (!n) return;
  struct netif *nif = (struct netif *)esp_netif_get_netif_impl(n);
  if (!nif) return;
  char srv[20] = "?", mac[24] = "?";
  LOCK_TCPIP_CORE();
  struct dhcp *d = netif_dhcp_data(nif);
  if (d) snprintf(srv, sizeof(srv), "%s", ipaddr_ntoa(&d->server_ip_addr));
  ip4_addr_t gw; IP4_ADDR(&gw, WiFi.gatewayIP()[0], WiFi.gatewayIP()[1], WiFi.gatewayIP()[2], WiFi.gatewayIP()[3]);
  struct eth_addr *ea = nullptr; const ip4_addr_t *ia = nullptr;
  if (etharp_find_addr(nif, &gw, &ea, &ia) >= 0 && ea)
    snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X", ea->addr[0], ea->addr[1], ea->addr[2], ea->addr[3], ea->addr[4], ea->addr[5]);
  UNLOCK_TCPIP_CORE();
  snprintf(netDhcp, sizeof(netDhcp), "DHCP : %s  \xC2\xB7  passerelle MAC %s", srv, mac);
  logf("Réseau : adresse %s donnée par le serveur DHCP %s ; passerelle %s = MAC %s.\n",
       WiFi.localIP().toString().c_str(), srv, WiFi.gatewayIP().toString().c_str(), mac);
}
// DNS de secours 1.1.1.1 (Cloudflare) derrière celui de la box : si la box ne résout pas les
// noms, l'heure, la météo et l'agenda passent quand même
static void dnsSecoursPose() {
  esp_netif_t *n = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
  if (!n) return;
  esp_netif_dns_info_t d = {};
  d.ip.type = ESP_IPADDR_TYPE_V4;
  d.ip.u_addr.ip4.addr = ESP_IP4TOADDR(1, 1, 1, 1);
  esp_netif_set_dns_info(n, ESP_NETIF_DNS_BACKUP, &d);
  esp_netif_dns_info_t m = {};
  if (esp_netif_get_dns_info(n, ESP_NETIF_DNS_MAIN, &m) == ESP_OK && m.ip.u_addr.ip4.addr == 0) {
    d.ip.u_addr.ip4.addr = ESP_IP4TOADDR(8, 8, 8, 8);     // la box n'a donné aucun DNS
    esp_netif_set_dns_info(n, ESP_NETIF_DNS_MAIN, &d);
    logf("Wi-Fi : la box n'indique pas de DNS, 8.8.8.8 utilisé.\n");
  }
}


void setupWifi() {
  WiFi.disconnect(true);
  delay(100);
  WiFi.setHostname(HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  // box et répéteur portent le même nom : balayer tous les canaux et prendre le plus fort
  // (par défaut, l'ESP32 prend le premier trouvé, souvent la box sur le canal 1)
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {   // causes d'échec dans le journal
    if (e == ARDUINO_EVENT_WIFI_STA_DISCONNECTED)
      logf("Wi-Fi : déconnecté (raison %d), nouvel essai…\n", info.wifi_sta_disconnected.reason);
    else if (e == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
      uint8_t *b = WiFi.BSSID();
      logf("Wi-Fi : adresse obtenue ; point d'accès …:%02X:%02X:%02X, canal %d, signal %d dBm.\n",
           b ? b[3] : 0, b ? b[4] : 0, b ? b[5] : 0, (int)WiFi.channel(), (int)WiFi.RSSI());
      dnsSecours = true;
    }
  });
  WiFi.setAutoReconnect(true);
  WiFi.begin(wifiSsid(), wifiPass());
  logf("Wi-Fi : connexion…\n");                         // (nom du réseau non affiché)
}

void netService() {
  static uint32_t lastTry = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastTry > 20000) {
    lastTry = millis();
    if (millis() > 20000) { logf("Wi-Fi : toujours pas connecté, nouvelle tentative.\n"); WiFi.disconnect(); WiFi.begin(wifiSsid(), wifiPass()); }
  }
  if (!netUp && WiFi.status() == WL_CONNECTED) {
    netUp = true;
    logf("Wi-Fi connecté : http://%s.local  ou  http://%s\n", HOSTNAME, WiFi.localIP().toString().c_str());
    MDNS.begin(HOSTNAME);
    ArduinoOTA.setHostname(HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASS);
    ArduinoOTA.onStart([]() { digitalWrite(PIN_PTT, LOW); txOn = false; radioCancel = true; logf("Mise à jour par Wi-Fi…\n"); });
    ArduinoOTA.onEnd([]() { logf("Mise à jour terminée, redémarrage.\n"); });
    ArduinoOTA.onError([](ota_error_t e) { logf("Erreur de mise à jour %u\n", e); });
    ArduinoOTA.begin();
    setupWeb();
    horlogeReseau();                                  // heure réseau, recopiée ensuite dans l'horloge I2C
    needDraw = true;
  }
  if (dnsSecours) { dnsSecours = false; dnsSecoursPose(); }
  if (netUp) { ArduinoOTA.handle(); web.handleClient(); }
  // signal faible pendant 2 min : nouvelle recherche du point d'accès le plus fort (répéteur
  // allumé après coup, carte déplacée) ; au plus une fois toutes les 10 min
  { static uint32_t tFaible = 0, tItin = 0;
    if (netUp && WiFi.status() == WL_CONNECTED && WiFi.RSSI() < -75) {
      if (!tFaible) tFaible = millis();
      if (millis() - tFaible > 120000 && (!tItin || millis() - tItin > 600000) && !busy()) {
        tItin = millis(); tFaible = 0;
        logf("Wi-Fi : signal faible (%d dBm), recherche d'un meilleur point d'accès…\n", (int)WiFi.RSSI());
        WiFi.disconnect(); WiFi.begin(wifiSsid(), wifiPass());
      }
    } else tFaible = 0; }
  // diagnostic réseau, 15 s après la connexion puis toutes les 5 min tant que l'heure manque :
  // force du signal, passerelle, résolution d'un nom (DNS), connexion TCP vers Internet
  static uint32_t tDiag = 0; static bool diagFait = false;
  if (netUp && WiFi.status() == WL_CONNECTED && !busy() && millis() > 20000 &&
      ((!diagFait && millis() - tDiag > 15000) || (!heureConnue() && millis() - tDiag > 120000))) {
    diagFait = true; tDiag = millis();
    char l[200]; int k = snprintf(l, sizeof(l), "Diagnostic réseau : signal %d dBm, canal %d", (int)WiFi.RSSI(), (int)WiFi.channel());
    IPAddress ip; uint32_t t0 = millis();
    bool dns = WiFi.hostByName("pool.ntp.org", ip) == 1;
    k += snprintf(l + k, sizeof(l) - k, " ; DNS %s / %s, pool.ntp.org : %s (%lu ms)", WiFi.dnsIP(0).toString().c_str(), WiFi.dnsIP(1).toString().c_str(),
                  dns ? ip.toString().c_str() : "ÉCHEC", (unsigned long)(millis() - t0));
    bool net;
    { WiFiClient c; t0 = millis();
      net = c.connect(IPAddress(1, 1, 1, 1), 80, 3000);
      k += snprintf(l + k, sizeof(l) - k, " ; Internet (1.1.1.1:80) : %s (%lu ms)", net ? "OK" : "ÉCHEC", (unsigned long)(millis() - t0));
      c.stop(); }
    netDhcpLire();
    snprintf(netDiag, sizeof(netDiag), "Internet (1.1.1.1) : %s  \xC2\xB7  DNS %s : %s", net ? "OK" : "ÉCHEC",
             WiFi.dnsIP(0).toString().c_str(), dns ? "OK" : "ÉCHEC");
    { WiFiClient c; t0 = millis();
      bool ok = c.connect(WiFi.gatewayIP(), 80, 2000);
      snprintf(l + k, sizeof(l) - k, " ; box : %s", ok ? "OK" : "pas de réponse sur le port 80");
      c.stop(); }
    logf("%s\n", l);
  }
}

// diagnostic de la réception série : la broche réellement raccordée à l'entrée RX de l'UART 1,
// les inversions éventuelles, la vitesse et le niveau lu sur GPIO44. Si l'entrée a été détournée
// (autre broche, inversion), elle est remise en place.
#include <soc/gpio_sig_map.h>
#include <soc/gpio_struct.h>
#include <soc/uart_struct.h>
#include <driver/uart.h>
void uartDiag(const char *quand) {
  int sel = GPIO.func_in_sel_cfg[U1RXD_IN_IDX].func_sel;
  int inv = GPIO.func_in_sel_cfg[U1RXD_IN_IDX].sig_in_inv;
  int mat = GPIO.func_in_sel_cfg[U1RXD_IN_IDX].sig_in_sel;
  int rinv = UART1.conf0.rxd_inv;
  logf("UART (%s) : RX lu sur GPIO%d%s%s%s, %lu bauds, GPIO44 = %d, parasites %lu\n", quand, sel,
       mat ? "" : " (hors matrice)", inv ? " INVERSÉ (matrice)" : "", rinv ? " INVERSÉ (UART)" : "",
       (unsigned long)Radio.baudRate(), gpio_get_level((gpio_num_t)PIN_RADIO_RX), (unsigned long)noiseBytes);
  if (sel != PIN_RADIO_RX || inv || rinv || !mat) {
    Radio.setPins(PIN_RADIO_RX, PIN_RADIO_TX);
    uart_set_line_inverse(UART_NUM_1, UART_SIGNAL_INV_DISABLE);
    gpio_pullup_en((gpio_num_t)PIN_RADIO_RX);
    logf("UART : entrée RX remise sur GPIO%d.\n", PIN_RADIO_RX);
  }
}

// ---------------------------------------------------------------- démarrage
// TLS (https) : mémoire de mbedTLS prise en PSRAM. En RAM interne, il ne reste pas un bloc assez grand
// pour la poignée de main avec script.google.com (agenda, Drive, courriels : erreur -1).
static void *tlsCalloc(size_t n, size_t t) {
  void *p = heap_caps_calloc(n, t, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p ? p : heap_caps_calloc(n, t, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}
static void tlsFree(void *p) { heap_caps_free(p); }
void setup() {
  if (psramFound()) mbedtls_platform_set_calloc_free(tlsCalloc, tlsFree);
  pinMode(PIN_PTT, OUTPUT);                           // alternat relâché avant tout le reste
  digitalWrite(PIN_PTT, LOW);
  // ensuite : ligne vers le poste tenue au repos (état haut) par l'UART à 9600 bauds
  Radio.setRxBufferSize(1024);
  Radio.begin(9600, SERIAL_8N1, PIN_RADIO_RX, PIN_RADIO_TX);
  gpio_pullup_en((gpio_num_t)PIN_RADIO_RX);           // RXESP32 tenu au repos (sortie du poste faible ou débranchée)
  logMutex = xSemaphoreCreateMutex();
  { static const char *R[] = {"inconnue", "mise sous tension", "broche EN", "logiciel", "plantage", "chien de garde (int.)",
                              "chien de garde (tâche)", "chien de garde", "sommeil", "baisse de tension", "SDIO"};
    int r = (int)esp_reset_reason();
    logf("Démarrage V" VERSION " : %s\n", r >= 0 && r < 11 ? R[r] : "?"); }
  bool traceOk = traceSetup(PIN_RADIO_TX, PIN_RADIO_RX);
  Wire.begin(PIN_SDA, PIN_SCL);
  horlogeDebut();                                      // horloge I2C (Tiny RTC DS1307 / DS3231) : heure au démarrage
  exio &= ~0x08; ch422Write(); delay(20);            // remise à zéro de la dalle
  exio |= 0x08;  ch422Write(); delay(120);
  CONSOLE.begin(115200);
  uint32_t t0 = millis();
  while (!CONSOLE && millis() - t0 < 1500) delay(10);
  logf("\n=== Quansheng_ESP32 v%s – F4GSC ===\n", VERSION);
  if (!rtcPresent) logf("Horloge I2C : absente (adresse 0x68).\n");
  else if (rtcValide) { char h[12]; heureTexte(h, sizeof(h)); logf("Horloge I2C : heure reprise (%s).\n", h); }
  else logf("Horloge I2C : présente mais pas à l'heure ; elle le sera dès que le Wi-Fi donnera l'heure.\n");
  if (!traceOk) logf("Trace des lignes indisponible (mémoire).\n");

  if (!lcdInit()) logf(psramFound() ? "ÉCRAN : échec d'initialisation.\n" : "ÉCRAN : PSRAM absente -> Outils > PSRAM > Enabled.\n");
  char id[5] = "";
  if (touchInit(id)) logf("Tactile GT911 trouvé (adresse 0x%02X, id %s).\n", gtAddr, id);
  else logf("Tactile : pas de réponse du GT911.\n");

  fsOk = LittleFS.begin(true);
  if (fsOk) depPosCharge();
  if (fsOk) trkCharge();                               // trajets des stations mobiles (ligne rouge)                            // positions des stations comptées (page Départements)
  if (!fsOk) logf("Mémoire de fichiers indisponible : Partition Scheme « Custom » et partitions.csv ?\n");
  else {
    if (!LittleFS.exists("/sauvegardes")) LittleFS.mkdir("/sauvegardes");
    File fi = LittleFS.open(SSTV_PERSO_FIC, "r");       // image SSTV envoyée par la page web
    if (fi && (fi.size() == (size_t)SS_W * 240 * 2 || fi.size() == (size_t)SS_W * SS_H * 2)) {
      int h = fi.size() / (SS_W * 2);
      if (!sstvPerso) sstvPerso = (uint16_t *)heap_caps_calloc(SS_W * SS_H, 2, MALLOC_CAP_SPIRAM);
      if (sstvPerso && fi.read((uint8_t *)sstvPerso, SS_W * h * 2) == (size_t)SS_W * h * 2) { sstvPersoOk = true; sstvPersoH = h; }
    }
    if (fi) fi.close();
  }
  prefs.begin("baofengrig", false);               // nom d'origine gardé : réglages enregistrés conservés
  courbeCharge();                                      // courbe des indicatifs (page Départements › Courbe)
  notifCharge();                                       // notifications par courriel (page web /notif)
  driveCharge();                                       // envoi automatique vers Google Drive (page web /mobile)
  modele = constrain(prefs.getInt("modele", M_BAOFENG), 0, 1);
  radioBaud = prefs.getUInt(vitesseCle(modele), vitesseDefaut(modele));
  if (radioBaud != 9600) Radio.updateBaudRate(radioBaud);
  logf("Poste : %s, %lu bauds.\n", MODELES[modele], (unsigned long)radioBaud);
  if (fsOk) {
    String err;
    if (!loadMemories(err)) logf("%s illisible : %s\n", memFile() + 1, err.c_str());
    logf("%d mémoire(s) chargée(s).\n", memCount());
  }
  aprsInit();                                          // tampons APRS (PSRAM)
  loadPrefs();
  buildMemList();
  connAttente = true; jobCmd = "Connexion au poste";  // triangle + 0 % + « Connexion au poste » jusqu'au 1er échange
  setStatus("");
  drawAll();

  // tâche radio sur le cœur 1 (le Wi-Fi occupe le cœur 0 et la retardait : ACK envoyé 33 ms trop tard)
  xTaskCreatePinnedToCore(radioTaskFn, "radio", 8192, nullptr, 5, &radioTask, 1);
  setupWifi();
  // au démarrage de l'ESP32, la ROM envoie du texte sur GPIO43 = TXESP32 (donc sur RXPoste) : on laisse
  // au poste 4 s de silence pour qu'il l'oublie avant la première séquence
  delay(4000);
  // analyseur en route pour les premiers échanges (après le lancement du Wi-Fi : une capture
  // active pendant la connexion Wi-Fi gênait celle-ci en v3.2)
  if (traceBuf) { traceBoot = true; traceStart(); }
  startJob(J_READ);
}

void loop() {
  static uint32_t lastDraw = 0, lastBusyDraw = 0, lastTouch = 0;
  if (consoleOut.length()) {                         // console USB
    if (logMutex) xSemaphoreTake(logMutex, portMAX_DELAY);
    String c = consoleOut; consoleOut = "";
    if (logMutex) xSemaphoreGive(logMutex);
    if (!passerelle) CONSOLE.print(c.c_str());       // passerelle : l'USB appartient au PC et au poste
  }
  if (passerelle) {                                  // passerelle USB <-> poste
    static uint8_t pb[512];
    static uint32_t lastCnt = 0;
    int n;
    while ((n = CONSOLE.available()) > 0) { n = CONSOLE.read(pb, min(n, (int)sizeof(pb))); if (n <= 0) break; Radio.write(pb, n); passPcRadio += n; }
    while ((n = Radio.available()) > 0) { n = Radio.read(pb, min(n, (int)sizeof(pb))); if (n <= 0) break; CONSOLE.write(pb, n); passRadioPc += n; }
    netService();
    uint32_t nw = millis();
    if (nw - lastTouch >= 15) { lastTouch = nw; pollTouch(); }
    if (nw - lastCnt > 700) { lastCnt = nw; needDraw = true; }
    if (needDraw && nw - lastDraw > 40) { needDraw = false; lastDraw = nw; drawAll(); }
    delay(1);
    return;
  }
  if (!busy()) {                                     // écritures en flash, poste libre seulement
    if (nPendingBk) flushBackups();
    if (prefsPending) { prefsPending = false; savePrefsNow(); }
    if (memsPending) { memsPending = false; saveMemories(); }
  }
  netService();
  satIssAutoBoucle();
  specBoucle();
  ft8Boucle();                                       // FT8 : autre mode lancé, rafraîchissement                                      // spectre : nouveau balayage -> courbe et chute d'eau                                // ISS : mode détecté pendant le passage
  k5Boucle();                                        // Quansheng : fichiers, orbite, armement SO-50, état du suivi
  uint32_t now = millis();
  if (now - lastTouch >= 15) { lastTouch = now; pollTouch(); }
  if (jobDone) {
    jobDone = false;
    JobType t = jobRunning;
    bool ok = jobOk;
    jobFinished();
    // lecture automatique du démarrage : 3 essais
    if (t == J_READ && !ok && !radioRead && readTries < 3) { readTries++; bootRetryAt = now + 3000; }
    if (!busy() && (pendModele >= 0 || pendVit)) {   // choix fait pendant l'échange
      int m = pendModele; uint32_t v = pendVit;
      pendModele = -1; pendVit = 0;
      if (m >= 0) setModele(m);
      if (v) setVitesse(v);
      needDraw = true;
    }
  }
  // moniteur : octets envoyés par le poste hors échange (ex. à sa mise sous tension), dans le journal
  {
    static uint8_t mb[48]; static int mn = 0; static uint32_t mt = 0, minT = 0; static int lines = 0;
    // pas pendant que le S-mètre interroge le Quansheng : sa réponse serait coupée en deux lecteurs
    bool sondeQ = (modele == M_QUANSHENG && sMetreVoulu && radioRead) || k5LiaisonUtilisee();   // ou suivi Doppler, page /k5
    if (!busy() && !sondeQ) {
      while (Radio.available() && mn < (int)sizeof(mb)) { mb[mn++] = rxRead(); mt = now; }
      if (mn && (now - mt > 60 || mn >= (int)sizeof(mb))) {
        if (now - minT > 60000) { minT = now; lines = 0; }
        if (++lines <= 12) {
          char l[160]; int k = 0;
          for (int i = 0; i < mn && k < 150; i++) k += snprintf(l + k, sizeof(l) - k, "%02X ", mb[i]);
          logf("Reçu du poste hors échange (%d octet(s), %lu bauds) : %s\n", mn, (unsigned long)radioBaud, l);
          for (int i = 0; i + 4 < mn; i++)                 // trame Quansheng ? (AB CD, longueur, données brouillées)
            if (mb[i] == 0xAB && mb[i + 1] == 0xCD) {
              int n = mb[i + 2] | (mb[i + 3] << 8), k2 = 0;
              char d[120];
              for (int j = 0; j < n && i + 4 + j < mn && k2 < 110; j++) k2 += snprintf(d + k2, sizeof(d) - k2, "%02X ", mb[i + 4 + j] ^ K5_XOR[j & 15]);
              logf("  trame Quansheng, %d octet(s) de données, désembrouillées : %s\n", n, d);
              break;
            }
        }
        mn = 0;
      }
    } else mn = 0;
  }
  if (trigState == 2 && (int32_t)(now - trigStopMs) >= 0) {   // suite trouvée : fin de la capture déclenchée
    traceStop();
    trigState = 3;
    logf("Trace déclenchée : capture prête (http://%s/trace).\n", WiFi.localIP().toString().c_str());
  }
  if (traceStopAt && (int32_t)(now - traceStopAt) >= 0) { traceStopAt = 0; if (!busy()) traceStop(); }
  if (horlogeBoucle()) { logf("Horloge I2C remise à l'heure (NTP).\n"); if (page == P_OUTILS) setStatus("HORLOGE REMISE À L'HEURE (NTP)", C_VERT); }
  {                                                  // heure de l'en-tête : une fois par seconde
    static time_t lastSec = 0;
    time_t ts = time(nullptr);
    // essais audio : actifs seulement sur la page APRS
    if (page == P_AUDIO && !analogOn) {                // pendant l'émission d'essai, pas de spectre (HP coupé)
      if (auTxOn) { if (auRxOn) auRxStop(); }
      else if (!auRxOn || !auTask) auRxStart();
    }
    else { if (auRxOn) auRxStop(); if (auTxOn && auEssai) auEmission(false); }   // page quittée : fin de l'essai
    if (auTxOn && auEssai && (millis() - auTxT0 > AU_TX_MAX || (auAvecPtt && !txOn))) {
      bool fin = millis() - auTxT0 > AU_TX_MAX;
      auEmission(false); if (fin) setStatus("ESSAI D'ÉMISSION TERMINÉ (30 S)", C_AMBRE);
    }
    if (page == P_APRS) { static uint32_t ta = 0; if (millis() - ta > 5000) { ta = millis(); if (!padOpen && !dlgOpen) needDraw = true; } }
    if (page == P_AUDIO) { static uint32_t vs = 0, td = 0;
      if ((auTxOn ? millis() - td >= 1000 : auRxSeq != vs && millis() - td > 150)) { vs = auRxSeq; td = millis(); if (!padOpen && !dlgOpen) needDraw = true; } }
    if (ton1750) {                                     // salve : ton après la montée, puis fin
      uint32_t d = millis() - ton1750T0;
      if (!auTxOn && d >= T1750_MONTEE && d < T1750_MONTEE + T1750_DUREE && txOn) {
        auTxStart(1750, auNiveau);
        if (!auPwmOk) { logf("1750 Hz : PWM refusée sur GPIO11.\n"); setStatus("PWM IMPOSSIBLE SUR GPIO11", C_ROUGE); ton1750T0 = millis() - T1750_MONTEE - T1750_DUREE; }
      }
      if (d >= T1750_MONTEE + T1750_DUREE || !txOn) {
        bool ok = auTxOn;
        auTxStop(); ton1750 = false;
        if (txOn) { setPtt(false); setStatus(""); }      // pas de message « Réception » après la salve
        logf("1750 Hz : fin de la salve (%lu ms au total, ton %s).\n", (unsigned long)d, ok ? "émis" : "NON émis");
        needDraw = true;
      }
    }
    aprsBoucle();
    meteoBoucle(analogOn);
    if (AGENDA_ACTIF) agendaBoucle();
    { static uint32_t vs = 0; if (agSeq != vs) { vs = agSeq; logf("Agenda : %s\n", agDiag); if (page == P_VFO || analogOn) needDraw = true; } }
    { static int lm = -1; time_t tt = time(nullptr); int mm = (int)((tt / 60) % 1440);   // bandeau : nouvelle minute
      if (mm != lm) { lm = mm; if (page == P_VFO && agOk) needDraw = true; } }
    if (villeNouvelle) { villeNouvelle = false; savePrefs(); }
    { static uint32_t vd = 0; if (villeDiagSeq != vd) { vd = villeDiagSeq; logf("Météo, ville : %s\n", villeDiag); if (page == P_OUTILS) needDraw = true; } }
    { static uint32_t vu = 0; if (meteoSeq != vu) { vu = meteoSeq; if (analogOn) needDraw = true; } }
    if (heureConnue() && ts != lastSec) { lastSec = ts; if (analogOn || ((page == P_VFO || page == P_INFO || page == P_OUTILS) && !padOpen && !dlgOpen && !edOpen && !clkOpen && !ddOpen)) needDraw = true; }
  }
  {                                                  // clignotement « hors bande amateur »
    static uint32_t lastBlink = 0;
    if (millis() - blinkSeen < 1000 && now - lastBlink >= 400) { lastBlink = now; needDraw = true; }
  }
  if (txOn) {                                        // émission : durée limitée, barre mise à jour chaque seconde
    static uint32_t lastTx = 0;
    // millis() et non « now » : txT0 peut être postérieur à « now » (appui pendant ce tour de boucle)
    if (sstvTxEtat != 1 && rttyTxEtat != 1 && (int32_t)(millis() - txT0) >= (int32_t)TOT_MS) { setPtt(false); setStatus("COUPURE AUTOMATIQUE APRÈS " + String(TOT_MS / 1000) + " S (TOT)", C_AMBRE); }   // SSTV : sa propre durée
    else if (now - lastTx >= 1000) { lastTx = now; drawHeaderOnly(); }
  }
  if (autoAt && dirty && (int32_t)(now - autoAt) >= 0 && !busy() && !dlgOpen && !padOpen && !invOn && !txOn) {
    autoAt = 0;
    sendForm();
  }
  if (chAutoAt && (int32_t)(now - chAutoAt) >= 0 && !busy() && !dlgOpen && !padOpen && !edOpen && !txOn) {
    chAutoAt = 0;
    int n = 0;
    for (int i = 0; i < NB_CH; i++) { jobChDirty[i] = chDirty[i]; n += chDirty[i]; chDirty[i] = false; }
    if (n) {
      memcpy(jobMems, mems, sizeof(mems));
      if (n == 1) {
        int c = 0; while (!jobChDirty[c]) c++;
        nextCmd = "Canal " + String(chNum(c)) + (mems[c].used ? (mems[c].nom[0] ? String(" ") + mems[c].nom : String("")) + "  " + fmtFreq(mems[c].rx) : String(" effacé"));
      } else nextCmd = String(n) + " canaux";
      startJob(J_WRCHAN);
    }
  }
  if (traceBoot && !busy() && !bootRetryAt && (radioRead || readTries >= 3) && now > 8000) {
    traceBoot = false; traceStop();                  // fin de la capture du démarrage
    logf("Trace du démarrage disponible : http://%s/trace\n", WiFi.localIP().toString().c_str());
  }
  if (bootRetryAt && now > bootRetryAt && !busy()) { bootRetryAt = 0; logf("Nouvel essai de lecture (%d/3)…\n", readTries); startJob(J_READ); }
  // pendant un échange avec le poste : seule la barre de progression est rafraîchie (en-tête),
  // pour ne pas charger la mémoire PSRAM pendant que la tâche radio travaille
  if (busy() && !needDraw && now - lastBusyDraw > 400) { lastBusyDraw = now; drawHeaderOnly(); }
  { static uint32_t tDef = 0;                          // défilement du bandeau agenda (~25 images/s)
    if (agDefile && !needDraw && !busy() && page == P_VFO && !analogOn && !padOpen && !dlgOpen && !ddOpen && !edOpen && !kbOpen && !clkOpen && !passerelle && now - tDef >= 40) { tDef = now; drawHeaderOnly(); } }
  if (needDraw && now - lastDraw > 40) { needDraw = false; lastDraw = now; drawAll(); }
  if (CONSOLE.available()) {
    char c = CONSOLE.read();
    if (c == '1' || c == 'l') startJob(J_READ);
  }
  delay(2);
}
