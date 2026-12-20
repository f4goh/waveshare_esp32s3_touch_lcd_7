#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "app/app.h"
#include "app/fm.h"
#include "bsp/dp32g030/gpio.h"
#include "driver/bk1080.h"
#include "driver/bk4819.h"
#include "frequencies.h"
#include "functions.h"
#include "helper/battery.h"
#include "misc.h"
#include "radio.h"
#include "app/uart.h"
#include "driver/gpio.h"
#include "app/extcmd.h"
bool EXTCMD_Handle(const uint8_t *pBuffer, uint32_t Timestamp);
void EXTCMD_Poll(void);

/* ---- état simulé du poste ---- */
volatile uint32_t T_GpioC = 0;
FUNCTION_Type_t gCurrentFunction = FUNCTION_FOREGROUND;
bool gEnableSpeaker = true, gFmRadioMode = false, gRxIdleMode = false, gUpdateDisplay;
uint16_t gVoxResumeCountdown;
uint16_t gBatteryVoltageAverage = 780;
static FREQ_Config_t rxc = { .Frequency = 14580000 };
static VFO_Info_t vfo; VFO_Info_t *gTxVfo = &vfo, *gRxVfo = &vfo;
const uint32_t LowerLimitFrequencyBandTable[7] = {1800000,10800000,13600000,17400000,35000000,40000000,47000000};
const uint32_t UpperLimitFrequencyBandTable[7] = {10799990,13599990,17399990,34999990,39999990,46999990,60000000};
FREQUENCY_Band_t FREQUENCY_GetBand(uint32_t f){ (void)f; return 2; }
void APP_InjectKey(KEY_Code_t k, bool a, bool b){ (void)k;(void)a;(void)b; }
void RADIO_ConfigureSquelchAndOutputPower(VFO_Info_t *p){(void)p;}
static int setupN = 0, monN = 0, bwNarrow = 0; static uint16_t reg3D = 0x2AAB, reg73 = 0x0000, reg47 = 0;
void RADIO_SetupRegisters(bool b){ setupN++; if (b) gCurrentFunction = FUNCTION_FOREGROUND; bwNarrow = 0; }
void RADIO_SelectVfos(void){}
void BK4819_SetFilterBandwidth(BK4819_FilterBandwidth_t w){ bwNarrow = (w == BK4819_FILTER_BW_NARROW); }
void APP_StartListening(FUNCTION_Type_t f){ monN++; BK4819_SetAF(gRxVfo->IsAM ? BK4819_AF_AM : BK4819_AF_OPEN); gCurrentFunction = f; }

static uint32_t t = 0;                     /* ms simulées */
static uint16_t reg71 = 0x1234; static int tonOn = 0, nbTons = 0, tonHz = 0, sleepN = 0, rxOnN = 0, fmMute = -1, setFreqN = 0;
static uint32_t tonDebut, sonMs[8], hpTemps = 0, hpDepuis = 0; static int tonsAvecHp = 0;
static char journal[4000]; static int jl;
#define J(...) (jl += snprintf(journal + jl, sizeof journal - jl, __VA_ARGS__))
static int hp(void){ return (T_GpioC >> GPIOC_PIN_AUDIO_PATH) & 1; }
void GPIO_SetBit(volatile uint32_t *r, uint8_t b){ if (r==&T_GpioC && !hp()) hpDepuis = t; *r |= 1u<<b; }
void GPIO_ClearBit(volatile uint32_t *r, uint8_t b){ if (r==&T_GpioC && hp()) hpTemps += t - hpDepuis; *r &= ~(1u<<b); }
void SYSTEM_DelayMs(uint32_t ms){ t += ms; }
static uint16_t reg13 = 0x03BE, reg7E = 0x302E, reg49 = 0x2A38;
uint16_t BK4819_ReadRegister(BK4819_REGISTER_t r){ return r==BK4819_REG_71 ? reg71 : r==0x73 ? reg73 : r==0x13 ? reg13 : r==0x7E ? reg7E : r==0x49 ? reg49 : 0; }
void BK4819_WriteRegister(BK4819_REGISTER_t r, uint16_t d){ if (r==BK4819_REG_71) reg71 = d; if (r==0x3D) reg3D = d; if (r==0x73) reg73 = d; if (r==BK4819_REG_47) reg47 = d; if (r==0x13) reg13 = d; if (r==0x7E) reg7E = d; if (r==0x49) reg49 = d; }
void BK4819_PlayTone(uint16_t f, bool g){ (void)g; tonHz = f; reg71 = 0xBEEF; }
void BK4819_ExitTxMute(void){ tonOn = 1; tonDebut = t; if (hp()) tonsAvecHp++; }
void BK4819_EnterTxMute(void){ if (tonOn) { sonMs[nbTons++ & 7] = t - tonDebut; J("   bip %d : %d Hz, %u ms (t=%u ms)\n", nbTons, tonHz, (unsigned)(t - tonDebut), (unsigned)tonDebut); } tonOn = 0; }
void BK4819_TurnsOffTones_TurnsOnRX(void){ BK4819_SetAF(BK4819_AF_MUTE); J("   fin des bips, récepteur remis en route (t=%u ms)\n", (unsigned)t); }
void BK4819_RX_TurnOn(void){ rxOnN++; }
void BK4819_Sleep(void){ sleepN++; }
static uint32_t fCour = 0; static int scanMode = 0, nPts = 0;
void SYSTICK_DelayUs(uint32_t us){ t += us / 1000; }
uint16_t BK4819_GetRSSI(void){ nPts++; long d = labs((long)fCour - 14582500); int dbm = d < 1250 ? -70 : d < 2500 ? -100 : -130; return (uint16_t)((dbm + 160) * 2); }
void BK4819_SetFrequency(uint32_t f){ fCour = f; if (scanMode) return; setFreqN++; J("   récepteur recalé sur %lu.%05lu MHz\n", (unsigned long)(f/100000), (unsigned long)(f%100000)); }
void BK4819_SelectFilter(uint32_t f){ (void)f; }
void BK1080_Mute(bool m){ fmMute = m; J("   radio FM %s\n", m ? "coupée" : "rétablie"); }
static uint8_t rep[300]; static int repN;
void UART_SendExtReply(void *p, uint16_t n){ memcpy(rep, p, n); repN = n; }

/* ---- trame construite EXACTEMENT comme la carte (quansheng.h : k5Ext + k5Ton) ---- */
static const uint32_t TS = 0x6A0B1C2D;
static int envoyer(uint16_t id, const uint8_t *par, int n) {
  uint8_t p[8 + 64]; repN = 0;
  p[0] = id & 0xFF; p[1] = id >> 8; p[2] = 4 + n; p[3] = 0;
  memcpy(p + 4, &TS, 4);
  if (n) memcpy(p + 8, par, n);
  EXTCMD_Handle(p, TS);
  if (repN < 5 || (rep[0] | rep[1] << 8) != id + 1) return -1;
  return rep[4];
}
static int k5Ton(uint16_t hz, uint16_t ms, uint8_t nb, uint16_t silence) {
  uint8_t p[7] = {(uint8_t)hz, (uint8_t)(hz >> 8), (uint8_t)ms, (uint8_t)(ms >> 8), nb, (uint8_t)silence, (uint8_t)(silence >> 8)};
  return envoyer(0x060B, p, 7);
}
static void raz(void){ t = 0; nbTons = 0; tonsAvecHp = 0; hpTemps = 0; sleepN = rxOnN = setFreqN = 0; fmMute = -1; jl = 0; journal[0] = 0; reg71 = 0x1234; T_GpioC = 1u << GPIOC_PIN_AUDIO_PATH; hpDepuis = 0; }
static int ok = 0, ko = 0;
#define VERIF(c, txt) do { if (c) { ok++; printf("  OK   %s\n", txt); } else { ko++; printf("  ÉCHEC %s\n", txt); } } while (0)
static const char *ST[] = {"accepté","paramètre","hors limites","occupé","différé"};

int main(void) {
  vfo.pRX = &rxc;
  printf("1) La carte interroge le poste (0x0601 INFO)\n");
  int st = envoyer(0x0601, NULL, 0);
  int ver = rep[8], nb = rep[9], a060B = 0;
  for (int i = 0; i < nb; i++) { int id = rep[10+2*i] | rep[11+2*i] << 8; printf("   commande 0x%04X\n", id); if (id == 0x060B) a060B = 1; }
  VERIF(st == 0 && ver == 7, "protocole version 7");
  VERIF(a060B, "0x060B annoncée : la carte choisira le haut-parleur du poste");
  { int a = 0; for (int i = 0; i < nb; i++) if ((rep[10+2*i] | rep[11+2*i] << 8) == 0x060D) a = 1; VERIF(a, "0x060D annoncée : BLU possible"); }

  printf("\n2) Lever du satellite, poste en réception sur 145.800 : 3 bips de 1750 Hz\n");
  raz(); gCurrentFunction = FUNCTION_RECEIVE;
  st = k5Ton(1750, 300, 3, 200); printf("   réponse du poste : %d (%s)\n", st, st>=0?ST[st]:"aucune");
  VERIF(st == 4, "commande acceptée (jouée au tick suivant)");
  EXTCMD_Poll(); printf("%s", journal);
  VERIF(nbTons == 3 && tonHz == 1750, "3 bips à 1750 Hz");
  VERIF(sonMs[0] == 300 && sonMs[1] == 300 && sonMs[2] == 300, "chaque bip dure 300 ms");
  VERIF(tonsAvecHp == 3, "haut-parleur ouvert pendant chaque bip");
  VERIF(reg71 == 0x1234, "registre de ton du BK4819 rétabli");
  VERIF(hp() == 1, "haut-parleur rendu à la réception à la fin");
  VERIF(setFreqN == 1, "récepteur recalé sur sa fréquence");
  printf("   durée totale : %u ms\n", (unsigned)t);
  st = 0; EXTCMD_Poll(); VERIF(nbTons == 3, "joué une seule fois");

  printf("\n3) Demande pendant que le poste émet\n");
  raz(); gCurrentFunction = FUNCTION_TRANSMIT;
  st = k5Ton(1750, 300, 3, 200); printf("   réponse : %d (%s)\n", st, ST[st]);
  EXTCMD_Poll();
  VERIF(st == 3 && nbTons == 0, "refusée, aucun son pendant l'émission");

  printf("\n4) Émission lancée entre l'acceptation et le tick\n");
  raz(); gCurrentFunction = FUNCTION_RECEIVE; st = k5Ton(1750, 300, 3, 200);
  gCurrentFunction = FUNCTION_TRANSMIT; EXTCMD_Poll();
  VERIF(nbTons == 0, "rien n'est joué pendant l'émission");
  gCurrentFunction = FUNCTION_RECEIVE; EXTCMD_Poll();
  VERIF(nbTons == 3, "les bips sont joués à la fin de l'émission");

  printf("\n5) Deuxième demande avant que la première soit jouée\n");
  raz(); st = k5Ton(1750, 300, 3, 200); int st2 = k5Ton(1750, 300, 3, 200); EXTCMD_Poll();
  VERIF(st == 4 && st2 == 3 && nbTons == 3, "la seconde est refusée (occupé), pas de doublon");

  printf("\n6) Poste en veille (économie d'énergie)\n");
  raz(); gCurrentFunction = FUNCTION_POWER_SAVE; gRxIdleMode = true; k5Ton(1750, 300, 3, 200); EXTCMD_Poll();
  VERIF(nbTons == 3 && rxOnN == 1 && sleepN == 1, "réveillé pour les bips puis remis en veille");
  gRxIdleMode = false;

  printf("\n8) Contrôle des paramètres\n");
  raz();
  VERIF(k5Ton(50, 300, 3, 200) == 2, "50 Hz refusé");
  VERIF(k5Ton(1750, 300, 6, 200) == 2, "6 bips refusés (5 au plus)");
  VERIF(k5Ton(1750, 5000, 1, 200) == 2, "5 s refusé (2 s au plus)");
  { uint8_t p[4] = {0xD6,0x06,0x2C,0x01}; VERIF(envoyer(0x060B, p, 4) == 1, "trame trop courte refusée"); }
  { uint8_t p[5] = {0xD6,0x06,0x2C,0x01,2}; VERIF(envoyer(0x060B, p, 5) == 4, "sans silence précisé : accepté (200 ms par défaut)"); EXTCMD_Poll(); VERIF(nbTons == 2, "2 bips joués"); }
  VERIF(nbTons == 2, "aucun son pour les demandes refusées");


  printf("\n9) Réception BLU (0x060D SET_MODE)\n");
  #define AF() ((reg47 >> 8) & 15)
  raz(); gCurrentFunction = FUNCTION_FOREGROUND; rxc.Frequency = 43564000;
  { uint8_t m = 1; st = envoyer(0x060D, &m, 1); } printf("   réponse : %d (%s)\n", st, ST[st]);
  EXTCMD_Poll();
  VERIF(st == 4, "mode BLU accepté");
  VERIF(gCurrentFunction == FUNCTION_MONITOR, "écoute permanente (squelch ouvert)");
  VERIF(AF() == 5, "démodulateur USB (AF 5)");
  VERIF(reg3D == 0 && (reg73 & 0x10), "registre 0x3D à 0 et AFC coupé");
  VERIF(bwNarrow, "bande étroite");
  printf("   bips pendant l'écoute BLU :\n"); jl = 0; journal[0] = 0; nbTons = 0;
  k5Ton(1750, 300, 3, 200); EXTCMD_Poll(); printf("%s", journal);
  VERIF(nbTons == 3 && AF() == 5, "après les bips, le son BLU est rouvert");
  RADIO_SetupRegisters(true); EXTCMD_Poll();
  VERIF(gCurrentFunction == FUNCTION_MONITOR && AF() == 5 && bwNarrow, "sorti de l'écoute (touche, reconfiguration) : y revient en BLU");
  gCurrentFunction = FUNCTION_TRANSMIT; { uint8_t m = 0; st = envoyer(0x060D, &m, 1); }
  VERIF(st == 3, "changement de mode refusé pendant l'émission");
  gCurrentFunction = FUNCTION_MONITOR;
  { uint8_t m = 2; VERIF(envoyer(0x060D, &m, 1) == 2, "mode 2 inconnu refusé"); }
  { uint8_t m = 0; st = envoyer(0x060D, &m, 1); } EXTCMD_Poll();
  VERIF(st == 4 && gCurrentFunction == FUNCTION_FOREGROUND, "retour au mode normal, squelch normal");
  VERIF(reg3D == 0x2AAB && !(reg73 & 0x10), "registres FM rétablis (0x3D, AFC)");
  BK4819_SetAF(BK4819_AF_OPEN); VERIF(AF() == 1, "son FM normal à la réception suivante");
  EXTCMD_Poll(); VERIF(gCurrentFunction == FUNCTION_FOREGROUND, "plus de retour forcé à l'écoute");

  printf("\n10) Bips en réception FM : le son reçu revient\n");
  raz(); gCurrentFunction = FUNCTION_RECEIVE; BK4819_SetAF(BK4819_AF_OPEN); k5Ton(1750, 300, 3, 200); EXTCMD_Poll();
  VERIF(nbTons == 3 && AF() == 1, "son FM rouvert après les bips");
  printf("\n11) Analyseur de spectre (0x060F SCAN) : 144.800 à 146.000 MHz, pas 12,5 kHz\n");
  raz(); gCurrentFunction = FUNCTION_RECEIVE; rxc.Frequency = 14580000; vfo.CHANNEL_BANDWIDTH = BK4819_FILTER_BW_WIDE; gExtSsb = 0;
  {
    uint32_t debut = 14480000; uint16_t pas = 1250; uint8_t nb = 97, att = 30, bw = 1;
    uint8_t p[9]; memcpy(p, &debut, 4); memcpy(p + 4, &pas, 2); p[6] = nb; p[7] = att; p[8] = bw;
    scanMode = 1; nPts = 0; st = envoyer(0x060F, p, 9);
    VERIF(st == 4 && nPts == 0, "demande accept\xC3\xA9" "e tout de suite (diff\xC3\xA9r\xC3\xA9" "e), rien mesur\xC3\xA9 dans le traitement de la commande");
    repN = 0; EXTCMD_Poll(); scanMode = 0; st = rep[4];
    VERIF(repN > 8 && (rep[0] | rep[1] << 8) == 0x0610, "seconde r\xC3\xA9ponse 0x0610 envoy\xC3\xA9" "e au tick suivant");
    int n = rep[2] - 4, pic = -1, vmax = -1;
    for (int i = 0; i < n; i++) if (rep[8 + i] > vmax) { vmax = rep[8 + i]; pic = i; }
    printf("   réponse : %d, %d points, pic %d dBm à %.4f MHz, plancher %d dBm, durée %u ms\n", st, n, vmax - 160, (debut + pas * pic) / 100000.0, rep[8] - 160, (unsigned)t);
    VERIF(st == 0 && n == 97 && nPts == 97, "97 points mesurés et renvoyés");
    VERIF(pic == 82 && vmax - 160 == -70, "signal APRS trouvé sur 145.825 à -70 dBm");
    VERIF(rep[8] - 160 == -130, "bruit de fond -130 dBm");
    VERIF(fCour == 14580000, "poste revenu sur 145.800");
    VERIF(!bwNarrow, "filtre large du canal rétabli");
    VERIF(hp() == 1, "haut-parleur rétabli");
    p[6] = 129; VERIF(envoyer(0x060F, p, 9) == 2, "plus de 128 points refusé");
    p[6] = 10; p[7] = 1; VERIF(envoyer(0x060F, p, 9) == 2, "attente trop courte refusée");
    p[7] = 30; debut = 130000000; memcpy(p, &debut, 4); VERIF(envoyer(0x060F, p, 9) == 2, "au-delà de 1300 MHz refusé");
    debut = 14480000; memcpy(p, &debut, 4); gCurrentFunction = FUNCTION_TRANSMIT;
    VERIF(envoyer(0x060F, p, 9) == 3, "refusé pendant l'émission");
  }

  printf("\n12) Gain et AGC (0x0611 SET_GAIN)\n");
  #define GA(g, a) ({ uint8_t m[2] = {g, a}; envoyer(0x0611, m, 2); })
  raz(); gCurrentFunction = FUNCTION_RECEIVE;
  st = GA(1, 3); printf("   gain max, AGC arr\xC3\xAAt : REG_13 0x%04X, REG_49 0x%04X, REG_7E 0x%04X\n", reg13, reg49, reg7E);
  VERIF(st == 0 && reg13 == 0x03FE && (reg7E & 0x8000) && ((reg7E >> 12) & 7) == 3, "gain maximum fixe (AGC arr\xC3\xAAt\xC3\xA9)");
  reg7E = 0x302E; EXTCMD_Poll();
  VERIF((reg7E & 0x8000) && reg13 == 0x03FE, "apr\xC3\xA8s une \xC3\xA9mission, r\xC3\xA9glage r\xC3\xA9tabli");
  GA(1, 0); VERIF(reg13 == 0x03FE && !(reg7E & 0x8000) && reg49 == 0x2A38, "gain max avec AGC automatique (seuils d'origine)");
  GA(0, 1); VERIF(reg13 == 0x03BE && !(reg7E & 0x8000) && reg49 == 0x3248, "AGC tardif : seuils 100 / 72 dB");
  GA(0, 2); VERIF(reg49 == 0x2228, "AGC pr\xC3\xA9" "coce : seuils 68 / 40 dB");
  GA(3, 3); VERIF(reg13 == 0x031E && (reg7E & 0x8000), "-20 dB fixe");
  GA(2, 0); VERIF(reg13 == 0x035E && !(reg7E & 0x8000), "-10 dB, AGC automatique");
  reg13 = 0x03BE; EXTCMD_Poll(); VERIF(reg13 == 0x035E, "table d'AGC r\xC3\xA9\xC3\xA9" "crite si elle a chang\xC3\xA9");
  GA(0, 0); VERIF(reg13 == 0x03BE && reg7E == 0x302E && reg49 == 0x2A38, "retour aux registres d'origine");
  reg7E = 0x1234; EXTCMD_Poll(); VERIF(reg7E == 0x1234, "r\xC3\xA9glage d'origine : plus rien de forc\xC3\xA9");
  reg7E = 0x302E;
  { uint8_t m = 1; envoyer(0x0611, &m, 1); } VERIF(reg13 == 0x03FE && (reg7E & 0x8000), "1 octet (K5EXT5) : 1 = maximum fixe");
  { uint8_t m = 0; envoyer(0x0611, &m, 1); } VERIF(reg13 == 0x03BE && !(reg7E & 0x8000), "1 octet : 0 = automatique");
  VERIF(GA(4, 0) == 2 && GA(0, 4) == 2, "valeurs inconnues refus\xC3\xA9" "es");
  gCurrentFunction = FUNCTION_TRANSMIT; VERIF(GA(1, 0) == 3, "refus\xC3\xA9 pendant l'\xC3\xA9mission");

  printf("\nRésultat : %d vérifications réussies, %d échecs\n", ok, ko);
  return ko != 0;
}
