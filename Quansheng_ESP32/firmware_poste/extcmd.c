/* Commandes série étendues pour UV-K5 (pilotage par ESP32)
 * Voir app/extcmd.h pour le format des trames.
 *
 * POUR AJOUTER UNE COMMANDE :
 *   1. choisir un ID impair libre (0x0609, 0x060B, ...) et le déclarer dans extcmd.h ;
 *   2. écrire un gestionnaire  static uint8_t CMD_Xxx(const uint8_t *pParams,
 *        uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)  qui renvoie un statut EXT_xxx ;
 *   3. l'ajouter dans le tableau Commands[] en bas de ce fichier.
 *   Règle : un gestionnaire s'exécute interruptions masquées, il doit rester court
 *   (< 1 ms). Tout ce qui est long (délais, RADIO_SetupRegisters, touches)
 *   se fait dans EXTCMD_Poll() via un drapeau.
 *
 * Licence : Apache 2.0, comme le reste du firmware.
 */

#include <string.h>
#include "app/app.h"
#if defined(ENABLE_FMRADIO)
#include "app/fm.h"
#include "driver/bk1080.h"
#endif
#include "bsp/dp32g030/gpio.h"
#include "driver/gpio.h"
#include "driver/system.h"
#include "driver/systick.h"
#include "app/extcmd.h"
#include "app/uart.h"
#include "driver/bk4819.h"
#include "driver/keyboard.h"
#include "frequencies.h"
#include "functions.h"
#include "helper/battery.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"

#define ARRAY_COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	uint16_t ID;
	uint16_t Size;
} ExtHeader_t;

typedef struct {
	ExtHeader_t Header;
	uint8_t Status;
	uint8_t Padding[3];
	uint8_t Data[132];                  /* 128 points du balayage (0x060F) */
} ExtReply_t;

typedef uint8_t (*ExtHandler_t)(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize);

typedef struct {
	uint16_t ID;
	uint8_t MinSize;          /* taille minimale des paramètres (après le timestamp) */
	ExtHandler_t Handler;
} ExtCommand_t;

/* ------------------------------------------------------------------------- */
/* État partagé avec EXTCMD_Poll()                                            */
/* ------------------------------------------------------------------------- */

static volatile bool gFullSetupPending;
static volatile bool gTxpUpdatePending;

#define KEY_QUEUE_SIZE   16
#define KEY_PRESS_TICKS   5   /* 50 ms appuyé pour un appui court   */
#define KEY_HOLD_TICKS   20   /* 200 ms avant l'événement "maintenu" */
#define KEY_GAP_TICKS     5   /* 50 ms entre deux touches            */

typedef struct {
	uint8_t Key;
	uint8_t Action;
} KeyEvent_t;

static KeyEvent_t KeyQueue[KEY_QUEUE_SIZE];
static volatile uint8_t KeyHead;
static volatile uint8_t KeyTail;

enum {
	KEYPHASE_IDLE = 0,
	KEYPHASE_PRESSED,
	KEYPHASE_HELD,
	KEYPHASE_GAP,
};
static uint8_t KeyPhase;
static uint8_t KeyTimer;
static KeyEvent_t KeyCurrent;

/* ------------------------------------------------------------------------- */
/* Outils                                                                     */
/* ------------------------------------------------------------------------- */

static bool IsValidFrequency(uint32_t Frequency)
{
	return Frequency >= LowerLimitFrequencyBandTable[0]
		&& Frequency <= UpperLimitFrequencyBandTable[ARRAY_COUNT(UpperLimitFrequencyBandTable) - 1];
}

/* Changement de fréquence rapide : seuls les registres de fréquence du BK4819
 * sont modifiés, puis la PLL est relancée. Pas de coupure de la chaîne audio,
 * pas d'écriture EEPROM. Durée < 1 ms. */
static void FastRetune(uint32_t Frequency)
{
	const uint16_t Reg30 = BK4819_ReadRegister(BK4819_REG_30);

	BK4819_SetFrequency(Frequency);
	BK4819_SelectFilter(Frequency);
	BK4819_WriteRegister(BK4819_REG_30, 0);
	BK4819_WriteRegister(BK4819_REG_30, Reg30);
}

/* ------------------------------------------------------------------------- */
/* 0x0601 INFO : version du protocole et liste des commandes disponibles      */
/* Réponse : uint8 Version | uint8 Nombre | uint16 IDs[Nombre]                */
/* ------------------------------------------------------------------------- */

static uint8_t CMD_Info(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize);

/* ------------------------------------------------------------------------- */
/* 0x0603 SET_FREQ : fréquences RX et TX en unités de 10 Hz                   */
/* Paramètres : uint32 Rx | uint32 Tx | uint8 Flags  (0 = inchangée)          */
/* ------------------------------------------------------------------------- */

static uint8_t CMD_SetFreq(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	VFO_Info_t *pVfo = gTxVfo;
	uint32_t Rx;
	uint32_t Tx;
	uint8_t Flags;
	bool bNeedFull;

	(void)Size;
	(void)pOut;
	(void)pOutSize;

	memcpy(&Rx, pParams + 0, 4);
	memcpy(&Tx, pParams + 4, 4);
	Flags = pParams[8];

	if ((Rx != 0 && !IsValidFrequency(Rx)) || (Tx != 0 && !IsValidFrequency(Tx))) {
		return EXT_ERR_RANGE;
	}

	/* Un changement de bande en réception impose de recharger les seuils de
	 * squelch : reconfiguration complète. Idem si la double veille est active
	 * (VFO de réception différent du VFO sélectionné). */
	bNeedFull = (Flags & EXT_FREQ_FORCE_FULL) != 0 || gRxVfo != gTxVfo;
	if (Rx != 0 && FREQUENCY_GetBand(Rx) != FREQUENCY_GetBand(pVfo->pRX->Frequency)) {
		bNeedFull = true;
	}

	if (Rx != 0) {
		pVfo->pRX->Frequency = Rx;
	}
	if (Tx != 0) {
		pVfo->pTX->Frequency = Tx;
		gTxpUpdatePending = true;   /* puissance TX recalculée (calibration par bande) */
	}

	/* Décalage gardé cohérent avec TX : si le firmware recalcule un jour la
	 * fréquence d'émission (RADIO_ApplyOffset), il retrouve la même. */
	if (!pVfo->FrequencyReverse) {
		const uint32_t R = pVfo->ConfigRX.Frequency;
		const uint32_t T = pVfo->ConfigTX.Frequency;

		pVfo->FREQUENCY_OF_DEVIATION = (T > R) ? T - R : R - T;
		pVfo->FREQUENCY_DEVIATION_SETTING = (T == R) ? FREQUENCY_DEVIATION_OFF
			: (T > R) ? FREQUENCY_DEVIATION_ADD : FREQUENCY_DEVIATION_SUB;
	}
	if (Flags & EXT_FREQ_UPDATE_DISPLAY) {
		gUpdateDisplay = true;
	}

	/* Seule la fréquence TX change : elle est enregistrée, la puissance est
	 * recalculée au tick suivant (10 ms), bien avant tout appui sur le PTT. */
	if (Rx == 0) {
		return EXT_OK;
	}

	if (gCurrentFunction == FUNCTION_TRANSMIT) {
		/* En émission : la nouvelle fréquence RX sera prise en compte
		 * automatiquement au retour en réception. */
		if (bNeedFull) {
			gFullSetupPending = true;
		}
		return EXT_DEFERRED;
	}

	if (bNeedFull) {
		gFullSetupPending = true;
		return EXT_DEFERRED;
	}

	FastRetune(Rx);
	return EXT_OK;
}

/* ------------------------------------------------------------------------- */
/* 0x0605 GET_STATUS : état complet en une seule requête                      */
/* Réponse (16 octets) :                                                       */
/*   uint32 Rx | uint32 Tx | uint16 RSSI | uint8 Noise | uint8 Glitch |       */
/*   uint16 Batterie (10 mV) | uint8 Fonction | uint8 Drapeaux                 */
/*   Fonction : 0 repos, 1 émission, 2 monitor, 3 signal détecté,             */
/*              4 réception, 5 économie d'énergie                             */
/*   Drapeaux : bit0 squelch ouvert, bit1 double veille active,               */
/*              bit2 reconfiguration en attente                               */
/* ------------------------------------------------------------------------- */

static uint8_t CMD_GetStatus(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	const uint32_t Rx = gTxVfo->pRX->Frequency;
	const uint32_t Tx = gTxVfo->pTX->Frequency;
	const uint16_t Rssi = BK4819_ReadRegister(BK4819_REG_67) & 0x01FF;
	const uint16_t Battery = gBatteryVoltageAverage;
	uint8_t Flags = 0;

	(void)pParams;
	(void)Size;

	if (gCurrentFunction == FUNCTION_RECEIVE || gCurrentFunction == FUNCTION_MONITOR) {
		Flags |= 0x01;
	}
	if (gRxVfo != gTxVfo) {
		Flags |= 0x02;
	}
	if (gFullSetupPending || gTxpUpdatePending) {
		Flags |= 0x04;
	}

	memcpy(pOut + 0, &Rx, 4);
	memcpy(pOut + 4, &Tx, 4);
	memcpy(pOut + 8, &Rssi, 2);
	pOut[10] = BK4819_ReadRegister(BK4819_REG_65) & 0x007F;
	pOut[11] = BK4819_ReadRegister(BK4819_REG_63) & 0x00FF;
	memcpy(pOut + 12, &Battery, 2);
	pOut[14] = (uint8_t)gCurrentFunction;
	pOut[15] = Flags;
	*pOutSize = 16;

	return EXT_OK;
}

/* ------------------------------------------------------------------------- */
/* 0x0607 KEY : simulation de touches (file de 16 touches)                    */
/* Paramètres : uint8 Action (0 court, 1 long) | uint8 Nombre | uint8 Codes[] */
/* Codes : 0-9, 10 MENU, 11 HAUT, 12 BAS, 13 EXIT, 14 *, 15 F,               */
/*         22 latérale 2, 23 latérale 1. Le PTT est refusé (géré par         */
/*         l'interface matérielle).                                           */
/* Réponse : uint8 place restante dans la file                                */
/* ------------------------------------------------------------------------- */

static uint8_t KeyQueueFree(void)
{
	return (uint8_t)(KEY_QUEUE_SIZE - 1 - ((KeyHead - KeyTail) & (KEY_QUEUE_SIZE - 1)));
}

static bool IsInjectableKey(uint8_t Key)
{
	return Key <= KEY_F || Key == KEY_SIDE1 || Key == KEY_SIDE2;
}

static uint8_t CMD_Key(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	const uint8_t Action = pParams[0];
	const uint8_t Count = pParams[1];
	uint8_t i;

	if (Action > EXT_KEY_LONG || Count == 0 || Size < 2U + Count) {
		return EXT_ERR_PARAM;
	}
	for (i = 0; i < Count; i++) {
		if (!IsInjectableKey(pParams[2 + i])) {
			return EXT_ERR_PARAM;
		}
	}
	if (Count > KeyQueueFree()) {
		pOut[0] = KeyQueueFree();
		*pOutSize = 1;
		return EXT_ERR_BUSY;
	}
	for (i = 0; i < Count; i++) {
		KeyQueue[KeyHead].Key = pParams[2 + i];
		KeyQueue[KeyHead].Action = Action;
		KeyHead = (KeyHead + 1) & (KEY_QUEUE_SIZE - 1);
	}
	pOut[0] = KeyQueueFree();
	*pOutSize = 1;

	return EXT_DEFERRED;
}

/* ------------------------------------------------------------------------- */
/* 0x0609 SET_TONE : sous-ton CTCSS / DCS en mémoire vive (pas d'EEPROM)      */
/* Paramètres : uint8 Sens (bit0 RX, bit1 TX) | uint8 Type | uint8 Code       */
/*   Type : 0 aucun, 1 CTCSS (Code 0-49, ordre du firmware : 0 = 67,0 Hz),   */
/*          2 DCS, 3 DCS inversé (Code 0-103)                                 */
/*   TX : pris en compte au prochain passage en émission.                     */
/*   RX : reconfiguration du récepteur au tick suivant (réponse « différé »). */
/* ------------------------------------------------------------------------- */

static uint8_t CMD_SetTone(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	VFO_Info_t *pVfo = gTxVfo;
	const uint8_t Which = pParams[0];
	const uint8_t Type = pParams[1];
	const uint8_t Code = pParams[2];

	(void)Size;
	(void)pOut;
	(void)pOutSize;

	if ((Which & (EXT_TONE_RX | EXT_TONE_TX)) == 0 || (Which & ~(EXT_TONE_RX | EXT_TONE_TX)) != 0) {
		return EXT_ERR_PARAM;
	}
	if (Type > CODE_TYPE_REVERSE_DIGITAL) {
		return EXT_ERR_PARAM;
	}
	if ((Type == CODE_TYPE_CONTINUOUS_TONE && Code >= 50) || (Type >= CODE_TYPE_DIGITAL && Code >= 104)) {
		return EXT_ERR_RANGE;
	}

	if (Which & EXT_TONE_TX) {
		pVfo->pTX->CodeType = (DCS_CodeType_t)Type;
		pVfo->pTX->Code = (Type == CODE_TYPE_OFF) ? 0 : Code;
	}
	if (Which & EXT_TONE_RX) {
		pVfo->pRX->CodeType = (DCS_CodeType_t)Type;
		pVfo->pRX->Code = (Type == CODE_TYPE_OFF) ? 0 : Code;
		gFullSetupPending = true;
		return EXT_DEFERRED;
	}

	return EXT_OK;
}

/* ------------------------------------------------------------------------- */
/* 0x060B PLAY_TONE : ton joué sur le HAUT-PARLEUR du poste (comme les bips    */
/* de touches), sans émettre.                                                  */
/* Paramètres : uint16 Fréquence (Hz, 100-4000) | uint16 Durée (ms, 20-2000) | */
/*              uint8 Nombre (1-5) [| uint16 Silence (ms, 20-2000, déf. 200)]  */
/* Refusé pendant l'émission (EXT_ERR_BUSY). Joué au tick suivant (différé).  */
/* ------------------------------------------------------------------------- */

static volatile bool gTonePending;
static volatile uint16_t gToneFreq, gToneMs, gToneGap;
static volatile uint8_t gToneCount;

static uint8_t CMD_PlayTone(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	uint16_t Freq, Ms, Gap = 200;
	uint8_t Count;

	(void)pOut;
	(void)pOutSize;

	memcpy(&Freq, pParams + 0, 2);
	memcpy(&Ms, pParams + 2, 2);
	Count = pParams[4];
	if (Size >= 7) {
		memcpy(&Gap, pParams + 5, 2);
	}
	if (Freq < 100 || Freq > 4000 || Ms < 20 || Ms > 2000 || Count < 1 || Count > 5 || Gap < 20 || Gap > 2000) {
		return EXT_ERR_RANGE;
	}
	if (gCurrentFunction == FUNCTION_TRANSMIT || gTonePending) {
		return EXT_ERR_BUSY;
	}
	gToneFreq = Freq;
	gToneMs = Ms;
	gToneGap = Gap;
	gToneCount = Count;
	gTonePending = true;

	return EXT_DEFERRED;
}

/* Même séquence que AUDIO_PlayBeep() (audio.c), avec fréquence, durée et
 * nombre choisis ; jouée aussi en réception (le son reçu est coupé le temps
 * des bips puis le récepteur est remis en route). */
static void PlayTones(void)
{
	const uint16_t ToneConfig = BK4819_ReadRegister(BK4819_REG_71);
	uint8_t i;

	GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
	if (gCurrentFunction == FUNCTION_POWER_SAVE && gRxIdleMode) {
		BK4819_RX_TurnOn();
	}
#if defined(ENABLE_FMRADIO)
	if (gFmRadioMode) {
		BK1080_Mute(true);
	}
#endif
	SYSTEM_DelayMs(20);
	for (i = 0; i < gToneCount; i++) {
		BK4819_PlayTone(gToneFreq, true);
		SYSTEM_DelayMs(2);
		GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
		BK4819_ExitTxMute();
		SYSTEM_DelayMs(gToneMs);
		BK4819_EnterTxMute();
		if (i + 1 < gToneCount) {
			SYSTEM_DelayMs(gToneGap);
		}
	}
	SYSTEM_DelayMs(20);
	GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);

	gVoxResumeCountdown = 80;

	SYSTEM_DelayMs(5);
	BK4819_TurnsOffTones_TurnsOnRX();
	SYSTEM_DelayMs(5);
	BK4819_WriteRegister(BK4819_REG_71, ToneConfig);
	if (gCurrentFunction == FUNCTION_RECEIVE || gCurrentFunction == FUNCTION_MONITOR) {
		/* le son reçu était coupé par TurnsOffTones_TurnsOnRX : on le rouvre */
		BK4819_SetAF(gRxVfo->IsAM ? BK4819_AF_AM : BK4819_AF_OPEN);
	}
	if (gEnableSpeaker) {
		GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
	}
#if defined(ENABLE_FMRADIO)
	if (gFmRadioMode) {
		BK1080_Mute(false);
	}
#endif
	if (gCurrentFunction == FUNCTION_POWER_SAVE && gRxIdleMode) {
		BK4819_Sleep();
	}
	if (gFullSetupPending == false && gCurrentFunction != FUNCTION_POWER_SAVE) {
		/* le récepteur reprend la fréquence courante (corrections Doppler comprises) */
		FastRetune(gTxVfo->pRX->Frequency);
	}
}

/* ------------------------------------------------------------------------- */
/* 0x060D SET_MODE : mode de réception imposé par la carte                     */
/* Paramètre : uint8 Mode  0 = normal (FM ou AM selon le canal),               */
/*                         1 = BLU USB (réception seule)                       */
/* En BLU : démodulateur USB, AFC coupé, bande étroite, squelch ouvert         */
/* (monitor). L'émission reste celle du canal (FM) : la carte ne l'utilise     */
/* pas en BLU. Le mode est perdu au redémarrage du poste (RAM).                */
/* ------------------------------------------------------------------------- */

uint8_t gExtSsb;
static volatile uint8_t gModePending;              /* 0 : rien ; 1 + Mode */

static uint8_t CMD_SetMode(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	(void)Size;
	(void)pOut;
	(void)pOutSize;

	if (pParams[0] > 1) {
		return EXT_ERR_RANGE;
	}
	if (gCurrentFunction == FUNCTION_TRANSMIT) {
		return EXT_ERR_BUSY;
	}
	gModePending = 1 + pParams[0];

	return EXT_DEFERRED;
}

static void SsbRegisters(void)
{
	const uint16_t Reg73 = BK4819_ReadRegister((BK4819_REGISTER_t)0x73);

	BK4819_WriteRegister((BK4819_REGISTER_t)0x3D, gExtSsb ? 0 : 0x2AAB);
	BK4819_WriteRegister((BK4819_REGISTER_t)0x73, gExtSsb ? (Reg73 | 0x0010) : (Reg73 & ~0x0010));   /* AFC */
}

/* écoute permanente (monitor) en BLU : la BLU ne fait pas « taire » le bruit
 * comme la FM, le squelch ne s'ouvrirait que sur les signaux forts */
static void SsbListen(void)
{
	RADIO_SelectVfos();
	RADIO_SetupRegisters(true);
	BK4819_SetFilterBandwidth(BK4819_FILTER_BW_NARROW);
	SsbRegisters();
	APP_StartListening(FUNCTION_MONITOR);
}

static void ApplyMode(uint8_t Mode)
{
	gExtSsb = Mode;
	if (Mode) {
		SsbListen();
	} else {
		SsbRegisters();
		RADIO_SetupRegisters(true);                 /* retour au réglage du canal, squelch normal */
	}
	gUpdateDisplay = true;
}

/* ------------------------------------------------------------------------- */
/* 0x060F SCAN : balayage pour l'analyseur de spectre (réception seulement)    */
/* Paramètres : uint32 Début (10 Hz) | uint16 Pas (10 Hz) | uint8 Nombre       */
/*              (1-128) | uint8 Attente (100 µs, 3-100) | uint8 Filtre         */
/*              (0 large 25 kHz, 1 étroit 12,5 kHz)                             */
/* Réponse immédiate : EXT_DEFERRED. Puis, au tick suivant, seconde réponse   */
/* 0x0610 EXT_OK avec Nombre octets : niveau de chaque point en dB (dBm =      */
/* valeur - 160). Son coupé pendant le balayage ; le poste revient ensuite sur */
/* sa fréquence et son filtre. Refusé pendant l'émission (EXT_ERR_BUSY).       */
/* ------------------------------------------------------------------------- */

static volatile bool gScanPending;
static uint32_t gScanStart;
static uint16_t gScanStep;
static uint8_t gScanCount, gScanDwell, gScanBw;

static uint8_t CMD_Scan(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	uint32_t Start;
	uint16_t Step;
	uint8_t Count, Dwell, Bw;

	(void)Size;
	(void)pOut;
	(void)pOutSize;

	memcpy(&Start, pParams + 0, 4);
	memcpy(&Step, pParams + 4, 2);
	Count = pParams[6];
	Dwell = pParams[7];
	Bw = pParams[8];
	if (Count < 1 || Count > 128 || Dwell < 3 || Dwell > 100 || Step == 0 || Bw > 1
		|| Start < 1800000 || Start + (uint32_t)Step * (Count - 1) > 130000000) {
		return EXT_ERR_RANGE;
	}
	if (gCurrentFunction == FUNCTION_TRANSMIT || gScanPending) {
		return EXT_ERR_BUSY;
	}
	gScanStart = Start;
	gScanStep = Step;
	gScanCount = Count;
	gScanDwell = Dwell;
	gScanBw = Bw;
	gScanPending = true;

	return EXT_DEFERRED;
}

/* Balayage fait au tick suivant (interruptions actives, pas dans le traitement de la commande),
 * résultat envoyé dans une seconde réponse 0x0610 (statut EXT_OK, un octet par point). */
static void DoScan(void)
{
	static ExtReply_t Reply;
	uint16_t Reg30;
	uint8_t i;
	int8_t Band = -1;

	/* L'amplificateur audio partage la prise du câble K1 avec la liaison série : l'allumer ou
	 * l'éteindre pendant qu'un octet part le corrompt. On attend donc que la réponse « différée »
	 * soit partie avant de couper le son, et on n'allume le son qu'après l'envoi des mesures. */
	const bool Speaker = (GPIOC->DATA & (1U << GPIOC_PIN_AUDIO_PATH)) != 0;

	SYSTEM_DelayMs(10);
	if (Speaker) {
		GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
		SYSTEM_DelayMs(5);
	}
	/* poste en économie d'énergie : le BK4819 dort entre deux réceptions (premiers points du
	 * balayage tout en bas) ; on le réveille et on le laisse se stabiliser */
	const bool Sommeil = gCurrentFunction == FUNCTION_POWER_SAVE && gRxIdleMode;
	if (Sommeil) {
		BK4819_RX_TurnOn();
	}
	Reg30 = BK4819_ReadRegister(BK4819_REG_30);
	BK4819_SetFilterBandwidth((BK4819_FilterBandwidth_t)gScanBw);
	BK4819_SetFrequency(gScanStart);              /* premier point : filtre, PLL et AGC posés avant de mesurer */
	BK4819_SelectFilter(gScanStart);
	BK4819_WriteRegister(BK4819_REG_30, 0);
	BK4819_WriteRegister(BK4819_REG_30, Reg30);
	SYSTEM_DelayMs(Sommeil ? 30 : 8);
	Band = gScanStart < 28000000 ? 0 : 1;
	for (i = 0; i < gScanCount; i++) {
		const uint32_t Frequency = gScanStart + (uint32_t)gScanStep * i;
		const int8_t b = Frequency < 28000000 ? 0 : 1;
		uint16_t Rssi;

		BK4819_SetFrequency(Frequency);
		if (b != Band) {                            /* filtre VHF / UHF : seulement au changement */
			BK4819_SelectFilter(Frequency);
			Band = b;
		}
		BK4819_WriteRegister(BK4819_REG_30, 0);
		BK4819_WriteRegister(BK4819_REG_30, Reg30);
		SYSTICK_DelayUs((uint32_t)gScanDwell * 100);
		Rssi = BK4819_GetRSSI() / 2;               /* dB ; dBm = Rssi - 160 */
		Reply.Data[i] = Rssi > 255 ? 255 : (uint8_t)Rssi;
	}

	/* retour au réglage du poste */
	BK4819_SetFilterBandwidth((gExtSsb || gTxVfo->CHANNEL_BANDWIDTH != BK4819_FILTER_BW_WIDE) ? BK4819_FILTER_BW_NARROW : BK4819_FILTER_BW_WIDE);
	BK4819_SelectFilter(gTxVfo->pRX->Frequency);
	FastRetune(gTxVfo->pRX->Frequency);
	BK4819_WriteRegister(BK4819_REG_02, 0);        /* événements du balayage (squelch…) oubliés */
	if (Sommeil) {
		BK4819_Sleep();
	}

	Reply.Header.ID = EXTCMD_SCAN + 1;
	Reply.Header.Size = 4 + gScanCount;
	Reply.Status = EXT_OK;
	Reply.Padding[0] = Reply.Padding[1] = Reply.Padding[2] = 0;
	UART_SendExtReply(&Reply, sizeof(ExtHeader_t) + 4 + gScanCount);
	SYSTEM_DelayMs(10);                             /* derniers octets partis (FIFO) avant de rallumer le son */
	if (gEnableSpeaker && Speaker) {
		GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
	}
}

/* ------------------------------------------------------------------------- */
/* 0x0611 SET_GAIN : gain de réception et AGC du BK4819                        */
/* Paramètres : uint8 Gain, par rapport au réglage d'origine (LNA -4 dB) :     */
/*                          0 = normal (table d'origine, REG_13 0x03BE)        */
/*                          1 = maximum, environ +4 dB (LNA 0 dB = à fond)     */
/*                          2 = environ -10 dB (LNA -14 dB)                    */
/*                          3 = environ -20 dB (LNA -24 dB)                    */
/*              [uint8 Agc  0 = automatique, seuils d'origine (84 / 56 dB)     */
/*                          1 = tardif : agit plus tard (100 / 72), signaux    */
/*                              faibles                                        */
/*                          2 = précoce : agit plus tôt (68 / 40), signaux     */
/*                              forts                                          */
/*                          3 = arrêt : gain fixe (valeur Gain)]               */
/* Sans Agc (1 octet, K5EXT5) : Gain 0 = automatique, 1-3 = fixe.              */
/* Gain : entrée 3 de la table d'AGC (REG_13, gain le plus haut que l'AGC      */
/* utilise, ou gain fixe) ; AGC figé : REG_7E bit 15 sur l'entrée 3 ;          */
/* seuils : REG_49. L'émission remet l'AGC d'origine (BK4819_ExitBypass) : le  */
/* réglage est réappliqué au tick suivant. Perdu au redémarrage (RAM).         */
/* ------------------------------------------------------------------------- */

static uint8_t gExtGain, gExtAgc;
static const uint16_t GainReg13[4] = { 0x03BE, 0x03FE, 0x035E, 0x031E };   /* LNA 5 (origine, -4 dB), 7 (0 dB), 2 (-14 dB), 0 (-24 dB) */
static const uint16_t AgcReg49[4] = { 0x2A38, 0x3248, 0x2228, 0x2A38 };    /* seuils haut / bas (dB) */

static void ApplyGain(void)
{
	const uint16_t Reg7E = BK4819_ReadRegister(BK4819_REG_7E) & ~(0x8000U | 0x7000U);

	BK4819_WriteRegister(BK4819_REG_13, GainReg13[gExtGain]);
	BK4819_WriteRegister(BK4819_REG_49, AgcReg49[gExtAgc]);
	BK4819_WriteRegister(BK4819_REG_7E, Reg7E | (3U << 12) | (gExtAgc == 3 ? 0x8000U : 0));
}

static bool GainChanged(void)                       /* réglage perdu (fin d'émission…) ? */
{
	if (gExtGain == 0 && gExtAgc == 0) {
		return false;
	}
	return BK4819_ReadRegister(BK4819_REG_13) != GainReg13[gExtGain]
		|| ((BK4819_ReadRegister(BK4819_REG_7E) & 0x8000U) != 0) != (gExtAgc == 3);
}

static uint8_t CMD_SetGain(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	uint8_t Agc;

	(void)pOut;
	(void)pOutSize;

	Agc = Size >= 2 ? pParams[1] : (pParams[0] ? 3 : 0);
	if (pParams[0] > 3 || Agc > 3) {
		return EXT_ERR_RANGE;
	}
	if (gCurrentFunction == FUNCTION_TRANSMIT) {
		return EXT_ERR_BUSY;
	}
	gExtGain = pParams[0];
	gExtAgc = Agc;
	ApplyGain();

	return EXT_OK;
}

/* ------------------------------------------------------------------------- */
/* Table des commandes : AJOUTEZ VOS COMMANDES ICI                            */
/* ------------------------------------------------------------------------- */

static const ExtCommand_t Commands[] = {
	{ EXTCMD_INFO,       0, CMD_Info      },
	{ EXTCMD_SET_FREQ,   9, CMD_SetFreq   },
	{ EXTCMD_GET_STATUS, 0, CMD_GetStatus },
	{ EXTCMD_KEY,        3, CMD_Key       },
	{ EXTCMD_SET_TONE,   3, CMD_SetTone   },
	{ EXTCMD_PLAY_TONE,  5, CMD_PlayTone  },
	{ EXTCMD_SET_MODE,   1, CMD_SetMode   },
	{ EXTCMD_SCAN,       9, CMD_Scan      },
	{ EXTCMD_SET_GAIN,   1, CMD_SetGain   },
};

static uint8_t CMD_Info(const uint8_t *pParams, uint16_t Size, uint8_t *pOut, uint8_t *pOutSize)
{
	uint8_t i;

	(void)pParams;
	(void)Size;

	pOut[0] = EXTCMD_PROTOCOL_VERSION;
	pOut[1] = (uint8_t)ARRAY_COUNT(Commands);
	for (i = 0; i < ARRAY_COUNT(Commands) && (2U + i * 2U + 2U) <= 64U; i++) {
		memcpy(pOut + 2 + i * 2, &Commands[i].ID, 2);
	}
	*pOutSize = (uint8_t)(2 + i * 2);

	return EXT_OK;
}

/* ------------------------------------------------------------------------- */
/* Points d'entrée                                                             */
/* ------------------------------------------------------------------------- */

bool EXTCMD_Handle(const uint8_t *pBuffer, uint32_t Timestamp)
{
	ExtHeader_t Header;
	ExtReply_t Reply;
	uint32_t CmdTimestamp;
	uint16_t ParamSize;
	uint8_t OutSize = 0;
	uint8_t i;

	memcpy(&Header, pBuffer, sizeof(Header));

	for (i = 0; i < ARRAY_COUNT(Commands); i++) {
		if (Commands[i].ID == Header.ID) {
			break;
		}
	}
	if (i == ARRAY_COUNT(Commands)) {
		return false;
	}

	/* Même protection que les commandes d'origine : le timestamp doit être
	 * celui envoyé avec la commande de connexion 0x0514. */
	if (Header.Size < 4) {
		return true;
	}
	memcpy(&CmdTimestamp, pBuffer + 4, 4);
	if (CmdTimestamp != Timestamp) {
		return true;
	}

	ParamSize = Header.Size - 4;
	memset(&Reply, 0, sizeof(Reply));
	Reply.Header.ID = Header.ID + 1;

	if (ParamSize < Commands[i].MinSize || ParamSize > 240) {
		Reply.Status = EXT_ERR_PARAM;
	} else {
		Reply.Status = Commands[i].Handler(pBuffer + 8, ParamSize, Reply.Data, &OutSize);
	}

	Reply.Header.Size = 4 + OutSize;
	UART_SendExtReply(&Reply, sizeof(ExtHeader_t) + 4 + OutSize);

	return true;
}

static void PollKeys(void)
{
	switch (KeyPhase) {
	case KEYPHASE_IDLE:
		if (KeyHead == KeyTail) {
			return;
		}
		KeyCurrent = KeyQueue[KeyTail];
		KeyTail = (KeyTail + 1) & (KEY_QUEUE_SIZE - 1);
		APP_InjectKey((KEY_Code_t)KeyCurrent.Key, true, false);
		KeyTimer = (KeyCurrent.Action == EXT_KEY_LONG) ? KEY_HOLD_TICKS : KEY_PRESS_TICKS;
		KeyPhase = KEYPHASE_PRESSED;
		break;

	case KEYPHASE_PRESSED:
		if (--KeyTimer) {
			return;
		}
		if (KeyCurrent.Action == EXT_KEY_LONG) {
			APP_InjectKey((KEY_Code_t)KeyCurrent.Key, true, true);
			KeyTimer = KEY_PRESS_TICKS;
			KeyPhase = KEYPHASE_HELD;
		} else {
			APP_InjectKey((KEY_Code_t)KeyCurrent.Key, false, false);
			KeyTimer = KEY_GAP_TICKS;
			KeyPhase = KEYPHASE_GAP;
		}
		break;

	case KEYPHASE_HELD:
		if (--KeyTimer) {
			return;
		}
		APP_InjectKey((KEY_Code_t)KeyCurrent.Key, false, true);
		KeyTimer = KEY_GAP_TICKS;
		KeyPhase = KEYPHASE_GAP;
		break;

	default:
		if (--KeyTimer) {
			return;
		}
		KeyPhase = KEYPHASE_IDLE;
		break;
	}
}

void EXTCMD_Poll(void)
{
	if (gCurrentFunction != FUNCTION_TRANSMIT) {
		if (gFullSetupPending) {
			gFullSetupPending = false;
			gTxpUpdatePending = false;
			gTxVfo->Band = FREQUENCY_GetBand(gTxVfo->pRX->Frequency);
			RADIO_ConfigureSquelchAndOutputPower(gTxVfo);
			RADIO_SetupRegisters(true);
			gUpdateDisplay = true;
		} else if (gTxpUpdatePending) {
			gTxpUpdatePending = false;
			RADIO_ConfigureSquelchAndOutputPower(gTxVfo);
		}
	}

	if (gScanPending) {
		if (gCurrentFunction != FUNCTION_TRANSMIT) {
			DoScan();
		}
		gScanPending = false;
	}

	if (gModePending && gCurrentFunction != FUNCTION_TRANSMIT) {
		ApplyMode(gModePending - 1);
		gModePending = 0;
	} else if (gExtSsb && gCurrentFunction != FUNCTION_MONITOR && gCurrentFunction != FUNCTION_TRANSMIT && !gFullSetupPending) {
		SsbListen();                                /* sorti de l'écoute (touche, reconfiguration) : on y revient */
	}

	if (gCurrentFunction != FUNCTION_TRANSMIT && GainChanged()) {
		ApplyGain();                                /* remis en automatique (fin d'émission…) : gain fixe rétabli */
	}

	if (gTonePending && gCurrentFunction != FUNCTION_TRANSMIT) {
		PlayTones();
		gTonePending = false;
	}

	PollKeys();
}
