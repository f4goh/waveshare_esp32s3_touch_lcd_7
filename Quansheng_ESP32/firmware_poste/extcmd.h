/* Commandes série étendues pour UV-K5 (pilotage par ESP32)
 *
 * Plage d'identifiants réservée : 0x0601 .. 0x06FF (impairs = commandes,
 * réponse = ID + 1), pour ne jamais entrer en conflit avec les commandes
 * d'origine 0x05xx.
 *
 * Format d'une commande (après dé-obfuscation, comme les commandes d'origine) :
 *   uint16 ID | uint16 Size | uint32 Timestamp | paramètres (Size - 4 octets)
 * Format d'une réponse :
 *   uint16 ID+1 | uint16 Size | uint8 Status | uint8 Pad[3] | données
 *
 * Licence : Apache 2.0, comme le reste du firmware.
 */

#ifndef APP_EXTCMD_H
#define APP_EXTCMD_H

#include <stdbool.h>
#include <stdint.h>

#define EXTCMD_PROTOCOL_VERSION   7   /* 2 : + PLAY_TONE (0x060B) ; 3 : + SET_MODE (0x060D, BLU USB) ; 4 : + SCAN (0x060F, analyseur de spectre) ; 5 : + SET_GAIN (0x0611) ; 6 : SET_GAIN + AGC ; 7 : SCAN différé (seconde réponse) */

extern uint8_t gExtSsb;           /* 1 : réception BLU (USB) demandée par la carte */

/* Identifiants des commandes */
#define EXTCMD_INFO               0x0601
#define EXTCMD_SET_FREQ           0x0603
#define EXTCMD_GET_STATUS         0x0605
#define EXTCMD_KEY                0x0607
#define EXTCMD_SET_TONE           0x0609
#define EXTCMD_PLAY_TONE          0x060B
#define EXTCMD_SET_MODE           0x060D
#define EXTCMD_SCAN               0x060F
#define EXTCMD_SET_GAIN           0x0611

/* Codes de statut renvoyés */
#define EXT_OK                    0
#define EXT_ERR_PARAM             1
#define EXT_ERR_RANGE             2
#define EXT_ERR_BUSY              3
#define EXT_DEFERRED              4   /* accepté, appliqué au prochain tick ou après l'émission */

/* Drapeaux de EXTCMD_SET_FREQ */
#define EXT_FREQ_UPDATE_DISPLAY   0x01
#define EXT_FREQ_FORCE_FULL       0x02

/* EXTCMD_SET_TONE : sens (bits) et types (comme le firmware) */
#define EXT_TONE_RX               0x01
#define EXT_TONE_TX               0x02

/* Actions de EXTCMD_KEY */
#define EXT_KEY_SHORT             0
#define EXT_KEY_LONG              1

/* Appelée depuis UART_HandleCommand() (interruptions masquées).
 * Renvoie false si l'ID n'appartient pas aux commandes étendues. */
bool EXTCMD_Handle(const uint8_t *pBuffer, uint32_t Timestamp);

/* Appelée toutes les 10 ms depuis APP_TimeSlice10ms() (interruptions actives) :
 * exécute les actions différées (touches, reconfiguration complète). */
void EXTCMD_Poll(void);

#endif
