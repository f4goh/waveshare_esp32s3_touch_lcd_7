// trace.h – analyseur logique des lignes TXESP32 (GPIO43 -> RXPoste) et RXESP32 (GPIO44 <- TXPoste)
// Chaque changement d'état d'une des deux lignes déclenche une interruption qui note l'instant
// (microseconde) et le niveau. La trace est lue par la page web /trace (forme d'onde + octets décodés).
// Capture automatique pendant chaque échange avec le poste, ou à la demande depuis la page.
#pragma once
#include <driver/gpio.h>
#include <esp_timer.h>
#include <soc/gpio_reg.h>
#include <esp_heap_caps.h>
#include <hal/gpio_ll.h>
#include <soc/gpio_struct.h>
#include <algorithm>

static const int TRACE_MAX = 16000;           // événements (4 octets chacun, en RAM interne)
static uint32_t *traceBuf = nullptr;          // bit 31 : ligne (1 = RXESP32) ; bit 30 : niveau ; 0-29 : µs
static volatile int traceN = 0;
static volatile bool traceOn = false;
static volatile bool traceFull = false;
static int64_t traceT0 = 0;
static uint8_t traceInit = 0;                 // niveaux de départ : bit0 TXESP32, bit1 RXESP32
static uint32_t traceDurUs = 0;
static bool traceBoot = false;               // capture lancée au démarrage (jusqu'à la 1re lecture)

// Déclenchement sur un octet ou une suite d'octets (lus ou envoyés par le programme) :
// une fois armée, la capture tourne en mémoire circulaire (l'avant du déclenchement est gardé),
// puis s'arrête « trigPostMs » après la suite cherchée.
static volatile bool traceRing = false;
static uint8_t trigPat[16];
static int trigLen = 0;
static uint8_t trigDir = 1;                   // 0 octets envoyés, 1 reçus, 2 les deux
static volatile uint8_t trigState = 0;        // 0 inactif, 1 armé, 2 déclenché, 3 capture prête
static uint8_t trigWin[16];
static int trigSeen = 0;
static volatile uint32_t trigAtUs = 0xFFFFFFFF;   // instant du déclenchement dans la trace (µs)
static uint32_t trigPostMs = 300;
static volatile uint32_t trigStopMs = 0;
static inline bool trigActive() { return trigState == 1 || trigState == 2; }

// Les interruptions ne sont actives que pendant une capture : avec le squelch ouvert, le souffle
// peut faire basculer la ligne RXESP32 des milliers de fois par seconde (orage d'interruptions qui
// bloquait le processeur, la page web et la tâche radio). Mémoire pleine : interruptions coupées.
static void IRAM_ATTR traceIsr(void *arg) {
  if (!traceOn) return;
  int line = (int)(intptr_t)arg;              // 0 = TXESP32, 1 = RXESP32
  uint32_t lvl = (REG_READ(GPIO_IN1_REG) >> (line ? 44 - 32 : 43 - 32)) & 1;
  uint32_t t = (uint32_t)(esp_timer_get_time() - traceT0) & 0x3FFFFFFF;
  int n = traceN;
  if (traceRing) { traceBuf[n % TRACE_MAX] = ((uint32_t)line << 31) | (lvl << 30) | t; traceN = n + 1; return; }
  if (n >= TRACE_MAX) {
    traceFull = true;
    traceOn = false;
    gpio_ll_intr_disable(&GPIO, 43);
    gpio_ll_intr_disable(&GPIO, 44);
    return;
  }
  traceBuf[n] = ((uint32_t)line << 31) | (lvl << 30) | t;
  traceN = n + 1;
}

// suite d'octets écrite en hexadécimal (« AB CD », « 32 2E 30 »…) -> trigPat ; renvoie sa longueur
static int trigParse(const char *hex) {
  int n = 0, nib = -1;
  for (const char *p = hex; *p && n < 16; p++) {
    int v = (*p >= '0' && *p <= '9') ? *p - '0' : (*p >= 'a' && *p <= 'f') ? *p - 'a' + 10 : (*p >= 'A' && *p <= 'F') ? *p - 'A' + 10 : -1;
    if (v < 0) { if (nib >= 0) { trigPat[n++] = nib; nib = -1; } continue; }   // séparateur : chiffre seul = un octet
    if (nib < 0) nib = v; else { trigPat[n++] = (nib << 4) | v; nib = -1; }
  }
  if (nib >= 0 && n < 16) trigPat[n++] = nib;
  return n;
}

// journal hexadécimal des octets tels que le programme les envoie et les lit
// (bits 31-30 : 0 envoyé, 1 reçu ; bits 29-8 : instant par pas de 16 µs ; bits 7-0 : octet)
static const int HEX_MAX = 6000;
static uint32_t *hexBuf = nullptr;
static volatile int hexN = 0;

void traceByte(uint8_t dir, uint8_t b) {
  if (trigState == 1 && trigLen && (trigDir == 2 || trigDir == dir)) {   // suite cherchée ?
    memmove(trigWin, trigWin + 1, 15);
    trigWin[15] = b;
    if (trigSeen < 16) trigSeen++;
    if (trigSeen >= trigLen && !memcmp(trigWin + 16 - trigLen, trigPat, trigLen)) {
      trigAtUs = (uint32_t)(esp_timer_get_time() - traceT0) & 0x3FFFFFFF;
      trigStopMs = millis() + trigPostMs;
      trigState = 2;
    }
  }
  if (!traceOn || !hexBuf) return;
  if (!traceRing && hexN >= HEX_MAX) return;
  uint32_t t = (uint32_t)((esp_timer_get_time() - traceT0) >> 4) & 0x3FFFFF;   // pas de 16 µs (67 s)
  hexBuf[traceRing ? hexN % HEX_MAX : hexN] = ((uint32_t)(dir & 3) << 30) | (t << 8) | b;
  hexN = hexN + 1;
}

bool traceSetup(int pinTx, int pinRx) {
  traceBuf = (uint32_t *)heap_caps_malloc(TRACE_MAX * 4, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  hexBuf = (uint32_t *)heap_caps_malloc(HEX_MAX * 4, MALLOC_CAP_SPIRAM);
  if (!traceBuf) return false;
  gpio_install_isr_service(ESP_INTR_FLAG_IRAM);           // déjà installé : sans effet
  gpio_input_enable((gpio_num_t)pinTx);                   // lire aussi la ligne que l'on pilote
  gpio_set_intr_type((gpio_num_t)pinTx, GPIO_INTR_ANYEDGE);
  gpio_set_intr_type((gpio_num_t)pinRx, GPIO_INTR_ANYEDGE);
  gpio_isr_handler_add((gpio_num_t)pinTx, traceIsr, (void *)0);
  gpio_isr_handler_add((gpio_num_t)pinRx, traceIsr, (void *)1);
  gpio_intr_disable((gpio_num_t)pinTx);              // activées seulement pendant une capture
  gpio_intr_disable((gpio_num_t)pinRx);
  return true;
}

void traceStart(bool ring = false) {
  if (!traceBuf) return;
  traceOn = false;
  traceRing = ring;
  if (!ring) { trigState = 0; trigAtUs = 0xFFFFFFFF; }
  traceN = 0;
  hexN = 0;
  traceDurUs = 0;
  traceFull = false;
  uint32_t in1 = REG_READ(GPIO_IN1_REG);
  traceInit = ((in1 >> (43 - 32)) & 1) | (((in1 >> (44 - 32)) & 1) << 1);
  traceT0 = esp_timer_get_time();
  traceOn = true;
  gpio_intr_enable(GPIO_NUM_43);
  gpio_intr_enable(GPIO_NUM_44);
}

// effacement : mémoires vidées ; une capture en cours (échange, démarrage, déclenchement armé) repart de zéro
void traceClear() {
  bool on = traceOn;
  traceOn = false;
  traceN = 0; hexN = 0; traceFull = false; traceDurUs = 0;
  trigAtUs = 0xFFFFFFFF; trigSeen = 0;
  if (trigState == 2 || trigState == 3) trigState = traceRing ? 1 : 0;
  uint32_t in1 = REG_READ(GPIO_IN1_REG);
  traceInit = ((in1 >> (43 - 32)) & 1) | (((in1 >> (44 - 32)) & 1) << 1);
  traceT0 = esp_timer_get_time();
  traceOn = on;
}

// fin d'une capture circulaire : remise dans l'ordre et instants ramenés au premier événement gardé
static void traceUnroll(uint32_t stopUs) {
  int n = traceN;
  bool wrapped = n > TRACE_MAX;
  if (wrapped) { std::rotate(traceBuf, traceBuf + (n % TRACE_MAX), traceBuf + TRACE_MAX); n = TRACE_MAX; }
  const uint32_t M = 0x3FFFFFFF;
  uint32_t base = n ? ((traceBuf[0] & M) - 500) & M : 0;     // 0,5 ms avant le premier front gardé
  if (!wrapped) base = 0;
  if (wrapped) {                                     // niveau de départ : l'inverse du premier front de chaque ligne
    uint8_t ini = traceInit, seen = 0;
    for (int i = 0; i < n && seen != 3; i++) {
      int l = traceBuf[i] >> 31;
      if (seen & (1 << l)) continue;
      seen |= 1 << l;
      int v = (traceBuf[i] >> 30) & 1;
      ini = (ini & ~(1 << l)) | ((v ? 0 : 1) << l);
    }
    traceInit = ini;
  }
  for (int i = 0; i < n; i++) traceBuf[i] = (traceBuf[i] & ~M) | (((traceBuf[i] & M) - base) & M);
  traceN = n;
  traceDurUs = (stopUs - base) & M;
  if (trigAtUs != 0xFFFFFFFF) trigAtUs = (trigAtUs - base) & M;
  // journal hexadécimal : même remise en ordre, octets antérieurs au premier front écartés
  int h = hexN;
  if (h > HEX_MAX) { std::rotate(hexBuf, hexBuf + (h % HEX_MAX), hexBuf + HEX_MAX); h = HEX_MAX; }
  uint32_t hb = base >> 4;
  int k = 0;
  for (int i = 0; i < h; i++) {
    uint32_t v = hexBuf[i], t = (v >> 8) & 0x3FFFFF;
    int32_t d = (int32_t)(((t - hb) & 0x3FFFFF) << 10) >> 10;   // écart signé sur 22 bits
    if (d < 0) continue;
    hexBuf[k++] = (v & 0xC00000FF) | ((uint32_t)d << 8);
  }
  hexN = k;
  traceRing = false;
}

void traceStop() {
  gpio_intr_disable(GPIO_NUM_43);
  gpio_intr_disable(GPIO_NUM_44);
  if (traceRing) {
    traceOn = false;
    traceUnroll((uint32_t)(esp_timer_get_time() - traceT0) & 0x3FFFFFFF);
    traceFull = false;
    return;
  }
  if (!traceOn) { if (traceFull && !traceDurUs) traceDurUs = (uint32_t)(esp_timer_get_time() - traceT0); return; }
  traceOn = false;
  traceDurUs = (uint32_t)(esp_timer_get_time() - traceT0);
}
