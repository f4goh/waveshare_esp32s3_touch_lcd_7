// rtty.h – RTTY en FM (AFSK) : 45,45 bauds, code Baudot (ITA2), shift 170 Hz
// mark 2125 Hz (1, repos), space 2295 Hz (0) ; 144,600 MHz en VHF ou 433,600 MHz en UHF (IARU R1)
// réception : échantillons à 9 600 Hz de la tâche audio ; émission : I2S PDM sur GPIO11 (SsMod de sstv.h)
#pragma once

static uint32_t rttyFreq = 14460000;                   // 10 Hz : 144,600 (VHF) ou 433,600 MHz (UHF)
static bool rttyMode = false, rttyVoulu = false;        // poste sur la fréquence RTTY ; décodeur voulu
static Vfo rttySauve;                                  // réglage d'avant le mode RTTY
// messages à émettre : 0 échange, 1 fin de QSO, 2 divers (modifiables) ; rttySel -1 : appel CQ automatique.
// Repères remplacés à l'émission : #C indicatif du correspondant, #M mon indicatif, #L mon locator.
static char rttyMsgs[3][121] = {
  "#C DE #M TNX FER CALL UR RST 599 599 NAME JEAN-LUC JEAN-LUC QTH ARS-EN-RE ARS-EN-RE LOC #L HW CPY? #C DE #M K",
  "#C DE #M TNX FER QSO 73 ES GL SK",
  "RYRYRYRY TEST DE #M #M K"};
static int rttySel = -1;
static char rttyCorr[11] = "";                          // indicatif du correspondant (lu dans « DE … » ou saisi)
// configurations : vitesse, tonalités mark / space, émission permise
struct RttyCfg { const char *nom; float baud, mark, space; bool tx; };
static const RttyCfg RTTY_CFG[] = {
  {"Amateur 45,45 Bd \xC2\xB7 170 Hz", 45.45f, 2125, 2295, true},
  {"Amateur 45,45 Bd \xC2\xB7 tonalités basses", 45.45f, 1275, 1445, true},
  {"Amateur 45,45 Bd \xC2\xB7 inversé", 45.45f, 2295, 2125, true},
  {"75 Bd \xC2\xB7 170 Hz", 75.0f, 2125, 2295, true},
  {"Météo 50 Bd \xC2\xB7 450 Hz (réception)", 50.0f, 2125, 2575, false},
};
static const int RTTY_NCFG = sizeof(RTTY_CFG) / sizeof(RTTY_CFG[0]);
static volatile int rttyCfg = 0;
static volatile float RTTY_MARK = 2125, RTTY_SPACE = 2295, RTTY_BAUD = 45.45f;
static void rttyCfgApplique(int i) {
  rttyCfg = constrain(i, 0, RTTY_NCFG - 1);
  RTTY_MARK = RTTY_CFG[rttyCfg].mark; RTTY_SPACE = RTTY_CFG[rttyCfg].space; RTTY_BAUD = RTTY_CFG[rttyCfg].baud;
}

// ---- Baudot ITA2
static const char RTTY_LTRS[33] = "\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\x0fMXV\x0e";   // 0x0e : FIGS (27), 0x0f : LTRS (31)
static const char RTTY_FIGS[33] = "\0" "3\n- " "\x07" "87\r$4',!:(5\")2#6019?&" "\x0f" "./;" "\x0e";
// codes 27 (FIGS) et 31 (LTRS) : RTTY_LTRS[27] = 0x0e… on les traite à part
static int rttyCode(char c, bool &figs, bool &change) {  // caractère -> code (5 bits), -1 si absent
  c = toupper((uint8_t)c); change = false;
  if (c == ' ') return 4;
  if (c == '\n') return 2;
  if (c == '\r') return 8;
  for (int i = 0; i < 32; i++) {
    if (i == 27 || i == 31) continue;
    if (RTTY_LTRS[i] == c && c) { if (figs) { figs = false; change = true; } return i; }
  }
  for (int i = 0; i < 32; i++) {
    if (i == 27 || i == 31) continue;
    if (RTTY_FIGS[i] == c && c) { if (!figs) { figs = true; change = true; } return i; }
  }
  return -1;
}

// ---- texte reçu (terminal) : lignes de 60 caractères au plus
static const int RT_LIG = 14, RT_COL = 60;
static char rttyTxt[RT_LIG][RT_COL + 1];
static int rttyLig = 0;                                // ligne en cours
static volatile uint32_t rttyVer = 0;                  // change à chaque caractère (redessin)
static volatile uint32_t rttyNbCar = 0;
static portMUX_TYPE rttyMux = portMUX_INITIALIZER_UNLOCKED;
static void rttyAjoute(char c) {                       // appelé par la tâche audio ou l'émission
  portENTER_CRITICAL(&rttyMux);
  char *l = rttyTxt[rttyLig]; int n = strlen(l);
  if (c == '\n' || n >= RT_COL) {
    rttyLig = (rttyLig + 1) % RT_LIG; rttyTxt[rttyLig][0] = 0;
    if (c != '\n' && c != '\r') { rttyTxt[rttyLig][0] = c; rttyTxt[rttyLig][1] = 0; }
  } else if (c != '\r' && c >= 32) { l[n] = c; l[n + 1] = 0; }
  rttyVer++; rttyNbCar++;
  portEXIT_CRITICAL(&rttyMux);
}
static void rttyNouvelleLigne() {                      // à la ligne, si la ligne en cours n'est pas vide
  portENTER_CRITICAL(&rttyMux);
  bool vide = rttyTxt[rttyLig][0] == 0;
  portEXIT_CRITICAL(&rttyMux);
  if (!vide) rttyAjoute('\n');
}
static void rttyEfface() {
  portENTER_CRITICAL(&rttyMux);
  for (auto &l : rttyTxt) l[0] = 0;
  rttyLig = 0; rttyVer++;
  portEXIT_CRITICAL(&rttyMux);
}

// ---- démodulateur : deux filtres (mark, space) par mélange I/Q et passe-bas, puis UART 1 + 5 + 1,5 bits
static volatile int rttyNiveau = 0;                    // amplitude du signal (pour l'affichage)
static volatile bool rttyCalage = false;               // un caractère a été décodé il y a peu
static volatile uint32_t rttyCarMs = 0;
static const uint32_t RTTY_PAUSE_MS = 3000;           // plus de 3 s sans caractère : la suite est une nouvelle réception
static volatile bool rttyApresTx = false;              // après une émission, la réception reprend à la ligne
static void rttySample(int v) {                        // 9 600 Hz
  static float dc = 2048, ph[2] = {0, 0};
  static float env = 0;
  static int etat = 0; static float t = 0; static int bits = 0, nb = 0; static bool figs = false, prec = true;
  const float FS = 9600, SPB = FS / RTTY_BAUD;        // 211,2 échantillons par bit
  const float A = 0.04f;                               // passe-bas (≈ 60 Hz)
  dc += (v - dc) * 0.001f;
  float x = v - dc;
  env += (fabsf(x) - env) * 0.002f;
  static float mI1 = 0, mQ1 = 0, mI2 = 0, mQ2 = 0, sI1 = 0, sQ1 = 0, sI2 = 0, sQ2 = 0;
  ph[0] += RTTY_MARK / FS; if (ph[0] >= 1) ph[0] -= 1;
  ph[1] += RTTY_SPACE / FS; if (ph[1] >= 1) ph[1] -= 1;
  float cm = cosf(2 * (float)M_PI * ph[0]), sm = sinf(2 * (float)M_PI * ph[0]);
  float cs = cosf(2 * (float)M_PI * ph[1]), ss = sinf(2 * (float)M_PI * ph[1]);
  mI1 += (x * cm - mI1) * A; mQ1 += (x * sm - mQ1) * A; mI2 += (mI1 - mI2) * A; mQ2 += (mQ1 - mQ2) * A;
  sI1 += (x * cs - sI1) * A; sQ1 += (x * ss - sQ1) * A; sI2 += (sI1 - sI2) * A; sQ2 += (sQ1 - sQ2) * A;
  float M = mI2 * mI2 + mQ2 * mQ2, S = sI2 * sI2 + sQ2 * sQ2;
  rttyNiveau = (int)env;
  // assez de son, et concentré sur 2125 / 2295 Hz (le souffle du squelch ouvert est réparti partout)
  bool signal = env > 12 && (M + S) > 0.03f * env * env;
  bool bit = M > S;                                    // mark = 1
  bool net = fabsf(M - S) > 0.6f * (M + S);            // tonalité franche (le souffle donne un mélange)
  if (!signal) { etat = 0; prec = true; return; }
  if (etat == 0) {                                     // attente du bit de départ (passage mark -> space)
    if (prec && !bit) { etat = 1; t = SPB * 0.5f; }
  } else if (etat == 1) {                              // milieu du bit de départ
    if (--t <= 0) { if (bit || !net) etat = 0; else { etat = 2; t = SPB; bits = 0; nb = 0; } }
  } else if (etat == 2) {                              // 5 bits de données, poids faible en premier
    if (--t <= 0) {
      bits |= (bit ? 1 : 0) << nb; nb++; t = SPB;
      if (nb == 5) etat = 3;
    }
  } else if (etat == 3) {                              // bit d'arrêt
    if (--t <= 0) {
      if (bit && net) {
        if (bits == 31) figs = false;
        else if (bits == 27) figs = true;
        else {
          char c = figs ? RTTY_FIGS[bits] : RTTY_LTRS[bits];
          if (bits == 4) figs = false;                 // retour en lettres après une espace (USOS)
          if (c == '\x07') c = '*';
          if (c) {
            uint32_t mt = millis();
            if (mt - rttyCarMs > RTTY_PAUSE_MS || rttyApresTx) { rttyApresTx = false; rttyNouvelleLigne(); }   // nouvelle réception : nouvelle ligne
            rttyAjoute(c); rttyCalage = true; rttyCarMs = mt;
          }
        }
      }
      etat = 0;
    }
  }
  prec = bit;
}

// ---- émission
static volatile int rttyTxEtat = 0;                    // 0 rien, 1 en cours, 2 fini, 3 échec
static volatile bool rttyTxStop = false;
static char rttyTxTexte[200];
static void rttyTxTache(void *) {
  static bool table = false;
  if (!table) { for (int i = 0; i < 256; i++) aprsSin[i] = (int16_t)lroundf(32767 * sinf(i * 2 * (float)M_PI / 256)); table = true; }
  SsMod *m = (SsMod *)heap_caps_malloc(sizeof(SsMod), MALLOC_CAP_INTERNAL);
  bool ok = false;
  if (m) {
    new (m) SsMod();
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 6; cc.dma_frame_num = 240; cc.auto_clear = true;
    if (i2s_new_channel(&cc, &m->tx, nullptr) == ESP_OK) {
      i2s_pdm_tx_config_t pc = {};
#ifdef I2S_PDM_TX_SLOT_DAC_DEFAULT_CONFIG
      pc.clk_cfg = I2S_PDM_TX_CLK_DAC_DEFAULT_CONFIG(48000);
      pc.slot_cfg = I2S_PDM_TX_SLOT_DAC_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
#else
      pc.clk_cfg = I2S_PDM_TX_CLK_DEFAULT_CONFIG(48000);
      pc.slot_cfg = I2S_PDM_TX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
#endif
      pc.gpio_cfg.clk = I2S_GPIO_UNUSED;
      pc.gpio_cfg.dout = (gpio_num_t)PIN_AUDIO_TX;
#if SOC_I2S_PDM_MAX_TX_LINES > 1
      pc.gpio_cfg.dout2 = I2S_GPIO_UNUSED;
#endif
      if (i2s_channel_init_pdm_tx_mode(m->tx, &pc) == ESP_OK && i2s_channel_enable(m->tx) == ESP_OK) {
        const float BIT = 1000.0f / RTTY_BAUD;          // 22 ms à 45,45 bauds
        m->amp = 0; m->ton(RTTY_MARK, 200);            // montée de l'émetteur
        m->amp = (int16_t)(26000L * constrain(auNiveau, 5, 100) / 100);
        m->ton(RTTY_MARK, 1000);                       // porteuse au repos (mark)
        auto car = [&](int code) {
          m->ton(RTTY_SPACE, BIT);
          for (int b = 0; b < 5; b++) m->ton((code >> b) & 1 ? RTTY_MARK : RTTY_SPACE, BIT);
          m->ton(RTTY_MARK, BIT * 1.5f);
        };
        bool figs = false;
        rttyNouvelleLigne();                            // l'émission commence à la ligne
        car(31);                                        // LTRS
        for (const char *p = rttyTxTexte; *p && m->ok && !rttyTxStop; p++) {
          bool chg; int c = rttyCode(*p, figs, chg);
          if (c < 0) continue;
          if (chg) car(figs ? 27 : 31);
          car(c);
          rttyAjoute(toupper((uint8_t)*p));            // écho dans le terminal
        }
        m->ton(RTTY_MARK, 300);
        m->vide();
        rttyApresTx = true;
        int16_t z[240] = {0};
        for (int i = 0; i < 8; i++) { size_t w; i2s_channel_write(m->tx, z, sizeof(z), &w, 1000); }
        i2s_channel_disable(m->tx);
        ok = m->ok;
      }
      i2s_del_channel(m->tx);
    }
    heap_caps_free(m);
  }
  rttyTxEtat = ok ? 2 : 3;
  vTaskDelete(nullptr);
}
