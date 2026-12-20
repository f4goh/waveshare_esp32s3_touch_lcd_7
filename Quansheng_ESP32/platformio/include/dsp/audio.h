// audio.h – essais de l'interface audio
//  - émission : ton carré produit directement par la PWM matérielle (LEDC) sur GPIO11, à la
//    fréquence du ton ; aucun calcul ni interruption, donc parfaitement continu. Le filtre RC de
//    l'interface et celui du micro du poste arrondissent le signal. Le niveau joue sur le rapport
//    cyclique (fondamental proportionnel à sin(π·D)).
//  - réception : GPIO6 (ADC1) lu en continu à 19 200 Hz ; le décodeur SSTV (sstv.h) prend tous les
//    échantillons ; la moyenne de deux échantillons (9 600 Hz) va au démodulateur APRS (aprs.h) et,
//    sur la page Essais audio, à une FFT de 1024 points
#pragma once
#include <esp_adc/adc_continuous.h>
#include <esp_heap_caps.h>

static const int PIN_AUDIO_TX = 11;            // vers le micro du poste (broche 3 du lecteur microSD)
static const int PIN_AUDIO_RX = 6;             // depuis le haut-parleur du poste (connecteur Sensor AD)
static const int AU_LEDC_CH = 0;
static const int AU_SQ_BITS = 10;              // 1024 pas ; de 300 à 2700 Hz sans difficulté

// ---------------------------------------------------------------- émission
static volatile bool auTxOn = false;
static bool auPwmOk = false;
static uint16_t auFreq = 1750;
static int auNiveau = 75;                              // % de la pleine échelle
static uint32_t T1750_DUREE = 3000;                    // salve de 1 750 Hz (page Réglage) : 0,5 à 6 s

static uint32_t auSqDuty(int niveau) {                // rapport cyclique donnant le niveau voulu
  float d = asinf(constrain(niveau, 0, 100) / 100.0f) / (float)M_PI;   // 0 … 0,5
  return (uint32_t)lroundf(d * (1 << AU_SQ_BITS));
}
static void auTon(uint16_t f, int niveau) {           // change la fréquence ou le niveau en cours
  auFreq = f; auNiveau = niveau;
  if (auTxOn && auPwmOk) { ledcChangeFrequency(PIN_AUDIO_TX, f, AU_SQ_BITS); ledcWrite(PIN_AUDIO_TX, auSqDuty(niveau)); }
}

static void auTxStart(uint16_t f, int niveau) {
  auFreq = f; auNiveau = niveau;
  auPwmOk = ledcAttachChannel(PIN_AUDIO_TX, f, AU_SQ_BITS, AU_LEDC_CH);
  if (!auPwmOk) return;                              // PWM refusée : rien n'est émis (signalé à l'écran)
  ledcWrite(PIN_AUDIO_TX, auSqDuty(niveau));
  auTxOn = true;
}

static void auTxStop() {
  if (!auTxOn) return;
  auTxOn = false;
  if (auPwmOk) { ledcWrite(PIN_AUDIO_TX, 0); ledcDetach(PIN_AUDIO_TX); }
  pinMode(PIN_AUDIO_TX, INPUT);                      // repos : sortie haute impédance
}

// ---------------------------------------------------------------- réception
static const int AU_N = 1024;                          // points de FFT
static const uint32_t AU_RX_RATE = 9600;               // 8 échantillons par bit à 1200 bauds ; spectre 0-4,8 kHz
static const uint32_t AU_ADC_RATE = 19200;             // lecture de l'ADC (SSTV), divisée par 2 pour le reste
static const int AU_BINS = AU_N / 2;
static volatile bool auRxOn = false;                   // spectre demandé (page Essais audio)
static volatile bool aprsRxOn = false;                 // démodulateur APRS demandé
static void aprsDemodSample(int v);                    // aprs.h
static volatile bool sstvRxOn = false;                 // décodeur SSTV demandé
static void sstvSample(int v);                         // sstv.h
static volatile bool rttyRxOn = false;                 // décodeur RTTY demandé
static volatile bool auNivOn = false;                  // mesure du niveau seule (page principale, RX/TX)
static void rttySample(int v);                         // rtty.h
static volatile uint32_t auRxSeq = 0;                  // nouvelle FFT disponible
static float *auSpec = nullptr;                        // dB, AU_BINS valeurs (lissées)
static float auPicHz = 0, auPicDb = -120, auVpp = 0, auMoy = 0;
static bool auSature = false;
static TaskHandle_t auTask = nullptr;
static adc_continuous_handle_t auAdc = nullptr;

struct Biquad {
  float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
  inline float run(float x) { float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
  void init(bool passeBande, float f0, float q, float fs) {         // formules RBJ
    float w = 2 * (float)M_PI * f0 / fs, c = cosf(w), al = sinf(w) / (2 * q), a0 = 1 + al;
    if (passeBande) { b0 = al; b1 = 0; b2 = -al; }
    else { b0 = (1 - c) / 2; b1 = 1 - c; b2 = (1 - c) / 2; }
    b0 /= a0; b1 /= a0; b2 /= a0; a1 = -2 * c / a0; a2 = (1 - al) / a0; z1 = z2 = 0;
  }
};

// ---- mesure du son reçu (9 600 Hz), pour régler le volume du poste : crête (% de la pleine
// échelle de l'ADC), écrêtage, et rapport signal / bruit estimé : puissance dans la bande des
// signaux (1 000 à 2 400 Hz : SSTV, RTTY, AFSK) comparée à celle d'une bande sans signal utile
// (2 750 à 3 250 Hz), ramenée à la même largeur
#ifndef AU_K_BRUIT
#define AU_K_BRUIT 9.7365f
#endif
static volatile float auNivPct = 0;                    // crête des 250 dernières ms (%)
static volatile float auSnrDb = NAN;                   // NAN : pas assez de son pour l'estimer
static volatile bool auEcrete = false;
static volatile uint32_t auNivMs = 0;                  // dernière mesure
// souffle FM (squelch ouvert sans porteuse) : il sort plus fort que la parole. Un bloc dont le
// rapport signal / bruit estimé est sous 6 dB est du souffle : il n'entre pas dans le niveau à
// régler. Le niveau de la modulation est la crête des blocs « signal » des 2 dernières secondes.
static volatile bool auSouffle = false;                // dernier bloc : souffle
static volatile float auNivSigPct = 0;                 // crête de la modulation (2 s)
static volatile uint32_t auNivSigMs = 0;               // dernier bloc « signal »
static Biquad auBs, auBn, auBn2, auBn3;              // bruit : 3 cellules (flancs raides)
static void auMesure(int v, int brut0, int brut1) {
  static bool init = false; static float dc = 2048, ps = 0, pn = 0, pk = 0, psL = 0, pnL = 0; static int n = 0; static bool ec = false;
  static const float FS0 = 1550, QS = 1.1f, FN0 = 3000, QN = 6.0f;
  if (!init) { auBs.init(true, FS0, QS, 9600); auBn.init(true, FN0, QN, 9600); auBn2.init(true, FN0, QN, 9600); auBn3.init(true, FN0, QN, 9600); dc = v; init = true; }
  dc += 0.001f * (v - dc);
  float x = v - dc;
  float a = fabsf(x); if (a > pk) pk = a;
  if (brut0 < 8 || brut0 > 4087 || brut1 < 8 || brut1 > 4087) ec = true;
  float s = auBs.run(x), b = auBn3.run(auBn2.run(auBn.run(x)));
  ps += s * s; pn += b * b;
  if (++n < 2400) return;
  ps /= n; pn /= n;
  psL = psL ? 0.6f * psL + 0.4f * ps : ps; pnL = pnL ? 0.6f * pnL + 0.4f * pn : pn;
  float pct = pk * 100 / 2048;
  auNivPct = pct; auEcrete = ec;
  const float k = AU_K_BRUIT;                            // rapport des largeurs de bande (mesuré sur un bruit blanc)
  if (pct < 1.0f || pnL <= 0) auSnrDb = NAN;           // silence (squelch fermé ?)
  else { float bruit = k * pnL, sig = psL - bruit; auSnrDb = sig > 0 ? fminf(40, fmaxf(0, 10 * log10f(sig / bruit))) : 0; }
  uint32_t mt = millis();
  bool souffle = pct >= 1.0f && !isnan(auSnrDb) && auSnrDb < 6;
  auSouffle = souffle;
  if (pct >= 1.0f && !souffle) {                      // modulation : crête tenue 2 s
    if (mt - auNivSigMs > 2000 || pct > auNivSigPct) auNivSigPct = pct;
    auNivSigMs = mt;
  }
  auNivMs = mt;
  ps = pn = pk = 0; n = 0; ec = false;
}

static void fftReel(float *re, float *im, int n) {     // FFT radix 2 en place
  for (int i = 1, j = 0; i < n; i++) {
    int b = n >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b;
    if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (int len = 2; len <= n; len <<= 1) {
    float a = -2 * (float)M_PI / len, wr = cosf(a), wi = sinf(a);
    for (int i = 0; i < n; i += len) {
      float cr = 1, ci = 0;
      for (int k = 0; k < len / 2; k++) {
        int p = i + k, q = p + len / 2;
        float tr = re[q] * cr - im[q] * ci, ti = re[q] * ci + im[q] * cr;
        re[q] = re[p] - tr; im[q] = im[p] - ti; re[p] += tr; im[p] += ti;
        float nr = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = nr;
      }
    }
  }
}

static bool auAdcStart() {
  adc_continuous_handle_cfg_t hc = {};
  hc.max_store_buf_size = 2048; hc.conv_frame_size = 256;   // peu de RAM interne (tourne en fond)
  if (adc_continuous_new_handle(&hc, &auAdc) != ESP_OK) { auAdc = nullptr; return false; }
  adc_unit_t unit; adc_channel_t ch;
  adc_continuous_io_to_channel(PIN_AUDIO_RX, &unit, &ch);
  static adc_digi_pattern_config_t pat = {};
  pat.atten = ADC_ATTEN_DB_12; pat.channel = ch; pat.unit = unit; pat.bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
  adc_continuous_config_t dc = {};
  dc.pattern_num = 1; dc.adc_pattern = &pat; dc.sample_freq_hz = AU_ADC_RATE;
  dc.conv_mode = ADC_CONV_SINGLE_UNIT_1; dc.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
  if (adc_continuous_config(auAdc, &dc) != ESP_OK || adc_continuous_start(auAdc) != ESP_OK) {
    adc_continuous_deinit(auAdc); auAdc = nullptr; return false;
  }
  return true;
}
static void auAdcStop() {
  if (!auAdc) return;
  adc_continuous_stop(auAdc); adc_continuous_deinit(auAdc); auAdc = nullptr;
}

// tampons de la FFT en PSRAM (13 Ko) : la RAM interne reste libre pour le chiffrement (agenda, ville)
static float *auRe = nullptr, *auIm = nullptr, *auWin = nullptr;
static uint8_t *auRaw = nullptr;
static volatile uint32_t auAdcRelances = 0;            // ADC relancé faute de données (journal)
static volatile uint32_t auAdcEchecs = 0;              // démarrages de l'ADC refusés (journal)
static void auRxTache(void *) {
  float *re = auRe, *im = auIm, *win = auWin;
  uint8_t *raw = auRaw;
  for (int i = 0; i < AU_N; i++) win[i] = 0.5f - 0.5f * cosf(2 * (float)M_PI * i / (AU_N - 1));
  for (;;) {
    if (!auRxOn && !aprsRxOn && !sstvRxOn && !rttyRxOn && !auNivOn) {   // plus rien à faire : ADC libéré, la tâche attend
      auAdcStop(); vTaskDelay(pdMS_TO_TICKS(50)); continue;
    }
    if (!auAdc && !auAdcStart()) {
      static uint32_t tLog = 0;
      if (millis() - tLog > 10000) { tLog = millis(); auAdcEchecs++; }
      vTaskDelay(pdMS_TO_TICKS(300)); continue;
    }
    int n = 0; int vmin = 4095, vmax = 0; float somme = 0;
    static int prec = -1;                              // 19 200 -> 9 600 Hz : moyenne de deux échantillons
    int muet = 0;                                      // lectures sans données d'affilée
    while (n < AU_N && (auRxOn || aprsRxOn || sstvRxOn || rttyRxOn || auNivOn)) {
      uint32_t lu = 0;
      if (adc_continuous_read(auAdc, raw, 256, &lu, 200) != ESP_OK) {
        // l'ADC ne donne plus rien (par exemple après un redémarrage logiciel, mise à jour par
        // Wi-Fi) : il est arrêté puis relancé, au lieu d'attendre un appui sur Reset
        if (++muet >= 5) { auAdcStop(); auAdcRelances++; break; }
        continue;
      }
      muet = 0;
      for (uint32_t k = 0; k + SOC_ADC_DIGI_RESULT_BYTES <= lu; k += SOC_ADC_DIGI_RESULT_BYTES) {
        adc_digi_output_data_t *d = (adc_digi_output_data_t *)&raw[k];
        int v0 = d->type2.data;
        if (sstvRxOn) sstvSample(v0);
        if (prec < 0) { prec = v0; continue; }
        int v = (prec + v0) >> 1; auMesure(v, prec, v0); prec = -1;
        if (aprsRxOn) aprsDemodSample(v);
        if (rttyRxOn) rttySample(v);
        if (!auRxOn || n >= AU_N) continue;
        re[n++] = v; somme += v;
        if (v < vmin) vmin = v; if (v > vmax) vmax = v;
      }
      if (!auRxOn) { n = 0; vmin = 4095; vmax = 0; somme = 0; }
      if (!auRxOn && !aprsRxOn && !sstvRxOn && !rttyRxOn && !auNivOn) break;
    }
    if (n < AU_N || !auRxOn) continue;
    float moy = somme / AU_N;
    for (int i = 0; i < AU_N; i++) { re[i] = (re[i] - moy) * win[i]; im[i] = 0; }
    fftReel(re, im, AU_N);
    // amplitude d'un sinus de pleine échelle (2048 crête, fenêtre de Hann : gain 0,5) = 0 dB
    const float ref = 2048.0f * AU_N / 4;
    float pic = -200; int ip = 0;
    for (int i = 0; i < AU_BINS; i++) {
      float m = sqrtf(re[i] * re[i] + im[i] * im[i]) / ref;
      float db = 20 * log10f(m + 1e-7f);
      auSpec[i] = auSpec[i] < -150 ? db : 0.5f * auSpec[i] + 0.5f * db;    // léger lissage
      if (i >= 3 && db > pic) { pic = db; ip = i; }
    }
    float fin = 0;                                        // interpolation du pic entre deux raies
    if (ip > 0 && ip < AU_BINS - 1) {
      float a = auSpec[ip - 1], b = auSpec[ip], c = auSpec[ip + 1], den = a - 2 * b + c;
      if (den != 0) fin = 0.5f * (a - c) / den;
    }
    auPicHz = (ip + fin) * AU_RX_RATE / AU_N; auPicDb = pic;
    auVpp = (vmax - vmin) * 3.1f / 4095; auMoy = moy * 3.1f / 4095;
    auSature = vmin < 20 || vmax > 4075;
    auRxSeq++;
  }
}

// tâche audio : créée une seule fois, pile en PSRAM (au démarrage, la RAM interne est prise par le
// chiffrement des connexions internet : une pile interne pouvait manquer et le son ne marchait
// qu'après un redémarrage). Elle ne se supprime plus : sans travail, elle libère l'ADC et attend.
static bool auTache() {
  if (auTask) return true;
  if (xTaskCreatePinnedToCoreWithCaps(auRxTache, "audioRX", 6144, nullptr, 2, &auTask, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
    auTask = nullptr; return false;
  }
  return true;
}
static void auRxStart() {
  if (!auSpec) {
    auSpec = (float *)heap_caps_malloc(AU_BINS * sizeof(float), MALLOC_CAP_SPIRAM);
    auRe = (float *)heap_caps_malloc(AU_N * sizeof(float), MALLOC_CAP_SPIRAM);
    auIm = (float *)heap_caps_malloc(AU_N * sizeof(float), MALLOC_CAP_SPIRAM);
    auWin = (float *)heap_caps_malloc(AU_N * sizeof(float), MALLOC_CAP_SPIRAM);
    auRaw = (uint8_t *)heap_caps_malloc(256, MALLOC_CAP_SPIRAM);
    if (!auSpec || !auRe || !auIm || !auWin || !auRaw) { auSpec = nullptr; return; }
  }
  if (!auRxOn) for (int i = 0; i < AU_BINS; i++) auSpec[i] = -200;
  auRxOn = true;
  auTache();
}
static void auRxStop() { auRxOn = false; }
// démodulateur APRS en tâche de fond (même tâche, même ADC)
static void aprsRxDemarre() {
  aprsRxOn = true;
  if (!auSpec) { auRxStart(); auRxOn = false; }       // tampons et tâche
  if (!auRaw) { aprsRxOn = false; return; }           // PSRAM refusée
  auTache();
}
static void aprsRxArrete() { aprsRxOn = false; }
// mesure du niveau seule (page principale) : même tâche, même ADC
static void auNivDemarre() {
  auNivOn = true;
  if (!auSpec) { bool a = aprsRxOn; aprsRxOn = true; auRxStart(); auRxOn = false; aprsRxOn = a; }
  if (!auRaw) { auNivOn = false; return; }
  auTache();
}
// décodeur SSTV : même tâche, même ADC (tampons alloués par sstvInit)
static void sstvRxDemarre() {
  sstvRxOn = true;
  if (!auSpec) { bool a = aprsRxOn; aprsRxOn = true; auRxStart(); auRxOn = false; aprsRxOn = a; }
  if (!auRaw) { sstvRxOn = false; return; }
  auTache();
}
// décodeur RTTY : même tâche, même ADC (9 600 Hz)
static void rttyRxDemarre() {
  rttyRxOn = true;
  if (!auSpec) { bool a = aprsRxOn; aprsRxOn = true; auRxStart(); auRxOn = false; aprsRxOn = a; }
  if (!auRaw) { rttyRxOn = false; return; }
  auTache();
}
