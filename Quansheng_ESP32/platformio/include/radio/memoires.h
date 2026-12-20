// memoires.h – liste des mémoires (canaux 0-127), même format JSON que BaofengRig PC
// (memoires.json) : le fichier exporté par le PC s'importe tel quel, et inversement.
#pragma once
#include <LittleFS.h>
#include "radio.h"

struct Mem {
  bool used = false;
  char nom[NAME_LEN + 1] = "";
  uint32_t rx = 0, tx = 0;        // 10 Hz ; tx inutilisé si txNone
  bool txNone = false;            // « RX seul » : émission interdite
  uint16_t rxtone = 0, txtone = 0;
  bool scan = true, low = false, narrow = false;
};

static Mem mems[NB_CH];
// tableaux de travail en PSRAM : la RAM interne reste libre pour le chiffrement (météo)
#include <esp_heap_caps.h>
#include <new>
static Mem *memsPsram() {
  Mem *p = (Mem *)heap_caps_malloc(NB_CH * sizeof(Mem), MALLOC_CAP_SPIRAM);
  if (!p) p = (Mem *)malloc(NB_CH * sizeof(Mem));
  for (int i = 0; i < NB_CH; i++) new (&p[i]) Mem();
  return p;
}
static const char *memFile() { return modele == M_QUANSHENG ? "/memoires_k5.json" : "/memoires.json"; }

static int memCount() { int n = 0; for (auto &m : mems) n += m.used; return n; }

// ---------------------------------------------------------------- codage des canaux
static bool decodeChannel(const uint8_t *r, const uint8_t *nm, Mem &m) {
  m = Mem();
  if (r[0] == 0xFF) return false;
  uint32_t rx, tx;
  if (!lbcdToInt(r, rx)) return false;
  bool inh = true, zero = true;
  for (int i = 4; i < 8; i++) { if (r[i] != 0xFF) inh = false; if (r[i] != 0) zero = false; }
  m.used = true;
  m.rx = rx;
  m.txNone = inh || zero || !lbcdToInt(r + 4, tx);
  m.tx = m.txNone ? rx : tx;
  m.rxtone = r[8] | (r[9] << 8);
  m.txtone = r[10] | (r[11] << 8);
  m.scan = r[15] & 0x04;
  m.low = r[14] & 0x03;
  m.narrow = !(r[15] & 0x40);
  int k = 0;
  for (int i = 0; i < BF_NAME_LEN; i++) m.nom[k++] = (nm[i] >= 32 && nm[i] < 127) ? nm[i] : ' ';
  m.nom[k] = 0;
  while (k > 0 && m.nom[k - 1] == ' ') m.nom[--k] = 0;
  return true;
}

static void encodeChannel(const Mem &m, const uint8_t *old, uint8_t *r) {
  memset(r, 0, 16);
  intToLbcd(m.rx, r);
  if (m.txNone) memset(r + 4, 0xFF, 4); else intToLbcd(m.tx, r + 4);
  r[8] = m.rxtone & 0xFF; r[9] = m.rxtone >> 8;
  r[10] = m.txtone & 0xFF; r[11] = m.txtone >> 8;
  if (old[0] != 0xFF) { r[12] = old[12] & 0x0F; r[15] = old[15] & 0x0B; }   // S-code, BCL, PTT-ID
  r[14] = m.low ? 1 : 0;
  if (!m.narrow) r[15] |= 0x40;
  if (m.scan) r[15] |= 0x04;
}

static void encodeName(const char *nom, const uint8_t *old, uint8_t *r) {
  if (old[0] != 0xFF) memcpy(r, old, 16); else memset(r, 0xFF, 16);
  int n = strlen(nom);
  for (int i = 0; i < BF_NAME_LEN; i++) {
    char c = i < n ? nom[i] : 0;
    if (c >= 'a' && c <= 'z') c -= 32;
    r[i] = i < n ? (uint8_t)c : 0xFF;
  }
}

// mode d'une mémoire : 0 simplex, 1 relais +, 2 relais −, 3 RX seul ; off en kHz
static int memMode(const Mem &m, uint32_t &offKhz) {
  offKhz = 0;
  if (m.txNone) return 3;
  if (m.tx == m.rx) return 0;
  uint32_t d = m.tx > m.rx ? m.tx - m.rx : m.rx - m.tx;
  offKhz = d / 100;
  return m.tx > m.rx ? 1 : 2;
}

// ---------------------------------------------------------------- export JSON
static void fmtMhz(uint32_t f, char *out) {
  sprintf(out, "%lu.%05lu", (unsigned long)(f / 100000), (unsigned long)(f % 100000));
}

static String memToJson() {
  String s = "[\n";
  bool firstOne = true;
  for (int n = 0; n < NB_CH; n++) {
    const Mem &m = mems[n];
    if (!m.used) continue;
    char rx[16], tx[16], nom[24] = "";
    fmtMhz(m.rx, rx);
    if (m.txNone) strcpy(tx, "null"); else fmtMhz(m.tx, tx);
    int k = 0;
    for (const char *p = m.nom; *p; p++) { if (*p == '"' || *p == '\\') nom[k++] = '\\'; nom[k++] = *p; }
    nom[k] = 0;
    char buf[300];
    snprintf(buf, sizeof(buf),
             "%s  {\n    \"canal\": %d,\n    \"nom\": \"%s\",\n    \"rx\": %s,\n    \"tx\": %s,\n"
             "    \"rxtone\": %u,\n    \"txtone\": %u,\n    \"scan\": %s,\n    \"puissance\": \"%s\",\n"
             "    \"largeur\": \"%s\"\n  }",
             firstOne ? "" : ",\n", n, nom, rx, tx, m.rxtone, m.txtone, m.scan ? "true" : "false",
             m.low ? "Basse" : "Haute", m.narrow ? "Étroite" : "Large");
    s += buf;
    firstOne = false;
  }
  s += "\n]\n";
  return s;
}

static bool saveMemories() {
  File f = LittleFS.open("/memoires.tmp", "w");
  if (!f) return false;
  String s = memToJson();
  bool ok = f.print(s) == s.length();
  f.close();
  if (!ok) return false;
  LittleFS.remove(memFile());
  return LittleFS.rename("/memoires.tmp", memFile());
}

// ---------------------------------------------------------------- import JSON (lecteur minimal)
// Valeurs reconnues : chaînes, nombres, true/false/null ; objets et tableaux imbriqués ignorés.
struct JVal { char type = 0; String s; };   // type : 's' chaîne, 'n' nombre, 'b' booléen, 'z' null, 'x' autre

class JsonReader {
 public:
  explicit JsonReader(const String &t) : p(t.c_str()) {}
  const char *p;
  void ws() { while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') p++; }
  bool eat(char c) { ws(); if (*p == c) { p++; return true; } return false; }
  bool str(String &out) {
    ws();
    if (*p != '"') return false;
    p++;
    out = "";
    while (*p && *p != '"') {
      if (*p == '\\' && p[1]) {
        p++;
        char c = *p;
        if (c == 'n') c = ' ';
        else if (c == 'u') {                 // \uXXXX : lettres accentuées les plus courantes
          unsigned v = strtoul(String(p + 1).substring(0, 4).c_str(), nullptr, 16);
          p += 4;
          if (v == 0xC9 || v == 0xE9) { out += "É"; p++; continue; }
          c = v < 128 ? (char)v : '?';
        }
        out += c;
      } else out += *p;
      p++;
    }
    if (*p != '"') return false;
    p++;
    return true;
  }
  bool skipNested() {                         // objet ou tableau ignoré
    int depth = 0;
    do {
      ws();
      if (*p == '"') { String tmp; if (!str(tmp)) return false; continue; }
      if (*p == '{' || *p == '[') depth++;
      else if (*p == '}' || *p == ']') depth--;
      else if (!*p) return false;
      p++;
    } while (depth > 0);
    return true;
  }
  bool value(JVal &v) {
    ws();
    if (*p == '"') { v.type = 's'; return str(v.s); }
    if (*p == '{' || *p == '[') { v.type = 'x'; return skipNested(); }
    if (!strncmp(p, "true", 4)) { v.type = 'b'; v.s = "1"; p += 4; return true; }
    if (!strncmp(p, "false", 5)) { v.type = 'b'; v.s = "0"; p += 5; return true; }
    if (!strncmp(p, "null", 4)) { v.type = 'z'; v.s = ""; p += 4; return true; }
    const char *s0 = p;
    while (*p == '-' || *p == '+' || *p == '.' || *p == 'e' || *p == 'E' || (*p >= '0' && *p <= '9')) p++;
    if (p == s0) return false;
    v.type = 'n'; v.s = String(s0).substring(0, p - s0);
    return true;
  }
};

static uint32_t mhzTo10Hz(const String &t) {
  String s = t; s.trim(); s.replace(",", ".");
  return (uint32_t)llround(s.toDouble() * 100000.0);
}

static uint16_t toneFrom(const JVal &code, const JVal &label) {
  if (code.type == 'n' || (code.type == 's' && code.s.length())) return (uint16_t)code.s.toInt();
  String l = label.s; l.trim();
  if (label.type != 's' || l == "" || l == "Aucun" || l == "—") return 0;
  l.replace(",", ".");
  return (uint16_t)lround(l.toDouble() * 10);
}

// lit le texte JSON ; remplit out[] (indexé par canal). Renvoie le nombre de mémoires valides,
// -1 si le fichier n'est pas une liste. err reçoit la première erreur rencontrée.
static int parseMemories(const String &txt, Mem *out, int &ignored, String &err) {
  for (int i = 0; i < NB_CH; i++) out[i] = Mem();
  ignored = 0;
  JsonReader j(txt);
  if (!j.eat('[')) { err = "le fichier ne contient pas une liste de mémoires"; return -1; }
  int n = 0;
  if (j.eat(']')) return 0;
  do {
    if (!j.eat('{')) { err = "élément inattendu dans la liste"; return -1; }
    JVal canal, nom, rx, tx, rxtone, txtone, ctx, crx, scan, puis, larg;
    canal.type = 0;
    tx.type = 0;
    if (!j.eat('}')) {
      do {
        String key; JVal v;
        if (!j.str(key) || !j.eat(':') || !j.value(v)) { err = "JSON illisible"; return -1; }
        if (key == "canal") canal = v; else if (key == "nom") nom = v; else if (key == "rx") rx = v;
        else if (key == "tx") tx = v; else if (key == "rxtone") rxtone = v; else if (key == "txtone") txtone = v;
        else if (key == "ctcss_tx") ctx = v; else if (key == "ctcss_rx") crx = v; else if (key == "scan") scan = v;
        else if (key == "puissance") puis = v; else if (key == "largeur") larg = v;
      } while (j.eat(','));
      if (!j.eat('}')) { err = "objet JSON mal fermé"; return -1; }
    }
    // contrôle et normalisation (comme check_imported du programme PC)
    int c = canal.s.toInt();
    Mem m;
    String why;
    if (canal.type != 'n' && canal.type != 's') why = "mémoire sans numéro de canal";
    else if (c < 0 || c >= nbCh()) why = "canal " + String(c) + " hors de 0-" + String(nbCh() - 1);
    if (!why.length()) {
      m.rx = mhzTo10Hz(rx.s);
      if (!inBand(m.rx)) why = "canal " + String(c) + " : réception hors bande";
    }
    if (!why.length()) {
      String t = tx.s; t.trim(); t.toLowerCase();
      if (tx.type == 0 || (tx.type == 's' && t == "")) { m.tx = m.rx; }
      else if (tx.type == 'z' || t == "rx seul" || t == "aucun" || t == "-" || t == "non") { m.txNone = true; m.tx = m.rx; }
      else { m.tx = mhzTo10Hz(tx.s); if (!inBand(m.tx)) why = "canal " + String(c) + " : émission hors bande"; }
    }
    if (!why.length() && out[c].used) why = "canal " + String(c) + " en double";
    if (why.length()) {
      ignored++;
      if (!err.length()) err = why;
    } else {
      m.used = true;
      String nm = nom.s; nm.toUpperCase();
      int k = 0;
      for (unsigned i = 0; i < nm.length() && k < nameLen(); i++) if (nm[i] >= 32 && nm[i] < 127) m.nom[k++] = nm[i];
      m.nom[k] = 0;
      while (k > 0 && m.nom[k - 1] == ' ') m.nom[--k] = 0;
      m.rxtone = toneFrom(rxtone, crx);
      m.txtone = toneFrom(txtone, ctx);
      if (scan.type == 'b') m.scan = scan.s == "1";
      else if (scan.type == 's') { String t = scan.s; t.toLowerCase(); t.trim(); m.scan = t == "oui" || t == "1" || t == "true" || t == "vrai" || t == "x"; }
      else m.scan = true;
      m.low = puis.s == "Basse";
      String l = larg.s;
      m.narrow = l.startsWith("É") || l.startsWith("é") || l.startsWith("E") || l.startsWith("e");
      out[c] = m;
      n++;
    }
  } while (j.eat(','));
  if (!j.eat(']')) { err = "liste JSON mal fermée"; return -1; }
  return n;
}

static bool loadMemories(String &err) {
  File f = LittleFS.open(memFile(), "r");
  if (!f) { for (auto &m : mems) m = Mem(); return true; }   // pas encore de fichier : liste vide
  String t = f.readString();
  f.close();
  static Mem *tmp = memsPsram();
  int ign;
  int n = parseMemories(t, tmp, ign, err);
  if (n < 0) return false;
  memcpy(mems, tmp, sizeof(mems));
  return true;
}
