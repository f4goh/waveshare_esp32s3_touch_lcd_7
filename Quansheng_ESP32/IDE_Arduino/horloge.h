// horloge.h – horloge temps réel I2C (module « Tiny RTC » DS1307, ou DS3231) et heure réseau (NTP)
// F4GSC
//
// Bus I2C de la carte (SDA GPIO8, SCL GPIO9), adresse 0x68. L'horloge garde l'heure en UTC ;
// l'affichage est en heure de Paris (heure d'été automatique).
// Au démarrage, l'heure de l'horloge est reprise ; dès que le Wi-Fi donne l'heure NTP,
// l'horloge est remise à l'heure (puis toutes les 6 h).
#pragma once
#include <Wire.h>
#include <time.h>
#include <sys/time.h>
#include "esp_sntp.h"

static const uint8_t RTC_ADDR = 0x68;
static const char *TZ_PARIS = "CET-1CEST,M3.5.0,M10.5.0/3";

enum HeureSource { H_AUCUNE, H_RTC, H_NTP };
static bool rtcPresent = false;          // un composant répond à 0x68
static bool rtcValide = false;           // il contenait une heure plausible au démarrage
static volatile HeureSource heureSrc = H_AUCUNE;
static volatile bool ntpNouveau = false; // NTP vient de donner l'heure : à recopier dans l'horloge
static uint32_t rtcDerniereEcriture = 0;

static uint8_t bcd2bin(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static uint8_t bin2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

static bool rtcLire(struct tm &t) {
  Wire.beginTransmission(RTC_ADDR);
  Wire.write(0);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)RTC_ADDR, 7) != 7) return false;
  uint8_t r[7];
  for (int i = 0; i < 7; i++) r[i] = Wire.read();
  if (r[0] & 0x80) return false;                    // DS1307 : horloge arrêtée (bit CH), jamais mise à l'heure
  memset(&t, 0, sizeof(t));
  t.tm_sec = bcd2bin(r[0] & 0x7F);
  t.tm_min = bcd2bin(r[1] & 0x7F);
  if (r[2] & 0x40) {                                // format 12 h (non utilisé par Quansheng_ESP32, toléré)
    int h = bcd2bin(r[2] & 0x1F) % 12;
    if (r[2] & 0x20) h += 12;
    t.tm_hour = h;
  } else t.tm_hour = bcd2bin(r[2] & 0x3F);
  t.tm_mday = bcd2bin(r[4] & 0x3F);
  t.tm_mon = bcd2bin(r[5] & 0x1F) - 1;
  t.tm_year = bcd2bin(r[6]) + 100;
  return t.tm_sec < 60 && t.tm_min < 60 && t.tm_hour < 24 && t.tm_mday >= 1 && t.tm_mday <= 31 &&
         t.tm_mon >= 0 && t.tm_mon < 12 && t.tm_year >= 124;     // 2024 ou plus
}

static bool rtcEcrire(time_t utc) {
  struct tm t;
  gmtime_r(&utc, &t);
  Wire.beginTransmission(RTC_ADDR);
  Wire.write(0);
  Wire.write(bin2bcd(t.tm_sec) & 0x7F);             // bit CH à 0 : l'horloge tourne
  Wire.write(bin2bcd(t.tm_min));
  Wire.write(bin2bcd(t.tm_hour));                   // format 24 h
  Wire.write(bin2bcd(t.tm_wday ? t.tm_wday : 7));
  Wire.write(bin2bcd(t.tm_mday));
  Wire.write(bin2bcd(t.tm_mon + 1));
  Wire.write(bin2bcd(t.tm_year % 100));
  return Wire.endTransmission() == 0;
}

// UTC « struct tm » -> time_t, sans dépendre du fuseau courant
static time_t utcVersTime(struct tm t) {
  static const int cumul[12] = {0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334};
  int y = t.tm_year + 1900;
  long jours = (y - 1970) * 365L + ((y - 1969) / 4) - ((y - 1901) / 100) + ((y - 1601) / 400);
  jours += cumul[t.tm_mon] + t.tm_mday - 1;
  if (t.tm_mon > 1 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) jours++;
  return (time_t)jours * 86400 + t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec;
}

static void ntpRecu(struct timeval *) { heureSrc = H_NTP; ntpNouveau = true; }

// au démarrage : fuseau, lecture de l'horloge
static void horlogeDebut() {
  setenv("TZ", TZ_PARIS, 1);
  tzset();
  Wire.beginTransmission(RTC_ADDR);
  rtcPresent = Wire.endTransmission() == 0;
  struct tm t;
  if (rtcPresent && rtcLire(t)) {
    struct timeval tv = {utcVersTime(t), 0};
    settimeofday(&tv, nullptr);
    rtcValide = true;
    heureSrc = H_RTC;
  }
}

// Wi-Fi connecté : heure réseau (rappelle aussi le fuseau, que configTzTime fixe)
static void horlogeReseau() {
  sntp_set_time_sync_notification_cb(ntpRecu);
  sntp_set_sync_interval(6UL * 3600UL * 1000UL);
  configTzTime(TZ_PARIS, "pool.ntp.org", "time.google.com", "162.159.200.1");   // le 3e sans DNS (time.cloudflare.com)
}

// dans la boucle : recopie l'heure NTP dans l'horloge ; renvoie true si elle a été écrite
static bool horlogeBoucle() {
  if (!ntpNouveau) return false;
  ntpNouveau = false;
  if (!rtcPresent) return false;
  bool ok = rtcEcrire(time(nullptr));
  if (ok) { rtcDerniereEcriture = millis(); rtcValide = true; }
  return ok;
}

static bool heureConnue() { return heureSrc != H_AUCUNE; }

// "15:48:12" en heure locale (vide si l'heure est inconnue)
static void heureTexte(char *out, size_t n, bool secondes = true) {
  if (!heureConnue()) { out[0] = 0; return; }
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  strftime(out, n, secondes ? "%H:%M:%S" : "%H:%M", &t);
}
