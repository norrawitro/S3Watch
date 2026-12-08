// OTA แบบดึงเอง: บอร์ดอ่าน manifest จาก repo ส่วนตัว (GitHub API + กุญแจอ่านอย่างเดียว)
// ถ้าเวอร์ชันใหม่กว่า FW_VERSION → ดาวน์โหลด .bin → ตรวจ MD5 → ติดตั้งลงช่องสำรอง → รีสตาร์ต
// manifest (สร้างโดย tools/publish_ota.sh):
//   {"version": 2610171300, "file": "es3c28p/rec_s3_2610171300.bin", "size": 1086336, "md5": "..."}
// ต้องมีใน secrets.h: OTA_GH_TOKEN (กุญแจอ่าน NRW_OTA) · ต่อ Wi-Fi ก่อนเรียก
#pragma once
#include <NetworkClientSecure.h>
#include <HTTPClient.h>
#include <Update.h>
#include <time.h>
#include "github_ca.h"

#ifndef FW_VERSION
#define FW_VERSION 0                     // คอมไพล์ผ่าน upload.sh/publish_ota.sh จะใส่วันเวลาให้
#endif
#ifndef OTA_GH_TOKEN
#define OTA_GH_TOKEN ""
#endif
#ifndef OTA_GH_REPO
#define OTA_GH_REPO "norrawitro/NRW_OTA"
#endif
#ifndef OTA_MANIFEST
#define OTA_MANIFEST "es3c28p/manifest.json"
#endif

typedef void (*OtaSay)(const char *msg);
typedef void (*OtaProgress)(int pct);

// ดึงค่าจาก JSON แบบง่าย (manifest เราสร้างเอง รูปแบบคงที่)
static String jsonField(const String &js, const char *key) {
  int k = js.indexOf(String("\"") + key + "\"");
  if (k < 0) return "";
  int c = js.indexOf(':', k);
  int s = c + 1;
  while (s < (int)js.length() && (js[s] == ' ' || js[s] == '"')) s++;
  int e = s;
  while (e < (int)js.length() && js[e] != '"' && js[e] != ',' && js[e] != '}') e++;
  return js.substring(s, e);
}

static bool ghOpen(HTTPClient &http, NetworkClientSecure &cli, const String &path) {
  cli.setCACert(GITHUB_CA);
  cli.setTimeout(15);
  String url = String("https://api.github.com/repos/") + OTA_GH_REPO + "/contents/" + path + "?ref=main";
  if (!http.begin(cli, url)) return false;
  http.setTimeout(15000);
  http.addHeader("Authorization", String("Bearer ") + OTA_GH_TOKEN);
  http.addHeader("Accept", "application/vnd.github.raw");
  http.addHeader("X-GitHub-Api-Version", "2022-11-28");
  http.setUserAgent(OTA_MANIFEST);
  return true;
}

// ตั้งนาฬิกาจาก NTP (ใช้ตรวจวันหมดอายุใบรับรอง)
static void otaSyncTime() {
  if (time(nullptr) > 1700000000) return;
  configTime(7 * 3600, 0, "pool.ntp.org", "time.google.com");
  for (int i = 0; i < 50 && time(nullptr) < 1700000000; i++) delay(100);
}

// คืน true = มีอัปเดตและติดตั้งสำเร็จ (ผู้เรียกต้องรีสตาร์ต) · false = ไม่มี/ผิดพลาด (ข้อความผ่าน say)
bool otaPull(OtaSay say, OtaProgress prog) {
  if (strlen(OTA_GH_TOKEN) == 0) { say("no OTA_GH_TOKEN in secrets.h"); return false; }
  otaSyncTime();

  say("checking update...");
  NetworkClientSecure cli;
  HTTPClient http;
  if (!ghOpen(http, cli, OTA_MANIFEST)) { say("connect failed"); return false; }
  int code = http.GET();
  if (code != 200) {
    char m[48]; snprintf(m, sizeof(m), "manifest HTTP %d", code); say(m);
    http.end(); return false;
  }
  String js = http.getString();
  http.end();

  uint32_t ver = strtoul(jsonField(js, "version").c_str(), nullptr, 10);
  String file = jsonField(js, "file"), md5 = jsonField(js, "md5");
  uint32_t size = strtoul(jsonField(js, "size").c_str(), nullptr, 10);
  Serial.printf("OTA manifest: version %u (running %u) size %u\n", ver, (uint32_t)FW_VERSION, size);
  if (!ver || !size || file.isEmpty() || md5.length() != 32) { say("bad manifest"); return false; }
  if (ver <= (uint32_t)FW_VERSION) { say("already up to date"); return false; }

  char m[48]; snprintf(m, sizeof(m), "downloading v%u", ver); say(m);
  if (!ghOpen(http, cli, file)) { say("connect failed"); return false; }
  code = http.GET();
  if (code != 200) {
    snprintf(m, sizeof(m), "firmware HTTP %d", code); say(m);
    http.end(); return false;
  }
  if (!Update.begin(size)) { say("not enough OTA space"); http.end(); return false; }
  Update.setMD5(md5.c_str());
  NetworkClient *s = http.getStreamPtr();
  uint8_t buf[2048];
  uint32_t done = 0, lastT = millis();
  int lastPct = -1;
  while (done < size && millis() - lastT < 15000) {
    size_t avail = s->available();
    if (!avail) { delay(5); continue; }
    int n = s->readBytes(buf, min(avail, sizeof(buf)));
    if (n <= 0) continue;
    if (Update.write(buf, n) != (size_t)n) break;
    done += n; lastT = millis();
    int pct = done * 100 / size;
    if (pct != lastPct) { lastPct = pct; prog(pct); }
  }
  http.end();
  if (done != size) { Update.abort(); say("download incomplete"); return false; }
  if (!Update.end()) {                   // ตรวจ MD5 ตรงนี้ — ไม่ตรง = ไม่ติดตั้ง
    snprintf(m, sizeof(m), "verify failed (%s)", Update.errorString()); say(m);
    return false;
  }
  say("update OK, restarting");
  return true;
}

// ────────────────────────────────────────────────────────────────────────
// WKW site OTA (F-015): text manifest (version= / url= / sha256=)
// manifest (สร้างโดย ota_publish.sh ฝั่งเว็บ):
//   version=0.3.0
//   url=http://<host>:8000/ota/s3watch.bin
//   sha256=<64 hex>      optional — manifest เก่าไม่มี sha256 → ข้าม verify
// เวอร์ชันฝั่งเครื่อง: FW_WKW_VERSION ("x.y.z") — ตั้งใน secrets.h หรือ compile flag
// ตั้ง OTA_WKW_URL = URL ของ manifest (http://<host>:8000/ota/manifest.txt)
//   → otaUpdate() จะใช้ path นี้แทน GitHub (JSON + md5) ด้านบน
#ifndef FW_WKW_VERSION
#define FW_WKW_VERSION "0.0.0"
#endif
#ifndef OTA_WKW_URL
#define OTA_WKW_URL ""
#endif

#include <WiFiClient.h>
#include <SHA256.h>
#include "wkw_ca.h"

// ดึงค่าจาก manifest แบบ text (key=value ต่อแถว · # = comment)
static String wkwField(const String &text, const char *key) {
  int p = 0;
  for (int i = 0; i <= (int)text.length(); i++) {
    if (i == (int)text.length() || text[i] == '\n') {
      String l = text.substring(p, i);
      p = i + 1;
      l.trim();
      if (l.length() == 0 || l.startsWith("#")) continue;
      int eq = l.indexOf('=');
      if (eq <= 0) continue;
      String k = l.substring(0, eq);
      k.trim();
      if (k == key) {
        String v = l.substring(eq + 1);
        v.trim();
        return v;
      }
    }
  }
  return "";
}

// เปรียบเทียบเวอร์ชัน "x.y.z" (สูงสุด 3 ส่วน · ส่วนที่ขาด = 0) → >0 = a ใหม่กว่า
static int wkwVerCmp(const String &a, const String &b) {
  int pa[3] = {0, 0, 0}, pb[3] = {0, 0, 0};
  int i = 0;
  for (int c = 0; c < (int)a.length() && i < 3; c++) {
    char ch = a[c];
    if (ch >= '0' && ch <= '9') pa[i] = pa[i] * 10 + (ch - '0');
    else if (ch == '.' && i < 2) i++;
    else break;
  }
  i = 0;
  for (int c = 0; c < (int)b.length() && i < 3; c++) {
    char ch = b[c];
    if (ch >= '0' && ch <= '9') pb[i] = pb[i] * 10 + (ch - '0');
    else if (ch == '.' && i < 2) i++;
    else break;
  }
  for (i = 0; i < 3; i++)
    if (pa[i] != pb[i]) return pa[i] - pb[i];
  return 0;
}

// ต่อ HTTP ไป URL (http = plain · https = ใบรับรอง WKW)
static bool wkwBegin(HTTPClient &http, const String &url) {
  if (url.startsWith("https://")) {
    NetworkClientSecure cli;
    cli.setCACert(WKW_CA);
    cli.setTimeout(15);
    if (!http.begin(cli, url)) return false;
  } else {
    WiFiClient cli;
    cli.setTimeout(15);
    if (!http.begin(cli, url)) return false;
  }
  http.setTimeout(15000);
  return true;
}

// ดึง manifest text จากเว็บ WKW → เปรียบเทียบ version → ดาวน์โหลด →
// ตรวจ sha256 (ถ้า manifest มี) → ติดตั้ง
// คืน true = อัปเดตสำเร็จ (ผู้เรียกต้องรีสตาร์ต) · false = ไม่มี/ผิดพลาด
bool otaPullWkw(OtaSay say, OtaProgress prog, const String &url) {
  if (url.length() == 0) { say("no OTA_WKW_URL"); return false; }
  otaSyncTime();

  say("checking update...");
  HTTPClient http;
  if (!wkwBegin(http, url)) { say("connect failed"); return false; }
  int code = http.GET();
  if (code != 200) {
    char m[48]; snprintf(m, sizeof(m), "manifest HTTP %d", code); say(m);
    http.end(); return false;
  }
  String text = http.getString();
  http.end();

  String mVer = wkwField(text, "version"), mUrl = wkwField(text, "url");
  String mSha = wkwField(text, "sha256");
  Serial.printf("WKW OTA: manifest %s (running %s)\n", mVer.c_str(), FW_WKW_VERSION);
  if (mVer.length() == 0 || mUrl.length() == 0) { say("bad manifest"); return false; }
  if (wkwVerCmp(mVer, FW_WKW_VERSION) <= 0) { say("already up to date"); return false; }
  if (!mUrl.startsWith("http://") && !mUrl.startsWith("https://")) { say("bad url"); return false; }

  char m[48]; snprintf(m, sizeof(m), "downloading %s", mVer.c_str()); say(m);
  if (!wkwBegin(http, mUrl)) { say("connect failed"); return false; }
  code = http.GET();
  if (code != 200) {
    snprintf(m, sizeof(m), "firmware HTTP %d", code); say(m);
    http.end(); return false;
  }
  int32_t fsz = http.size();   // content-length (อาจ -1 ถ้า server ไม่ส่ง)
  if (!Update.begin(fsz > 0 ? (size_t)fsz : 0)) { say("not enough OTA space"); http.end(); return false; }
  SHA256Class sha;
  NetworkClient *s = http.getStreamPtr();
  uint8_t buf[2048];
  uint32_t done = 0, lastT = millis();
  int lastPct = -1;
  while (millis() - lastT < 15000) {
    if (fsz > 0 && done >= (uint32_t)fsz) break;
    size_t avail = s->available();
    if (!avail) {
      if (fsz <= 0 && !s->connected()) break;   // ไม่รู้ขนาด + stream จบ
      delay(5); continue;
    }
    int n = s->readBytes(buf, min(avail, sizeof(buf)));
    if (n <= 0) continue;
    sha.update(buf, (unsigned int)n);
    if (Update.write(buf, n) != (size_t)n) break;
    done += n; lastT = millis();
    if (fsz > 0) {
      int pct = done * 100 / (uint32_t)fsz;
      if (pct != lastPct) { lastPct = pct; prog(pct); }
    }
  }
  http.end();
  if (fsz > 0 && done != (uint32_t)fsz) { Update.abort(); say("download incomplete"); return false; }
  if (mSha.length() > 0) {
    String got = sha.final();                   // hex ต่ำ (reset ตัว hash)
    if (got.toLowerCase() != mSha.toLowerCase()) {
      Update.abort();
      Serial.printf("WKW OTA sha256 mismatch: got %s\n", got.c_str());
      say("sha256 mismatch");
      return false;
    }
  }
  if (!Update.end()) {
    snprintf(m, sizeof(m), "verify failed (%s)", Update.errorString()); say(m);
    return false;
  }
  say("update OK, restarting");
  return true;
}

// จุดเข้าหลัก: ตั้ง OTA_WKW_URL → เว็บ WKW (manifest text + sha256) · ไม่ตั้ง → GitHub (JSON + md5)
bool otaUpdate(OtaSay say, OtaProgress prog) {
  if (strlen(OTA_WKW_URL) > 0) return otaPullWkw(say, prog, OTA_WKW_URL);
  return otaPull(say, prog);
}
