// MESHtop network side, part 2: the memory card (map packs, tile cache, logs), map tile decoding and
// downloading, and the card worker task. Split from net.cpp in 3.1.21 with no change in behaviour.
// What the two halves share is declared in net_int.h.
#include "net.h"
#include "core/stamp.h"
#include "net_int.h"
#include "core/chatlog.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <FS.h>
#include <HTTPClient.h>
#include "sdfs.h"
#include <SPI.h>
#include <NetworkClientSecure.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include <nvs.h>
#include <esp_vfs_fat.h>
#if !CONFIG_IDF_TARGET_ESP32P4
#include <esp_phy_init.h>  // the P4 has no radio of its own
#endif
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <sys/time.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include "web.h"
#include "limits.h"
#include "core/tiles.h"
#include "device/serial_log.h"  // last: Serial is the tee that also keeps the log for the SD card

extern const uint8_t ca_bundle_start[] asm("_binary_data_x509_crt_bundle_start");
extern const uint8_t ca_bundle_end[] asm("_binary_data_x509_crt_bundle_end");

namespace net {

// ================================================================ SD card tile cache (offline maps)
#if !CONFIG_IDF_TARGET_ESP32P4
static SPIClass sdSpi(FSPI);
#endif
std::atomic<bool> sdOk{false};
static uint32_t sdTiles = 0;
// Where tiles live on the card, the same places WadaMesh reads (so one card serves both):
//   /maps/<name>/<name>.pmtiles   one-file packs (PNG or JPEG tiles)
//   /maps/osm/z/x/y.png           the shared folder library; downloaded tiles are saved here too
//   /tiles/z/x/y.jpg (or .png)    WadaMesh's own folder
//   /scopething/tiles/osm/...     this panel's cache before v3.0.6 (still read)
static std::vector<st::PmTiles *> packs;
static std::atomic<bool> hasMapsOsm{false};
static std::atomic<bool> hasTilesDir{false}, hasOldCache{false};  // set by the card worker, read by the network task too
std::atomic<bool> sdChecked{false};  // the card has been looked for (mounted or not)
static uint64_t sdFreeBytes = 0;
static void sdSummary() {
  char b[200];
  int n = snprintf(b, sizeof b, "%.1f GB free", sdFreeBytes / 1e9);
  for (size_t i = 0; i < packs.size() && n < (int)sizeof b - 48; i++)
    n += snprintf(b + n, sizeof b - n, "  |  map pack %s (zoom %d-%d)", packs[i]->name.c_str(), packs[i]->minZoom, packs[i]->maxZoom);
  if (packs.empty() && !hasMapsOsm && !hasTilesDir) n += snprintf(b + n, sizeof b - n, "  |  no map packs; maps you look at are kept");
  else if (hasMapsOsm || hasTilesDir) n += snprintf(b + n, sizeof b - n, "  |  map folders: %s%s%s", hasMapsOsm ? "maps/osm" : "",
                                                    hasMapsOsm && hasTilesDir ? ", " : "", hasTilesDir ? "tiles" : "");
  if (sdTiles) snprintf(b + n, sizeof b - n, "  |  %u tiles saved since start", (unsigned)sdTiles);
  std::lock_guard<std::mutex> g(sdInfoMtx);
  sdInfo = b;
}
static void sdFree() {  // through ESP-IDF, which knows FAT32 and exFAT alike
  uint64_t total = 0, freeB = 0;
  if (esp_vfs_fat_info("/sd", &total, &freeB) == ESP_OK) sdFreeBytes = freeB;
}
static void sdFindPacks() {
  File maps = SDFS.open("/maps");
  if (!maps || !maps.isDirectory()) return;
  for (File d = maps.openNextFile(); d && packs.size() < 3; d = maps.openNextFile()) {
    if (!d.isDirectory()) continue;
    std::string name = d.name();
    size_t slash = name.rfind('/');
    if (slash != std::string::npos) name = name.substr(slash + 1);
    std::string path = "/maps/" + name + "/" + name + ".pmtiles";
    if (!SDFS.exists(path.c_str())) continue;
    File *f = new File(SDFS.open(path.c_str(), FILE_READ));
    if (!*f) {
      delete f;
      continue;
    }
    auto *pm = new st::PmTiles();
    pm->name = name;
    pm->read = [f](uint64_t off, uint32_t len, uint8_t *dst) {  // the first 2 GB of a file (ESP-IDF's file offsets are 32-bit signed)
      if (off + len > 0x7FFFFFFFull || !f->seek((uint32_t)off)) return false;
      return f->read(dst, len) == len;
    };
    if (pm->open()) {
      packs.push_back(pm);
      Serial.printf("[sd] pack %s: z%d-%d, %llu tiles, %s, %llu MB%s\n", name.c_str(), pm->minZoom, pm->maxZoom, (unsigned long long)pm->tiles,
                    pm->tileType == 3 ? "JPEG" : "PNG", (unsigned long long)(pm->bytes >> 20),
                    pm->bytes > 0x7FFFFFFFull ? " - over 2 GB: tiles past 2 GB can't be read, split it into smaller packs" : "");
    } else {
      Serial.printf("[sd] %s: can't use it (%s)\n", path.c_str(), pm->error.c_str());
      f->close();
      delete f;
      delete pm;
    }
  }
}
void sdBegin() {
#if CONFIG_IDF_TARGET_ESP32P4
  // CrowPanel Advanced ESP32-P4: the card is on SDMMC slot 0, one data line (CLK 43, CMD 44, D0 39), as in
  // Elecrow's lesson 8. The other three data pins of that slot are the touch and screen reset lines.
  SDFS.setPins(43, 44, 39);
  bool mounted = false;
  for (int tries = 0; tries < 3 && !mounted; tries++) {  // right after power-up a card may not answer yet
    if (tries) {
      SDFS.end();
      delay(400);
    }
    mounted = SDFS.begin("/sd", true /* 1-bit */, false, 20000, 8);  // 20 MHz; up to 8 open files: packs stay open
  }
  if (!mounted) {
    Serial.println("[sd] no card, or it isn't FAT32");
    std::lock_guard<std::mutex> g(sdInfoMtx);
    sdInfo = "No card found. On this panel it needs to be FAT32.";
    return;
  }
#elif defined(MESHTOP_BOARD_BASIC)
  // CrowPanel 7.0" (basic) microSD: SCK 12, MISO 13, MOSI 11, CS 10 (Elecrow lesson 3). No switches on this panel.
  if (!sdSpi.begin(12, 13, 11, 10)) return;
  if (!SDFS.begin(10, sdSpi, 40000000, "/sd", 8)) {  // up to 8 open files: packs stay open
    sdSpi.end();
    Serial.println("[sd] no card, or it isn't FAT32 / exFAT");
    std::lock_guard<std::mutex> g(sdInfoMtx);
    sdInfo = "No card found. It needs to be FAT32 or exFAT.";
    return;
  }
#else
  // CrowPanel Advance 7" microSD: SCK 5, MISO 4, MOSI 6, CS 0 (Elecrow lesson 4). On V1.3 and later the
  // card only works with the switches on the back set to TF card (S1 = 1, S0 = 1).
  if (!sdSpi.begin(5, 4, 6, 0)) return;
  if (!SDFS.begin(0, sdSpi, 40000000, "/sd", 8)) {  // up to 8 open files: packs stay open
    sdSpi.end();
    Serial.println("[sd] no card, or it isn't FAT32 / exFAT, or the switches on the back aren't set to TF card");
    std::lock_guard<std::mutex> g(sdInfoMtx);
    sdInfo = "No card found. It needs to be FAT32 or exFAT, with the switches on the back set to TF card.";
    return;
  }
#endif
  sdOk = true;
  sdOkPub = true;
  hasMapsOsm = SDFS.exists("/maps/osm");
  hasTilesDir = SDFS.exists("/tiles");
  hasOldCache = SDFS.exists("/scopething/tiles/osm");
  sdFindPacks();
  sdFree();
  sdSummary();
  Serial.printf("[sd] card mounted (%s), %llu MB, %llu MB free; tile folders:%s%s%s\n", SDFS.cardType() == CARD_SDHC ? "SDHC/SDXC" : "SD",
                SDFS.cardSize() / (1024 * 1024), sdFreeBytes / (1024 * 1024), hasMapsOsm ? " maps/osm" : "", hasTilesDir ? " tiles" : "",
                hasOldCache ? " scopething (old cache)" : "");
}
static std::string tilePath(const std::string &style, int z, int x, int y) {
  char b[96];
  snprintf(b, sizeof b, "/scopething/tiles/%s/%d/%d/%d.png", style.c_str(), z, x, y);
  return b;
}
static bool sdRead(const std::string &path, std::vector<uint8_t> &out) {
  if (!sdOk) return false;
  File f = SDFS.open(path.c_str(), FILE_READ);
  if (!f) return false;
  size_t n = f.size();
  if (n == 0 || n > 400000) {
    f.close();
    return false;
  }
  out.resize(n);
  size_t got = f.read(out.data(), n);
  f.close();
  return got == n;
}
static void sdWrite(const std::string &path, const std::vector<uint8_t> &data) {
  if (!sdOk || data.empty()) return;
  // create the folders one level at a time
  for (size_t i = 1; i < path.size(); i++)
    if (path[i] == '/') {
      std::string d = path.substr(0, i);
      if (!SDFS.exists(d.c_str())) SDFS.mkdir(d.c_str());
    }
  // Write a temporary file and rename it once it's complete, so a restart or crash mid-write never leaves a
  // half-written tile behind under the real name (those can't be decoded).
  std::string tmp = path + ".part";
  File f = SDFS.open(tmp.c_str(), FILE_WRITE);
  if (!f) return;
  size_t wrote = f.write(data.data(), data.size());
  f.close();
  if (wrote != data.size()) {  // card full or a write error
    SDFS.remove(tmp.c_str());
    return;
  }
  if (SDFS.exists(path.c_str())) SDFS.remove(path.c_str());  // FAT can't rename over a file
  if (!SDFS.rename(tmp.c_str(), path.c_str())) {
    SDFS.remove(tmp.c_str());
    return;
  }
  sdTiles++;
  sdFreeBytes = sdFreeBytes > data.size() ? sdFreeBytes - data.size() : 0;
  if (sdTiles % 25 == 1) sdSummary();
}
bool sdReady() { return sdOk; }

bool sdReadTail(const std::string &path, size_t maxBytes, std::string &out) {
  out.clear();
  if (!sdOk) return false;
  File f = SDFS.open(path.c_str(), FILE_READ);
  if (!f) return false;
  size_t n = f.size(), from = n > maxBytes ? n - maxBytes : 0;
  if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < (n - from) + lim::READ_TAIL_SPARE) {  // no room: say so, don't crash
    f.close();
    out = "(not enough free memory to show this right now)\n";
    return true;
  }
  f.seek(from);
  out.resize(n - from);
  size_t got = f.read((uint8_t *)out.data(), out.size());
  f.close();
  out.resize(got);
  if (from) {  // start at a whole line
    size_t nl = out.find('\n');
    out.erase(0, nl == std::string::npos ? out.size() : nl + 1);
  }
  return true;
}
std::vector<std::string> sdListFiles(const std::string &dir) {
  std::vector<std::string> out;
  if (!sdOk) return out;
  File d = SDFS.open(dir.c_str());
  if (!d || !d.isDirectory()) return out;
  for (File f = d.openNextFile(); f; f = d.openNextFile()) {
    if (!f.isDirectory()) out.push_back(f.name());
    f.close();
  }
  return out;
}
static void sdAppend(const std::string &path, const std::string &line) {
  if (!sdOk || line.empty()) return;
  for (size_t i = 1; i < path.size(); i++)
    if (path[i] == '/') {
      std::string d = path.substr(0, i);
      if (!SDFS.exists(d.c_str())) SDFS.mkdir(d.c_str());
    }
  File f = SDFS.open(path.c_str(), FILE_APPEND);
  if (!f) return;
  f.write((const uint8_t *)line.data(), line.size());
  f.close();
}

// ---- the log file (3.1.49). Written by the card task only; read by the settings page (FatFs has its own lock).
static const char *LOG_CUR = "/scopething/logs/meshtop-log.txt", *LOG_OLD = "/scopething/logs/meshtop-log-previous.txt";
static long logSize = -1;  // of the file being written; -1: not looked at yet
static void logFlush() {
  const char *d = nullptr;
  size_t n = 0, lost = 0;
  bool some = logfile::take(d, n, lost);
  if (some && sdOk && !(sdFreeBytes && sdFreeBytes < lim::LOG_MIN_FREE)) {
    if (logSize < 0) {
      if (!SDFS.exists("/scopething")) SDFS.mkdir("/scopething");
      if (!SDFS.exists("/scopething/logs")) SDFS.mkdir("/scopething/logs");
      File f = SDFS.open(LOG_CUR, FILE_READ);
      logSize = f ? (long)f.size() : 0;
      if (f) f.close();
    }
    if ((size_t)logSize + n > lim::LOG_FILE_MAX) {  // this file is full: it becomes "the one before", and a new one starts
      if (SDFS.exists(LOG_OLD)) SDFS.remove(LOG_OLD);
      SDFS.rename(LOG_CUR, LOG_OLD);
      logSize = 0;
    }
    File f = SDFS.open(LOG_CUR, FILE_APPEND);
    if (f) {
      size_t w = n ? f.write((const uint8_t *)d, n) : 0;
      if (lost) w += f.printf("%s(%u bytes of the log were not kept here: the card was busy)\n", n && d[n - 1] != '\n' ? "\n" : "", (unsigned)lost);
      f.close();
      logSize += (long)w;
      sdFreeBytes = sdFreeBytes > w ? sdFreeBytes - w : 0;
    }
  }
  logfile::flushed();
}
void *logOpen(bool previous, size_t &size) {
  size = 0;
  if (!sdOk) return nullptr;
  File *f = new File(SDFS.open(previous ? LOG_OLD : LOG_CUR, FILE_READ));
  if (!*f) {
    delete f;
    return nullptr;
  }
  size = f->size();
  return f;
}
size_t logRead(void *h, uint8_t *dst, size_t max) { return h ? ((File *)h)->read(dst, max) : 0; }
void logClose(void *h) {
  if (!h) return;
  ((File *)h)->close();
  delete (File *)h;
}

// Delete saved chats (v3.1.30). key "": every file in the folder goes. Otherwise each file is rewritten without
// that chat's lines, through a temporary file so a power cut can't leave half a file.
static void sdClearChats(const std::string &dir, const std::string &key) {
  if (!sdOk) return;
  int files = 0, lines = 0;
  for (auto &name : sdListFiles(dir)) {
    size_t sl = name.rfind('/');
    std::string path = dir + "/" + (sl == std::string::npos ? name : name.substr(sl + 1));
    if (path.size() > 5 && path.compare(path.size() - 5, 5, ".part") == 0) continue;
    if (key.empty()) {
      files += SDFS.remove(path.c_str()) ? 1 : 0;
      continue;
    }
    File in = SDFS.open(path.c_str(), FILE_READ);
    if (!in) continue;
    std::string tmp = path + ".part";
    SDFS.remove(tmp.c_str());
    File out = SDFS.open(tmp.c_str(), FILE_WRITE);
    if (!out) {
      in.close();
      continue;
    }
    int dropped = 0;
    std::string line;
    static char buf[1024];
    auto flushLine = [&]() {
      if (line.empty()) return;
      st::ChatLine l;
      if (st::chatLineDecode(line, l) && st::chatLineIsOf(l, key)) dropped++;
      else {
        out.write((const uint8_t *)line.data(), line.size());
        out.write((const uint8_t *)"\n", 1);
      }
      line.clear();
    };
    for (int n; (n = in.read((uint8_t *)buf, sizeof buf)) > 0;) {
      for (int i = 0; i < n; i++) {
        if (buf[i] == '\n') flushLine();
        else if (line.size() < 4000) line += buf[i];
      }
      vTaskDelay(1);
    }
    flushLine();
    in.close();
    out.close();
    if (dropped) {
      SDFS.remove(path.c_str());
      SDFS.rename(tmp.c_str(), path.c_str());
      files++;
      lines += dropped;
    } else {
      SDFS.remove(tmp.c_str());
    }
  }
  if (key.empty()) Serial.printf("[chats] all saved chats deleted from the card (%d files)\n", files);
  else Serial.printf("[chats] one chat's history deleted from the card (%d messages)\n", lines);
}

// ================================================================ tiles
class MemStream : public Stream {
 public:
  std::vector<uint8_t, std::allocator<uint8_t>> buf;
  size_t write(uint8_t c) override {
    if (buf.size() < 400000) buf.push_back(c);
    return 1;
  }
  size_t write(const uint8_t *b, size_t n) override {
    if (buf.size() + n < 400000) buf.insert(buf.end(), b, b + n);
    return n;
  }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
};

// PNG or JPEG -> RGB565 for the map (st::decodeTileRGB in core/tiles.cpp), darkened for the dark theme
// PSRAM a decode needs on top of its shared buffer: the PNG decoder's own 256 KB picture and the 128 KB result.
// Below this, tiles wait (and get asked for again) instead of the panel running out. (3.1.14 waited below
// 640 KB, but after a day the panel normally sits at 550-700 KB free, so the map stopped loading.)
static bool psramLow() { return !st::tileAdmit(heap_caps_get_free_size(MALLOC_CAP_SPIRAM), lim::TILE_LIMITS); }

static std::mutex pixMtx;
static std::vector<uint16_t *> pixSpare;
uint16_t *tilePixTake() {
  {
    std::lock_guard<std::mutex> g(pixMtx);
    if (!pixSpare.empty()) {
      uint16_t *p = pixSpare.back();
      pixSpare.pop_back();
      return p;
    }
  }
  return (uint16_t *)heap_caps_malloc(256 * 256 * 2, MALLOC_CAP_SPIRAM);
}
void tilePixDropSpares() {
  std::lock_guard<std::mutex> g(pixMtx);
  for (auto *p : pixSpare) heap_caps_free(p);
  pixSpare.clear();
}
void tilePixGive(uint16_t *pix, bool keepSpare) {
  if (!pix) return;
  {
    std::lock_guard<std::mutex> g(pixMtx);
    // spares only while PSRAM is comfortable: they are 128 KB each
    if (keepSpare && pixSpare.size() < 2 && heap_caps_get_free_size(MALLOC_CAP_SPIRAM) > lim::TILE_TRIM_BELOW) {
      pixSpare.push_back(pix);
      return;
    }
  }
  heap_caps_free(pix);
}

// noMem: it failed for lack of memory, not because the file is bad (so it must not be deleted).
// damaged: the decoder found the file itself cut short or garbled; only then may a cached copy be deleted.
static uint16_t *decodeTile(const std::vector<uint8_t> &data, bool invert, bool &noMem, bool &damaged) {
  // One tile at a time, with one buffer kept for good: the card worker and the network task both decode.
  static std::mutex mtx;
  static uint8_t *rgb = nullptr;
  std::lock_guard<std::mutex> g(mtx);
  noMem = damaged = false;
  if (data.empty()) return nullptr;
  if (!rgb) rgb = (uint8_t *)heap_caps_malloc(st::TILE_WORK_BYTES, MALLOC_CAP_SPIRAM);
  if (!rgb || psramLow()) {
    noMem = true;
    return nullptr;
  }
  st::Decode why = st::Decode::Ok;
  if (!st::decodeTileRGB(data.data(), data.size(), rgb, &why)) {
    noMem = why == st::Decode::NoMem;
    damaged = why == st::Decode::Bad;
    if (noMem) {  // rare: say how broken-up PSRAM is (walking the heap is slow, so only here)
      static uint32_t last = 0;
      if (!last || millis() - last > 60000) {
        last = st::stamp(millis());
        Serial.printf("[tile] decoder short of memory: psram free %u, largest piece %u\n",
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                      (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
      }
    }
    return nullptr;
  }
  if (invert && st::tileBrightness(rgb) < 100) invert = false;  // drawn dark already (a CARTO-dark pack, say)
  uint16_t *pix = tilePixTake();
  if (!pix) {
    noMem = true;
    return nullptr;
  }
  for (int i = 0; i < 256 * 256; i++) {
    int R = rgb[i * 3], G = rgb[i * 3 + 1], B = rgb[i * 3 + 2];
    if (invert) {
      // flip lightness, keep hue, then darken: OSM becomes a dark map
      int mx = std::max(R, std::max(G, B)), mn = std::min(R, std::min(G, B));
      int d = 255 - mx - mn;
      R = std::min(255, ((R + d) * 150 >> 8) + 4);
      G = std::min(255, ((G + d) * 155 >> 8) + 6);
      B = std::min(255, ((B + d) * 170 >> 8) + 10);
    }
    pix[i] = (uint16_t)(((R >> 3) << 11) | ((G >> 2) << 5) | (B >> 3));
  }
  return pix;
}

// A tile from the card: packs, then the shared folders (WadaMesh's order: JPEG before PNG in /tiles)
static bool sdTile(int z, int x, int y, std::vector<uint8_t> &out, const char *&from) {
  if (!sdOk) return false;
  for (auto *pm : packs)
    if (pm->get(z, (uint32_t)x, (uint32_t)y, out)) {
      from = "pack";
      return true;
    }
  char p[64];
  if (hasMapsOsm) {
    snprintf(p, sizeof p, "/maps/osm/%d/%d/%d.png", z, x, y);
    if (sdRead(p, out)) return (from = "maps/osm", true);
  }
  if (hasTilesDir) {
    snprintf(p, sizeof p, "/tiles/%d/%d/%d.jpg", z, x, y);
    if (sdRead(p, out)) return (from = "tiles", true);
    snprintf(p, sizeof p, "/tiles/%d/%d/%d.png", z, x, y);
    if (sdRead(p, out)) return (from = "tiles", true);
  }
  if (hasOldCache && sdRead(tilePath("osm", z, x, y), out)) return (from = "old cache", true);
  return false;
}

std::atomic<bool> cartoDay{false};
// Does this map style come from CARTO when a key is set? The night map always, the day map if asked for.
static bool cartoStyle(const std::string &style) { return style == "dark" || (style == "light" && cartoDay); }
static const char *cartoDir(const std::string &style) { return style == "dark" ? "carto" : "cartolight"; }
std::atomic<bool> hasCarto{false};  // a CARTO key is set (cfg belongs to the network task)

// A tile from the card for this request. With a CARTO key and the night map: CARTO's own tile, if the panel
// saved it earlier; otherwise the card's other maps (packs and folders), which the map then treats as a
// stand-in (core/tilemem.h). invert: the tile is a normal light map that must be darkened for night.
static bool cardTile(const Req &r, std::vector<uint8_t> &png, const char *&from, bool &invert) {
  st::TileAsk ask = {cartoStyle(r.style), hasCarto.load(), r.upgrade};
  if (st::tileWantsCarto(ask) && sdRead(tilePath(cartoDir(r.style), r.z, r.x, r.y), png)) {
    from = "SD (CARTO)";
    invert = false;
    return true;
  }
  png.clear();
  if (!st::tileCardOthers(ask)) return false;  // an upgrade: only CARTO's own tile will do
  invert = r.style == "dark";
  return sdTile(r.z, r.x, r.y, png, from);
}

// Decode, hand to the map, log, and keep a downloaded tile on the card.
// healPath: a tile from the panel's own download cache. If it won't decode (left half-written by a crash or a
// restart) and the panel is online, the file is deleted and false comes back so the caller downloads it again,
// instead of the map showing a blurry patch there for good. Map packs and WadaMesh's folder are never deleted.
static bool finishTile(const Req &r, std::vector<uint8_t> &png, bool fromSd, const char *from, bool invert, int expectLen,
                       bool carto, const char *healPath = nullptr, bool standIn = false) {
  Event *e = new Event();
  e->type = EV_TILE;
  e->standIn = standIn;
  e->upgrade = r.upgrade;
  e->z = r.z;
  e->x = r.x;
  e->y = r.y;
  e->gen = r.gen;
  e->style = r.style;
  bool noMem = false, damaged = false;
  e->pix = decodeTile(png, invert, noMem, damaged);
  e->ok = e->pix != nullptr;
  if (noMem) from = "memory low, later";  // asked for again in a minute
  if (!e->ok && damaged && fromSd && healPath && WiFi.status() == WL_CONNECTED) {
    bool gone = SDFS.remove(healPath);
    Serial.printf("[tile] %s %d/%d/%d from %s: %u bytes won't decode (damaged copy), %s\n", r.style.c_str(), r.z, r.x, r.y, from,
                  (unsigned)png.size(), gone ? "deleted, downloading it again" : "couldn't delete it, downloading it again");
    delete e;
    return false;
  }
  {
    static std::mutex logMtx;
    std::lock_guard<std::mutex> g(logMtx);
    static int logged = 0;
    static std::string loggedStyle;
    if (r.style != loggedStyle) {  // day <-> night: log the new style's first tiles too
      loggedStyle = r.style;
      logged = 0;
    }
    // Tiles held back for memory: one summary line a minute instead of a line each (they flooded the log and
    // used up the 30 lines meant for real tiles)
    static uint32_t waiting = 0, waitingSince = 0;
    bool heldBack = !e->ok && !strncmp(from, "nowhere", 7);
    if (heldBack) {
      if (!waiting) waitingSince = millis();
      waiting++;
    }
    if (waiting && millis() - waitingSince > 60000) {
      Serial.printf("[tile] %u tile requests waited for memory in the last minute (asked again later)\n", (unsigned)waiting);
      waiting = 0;
    }
    if (logged < 30 && !heldBack) {
      logged++;
      uint32_t sum = 0;
      if (e->pix)
        for (int i = 0; i < 256 * 256; i += 97) sum = sum * 31 + e->pix[i];
      char cut[48] = "";
      if (!fromSd && expectLen > 0 && (int)png.size() < expectLen) snprintf(cut, sizeof cut, " (cut short: %d expected)", expectLen);
      Serial.printf("[tile] %s %d/%d/%d from %s: %u bytes%s, decode %s, sum %08x, starts %02x%02x%02x%02x\n", r.style.c_str(), r.z, r.x, r.y,
                    from, (unsigned)png.size(), cut, e->ok ? "ok" : "FAILED", (unsigned)sum, png.size() > 3 ? png[0] : 0,
                    png.size() > 3 ? png[1] : 0, png.size() > 3 ? png[2] : 0, png.size() > 3 ? png[3] : 0);
    }
  }
  bool keep = e->ok && !fromSd;
  post(e);  // on screen first; saving to the card can wait a moment
  if (keep) {  // OSM tiles into the shared library (WadaMesh reads it too), CARTO's apart
    if (carto) sdWrite(tilePath(cartoDir(r.style), r.z, r.x, r.y), png);
    else {
      char p[64];
      snprintf(p, sizeof p, "/maps/osm/%d/%d/%d.png", r.z, r.x, r.y);
      sdWrite(p, png);
      hasMapsOsm = true;
    }
  }
  return true;
}

// The network task's part: download what the card didn't have.
void doTile(const Req &r, bool online) {
  if (r.gen != tileGen) return;  // the view moved on
  if (psramLow()) {  // no room to download and decode a tile now: the map asks again in a minute
    if (r.upgrade) {
      Serial.printf("[tile] %s %d/%d/%d: CARTO's tile not fetched this time (PSRAM low); the map keeps its stand-in\n", r.style.c_str(), r.z, r.x, r.y);
      return;
    }
    std::vector<uint8_t> none;
    finishTile(r, none, true, "nowhere (memory low, later)", false, -1, false);
    return;
  }
  bool carto = cartoStyle(r.style) && !cfg.cartoKey.empty();
  std::vector<uint8_t> png;
  const char *from = online ? "net" : "nowhere (offline)";
  bool invert = r.style == "dark" && !carto;
  bool fromSd = !r.sdTried && cardTile(r, png, from, invert);  // normally the card worker has looked already
  int expectLen = -1;  // Content-Length of a download, to tell a cut-off download from a bad picture
  // Not enough internal RAM for another secure connection: skip this tile for now rather than starve Wi-Fi and
  // Bluetooth. The map asks for it again later. If that goes on for minutes, close the idle CoreScope connection
  // (it opens again on its next call) so tiles aren't held back for good. Seen in 3.1.16: they never came back.
  // 3.1.41: the shortage is usually over in a second or two (a burst of Wi-Fi traffic, another download being
  // read), so wait a little for it to pass before giving up on this tile. Until then every tile asked for in
  // that moment was refused at once, and CARTO's own tiles could stay away for as long as the panel was busy.
  // The "minutes" above are counted from the first refusal of a run (a run ends after a minute without one).
  static uint32_t lowSince = 0, lowSeen = 0;
  if (!fromSd && online && !tlsTile.connected() && heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < lim::TILE_MIN_INTERNAL) {
    // One wait per shortage, not one per tile: a screenful of tiles would hold the network task for half a minute.
    static uint32_t waitedAt = 0;
    if (!waitedAt || millis() - waitedAt > 10000) {
      for (uint32_t t0 = millis(); millis() - t0 < lim::TILE_GATE_WAIT_MS && r.gen == tileGen;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= lim::TILE_MIN_INTERNAL) break;
      }
      if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < lim::TILE_MIN_INTERNAL) waitedAt = st::stamp(millis());
    }
  }
  if (!fromSd && online && !tlsTile.connected() && heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < lim::TILE_MIN_INTERNAL) {
    static uint32_t lastNote = 0;
    if (lowSince && millis() - lowSeen > 60000) lowSince = 0;  // an old run of refusals: this is a new one
    lowSeen = millis();
    if (!lowSince) lowSince = st::stamp(millis());
    if (millis() - lastNote > 10000) {
      lastNote = millis();
      Serial.printf("[tile] low on memory (internal free %u, largest %u): tile downloads wait\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                    (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    }
    if (millis() - lowSince > lim::TILE_WAIT_RESCUE_MS) {
      lowSince = st::stamp(millis());  // next try in another few minutes
      size_t before = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
      tlsApi.stop();
      tlsTile.stop();  // not connected (checked above), but a connection the far end closed can still hold its memory
      Serial.printf("[tile] tiles waited %u min for memory: closed the idle connections (internal free %u -> %u)\n",
                    (unsigned)(lim::TILE_WAIT_RESCUE_MS / 60000), (unsigned)before, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
    if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < lim::TILE_MIN_INTERNAL) {
      online = false;
      from = "nowhere (low memory, later)";
    }
  } else if (!fromSd && online) {
    lowSince = 0;
  }
  if (!fromSd && online) {
    char b[200];
    if (carto) snprintf(b, sizeof b, "https://basemaps.cartocdn.com/rastertiles/%s/%d/%d/%d.png?key=%s", r.style == "dark" ? "dark_all" : "light_all", r.z, r.x, r.y, cfg.cartoKey.c_str());
    else snprintf(b, sizeof b, "https://tile.openstreetmap.org/%d/%d/%d.png", r.z, r.x, r.y);
    HTTPClient http;
    tlsTile.setCACertBundle(ca_bundle_start, ca_bundle_end - ca_bundle_start);
    http.setReuse(true);
    if (http.begin(tlsTile, b)) {
      http.setUserAgent(UA);
      http.setTimeout(10000);
      if (http.GET() == 200) {
        MemStream ms;
        ms.buf.reserve(40000);
        int len = http.getSize();
        expectLen = len;
        if (len > 0) readBody(http, ms, len, 10000);  // yields while waiting (see readBody)
        else http.writeToStream(&ms);                  // chunked reply: let HTTPClient decode it
        png.swap(ms.buf);
      }
      http.end();
    }
  }
  st::TileAsk ask = {cartoStyle(r.style), carto, r.upgrade};
  // CARTO's tile for a square that shows a stand-in couldn't be had (offline, short of memory, a wrong key, a
  // failed download): say nothing. The map keeps the stand-in and asks again later.
  if (!fromSd && png.empty() && !st::tileReportMiss(ask)) {
    Serial.printf("[tile] %s %d/%d/%d: CARTO's tile not fetched this time (%s); the map keeps its stand-in\n", r.style.c_str(), r.z, r.x, r.y, from);
    return;
  }
  finishTile(r, png, fromSd, from, invert, expectLen, carto, nullptr, fromSd && st::tileStandIn(ask, !strcmp(from, "SD (CARTO)")));
}

// The card worker: map tiles from the SD card, on their own task, so they never wait behind a slow
// CoreScope download or a Wi-Fi reconnect (the map used to show only a grid while the panel said
// CONNECTING). Tiles the card doesn't have go on to the network task to download.
void cardTask(void *) {
  while (!sdChecked) vTaskDelay(pdMS_TO_TICKS(50));
  for (;;) {
    Req *r;
    // Wakes once a second with nothing to do, to write the log to the card when it is time (3.1.49)
    if (xQueueReceive(sdQ, &r, pdMS_TO_TICKS(1000)) != pdTRUE) {
      if (logfile::due(millis())) logFlush();
      continue;
    }
    if (logfile::due(millis())) logFlush();
    if (r->type == RQ_APPEND) {
      sdAppend(r->a, r->b);
      delete r;
      continue;
    }
    if (r->type == RQ_CHAT_CLEAR) {
      sdClearChats(r->a, r->b);
      delete r;
      continue;
    }
    if (r->type == RQ_READ) {
      Event *e = new Event();
      e->type = EV_FILE;
      e->text = r->a;
      e->ok = sdReadTail(r->a, 120000, e->blob);
      post(e);
      delete r;
      continue;
    }
    if (r->gen != tileGen) {  // the view moved on
      delete r;
      continue;
    }
    std::vector<uint8_t> png;
    const char *from = "SD";
    bool invert = false;
    if (psramLow()) {  // no room to read and decode a tile right now: fail it, the map asks again later
      png.clear();
      if (!r->upgrade) finishTile(*r, png, true, "nowhere (memory low, later)", invert, -1, false);
      delete r;
    } else if (sdOk && cardTile(*r, png, from, invert)) {
      char heal[64] = "";
      if (!strcmp(from, "maps/osm")) snprintf(heal, sizeof heal, "/maps/osm/%d/%d/%d.png", r->z, r->x, r->y);
      else if (!strcmp(from, "SD (CARTO)")) snprintf(heal, sizeof heal, "%s", tilePath(cartoDir(r->style), r->z, r->x, r->y).c_str());
      st::TileAsk ask = {cartoStyle(r->style), hasCarto.load(), r->upgrade};
      if (finishTile(*r, png, true, from, invert, -1, false, heal[0] ? heal : nullptr, st::tileStandIn(ask, !strcmp(from, "SD (CARTO)")))) {
        delete r;
      } else {  // a damaged copy was deleted: download it again
        r->sdTried = true;
        request(r);
      }
    } else {
      r->sdTried = true;
      request(r);  // -> the network task
    }
  }
}

void cartoKeySet(bool has, bool day) {
  hasCarto = has;
  cartoDay = day;
}

}  // namespace net
