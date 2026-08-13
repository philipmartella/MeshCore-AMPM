#include "FlockYouScanner.h"

#include <Arduino.h>
#include <MeshCore.h>
#include <SPIFFS.h>
#include <WiFi.h>
#include <cstring>
#include <esp_attr.h>
#include <esp_coexist.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>

namespace FlockYouScanner
{

#define CHANNEL_DWELL_MS 250
#define RSSI_MIN -95
#define ALERT_COOLDOWN_MS 5000
#define REDISCOVER_MS 30000
#define MAX_DETECTIONS 200
#define DEDUPE_SLOTS 8
#define ALERT_QUEUE_SIZE 32
#define AUTOSAVE_INTERVAL_MS 60000

// Session file layout: header {magic, version, count} then `count` packed
// FYDetection records back-to-back. Bump SESSION_FILE_VERSION when
// FYDetection's on-disk layout changes so a stale file is rejected instead
// of parsed as garbage. Path is fixed under SPIFFS root.
// static const (not #define) so the write calls below can take addresses.
static const char     SESSION_FILE_PATH[] = "/flockyou_session.dat";
static const uint32_t SESSION_FILE_MAGIC  = 0x4659534E;   // "FYSN"
// v2: MAC stored as 6 raw bytes (was char[18]); firstSeen dropped (was unused
// downstream); struct packed to eliminate padding written to disk.
static const uint8_t  SESSION_FILE_VERSION = 2;

// IE-signature fingerprint of the Flock camera Wi-Fi stack (LiteON module).
// Comma-separated fragment list: non-vendor IEs by decimal tag id, vendor IEs
// as "221:<hex payload prefix>". Drive-tested allowlist entry — an exact match
// of this on top of an OUI hit is what qualifies as a real detection.
static const char FLOCK_PROBE_IE_SIG_PRIMARY[] = "2,12,127,221:506f9a16030103,45,191,221:0050f208000000";
static const char FLOCK_LITEON_IE_SIG_PREFIX[] = "221:506f9a16030103";
#define IE_SSID 0
#define IE_VENDOR 221
#define PHANTOM_SKIP_CAP 16
#define TLV_RESYNC_MAX 64

// Flock cameras channel-hop across 2.4 GHz ch 1/6/11 at ~125 ms; a reversed
// 11→6→1 walk with a 250 ms dwell gives ~2x hit chance per hop cycle.
// (Field observation credited to nsm_barri in the upstream flock-you fork.)
static const uint8_t HOP_CHANNELS[] = {11, 6, 1};
static constexpr size_t HOP_COUNT = sizeof(HOP_CHANNELS) / sizeof(HOP_CHANNELS[0]);

// Target vendor OUIs — Flock Safety, Raven, and related surveillance hardware.
// Ported verbatim from colonelpanichacks/flock-you main.cpp. Extend by
// appending here; do NOT re-order — matchOui is linear-scan and hot MACs
// tend to cluster at the front for cache locality.
static const char *TARGET_OUIS[] = {
    "70:c9:4e", "3c:91:80", "d8:f3:bc", "80:30:49", "b8:35:32", "14:5a:fc", "74:4c:a1", "08:3a:88",
    "9c:2f:9d", "c0:35:32", "94:08:53", "e4:aa:ea", "f4:6a:dd", "f8:a2:d6", "24:b2:b9", "00:f4:8d",
    "d0:39:57", "e8:d0:fc", "e0:4f:43", "b8:1e:a4", "70:08:94", "58:8e:81", "ec:1b:bd", "3c:71:bf",
    "58:00:e3", "90:35:ea", "5c:93:a2", "64:6e:69", "48:27:ea", "a4:cf:12", "82:6b:f2"};
static constexpr size_t OUI_COUNT = sizeof(TARGET_OUIS) / sizeof(TARGET_OUIS[0]);

static uint8_t ouiBytes[OUI_COUNT][3];
static bool ouisCompiled = false;

typedef struct {
    uint8_t mac[6];
    int8_t rssi;
    uint8_t channel;
} AlertEntry;

static volatile AlertEntry alertQueue[ALERT_QUEUE_SIZE];
static volatile size_t alertHead = 0;
static volatile size_t alertTail = 0;
static portMUX_TYPE queueMux = portMUX_INITIALIZER_UNLOCKED;

// Packed to avoid alignment holes being written to disk verbatim (noise on
// flash, and layout could drift across compilers within the same file
// version). Xtensa handles unaligned int32 access via multi-load, no fault.
typedef struct __attribute__((packed)) {
    uint8_t mac[6];       // raw MAC bytes; formatted at drain time for the sink
    int8_t rssi;
    uint8_t channel;
    uint32_t lastSeen;    // millis; 0 = loaded from disk and not yet seen this session
    uint16_t count;
    bool hasGps;
    int32_t lat_e6;
    int32_t lon_e6;
} FYDetection;

static FYDetection detTable[MAX_DETECTIONS];
static int detTableCount = 0;
static bool sessionDirty = false;
static uint32_t lastSaveMs = 0;
static bool loadPersistedCalled = false;
static GpsSnapshotFn gpsProvider = nullptr;

// Write the session file, checking every write. On failure, remove the
// torn file and leave sessionDirty set so the next opportunity retries.
static bool writeSessionFile()
{
    File f = SPIFFS.open(SESSION_FILE_PATH, "w");
    if (!f) {
        MESH_DEBUG_PRINTLN("[flockyou] session save FAIL (open)");
        return false;
    }
    uint16_t count = (uint16_t)detTableCount;
    bool ok = (f.write((const uint8_t *)&SESSION_FILE_MAGIC, 4) == 4
            && f.write(&SESSION_FILE_VERSION, 1) == 1
            && f.write((const uint8_t *)&count, 2) == 2);
    for (int i = 0; ok && i < detTableCount; i++) {
        ok = (f.write((const uint8_t *)&detTable[i], sizeof(FYDetection))
              == sizeof(FYDetection));
    }
    f.close();
    if (!ok) {
        MESH_DEBUG_PRINTLN("[flockyou] session save FAIL (write) - removing torn file");
        SPIFFS.remove(SESSION_FILE_PATH);
        return false;
    }
    sessionDirty = false;
    return true;
}

// Serial-rate-limit dedupe: suppresses repeat emit within ALERT_COOLDOWN_MS
// for the same MAC. The detection table above still counts every hit.
static struct {
    uint8_t mac[6];   // raw bytes; matches AlertEntry / FYDetection
    uint32_t ts;
} dedupeTable[DEDUPE_SLOTS];
static size_t dedupeIdx = 0;

static bool active = false;
static bool driverInitialized = false;
static uint8_t chNow = HOP_CHANNELS[0];
static size_t chIdx = 0;
static uint32_t lastHop = 0;
static DetectionSink sink = nullptr;

typedef struct __attribute__((packed)) {
    uint16_t frame_ctrl;
    uint16_t duration;
    uint8_t addr1[6];
    uint8_t addr2[6];
    uint8_t addr3[6];
    uint16_t seq_ctrl;
} MacHdr;

static void compileOuis()
{
    if (ouisCompiled)
        return;
    for (size_t i = 0; i < OUI_COUNT; i++) {
        const char *o = TARGET_OUIS[i];
        ouiBytes[i][0] = (uint8_t)strtol(o, nullptr, 16);
        ouiBytes[i][1] = (uint8_t)strtol(o + 3, nullptr, 16);
        ouiBytes[i][2] = (uint8_t)strtol(o + 6, nullptr, 16);
    }
    ouisCompiled = true;
}

// Locally-administered (randomised) MACs have bit 1 of byte 0 set; fixed
// infrastructure devices never use them, so a randomised MAC can't be a Flock
// camera even if the low 3 bytes coincidentally match — skip immediately.
static bool IRAM_ATTR matchOui(const uint8_t *mac)
{
    if (mac[0] & 0x02)
        return false;
    for (size_t i = 0; i < OUI_COUNT; i++) {
        if (mac[0] == ouiBytes[i][0] && mac[1] == ouiBytes[i][1] && mac[2] == ouiBytes[i][2])
            return true;
    }
    return false;
}

static void IRAM_ATTR enqueue(const uint8_t *mac, int8_t rssi, uint8_t ch)
{
    portENTER_CRITICAL_ISR(&queueMux);
    size_t next = (alertHead + 1) % ALERT_QUEUE_SIZE;
    if (next == alertTail) { // ring full — drop rather than block ISR
        portEXIT_CRITICAL_ISR(&queueMux);
        return;
    }
    AlertEntry *e = (AlertEntry *)&alertQueue[alertHead];
    memcpy((void *)e->mac, mac, 6);
    e->rssi = rssi;
    e->channel = ch;
    alertHead = next;
    portEXIT_CRITICAL_ISR(&queueMux);
}

// Returns:
//   1 = wildcard SSID IE found (tag 0, length 0) — the shape Flock cameras use
//   0 = SSID IE found with non-zero length (directed probe — not a hit)
//  -1 = no SSID IE at all — caller may retry with an FCS-stripped length
static int IRAM_ATTR isWildcardProbeIE(const uint8_t *body, int len)
{
    if (!body || len < 2)
        return -1;
    while (len >= 2) {
        uint8_t id = body[0];
        uint8_t elen = body[1];
        if ((int)elen + 2 > len)
            break;
        if (id == 0)
            return (elen == 0) ? 1 : 0;
        body += elen + 2;
        len -= elen + 2;
    }
    return -1;
}

static void IRAM_ATTR hexNibbles(char *dst, const uint8_t *b, int n)
{
    static const char hd[] = "0123456789abcdef";
    for (int i = 0; i < n; i++) {
        dst[i * 2] = hd[b[i] >> 4];
        dst[i * 2 + 1] = hd[b[i] & 0x0f];
    }
}

// True when ies[pos] starts vendor IE 221 with OUI 50:6f:9a (LiteON / Flock
// stack). Used to spot real IE boundaries inside corrupted/overflow TLV runs.
static bool IRAM_ATTR liteonVendorAt(const uint8_t *ies, int len, int pos)
{
    return pos + 9 <= len && ies[pos] == IE_VENDOR && ies[pos + 1] == 7
        && ies[pos + 2] == 0x50 && ies[pos + 3] == 0x6f && ies[pos + 4] == 0x9a;
}

// Scan up to 32 bytes past a bogus TLV header for a real LiteON vendor IE.
// Signals phantom-overflow (driver length/FCS skew) vs. real end-of-frame.
static bool IRAM_ATTR phantomLiteonAhead(const uint8_t *ies, int len, int pos)
{
    int end = pos + 2 + 32;
    if (end > len - 1)
        end = len - 1;
    for (int j = pos + 2; j < end; j++) {
        if (liteonVendorAt(ies, len, j))
            return true;
    }
    return false;
}

// True when declared IE length extends past the buffer but the frame looks
// like a phantom tag-64/len-128 overflow with LiteON payload still ahead.
static bool IRAM_ATTR isPhantomOverflow(const uint8_t *ies, int len, uint8_t id, int elen, int i)
{
    if (i + 2 + elen <= len)
        return false;
    if (elen > 200)
        return true;
    return id == 64 && elen == 128 && phantomLiteonAhead(ies, len, i);
}

// Slide forward up to TLV_RESYNC_MAX bytes to find the next plausible IE
// header (id + len that fits) after a parse failure.
static int IRAM_ATTR tlvResync(const uint8_t *ies, int len, int start)
{
    int end = start + TLV_RESYNC_MAX;
    if (end > len - 1)
        end = len - 1;
    for (int j = start; j < end; j++) {
        int elen = (int)ies[j + 1];
        if (elen <= 200 && j + 2 + elen <= len)
            return j;
    }
    return -1;
}

static bool IRAM_ATTR sigAppend(char *out, size_t cap, size_t *pos, const char *part)
{
    size_t plen = strlen(part);
    if (*pos != 0) {
        if (*pos + 1 >= cap)
            return false;
        out[(*pos)++] = ',';
    }
    if (*pos + plen >= cap)
        return false;
    memcpy(out + *pos, part, plen);
    *pos += plen;
    out[*pos] = '\0';
    return true;
}

static bool IRAM_ATTR sigAppendTag(char *out, size_t cap, size_t *pos, uint8_t id)
{
    char buf[8];
    snprintf(buf, sizeof(buf), "%u", (unsigned)id);
    return sigAppend(out, cap, pos, buf);
}

static bool IRAM_ATTR sigAppendVendor(char *out, size_t cap, size_t *pos, const uint8_t *body, int elen)
{
    char buf[24];
    int take = elen < 8 ? elen : 8;
    buf[0] = '2';
    buf[1] = '2';
    buf[2] = '1';
    buf[3] = ':';
    hexNibbles(buf + 4, body, take);
    buf[4 + take * 2] = '\0';
    return sigAppend(out, cap, pos, buf);
}

// Walk 802.11 IE TLVs and build a comma-separated fingerprint: skip SSID (tag
// 0), encode vendor 221 payloads, otherwise record tag numbers. Handles
// phantom overflows + resync. *complete set when every byte was consumed.
static bool IRAM_ATTR buildSigFromIes(const uint8_t *ies, int len, char *out, size_t cap, bool *complete)
{
    if (!ies || len < 2 || !out || cap < 2)
        return false;
    size_t pos = 0;
    out[0] = '\0';
    int i = 0;
    uint8_t phantomSkips = 0;
    while (i + 2 <= len) {
        uint8_t id = ies[i];
        int elen = (int)ies[i + 1];
        if (i + 2 + elen > len) {
            if (phantomSkips < PHANTOM_SKIP_CAP && isPhantomOverflow(ies, len, id, elen, i)) {
                phantomSkips++;
                i += 2;
                continue;
            }
            int j = tlvResync(ies, len, i);
            if (j > i) {
                i = j;
                continue;
            }
            return false;
        }
        i += 2;
        if (id == IE_SSID) {
            if (elen == 0) {
                while (i + 2 <= len && ies[i] == 0 && ies[i + 1] == 0)
                    i += 2;
            } else {
                i += elen;
            }
            continue;
        }
        if (id == IE_VENDOR && elen >= 4) {
            if (!sigAppendVendor(out, cap, &pos, ies + i, elen))
                return false;
        } else {
            if (!sigAppendTag(out, cap, &pos, id))
                return false;
        }
        i += elen;
    }
    if (complete)
        *complete = (i == len);
    return pos > 0;
}

// Normalize signature to "2,12,127,<rest from LiteON anchor>" when the LiteON
// vendor prefix is present but leading tags were truncated by parse skew.
static void IRAM_ATTR canonicalizeSig(char *sig, size_t cap)
{
    if (!sig || cap < 8)
        return;
    if (strncmp(sig, "2,12,127,", 9) == 0 && strstr(sig, FLOCK_LITEON_IE_SIG_PREFIX) != nullptr)
        return;
    const char *anchor = strstr(sig, FLOCK_LITEON_IE_SIG_PREFIX);
    if (!anchor)
        return;
    char tmp[128];
    int n = snprintf(tmp, sizeof(tmp), "2,12,127,%s", anchor);
    if (n > 0 && (size_t)n < cap)
        memcpy(sig, tmp, (size_t)n + 1);
}

static bool IRAM_ATTR pickBetterSig(const char *a, bool aComplete, const char *b, bool bComplete,
                                    char *out, size_t cap)
{
    if (!a[0] && !b[0])
        return false;
    if (a[0] && !b[0]) {
        strncpy(out, a, cap - 1);
        out[cap - 1] = '\0';
        return true;
    }
    if (!a[0] && b[0]) {
        strncpy(out, b, cap - 1);
        out[cap - 1] = '\0';
        return true;
    }
    const char *pick = a;
    if (aComplete && !bComplete)
        pick = a;
    else if (!aComplete && bComplete)
        pick = b;
    else if (strlen(b) > strlen(a))
        pick = b;
    strncpy(out, pick, cap - 1);
    out[cap - 1] = '\0';
    return true;
}

// Build fingerprint from full body AND from body+2 (skip leading empty SSID IE
// pair), merge, canonicalize, write to out. Buffer sizes match upstream
// verbatim — 64B was too tight to guarantee capture of real-world pre-
// canonical sig lengths on hardware other than upstream's drive-tested rig.
static bool IRAM_ATTR buildSigFromProbeBody(const uint8_t *body, int bodyLen, char *out, size_t cap)
{
    if (!body || bodyLen < 2 || !out || cap < 16)
        return false;
    char sigA[128] = {0};
    char sigB[128] = {0};
    bool completeA = false, completeB = false;
    bool okA = buildSigFromIes(body, bodyLen, sigA, sizeof(sigA), &completeA);
    bool okB = false;
    if (bodyLen >= 2 && body[0] == 0 && body[1] == 0) {
        okB = buildSigFromIes(body + 2, bodyLen - 2, sigB, sizeof(sigB), &completeB);
    }
    char merged[128] = {0};
    if (!pickBetterSig(okA ? sigA : "", completeA, okB ? sigB : "", completeB, merged, sizeof(merged)))
        return false;
    canonicalizeSig(merged, sizeof(merged));
    strncpy(out, merged, cap - 1);
    out[cap - 1] = '\0';
    return out[0] != '\0';
}

static bool IRAM_ATTR sigMatchesFlockPrimary(const char *sig)
{
    return sig && strcmp(sig, FLOCK_PROBE_IE_SIG_PRIMARY) == 0;
}

// Full pipeline: two attempts (raw body length + FCS-stripped) to survive
// the driver's occasional 4-byte-trailer skew.
static bool IRAM_ATTR probeBodyMatchesFlockPrimary(const uint8_t *body, int bodyLen)
{
    char ieSig[128];
    if (buildSigFromProbeBody(body, bodyLen, ieSig, sizeof(ieSig))
        && sigMatchesFlockPrimary(ieSig))
        return true;
    if (bodyLen > 4
        && buildSigFromProbeBody(body, bodyLen - 4, ieSig, sizeof(ieSig))
        && sigMatchesFlockPrimary(ieSig))
        return true;
    return false;
}

static void IRAM_ATTR sniffCb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (!buf || !active)
        return;
    // Probe requests are management frames; the IE-sig gate is probe-req only.
    if (type != WIFI_PKT_MGMT)
        return;
    wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.sig_len < sizeof(MacHdr))
        return;
    MacHdr *hdr = (MacHdr *)pkt->payload;
    int8_t rssi = pkt->rx_ctrl.rssi;
    if (rssi < RSSI_MIN)
        return;
    if (!matchOui(hdr->addr2))
        return;

    uint8_t fc0 = hdr->frame_ctrl & 0xFF;
    uint8_t ftype = (fc0 >> 2) & 0x03;
    uint8_t subtype = (fc0 >> 4) & 0x0F;
    if (ftype != 0 || subtype != 4) // not a probe request
        return;

    int sigLen = (int)pkt->rx_ctrl.sig_len;
    int bodyLen = sigLen - (int)sizeof(MacHdr);
    if (bodyLen <= 0)
        return;
    const uint8_t *body = pkt->payload + sizeof(MacHdr);

    int r = isWildcardProbeIE(body, bodyLen);
    // FCS-trailer retry: only when the first parse found NO SSID IE at all
    // (-1). A found-but-nonzero-length SSID (0) is a directed probe — don't
    // retry, that would misclassify.
    if (r == -1 && bodyLen > 4)
        r = isWildcardProbeIE(body, bodyLen - 4);
    if (r != 1)
        return;

    if (!probeBodyMatchesFlockPrimary(body, bodyLen))
        return;

    uint8_t ch = (uint8_t)pkt->rx_ctrl.channel;
    enqueue(hdr->addr2, rssi, ch);
}

// isNewMac == true when the MAC is either brand new to this session/lifetime
// OR was loaded from a prior session and hasn't been seen yet this power-cycle
// (lastSeen==0) OR has been silent for more than REDISCOVER_MS. Callers use
// this to fire the ascending detection chirp only on genuinely new sightings.
//
// Note: lastSeen==0 is the "loaded but unseen" sentinel; we never write 0 for
// a real sighting (nowStamp() below coerces 0→1). So the sentinel is unambiguous
// even across millis() rollover.
static inline uint32_t nowStamp(uint32_t now) { return now == 0 ? 1 : now; }

static int updateDetectionTable(const uint8_t *mac_bytes, int8_t rssi, uint8_t ch,
                                uint32_t now, bool *isNewMac)
{
    for (int i = 0; i < detTableCount; i++) {
        if (memcmp(detTable[i].mac, mac_bytes, 6) == 0) {
            bool rediscover = (detTable[i].lastSeen == 0)
                              || ((now - detTable[i].lastSeen) > REDISCOVER_MS);
            if (detTable[i].count < 0xFFFF)
                detTable[i].count++;
            detTable[i].lastSeen = nowStamp(now);
            detTable[i].rssi = rssi;
            detTable[i].channel = ch;
            if (rediscover && gpsProvider) {
                int32_t lat = 0, lon = 0;
                if (gpsProvider(lat, lon)) {
                    detTable[i].hasGps = true;
                    detTable[i].lat_e6 = lat;
                    detTable[i].lon_e6 = lon;
                }
            }
            sessionDirty = true;
            if (isNewMac)
                *isNewMac = rediscover;
            return i;
        }
    }
    if (detTableCount >= MAX_DETECTIONS) {
        if (isNewMac)
            *isNewMac = false;
        return -1;
    }
    FYDetection &d = detTable[detTableCount];
    memcpy(d.mac, mac_bytes, 6);
    d.rssi = rssi;
    d.channel = ch;
    d.lastSeen = nowStamp(now);
    d.count = 1;
    d.hasGps = false;
    d.lat_e6 = 0;
    d.lon_e6 = 0;
    if (gpsProvider) {
        int32_t lat = 0, lon = 0;
        if (gpsProvider(lat, lon)) {
            d.hasGps = true;
            d.lat_e6 = lat;
            d.lon_e6 = lon;
        }
    }
    detTableCount++;
    sessionDirty = true;
    if (isNewMac)
        *isNewMac = true;
    return detTableCount - 1;
}

static bool suppressDup(const uint8_t *mac_bytes, uint32_t now)
{
    for (size_t i = 0; i < DEDUPE_SLOTS; i++) {
        if (memcmp(dedupeTable[i].mac, mac_bytes, 6) == 0
            // memcmp against zero-initialised slot may spuriously match a
            // real all-zero MAC; treat ts==0 slots as empty for safety.
            && dedupeTable[i].ts != 0) {
            if ((now - dedupeTable[i].ts) < ALERT_COOLDOWN_MS)
                return true;
            dedupeTable[i].ts = nowStamp(now);
            return false;
        }
    }
    memcpy(dedupeTable[dedupeIdx].mac, mac_bytes, 6);
    dedupeTable[dedupeIdx].ts = nowStamp(now);
    dedupeIdx = (dedupeIdx + 1) % DEDUPE_SLOTS;
    return false;
}

static void hopChannelIfDue(uint32_t now)
{
    if ((now - lastHop) < CHANNEL_DWELL_MS)
        return;
    chIdx = (chIdx + 1) % HOP_COUNT;
    chNow = HOP_CHANNELS[chIdx];
    esp_wifi_set_channel(chNow, WIFI_SECOND_CHAN_NONE);
    lastHop = now;
}

static void drainAlerts(uint32_t now)
{
    while (true) {
        AlertEntry e;
        portENTER_CRITICAL(&queueMux);
        if (alertTail == alertHead) {
            portEXIT_CRITICAL(&queueMux);
            break;
        }
        memcpy(&e, (const void *)&alertQueue[alertTail], sizeof(AlertEntry));
        alertTail = (alertTail + 1) % ALERT_QUEUE_SIZE;
        portEXIT_CRITICAL(&queueMux);

        bool isNew = false;
        int idx = updateDetectionTable(e.mac, e.rssi, e.channel, now, &isNew);

        if (suppressDup(e.mac, now))
            continue;

        if (sink) {
            Detection d;
            snprintf(d.mac, sizeof(d.mac), "%02x:%02x:%02x:%02x:%02x:%02x",
                     e.mac[0], e.mac[1], e.mac[2], e.mac[3], e.mac[4], e.mac[5]);
            d.rssi = e.rssi;
            d.channel = e.channel;
            d.count = (idx >= 0) ? detTable[idx].count : 1;
            d.isNewMac = isNew;
            d.hasGps = (idx >= 0) ? detTable[idx].hasGps : false;
            d.lat_e6 = (idx >= 0) ? detTable[idx].lat_e6 : 0;
            d.lon_e6 = (idx >= 0) ? detTable[idx].lon_e6 : 0;
            sink(d);
        }
    }
}

// Shadow of the last applied coex bias so getCoexBias() has something to
// return without touching the ESP-IDF coex API (which has no public getter).
static CoexBias currentBias = CoexBias::PREFER_BT;

static esp_coex_prefer_t coexBiasToPref(CoexBias b)
{
    return b == CoexBias::PREFER_BT ? ESP_COEX_PREFER_BT : ESP_COEX_PREFER_WIFI;
}

bool start(DetectionSink cb, CoexBias initial_bias)
{
    // Clean re-arm if called while already running: caller may pass a new
    // sink or want ephemeral session state cleared.
    if (active) stop();

    sink = cb;
    compileOuis();
    // Reset ephemeral per-session state so stale queue entries or cooldown
    // timestamps from the prior start don't leak. detTable is intentionally
    // preserved — it's the persisted history, cleared only via clearHistory().
    memset((void *)dedupeTable, 0, sizeof(dedupeTable));
    dedupeIdx = 0;
    portENTER_CRITICAL(&queueMux);
    alertHead = alertTail = 0;
    portEXIT_CRITICAL(&queueMux);

    if (!driverInitialized) {
        WiFi.mode(WIFI_MODE_NULL);
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        // Shrink RX pool: promiscuous mode drops most frames anyway and we
        // don't need deep queues. Defaults (10 static / 32 dynamic) starve
        // when Bluedroid is already holding a big chunk of BT/WiFi shared RAM.
        cfg.static_rx_buf_num  = 4;
        cfg.dynamic_rx_buf_num = 16;
        cfg.static_tx_buf_num  = 2;   // we never TX, but 0 is invalid (min 1)
        cfg.dynamic_tx_buf_num = 16;
        cfg.cache_tx_buf_num   = 0;
        cfg.ampdu_rx_enable    = 0;
        cfg.ampdu_tx_enable    = 0;
        cfg.amsdu_tx_enable    = 0;
        cfg.nvs_enable         = 0;
        cfg.rx_mgmt_buf_num    = 5;
        esp_err_t e_init = esp_wifi_init(&cfg);
        if (e_init != ESP_OK) {
            MESH_DEBUG_PRINTLN("[flockyou] esp_wifi_init FAIL 0x%x", (unsigned)e_init);
            return false;
        }
        esp_wifi_set_storage(WIFI_STORAGE_RAM);
        esp_wifi_set_mode(WIFI_MODE_NULL);
        esp_err_t e_start = esp_wifi_start();
        if (e_start != ESP_OK) {
            MESH_DEBUG_PRINTLN("[flockyou] esp_wifi_start FAIL 0x%x", (unsigned)e_start);
            esp_wifi_deinit();
            return false;
        }
        driverInitialized = true;
    }

    chIdx = 0;
    chNow = HOP_CHANNELS[0];
    esp_wifi_set_channel(chNow, WIFI_SECOND_CHAN_NONE);
    lastHop = millis();

    wifi_promiscuous_filter_t filt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT};
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(&sniffCb);
    esp_err_t e_prom = esp_wifi_set_promiscuous(true);
    if (e_prom != ESP_OK) {
        MESH_DEBUG_PRINTLN("[flockyou] set_promiscuous FAIL 0x%x", (unsigned)e_prom);
        return false;
    }

    esp_coex_preference_set(coexBiasToPref(initial_bias));
    currentBias = initial_bias;
    active = true;
    return true;
}

void setCoexBias(CoexBias bias)
{
    if (!active) return;   // scanner idle → coex is BALANCE (set by stop())
    esp_coex_preference_set(coexBiasToPref(bias));
    currentBias = bias;
}

CoexBias getCoexBias() { return currentBias; }

size_t copyDetections(size_t start_idx, size_t max_count, DetectionRecord* out) {
    // DetectionRecord is byte-for-byte identical to the internal FYDetection —
    // static_assert below flags any drift. Copy is a plain memcpy per record.
    static_assert(sizeof(DetectionRecord) == sizeof(FYDetection),
                  "DetectionRecord must mirror FYDetection on-disk layout");
    if (!out) return 0;
    if (start_idx >= (size_t)detTableCount) return 0;
    size_t avail = (size_t)detTableCount - start_idx;
    size_t n = (max_count < avail) ? max_count : avail;
    memcpy(out, &detTable[start_idx], n * sizeof(FYDetection));
    return n;
}

void stop()
{
    if (!active)
        return;
    // Force-flush any pending dirty state BEFORE we go idle. saveIfDirty()
    // from tick() early-returns when !active, so without this a stop-then-
    // reboot loses detections captured since the last autosave window.
    if (sessionDirty) {
        if (writeSessionFile()) {
            lastSaveMs = nowStamp(millis());
        }
    }
    esp_wifi_set_promiscuous(false);
    // Restore default coex balancing now that we're not hammering the radio.
    esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
    // Fully tear down the WiFi driver so its ~30 KB of RX/TX buffers,
    // stack, and internal state return to heap. Next start() pays the
    // full init cost again (documented as ~100-200 ms on ESP32-S3) but
    // reclaims memory for other subsystems while FY is off. Risk: on a
    // memory-fragmented later start(), the RX-buffer alloc could fail
    // (same class we tuned WIFI_INIT_CONFIG for) — caller sees the
    // start() false return and can retry.
    esp_wifi_stop();
    esp_wifi_deinit();
    driverInitialized = false;
    active = false;
    sink = nullptr;
}

void tick(uint32_t now)
{
    if (!active)
        return;
    hopChannelIfDue(now);
    drainAlerts(now);
    saveIfDirty(now);
}

void setGpsProvider(GpsSnapshotFn fn)
{
    gpsProvider = fn;
}

bool loadPersisted()
{
    // Contract: call once at boot. A second call would zero detTableCount
    // before the header check, so if the file went missing between calls
    // (or is corrupt on retry) we'd lose the in-memory table we already
    // populated. Guard makes that impossible.
    if (loadPersistedCalled) {
        MESH_DEBUG_PRINTLN("[flockyou] loadPersisted called twice - ignored");
        return false;
    }
    loadPersistedCalled = true;
    if (!SPIFFS.exists(SESSION_FILE_PATH))
        return false;
    File f = SPIFFS.open(SESSION_FILE_PATH, "r");
    if (!f)
        return false;
    uint32_t magic = 0;
    uint8_t version = 0;
    uint16_t count = 0;
    if (f.read((uint8_t *)&magic, 4) != 4
        || f.read(&version, 1) != 1
        || f.read((uint8_t *)&count, 2) != 2
        || magic != SESSION_FILE_MAGIC
        || version != SESSION_FILE_VERSION) {
        f.close();
        return false;
    }
    if (count > MAX_DETECTIONS)
        count = MAX_DETECTIONS;
    detTableCount = 0;
    for (uint16_t i = 0; i < count; i++) {
        FYDetection e;
        if (f.read((uint8_t *)&e, sizeof(FYDetection)) != (int)sizeof(FYDetection))
            break;
        // Zero the session-scoped timestamp so isNew fires on rediscovery
        // this power-cycle (matches upstream's "always alert on re-encounter"
        // semantics for the driving-around use case).
        e.lastSeen = 0;
        detTable[detTableCount++] = e;
    }
    f.close();
    sessionDirty = false;
    MESH_DEBUG_PRINTLN("[flockyou] loaded %d persisted detections", detTableCount);
    return true;
}

void saveIfDirty(uint32_t now)
{
    if (!sessionDirty)
        return;
    if (lastSaveMs != 0 && (now - lastSaveMs) < AUTOSAVE_INTERVAL_MS)
        return;
    if (writeSessionFile()) {
        // Coerce 0→1 so the "first save?" sentinel above stays unambiguous
        // even at the once-per-49.7-days rollover instant.
        lastSaveMs = nowStamp(now);
    }
    // On write failure: sessionDirty stays true, lastSaveMs unchanged →
    // next tick past the throttle window will retry.
}

void clearHistory()
{
    memset(detTable, 0, sizeof(detTable));
    detTableCount = 0;
    // Also wipe dedupe cooldown so a MAC seen just before the clear
    // re-fires cleanly as new on its next hit (matches user intent when
    // clearing mid-scan).
    memset((void *)dedupeTable, 0, sizeof(dedupeTable));
    dedupeIdx = 0;
    if (SPIFFS.exists(SESSION_FILE_PATH))
        SPIFFS.remove(SESSION_FILE_PATH);
    sessionDirty = false;
    lastSaveMs = 0;
}

bool isRunning()
{
    return active;
}

size_t detectionCount()
{
    return (size_t)detTableCount;
}

uint8_t currentChannel()
{
    // Return 0 when idle — "current channel" is meaningless while stopped;
    // the UI treats 0 as "not on a channel right now".
    return active ? chNow : 0;
}


size_t dedupeActiveCount(uint32_t now)
{
    size_t n = 0;
    for (size_t i = 0; i < DEDUPE_SLOTS; i++) {
        if (dedupeTable[i].ts != 0 && (now - dedupeTable[i].ts) < ALERT_COOLDOWN_MS)
            n++;
    }
    return n;
}

} // namespace FlockYouScanner
