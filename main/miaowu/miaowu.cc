#include "miaowu.h"

#include "application.h"
#include "assets/lang_config.h"

#include "audio/audio_codec.h"
#include "backlight.h"
#include "board.h"
#include "display/display.h"
#include "display/lvgl_display/lvgl_font.h"
#include "display/lvgl_display/lvgl_theme.h"

#include <cJSON.h>
#include <driver/usb_serial_jtag.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <freertos/semphr.h>
#include <esp_netif.h>
#include <esp_netif_sntp.h>
#include <esp_timer.h>
#include <esp_attr.h>
#include <esp_wifi.h>
#include <sys/time.h>
#include "ssid_manager.h"
#include "wifi_manager.h"
#include <algorithm>
#include <atomic>
#include <cstring>
#include <esp_wifi.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <esp_partition.h>
#include <esp_rom_crc.h>

#include "mcp_server.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>

// 屏幕抓帧开关，实现见 display/lcd_display.cc
void MiaowuScreenShotBegin(bool on);
uint32_t MiaowuScreenShotStat(uint32_t* bytes, int32_t* err);
void MiaowuScreenShotTick();

#define TAG "Miaowu"

// build.py 里通过 EMBED_FILES 把压缩后的网页塞进固件
extern const uint8_t index_html_gz_start[] asm("_binary_index_html_gz_start");
extern const uint8_t index_html_gz_end[] asm("_binary_index_html_gz_end");

// 定稿图标（肥爪掌心勾），claw_icon.c 里定义
extern "C" {
extern const lv_image_dsc_t claw_icon;
// 语音界面用的猫头帧，cat_face.c 里定义
extern const lv_image_dsc_t* const cat_frames[4];
extern const int cat_frame_count;
}

bool DedupePlanItems();

// 断线时由 mqtt_protocol.cc 调用；这里提前声明给调试口用
void MiaowuTrimUiForTls();
void MiaowuReleasePlanBufsForTls();

namespace {
// 计划缓冲只申请一次，之后不再 swap/reserve；常量放在顶部，
// 让 LoadPlanInto 也能在加载前拒绝超出常驻容量的正文。
static constexpr size_t kPlanCapTarget = 8192;
static constexpr size_t kPlanCapMin = 6144;

// 网页 PUT 改完日程后不立刻建屏：httpd 任务里刚分配过整份 body，
// 立刻重建界面会叠加内存峰值把设备顶挂，网页那边只看到「写入设备失败」
static volatile int g_plan_dirty_ui = 0;


static httpd_handle_t g_server = nullptr;
static TaskHandle_t g_net_task = nullptr;

// HTTP 活动打点与 WiFi 省电档位：0=PERFORMANCE，1=BALANCED，2=LOW_POWER。
// 只按“最近有没有请求”判断，不让常驻的 HTTP server 永久占住高性能档。
static int64_t g_last_http_us = 0;
static uint8_t g_http_power_stage = 3;
static TaskHandle_t g_power_task = nullptr;
static int g_port = 80;
static const char* kNvsNs = "miaowu";
static constexpr uint32_t kCfgMagic = 0x4D57C001;

// ---------- 时间 ----------
// 离线时没有 SNTP，靠 ESP32 的 RTC 继续走；软复位/看门狗复位不清 RTC 域。
// 整机断电后 RTC 域也会丢，所以再往 NVS 存一份“最后一次可信时间”，
// 冷启动且没网时用它恢复日期，保证能打开断电前那天的任务。
static constexpr uint32_t kRtcClockMagic = 0x4D57434B;  // 'MWCK'
RTC_NOINIT_ATTR static uint32_t g_rtc_clock_magic;
RTC_NOINIT_ATTR static int64_t g_rtc_clock_epoch;
static uint32_t g_nvs_clock_last = 0;

// 删除列表调试：掉电不清，重启后能从 /api/status 看到最后一次卡在哪个阶段。
static constexpr uint32_t kDbgMagic = 0x4D574453;  // 'MWDS'
RTC_NOINIT_ATTR static uint32_t g_dbg_magic;
RTC_NOINIT_ATTR static int g_dbg_stage;
RTC_NOINIT_ATTR static int g_dbg_free;
RTC_NOINIT_ATTR static int g_dbg_largest;

static void RestoreClockFromRtc() {
    if (g_rtc_clock_magic != kRtcClockMagic) {
        return;
    }
    if (g_rtc_clock_epoch < 1700000000LL || g_rtc_clock_epoch > 2200000000LL) {
        return;
    }
    time_t now = time(nullptr);
    if (now >= 1700000000LL) {
        return;  // 已经由 SNTP/系统设置过时间，不要用旧值覆盖
    }
    struct timeval tv = {};
    tv.tv_sec = (time_t)g_rtc_clock_epoch;
    tv.tv_usec = 0;
    settimeofday(&tv, nullptr);
    ESP_LOGW(TAG, "clock restored from RTC: %lld", (long long)g_rtc_clock_epoch);
}

static void SaveClockToRtc() {
    time_t now = time(nullptr);
    if (now < 1700000000LL) {
        return;
    }
    g_rtc_clock_epoch = (int64_t)now;
    g_rtc_clock_magic = kRtcClockMagic;
}

static void RestoreClockFromNvs() {
    if (time(nullptr) >= 1700000000LL) {
        return;  // RTC/SNTP 已经有可信时间
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint32_t epoch = 0;
    esp_err_t err = nvs_get_u32(h, "last_epoch", &epoch);
    nvs_close(h);
    if (err != ESP_OK || epoch < 1700000000u || epoch > 2200000000u) {
        return;
    }
    struct timeval tv = {};
    tv.tv_sec = (time_t)epoch;
    settimeofday(&tv, nullptr);
    g_nvs_clock_last = epoch;
    ESP_LOGW(TAG, "clock restored from NVS: %u", (unsigned)epoch);
}

// 5 分钟才落一次 NVS，避免每分钟写 flash；离线模式切换时会强制落一次。
static void SaveClockToNvs(bool force = false) {
    time_t now = time(nullptr);
    if (now < 1700000000LL) {
        return;
    }
    uint32_t epoch = (uint32_t)now;
    if (!force && g_nvs_clock_last != 0 && epoch - g_nvs_clock_last < 300) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    esp_err_t err = nvs_set_u32(h, "last_epoch", epoch);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK) {
        g_nvs_clock_last = epoch;
    } else {
        ESP_LOGW(TAG, "last_epoch save failed: %s", esp_err_to_name(err));
    }
}


// 小智固件本身不带 NTP，系统时间从启动起就是错的，屏上日期自然也不对。
// 这里自己起 SNTP，并统一按东八区显示。
char g_date_key[16] = {};

// 语音刚记下一件事时，把屏临时钉到那一天，让人马上看见结果；30 秒后自动回今天
static time_t g_pin_time = 0;
static time_t g_pin_until = 0;

// 刚确认完一条日程，语音那边还在收尾（Speaking/Listening），
// 不挡一下的话屏会被切回对话界面，人看不到自己刚建的东西
static time_t g_ui_hold_until = 0;

// newlib 的 TZ 在小智这套环境里不生效，localtime 拿到的还是 UTC，
// 所以这里不依赖 TZ：固定按东八区换算，内部一律用 UTC 时间戳。
void GetCst(struct tm* out) {
    time_t now = time(nullptr);
    if (g_pin_time != 0) {
        if (now <= g_pin_until) {
            now = g_pin_time;
        } else {
            g_pin_time = 0;
        }
    }
    now += 8 * 3600;
    gmtime_r(&now, out);
}

time_t DayStamp(int y, int m, int d);

// 真实东八区当前时间，不受「看某天」影响
void GetNowCst(struct tm* out) {
    time_t now = time(nullptr) + 8 * 3600;
    gmtime_r(&now, out);
}

void PinToDate(const char* date, int hold_sec = 30) {
    int y = 0, m = 0, d = 0;
    if (sscanf(date, "%d-%d-%d", &y, &m, &d) != 3) {
        return;
    }
    if (m < 1 || m > 12 || d < 1 || d > 31) {
        return;
    }
    g_pin_time = DayStamp(y, m, d);
    g_pin_until = time(nullptr) + hold_sec;
}

// 只看某天时顶栏只写日期，不写时间
void FormatDateOnly(char* out, size_t len) {
    struct tm d;
    GetCst(&d);
    static const char* kWeek[] = {"日", "一", "二", "三", "四", "五", "六"};
    int wd = (d.tm_wday >= 0 && d.tm_wday < 7) ? d.tm_wday : 0;
    snprintf(out, len, "%02d-%02d %s", d.tm_mon + 1, d.tm_mday, kWeek[wd]);
}


// ---------- 配置 ----------
struct Cfg {
    uint32_t magic;
    int brightness;  // 20/40/60/80/100
    int volume;      // 0/25/50/75/100
    int off_sec;     // 0 = 不熄屏
    int light;       // 0 = 深色 1 = 浅色
};
static Cfg g_cfg = {kCfgMagic, 100, 70, 20, 0};

void SaveCfg() {
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, "cfg", &g_cfg, sizeof(g_cfg));
    nvs_commit(h);
    nvs_close(h);
}

void LoadCfg() {
    bool has = false;
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) == ESP_OK) {
        Cfg tmp{};
        size_t len = sizeof(tmp);
        if (nvs_get_blob(h, "cfg", &tmp, &len) == ESP_OK && tmp.magic == kCfgMagic) {
            g_cfg = tmp;
            has = true;
        }
        nvs_close(h);
    }
    if (!has) {
        auto ac = Board::GetInstance().GetAudioCodec();
        if (ac) {
            g_cfg.volume = ac->output_volume();
        }
    }
}

// 上一次手动选过的标签，单独存一个 NVS key。
// 不塞进 Cfg blob：老机器的 cfg 只有 20 字节，加字段会让旧 blob 读不出来，
// 亮度/音量/熄屏/主题会一起被重置。单独 key 不需要迁移，读不到就是空。
static char g_last_tag[24] = {};

static void LoadLastTag() {
    g_last_tag[0] = '\0';
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(g_last_tag);
        if (nvs_get_str(h, "last_tag", g_last_tag, &len) != ESP_OK) {
            g_last_tag[0] = '\0';
        }
        nvs_close(h);
    }
    ESP_LOGI(TAG, "last_tag loaded: %s", g_last_tag[0] ? g_last_tag : "(none)");
}

// 只在用户手动选标签时写，标签没变就跳过，避免无意义的 NVS 擦写。
static void RememberLastTag(const char* id) {
    if (id == nullptr || *id == 0) {
        return;
    }
    if (strcmp(g_last_tag, id) == 0) {
        return;
    }
    snprintf(g_last_tag, sizeof(g_last_tag), "%s", id);
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    esp_err_t err = nvs_set_str(h, "last_tag", g_last_tag);
    if (err == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
    ESP_LOGW(TAG, "last_tag saved: %s (%s)", g_last_tag, esp_err_to_name(err));
}

// ---------- WiFi 总开关 ----------
// 单独存一个 u8 key，不塞进 Cfg blob：旧机器上的 cfg 只有 20 字节，
// 加字段会让 nvs_get_blob 因长度不匹配失败，亮度/音量/息屏/主题会被重置。
static bool g_wifi_en = true;
static bool g_wifi_en_loaded = false;
static bool g_offline_mode = false;
static bool g_offline_mode_loaded = false;
static bool g_sntp_started = false;

static void LoadWifiEnabled() {
    uint8_t v = 1;
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "wifi_en", &v);
        nvs_close(h);
    }
    // WiFi 页总开关已拆除；老机器 NVS 里可能还留着 wifi_en=0，
    // 继续沿用会让 WiFi 页永远不扫描。这里统一迁回开启，离线由离线模式接管。
    if (v == 0) {
        nvs_handle_t wh;
        if (nvs_open(kNvsNs, NVS_READWRITE, &wh) == ESP_OK) {
            nvs_set_u8(wh, "wifi_en", 1);
            nvs_commit(wh);
            nvs_close(wh);
        }
    }
    g_wifi_en = true;
    g_wifi_en_loaded = true;
    ESP_LOGI(TAG, "wifi_en loaded: %d (switch removed)", g_wifi_en ? 1 : 0);
}

static void LoadOfflineMode() {
    uint8_t v = 0;
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "offline_mode", &v);
        nvs_close(h);
    }
    g_offline_mode = (v != 0);
    g_offline_mode_loaded = true;
    ESP_LOGI(TAG, "offline_mode loaded: %d", g_offline_mode ? 1 : 0);
}

// 熄屏是在 ReminderTick 里按“多久没动”判的，只关背光，不做深睡
static uint32_t g_last_act = 0;
static bool g_dimmed = false;

void NoteActivity() {
    g_last_act = (uint32_t)(esp_timer_get_time() / 1000);
    if (g_dimmed) {
        g_dimmed = false;
        auto bl = Board::GetInstance().GetBacklight();
        if (bl) {
            bl->SetBrightness(static_cast<uint8_t>(g_cfg.brightness), true);
        }
    }
}

void ApplyCfg() {
    auto bl = Board::GetInstance().GetBacklight();
    if (bl) {
        bl->SetBrightness(static_cast<uint8_t>(g_cfg.brightness), true);
    }
    auto ac = Board::GetInstance().GetAudioCodec();
    if (ac) {
        ac->SetOutputVolume(g_cfg.volume);
    }
}

// ---------- 存储 ----------
// 读进调用方给的缓冲：容量够就在原块上覆盖，不再申请新的 8.3KB 连续内存。
// 网页刷新会连着打好几个 GET，每分钟还有一次定时刷新，
// 每次都 new 一块，堆一碎就 throw→abort，表现就是「后台一刷新设备就重启」
// 日程存在独立的 mwdata 分区里，不再走 NVS（NVS 只有 32KB，整份 blob 写不进去）
// A/B 双槽各 128KB：头 16 字节 = magic / seq / len / crc32(payload)
static const size_t kPlanSlotSize = 0x20000;   // 128KB
static const uint32_t kPlanMagic = 0x3150574DU; // 'MWP1'

struct PlanHdr {
    uint32_t magic;
    uint32_t seq;
    uint32_t len;
    uint32_t crc;
};

static const esp_partition_t* PlanPartition() {
    static const esp_partition_t* p = nullptr;
    if (p == nullptr) {
        p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, nullptr);
        if (p == nullptr) {
            ESP_LOGE(TAG, "mwdata partition missing (old partition table?)");
        } else {
            ESP_LOGI(TAG, "mwdata @0x%06lx size=%u", (unsigned long)p->address, (unsigned)p->size);
        }
    }
    return p;
}

static bool ReadPlanHdr(int slot, PlanHdr* h) {
    const esp_partition_t* p = PlanPartition();
    if (p == nullptr || h == nullptr) {
        return false;
    }
    if (esp_partition_read(p, (size_t)slot * kPlanSlotSize, h, sizeof(*h)) != ESP_OK) {
        return false;
    }
    if (h->magic != kPlanMagic || h->len == 0 || h->len > kPlanSlotSize - sizeof(PlanHdr)) {
        return false;
    }
    return true;
}

// 读进调用方给的缓冲：容量够就在原块上覆盖，不再申请新的 8.3KB 连续内存。
// 网页刷新会连着打好几个 GET，每分钟还有一次定时刷新，
// 每次都 new 一块，堆一碎就 throw→abort，表现就是「后台一刷新设备就重启」
static bool LoadPlanInto(std::string& out) {
    const esp_partition_t* p = PlanPartition();
    if (p == nullptr) {
        out.clear();
        return false;
    }
    // 两槽都试，取 seq 更大的那个；任一槽 CRC 不对就当它没写过
    int best_slot = -1;
    PlanHdr best{};
    for (int i = 0; i < 2; ++i) {
        PlanHdr h{};
        if (!ReadPlanHdr(i, &h)) {
            continue;
        }
        if (best_slot < 0 || h.seq > best.seq) {
            best = h;
            best_slot = i;
        }
    }
    if (best_slot < 0) {
        out.clear();
        ESP_LOGI(TAG, "plan load: empty partition");
        return false;
    }
    // 常驻缓冲上限 8KB：计划正文超出时宁可拒绝这次读取，也不临时抢一块更大的
    // 连续堆。否则 TLS/音频刚好占着大块时，reserve() 失败会直接 abort。
    if (best.len + 8 > kPlanCapTarget) {
        ESP_LOGE(TAG, "load: plan len=%u exceeds cap=%u, refuse", (unsigned)best.len,
                 (unsigned)kPlanCapTarget);
        return false;
    }
    // 一次就多留 8 字节：打勾时 true->false 会多一个字符，
    // 容量不够就得重新分配，堆紧的时候那一下直接 abort 重启
    if (out.capacity() < best.len + 8) {
        size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
        ESP_LOGW(TAG, "load: grow cap=%u need=%u largest=%u free=%d", (unsigned)out.capacity(),
                 (unsigned)(best.len + 8), (unsigned)largest, (int)esp_get_free_heap_size());
        // 只允许在真正有连续余量时扩一次；不满足就保留上一份，绝不硬 reserve。
        size_t need = best.len + 8;
        if (largest < need + 1024) {
            ESP_LOGE(TAG, "load: no contiguous block for %u (largest=%u), keep last copy",
                     (unsigned)need, (unsigned)largest);
            return false;
        }
        out.reserve(need);
    }
    out.resize(best.len + 8);
    if (esp_partition_read(p, (size_t)best_slot * kPlanSlotSize + sizeof(PlanHdr), out.data(),
                           best.len) != ESP_OK) {
        out.clear();
        return false;
    }
    out.resize(best.len);   // 缩短不释放容量，后面改布尔值仍在同一块内存里
    uint32_t crc = esp_rom_crc32_le(0, (const uint8_t*)out.data(), out.size());
    if (crc != best.crc) {
        ESP_LOGE(TAG, "plan load: crc mismatch slot=%d seq=%u (calc=%08lx want=%08lx)",
                 best_slot, (unsigned)best.seq, (unsigned long)crc, (unsigned long)best.crc);
        out.clear();
        return false;
    }
    ESP_LOGI(TAG, "plan load slot=%d seq=%u len=%u head=%.60s", best_slot, (unsigned)best.seq,
             (unsigned)out.size(), out.empty() ? "(empty)" : out.c_str());
    return true;
}

std::string LoadPlan() {
    std::string out;
    LoadPlanInto(out);
    return out;
}

// 直接拿内存块写 NVS：插入日程时整份 plan 已经是 5KB 级，
// 再构造一个 std::string 会多占一块同样大的连续内存，堆一碎就 throw→abort
void MarkServePlanStale();   // 落库后让给网页的那份缓存下次 GET 时重读

bool SavePlanRawBuf(const char* data, size_t len) {
    const esp_partition_t* p = PlanPartition();
    if (p == nullptr || data == nullptr || len == 0 || len > kPlanSlotSize - sizeof(PlanHdr)) {
        ESP_LOGE(TAG, "plan save: bad args (part=%p len=%u)", (const void*)p, (unsigned)len);
        return false;
    }
    // 当前哪一槽是「最新的」：新数据一律写另一槽，旧的留着兜底
    int cur_slot = -1;
    uint32_t cur_seq = 0;
    for (int i = 0; i < 2; ++i) {
        PlanHdr h{};
        if (!ReadPlanHdr(i, &h)) {
            continue;
        }
        if (cur_slot < 0 || h.seq > cur_seq) {
            cur_slot = i;
            cur_seq = h.seq;
        }
    }
    int target = (cur_slot == 0) ? 1 : 0;
    uint32_t seq = cur_seq + 1;

    size_t need = sizeof(PlanHdr) + len;
    size_t erase_len = (need + 0xFFF) & ~(size_t)0xFFF;
    size_t base = (size_t)target * kPlanSlotSize;
    esp_err_t err = esp_partition_erase_range(p, base, erase_len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "plan save: erase failed %s", esp_err_to_name(err));
        return false;
    }
    PlanHdr h{kPlanMagic, seq, (uint32_t)len,
              esp_rom_crc32_le(0, (const uint8_t*)data, len)};
    err = esp_partition_write(p, base, &h, sizeof(h));
    if (err == ESP_OK) {
        err = esp_partition_write(p, base + sizeof(h), data, len);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "plan save: write failed %s", esp_err_to_name(err));
        return false;
    }
    MarkServePlanStale();
    ESP_LOGI(TAG, "plan save slot=%d seq=%u len=%u erase=%u head=%.120s", target, (unsigned)seq,
             (unsigned)len, (unsigned)erase_len, data);
    return true;
}

bool SavePlanRaw(const std::string& body) {
    // PUT / 清空 / 插条目 都走同一条：A/B 写完再把给网页的缓存标脏
    return SavePlanRawBuf(body.data(), body.size());
}

// ---------- 删除队列（设备端离线删除） ----------
// 独立放在 mwdata 的最后两个 4KB 扇区，不拼进任务包：
// 任务包本身有 10KB 上限，再塞 32 条删除记录会把接收缓冲顶满；
// 单独放也不会因为一次 plan 保存就把队列整份重写。
// 队列清空必须在后台 ack 之后，且要等任务包已经保存成功。
// 32 条会把堆压到 minfree=44B，紧接着再操作一次就 abort。
// 16 条仍足够覆盖一轮离线删除，队列 JSON/UI 也不会把连续块吃光。
static constexpr int kDelMax = 16;
static constexpr size_t kDelSector = 4096;
static constexpr uint32_t kDelMagic = 0x3144574DU; // 'MWD1'

#pragma pack(push, 1)
struct DelHdr {
    uint32_t magic;
    uint32_t seq;
    uint16_t count;
    uint16_t crc;
    uint32_t reserved;
};
struct DelRec {
    char id[24];       // 裸 taskId，不带「日期|」前缀
    char date[11];     // YYYY-MM-DD
    uint8_t scope;     // 0=仅当天实例 1=整条例行/临时
    uint8_t used;
    uint16_t reserved;
    uint32_t ts;
    char title[40];    // 后台找不到同 id 时按标题兜底
    char time[8];
};
#pragma pack(pop)

static DelRec g_del[kDelMax];   // 也是 Load/Save 的读写缓冲，避免再占一份 2.9KB
static std::recursive_mutex g_del_mu;
using DelLock = std::lock_guard<std::recursive_mutex>;
static int g_del_n = 0;
static uint32_t g_del_seq = 0;
static bool g_del_loaded = false;
static char g_ack_keys[kDelMax][48];
static int g_ack_n = 0;

bool SliceArray(const std::string& text, const char* key, std::string& out);

static size_t DelSectorOffset(int slot, size_t part_size) {
    // 末尾两个扇区 A/B；plan 只写每槽前 10KB，永远不会碰到这里
    return part_size - (size_t)(2 - slot) * kDelSector;
}

static bool ReadDelHdr(int slot, DelHdr* h, size_t part_size) {
    const esp_partition_t* p = PlanPartition();
    if (p == nullptr || h == nullptr) return false;
    if (esp_partition_read(p, DelSectorOffset(slot, part_size), h, sizeof(*h)) != ESP_OK) {
        return false;
    }
    if (h->magic != kDelMagic || h->count > kDelMax) return false;
    // 头里的 crc 只覆盖记录区，空队列也把 crc 算一遍
    return true;
}

static bool LoadDelQueue() {
    DelLock lk(g_del_mu);
    if (g_del_loaded) return true;
    const esp_partition_t* p = PlanPartition();
    if (p == nullptr) return false;
    int best = -1;
    DelHdr bh{};
    for (int i = 0; i < 2; ++i) {
        DelHdr h{};
        if (!ReadDelHdr(i, &h, p->size)) continue;
        if (best < 0 || h.seq > bh.seq) {
            best = i;
            bh = h;
        }
    }
    g_del_n = 0;
    g_del_seq = 0;
    if (best >= 0) {
        DelRec* recs = g_del;
        const size_t off = DelSectorOffset(best, p->size) + sizeof(DelHdr);
        if (esp_partition_read(p, off, recs, sizeof(g_del)) != ESP_OK) {
            ESP_LOGW(TAG, "del queue read failed");
            g_del_loaded = true;
            return false;
        }
        uint16_t crc = (uint16_t)esp_rom_crc32_le(0, (const uint8_t*)recs, sizeof(g_del));
        if (crc != bh.crc) {
            ESP_LOGW(TAG, "del queue crc mismatch slot=%d seq=%u", best, (unsigned)bh.seq);
            g_del_loaded = true;
            return false;
        }
        for (int i = 0; i < (int)bh.count && i < kDelMax; ++i) {
            if (recs[i].used) g_del[g_del_n++] = recs[i];
        }
        g_del_seq = bh.seq;
        ESP_LOGI(TAG, "del queue loaded: n=%d seq=%u", g_del_n, (unsigned)g_del_seq);
    } else {
        ESP_LOGI(TAG, "del queue empty");
    }
    g_del_loaded = true;
    return true;
}

static bool SaveDelQueue() {
    DelLock lk(g_del_mu);
    const esp_partition_t* p = PlanPartition();
    if (p == nullptr || !g_del_loaded) return false;
    int cur_slot = -1;
    uint32_t cur_seq = 0;
    for (int i = 0; i < 2; ++i) {
        DelHdr h{};
        if (!ReadDelHdr(i, &h, p->size)) continue;
        if (cur_slot < 0 || h.seq > cur_seq) {
            cur_slot = i;
            cur_seq = h.seq;
        }
    }
    int target = (cur_slot == 0) ? 1 : 0;
    uint32_t seq = cur_seq + 1;
    DelRec* recs = g_del;
    for (int i = g_del_n; i < kDelMax; ++i) memset(&recs[i], 0, sizeof(DelRec));
    uint16_t crc = (uint16_t)esp_rom_crc32_le(0, (const uint8_t*)recs, sizeof(g_del));
    DelHdr h{kDelMagic, seq, (uint16_t)g_del_n, (uint16_t)crc, 0};
    const size_t off = DelSectorOffset(target, p->size);
    esp_err_t err = esp_partition_erase_range(p, off, kDelSector);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "del queue erase failed %s", esp_err_to_name(err));
        return false;
    }
    err = esp_partition_write(p, off, &h, sizeof(h));
    if (err == ESP_OK) err = esp_partition_write(p, off + sizeof(h), recs, sizeof(g_del));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "del queue write failed %s", esp_err_to_name(err));
        return false;
    }
    g_del_seq = seq;
    ESP_LOGI(TAG, "del queue saved: n=%d seq=%u", g_del_n, (unsigned)seq);
    return true;
}

static void DelBareId(const char* in, char* out, size_t out_len) {
    if (out == nullptr || out_len == 0) return;
    out[0] = '\0';
    if (in == nullptr || in[0] == '\0') return;
    const char* bar = strrchr(in, '|');
    const char* src = bar ? bar + 1 : in;
    snprintf(out, out_len, "%s", src);
}

// 入队；满了返回 false，由调用方提示先同步，绝不静默丢
static bool DelQueueAdd(const char* id, const char* date, uint8_t scope, const char* title, const char* time_s) {
    DelLock lk(g_del_mu);
    if (!LoadDelQueue()) return false;
    char bare[24];
    DelBareId(id, bare, sizeof(bare));
    if (bare[0] == '\0') return false;
    if (date == nullptr || strlen(date) != 10) return false;
    for (int i = 0; i < g_del_n; ++i) {
        if (g_del[i].used && strcmp(g_del[i].id, bare) == 0 &&
            strcmp(g_del[i].date, date) == 0 && g_del[i].scope == scope) {
            return true;   // 幂等：同一条重复删除不占新位置
        }
    }
    if (g_del_n >= kDelMax) {
        ESP_LOGW(TAG, "del queue full (%d)", g_del_n);
        return false;
    }
    DelRec& r = g_del[g_del_n];
    memset(&r, 0, sizeof(r));
    snprintf(r.id, sizeof(r.id), "%.23s", bare);
    snprintf(r.date, sizeof(r.date), "%.10s", date);
    r.scope = scope;
    r.used = 1;
    r.ts = (uint32_t)time(nullptr);
    snprintf(r.title, sizeof(r.title), "%.39s", title ? title : "");
    snprintf(r.time, sizeof(r.time), "%.7s", time_s ? time_s : "");
    ++g_del_n;
    if (!SaveDelQueue()) {
        --g_del_n;
        return false;
    }
    ESP_LOGI(TAG, "del queue add: %s %s scope=%u n=%d", r.id, r.date, (unsigned)r.scope, g_del_n);
    return true;
}

static void DelQueueRemoveKeys(const char* keys, int n) {
    DelLock lk(g_del_mu);
    if (!LoadDelQueue() || n <= 0) return;
    bool changed = false;
    for (int k = 0; k < n; ++k) {
        if (keys[k * 48] == '\0') continue;
        char id[24] = {};
        char date[11] = {};
        char scope[8] = {};
        if (sscanf(keys + k * 48, "%23[^|]|%10[^|]|%7s", id, date, scope) != 3) continue;
        int want = (strcmp(scope, "series") == 0) ? 1 : 0;
        for (int i = 0; i < g_del_n; ++i) {
            if (!g_del[i].used) continue;
            if (strcmp(g_del[i].id, id) == 0 && strcmp(g_del[i].date, date) == 0 &&
                (int)g_del[i].scope == want) {
                g_del[i].used = 0;
                changed = true;
            }
        }
    }
    if (changed) {
        int w = 0;
        for (int i = 0; i < g_del_n; ++i) {
            if (g_del[i].used) g_del[w++] = g_del[i];
        }
        g_del_n = w;
        SaveDelQueue();
        ESP_LOGI(TAG, "del queue ack: removed, n=%d", g_del_n);
    }
}

static void DelQueueJson(std::string& out) {
    DelLock lk(g_del_mu);
    out.reserve(2 + g_del_n * 64);
    out = "[";
    bool first = true;
    for (int i = 0; i < g_del_n; ++i) {
        if (!g_del[i].used) continue;
        if (!first) out += ",";
        first = false;
        out += "{\"id\":\"";
        out += g_del[i].id;
        out += "\",\"date\":\"";
        out += g_del[i].date;
        out += "\",\"scope\":\"";
        out += (g_del[i].scope ? "series" : "day");
        out += "\",\"title\":\"";
        for (const char* q = g_del[i].title; q && *q; ++q) {
            if (*q == '"' || *q == '\\') out += '\\';
            out += *q;
        }
        out += "\",\"time\":\"";
        out += g_del[i].time;
        out += "\"}";
    }
    out += "]";
}

static void ExtractAckKeys(const std::string& body, char (*keys)[48], int& n, int max) {
    n = 0;
    std::string arr;
    if (!SliceArray(body, "ack", arr)) return;
    cJSON* a = cJSON_Parse(arr.c_str());
    if (a == nullptr || !cJSON_IsArray(a)) {
        if (a) cJSON_Delete(a);
        return;
    }
    int cnt = cJSON_GetArraySize(a);
    for (int i = 0; i < cnt && n < max; ++i) {
        cJSON* it = cJSON_GetArrayItem(a, i);
        if (!it || !cJSON_IsString(it) || !it->valuestring) continue;
        snprintf(keys[n], 48, "%s", it->valuestring);
        ++n;
    }
    cJSON_Delete(a);
}

// 设备端过滤自己的待删项：后台正常情况下已经按 skipDates/tomb 去掉了，
// 这里只兜底处理「后台漏了、把设备刚删的条目又推回来」的情况。
// 只做对象级文本删除，不 cJSON 重建整份 days，避免同步时再叠一次内存峰值。
static int FilterPendingInBody(std::string& body) {
    DelLock lk(g_del_mu);
    if (!LoadDelQueue() || g_del_n == 0) return 0;
    int removed = 0;
    for (int r = 0; r < g_del_n; ++r) {
        if (!g_del[r].used) continue;
        char needles[2][80];
        snprintf(needles[0], sizeof(needles[0]), "\"id\":\"%.10s|%.23s\"", g_del[r].date, g_del[r].id);
        snprintf(needles[1], sizeof(needles[1]), "\"id\":\"%.23s\"", g_del[r].id);
        for (int ni = 0; ni < 2; ++ni) {
            size_t pos = 0;
            while ((pos = body.find(needles[ni], pos)) != std::string::npos) {
                size_t s = body.rfind('{', pos);
                if (s == std::string::npos) break;
                int depth = 0;
                size_t e = s;
                bool in_str = false;
                bool esc = false;
                for (size_t i = s; i < body.size(); ++i) {
                    char c = body[i];
                    if (in_str) {
                        if (esc) esc = false;
                        else if (c == '\\') esc = true;
                        else if (c == '"') in_str = false;
                        continue;
                    }
                    if (c == '"') { in_str = true; continue; }
                    if (c == '{') ++depth;
                    else if (c == '}') {
                        --depth;
                        if (depth == 0) { e = i; break; }
                    }
                }
                if (depth != 0) break;
                size_t rs = s, re = e + 1;
                if (re < body.size() && body[re] == ',') ++re;
                else if (rs > 0 && body[rs - 1] == ',') --rs;
                body.erase(rs, re - rs);
                ++removed;
                pos = rs;
            }
        }
    }
    if (removed) ESP_LOGI(TAG, "plan put filtered pending deletes: %d", removed);
    return removed;
}


// ---------- 备注独立存储 ----------
// 备注不进 plan：plan 被 7,168B 常驻缓冲卡着，一条备注几十字节就能把整包顶满。
// 这里单独开 32KB 分区（mwnote），A/B 各 16KB，裸块 + CRC32，流式收发不占常驻 RAM。
static const size_t kNotesSlotSize = 0x4000;    // 16KB
static const uint32_t kNotesMagic = 0x314E574DU; // 'MWN1'

static const esp_partition_t* NotesPartition() {
    static const esp_partition_t* p = nullptr;
    if (p == nullptr) {
        p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x41, nullptr);
        if (p == nullptr) {
            ESP_LOGE(TAG, "mwnote partition missing (old partition table?)");
        } else {
            ESP_LOGI(TAG, "mwnote @0x%06lx size=%u", (unsigned long)p->address, (unsigned)p->size);
        }
    }
    return p;
}

static bool ReadNotesHdr(int slot, PlanHdr* h) {
    const esp_partition_t* p = NotesPartition();
    if (p == nullptr || h == nullptr) {
        return false;
    }
    if (esp_partition_read(p, (size_t)slot * kNotesSlotSize, h, sizeof(*h)) != ESP_OK) {
        return false;
    }
    if (h->magic != kNotesMagic || h->len > kNotesSlotSize - sizeof(PlanHdr)) {
        return false;
    }
    return true;
}

esp_err_t HandleNotesGet(httpd_req_t* req) {
    const esp_partition_t* p = NotesPartition();
    if (p == nullptr) {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        return httpd_resp_send(req, "{}", 2);
    }
    int best_slot = -1;
    PlanHdr best{};
    for (int i = 0; i < 2; ++i) {
        PlanHdr h{};
        if (!ReadNotesHdr(i, &h)) {
            continue;
        }
        if (best_slot < 0 || h.seq > best.seq) {
            best = h;
            best_slot = i;
        }
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (best_slot < 0 || best.len == 0) {
        return httpd_resp_send(req, "{}", 2);
    }
    // 512B 栈缓冲分块往外发：整份 8KB 读进内存没必要，还会跟 LVGL 抢堆
    char buf[512];
    size_t off = 0;
    while (off < best.len) {
        size_t n = best.len - off;
        if (n > sizeof(buf)) {
            n = sizeof(buf);
        }
        if (esp_partition_read(p, (size_t)best_slot * kNotesSlotSize + sizeof(PlanHdr) + off, buf,
                               n) != ESP_OK) {
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read");
        }
        if (httpd_resp_send_chunk(req, buf, (ssize_t)n) != ESP_OK) {
            return ESP_FAIL;
        }
        off += n;
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t HandleNotesPut(httpd_req_t* req) {
    const esp_partition_t* p = NotesPartition();
    if (p == nullptr) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no partition");
    }
    // 16KB 槽减 16B 头是 16,368 的硬顶；这里按 16,000 卡，留 32B 余量给 4KB 对齐擦除
    if (req->content_len == 0 || req->content_len > 16000) {
        ESP_LOGW(TAG, "notes put rejected: len=%u (cap 16000)", (unsigned)req->content_len);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too large");
    }
    int cur_slot = -1;
    uint32_t cur_seq = 0;
    for (int i = 0; i < 2; ++i) {
        PlanHdr h{};
        if (!ReadNotesHdr(i, &h)) {
            continue;
        }
        if (cur_slot < 0 || h.seq > cur_seq) {
            cur_slot = i;
            cur_seq = h.seq;
        }
    }
    int target = (cur_slot == 0) ? 1 : 0;
    size_t base = (size_t)target * kNotesSlotSize;
    size_t need = sizeof(PlanHdr) + req->content_len;
    size_t erase_len = (need + 0xFFF) & ~(size_t)0xFFF;
    if (esp_partition_erase_range(p, base, erase_len) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "erase");
    }
    // 先写正文、最后写头：掉电时头还是旧的（magic 对不上就被当没写过），不会读到半截
    char buf[512];
    size_t off = 0;
    uint32_t crc = 0;
    while (off < req->content_len) {
        int n = httpd_req_recv(req, buf, sizeof(buf));
        if (n == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (n <= 0) {
            ESP_LOGE(TAG, "notes recv failed n=%d off=%u", n, (unsigned)off);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv");
        }
        crc = esp_rom_crc32_le(crc, (const uint8_t*)buf, (size_t)n);
        if (esp_partition_write(p, base + sizeof(PlanHdr) + off, buf, (size_t)n) != ESP_OK) {
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write");
        }
        off += (size_t)n;
    }
    PlanHdr h{kNotesMagic, cur_seq + 1, (uint32_t)off, crc};
    if (esp_partition_write(p, base, &h, sizeof(h)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "hdr");
    }
    ESP_LOGI(TAG, "notes save slot=%d seq=%u len=%u", target, (unsigned)(cur_seq + 1), (unsigned)off);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", 8);
}

// 按 id 取一条备注：在 mwnote 里流式扫，256B 窗口、不整份读进内存。
// 备注最大 16KB，常驻缓冲是放不下的；这里只在「选中某条任务」时查一次。
static bool NoteLookup(const char* id, char* out, size_t out_sz) {
    if (out == nullptr || out_sz < 2) {
        return false;
    }
    out[0] = 0;
    const esp_partition_t* p = NotesPartition();
    if (p == nullptr || id == nullptr || *id == 0) {
        return false;
    }
    int best_slot = -1;
    PlanHdr best{};
    for (int i = 0; i < 2; ++i) {
        PlanHdr h{};
        if (!ReadNotesHdr(i, &h)) {
            continue;
        }
        if (best_slot < 0 || h.seq > best.seq) {
            best = h;
            best_slot = i;
        }
    }
    if (best_slot < 0 || best.len == 0) {
        return false;
    }
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\":\"", id);
    size_t plen = strlen(pat);
    if (plen >= sizeof(pat) - 1) {
        return false;
    }
    const size_t base = (size_t)best_slot * kNotesSlotSize + sizeof(PlanHdr);
    const size_t win = 256, step = 200;   // 窗口重叠 56B，模式跨块也能命中
    char buf[264];
    size_t found_at = 0;
    bool hit = false;
    for (size_t off = 0; off < best.len && !hit; off += step) {
        size_t n = best.len - off;
        if (n > win) {
            n = win;
        }
        if (esp_partition_read(p, base + off, buf, n) != ESP_OK) {
            return false;
        }
        for (size_t i = 0; i + plen <= n; ++i) {
            if (memcmp(buf + i, pat, plen) == 0) {
                found_at = off + i + plen;
                hit = true;
                break;
            }
        }
        if (n < win) {
            break;
        }
    }
    if (!hit) {
        return false;
    }
    // 逐字节读到右引号；转义只处理最常见几种，长备注按 out_sz 截断
    size_t o = 0;
    bool esc = false;
    for (size_t pos = found_at; pos < best.len && o + 1 < out_sz; ++pos) {
        char c = 0;
        if (esp_partition_read(p, base + pos, &c, 1) != ESP_OK) {
            break;
        }
        if (esc) {
            if (c == 'n' || c == 'r' || c == 't') {
                c = ' ';
            } else if (c == 'u') {
                pos += 4;     // \uXXXX 很少见，跳过
                if (pos >= best.len) break;
                c = 0;
            }
            esc = false;
            if (c) {
                out[o++] = c;
            }
            continue;
        }
        if (c == '\\') {
            esc = true;
            continue;
        }
        if (c == '"') {
            break;
        }
        out[o++] = c;
    }
    out[o] = 0;
    return o > 0;
}

// 清空包专用：开机抹一次设备上的日程，抹过就在 NVS 里留标记，之后不再抹。
// 标记按位记（bit1 = 本版清空包跑过），换了版本号这里跟着变就不会每次开机都清
// 日程搬到 mwdata 分区后，NVS 里那份旧 plan 就不再是数据源了。
// 这里开机清一次，清完置标记，之后不再动 NVS（只留配网信息）。
// 老固件升上来时 NVS 里那份可能有好几 KB，正好把这块空间还回去。
static void PurgeLegacyNvsPlan() {
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    size_t len = 0;
    esp_err_t err = nvs_get_blob(h, "plan", nullptr, &len);
    if (err == ESP_OK) {
        // 老固件升上来时这里有整份 plan（几 KB），删掉把空间还给 NVS
        esp_err_t derr = nvs_erase_key(h, "plan");
        nvs_commit(h);
        ESP_LOGW(TAG, "purge nvs plan: %u bytes removed err=%s, mwdata is the only store now",
                 (unsigned)len, esp_err_to_name(derr));
    } else if (err == ESP_ERR_NVS_NOT_FOUND) {
        // 正常状态：NVS 里只有配网信息，日程只在 mwdata
        ESP_LOGI(TAG, "purge nvs plan: absent (mwdata only)");
    } else {
        ESP_LOGW(TAG, "purge nvs plan: query failed %s", esp_err_to_name(err));
    }
    nvs_close(h);
}

#ifdef MIAOWU_WIPE_ON_BOOT
bool WipeTasksOnce() {
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    uint8_t done = 0;
    uint8_t seen = 0;
    nvs_get_u8(h, "wiped", &done);
    nvs_get_u8(h, "wipe_seen2", &seen);
    nvs_close(h);
    // 0x10 = V1.4 清空包的一次性标记。
    // 旧版本用过 0x08 / 0x04；NVS 不随刷机清，必须用新位，否则刷过旧清空包的设备不会再清。
    if (done & 0x10) {
        return false;
    }
    // 连后台下发过的备注一起清：只抹 days 的话，备注还留在 mwnote 里，
    // 用户看到的还是"清完没干净"
    const esp_partition_t* np = NotesPartition();
    if (np != nullptr) {
        esp_err_t nerr = esp_partition_erase_range(np, 0, np->size);
        if (nerr != ESP_OK) {
            ESP_LOGW(TAG, "wipe notes failed: %s", esp_err_to_name(nerr));
        }
    }
    // 删除 outbox 也在 mwdata 末尾，若只清 days，后台下一次还会看到
    // pendingDel 里的旧任务，清空就不彻底。两槽一起擦。
    {
        DelLock lk(g_del_mu);
        const esp_partition_t* dp = PlanPartition();
        if (dp != nullptr) {
            for (int slot = 0; slot < 2; ++slot) {
                esp_err_t derr = esp_partition_erase_range(
                    dp, DelSectorOffset(slot, dp->size), kDelSector);
                if (derr != ESP_OK) {
                    ESP_LOGW(TAG, "wipe del queue slot %d failed: %s", slot,
                             esp_err_to_name(derr));
                }
            }
            g_del_n = 0;
            g_del_seq = 0;
            g_del_loaded = true;
            memset(g_del, 0, sizeof(g_del));
        }
    }
    if (!SavePlanRaw("{\"days\":{},\"tags\":["
                     "{\"id\":\"work\",\"name\":\"工作\",\"color\":\"#7C5CE0\"},"
                     "{\"id\":\"life\",\"name\":\"生活\",\"color\":\"#12A594\"}]}")) {
        return false;
    }
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "wiped", (uint8_t)(done | 0x10));
        // 让新一次清空能重新通知后台，不被上一轮 wipe_seen2 吃掉
        (void)seen;
        nvs_set_u8(h, "wipe_seen2", 0);
        nvs_commit(h);
        nvs_close(h);
    }
    return true;
}

#endif
#ifdef MIAOWU_WIPE_ON_BOOT
// 清空包专用：刚抹过就通知后台一次，**读走即作废**。
// 早先是等后台推成功再收回，一旦那次推送失败就永久死循环（后台一直清、一直不渲染），
// 所以这里不依赖后台回写
bool NeedWipeNotice() {
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    uint8_t wiped = 0;
    uint8_t seen = 0;
    nvs_get_u8(h, "wiped", &wiped);
    nvs_get_u8(h, "wipe_seen2", &seen);
    if (!(wiped & 0x10) || seen) {
        nvs_close(h);
        return false;
    }
    nvs_set_u8(h, "wipe_seen2", 1);
    nvs_commit(h);
    nvs_close(h);
    return true;
}
#endif

// ---------- 网络 ----------
static volatile int g_ip_dirty = 0;
void GetStaIp(char* out, size_t out_len) {
    snprintf(out, out_len, "0.0.0.0");
    esp_netif_t* nif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!nif) {
        return;
    }
    esp_netif_ip_info_t info;
    if (esp_netif_get_ip_info(nif, &info) == ESP_OK && info.ip.addr != 0) {
        snprintf(out, out_len, IPSTR, IP2STR(&info.ip));
    }
}

static char g_ip[24] = "--";

// ---------- HTTP ----------
// 根页是 67KB gzip 的单块资源，多个连接同时整段发送会把 TLS 需要的连续块挤掉。
// 限制同时发送的连接数，并分块发送，避免 8 并发把 MQTT/TLS 打到 alloc failed。
static std::atomic<int> g_root_inflight{0};
static constexpr int kRootInflightLimit = 2;
static constexpr size_t kRootChunkBytes = 16384;

esp_err_t HandleRoot(httpd_req_t* req) {
    if (g_root_inflight.fetch_add(1) + 1 > kRootInflightLimit) {
        g_root_inflight.fetch_sub(1);
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_set_hdr(req, "Retry-After", "1");
        return httpd_resp_sendstr(req, "busy");
    }
    struct InflightGuard {
        ~InflightGuard() { g_root_inflight.fetch_sub(1); }
    } guard;

    size_t len = static_cast<size_t>(index_html_gz_end - index_html_gz_start);
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, max-age=0");
    // 根页是 67KB 的单资源，请求完就关连接，避免 keep-alive 把 3 个 socket
    // 长期占住，后面的请求只能在 backlog 里等到超时。
    httpd_resp_set_hdr(req, "Connection", "close");

    const char* data = reinterpret_cast<const char*>(index_html_gz_start);
    for (size_t off = 0; off < len; off += kRootChunkBytes) {
        size_t n = len - off;
        if (n > kRootChunkBytes) {
            n = kRootChunkBytes;
        }
        esp_err_t err = httpd_resp_send_chunk(req, data + off, n);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "root chunk send failed at %u/%u: %s",
                     (unsigned)off, (unsigned)len, esp_err_to_name(err));
            return err;
        }
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}


esp_err_t HandleShot(httpd_req_t* req);
esp_err_t HandleDevConfirm(httpd_req_t* req);
esp_err_t HandleDevPage(httpd_req_t* req);
esp_err_t HandleDevInsert(httpd_req_t* req);
void MiaowuDebugState(char* out, size_t n);
void MiaowuDebugStage(char* out, size_t n);
void MiaowuDebugPending(char* out, size_t n);
static constexpr int kMaxTags = 6;
static bool CountTagObjects(const char* arr, int* out_n);
static std::string FixClockText(const std::string& raw);
static std::string NormalizeTaskTitle(const std::string& raw);
static bool IsDateKey(const std::string& s);
std::string AddScheduleFromVoice(const PropertyList& props);
static void SaveTagsCache(const char* arr);

esp_err_t HandleStatus(httpd_req_t* req) {
    char ip[24];
    GetStaIp(ip, sizeof(ip));

    int level = 0;
    bool charging = false;
    bool discharging = false;
    bool battery_ok = Board::GetInstance().GetBatteryLevel(level, charging, discharging);

    // 这里要报真实时间，不能被「看某天」的临时日期带偏
    // time() 是标准 UTC，这里补成东八区
    time_t raw_now = time(nullptr) + 8 * 3600;
    ESP_LOGI(TAG, "clock raw=%ld", (long)time(nullptr));
    struct tm t;
    gmtime_r(&raw_now, &t);
    char now_str[32];
    strftime(now_str, sizeof(now_str), "%Y-%m-%d %H:%M:%S", &t);

    char dbg[160];
    MiaowuDebugState(dbg, sizeof(dbg));
    char stage[72];
    MiaowuDebugStage(stage, sizeof(stage));
    char pend[128];
    MiaowuDebugPending(pend, sizeof(pend));

    // 实际 WiFi 省电档位：0=NONE / 1=MIN_MODEM / 2=MAX_MODEM，-1=未初始化
    wifi_ps_type_t ps = WIFI_PS_NONE;
    int ps_code = -1;
    const char* ps_name = "unknown";
    if (esp_wifi_get_ps(&ps) == ESP_OK) {
        ps_code = static_cast<int>(ps);
        switch (ps) {
            case WIFI_PS_NONE:
                ps_name = "none";
                break;
            case WIFI_PS_MIN_MODEM:
                ps_name = "min";
                break;
            case WIFI_PS_MAX_MODEM:
                ps_name = "max";
                break;
            default:
                ps_name = "other";
                break;
        }
    }

    char buf[720];
    snprintf(buf, sizeof(buf),
             "{\"fw\":\"miaowu-passport\",\"ver\":\"" MIAOWU_VERSION "\",\"bat\":%d,\"chg\":%d,"
             "\"ip\":\"%s\",\"time\":\"%s\",\"free\":%d,\"largest\":%d,\"minfree\":%d,"
             "\"ps\":%d,\"psn\":\"%s\","
             "%s,%s,%s}",
             battery_ok ? level : 0, charging ? 1 : 0, ip, now_str,
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             (int)esp_get_minimum_free_heap_size(), ps_code, ps_name, dbg, stage, pend);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

// ---------- 网页后台 WiFi 扫描 / 凭据保存 ----------
// 浏览器的 navigator 拿不到附近 SSID，所以由设备扫描后把结果回传给网页。
// 保存沿用 SsidManager 的多 SSID 表（NVS 命名空间 wifi），重启后 WifiStation 会自动重连。
static constexpr int kWebWifiMax = 16;
struct WebWifiAp {
    char ssid[33];
    int8_t rssi;
    uint8_t auth;
    uint8_t channel;
    uint8_t bssid[6];
};
static WebWifiAp g_web_wifi[kWebWifiMax] = {};
static int g_web_wifi_count = 0;
static bool g_web_wifi_scanning = false;
static std::mutex g_web_wifi_mu;
static SemaphoreHandle_t g_web_wifi_sem = nullptr;

static void AppendJsonString(std::string& out, const char* s) {
    out.push_back('"');
    if (s != nullptr) {
        for (const unsigned char* p = reinterpret_cast<const unsigned char*>(s); *p != 0; p++) {
            switch (*p) {
                case '"': out += "\\\""; break;
                case '\\': out += "\\\\"; break;
                case '\b': out += "\\b"; break;
                case '\f': out += "\\f"; break;
                case '\n': out += "\\n"; break;
                case '\r': out += "\\r"; break;
                case '\t': out += "\\t"; break;
                default:
                    if (*p < 0x20) {
                        char esc[7];
                        snprintf(esc, sizeof(esc), "\\u%04x", *p);
                        out += esc;
                    } else {
                        out.push_back(static_cast<char>(*p));
                    }
                    break;
            }
        }
    }
    out.push_back('"');
}

static void WebWifiScanDone(int n, const wifi_ap_record_t* recs) {
    std::lock_guard<std::mutex> lock(g_web_wifi_mu);
    int count = 0;
    for (int i = 0; i < n && recs != nullptr && count < kWebWifiMax; i++) {
        if (recs[i].ssid[0] == 0) {
            continue;
        }
        snprintf(g_web_wifi[count].ssid, sizeof(g_web_wifi[count].ssid), "%s",
                 reinterpret_cast<const char*>(recs[i].ssid));
        g_web_wifi[count].rssi = recs[i].rssi;
        g_web_wifi[count].auth = static_cast<uint8_t>(recs[i].authmode);
        g_web_wifi[count].channel = recs[i].primary;
        memcpy(g_web_wifi[count].bssid, recs[i].bssid, sizeof(g_web_wifi[count].bssid));
        count++;
    }
    g_web_wifi_count = count;
    g_web_wifi_scanning = false;
    if (g_web_wifi_sem != nullptr) {
        xSemaphoreGive(g_web_wifi_sem);
    }
}

static bool ReadSmallHttpBody(httpd_req_t* req, std::string& body, size_t cap) {
    if (req->content_len == 0 || req->content_len > cap) {
        return false;
    }
    body.resize(req->content_len);
    size_t off = 0;
    while (off < req->content_len) {
        int n = httpd_req_recv(req, body.data() + off, req->content_len - off);
        if (n <= 0) {
            return false;
        }
        off += static_cast<size_t>(n);
    }
    return true;
}

// GET /api/wifi/scan
esp_err_t HandleWifiScan(httpd_req_t* req) {
    if (g_offline_mode || !Miaowu::IsWifiEnabled()) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"wifi_disabled\"}");
    }
    if (g_web_wifi_sem == nullptr) {
        g_web_wifi_sem = xSemaphoreCreateBinary();
        if (g_web_wifi_sem == nullptr) {
            httpd_resp_set_status(req, "500 Internal Server Error");
            return httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"no_sem\"}");
        }
    }
    {
        std::lock_guard<std::mutex> lock(g_web_wifi_mu);
        if (g_web_wifi_scanning) {
            httpd_resp_set_status(req, "429 Too Many Requests");
            return httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"scanning\"}");
        }
        g_web_wifi_scanning = true;
        g_web_wifi_count = 0;
    }
    while (xSemaphoreTake(g_web_wifi_sem, 0) == pdTRUE) {
    }
    WifiManager::GetInstance().ScanNow(WebWifiScanDone);
    // 全信道主动扫描通常 1-3 秒；8 秒仍没有结果就明确返回超时，页面可重试。
    if (xSemaphoreTake(g_web_wifi_sem, pdMS_TO_TICKS(8000)) != pdTRUE) {
        std::lock_guard<std::mutex> lock(g_web_wifi_mu);
        g_web_wifi_scanning = false;
        httpd_resp_set_status(req, "504 Gateway Timeout");
        return httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"scan_timeout\"}");
    }

    std::lock_guard<std::mutex> lock(g_web_wifi_mu);
    std::string json;
    json.reserve(2048);
    json += "{\"ok\":1,\"count\":";
    json += std::to_string(g_web_wifi_count);
    json += ",\"nets\":[";
    for (int i = 0; i < g_web_wifi_count; i++) {
        if (i) json += ",";
        json += "{\"ssid\":";
        AppendJsonString(json, g_web_wifi[i].ssid);
        json += ",\"rssi\":";
        json += std::to_string(static_cast<int>(g_web_wifi[i].rssi));
        json += ",\"auth\":";
        json += std::to_string(static_cast<int>(g_web_wifi[i].auth));
        json += ",\"ch\":";
        json += std::to_string(static_cast<int>(g_web_wifi[i].channel));
        json += ",\"bssid\":\"";
        char bssid[18];
        snprintf(bssid, sizeof(bssid), "%02x:%02x:%02x:%02x:%02x:%02x",
                 g_web_wifi[i].bssid[0], g_web_wifi[i].bssid[1], g_web_wifi[i].bssid[2],
                 g_web_wifi[i].bssid[3], g_web_wifi[i].bssid[4], g_web_wifi[i].bssid[5]);
        json += bssid;
        json += "\",\"saved\":";
        // HasSsid 在锁内直接查，不复制整份 WiFi 列表。
        // 这里原来每个热点都 GetSsidList() 一次，16 个热点会反复分配
        // vector<string>，低内存时抛 bad_alloc，异常禁用就直接 abort。
        bool saved = SsidManager::GetInstance().HasSsid(g_web_wifi[i].ssid);
        json += saved ? "1" : "0";
        json += "}";
    }
    json += "]}";
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json.c_str(), json.size());
}

// GET /api/wifi/saved：只回 SSID/信道，不回密码
esp_err_t HandleWifiSavedGet(httpd_req_t* req) {
    auto& wm = WifiManager::GetInstance();
    std::string json;
    json.reserve(1024);
    json += "{\"ok\":1,\"conn\":";
    json += wm.IsConnected() ? "1" : "0";
    json += ",\"current\":";
    if (wm.IsConnected()) {
        AppendJsonString(json, wm.GetSsid().c_str());
    } else {
        AppendJsonString(json, "");
    }
    json += ",\"max\":10,\"nets\":[";
    int count = 0;
    for (const auto& item : SsidManager::GetInstance().GetSsidList()) {
        if (count++) {
            json += ",";
        }
        json += "{\"ssid\":";
        AppendJsonString(json, item.ssid.c_str());
        json += ",\"ch\":";
        json += std::to_string(static_cast<int>(item.channel));
        json += "}";
    }
    json += "]}";
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json.c_str(), json.size());
}

// POST /api/wifi/saved：{"ssid":"...","password":"...","channel":6,"connect":true}
esp_err_t HandleWifiSavedPost(httpd_req_t* req) {
    std::string body;
    if (!ReadSmallHttpBody(req, body, 1024)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad body");
        return ESP_OK;
    }
    cJSON* root = cJSON_Parse(body.c_str());
    if (root == nullptr || !cJSON_IsObject(root)) {
        if (root != nullptr) {
            cJSON_Delete(root);
        }
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
        return ESP_OK;
    }
    const cJSON* ssid_item = cJSON_GetObjectItemCaseSensitive(root, "ssid");
    const cJSON* pass_item = cJSON_GetObjectItemCaseSensitive(root, "password");
    const cJSON* ch_item = cJSON_GetObjectItemCaseSensitive(root, "channel");
    const cJSON* use_saved_item = cJSON_GetObjectItemCaseSensitive(root, "useSaved");

    const char* ssid = cJSON_IsString(ssid_item) ? ssid_item->valuestring : nullptr;
    const char* pass = cJSON_IsString(pass_item) ? pass_item->valuestring : "";
    size_t ssid_len = ssid ? strlen(ssid) : 0;
    size_t pass_len = pass ? strlen(pass) : 0;
    int channel = cJSON_IsNumber(ch_item) ? ch_item->valueint : 0;
    bool use_saved = cJSON_IsBool(use_saved_item) ? cJSON_IsTrue(use_saved_item) : false;

    if (ssid == nullptr || ssid_len == 0 || ssid_len > 32 || pass_len > 64) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad ssid/password");
        return ESP_OK;
    }
    if (channel < 0 || channel > 14) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "5g_not_supported");
        return ESP_OK;
    }

    std::string password = pass ? pass : "";
    // 已保存网络允许网页不回传密码：直接从 NVS 里的列表取旧密码，
    // 不再复制整份 vector，减少低内存时的 bad_alloc 风险。
    if (use_saved && password.empty()) {
        std::string saved_password;
        uint8_t saved_channel = 0;
        if (!SsidManager::GetInstance().GetSsidPassword(ssid, saved_password, &saved_channel)) {
            cJSON_Delete(root);
            httpd_resp_set_status(req, "404 Not Found");
            return httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"not_saved\"}");
        }
        password = saved_password;
        if (channel == 0) {
            channel = static_cast<int>(saved_channel);
        }
    }

    std::string ssid_str = ssid;
    SsidManager::GetInstance().AddSsid(ssid_str, password, static_cast<uint8_t>(channel));
    cJSON_Delete(root);

    // 网页只负责保存到 NVS，不切换当前 STA。
    // 选哪个已保存网络去连接，只由设备端决定；这样网页请求不会把
    // 自己脚下的 TCP 连接断掉，也不会出现“保存并连接后立刻断链”。
    char resp[64];
    snprintf(resp, sizeof(resp), "{\"ok\":1,\"saved\":1}");
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// POST /api/wifi/remove：{"ssid":"..."}
esp_err_t HandleWifiRemove(httpd_req_t* req) {
    std::string body;
    if (!ReadSmallHttpBody(req, body, 512)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad body");
        return ESP_OK;
    }
    cJSON* root = cJSON_Parse(body.c_str());
    const cJSON* ssid_item = root ? cJSON_GetObjectItemCaseSensitive(root, "ssid") : nullptr;
    const char* ssid = cJSON_IsString(ssid_item) ? ssid_item->valuestring : nullptr;
    if (ssid == nullptr || ssid[0] == 0) {
        if (root) cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad ssid");
        return ESP_OK;
    }
    int index = -1;
    const auto& list = SsidManager::GetInstance().GetSsidList();
    for (size_t i = 0; i < list.size(); i++) {
        if (list[i].ssid == ssid) {
            index = static_cast<int>(i);
            break;
        }
    }
    if (root) cJSON_Delete(root);
    if (index < 0) {
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"not_found\"}");
    }
    SsidManager::GetInstance().RemoveSsid(index);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    return httpd_resp_sendstr(req, "{\"ok\":1}");
}

// 给网页看的那份 plan 常驻在内存里，只有落库后才标脏重新读：
// 一次分配、反复复用，GET 不再每次申请 8.3KB（那正是刷新即崩的根源）
// 主任务（解析 / 渲染 / 提醒扫描）和 HTTP GET/PUT 共用这一块。
// 以前另有一份 g_plan_serve，但 GET 实际读的是 g_plan_cache，serve 白占约 7KB；
// 2026-11-13 删除，换成单缓冲 + 互斥锁，省下的连续内存留给 9KB 分段包。
static std::string g_plan_cache;
static uint32_t g_plan_cache_at = 0;
// TLS 握手要一块 4.7KB 左右的连续内存；断线时 UI/日程缓冲释放后，
// 堆里仍可能只剩 4KB 的碎片，mbedtls 就会一直握手失败。
// 开机先占一块 6KB 备用，断线重连前还回去，连上后再占回来。
static constexpr size_t kTlsReserveBytes = 6144;
static void* g_tls_reserve = nullptr;


static void TlsReserveFree() {
    if (g_tls_reserve == nullptr) return;
    heap_caps_free(g_tls_reserve);
    g_tls_reserve = nullptr;
    ESP_LOGW(TAG, "tls reserve freed: free=%d largest=%d", (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}
static volatile int g_plan_cache_stale = 1;
// HTTP 任务、语音入库和主任务都会读改写这块 plan；没有互斥时，
// 一边在 resize/clear，另一边正在 c_str() 解析，轻则读到半截，重则野指针。
static std::recursive_mutex g_plan_mu;
using PlanLock = std::lock_guard<std::recursive_mutex>;
void ReservePlanBufs();

void MarkServePlanStale() { g_plan_cache_stale = 1; }

// 后台用这台设备的 MAC 做本地缓存分键，避免同一浏览器里上一台设备的旧任务串到当前设备。
// 只加响应头，不改 plan 本体，旧后台读到多一个头也会直接忽略。
static void AddDeviceIdHeader(httpd_req_t* req) {
    uint8_t mac[6] = {0};
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) != ESP_OK) {
        return;
    }
    char id[18];
    snprintf(id, sizeof(id), "%02x:%02x:%02x:%02x:%02x:%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    httpd_resp_set_hdr(req, "X-Device-Id", id);
}

esp_err_t HandlePlanGet(httpd_req_t* req) {
    PlanLock lock(g_plan_mu);
    AddDeviceIdHeader(req);
    if (g_plan_cache_stale || g_plan_cache.empty()) {
        LoadPlanInto(g_plan_cache);
        g_plan_cache_stale = 0;
    }
    LoadDelQueue();
    std::string pending;
    DelQueueJson(pending);
    if (g_plan_cache.empty()) {
        // 任务包是空的但设备还有待删记录时，不能直接 404：
        // 后台拿不到 pendingDel，删除队列就永远清不掉。
        if (pending != "[]") {
            std::string body = "{\"days\":{},\"pendingDel\":" + pending + "}";
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            return httpd_resp_send(req, body.c_str(), body.size());
        }
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no plan");
        return ESP_OK;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
#ifdef MIAOWU_WIPE_ON_BOOT
    if (NeedWipeNotice() && g_plan_cache.back() == '}') {
        // 清空包开机后头一次读：告诉后台这边已经清了，让它把本地也一起清掉。
        // 分两段发，不复制整份 8KB
        size_t n = g_plan_cache.size();
        httpd_resp_send_chunk(req, g_plan_cache.c_str(), (ssize_t)(n - 1));
        httpd_resp_send_chunk(req, ",\"pendingDel\":", HTTPD_RESP_USE_STRLEN);
        httpd_resp_send_chunk(req, pending.c_str(), pending.size());
        httpd_resp_send_chunk(req, ",\"wipe\":1}", HTTPD_RESP_USE_STRLEN);
        return httpd_resp_send_chunk(req, nullptr, 0);
    }
#endif
    if (g_plan_cache.back() == '}') {
        // pendingDel 单独拼在末尾，不复制整份任务包
        size_t n = g_plan_cache.size();
        httpd_resp_send_chunk(req, g_plan_cache.c_str(), (ssize_t)(n - 1));
        httpd_resp_send_chunk(req, ",\"pendingDel\":", HTTPD_RESP_USE_STRLEN);
        httpd_resp_send_chunk(req, pending.c_str(), pending.size());
        httpd_resp_send_chunk(req, "}", HTTPD_RESP_USE_STRLEN);
        return httpd_resp_send_chunk(req, nullptr, 0);
    }
    return httpd_resp_send(req, g_plan_cache.c_str(), g_plan_cache.size());
}

// 手机推过来的整份数据可能漏掉设备现建的条目（前端没认出来就会这样），
// 落盘前把 src=voice 且新数据里已经没有的条目补回去，设备自己建的东西不能一次同步就没了
std::string LoadPlan();
bool SliceArray(const std::string& text, const char* key, std::string& out);

static bool SliceTopValue(const std::string& text, const char* key, std::string& out);
static bool FindTopValueSpan(const std::string& text, const char* key, size_t& val_begin,
                             size_t& val_end);

// 设备只渲染 days，网页那份 raw（规则、标签、例外）在手机上本来就有。
// 两套一起存会把 plan 撑到五 KB 多，落库时连一块连续内存都找不到
// 只取顶层（深度 1）某个键的值，不建整份 cJSON 树。
// 手机推来的包里 raw 也带 days 之类的同名字段，靠"必须处在这一层"排除，
// 比整份解析省一个数量级的内存
static bool SliceTopValue(const std::string& text, const char* key, std::string& out) {
    out.clear();
    std::string pat = std::string("\"") + key + "\":";
    int depth = 0;
    bool in_str = false;
    bool esc = false;
    for (size_t i = 0; i < text.size(); i++) {
        char c = text[i];
        if (in_str) {
            if (esc) {
                esc = false;
            } else if (c == '\\') {
                esc = true;
            } else if (c == '"') {
                in_str = false;
            }
            continue;
        }
        if (c == '"') {
            if (depth == 1 && text.compare(i, pat.size(), pat) == 0) {
                size_t v = i + pat.size();
                while (v < text.size() && (text[v] == ' ' || text[v] == '\t' || text[v] == '\n' ||
                                           text[v] == '\r')) {
                    v++;
                }
                if (v >= text.size() || (text[v] != '{' && text[v] != '[')) {
                    return false;
                }
                char open = text[v];
                char close = (open == '{') ? '}' : ']';
                int d = 0;
                bool s2 = false;
                bool e2 = false;
                size_t j = v;
                for (; j < text.size(); j++) {
                    char cc = text[j];
                    if (s2) {
                        if (e2) {
                            e2 = false;
                        } else if (cc == '\\') {
                            e2 = true;
                        } else if (cc == '"') {
                            s2 = false;
                        }
                        continue;
                    }
                    if (cc == '"') {
                        s2 = true;
                    } else if (cc == open) {
                        d++;
                    } else if (cc == close) {
                        d--;
                        if (d == 0) {
                            break;
                        }
                    }
                }
                if (j < text.size() && d == 0) {
                    out = text.substr(v, j - v + 1);
                    return true;
                }
                return false;
            }
            in_str = true;
        } else if (c == '{' || c == '[') {
            depth++;
        } else if (c == '}' || c == ']') {
            depth--;
        }
    }
    return false;
}

// 只找顶层 key 的值在缓冲区里的位置，不另外拷一份出来。
// 手机推来的大包光一次 substr 就是好几 KB，堆就是这么被吃空的
static bool FindTopValueSpan(const std::string& text, const char* key, size_t& val_begin,
                             size_t& val_end) {
    std::string pat = std::string("\"") + key + "\":";
    int depth = 0;
    bool in_str = false;
    bool esc = false;
    for (size_t i = 0; i < text.size(); i++) {
        char c = text[i];
        if (in_str) {
            if (esc) {
                esc = false;
            } else if (c == '\\') {
                esc = true;
            } else if (c == '"') {
                in_str = false;
            }
            continue;
        }
        if (c == '"') {
            if (depth == 1 && text.compare(i, pat.size(), pat) == 0) {
                size_t v = i + pat.size();
                while (v < text.size() &&
                       (text[v] == ' ' || text[v] == '\t' || text[v] == '\n' || text[v] == '\r')) {
                    v++;
                }
                if (v >= text.size() || (text[v] != '{' && text[v] != '[')) {
                    return false;
                }
                char open = text[v];
                char close = (open == '{') ? '}' : ']';
                int d = 0;
                bool s2 = false;
                bool e2 = false;
                size_t j = v;
                for (; j < text.size(); j++) {
                    char cc = text[j];
                    if (s2) {
                        if (e2) {
                            e2 = false;
                        } else if (cc == '\\') {
                            e2 = true;
                        } else if (cc == '"') {
                            s2 = false;
                        }
                        continue;
                    }
                    if (cc == '"') {
                        s2 = true;
                    } else if (cc == open) {
                        d++;
                    } else if (cc == close) {
                        d--;
                        if (d == 0) {
                            break;
                        }
                    }
                }
                if (j < text.size() && d == 0) {
                    val_begin = v;
                    val_end = j + 1;
                    return true;
                }
                return false;
            }
            in_str = true;
        } else if (c == '{' || c == '[') {
            depth++;
        } else if (c == '}' || c == ']') {
            depth--;
        }
    }
    return false;
}

// 把整份包就地压成 {"days":<顶层 days 值>}：在同一块缓冲区里 memmove，
// 不再为 days 额外拷一份，del 也顺手丢掉（设备不留这个字段）
static bool CompactToDaysInPlace(std::string& body) {
    size_t vs = 0;
    size_t ve = 0;
    if (!FindTopValueSpan(body, "days", vs, ve)) {
        return false;
    }
    if (ve <= vs + 1 || body[vs] != '{') {
        return false;
    }
    // tags 段（标签 id + 颜色）先单独切出来：今天页左侧那条色条就是按它上色的，
    // 压成只剩 days 的话标签色整段丢失，屏上只能退化成按 id 哈希的兜底色，
    // 表现就是「后台改了标签颜色，设备上没跟着变」
    std::string tags_txt;
    bool has_tags = SliceArray(body, "tags", tags_txt);
    const size_t pre = 8;   // {"days":
    size_t vlen = ve - vs;
    if (vs > pre) {
        memmove(body.data() + pre, body.data() + vs, vlen);
    }
    memcpy(body.data(), "{\"days\":", pre);
    size_t days_end = pre + vlen;
    const size_t add = has_tags ? (8 + tags_txt.size()) : 0;   // ,"tags":<arr>
    size_t need = days_end + add + 1;
    if (has_tags && body.capacity() < need) {
        // 容量不够就只留 days（这次标签色退回兜底），绝不为它扩容
        has_tags = false;
    }
    body.resize(days_end + add + 1);
    if (has_tags) {
        memcpy(body.data() + days_end, ",\"tags\":", 8);
        memcpy(body.data() + days_end + 8, tags_txt.data(), tags_txt.size());
    }
    body[body.size() - 1] = '}';
    return true;
}

// 设备只留「今天及以后」：它是个 7 天的执行窗口，今天以前的条目既看不到
// （逾期判定、提醒都以今天为准），又白占 NVS 和接收缓冲，每过一天就更挤一点。
// 就地搬，不额外分配 —— 这条路径上任何一次 malloc 都可能把堆切碎，
// 之后 reload 就要不到整块连续内存，直接 abort。
// 返回被丢掉的日期数；-1 表示结构不认识，原样保留
// days 是不是空对象（{"days":{}}）。空天数一律当"要清空设备"看，必须显式带 clear 才批
static bool DaysObjectEmpty(const std::string& body) {
    const char* d = strstr(body.c_str(), "\"days\":");
    if (d == nullptr) {
        return true;
    }
    d += 7;
    while (*d == ' ' || *d == '\t' || *d == '\n' || *d == '\r') {
        d++;
    }
    if (*d != '{') {
        return true;
    }
    d++;
    while (*d == ' ' || *d == '\t' || *d == '\n' || *d == '\r') {
        d++;
    }
    return *d == '}';
}

static int PrunePastDaysInPlace(std::string& body) {
    char today_key[16];
    {
        struct tm nk;
        GetNowCst(&nk);
        strftime(today_key, sizeof(today_key), "%Y-%m-%d", &nk);
    }
    const char* dp = strstr(body.c_str(), "\"days\":");
    if (!dp) {
        return -1;
    }
    const char* p = dp + 7;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (*p != '{') {
        return -1;
    }
    p++;
    size_t day_open = (size_t)(p - body.data());

    size_t w = day_open;
    size_t r = day_open;
    int kept = 0;
    int dropped = 0;
    while (r < body.size()) {
        char c = body[r];
        if (c == '}') {
            break;          // days 对象结束
        }
        if (c != '"') {     // 逗号、空白
            r++;
            continue;
        }
        size_t ks = r + 1;
        size_t ke = body.find('"', ks);
        if (ke == std::string::npos || ke - ks >= 16) {
            break;
        }
        char key[16];
        snprintf(key, sizeof(key), "%.*s", (int)(ke - ks), body.data() + ks);
        size_t v = body.find('[', ke);
        if (v == std::string::npos) {
            break;
        }
        // 找到这个日期数组的结尾（要跳过字符串里的括号）
        size_t ve = v;
        int depth = 0;
        bool in_str = false;
        for (; ve < body.size(); ve++) {
            char d = body[ve];
            if (in_str) {
                if (d == '\\') {
                    ve++;
                    continue;
                }
                if (d == '"') {
                    in_str = false;
                }
                continue;
            }
            if (d == '"') {
                in_str = true;
                continue;
            }
            if (d == '[' || d == '{') {
                depth++;
            } else if (d == ']' || d == '}') {
                depth--;
                if (depth == 0) {
                    ve++;
                    break;
                }
            }
        }
        size_t entry_start = r;
        while (entry_start < ve &&
               (body[entry_start] == ',' || body[entry_start] == ' ' ||
                body[entry_start] == '\n' || body[entry_start] == '\r' ||
                body[entry_start] == '\t')) {
            entry_start++;
        }
        if (strcmp(key, today_key) >= 0) {   // 年月日定长，"YYYY-MM-DD" 直接字典序比
            size_t len = ve - entry_start;
            if (kept > 0) {
                body[w++] = ',';
            }
            if (w != entry_start) {
                memmove(body.data() + w, body.data() + entry_start, len);
            }
            w += len;
            kept++;
        } else {
            dropped++;
        }
        r = ve;
    }
    if (w == day_open && dropped == 0) {
        return 0;           // 没有今天以前的日期，一个字节都不用动
    }
    // 补上 days 对象的收尾，再把后面的段（tags 之类）整体左移
    body[w++] = '}';
    size_t tail = r + 1;
    if (tail < body.size() && w != tail) {
        memmove(body.data() + w, body.data() + tail, body.size() - tail);
    }
    body.resize(w + (body.size() - tail));
    return dropped;
}

static std::string SlimPlanBody(const std::string& body) {
    std::string days_txt;
    if (!SliceTopValue(body, "days", days_txt)) {
        return body;
    }
    std::string out;
    out.reserve(days_txt.size() + 40);
    out += "{\"days\":";
    out += days_txt;
    std::string del_txt;
    if (SliceTopValue(body, "del", del_txt)) {
        out += ",\"del\":";
        out += del_txt;
    }
    // 标签色表也要留着：开机瘦身只留 days 的话，重启后色条就退回默认色，
    // 用户在后台自己改的颜色看起来「重启就没了」
    std::string tags_txt;
    if (SliceArray(body, "tags", tags_txt)) {
        out += ",\"tags\":";
        out += tags_txt;
    }
    out += "}";
    return out;
}

bool InsertPlanItem(const char* date, const char* title, const char* time, const char* kind,
                    int lead, const char* tag = nullptr);
bool ExpandAndInsert(const char* date, const char* title, const char* time, const char* kind,
                     int lead, int repeat, const char* tag = nullptr);

// 调试用：没有语音也能跑到「确认页按 OK」之后那段落库逻辑
// 真机截图：把当前屏的像素顺着 USB 串口吐出去。像素直接取自 LVGL 的 draw buffer，
// 不额外申请全屏缓冲（C3 没有 PSRAM，也腾不出 150KB）。
esp_err_t HandleShot(httpd_req_t* req) {
    bool on = true;
    if (httpd_req_get_url_query_len(req) > 0) {
        char q[64] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[8] = {0};
            if (httpd_query_key_value(q, "on", v, sizeof(v)) == ESP_OK) {
                on = (v[0] != '0');
            }
        }
    }
    MiaowuScreenShotBegin(on);
    if (on) {
        auto display = Board::GetInstance().GetDisplay();
        {
            DisplayLockGuard lock(display);
            lv_obj_invalidate(lv_screen_active());
            lv_refr_now(nullptr);
        }
    }
    uint32_t bytes = 0;
    int32_t err = 0;
    uint32_t rects = MiaowuScreenShotStat(&bytes, &err);
    char resp[96];
    snprintf(resp, sizeof(resp), "{\"shot\":%d,\"rects\":%u,\"bytes\":%u,\"err\":%d}", on ? 1 : 0,
             (unsigned)rects, (unsigned)bytes, (int)err);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

esp_err_t HandleDevInsert(httpd_req_t* req) {
    // 标题是 URL 百分号编码的：10 个汉字就有 90 字节，原来的 64B 取参会被截断，
    // httpd_query_key_value 取不到完整值，标题就悄悄退回默认值。这里放宽到 512B。
    char qbuf[512] = {};
    size_t qlen = httpd_req_get_url_query_len(req) + 1;
    char title[64] = "调试例行", time[8] = "09:00", date[16] = {};
    int repeat = 0;
    auto HexVal = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return c - 'A' + 10;
    };
    if (qlen > 1 && qlen <= sizeof(qbuf)) {
        if (httpd_req_get_url_query_str(req, qbuf, qlen) == ESP_OK) {
            char v[256];
            if (httpd_query_key_value(qbuf, "title", v, sizeof(v)) == ESP_OK) {
                // 这个接口收到的是 URL 里的百分号编码，httpd 不解码：不解码就会把
                // "%E8%B0%83..." 原样写成标题，屏上直接显示成乱码
                char dec[64];
                size_t dn = 0;
                for (size_t i = 0; v[i] != '\0' && dn + 1 < sizeof(dec); i++) {
                    if (v[i] == '%' && v[i + 1] && v[i + 2] &&
                        isxdigit((unsigned char)v[i + 1]) &&
                        isxdigit((unsigned char)v[i + 2])) {
                        dec[dn++] = (char)((HexVal(v[i + 1]) << 4) | HexVal(v[i + 2]));
                        i += 2;
                    } else if (v[i] == '+') {
                        dec[dn++] = ' ';
                    } else {
                        dec[dn++] = v[i];
                    }
                }
                dec[dn] = '\0';
                snprintf(title, sizeof(title), "%s", dec);
            }
            if (httpd_query_key_value(qbuf, "time", v, sizeof(v)) == ESP_OK) {
                snprintf(time, sizeof(time), "%.7s", v);
            }
            if (httpd_query_key_value(qbuf, "date", v, sizeof(v)) == ESP_OK) {
                snprintf(date, sizeof(date), "%.15s", v);
            }
            if (httpd_query_key_value(qbuf, "repeat", v, sizeof(v)) == ESP_OK) {
                repeat = atoi(v);
            }
        }
    }
    if (date[0] == '\0') {
        time_t stamp = 0;
        ::time(&stamp);
        struct tm tm_now;
        localtime_r(&stamp, &tm_now);
        strftime(date, sizeof(date), "%Y-%m-%d", &tm_now);
    }
    const char* kind = repeat > 0 ? "r" : "t";
    bool ok = repeat > 0
                  ? ExpandAndInsert(date, title, time, kind, 0, repeat)
                  : InsertPlanItem(date, title, time, kind, 0);
    char resp[96];
    snprintf(resp, sizeof(resp), "{\"ok\":%d,\"free\":%d}", (int)ok, (int)esp_get_free_heap_size());
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// POST /api/plan/ack：分段同步完成后单独确认删除队列。
// 必须在各天 PUT 都已成功之后调用；设备只清这里列出的 ack，不清未确认记录。
esp_err_t HandlePlanAck(httpd_req_t* req) {
    PlanLock lock(g_plan_mu);
    if (req->content_len == 0 || req->content_len > 2048) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                            req->content_len > 2048 ? "too large" : "empty body");
        return ESP_OK;
    }
    std::string body;
    body.resize(req->content_len);
    size_t off = 0;
    while (off < req->content_len) {
        int n = httpd_req_recv(req, body.data() + off, req->content_len - off);
        if (n <= 0) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv failed");
            return ESP_OK;
        }
        off += n;
    }
    g_ack_n = 0;
    ExtractAckKeys(body, g_ack_keys, g_ack_n, kDelMax);
    if (g_ack_n > 0) DelQueueRemoveKeys((const char*)g_ack_keys, g_ack_n);
    g_ack_n = 0;
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

esp_err_t HandlePlanPut(httpd_req_t* req) {
    PlanLock lock(g_plan_mu);
    // 上限压到 10KB：再大这个包光在内存里就要占两份（body + 旧 plan），
    // 禁异常的环境下分配失败直接 abort，设备会重启。宁可明确拒收，让它报错回去
    if (req->content_len == 0 || req->content_len > 10240) {
        ESP_LOGW(TAG, "plan put rejected: len=%u (cap 10240)", (unsigned)req->content_len);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, req->content_len > 10240 ? "too large"
                                                                               : "bad length");
        return ESP_OK;
    }
    // 直接收进常驻缓冲。这条路径上绝不允许 reserve 扩容：
    // 先看连续块再 reserve 也不安全 —— 检查和分配之间别的任务（TLS、音频、LVGL）
    // 会插进来抢走那块连续内存，reserve 失败就是 bad_alloc → abort 重启，
    // 网页那边看到的就是「改一下日程设备就断连」。容量不够一律明确拒收
    std::string& body = g_plan_cache;
    if (body.capacity() < req->content_len) {
        ESP_LOGE(TAG, "put: %u bytes exceeds buffer cap=%u free=%d", (unsigned)req->content_len,
                 (unsigned)body.capacity(), (int)esp_get_free_heap_size());
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "buffer full");
        return ESP_OK;
    }
    body.resize(req->content_len);
    size_t off = 0;
    while (off < req->content_len) {
        int n = httpd_req_recv(req, body.data() + off, req->content_len - off);
        if (n <= 0) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv failed");
            return ESP_OK;
        }
        off += n;
    }
    // 手机推来的整包里通常带 tags 配色；下面 CompactToDaysInPlace 只留 days，
    // 所以先把配色落到独立缓存和内存表里，否则本次刷新会用回内置色
    {
        std::string tags_txt;
        if (SliceArray(body, "tags", tags_txt)) {
            int tag_n = 0;
            if (!CountTagObjects(tags_txt.c_str(), &tag_n) || tag_n > kMaxTags) {
                ESP_LOGW(TAG, "plan put refused: tags=%d (max %d), %u bytes", tag_n, kMaxTags,
                         (unsigned)body.size());
                g_plan_cache_stale = 1;
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too many tags");
                return ESP_OK;
            }
            SaveTagsCache(tags_txt.c_str());
        }
    }
    // ack 必须在 CompactToDaysInPlace 之前读出来；真正清队列要等任务包写成功
    g_ack_n = 0;
    ExtractAckKeys(body, g_ack_keys, g_ack_n, kDelMax);
    // 看看手机推来的这份里到底有没有设备现建的条目，丢了才能知道是哪一段的问题
    int voice_hits = 0;
    for (const char* q = body.c_str(); (q = strstr(q, "\"src\":\"voice\"")) != nullptr; q += 5) {
        voice_hits++;
    }
    ESP_LOGI(TAG, "plan put: %u bytes voice=%d", (unsigned)body.size(), voice_hits);
    // 手机推来的就是最终答案，设备不再从旧 plan 里往回补条目。
    // 早先这里 KeepDeviceItemsIn 会把设备上已经删掉的、语音建过的条目再塞回去，
    // 结果就是「手机删了设备还在」+ 同一天出现两条一样的；而且这步要 cJSON 重建整份 days，
    // 在 httpd 任务里正好叠上最大内存峰值，删例行任务时设备会直接崩掉。
    // 语音新条目由手机 GET 后吸收进本地，再随下一次 PUT 正常带回来。
    // 就地压成 {"days":...}：不额外拷一份 days，也不再用 cJSON 整份解析。
    // 早先这里先 substr 再 cJSON_Parse，9KB 的包能在同一时刻吃掉三十几 KB，
    // 分配失败直接 abort —— 表现就是数据一多，手机一同步设备就断连/重启
    const bool allow_clear = strstr(body.c_str(), "\"clear\":1") != nullptr;
    if (!CompactToDaysInPlace(body)) {
        ESP_LOGW(TAG, "plan put: no usable days, refuse to write");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "no days");
        return ESP_OK;
    }
    // 手机那边每次推的是「今天起 7 天」，但别的客户端/旧包可能还带着过去的日期。
    // 今天以前的条目在设备上既看不到也不提醒，留着只占 NVS，这里直接剪掉
    int pruned = PrunePastDaysInPlace(body);
    if (pruned > 0) {
        ESP_LOGI(TAG, "plan prune: dropped %d past days", pruned);
    }
    // 后台可能还没处理完设备删除队列；先把本机待删项从这包 days 里剔掉，
    // 避免「后台完整 days 把设备刚删的那条补回来」
    int filtered = FilterPendingInBody(body);
    if (filtered > 0) {
        ESP_LOGI(TAG, "plan put pending filter: %d items removed", filtered);
    }
    // 空天数拒收：后台一旦拿着空数据（本地缓存被清、或者只带了今天以前的日期）推过来，
    // 这一包会把设备上现有日程整片盖成空，之后找不回来。
    // 真要清空必须显式带 "clear":1，不能靠"恰好推了一份空的"来猜
    if (!allow_clear && DaysObjectEmpty(body)) {
        ESP_LOGW(TAG, "plan put refused: empty days (keep stored plan, %u bytes in)",
                 (unsigned)body.size());
        body.clear();          // 只清长度，别 shrink_to_fit
        g_plan_dirty_ui = 1;   // 下一拍从 NVS 重新读回，缓存别停在空包上
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty days");
        return ESP_OK;
    }
    ESP_LOGI(TAG, "plan put kept: %u bytes free=%d", (unsigned)body.size(),
             (int)esp_get_free_heap_size());
    if (!SavePlanRaw(body)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "nvs write failed");
        return ESP_OK;
    }
    // 任务包已经落盘，才允许清掉后台确认过的删除记录。
    // 失败时 g_ack_keys 不动，队列保留，下一次同步幂等重试。
    if (g_ack_n > 0) {
        DelQueueRemoveKeys((const char*)g_ack_keys, g_ack_n);
        g_ack_n = 0;
    }
    // 网页刚改完日程，屏上跟着刷新。
    // httpd 任务里刚分配过整份 body，直接建屏容易解析失败，交给主任务去做
    body.clear();   // 只清长度，别 shrink_to_fit：那块 10KB 是常驻预留的
    // 注意：去重只能开机做。放在 httpd 处理里会叠加 LoadPlan+cJSON 的内存峰值，
    // 落库后紧接着 abort，网页那边看到的就是「写入设备失败」
    g_plan_dirty_ui = 1;   // 交给 ReminderTick 在主任务里刷，结果先老老实实回给网页
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

// ---------- 主题 ----------
struct Palette {
    uint32_t bg;
    uint32_t text;
    uint32_t dim;
    uint32_t routine;
    uint32_t temp;
    uint32_t sel;
    uint32_t accent;
    uint32_t done;
    uint32_t late;   // 逾期未完成
};

// 深色：老固件那套深蓝底
static const Palette kDark = {
    0x0B1B2B, 0xE8EEF4, 0x8CA0B4, 0x4CDDFF, 0xFFC169, 0x1B3A55, 0xFFC169, 0x5A7288, 0xFF6B6B};
// 浅色：米白底 + 深墨字，蓝橙仍是例行/临时
static const Palette kLight = {
    0xF7F4EE, 0x1E2A36, 0x6E7C8A, 0x1E7FA8, 0xC4761C, 0xE4DED2, 0xC4761C, 0x8C97A3, 0xD93025};

const Palette* Pal() { return g_cfg.light ? &kLight : &kDark; }

// ---------- 屏幕 ----------
constexpr int kMaxRows = 5;      // 今日页固定 5 行
constexpr int kAllRows = 32;     // 全部条目上限，与单日 32 条硬上限保持一致
constexpr int kListRows = 12;    // 列表页实际建几个行对象，省 LVGL 内存
enum Page { kPageToday = 0, kPageSettings = 1, kPageAbout = 2, kPageConfirm = 3,
             kPageRemind = 4, kPageCalendar = 5, kPageList = 6,
             kPageWifi = 7, kPageKey = 8 };
static Page g_page = kPageToday;

static lv_obj_t* g_scr[9] = {};
static lv_obj_t* g_prev_scr = nullptr;
// 小智自己的主屏。喵务所有页面都是另外 new 出来的 screen。
// 离开喵务时必须回到这一屏，不能拿 lv_screen_active() 兜底——那时活动屏往往就是
// 今日页本身，猫头和“聆听中”会直接画到今日页上，形成两个界面叠层。
static lv_obj_t* g_base_scr = nullptr;
static lv_obj_t* g_blank_scr = nullptr;   // 释放全部页面时的临时活动屏，避免删掉正在渲染的屏
static volatile bool g_ui_trimmed_for_tls = false;
static bool g_built = false;
static bool g_active = false;
// 屏幕所有权：0=无，1=喵务页面，2=AI 对话。仅用于观测和迁移期断言，
// 真正的页面切换仍由 Show/Hide/ChatFaceOn 的既有路径完成。
enum UiOwner { kUiOwnerNone = 0, kUiOwnerMiaowu = 1, kUiOwnerAi = 2 };
static volatile int g_ui_owner = kUiOwnerNone;

// 今日页
static lv_obj_t* g_date = nullptr;
static lv_obj_t* g_clock = nullptr;
static lv_obj_t* g_head = nullptr;
static lv_obj_t* g_row[kMaxRows] = {};
static lv_obj_t* g_row_bar[kMaxRows] = {};
static lv_obj_t* g_row_time[kMaxRows] = {};
static lv_obj_t* g_row_title[kMaxRows] = {};
static lv_obj_t* g_row_dot[kMaxRows] = {};
static lv_obj_t* g_setting_row = nullptr;
static lv_obj_t* g_setting_label = nullptr;
static lv_obj_t* g_empty = nullptr;
static lv_obj_t* g_offline_box = nullptr;
static lv_obj_t* g_offline_label = nullptr;
static bool g_offline_notice = false;
static lv_obj_t* g_ip_label = nullptr;
static lv_obj_t* g_note_box = nullptr;   // 包住「后台 IP / 任务备注」这一行的裁剪框
static int g_note_w = 0;                 // 当前文本像素宽
static int g_note_off = 0;               // 跑马灯已偏移像素
static bool g_note_scroll = false;       // 文本超宽才滚
static uint32_t g_note_t0 = 0;           // 本轮开始时间，用来先停 2 秒
static lv_timer_t* g_note_timer = nullptr;
static lv_obj_t* g_list_note_box = nullptr;    // 列表页底部留出来的一行，跑马灯显示选中条目的备注
static lv_obj_t* g_list_note_label = nullptr;
static lv_obj_t* g_list_tip = nullptr;
static lv_obj_t* g_list_cal = nullptr;
static lv_obj_t* g_list_cal_lbl = nullptr;
static lv_obj_t* g_list_back = nullptr;
static lv_obj_t* g_list_back_lbl = nullptr;
static int g_lnote_w = 0;
static int g_lnote_off = 0;
static bool g_lnote_scroll = false;
static uint32_t g_lnote_t0 = 0;
static char g_lnote_buf[600];
static bool g_view_today = true;
static lv_obj_t* g_wifi = nullptr;
static lv_obj_t* g_bat = nullptr;
static lv_obj_t* g_batbox = nullptr;
static lv_obj_t* g_bat_pct = nullptr;
static lv_obj_t* g_tip[3] = {};

// 设置页
static constexpr int kSetCount = 8;
static lv_obj_t* g_set_row[kSetCount] = {};
static lv_obj_t* g_set_name[kSetCount] = {};
static lv_obj_t* g_set_val[kSetCount] = {};
static int g_set_sel = 0;
static int g_set_edit = -1;   // -1 普通选择；0 亮度、1 音量、2 息屏、3 主题调整

// 关于页
static lv_obj_t* g_about_line[5] = {};

static int g_sel = 0;
static int g_count = 0;

struct RowData {
    char time[8];
    char title[48];
    char id[40];
    int kind;    // 0 = 例行 1 = 临时
    uint32_t color;  // 标签色，0 表示没标签
    bool done;
    bool late;       // 过了时间还没打勾
};
static RowData g_rows[kAllRows];
static int g_list_sel = 0;
static int g_list_off = 0;   // 列表只建 12 行，用偏移把第 25–32 条也映射进来
void LoadPage(Page page);
static void ReleasePagesExcept(Page keep);

// 删除模式：语音定位后进入列表，用户上下选、短按 OK 进二次确认；
// 长按 OK 退出删除模式（不触发 AI）。二次确认默认停在取消。
static bool g_del_mode = false;
static bool g_del_confirm = false;
// UI 首次真正完成一次 Show/LoadPage 后置 1。后台用它区分“启动早期”与
// “计划/页面已装载”，避免 3.7 秒时把 count=0 当成最终数据。
static bool g_ui_ready = false;
// 一次确认提交从落库到页面切换完成之间，禁止第二个 OK 再进来。
// 真机连续按 OK 时，旧实现会出现“第二条已经落库但页面还在确认页/计数不刷新”
// 的竞态；这里把提交和 UI 推进串成单通道。
static bool g_commit_busy = false;
static char g_del_id[24] = {};
static char g_del_date[16] = {};
static char g_del_time[8] = {};
static char g_del_title[80] = {};
static int g_del_kind = 0;   // 0 例行 1 临时，决定确认页给几个选项
static int g_del_origin_page = 0;
// 从删除列表退回今日后的短时防抢屏窗口：AI 的 Idle/收尾状态可能晚一拍才到，
// 不能让猫头再把今日页盖掉。
static time_t g_ai_face_guard_until = 0;

void MiaowuDebugState(char* out, size_t n) {
    snprintf(out, n,
             "\"page\":%d,\"del\":%d,\"dconf\":%d,\"sel\":%d,\"count\":%d,"
             "\"ui_ready\":%d,\"boot_phase\":%d,\"active\":%d,\"hold\":%ld,"
             "\"ds\":%d,\"wifi\":%d,\"off\":%d,"
             "\"aud\":%d",
             (int)g_page, g_del_mode ? 1 : 0, g_del_confirm ? 1 : 0, g_list_sel, g_count,
             g_ui_ready ? 1 : 0, g_ui_ready ? 1 : 0, g_active ? 1 : 0, (long)g_ui_hold_until,
             (int)Application::GetInstance().GetDeviceState(),
             WifiManager::GetInstance().IsConnected() ? 1 : 0, g_offline_notice ? 1 : 0,
             Application::GetInstance().IsAudioChannelOpened() ? 1 : 0);
}

static void DbgStage(int s) {
    g_dbg_magic = kDbgMagic;
    g_dbg_stage = s;
    g_dbg_free = (int)esp_get_free_heap_size();
    g_dbg_largest = (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
}

void MiaowuDebugStage(char* out, size_t n) {
    if (g_dbg_magic != kDbgMagic) {
        snprintf(out, n, "\"st\":0,\"sf\":0,\"sl\":0");
        return;
    }
    snprintf(out, n, "\"st\":%d,\"sf\":%d,\"sl\":%d", g_dbg_stage, g_dbg_free,
             g_dbg_largest);
}

static int DelConfirmOptCount() {
    if (!g_del_confirm) return 5;   // 临时/例行 + 提醒 + 标签 + 取消
    return (g_del_kind == 0) ? 3 : 2;   // 例行：取消/仅这一天/整条；临时：取消/删除
}

static void ShowDeleteModeTip(const char* msg);
static bool TaskTitleLike(const char* a, const char* b);

// 标签表
struct TagEntry {
    char id[16];
    char name[16];    // 语音建任务时按名字匹配用（后台标签名用户可以改）
    uint32_t color;
};
static TagEntry g_tags[kMaxTags];
static int g_tag_count = 0;

void UpdateStatusLine();
void RenderSettings();
void ApplyScanResultIfReady();
void RenderWifi();
void WifiScan();
void WifiScanPump();
void RenderAbout();
void Refresh();
void BuildRemind();
static std::string FixClockText(const std::string& raw);
void RenderRows();
void RenderList();
// 只按当前时钟重算「逾期」，不碰 plan 缓冲（页面常开时每分钟走一次）
void RecountLate();

uint32_t HexColor(const char* s) {
    if (!s || *s != '#') {
        return 0;
    }
    unsigned v = static_cast<unsigned>(strtoul(s + 1, nullptr, 16));
    return v & 0xFFFFFF;
}

uint32_t TagColor(const char* id) {
    // V1.1 只剩 工作(work) / 生活(life)。老数据里的 home/me 以及用户自建 id
    // 一律按「工作」上色，屏上不再出现第三种颜色
    if (id != nullptr && *id != 0 && strcmp(id, "work") != 0 && strcmp(id, "life") != 0) {
        id = "work";
    }
    for (int i = 0; i < g_tag_count; i++) {
        if (strcmp(g_tags[i].id, id) == 0 && g_tags[i].color) {
            return g_tags[i].color;
        }
    }
    if (!id || !*id) {
        return 0;
    }
    // 后台默认那三个标签的配色，直接内置：设备里的 plan 常常不带 tags 段
    // （后台没推过、或数据被整份改写），这时按内置色走，色条才和后台一致，
    // 不会再退化成和后台完全不同的哈希色
    static const struct {
        const char* id;
        uint32_t color;
    } kBuiltin[] = {
        {"work", 0x7C5CE0},   // 工作
        {"life", 0x12A594},   // 生活
        {"health", 0x8FA31E},
        {"study", 0xE3B23C},
    };
    for (const auto& b : kBuiltin) {
        if (strcmp(b.id, id) == 0) {
            return b.color;
        }
    }
    // 用户自己加的标签：稳定哈希兜底，保证每条都有自己的颜色
    static const uint32_t kFallback[] = {0x4F8CFF, 0x34C759, 0xFF9F0A, 0xBF5AF2,
                                         0xFF453A, 0x30D158, 0xFFD60A, 0x64D2FF};
    unsigned h = 0;
    for (const char* c = id; *c; ++c) {
        h = h * 131u + (unsigned)(unsigned char)*c;
    }
    return kFallback[h % (sizeof(kFallback) / sizeof(kFallback[0]))];
}

// 标签名只用于确认页显示；任务仍然只存 id，后台改名后旧任务自动显示新名字
const char* TagDisplayName(const char* id) {
    if (id == nullptr || *id == 0) {
        return "未分类";
    }
    for (int i = 0; i < g_tag_count; i++) {
        if (strcmp(g_tags[i].id, id) == 0) {
            return g_tags[i].name[0] ? g_tags[i].name : id;
        }
    }
    if (strcmp(id, "work") == 0) return "工作";
    if (strcmp(id, "life") == 0) return "生活";
    return id;
}

// 确认页标签弹层最多显示 6 个；后台也限制 6 个，老数据多出来的先不显示
static constexpr int kTagPickMax = 6;
static int TagPickCount() {
    int n = (g_tag_count > 0) ? g_tag_count : 2;
    return (n > kTagPickMax) ? kTagPickMax : n;
}
static const char* TagPickId(int i) {
    if (g_tag_count > 0) {
        return (i >= 0 && i < g_tag_count) ? g_tags[i].id : nullptr;
    }
    return (i == 0) ? "work" : (i == 1 ? "life" : nullptr);
}
static const char* TagPickName(int i) {
    if (g_tag_count > 0) {
        return (i >= 0 && i < g_tag_count) ? g_tags[i].name : nullptr;
    }
    return (i == 0) ? "工作" : (i == 1 ? "生活" : nullptr);
}
static int TagPickIndexOf(const char* id) {
    int n = TagPickCount();
    for (int i = 0; i < n; i++) {
        const char* v = TagPickId(i);
        if (v && strcmp(v, id) == 0) return i;
    }
    return 0;
}

// ---------- 建屏 ----------
// ---------- 底部那一行：默认「后台 <IP>」，选中任务时变这条任务的备注 ----------
static char g_note_buf[600];

static void NoteLineApply(const char* txt, uint32_t color) {
    if (g_ip_label == nullptr || g_note_box == nullptr) {
        return;
    }
    lv_label_set_text(g_ip_label, txt ? txt : "");
    lv_obj_set_style_text_color(g_ip_label, lv_color_hex(color), 0);
    lv_obj_align(g_ip_label, LV_ALIGN_LEFT_MID, 0, 0);
    // 标签本身是 LV_SIZE_CONTENT，排一次版后它的宽度就是文本宽度，
    // 这样不用去碰 LVGL 的文本度量接口（v8/v9 名字不一样）
    lv_obj_update_layout(g_note_box);
    int boxw = lv_obj_get_width(g_note_box);
    if (boxw <= 0) {
        boxw = 228;
    }
    g_note_w = (int)lv_obj_get_width(g_ip_label);
    g_note_off = 0;
    g_note_scroll = g_note_w > boxw;
    g_note_t0 = lv_tick_get();
    // 短的居中，长的从最左边起步再滚
    int x = g_note_scroll ? 0 : (boxw - g_note_w) / 2;
    if (x < 0) {
        x = 0;
    }
    lv_obj_set_x(g_ip_label, x);
}

void NoteLineShowIp() {
    char line[40];
    if (g_ip[0] && strcmp(g_ip, "0.0.0.0") != 0 && strcmp(g_ip, "--") != 0) {
        snprintf(line, sizeof(line), "后台 %s", g_ip);
    } else {
        snprintf(line, sizeof(line), "后台 未联网");
    }
    NoteLineApply(line, Pal()->dim);
}

// 选中第 i 条：有备注就显示备注，没备注留空（不再退回后台地址，避免误读成这条的说明）
void NoteLineShowTask(int i) {
    if (i < 0 || i >= g_count) {
        return;
    }
    const RowData& r = g_rows[i];
    const char* bare = strrchr(r.id, '|');
    bare = bare ? bare + 1 : r.id;
    g_note_buf[0] = 0;
    NoteLookup(bare, g_note_buf, sizeof(g_note_buf));
    // 颜色跟任务类型走：例行蓝、临时橙，和左边时间列一致
    NoteLineApply(g_note_buf, r.kind ? Pal()->temp : Pal()->routine);
}

// 列表页底部那一行：和今天页同一套跑马灯，只是换成列表选中的条目
static void ListNoteApply(const char* txt, uint32_t color) {
    if (g_list_note_label == nullptr || g_list_note_box == nullptr) {
        return;
    }
    lv_label_set_text(g_list_note_label, txt ? txt : "");
    lv_obj_set_style_text_color(g_list_note_label, lv_color_hex(color), 0);
    lv_obj_align(g_list_note_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_update_layout(g_list_note_box);
    int boxw = lv_obj_get_width(g_list_note_box);
    if (boxw <= 0) {
        boxw = 228;
    }
    g_lnote_w = (int)lv_obj_get_width(g_list_note_label);
    g_lnote_off = 0;
    g_lnote_scroll = g_lnote_w > boxw;
    g_lnote_t0 = lv_tick_get();
    int x = g_lnote_scroll ? 0 : (boxw - g_lnote_w) / 2;
    if (x < 0) {
        x = 0;
    }
    lv_obj_set_x(g_list_note_label, x);
}

// 列表页选中第 i 条：有备注显示备注，没有就留空
static void ListNoteShowSel(int i) {
    if (i < 0 || i >= g_count) {
        ListNoteApply("", Pal()->dim);
        return;
    }
    const RowData& r = g_rows[i];
    const char* bare = strrchr(r.id, '|');
    bare = bare ? bare + 1 : r.id;
    g_lnote_buf[0] = 0;
    NoteLookup(bare, g_lnote_buf, sizeof(g_lnote_buf));
    ListNoteApply(g_lnote_buf, r.kind ? Pal()->temp : Pal()->routine);
}

// 60ms 一格、每格 2px：先停 2 秒，再从右往左滚，滚完整段回到起点重新停
static void NoteMarqueeTick(lv_timer_t* t) {
    (void)t;
    // 列表页那条备注也要滚：同一套节奏，只是换成自己的标签和状态
    if (g_page == kPageList) {
        if (!g_lnote_scroll || g_list_note_label == nullptr || g_list_note_box == nullptr) {
            return;
        }
        uint32_t nowl = lv_tick_get();
        if (nowl - g_lnote_t0 < 2000) {
            return;
        }
        int boxl = lv_obj_get_width(g_list_note_box);
        if (boxl <= 0) {
            boxl = 228;
        }
        int maxl = g_lnote_w - boxl / 2;
        if (maxl <= 0) {
            g_lnote_scroll = false;
            return;
        }
        g_lnote_off += 3;
        if (g_lnote_off >= maxl) {
            g_lnote_off = 0;
            g_lnote_t0 = nowl;
        }
        lv_obj_set_x(g_list_note_label, -g_lnote_off);
        return;
    }
    if (!g_note_scroll || g_page != kPageToday || g_ip_label == nullptr) {
        return;
    }
    uint32_t now = lv_tick_get();
    if (now - g_note_t0 < 2000) {
        return;
    }
    int boxw = g_note_box ? lv_obj_get_width(g_note_box) : 228;
    if (boxw <= 0) {
        boxw = 228;
    }
    // 尾部留半屏空白再回卷：最后几个字要一路走到屏幕中线，看完才闪回；
    // 20px 的旧值等于字刚到右边就跳回去，末尾看不清
    int max_off = g_note_w - boxw / 2;
    if (max_off <= 0) {
        g_note_scroll = false;
        return;
    }
    g_note_off += 3;   // 实测 2px/60ms 偏慢，改 3px（约 45px/s）
    if (g_note_off >= max_off) {
        g_note_off = 0;
        g_note_t0 = now;
    }
    lv_obj_set_x(g_ip_label, -g_note_off);
}

// 顶栏日期行的唯一绘制入口：建屏、Refresh、分钟跳变都走这里，
// 避免今日页被释放后重建时只写了 BuildToday 里的 "--" 占位符。
static void RenderDateHead() {
    if (g_date == nullptr) {
        return;
    }
    struct tm view_tm;
    GetCst(&view_tm);
    char view_key[16];
    strftime(view_key, sizeof(view_key), "%Y-%m-%d", &view_tm);

    struct tm now_tm;
    GetNowCst(&now_tm);
    char today_key[16];
    strftime(today_key, sizeof(today_key), "%Y-%m-%d", &now_tm);
    g_view_today = (strcmp(view_key, today_key) == 0);

    char buf[48];
    FormatDateOnly(buf, sizeof(buf));
    lv_label_set_text(g_date, buf);
    if (g_clock != nullptr) {
        if (g_view_today) {
            char cb[16];
            snprintf(cb, sizeof(cb), "%02d:%02d", now_tm.tm_hour, now_tm.tm_min);
            lv_label_set_text(g_clock, cb);
        } else {
            lv_label_set_text(g_clock, "");
        }
    }
}

void BuildToday() {
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageToday] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageToday], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageToday], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageToday], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageToday], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageToday], 0, 0);
    lv_obj_clear_flag(g_scr[kPageToday], LV_OBJ_FLAG_SCROLLABLE);

    // 顶栏左起：「Wi-Fi · 日期 时钟 · 电量」。日期用正文字号，时钟小一号跟着走
    g_head = lv_obj_create(g_scr[kPageToday]);
    lv_obj_remove_style_all(g_head);
    lv_obj_set_size(g_head, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(g_head, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(g_head, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(g_head, 4, 0);
    lv_obj_clear_flag(g_head, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(g_head, LV_ALIGN_TOP_LEFT, 36, 2);

    g_date = lv_label_create(g_head);
    lv_obj_set_style_radius(g_date, 4, 0);
    lv_label_set_text(g_date, "--");

    // 时钟单独一个 12px 小标签，跟在日期后面（不塞进日期串，否则 20px 会把整行撑爆）
    g_clock = lv_label_create(g_head);
    lv_obj_set_style_text_font(g_clock, &lv_font_montserrat_12, 0);
    lv_label_set_text(g_clock, "");

    // 建屏即绘制真实日期，不能把 "--" 占位符留到 LoadPage 的 RenderRows 之后。
    RenderDateHead();
    for (int i = 0; i < kMaxRows; i++) {
        g_row[i] = lv_obj_create(g_scr[kPageToday]);
        lv_obj_set_size(g_row[i], 228, 34);
        lv_obj_align(g_row[i], LV_ALIGN_TOP_LEFT, 6, 32 + i * 36);
        lv_obj_set_style_radius(g_row[i], 4, 0);
        lv_obj_set_style_border_width(g_row[i], 0, 0);
        lv_obj_set_style_pad_all(g_row[i], 0, 0);
        lv_obj_set_style_bg_opa(g_row[i], LV_OPA_TRANSP, 0);
        lv_obj_clear_flag(g_row[i], LV_OBJ_FLAG_SCROLLABLE);

        // 左侧标签色条
        g_row_bar[i] = lv_obj_create(g_row[i]);
        lv_obj_set_size(g_row_bar[i], 4, 16);
        lv_obj_align(g_row_bar[i], LV_ALIGN_LEFT_MID, 6, 0);
        lv_obj_set_style_radius(g_row_bar[i], 2, 0);
        lv_obj_set_style_border_width(g_row_bar[i], 0, 0);
        lv_obj_set_style_pad_all(g_row_bar[i], 0, 0);
        lv_obj_set_style_bg_opa(g_row_bar[i], LV_OPA_COVER, 0);

        g_row_time[i] = lv_label_create(g_row[i]);
        lv_obj_align(g_row_time[i], LV_ALIGN_LEFT_MID, 16, 0);
        lv_obj_set_width(g_row_time[i], 56);
        lv_label_set_long_mode(g_row_time[i], LV_LABEL_LONG_CLIP);
        lv_label_set_text(g_row_time[i], "");

        g_row_title[i] = lv_label_create(g_row[i]);
        lv_obj_align(g_row_title[i], LV_ALIGN_LEFT_MID, 76, 0);
        lv_obj_set_width(g_row_title[i], 136);
        lv_label_set_long_mode(g_row_title[i], LV_LABEL_LONG_CLIP);
        lv_label_set_text(g_row_title[i], "");

        // 完成标记：右侧小圆点
        g_row_dot[i] = lv_obj_create(g_row[i]);
        lv_obj_set_size(g_row_dot[i], 7, 7);
        lv_obj_align(g_row_dot[i], LV_ALIGN_RIGHT_MID, -8, 0);
        lv_obj_set_style_radius(g_row_dot[i], LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_border_width(g_row_dot[i], 0, 0);
        lv_obj_set_style_pad_all(g_row_dot[i], 0, 0);
        lv_obj_add_flag(g_row_dot[i], LV_OBJ_FLAG_HIDDEN);
    }

    // 列表下方的固定入口
    g_setting_row = lv_obj_create(g_scr[kPageToday]);
    lv_obj_set_size(g_setting_row, 228, 30);
    lv_obj_align(g_setting_row, LV_ALIGN_TOP_LEFT, 6, 214);
    lv_obj_set_style_radius(g_setting_row, 4, 0);
    lv_obj_set_style_border_width(g_setting_row, 0, 0);
    lv_obj_set_style_pad_all(g_setting_row, 0, 0);
    lv_obj_set_style_bg_opa(g_setting_row, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(g_setting_row, LV_OBJ_FLAG_SCROLLABLE);
    {
        g_setting_label = lv_label_create(g_setting_row);
        lv_obj_align(g_setting_label, LV_ALIGN_CENTER, 0, 0);
        lv_label_set_text(g_setting_label, "设置");
    }

    g_empty = lv_label_create(g_scr[kPageToday]);
    lv_obj_align(g_empty, LV_ALIGN_TOP_MID, 0, 100);
    lv_obj_set_style_text_color(g_empty, lv_color_hex(p->dim), 0);
    lv_label_set_text(g_empty, "今天没有安排");
    lv_obj_add_flag(g_empty, LV_OBJ_FLAG_HIDDEN);

    // 离线提示：AI-first 之后不再用 STT 猜任务；没有网络就直接拦住唤醒。
    // 复用今日页承载，避免新增一个整屏页面。
    g_offline_box = lv_obj_create(g_scr[kPageToday]);
    lv_obj_set_size(g_offline_box, 280, 104);
    lv_obj_align(g_offline_box, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_radius(g_offline_box, 10, 0);
    lv_obj_set_style_bg_color(g_offline_box, lv_color_hex(p->sel), 0);
    lv_obj_set_style_bg_opa(g_offline_box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_offline_box, 1, 0);
    lv_obj_set_style_border_color(g_offline_box, lv_color_hex(p->accent), 0);
    lv_obj_set_style_pad_all(g_offline_box, 8, 0);
    lv_obj_clear_flag(g_offline_box, LV_OBJ_FLAG_SCROLLABLE);
    g_offline_label = lv_label_create(g_offline_box);
    lv_obj_set_width(g_offline_label, 258);
    lv_label_set_long_mode(g_offline_label, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(g_offline_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(g_offline_label, lv_color_hex(p->text), 0);
    lv_label_set_text(g_offline_label, "当前无网络\n无法使用 AI 对话\n短按 OK 返回");
    lv_obj_center(g_offline_label);
    lv_obj_add_flag(g_offline_box, LV_OBJ_FLAG_HIDDEN);

    // 「设置」下面常驻一行后台地址：不掏出手机找 IP，抬头就能看到
    // 下面这一行是双用途：没选任务时显示后台地址，选中任务时改成这条的备注。
    // 外面套一层 228x22 的裁剪框，长备注才能在里面滚而不糊到屏幕边上
    g_note_box = lv_obj_create(g_scr[kPageToday]);
    lv_obj_set_size(g_note_box, 228, 22);
    lv_obj_align(g_note_box, LV_ALIGN_TOP_LEFT, 6, 246);
    lv_obj_set_style_radius(g_note_box, 0, 0);
    lv_obj_set_style_border_width(g_note_box, 0, 0);
    lv_obj_set_style_pad_all(g_note_box, 0, 0);
    lv_obj_set_style_bg_opa(g_note_box, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(g_note_box, LV_OBJ_FLAG_SCROLLABLE);

    g_ip_label = lv_label_create(g_note_box);
    lv_obj_align(g_ip_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_text_color(g_ip_label, lv_color_hex(p->dim), 0);
    lv_label_set_text(g_ip_label, "");

    if (g_note_timer == nullptr) {
        g_note_timer = lv_timer_create(NoteMarqueeTick, 60, nullptr);
    }

    // 顶栏两侧：左边 Wi-Fi，右边电池 + 百分比，图标用 20px 字号，比原先的 14px 显眼一档
    g_wifi = lv_label_create(g_scr[kPageToday]);
    lv_obj_set_style_text_font(g_wifi, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(g_wifi, lv_color_hex(p->dim), 0);
    lv_label_set_text(g_wifi, LV_SYMBOL_WIFI);
    lv_obj_align(g_wifi, LV_ALIGN_TOP_LEFT, 11, 7);

    // 电池和百分比横排成一个整体，右锚对齐；用容器是为了两者随数字宽度自己贴齐右边
    g_batbox = lv_obj_create(g_scr[kPageToday]);
    lv_obj_remove_style_all(g_batbox);
    lv_obj_set_size(g_batbox, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(g_batbox, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(g_batbox, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(g_batbox, 2, 0);
    lv_obj_clear_flag(g_batbox, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(g_batbox, LV_ALIGN_TOP_RIGHT, -8, 6);

    g_bat = lv_label_create(g_batbox);
    lv_obj_set_style_text_font(g_bat, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(g_bat, lv_color_hex(p->dim), 0);
    lv_label_set_text(g_bat, LV_SYMBOL_BATTERY_FULL);

    g_bat_pct = lv_label_create(g_batbox);
    lv_obj_set_style_text_font(g_bat_pct, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_bat_pct, lv_color_hex(p->dim), 0);
    // 固定 36px「100%」也放得下，数字位数变化时整块不会左右跳、也不会挤到左边日期
    lv_obj_set_width(g_bat_pct, 36);
    lv_obj_set_style_text_align(g_bat_pct, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(g_bat_pct, LV_LABEL_LONG_CLIP);
    lv_label_set_text(g_bat_pct, "--");

    g_tip[kPageToday] = lv_label_create(g_scr[kPageToday]);
    lv_obj_align(g_tip[kPageToday], LV_ALIGN_BOTTOM_MID, 0, -6);
    lv_obj_set_style_text_color(g_tip[kPageToday], lv_color_hex(p->dim), 0);
    // 只留这一句，单行放下，别折行盖住上面的内容
    lv_obj_set_width(g_tip[kPageToday], LV_SIZE_CONTENT);
    lv_label_set_long_mode(g_tip[kPageToday], LV_LABEL_LONG_CLIP);
    lv_label_set_text(g_tip[kPageToday], "长按OK激活AI对话");

    // 今日页被释放后重建时，顶栏电量标签也是 "--" 初始值；这里顺手按真实电量刷一次，
    // 否则从设置/确认页返回会看到日期正常但电量仍是占位符。
    UpdateStatusLine();
}

void BuildSettings() {
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageSettings] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageSettings], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageSettings], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageSettings], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageSettings], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageSettings], 0, 0);
    lv_obj_clear_flag(g_scr[kPageSettings], LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* title = lv_label_create(g_scr[kPageSettings]);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 10, 8);
    lv_label_set_text(title, "设置");

    static const char* kNames[kSetCount] = {"亮度", "音量", "息屏", "主题", "WiFi", "离线模式", "关于喵务", "返回"};
    for (int i = 0; i < kSetCount; i++) {
        g_set_row[i] = lv_obj_create(g_scr[kPageSettings]);
        lv_obj_set_size(g_set_row[i], 228, 32);
        lv_obj_align(g_set_row[i], LV_ALIGN_TOP_LEFT, 6, 40 + i * 34);
        lv_obj_set_style_radius(g_set_row[i], 4, 0);
        lv_obj_set_style_border_width(g_set_row[i], 0, 0);
        lv_obj_set_style_pad_all(g_set_row[i], 0, 0);
        lv_obj_set_style_bg_opa(g_set_row[i], LV_OPA_TRANSP, 0);
        lv_obj_clear_flag(g_set_row[i], LV_OBJ_FLAG_SCROLLABLE);

        g_set_name[i] = lv_label_create(g_set_row[i]);
        lv_obj_align(g_set_name[i], LV_ALIGN_LEFT_MID, 12, 0);
        lv_label_set_text(g_set_name[i], kNames[i]);

        g_set_val[i] = lv_label_create(g_set_row[i]);
        lv_obj_align(g_set_val[i], LV_ALIGN_RIGHT_MID, -12, 0);
        lv_label_set_text(g_set_val[i], "");
    }

    // 菜单项已经占满全屏，设置页不再创建底部提示，避免最后一行被遮挡。
}

void BuildAbout() {
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageAbout] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageAbout], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageAbout], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageAbout], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageAbout], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageAbout], 0, 0);
    lv_obj_clear_flag(g_scr[kPageAbout], LV_OBJ_FLAG_SCROLLABLE);

    // 定稿图标：肥爪掌心勾
    lv_obj_t* icon = lv_image_create(g_scr[kPageAbout]);
    lv_image_set_src(icon, &claw_icon);
    lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 6);

    for (int i = 0; i < 5; i++) {
        g_about_line[i] = lv_label_create(g_scr[kPageAbout]);
        lv_obj_align(g_about_line[i], LV_ALIGN_TOP_MID, 0, 0);
        lv_label_set_text(g_about_line[i], "");
    }
    lv_obj_align(g_about_line[0], LV_ALIGN_TOP_MID, 0, 84);
    lv_obj_align(g_about_line[1], LV_ALIGN_TOP_MID, 0, 116);
    lv_obj_align(g_about_line[2], LV_ALIGN_TOP_MID, 0, 148);
    lv_obj_align(g_about_line[3], LV_ALIGN_TOP_MID, 0, 180);
    lv_obj_align(g_about_line[4], LV_ALIGN_TOP_MID, 0, 212);

    g_tip[kPageAbout] = lv_label_create(g_scr[kPageAbout]);
    lv_obj_align(g_tip[kPageAbout], LV_ALIGN_BOTTOM_MID, 0, -8);
    lv_obj_set_style_text_color(g_tip[kPageAbout], lv_color_hex(p->dim), 0);
    lv_label_set_text(g_tip[kPageAbout], "任意键返回");
    lv_obj_add_flag(g_tip[kPageAbout], LV_OBJ_FLAG_HIDDEN);   // 这页不要底部提示了
}

// ---------- 语音待确认 ----------
// 待确认任务统一由 PendingQueue 持有。页面只读快照，MCP 入口只 push，
// 提交成功由 Advance() 推进队首；不再让页面回调直接改数组。
static constexpr int kPendingQueueMax = 6;

struct PendingItem {
    char title[80];
    char date[16];
    char time[8];
    char tag[24];  // 标签 id；语音创建时用上次标签/第一个标签预选，确认页可改
    int repeat;
    int lead;
    int is_dup;   // 1=这条在计划里已存在，轮到它时只弹重复提示，不落库
};

struct PendingQueue {
    bool active = false;
    char title[80] = {};
    char date[16] = {};
    char time[8] = {};
    char tag[24] = {};
    int sel = 0;        // 0 存为临时 / 1 存为例行 / 2 提醒 / 3 标签 / 4 取消
    int lead = 0;       // 提前几分钟，-1 表示不提醒
    int repeat = 0;     // 0 不重复 / 1 每天 / 2 工作日 / 3 每周 / 4 每月
    int batch_index = 1;
    int batch_total = 1;
    bool dup_notice = false;
    bool dup_has_next = false;
    bool voice_batch_any = false;
    PendingItem items[kPendingQueueMax] = {};
    int count = 0;

    // 只负责把解析好的任务放进队列；是否显示由主循环的 Show 决定。
    bool Push(const char* t, const char* d, const char* tm, int rep, int ld, int dup,
              const char* tg = nullptr) {
        if (count >= kPendingQueueMax) {
            return false;
        }
        PendingItem& it = items[count++];
        memset(&it, 0, sizeof(it));
        snprintf(it.title, sizeof(it.title), "%s", t);
        snprintf(it.date, sizeof(it.date), "%s", d);
        snprintf(it.time, sizeof(it.time), "%s", tm);
        if (tg != nullptr) {
            snprintf(it.tag, sizeof(it.tag), "%s", tg);
        }
        it.repeat = rep;
        it.lead = ld;
        it.is_dup = dup;
        return true;
    }

    // 把队首抬成活动项。只做数据推进，不碰 LVGL 控件。
    bool Advance() {
        if (count <= 0) {
            return false;
        }
        PendingItem it = items[0];
        for (int i = 1; i < count; i++) {
            items[i - 1] = items[i];
        }
        count--;
        snprintf(title, sizeof(title), "%s", it.title);
        snprintf(date, sizeof(date), "%s", it.date);
        snprintf(time, sizeof(time), "%s", it.time);
        snprintf(tag, sizeof(tag), "%s", it.tag);
        lead = it.lead;
        repeat = it.repeat;
        // 初始高亮跟着频率走：说了"每天"就停在「存为例行」
        sel = (it.repeat > 0) ? 1 : 0;
        active = (it.is_dup == 0);
        dup_notice = (it.is_dup != 0);
        dup_has_next = (count > 0);
        if (batch_index < batch_total) {
            batch_index++;
        }
        return true;
    }

    void Clear() {
        count = 0;
        active = false;
        dup_notice = false;
        dup_has_next = false;
        voice_batch_any = false;
        batch_index = 1;
        batch_total = 1;
        sel = 0;
        tag[0] = 0;
    }
};

static PendingQueue g_queue;

// 兼容旧代码的只读/受限别名；迁移期间所有引用都指向同一个 PendingQueue。
static bool& g_pending = g_queue.active;
static char (&g_pending_title)[80] = g_queue.title;
static char (&g_pending_date)[16] = g_queue.date;
static char (&g_pending_time)[8] = g_queue.time;
static char (&g_pending_tag)[24] = g_queue.tag;
static int& g_pending_sel = g_queue.sel;
static int& g_pending_lead = g_queue.lead;
static int& g_pending_repeat = g_queue.repeat;
static int& g_batch_index = g_queue.batch_index;
static int& g_batch_total = g_queue.batch_total;
static PendingItem (&g_pq)[kPendingQueueMax] = g_queue.items;
static int& g_pq_n = g_queue.count;
static bool& g_dup_notice = g_queue.dup_notice;
static bool& g_dup_has_next = g_queue.dup_has_next;
static bool& g_voice_batch_any = g_queue.voice_batch_any;

static lv_obj_t* g_cf_head = nullptr;
static lv_obj_t* g_cf_title = nullptr;
static lv_obj_t* g_cf_when = nullptr;
static lv_obj_t* g_cf_opt[5] = {};
static lv_obj_t* g_cf_opt_label[5] = {};
static lv_obj_t* g_cf_tip = nullptr;
static lv_obj_t* g_dup_box = nullptr;
static lv_obj_t* g_dup_title = nullptr;
static lv_obj_t* g_dup_text = nullptr;
static lv_obj_t* g_dup_hint = nullptr;

// 标签弹层：复用确认页上的对象，不再单独建一个屏。
// 6 个标签 + 1 个返回，避免和确认页同时存在时把内存峰值顶高。
static bool g_tag_pick = false;
static int g_tag_pick_sel = 0;
static int g_tag_pick_back_sel = 3;
static lv_obj_t* g_tag_box = nullptr;
static lv_obj_t* g_tag_title = nullptr;
static lv_obj_t* g_tag_row[7] = {};
static lv_obj_t* g_tag_row_label[7] = {};

void MiaowuDebugPending(char* out, size_t n) {
    snprintf(out, n,
             "\"pending\":%d,\"pq\":%d,\"dup\":%d,\"owner\":%d,\"busy\":%d,"
             "\"lt\":\"%s\",\"ptag\":\"%s\"",
             g_pending ? 1 : 0, g_pq_n, g_dup_notice ? 1 : 0, g_ui_owner,
             g_commit_busy ? 1 : 0, g_last_tag, g_pending_tag);
}

void BuildConfirm() {
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageConfirm] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageConfirm], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageConfirm], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageConfirm], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageConfirm], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageConfirm], 0, 0);
    lv_obj_clear_flag(g_scr[kPageConfirm], LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* head = lv_label_create(g_scr[kPageConfirm]);
    g_cf_head = head;
    lv_obj_align(head, LV_ALIGN_TOP_MID, 0, 10);
    lv_label_set_text(head, "要记这件事吗");

    g_cf_title = lv_label_create(g_scr[kPageConfirm]);
    lv_obj_set_width(g_cf_title, 214);
    lv_obj_set_style_text_align(g_cf_title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_cf_title, LV_LABEL_LONG_WRAP);
    lv_label_set_text(g_cf_title, "");
    lv_obj_align(g_cf_title, LV_ALIGN_TOP_MID, 0, 48);

    g_cf_when = lv_label_create(g_scr[kPageConfirm]);
    lv_obj_align(g_cf_when, LV_ALIGN_TOP_MID, 0, 100);
    lv_label_set_text(g_cf_when, "");

    static const char* kOpt[5] = {"存为临时", "存为例行", "提醒：准点", "标签：工作", "取消"};
    for (int i = 0; i < 5; i++) {
        g_cf_opt[i] = lv_obj_create(g_scr[kPageConfirm]);
        lv_obj_set_size(g_cf_opt[i], 200, 30);
        lv_obj_align(g_cf_opt[i], LV_ALIGN_TOP_MID, 0, 134 + i * 34);
        lv_obj_set_style_radius(g_cf_opt[i], 4, 0);
        lv_obj_set_style_border_width(g_cf_opt[i], 0, 0);
        lv_obj_set_style_pad_all(g_cf_opt[i], 0, 0);
        lv_obj_set_style_bg_opa(g_cf_opt[i], LV_OPA_TRANSP, 0);
        lv_obj_clear_flag(g_cf_opt[i], LV_OBJ_FLAG_SCROLLABLE);

        g_cf_opt_label[i] = lv_label_create(g_cf_opt[i]);
        lv_obj_align(g_cf_opt_label[i], LV_ALIGN_CENTER, 0, 0);
        lv_label_set_text(g_cf_opt_label[i], kOpt[i]);
    }

    g_cf_tip = lv_label_create(g_scr[kPageConfirm]);
    lv_obj_align(g_cf_tip, LV_ALIGN_BOTTOM_MID, 0, -6);
    lv_label_set_text(g_cf_tip, "OK 确认 · 长按改");
    lv_obj_add_flag(g_cf_tip, LV_OBJ_FLAG_HIDDEN);   // 这页不要底部提示了

    // 重复任务弹窗：只提示「已经在计划里」，不再给删除选项
    g_dup_box = lv_obj_create(g_scr[kPageConfirm]);
    lv_obj_set_size(g_dup_box, 220, 128);
    lv_obj_align(g_dup_box, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(g_dup_box, lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_dup_box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_dup_box, 2, 0);
    lv_obj_set_style_border_color(g_dup_box, lv_color_hex(p->accent), 0);
    lv_obj_set_style_radius(g_dup_box, 8, 0);
    lv_obj_set_style_pad_all(g_dup_box, 8, 0);
    lv_obj_clear_flag(g_dup_box, LV_OBJ_FLAG_SCROLLABLE);

    g_dup_title = lv_label_create(g_dup_box);
    lv_obj_align(g_dup_title, LV_ALIGN_TOP_MID, 0, 0);
    lv_label_set_text(g_dup_title, "计划里已有这条，已跳过");
    lv_obj_set_style_text_color(g_dup_title, lv_color_hex(p->accent), 0);

    g_dup_text = lv_label_create(g_dup_box);
    lv_obj_set_width(g_dup_text, 196);
    lv_obj_align(g_dup_text, LV_ALIGN_TOP_MID, 0, 24);
    lv_obj_set_style_text_align(g_dup_text, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_dup_text, LV_LABEL_LONG_WRAP);
    lv_label_set_text(g_dup_text, "");
    lv_obj_set_style_text_color(g_dup_text, lv_color_hex(p->text), 0);

    g_dup_hint = lv_label_create(g_dup_box);
    lv_obj_align(g_dup_hint, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_label_set_text(g_dup_hint, "OK 返回对话 · 长按回今日");
    lv_obj_set_style_text_color(g_dup_hint, lv_color_hex(p->dim), 0);

    lv_obj_add_flag(g_dup_box, LV_OBJ_FLAG_HIDDEN);

    // 标签选择弹层：6 个已有标签 + 返回，全部建在确认页里，只做隐藏/显示。
    g_tag_box = lv_obj_create(g_scr[kPageConfirm]);
    lv_obj_set_size(g_tag_box, 220, 240);
    lv_obj_align(g_tag_box, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(g_tag_box, lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_tag_box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_tag_box, 2, 0);
    lv_obj_set_style_border_color(g_tag_box, lv_color_hex(p->accent), 0);
    lv_obj_set_style_radius(g_tag_box, 8, 0);
    lv_obj_set_style_pad_all(g_tag_box, 6, 0);
    lv_obj_clear_flag(g_tag_box, LV_OBJ_FLAG_SCROLLABLE);

    g_tag_title = lv_label_create(g_tag_box);
    lv_obj_align(g_tag_title, LV_ALIGN_TOP_MID, 0, 0);
    lv_label_set_text(g_tag_title, "选择标签");
    lv_obj_set_style_text_color(g_tag_title, lv_color_hex(p->accent), 0);

    for (int i = 0; i < 7; i++) {
        g_tag_row[i] = lv_obj_create(g_tag_box);
        lv_obj_set_size(g_tag_row[i], 196, 26);
        lv_obj_align(g_tag_row[i], LV_ALIGN_TOP_MID, 0, 26 + i * 28);
        lv_obj_set_style_radius(g_tag_row[i], 4, 0);
        lv_obj_set_style_border_width(g_tag_row[i], 0, 0);
        lv_obj_set_style_pad_all(g_tag_row[i], 0, 0);
        lv_obj_set_style_bg_opa(g_tag_row[i], LV_OPA_TRANSP, 0);
        lv_obj_clear_flag(g_tag_row[i], LV_OBJ_FLAG_SCROLLABLE);
        g_tag_row_label[i] = lv_label_create(g_tag_row[i]);
        lv_obj_align(g_tag_row_label[i], LV_ALIGN_CENTER, 0, 0);
        lv_label_set_text(g_tag_row_label[i], "");
    }
    lv_obj_add_flag(g_tag_box, LV_OBJ_FLAG_HIDDEN);
}

// 同一批待确认里，同一天同一时间有几条。只在确认页做一个非阻断提示：
// 一次说三条 11 点是合法场景，不能因此拦住用户，但要让用户看见。
static int PendingSameSlotCount() {
    int n = g_pending ? 1 : 0;
    for (int i = 0; i < g_queue.count; i++) {
        if (g_queue.items[i].is_dup) {
            continue;
        }
        if (strcmp(g_queue.items[i].date, g_queue.date) == 0 &&
            strcmp(g_queue.items[i].time, g_queue.time) == 0) {
            n++;
        }
    }
    return n;
}

void RenderConfirm();

static void RenderTagPicker() {
    if (g_tag_box == nullptr) {
        return;
    }
    const Palette* p = Pal();
    int n = TagPickCount();
    int total = n + 1;   // 最后一行是返回
    if (g_tag_pick_sel < 0) g_tag_pick_sel = 0;
    if (g_tag_pick_sel >= total) g_tag_pick_sel = total - 1;

    lv_obj_clear_flag(g_tag_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_text_color(g_tag_title, lv_color_hex(p->accent), 0);

    for (int i = 0; i < 7; i++) {
        bool vis = (i < total);
        if (!vis) {
            lv_obj_add_flag(g_tag_row[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_clear_flag(g_tag_row[i], LV_OBJ_FLAG_HIDDEN);
        bool sel = (i == g_tag_pick_sel);
        lv_obj_set_style_bg_opa(g_tag_row[i], sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_color(g_tag_row[i], lv_color_hex(p->sel), 0);

        char txt[32];
        if (i < n) {
            const char* id = TagPickId(i);
            const char* name = TagPickName(i);
            bool cur = (id != nullptr && strcmp(id, g_pending_tag) == 0);
            snprintf(txt, sizeof(txt), "%s%s", name ? name : "未命名", cur ? "  · 当前" : "");
        } else {
            snprintf(txt, sizeof(txt), "返回");
        }
        lv_label_set_text(g_tag_row_label[i], txt);
        uint32_t c = (i == n) ? p->temp : p->text;
        if (i < n) {
            const char* id = TagPickId(i);
            if (id != nullptr && TagColor(id) != 0) {
                c = p->text;
            }
        }
        lv_obj_set_style_text_color(g_tag_row_label[i], lv_color_hex(c), 0);
    }
}

static void OpenTagPicker() {
    if (!g_pending) {
        return;
    }
    g_tag_pick = true;
    g_tag_pick_back_sel = g_pending_sel;
    g_tag_pick_sel = TagPickIndexOf(g_pending_tag);
    ESP_LOGW(TAG, "tag picker open: count=%d sel=%d tag=%s", TagPickCount(), g_tag_pick_sel,
             g_pending_tag);
    RenderTagPicker();
}

static void CloseTagPicker(bool apply) {
    g_tag_pick = false;
    if (g_tag_box != nullptr) {
        lv_obj_add_flag(g_tag_box, LV_OBJ_FLAG_HIDDEN);
    }
    if (apply) {
        int n = TagPickCount();
        if (g_tag_pick_sel >= 0 && g_tag_pick_sel < n) {
            const char* id = TagPickId(g_tag_pick_sel);
            if (id != nullptr) {
                snprintf(g_pending_tag, sizeof(g_pending_tag), "%s", id);
                RememberLastTag(id);
                ESP_LOGW(TAG, "tag picker choose: %d -> %s", g_tag_pick_sel, g_pending_tag);
            }
        }
        // 选完标签回到「存为临时/例行」，再按一次 OK 就能落库
        g_pending_sel = (g_pending_repeat > 0) ? 1 : 0;
    } else {
        g_pending_sel = g_tag_pick_back_sel;
    }
    RenderConfirm();
}

void RenderConfirm() {
    if (g_scr[kPageConfirm] == nullptr) {
        return;
    }
    const Palette* p = Pal();
    lv_obj_set_style_bg_color(g_scr[kPageConfirm], lv_color_hex(p->bg), 0);
    lv_obj_set_style_text_color(g_scr[kPageConfirm], lv_color_hex(p->text), 0);

    if (g_tag_pick) {
        RenderTagPicker();
        return;
    }
    if (g_tag_box != nullptr) {
        lv_obj_add_flag(g_tag_box, LV_OBJ_FLAG_HIDDEN);
    }

    if (g_cf_head != nullptr && !g_del_confirm) {
        char head[40];
        if (g_batch_total > 1) {
            snprintf(head, sizeof(head), "第 %d/%d 条 · 要记吗", g_batch_index, g_batch_total);
        } else {
            snprintf(head, sizeof(head), "要记这件事吗");
        }
        lv_label_set_text(g_cf_head, head);
        lv_obj_set_style_text_color(g_cf_head, lv_color_hex(p->text), 0);
    }

    if (g_dup_notice) {
        if (g_dup_box != nullptr) {
            lv_obj_clear_flag(g_dup_box, LV_OBJ_FLAG_HIDDEN);
        }
        char txt[128];
        snprintf(txt, sizeof(txt), "%s\n%s %s", g_pending_title, g_pending_date,
                 g_pending_time[0] ? g_pending_time : "全天");
        if (g_dup_text != nullptr) {
            lv_label_set_text(g_dup_text, txt);
        }
        if (g_dup_hint != nullptr) {
            lv_label_set_text(g_dup_hint, g_dup_has_next
                                               ? "OK 继续下一条 · 长按回今日"
                                               : "OK 返回对话 · 长按回今日");
        }
        for (int i = 0; i < 5; i++) {
            if (g_cf_opt[i] != nullptr) {
                lv_obj_add_flag(g_cf_opt[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (g_cf_tip != nullptr) {
            lv_obj_add_flag(g_cf_tip, LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }
    if (g_dup_box != nullptr) {
        lv_obj_add_flag(g_dup_box, LV_OBJ_FLAG_HIDDEN);
    }

    if (g_del_confirm) {
        lv_label_set_text(g_cf_head, "删除任务？");
        lv_obj_set_style_text_color(g_cf_head, lv_color_hex(p->late), 0);
        lv_label_set_text(g_cf_title, g_del_title);
        lv_obj_set_style_text_color(g_cf_title, lv_color_hex(p->text), 0);

        char when[96];
        struct tm pt = {};
        pt.tm_hour = 12;
        pt.tm_isdst = -1;
        if (strptime(g_del_date, "%Y-%m-%d", &pt) != nullptr) {
            mktime(&pt);
            static const char* kWeek[] = {"周日", "周一", "周二", "周三",
                                          "周四", "周五", "周六"};
            int wd = (pt.tm_wday >= 0 && pt.tm_wday < 7) ? pt.tm_wday : 0;
            snprintf(when, sizeof(when), "%d月%d日 %s %s", pt.tm_mon + 1, pt.tm_mday, kWeek[wd],
                     g_del_time[0] ? g_del_time : "全天");
        } else {
            snprintf(when, sizeof(when), "%s %s", g_del_date, g_del_time);
        }
        lv_label_set_text(g_cf_when, when);
        lv_obj_set_style_text_color(g_cf_when, lv_color_hex(p->dim), 0);

        const char* opt[3];
        int n = 2;
        opt[0] = "取消";
        if (g_del_kind == 0) {
            opt[1] = "仅删这一天";
            opt[2] = "删除整条例行";
            n = 3;
        } else {
            opt[1] = "删除这条";
        }
        if (g_pending_sel >= n) g_pending_sel = 0;   // 默认取消，越界也回取消
        for (int i = 0; i < 5; i++) {
            bool vis = (i < n);
            if (vis) {
                lv_obj_clear_flag(g_cf_opt[i], LV_OBJ_FLAG_HIDDEN);
                lv_label_set_text(g_cf_opt_label[i], opt[i]);
            } else {
                lv_obj_add_flag(g_cf_opt[i], LV_OBJ_FLAG_HIDDEN);
            }
            bool sel = vis && (i == g_pending_sel);
            lv_obj_set_style_bg_opa(g_cf_opt[i], sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_color(g_cf_opt[i], lv_color_hex(p->sel), 0);
            uint32_t c = (i == 0) ? p->text : p->late;
            lv_obj_set_style_text_color(g_cf_opt_label[i], lv_color_hex(c), 0);
        }
        lv_obj_add_flag(g_cf_tip, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    lv_label_set_text(g_cf_head, "要记这件事吗");
    lv_obj_set_style_text_color(g_cf_head, lv_color_hex(p->text), 0);
    for (int i = 0; i < 5; i++) {
        lv_obj_clear_flag(g_cf_opt[i], LV_OBJ_FLAG_HIDDEN);
    }
    lv_label_set_text(g_cf_title, g_pending_title);
    lv_obj_set_style_text_color(g_cf_title, lv_color_hex(p->text), 0);

    // 日期转成人话，顺手把星期算出来
    char when[96];
    struct tm pt = {};
    pt.tm_hour = 12;
    pt.tm_isdst = -1;
    if (strptime(g_pending_date, "%Y-%m-%d", &pt) != nullptr) {
        mktime(&pt);
        static const char* kWeek[] = {"周日", "周一", "周二", "周三",
                                      "周四", "周五", "周六"};
        int wd = (pt.tm_wday >= 0 && pt.tm_wday < 7) ? pt.tm_wday : 0;
        char base[64];
        // 两行会压到下面的选项，240 宽里只放「日期 星期 时间」，重复规则交给选中项体现
        snprintf(base, sizeof(base), "%d月%d日 %s %s", pt.tm_mon + 1, pt.tm_mday, kWeek[wd],
                 g_pending_time[0] ? g_pending_time : "全天");
        // 同一批里还有同时间的任务：显示“同时间 N 条”，但不阻止确认
        int same = PendingSameSlotCount();
        if (same > 1) {
            snprintf(when, sizeof(when), "%s · 同时间%d条", base, same);
        } else {
            snprintf(when, sizeof(when), "%s", base);
        }
        // 重复规则不拼进这一行：240 宽放不下，靠下面高亮的「存为例行」体现
    } else {
        snprintf(when, sizeof(when), "%s  %s", g_pending_date,
                 g_pending_time[0] ? g_pending_time : "全天");
    }
    lv_label_set_text(g_cf_when, when);
    lv_obj_set_style_text_color(g_cf_when, lv_color_hex(p->dim), 0);

    for (int i = 0; i < 5; i++) {
        bool sel = (i == g_pending_sel);
        lv_obj_set_style_bg_opa(g_cf_opt[i], sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_color(g_cf_opt[i], lv_color_hex(p->sel), 0);
        uint32_t c = (i == 4) ? p->temp : p->text;
        lv_obj_set_style_text_color(g_cf_opt_label[i], lv_color_hex(c), 0);
    }

    // 标签那一项显示当前预选标签；名字后台改了，这里跟着变
    char tb[40];
    snprintf(tb, sizeof(tb), "标签：%.12s", TagDisplayName(g_pending_tag));
    lv_label_set_text(g_cf_opt_label[3], tb);

    // 提醒那一项按当前取值改文案
    char rb[40];
    if (g_pending_lead < 0) {
        snprintf(rb, sizeof(rb), "提醒：不提醒");
    } else if (g_pending_lead == 0) {
        snprintf(rb, sizeof(rb), "提醒：准点");
    } else {
        snprintf(rb, sizeof(rb), "提醒：提前%d分钟", g_pending_lead);
    }
    lv_label_set_text(g_cf_opt_label[2], rb);

    lv_obj_set_style_text_color(g_cf_tip, lv_color_hex(p->dim), 0);
}

// ---------- 数据 ----------
// 从 plan 文本里切出 "key":[ ... ] 这一段。
// 整份 plan 六七个 KB，整段 cJSON 解析在内存紧时会失败，
// 切成小段再解，峰值只有几百字节。
bool SliceArray(const std::string& text, const char* key, std::string& out) {
    std::string pat = std::string("\"") + key + "\"";
    size_t search = 0;
    while (true) {
        size_t k = text.find(pat, search);
        if (k == std::string::npos) {
            return false;
        }
        // 键名后面必须紧跟冒号再跟方括号，才算这个键的数组。
        // raw 里的条目自身也带 "date":"2026-11-12"，不校验冒号就会切错地方
        size_t p = k + pat.size();
        while (p < text.size() && (text[p] == ' ' || text[p] == '\t' ||
                                   text[p] == '\r' || text[p] == '\n')) {
            p++;
        }
        if (p >= text.size() || text[p] != ':') {
            search = k + pat.size();
            continue;
        }
        p++;
        while (p < text.size() && (text[p] == ' ' || text[p] == '\t' ||
                                   text[p] == '\r' || text[p] == '\n')) {
            p++;
        }
        // 数组和对象都要能取：days 是对象，只认 [ 的话永远切不出来，
        // 会一路错位到别处，把条目挂成数组下标
        char open = 0;
        if (p < text.size() && (text[p] == '[' || text[p] == '{')) {
            open = text[p];
        } else {
            search = k + pat.size();
            continue;
        }
        char close = (open == '[') ? ']' : '}';
        int depth = 0;
        bool in_str = false;
        bool esc = false;
        size_t lb = p;
        size_t i = lb;
        for (; i < text.size(); i++) {
            char c = text[i];
            if (in_str) {
                if (esc) {
                    esc = false;
                } else if (c == '\\') {
                    esc = true;
                } else if (c == '"') {
                    in_str = false;
                }
                continue;
            }
            if (c == '"') {
                in_str = true;
            } else if (c == open) {
                depth++;
            } else if (c == close) {
                depth--;
                if (depth == 0) {
                    break;
                }
            }
        }
        if (i >= text.size()) {
            return false;
        }
        out = text.substr(lb, i - lb + 1);
        return true;
    }
}

void ParseTags(cJSON* tags) {
    g_tag_count = 0;
    if (!tags || !cJSON_IsArray(tags)) {
        return;
    }
    for (cJSON* t = tags->child; t && g_tag_count < kMaxTags; t = t->next) {
        auto id = cJSON_GetObjectItem(t, "id");
        auto color = cJSON_GetObjectItem(t, "color");
        if (!id || !cJSON_IsString(id)) {
            continue;
        }
        TagEntry& e = g_tags[g_tag_count];
        memset(&e, 0, sizeof(e));
        snprintf(e.id, sizeof(e.id), "%s", id->valuestring);
        auto name = cJSON_GetObjectItem(t, "name");
        if (name && cJSON_IsString(name)) {
            snprintf(e.name, sizeof(e.name), "%s", name->valuestring);
        }
        e.color = (color && cJSON_IsString(color)) ? HexColor(color->valuestring) : 0;
        g_tag_count++;
    }
}

// 标签配色单独在 NVS 留一份：后台改过颜色、或某次 plan 只剩 days 时，
// 设备语音建任务也能马上用后台的色条，不会先退回内置色再等一次同步。
static void SaveTagsCache(const char* arr) {
    if (arr == nullptr || *arr == 0) {
        return;
    }
    // 先把内存里的颜色表换掉：整包 PUT 会把 tags 段裁掉，只存 NVS 的话
    // 这一次刷新仍然用旧颜色，要等重启才恢复
    cJSON* tags = cJSON_Parse(arr);
    if (tags) {
        ParseTags(tags);
        cJSON_Delete(tags);
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    if (nvs_set_str(h, "tags", arr) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

static void LoadTagsCache() {
    if (g_tag_count > 0) {
        return;   // plan 里的 tags 更新，优先
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t len = 0;
    if (nvs_get_str(h, "tags", nullptr, &len) == ESP_OK && len > 2 && len < 1024) {
        std::string arr;
        arr.resize(len);
        if (nvs_get_str(h, "tags", arr.data(), &len) == ESP_OK) {
            cJSON* tags = cJSON_Parse(arr.c_str());
            if (tags) {
                ParseTags(tags);
                cJSON_Delete(tags);
                ESP_LOGI(TAG, "tags cache loaded: %d", g_tag_count);
            }
        }
    }
    nvs_close(h);
}

void ParseToday() {
    PlanLock lock(g_plan_mu);
    std::string& plan = g_plan_cache;
    LoadPlanInto(plan);
    if (plan.empty()) {
        ESP_LOGW(TAG, "parse: plan storage empty");
        g_count = 0;
        g_tag_count = 0;
        return;
    }

    // 先把两个小数组切出来，再放大数组走人：整份 plan 有 6KB，
    // 跟 cJSON 同时占着堆的时候余量会被吃干（实测只剩 16 字节）
    std::string tags_txt;
    bool has_tags = SliceArray(plan, "tags", tags_txt);
    std::string arr;
    bool has_day = SliceArray(plan, g_date_key, arr);
    plan.clear();
    // 注意：这里绝对不能 shrink_to_fit()。plan 就是 g_plan_cache 那块常驻预留的 10KB，
    // 一旦还回去，下一次 LoadPlanInto 就会重新申请 9.6KB 连续块，
    // 堆被 lwIP/LVGL 切碎时申请不到 → bad_alloc → abort 重启（已实测复现）

    if (has_tags) {
        cJSON* tags = cJSON_Parse(tags_txt.c_str());
        if (tags) {
            ParseTags(tags);
            cJSON_Delete(tags);
        }
    }

    // 只解析今天那一个数组，不再整段解析
    if (!has_day) {
        g_count = 0;
        ESP_LOGI(TAG, "parse done count=0 (no entry for %s)", g_date_key);
        return;
    }
    cJSON* today = cJSON_Parse(arr.c_str());
    if (!today) {
        ESP_LOGW(TAG, "parse: day array broken len=%d, keep previous", (int)arr.size());
        return;
    }

    // 逾期只在「看的是今天或更早」时才成立，未来日期的任务当然没到期。
    // 这里必须用真实时钟取当天：GetCst() 会被「看某天」的临时日期带偏，
    // 一翻到明天，明天就成了「今天」，于是明天早上九点的站会也会被标红
    char today_key[16];
    {
        struct tm tk;
        GetNowCst(&tk);
        strftime(today_key, sizeof(today_key), "%Y-%m-%d", &tk);
    }
    // 日期按「年/月/日」拆成数字比，别用 strcmp：
    // 字符串比较会被零填充、位数差异带偏，一处比错就是整屏红或不红
    int dy = 0, dm = 0, dd = 0, ty = 0, tm3 = 0, td = 0;
    bool date_ok = (sscanf(g_date_key, "%d-%d-%d", &dy, &dm, &dd) == 3) &&
                   (sscanf(today_key, "%d-%d-%d", &ty, &tm3, &td) == 3);
    int cmp_day = 0;
    if (date_ok) {
        cmp_day = (dy != ty) ? (dy - ty) : ((dm != tm3) ? (dm - tm3) : (dd - td));
    }
    bool not_future = date_ok && cmp_day <= 0;

    g_count = 0;
    {
        for (cJSON* it = today->child; it && g_count < kAllRows; it = it->next) {
            auto title = cJSON_GetObjectItem(it, "title");
            if (!title || !cJSON_IsString(title) || !title->valuestring[0]) {
                continue;
            }
            RowData& r = g_rows[g_count];
            memset(&r, 0, sizeof(r));
            snprintf(r.title, sizeof(r.title), "%s", title->valuestring);

            auto time = cJSON_GetObjectItem(it, "time");
            // 老测试数据里有 08%3A00 / 20%253A 这种 URL 编码残留；显示前先归一化，
            // 非法时间按全天处理，不能让列表里出现“%3A”乱码。
            std::string fixed_time = FixClockText(
                (time && cJSON_IsString(time)) ? time->valuestring : "");
            if (!fixed_time.empty()) {
                snprintf(r.time, sizeof(r.time), "%s", fixed_time.c_str());
            } else {
                snprintf(r.time, sizeof(r.time), "全天");
            }

            auto id = cJSON_GetObjectItem(it, "id");
            if (id && cJSON_IsString(id)) {
                snprintf(r.id, sizeof(r.id), "%s", id->valuestring);
            }

            auto tag = cJSON_GetObjectItem(it, "tag");
            if (tag && cJSON_IsString(tag) && tag->valuestring[0]) {
                // 老计划里可能还写着 home / me：显示上先按工作处理
                const char* tid = tag->valuestring;
                if (strcmp(tid, "work") != 0 && strcmp(tid, "life") != 0) {
                    tid = "work";
                }
                r.color = TagColor(tid);
            } else {
                // 老数据 / 后台漏写 tag 的条目：显示上回退到第一个标签，
                // 不按标题猜，也不改写入的 plan。
                r.color = TagColor(g_tag_count > 0 ? g_tags[0].id : "work");
            }

            auto kind = cJSON_GetObjectItem(it, "kind");
            r.kind = (kind && cJSON_IsString(kind) && kind->valuestring[0] == 't') ? 1 : 0;

            auto done = cJSON_GetObjectItem(it, "done");
            r.done = (done && cJSON_IsBool(done) && cJSON_IsTrue(done));

            // 有时间、已过点、还没打勾 —— 算逾期，文字标红
            if (!r.done && strchr(r.time, ':')) {
                int th = 0;
                int tm2 = 0;
                struct tm now_tm;
                GetNowCst(&now_tm);
                if (sscanf(r.time, "%d:%d", &th, &tm2) == 2) {
                    // 只有「今天」才比时刻；今天以前的日期整天都算过期，
                    // 今天的还没到点当然不该红（之前用统一时钟比，
                    // 未来日期里 06:00 这种早时段就全被判成逾期标红）
                    bool past = false;
                    if (not_future) {
                        past = (cmp_day < 0) ||
                               ((now_tm.tm_hour * 60 + now_tm.tm_min) > th * 60 + tm2);
                    }
                    r.late = past;
                    ESP_LOGI(TAG, "late? %s %s date=%s(%d) today=%s -> %d", r.title, r.time,
                             g_date_key, cmp_day, today_key, (int)r.late);
                }
            }

            g_count++;
        }
    }
    // 语音新建的条目会被追加到数组末尾，不按时间排一下就永远垫在最后
    std::sort(g_rows, g_rows + g_count, [](const RowData& a, const RowData& b) {
        bool ea = (a.time[2] != ':');
        bool eb = (b.time[2] != ':');
        if (ea != eb) {
            return eb;   // “全天”这类没有时刻的排后面
        }
        return strcmp(a.time, b.time) < 0;
    });

    int late_n = 0;
    for (int i = 0; i < g_count; i++) {
        if (g_rows[i].late) {
            late_n++;
        }
    }
    ESP_LOGI(TAG, "parse done count=%d late=%d", g_count, late_n);
    cJSON_Delete(today);
}

// 短按 OK：打勾 / 再按一次取消打勾，两种状态都要能来回切
bool ToggleDone(const char* id) {
    PlanLock lock(g_plan_mu);
    if (!id[0]) {
        return false;
    }
    std::string& plan = g_plan_cache;
    LoadPlanInto(plan);
    if (plan.empty()) {
        ESP_LOGW(TAG, "toggle: plan empty");
        return false;
    }

    // 不重解析整份 plan，直接在文本里把这一条的 done 翻过来。
    // 整段解析在内存紧时会失败，按 OK 就成了“按了没反应”
    size_t p = plan.find(std::string("\"id\":\"") + id + "\"");
    if (p == std::string::npos) {
        p = plan.find(std::string("\"id\": \"") + id + "\"");   // 带空格的写法
    }
    if (p == std::string::npos) {
        ESP_LOGW(TAG, "toggle: id not found %s", id);
        return false;
    }
    size_t obj_e = plan.find('}', p);
    size_t dpos = plan.find("\"done\"", p);
    if (dpos == std::string::npos || (obj_e != std::string::npos && dpos > obj_e)) {
        ESP_LOGW(TAG, "toggle: no done field for %s", id);
        return false;
    }
    size_t v = plan.find_first_not_of(": \t\r\n", dpos + 6);
    if (v == std::string::npos) {
        return false;
    }
    bool flipped = false;
    if (plan.compare(v, 4, "true") == 0) {
        plan.replace(v, 4, "false");
        flipped = true;
    } else if (plan.compare(v, 5, "false") == 0) {
        plan.replace(v, 5, "true");
        flipped = true;
    }
    if (!flipped) {
        ESP_LOGW(TAG, "toggle: unexpected done value for %s", id);
        return false;
    }
    bool ok = SavePlanRaw(plan);
    ESP_LOGI(TAG, "toggle: %s -> %s (%s)", id, plan.compare(v, 4, "true") == 0 ? "done" : "todo",
             ok ? "saved" : "save failed");
    return ok;
}

// 删除当前展示日期里的一条任务：纯文本定位对象，不 cJSON 重建整份 days。
// 先入删除队列、后改任务包，保证「屏幕删了但没记录」不会发生。
bool DeletePlanItem(const char* date, const char* id) {
    PlanLock lock(g_plan_mu);
    if (date == nullptr || id == nullptr || *id == '\0') return false;
    std::string& plan = g_plan_cache;
    LoadPlanInto(plan);
    if (plan.empty()) return false;

    std::string needle = std::string("\"id\":\"") + date + "|" + id + "\"";
    size_t pos = plan.find(needle);
    if (pos == std::string::npos) {
        needle = std::string("\"id\":\"") + id + "\"";
        pos = plan.find(needle);
    }
    if (pos == std::string::npos) {
        ESP_LOGW(TAG, "delete: id not found %s %s", date, id);
        return false;
    }
    size_t s = plan.rfind('{', pos);
    if (s == std::string::npos) return false;
    int depth = 0;
    size_t e = s;
    bool in_str = false;
    bool esc = false;
    for (size_t i = s; i < plan.size(); ++i) {
        char c = plan[i];
        if (in_str) {
            if (esc) esc = false;
            else if (c == '\\') esc = true;
            else if (c == '"') in_str = false;
            continue;
        }
        if (c == '"') { in_str = true; continue; }
        if (c == '{') ++depth;
        else if (c == '}') {
            --depth;
            if (depth == 0) { e = i; break; }
        }
    }
    if (depth != 0) return false;
    size_t rs = s, re = e + 1;
    if (re < plan.size() && plan[re] == ',') ++re;
    else if (rs > 0 && plan[rs - 1] == ',') --rs;
    plan.erase(rs, re - rs);
    bool ok = SavePlanRaw(plan);
    ESP_LOGI(TAG, "delete item: %s %s (%s)", date, id, ok ? "saved" : "save failed");
    return ok;
}

static bool AiNetworkReady() {
    // 只看 WiFi 会把“连着路由器但没外网/MQTT 掉了”误判成可用。
    // Application 内部同时检查 WiFi 关联和协议传输层。
    return Application::GetInstance().IsAiNetworkReady();
}

// 断网低频阶段：用户按键/亮屏时允许立即探测一次，60 秒防抖，避免连续按键把 WiFi 扫描打满。
static uint32_t g_net_probe_ms = 0;
static void ProbeNetworkOnUserActivity() {
    if (g_offline_mode || !Miaowu::IsWifiEnabled()) {
        return;
    }
    if (WifiManager::GetInstance().IsConnected()) {
        return;
    }
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (g_net_probe_ms != 0 && (uint32_t)(now - g_net_probe_ms) < 60000) {
        return;
    }
    g_net_probe_ms = now == 0 ? 1 : now;
    ESP_LOGI(TAG, "net probe: user activity, request scan");
    WifiManager::GetInstance().RequestScan();
}

static void HideOfflineNotice() {
    g_offline_notice = false;
    if (g_offline_box != nullptr) {
        lv_obj_add_flag(g_offline_box, LV_OBJ_FLAG_HIDDEN);
    }
}

static void ShowOfflineNotice() {
    if (g_offline_box == nullptr) {
        return;
    }
    if (g_page != kPageToday) {
        LoadPage(kPageToday);
    }
    g_offline_notice = true;
    lv_obj_clear_flag(g_offline_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(g_offline_box);
}

static void HideDeleteModeTip() {
    if (g_tip[kPageToday] != nullptr) {
        lv_label_set_text(g_tip[kPageToday], "长按OK激活AI对话");
        lv_obj_set_style_text_color(g_tip[kPageToday], lv_color_hex(Pal()->dim), 0);
    }
    if (g_list_tip != nullptr) {
        lv_obj_add_flag(g_list_tip, LV_OBJ_FLAG_HIDDEN);
    }
}

static void ShowDeleteModeTip(const char* msg) {
    if (g_page == kPageToday && g_tip[kPageToday] != nullptr) {
        lv_label_set_text(g_tip[kPageToday], msg);
        lv_obj_set_style_text_color(g_tip[kPageToday], lv_color_hex(Pal()->accent), 0);
    } else if (g_page == kPageList && g_list_tip != nullptr) {
        lv_obj_clear_flag(g_list_tip, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(g_list_tip, msg);
        lv_obj_set_style_text_color(g_list_tip, lv_color_hex(Pal()->accent), 0);
    }
}

// 从当前选中的行进入删除确认；默认停在取消
static bool OpenDeleteConfirm(int idx) {
    if (idx < 0 || idx >= g_count) return false;
    const RowData& r = g_rows[idx];
    const char* bare_id = strrchr(r.id, '|');
    snprintf(g_del_id, sizeof(g_del_id), "%s", bare_id ? bare_id + 1 : r.id);
    snprintf(g_del_time, sizeof(g_del_time), "%s", r.time);
    snprintf(g_del_title, sizeof(g_del_title), "%s", r.title);
    snprintf(g_del_date, sizeof(g_del_date), "%s", g_date_key);
    g_del_kind = r.kind;
    g_del_confirm = true;
    g_del_origin_page = (int)g_page;
    g_pending_sel = 0;
    LoadPage(kPageConfirm);
    RenderConfirm();
    ESP_LOGI(TAG, "delete confirm: %s %s kind=%d", g_del_date, g_del_id, g_del_kind);
    return true;
}

static void FinishDeleteUi() {
    g_del_confirm = false;
    g_del_mode = false;
    if (g_del_origin_page == (int)kPageList) {
        Refresh();
        LoadPage(kPageList);
    } else {
        LoadPage(kPageToday);
        Refresh();
    }
}

// 从删除列表退回今日：先释放列表，再收掉 AI 残余状态，最后才建今日页。
// 之前是列表还在时直接 LoadPage(Today)+Refresh，峰值叠加直接重启；
// 而且 AI 的 Idle 回调晚到会把今日页重新盖成猫头。
static void ExitDeleteToToday() {
    g_del_mode = false;
    g_del_confirm = false;
    g_pin_time = 0;
    g_pin_until = 0;
    g_ai_face_guard_until = time(nullptr) + 5;
    DbgStage(10);
    // 先腾掉列表/日历等非今日屏，避免今日页和列表同时存在
    ReleasePagesExcept(kPageToday);
    Application::GetInstance().CloseAiConversationSilently();
    DbgStage(11);
    LoadPage(kPageToday);
    Refresh();
    DbgStage(12);
    ESP_LOGW(TAG, "exit delete to today: free=%d largest=%d",
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

// 删除整条例行：把每一天里「日期|裸id」的实例全部删掉，定义仍由后台删。
// 逐对象文本删除，不 cJSON 重建整份 days。
bool DeletePlanSeries(const char* bare_id) {
    if (bare_id == nullptr || *bare_id == '\0') return false;
    PlanLock lock(g_plan_mu);
    std::string& plan = g_plan_cache;
    LoadPlanInto(plan);
    if (plan.empty()) return false;
    // 语音建的多天例行一条一天一个 id（v56-0、v56-1…），不能只按完整 id 删；
    // 去掉末尾的 -N 得到系列基名，再匹配基名或基名-N。
    std::string base(bare_id);
    size_t dash = base.rfind('-');
    if (dash != std::string::npos && dash + 1 < base.size()) {
        bool digits = true;
        for (size_t k = dash + 1; k < base.size(); ++k) {
            if (base[k] < '0' || base[k] > '9') { digits = false; break; }
        }
        if (digits) base = base.substr(0, dash);
    }
    auto id_hits = [&](const char* s) -> bool {
        if (strcmp(s, bare_id) == 0) return true;
        if (strcmp(s, base.c_str()) == 0) return true;
        size_t n = base.size();
        if (strlen(s) <= n) return false;
        if (strncmp(s, base.c_str(), n) != 0 || s[n] != '-') return false;
        for (size_t k = n + 1; s[k] != '\0'; ++k) {
            if (s[k] < '0' || s[k] > '9') return false;
        }
        return s[n + 1] != '\0';
    };
    int removed = 0;
    size_t from = 0;
    while (true) {
        size_t pos = plan.find("\"id\":\"", from);
        if (pos == std::string::npos) break;
        size_t qs = pos + 6;
        size_t qe = plan.find('"', qs);
        if (qe == std::string::npos) break;
        std::string val = plan.substr(qs, qe - qs);
        const char* bar = strrchr(val.c_str(), '|');
        const char* bare = bar ? bar + 1 : val.c_str();
        if (!id_hits(bare)) {
            from = qe + 1;
            continue;
        }
        size_t s = plan.rfind('{', pos);
        if (s == std::string::npos) break;
        int depth = 0;
        size_t e = s;
        bool in_str = false;
        bool esc = false;
        for (size_t i = s; i < plan.size(); ++i) {
            char c = plan[i];
            if (in_str) {
                if (esc) esc = false;
                else if (c == '\\') esc = true;
                else if (c == '"') in_str = false;
                continue;
            }
            if (c == '"') { in_str = true; continue; }
            if (c == '{') ++depth;
            else if (c == '}') {
                --depth;
                if (depth == 0) { e = i; break; }
            }
        }
        if (depth != 0) break;
        size_t rs = s, re = e + 1;
        if (re < plan.size() && plan[re] == ',') ++re;
        else if (rs > 0 && plan[rs - 1] == ',') --rs;
        plan.erase(rs, re - rs);
        ++removed;
        from = rs;
    }
    if (removed == 0) return false;
    bool ok = SavePlanRaw(plan);
    ESP_LOGI(TAG, "delete series: %s removed=%d saved=%d", bare_id, removed, (int)ok);
    return ok;
}

// 删除成功后回到列表，但不要退出删除模式：用户可以接着选下一条继续删。
// 同时重新解析当前日期，让被删掉的那一行立刻从列表消失，而不是只留一行提示字。
static void ReturnToDeleteList(const char* msg) {
    g_del_confirm = false;
    ParseToday();
    if (g_count > 0) {
        if (g_list_sel >= g_count) g_list_sel = g_count - 1;
        if (g_list_sel < 0) g_list_sel = 0;
    } else {
        g_list_sel = 0;
    }
    LoadPage(kPageList);
    RenderList();
    ShowDeleteModeTip(msg);
    ESP_LOGW(TAG, "delete list reload: count=%d sel=%d msg=%s", g_count, g_list_sel, msg);
}

// 二次确认页短按 OK：只有主动选中「删除」才执行；默认项是取消
static void HandleDeleteConfirmOk() {
    if (g_pending_sel == 0) {
        // 取消本次删除 = 回到删除列表继续选，不要顺手把删除模式也退出。
        // 否则下一次短按 OK 又会落回普通列表/确认页，状态很乱。
        ReturnToDeleteList("已取消，继续选任务");
        return;
    }
    int scope = (g_del_kind == 0 && g_pending_sel == 2) ? 1 : 0;
    if (!DelQueueAdd(g_del_id, g_del_date, (uint8_t)scope, g_del_title, g_del_time)) {
        ESP_LOGW(TAG, "delete refused: queue full");
        ReturnToDeleteList("删除记录已满16条，请先同步后台");
        return;
    }
    bool ok = (scope == 1) ? DeletePlanSeries(g_del_id) : DeletePlanItem(g_del_date, g_del_id);
    ESP_LOGI(TAG, "delete queued: %s %s scope=%d local=%d", g_del_date, g_del_id, scope, (int)ok);
    ReturnToDeleteList(ok ? "已删除，等同步 · 继续选任务" : "已记录，待同步 · 继续选任务");
}

// 语音定位后进入删除模式：只定位、不删除；上下选、短按 OK 进二次确认
static void EnterDeleteMode(const char* date, const char* title, int kind_filter = -1) {
    g_del_mode = true;
    g_del_confirm = false;
    DbgStage(1);
    // 删除列表优先于待确认的新增页；否则 Show() 会把确认页重新顶上来。
    // 队列数据统一由 PendingQueue 清理，删除列表接管后不留下上一轮旧任务。
    g_queue.Clear();
    g_ui_hold_until = time(nullptr) + 240;
    // 语音会话里喵务通常已经被 Hide() 置成 inactive；这里不抢回来，
    // ChatFaceOn() 会立刻把猫头盖到列表上，看起来就是“列表一开就回聊天”。
    g_active = true;
    // 进入删除列表就把这轮 AI 会话收掉：中止播报并静默关闭音频通道，
    // 不发 goodbye，避免服务端过一阵再补一句“先不打扰你了”。
    Application::GetInstance().Schedule([]() {
        DbgStage(6);
        Application::GetInstance().CloseAiConversationSilently();
        DbgStage(7);
    });
    // 语音删除只进列表，不要把今日页也建一遍：TLS/语音刚结束时常驻堆只剩 15KB，
    // 先建今日页再切列表会把峰值顶到 13KB 以上，真机就是在这里重启的。
    char today[32] = {};
    struct tm now = {};
    GetNowCst(&now);
    snprintf(today, sizeof(today), "%04d-%02d-%02d", now.tm_year + 1900, now.tm_mon + 1,
             now.tm_mday);
    if (date && strlen(date) == 10 && date[4] == '-' && date[7] == '-') {
        snprintf(g_date_key, sizeof(g_date_key), "%.10s", date);
    } else {
        snprintf(g_date_key, sizeof(g_date_key), "%.10s", today);
    }
    PinToDate(g_date_key, 900);
    ParseToday();
    DbgStage(2);
    int pick = 0;
    if (title && title[0]) {
        for (int i = 0; i < g_count; ++i) {
            if (TaskTitleLike(g_rows[i].title, title)) { pick = i; break; }
        }
    } else if (kind_filter >= 0) {
        // AI 只说了“删除今天的例行/临时任务”时，先定位到该类型的第一条；
        // 列表仍完整展示，用户能看到上下文，再自己上下选。
        for (int i = 0; i < g_count; ++i) {
            if (g_rows[i].kind == kind_filter) { pick = i; break; }
        }
    }
    // 首次进入必须有确定选中项：有任务选第一条，空列表选底部“返回”，
    // 不能沿用上一次列表的选中/滚动位置。
    g_list_off = 0;
    g_list_sel = (g_count > 0) ? pick : (g_count + 1);
    // 关键：语音会话里今日页通常是离屏的，可以先把今日页等非列表屏释放掉，
    // 再建列表。语音刚结束时 TLS/音频还占着大块内存，今日页 + 12 行列表
    // 同时存在会把峰值顶穿，表现为进列表卡顿一段时间后重启。
    // 若今日页当前就是活动屏（调试接口），先不删，避免删活动屏。
    if (g_scr[kPageToday] != nullptr && lv_screen_active() != g_scr[kPageToday]) {
        ReleasePagesExcept(kPageList);
    }
    DbgStage(3);
    LoadPage(kPageList);
    DbgStage(4);
    ShowDeleteModeTip("上下选任务 · 最底日历/返回");
    // 先让底部提示出现，再统一刷一次列表：否则刚进删除模式时底部两行
    // 有时要等第一次按上下键才被画出来。
    RenderList();
    DbgStage(5);
    ESP_LOGI(TAG, "delete mode: date=%s title=%s count=%d sel=%d", g_date_key,
             title ? title : "", g_count, g_list_sel);
}

// ---------- 语音落库 ----------
// 小智大脑调 self.schedule.add 时走这里：把一句话直接存进 plan
// ---------- 写入（纯文本，不走 cJSON） ----------
// 设备堆只有几十 KB，语音/TTS 之后更紧。3.6 KB 的 days 用 cJSON 建树要几十 KB，
// 一旦分配失败就返回 nullptr —— 以前还被当成「数据坏了」重建空对象写回，
// 结果是一条例行任务就换来整份日程被清空，紧接着分配异常直接 abort 重启。
// 这里改成直接在原文本里把条目插进对应日期的数组，全程只多一份新字符串。
// 语音新建默认标签：上次手动选过的标签优先；没有就落到第一个已有标签。
// 标签不再按标题关键词猜测；自定义标签只按 id 关联，改名不影响旧任务。
const char* DefaultTagId() {
    if (g_last_tag[0]) {
        bool exists = false;
        if (g_tag_count > 0) {
            for (int i = 0; i < g_tag_count; i++) {
                if (strcmp(g_tags[i].id, g_last_tag) == 0) {
                    exists = true;
                    break;
                }
            }
        } else {
            exists = (strcmp(g_last_tag, "work") == 0 || strcmp(g_last_tag, "life") == 0);
        }
        if (exists) {
            ESP_LOGI(TAG, "default tag: last=%s -> %s", g_last_tag, g_last_tag);
            return g_last_tag;
        }
        ESP_LOGW(TAG, "default tag: last=%s missing, fallback first", g_last_tag);
    }
    if (g_tag_count > 0) {
        return g_tags[0].id;
    }
    return "work";
}

struct NewItemSpec {
    char date[16];
    char title[96];
    char time[8];
    char tag[24];    // 标签 id；语音建任务时用默认标签，猜不到就留空
    const char* kind;
    int lead;
};

static void JsonEscape(const char* in, std::string& out) {
    for (const char* p = in; *p != '\0'; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\') {
            out += '\\';
            out += (char)c;
        } else if (c == '\n') {
            out += "\\n";
        } else if (c == '\r') {
            out += "\\r";
        } else if (c == '\t') {
            out += "\\t";
        } else if (c >= 0x20) {
            out += (char)c;
        }
    }
}

// 在 [from,to)（一个对象的内部）里找直接子键 key，如果它的值是数组就返回 [begin,end)
static bool FindKeyArraySpan(const std::string& text, size_t from, size_t to, const char* key,
                             size_t& out_begin, size_t& out_end) {
    std::string pat = std::string("\"") + key + "\"";
    int depth = 0;
    bool in_str = false;
    bool esc = false;
    for (size_t i = from; i < to; i++) {
        char c = text[i];
        if (in_str) {
            if (esc) {
                esc = false;
            } else if (c == '\\') {
                esc = true;
            } else if (c == '"') {
                in_str = false;
            }
            continue;
        }
        if (c != '"') {
            if (c == '{' || c == '[') {
                depth++;
            } else if (c == '}' || c == ']') {
                depth--;
            }
            continue;
        }
        if (depth == 0 && text.compare(i, pat.size(), pat) == 0) {
            size_t p = i + pat.size();
            while (p < to && (text[p] == ' ' || text[p] == '\t' || text[p] == '\n' || text[p] == '\r')) {
                p++;
            }
            if (p < to && text[p] == ':') {
                p++;
                while (p < to &&
                       (text[p] == ' ' || text[p] == '\t' || text[p] == '\n' || text[p] == '\r')) {
                    p++;
                }
                if (p < to && text[p] == '[') {
                    int d = 0;
                    bool s2 = false;
                    bool e2 = false;
                    size_t j = p;
                    for (; j < to; j++) {
                        char cc = text[j];
                        if (s2) {
                            if (e2) {
                                e2 = false;
                            } else if (cc == '\\') {
                                e2 = true;
                            } else if (cc == '"') {
                                s2 = false;
                            }
                            continue;
                        }
                        if (cc == '"') {
                            s2 = true;
                        } else if (cc == '[') {
                            d++;
                        } else if (cc == ']') {
                            d--;
                            if (d == 0) {
                                break;
                            }
                        }
                    }
                    if (j < to && d == 0) {
                        out_begin = p;
                        out_end = j + 1;
                        return true;
                    }
                    return false;
                }
            }
        }
        in_str = true;
    }
    return false;
}


// 按天覆盖：把 plan.days 里 date 这个键的数组整段换成 arr。
// 不走 cJSON 整份解析：packed 9KB 的 plan 再建一棵树，峰值会顶到堆顶。
static bool PlanSetDay(std::string& plan, const std::string& date, const std::string& arr) {
    if (plan.empty()) {
        plan = "{\"days\":{}}";
    }
    size_t ds = 0;
    size_t de = 0;
    if (!FindTopValueSpan(plan, "days", ds, de) || ds >= plan.size() || plan[ds] != '{') {
        return false;
    }
    size_t ab = 0;
    size_t ae = 0;
    if (FindKeyArraySpan(plan, ds + 1, de - 1, date.c_str(), ab, ae)) {
        if (ae < ab || ae > plan.size()) {
            return false;
        }
        size_t need = plan.size() - (ae - ab) + arr.size();
        // 先判断容量，再 replace：容量不够时 replace 会扩容，失败就是 bad_alloc → abort
        if (need > plan.capacity()) {
            ESP_LOGE(TAG, "plan day: no room need=%u cap=%u", (unsigned)need,
                     (unsigned)plan.capacity());
            return false;
        }
        plan.replace(ab, ae - ab, arr);
        return true;
    }
    // days 里还没有这个日期：插到收尾的 } 前面。
    size_t q = ds + 1;
    while (q < de && (plan[q] == ' ' || plan[q] == '\t' || plan[q] == '\n' || plan[q] == '\r')) {
        q++;
    }
    bool has_key = !(q < de && plan[q] == '}');
    if (de == 0 || de - 1 >= plan.size()) {
        return false;
    }
    size_t need = plan.size() + (has_key ? 1 : 0) + date.size() + 3 + arr.size();
    if (need > plan.capacity()) {
        ESP_LOGE(TAG, "plan day insert: no room need=%u cap=%u", (unsigned)need,
                 (unsigned)plan.capacity());
        return false;
    }
    size_t pos = de - 1;
    if (has_key) {
        plan.insert(pos, ",");
        pos++;
    }
    std::string key = "\"" + date + "\":";
    plan.insert(pos, key);
    plan.insert(pos + key.size(), arr);
    return true;
}

// 标签数组只允许 0..kMaxTags 个对象。UI 一直只画 6 个，但 HTTP 入口也必须拦，
// 否则后台/脚本能把第 7 个写进 plan 和 NVS，设备屏上却永远看不到它。
static bool CountTagObjects(const char* arr, int* out_n) {
    if (arr == nullptr || *arr == 0) {
        return false;
    }
    cJSON* root = cJSON_Parse(arr);
    if (root == nullptr || !cJSON_IsArray(root)) {
        if (root != nullptr) {
            cJSON_Delete(root);
        }
        return false;
    }
    int n = cJSON_GetArraySize(root);
    bool ok = true;
    for (int i = 0; i < n; ++i) {
        if (!cJSON_IsObject(cJSON_GetArrayItem(root, i))) {
            ok = false;
            break;
        }
    }
    if (out_n != nullptr) {
        *out_n = n;
    }
    cJSON_Delete(root);
    return ok;
}

// 分段同步时单独更新标签表：整包 days 不重发，但标签颜色不能丢。
static bool PlanSetTags(std::string& plan, const std::string& arr) {
    if (plan.empty()) {
        plan = "{\"days\":{}}";
    }
    size_t ts = 0;
    size_t te = 0;
    if (FindTopValueSpan(plan, "tags", ts, te) && ts < plan.size()) {
        if (te < ts || te > plan.size()) {
            return false;
        }
        size_t need = plan.size() - (te - ts) + arr.size();
        if (need > plan.capacity()) {
            ESP_LOGE(TAG, "plan tags: no room need=%u cap=%u", (unsigned)need,
                     (unsigned)plan.capacity());
            return false;
        }
        plan.replace(ts, te - ts, arr);
        return true;
    }
    size_t close = plan.rfind('}');
    if (close == std::string::npos) {
        return false;
    }
    size_t need = plan.size() + 8 + arr.size();
    if (need > plan.capacity()) {
        ESP_LOGE(TAG, "plan tags insert: no room need=%u cap=%u", (unsigned)need,
                 (unsigned)plan.capacity());
        return false;
    }
    plan.insert(close, ",\"tags\":");
    plan.insert(close + 8, arr);
    return true;
}

// PUT /api/plan/tags，body 是标签数组。只在分段同步时用，单请求约几百字节。
esp_err_t HandlePlanTagsPut(httpd_req_t* req) {
    PlanLock lock(g_plan_mu);
    if (req->content_len == 0 || req->content_len > 2048) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                            req->content_len > 2048 ? "too large" : "empty body");
        return ESP_OK;
    }
    std::string arr;
    arr.resize(req->content_len);
    size_t off = 0;
    while (off < req->content_len) {
        int n = httpd_req_recv(req, arr.data() + off, req->content_len - off);
        if (n <= 0) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv failed");
            return ESP_OK;
        }
        off += n;
    }
    size_t b = 0;
    size_t e = arr.size();
    while (b < e && (arr[b] == ' ' || arr[b] == '\t' || arr[b] == '\n' || arr[b] == '\r')) b++;
    while (e > b && (arr[e - 1] == ' ' || arr[e - 1] == '\t' || arr[e - 1] == '\n' || arr[e - 1] == '\r')) e--;
    if (b >= e || arr[b] != '[' || arr[e - 1] != ']') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "body must be array");
        return ESP_OK;
    }
    int tag_n = 0;
    if (!CountTagObjects(arr.c_str(), &tag_n)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad tags");
        return ESP_OK;
    }
    if (tag_n > kMaxTags) {
        ESP_LOGW(TAG, "plan tags put refused: %d tags (max %d)", tag_n, kMaxTags);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too many tags");
        return ESP_OK;
    }
    std::string& plan = g_plan_cache;
    LoadPlanInto(plan);
    if (plan.empty()) {
        plan = "{\"days\":{}}";
    }
    if (!PlanSetTags(plan, arr)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "plan buffer full");
        return ESP_OK;
    }
    if (plan.size() > 10240 || !SavePlanRaw(plan)) {
        g_plan_cache_stale = 1;
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "tags write failed");
        return ESP_OK;
    }
    g_plan_cache_stale = 0;
    g_plan_dirty_ui = 1;
    SaveTagsCache(arr.c_str());
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

// PUT /api/plan/day?date=YYYY-MM-DD，body 是当天数组。
// 后台在 7 天整包超过 6500B 时拆成最多 7 个请求，单请求 1~2KB；
// 设备每次只改一天、立刻落库，避免整包 9KB 同时占住旧 plan + 新 plan。
esp_err_t HandlePlanDayPut(httpd_req_t* req) {
    PlanLock lock(g_plan_mu);
    char qbuf[64];
    char date[16];
    if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) != ESP_OK ||
        httpd_query_key_value(qbuf, "date", date, sizeof(date)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "date required");
        return ESP_OK;
    }
    if (strlen(date) != 10 || date[4] != '-' || date[7] != '-' || date[0] < '0' || date[0] > '9' ||
        date[1] < '0' || date[1] > '9' || date[2] < '0' || date[2] > '9' || date[3] < '0' ||
        date[3] > '9' || date[5] < '0' || date[5] > '9' || date[6] < '0' || date[6] > '9' ||
        date[8] < '0' || date[8] > '9' || date[9] < '0' || date[9] > '9') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad date");
        return ESP_OK;
    }
    if (req->content_len == 0 || req->content_len > 4096) {
        ESP_LOGW(TAG, "plan day put rejected: len=%u (cap 4096)", (unsigned)req->content_len);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                            req->content_len > 4096 ? "too large" : "empty body");
        return ESP_OK;
    }
    std::string arr;
    arr.resize(req->content_len);
    size_t off = 0;
    while (off < req->content_len) {
        int n = httpd_req_recv(req, arr.data() + off, req->content_len - off);
        if (n <= 0) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv failed");
            return ESP_OK;
        }
        off += n;
    }
    size_t b = 0;
    size_t e = arr.size();
    while (b < e && (arr[b] == ' ' || arr[b] == '\t' || arr[b] == '\n' || arr[b] == '\r')) b++;
    while (e > b && (arr[e - 1] == ' ' || arr[e - 1] == '\t' || arr[e - 1] == '\n' || arr[e - 1] == '\r')) e--;
    if (b >= e || arr[b] != '[' || arr[e - 1] != ']') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "body must be array");
        return ESP_OK;
    }
    if (b != 0 || e != arr.size()) {
        arr = arr.substr(b, e - b);
    }

    std::string& plan = g_plan_cache;   // 和 GET/PUT 共用同一块，已有锁保护
    LoadPlanInto(plan);
    if (plan.empty()) {
        plan = "{\"days\":{}}";
    }
    if (!PlanSetDay(plan, date, arr)) {
        // PlanSetDay 先查 capacity 再改字符串；这里失败通常是容量不够，
        // 返回 500 让后台按“设备缓冲满”处理，而不是误判成数据格式错误。
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "plan buffer full");
        return ESP_OK;
    }
    if (plan.size() > 10240) {
        ESP_LOGW(TAG, "plan day put too large after set: %u", (unsigned)plan.size());
        // 回滚：这份缓存已经被改过，标脏让下次 GET 从 NVS 重读，别把半截内容留在 GET 路径
        g_plan_cache_stale = 1;
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too large");
        return ESP_OK;
    }
    if (!SavePlanRaw(plan)) {
        g_plan_cache_stale = 1;
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "nvs write failed");
        return ESP_OK;
    }
    g_plan_cache_stale = 0;   // 缓存就是刚落库的这份，GET 不必再读一次 NVS
    g_plan_dirty_ui = 1;      // 交给主任务刷新屏
    char resp[96];
    snprintf(resp, sizeof(resp), "{\"ok\":1,\"bytes\":%u,\"free\":%d}", (unsigned)plan.size(),
             (int)esp_get_free_heap_size());
    ESP_LOGI(TAG, "plan day put: %s bytes=%u free=%d", date, (unsigned)plan.size(),
             (int)esp_get_free_heap_size());
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// 这一天里是否已经有「同标题＋同时间」的条目了（手机推过的那条、或这一批里前面刚建的）。
// 只看当天那一段，节点数是个位数，不会把堆切碎
static bool DayHasSameItem(const std::string& plan, size_t vs, size_t ve, const char* date,
                           const char* title, const char* time) {
    size_t ab = 0;
    size_t ae = 0;
    if (!FindKeyArraySpan(plan, vs + 1, ve - 1, date, ab, ae) || ae <= ab) {
        return false;
    }
    std::string seg = plan.substr(ab, ae - ab);
    cJSON* arr = cJSON_Parse(seg.c_str());
    if (arr == nullptr) {
        return false;
    }
    bool found = false;
    int n = cJSON_IsArray(arr) ? cJSON_GetArraySize(arr) : 0;
    for (int i = 0; i < n && !found; i++) {
        cJSON* it = cJSON_GetArrayItem(arr, i);
        cJSON* t = cJSON_GetObjectItem(it, "title");
        cJSON* m = cJSON_GetObjectItem(it, "time");
        if (!(t != nullptr && cJSON_IsString(t))) {
            continue;
        }
        if (strcmp(t->valuestring, title) != 0) {
            continue;
        }
        const char* m2 = (m != nullptr && cJSON_IsString(m)) ? m->valuestring : "";
        if (strcmp(m2, time != nullptr ? time : "") != 0) {
            continue;
        }
        found = true;
    }
    cJSON_Delete(arr);
    return found;
}
// 把若干条新日程一次写进 plan：整份只读一次、只写一次，失败了绝不覆盖旧数据
// 设备最多接收 10240 字节的 plan，插入 14 条约 1.5KB，16KB 够用
static const size_t kPlanBufMax = 16384;
static bool g_insert_all_dup = false;
static bool InsertItemsByText(const std::vector<NewItemSpec>& items) {
    PlanLock lock(g_plan_mu);
    g_insert_all_dup = false;
    if (items.empty()) {
        return false;
    }
    std::string& plan = g_plan_cache;
    LoadPlanInto(plan);
    size_t vs = 0;
    size_t ve = 0;
    bool have_days = !plan.empty() && FindTopValueSpan(plan, "days", vs, ve) && plan[vs] == '{';
    if (!plan.empty() && !have_days) {
        // 读出来的 plan 里没有可用的 days：这一步绝对不能"重建一份空的"写回去，
        // 那等于把用户所有日程一次抹掉，而且接口还会说成功
        ESP_LOGE(TAG, "insert: plan has no usable days, refuse to write (%u bytes)",
                 (unsigned)plan.size());
        return false;
    }
    if (plan.empty()) {
        plan = "{\"days\":{}}";
        if (!FindTopValueSpan(plan, "days", vs, ve) || plan[vs] != '{') {
            return false;
        }
        have_days = true;
    }

    // 先按日期把条目 JSON 拼好，同一天的多条用逗号连起来
    std::vector<std::pair<std::string, std::string>> per_date;
    static unsigned seq = 0;
    unsigned base = (unsigned)(esp_timer_get_time() / 1000000);
    unsigned skipped = 0;
    for (const auto& it : items) {
        // 同一天已经有同名同时间的了就别再加一条：以前语音说的话和手机推的那条
        // 会各自存一份，设备上就出现两条一模一样的日程（14 天就是 28 条）
        if (DayHasSameItem(plan, vs, ve, it.date, it.title, it.time)) {
            skipped++;
            continue;
        }
        std::string title;
        JsonEscape(it.title, title);
        char buf[320];
        char tag_json[40] = "";
        if (it.tag[0] != 0) {
            snprintf(tag_json, sizeof(tag_json), ",\"tag\":\"%s\"", it.tag);
        }
        snprintf(buf, sizeof(buf),
                 "{\"id\":\"v%u-%u\",\"title\":\"%s\",\"time\":\"%s\",\"kind\":\"%s\"%s,"
                 "\"allDay\":%s,\"done\":false,\"lead\":%d,\"src\":\"voice\"}",
                 base, seq++, title.c_str(), it.time, it.kind != nullptr ? it.kind : "t",
                 tag_json,
                 it.time[0] != '\0' ? "false" : "true", it.lead);
        bool merged = false;
        for (auto& pd : per_date) {
            if (pd.first == it.date) {
                pd.second += ",";
                pd.second += buf;
                merged = true;
                break;
            }
        }
        if (!merged) {
            per_date.push_back(std::make_pair(std::string(it.date), std::string(buf)));
        }
    }

    if (per_date.empty()) {
        g_insert_all_dup = true;
        ESP_LOGW(TAG, "insert: all %u items already exist, nothing to write", skipped);
        return false;
    }
    struct Ins {
        size_t pos;
        std::string text;
    };
    std::vector<Ins> ins;
    bool first_new = true;   // 追加新日期时，只有第一条能省逗号（days 原本是空对象）
    for (auto& pd : per_date) {
        size_t ab = 0;
        size_t ae = 0;
        if (have_days && FindKeyArraySpan(plan, vs + 1, ve - 1, pd.first.c_str(), ab, ae)) {
            bool empty_arr = (ae - ab) <= 2;   // "[]"
            Ins i;
            i.pos = ae - 1;                    // 插在 ']' 之前
            i.text = (empty_arr ? "" : ",") + pd.second;
            ins.push_back(i);
        } else {
            bool days_empty = (ve - vs) <= 2;   // "{}"
            Ins i;
            i.pos = ve - 1;                     // 插在 days 的 '}' 之前
            // 一次要新建多个日期时，只有第一条能省逗号，后面的漏逗号整份就废了
            i.text = (days_empty && first_new) ? "" : ",";
            first_new = false;
            i.text += "\"" + pd.first + "\":[" + pd.second + "]";
            ins.push_back(i);
        }
    }
    std::sort(ins.begin(), ins.end(), [](const Ins& a, const Ins& b) { return a.pos < b.pos; });

    // 就地插入：plan 这块缓冲开机就预留到 10240，用 std::string::insert 只在原块上搬字节，
    // 不再另申请一块 9.6KB 拼接缓冲。语音建一条例行要一次写 14 天，
    // 之前每写一次就 malloc/free 一次同尺寸大块，堆被切碎后迟早失败 → abort
    size_t grow = 0;
    for (auto& i : ins) {
        grow += i.text.size();
    }
    if (plan.size() + grow > 10240) {
        ESP_LOGE(TAG, "insert: plan would exceed %u bytes (now %u + %u)", (unsigned)10240,
                 (unsigned)plan.size(), (unsigned)grow);
        return false;   // 宁可这次不写，也不要写到超上限再让 NVS 静默失败
    }
    bool ok = false;
    size_t total = plan.size() + grow;
    if (plan.capacity() >= total) {
        // 常驻缓冲够大：直接在原块上搬字节，一次分配都不做
        // 从后往前插，前面的位置就不会被后面的插入挪动
        for (size_t k = ins.size(); k > 0; k--) {
            Ins& i = ins[k - 1];
            if (i.pos > plan.size()) {
                ESP_LOGE(TAG, "insert: bad pos=%u plan=%u", (unsigned)i.pos, (unsigned)plan.size());
                return false;
            }
            plan.insert(i.pos, i.text);
        }
        ok = SavePlanRaw(plan);
    } else {
        // 常驻缓冲被会话临时借走了（tools/list 腾连续块时会还堆）。
        // 这里绝不再用 std::string::reserve——它一失败就是 throw→abort 重启。
        // 改成一次性 malloc 拼出结果：失败只是返回 nullptr，可以明确报失败。
        ESP_LOGW(TAG, "insert: cap=%u < need=%u, build via malloc (free=%d largest=%d)",
                 (unsigned)plan.capacity(), (unsigned)total, (int)esp_get_free_heap_size(),
                 (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        if (total > kPlanBufMax) {
            ESP_LOGE(TAG, "insert: %u bytes exceeds %u", (unsigned)total, (unsigned)kPlanBufMax);
            return false;
        }
        char* out = (char*)heap_caps_malloc(total, MALLOC_CAP_8BIT);
        if (out == nullptr) {
            ESP_LOGE(TAG, "insert: malloc %u failed (free=%d largest=%d), defer this write",
                     (unsigned)total, (int)esp_get_free_heap_size(),
                     (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            return false;
        }
        size_t cur = 0, o = 0;
        bool bad = false;
        for (size_t k = 0; k < ins.size(); k++) {
            size_t pos = ins[k].pos;
            if (pos < cur || pos > plan.size()) {
                bad = true;
                break;
            }
            memcpy(out + o, plan.data() + cur, pos - cur);
            o += pos - cur;
            memcpy(out + o, ins[k].text.data(), ins[k].text.size());
            o += ins[k].text.size();
            cur = pos;
        }
        if (!bad) {
            memcpy(out + o, plan.data() + cur, plan.size() - cur);
            o += plan.size() - cur;
            bad = (o != total);
        }
        if (bad) {
            heap_caps_free(out);
            ESP_LOGE(TAG, "insert: assembly mismatch, abort write");
            return false;
        }
        ok = SavePlanRawBuf(out, total);
        heap_caps_free(out);
    }
    ESP_LOGI(TAG, "insert text: %u items (%u dup skipped) -> %u bytes ok=%d free=%d",
             (unsigned)items.size(), skipped, (unsigned)total, (int)ok,
             (int)esp_get_free_heap_size());
    return ok;
}

bool InsertPlanItem(const char* date, const char* title, const char* time, const char* kind,
                    int lead, const char* tag) {
    if (date == nullptr || !IsDateKey(std::string(date))) {
        return false;
    }
    std::string nt = NormalizeTaskTitle(title != nullptr ? title : "");
    std::string ft = FixClockText(time != nullptr ? time : "");
    if (nt.empty()) {
        return false;
    }
    NewItemSpec it;
    memset(&it, 0, sizeof(it));
    snprintf(it.date, sizeof(it.date), "%s", date);
    snprintf(it.title, sizeof(it.title), "%s", nt.c_str());
    snprintf(it.time, sizeof(it.time), "%s", ft.c_str());
    it.kind = kind;
    it.lead = lead;
    const char* chosen = (tag != nullptr && *tag != 0) ? tag : nullptr;
    if (chosen != nullptr) {
        snprintf(it.tag, sizeof(it.tag), "%s", chosen);
    }
    std::vector<NewItemSpec> one;
    one.push_back(it);
    return InsertItemsByText(one);
}

// 日历页那边有同名实现（月份 1–12），这里先用前向声明，避免重复定义
int DaysInMonth(int y, int m);

// 例行的真重复：从起始日往后展开。容量上只留两周，和后台清场的口径一致
bool ExpandAndInsert(const char* date, const char* title, const char* time, const char* kind,
                     int lead, int repeat, const char* tag) {
    if (date == nullptr || !IsDateKey(std::string(date))) {
        return false;
    }
    std::string nt = NormalizeTaskTitle(title != nullptr ? title : "");
    std::string ft = FixClockText(time != nullptr ? time : "");
    if (nt.empty()) {
        return false;
    }
    struct tm t = {};
    t.tm_hour = 12;
    t.tm_isdst = -1;
    if (strptime(date, "%Y-%m-%d", &t) == nullptr) {
        return false;
    }
    mktime(&t);
    int w0 = t.tm_wday;
    int d0 = t.tm_mday;

    // 先把要写的日期全部算出来，再一次性插进去：
    // 既不会每加一天读写一遍 plan，也不再为加几条就建一棵 cJSON 树
    std::vector<NewItemSpec> items;
    // 同一条重复展开的所有日期共用一个标签，只在开头确定一次
    const char* chosen = (tag != nullptr && *tag != 0) ? tag : nullptr;
    int span = (repeat == 4) ? 31 : 14;
    for (int i = 0; i < span; i++) {
        bool hit = true;
        if (repeat == 2) {
            hit = (t.tm_wday >= 1 && t.tm_wday <= 5);
        } else if (repeat == 3) {
            hit = (t.tm_wday == w0);
        } else if (repeat == 4) {
            // 月度任务：当月没有这一天就落到月末，和后台 schedule.js 保持一致
            int last = DaysInMonth(t.tm_year + 1900, t.tm_mon + 1);
            hit = (t.tm_mday == d0) || (d0 > last && t.tm_mday == last);
        }
        if (hit) {
            NewItemSpec it;
            memset(&it, 0, sizeof(it));
            strftime(it.date, sizeof(it.date), "%Y-%m-%d", &t);
            snprintf(it.title, sizeof(it.title), "%s", nt.c_str());
            snprintf(it.time, sizeof(it.time), "%s", ft.c_str());
            it.kind = kind;
            it.lead = lead;
            snprintf(it.tag, sizeof(it.tag), "%s", chosen != nullptr ? chosen : "");
            items.push_back(it);
        }
        t.tm_mday += 1;
        mktime(&t);
    }
    bool ok = InsertItemsByText(items);
    ESP_LOGI(TAG, "repeat expand: %u days saved=%d", (unsigned)items.size(), (int)ok);
    return ok;
}

// 确认完一条，把排队的下一条抬上来。数据推进只由 PendingQueue 负责，
// 页面只会在之后按新的 active 状态重绘。
static bool NextPending() {
    return g_queue.Advance();
}

// 对还没确认的那条再说一次，只改说到的字段
std::string UpdatePendingFromVoice(const PropertyList& props) {
    if (!g_pending) {
        return "现在没有待确认的日程";
    }
    std::string title = NormalizeTaskTitle(props["title"].value<std::string>());
    std::string date = props["date"].value<std::string>();
    std::string time = FixClockText(props["time"].value<std::string>());

    if (!title.empty()) {
        snprintf(g_pending_title, sizeof(g_pending_title), "%s", title.c_str());
    }
    if (IsDateKey(date)) {
        snprintf(g_pending_date, sizeof(g_pending_date), "%s", date.c_str());
    }
    // 统一入口：非法时间一律落到“全天”，绝不把 %3A / 乱码写进确认页。
    g_pending_time[0] = '\0';
    if (!time.empty()) {
        snprintf(g_pending_time, sizeof(g_pending_time), "%s", time.c_str());
    }

    ESP_LOGI(TAG, "voice updated: title=%s date=%s time=%s", g_pending_title, g_pending_date,
             g_pending_time);
    // 建屏交给主任务：这里是 MCP 工具回调，跑在语音/MCP 任务里，
    // 直接进 LVGL 会和显示任务抢锁，表现就是「AI 说完一句，设备卡住后重启」
    Application::GetInstance().Schedule([]() { Miaowu::Show(); });
    return "已改好，等用户在屏上确认";
}
// 语音删除定位不能把整份 plan 读进 std::string：任务包已经 8~9KB，
// 而 TLS/MQTT 同时在跑时最大连续块经常只有 8KB，LoadPlan 会直接失败，
// 极端情况下再叠一次复制就是 abort/重启。这里直接 mmap 分区只读扫描，
// 不占堆、不复制整包，只在命中后把日期和标题带回主任务。
static const char* MemFind(const char* s, size_t n, const char* pat, size_t pn, size_t from) {
    if (s == nullptr || pat == nullptr || pn == 0 || n < pn || from > n - pn) return nullptr;
    for (size_t i = from; i + pn <= n; ++i) {
        if (memcmp(s + i, pat, pn) == 0) return s + i;
    }
    return nullptr;
}

// 从 p 开始找一个配对的右括号，跳过 JSON 字符串里的括号
static const char* MemMatchBracket(const char* p, const char* end) {
    if (p == nullptr || p >= end) return nullptr;
    char open = *p;
    char close = (open == '[') ? ']' : '}';
    int depth = 0;
    bool in_str = false, esc = false;
    for (const char* q = p; q < end; ++q) {
        char c = *q;
        if (in_str) {
            if (esc) esc = false;
            else if (c == '\\') esc = true;
            else if (c == '"') in_str = false;
            continue;
        }
        if (c == '"') { in_str = true; continue; }
        if (c == open) ++depth;
        else if (c == close && --depth == 0) return q;
    }
    return nullptr;
}

// 语音说“健身”，任务标题常是“提醒我健身”；直接整串比较会永远找不到。
// 这里把两边都压成“去掉提醒词/标点/空格”的短串，再做包含匹配。
static void CompactTaskTitle(const char* in, char* out, size_t out_len) {
    if (out == nullptr || out_len == 0) return;
    out[0] = '\0';
    if (in == nullptr) return;
    size_t n = 0;
    const char* p = in;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
    static const char* const kLead[] = {"提醒我", "提醒", "帮我", "记得", "请帮我", "请", "我要", "我想"};
    for (const char* lead : kLead) {
        size_t l = strlen(lead);
        if (strncmp(p, lead, l) == 0) { p += l; break; }
    }
    static const char* const kPunct[] = {
        "，", "。", "！", "？", "、", "：", "；", "（", "）", "【", "】", "·", "—",
        "…", "“", "”", "‘", "’", "《", "》"
    };
    for (; *p && n + 1 < out_len; ++p) {
        unsigned char c = (unsigned char)*p;
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == ',' || c == '.' ||
            c == '!' || c == '?' || c == ':' || c == ';' || c == '(' || c == ')' ||
            c == '[' || c == ']' || c == '-' || c == '_' || c == '/') {
            continue;
        }
        bool skip = false;
        for (const char* punct : kPunct) {
            size_t pl = strlen(punct);
            if (pl > 0 && strncmp(p, punct, pl) == 0) {
                p += pl - 1;  // for 循环还会 ++p
                skip = true;
                break;
            }
        }
        if (skip) continue;
        out[n++] = (char)c;
    }
    out[n] = '\0';
}

static bool TaskTitleLike(const char* a, const char* b) {
    char x[96], y[96];
    CompactTaskTitle(a, x, sizeof(x));
    CompactTaskTitle(b, y, sizeof(y));
    if (x[0] == 0 || y[0] == 0) return false;
    // 至少两个字，避免“去/买/吃”这类单字把不相干任务全扫进来
    if (strlen(x) < 2 || strlen(y) < 2) return false;
    return strstr(x, y) != nullptr || strstr(y, x) != nullptr;
}

static bool FindTaskInMappedPlan(const char* base, size_t len, const char* date,
                                 const char* title, int* kind_out) {
    if (base == nullptr || date == nullptr || title == nullptr) return false;
    char key[24];
    int kn = snprintf(key, sizeof(key), "\"%s\"", date);
    if (kn <= 0) return false;
    size_t klen = (size_t)kn;
    const char* k = MemFind(base, len, key, klen, 0);
    while (k != nullptr) {
        const char* p = k + klen;
        const char* end = base + len;
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) ++p;
        // 必须紧跟冒号和数组，才是 days 里的日期键；任务里的 "date":"..." 不是
        if (p < end && *p == ':' ) {
            ++p;
            while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) ++p;
            if (p < end && *p == '[') {
                const char* close = MemMatchBracket(p, end);
                if (close != nullptr) {
                    // 逐对象取 title 做模糊匹配；不能再用 "\"title\":\"健身\"" 整串找，
                    // 因为设备里存的是“提醒我健身”。
                    const char* q = p;
                    while (q < close) {
                        const char* ob = MemFind(q, (size_t)(close - q), "{", 1, 0);
                        if (ob == nullptr) break;
                        const char* oe = MemMatchBracket(ob, close + 1);
                        if (oe == nullptr) break;
                        const char* tp = MemFind(ob, (size_t)(oe - ob + 1), "\"title\":\"", 9, 0);
                        if (tp != nullptr) {
                            tp += 9;
                            char tt[80] = {};
                            size_t tn = 0;
                            while (tp < oe && *tp && *tp != '"' && tn + 1 < sizeof(tt)) {
                                if (*tp == '\\' && tp + 1 < oe) {
                                    tt[tn++] = tp[1];
                                    tp += 2;
                                } else {
                                    tt[tn++] = *tp++;
                                }
                            }
                            if (TaskTitleLike(tt, title)) {
                                const char* kr = MemFind(ob, (size_t)(oe - ob + 1),
                                                         "\"kind\":\"r\"", 9, 0);
                                if (kind_out) *kind_out = (kr != nullptr) ? 0 : 1;
                                return true;
                            }
                        }
                        q = oe + 1;
                    }
                    // 这个日期数组里没有，继续找下一个同名日期键（正常不会有）
                    k = MemFind(base, len, key, klen, (size_t)(close - base) + 1);
                    continue;
                }
            }
        }
        k = MemFind(base, len, key, klen, (size_t)(k - base) + klen);
    }
    return false;
}

static bool VoiceFindTask(const char* date, const char* title, int* kind_out) {
    PlanLock lock(g_plan_mu);
    const esp_partition_t* p = PlanPartition();
    if (p == nullptr) return false;
    int best_slot = -1;
    PlanHdr best{};
    for (int i = 0; i < 2; ++i) {
        PlanHdr h{};
        if (!ReadPlanHdr(i, &h)) continue;
        if (best_slot < 0 || h.seq > best.seq) { best = h; best_slot = i; }
    }
    if (best_slot < 0) return false;
    const void* ptr = nullptr;
    esp_partition_mmap_handle_t handle = 0;
    esp_err_t err = esp_partition_mmap(p, (size_t)best_slot * kPlanSlotSize, kPlanSlotSize,
                                       ESP_PARTITION_MMAP_DATA, &ptr, &handle);
    if (err != ESP_OK || ptr == nullptr) {
        ESP_LOGE(TAG, "voice find mmap failed: %s", esp_err_to_name(err));
        return false;
    }
    bool found = FindTaskInMappedPlan((const char*)ptr + sizeof(PlanHdr), best.len, date, title,
                                      kind_out);
    esp_partition_munmap(handle);
    ESP_LOGI(TAG, "voice find: date=%s title=%s found=%d len=%u", date, title, (int)found,
             (unsigned)best.len);
    return found;
}

static std::string VoiceDeleteDateKey(std::string date);

std::string DeleteScheduleFromVoice(const PropertyList& props) {
    std::string title = props["title"].value<std::string>();
    std::string date = props["date"].value<std::string>();
    while (!title.empty() && (title.back() == ' ' || title.back() == '\n')) title.pop_back();
    size_t lead = title.find_first_not_of(" \n");
    if (lead != std::string::npos) title = title.substr(lead);
    if (title.empty()) return "没听清要删哪条，这次没有删除";

    ESP_LOGW(TAG, "voice delete begin: title=%s date=%s free=%d largest=%d", title.c_str(),
             date.c_str(), (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    char pick_date[16] = {};
    int kind = 0;
    if (date.size() == 10 && date[4] == '-' && date[7] == '-') {
        if (!VoiceFindTask(date.c_str(), title.c_str(), &kind)) {
            return "这一天没找到要删的任务，这次没有删除";
        }
        snprintf(pick_date, sizeof(pick_date), "%s", date.c_str());
    } else {
        // 今天优先，然后顺延到未来 6 天；找到第一条就跳过去
        for (int i = 0; i < 7; ++i) {
            time_t t = time(nullptr) + 8 * 3600 + (time_t)i * 86400;
            struct tm d = {};
            gmtime_r(&t, &d);
            char key[32];
            snprintf(key, sizeof(key), "%04d-%02d-%02d", d.tm_year + 1900, d.tm_mon + 1,
                     d.tm_mday);
            if (VoiceFindTask(key, title.c_str(), &kind)) {
                snprintf(pick_date, sizeof(pick_date), "%.15s", key);
                break;
            }
        }
        if (pick_date[0] == '\0') {
            return "最近几天没找到这条任务，这次没有删除";
        }
    }
    ESP_LOGW(TAG, "voice delete found: date=%s kind=%d free=%d largest=%d", pick_date, kind,
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));

    std::string pd = pick_date;
    std::string pt = title;
    g_ui_hold_until = time(nullptr) + 240;   // 定位后别马上把屏切回猫头
    Application::GetInstance().Schedule([pd, pt]() {
        EnterDeleteMode(pd.c_str(), pt.c_str());
    });
    ESP_LOGI(TAG, "voice delete locate: title=%s date=%s kind=%d", title.c_str(), pick_date, kind);
    return "已定位到任务，请在屏幕上选中后按 OK，再确认删除";
}

// “进入删除列表”类语音：只按日期打开列表，不要求任务标题。
static std::string VoiceDeleteDateKey(std::string date) {
    size_t lead = date.find_first_not_of(" \n");
    if (lead != std::string::npos) date = date.substr(lead);
    while (!date.empty() && (date.back() == ' ' || date.back() == '\n')) date.pop_back();
    char today[32];
    struct tm t0;
    GetNowCst(&t0);
    snprintf(today, sizeof(today), "%04d-%02d-%02d", t0.tm_year + 1900, t0.tm_mon + 1,
             t0.tm_mday);
    if (date.empty() || date == "今天" || date == "今日" || date == "当天") {
        return std::string(today);
    }
    int add = 0;
    if (date == "明天" || date == "明日" || date.find("明天") != std::string::npos ||
        date.find("明日") != std::string::npos) add = 1;
    else if (date == "后天" || date.find("后天") != std::string::npos) add = 2;
    else if (date == "大后天") add = 3;
    else if (date == "三天后" || date == "三天") add = 3;
    else if (date == "四天后" || date == "四天") add = 4;
    else if (date == "五天后" || date == "五天") add = 5;
    else {
        int n = 0;
        if (sscanf(date.c_str(), "%d天后", &n) == 1 || sscanf(date.c_str(), "%d天", &n) == 1) {
            if (n > 0 && n <= 30) add = n;
        }
    }
    if (add > 0) {
        time_t t = time(nullptr) + 8 * 3600 + (time_t)add * 86400;
        struct tm d = {};
        gmtime_r(&t, &d);
        char key[32];
        snprintf(key, sizeof(key), "%04d-%02d-%02d", d.tm_year + 1900, d.tm_mon + 1,
                 d.tm_mday);
        return std::string(key);
    }
    // 已是 YYYY-MM-DD 就原样用；无法识别时退回今天，不让语音直接失败
    if (date.size() == 10 && date[4] == '-' && date[7] == '-') {
        return date;
    }
    // 模型偶尔会传“11月15日/15号”，按今年补全，方便语音直接说日期
    int m = 0, d = 0;
    if (sscanf(date.c_str(), "%d月%d日", &m, &d) == 2 ||
        sscanf(date.c_str(), "%d月%d号", &m, &d) == 2) {
        if (m >= 1 && m <= 12 && d >= 1 && d <= 31) {
            char key[32];
            snprintf(key, sizeof(key), "%04d-%02d-%02d", t0.tm_year + 1900, m, d);
            return std::string(key);
        }
    }
    if (sscanf(date.c_str(), "%d号", &d) == 1 && d >= 1 && d <= 31) {
        char key[32];
        snprintf(key, sizeof(key), "%04d-%02d-%02d", t0.tm_year + 1900, t0.tm_mon + 1, d);
        return std::string(key);
    }
    return std::string(today);
}

std::string DeleteListFromVoice(const PropertyList& props) {
    std::string date = props["date"].value<std::string>();
    std::string title = NormalizeTaskTitle(props["title"].value<std::string>());
    std::string kind = props["kind"].value<std::string>();
    std::string key = VoiceDeleteDateKey(date);
    int kind_filter = -1;
    if (kind == "r" || kind == "routine" || kind == "例行") {
        kind_filter = 0;
    } else if (kind == "t" || kind == "temp" || kind == "临时") {
        kind_filter = 1;
    }
    g_ui_hold_until = time(nullptr) + 240;
    Application::GetInstance().Schedule([key, title, kind_filter]() {
        EnterDeleteMode(key.c_str(), title.c_str(), kind_filter);
    });
    ESP_LOGI(TAG, "voice delete list: date=%s title=%s kind=%d free=%d largest=%d", key.c_str(),
             title.c_str(), kind_filter, (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    return "已进入 " + key + " 的删除列表，上下选任务，OK 进确认，最下面可返回今日";
}

// 语音说完先进待确认页，不直接落库
static std::string NormalizeTaskTitle(const std::string& raw) {
    size_t lead = raw.find_first_not_of(" \n\t");
    if (lead == std::string::npos) {
        return "";
    }
    size_t end = raw.find_last_not_of(" \n\t");
    return raw.substr(lead, end - lead + 1);
}

static bool IsDateKey(const std::string& s) {
    if (s.size() != 10 || s[4] != '-' || s[7] != '-') {
        return false;
    }
    for (size_t i = 0; i < s.size(); i++) {
        if (i == 4 || i == 7) continue;
        if (s[i] < '0' || s[i] > '9') return false;
    }
    int y = 0, m = 0, d = 0;
    if (sscanf(s.c_str(), "%d-%d-%d", &y, &m, &d) != 3) return false;
    return y >= 2000 && y <= 2100 && m >= 1 && m <= 12 && d >= 1 && d <= 31;
}

static std::string FixClockText(const std::string& raw) {
    std::string s = NormalizeTaskTitle(raw);
    // 调试接口/模型可能多编码一层：%253A -> %3A -> :，循环到稳定为止。
    // 每次只替换一个，避免构造额外的大字符串。
    for (int guard = 0; guard < 4; guard++) {
        size_t p = s.find("%3A");
        if (p == std::string::npos) p = s.find("%3a");
        if (p == std::string::npos) break;
        s.replace(p, 3, ":");
    }
    if (s.empty() || s == "全天" || s == "all" || s == "ALL") {
        return "";
    }
    int h = 0, m = 0;
    char tail = 0;
    if (sscanf(s.c_str(), "%d:%d%c", &h, &m, &tail) != 2 || h < 0 || h > 23 || m < 0 || m > 59) {
        ESP_LOGW(TAG, "clock invalid: '%s' -> all-day", s.c_str());
        return "";
    }
    char out[8];
    snprintf(out, sizeof(out), "%02d:%02d", h, m);
    return out;
}

static bool RowsHaveSameItem(const std::string& date, const std::string& title,
                              const std::string& time) {
    // 今天页已经解析出的行是现成的，不加载整份 plan，也不申请连续块。
    // AI/TLS 释放计划缓存时，这条路径仍能拦住今天重复的任务。
    if (date != g_date_key) {
        return false;
    }
    for (int i = 0; i < g_count; i++) {
        if (strcmp(g_rows[i].title, title.c_str()) != 0) {
            continue;
        }
        const char* rt = g_rows[i].time;
        if (strcmp(rt, "全天") == 0) {
            rt = "";
        }
        if (strcmp(rt, time.c_str()) == 0) {
            return true;
        }
    }
    return false;
}

static bool PlanHasSameItem(const std::string& date, const std::string& title,
                            const std::string& time) {
    PlanLock lock(g_plan_mu);
    std::string& plan = g_plan_cache;
    LoadPlanInto(plan);
    size_t vs = 0, ve = 0;
    if (plan.empty() || !FindTopValueSpan(plan, "days", vs, ve) || plan[vs] != '{') {
        return false;
    }
    return DayHasSameItem(plan, vs, ve, date.c_str(), title.c_str(), time.c_str());
}

std::string AddScheduleFromVoice(const PropertyList& props) {
    // 已经有待确认的那就排队，等这条确认完接着弹下一条

    std::string title = NormalizeTaskTitle(props["title"].value<std::string>());
    std::string date = props["date"].value<std::string>();
    std::string time = FixClockText(props["time"].value<std::string>());
    ESP_LOGW(TAG, "voice tool called: title=%s date=%s time=%s pending=%d built=%d free=%d "
             "largest=%d",
             title.c_str(), date.c_str(), time.c_str(), g_pending ? 1 : 0, g_built ? 1 : 0,
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));

    if (title.empty()) {
        return "没有听到具体要做什么，这次没记";
    }

    // 默认标签只做预选；用户可以在确认页第四项改，最终落库以用户选择为准。
    char default_tag[24] = {};
    snprintf(default_tag, sizeof(default_tag), "%s", DefaultTagId());
    ESP_LOGW(TAG, "voice default tag: %s -> %s", title.c_str(), default_tag);

    if (!IsDateKey(date)) {
        struct tm t;
        GetCst(&t);
        char d[16];
        strftime(d, sizeof(d), "%Y-%m-%d", &t);
        date = d;
    }

    std::string rep = props["repeat"].value<std::string>();
    int repeat = 0;
    if (rep == "daily") {
        repeat = 1;
    } else if (rep == "weekday") {
        repeat = 2;
    } else if (rep == "weekly") {
        repeat = 3;
    } else if (rep == "monthly") {
        repeat = 4;
    }
    // 兜底：模型有时把 kind 传成 r 却忘了传 repeat（日志里 repeat 空着、
    // 屏幕高亮停在「临时」），这句就只会写成一条当天临时任务。
    // 既然它明确说了这是例行，就按每天重复处理，别白丢了这个意图。
    if (repeat == 0 && props["kind"].value<std::string>() == "r") {
        repeat = 1;
        ESP_LOGW(TAG, "kind=r but repeat empty, treat as daily: %s", title.c_str());
    }

    // 重复判定在确认页之前完成；重复条目单独成为“重复提示”，不写入、不占确认选项。
    // 多任务里如果当前已有确认页，就把重复条目排进队列（is_dup=1），轮到它时弹提示。
    bool dup = RowsHaveSameItem(date, title, time) ||
               PlanHasSameItem(date, title, time);
    if (dup) {
        ESP_LOGW(TAG, "voice duplicate early: %s %s %s pending=%d pq=%d",
                 title.c_str(), date.c_str(), time.c_str(), g_pending ? 1 : 0, g_pq_n);
        if (g_pending || g_dup_notice) {
            if (g_pq_n >= kPendingQueueMax) {
                return "待确认的已经够多了，先把屏幕上这几条处理掉";
            }
            if (!g_queue.Push(title.c_str(), date.c_str(), time.c_str(), 0, 0, 1, default_tag)) {
                return "待确认的已经够多了，先把屏幕上这几条处理掉";
            }
            g_voice_batch_any = true;
            g_batch_total++;
            ESP_LOGI(TAG, "voice duplicate queued: %s %s %s pq=%d", title.c_str(), date.c_str(),
                     time.c_str(), g_pq_n);
            return "这条重复，等其他条处理完会提示";
        }
        snprintf(g_pending_title, sizeof(g_pending_title), "%s", title.c_str());
        snprintf(g_pending_date, sizeof(g_pending_date), "%s", date.c_str());
        snprintf(g_pending_time, sizeof(g_pending_time), "%s", time.c_str());
        g_pending = false;
        g_dup_notice = true;
        g_dup_has_next = (g_pq_n > 0);
        g_voice_batch_any = false;
        g_batch_index = 1;
        g_batch_total = 1;
        Application::GetInstance().Schedule([]() { Miaowu::Show(); });
        return "计划里已有这条，已跳过";
    }

    // 新一轮语音的第一条先把上一轮批次状态清掉；第二条进队列时再置位
    if (!g_pending && g_pq_n == 0) {
        g_voice_batch_any = false;
        g_batch_index = 1;
        g_batch_total = 1;
    }
    if (g_pending) {
        if (g_pq_n >= kPendingQueueMax) {
            return "待确认的已经够多了，先把屏幕上这几条处理掉";
        }
        if (!g_queue.Push(title.c_str(), date.c_str(), time.c_str(), repeat, 0, 0, default_tag)) {
            return "待确认的已经够多了，先把屏幕上这几条处理掉";
        }
        g_voice_batch_any = true;
        g_batch_total++;
        ESP_LOGI(TAG, "voice queued: %s %s %s repeat=%d", title.c_str(), date.c_str(),
                 time.c_str(), repeat);
        return "又记下一条，等这条确认完接着来";
    }

    snprintf(g_pending_title, sizeof(g_pending_title), "%s", title.c_str());
    snprintf(g_pending_date, sizeof(g_pending_date), "%s", date.c_str());
    snprintf(g_pending_time, sizeof(g_pending_time), "%s", time.c_str());
    snprintf(g_pending_tag, sizeof(g_pending_tag), "%s", default_tag);
    // 识别出"每天/每周"就先把「存为例行」高亮上，和实际写入保持一致
    g_pending_sel = (repeat > 0) ? 1 : 0;
    g_pending_lead = 0;
    g_pending_repeat = repeat;
    g_pending = true;
    g_batch_index = 1;
    g_batch_total = 1;
    g_dup_notice = false;
    g_dup_has_next = false;

    ESP_LOGI(TAG, "voice pending: title=%s date=%s time=%s", g_pending_title, g_pending_date,
             g_pending_time);

    // 同上：不在 MCP 回调里直接建屏，交给主任务排队执行
    ESP_LOGW(TAG, "voice pending set: title=%s pending=%d built=%d free=%d", title.c_str(),
             g_pending ? 1 : 0, g_built ? 1 : 0, (int)esp_get_free_heap_size());
    Application::GetInstance().Schedule([]() { Miaowu::Show(); });
    return "已识别，等用户在屏上确认";
}

// 把喵务配色套到小智的对话界面，语音和议程是同一套视觉
// reapply=true 时再跑一遍 LcdDisplay::SetTheme，把新色真正刷到已有控件上
void ApplyXiaozhiTheme(bool reapply) {
    auto display = Board::GetInstance().GetDisplay();
    if (display == nullptr) {
        return;
    }
    LvglTheme* theme = static_cast<LvglTheme*>(display->GetTheme());
    if (theme == nullptr) {
        return;
    }
    const Palette* p = Pal();
    theme->set_background_color(lv_color_hex(p->bg));
    theme->set_text_color(lv_color_hex(p->text));
    theme->set_chat_background_color(lv_color_hex(p->bg));
    theme->set_user_bubble_color(lv_color_hex(p->sel));
    theme->set_assistant_bubble_color(lv_color_hex(p->sel));
    theme->set_system_bubble_color(lv_color_hex(p->bg));
    theme->set_system_text_color(lv_color_hex(p->dim));
    theme->set_border_color(lv_color_hex(p->sel));

    if (reapply) {
        display->SetTheme(theme);
    }
}

// ---------- 语音界面的小猫头 ----------
static lv_obj_t* g_cat = nullptr;
static lv_timer_t* g_cat_timer = nullptr;
static int g_cat_idx = 0;

// 小智的笑脸是 emoji 字体按字符画出来的，改不了字形，只能把这种纯表情的 label 藏起来，
// 让位给猫头。带文字的聊天气泡不动。
void HideEmojiRec(lv_obj_t* obj) {
    if (obj == nullptr) {
        return;
    }
    if (lv_obj_check_type(obj, &lv_label_class)) {
        const char* t = lv_label_get_text(obj);
        if (t != nullptr && t[0] != '\0' && (unsigned char)t[0] >= 0xF0) {
            size_t len = strlen(t);
            if (len <= 12) {   // 纯表情，或者几个表情连在一起
                lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }
    uint32_t cnt = lv_obj_get_child_count(obj);
    for (uint32_t i = 0; i < cnt; i++) {
        HideEmojiRec(lv_obj_get_child(obj, i));
    }
}

void CatTick(lv_timer_t*) {
    if (g_cat == nullptr) {
        return;
    }
    g_cat_idx = (g_cat_idx + 1) % cat_frame_count;
    lv_image_set_src(g_cat, cat_frames[g_cat_idx]);
    lv_obj_t* scr = lv_obj_get_parent(g_cat);
    if (scr != nullptr) {
        HideEmojiRec(scr);
    }
}

void CatEnsure() {
    lv_obj_t* scr = lv_screen_active();
    if (scr == nullptr) {
        return;
    }
    HideEmojiRec(scr);
    if (g_cat != nullptr) {
        if (lv_obj_get_parent(g_cat) != scr) {
            lv_obj_set_parent(g_cat, scr);
            lv_obj_align(g_cat, LV_ALIGN_CENTER, 0, 4);
        }
        lv_obj_move_foreground(g_cat);
        return;
    }
    g_cat = lv_image_create(scr);
    lv_image_set_src(g_cat, cat_frames[0]);
    lv_obj_align(g_cat, LV_ALIGN_CENTER, 0, 4);
    lv_obj_move_foreground(g_cat);
    g_cat_idx = 0;
    if (g_cat_timer == nullptr) {
        g_cat_timer = lv_timer_create(CatTick, 700, nullptr);
    }
}

void CatDrop() {
    if (g_cat_timer != nullptr) {
        lv_timer_delete(g_cat_timer);
        g_cat_timer = nullptr;
    }
    if (g_cat != nullptr) {
        lv_obj_delete(g_cat);
        g_cat = nullptr;
    }
}

// ---------- 到点提醒 ----------
static bool g_rem_open = false;
static char g_rem_title_buf[80] = {};
static char g_rem_time_buf[8] = {};
static char g_rem_key[48] = {};   // 日期+id+分钟，同一分钟内不重复弹
static lv_obj_t* g_rem_head = nullptr;
static lv_obj_t* g_rem_title = nullptr;
static lv_obj_t* g_rem_when = nullptr;
static lv_obj_t* g_rem_note = nullptr;      // 提醒页里放这条任务的备注全文
static char g_rem_note_buf[600] = {};
static lv_obj_t* g_rem_tip = nullptr;

// 日历页
static lv_obj_t* g_cal_head = nullptr;
static lv_obj_t* g_cal_tip = nullptr;
static lv_obj_t* g_cal_grid[42] = {};
static int g_cal_y = 0, g_cal_m = 0, g_cal_d = 0;

// 全部条目页
static lv_obj_t* g_list_head = nullptr;
static lv_obj_t* g_list_box = nullptr;
static lv_obj_t* g_list_row[kListRows] = {};
static lv_obj_t* g_list_bar[kListRows] = {};   // 每一行左侧那条标签色，和今天页保持一致
static lv_obj_t* g_list_time[kListRows] = {};
static lv_obj_t* g_list_title[kListRows] = {};
static lv_timer_t* g_rem_timer = nullptr;
static char g_rem_id[24] = {};
static uint32_t g_rem_start = 0;
uint32_t g_rem_snd_at = 0;   // 上一次响提示音的时刻，用来做循环
// 开机一次性把两块「日程正文」缓冲都留到上限（10240）。
// 为什么必须提前留：这份正文 8~9.6KB，堆一共三十来 KB，网页一边在传 47KB 页面、
// LVGL 一边在画、lwIP 又占着 pbuf，最大连续块经常不足 10KB。
// 每次内容变长（8519→9596）都要重新申请一块，失败就是 bad_alloc → abort 重启。
// 预留之后这些 resize 全在原块上做，这条崩溃路径就彻底没了
void ReservePlanBufs() {
    PlanLock lock(g_plan_mu);
    std::string* bufs[] = {&g_plan_cache};
    // 两块常驻缓冲一共要占十几 KB。以前一次留到 10240×2，把 TLS(4K in + 4K out)
    // 和 LVGL 的空间挤没了：连接起来后空闲只剩 16KB，语音一跑最大连续块掉到 3KB，
    // TLS 重连握手连续失败 —— 表现就是「AI 说了话，屏幕上什么都不弹」。
    // 单缓冲后只留这一块：直接预留到 10,240，逐日分段替换时不再申请新连续块。
    // 旧的双缓冲各 7,168 一共 14KB；现在一块 10KB，反而省了约 4KB。
    // 如果开机连续块不够，先留 4,096，等 TLS 结束后的 ReReserve 再补到 10,240。
    // 容量按当前最大连续块分档。原来只有 4,096 / 10,240 两档，
    // 10,752 的连续块也被判成“不够 11,264”，只能退到 4,096（实际 4,328），
    // 计划一超过 4.3KB 就扩容失败。现在 10,752 也能拿到 10,240；
    // 8,704 拿到 8,192；7,680 拿到 7,168。
    int largest = (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    // 一次性把常驻容量锁在 8KB；连续块不够时退到 6KB；再不够就保持现状。
    // 之后所有路径都不 release/shrink，避免 TLS 重连后再抢大块。
    size_t per = 0;
    if ((size_t)largest >= kPlanCapTarget + 4096) {
        per = kPlanCapTarget;
    } else if ((size_t)largest >= kPlanCapMin + 2048) {
        per = kPlanCapMin;
    }
    for (auto b : bufs) {
        if (per == 0 || b->capacity() >= per) {
            continue;
        }
        if ((size_t)largest < per + 2048) {
            ESP_LOGW(TAG, "plan bufs: skip reserve %u, largest=%d", (unsigned)per,
                     (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            continue;
        }
        b->reserve(per);
    }
    ESP_LOGI(TAG, "plan bufs reserved cache=%u free=%d largest=%d",
             (unsigned)g_plan_cache.capacity(),
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

bool RemActive() { return g_rem_open; }

// ---------- 日期小工具（统一按东八区算，不依赖 TZ） ----------
time_t DayStamp(int y, int m, int d) {
    struct tm t = {};
    t.tm_year = y - 1900;
    t.tm_mon = m - 1;
    t.tm_mday = d;
    t.tm_hour = 12;
    t.tm_isdst = 0;
    return timegm(&t) - 8 * 3600;
}


int WeekdayOf(int y, int m, int d) {
    struct tm t = {};
    t.tm_year = y - 1900;
    t.tm_mon = m - 1;
    t.tm_mday = d;
    t.tm_hour = 12;
    t.tm_isdst = 0;
    time_t ts = timegm(&t);
    struct tm o;
    gmtime_r(&ts, &o);
    return o.tm_wday;
}

int DaysInMonth(int y, int m) {
    static const int kDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    int d = kDays[(m >= 1 && m <= 12) ? m - 1 : 0];
    if (m == 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) {
        d = 29;
    }
    return d;
}

// ---------- 日历页 ----------
void BuildCalendar() {
    PlanLock lock(g_plan_mu);
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageCalendar] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageCalendar], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageCalendar], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageCalendar], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageCalendar], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageCalendar], 0, 0);
    lv_obj_clear_flag(g_scr[kPageCalendar], LV_OBJ_FLAG_SCROLLABLE);

    g_cal_head = lv_label_create(g_scr[kPageCalendar]);
    lv_label_set_text(g_cal_head, "--");
    lv_obj_align(g_cal_head, LV_ALIGN_TOP_MID, 0, 8);

    // 星期标注按 7 个格子分别摆，才不会和下面的日期错位
    static const char* kWeekHead[7] = {"日", "一", "二", "三", "四", "五", "六"};
    for (int c = 0; c < 7; c++) {
        lv_obj_t* wk = lv_label_create(g_scr[kPageCalendar]);
        lv_obj_set_size(wk, 32, 20);
        lv_obj_set_style_text_align(wk, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(wk, lv_color_hex(p->dim), 0);
        lv_label_set_text(wk, kWeekHead[c]);
        lv_obj_align(wk, LV_ALIGN_TOP_LEFT, 8 + c * 32, 34);
    }

    for (int i = 0; i < 42; i++) {
        g_cal_grid[i] = lv_label_create(g_scr[kPageCalendar]);
        lv_obj_set_size(g_cal_grid[i], 32, 26);
        lv_obj_set_style_text_align(g_cal_grid[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_radius(g_cal_grid[i], 4, 0);
        lv_obj_align(g_cal_grid[i], LV_ALIGN_TOP_LEFT, 8 + (i % 7) * 32, 56 + (i / 7) * 27);
        lv_label_set_text(g_cal_grid[i], "");
    }

    // 日历这页要留一行操作提示：长按 OK 是把浏览日期拉回今天
    g_cal_tip = lv_label_create(g_scr[kPageCalendar]);
    lv_obj_set_width(g_cal_tip, LV_SIZE_CONTENT);
    lv_label_set_long_mode(g_cal_tip, LV_LABEL_LONG_CLIP);
    lv_label_set_text(g_cal_tip, "长按OK返回今日");
    lv_obj_set_style_text_color(g_cal_tip, lv_color_hex(p->dim), 0);
    lv_obj_align(g_cal_tip, LV_ALIGN_BOTTOM_MID, 0, -6);
}

void RenderCalendar() {
    if (g_scr[kPageCalendar] == nullptr) {
        return;
    }
    const Palette* p = Pal();
    if (g_cal_y <= 0 || g_cal_m < 1 || g_cal_m > 12) {
        struct tm init_tm;
        GetNowCst(&init_tm);
        g_cal_y = init_tm.tm_year + 1900;
        g_cal_m = init_tm.tm_mon + 1;
        if (g_cal_d < 1) {
            g_cal_d = init_tm.tm_mday;
        }
    }
    lv_obj_set_style_bg_color(g_scr[kPageCalendar], lv_color_hex(p->bg), 0);
    lv_obj_set_style_text_color(g_scr[kPageCalendar], lv_color_hex(p->text), 0);

    char hb[32];
    snprintf(hb, sizeof(hb), "%d年%d月", g_cal_y, g_cal_m);
    lv_label_set_text(g_cal_head, hb);
    lv_obj_set_style_text_color(g_cal_head, lv_color_hex(p->text), 0);
    if (g_cal_tip != nullptr) {
        lv_obj_set_style_text_color(g_cal_tip, lv_color_hex(p->dim), 0);
    }

    // 今天用强调色实心块标出来
    struct tm now_tm;
    GetNowCst(&now_tm);
    int ty = now_tm.tm_year + 1900;
    int tymo = now_tm.tm_mon + 1;
    int tyd = now_tm.tm_mday;

    int first_wd = WeekdayOf(g_cal_y, g_cal_m, 1);   // 0 = 周日
    int days = DaysInMonth(g_cal_y, g_cal_m);
    for (int i = 0; i < 42; i++) {
        int day = i - first_wd + 1;
        if (day < 1 || day > days) {
            lv_label_set_text(g_cal_grid[i], "");
            lv_obj_set_style_bg_opa(g_cal_grid[i], LV_OPA_TRANSP, 0);
            continue;
        }
        char db[16];
        snprintf(db, sizeof(db), "%d", day);
        lv_label_set_text(g_cal_grid[i], db);
        bool sel = (day == g_cal_d);
        bool is_today = (g_cal_y == ty && g_cal_m == tymo && day == tyd);
        uint32_t cell_bg = p->sel;
        uint32_t cell_fg = p->text;
        bool cell_fill = false;
        if (is_today) {                 // 今天：实心强调色 + 反白字
            cell_bg = p->accent;
            cell_fg = p->bg;
            cell_fill = true;
        } else if (sel) {               // 选中的其他日子：选中底色 + 强调字
            cell_bg = p->sel;
            cell_fg = p->accent;
            cell_fill = true;
        }
        lv_obj_set_style_bg_opa(g_cal_grid[i], cell_fill ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_color(g_cal_grid[i], lv_color_hex(cell_bg), 0);
        lv_obj_set_style_text_color(g_cal_grid[i], lv_color_hex(cell_fg), 0);
    }
}

// ---------- 全部条目页 ----------
void BuildList() {
    // 只建 LVGL 控件，不读计划；不要把 g_plan_mu 横跨整次建屏。
    // 之前在这里持锁创建 12 行控件，httpd 同步会在锁上等十几秒。
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageList] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageList], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageList], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageList], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageList], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageList], 0, 0);
    lv_obj_clear_flag(g_scr[kPageList], LV_OBJ_FLAG_SCROLLABLE);

    g_list_head = lv_label_create(g_scr[kPageList]);
    lv_label_set_text(g_list_head, "全部安排");
    lv_obj_align(g_list_head, LV_ALIGN_TOP_LEFT, 10, 6);

    g_list_box = lv_obj_create(g_scr[kPageList]);
    // 底部留 22px 给备注行（原来是 252 顶到底，没有位置放备注）
    lv_obj_set_size(g_list_box, 232, 210);
    lv_obj_align(g_list_box, LV_ALIGN_TOP_MID, 0, 32);
    lv_obj_set_style_bg_opa(g_list_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(g_list_box, 0, 0);
    lv_obj_set_style_pad_all(g_list_box, 0, 0);
    lv_obj_set_flex_flow(g_list_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_scroll_dir(g_list_box, LV_DIR_VER);

    for (int i = 0; i < kListRows; i++) {
        g_list_row[i] = lv_obj_create(g_list_box);
        lv_obj_set_size(g_list_row[i], 228, 30);
        lv_obj_set_style_radius(g_list_row[i], 4, 0);
        lv_obj_set_style_border_width(g_list_row[i], 0, 0);
        lv_obj_set_style_pad_all(g_list_row[i], 0, 0);
        lv_obj_set_style_bg_opa(g_list_row[i], LV_OPA_TRANSP, 0);
        lv_obj_clear_flag(g_list_row[i], LV_OBJ_FLAG_SCROLLABLE);

        // 左边这条色条跟今天页一样代表标签；没有标签才退回类型色
        g_list_bar[i] = lv_obj_create(g_list_row[i]);
        lv_obj_set_size(g_list_bar[i], 4, 14);
        lv_obj_align(g_list_bar[i], LV_ALIGN_LEFT_MID, 5, 0);
        lv_obj_set_style_radius(g_list_bar[i], 2, 0);
        lv_obj_set_style_border_width(g_list_bar[i], 0, 0);
        lv_obj_set_style_pad_all(g_list_bar[i], 0, 0);
        lv_obj_set_style_bg_opa(g_list_bar[i], LV_OPA_COVER, 0);
        lv_obj_clear_flag(g_list_bar[i], LV_OBJ_FLAG_SCROLLABLE);

        g_list_time[i] = lv_label_create(g_list_row[i]);
        lv_obj_align(g_list_time[i], LV_ALIGN_LEFT_MID, 15, 0);
        lv_obj_set_width(g_list_time[i], 56);
        lv_label_set_long_mode(g_list_time[i], LV_LABEL_LONG_CLIP);
        lv_label_set_text(g_list_time[i], "");

        g_list_title[i] = lv_label_create(g_list_row[i]);
        lv_obj_align(g_list_title[i], LV_ALIGN_LEFT_MID, 75, 0);
        lv_obj_set_width(g_list_title[i], 143);
        lv_label_set_long_mode(g_list_title[i], LV_LABEL_LONG_CLIP);
        lv_label_set_text(g_list_title[i], "");

        lv_obj_add_flag(g_list_row[i], LV_OBJ_FLAG_HIDDEN);
    }

    // 底部常驻一行备注：跟随列表里选中的那条，长文本跑马灯滚，
    // 和今天页下方那一行是同一套排版和节奏
    g_list_note_box = lv_obj_create(g_scr[kPageList]);
    lv_obj_set_size(g_list_note_box, 228, 22);
    lv_obj_align(g_list_note_box, LV_ALIGN_TOP_LEFT, 6, 246);
    lv_obj_set_style_radius(g_list_note_box, 0, 0);
    lv_obj_set_style_border_width(g_list_note_box, 0, 0);
    lv_obj_set_style_pad_all(g_list_note_box, 0, 0);
    lv_obj_set_style_bg_opa(g_list_note_box, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(g_list_note_box, LV_OBJ_FLAG_SCROLLABLE);

    g_list_note_label = lv_label_create(g_list_note_box);
    lv_obj_align(g_list_note_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_text_color(g_list_note_label, lv_color_hex(p->dim), 0);
    lv_label_set_text(g_list_note_label, "");

    g_list_tip = lv_label_create(g_scr[kPageList]);
    lv_label_set_text(g_list_tip, "OK 完成 · 到顶再按上返回");
    lv_obj_set_style_text_color(g_list_tip, lv_color_hex(p->dim), 0);
    lv_obj_align(g_list_tip, LV_ALIGN_BOTTOM_MID, 0, -8);
    lv_obj_add_flag(g_list_tip, LV_OBJ_FLAG_HIDDEN);   // 这页不要底部提示了

    // 删除模式专用：底部固定两行「日历」「返回」。普通列表隐藏。
    g_list_cal = lv_obj_create(g_scr[kPageList]);
    lv_obj_set_size(g_list_cal, 228, 24);
    lv_obj_align(g_list_cal, LV_ALIGN_BOTTOM_MID, 0, -86);
    lv_obj_set_style_radius(g_list_cal, 4, 0);
    lv_obj_set_style_border_width(g_list_cal, 0, 0);
    lv_obj_set_style_pad_all(g_list_cal, 0, 0);
    lv_obj_set_style_bg_opa(g_list_cal, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(g_list_cal, LV_OBJ_FLAG_SCROLLABLE);
    g_list_cal_lbl = lv_label_create(g_list_cal);
    lv_label_set_text(g_list_cal_lbl, "日历 · 选择日期");
    lv_obj_align(g_list_cal_lbl, LV_ALIGN_LEFT_MID, 8, 0);
    lv_obj_set_style_text_color(g_list_cal_lbl, lv_color_hex(p->dim), 0);
    lv_obj_add_flag(g_list_cal, LV_OBJ_FLAG_HIDDEN);

    g_list_back = lv_obj_create(g_scr[kPageList]);
    lv_obj_set_size(g_list_back, 228, 24);
    lv_obj_align(g_list_back, LV_ALIGN_BOTTOM_MID, 0, -60);
    lv_obj_set_style_radius(g_list_back, 4, 0);
    lv_obj_set_style_border_width(g_list_back, 0, 0);
    lv_obj_set_style_pad_all(g_list_back, 0, 0);
    lv_obj_set_style_bg_opa(g_list_back, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(g_list_back, LV_OBJ_FLAG_SCROLLABLE);
    g_list_back_lbl = lv_label_create(g_list_back);
    lv_label_set_text(g_list_back_lbl, "← 返回今日");
    lv_obj_align(g_list_back_lbl, LV_ALIGN_LEFT_MID, 8, 0);
    lv_obj_set_style_text_color(g_list_back_lbl, lv_color_hex(p->dim), 0);
    lv_obj_add_flag(g_list_back, LV_OBJ_FLAG_HIDDEN);
}

void RenderList() {
    if (g_scr[kPageList] == nullptr) {
        return;
    }
    const Palette* p = Pal();
    lv_obj_set_style_bg_color(g_scr[kPageList], lv_color_hex(p->bg), 0);
    lv_obj_set_style_text_color(g_scr[kPageList], lv_color_hex(p->text), 0);
    // 普通列表超过 5 条时，底部追加一个“返回今日”行；短按 OK 返回，
    // 长按 OK 仍走原来的列表页返回逻辑，两条出口都保留。
    bool normal_back = (!g_del_mode && g_count > 5);
    if (g_del_mode) {
        if (g_list_sel < 0) g_list_sel = 0;
        if (g_list_sel > g_count + 1) g_list_sel = g_count + 1;
    } else {
        int total = g_count + (normal_back ? 1 : 0);
        if (g_list_sel >= total) {
            g_list_sel = (total > 0) ? total - 1 : 0;
        }
        if (g_list_sel < 0) {
            g_list_sel = 0;
        }
    }

    // 32 条任务不可能建 32 个 LVGL 行对象；只建 kListRows 个，滚动时改映射。
    // 选中项始终落在可见窗口内，删除列表的“日历/返回”两行不受偏移影响。
    int max_off = (g_count > kListRows) ? (g_count - kListRows) : 0;
    if (g_list_sel < g_list_off) {
        g_list_off = g_list_sel;
    }
    if (g_list_sel >= g_list_off + kListRows) {
        g_list_off = g_list_sel - kListRows + 1;
    }
    if (g_list_off < 0) {
        g_list_off = 0;
    }
    if (g_list_off > max_off) {
        g_list_off = max_off;
    }

    int mm = 0, dd = 0;
    if (sscanf(g_date_key, "%*d-%d-%d", &mm, &dd) == 2) {
        // use pinned date
    } else {
        struct tm vt;
        GetCst(&vt);
        mm = vt.tm_mon + 1;
        dd = vt.tm_mday;
    }
    char hb[48];
    snprintf(hb, sizeof(hb), "%d月%d日 共 %d 条", mm, dd, g_count);
    lv_label_set_text(g_list_head, hb);
    lv_obj_set_style_text_color(g_list_head, lv_color_hex(p->text), 0);
    if (g_list_box != nullptr) {
        lv_obj_set_size(g_list_box, 232, g_del_mode ? 180 : 210);
    }
    if (g_list_note_box != nullptr) {
        // 普通列表底部有“返回”行时，把备注行让出来，避免两行叠在一起。
        if (g_del_mode || normal_back) lv_obj_add_flag(g_list_note_box, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_clear_flag(g_list_note_box, LV_OBJ_FLAG_HIDDEN);
    }

    for (int i = 0; i < kListRows; i++) {
        int idx = g_list_off + i;
        if (idx < g_count) {
            const RowData& r = g_rows[idx];
            lv_label_set_text(g_list_time[i], r.time);
            lv_label_set_text(g_list_title[i], r.title);
            // 和今天页一致：完成只让标题变灰，时间保留例行蓝 / 临时橙
            uint32_t bar = r.color ? r.color : (r.kind ? p->temp : p->routine);
            lv_obj_set_style_bg_color(g_list_bar[i], lv_color_hex(bar), 0);
            uint32_t tcol = r.kind ? p->temp : p->routine;
            lv_obj_set_style_text_color(g_list_time[i], lv_color_hex(tcol), 0);
            uint32_t ttl = r.done ? p->dim : (r.late ? p->late : p->text);
            lv_obj_set_style_text_color(g_list_title[i], lv_color_hex(ttl), 0);

            bool s = (g_list_sel == idx);
            lv_obj_set_style_bg_opa(g_list_row[i], s ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_color(g_list_row[i], lv_color_hex(p->sel), 0);
            lv_obj_clear_flag(g_list_row[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(g_list_row[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (g_list_sel >= g_list_off && g_list_sel < g_list_off + kListRows &&
        g_list_sel < g_count) {
        lv_obj_scroll_to_view(g_list_row[g_list_sel - g_list_off], LV_ANIM_OFF);
        ListNoteShowSel(g_list_sel);
    }
    if (g_list_cal != nullptr) {
        if (g_del_mode) {
            lv_obj_clear_flag(g_list_cal, LV_OBJ_FLAG_HIDDEN);
            bool s = (g_list_sel == g_count);
            lv_obj_set_style_bg_opa(g_list_cal, s ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_color(g_list_cal, lv_color_hex(p->sel), 0);
            lv_obj_set_style_text_color(g_list_cal_lbl,
                                        lv_color_hex(s ? p->accent : p->dim), 0);
        } else {
            lv_obj_add_flag(g_list_cal, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (g_list_back != nullptr) {
        if (g_del_mode || normal_back) {
            // 删除列表放在日历上方；普通长列表直接压在最底部。
            lv_obj_align(g_list_back, LV_ALIGN_BOTTOM_MID, 0, g_del_mode ? -60 : -4);
            lv_obj_clear_flag(g_list_back, LV_OBJ_FLAG_HIDDEN);
            bool s = g_del_mode ? (g_list_sel == g_count + 1) : (g_list_sel == g_count);
            lv_obj_set_style_bg_opa(g_list_back, s ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_color(g_list_back, lv_color_hex(p->sel), 0);
            lv_obj_set_style_text_color(g_list_back_lbl,
                                        lv_color_hex(s ? p->accent : p->dim), 0);
        } else {
            lv_obj_add_flag(g_list_back, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

void BuildRemind() {
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageRemind] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageRemind], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageRemind], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageRemind], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageRemind], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageRemind], 0, 0);
    lv_obj_clear_flag(g_scr[kPageRemind], LV_OBJ_FLAG_SCROLLABLE);

    g_rem_head = lv_label_create(g_scr[kPageRemind]);
    lv_label_set_text(g_rem_head, "到点了");
    lv_obj_align(g_rem_head, LV_ALIGN_TOP_MID, 0, 52);

    g_rem_title = lv_label_create(g_scr[kPageRemind]);
    lv_obj_set_width(g_rem_title, 208);
    lv_obj_set_style_text_align(g_rem_title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_rem_title, LV_LABEL_LONG_WRAP);
    lv_label_set_text(g_rem_title, "");
    lv_obj_align(g_rem_title, LV_ALIGN_TOP_MID, 0, 92);

    g_rem_when = lv_label_create(g_scr[kPageRemind]);
    lv_label_set_text(g_rem_when, "");
    lv_obj_align(g_rem_when, LV_ALIGN_TOP_MID, 0, 146);

    // 备注占中间那一块：宽 208、最多 6 行，够一般备注整段读完；
    // 再长的就截住，别把底下的 OK/上下 提示顶掉
    g_rem_note = lv_label_create(g_scr[kPageRemind]);
    lv_obj_set_size(g_rem_note, 208, 116);
    lv_obj_set_style_text_align(g_rem_note, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_rem_note, LV_LABEL_LONG_WRAP);
    lv_label_set_text(g_rem_note, "");
    lv_obj_align(g_rem_note, LV_ALIGN_TOP_MID, 0, 178);

    g_rem_tip = lv_label_create(g_scr[kPageRemind]);
    lv_label_set_text(g_rem_tip, "OK 完成 · 上下关");
    lv_obj_align(g_rem_tip, LV_ALIGN_BOTTOM_MID, 0, -10);
}

void RenderRemind() {
    if (g_scr[kPageRemind] == nullptr) {
        return;
    }
    const Palette* p = Pal();
    lv_obj_set_style_bg_color(g_scr[kPageRemind], lv_color_hex(p->bg), 0);
    lv_obj_set_style_text_color(g_scr[kPageRemind], lv_color_hex(p->text), 0);
    lv_label_set_text(g_rem_head, "到点了");
    lv_obj_set_style_text_color(g_rem_head, lv_color_hex(p->accent), 0);
    lv_label_set_text(g_rem_title, g_rem_title_buf);
    lv_obj_set_style_text_color(g_rem_title, lv_color_hex(p->text), 0);
    lv_label_set_text(g_rem_when, g_rem_time_buf);
    lv_obj_set_style_text_color(g_rem_when, lv_color_hex(p->dim), 0);
    if (g_rem_note) {
        lv_label_set_text(g_rem_note, g_rem_note_buf);
        lv_obj_set_style_text_color(g_rem_note, lv_color_hex(p->text), 0);
    }
    lv_obj_set_style_text_color(g_rem_tip, lv_color_hex(p->dim), 0);
}

// 提醒音不再临时把音量顶到 100%，始终使用用户当前设置的音量。
// 音量 0 时提醒只亮屏弹窗、不强行出声；提醒每 6 秒补一轮的节奏保留。


void RemShow(const char* id, const char* title, const char* time) {
    if (g_scr[kPageRemind] == nullptr) {
        BuildRemind();
    }
    if (g_scr[kPageRemind] == nullptr || g_rem_head == nullptr || g_rem_title == nullptr ||
        g_rem_when == nullptr || g_rem_note == nullptr || g_rem_tip == nullptr) {
        ESP_LOGE(TAG, "reminder page build failed free=%d largest=%d, skip show",
                 (int)esp_get_free_heap_size(),
                 (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        return;
    }
    snprintf(g_rem_id, sizeof(g_rem_id), "%s", id);
    {
        // 提醒弹窗里直接把备注全文摆出来：到点人就在屏前，滚着看不舒服
        const char* bare = strrchr(id, '|');
        bare = bare ? bare + 1 : id;
        g_rem_note_buf[0] = 0;
        NoteLookup(bare, g_rem_note_buf, sizeof(g_rem_note_buf));
    }
    snprintf(g_rem_title_buf, sizeof(g_rem_title_buf), "%s", title);
    snprintf(g_rem_time_buf, sizeof(g_rem_time_buf), "%s", time);
    g_rem_open = true;
    g_rem_start = (uint32_t)(esp_timer_get_time() / 1000);
    // 提醒必须把人叫醒：息屏状态下先把背光点亮（NoteActivity 顺带把空闲计时清零）
    NoteActivity();
    RenderRemind();
    g_page = kPageRemind;
    lv_screen_load(g_scr[kPageRemind]);
    ESP_LOGI(TAG, "reminder show: %s %s", title, time);

    // 到点了先响一声，这一步不依赖服务器；音量跟随当前设置，音量 0 时保持静音
    std::string say_str;
    (void)say_str;
    g_rem_snd_at = (uint32_t)(esp_timer_get_time() / 1000);
    // 音量 0 时只弹窗，不进入播放队列；避免 codec 最小音量仍有残响。
    if (g_cfg.volume > 0) {
        Application::GetInstance().Schedule([]() {
            Application::GetInstance().PlaySound(Lang::Sounds::OGG_EXCLAMATION);
        });
    }
}

void RemClose(bool mark_done) {
    if (mark_done && g_rem_id[0] != '\0') {
        if (ToggleDone(g_rem_id)) {
            Refresh();
        }
    }
    g_rem_id[0] = '\0';
    g_rem_open = false;
    g_page = kPageToday;
    if (g_scr[kPageToday] != nullptr) {
        lv_screen_load(g_scr[kPageToday]);
    }
}

void ReminderTick(lv_timer_t*) {
    if (!g_active) {
        return;
    }

    // 调试抓帧不能长期占着串口，否则 HTTP/页面切换会被像素流拖住。
    MiaowuScreenShotTick();

    uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000);

    // 顶栏电量不能只在建屏/Refresh 时刷：CW2017 的 SOC 会慢慢变，
    // 页面一直停在今日页时否则会一直显示开机时的百分比。
    // 10 秒一次足够，读一次 I2C 很轻；只在今日页有电量标签。
    static uint32_t last_bat_ui_ms = 0;
    if (g_page == kPageToday && (uint32_t)(ms - last_bat_ui_ms) >= 10000) {
        last_bat_ui_ms = ms;
        UpdateStatusLine();
    }

    // 扫描在主任务里跑完了，回到这里刷列表
    ApplyScanResultIfReady();

    // WiFi 页空列表就自己接着补扫
    WifiScanPump();

    // 后台地址变了：只改那一行文字，不为这个整页重建
    if (g_ip_dirty) {
        g_ip_dirty = 0;
        if (g_page == kPageToday && g_ip_label) {
            int noted = (g_count > kMaxRows) ? (kMaxRows - 1) : g_count;
            if (!(g_sel >= 0 && g_sel < noted)) {
                NoteLineShowIp();   // 正在显示备注时别被 IP 刷新盖掉
            }
        }
        // 关于页那行也显示后台地址：它常常是先建屏、后拿到 IP，
        // 只刷今天页的话关于页会一直停在 0.0.0.0
        if (g_page == kPageAbout) {
            RenderAbout();
        }
    }

    // 网页改过日程：在 lv_timer 里（主任务）重新读盘并重画，别在 httpd 里建屏
    if (g_plan_dirty_ui) {
        g_plan_dirty_ui = 0;
        PlanLock prime(g_plan_mu);
        LoadPlanInto(g_plan_cache);   // 复用同一块缓冲，别每分钟再要一块 8.3KB
        g_plan_cache_at = ms;
        if (g_page == kPageToday || g_page == kPageList) {
            Refresh();
        }
    }

    // 太久没操作就关背光；off_sec 为 0 表示不熄屏。
    // AI 会话（连接/聆听/说/播放尾音）没有按键也会持续几十秒，
    // 这段时间不能按“上一次按键”算，否则话还没说完就黑屏。
    // 用 CanEnterSleepMode 覆盖状态机、音频通道和播放队列，
    // 没真正回到 Idle 前只续计时；等回到喵务屏再重新走完整 off_sec。
    if (g_last_act == 0) {
        g_last_act = ms;
    }
    if (!g_dimmed && g_cfg.off_sec > 0) {
        if (!Application::GetInstance().CanEnterSleepMode()) {
            g_last_act = ms;
        } else if ((uint32_t)(ms - g_last_act) > (uint32_t)g_cfg.off_sec * 1000) {
            auto bl = Board::GetInstance().GetBacklight();
            if (bl) {
                bl->SetBrightness(0, true);
                g_dimmed = true;
                ESP_LOGI(TAG, "screen dimmed after %d s idle", g_cfg.off_sec);
            }
        }
    }

    // 底栏的日期时间每分钟走一次
    static int last_minute = -1;
    struct tm tt;
    GetCst(&tt);
    if (tt.tm_min != last_minute) {
        bool first = (last_minute < 0);
        last_minute = tt.tm_min;
        SaveClockToRtc();
        SaveClockToNvs();
        // 顶栏日期不再带时间（时间会把 20px 的日期撑宽、右侧压到电量），
        // 日期和星期走统一绘制入口；看别的日期时只显示日期并清掉时钟。
        if (g_date != nullptr && g_page == kPageToday) {
            RenderDateHead();
        }
        // 每走过一分钟就把「逾期」重算一遍再重画。
        // 以前只在进页面/改数据时算一次，页面一直开着的话任务过了点也不会变红，
        // 看着就像"逾期不标红"，非得退出去重进才生效。
        // 这里只按当前时钟改内存里的 late 标记，不重新解析 plan 缓冲，
        // 免得和 httpd 那边正在收的 PUT 抢同一块 std::string
        if (!first && (g_page == kPageToday || g_page == kPageList)) {
            RecountLate();
            if (g_page == kPageToday) {
                RenderRows();
            } else {
                RenderList();
            }
        }
    }

    // 提醒层最多挂 60 秒，超时自动收，算没打勾
    // 一条提醒最多占 25 秒，超时自动收，算没打勾
    if (g_rem_open) {
        if (ms - g_rem_start > 30000) {
            RemClose(false);
        } else if (ms - g_rem_snd_at > 6000) {
            // 一轮提示音 3.1 秒，每 6 秒补一轮，30 秒里能响四五次。
            // 音量跟随用户设置，不再临时顶到 100%。
            g_rem_snd_at = ms;
            NoteActivity();   // 提醒挂着的 30 秒里别中途熄屏（off_sec 可能短于 30s）
            // 音量 0 时只保留弹窗和亮屏，不补响。
            if (g_cfg.volume > 0) {
                Application::GetInstance().Schedule([]() {
                    Application::GetInstance().PlaySound(Lang::Sounds::OGG_EXCLAMATION);
                });
            }
        }
        return;
    }

    // 只在校验/切出当天数组这一小段持计划锁；后面的 cJSON、提醒弹窗和
    // LVGL 绘制都可能耗时，不能一直占着 g_plan_mu，否则 httpd 的 /api/plan
    // 会一直等锁，后台看起来就是“进入删除列表后同步卡死”。
    std::string arr_txt;
    char date[16] = {};
    {
        PlanLock snapshot(g_plan_mu);
        if (g_plan_cache.empty() || (ms - g_plan_cache_at) > 60000) {
            LoadPlanInto(g_plan_cache);   // 复用同一块缓冲，别每分钟再要一块 8.3KB
            g_plan_cache_at = ms;
        }
        if (g_plan_cache.empty()) {
            return;
        }

        struct tm t;
        GetCst(&t);
        strftime(date, sizeof(date), "%Y-%m-%d", &t);
        // 到了零点要自动翻到新的一天，否则屏幕停在昨天的数据上。
        // 删除列表的日期是用户钉住的，不能跟着真实日期翻。
        if (!g_del_mode && strcmp(date, g_date_key) != 0) {
            Refresh();
        }

        // 这一趟每秒都跑一次。以前是整份 5KB 日程建树（四百来个节点），
        // 一秒重建一遍，堆被切得稀碎，紧接着插入一条日程就申请不到内存直接 abort。
        // 这里只切出「当天那一段」来解析，节点数从几百降到几个
        if (!SliceArray(g_plan_cache, date, arr_txt)) {
            return;
        }
    }
    int now_min = 0;
    {
        struct tm t2;
        GetCst(&t2);
        now_min = t2.tm_hour * 60 + t2.tm_min;
    }
    cJSON* arr = cJSON_Parse(arr_txt.c_str());
    if (arr == nullptr) {
        return;
    }
    if (cJSON_IsArray(arr)) {
        int n = cJSON_GetArraySize(arr);
        for (int i = 0; i < n && !g_rem_open; i++) {
            cJSON* it = cJSON_GetArrayItem(arr, i);
            if (cJSON_IsTrue(cJSON_GetObjectItem(it, "done"))) {
                continue;
            }
            cJSON* jt = cJSON_GetObjectItem(it, "time");
            if (!cJSON_IsString(jt) || jt->valuestring[0] == '\0') {
                continue;
            }
            int hh = 0, mm = 0;
            if (sscanf(jt->valuestring, "%d:%d", &hh, &mm) != 2) {
                continue;
            }
            int lead = 0;
            cJSON* jl = cJSON_GetObjectItem(it, "lead");
            if (cJSON_IsNumber(jl)) {
                lead = jl->valueint;
            }
            if (lead < 0) {
                continue;
            }
            if (now_min != hh * 60 + mm - lead) {
                continue;
            }
            cJSON* jtitle = cJSON_GetObjectItem(it, "title");
            cJSON* jid = cJSON_GetObjectItem(it, "id");
            if (!cJSON_IsString(jtitle) || !cJSON_IsString(jid)) {
                continue;
            }
            // 同一分钟同一条只弹一次，防止刷新事件把界面重建成空壳后反复弹
            char key[48];
            snprintf(key, sizeof(key), "%s|%s|%d", date, jid->valuestring, now_min);
            if (strcmp(key, g_rem_key) == 0) {
                continue;
            }
            snprintf(g_rem_key, sizeof(g_rem_key), "%s", key);
            RemShow(jid->valuestring, jtitle->valuestring, jt->valuestring);
        }
    }
    cJSON_Delete(arr);
}

// ---------- 渲染 ----------
void RenderRows() {
    // 今日页可能已被 TLS/低内存裁剪释放；如果排队的 RenderRows 在裁剪后执行，
    // g_empty/g_date 等指针已经悬空，必须在入口直接丢弃。
    if (g_scr[kPageToday] == nullptr || g_empty == nullptr || g_date == nullptr) {
        return;
    }
    // 只要今日页重绘，日期行就必须跟着当前视图重算；不能依赖调用方先走 Refresh。
    RenderDateHead();
    const Palette* p = Pal();
    lv_obj_set_style_text_color(g_empty, lv_color_hex(p->dim), 0);
    // 选中某条任务时这一行显示它的备注；选中设置/日期/“还有 N 条”时回到后台地址
    int noted = (g_count > kMaxRows) ? (kMaxRows - 1) : g_count;
    if (g_sel >= 0 && g_sel < noted) {
        NoteLineShowTask(g_sel);
    } else {
        NoteLineShowIp();
    }
    if (g_setting_label) {
        lv_obj_set_style_text_color(g_setting_label,
                                    lv_color_hex(g_sel == g_count ? p->text : p->dim), 0);
    }
    if (g_tip[kPageToday]) {
        lv_obj_set_style_text_color(g_tip[kPageToday], lv_color_hex(p->dim), 0);
    }

    // 超过 5 条时折成 4 条 + 一行“还有 N 条”，按 OK 看全部
    int shown = (g_count > kMaxRows) ? (kMaxRows - 1) : g_count;

    // 顶部日期行：选中时高亮，按 OK 打开日历
    bool date_sel = (g_sel < 0);
    lv_obj_set_style_bg_opa(g_date, date_sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_color(g_date, lv_color_hex(p->sel), 0);
    lv_obj_set_style_text_color(g_date, lv_color_hex(date_sel ? p->accent : p->text), 0);

    for (int i = 0; i < kMaxRows; i++) {
        if (i < shown) {
            const RowData& r = g_rows[i];
            lv_label_set_text(g_row_time[i], r.time);
            lv_label_set_text(g_row_title[i], r.title);

            // 色条永远代表"标签"：已完成的条目也只是文字变灰、右侧点变色，
            // 色条不变，否则做完几条就整列变成灰的，看着像"标签颜色没了"
            uint32_t bar = r.color ? r.color : (r.kind ? p->temp : p->routine);
            lv_obj_set_style_bg_color(g_row_bar[i], lv_color_hex(bar), 0);
            // 逾期只把标题文字标红，时间仍按「例行/临时」上色——
            // 时间也跟着变红的话，一眼就看不出这条是例行还是临时了。
            // 同理，打完勾之后也只有标题变灰：时间保留「例行蓝 / 临时橙」，
            // 完成与否不改变这条的类型辨识（以前 done 会把时间一起变灰）
            uint32_t tcol = r.kind ? p->temp : p->routine;
            lv_obj_set_style_text_color(g_row_time[i], lv_color_hex(tcol), 0);
            uint32_t ttl = r.done ? p->dim : (r.late ? p->late : p->text);
            lv_obj_set_style_text_color(g_row_title[i], lv_color_hex(ttl), 0);

            bool s = (g_sel == i);
            lv_obj_set_style_bg_opa(g_row[i], s ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_color(g_row[i], lv_color_hex(p->sel), 0);
            lv_obj_clear_flag(g_row[i], LV_OBJ_FLAG_HIDDEN);

            if (r.done) {
                lv_obj_set_style_bg_color(g_row_dot[i], lv_color_hex(p->done), 0);
                lv_obj_clear_flag(g_row_dot[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(g_row_dot[i], LV_OBJ_FLAG_HIDDEN);
            }
        } else if (i == shown && g_count > kMaxRows) {
            // 第 5 行让位给“还有 N 条”
            char more[32];
            snprintf(more, sizeof(more), "还有 %d 条 ›", g_count - shown);
            lv_label_set_text(g_row_time[i], "");
            lv_label_set_text(g_row_title[i], more);
            lv_obj_set_style_bg_color(g_row_bar[i], lv_color_hex(p->accent), 0);
            lv_obj_set_style_text_color(g_row_time[i], lv_color_hex(p->dim), 0);
            lv_obj_set_style_text_color(g_row_title[i], lv_color_hex(p->accent), 0);

            bool s = (g_sel == i);
            lv_obj_set_style_bg_opa(g_row[i], s ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_color(g_row[i], lv_color_hex(p->sel), 0);
            lv_obj_add_flag(g_row_dot[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(g_row[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(g_row[i], LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (g_count == 0) {
        lv_obj_clear_flag(g_empty, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(g_empty, LV_OBJ_FLAG_HIDDEN);
    }

    // 设置行：选中态和列表最后一格同款
    bool set_sel = (g_sel == g_count);
    lv_obj_set_style_bg_opa(g_setting_row, set_sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_color(g_setting_row, lv_color_hex(p->sel), 0);
}

void UpdateStatusLine() {
    const Palette* p = Pal();
    int level = 0;
    bool charging = false;
    bool discharging = false;
    const bool has_bat = Board::GetInstance().GetBatteryLevel(level, charging, discharging);

    // 离线就红一下，跟逾期标题同色，不额外引入第四种颜色
    if (g_wifi != nullptr) {
        const bool online = strcmp(g_ip, "0.0.0.0") != 0;
        lv_label_set_text(g_wifi, online ? LV_SYMBOL_WIFI : LV_SYMBOL_WARNING);
        lv_obj_set_style_text_color(g_wifi, lv_color_hex(online ? p->dim : p->late), 0);
    }

    // 电量：充电走强调色，低于 20% 走警示红，其余保持次要色，顶栏整体还是安静的
    uint32_t bat_col = p->dim;
    if (has_bat) {
        if (charging) {
            bat_col = p->accent;
        } else if (level <= 20) {
            bat_col = p->late;
        }
    }

    if (g_bat != nullptr) {
        const char* sym = LV_SYMBOL_BATTERY_EMPTY;
        if (has_bat) {
            if (charging) {
                sym = LV_SYMBOL_CHARGE;
            } else if (level > 75) {
                sym = LV_SYMBOL_BATTERY_FULL;
            } else if (level > 50) {
                sym = LV_SYMBOL_BATTERY_3;
            } else if (level > 25) {
                sym = LV_SYMBOL_BATTERY_2;
            } else if (level > 10) {
                sym = LV_SYMBOL_BATTERY_1;
            }
        }
        lv_obj_set_style_text_color(g_bat, lv_color_hex(bat_col), 0);
        lv_label_set_text(g_bat, sym);
    }

    if (g_bat_pct != nullptr) {
        char buf[8];
        if (has_bat) {
            snprintf(buf, sizeof(buf), "%d%%", level);
        } else {
            snprintf(buf, sizeof(buf), "--");
        }
        lv_obj_set_style_text_color(g_bat_pct, lv_color_hex(bat_col), 0);
        lv_label_set_text(g_bat_pct, buf);
    }
}

// 设置页可调项：亮度 / 音量 / 息屏时间 / 主题，统一为短按 OK 进入调整态，
// 上下键改值，再短按 OK 确认退出。亮度/音量不循环；息屏/主题是枚举值，循环切换。
void BuildRefreshAll();

static void StepSettingValue(int dir) {
    if (dir == 0 || g_set_edit < 0) {
        return;
    }
    static const int kBrightness[] = {20, 40, 60, 80, 100};
    static const int kVolume[] = {0, 25, 50, 75, 100};
    int next = 0;
    if (g_set_edit == 0) {
        int cur = g_cfg.brightness;
        next = cur;
        if (dir > 0) {
            for (int i = 0; i < 5; i++) {
                if (kBrightness[i] > cur) {
                    next = kBrightness[i];
                    break;
                }
            }
        } else {
            for (int i = 4; i >= 0; i--) {
                if (kBrightness[i] < cur) {
                    next = kBrightness[i];
                    break;
                }
            }
        }
        if (next != cur) {
            g_cfg.brightness = next;
            auto bl = Board::GetInstance().GetBacklight();
            if (bl) {
                bl->SetBrightness(static_cast<uint8_t>(next), true);
            }
            SaveCfg();
            ESP_LOGI(TAG, "setting step: brightness=%d", next);
        }
    } else if (g_set_edit == 1) {
        int cur = g_cfg.volume;
        next = cur;
        if (dir > 0) {
            for (int i = 0; i < 5; i++) {
                if (kVolume[i] > cur) {
                    next = kVolume[i];
                    break;
                }
            }
        } else {
            for (int i = 4; i >= 0; i--) {
                if (kVolume[i] < cur) {
                    next = kVolume[i];
                    break;
                }
            }
        }
        if (next != cur) {
            g_cfg.volume = next;
            auto ac = Board::GetInstance().GetAudioCodec();
            if (ac) {
                ac->SetOutputVolume(next);
            }
            SaveCfg();
            ESP_LOGI(TAG, "setting step: volume=%d", next);
        }
    } else if (g_set_edit == 2) {
        // 20 / 40 / 60 / 不熄屏，上下键循环切换
        static const int kOffs[] = {20, 40, 60, 0};
        int cur = g_cfg.off_sec;
        int idx = 0;
        for (int i = 0; i < 4; i++) {
            if (kOffs[i] == cur) {
                idx = i;
            }
        }
        next = kOffs[(idx + (dir > 0 ? 1 : 3)) % 4];
        if (next != cur) {
            g_cfg.off_sec = next;
            SaveCfg();
            ESP_LOGI(TAG, "setting step: off_sec=%d", next);
        }
    } else if (g_set_edit == 3) {
        // 主题只有两种，上/下都切到另一面，避免出现“按了没反应”的方向
        next = g_cfg.light ? 0 : 1;
        if (next != g_cfg.light) {
            g_cfg.light = next;
            SaveCfg();
            BuildRefreshAll();
            // 喵务自己的配色刷完后，立即把小智界面（猫头/聆听中/对话框）也同步，
            // 否则设置页改了主题、回语音界面还是旧配色。
            ApplyXiaozhiTheme(true);
            ESP_LOGI(TAG, "setting step: theme=%s", next ? "light" : "dark");
        }
    }
}

void RenderSettings() {
    // /api/dev/theme 可以在设置页还没 build 时触发 RefreshAll；
    // 这里没有判空就写 LVGL，会直接 Load access fault 重启。
    if (g_scr[kPageSettings] == nullptr) {
        return;
    }
    const Palette* p = Pal();
    lv_obj_set_style_bg_color(g_scr[kPageSettings], lv_color_hex(p->bg), 0);
    lv_obj_set_style_text_color(g_scr[kPageSettings], lv_color_hex(p->text), 0);

    char v[24];
    for (int i = 0; i < kSetCount; i++) {
        if (g_set_val[i] == nullptr || g_set_name[i] == nullptr || g_set_row[i] == nullptr) {
            continue;
        }
        switch (i) {
            case 0: snprintf(v, sizeof(v), "%d%%", g_cfg.brightness); break;
            case 1: snprintf(v, sizeof(v), "%d%%", g_cfg.volume); break;
            case 2:
                if (g_cfg.off_sec <= 0) {
                    snprintf(v, sizeof(v), "不熄屏");
                } else {
                    snprintf(v, sizeof(v), "%d 秒", g_cfg.off_sec);
                }
                break;
            case 3: snprintf(v, sizeof(v), "%s", g_cfg.light ? "浅色" : "深色"); break;
            case 4: {
                auto& wm = WifiManager::GetInstance();
                std::string cur = wm.IsConnected() ? wm.GetSsid() : std::string();
                if (cur.empty()) {
                    snprintf(v, sizeof(v), "选择");
                } else {
                    snprintf(v, sizeof(v), "%s", cur.c_str());
                }
                break;
            }
            case 5: snprintf(v, sizeof(v), "%s", g_offline_mode ? "已开启" : "已关闭"); break;
            case 6: snprintf(v, sizeof(v), "›"); break;
            default: snprintf(v, sizeof(v), "›"); break;
        }
        lv_label_set_text(g_set_val[i], v);
        lv_obj_set_style_text_color(g_set_name[i], lv_color_hex(p->text), 0);
        bool editing = (g_set_edit == i);
        // 调整态用主题 accent 高亮数字：深色是暖黄、浅色是深橙，
        // 都压在各自的选中底色上，避免浅色主题下用浅色字看不清。
        lv_obj_set_style_text_color(g_set_val[i],
                                    lv_color_hex(editing ? p->accent : p->routine), 0);

        bool s = (g_set_sel == i);
        lv_obj_set_style_bg_opa(g_set_row[i], s ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_color(g_set_row[i], lv_color_hex(p->sel), 0);
    }
    // 设置页不显示底部操作提示：菜单行已经占满屏幕，提示会被遮挡。
}

void RenderAbout() {
    // 关于页按需建屏、离开就被释放：控件指针这时已经是悬空的，
    // 主题切换时无条件调过来写就会把 LVGL 拖死重启
    if (g_scr[kPageAbout] == nullptr) {
        return;
    }
    const Palette* p = Pal();
    lv_obj_set_style_bg_color(g_scr[kPageAbout], lv_color_hex(p->bg), 0);
    lv_obj_set_style_text_color(g_scr[kPageAbout], lv_color_hex(p->text), 0);

    lv_label_set_text(g_about_line[0], "今日喵务");
    lv_obj_set_style_text_color(g_about_line[0], lv_color_hex(p->text), 0);

    lv_label_set_text(g_about_line[1], "v" MIAOWU_VERSION);
    lv_obj_set_style_text_color(g_about_line[1], lv_color_hex(p->dim), 0);

    char line[40];
    bool has_ip = g_ip[0] && strcmp(g_ip, "0.0.0.0") != 0 && strcmp(g_ip, "--") != 0;
    snprintf(line, sizeof(line), "%s", has_ip ? g_ip : "未联网");
    lv_label_set_text(g_about_line[2], line);
    lv_obj_set_style_text_color(g_about_line[2], lv_color_hex(p->routine), 0);

    lv_label_set_text(g_about_line[3], "手机登录进入后台");
    lv_obj_set_style_text_color(g_about_line[3], lv_color_hex(p->text), 0);

    lv_label_set_text(g_about_line[4], "老猫 出品");
    lv_obj_set_style_text_color(g_about_line[4], lv_color_hex(p->dim), 0);

    if (g_tip[kPageAbout]) {
        lv_obj_set_style_text_color(g_tip[kPageAbout], lv_color_hex(p->dim), 0);
    }
}

// 主题切换后把三页底色和文字色一起重刷
void BuildRefreshAll() {
    const Palette* p = Pal();
    for (int i = 0; i < 3; i++) {
        if (g_scr[i]) {
            lv_obj_set_style_bg_color(g_scr[i], lv_color_hex(p->bg), 0);
            lv_obj_set_style_text_color(g_scr[i], lv_color_hex(p->text), 0);
        }
    }
    Refresh();
    RenderSettings();
    RenderAbout();
}

// 调试口：把确认页以给定内容调出来（不落库），只为取一张真机截图
void LoadPage(Page page);

esp_err_t HandleDevConfirm(httpd_req_t* req) {
    char qbuf[512] = {};
    size_t qlen = httpd_req_get_url_query_len(req) + 1;
    char title[64] = "交日报", time[8] = "17:00", date[16] = {};
    int repeat = 0;
    int sel = -1;
    int commit = 0;
    if (qlen > 1 && qlen <= sizeof(qbuf) && httpd_req_get_url_query_str(req, qbuf, qlen) == ESP_OK) {
        char v[256];
        if (httpd_query_key_value(qbuf, "title", v, sizeof(v)) == ESP_OK) {
            // httpd 不解码百分号，中文标题得自己解，否则屏上直接显示成 %E4%BA...
            char dec[64];
            size_t dn = 0;
            auto hexv = [](char c) -> int {
                if (c >= '0' && c <= '9') return c - '0';
                if (c >= 'a' && c <= 'f') return c - 'a' + 10;
                return c - 'A' + 10;
            };
            for (size_t i = 0; v[i] != '\0' && dn + 1 < sizeof(dec); i++) {
                if (v[i] == '%' && v[i + 1] && v[i + 2] &&
                    isxdigit((unsigned char)v[i + 1]) &&
                    isxdigit((unsigned char)v[i + 2])) {
                    dec[dn++] = (char)((hexv(v[i + 1]) << 4) | hexv(v[i + 2]));
                    i += 2;
                } else if (v[i] == '+') {
                    dec[dn++] = ' ';
                } else {
                    dec[dn++] = v[i];
                }
            }
            dec[dn] = '\0';
            snprintf(title, sizeof(title), "%s", dec);
        }
        if (httpd_query_key_value(qbuf, "time", v, sizeof(v)) == ESP_OK) {
            snprintf(time, sizeof(time), "%.7s", v);
        }
        if (httpd_query_key_value(qbuf, "repeat", v, sizeof(v)) == ESP_OK) {
            repeat = atoi(v);
        }
        // sel / commit 是给自动化验的：sel 模拟屏上手动改选（0 临时 / 1 例行），
        // commit=1 再走一遍和按 OK 完全相同的落库路径
        if (httpd_query_key_value(qbuf, "sel", v, sizeof(v)) == ESP_OK) {
            sel = atoi(v);
        }
        if (httpd_query_key_value(qbuf, "commit", v, sizeof(v)) == ESP_OK) {
            commit = atoi(v);
        }
    }
    time_t stamp = 0;
    ::time(&stamp);
    struct tm tm_now;
    localtime_r(&stamp, &tm_now);
    strftime(date, sizeof(date), "%Y-%m-%d", &tm_now);
    snprintf(g_pending_title, sizeof(g_pending_title), "%s", title);
    snprintf(g_pending_time, sizeof(g_pending_time), "%s", time);
    snprintf(g_pending_date, sizeof(g_pending_date), "%s", date);
    snprintf(g_pending_tag, sizeof(g_pending_tag), "%s", DefaultTagId());
    g_pending_repeat = repeat;
    g_pending_lead = 0;
    g_pending_sel = (sel >= 0 && sel <= 4) ? sel : (repeat > 0 ? 1 : 0);
    g_pending = true;
    Application::GetInstance().Schedule([commit]() {
        auto display = Board::GetInstance().GetDisplay();
        DisplayLockGuard lock(display);
        if (g_pending) {
            LoadPage(kPageConfirm);
        }
        // commit=1：和用户按 OK 走同一条路，验「手动改成临时」到底落成什么
        if (commit && g_pending) {
            Miaowu::OnKeyOk();
        }
    });
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

// 调试口：切主题（设置页第 3 项那条路径），复现「切换主题重启」用
esp_err_t HandleDevTheme(httpd_req_t* req) {
    int light = -1;
    if (httpd_req_get_url_query_len(req) > 0) {
        char q[64] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[8] = {0};
            if (httpd_query_key_value(q, "l", v, sizeof(v)) == ESP_OK) {
                light = atoi(v);
            }
        }
    }
    Application::GetInstance().Schedule([light]() {
        if (light >= 0) {
            g_cfg.light = light ? 1 : 0;
        } else {
            g_cfg.light = g_cfg.light ? 0 : 1;
        }
        SaveCfg();
        ESP_LOGI(TAG, "dev theme: light=%d page=%d", (int)g_cfg.light, (int)g_page);
        BuildRefreshAll();
        // 同步小智语音界面的主题；RenderSettings 已做空页保护
        ApplyXiaozhiTheme(true);
        RenderSettings();
    });
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

// 调试口：直接切页，抓不同页面的真机截图用
// 调试口：直接挪选中项，抓「备注行」在不同选中态下的效果用
static int g_dev_sel_pending = -999;
esp_err_t HandleDevSel(httpd_req_t* req) {
    int i = 0;
    bool has = false;
    if (httpd_req_get_url_query_len(req) > 0) {
        char q[48] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[8] = {0};
            if (httpd_query_key_value(q, "i", v, sizeof(v)) == ESP_OK) {
                i = atoi(v);
                has = true;
            }
        }
    }
    if (!has) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "i");
    }
    g_dev_sel_pending = i;
    Application::GetInstance().Schedule([]() {
        if (g_dev_sel_pending == -999) {
            return;
        }
        auto display = Board::GetInstance().GetDisplay();
        DisplayLockGuard lock(display);
        NoteActivity();   // 抓帧时要先亮屏，不然截出来是全黑
        int want = g_dev_sel_pending;
        g_dev_sel_pending = -999;
        // 在「全部安排」页上调试时，i 指的是列表里的行，用它换选中行看备注
        if (g_page == kPageList && want >= 0 && want < g_count) {
            g_list_sel = want;
            RenderList();
            return;
        }
        g_sel = want;
        RenderRows();
    });
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

// 调试口：/api/dev/key?k=up|down|ok 直接走真实按键逻辑，用来在不动手的前提下复现导航
// 调试口：进入删除模式，不执行删除；用来在没有语音时验证屏幕二次确认
esp_err_t HandleDevDel(httpd_req_t* req) {
    char date[32] = {};
    int idx = 0;
    if (httpd_req_get_url_query_len(req) > 0) {
        char q[64] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[16] = {0};
            if (httpd_query_key_value(q, "date", v, sizeof(v)) == ESP_OK) {
                snprintf(date, sizeof(date), "%.15s", v);
            }
            if (httpd_query_key_value(q, "i", v, sizeof(v)) == ESP_OK) idx = atoi(v);
        }
    }
    if (date[0] == '\0') {
        struct tm t;
        GetNowCst(&t);
        snprintf(date, sizeof(date), "%04d-%02d-%02d", t.tm_year + 1900, t.tm_mon + 1, t.tm_mday);
    }
    Application::GetInstance().Schedule([date, idx]() {
        auto display = Board::GetInstance().GetDisplay();
        DisplayLockGuard lock(display);
        EnterDeleteMode(date, "");
        if (idx >= 0 && idx < g_count) {
            g_list_sel = idx;
            RenderList();
        }
    });
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

// 调试口参数解码：浏览器/curl 会把中文标题转成 %E5%88...，httpd 不自动解码
static void DevUrlDecode(const char* in, char* out, size_t out_len) {
    size_t o = 0;
    for (size_t i = 0; in[i] && o + 1 < out_len; ++i) {
        if (in[i] == '%' && in[i + 1] && in[i + 2] &&
            isxdigit((unsigned char)in[i + 1]) &&
            isxdigit((unsigned char)in[i + 2])) {
            int hi = isdigit((unsigned char)in[i + 1]) ? in[i + 1] - '0'
                     : (tolower((unsigned char)in[i + 1]) - 'a' + 10);
            int lo = isdigit((unsigned char)in[i + 2]) ? in[i + 2] - '0'
                     : (tolower((unsigned char)in[i + 2]) - 'a' + 10);
            out[o++] = (char)((hi << 4) | lo);
            i += 2;
        } else {
            out[o++] = in[i];
        }
    }
    out[o] = '\0';
}

// 调试口：用 HTTP 走一遍真实的语音删除定位函数，用来抓「语音删除重启」的日志
esp_err_t HandleDevVDel(httpd_req_t* req) {
    char title[64] = {};
    char date[16] = {};
    if (httpd_req_get_url_query_len(req) > 0) {
        char q[128] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[64] = {0};
            if (httpd_query_key_value(q, "title", v, sizeof(v)) == ESP_OK) {
                DevUrlDecode(v, title, sizeof(title));
            }
            if (httpd_query_key_value(q, "date", v, sizeof(v)) == ESP_OK) {
                snprintf(date, sizeof(date), "%.10s", v);
            }
        }
    }
    ESP_LOGW(TAG, "dev vdel: title=%s date=%s free=%d largest=%d", title, date,
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    PropertyList props({
        Property("title", kPropertyTypeString, std::string(title)),
        Property("date", kPropertyTypeString, std::string(date)),
    });
    std::string r = DeleteScheduleFromVoice(props);
    ESP_LOGW(TAG, "dev vdel done: %s free=%d largest=%d", r.c_str(),
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_send(req, r.c_str(), HTTPD_RESP_USE_STRLEN);
}

// 调试口：模拟 AI 调 self.schedule.add，用来回归确认页、多任务队列和重复提示。
esp_err_t HandleDevAdd(httpd_req_t* req) {
    char qbuf[512] = {};
    size_t qlen = httpd_req_get_url_query_len(req) + 1;
    char title[64] = "测试新建";
    char time[8] = "09:00";
    char date[16] = {};
    char repeat[16] = {};
    char kind[8] = {};
    struct tm now = {};
    GetNowCst(&now);
    strftime(date, sizeof(date), "%Y-%m-%d", &now);
    if (qlen > 1 && qlen <= sizeof(qbuf) && httpd_req_get_url_query_str(req, qbuf, qlen) == ESP_OK) {
        char v[256];
        if (httpd_query_key_value(qbuf, "title", v, sizeof(v)) == ESP_OK) {
            DevUrlDecode(v, title, sizeof(title));
        }
        if (httpd_query_key_value(qbuf, "date", v, sizeof(v)) == ESP_OK) {
            snprintf(date, sizeof(date), "%.10s", v);
        }
        if (httpd_query_key_value(qbuf, "time", v, sizeof(v)) == ESP_OK) {
            DevUrlDecode(v, time, sizeof(time));
        }
        if (httpd_query_key_value(qbuf, "repeat", v, sizeof(v)) == ESP_OK) {
            snprintf(repeat, sizeof(repeat), "%.15s", v);
        }
        if (httpd_query_key_value(qbuf, "kind", v, sizeof(v)) == ESP_OK) {
            snprintf(kind, sizeof(kind), "%.7s", v);
        }
    }
    PropertyList props({
        Property("title", kPropertyTypeString, std::string(title)),
        Property("date", kPropertyTypeString, std::string(date)),
        Property("time", kPropertyTypeString, std::string(time)),
        Property("repeat", kPropertyTypeString, std::string(repeat)),
        Property("kind", kPropertyTypeString, std::string(kind)),
    });
    std::string r = AddScheduleFromVoice(props);
    ESP_LOGW(TAG, "dev add: %s %s %s repeat=%s kind=%s -> %s", title, date, time, repeat, kind,
             r.c_str());
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_send(req, r.c_str(), HTTPD_RESP_USE_STRLEN);
}

esp_err_t HandleDevKey(httpd_req_t* req) {    char k[8] = {0};
    if (httpd_req_get_url_query_len(req) > 0) {
        char q[32] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            httpd_query_key_value(q, "k", k, sizeof(k));
        }
    }
    bool up = (strcmp(k, "up") == 0);
    bool down = (strcmp(k, "down") == 0);
    bool ok = (strcmp(k, "ok") == 0);
    bool lng = (strcmp(k, "long") == 0);
    if (!up && !down && !ok && !lng) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "k");
    }
    Application::GetInstance().Schedule([up, down, ok, lng]() {
        if (lng) {
            Miaowu::OnKeyLongOk();
        } else if (ok) {
            Miaowu::OnKeyOk();
        } else if (up) {
            Miaowu::OnKeyUp();
        } else if (down) {
            Miaowu::OnKeyDown();
        }
    });
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

// 调试口：触发一次和“今日页长按 OK”等价的开始监听，用来复现连续进 AI 的失败。
esp_err_t HandleDevAi(httpd_req_t* req) {
    char a[8] = {0};
    if (httpd_req_get_url_query_len(req) > 0) {
        char q[32] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            httpd_query_key_value(q, "a", a, sizeof(a));
        }
    }
    if (strcmp(a, "toggle") == 0) {
        Application::GetInstance().ToggleChatState();
    } else {
        Application::GetInstance().StartListening();
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

esp_err_t HandleDevPage(httpd_req_t* req) {    int p = 0;
    if (httpd_req_get_url_query_len(req) > 0) {
        char q[64] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[8] = {0};
            if (httpd_query_key_value(q, "p", v, sizeof(v)) == ESP_OK) {
                p = atoi(v);
            }
        }
    }
    if (p == 3) {
        g_queue.Clear();
    }
    // 按键页必须走「WiFi 页 → 选 AP → 密码页」的真实路径；
    // 直接 /api/dev/page?p=8 会让按键格只显示“输入密码”，禁止这个非正常入口。
    if (p == (int)kPageKey) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":0,\"err\":\"wifi path required\"}",
                               HTTPD_RESP_USE_STRLEN);
    }
    if (p == 98) {
        // 调试口：把配网提示屏摆出来（猫头居中），核对刷机后联网界面的效果
        Application::GetInstance().Schedule([]() {
            Miaowu::Hide();
            auto display = Board::GetInstance().GetDisplay();
            display->SetStatus("配网模式");
            display->SetEmotion("gear");
            display->SetChatMessage("system", "热点 Miaowu-1C89\n浏览器访问\nhttp://192.168.4.1");
            Miaowu::ChatFaceOn();
        });
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
    }
#ifdef MIAOWU_DEBUG_PAGES
    if (p == 94) {
        // 调试口：模拟一次语音连续下 6 条任务（只进待确认队列，不落库）
        char t[32] = {0};
        if (httpd_req_get_url_query_len(req) > 0) {
            char q[64] = {0};
            if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
                httpd_query_key_value(q, "t", t, sizeof(t));
            }
        }
        if (t[0] == 0) {
            snprintf(t, sizeof(t), "起床");
        }
        std::string tstr(t);
        Application::GetInstance().Schedule([tstr]() {
            for (int i = 0; i < 6; i++) {
                std::vector<Property> pv;
                pv.push_back(Property("title", kPropertyTypeString, tstr));
                pv.push_back(Property("date", kPropertyTypeString, std::string("2026-11-14")));
                pv.push_back(Property("time", kPropertyTypeString,
                                      std::string(i % 2 ? "09:00" : "08:00")));
                pv.push_back(Property("kind", kPropertyTypeString, std::string("t")));
                pv.push_back(Property("repeat", kPropertyTypeString, std::string("")));
                PropertyList props(pv);
                AddScheduleFromVoice(props);
                ESP_LOGW(TAG, "debug voice batch %d free=%d largest=%d", i,
                         (int)esp_get_free_heap_size(),
                         (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            }
        });
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
    }
    if (p == 95) {
        // 调试口：强制断 WiFi，验证 MQTT/TLS 断线重连与内存释放
        Application::GetInstance().Schedule([]() {
            ESP_LOGW(TAG, "debug: force wifi disconnect, free=%d largest=%d",
                     (int)esp_get_free_heap_size(),
                     (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            esp_wifi_disconnect();
        });
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
    }
    if (p == 96) {
        // 调试口：模拟 MQTT 断线，先还日程缓冲再释放 UI，检查 TLS 连续块
        Application::GetInstance().Schedule([]() {
            MiaowuReleasePlanBufsForTls();
            MiaowuTrimUiForTls();
        });
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
    }
    if (p == 97) {
        // 调试口：模拟 MQTT 断线时的 UI 全量释放，再按需重建
        Application::GetInstance().Schedule([]() {
            MiaowuTrimUiForTls();
            Miaowu::Show();
        });
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
    }
#endif  // MIAOWU_DEBUG_PAGES
    if (p == 99) {
        // 调试口：直接切到小智对话界面并把猫头露出来，方便核对猫头位置
        Application::GetInstance().Schedule([]() {
            Miaowu::Hide();
            Miaowu::ChatFaceOn();
        });
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
    }
    // p96 在未开启 MIAOWU_DEBUG_PAGES 时也要能用：只做 TLS 释放，不按 Page 加载，
    // 用来复现“今日页已被裁掉、AI 仍在会话中”的真实低内存窗口。
    if (p == 96) {
        Application::GetInstance().Schedule([]() {
            MiaowuReleasePlanBufsForTls();
            MiaowuTrimUiForTls();
        });
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
    }
    // p96/p97 在未开启 MIAOWU_DEBUG_PAGES 时会落到这里；不能把 96/97 当成
    // Page 枚举去访问 g_scr[]，否则越界读会直接把堆写坏。
    if (p < 0 || p > (int)kPageKey) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"ok\":0,\"err\":\"bad page\"}", HTTPD_RESP_USE_STRLEN);
    }
    Application::GetInstance().Schedule([p]() {
        auto display = Board::GetInstance().GetDisplay();
        DisplayLockGuard lock(display);
        // 调试口直接切页时，删除模式必须跟着当前页面一起收口。
        // 否则 page0 + g_del_mode=1 会让下一次 AI 启动被预检直接拒绝。
        if (g_del_mode && p != (int)kPageList) {
            ESP_LOGW(TAG, "dev page leaves delete mode: p=%d", p);
            g_del_mode = false;
            g_del_confirm = false;
            g_list_sel = 0;
        }
        LoadPage(static_cast<Page>(p));
    });
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

void RecountLate() {
    // 和 ParseToday 里那套判定保持一致：只有「看的是今天或更早」才算逾期，
    // 日期按数字比而不是字符串比
    struct tm now_tm;
    GetNowCst(&now_tm);
    char tk[16];
    strftime(tk, sizeof(tk), "%Y-%m-%d", &now_tm);
    int dy = 0, dm = 0, dd = 0, ty = 0, tm3 = 0, td = 0;
    bool date_ok = (sscanf(g_date_key, "%d-%d-%d", &dy, &dm, &dd) == 3) &&
                   (sscanf(tk, "%d-%d-%d", &ty, &tm3, &td) == 3);
    int cmp_day = 0;
    if (date_ok) {
        cmp_day = (dy != ty) ? (dy - ty) : ((dm != tm3) ? (dm - tm3) : (dd - td));
    }
    bool not_future = date_ok && cmp_day <= 0;
    int mins_now = now_tm.tm_hour * 60 + now_tm.tm_min;

    for (int i = 0; i < g_count; i++) {
        RowData& r = g_rows[i];
        if (r.done || strchr(r.time, ':') == nullptr) {
            r.late = false;
            continue;
        }
        int th = 0;
        int tm2 = 0;
        if (sscanf(r.time, "%d:%d", &th, &tm2) != 2) {
            r.late = false;
            continue;
        }
        r.late = not_future && (cmp_day < 0 || (mins_now > th * 60 + tm2));
    }
}

void Refresh() {
    // 删除模式有自己钉住的日期；任何后台同步/零点刷新都不能把 g_date_key
    // 拉回今天，否则用户刚打开的“某天删除列表”会突然变成今日页/设置行。
    if (g_del_mode) {
        ParseToday();
        RenderList();
        return;
    }
    // 今日页可能被按需释放（进设置/确认页时为了给 TLS/音频腾连续内存），
    // 这时不能再往已删除的 label 写字，否则就是 lv_label_set_text 里死等。
    if (g_scr[kPageToday] == nullptr || g_date == nullptr) {
        return;
    }
    struct tm t;
    GetCst(&t);
    strftime(g_date_key, sizeof(g_date_key), "%Y-%m-%d", &t);

    // 今天显示「日期 星期 时间」，两侧留给 wifi 和电量；
    // 看别的日期时只显示日期并居中，提示这不是今天
    RenderDateHead();
    // 第一次拿到可信日期就落一次 NVS（后续 5 分钟节流），
    // 这样即使刚开机就拔电，也有日期可恢复。
    SaveClockToNvs();

    ParseToday();
    // 选中范围：-1 日期行 / 0..count-1 任务 / count 设置行
    if (g_sel > g_count) {
        g_sel = g_count;
    }
    if (g_sel < -1) {
        g_sel = -1;
    }
    // 开机默认停到「设置」行：那一行显示后台地址，抬头就能看到怎么连；
    // 上下键选到任务之后，这一行才变成那条任务的备注
    static bool sel_home = false;
    static int prev_count = -1;
    bool was_settings = (prev_count >= 0 && g_sel >= prev_count);
    if (!sel_home) {
        g_sel = g_count;
        sel_home = true;
    } else if (was_settings) {
        // 开机时列表还没拿到，条数从 0 变 4 之后「设置」行也跟着往下移，
        // 不跟的话选中项会掉到第 0/1 条任务上
        g_sel = g_count;
    }
    prev_count = g_count;

    RenderRows();
    UpdateStatusLine();
    ESP_LOGI(TAG, "refresh date=%s count=%d sel=%d pin=%ld raw=%ld", g_date_key, g_count, g_sel,
             (long)g_pin_time, (long)time(nullptr));
}


// ---------- WiFi 设置 ----------
// 顶部固定一行 WiFi 总开关，下面放 6 条 AP；240px 屏刚好放得下
static constexpr int kWifiRows = 6;

struct WifiEntry {
    char ssid[33];
    int8_t rssi;
    bool enc;
    uint8_t bssid[6];
    uint8_t ch;
};
static WifiEntry g_ap[kWifiRows] = {};
static int g_ap_count = 0;
static int g_ap_sel = -1;  // 没有热点时 -1；0..count-1 = AP
static volatile bool g_scan_running = false;
static volatile bool g_scan_done = false;
static uint32_t g_scan_t0 = 0;
static int g_scan_retry = 0;
static uint32_t g_scan_last_try = 0;

static lv_obj_t* g_ap_head = nullptr;
static lv_obj_t* g_ap_row[kWifiRows] = {};
static lv_obj_t* g_ap_tip = nullptr;
static lv_obj_t* g_wifi_back = nullptr;
static bool g_wifi_back_sel = false;

static char g_key_ssid[33] = "";
// 固定数组：内存紧的时候 std::string 每次扩容都可能抛异常，异常被禁用就直接 abort
static char g_key_pass[64] = "";
static int g_key_pass_len = 0;

// 屏上键盘：8 列 × 4 行字符格，下面一排功能格，一共 36 个位置线性走
static constexpr int kPadCols = 7;
static constexpr int kPadRows = 4;
static constexpr int kPadN = kPadCols * kPadRows;
static constexpr int kPadBack = kPadN;
static constexpr int kPadShift = kPadN + 1;
static constexpr int kPadDone = kPadN + 2;
static constexpr int kPadCancel = kPadN + 3;
static constexpr int kPadTotal = kPadN + 4;

// 三套换着用：数字符号 / 小写 / 大写。三键设备做不了多键组合，只能这么分
static const char* kPad[3][kPadN] = {
    {"1", "2", "3", "4", "5", "6", "7",
     "8", "9", "0", "-", "_", "@", ".",
     "#", "!", ",", ";", ":", "/", "(",
     ")", "[", "]", "%", "&", "*", "+"},
    {"q", "w", "e", "r", "t", "y", "u",
     "i", "o", "p", "a", "s", "d", "f",
     "g", "h", "j", "k", "l", "z", "x",
     "c", "v", "b", "n", "m", "-", "."},
    {"Q", "W", "E", "R", "T", "Y", "U",
     "I", "O", "P", "A", "S", "D", "F",
     "G", "H", "J", "K", "L", "Z", "X",
     "C", "V", "B", "N", "M", "-", "."},
};
static int g_pad_mode = 1;
static int g_pad_idx = 0;
static lv_obj_t* g_pad[kPadTotal] = {};

static lv_obj_t* g_key_head = nullptr;
static lv_obj_t* g_key_ssid_lbl = nullptr;
// 进密码页时冻结选中的那台 AP，扫描回调/列表重排不能再把目标换掉。
static uint8_t g_key_bssid[6] = {};
static uint8_t g_key_channel = 0;
static bool g_key_bssid_valid = false;
static char g_key_title[32] = "输入密码";

// 输入密码后先不落 NVS：等真的连上这台 BSSID 才算密码正确。
// 否则一次输错会被记成“以后自动用这个密码”，用户再也改不回来。
static uint8_t g_pending_bssid[6] = {};
static char g_pending_pass[64] = {};
static bool g_pending_pass_valid = false;
static lv_obj_t* g_key_pass_lbl = nullptr;
static lv_obj_t* g_key_tip = nullptr;


// 扫描交给 WiFi 组件做：它本来就在监听 SCAN_DONE、并且是它去取 records。
// 自己再调一次 esp_wifi_scan_start 抢不到数据（缓冲会被组件先取走，读回来是 0 条）。
// 组件每轮扫描结束都会把结果抄过来：只填数据，界面由 ReminderTick 去刷
static void ApplyApRecords(int n, const wifi_ap_record_t* recs) {
    if (g_offline_mode) {
        g_ap_count = 0;
        g_scan_done = false;
        g_scan_running = false;
        g_ap_sel = -1;
        return;
    }
    int prev_sel = g_ap_sel;
    uint8_t prev_bssid[6] = {};
    bool prev_valid = (prev_sel >= 0 && prev_sel < g_ap_count);
    if (prev_valid) {
        memcpy(prev_bssid, g_ap[prev_sel].bssid, sizeof(prev_bssid));
    }
    g_ap_count = 0;
    for (int i = 0; i < n && g_ap_count < kWifiRows; i++) {
        if (recs == nullptr || !recs[i].ssid[0]) {
            continue;
        }
        int same = -1;
        for (int j = 0; j < g_ap_count; j++) {
            // 按 BSSID 去重，不再按 SSID：两台路由器同名时，
            // 按 SSID 合并只会剩一条，用户根本没法挑自己那台
            if (memcmp(g_ap[j].bssid, recs[i].bssid, 6) == 0) {
                same = j;
                break;
            }
        }
        if (same >= 0) {
            if (recs[i].rssi > g_ap[same].rssi) {
                g_ap[same].rssi = recs[i].rssi;
            }
            continue;
        }
        snprintf(g_ap[g_ap_count].ssid, sizeof(g_ap[g_ap_count].ssid), "%s",
                 (const char*)recs[i].ssid);
        g_ap[g_ap_count].rssi = recs[i].rssi;
        g_ap[g_ap_count].enc = (recs[i].authmode != WIFI_AUTH_OPEN);
        memcpy(g_ap[g_ap_count].bssid, recs[i].bssid, 6);
        g_ap[g_ap_count].ch = recs[i].primary;
        g_ap_count++;
    }
    // 信号强的排前面
    for (int i = 1; i < g_ap_count; i++) {
        WifiEntry t = g_ap[i];
        int j = i - 1;
        while (j >= 0 && g_ap[j].rssi < t.rssi) {
            g_ap[j + 1] = g_ap[j];
            j--;
        }
        g_ap[j + 1] = t;
    }
    // WiFi 页没有总开关了：列表非空时保证有一个合法选中项。
    // 扫描结果刚回来时列表会按信号重新排序；如果只记行号，用户选中的那台
    // 会被“换到同一行的另一台同名 AP”上。这里按 BSSID 把选中项跟住。
    if (g_wifi_back_sel) {
        g_ap_sel = -1;
    } else if (g_ap_count <= 0) {
        g_ap_sel = -1;
    } else if (prev_valid) {
        int found = -1;
        for (int i = 0; i < g_ap_count; i++) {
            if (memcmp(g_ap[i].bssid, prev_bssid, sizeof(prev_bssid)) == 0) {
                found = i;
                break;
            }
        }
        g_ap_sel = (found >= 0) ? found : 0;
    } else {
        g_ap_sel = 0;
    }
    g_scan_done = true;
    g_scan_running = false;
    ESP_LOGI(TAG, "wifi scan: %d ap", g_ap_count);
}

// 只挂一次常驻监听：组件自己会周期性扫描（实测这条路能扫到几十个热点），
// 我们借它的结果，不再自己插一脚 esp_wifi_scan_start 去和组件抢驱动
static bool g_scan_listener_on = false;
void WifiScan() {
    if (g_offline_mode) {
        return;
    }
    if (!g_scan_listener_on) {
        WifiManager::GetInstance().SetScanListener([](int n, const wifi_ap_record_t* recs) {
            ApplyApRecords(n, recs);
        });
        g_scan_listener_on = true;
    }
    WifiManager::GetInstance().RequestScan();
}

// 存进多 SSID 表，再让 WiFi 组件按自己的策略重连
void WifiScanPump() {
    if (g_page != kPageWifi || g_scan_running || g_ap_count >= 3 || g_scan_retry >= 8) {
        return;
    }
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (g_scan_last_try != 0 && now - g_scan_last_try < 1500) {
        return;
    }
    g_scan_retry++;
    g_scan_last_try = now;
    g_scan_t0 = now;
    g_scan_running = true;
    g_scan_done = false;
    if (g_ap_head) {
        lv_label_set_text(g_ap_head, "扫描中…");
    }
    RenderWifi();
    Application::GetInstance().Schedule([]() {
        WifiScan();
    });
    ESP_LOGI(TAG, "wifi scan pump, try %d", g_scan_retry);
}

void ApplyScanResultIfReady() {
    if (g_offline_mode) {
        g_scan_done = false;
        g_scan_running = false;
        return;
    }
    if (!g_scan_done) {
        // 扫描一直没回（组件没发 SCAN_DONE），六秒后不再挂在“扫描中”
        if (g_scan_running && g_scan_t0 != 0 &&
            (uint32_t)(esp_timer_get_time() / 1000) - g_scan_t0 > 6000) {
            g_scan_running = false;
            if (g_page == kPageWifi) {
                if (g_ap_head) {
                    lv_label_set_text(g_ap_head, "没扫到网络");
                }
                RenderWifi();
            }
            ESP_LOGW(TAG, "wifi scan timeout");
        }
        return;
    }
    g_scan_done = false;
    if (g_page == kPageWifi) {
        // 空结果不再在这里补扫：交给 ReminderTick 的 pump 统一节奏
        if (g_ap_head) {
            lv_label_set_text(g_ap_head, g_ap_count > 0 ? "附近的 WiFi" : "没扫到网络");
        }
        RenderWifi();
        ESP_LOGI(TAG, "scan result applied: %d", g_ap_count);
    }
}

// 已保存的 WiFi（含网页后台保存）带了密码，设备端选中就不用再敲键盘
static bool FindSsidPassword(const char* ssid, char* out, size_t n) {
    if (ssid == nullptr || ssid[0] == 0) {
        return false;
    }
    std::string password;
    if (!SsidManager::GetInstance().GetSsidPassword(ssid, password)) {
        return false;
    }
    snprintf(out, n, "%s", password.c_str());
    return true;
}

// 同名 SSID 不能共用一份密码：密码按 BSSID 存，每台 AP 独立。
// NVS key 是 "pw_" + 12 位 hex，正好 15 个字符，在 NVS 键长限制内。
static bool BssidPasswordKey(const uint8_t* bssid, char* key, size_t n) {
    if (bssid == nullptr) {
        return false;
    }
    snprintf(key, n, "pw_%02x%02x%02x%02x%02x%02x",
             bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);
    return true;
}

static bool FindBssidPassword(const uint8_t* bssid, char* out, size_t n) {
    char key[16];
    if (!BssidPasswordKey(bssid, key, sizeof(key))) {
        return false;
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t len = n;
    esp_err_t err = nvs_get_str(h, key, out, &len);
    nvs_close(h);
    if (err != ESP_OK || out[0] == 0) {
        return false;
    }
    return true;
}

static void SaveBssidPassword(const uint8_t* bssid, const char* pass) {
    // 开放网络没有密码，不写空字符串，下次仍走“无密码直连”判断。
    if (bssid == nullptr || pass == nullptr || pass[0] == 0) {
        return;
    }
    char key[16];
    if (!BssidPasswordKey(bssid, key, sizeof(key))) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    esp_err_t err = nvs_set_str(h, key, pass);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "save bssid password failed: %s", esp_err_to_name(err));
    }
}

bool WifiSaveAndConnect(const char* ssid, const char* pass) {
    if (!ssid || !ssid[0]) {
        return false;
    }
    SsidManager::GetInstance().AddSsid(ssid, pass ? pass : "");
    bool ok = WifiManager::GetInstance().ConnectToSsid(ssid, pass ? pass : "");
    ESP_LOGI(TAG, "wifi saved+connect: %s ok=%d", ssid, (int)ok);
    return ok;
}

// 从扫描列表里选的那条：连指定的那台（BSSID + 信道），
// 同名多路由时不会又被挑到信号更强的那台上去
bool WifiSaveAndConnectAp(int idx) {
    if (idx < 0 || idx >= g_ap_count) {
        return false;
    }
    const WifiEntry& e = g_ap[idx];
    char saved[64];
    // 优先用这台 AP 的独立密码；没有时回退到网页后台保存的 SSID 密码。
    // 这样后台保存过的网络点一下就能连，不需要再进密码页。
    bool known = FindBssidPassword(e.bssid, saved, sizeof(saved));
    if (!known) {
        known = FindSsidPassword(e.ssid, saved, sizeof(saved));
    }
    if (!known) {
        return false;
    }
    SsidManager::GetInstance().AddSsid(e.ssid, saved);
    bool ok = WifiManager::GetInstance().ConnectToSsidBssid(e.ssid, saved, e.bssid, e.ch);
    ESP_LOGI(TAG, "wifi connect ap: %s bssid=%02x:%02x:%02x:%02x:%02x:%02x ch=%d ok=%d",
             e.ssid, e.bssid[0], e.bssid[1], e.bssid[2], e.bssid[3], e.bssid[4], e.bssid[5],
             (int)e.ch, (int)ok);
    return ok;
}

void BuildWifi() {
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageWifi] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageWifi], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageWifi], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageWifi], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageWifi], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageWifi], 0, 0);
    lv_obj_clear_flag(g_scr[kPageWifi], LV_OBJ_FLAG_SCROLLABLE);

    g_ap_head = lv_label_create(g_scr[kPageWifi]);
    lv_obj_align(g_ap_head, LV_ALIGN_TOP_LEFT, 10, 5);
    lv_obj_set_style_text_font(g_ap_head, &lv_font_montserrat_14, 0);
    lv_label_set_text(g_ap_head, "附近的 WiFi");

    // 一行只用一个 label：原来容器 + 两个 label 要 3 个控件，内存扛不住
    for (int i = 0; i < kWifiRows; i++) {
        g_ap_row[i] = lv_label_create(g_scr[kPageWifi]);
        lv_obj_set_size(g_ap_row[i], 226, 30);
        lv_obj_align(g_ap_row[i], LV_ALIGN_TOP_LEFT, 6, 30 + i * 30);
        lv_obj_set_style_radius(g_ap_row[i], 4, 0);
        lv_obj_set_style_bg_opa(g_ap_row[i], LV_OPA_TRANSP, 0);
        lv_obj_set_style_pad_left(g_ap_row[i], 8, 0);
        lv_obj_set_style_pad_top(g_ap_row[i], 6, 0);
        lv_label_set_long_mode(g_ap_row[i], LV_LABEL_LONG_CLIP);
        lv_label_set_text(g_ap_row[i], "");
    }

    // 底部固定“返回”：热点列表最多 6 行，下面还有空间，不必再占用顶部开关位置。
    g_wifi_back = lv_label_create(g_scr[kPageWifi]);
    lv_obj_set_size(g_wifi_back, 226, 30);
    lv_obj_align(g_wifi_back, LV_ALIGN_TOP_LEFT, 6, 280);
    lv_obj_set_style_radius(g_wifi_back, 4, 0);
    lv_obj_set_style_bg_opa(g_wifi_back, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_left(g_wifi_back, 8, 0);
    lv_obj_set_style_pad_top(g_wifi_back, 6, 0);
    lv_label_set_text(g_wifi_back, "返回");
}

void BuildKey() {
    const Palette* p = Pal();
    LvglTheme* theme = static_cast<LvglTheme*>(Board::GetInstance().GetDisplay()->GetTheme());
    const lv_font_t* font = theme->text_font()->font();

    g_scr[kPageKey] = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(g_scr[kPageKey], lv_color_hex(p->bg), 0);
    lv_obj_set_style_bg_opa(g_scr[kPageKey], LV_OPA_COVER, 0);
    lv_obj_set_style_text_font(g_scr[kPageKey], font, 0);
    lv_obj_set_style_text_color(g_scr[kPageKey], lv_color_hex(p->text), 0);
    lv_obj_set_style_pad_all(g_scr[kPageKey], 0, 0);
    lv_obj_clear_flag(g_scr[kPageKey], LV_OBJ_FLAG_SCROLLABLE);

    g_key_head = lv_label_create(g_scr[kPageKey]);
    lv_obj_align(g_key_head, LV_ALIGN_TOP_LEFT, 6, 2);
    lv_label_set_text(g_key_head, g_key_title);

    g_key_ssid_lbl = lv_label_create(g_scr[kPageKey]);
    lv_obj_align(g_key_ssid_lbl, LV_ALIGN_TOP_LEFT, 6, 22);
    lv_obj_set_width(g_key_ssid_lbl, 228);
    lv_label_set_long_mode(g_key_ssid_lbl, LV_LABEL_LONG_CLIP);
    lv_label_set_text(g_key_ssid_lbl, "");

    g_key_pass_lbl = lv_label_create(g_scr[kPageKey]);
    lv_obj_align(g_key_pass_lbl, LV_ALIGN_TOP_LEFT, 6, 44);
    lv_obj_set_width(g_key_pass_lbl, 228);
    lv_obj_set_style_text_font(g_key_pass_lbl, &lv_font_montserrat_14, 0);
    lv_label_set_long_mode(g_key_pass_lbl, LV_LABEL_LONG_CLIP);
    lv_label_set_text(g_key_pass_lbl, "");

    // 字符格：一格里一个 label，直接拿 label 自己的底色做高亮
    for (int k = 0; k < kPadN; k++) {
        int col = k % kPadCols;
        int row = k / kPadCols;
        g_pad[k] = lv_label_create(g_scr[kPageKey]);
        lv_obj_set_size(g_pad[k], 30, 26);
        lv_obj_align(g_pad[k], LV_ALIGN_TOP_LEFT, 5 + col * 31, 70 + row * 28);
        lv_obj_set_style_text_align(g_pad[k], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_radius(g_pad[k], 4, 0);
        lv_obj_set_style_pad_top(g_pad[k], 6, 0);
        lv_label_set_text(g_pad[k], "");
    }
    // 功能格：退格 / 换档 / 完成 / 取消
    for (int k = 0; k < 4; k++) {
        int idx = kPadN + k;
        g_pad[idx] = lv_label_create(g_scr[kPageKey]);
        lv_obj_set_size(g_pad[idx], 56, 26);
        lv_obj_align(g_pad[idx], LV_ALIGN_TOP_LEFT, 4 + k * 58, 198);
        lv_obj_set_style_text_align(g_pad[idx], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_radius(g_pad[idx], 4, 0);
        lv_obj_set_style_pad_top(g_pad[idx], 6, 0);
        lv_label_set_text(g_pad[idx], "");
    }

}

// 当前连着的这一台 AP（同名路由按 BSSID 区分）
static bool WifiEntryIsCurrent(const WifiEntry& e) {
    auto& wm = WifiManager::GetInstance();
    if (!wm.IsConnected() || wm.GetSsid() != e.ssid) {
        return false;
    }
    wifi_ap_record_t cur = {};
    if (esp_wifi_sta_get_ap_info(&cur) != ESP_OK) {
        return false;
    }
    return memcmp(cur.bssid, e.bssid, sizeof(e.bssid)) == 0;
}

// 网页后台保存的是 SSID 级密码；设备端扫描列表也按 SSID 显示星标。
// 点进去时会优先用该 BSSID 的独立密码，没有再用这份 SSID 密码。
static bool WifiEntryIsSaved(const WifiEntry& e) {
    char tmp[64];
    if (FindBssidPassword(e.bssid, tmp, sizeof(tmp))) {
        return true;
    }
    return SsidManager::GetInstance().HasSsid(e.ssid);
}

void RenderWifi() {
    if (g_scr[kPageWifi] == nullptr) {
        return;
    }
    const Palette* p = Pal();

    if (g_ap_head != nullptr) {
        const char* head = "附近的 WiFi";
        if (g_offline_mode) {
            head = "离线模式已开启 · 先关闭";
        } else if (g_scan_running) {
            head = "扫描中…";
        } else if (g_ap_count <= 0) {
            head = "没扫到网络";
        }
        lv_label_set_text(g_ap_head, head);
        lv_obj_set_style_text_color(g_ap_head, lv_color_hex(p->dim), 0);
    }

    for (int i = 0; i < kWifiRows; i++) {
        if (g_ap_row[i] == nullptr) {
            continue;
        }
        bool has = (i < g_ap_count);
        if (has) {
            char line[64];
            bool current = WifiEntryIsCurrent(g_ap[i]);
            bool saved = WifiEntryIsSaved(g_ap[i]);
            // 同名热点会有多条：把信道和信号都摆出来，才分得清哪台是自己的
            // 星号：当前连接或后台/设备端保存过，点一下直接免密连接
            snprintf(line, sizeof(line), "%.22s %d c%d%s", g_ap[i].ssid, g_ap[i].rssi, (int)g_ap[i].ch,
                     (current || saved) ? " *" : "");
            lv_label_set_text(g_ap_row[i], line);
        } else {
            lv_label_set_text(g_ap_row[i], "");
        }
        bool s = (i == g_ap_sel && has);
        lv_obj_set_style_bg_opa(g_ap_row[i], s ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_color(g_ap_row[i], lv_color_hex(p->sel), 0);
        lv_obj_set_style_text_color(g_ap_row[i], lv_color_hex(has ? p->text : p->dim), 0);
    }

    if (g_wifi_back != nullptr) {
        lv_obj_set_style_bg_opa(g_wifi_back, g_wifi_back_sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_color(g_wifi_back, lv_color_hex(p->sel), 0);
        lv_obj_set_style_text_color(g_wifi_back, lv_color_hex(p->text), 0);
    }
}

void RenderKey() {
    if (g_scr[kPageKey] == nullptr) {
        return;
    }
    const Palette* p = Pal();
    lv_label_set_text(g_key_head, g_key_title);
    lv_label_set_text(g_key_ssid_lbl, g_key_ssid);
    if (g_key_pass_len == 0) {
        lv_label_set_text(g_key_pass_lbl, "(empty)");
        lv_obj_set_style_text_color(g_key_pass_lbl, lv_color_hex(p->dim), 0);
    } else {
        // 只显示掩码，不把明文密码放到屏幕上
        char mask[24];
        int shown = g_key_pass_len > 20 ? 20 : g_key_pass_len;
        for (int i = 0; i < shown; i++) {
            mask[i] = '*';
        }
        if (g_key_pass_len > 20) {
            mask[shown++] = '.';
            mask[shown++] = '.';
            mask[shown++] = '.';
        }
        mask[shown] = 0;
        lv_label_set_text(g_key_pass_lbl, mask);
        lv_obj_set_style_text_color(g_key_pass_lbl, lv_color_hex(p->accent), 0);
    }
    for (int k = 0; k < kPadTotal; k++) {
        const char* txt = "";
        if (k < kPadN) {
            txt = kPad[g_pad_mode][k];
        } else if (k == kPadBack) {
            txt = "<X";
        } else if (k == kPadShift) {
            txt = g_pad_mode == 1 ? "aA" : (g_pad_mode == 2 ? "aA" : "12");
        } else if (k == kPadDone) {
            txt = "OK";
        } else {
            txt = "X";
        }
        lv_label_set_text(g_pad[k], txt);
        bool cur = (k == g_pad_idx);
        lv_obj_set_style_bg_opa(g_pad[k], cur ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_color(g_pad[k], lv_color_hex(p->sel), 0);
        lv_obj_set_style_text_color(g_pad[k], lv_color_hex(p->text), 0);
    }
    if (g_key_tip) {
        lv_obj_set_style_text_color(g_key_tip, lv_color_hex(p->dim), 0);
    }
}

// 页面世代：每次真正销毁一页就 +1。排队中的 UI 回调可在执行前比对，
// 避免拿旧页面指针去写已经释放的控件。
static uint32_t g_page_epoch = 0;

static void ForgetPageUi(Page d) {
        if (d == kPageWifi) {
        g_ap_head = nullptr;
        g_ap_tip = nullptr;
        for (int i = 0; i < kWifiRows; i++) {
            g_ap_row[i] = nullptr;
        }
    } else if (d == kPageToday) {
        g_date = nullptr;
        g_clock = nullptr;
        g_head = nullptr;
        g_setting_row = nullptr;
        g_setting_label = nullptr;
        g_empty = nullptr;
        g_ip_label = nullptr;
        g_note_box = nullptr;
        g_wifi = nullptr;
        g_bat = nullptr;
        g_batbox = nullptr;
        g_bat_pct = nullptr;
        g_tip[kPageToday] = nullptr;
        for (int i = 0; i < kMaxRows; i++) {
            g_row[i] = nullptr;
            g_row_bar[i] = nullptr;
            g_row_time[i] = nullptr;
            g_row_title[i] = nullptr;
            g_row_dot[i] = nullptr;
        }
    } else if (d == kPageKey) {
        g_key_head = nullptr;
        g_key_ssid_lbl = nullptr;
        g_key_pass_lbl = nullptr;
        g_key_tip = nullptr;
        for (int i = 0; i < kPadTotal; i++) {
            g_pad[i] = nullptr;
        }
    } else if (d == kPageConfirm) {
        g_cf_tip = nullptr;
    } else if (d == kPageAbout) {
        // 关于页删了，它的 label 也就没了；不清指针的话
        // 之后任何一次 RenderAbout() 都会写到已释放的内存
        for (int i = 0; i < 5; i++) {
            g_about_line[i] = nullptr;
        }
    } else if (d == kPageSettings) {
        for (int i = 0; i < kSetCount; i++) {
            g_set_row[i] = nullptr;
            g_set_name[i] = nullptr;
            g_set_val[i] = nullptr;
        }
        g_tip[kPageSettings] = nullptr;
    } else if (d == kPageRemind) {
        g_rem_open = false;
        g_rem_head = nullptr;
        g_rem_title = nullptr;
        g_rem_when = nullptr;
        g_rem_note = nullptr;
        g_rem_tip = nullptr;
    } else if (d == kPageCalendar) {
        g_cal_head = nullptr;
        g_cal_tip = nullptr;
        for (int i = 0; i < 42; i++) {
            g_cal_grid[i] = nullptr;
        }
    } else if (d == kPageList) {
        g_list_head = nullptr;
        g_list_box = nullptr;
        g_list_note_box = nullptr;
        g_list_note_label = nullptr;
        g_list_tip = nullptr;
        g_list_cal = nullptr;
        g_list_cal_lbl = nullptr;
        g_list_back = nullptr;
        g_list_back_lbl = nullptr;
        for (int i = 0; i < kListRows; i++) {
            g_list_row[i] = nullptr;
            g_list_bar[i] = nullptr;
            g_list_time[i] = nullptr;
            g_list_title[i] = nullptr;
        }
    }
}

// 唯一页面销毁入口：切安全屏、收猫头、删屏、清指针、递增 generation。
// ReleasePagesExcept 和 MiaowuTrimUiForTls 都必须走这里，禁止直接 lv_obj_del(g_scr[i])。
static void DropPage(Page d) {
    if (g_scr[d] == nullptr) {
        return;
    }
    lv_obj_t* target = g_scr[d];
    if (lv_screen_active() == target) {
        lv_obj_t* safe = g_base_scr;
        if (safe == nullptr) {
            if (g_blank_scr == nullptr) {
                g_blank_scr = lv_obj_create(NULL);
                lv_obj_set_style_bg_color(g_blank_scr, lv_color_hex(0x000000), 0);
                lv_obj_set_style_bg_opa(g_blank_scr, LV_OPA_COVER, 0);
            }
            safe = g_blank_scr;
        }
        if (safe != nullptr && safe != lv_screen_active()) {
            lv_screen_load(safe);
        }
    }
    // 猫头若刚好挂在这一页，先连定时器一起收掉，避免父对象释放后 CatTick 访问悬空指针。
    if (g_cat != nullptr && lv_obj_get_parent(g_cat) == target) {
        CatDrop();
    }
    lv_obj_del(target);
    g_scr[d] = nullptr;
    ForgetPageUi(d);
    g_page_epoch++;
    if (g_scr[kPageToday] == nullptr) {
        g_built = false;
    }
}

static void ReleasePagesExcept(Page keep) {
    Page drop[] = {kPageToday, kPageWifi, kPageKey, kPageAbout, kPageConfirm,
                   kPageSettings, kPageRemind, kPageCalendar, kPageList};
    for (Page d : drop) {
        if (d == keep) {
            continue;
        }
        DropPage(d);
    }
}

void LoadPage(Page page) {
    // 换页时退出亮度/音量调整态，避免下次回到设置页仍停在“调整中”
    g_set_edit = -1;
    // 每次进入设置页都从“亮度”开始，选中项不跨次保留，操作路径更可预期。
    if (page == kPageSettings) {
        g_set_sel = 0;
    }
    // 日历页和全部列表按需建屏：启动时一次建太多控件会把堆切碎，
    // 后面音频要分配大块缓冲就会失败
    if (page == kPageToday && g_scr[kPageToday] == nullptr) {
        BuildToday();
        g_built = true;
    }
    if (page == kPageCalendar && g_scr[kPageCalendar] == nullptr) {
        BuildCalendar();
        ESP_LOGI(TAG, "calendar built on demand");
    }
    if (page == kPageList && g_scr[kPageList] == nullptr) {
        BuildList();
        ESP_LOGI(TAG, "list built on demand");
    }
    if (page == kPageWifi && g_scr[kPageWifi] == nullptr) {
        BuildWifi();
        ESP_LOGI(TAG, "wifi page built on demand");
    }
    if (page == kPageKey && g_scr[kPageKey] == nullptr) {
        BuildKey();
        ESP_LOGI(TAG, "key page built on demand");
    }
    if (page == kPageAbout && g_scr[kPageAbout] == nullptr) {
        BuildAbout();
    }
    if (page == kPageConfirm && g_scr[kPageConfirm] == nullptr) {
        // 确认页要从今日页切过来时，先把今日页释放掉再建确认页。
        // 旧顺序是 BuildConfirm() 叠在今日页上，随后 ReleasePagesExcept() 才删今日页，
        // 峰值同时占两套屏；语音建任务只剩十几 KB 时就在这一步 abort。
        if (g_scr[kPageToday] != nullptr) {
            if (g_base_scr != nullptr) {
                lv_screen_load(g_base_scr);
            } else {
                if (g_blank_scr == nullptr) {
                    g_blank_scr = lv_obj_create(NULL);
                    lv_obj_set_style_bg_color(g_blank_scr, lv_color_hex(0x000000), 0);
                    lv_obj_set_style_bg_opa(g_blank_scr, LV_OPA_COVER, 0);
                }
                lv_screen_load(g_blank_scr);
            }
            ReleasePagesExcept(kPageConfirm);
        }
        BuildConfirm();
    }
    if (page == kPageRemind && g_scr[kPageRemind] == nullptr) {
        BuildRemind();
    }
    if (page == kPageSettings && g_scr[kPageSettings] == nullptr) {
        BuildSettings();
    }
    g_page = page;
    if (g_scr[page] == nullptr) {
        return;
    }
    // 先把目标页的文字/选中态填好，再切屏。
    // 新页刚建出来时所有 label 都是空的；如果先 lv_screen_load 再 Render，
    // LCD 会在“切到新页”到“第一次 Render”之间刷出一帧纯背景，
    // 删除后回列表、语音建任务后回今日页时看到的白屏就是这一帧。
    bool pre_rendered = false;
    bool wifi_scan_now = false;
    if (page == kPageToday) {
        RenderRows();
        pre_rendered = true;
    } else if (page == kPageWifi) {
        // 先把“扫描中”和空列表画好，再切屏；否则切过去会先闪一帧空白背景。
        if (!g_offline_mode && !g_scan_running) {
            g_scan_running = true;
            g_scan_done = false;
            g_scan_retry = 0;
            g_scan_last_try = (uint32_t)(esp_timer_get_time() / 1000);
            g_scan_t0 = g_scan_last_try;
            wifi_scan_now = true;
        }
        RenderWifi();
        pre_rendered = true;
    } else if (page == kPageList) {
        RenderList();
        pre_rendered = true;
    } else if (page == kPageConfirm) {
        RenderConfirm();
        pre_rendered = true;
    }
    lv_screen_load(g_scr[page]);
    if (wifi_scan_now) {
        // WiFi 页已在切屏前画好；这里只发扫描，不阻塞首帧。
        Application::GetInstance().Schedule([]() {
            WifiScan();
        });
    }
    if (g_blank_scr != nullptr) {
        lv_obj_del(g_blank_scr);
        g_blank_scr = nullptr;
    }
    ReleasePagesExcept(page);
    ESP_LOGW(TAG, "page %d: free=%d largest=%d", (int)page, (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    if (pre_rendered) {
        // 今日/列表/确认页已在切屏前渲染，跳过第二次全量写入
    } else if (page == kPageToday) {
        RenderRows();
    } else if (page == kPageSettings) {
        RenderSettings();
    } else if (page == kPageAbout) {
        RenderAbout();
    } else if (page == kPageConfirm) {
        RenderConfirm();
    } else if (page == kPageRemind) {
        RenderRemind();
    } else if (page == kPageCalendar) {
        RenderCalendar();
    } else if (page == kPageList) {
        RenderList();
    }
}

}  // namespace

bool Miaowu::IsWifiEnabled() {
    if (!g_wifi_en_loaded) {
        LoadWifiEnabled();
    }
    return g_wifi_en;
}

bool Miaowu::IsOfflineMode() {
    if (!g_offline_mode_loaded) {
        LoadOfflineMode();
    }
    return g_offline_mode;
}

void Miaowu::SetOfflineMode(bool enabled) {
    g_offline_mode = enabled;
    g_offline_mode_loaded = true;
    if (enabled) {
        SaveClockToNvs(true);
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "offline_mode save: nvs open failed");
        return;
    }
    uint8_t v = enabled ? 1 : 0;
    esp_err_t err = nvs_set_u8(h, "offline_mode", v);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    ESP_LOGW(TAG, "offline_mode saved: %d (%s)", v, esp_err_to_name(err));
}

void Miaowu::SetWifiEnabled(bool enabled) {
    g_wifi_en = enabled;
    g_wifi_en_loaded = true;
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "wifi_en save: nvs open failed");
        return;
    }
    uint8_t v = enabled ? 1 : 0;
    esp_err_t err = nvs_set_u8(h, "wifi_en", v);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    ESP_LOGW(TAG, "wifi_en saved: %d (%s)", v, esp_err_to_name(err));
}

void Miaowu::StartNetworkServices() {
    // 网络刚就绪时，之前因重连被拒的扫描计数要清零，
    // 否则从离线模式切回来后可能已经用满 8 次重试，WiFi 页看起来永远空白。
    g_scan_retry = 0;
    g_scan_last_try = 0;
    g_scan_running = false;
    g_scan_done = false;
    if (!g_sntp_started) {
        esp_sntp_config_t sntp_cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG("ntp.aliyun.com");
        if (esp_netif_sntp_init(&sntp_cfg) == ESP_OK) {
            g_sntp_started = true;
            ESP_LOGI(TAG, "sntp started");
        } else {
            ESP_LOGW(TAG, "sntp init failed");
        }
    }
    // 小智默认开 LOW_POWER(MAX_MODEM) 省电，会把 HTTP 响应拖到几秒甚至超时
    esp_wifi_set_ps(WIFI_PS_NONE);
}

// AI 的 self.screen.set_theme 入口。原来它只改 LVGL display 主题，
// 不写 g_cfg.light，也不刷喵务配色，造成“AI 说切了、喵务没变、重启回退”。
// 这里统一走和设置页同一条路径：落配置 + 重刷喵务所有页 + 同步小智配色。
void MiaowuSetThemeFromAi(const char* theme) {
    if (theme == nullptr) {
        return;
    }
    bool light = (strcmp(theme, "light") == 0);
    if (strcmp(theme, "light") != 0 && strcmp(theme, "dark") != 0) {
        return;
    }
    if (g_cfg.light != (light ? 1 : 0)) {
        g_cfg.light = light ? 1 : 0;
        SaveCfg();
    }
    BuildRefreshAll();
    ApplyXiaozhiTheme(true);
    ESP_LOGI(TAG, "ai theme: %s", light ? "light" : "dark");
}

// MQTT 断线要重连 TLS 时用：把两块常驻日程缓冲先还回堆。
// 实测断线那一刻 free=22KB 但最大连续块只有 3KB，mbedtls 握手要十几 KB 连续内存，
// 于是 ESP_ERR_MBEDTLS_SSL_HANDSHAKE_FAILED 一次次失败，小智这边就一直叫不动设备上的工具，
// 用户说"建个例行"屏幕毫无反应。内容都在 NVS 里，放下再读回来没有代价。
void MiaowuReleaseUiForAi() {
    // g_pq_n 是还没确认的任务队列，g_commit_busy 是正在落库的事务。
    // 两者任一存在都不能拆喵务页：拆掉之后没有页面承载，队列会永远不可见。
    if (g_pending || g_rem_open || g_dup_notice || g_del_mode || g_pq_n > 0 ||
        g_commit_busy) {
        ESP_LOGW(TAG,
                 "release ui for ai skipped: pending=%d rem=%d dup=%d del=%d pq=%d busy=%d",
                 g_pending ? 1 : 0, g_rem_open ? 1 : 0, g_dup_notice ? 1 : 0,
                 g_del_mode ? 1 : 0, g_pq_n, g_commit_busy ? 1 : 0);
        return;
    }
    auto display = Board::GetInstance().GetDisplay();
    if (display == nullptr) {
        return;
    }
    DisplayLockGuard lock(display);
    lv_obj_t* active = lv_screen_active();
    CatDrop();
    if (g_base_scr != nullptr && active != g_base_scr) {
        lv_screen_load(g_base_scr);
        lv_obj_invalidate(g_base_scr);
    }
    for (int i = 0; i < 9; i++) {
        DropPage((Page)i);
    }
    g_prev_scr = g_base_scr;
    g_active = false;
    g_built = false;
    g_page = kPageToday;
    g_ui_owner = kUiOwnerNone;
    g_ui_trimmed_for_tls = true;
    ESP_LOGW(TAG, "release ui for ai: free=%d largest=%d",
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

// 打开 AI 前先确保有连续块。当前实测：空闲约 30KB，打开 AI 后
// 瞬时低点可到 8~24KB；低于这个水位再让 TLS/Opus/JSON 去分配，
// 失败就会走到 C++ 异常桩 abort。这里先释放喵务页，仍不足则拒绝本次
// 连接，由上层回到 Idle，避免把“连接中”卡死或把堆打穿。
bool MiaowuAiHeapReady() {
    // 确认/提醒/删除模式是用户正在操作的界面，不能为了 AI 把它拆掉。
    // 队列里还有没确认的任务、或提交事务未结束时同样不能拆。
    if (g_pending || g_rem_open || g_dup_notice || g_del_mode || g_pq_n > 0 ||
        g_commit_busy) {
        ESP_LOGW(TAG, "ai heap precheck skipped: pending=%d rem=%d dup=%d del=%d pq=%d busy=%d",
                 g_pending ? 1 : 0, g_rem_open ? 1 : 0, g_dup_notice ? 1 : 0,
                 g_del_mode ? 1 : 0, g_pq_n, g_commit_busy ? 1 : 0);
        return false;
    }
    int free_now = (int)esp_get_free_heap_size();
    int largest_now = (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    // 实测 26KB 左右启动 MQTT 后，MCP tools/list + TLS 会把 heap 压到
    // 17~18KB，esp-aes 分配失败直接断链。AI 启动前需要更宽的余量，
    // 不满足就先释放喵务整套页面，而不是等 TLS 自己失败。
    if (free_now >= 30000 && largest_now >= 6144) {
        ESP_LOGI(TAG, "ai heap precheck ok: free=%d largest=%d", free_now, largest_now);
        return true;
    }
    ESP_LOGW(TAG, "ai heap precheck low: free=%d largest=%d, release ui", free_now,
             largest_now);
    MiaowuReleaseUiForAi();
    free_now = (int)esp_get_free_heap_size();
    largest_now = (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    if (free_now >= 16000 && largest_now >= 5120) {
        ESP_LOGW(TAG, "ai heap precheck after release ok: free=%d largest=%d", free_now,
                 largest_now);
        return true;
    }
    ESP_LOGE(TAG, "ai heap precheck failed: free=%d largest=%d", free_now, largest_now);
    return false;
}

bool MiaowuIsDeleteMode() {
    return g_del_mode;
}

void MiaowuReleasePlanBufsForTls() {
    PlanLock lock(g_plan_mu);
    // 重构：不再 swap 掉常驻容量。内容留在缓存里，TLS 重连后无需重新 reserve；
    // 之前这里把 8~10KB 还回堆，重连时再 reserve 失败就是 abort。
    g_plan_cache_stale = 1;
    ESP_LOGW(TAG, "release plan bufs for tls: keep cap=%u free=%d largest=%d",
             (unsigned)g_plan_cache.capacity(), (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

// 断线重连 TLS 时需要一块十几 KB 的连续内存。只还 plan 缓冲还不够，
// LVGL 的今日页/设置页仍在堆中间占着碎片；这里把喵务所有屏幕先全部删掉，
// 重连成功后 state=idle 会走 Miaowu::Show() 按需重建。
// 必须在 LVGL 锁内做，否则就是之前那个 lv_inv_area 看门狗。
void MiaowuTrimUiForTls() {
    // 语音正在听/正在说的时候也不裁：裁屏会把当前界面换成空白屏，
    // 用户这时看到的是黑屏/白屏，甚至以为死机重启。
    // 等这一轮语音结束、状态回 idle 后，下一次重连再裁。
    DeviceState st = Application::GetInstance().GetDeviceState();
    if (st == kDeviceStateListening || st == kDeviceStateSpeaking ||
        st == kDeviceStateNotifying) {
        ESP_LOGW(TAG, "trim ui skipped: voice state=%d free=%d largest=%d", (int)st,
                 (int)esp_get_free_heap_size(),
                 (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        return;
    }
    // 确认页/提醒页正开着时不能裁 UI：一裁当前屏会被换成空白屏，用户看到
    // 的就是白屏，确认页也会丢。宁可这次 TLS 重连多要一点内存，也不把
    // 正等用户操作的界面删掉；等确认/提醒结束后下一轮再裁。
    if (g_pending || g_rem_open || g_dup_notice || g_page == kPageConfirm) {
        ESP_LOGW(TAG, "trim ui skipped: pending=%d reminder=%d dup=%d page=%d free=%d largest=%d",
                 g_pending ? 1 : 0, g_rem_open ? 1 : 0, g_dup_notice ? 1 : 0, (int)g_page,
                 (int)esp_get_free_heap_size(),
                 (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        return;
    }
    // 日常 MQTT 重连很频繁，内存还宽裕时不要为了 TLS 把整套喵务界面删掉：
    // 删完会先切空白屏，重连成功再重建，用户看到的就是反复白屏。
    // 只有确实挤到低水位时才裁，且下面只删非当前页。
    if (esp_get_free_heap_size() > 20000 &&
        heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) > 4096) {
        ESP_LOGW(TAG, "trim ui skipped: enough heap free=%d largest=%d",
                 (int)esp_get_free_heap_size(),
                 (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        return;
    }
    // 真正断线重连时才把应急块还回去；MCP 的 tools/list 也会调 release，
    // 那条路径不能把应急块一并吃掉，否则下一次断线就没有兜底了。
    TlsReserveFree();
    auto display = Board::GetInstance().GetDisplay();    if (display == nullptr) {
        return;
    }
    DisplayLockGuard lock(display);
    // 保留当前活动页，只删其它喵务页。以前是先切空白屏再全删，
    // 重连一次用户就要看一次白屏；现在即使真低内存也不会切空白。
    lv_obj_t* active = lv_screen_active();
    bool active_is_miaowu = false;
    for (int i = 0; i < 9; i++) {
        if (g_scr[i] == nullptr) {
            continue;
        }
        if (g_scr[i] == active) {
            active_is_miaowu = true;
            continue;
        }
        DropPage((Page)i);
    }
    // 小智主屏（g_base_scr）必须保留，重连后猫头和状态文字要回到它
    g_prev_scr = g_base_scr;
    g_active = active_is_miaowu;
    g_ui_trimmed_for_tls = !active_is_miaowu;
    if (!active_is_miaowu) {
        g_built = false;
        g_page = kPageToday;
    }
    ESP_LOGW(TAG, "trim ui for tls: active=%d free=%d largest=%d", active_is_miaowu ? 1 : 0,
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

// TLS 重连成功后把被裁掉的喵务页面重新挂回来，不然断网恢复后屏幕还是空白
void MiaowuRestoreUiAfterReconnect() {
    if (!g_ui_trimmed_for_tls) {
        return;
    }
    Miaowu::Show();
}

void MiaowuReleaseServeBufForTls() {
    PlanLock lock(g_plan_mu);
    // g_plan_serve 已删除，这里没有可释放的独立缓冲。
    // 保留空实现给 mcp_server.cc 的调用点，避免跨文件改签名；
    // 写日程用的 g_plan_cache 本来就必须留着，不能在这里还掉。
    ESP_LOGI(TAG, "release serve buf: no-op (single cache) free=%d largest=%d cap=%u",
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             (unsigned)g_plan_cache.capacity());
}

void MiaowuReReservePlanBufs() {
    // tools/list 或 TLS 重连前会把 plan 缓冲还回堆；发送完必须补回来。
    // 这里按当前连续块分档补，补不回来就保持小缓冲，后续写入会明确拒收而不是扩容 abort。
    ReservePlanBufs();
}

// ---------- HTTP 启动 ----------
static void RegisterHandlers() {
    // 注册失败必须报出来：满了会静默丢了某个接口，症状只是「某个操作一直失败」
    auto reg = [](httpd_uri_t* u) {
        esp_err_t e = httpd_register_uri_handler(g_server, u);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "register %s failed: %s", u->uri, esp_err_to_name(e));
        }
    };

    httpd_uri_t root = {.uri = "/", .method = HTTP_GET, .handler = HandleRoot, .user_ctx = nullptr};
    httpd_uri_t status = {
        .uri = "/api/status", .method = HTTP_GET, .handler = HandleStatus, .user_ctx = nullptr};
    httpd_uri_t plan_get = {
        .uri = "/api/plan", .method = HTTP_GET, .handler = HandlePlanGet, .user_ctx = nullptr};
    httpd_uri_t plan_put = {
        .uri = "/api/plan", .method = HTTP_PUT, .handler = HandlePlanPut, .user_ctx = nullptr};
    httpd_uri_t plan_day_put = {
        .uri = "/api/plan/day", .method = HTTP_PUT, .handler = HandlePlanDayPut, .user_ctx = nullptr};
    httpd_uri_t plan_tags_put = {
        .uri = "/api/plan/tags", .method = HTTP_PUT, .handler = HandlePlanTagsPut, .user_ctx = nullptr};
    httpd_uri_t plan_ack = {
        .uri = "/api/plan/ack", .method = HTTP_POST, .handler = HandlePlanAck, .user_ctx = nullptr};
    httpd_uri_t notes_get = {
        .uri = "/api/notes", .method = HTTP_GET, .handler = HandleNotesGet, .user_ctx = nullptr};
    httpd_uri_t notes_put = {
        .uri = "/api/notes", .method = HTTP_PUT, .handler = HandleNotesPut, .user_ctx = nullptr};
    httpd_uri_t wifi_scan = {
        .uri = "/api/wifi/scan", .method = HTTP_GET, .handler = HandleWifiScan, .user_ctx = nullptr};
    httpd_uri_t wifi_saved_get = {
        .uri = "/api/wifi/saved", .method = HTTP_GET, .handler = HandleWifiSavedGet, .user_ctx = nullptr};
    httpd_uri_t wifi_saved_post = {
        .uri = "/api/wifi/saved", .method = HTTP_POST, .handler = HandleWifiSavedPost, .user_ctx = nullptr};
    httpd_uri_t wifi_remove = {
        .uri = "/api/wifi/remove", .method = HTTP_POST, .handler = HandleWifiRemove, .user_ctx = nullptr};

    // 调试口：/api/dev/insert?title=xx&time=09:00&repeat=1 走的就是确认页那条落库路径，
    // 没有语音也能复现「建例行崩不崩」。参数缺省就建一条临时任务
    httpd_uri_t dev_confirm = {.uri = "/api/dev/confirm", .method = HTTP_GET, .handler = HandleDevConfirm, .user_ctx = nullptr};
    httpd_uri_t dev_page = {.uri = "/api/dev/page", .method = HTTP_GET, .handler = HandleDevPage, .user_ctx = nullptr};
    httpd_uri_t dev_theme = {.uri = "/api/dev/theme", .method = HTTP_GET, .handler = HandleDevTheme, .user_ctx = nullptr};
    httpd_uri_t dev_sel = {.uri = "/api/dev/sel", .method = HTTP_GET, .handler = HandleDevSel, .user_ctx = nullptr};
    httpd_uri_t dev_key = {.uri = "/api/dev/key", .method = HTTP_GET, .handler = HandleDevKey, .user_ctx = nullptr};
    httpd_uri_t dev_ai = {.uri = "/api/dev/ai", .method = HTTP_GET, .handler = HandleDevAi, .user_ctx = nullptr};
    httpd_uri_t dev_add = {.uri = "/api/dev/add", .method = HTTP_GET, .handler = HandleDevAdd, .user_ctx = nullptr};
    httpd_uri_t dev_del = {.uri = "/api/dev/del", .method = HTTP_GET, .handler = HandleDevDel, .user_ctx = nullptr};
    httpd_uri_t dev_vdel = {.uri = "/api/dev/vdel", .method = HTTP_GET, .handler = HandleDevVDel, .user_ctx = nullptr};
    httpd_uri_t shot = {.uri = "/api/shot", .method = HTTP_GET, .handler = HandleShot, .user_ctx = nullptr};
    httpd_uri_t dev_insert = {
        .uri = "/api/dev/insert", .method = HTTP_GET, .handler = HandleDevInsert, .user_ctx = nullptr};

    // 数据接口先注册，别让调试口把名额占满
    reg(&root);
    reg(&status);
    reg(&plan_get);
    reg(&plan_put);
    reg(&plan_day_put);
    reg(&plan_tags_put);
    reg(&plan_ack);
    reg(&notes_get);
    reg(&notes_put);
    reg(&wifi_scan);
    reg(&wifi_saved_get);
    reg(&wifi_saved_post);
    reg(&wifi_remove);
    reg(&dev_confirm);
    reg(&dev_page);
    reg(&dev_theme);
    reg(&dev_sel);
    reg(&dev_key);
    reg(&dev_ai);
    reg(&dev_add);
    reg(&dev_del);
    reg(&dev_vdel);
    reg(&shot);
    reg(&dev_insert);
}

// 每个新的 HTTP 连接都算一次活动。keep_alive 在默认配置里是关闭的，
// 所以一个请求对应一次 open 回调；根页本身也显式 Connection: close。
static esp_err_t NoteHttpOpen(httpd_handle_t hd, int sockfd) {
    (void)hd;
    (void)sockfd;
    Miaowu::NoteHttpActivity();
    return ESP_OK;
}

// 在指定端口上起一份服务；失败会自己收尾，不留下半启动的句柄
static bool StartServerOnPort(int port) {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = port;
    // 当前一共注册 24 个 URI（含调试口）。槽位必须留余量，
    // 否则最后几个接口注册失败，日志会出现 no slots left。
    cfg.max_uri_handlers = 32;
    cfg.lru_purge_enable = true;
    // 每个打开的 HTTP 连接都会占一段 socket 缓冲；8 并发根页时连接本身就把
    // 连续块吃光，根页 handler 还没轮到限流就已经把 minfree 打到 1.7KB。
    // 限制同时在处理的连接数，超出的请求由 listen backlog 排队。
    cfg.max_open_sockets = 4;
    cfg.backlog_conn = 8;
    cfg.stack_size = 6144;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.open_fn = NoteHttpOpen;

    httpd_handle_t srv = nullptr;
    if (httpd_start(&srv, &cfg) != ESP_OK || srv == nullptr) {
        return false;
    }
    httpd_handle_t prev = g_server;
    g_server = srv;
    g_port = port;
    RegisterHandlers();
    if (prev != nullptr) {
        // 先起新的再停旧的：换端口期间后台一直有人连着，不能留空窗
        httpd_stop(prev);
    }
    return true;
}

bool Miaowu::IsHttpActive() {
    return g_server != nullptr;
}

void Miaowu::NoteHttpActivity() {
    g_last_http_us = esp_timer_get_time();
    // 只记录活动时间，不在连接回调里立刻改 WiFi 档位。否则读取
    // /api/status 的这个请求会先把档位升回 PERFORMANCE，ps 字段就永远
    // 只能看到 0。真正的升档交给 1 秒一次的 HttpPowerTick，最多晚 1 秒，
    // 对网页请求的响应速度没有可感知影响。
}

bool Miaowu::IsHttpRecentlyActive(uint32_t window_ms) {
    if (g_last_http_us == 0) {
        return false;
    }
    int64_t now = esp_timer_get_time();
    int64_t idle_us = now - g_last_http_us;
    if (idle_us < 0) {
        idle_us = 0;
    }
    return static_cast<uint64_t>(idle_us) <= static_cast<uint64_t>(window_ms) * 1000ULL;
}

void Miaowu::HttpPowerTick() {
    if (g_last_http_us == 0) {
        return;
    }
    // AI 连接/聆听/播放、OTA、配网等状态有各自的性能要求，不在这些
    // 状态里用 HTTP 空闲计时降档，防止把语音链路降慢。
    if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
        return;
    }
    int64_t now = esp_timer_get_time();
    int64_t idle_us = now - g_last_http_us;
    if (idle_us < 0) {
        idle_us = 0;
    }
    uint64_t idle_ms = static_cast<uint64_t>(idle_us) / 1000ULL;
    uint8_t stage;
    if (idle_ms <= 60000ULL) {
        stage = 0;  // PERFORMANCE：网页/接口刚用过
    } else if (idle_ms <= 300000ULL) {
        stage = 1;  // BALANCED：保留秒级响应，开始省电
    } else {
        stage = 2;  // LOW_POWER：长时间空闲，优先省电
    }
    if (stage == g_http_power_stage) {
        return;
    }
    g_http_power_stage = stage;
    switch (stage) {
        case 0:
            Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
            break;
        case 1:
            Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::BALANCED);
            break;
        default:
            Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
            break;
    }
    ESP_LOGW(TAG, "http idle power stage -> %u", (unsigned)stage);
}

void Miaowu::StopHttp() {
    if (g_server != nullptr) {
        ESP_LOGW(TAG, "http stop before wifi down");
        httpd_stop(g_server);
        g_server = nullptr;
        g_port = 0;
    }
    // 停 HTTP 时清掉活动打点，否则最近一次请求会让 StopHttp 又升回
    // PERFORMANCE，停网后的低功耗恢复失效。
    g_last_http_us = 0;
    g_http_power_stage = 3;
    // HTTP 已停：显式恢复一次省电等级，避免以后 Application 改动后又把
    // “HTTP 运行中强制 PERFORMANCE” 的状态带到停网流程里。
    Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
    // 停网后 netif 已经销毁，不能再让顶部状态栏拿旧 IP 显示“已联网”
    snprintf(g_ip, sizeof(g_ip), "0.0.0.0");
}

void Miaowu::Repaint() {
    auto display = Board::GetInstance().GetDisplay();
    if (display == nullptr) {
        return;
    }
    DisplayLockGuard lock(display);
    lv_obj_invalidate(lv_screen_active());
    lv_refr_now(nullptr);
}

static void RunHttpStart() {
    // 网络没上来之前不要抢 80：配网热点（WifiConfigurationAp）占着 80 且要等配网结束才放，
    // 那时候去试只会失败，然后一路退到 8080 再也不回来——用户按 http://IP 就死活打不开。
    char ip[24] = {0};
    GetStaIp(ip, sizeof(ip));
    // 没连上时 GetStaIp 会填 "0.0.0.0"，得当成「还没 IP」
    if (ip[0] == '\0' || strcmp(ip, "0.0.0.0") == 0 || strncmp(ip, "::", 2) == 0) {
        return;
    }
    snprintf(g_ip, sizeof(g_ip), "%s", ip);

    if (g_server == nullptr) {
        // 80 优先；拿不到才退 8080
        if (!StartServerOnPort(80)) {
            ESP_LOGW(TAG, "httpd 80 unavailable, fallback to 8080");
            if (!StartServerOnPort(8080)) {
                ESP_LOGW(TAG, "http not up yet, will retry");
                g_server = nullptr;
                return;
            }
        }
        ESP_LOGW(TAG, "miaowu http up on :%d, ip=%s", g_port, g_ip);
        return;
    }

    // 已经在 8080 上：80 空出来就迁回去，省得用户还得手动加端口
    if (g_port != 80) {
        if (StartServerOnPort(80)) {
            ESP_LOGW(TAG, "http migrated to :80, ip=%s", g_ip);
        }
    }
}

// 网络看护：WiFi 可能要十几秒才拿到 IP，HTTP 也得等网络就绪
static void NetTask(void*) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    while (true) {
        if (g_server == nullptr || g_port != 80) {
            RunHttpStart();
        }
        char ip[24];
        GetStaIp(ip, sizeof(ip));
        if (strcmp(ip, g_ip) != 0) {
            snprintf(g_ip, sizeof(g_ip), "%s", ip);
            // 地址变了只置个标记，真正改控件交给主任务（这个任务碰 LVGL 会崩）
            g_ip_dirty = 1;
        }
        // HTTP 空闲后逐级降档；只在这个后台任务里做，避免每个请求
        // 都带一个定时器，也避免在 LVGL 主任务里改 WiFi 档位。
        Miaowu::HttpPowerTick();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}


    
// 历史上同一天会留下「同标题＋同时间」两条：一条手机推的（带 tag），
// 一条设备语音建的（src=voice）。手机端聚合后只显示一条，设备上却一直是两份。
// 开机顺手合并一次：设备语音那条优先删，留下手机那条；剩余重复只留最早一条
bool DedupePlanItems() {
    std::string plan = LoadPlan();
    if (plan.empty()) {
        return false;
    }
    std::string dseg;
    if (!SliceArray(plan, "days", dseg)) {
        return false;
    }
    // 合并重复条目会重写整份 plan：标签色表要先留一份，否则一次去重就把颜色丢了
    std::string tags_txt;
    bool has_tags = SliceArray(plan, "tags", tags_txt);
    plan.clear();
    plan.shrink_to_fit();
    cJSON* days = cJSON_Parse(dseg.c_str());
    dseg.clear();
    dseg.shrink_to_fit();
    if (days == nullptr || !cJSON_IsObject(days)) {
        if (days != nullptr) {
            cJSON_Delete(days);
        }
        return false;
    }
    int removed = 0;
    for (cJSON* d = days->child; d != nullptr; d = d->next) {
        if (!cJSON_IsArray(d)) {
            continue;
        }
        for (int i = cJSON_GetArraySize(d) - 1; i >= 0; i--) {
            cJSON* a = cJSON_GetArrayItem(d, i);
            cJSON* sa = cJSON_GetObjectItem(a, "src");
            if (!(sa != nullptr && cJSON_IsString(sa) && strcmp(sa->valuestring, "voice") == 0)) {
                continue;   // 只清理设备语音那条
            }
            cJSON* ta = cJSON_GetObjectItem(a, "title");
            cJSON* ma = cJSON_GetObjectItem(a, "time");
            if (!(ta != nullptr && cJSON_IsString(ta))) {
                continue;
            }
            const char* time_a = (ma != nullptr && cJSON_IsString(ma)) ? ma->valuestring : "";
            bool dup = false;
            int n = cJSON_GetArraySize(d);
            for (int j = 0; j < n && !dup; j++) {
                if (j == i) {
                    continue;
                }
                cJSON* b = cJSON_GetArrayItem(d, j);
                cJSON* tb = cJSON_GetObjectItem(b, "title");
                cJSON* mb = cJSON_GetObjectItem(b, "time");
                if (!(tb != nullptr && cJSON_IsString(tb))) {
                    continue;
                }
                const char* time_b = (mb != nullptr && cJSON_IsString(mb)) ? mb->valuestring : "";
                if (strcmp(ta->valuestring, tb->valuestring) == 0 && strcmp(time_a, time_b) == 0) {
                    dup = true;
                }
            }
            if (dup) {
                cJSON_DeleteItemFromArray(d, i);
                removed++;
            }
        }
        // 第二遍：剩下的同一天同名同时间（手机自己推重的那些，没有 src=voice），
        // 只留最早一条，后面的删掉
        for (int i = cJSON_GetArraySize(d) - 1; i > 0; i--) {
            cJSON* a = cJSON_GetArrayItem(d, i);
            cJSON* ta = cJSON_GetObjectItem(a, "title");
            cJSON* ma = cJSON_GetObjectItem(a, "time");
            if (!(ta != nullptr && cJSON_IsString(ta))) {
                continue;
            }
            const char* time_a = (ma != nullptr && cJSON_IsString(ma)) ? ma->valuestring : "";
            for (int j = 0; j < i; j++) {
                cJSON* b = cJSON_GetArrayItem(d, j);
                cJSON* tb = cJSON_GetObjectItem(b, "title");
                cJSON* mb = cJSON_GetObjectItem(b, "time");
                if (!(tb != nullptr && cJSON_IsString(tb))) {
                    continue;
                }
                const char* time_b = (mb != nullptr && cJSON_IsString(mb)) ? mb->valuestring : "";
                if (strcmp(ta->valuestring, tb->valuestring) == 0 && strcmp(time_a, time_b) == 0) {
                    cJSON_DeleteItemFromArray(d, i);
                    removed++;
                    break;
                }
            }
        }
    }
    bool ok = true;
    if (removed > 0) {
        char* out = cJSON_PrintUnformatted(days);
        if (out == nullptr) {
            cJSON_Delete(days);
            return false;
        }
        size_t n = strlen(out);
        size_t tl = has_tags ? (tags_txt.size() + 8) : 0;   // ,"tags":<arr>
        char* buf = (char*)heap_caps_malloc(n + 16 + tl, MALLOC_CAP_8BIT);
        if (buf == nullptr) {
            cJSON_free(out);
            cJSON_Delete(days);
            return false;
        }
        memcpy(buf, "{\"days\":", 8);
        memcpy(buf + 8, out, n);
        size_t len = 8 + n;
        if (has_tags) {
            memcpy(buf + len, ",\"tags\":", 8);
            memcpy(buf + len + 8, tags_txt.data(), tags_txt.size());
            len += 8 + tags_txt.size();
        }
        buf[len] = '}';
        buf[len + 1] = '\0';
        ok = SavePlanRawBuf(buf, len + 1);
        heap_caps_free(buf);
        cJSON_free(out);
        ESP_LOGW(TAG, "dedupe: removed %d duplicate voice items -> %u bytes ok=%d", removed,
                 (unsigned)(len + 1), (int)ok);
    }
    cJSON_Delete(days);
    return removed > 0 && ok;
}

static void PowerSenseTask(void* arg);

// 联网成功时确认“刚输入的密码确实能用”，这时才落到该 BSSID 名下。
// 失败不落库，用户再选同一台时仍会要求输入，不会被错密码锁死。
void Miaowu::OnWifiConnected() {
    ESP_LOGI(TAG, "wifi connected confirm: enter");
    wifi_ap_record_t ap = {};
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) {
        ESP_LOGW(TAG, "wifi connected confirm: get ap info failed");
        return;
    }
    if (g_pending_pass_valid) {
        if (memcmp(ap.bssid, g_pending_bssid, sizeof(g_pending_bssid)) == 0) {
            SaveBssidPassword(g_pending_bssid, g_pending_pass);
            g_pending_pass_valid = false;
            ESP_LOGI(TAG, "bssid password confirmed by successful connect");
            return;
        }
        // 连上的是别的 AP（或回退到另一台），这次密码不能记到目标 BSSID 上。
        g_pending_pass_valid = false;
    }

    // 没有待确认密码时，给“当前确实连上的这台 BSSID”补一条密码记录：
    // 这次连接已经成功，说明 SsidManager 里这份 SSID 密码对这台 AP 是有效的。
    // 只写当前 BSSID，不会把密码扩散到另一台同名 AP。
    char pass[64];
    if (!FindBssidPassword(ap.bssid, pass, sizeof(pass)) &&
        FindSsidPassword(WifiManager::GetInstance().GetSsid().c_str(), pass, sizeof(pass))) {
        SaveBssidPassword(ap.bssid, pass);
        ESP_LOGI(TAG, "bssid password seeded from current successful connection");
    }
}

void Miaowu::Start() {
    ESP_LOGW(TAG, "boot: reset_reason=%d free=%d largest=%d", (int)esp_reset_reason(),
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    if (g_net_task != nullptr) {
        return;
    }

    // 东八区；时间本身要靠下面的 SNTP 才对
    setenv("TZ", "CST-8", 1);
    tzset();

    // 离线软复位后先把 RTC 里的最后时间接回来，今日页和提醒才有正确基准；
    // 整机断电后 RTC 丢失，再用 NVS 里最后一次可信时间兜底。
    RestoreClockFromRtc();
    RestoreClockFromNvs();

    // 旧版把整份 plan 存在 NVS，现在只认 mwdata 分区，开机清一次
    PurgeLegacyNvsPlan();

    LoadCfg();
    LoadLastTag();
    LoadWifiEnabled();
    LoadOfflineMode();
    ApplyCfg();

    // 记下小智主屏指针。之后所有喵务页面都另外建 screen；离开喵务时回到这里，
    // 这样猫头/状态文字不会落在今日页上。
    {
        auto display = Board::GetInstance().GetDisplay();
        if (display != nullptr) {
            DisplayLockGuard lock(display);
            if (g_base_scr == nullptr) {
                lv_obj_t* active = lv_screen_active();
                bool is_own = (active == g_blank_scr);
                for (int i = 0; i < 9; i++) {
                    if (active == g_scr[i]) {
                        is_own = true;
                    }
                }
                if (!is_own) {
                    g_base_scr = active;
                }
                ESP_LOGW(TAG, "base scr captured: %p today=%p", (void*)g_base_scr,
                         (void*)g_scr[kPageToday]);
            }
        }
    }

#ifdef MIAOWU_WIPE_ON_BOOT
    // 清空包：这次开机把设备上的日程抹掉，抹过就不再抹，之后可以换成普通包
    if (WipeTasksOnce()) {
        ESP_LOGW(TAG, "wipe on boot: device plan cleared");
    }
#endif

    // 老固件把网页那份 raw 和日程一起存了，plan 被撑到五 KB 多，落库时连一块连续内存
    // 都找不到才崩的。启动时堆最宽裕，顺手瘦一次，之后只有 days
    {
        std::string plan = LoadPlan();
        std::string dseg;
        // 这里不再整份建树校验：5 KB 日程四百来个节点，启动时虽宽裕，也没必要花这份内存。
        // 结构对不对只看文本形状（能切出 days、是花括号包起来的一段）。
        // 而且「读不出来就重置成空」这条太危险——一次误判就把用户的日程抹了，改成只记日志
        bool shape_ok = !plan.empty() && SliceArray(plan, "days", dseg) && !dseg.empty() &&
                        dseg.front() == '{' && dseg.back() == '}';
        ESP_LOGI(TAG, "boot check: len=%u days=%d", (unsigned)plan.size(), shape_ok ? 1 : 0);
        if (!plan.empty() && !shape_ok) {
            ESP_LOGE(TAG, "plan shape looks broken (len=%u), left untouched on purpose",
                     (unsigned)plan.size());
        } else if (plan.size() > 3000) {
            std::string slim = SlimPlanBody(plan);
            if (slim == plan) {
                ESP_LOGI(TAG, "plan already slim, skip save");
            } else if (!slim.empty() && SavePlanRaw(slim)) {
                ESP_LOGI(TAG, "plan slimmed %u -> %u", (unsigned)plan.size(),
                         (unsigned)slim.size());
            }
        }
    }
    // 先把三块日程缓冲预留到上限，后面的瘦身、去重、HTTP 收发都不再申请大块
    ReservePlanBufs();
    // 历史上语音 + 手机各存一份会留下同日同名同时间的两条，开机合并一次
    DedupePlanItems();

// 给语音装一个落库工具：说完就能在议程里看见
    McpServer::GetInstance().AddTool(
        "self.schedule.add",
        "在「今日喵务」新增日程。用户要记一下、提醒、安排事情时调用。"
        "date 用 YYYY-MM-DD，time 用 HH:MM；省略表示今天/全天。"
        "kind 只有例行传 r，其余传 t；repeat 用 daily/weekday/weekly/monthly，不重复留空。"
        "一次听到多件事就每件调用一次，屏幕会逐条确认。"
        "新增必须先调用本工具；没有工具返回禁止说“已记录/已添加”。",
        PropertyList({
            Property("title", kPropertyTypeString, std::string("")),
            Property("date", kPropertyTypeString, std::string("")),
            Property("time", kPropertyTypeString, std::string("")),
            Property("kind", kPropertyTypeString, std::string("t")),
            Property("repeat", kPropertyTypeString, std::string("")),
        }),
        [](const PropertyList& props) -> ReturnValue { return AddScheduleFromVoice(props); });
    ESP_LOGI(TAG, "mcp tool self.schedule.add ready");

    // 用户对刚识别出来的那条不满意时说一句就能改，只改说到的字段
    McpServer::GetInstance().AddTool(
        "self.schedule.update",
        "改掉屏幕上那条还没确认的日程。用户刚说完一件要做的事、又说"
        "“改成下午三点”“不对，是明天”“标题应该是取快递”这类话时调用，"
        "只传要改的字段，没提到的不要传。time 传“全天”表示这天不定时间。",
        PropertyList({
            Property("title", kPropertyTypeString, std::string("")),
            Property("date", kPropertyTypeString, std::string("")),
            Property("time", kPropertyTypeString, std::string("")),
        }),
        [](const PropertyList& props) -> ReturnValue { return UpdatePendingFromVoice(props); });
    ESP_LOGI(TAG, "mcp tool self.schedule.update ready");

    // 语音删除：只定位到任务列表，不直接删；最终由屏幕二次确认
    McpServer::GetInstance().AddTool(
        "self.schedule.delete",
        "删除已有的一条任务。用户点名要删某条时调用。title 必填，date 用 YYYY-MM-DD；"
        "日期省略时在最近 7 天找最近一次。只定位列表，不直接删，等用户屏幕确认。",
        PropertyList({
            Property("title", kPropertyTypeString, std::string("")),
            Property("date", kPropertyTypeString, std::string("")),
        }),
        [](const PropertyList& props) -> ReturnValue { return DeleteScheduleFromVoice(props); });
    ESP_LOGI(TAG, "mcp tool self.schedule.delete ready");

    // 语音进入某天的删除列表：不指定具体任务，只打开列表让用户手动选
    McpServer::GetInstance().AddTool(
        "self.schedule.delete_list",
        "只进入某天的删除列表，不直接删除。用户说进入删除列表、删除某天、进入对应日期列表时调用。"
        "date 用 YYYY-MM-DD，省略为今天；title 可选，点名任务时传；kind 可选 r=例行/t=临时。"
        "进入后关闭本轮 AI，用户上下选，OK 进二次确认。",
        PropertyList({
            Property("date", kPropertyTypeString, std::string("")),
            Property("title", kPropertyTypeString, std::string("")),
            Property("kind", kPropertyTypeString, std::string("")),
        }),
        [](const PropertyList& props) -> ReturnValue { return DeleteListFromVoice(props); });
    ESP_LOGI(TAG, "mcp tool self.schedule.delete_list ready");

    // 离线模式启动时不要碰 SNTP / WiFi 省电；联网后由网络就绪回调补起
    if (!g_offline_mode) {
        StartNetworkServices();
    }

    xTaskCreate(NetTask, "mw_net", 6144, nullptr, 4, &g_net_task);
    if (g_power_task == nullptr) {
        xTaskCreate(PowerSenseTask, "mw_power", 3072, nullptr, 3, &g_power_task);
    }
}

void Miaowu::NotifyPowerPlugged() {
    Application::GetInstance().Schedule([]() {
        NoteActivity();
        auto display = Board::GetInstance().GetDisplay();
        if (display != nullptr) {
            display->ShowNotification("已接入电源 · 正在充电", 3000);
        }
    });
}

// 板子没有充电检测脚：数据线用 USB Serial/JTAG 主机连接判断；
// 纯充电线只能靠 CW2017 电压在插入瞬间的抬升做弱判断。
// 两者都只用于“亮屏提示”，不参与电量/充电状态上报。
static void PowerSenseTask(void*) {
    bool usb_prev = usb_serial_jtag_is_connected();
    int mv_prev = Board::GetInstance().GetBatteryVoltageMv();
    int64_t last_event_ms = 0;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        bool usb = usb_serial_jtag_is_connected();
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (usb && !usb_prev && now_ms - last_event_ms > 60000) {
            ESP_LOGW(TAG, "power: USB data cable plugged");
            Miaowu::NotifyPowerPlugged();
            last_event_ms = now_ms;
        }
        usb_prev = usb;

        int mv = Board::GetInstance().GetBatteryVoltageMv();
        if (mv > 0) {
            if (mv_prev > 0 && mv - mv_prev >= 40 && now_ms - last_event_ms > 45000) {
                ESP_LOGW(TAG, "power: charge voltage jump %d -> %d mV", mv_prev, mv);
                Miaowu::NotifyPowerPlugged();
                last_event_ms = now_ms;
            }
            // 拔线后电压会掉，允许下一次插入重新提示
            if (mv_prev > 0 && mv_prev - mv >= 40) {
                last_event_ms = 0;
            }
            mv_prev = mv;
        }
    }
}

void Miaowu::Show() {
    // 提交事务还没收尾时，Idle/状态监听不能抢先把屏幕刷回今日页。
    // 提交后的 UI 回调会在同一事务里负责抬出下一条确认页或回 AI。
    if (g_commit_busy) {
        ESP_LOGW(TAG, "show deferred: commit busy");
        return;
    }
    // 队列是任务权威。页面被 Idle/TLS/AI 回收后，只要队列还有条目，
    // 这里必须先把队首抬成活动待确认，不能只按 g_pending 判断而落回今日页。
    if (!g_pending && !g_dup_notice && g_pq_n > 0) {
        ESP_LOGW(TAG, "show promote queued pending: pq=%d", g_pq_n);
        NextPending();
    }
    // 回到喵务屏就从这一刻重新算息屏倒计时。AI 对话可能持续很久
    // （连接/聆听/说话/尾音），期间没有按键；若沿用进 AI 前的 g_last_act，
    // 一回到今日页就可能已经超过 off_sec，表现为“话刚说完就黑屏”。
    NoteActivity();
    g_ui_trimmed_for_tls = false;
    ESP_LOGW(TAG, "show: pending=%d built=%d page=%d free=%d largest=%d", g_pending ? 1 : 0,
             g_built ? 1 : 0, (int)g_page, (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    auto display = Board::GetInstance().GetDisplay();
    // 网络查询必须在拿 LVGL 锁之前做
    GetStaIp(g_ip, sizeof(g_ip));
    // plan 被整包改写后可能只剩 days；颜色表从独立缓存补回来
    LoadTagsCache();
    DisplayLockGuard lock(display);
    // 回议程就把猫头摘掉，免得盖在日程上
    CatDrop();
    if (!g_built) {
        // 删除模式只建列表；待确认/重复提示也只建确认页。
        // 语音建任务进来时堆常常只剩十几 KB，先建今日页再切确认页会把
        // 连续块压到 4KB 左右，真机表现就是确认页刚出来就白屏/重启。
        // 今日页由后面的 LoadPage(kPageToday) 按需建，不再和确认页抢峰值。
        if (!g_del_mode && !g_pending && !g_dup_notice) {
            BuildToday();
        }
        g_built = true;
        ESP_LOGW(TAG, "show built%s: free=%d largest=%d",
                 g_del_mode ? " list-only" : (g_pending || g_dup_notice ? " confirm-only" : " today"),
                 (int)esp_get_free_heap_size(),
                 (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
    if (g_rem_timer == nullptr) {
        g_rem_timer = lv_timer_create(ReminderTick, 1000, nullptr);
    }
    lv_obj_t* cur = lv_screen_active();
    bool cur_is_miaowu = (cur == g_blank_scr);
    for (int i = 0; i < 9; i++) {
        if (cur == g_scr[i]) {
            cur_is_miaowu = true;
        }
    }
    // 只在启动早期、确实还没记到主屏时补记一次；绝不能在今日页上“顺手”把
    // g_prev_scr 指向今日页，否则退出语音时猫头就会画在今日页上。
    if (!cur_is_miaowu && g_base_scr == nullptr) {
        g_base_scr = cur;
        ESP_LOGW(TAG, "base scr captured in show: %p", (void*)g_base_scr);
    }
    g_prev_scr = g_base_scr;
    ESP_LOGW(TAG, "show screens: cur=%p base=%p prev=%p", (void*)cur, (void*)g_base_scr,
             (void*)g_prev_scr);
    // 删除模式有自己钉住的日期；Refresh() 会把 g_date_key 拉回今天，
    // 所以这里不能无条件刷今日页，否则语音刚进列表就被改回今日页/设置行。
    // 待确认/重复提示页没有今日页时也不能 Refresh，否则会碰未建的行控件。
    if (!g_del_mode && !g_pending && !g_dup_notice) {
        if (g_scr[kPageToday] == nullptr) {
            BuildToday();
        }
        Refresh();
    }
    // 优先级：待确认的语音任务 > 重复提示 > 正在响的提醒 > 删除列表 > 议程
    if (g_pending) {
        LoadPage(kPageConfirm);
    } else if (g_dup_notice) {
        LoadPage(kPageConfirm);
    } else if (g_rem_open) {
        LoadPage(kPageRemind);
    } else if (g_del_mode) {
        DbgStage(8);
        LoadPage(kPageList);
        DbgStage(9);
        RenderList();
    } else {
        LoadPage(kPageToday);
    }
    // g_built 只表示“今日页真实存在”，不再表示“曾经建过某一页”。
    // 确认页提前释放今日页后，取消/提交路径都能据此按需重建。
    g_built = (g_scr[kPageToday] != nullptr);
    g_active = true;
    g_ui_ready = true;
    g_ui_owner = kUiOwnerMiaowu;
}

// AI 正在连接/聆听/说话时，屏幕所有权必须归 AI；此时不能再用
// g_ui_hold_until / g_ai_face_guard_until 把喵务页钉在屏幕上。
// 否则音频通道已经打开、状态已经 Listening，但 Hide() 提前返回，
// ChatFaceOn() 又因为 g_active=true 返回，用户看到的就是“连接中/激活不了”。
static bool AiOwnsUiNow() {
    DeviceState st = Application::GetInstance().GetDeviceState();
    return st == kDeviceStateConnecting || st == kDeviceStateListening ||
           st == kDeviceStateSpeaking || st == kDeviceStateNotifying;
}

void Miaowu::Hide() {
    if (!g_active) {
        return;
    }
    bool ai_owns_ui = AiOwnsUiNow();
    // 非 AI 状态下才尊重“刚确认完，先别被猫头抢走”的短保护；
    // AI 主动接管时必须让路，否则会把音频已连接、UI 仍归喵务的状态卡死。
    if (!ai_owns_ui && g_ai_face_guard_until != 0 &&
        time(nullptr) < g_ai_face_guard_until) {
        return;
    }
    // 删除列表是独立状态：AI 收尾、状态机回 Idle 时都不能把屏抢回猫头。
    // 出口只有列表底部的“返回今日”或删除完成后的显式切换。
    if (g_del_mode) {
        return;
    }
    // 确认页和提醒屏正开着的时候不让小智接管屏幕，否则刚弹出来的界面会被盖掉；
    // 但 AI 状态已经激活时例外，否则又会回到“音频开了、界面没交出去”。
    if (!ai_owns_ui && (g_pending || g_rem_open)) {
        return;
    }
    // 刚确认完一条日程，语音那边还在收尾，这一小会儿别把屏切回对话界面。
    // 这个保护只在非 AI 状态生效，用户主动发起下一次会话不受影响。
    if (!ai_owns_ui && g_ui_hold_until != 0 && time(nullptr) < g_ui_hold_until) {
        return;
    }
    auto display = Board::GetInstance().GetDisplay();
    {
        DisplayLockGuard lock(display);
        lv_obj_t* target = (g_base_scr != nullptr) ? g_base_scr : g_prev_scr;
        if (target == nullptr || target == g_blank_scr) {
            target = g_prev_scr;
        }
        if (target != nullptr && target != g_blank_scr) {
            lv_screen_load(target);
            // 今日页是另一块 screen，切换后全屏重绘一次，避免旧页像素残留在帧缓冲里
            lv_obj_invalidate(target);
            ESP_LOGW(TAG, "hide: target=%p base=%p active=%p today=%p", (void*)target,
                     (void*)g_base_scr, (void*)lv_screen_active(), (void*)g_scr[kPageToday]);
        } else {
            ESP_LOGW(TAG, "hide: no base screen, keep active=%p", (void*)lv_screen_active());
        }
        g_active = false;
        g_ui_owner = kUiOwnerAi;
    }
    ApplyXiaozhiTheme(true);
}

bool Miaowu::IsActive() { return g_active; }

void Miaowu::ChatFaceOn() {
    // 语音唤醒可以在息屏状态下发生（不一定有按键）；AI 接管屏幕前
    // 先把背光恢复并把空闲计时续上，避免猫头刚出来屏幕还是黑的。
    NoteActivity();
    if (g_pending || g_rem_open) {
        return;
    }
    // 会话一开，TLS(4K+4K)、MCP 工具列表(3.2K)、音频缓冲就会陆续占内存，
    // 空闲堆会从 39KB 掉到 4~6KB。趁此刻还宽裕，先把日程缓冲要回来，
    // 这样第一次用语音布置任务时不用再扩容（扩容失败＝abort 重启）
    if (g_plan_cache.capacity() < kPlanCapMin && esp_get_free_heap_size() > 28000 &&
        heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) > 11264) {
        ReservePlanBufs();
        ESP_LOGW(TAG, "chat face: pre-reserve plan buf cap=%u free=%d largest=%d",
                 (unsigned)g_plan_cache.capacity(), (int)esp_get_free_heap_size(),
                 (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
    // 喵务自己的界面还在显示（比如刚建完任务停在今日页），这回屏归喵务，
    // 猫头是给语音界面用的，别叠上来
    // 喵务界面还在显示时不能直接返回：如果 AI 状态已经激活，
    // 先强制把屏幕所有权交给 AI；只有 Hide() 因删除/确认等状态
    // 仍然无法释放时，才保持现状。
    if (g_active) {
        if (!AiOwnsUiNow()) {
            return;
        }
        Miaowu::Hide();
        if (g_active) {
            return;
        }
    }
    if (!AiOwnsUiNow() && g_ai_face_guard_until != 0 &&
        time(nullptr) < g_ai_face_guard_until) {
        return;
    }
    auto display = Board::GetInstance().GetDisplay();
    if (display == nullptr) {
        return;
    }
    DisplayLockGuard lock(display);
    // 猫头属于小智界面，必须画在小智主屏上。这里再兜一次底：即使上层漏了
    // Miaowu::Hide()，也不能让猫头/“聆听中”落到今天页或设置页上。
    if (g_base_scr != nullptr && lv_screen_active() != g_base_scr) {
        lv_screen_load(g_base_scr);
        lv_obj_invalidate(g_base_scr);
        ESP_LOGW(TAG, "chat face: force base=%p", (void*)g_base_scr);
    }
    CatEnsure();
    g_ui_owner = kUiOwnerAi;
}

// 上次「按一下只是把屏幕点亮」的时刻。同一次按压的 click / 长按回调
// 会在这之后紧接着触发，用这个时间戳把它们吞掉，免得唤醒的同时又翻页或起语音
static uint32_t g_wake_ms = 0;

bool Miaowu::WakeIfDimmed() {
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (!g_dimmed) {
        g_wake_ms = 0;          // 屏幕本来就是亮的：这是新的一次按键，解除吞键
        return false;
    }
    NoteActivity();             // 里面会把 g_dimmed 清掉并恢复背光
    g_wake_ms = (now == 0) ? 1 : now;
    ProbeNetworkOnUserActivity();
    ESP_LOGI(TAG, "key wake: screen restored");
    return true;
}

bool Miaowu::KeySwallowed() {
    if (g_wake_ms == 0) {
        return false;
    }
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if ((uint32_t)(now - g_wake_ms) > 1500) {
        g_wake_ms = 0;
        return false;
    }
    return true;
}

void Miaowu::OnKeyUp() {
    NoteActivity();
    ProbeNetworkOnUserActivity();
    if (!g_active) {
        return;
    }
    auto display = Board::GetInstance().GetDisplay();
    DisplayLockGuard lock(display);
    if (RemActive()) {
        RemClose(false);
        return;
    }
    if (g_tag_pick) {
        int n = TagPickCount() + 1;
        g_tag_pick_sel = (g_tag_pick_sel + n - 1) % n;
        RenderTagPicker();
        return;
    }
    if (g_page == kPageConfirm) {
        int n = DelConfirmOptCount();
        g_pending_sel = (g_pending_sel + n - 1) % n;
        RenderConfirm();
        return;
    }
    if (g_page == kPageWifi) {
        int total = g_ap_count + 1;  // 最后一项是返回
        int pos = g_wifi_back_sel ? g_ap_count : (g_ap_sel < 0 ? 0 : g_ap_sel);
        if (total <= 0) {
            pos = 0;
        } else {
            pos = (pos - 1 + total) % total;
        }
        if (g_ap_count <= 0 || pos >= g_ap_count) {
            g_wifi_back_sel = true;
            g_ap_sel = -1;
        } else {
            g_wifi_back_sel = false;
            g_ap_sel = pos;
        }
        RenderWifi();
        return;
    }
    if (g_page == kPageKey) {
        g_pad_idx = (g_pad_idx + kPadTotal - 1) % kPadTotal;
        RenderKey();
        return;
    }
    if (g_page == kPageAbout) {
        LoadPage(kPageSettings);
        return;
    }
    if (g_page == kPageSettings) {
        if (g_set_edit >= 0) {
            StepSettingValue(1);
            RenderSettings();
            return;
        }
        g_set_sel = (g_set_sel + kSetCount - 1) % kSetCount;
        RenderSettings();
        return;
    }
    if (g_page == kPageCalendar) {
        g_cal_d--;
        if (g_cal_d < 1) {
            g_cal_m--;
            if (g_cal_m < 1) {
                g_cal_m = 12;
                g_cal_y--;
            }
            g_cal_d = DaysInMonth(g_cal_y, g_cal_m);
        }
        RenderCalendar();
        return;
    }
    if (g_page == kPageList) {
        if (g_del_mode) {
            int total = g_count + 2;   // 任务 / 日历 / 返回
            if (g_list_sel < 0 || g_list_sel >= total) g_list_sel = 0;
            g_list_sel = (g_list_sel + total - 1) % total;
            RenderList();
        } else {
            int total = g_count + ((g_count > 5) ? 1 : 0);
            if (total > 0) {
                if (g_list_sel < 0 || g_list_sel >= total) g_list_sel = 0;
                g_list_sel = (g_list_sel + total - 1) % total;
                RenderList();
            }
        }
        return;
    }
    if (g_del_mode) {
        if (g_count <= 0) return;
        g_sel = (g_sel <= 0) ? (g_count - 1) : (g_sel - 1);
        RenderRows();
        return;
    }
    // 今日页：-1 是顶部日期行，g_count 是底部设置行，两头接上循环
    g_sel--;
    if (g_sel < -1) {
        g_sel = g_count;
    }
    // 超过 5 条时中间那几条根本没有行对象（早被折进“还有 N 条”了），
    // 从设置行往上一格会落到看不见的任务上，得一路按上去才摸到“还有 N 条”。
    // 这里直接落到“还有 N 条”那一行（索引 kMaxRows-1），一格到位。
    if (g_count > kMaxRows && g_sel == g_count - 1) {
        g_sel = kMaxRows - 1;
    }
    RenderRows();
}

void Miaowu::OnKeyDown() {
    NoteActivity();
    ProbeNetworkOnUserActivity();
    if (!g_active) {
        return;
    }
    if (g_offline_notice) {
        return;
    }
    auto display = Board::GetInstance().GetDisplay();
    DisplayLockGuard lock(display);
    if (RemActive()) {
        RemClose(false);
        return;
    }
    if (g_tag_pick) {
        int n = TagPickCount() + 1;
        g_tag_pick_sel = (g_tag_pick_sel + 1) % n;
        RenderTagPicker();
        return;
    }
    if (g_page == kPageConfirm) {
        int n = DelConfirmOptCount();
        g_pending_sel = (g_pending_sel + 1) % n;
        RenderConfirm();
        return;
    }
    if (g_page == kPageWifi) {
        int total = g_ap_count + 1;  // 最后一项是返回
        int pos = g_wifi_back_sel ? g_ap_count : (g_ap_sel < 0 ? 0 : g_ap_sel);
        if (total <= 0) {
            pos = 0;
        } else {
            pos = (pos + 1) % total;
        }
        if (g_ap_count <= 0 || pos >= g_ap_count) {
            g_wifi_back_sel = true;
            g_ap_sel = -1;
        } else {
            g_wifi_back_sel = false;
            g_ap_sel = pos;
        }
        RenderWifi();
        return;
    }
    if (g_page == kPageKey) {
        g_pad_idx = (g_pad_idx + 1) % kPadTotal;
        RenderKey();
        return;
    }
    if (g_page == kPageAbout) {
        LoadPage(kPageSettings);
        return;
    }
    if (g_page == kPageSettings) {
        if (g_set_edit >= 0) {
            StepSettingValue(-1);
            RenderSettings();
            return;
        }
        g_set_sel = (g_set_sel + 1) % kSetCount;
        RenderSettings();
        return;
    }
    if (g_page == kPageCalendar) {
        g_cal_d++;
        if (g_cal_d > DaysInMonth(g_cal_y, g_cal_m)) {
            g_cal_d = 1;
            g_cal_m++;
            if (g_cal_m > 12) {
                g_cal_m = 1;
                g_cal_y++;
            }
        }
        RenderCalendar();
        return;
    }
    if (g_page == kPageList) {
        if (g_del_mode) {
            int total = g_count + 2;
            if (g_list_sel < 0 || g_list_sel >= total) g_list_sel = 0;
            g_list_sel = (g_list_sel + 1) % total;
            RenderList();
        } else {
            int total = g_count + ((g_count > 5) ? 1 : 0);
            if (total > 0) {
                if (g_list_sel < 0 || g_list_sel >= total) g_list_sel = 0;
                g_list_sel = (g_list_sel + 1) % total;
                RenderList();
            }
        }
        return;
    }
    if (g_del_mode) {
        if (g_count <= 0) return;
        g_sel = (g_sel + 1) % g_count;
        RenderRows();
        return;
    }
    int prev_sel = g_sel;
    g_sel++;
    if (g_sel > g_count) {
        g_sel = -1;
    }
    // 和上键对称：从“还有 N 条”往下一格直接到设置行，不经过看不见的中间条目
    if (g_count > kMaxRows && prev_sel == kMaxRows - 1) {
        g_sel = g_count;
    }
    RenderRows();
}

void Miaowu::OnKeyOk() {
    NoteActivity();
    ProbeNetworkOnUserActivity();
    if (!g_active) {
        ESP_LOGW(TAG, "ok ignored: miaowu not active");
        return;
    }
    if (g_offline_notice) {
        HideOfflineNotice();
        return;
    }
    if (g_commit_busy) {
        ESP_LOGW(TAG, "ok ignored: commit busy");
        return;
    }
    if (g_dup_notice) {
        // 重复提示：如果这一句里还有下一条，继续弹下一条确认页；
        // 只有全部处理完才回 AI 对话。
        bool more = g_dup_has_next;
        g_dup_notice = false;
        g_dup_has_next = false;
        if (more && NextPending()) {
            LoadPage(kPageConfirm);
            RenderConfirm();
        } else {
            g_voice_batch_any = false;
            g_ui_hold_until = 0;
            Miaowu::Hide();
            Miaowu::ChatFaceOn();
        }
        return;
    }
    ESP_LOGI(TAG, "ok pressed: page=%d sel=%d pending_sel=%d count=%d pending=%d",
             (int)g_page, g_sel, g_pending_sel, g_count, g_pending ? 1 : 0);
    auto display = Board::GetInstance().GetDisplay();
    DisplayLockGuard lock(display);
    if (g_tag_pick) {
        int n = TagPickCount();
        if (g_tag_pick_sel >= 0 && g_tag_pick_sel < n) {
            CloseTagPicker(true);
        } else {
            CloseTagPicker(false);
        }
        return;
    }
    if (RemActive()) {
        RemClose(true);
        return;
    }
    if (g_page == kPageConfirm && g_del_confirm) {
        HandleDeleteConfirmOk();
        return;
    }
    if (g_page == kPageConfirm) {
        if (!g_pending) {
            LoadPage(kPageToday);
            return;
        }
        if (g_pending_sel == 2) {
            if (g_pending_lead == 0) {
                g_pending_lead = 5;
            } else if (g_pending_lead == 5) {
                g_pending_lead = 10;
            } else if (g_pending_lead == 10) {
                g_pending_lead = 30;
            } else if (g_pending_lead == 30) {
                g_pending_lead = -1;
            } else {
                g_pending_lead = 0;
            }
            RenderConfirm();
            return;
        }
        if (g_pending_sel == 3) {
            OpenTagPicker();
            return;
        }
        if (g_pending_sel == 4) {
            // 取消这一条，但同一句里还有下一条时继续下一条
            g_pending = false;
            if (NextPending()) {
                LoadPage(kPageConfirm);
                RenderConfirm();
            } else if (g_voice_batch_any) {
                g_voice_batch_any = false;
                g_ui_hold_until = 0;
                Miaowu::Hide();
                Miaowu::ChatFaceOn();
            } else {
                LoadPage(kPageToday);
                Refresh();
            }
            return;
        }
        char date[16];
        snprintf(date, sizeof(date), "%s", g_pending_date);
        // 屏上那一下选择是最终答案：选了「存为临时」就不再按语音里的频率展开。
        // 以前这里只要语音说过"每天/每周"（repeat>0）就强制按例行落库，
        // 用户在屏上改成「存为临时」也没用，事后看还是例行 —— 就是因为这里
        // 把 repeat>0 当成了「一定是例行」。
        const char* kind;
        int repeat = g_pending_repeat;
        if (g_pending_sel == 0) {
            kind = "t";
            repeat = 0;
        } else {
            kind = "r";
            // 手选了「例行」但语音没说频率，就按每天算，不然明天又没了
            if (repeat == 0) {
                repeat = 1;
            }
            g_pending_repeat = repeat;
        }
        DbgStage(13);
        bool ok = (repeat > 0)
                      ? ExpandAndInsert(g_pending_date, g_pending_title, g_pending_time, kind,
                                        g_pending_lead, repeat, g_pending_tag)
                      : InsertPlanItem(g_pending_date, g_pending_title, g_pending_time, kind,
                                       g_pending_lead, g_pending_tag);
        ESP_LOGI(TAG, "commit stage: insert ok=%d free=%d largest=%d title=%s",
                 (int)ok, (int)esp_get_free_heap_size(),
                 (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT), g_pending_title);
        if (!ok && g_insert_all_dup) {
            // 同一天同名同时间已经在计划里：不是没点动，而是去重拒绝写入。
            // 给明确提示并结束这一条，避免用户反复按 OK 都像无效。
            ESP_LOGW(TAG, "voice duplicate: %s %s %s", g_pending_title, g_pending_date,
                     g_pending_time);
            // 不再把同一个确认页留在“删除”选项上；改为独立重复提示弹窗。
            // 短按 OK 返回 AI 对话，可以直接重说；长按 OK 回今日页。
            g_pending = false;
            g_dup_notice = true;
            g_dup_has_next = (g_pq_n > 0);
            g_ui_hold_until = 0;
            RenderConfirm();
        } else if (!ok) {
            // 以前这里静默失败：点了"存为例行"屏上什么都不变，像没反应。
            // 至少要把原因留进日志，并给用户一句能看懂的提示
            ESP_LOGE(TAG, "voice commit failed: %s %s %s kind=%s repeat=%d free=%d largest=%d",
                     g_pending_title, g_pending_date, g_pending_time, kind, g_pending_repeat,
                     (int)esp_get_free_heap_size(),
                     (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
            g_ui_hold_until = time(nullptr) + 6;
        }
        if (ok) {
            ESP_LOGI(TAG, "voice committed: %s %s %s kind=%s repeat=%d", g_pending_title,
                     g_pending_date, g_pending_time, kind, g_pending_repeat);
            g_commit_busy = true;
            DbgStage(14);
            g_pending = false;
            // 任务已经落库，这次对话就该结束了：
            // 只打断播报不够，会话还挂着，过一阵框架会自己说一句"那先不打扰你了"。
            // 直接把状态推回 Idle，会话收尾，屏也留在今日页
            Application::GetInstance().Schedule([]() {
                Application::GetInstance().AbortSpeaking(kAbortReasonNone);
                Application::GetInstance().SetDeviceState(kDeviceStateIdle);
            });
            // 建完直接回今天的安排，不钉在任务所在那天
            g_pin_time = 0;
            g_pin_until = 0;
            // 建完之后短暂留在今日页，避免会话收尾的一两拍把屏抢回猫头；
            // 但绝不能守 240 秒：用户下一秒长按 OK 要求激活 AI 时，
            // Hide() 会被这个 hold 挡住，音频已连上而屏幕仍停在今日页。
            // AI 状态激活时 Hide() 已不检查 hold，这里再缩短到 4 秒兜底。
            g_ui_hold_until = time(nullptr) + 4;
            // 别在这个按键 handler 里立刻拆建 LVGL 屏：刚落库 + 正在打断播报，
            // 这一刻堆最紧，原来直接 LoadPage 会把内存顶到分配失败（第一次
            // 连建两条时崩过一次）。丢到主循环下一拍再做，峰值就错开了。
            // 同时捕获页面 generation：如果这期间页面被 TLS/低内存裁掉，
            // 这个旧回调不能再按旧页面状态去建确认页或刷今日页。
            uint32_t page_epoch = g_page_epoch;
            DbgStage(15);
            Application::GetInstance().Schedule([page_epoch]() {
                if (page_epoch != g_page_epoch) {
                    ESP_LOGW(TAG, "stale commit ui callback: epoch %u -> %u",
                             (unsigned)page_epoch, (unsigned)g_page_epoch);
                    // 页面 generation 只能保护“旧控件不能再写”，不能把
                    // 业务上的“抬出下一条待确认”一起丢掉。队列还有条目时
                    // 重新投递一次 Show，让新的页面自己重建确认页。
                    if (NextPending()) {
                        ESP_LOGI(TAG, "stale commit advance pending: %s %s %s", g_pending_title,
                                 g_pending_date, g_pending_time);
                        g_commit_busy = false;
                        DbgStage(16);
                        Application::GetInstance().Schedule([]() { Miaowu::Show(); });
                        return;
                    }
                    g_commit_busy = false;
                    return;
                }
                DbgStage(16);
                if (NextPending()) {
                    ESP_LOGI(TAG, "next pending: %s %s %s", g_pending_title, g_pending_date,
                             g_pending_time);
                    LoadPage(kPageConfirm);
                    RenderConfirm();
                } else if (g_voice_batch_any) {
                    // 这一句语音里的任务全部确认完，回 AI 对话，方便继续说话
                    g_voice_batch_any = false;
                    g_ui_hold_until = 0;
                    Miaowu::Hide();
                    Miaowu::ChatFaceOn();
                } else {
                    LoadPage(kPageToday);
                    Refresh();
                }
                g_commit_busy = false;
                DbgStage(17);
            });
        }
        return;
    }

    if (g_page == kPageWifi) {
        if (g_wifi_back_sel || g_ap_count <= 0) {
            LoadPage(kPageSettings);
            RenderSettings();
            return;
        }
        if (g_ap_sel < 0 || g_ap_sel >= g_ap_count) {
            return;
        }
        snprintf(g_key_ssid, sizeof(g_key_ssid), "%s", g_ap[g_ap_sel].ssid);
        {
            auto& wm = WifiManager::GetInstance();
            // 只有“选中的这一台 BSSID 就是当前连着的那台”才跳过。
            if (wm.IsConnected() && WifiEntryIsCurrent(g_ap[g_ap_sel])) {
                ESP_LOGI(TAG, "wifi already connected to selected bssid: %s, skip reconnect",
                         g_key_ssid);
                LoadPage(kPageSettings);
                RenderSettings();
                return;
            }
            // 这台 BSSID 存过密码，或网页后台保存过这个 SSID，都直接连。
            // 不再把旧密码放进键盘页，避免明文回显，也省掉一次确认。
            char saved[64];
            bool known = FindBssidPassword(g_ap[g_ap_sel].bssid, saved, sizeof(saved));
            if (!known) {
                known = FindSsidPassword(g_key_ssid, saved, sizeof(saved));
            }
            if (known) {
                ESP_LOGI(TAG, "wifi saved, connect selected ap directly: %s", g_key_ssid);
                bool ok = WifiSaveAndConnectAp(g_ap_sel);
                ESP_LOGI(TAG, "wifi saved connect result=%d", (int)ok);
                // 不在按键回调里立刻拆 WiFi 页：WiFi 状态切换和 LVGL 换页错开一拍
                Application::GetInstance().Schedule([]() {
                    LoadPage(kPageSettings);
                    RenderSettings();
                });
                return;
            }
            // 没保存过才进密码页；输入框始终从空开始，绝不回填旧密码。
            g_key_pass[0] = 0;
            g_key_pass_len = 0;
        }
        g_pad_idx = 0;
        g_pad_mode = 1;
        snprintf(g_key_title, sizeof(g_key_title), "输入密码");
        memcpy(g_key_bssid, g_ap[g_ap_sel].bssid, sizeof(g_key_bssid));
        g_key_channel = g_ap[g_ap_sel].ch;
        g_key_bssid_valid = true;
        LoadPage(kPageKey);
        RenderKey();
        return;
    }

    if (g_page == kPageKey) {
        if (g_pad_idx == kPadCancel) {
            g_key_bssid_valid = false;
            g_pending_pass_valid = false;
            LoadPage(kPageWifi);
            RenderWifi();
            return;
        }
        if (g_pad_idx == kPadBack) {
            if (g_key_pass_len > 0) {
                g_key_pass[--g_key_pass_len] = 0;
            }
            RenderKey();
            return;
        }
        if (g_pad_idx == kPadShift) {
            g_pad_mode = (g_pad_mode + 1) % 3;
            RenderKey();
            return;
        }
        if (g_pad_idx == kPadDone) {
            // 刚敲完密码：先存密码，再按扫描列表里选中的那台（BSSID）连
            SsidManager::GetInstance().AddSsid(g_key_ssid, g_key_pass);
            bool pinned = false;
            if (g_key_bssid_valid) {
                pinned = WifiManager::GetInstance().ConnectToSsidBssid(
                    g_key_ssid, g_key_pass, g_key_bssid, g_key_channel);
                ESP_LOGI(TAG, "wifi new pass + connect frozen ap ok=%d", (int)pinned);
                if (pinned) {
                    memcpy(g_pending_bssid, g_key_bssid, sizeof(g_pending_bssid));
                    snprintf(g_pending_pass, sizeof(g_pending_pass), "%s", g_key_pass);
                    g_pending_pass_valid = true;
                }
            }
            if (!pinned && !g_key_bssid_valid) {
                // 只有没冻结 BSSID 的兜底路径才按 SSID 连接；
                // 冻结了目标 AP 时宁可失败重试，也不能回退到同名另一台。
                WifiSaveAndConnect(g_key_ssid, g_key_pass);
            }
            LoadPage(kPageSettings);
            RenderSettings();
            return;
        }
        if (g_key_pass_len < 63) {
            g_key_pass[g_key_pass_len++] = kPad[g_pad_mode][g_pad_idx][0];
            g_key_pass[g_key_pass_len] = 0;
        }
        RenderKey();
        return;
    }

    if (g_page == kPageAbout) {
        LoadPage(kPageSettings);
        return;
    }

    if (g_page == kPageSettings) {
        // 调整态：再按一次 OK 就是确认退出，不新建页面。
        if (g_set_edit >= 0) {
            g_set_edit = -1;
            ESP_LOGI(TAG, "settings edit done: brightness=%d volume=%d", g_cfg.brightness,
                     g_cfg.volume);
            RenderSettings();
            return;
        }
        switch (g_set_sel) {
            case 0:
            case 1:
            case 2:
            case 3:
                // 短按 OK 激活调整态，之后交给上下键改值，再按 OK 退出。
                g_set_edit = g_set_sel;
                ESP_LOGI(TAG, "settings edit start: sel=%d bright=%d volume=%d off=%d light=%d",
                         g_set_sel, g_cfg.brightness, g_cfg.volume, g_cfg.off_sec, g_cfg.light);
                RenderSettings();
                return;
            case 4:
                // 每次从设置进 WiFi 都从热点列表开始；返回项放在列表下面。
                g_wifi_back_sel = false;
                LoadPage(kPageWifi);
                return;
            case 5: {
                // 离线模式独立于 WiFi 开关：这里只决定“开机是否自动联网”。
                // 打开时立即停网并落 NVS；关闭时直接恢复联网。
                bool next = !g_offline_mode;
                SetOfflineMode(next);
                RenderSettings();
                auto display = Board::GetInstance().GetDisplay();
                if (display != nullptr) {
                    display->ShowNotification(next ? "离线模式 · 已开启" : "离线模式关闭 · 正在联网", 3000);
                }
                Application::GetInstance().Schedule([next]() {
                    if (next) {
                        Application::GetInstance().StopNetworkFromSettings();
                    } else {
                        Application::GetInstance().StartNetworkFromSettings();
                    }
                });
                return;
            }
            case 6:
                LoadPage(kPageAbout);
                return;
            default:
                LoadPage(kPageToday);
                RenderRows();
                return;
        }
        SaveCfg();
        RenderSettings();
        return;
    }

    // 今日页：选到最下面的设置行就进设置，否则把当前任务打勾
    if (g_page == kPageCalendar) {
        char d[16];
        snprintf(d, sizeof(d), "%04d-%02d-%02d", g_cal_y, g_cal_m, g_cal_d);
        if (g_del_mode) {
            // 删除列表里打开日历：选完日期回到该日期的删除列表，而不是普通今日页
            ESP_LOGI(TAG, "delete calendar pick: %s", d);
            EnterDeleteMode(d, "");
            return;
        }
        PinToDate(d, 900);         // 只看这一小会儿，到期自动回到今天
        ESP_LOGI(TAG, "calendar pick: %s", d);
        LoadPage(kPageToday);
        Refresh();
        return;
    }

    if (g_page == kPageList) {
        if (g_del_mode) {
            if (g_list_sel == g_count) {
                // 底部日历入口：选日期后仍回删除列表
                struct tm d = {};
                int y = 0, m = 0, dd = 0;
                if (sscanf(g_date_key, "%d-%d-%d", &y, &m, &dd) == 3) {
                    g_cal_y = y; g_cal_m = m; g_cal_d = dd;
                } else {
                    GetCst(&d);
                    g_cal_y = d.tm_year + 1900; g_cal_m = d.tm_mon + 1; g_cal_d = d.tm_mday;
                }
                LoadPage(kPageCalendar);
                RenderCalendar();
                return;
            }
            if (g_list_sel > g_count) {
                // 最底部返回：退出删除模式，直接回今日
                ExitDeleteToToday();
                return;
            }
            if (g_list_sel >= 0 && g_list_sel < g_count) {
                OpenDeleteConfirm(g_list_sel);
            }
            return;
        }
        if (g_count > 5 && g_list_sel >= g_count) {
            // 普通长列表底部“返回今日”：短按直接回今日，不退出删除模式。
            LoadPage(kPageToday);
            Refresh();
            return;
        }
        if (g_list_sel >= 0 && g_list_sel < g_count && ToggleDone(g_rows[g_list_sel].id)) {
            Refresh();
            LoadPage(kPageList);
        }
        return;
    }

    if (g_del_mode) {
        if (g_sel >= 0 && g_sel < g_count) {
            OpenDeleteConfirm(g_sel);
        }
        return;
    }
    if (g_sel > g_count) {
        g_sel = g_count;
    }
    if (g_sel < 0) {                       // 顶部日期行 → 打开日历
        struct tm vt;
        GetCst(&vt);
        g_cal_y = vt.tm_year + 1900;
        g_cal_m = vt.tm_mon + 1;
        g_cal_d = vt.tm_mday;
        LoadPage(kPageCalendar);
        return;
    }
    if (g_sel == g_count) {
        LoadPage(kPageSettings);
        return;
    }
    if (g_count > kMaxRows && g_sel == kMaxRows - 1) {   // “还有 N 条”
        g_list_sel = 0;
        LoadPage(kPageList);
        return;
    }
    if (ToggleDone(g_rows[g_sel].id)) {
        Refresh();
    }
}

// 长按 OK：只有任务列表页（今日 / 全部列表）留给语音，其他页面都是返回上一级
bool Miaowu::OnKeyLongOk() {
    NoteActivity();
    ProbeNetworkOnUserActivity();
    ESP_LOGI(TAG, "long ok: page=%d pending=%d dup=%d del=%d free=%d largest=%d",
             (int)g_page, g_pending ? 1 : 0, g_dup_notice ? 1 : 0, g_del_mode ? 1 : 0,
             (int)esp_get_free_heap_size(),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    if (g_offline_notice) {
        return true;
    }
    if (g_dup_notice) {
        g_dup_notice = false;
        g_dup_has_next = false;
        g_voice_batch_any = false;
        g_ui_hold_until = 0;
        // 低内存时不要在按键回调里立刻拆确认页，交给主循环下一拍
        Application::GetInstance().Schedule([]() {
            LoadPage(kPageToday);
            Refresh();
        });
        return true;
    }
    // 删除列表里长按 OK 不再当作"返回今日"：出口统一放在底部返回行，
    // 避免用户想长按唤醒/继续操作时被意外踢出删除模式。
    if (g_del_mode && g_page == kPageList) {
        ESP_LOGI(TAG, "delete list long OK ignored, use bottom back row");
        return true;
    }
    // 用户按 OK 就是要唤醒/回到 AI：先把"建完任务别抢屏"的守卫撤掉，
    // 否则 240 秒内 Hide() 一直被打回，会话根本起不来
    g_ui_hold_until = 0;
    if (!g_active) {
        return false;
    }
    auto display = Board::GetInstance().GetDisplay();
    DisplayLockGuard lock(display);
    if (g_tag_pick) {
        CloseTagPicker(false);
        return true;
    }
    if (g_page == kPageToday && !AiNetworkReady()) {
        ESP_LOGW(TAG, "offline AI wake blocked");
        ShowOfflineNotice();
        return true;
    }
    if (RemActive()) {
        RemClose(false);
        return true;
    }
    if (g_page == kPageConfirm && g_del_confirm) {
        g_del_confirm = false;
        FinishDeleteUi();
        return true;
    }
    if (g_del_mode) {
        g_del_mode = false;
        g_del_confirm = false;
        if (g_page == kPageList) {
            RenderList();
        } else {
            RenderRows();
        }
        HideDeleteModeTip();
        return true;
    }
    // 只有今日页长按回小智；进了「还有 N 条」的列表页，长按就是返回今日页
    if (g_page == kPageToday) {
        // 用户明确要唤醒 AI：撤掉返回今日后的短时防抢屏保护，否则音频已经
        // 连上但 Hide/ChatFaceOn 被挡 5 秒，屏幕仍停在今日页，看起来像没连上。
        g_ai_face_guard_until = 0;
        return false;
    }
    if (g_page == kPageList) {
        LoadPage(kPageToday);
        Refresh();
        return true;
    }
    if (g_page == kPageKey) {
        LoadPage(kPageWifi);
        RenderWifi();
        return true;
    }
    if (g_page == kPageWifi) {
        // 长按“返回”仍是回设置；长按某台 AP 则是改这台 AP 的密码。
        if (!g_wifi_back_sel && g_ap_count > 0 && g_ap_sel >= 0 && g_ap_sel < g_ap_count) {
            snprintf(g_key_ssid, sizeof(g_key_ssid), "%s", g_ap[g_ap_sel].ssid);
            // 修改密码时也从空开始；旧密码不回显到屏幕上
            g_key_pass[0] = 0;
            g_key_pass_len = 0;
            g_pad_idx = 0;
            g_pad_mode = 1;
            snprintf(g_key_title, sizeof(g_key_title), "修改密码（重新输入）");
            memcpy(g_key_bssid, g_ap[g_ap_sel].bssid, sizeof(g_key_bssid));
            g_key_channel = g_ap[g_ap_sel].ch;
            g_key_bssid_valid = true;
            LoadPage(kPageKey);
            RenderKey();
            return true;
        }
        LoadPage(kPageSettings);
        RenderSettings();
        return true;
    }
    if (g_page == kPageAbout) {
        LoadPage(kPageSettings);
        RenderSettings();
        return true;
    }
    if (g_page == kPageSettings) {
        // 调整中长按先取消调整，留在设置页；再长按才返回今日页。
        if (g_set_edit >= 0) {
            g_set_edit = -1;
            RenderSettings();
            return true;
        }
        LoadPage(kPageToday);
        Refresh();
        return true;
    }
    if (g_page == kPageCalendar) {
        // 长按就是把浏览日期拉回今天
        g_pin_time = 0;
        g_pin_until = 0;
        LoadPage(kPageToday);
        Refresh();
        return true;
    }
    if (g_page == kPageConfirm) {
        g_pending = false;
        g_dup_has_next = false;
        g_voice_batch_any = false;
        g_ui_hold_until = 0;
        Application::GetInstance().Schedule([]() {
            LoadPage(kPageToday);
            Refresh();
        });
        return true;
    }
    LoadPage(kPageToday);
    return true;
}
