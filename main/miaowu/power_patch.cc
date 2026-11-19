#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <esp_http_server.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lvgl.h>
#include "board.h"
#include "display.h"

static const char* TAG = "HttpPwr";
static volatile uint64_t g_last_http_us = 0;
static volatile int g_stage = -1;   // -1 unknown, 2 performance, 1 balanced, 0 low
static bool g_task_started = false;
static void start_battery_ui_timer();

// Existing application symbols.  The original (pre-patch) miaowu.cc object is
// kept in the archive, so the HTTP activity instrumentation lives here and is
// injected through the httpd_start wrapper below.
extern "C" void* board_get_instance() asm("_ZN5Board11GetInstanceEv");
extern "C" void wifi_set_power(void* self, int level)
    asm("_ZN9WifiBoard17SetPowerSaveLevelE14PowerSaveLevel");

static void apply_power(void)
{
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t idle_ms;
    if (g_last_http_us == 0) {
        idle_ms = 0;
    } else {
        uint32_t last_ms = (uint32_t)(g_last_http_us / 1000);
        idle_ms = now_ms - last_ms;
    }

    int target;
    if (idle_ms <= 60000) {
        target = 2;      // PERFORMANCE
    } else if (idle_ms <= 300000) {
        target = 1;      // BALANCED
    } else {
        target = 0;      // LOW_POWER
    }

    if (target != g_stage) {
        g_stage = target;
        wifi_set_power(board_get_instance(), target);
        ESP_LOGW(TAG, "http idle power stage -> %d (idle=%u ms)", target, (unsigned)idle_ms);
    }
}

static void power_task(void* arg)
{
    (void)arg;
    while (true) {
        apply_power();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

extern "C" void miaowu_note_http_activity()
    asm("_ZN6Miaowu16NoteHttpActivityEv");
extern "C" void miaowu_note_http_activity()
{
    g_last_http_us = (uint64_t)esp_timer_get_time();
    if (g_stage != 2) {
        g_stage = 2;
        wifi_set_power(board_get_instance(), 2);
        ESP_LOGW(TAG, "http request -> PERFORMANCE");
    }
}

extern "C" bool miaowu_is_http_recently_active(unsigned long window_ms)
    asm("_ZN6Miaowu20IsHttpRecentlyActiveEm");
extern "C" bool miaowu_is_http_recently_active(unsigned long window_ms)
{
    if (g_last_http_us == 0) {
        return false;
    }
    uint64_t now = (uint64_t)esp_timer_get_time();
    return (now - g_last_http_us) <= (uint64_t)window_ms * 1000ULL;
}

extern "C" void miaowu_http_power_tick()
    asm("_ZN6Miaowu13HttpPowerTickEv");
extern "C" void miaowu_http_power_tick()
{
    apply_power();
}

static esp_err_t http_open_hook(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    (void)sockfd;
    miaowu_note_http_activity();
    return ESP_OK;
}

// ---- 电量顶栏周期刷新 -------------------------------------------------
// 原 miaowu.cc 的 UpdateStatusLine() 只在建屏/Refresh 时调用，页面停在今日页
// 不会重新读 CW2017。这里不改原对象，只在 LVGL 顶层找今日页右上角的
// 电量标签和电池图标，每 10 秒更新一次。
static lv_timer_t* g_bat_timer = nullptr;

static bool battery_symbol(const char* text)
{
    return text != nullptr &&
           (!strcmp(text, LV_SYMBOL_BATTERY_FULL) ||
            !strcmp(text, LV_SYMBOL_BATTERY_3) ||
            !strcmp(text, LV_SYMBOL_BATTERY_2) ||
            !strcmp(text, LV_SYMBOL_BATTERY_1) ||
            !strcmp(text, LV_SYMBOL_BATTERY_EMPTY) ||
            !strcmp(text, LV_SYMBOL_CHARGE));
}

static void scan_battery_labels(lv_obj_t* obj, lv_obj_t*& pct, lv_obj_t*& icon)
{
    if (obj == nullptr) {
        return;
    }
    uint32_t count = lv_obj_get_child_count(obj);
    for (uint32_t i = 0; i < count; i++) {
        lv_obj_t* child = lv_obj_get_child(obj, i);
        if (child == nullptr) {
            continue;
        }
        if (lv_obj_check_type(child, &lv_label_class)) {
            lv_area_t area;
            lv_obj_get_coords(child, &area);
            // 只认顶栏右侧：电量标签 x>150、y<45。任务标题/日期不会误伤。
            if (area.x1 >= 150 && area.y1 >= 0 && area.y1 < 45) {
                const char* text = lv_label_get_text(child);
                if (text != nullptr && strchr(text, '%') != nullptr) {
                    pct = child;
                } else if (battery_symbol(text)) {
                    icon = child;
                }
            }
        }
        scan_battery_labels(child, pct, icon);
    }
}

static void battery_ui_tick(lv_timer_t*)
{
    int level = 0;
    bool charging = false;
    bool discharging = false;
    if (!Board::GetInstance().GetBatteryLevel(level, charging, discharging)) {
        return;
    }
    if (level < 0) {
        level = 0;
    } else if (level > 100) {
        level = 100;
    }

    lv_obj_t* screen = lv_screen_active();
    lv_obj_t* pct = nullptr;
    lv_obj_t* icon = nullptr;
    scan_battery_labels(screen, pct, icon);
    if (pct == nullptr && icon == nullptr) {
        return;
    }

    if (pct != nullptr) {
        char buf[8];
        snprintf(buf, sizeof(buf), "%d%%", level);
        lv_label_set_text(pct, buf);
    }
    if (icon != nullptr) {
        const char* sym = LV_SYMBOL_BATTERY_EMPTY;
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
        lv_label_set_text(icon, sym);
    }
}

static void start_battery_ui_timer()
{
    if (g_bat_timer != nullptr) {
        return;
    }
    // 必须从 LVGL 任务里调用。ReminderTick 的 lv_timer 回调已经持锁，
    // 这里不再抢显示锁，避免 FreeRTOS 任务与 LVGL 任务互相等锁。
    g_bat_timer = lv_timer_create(battery_ui_tick, 10000, nullptr);
    if (g_bat_timer != nullptr) {
        lv_timer_set_repeat_count(g_bat_timer, -1);
        ESP_LOGI(TAG, "battery UI refresh timer started");
    }
}

// ReminderTick 每秒调用 MiaowuScreenShotTick()，它本身就在 LVGL 定时器
// 回调里。用链接期 --wrap 在这里搭一个安全的“LVGL 任务入口”，
// 首次进入时创建电量定时器；原抓帧函数照常执行。
extern "C" void __real__Z20MiaowuScreenShotTickv();
extern "C" void __wrap__Z20MiaowuScreenShotTickv()
{
    __real__Z20MiaowuScreenShotTickv();
    start_battery_ui_timer();
}

extern "C" esp_err_t __real_httpd_start(httpd_handle_t* handle, const httpd_config_t* config);
extern "C" esp_err_t __wrap_httpd_start(httpd_handle_t* handle, const httpd_config_t* config);

extern "C" esp_err_t __wrap_httpd_start(httpd_handle_t* handle, const httpd_config_t* config)
{
    httpd_config_t cfg = *config;
    cfg.open_fn = http_open_hook;

    if (!g_task_started) {
        g_task_started = true;
        g_last_http_us = (uint64_t)esp_timer_get_time();
        xTaskCreate(power_task, "http_pwr", 3072, nullptr, 1, nullptr);
    }
    return __real_httpd_start(handle, &cfg);
}
