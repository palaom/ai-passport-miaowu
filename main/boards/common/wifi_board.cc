#include "wifi_board.h"

#include "display.h"
#include "application.h"
#include "miaowu/miaowu.h"
#include "system_info.h"
#include "settings.h"
#include "assets/lang_config.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_network.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <utility>

#include <material_symbols.h>
#include <wifi_manager.h>
#include <wifi_station.h>
#include <ssid_manager.h>
#ifdef CONFIG_USE_ESP_BLUFI_WIFI_PROVISIONING
#include "blufi.h"
#endif

static const char *TAG = "WifiBoard";

// Connection timeout in seconds
static constexpr int CONNECT_TIMEOUT_SEC = 15;

WifiBoard::WifiBoard() {
    // Create connection timeout timer
    esp_timer_create_args_t timer_args = {
        .callback = OnWifiConnectTimeout,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "wifi_connect_timer",
        .skip_unhandled_events = true
    };
    esp_timer_create(&timer_args, &connect_timer_);

    // V1.6 断网三挡计时器：只负责切换挡位，不直接发起连接。
    esp_timer_create_args_t stage_args = {
        .callback = OnOfflineStageTimer,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "wifi_offline_stage",
        .skip_unhandled_events = true
    };
    esp_timer_create(&stage_args, &stage_timer_);
}

WifiBoard::~WifiBoard() {
    if (connect_timer_) {
        esp_timer_stop(connect_timer_);
        esp_timer_delete(connect_timer_);
    }
    if (stage_timer_) {
        esp_timer_stop(stage_timer_);
        esp_timer_delete(stage_timer_);
    }
}

std::string WifiBoard::GetBoardType() {
    return "wifi";
}

void WifiBoard::StartNetwork() {
    auto& wifi_manager = WifiManager::GetInstance();

    // Initialize WiFi manager
    WifiManagerConfig config;
    config.ssid_prefix = "Miaowu";
    config.language = Lang::CODE;
    config.show_ota_config = true;
    config.show_sleep_config = true;

    // Set a DHCP hostname so the router shows a friendly name instead of "espressif".
    // Uses the same "<prefix>-<last 2 MAC bytes>" scheme as the config AP SSID.
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        char hostname[32];
        snprintf(hostname, sizeof(hostname), "%s-%02X%02X", config.ssid_prefix.c_str(), mac[4], mac[5]);
        config.station_hostname = hostname;
    }
    wifi_manager.Initialize(config);

    // Set unified event callback - forward to NetworkEvent with SSID data
    wifi_manager.SetEventCallback([this](WifiEvent event, const std::string& data) {
        switch (event) {
            case WifiEvent::Scanning:
                OnNetworkEvent(NetworkEvent::Scanning);
                break;
            case WifiEvent::Connecting:
                OnNetworkEvent(NetworkEvent::Connecting, data);
                break;
            case WifiEvent::Connected:
                OnNetworkEvent(NetworkEvent::Connected, data);
                break;
            case WifiEvent::Disconnected:
                OnNetworkEvent(NetworkEvent::Disconnected);
                break;
            case WifiEvent::ConfigModeEnter:
                OnNetworkEvent(NetworkEvent::WifiConfigModeEnter);
                break;
            case WifiEvent::ConfigModeExit:
                OnNetworkEvent(NetworkEvent::WifiConfigModeExit);
                break;
        }
    });

    // Try to connect or enter config mode
    offline_stage_ = OfflineStage::kOnline;
    if (stage_timer_) {
        esp_timer_stop(stage_timer_);
    }
    // 断网后的重连交给三挡状态机；组件只负责按当前扫描间隔执行。
    wifi_manager.SetStationAutoReconnect(false);
    wifi_manager.SetStationScanInterval(10, 10);
    TryWifiConnect();
}

void WifiBoard::TryWifiConnect() {
    auto& ssid_manager = SsidManager::GetInstance();
    bool have_ssid = !ssid_manager.GetSsidList().empty();

    if (have_ssid) {
        // Start connection attempt with timeout
        ESP_LOGI(TAG, "Starting WiFi connection attempt");
        // 设置页可能在上一次连接还没结束时重新开网，先停旧定时器再起新的
        esp_timer_stop(connect_timer_);
        esp_timer_start_once(connect_timer_, CONNECT_TIMEOUT_SEC * 1000000ULL);
        WifiManager::GetInstance().StartStation();
    } else {
        // No SSID configured, enter config mode
        // Wait for the board version to be shown
        vTaskDelay(pdMS_TO_TICKS(1500));
        StartWifiConfigMode();
    }
}

void WifiBoard::OnNetworkEvent(NetworkEvent event, const std::string& data) {
    switch (event) {
        case NetworkEvent::Connected:
            // Stop timeout timer
            esp_timer_stop(connect_timer_);
            if (stage_timer_) {
                esp_timer_stop(stage_timer_);
            }
            offline_stage_ = OfflineStage::kOnline;
            WifiManager::GetInstance().SetStationScanInterval(10, 10);
#ifdef CONFIG_USE_ESP_BLUFI_WIFI_PROVISIONING
            // make sure blufi resources has been released
            Blufi::GetInstance().deinit();
#endif
            in_config_mode_ = false;
            ESP_LOGI(TAG, "Connected to WiFi: %s", data.c_str());
            break;
        case NetworkEvent::Scanning:
            ESP_LOGI(TAG, "WiFi scanning");
            break;
        case NetworkEvent::Connecting:
            ESP_LOGI(TAG, "WiFi connecting to %s", data.c_str());
            break;
        case NetworkEvent::Disconnected:
            ESP_LOGW(TAG, "WiFi disconnected");
            StartOfflineStage();
            break;
        case NetworkEvent::WifiConfigModeEnter:
            ESP_LOGI(TAG, "WiFi config mode entered");
            in_config_mode_ = true;
            if (stage_timer_) {
                esp_timer_stop(stage_timer_);
            }
            offline_stage_ = OfflineStage::kOnline;
            break;
        case NetworkEvent::WifiConfigModeExit:
            ESP_LOGI(TAG, "WiFi config mode exited");
            in_config_mode_ = false;
            // 设置页关闭 WiFi 时会主动停配网 AP；这时不能又被 TryWifiConnect 拉起来
            // 离线模式下停配网 AP 也会触发 ConfigModeExit；这里必须一起挡住，
            // 否则 StopNetworkFromSettings 刚停完，TryWifiConnect 又把 STA 拉起来。
            if (Miaowu::IsWifiEnabled() && !Miaowu::IsOfflineMode()) {
                TryWifiConnect();
            } else {
                ESP_LOGW(TAG, "WiFi disabled/offline, skip reconnect");
            }
            break;
        default:
            break;
    }

    // Notify external callback if set
    if (network_event_callback_) {
        network_event_callback_(event, data);
    }
}

void WifiBoard::SetNetworkEventCallback(NetworkEventCallback callback) {
    network_event_callback_ = std::move(callback);
}

void WifiBoard::StartOfflineStage() {
    if (in_config_mode_ || !Miaowu::IsWifiEnabled() || Miaowu::IsOfflineMode()) {
        return;
    }
    if (SsidManager::GetInstance().GetSsidList().empty()) {
        return;
    }
    // 已经在一个挡位里就不再重置计时，避免重复 Disconnected 事件把 30 秒窗口拉长。
    if (offline_stage_ != OfflineStage::kOnline) {
        return;
    }

    offline_stage_ = OfflineStage::kFast;
    WifiManager::GetInstance().SetStationScanInterval(10, 10);
    if (stage_timer_) {
        esp_timer_stop(stage_timer_);
        esp_timer_start_once(stage_timer_, 30ULL * 1000000ULL);
    }
    ESP_LOGW(TAG, "offline stage: fast, retry every 10s for 30s");
}

void WifiBoard::EnterNextOfflineStage() {
    if (WifiManager::GetInstance().IsConnected()) {
        offline_stage_ = OfflineStage::kOnline;
        if (stage_timer_) {
            esp_timer_stop(stage_timer_);
        }
        return;
    }
    if (!Miaowu::IsWifiEnabled() || Miaowu::IsOfflineMode() || in_config_mode_) {
        offline_stage_ = OfflineStage::kOnline;
        if (stage_timer_) {
            esp_timer_stop(stage_timer_);
        }
        return;
    }

    if (offline_stage_ == OfflineStage::kFast) {
        offline_stage_ = OfflineStage::kNormal;
        WifiManager::GetInstance().SetStationScanInterval(60, 60);
        if (stage_timer_) {
            esp_timer_stop(stage_timer_);
            esp_timer_start_once(stage_timer_, 150ULL * 1000000ULL);
        }
        // 进入 60 秒挡时立即探测一次，之后由组件按 60 秒节奏扫描。
        WifiManager::GetInstance().RequestScan();
        ESP_LOGW(TAG, "offline stage: normal, retry every 60s for 3min");
    } else if (offline_stage_ == OfflineStage::kNormal) {
        offline_stage_ = OfflineStage::kLow;
        WifiManager::GetInstance().SetStationScanInterval(600, 600);
        if (stage_timer_) {
            esp_timer_stop(stage_timer_);
        }
        // 进入低频挡也立即探测一次；之后每 10 分钟一次，不写 NVS。
        WifiManager::GetInstance().RequestScan();
        ESP_LOGW(TAG, "offline stage: low, retry every 600s");
    }
}

void WifiBoard::OnOfflineStageTimer(void* arg) {
    auto* board = static_cast<WifiBoard*>(arg);
    board->EnterNextOfflineStage();
}

void WifiBoard::OnWifiConnectTimeout(void* arg) {
    auto* board = static_cast<WifiBoard*>(arg);
    (void)board;

    // 有保存过 SSID 时，超时说明路由器暂时不可用，不是“没配过网”。
    // 这时绝不能停 STA：WifiStation 自己会降频扫描并在 AP 回来后重连。
    // 也不进配网 AP，只把屏幕切到本地议程，离线期间继续用本地时钟和提醒。
    auto& ssid_manager = SsidManager::GetInstance();
    if (!ssid_manager.GetSsidList().empty()) {
        ESP_LOGW(TAG, "WiFi offline: keep STA scan/retry, stay on local agenda");
        board->StartOfflineStage();
        Application::GetInstance().Schedule([]() {
            auto& app = Application::GetInstance();
            // 正常开机保持 Starting，等网络恢复后仍能正常走激活；只提前把今日页画出来，
            // 避免 60 秒连接窗口里白屏。
            // 设置页动态开启时状态是 Activating，连不上就不能一直把小智屏挂着，
            // 先回 Idle 让今日页和设置页可用；用户可再切一次开关或重启重试。
            if (app.GetDeviceState() == kDeviceStateStarting) {
                Miaowu::Show();
            } else if (app.GetDeviceState() == kDeviceStateActivating) {
                app.SetDeviceState(kDeviceStateIdle);
                Miaowu::Show();
            }
            auto display = Board::GetInstance().GetDisplay();
            if (display != nullptr) {
                display->ShowNotification("离线模式 · 本地提醒继续", 5000);
            }
        });
        return;
    }

    ESP_LOGW(TAG, "WiFi connection timeout, no saved SSID, entering config mode");
    WifiManager::GetInstance().StopStation();
    board->StartWifiConfigMode();
}

void WifiBoard::StartWifiConfigMode() {
    in_config_mode_ = true;
    // Transition to wifi configuring state
    Application::GetInstance().SetDeviceState(kDeviceStateWifiConfiguring);
#ifdef CONFIG_USE_HOTSPOT_WIFI_PROVISIONING
    auto& wifi_manager = WifiManager::GetInstance();

    wifi_manager.StartConfigAp();

    // Show config prompt after a short delay
    Application::GetInstance().Schedule([&wifi_manager]() {
        // 屏幕中间要放猫头，提示文字按三行短句排，别跟猫头抢地盘
        // 原来那句「手机连接热点 xxxxx，浏览器访问 http://…」一行两百多像素，必被裁
        std::string hint = "热点 ";
        hint += wifi_manager.GetApSsid();
        hint += "\n浏览器访问\n";
        hint += wifi_manager.GetApWebUrl();

        Application::GetInstance().Alert(Lang::Strings::WIFI_CONFIG_MODE, hint.c_str(), "gear", Lang::Sounds::OGG_WIFICONFIG);
    });
#elif CONFIG_USE_ESP_BLUFI_WIFI_PROVISIONING
    auto &blufi = Blufi::GetInstance();
    // initialize esp-blufi protocol
    blufi.init();
#endif
}

void WifiBoard::EnterWifiConfigMode() {
    ESP_LOGI(TAG, "EnterWifiConfigMode called");
    GetDisplay()->ShowNotification(Lang::Strings::ENTERING_WIFI_CONFIG_MODE);

    auto& app = Application::GetInstance();
    auto state = app.GetDeviceState();

    if (state == kDeviceStateSpeaking || state == kDeviceStateNotifying ||
        state == kDeviceStateListening || state == kDeviceStateIdle) {
        // Reset protocol (close audio channel, reset protocol)
        Application::GetInstance().ResetProtocol();

        xTaskCreate([](void* arg) {
            auto* board = static_cast<WifiBoard*>(arg);

            // Wait for 1 second to allow speaking to finish gracefully
            vTaskDelay(pdMS_TO_TICKS(1000));

            // Stop any ongoing connection attempt
            esp_timer_stop(board->connect_timer_);
            WifiManager::GetInstance().StopStation();

            // Enter config mode
            board->StartWifiConfigMode();

            vTaskDelete(NULL);
        }, "wifi_cfg_delay", 4096, this, 2, NULL);
        return;
    }

    if (state != kDeviceStateStarting) {
        ESP_LOGE(TAG, "EnterWifiConfigMode called but device state is not starting or speaking, device state: %d", state);
        return;
    }

    // Stop any ongoing connection attempt
    esp_timer_stop(connect_timer_);
    WifiManager::GetInstance().StopStation();

    StartWifiConfigMode();
}

bool WifiBoard::IsInWifiConfigMode() const {
    return WifiManager::GetInstance().IsConfigMode();
}

NetworkInterface* WifiBoard::GetNetwork() {
    static EspNetwork network;
    return &network;
}

const char* WifiBoard::GetNetworkStateIcon() {
    auto& wifi = WifiManager::GetInstance();

    if (wifi.IsConfigMode()) {
        return MATERIAL_SYMBOLS_WIFI;
    }
    if (!wifi.IsConnected()) {
        return MATERIAL_SYMBOLS_WIFI_OFF;
    }

    int rssi = wifi.GetRssi();
    if (rssi >= -65) {
        return MATERIAL_SYMBOLS_WIFI;
    } else if (rssi >= -75) {
        return MATERIAL_SYMBOLS_WIFI_2_BAR;
    }
    return MATERIAL_SYMBOLS_WIFI_1_BAR;
}

std::string WifiBoard::GetBoardJson() {
    auto& wifi = WifiManager::GetInstance();
    std::string json = R"({"type":")" + std::string(BOARD_TYPE) + R"(",)";
    json += R"("name":")" + std::string(BOARD_NAME) + R"(",)";
    json += R"("manufacturer":")" + std::string(BOARD_MANUFACTURER) + R"(",)";

    if (!wifi.IsConfigMode()) {
        json += R"("ssid":")" + wifi.GetSsid() + R"(",)";
        json += R"("rssi":)" + std::to_string(wifi.GetRssi()) + R"(,)";
        json += R"("channel":)" + std::to_string(wifi.GetChannel()) + R"(,)";
        json += R"("ip":")" + wifi.GetIpAddress() + R"(",)";
    }

    json += R"("mac":")" + SystemInfo::GetMacAddress() + R"("})";
    return json;
}

void WifiBoard::SetPowerSaveLevel(PowerSaveLevel level) {
    WifiPowerSaveLevel wifi_level;
    switch (level) {
        case PowerSaveLevel::LOW_POWER:
            wifi_level = WifiPowerSaveLevel::LOW_POWER;
            break;
        case PowerSaveLevel::BALANCED:
            wifi_level = WifiPowerSaveLevel::BALANCED;
            break;
        case PowerSaveLevel::PERFORMANCE:
        default:
            wifi_level = WifiPowerSaveLevel::PERFORMANCE;
            break;
    }
    // AI/OTA 自己显式请求 PERFORMANCE 时保持最高档，不能被 HTTP
    // 空闲计时降档；其余情况按最近 HTTP 活动分三档。
    if (level == PowerSaveLevel::PERFORMANCE) {
        wifi_level = WifiPowerSaveLevel::PERFORMANCE;
    } else if (Miaowu::IsHttpRecentlyActive(60000)) {
        wifi_level = WifiPowerSaveLevel::PERFORMANCE;
    } else if (Miaowu::IsHttpRecentlyActive(300000)) {
        wifi_level = WifiPowerSaveLevel::BALANCED;
    }
    WifiManager::GetInstance().SetPowerSaveLevel(wifi_level);
}

std::string WifiBoard::GetDeviceStatusJson() {
    auto& board = Board::GetInstance();
    auto root = cJSON_CreateObject();

    // Audio speaker
    auto audio_speaker = cJSON_CreateObject();
    if (auto codec = board.GetAudioCodec()) {
        cJSON_AddNumberToObject(audio_speaker, "volume", codec->output_volume());
    }
    cJSON_AddItemToObject(root, "audio_speaker", audio_speaker);

    // Screen
    auto screen = cJSON_CreateObject();
    if (auto backlight = board.GetBacklight()) {
        cJSON_AddNumberToObject(screen, "brightness", backlight->brightness());
    }
    if (auto display = board.GetDisplay(); display && display->height() > 64) {
        if (auto theme = display->GetTheme()) {
            cJSON_AddStringToObject(screen, "theme", theme->name().c_str());
        }
    }
    cJSON_AddItemToObject(root, "screen", screen);

    // Battery
    int level = 0;
    bool charging = false, discharging = false;
    if (board.GetBatteryLevel(level, charging, discharging)) {
        auto battery = cJSON_CreateObject();
        cJSON_AddNumberToObject(battery, "level", level);
        cJSON_AddBoolToObject(battery, "charging", charging);
        cJSON_AddItemToObject(root, "battery", battery);
    }

    // Network
    auto& wifi = WifiManager::GetInstance();
    auto network = cJSON_CreateObject();
    cJSON_AddStringToObject(network, "type", "wifi");
    cJSON_AddStringToObject(network, "ssid", wifi.GetSsid().c_str());
    int rssi = wifi.GetRssi();
    const char* signal = rssi >= -60 ? "strong" : (rssi >= -70 ? "medium" : "weak");
    cJSON_AddStringToObject(network, "signal", signal);
    cJSON_AddItemToObject(root, "network", network);

    // Chip temperature
    float temp = 0.0f;
    if (board.GetTemperature(temp)) {
        auto chip = cJSON_CreateObject();
        cJSON_AddNumberToObject(chip, "temperature", temp);
        cJSON_AddItemToObject(root, "chip", chip);
    }

    auto str = cJSON_PrintUnformatted(root);
    std::string result(str);
    cJSON_free(str);
    cJSON_Delete(root);
    return result;
}
