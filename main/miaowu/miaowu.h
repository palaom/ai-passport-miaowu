#ifndef MIAOWU_H
#define MIAOWU_H

#include <stdint.h>

// 今日喵务版本号唯一来源；设备状态、关于页统一使用，避免多处硬编码。
#define MIAOWU_VERSION "1.6.3"

// 今日喵务模块：与 xiaozhi 共存，独立提供 HTTP 接口、日程存储和一块自己的屏。
// 网络沿用 WifiBoard 的 STA 连接，不另起 WiFi。
// UI 直接操作 LVGL，所有调用必须在 Display 锁内进行（内部已加锁）。
class Miaowu {
public:
    // 起 HTTP 服务并注册路由。幂等，重复调用无副作用。
    static void Start();

    // 切到喵务屏（长按 OK 触发）
    static void Show();

    // 切回小智主屏
    static void Hide();

    // 当前是否停在喵务屏上
    static bool IsActive();

    // WiFi 总开关：关闭后停射频、重启直接离线进系统；默认开。
    static bool IsWifiEnabled();
    static void SetWifiEnabled(bool enabled);

    // 离线模式：只控制“开机是否自动联网”，不改变 WiFi 总开关；
    // 开启后立即停网并落 NVS，重启直接离线；关闭后 WiFi 开着就恢复联网。
    static bool IsOfflineMode();
    static void SetOfflineMode(bool enabled);

    // 网络连上后确认本次输入的 BSSID 密码是否可用；成功才写入该 AP 的密码记录。
    static void OnWifiConnected();

    // 网络就绪后补起 SNTP / 关省电，供“关闭后重新开启”这条路径复用。
    // 重复调用无副作用。
    static void StartNetworkServices();

    // 本地 HTTP 服务是否在运行。只用于 Debug/状态判断，不再作为
    // “WiFi 必须全程高性能”的依据；省电策略看 IsHttpRecentlyActive()。
    static bool IsHttpActive();

    // 每个 HTTP 请求进来时打点。WiFi 省电策略只按“最近有没有请求”
    // 升档，不把常驻的 HTTP server 当成持续活动。
    static void NoteHttpActivity();

    // 最近 window_ms 内是否有 HTTP 请求。window_ms 为 0 时只看是否
    // 有过请求；跨过窗口后由 HttpPowerTick() 逐级降档。
    static bool IsHttpRecentlyActive(uint32_t window_ms);

    // 由 NetTask 每秒调用一次：请求后 60 秒内 PERFORMANCE，
    // 60 秒到 5 分钟 BALANCED，5 分钟以上 LOW_POWER。
    // AI / OTA 等非 Idle 状态不降档，避免影响语音和升级。
    static void HttpPowerTick();

    // 停 WiFi 前先把设备内嵌 HTTP 服务收掉，避免 netif 销毁后
    // g_server 还挂着一个失效 socket，重新开 WiFi 时误以为服务还在。
    static void StopHttp();

    // 停网/写 NVS 之后强制当前屏全量重绘一次。ESP32-C3 的中文字体
    // 字形在 flash 里，停网时 flash 缓存短暂关闭会让部分字形画不出来，
    // 只靠局部 invalidate 不会补画，必须整屏 refr 一次。
    static void Repaint();

    // 语音界面上盖一只会眨眼的猫头，替掉小智原来的表情。重复调用无副作用。
    static void ChatFaceOn();

    // 息屏时任意键只负责亮屏：按下时调用，若真从息屏唤醒则返回 true。
    // 唤醒后同一次按压的 click / 长按要被吞掉，靠 KeySwallowed() 判断。
    static bool WakeIfDimmed();
    static bool KeySwallowed();

    // 电源/数据线接入：亮屏并在当前屏上给一条短提示
    static void NotifyPowerPlugged();

    // 按键：仅在 IsActive() 为真时由板级调用
    static void OnKeyUp();
    static void OnKeyDown();
    static void OnKeyOk();

    // 长按 OK：任务列表页返回 false 让板级去起语音，其余页面自己当返回用并返回 true
    static bool OnKeyLongOk();
};

// AI 接管前彻底释放喵务页（只保留小智主屏/猫头），用于给 TLS/Opus
// 腾出连续块；会话结束回 Idle 时由 Miaowu::Show() 按需重建。
void MiaowuReleaseUiForAi();

// 打开 AI 会话前的内存预检：低于安全水位先释放喵务页面；
// 释放后仍不足则返回 false，由 Application 回到 Idle，不进入 Connecting。
bool MiaowuAiHeapReady();

// 当前是否停在删除列表模式。AI 启动前用它给出明确提示，
// 避免把「删除模式残留」误报成「内存不足」。
bool MiaowuIsDeleteMode();

// AI 口头说“已记录”但没有真正调用 self.schedule.add 时的设备端兜底：
// 用刚才的 STT 文本解析日期/时间/标题，直接把待确认页建出来。
// assistant_text 是这一轮助手回复，user_text 是最近一次用户识别文本。


#endif  // MIAOWU_H
