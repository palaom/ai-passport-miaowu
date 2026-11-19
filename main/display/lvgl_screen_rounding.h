#ifndef LVGL_SCREEN_ROUNDING_H_
#define LVGL_SCREEN_ROUNDING_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// AI Passport 240x320 屏幕的全局圆角半径（像素）。
#define BSP_LVGL_SCREEN_RADIUS 30

// 计算某一屏幕行在圆角遮罩下可见的横向范围。
// 返回 false 表示该行完全不可见或参数非法；返回 true 时写入
// visible_x1/visible_x2（闭区间）。
bool bsp_display_rounded_row_span(int32_t y, int32_t width, int32_t height,
                                  int32_t radius, int32_t* visible_x1,
                                  int32_t* visible_x2);

#ifdef __cplusplus
}
#endif

#endif  // LVGL_SCREEN_ROUNDING_H_
