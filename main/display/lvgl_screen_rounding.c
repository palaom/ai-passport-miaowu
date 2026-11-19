#include "lvgl_screen_rounding.h"

#include <stddef.h>

bool bsp_display_rounded_row_span(int32_t y, int32_t width, int32_t height,
                                  int32_t radius, int32_t* visible_x1,
                                  int32_t* visible_x2) {
    if (y < 0 || y >= height || width < 1 || visible_x1 == NULL ||
        visible_x2 == NULL) {
        return false;
    }

    int32_t max_radius = (width < height ? width : height) / 2;
    if (radius > max_radius) {
        radius = max_radius;
    }
    if (radius <= 0) {
        *visible_x1 = 0;
        *visible_x2 = width - 1;
        return true;
    }

    int32_t edge_y;
    if (y < radius) {
        edge_y = radius - y;
    } else if (y >= height - radius) {
        edge_y = y - (height - 1 - radius);
    } else {
        *visible_x1 = 0;
        *visible_x2 = width - 1;
        return true;
    }

    const int32_t radius_sq = radius * radius;
    const int32_t edge_y_sq = edge_y * edge_y;
    int32_t inset = 0;
    for (int32_t dx = 0; dx <= radius; ++dx) {
        int32_t next = dx + 1;
        if (next * next + edge_y_sq > radius_sq) {
            inset = radius - dx;
            break;
        }
    }

    *visible_x1 = inset;
    if (*visible_x1 < 0) {
        *visible_x1 = 0;
    }
    *visible_x2 = width - 1 - inset;
    if (*visible_x2 >= width) {
        *visible_x2 = width - 1;
    }
    return *visible_x1 <= *visible_x2;
}
