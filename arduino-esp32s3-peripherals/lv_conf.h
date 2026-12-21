#ifndef LV_CONF_H
#define LV_CONF_H

// Project-local LVGL configuration for the ESP32-S3 dual-SPI-LCD sketch.
// RGB565 keeps LVGL draw buffers compatible with LovyanGFX pushImage().
#define LV_COLOR_DEPTH 16
#define LV_FONT_MONTSERRAT_12 1
#define LV_FONT_MONTSERRAT_14 1
#define LV_FONT_MONTSERRAT_18 1
#define LV_FONT_MONTSERRAT_20 1

#endif  // LV_CONF_H
