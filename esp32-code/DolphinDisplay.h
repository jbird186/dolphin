// DolphinDisplay.h
//
// SSD1306 OLED status screen: MONITORING / Dolphin Attack Warning / DETECTOR ERROR.
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "DolphinBitmap.h"

// DOIT ESP32 DEVKIT V1: OLED SDA=21, SCL=22, VCC=3V3, GND=GND.
static constexpr int OLED_SDA_PIN = 21;
static constexpr int OLED_SCL_PIN = 22;
static constexpr uint8_t OLED_ADDRESS = 0x3C;
static constexpr int OLED_WIDTH_PX = 128;
static constexpr int OLED_HEIGHT_PX = 64;
static constexpr int OLED_NO_RESET_PIN = -1;          // reset line not wired
static constexpr uint16_t OLED_I2C_TIMEOUT_MS = 50;
static constexpr bool OLED_BEGIN_RESET = true;        // display.begin(): hard-reset first, but only if a reset pin is configured
static constexpr bool OLED_BEGIN_INIT_WIRE = false;   // display.begin(): do not call Wire.begin() again
static constexpr uint32_t DOLPHIN_HOLD_MS = 1500;

// Screen states. dolphinDrawnState is NONE until the first screen has been drawn.
static constexpr int DOLPHIN_STATE_NONE       = -1;
static constexpr int DOLPHIN_STATE_MONITORING = 0;
static constexpr int DOLPHIN_STATE_WARNING    = 1;
static constexpr int DOLPHIN_STATE_ERROR      = 2;

static Adafruit_SSD1306 display(OLED_WIDTH_PX, OLED_HEIGHT_PX, &Wire, OLED_NO_RESET_PIN);
static bool oledReady = false;
static bool dolphinWarning = false;
static uint32_t dolphinLastMatch = 0;
static int dolphinDrawnState = DOLPHIN_STATE_NONE;

static void dolphin_draw_monitoring() {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(34, 1);
    display.print("MONITORING");
    display.drawCircle(107, 15, 7, SSD1306_WHITE);
    display.drawLine(0, 42, 22, 22, SSD1306_WHITE);
    display.drawLine(22, 22, 43, 42, SSD1306_WHITE);
    display.drawLine(29, 42, 56, 16, SSD1306_WHITE);
    display.drawLine(56, 16, 86, 42, SSD1306_WHITE);
    display.drawLine(69, 42, 93, 27, SSD1306_WHITE);
    display.drawLine(93, 27, 121, 42, SSD1306_WHITE);
    display.drawLine(0, 49, 127, 49, SSD1306_WHITE);
    display.drawLine(13, 49, 13, 39, SSD1306_WHITE);
    display.drawCircle(13, 36, 4, SSD1306_WHITE);
    display.drawRect(97, 38, 15, 11, SSD1306_WHITE);
    display.drawTriangle(95, 38, 104, 31, 114, 38, SSD1306_WHITE);
    display.setCursor(40, 55);
    display.print("NO MATCH");
    display.display();
}

static void dolphin_draw_warning() {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);

    // Warning triangle (shortened to leave room for two lines)
    display.drawTriangle(64, 1, 18, 42, 110, 42, SSD1306_WHITE);

    // Original 30 x 33 bitmap; drawBitmap does not scale its input.
    display.drawBitmap(49, 8, dolphinBitmap, DOLPHIN_BITMAP_WIDTH, DOLPHIN_BITMAP_HEIGHT, SSD1306_WHITE);

    // Small black eye on the dolphin
    display.drawPixel(56, 19, SSD1306_BLACK);

    display.setCursor(22, 44);
    display.print("Dolphin Attack");
    display.setCursor(40, 54);
    display.print("Warning!");

    display.display();
}

static void dolphin_draw_error() {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(16, 18);
    display.print("DETECTOR ERROR");
    display.setCursor(13, 36);
    display.print("Check ADC / RAM");
    display.display();
}

static void dolphin_display_begin() {
    dolphinWarning = false;
    dolphinLastMatch = 0;
    dolphinDrawnState = DOLPHIN_STATE_NONE;
    oledReady = false;
    if (!Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN)) return;
    Wire.setTimeOut(OLED_I2C_TIMEOUT_MS);
    // SSD1306 begin() alone does not reliably detect a missing I2C device.
    Wire.beginTransmission(OLED_ADDRESS);
    if (Wire.endTransmission() != 0) return;
    // Wire was explicitly initialized above; do not reinitialize its pins.
    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, OLED_BEGIN_RESET, OLED_BEGIN_INIT_WIRE)) return;
    oledReady = true;
    dolphin_draw_monitoring();
    dolphinDrawnState = DOLPHIN_STATE_MONITORING;
}

// Match immediately; hold only the OLED warning across short missed captures.
// Unsigned subtraction remains correct across millis() rollover.
// Called between captures: OLED transfers never interrupt ADC acquisition.
static void dolphin_display_update(bool detected, bool analysisHealthy) {
    const uint32_t now = millis();
    int state;
    if (!analysisHealthy) {
        dolphinWarning = false;
        state = DOLPHIN_STATE_ERROR;
    } else {
        if (detected) {
            dolphinWarning = true;
            dolphinLastMatch = now;
        } else if (dolphinWarning && uint32_t(now - dolphinLastMatch) >= DOLPHIN_HOLD_MS) {
            dolphinWarning = false;
        }
        state = dolphinWarning ? DOLPHIN_STATE_WARNING : DOLPHIN_STATE_MONITORING;
    }
    if (!oledReady || state == dolphinDrawnState) return;
    if (state == DOLPHIN_STATE_WARNING) dolphin_draw_warning();
    else if (state == DOLPHIN_STATE_ERROR) dolphin_draw_error();
    else dolphin_draw_monitoring();
    dolphinDrawnState = state;
}
