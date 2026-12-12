// =============================================================================
// board_hal.cpp - board-specific hardware bring-up (see board_hal.h).
// =============================================================================
#include "board_hal.h"
#include "pin_config.h"
#include <Arduino.h>

#if defined(BOARD_TCAN485)
#include <FastLED.h>
static CRGB s_led[WS2812_COUNT];
#endif

void boardInit()
{
#if defined(BOARD_TCAN485)
    // 1. Boost converter enable MUST be first - powers the SN65HVD231.
    //    Without this, the CAN transceiver has no 3.3V supply.
    pinMode(PIN_BOOST_EN, OUTPUT);
    digitalWrite(PIN_BOOST_EN, HIGH);

    // 1.5 Enable CAN_SE to pull CAN transceiver pin 8 low.
    pinMode(PIN_CAN_SE, OUTPUT);
    digitalWrite(PIN_CAN_SE, LOW);

    // 2. RS-485 chip enable (MAX13487 auto-direction, drive HIGH to enable)
    pinMode(PIN_RS485_EN, OUTPUT);
    digitalWrite(PIN_RS485_EN, HIGH);

    // 3. Output GPIOs for contactors (default LOW = contactors open)
    pinMode(PIN_OUT_MAIN_POS,  OUTPUT); digitalWrite(PIN_OUT_MAIN_POS,  LOW);
    pinMode(PIN_OUT_MAIN_NEG,  OUTPUT); digitalWrite(PIN_OUT_MAIN_NEG,  LOW);
    pinMode(PIN_OUT_PRECHARGE, OUTPUT); digitalWrite(PIN_OUT_PRECHARGE, LOW);

    // 4. Input GPIOs
    pinMode(PIN_IN_INTERLOCK1, INPUT_PULLUP);
    pinMode(PIN_IN_INTERLOCK2, INPUT_PULLUP);
    pinMode(PIN_BOOT_BTN,      INPUT_PULLUP);

    // 5. ADC resolution
    analogReadResolution(12);   // 12-bit (0-4095, 0-3.3V)

    // 6. Status LED (WS2812B on GPIO4 per schematic; FastLED drives it via RMT)
    FastLED.addLeds<WS2812B, PIN_WS2812, GRB>(s_led, WS2812_COUNT);
    FastLED.setBrightness(40);
    s_led[0] = CRGB::Blue; FastLED.show();
#endif // BOARD_TCAN485
}

void boardSetStatus(BoardStatus status)
{
#if defined(BOARD_TCAN485)
    CRGB colour;
    switch (status) {
        case BoardStatus::Fault:          colour = CRGB::Red;    break;
        case BoardStatus::NoModules:      colour = CRGB::Blue;   break;
        case BoardStatus::BalanceInhibit: colour = CRGB::Orange; break;
        case BoardStatus::Ok:             colour = CRGB::Green;  break;
        default:                          colour = CRGB::Blue;   break;
    }
    s_led[0] = colour;
    FastLED.show();
#else
    (void)status;
#endif
}
