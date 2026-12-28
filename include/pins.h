#pragma once

// Assumed wiring for a classic ESP32 dev board. Change to match yours.

// BNO085 over SPI. PS0 and PS1 must both be high at reset.
constexpr int PIN_BNO_SCK  = 18;
constexpr int PIN_BNO_MISO = 19;  // BNO085 SDA / SO
constexpr int PIN_BNO_MOSI = 23;  // BNO085 DI / SI
constexpr int PIN_BNO_CS   = 5;
constexpr int PIN_BNO_INT  = 32;
constexpr int PIN_BNO_RST  = 33;

// NEO-M9N over UART2. TX and RX cross over.
constexpr int PIN_GPS_RX = 16;  // to GPS TX
constexpr int PIN_GPS_TX = 17;  // to GPS RX
