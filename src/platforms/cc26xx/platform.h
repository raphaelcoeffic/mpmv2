#pragma once

// What the shared code sizes by the chip's RAM (radio.h, log.h; frame.h
// from RADIO_MAX_PKT_LEN): the CC2652's 80 KB, the CC2650's 20 KB
// (MCU_CC26X0)
#if defined(MCU_CC26X0)
// The basic RF core commands only: no CYRF6936 emulation
#define RADIO_MAX_PKT_LEN 255
#define LOG_SIZE 1024  // power of 2
#else
// The advanced RF core commands above 255 bytes (CYRF6936 SDR: 1 KB for 16;
// rxraw: 11.2 ms, a whole Airtronics FHSS-1 hop of 10.4 ms)
#define RADIO_MAX_PKT_LEN 1400
#define LOG_SIZE 4096  // power of 2
#endif

// The chip in an application's image header (app_image.h)
#if defined(MCU_CC26X0)
#define PLATFORM_CHIP_ID 0x2650
#else
#define PLATFORM_CHIP_ID 0x2652
#endif

// 2 Mbps on the Bluetooth LE 2M PHY (radio_phy_t ble_2m): the proprietary
// PHY receives nothing at 2 Mbps (sends with 2 to 3% losses on some
// channels). The CC2650 has neither
#if defined(MCU_CC26X0)
#define RADIO_2M_BLE 0
#else
#define RADIO_2M_BLE 1
#endif

// IEEE 802.15.4 (radio_phy_t ieee): the RF core's O-QPSK modem and packet
// commands. Not on the CC2650 (its IEEE firmware is another RF core image)
#if defined(MCU_CC26X0)
#define RADIO_IEEE 0
#else
#define RADIO_IEEE 1
#endif
