#pragma once

// What the shared code sizes by the chip's RAM (radio.h, log.h; frame.h
// from RADIO_MAX_PKT_LEN): the CC2755P10's 144 KB, the CC2652's sizes
// (rf.c streams the long packets through the FIFO)
#define RADIO_MAX_PKT_LEN 1300  // Sanwa: 1276
#define LOG_SIZE 4096  // power of 2

// The chip in an application's image header (app_image.h)
#define PLATFORM_CHIP_ID 0x2755

// 2 Mbps on the proprietary PHY, both ways (radio_phy_t ble_2m not needed)
#define RADIO_2M_BLE 0

// IEEE 802.15.4 (radio_phy_t ieee): TI's PHY and IEEE packet engine (rf.c)
#define RADIO_IEEE 1
