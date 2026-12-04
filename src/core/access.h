#pragma once

// FrSky ACCESS 2.4 GHz, from the ISRM-N 2.1.9 / RX6R 2.1.0 firmwares (static
// analysis, doc/access.md; not in the repository). CC2500 PHY: 125 kbps
// 2-FSK, 70 kHz deviation, sync D391 sent twice TX -> RX, 89CB twice RX ->
// TX, variable length, CC2500 CRC. Channel n at 2403.97 MHz + n x 300 kHz.
//
// Frames below are the CC2500 payload after the length byte (frame byte n =
// FIFO byte n + 1). Control frame (TX -> RX, 33 bytes): bytes 0..2 the TX ID
// (16-bit id LE, then a third byte), 3..4 the hop state (index | skip << 6),
// 5 RX number and channel count, then flags, channels and the S.Port
// downlink; bytes 3 .. 3 + n - 1 XOR a key from the id; a D16 CRC, big
// endian, over bytes 2 .. end - 3 at the last two bytes. Telemetry (RX ->
// TX, 18 bytes, sent 3.97 ms after the control frame's sync word): the same
// ID, byte 3 XOR the other key (RSSI | 0x80 or an ADC value, alternating),
// CRC at 16..17 over byte 3 before the XOR.
// Register (ch 0) and bind (ch 239) frames: 03 01 in place of the id.

#include <stdbool.h>
#include <stdint.h>

#define ACCESS_CH_BASE_HZ 2403970000u
#define ACCESS_CH_SPACING_HZ 300000u
#define ACCESS_HOPS 47
#define ACCESS_REGISTER_CH 0
#define ACCESS_BIND_CH 239
#define ACCESS_SYNC_TX 0xD391
#define ACCESS_SYNC_RX 0x89CB

#define ACCESS_CONTROL_LEN 33
#define ACCESS_RACE_LEN 23
#define ACCESS_TELEMETRY_LEN 18
// Longest frame seen in the firmwares: 03 01 FF/FE (up to 42 bytes)
#define ACCESS_FRAME_MAX 42

// Byte 5 bits 6..7
#define ACCESS_MODE_8CH 0x00
#define ACCESS_MODE_16CH 0x40
#define ACCESS_MODE_24CH 0x80
#define ACCESS_MODE_RACE 0xC0

static inline uint16_t access_id(const uint8_t* f) { return f[0] | f[1] << 8; }
// Register / bind frames start 03 01
static inline bool access_is_setup(const uint8_t* f) { return f[0] == 0x03 && f[1] == 0x01; }

// The 47-entry hop table of a TX id (channels 0..236)
void access_hop_table(uint16_t id, uint8_t table[ACCESS_HOPS]);
// The same, or with the ACCST D16 LBT skips (lbt)
void access_hop_table_ex(uint16_t id, bool lbt, uint8_t table[ACCESS_HOPS]);
// ACCST D16 v2 control frame (after the length byte), FCC and LBT
#define ACCESS_D16_LEN 29
#define ACCESS_D16_PERIOD_US 9000

// XOR keys: control frames, telemetry frames
uint8_t access_key_tx(uint16_t id);
uint8_t access_key_rx(uint16_t id);
// Bytes from 3 the control key covers: key & 7, at least 3
uint8_t access_key_len(uint8_t key);

// FrSky D16 CRC (MULTI-Module FrSkyX_crc(), init 0)
uint16_t access_crc(const uint8_t* p, uint8_t n);
// The frame's CRC (last two bytes, big endian, over bytes 2 .. len - 3):
// control and setup frames, as sent
bool access_crc_ok(const uint8_t* f, uint8_t len);
// Telemetry: the same over byte 3 before its XOR (key from
// access_key_rx(); measured, RX6R 2.1.8)
bool access_tlm_crc_ok(const uint8_t* f, uint8_t len, uint8_t key);

// Control frame: hop index (0..46) and skip (1..46) from bytes 3..4, after
// the XOR (key from access_key_tx())
void access_hop_state(const uint8_t* f, uint8_t key, uint8_t* index, uint8_t* skip);
// The hop index after index, as the RX6R (skip 0 counts as 1)
static inline uint8_t access_next(uint8_t index, uint8_t skip)
{
  return (index + (skip ? skip : 1)) % ACCESS_HOPS;
}
// Hops from index a to index b with this skip, ACCESS_HOPS if never
uint8_t access_hops_between(uint8_t a, uint8_t b, uint8_t skip);

// Control frame byte 5 bits 6..7 (after the XOR), ACCESS_MODE_*
uint8_t access_mode(const uint8_t* f, uint8_t key);
