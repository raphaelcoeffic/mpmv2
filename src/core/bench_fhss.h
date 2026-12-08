#pragma once

#include <stdbool.h>
#include <stdint.h>

// Frequency hopper with preamble-less 64-chip DSSS frames (Cypress
// WirelessUSB LS SDR, 1 Mchip/s: Sanwa / Airtronics FHSS-1): one frame per
// hop, the hops from a table, each a channel (2401 + ch MHz, the bench's
// dsm channels) and a 64-chip code. Chips as the radio receives them, MSB
// first: a bit is 1 when its 64 chips are the code (8 errors at most), 0
// when they are the inverse (the convention of the sniffer page's raw
// captures and doc/sanwa/tools).

#define FHSS_HOPS 64
#define FHSS_CH_NONE 0xFF  // hop not known: skipped
#define FHSS_CANDS 48      // candidate codes for the hops whose code is not known

typedef struct {
  uint8_t ch;
  uint64_t code;  // chip 0 (first on air) in bit 63; 0: not known (searched)
} dsss_hop_t;

extern dsss_hop_t dsss_hop_table[FHSS_HOPS];
extern uint8_t dsss_hop_count;  // hops in a cycle
// Codes tried on the hops whose code is not known (table order)
extern uint64_t dsss_hop_cand[FHSS_CANDS];
extern uint8_t dsss_hop_cand_count;

// A code as the CYRF6936 takes it (MULTI's DSM_pncodes rows: 8 bytes, chips
// LSB first) in the table's order
uint64_t dsss_hop_code(const uint8_t* bytes);
void dsss_hop_code_bytes(uint64_t code, uint8_t* bytes);  // and back

typedef void (*dsss_hop_print_t)(const char* fmt, ...);

// Follower. Waits on hop cfg->start's channel for its frame, then hops with
// the transmitter: RX on each hop's channel FHSS_RX_LEAD_US (bench_fhss.c)
// before its expected frame, sync on the second half of the hop's code
// (either polarity), one capture, despread. Each frame printed as
//   @fh <t_end> <hop> <ch> n=<bits> bad=<symbols> e=<chip errors> rssi=<dBm>
//       [d=<us>] <hex>
// t_end: micros() at the end of the burst (last good symbol); n bits from
// the capture's first symbol (the synced one excluded) to that end, packed
// MSB first in hex (bad symbols as 0); e: the worst symbol's chip errors;
// d: t_end against the prediction (locked). Locked: phase and period follow
// each frame's t_end; a whole cycle without a frame: waiting again.
// Code search (locked): a hop with a channel but no code gets one candidate
// per cycle (dsss_hop_cand), on its channel, then on the channels next to
// it; a frame of 64 bits or more is a hit, checked over the next 4 cycles
// with the same code 1 and 2 MHz either side (a strong frame is heard on
// its image too); the loudest channel and the code are then the hop's:
//   @fhcode <hop> <ch> cand=<i> tries=<n> rssi=<dBm> <code: 8 bytes as DSM_pncodes>
// Only hops with a code are waited on.
// Raw mode (raw, instead of the code search): a hop with a channel but no
// code gets a raw capture each cycle once a full frame (150 bits or more)
// came on a hop with a code (the reference): 8-bit sync (pairs in turn, as
// the sniffer page's rxraw), carrier sense, RADIO_MAX_PKT_LEN bytes. The
// code is then the chips' 64-chip period, placed by the reference frame's
// bits (differential bits need no code: the header must match), each chip
// a vote over the frame's symbols; taken when it despreads the capture
// (64 bits or more). The first captures of each hop and the one that gave
// a code are printed:
//   @fhraw <hop> <ch> try=<n> rssi=<dBm> sync=<w>/<alt> ph=<chip phase>
//          symbols=<n> at=<reference bit 0's symbol> agree=<n> dis=<n>
//          init_us=<radio_init> ok|no <capture hex>
// and a code as @fhcode with cand=-1. The table keeps the codes (fhtx after
// fhrx sends on those hops too).
typedef struct {
  uint32_t secs;        // 0: until stopped
  uint32_t period_ns;   // hop period, first guess
  uint16_t frame_bits;  // frame length: its start = t_end - frame_bits * 64 us
  uint8_t start;        // hop to wait on
  bool raw;             // raw captures on the hops without a code (no search)
  bool (*stop)();       // true: end the run now (the host asked), or NULL
} dsss_hop_rx_cfg_t;
void dsss_hop_rx_run(const dsss_hop_rx_cfg_t* cfg, dsss_hop_print_t print);

// Transmitter (Sanwa / Airtronics FHSS-1 frames, doc/sanwa/README.md): one
// frame per hop over the table, period_ns apart; hops without a code are
// skipped. Frame, 160 bits: the 32-bit header (bit 31 first; per TX, it
// sets the hop order), then 8 words, each value11 << 5 | CRC-5 (x^5+x^2+1,
// init 0) big-endian, bytes LSB first; words E A T R 5 6 7 8 (values
// ~735..1700, centre ~1215). On air: the radio's 8-chip preamble, then the
// header's first bit's 64 chips (its first half as the sync word) and the
// rest, no gap. sweep: words 0..3 in turn, each for FHSS_TX_SWEEP_MS, go
// from their value to FHSS_TX_MAX, FHSS_TX_MIN and back at a constant speed
// (others at their values), each start as
//   @fhsweep <word>
typedef struct {
  uint32_t secs;
  uint32_t period_ns;
  uint16_t tx_power;
  uint32_t header;
  bool sweep;
  uint16_t values[8];
  bool (*stop)();
} dsss_hop_tx_cfg_t;
#define FHSS_TX_MIN 735
#define FHSS_TX_MAX 1700
#define FHSS_TX_SWEEP_MS 6000
void dsss_hop_tx_run(const dsss_hop_tx_cfg_t* cfg, dsss_hop_print_t print);
