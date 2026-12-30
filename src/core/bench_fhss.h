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
// Gap survey (dsss_hop_gap, set before the run; Sanwa bind: the transmitter
// leaves its hops for ~0.57 s while it sends something else): locked, after
// FHSS_GAP_MISSES hops with a code missed in a row (and a frame since the
// last survey), for gap.ms:
//   @fhgap <hop> <t: micros() at the survey start> mode=<1|2> misses=<n>
// mode 1: RSSI sweeps of channels first..last (each: tune, RX, the RSSI's
// maximum over FHSS_GAP_DWELL_US once valid); every channel reading at or
// above gap.dbm kept (FHSS_GAP_HITS at most) and printed after the survey:
//   @fhgs <us since the survey start> <ch> <dBm> [hop]
// (hop: within 2 channels of the hop the transmitter's clock is at, while
// its frame would be on air: the transmitter back on its hops)
// mode 2: raw captures on chs[] in turn (8-bit sync pairs as raw mode,
// carrier sense at gap.dbm, RADIO_MAX_PKT_LEN bytes; a capture that doesn't
// come within FHSS_GAP_RAW_WAIT_US of the carrier sense: the next channel),
// at most gap.max_raw printed:
//   @fhgraw <us since the survey start> <ch> rssi=<dBm> sync=<w>/<alt> <hex>
// then, both modes:
//   @fhgapend sweeps=<n> sweep_us=<per sweep> hits=<n> lost=<hits not kept>
//             raws=<n>
//   @fhgapon <hop> from=<hop of the survey>
// following on at that hop, the first the transmitter's clock leaves time for.
#define FHSS_GAP_MISSES 2
#define FHSS_GAP_CHS 8
typedef struct {
  uint8_t mode;       // 0: off, 1: RSSI sweep, 2: raw captures
  uint16_t ms;        // survey length
  int8_t dbm;         // kept / carrier sense level
  uint8_t first, last;  // mode 1
  uint8_t chs[FHSS_GAP_CHS], n_chs;  // mode 2
  uint8_t max_raw;    // mode 2: captures printed per survey
} dsss_hop_gap_t;
extern dsss_hop_gap_t dsss_hop_gap;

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
// Bind bursts (dsss_hop_bind, set before the run), as a transmitter whose bind
// button is pressed every every_ms for on_ms, during the run's first secs: the
// bind packet in place of the hop frames, the hop clock going on (bench channel
// FHSS_BIND_CH = 2402 MHz, FHSS_BIND_CODE = the channel-20 hop code): 40
// alternating chips, then the packet's 11 bytes LSB first (88 symbols), its first
// symbol FHSS_BIND_DELAY_US after a hop frame's. The sweep starts after secs.
// Each burst's start as
//   @fhbind <ms>
#define FHSS_BIND_BYTES 11
typedef struct {
  uint16_t secs;  // 0: no bind
  uint16_t on_ms, every_ms;
  uint8_t packet[FHSS_BIND_BYTES];  // 07 06 01 12 <ID: 4> 89 <ID and 89 XORed> 12
} dsss_hop_bind_t;
extern dsss_hop_bind_t dsss_hop_bind;

// Probe (dsss_hop_probe, set before the run): is a hop's code right? One hop
// of the cycle sends the candidates dsss_hop_cand[0..n - 1] in turn, reps
// cycles each, in place of its own code, with words 0..3 FHSS_PROBE_STEP off
// their values, and the next `silent` hops aren't sent: a receiver that takes
// the frame holds those positions until the hop after them (servos kick once a
// cycle), one that doesn't sees nothing but missed frames. pad: chips of the
// candidate sent before the first and after the last bit too (as the bits next
// to it would go on), for a receiver whose code is the candidate read up to pad
// chips earlier or later. First, for lead_ms (after the bind), all hops as
// usual, words 0..3 going slowly to that offset and back (the link is there).
// Each probe as
//   @fhprobe <candidate> <ms>
// The run ends a cycle after the last one.
typedef struct {
  uint8_t n;  // 0: no probe
  uint8_t hop, reps, silent, pad;  // pad: 0, 8, 16, 24
  uint16_t lead_ms;
} dsss_hop_probe_t;
extern dsss_hop_probe_t dsss_hop_probe;
#define FHSS_PROBE_STEP 450
#define FHSS_PROBE_PAD 24

#define FHSS_TX_MIN 735
#define FHSS_TX_MAX 1700
#define FHSS_TX_SWEEP_MS 6000
void dsss_hop_tx_run(const dsss_hop_tx_cfg_t* cfg, dsss_hop_print_t print);
