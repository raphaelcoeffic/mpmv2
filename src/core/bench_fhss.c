// Preamble-less 64-chip DSSS hopper: follower and transmitter emulator
// (bench_fhss.h, doc/sanwa)
#include "bench_fhss.h"
#include "platform.h"
#include "radio.h"
#include "timer.h"

#include <string.h>

#define FHSS_CH_BASE_KHZ 2401000
// RX on this long before a frame's expected start (synthesizer, timing error)
#define FHSS_RX_LEAD_US 1000
// After the expected end: the capture's last bytes, then this margin (a
// capture that synced late or a shorter frame ends later; the next hop's RX
// starts some 12 ms after the expected end)
#define FHSS_RX_LATE_US 6000
// A frame further off the prediction is not used for the timing
#define FHSS_TRACK_US 3000
// Waiting on one hop's channel: a cycle and this, then the next hop's
#define FHSS_WAIT_EXTRA_US 300000
#define FHSS_TX_FRAME_BITS 164
#define FHSS_TX_PREP_US 1500
// Bind packet (Aero Sport 5 #2, doc/sanwa/README.md "The bind packet"): the
// alternating chips are the preamble byte and the sync word
#define FHSS_BIND_CH 1
#define FHSS_BIND_CODE 0xC1EF15B45E2226CBULL
#define FHSS_BIND_DELAY_US 1350
#define FHSS_BIND_SYNC 0x55555555
// A searched code is taken on a frame of this many bits at least
#define FHSS_SEARCH_BITS 64
// Raw captures (cfg->raw) on the hops without a code: carrier sense level,
// RX on this long before the frame, captures printed per hop at most
#define FHSS_RAW_DBM -65
#define FHSS_RAW_LEAD_US 500
#define FHSS_RAW_PRINT 3
// The code from a raw capture: symbols from its start for the chip phase,
// differential bits that must agree with the reference frame's
#define FHSS_RAW_PHASE_SYMBOLS 48
#define FHSS_RAW_MIN_AGREE 40

// Gap survey: RSSI dwell per channel once valid, hits kept, a raw capture's
// wait for its sync after the carrier sense
#define FHSS_GAP_DWELL_US 100
#define FHSS_GAP_HITS 600
#define FHSS_GAP_RAW_WAIT_US 15000

dsss_hop_t dsss_hop_table[FHSS_HOPS];
uint8_t dsss_hop_count;
dsss_hop_gap_t dsss_hop_gap;
dsss_hop_bind_t dsss_hop_bind;
dsss_hop_probe_t dsss_hop_probe;
uint64_t dsss_hop_cand[FHSS_CANDS];
uint8_t dsss_hop_cand_count;
// Code search: tries so far on each hop whose code is not known, and its
// first hit being checked: the same code 1 and 2 MHz either side (a strong
// frame is also heard on its image, 2 MHz away), the loudest one taken
static uint16_t _tries[FHSS_HOPS];
typedef struct {
  int8_t cand;  // -1: still searching
  uint8_t ch0, best, step;
  int8_t rssi;
} dsss_hit_t;
static dsss_hit_t _hit[FHSS_HOPS];
static const int8_t _check_off[] = {-2, -1, 1, 2};

static radio_packet_t _pkt;

// Raw captures: tries per hop, the reference frame (the last full one on a
// hop with a code: header bits 1..31, then the words) and the 8-bit sync
// pairs taken in turn (each must occur in the chips)
static uint16_t _raw_tries[FHSS_HOPS];
static uint8_t _ref[20];
static uint16_t _ref_n;
static const uint8_t _raw_syncs[][2] = {{0x84, 0xfd}, {0x83, 0xfa}, {0x56, 0xe8}, {0x7a, 0xd5}, {0xbd, 0xf8}};
#define FHSS_RAW_SYNCS (sizeof(_raw_syncs) / sizeof(_raw_syncs[0]))

uint64_t dsss_hop_code(const uint8_t* bytes)
{
  uint64_t v = 0;
  for (int k = 0; k < 64; k++)
    if (bytes[k / 8] >> (k % 8) & 1) v |= 1ULL << (63 - k);
  return v;
}

void dsss_hop_code_bytes(uint64_t code, uint8_t* bytes)
{
  memset(bytes, 0, 8);
  for (int k = 0; k < 64; k++)
    if (code >> (63 - k) & 1) bytes[k / 8] |= 1 << (k % 8);
}

static uint32_t _khz(uint8_t ch) { return FHSS_CH_BASE_KHZ + 1000u * ch; }

static radio_phy_t _phy_sync(uint16_t tx_power, uint8_t sync_bits)
{
  return (radio_phy_t){
      .symbol_rate = 1000000,
      .deviation = 250000,
      .rx_bw = 97,
      .preamble_bytes = 1,
      .sync_bits = sync_bits,
      .if_freq = (int16_t)0x8000,
      .tx_power = tx_power,
  };
}

static radio_phy_t _phy(uint16_t tx_power) { return _phy_sync(tx_power, 32); }

// 64 chips from chip position pos (MSB of b[0] = 0); needs 9 bytes from pos / 8
static uint64_t _get64(const uint8_t* b, uint32_t pos)
{
  const uint8_t* p = b + (pos >> 3);
  uint32_t s = pos & 7;
  uint64_t v = 0;
  for (int k = 0; k < 8; k++) v = v << 8 | p[k];
  if (s) v = v << s | p[8] >> (8 - s);
  return v;
}

// Chip errors against the code: <= 8 a 1, >= 56 a 0, else not a symbol
static int8_t _symbol(uint64_t chips, uint64_t code, uint8_t* err)
{
  uint8_t e = __builtin_popcountll(chips ^ code);
  if (e <= 8) {
    *err = e;
    return 1;
  }
  if (e >= 56) {
    *err = 64 - e;
    return 0;
  }
  return -1;
}

typedef struct {
  uint8_t ph;       // chip phase of the symbols
  int16_t first;    // first good symbol, -1: none
  int16_t last;     // last good symbol of the burst
  uint8_t bad;      // not symbols between them
  uint8_t err;      // worst symbol's chip errors
  uint8_t bits[32]; // first..last, MSB first
} dsss_frame_t;

#define FHSS_PHASE_SYMBOLS 24
#define FHSS_END_GAP 3  // not symbols in a row: the burst is over

static void _despread(const uint8_t* data, uint16_t len, uint64_t code, dsss_frame_t* f)
{
  memset(f, 0, sizeof(*f));
  f->first = -1;
  if (len < 9) return;
  uint32_t chips = 8u * len - 8;  // _get64() reads a byte ahead
  // Chip phase: the most symbols among the first ones (0 after a sync on
  // the code; any phase for captures that started otherwise)
  int best = -1;
  for (uint8_t ph = 0; ph < 64; ph++) {
    int n = 0;
    uint8_t e;
    for (uint32_t j = 0; j < FHSS_PHASE_SYMBOLS && ph + 64 * j + 64 <= chips; j++)
      n += _symbol(_get64(data, ph + 64 * j), code, &e) >= 0;
    if (n > best) {
      best = n;
      f->ph = ph;
    }
    if (n == FHSS_PHASE_SYMBOLS) break;
  }
  uint32_t n = (chips - f->ph) / 64;
  int gap = 0, bad = 0;
  for (uint32_t j = 0; j < n; j++) {
    uint8_t e;
    int8_t s = _symbol(_get64(data, f->ph + 64 * j), code, &e);
    if (s < 0) {
      if (f->first >= 0 && ++gap >= FHSS_END_GAP) break;
      if (f->first >= 0) bad++;
      continue;
    }
    if (f->first < 0) f->first = j;
    uint32_t i = j - f->first;
    if (i >= 8 * sizeof(f->bits)) break;
    f->last = j;
    f->bad += bad;
    bad = gap = 0;
    if (e > f->err) f->err = e;
    if (s) f->bits[i / 8] |= 0x80 >> (i % 8);
  }
}

static uint16_t _frame_bits(const dsss_frame_t* f) { return f->first < 0 ? 0 : f->last - f->first + 1; }

static void _print_frame(dsss_hop_print_t print, uint32_t t_end, uint8_t hop, uint8_t ch,
                         const dsss_frame_t* f, bool locked, int32_t d)
{
  static const char digits[] = "0123456789abcdef";
  char hex[2 * sizeof(f->bits) + 1];
  uint16_t n = _frame_bits(f), nb = (n + 7) / 8;
  for (uint16_t i = 0; i < nb; i++) {
    hex[2 * i] = digits[f->bits[i] >> 4];
    hex[2 * i + 1] = digits[f->bits[i] & 0xF];
  }
  hex[2 * nb] = 0;
  print("@fh %lu %u %u n=%u bad=%u e=%u rssi=%d", t_end, hop, ch, n, f->bad, f->err, _pkt.rssi);
  if (locked) print(" d=%ld", d);
  print(" %s\r\n", hex);
}

static bool _stopped(const dsss_hop_rx_cfg_t* cfg) { return cfg->stop && cfg->stop(); }

static void _advance(uint32_t* t, uint32_t* frac, uint32_t period_ns)
{
  uint32_t f = *frac + period_ns;
  *t += f / 1000;
  *frac = f % 1000;
}

// RX of one capture of len bytes on channel ch, synced on the second half
// of the code (a 1 or a 0 symbol: the capture starts on a symbol)
static bool _rx_on(uint8_t ch, uint64_t code, uint16_t len)
{
  radio_rx_stop();
  radio_set_sync_word(0, (uint32_t)code);
  radio_set_rx_sync_alt(~(uint32_t)code);
  return radio_set_frequency(_khz(ch)) == RADIO_OK && radio_rx_start(len) == RADIO_OK;
}

// Code search on hop k (code not known): its try t is candidate t % n on
// the hop's channel, then the next try round on ch + 1, then on ch - 1 (the
// map's channel from a band sweep can be a neighbour's)
static uint64_t _search(uint8_t k, uint8_t* ch, int16_t* cand)
{
  uint16_t t = _tries[k]++;
  uint8_t n = dsss_hop_cand_count;
  int c = dsss_hop_table[k].ch + ((t / n) % 3 == 1 ? 1 : (t / n) % 3 == 2 ? -1 : 0);
  if (c < 0 || c > 82) c = dsss_hop_table[k].ch;
  *ch = c;
  *cand = t % n;
  return dsss_hop_cand[t % n];
}

// End of the burst: the sync's time is the first captured chip's (plus
// the demodulator's delay, the same for every frame)
static uint32_t _t_end(const dsss_frame_t* f) { return _pkt.timestamp_us + f->ph + 64u * (f->last + 1); }

static bool _bit(const uint8_t* b, uint16_t i) { return b[i / 8] >> (7 - i % 8) & 1; }

// Differential symbol: 0 / 1 when two neighbour symbols are the same / the
// inverse (8 chip errors at most), -1 when not clean
static int8_t _dsym(uint64_t a, uint64_t b)
{
  uint8_t e = __builtin_popcountll(a ^ b);
  return e <= 8 ? 0 : e >= 56 ? 1 : -1;
}

typedef struct {
  uint8_t ph;          // chip phase of the symbols
  uint16_t symbols;    // clean run from the capture's start
  int16_t at;          // capture symbol of the reference's bit 0
  uint16_t agree, dis; // differential bits against the reference
  uint64_t code;
} dsss_raw_t;

// The code of a raw capture (a frame's chips from about its start, the
// code not known): the chip phase where neighbour symbols are the same or
// inverse, the symbols placed on the reference frame by their differential
// bits (bit i ^ bit i+1: no code needed), then each chip a vote over the
// placed symbols (inverted where the reference's bit is 0). True if placed
// without doubt and the code despreads the capture
static bool _raw_code(const uint8_t* data, uint16_t len, dsss_raw_t* r)
{
  memset(r, 0, sizeof(*r));
  if (len < 9 || _ref_n < 64) return false;
  uint32_t chips = 8u * len - 8;
  // Phases a few chips off still look clean: the fewest chip errors wins,
  // a pair not clean (noise before the burst) the same cost for all
  // Coarse over the first symbols, then within 3 chips over the capture
  for (int pass = 0; pass < 2; pass++) {
    uint32_t best = UINT32_MAX, symbols = pass ? chips / 64 : FHSS_RAW_PHASE_SYMBOLS;
    int from = pass ? r->ph - 3 : 0, to = pass ? r->ph + 3 : 63;
    for (int p = from; p <= to; p++) {
      uint8_t ph = (p + 64) % 64;
      uint32_t cost = 0;
      for (uint32_t j = 0; j < symbols && ph + 64 * j + 128 <= chips; j++) {
        uint8_t e = __builtin_popcountll(_get64(data, ph + 64 * j) ^ _get64(data, ph + 64 * j + 64));
        e = e < 32 ? e : 64 - e;
        cost += e <= 8 ? e : 16;
      }
      if (cost < best) {
        best = cost;
        r->ph = ph;
      }
    }
  }
  // Differential bits of the burst (noise before it: not clean), up to the
  // first FHSS_END_GAP not clean after it
  static int8_t d[RADIO_MAX_PKT_LEN / 8];
  uint16_t n = 0, gap = 0, last = 0, run = 0;
  bool burst = false;
  for (uint32_t j = 0; r->ph + 64 * j + 128 <= chips && n < sizeof(d); j++) {
    d[n] = _dsym(_get64(data, r->ph + 64 * j), _get64(data, r->ph + 64 * j + 64));
    if (d[n] < 0) {
      run = 0;
      if (burst && ++gap >= FHSS_END_GAP) break;
    } else {
      gap = 0;
      last = n;
      burst = burst || ++run >= 4;  // a noise symbol pair can look clean
    }
    n++;
  }
  n = last + 1;
  r->symbols = n;
  // Placement: capture symbol j = reference bit j - at; the header part of
  // the reference (its first 30 differential bits) exact, the words (a value
  // that moved changes its CRC too) 12 differences at most
  int best_score = -1000, second = -1000;
  for (int at = -(int)_ref_n + 2; at < (int)n - 2; at++) {
    int agree = 0, dis = 0, hdis = 0;
    for (int i = 0; i + 1 < _ref_n; i++) {
      int j = at + i;
      if (j < 0 || j >= n || d[j] < 0) continue;
      if (d[j] == (_bit(_ref, i) ^ _bit(_ref, i + 1))) agree++;
      else {
        dis++;
        if (i < 30) hdis++;
      }
    }
    int score = hdis ? -1000 : agree - 8 * dis;
    if (score > best_score) {
      second = best_score;
      best_score = score;
      r->at = at;
      r->agree = agree;
      r->dis = dis;
    } else if (score > second)
      second = score;
  }
  if (r->agree < FHSS_RAW_MIN_AGREE || r->dis > 12 || best_score - second < 16) return false;
  // Votes: symbol j holds reference bit j - at
  uint8_t votes[64] = {0}, total = 0;
  for (int j = 0; j < n && total < 255; j++) {
    int i = j - r->at;
    if (i < 0 || i >= _ref_n) continue;
    uint64_t s = _get64(data, r->ph + 64 * j);
    if (!_bit(_ref, i)) s = ~s;
    for (int k = 0; k < 64; k++) votes[k] += s >> (63 - k) & 1;
    total++;
  }
  for (int k = 0; k < 64; k++)
    if (2 * votes[k] > total) r->code |= 1ULL << (63 - k);
  // Check: the placed symbols are the code or its inverse as the reference's
  // bits say (a value that moved: a few wrong, with its CRC)
  uint16_t good = 0;
  for (int j = 0; j < n; j++) {
    int i = j - r->at;
    if (i < 0 || i >= _ref_n) continue;
    uint8_t e;
    good += _symbol(_get64(data, r->ph + 64 * j), r->code, &e) == _bit(_ref, i);
  }
  return total >= FHSS_SEARCH_BITS && good + 12 >= total;
}

static void _print_raw(dsss_hop_print_t print, uint8_t hop, uint8_t ch, const uint8_t* sync,
                       const dsss_raw_t* r, bool ok, uint32_t init_us)
{
  static const char digits[] = "0123456789abcdef";
  print("@fhraw %u %u try=%u rssi=%d sync=%02x/%02x ph=%u symbols=%u at=%d agree=%u dis=%u init_us=%lu %s ",
        hop, ch, _raw_tries[hop], _pkt.rssi, sync[0], sync[1], r->ph, r->symbols, r->at, r->agree,
        r->dis, init_us, ok ? "ok" : "no");
  char hex[2 * 96 + 1];
  for (uint16_t i = 0; i < _pkt.len; i += 96) {
    uint16_t m = _pkt.len - i < 96 ? _pkt.len - i : 96;
    for (uint16_t k = 0; k < m; k++) {
      hex[2 * k] = digits[_pkt.data[i + k] >> 4];
      hex[2 * k + 1] = digits[_pkt.data[i + k] & 0xF];
    }
    hex[2 * m] = 0;
    print("%s", hex);
  }
  print("\r\n");
}

// Raw capture of hop k (no code) at t_start: an 8-bit sync PHY, carrier
// sense, one capture; the code from it into the table. False: stopped
static bool _raw_hop(const dsss_hop_rx_cfg_t* cfg, dsss_hop_print_t print, uint8_t k,
                     uint32_t t_start, uint32_t t_stop, uint32_t* found);

static bool _raw_hop(const dsss_hop_rx_cfg_t* cfg, dsss_hop_print_t print, uint8_t k,
                     uint32_t t_start, uint32_t t_stop, uint32_t* found)
{
  dsss_hop_t* hop = &dsss_hop_table[k];
  const uint8_t* sync = _raw_syncs[_raw_tries[k] % FHSS_RAW_SYNCS];
  _raw_tries[k]++;
  uint32_t t0 = micros();
  radio_phy_t phy = _phy_sync(0, 8);
  bool ok = radio_init(&phy) == RADIO_OK && radio_set_frequency(_khz(hop->ch)) == RADIO_OK;
  uint32_t init_us = micros() - t0;
  radio_set_sync_word(0, sync[0]);
  radio_set_rx_sync_alt(sync[1]);
  bool run = true, got = false;
  while (ok && micros_before(t_start - FHSS_RAW_LEAD_US)) {
    if (_stopped(cfg) || (cfg->secs && micros_after(t_stop))) {
      run = false;
      break;
    }
  }
  if (ok && run && radio_rx_start_cs(RADIO_MAX_PKT_LEN, FHSS_RAW_DBM) == RADIO_OK) {
    uint32_t deadline = t_start + 8u * RADIO_MAX_PKT_LEN + FHSS_RX_LATE_US;
    while (micros_before(deadline)) {
      radio_poll();
      if (radio_receive(&_pkt)) {
        got = true;
        break;
      }
    }
  }
  radio_rx_stop();
  radio_set_rx_sync_alt(0);
  phy = _phy(0);
  radio_init(&phy);
  if (!got) return run;
  dsss_raw_t r;
  bool coded = _raw_code(_pkt.data, _pkt.len, &r);
  if (coded || _raw_tries[k] <= FHSS_RAW_PRINT) _print_raw(print, k, hop->ch, sync, &r, coded, init_us);
  if (coded) {
    uint8_t b[8];
    hop->code = r.code;
    (*found)++;
    dsss_hop_code_bytes(hop->code, b);
    print("@fhcode %u %u cand=-1 tries=%u rssi=%d %02x%02x%02x%02x%02x%02x%02x%02x\r\n", k, hop->ch,
          _raw_tries[k], _pkt.rssi, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
  }
  return run;
}

static void _print_hex(dsss_hop_print_t print, const uint8_t* data, uint16_t len)
{
  static const char digits[] = "0123456789abcdef";
  char hex[2 * 96 + 1];
  for (uint16_t i = 0; i < len; i += 96) {
    uint16_t m = len - i < 96 ? len - i : 96;
    for (uint16_t k = 0; k < m; k++) {
      hex[2 * k] = digits[data[i + k] >> 4];
      hex[2 * k + 1] = digits[data[i + k] & 0xF];
    }
    hex[2 * m] = 0;
    print("%s", hex);
  }
}

// A survey reading at t on ch: within 2 channels of a hop's while its frame
// would be on air (the transmitter back on its hops; hop k ends at t_pred)
static bool _on_hop(uint8_t k, uint32_t t, uint8_t ch, uint32_t t_pred, uint32_t period_ns,
                    const dsss_hop_rx_cfg_t* cfg)
{
  int32_t dt = (int32_t)(t - t_pred);
  if (dt <= 0) return false;
  uint32_t p = period_ns / 1000, n = (dt + p - 1) / p;
  int32_t to_end = (int32_t)(n * p) - dt;  // before hop k + n's frame end
  if (to_end > 64 * cfg->frame_bits + FHSS_RX_LEAD_US) return false;
  int d = (int)dsss_hop_table[(k + n) % dsss_hop_count].ch - ch;
  return d >= -2 && d <= 2;
}

// Gap survey (bench_fhss.h) from now for dsss_hop_gap.ms. False: stopped
static bool _gap_survey(const dsss_hop_rx_cfg_t* cfg, dsss_hop_print_t print, uint8_t k,
                        uint16_t missed, uint32_t t_stop, uint32_t t_pred, uint32_t period_ns)
{
  typedef struct {
    uint32_t t;
    uint8_t ch;
    int8_t dbm;
    bool hop;
  } hit_t;
  static hit_t hits[FHSS_GAP_HITS];
  const dsss_hop_gap_t* g = &dsss_hop_gap;
  uint32_t t0 = micros(), end = t0 + 1000u * g->ms;
  uint32_t sweeps = 0, n = 0, lost = 0, raws = 0, t_sweeps = 0;
  bool run = true;
  print("@fhgap %u %lu mode=%u misses=%u\r\n", k, t0, g->mode, missed);
  radio_rx_stop();
  if (g->mode == 1) {
    while (run && micros_before(end)) {
      uint32_t ts = micros();
      for (uint8_t ch = g->first; ch <= g->last && micros_before(end); ch++) {
        if (_stopped(cfg) || (cfg->secs && micros_after(t_stop))) {
          run = false;
          break;
        }
        uint32_t t = micros() - t0;
        if (radio_set_frequency(_khz(ch)) != RADIO_OK || radio_rx_start(RADIO_MAX_PKT_LEN) != RADIO_OK)
          continue;
        int8_t max = RADIO_RSSI_NONE;
        uint32_t w0 = micros(), valid = 0;
        while (micros() - w0 < 1000) {
          int8_t r = radio_rssi();
          if (r == RADIO_RSSI_NONE) {
            if (valid) break;  // RX ended (a packet)
            continue;
          }
          if (!valid) valid = micros();
          if (r > max) max = r;
          if (micros() - valid >= FHSS_GAP_DWELL_US) break;
        }
        if (max != RADIO_RSSI_NONE && max >= g->dbm) {
          if (n < FHSS_GAP_HITS) hits[n++] = (hit_t){t, ch, max, _on_hop(k, t0 + t, ch, t_pred, period_ns, cfg)};
          else lost++;
        }
      }
      radio_rx_stop();
      if (run && micros_before(end)) {
        sweeps++;
        t_sweeps += micros() - ts;
      }
    }
    for (uint32_t i = 0; i < n; i++)
      print("@fhgs %lu %u %d%s\r\n", hits[i].t, hits[i].ch, hits[i].dbm, hits[i].hop ? " hop" : "");
  } else if (g->mode == 2 && g->n_chs) {
    radio_phy_t phy = _phy_sync(0, 8);
    bool ok = radio_init(&phy) == RADIO_OK;
    for (uint32_t i = 0; ok && run && micros_before(end) && raws < g->max_raw; i++) {
      uint8_t ch = g->chs[i % g->n_chs];
      const uint8_t* sync = _raw_syncs[(i / g->n_chs) % FHSS_RAW_SYNCS];
      radio_set_sync_word(0, sync[0]);
      radio_set_rx_sync_alt(sync[1]);
      if (radio_set_frequency(_khz(ch)) != RADIO_OK || radio_rx_start_cs(RADIO_MAX_PKT_LEN, g->dbm) != RADIO_OK)
        continue;
      // Carrier sense until the end, then the capture's wait for its sync
      uint32_t wait_end = end;
      bool got = false, sensed = false;
      while (micros_before(wait_end)) {
        if (_stopped(cfg) || (cfg->secs && micros_after(t_stop))) {
          run = false;
          break;
        }
        radio_poll();
        if (radio_receive(&_pkt)) {
          got = true;
          break;
        }
        if (!sensed && radio_rssi() != RADIO_RSSI_NONE) {  // the RX command runs: busy seen
          sensed = true;
          wait_end = micros() + FHSS_GAP_RAW_WAIT_US;
        }
      }
      radio_rx_stop();
      if (!got) continue;
      raws++;
      print("@fhgraw %lu %u rssi=%d sync=%02x/%02x ", _pkt.timestamp_us - t0, ch, _pkt.rssi, sync[0], sync[1]);
      _print_hex(print, _pkt.data, _pkt.len);
      print("\r\n");
    }
    radio_set_rx_sync_alt(0);
    phy = _phy(0);
    radio_init(&phy);
  }
  // A survey that ended before its time (stopped) still prints its end
  while (run && micros_before(end))
    if (_stopped(cfg) || (cfg->secs && micros_after(t_stop))) run = false;
  print("@fhgapend sweeps=%lu sweep_us=%lu hits=%lu lost=%lu raws=%lu\r\n", sweeps,
        sweeps ? t_sweeps / sweeps : 0, n, lost, raws);
  return run;
}

void dsss_hop_rx_run(const dsss_hop_rx_cfg_t* cfg, dsss_hop_print_t print)
{
  uint8_t hops = dsss_hop_count;
  radio_phy_t phy = _phy(0);
  if (!hops || cfg->start >= hops || radio_init(&phy) != RADIO_OK) {
    print("@err fhrx: no hop table (fhtab, fhhop) or radio status=0x%04x\r\n", radio_last_status());
    radio_off();
    return;
  }
  uint16_t len = 8u * (cfg->frame_bits + 4);
  if (len > RADIO_MAX_PKT_LEN) len = RADIO_MAX_PKT_LEN;
  uint32_t period_ns = cfg->period_ns;
  uint32_t frames = 0, misses = 0, locks = 0, off = 0, found = 0;
  memset(_tries, 0, sizeof(_tries));
  memset(_raw_tries, 0, sizeof(_raw_tries));
  _ref_n = 0;
  for (int i = 0; i < FHSS_HOPS; i++) _hit[i].cand = -1;
  uint32_t t_stop = micros() + cfg->secs * 1000000;
  uint8_t wait_hop = cfg->start;
  bool run = true;

  while (run) {
    // Waiting on wait_hop's channel (a known one) for its frame
    const dsss_hop_t* w;
    for (uint8_t i = 0; i < hops; i++, wait_hop = (wait_hop + 1) % hops) {
      w = &dsss_hop_table[wait_hop];
      if (w->ch != FHSS_CH_NONE && w->code) break;
    }
    if (w->ch == FHSS_CH_NONE || !w->code) {
      print("@err fhrx: no hop with a channel and a code\r\n");
      break;
    }
    _rx_on(w->ch, w->code, len);
    uint32_t give_up = micros() + (uint32_t)((uint64_t)hops * period_ns / 1000) + FHSS_WAIT_EXTRA_US;
    dsss_frame_t f;
    bool got = false;
    while (!got) {
      if (_stopped(cfg) || (cfg->secs && micros_after(t_stop))) {
        run = false;
        break;
      }
      if (micros_after(give_up)) break;
      radio_poll();  // CC27xx: long packets through the FIFO
      if (!radio_receive(&_pkt)) {
        if (!radio_rx_active()) _rx_on(w->ch, w->code, len);
        continue;
      }
      _despread(_pkt.data, _pkt.len, w->code, &f);
      got = _frame_bits(&f) >= 32;
      if (got) {
        frames++;
        _print_frame(print, _t_end(&f), wait_hop, w->ch, &f, false, 0);
      }
    }
    radio_rx_stop();
    if (!run) break;
    if (!got) {
      wait_hop = (wait_hop + 1) % hops;
      continue;
    }

    // Locked: hop k expected to end at t_pred (+ frac ns)
    locks++;
    print("@fhlock %u period_ns=%lu\r\n", wait_hop, period_ns);
    uint8_t k = wait_hop;
    uint32_t t_pred = _t_end(&f), frac = 0, since = 0;
    uint16_t lost = 0, gap_misses = 0;
    bool gap_armed = false;  // a frame since the lock or the last survey
    while (lost < hops) {
      _advance(&t_pred, &frac, period_ns);
      k = (k + 1) % hops;
      since++;
      dsss_hop_t* hop = &dsss_hop_table[k];
      if (hop->ch == FHSS_CH_NONE) continue;
      uint8_t ch = hop->ch;
      uint64_t code = hop->code;
      int16_t cand = -1;
      dsss_hit_t* hit = &_hit[k];
      if (!code && cfg->raw) {
        // Raw capture once the reference frame is there
        if (_ref_n < 64) continue;
        if (!_raw_hop(cfg, print, k, t_pred - 64u * cfg->frame_bits, t_stop, &found)) {
          run = false;
          break;
        }
        continue;
      }
      if (!code) {
        if (!dsss_hop_cand_count) continue;
        if (hit->cand < 0)
          code = _search(k, &ch, &cand);
        else {
          int c = hit->ch0 + _check_off[hit->step];
          cand = hit->cand;
          code = dsss_hop_cand[cand];
          ch = c;
          if (c < 0 || c > 82) {
            hit->step++;
            goto checked;
          }
        }
      }
      uint32_t t_start = t_pred - 64u * cfg->frame_bits;
      while (micros_before(t_start - FHSS_RX_LEAD_US)) {
        if (_stopped(cfg) || (cfg->secs && micros_after(t_stop))) {
          run = false;
          break;
        }
      }
      if (!run) break;
      _rx_on(ch, code, len);
      uint32_t deadline = t_start + 64 + 8u * len + FHSS_RX_LATE_US;
      got = false;
      while (micros_before(deadline)) {
        radio_poll();
        if (radio_receive(&_pkt)) {
          _despread(_pkt.data, _pkt.len, code, &f);
          // A searched code: a longer run, nothing left to chance
          got = _frame_bits(&f) >= (cand < 0 ? 32 : FHSS_SEARCH_BITS);
          break;
        }
      }
      radio_rx_stop();
      if (cand >= 0) {
        // Searched or checked: not a miss, not printed, no timing (it may
        // be an image)
        if (hit->cand < 0) {
          if (got) *hit = (dsss_hit_t){.cand = cand, .ch0 = ch, .best = ch, .rssi = _pkt.rssi};
          continue;
        }
        if (got && _pkt.rssi > hit->rssi) {
          hit->best = ch;
          hit->rssi = _pkt.rssi;
        }
        hit->step++;
      checked:
        if (hit->step < sizeof(_check_off)) continue;
        uint8_t b[8];
        hop->ch = hit->best;
        hop->code = dsss_hop_cand[hit->cand];
        found++;
        dsss_hop_code_bytes(hop->code, b);
        print("@fhcode %u %u cand=%d tries=%u rssi=%d %02x%02x%02x%02x%02x%02x%02x%02x\r\n", k, hop->ch,
              hit->cand, _tries[k], hit->rssi, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
        continue;
      }
      if (!got) {
        misses++;
        // Coded hops missed in a row (the gap survey's trigger)
        if (++gap_misses >= FHSS_GAP_MISSES && gap_armed && dsss_hop_gap.mode) {
          gap_armed = false;
          if (!_gap_survey(cfg, print, k, gap_misses, t_stop, t_pred, period_ns)) {
            run = false;
            break;
          }
          gap_misses = 0;
          // On at the next hop the transmitter's clock still gives time for
          uint32_t lead = 64u * cfg->frame_bits + FHSS_RX_LEAD_US + 1000;
          uint8_t from = k;
          for (;;) {
            uint32_t t = t_pred, fr = frac;
            _advance(&t, &fr, period_ns);
            if (micros_before(t - lead)) break;
            t_pred = t;
            frac = fr;
            k = (k + 1) % hops;
            since++;
          }
          print("@fhgapon %u from=%u\r\n", (k + 1) % hops, from);
          continue;
        }
        lost++;
        continue;
      }
      frames++;
      lost = 0;
      gap_misses = 0;
      gap_armed = true;
      uint32_t t_end = _t_end(&f);
      int32_t d = (int32_t)(t_end - t_pred);
      _print_frame(print, t_end, k, ch, &f, true, d);
      if (_frame_bits(&f) >= 150) {
        memcpy(_ref, f.bits, sizeof(_ref));
        _ref_n = _frame_bits(&f) < 8 * sizeof(_ref) ? _frame_bits(&f) : 8 * sizeof(_ref);
      }
      if (d > FHSS_TRACK_US || d < -FHSS_TRACK_US) {
        off++;
        continue;
      }
      // Phase: half the error; period: a quarter of the error per hop since
      // the last frame
      t_pred += d / 2;
      int32_t dp = (int32_t)((int64_t)d * 1000 / 4 / (int32_t)since);
      period_ns += dp;
      since = 0;
    }
    if (run) print("@fhlost %u\r\n", k);
    wait_hop = k;
  }
  radio_rx_stop();
  print("@end fhrx frames=%lu misses=%lu locks=%lu off=%lu found=%lu period_ns=%lu\r\n", frames, misses,
        locks, off, found, period_ns);
  radio_off();
}

// Word: value11 << 5 | CRC-5 (poly x^5+x^2+1, init 0, value MSB first)
static uint16_t _word(uint16_t v)
{
  uint16_t r = (v & 0x7FF) << 5;
  for (int i = 15; i >= 5; i--)
    if (r >> i & 1) r ^= 0x25 << (i - 5);
  return (v & 0x7FF) << 5 | r;
}

static void _put(uint8_t* bits, uint16_t* n, uint32_t v, uint8_t len, bool lsb_first)
{
  for (uint8_t i = 0; i < len; i++, (*n)++)
    if (v >> (lsb_first ? i : len - 1 - i) & 1) bits[*n / 8] |= 0x80 >> (*n % 8);
}

// Frame bits after the header's first bit: its other 31, 8 words (bytes LSB first)
static uint16_t _tx_bits(uint8_t* bits, uint32_t header, const uint16_t* values)
{
  memset(bits, 0, (FHSS_TX_FRAME_BITS + 7) / 8);
  uint16_t n = 0;
  _put(bits, &n, header, 31, false);
  for (int w = 0; w < 8; w++) {
    uint16_t x = _word(values[w]);
    _put(bits, &n, x >> 8, 8, true);
    _put(bits, &n, x & 0xFF, 8, true);
  }
  return n;
}

// Sweep of one word at ms into FHSS_TX_SWEEP_MS: rest -> max -> min -> rest
static uint16_t _swept(uint16_t rest, uint32_t ms)
{
  if (rest < FHSS_TX_MIN) rest = FHSS_TX_MIN;
  if (rest > FHSS_TX_MAX) rest = FHSS_TX_MAX;
  uint32_t span = FHSS_TX_MAX - FHSS_TX_MIN;
  uint32_t s = 2 * span * ms / FHSS_TX_SWEEP_MS;
  uint32_t up = FHSS_TX_MAX - rest;
  if (s < up) return rest + s;
  s -= up;
  if (s < span) return FHSS_TX_MAX - s;
  return FHSS_TX_MIN + (s - span);
}

static void _put_chips(uint8_t* p, uint64_t v, uint8_t bytes)
{
  for (int b = 0; b < bytes; b++) p[b] = v >> (8 * (bytes - 1 - b));
}

// The bind packet's chips (after the sync word)
static uint16_t _bind_chips(uint8_t* p, const uint8_t* packet)
{
  for (int i = 0; i < 8 * FHSS_BIND_BYTES; i++)
    _put_chips(p + 8 * i, packet[i / 8] >> (i % 8) & 1 ? FHSS_BIND_CODE : ~FHSS_BIND_CODE, 8);
  return 8 * 8 * FHSS_BIND_BYTES;
}

// Until FHSS_TX_PREP_US before at. False: stopped
static bool _tx_wait_until(const dsss_hop_tx_cfg_t* cfg, uint32_t at)
{
  while (micros_before(at - FHSS_TX_PREP_US))
    if (cfg->stop && cfg->stop()) return false;
  return true;
}

void dsss_hop_tx_run(const dsss_hop_tx_cfg_t* cfg, dsss_hop_print_t print)
{
  static uint8_t buf[4 + 8 * FHSS_TX_FRAME_BITS];  // the padded frame: 160 bits + 2 * pad chips
  uint8_t hops = dsss_hop_count;
  radio_phy_t phy = _phy(cfg->tx_power);
  if (!hops || radio_init(&phy) != RADIO_OK) {
    print("@err fhtx: no hop table (fhtab, fhhop) or radio status=0x%04x\r\n", radio_last_status());
    radio_off();
    return;
  }
  uint32_t frames = 0, late = 0, binds = 0, frac = 0;
  const dsss_hop_bind_t* bind = &dsss_hop_bind;
  uint32_t bind_ms = 1000u * bind->secs;
  int32_t burst = -1;
  uint32_t t0 = micros(), t_stop = t0 + cfg->secs * 1000000;
  uint32_t at = t0 + 10000;
  uint8_t bits[(FHSS_TX_FRAME_BITS + 7) / 8];
  uint16_t values[8];
  int swept = -1;
  const dsss_hop_probe_t* probe = &dsss_hop_probe;
  uint32_t probes = 0, n_probes = (uint32_t)probe->n * probe->reps;
  uint8_t silent = 0;
  for (uint8_t k = 0;; k = (k + 1) % hops, _advance(&at, &frac, cfg->period_ns)) {
    if ((cfg->secs && micros_after(t_stop)) || (cfg->stop && cfg->stop())) break;
    uint32_t run_ms = (at - t0) / 1000;
    if (run_ms < bind_ms && run_ms % bind->every_ms < bind->on_ms) {
      if ((int32_t)(run_ms / bind->every_ms) != burst) {
        burst = run_ms / bind->every_ms;
        print("@fhbind %lu\r\n", run_ms);
      }
      uint32_t bind_at = at + FHSS_BIND_DELAY_US;
      if (!_tx_wait_until(cfg, bind_at)) break;
      radio_tx_wait();
      if (micros_after(bind_at)) late++;
      radio_set_frequency(_khz(FHSS_BIND_CH));
      uint16_t len = _bind_chips(buf, bind->packet);
      radio_set_sync_word(FHSS_BIND_SYNC, 0);
      radio_tx_start_at(buf, len, bind_at);
      binds++;
      continue;
    }
    const dsss_hop_t* hop = &dsss_hop_table[k];
    uint64_t code = hop->code;
    uint8_t pad = 0;
    bool probing = n_probes && k == probe->hop && run_ms >= bind_ms + probe->lead_ms;
    if (probing) {
      if (probes >= n_probes) break;
      code = dsss_hop_cand[probes / probe->reps];
      pad = probe->pad / 8;
      silent = 0;
    } else if (silent) {
      silent--;
      continue;
    }
    if (hop->ch == FHSS_CH_NONE || !code) continue;
    memcpy(values, cfg->values, sizeof(values));
    if (n_probes && run_ms >= bind_ms) {
      uint32_t ms = run_ms - bind_ms, step = 0;
      if (probing) step = FHSS_PROBE_STEP;
      else if (ms < probe->lead_ms)
        step = 2 * FHSS_PROBE_STEP * (ms < probe->lead_ms / 2u ? ms : probe->lead_ms - ms) / probe->lead_ms;
      for (int w = 0; w < 4; w++) values[w] = values[w] + step < 2048 ? values[w] + step : 2047;
    }
    if (cfg->sweep && run_ms >= bind_ms) {
      uint32_t ms = run_ms - bind_ms;
      int w = ms / FHSS_TX_SWEEP_MS % 4;
      values[w] = _swept(values[w], ms % FHSS_TX_SWEEP_MS);
      if (w != swept) print("@fhsweep %d\r\n", swept = w);
    }
    uint16_t n = _tx_bits(bits, cfg->header, values);
    uint32_t tx_at = at - 8 * pad;
    if (!_tx_wait_until(cfg, tx_at)) break;
    radio_tx_wait();
    if (micros_after(tx_at)) late++;
    radio_set_frequency(_khz(hop->ch));
    // The chips: pad, the header's first bit, the others, pad. The first 32
    // are the sync word, the rest the packet
    uint64_t c = cfg->header >> 31 ? code : ~code;
    uint8_t* p = buf;
    _put_chips(p, c, pad);
    p += pad;
    _put_chips(p, c, 8);
    p += 8;
    for (uint16_t i = 0; i < n; i++, p += 8) {
      c = bits[i / 8] & (0x80 >> (i % 8)) ? code : ~code;
      _put_chips(p, c, 8);
    }
    if (pad) _put_chips(p, c >> (64 - 8 * pad), pad);
    p += pad;
    radio_set_sync_word((uint32_t)buf[0] << 24 | (uint32_t)buf[1] << 16 | (uint32_t)buf[2] << 8 | buf[3], 0);
    radio_tx_start_at(buf + 4, p - buf - 4, tx_at);
    frames++;
    if (probing) {
      print("@fhprobe %lu %lu\r\n", probes++ / probe->reps, run_ms);
      silent = probe->silent;
    }
  }
  radio_tx_wait();
  print("@end fhtx frames=%lu late=%lu binds=%lu\r\n", frames, late, binds);
  radio_off();
}
