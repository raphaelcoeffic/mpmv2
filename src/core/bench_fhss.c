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
// A searched code is taken on a frame of this many bits at least
#define FHSS_SEARCH_BITS 64

dsss_hop_t dsss_hop_table[FHSS_HOPS];
uint8_t dsss_hop_count;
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

static radio_phy_t _phy(uint16_t tx_power)
{
  return (radio_phy_t){
      .symbol_rate = 1000000,
      .deviation = 250000,
      .rx_bw = 97,
      .preamble_bytes = 1,
      .sync_bits = 32,
      .if_freq = (int16_t)0x8000,
      .tx_power = tx_power,
  };
}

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
    uint16_t lost = 0;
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
        lost++;
        continue;
      }
      frames++;
      lost = 0;
      uint32_t t_end = _t_end(&f);
      int32_t d = (int32_t)(t_end - t_pred);
      _print_frame(print, t_end, k, ch, &f, true, d);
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

void dsss_hop_tx_run(const dsss_hop_tx_cfg_t* cfg, dsss_hop_print_t print)
{
  static uint8_t buf[4 + 8 * FHSS_TX_FRAME_BITS];
  uint8_t hops = dsss_hop_count;
  radio_phy_t phy = _phy(cfg->tx_power);
  if (!hops || radio_init(&phy) != RADIO_OK) {
    print("@err fhtx: no hop table (fhtab, fhhop) or radio status=0x%04x\r\n", radio_last_status());
    radio_off();
    return;
  }
  uint32_t frames = 0, late = 0, frac = 0;
  uint32_t t0 = micros(), t_stop = t0 + cfg->secs * 1000000;
  uint32_t at = t0 + 10000;
  uint8_t bits[(FHSS_TX_FRAME_BITS + 7) / 8];
  uint16_t values[8];
  int swept = -1;
  for (uint8_t k = 0;; k = (k + 1) % hops, _advance(&at, &frac, cfg->period_ns)) {
    if ((cfg->secs && micros_after(t_stop)) || (cfg->stop && cfg->stop())) break;
    const dsss_hop_t* hop = &dsss_hop_table[k];
    if (hop->ch == FHSS_CH_NONE || !hop->code) continue;
    memcpy(values, cfg->values, sizeof(values));
    if (cfg->sweep) {
      uint32_t ms = (at - t0) / 1000;
      int w = ms / FHSS_TX_SWEEP_MS % 4;
      values[w] = _swept(values[w], ms % FHSS_TX_SWEEP_MS);
      if (w != swept) print("@fhsweep %d\r\n", swept = w);
    }
    uint16_t n = _tx_bits(bits, cfg->header, values);
    bool stop = false;
    while (micros_before(at - FHSS_TX_PREP_US))
      if (cfg->stop && cfg->stop()) {
        stop = true;
        break;
      }
    if (stop) break;
    radio_tx_wait();
    if (micros_after(at)) late++;
    radio_set_frequency(_khz(hop->ch));
    // The header's first bit: its first 32 chips are the sync word, the
    // second half the packet's first 4 bytes
    uint64_t c0 = cfg->header >> 31 ? hop->code : ~hop->code;
    _put_chips(buf, (uint32_t)c0, 4);
    for (uint16_t i = 0; i < n; i++)
      _put_chips(buf + 4 + 8 * i, bits[i / 8] & (0x80 >> (i % 8)) ? hop->code : ~hop->code, 8);
    radio_set_sync_word((uint32_t)(c0 >> 32), 0);
    radio_tx_start_at(buf, 4 + 8 * n, at);
    frames++;
  }
  radio_tx_wait();
  print("@end fhtx frames=%lu late=%lu\r\n", frames, late);
  radio_off();
}
