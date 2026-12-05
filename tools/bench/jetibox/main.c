/*
 * JETIBOX emulator on a Raspberry Pi Pico: the device's JETIBOX line on
 * JBOX_PIN (a Jeti receiver's Ext socket: UART 9600 baud, 9 data bits, odd
 * parity, 2 stop bits, half duplex, idles high; pull-up).
 *
 * The device sends "simple text" packets: 0xFE (bit 8 = 0), 32 characters
 * (bit 8 = 1), 0xFF (bit 8 = 0), possibly with other messages around them
 * (EX telemetry, 0x7E ...), then releases the line; the JETIBOX answers
 * with one byte, 0bLDUR0000 (bit 8 = 0), a button's bit 0 while pressed
 * (doc/jeti_ref/telem.txt). We answer ANSWER_US after each packet's 0xFF.
 *
 * To the USB serial:
 *   @s <t_us> <n> |<line 1>|<line 2>|   a screen, when it changes (n: packets
 *                                      since the last one printed)
 *   @g <t_us> <words>                  other words, grouped by gaps, 3 hex
 *                                      digits each (bit 8 included)
 *   [err=<n>]                          words with a parity or stop bit error
 * Commands (one per line):
 *   k <l|d|u|r...> [n]   press these buttons for the next n answers (2)
 *   idle on|off          answer 0xF0 (nothing pressed) or stay silent
 *                        when no button is set (default on)
 *   screen               the last screen again
 *   pulse                pulses on PULSE_PIN (a servo output) each
 *                        second: "@p <t_us> <n> <avg> <min> <max>" in us
 *                        (1/8 us counts), nothing while there are none
 *   exbus                the same pin as Jeti EX Bus (UART 8N1, EXBUS_BAUD):
 *                        channel packets (3E/3B 01 len id 31 ..., CRC16)
 *                        each second: "@x <t_us> <ok> <bad> <ch1> .. <chN>"
 *                        in us, the last packet's values; "exbus all":
 *                        every packet, "exbus sec": back to once a second;
 *                        "exbus sensor on|off": answer the receiver's
 *                        requests as an EX Bus sensor (the EX packets of
 *                        "sensor ex", the JETIBOX screen of "sensor"), each
 *                        second "@r <t_us> <ex req> <jetibox req> <last
 *                        button>"
 *                        and once a second "@a <bytes>" (an answer sent)
 *                        and "@e <bytes>" (a 3B packet read back with a
 *                        bad CRC: our own answer, garbled on the bus)
 *                        The answer goes out "exbus delay <us>" (500)
 *                        after the request; the pin is pulled up while
 *                        the sensor is on (the receiver releases the bus
 *                        after its request and has no pull-up of its own)
 *   exbus master 125|250|off
 *                        be the receiver instead (EX Bus master) at that
 *                        speed: every 20 ms the next channel packet +
 *                        request from exbus_replay.h (a REX10's, recorded),
 *                        then listen for a slave's answer (3B ..). Our own
 *                        bytes are dropped. The line is sampled before each
 *                        cycle: low 3 times = the slave unpowered ("@m <t>
 *                        off"), high again = powered ("@m <t> on"); the
 *                        first good answer after that (or after this
 *                        command) gives "@m <t> sync <ms> <cycles>"; each
 *                        second "@m <t> <cycles> <answers> <bad> <ok>
 *                        <bytes>" (ok: channel packets read, bytes: all
 *                        read); "exbus master 125 echo": keep our own
 *                        bytes (they come back as ok channel packets)
 *   exbus shift <us>     the master's next cycles <us> later (phase tests)
 *   exbus stat           "@ok exbus stat <sync ms|-1> <cycles> <ms since
 *                        the mark>" (the mark: a kick, or leaving the
 *                        bridge, which keeps the master running inside)
 *   servo <us>|off       servo pulses (50 Hz) on JBOX_PIN instead of the
 *                        JETIBOX line (an ESC's throttle input)
 *   kick                 one servo pulse of 500 us (an ESCape32 ESC resets
 *                        on an invalid pulse while stopped; more than one
 *                        may reach its input detection after the reset); the exbus master's "sync" time counts from
 *                        here ("@ok kick <t> phase <us>": where the bad
 *                        pulse starts in the master's cycle), once the
 *                        slave has gone quiet ("@m <t>
 *                        reset <ms>": no answer for 2 cycles)
 *   bridge               the USB serial <-> a half-duplex UART on JBOX_PIN
 *                        (8N1, BRIDGE_BAUD, our own bytes dropped), raw,
 *                        until the port is closed: an ESCape32 ESC's
 *                        signal line (bootloader, CLI); the servo comes
 *                        back afterwards if it was on
 *   sensor off|text|ex   be a sensor (the bus master) instead: every
 *                        SENSOR_GAP_US after its packet, a simple text
 *                        packet (text), preceded by an EX packet (ex: data,
 *                        every 4th a text one for ids 0..2); the device's
 *                        answers come as @g words, the last shown on the
 *                        screen ("btn")
 *
 * Core 1 runs the line, core 0 the USB serial.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "jbox_rx.pio.h"
#include "jbox_tx.pio.h"
#include "pulse.pio.h"
#include "exbus_rx.pio.h"
#include "exbus_tx.pio.h"
#include "pico/multicore.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "pico/util/queue.h"

#define BAUD 9600
#define WORD_US 1250    // 12 bits
#define PUSH_US 1200    // from the start bit to the push (the stop bit's middle + 1 bit)
#define GAP_US 2000     // more than this between two words beyond one word: a new group
#define ANSWER_US 3000  // the button byte after the packet's end
#define ECHO_US 2000    // our own answer comes back: ignored for this long
#define GROUP_MAX 64
#define TEXT_LEN 32
#define SENSOR_GAP_US 30000  // the bus released after our packet (spec: >= 20 ms)
#define SENSOR_SERIAL 0xA409  // third-party manufacturer ID range 0xA400..0xA41F
#define SENSOR_DEVICE 0x4D50

typedef struct {
  uint32_t t_us;
  uint8_t n, err;
  uint16_t w[GROUP_MAX];
} group_t;

typedef struct {
  uint32_t t_us;
  char text[TEXT_LEN + 1];
} screen_t;

static queue_t _groups, _screens;
static PIO _pio = pio0;
static uint _sm_rx, _sm_tx;
static volatile uint8_t _press;     // buttons, bits LDUR in 7..4
static volatile uint8_t _press_n;   // answers left with them
static volatile bool _idle = true;
static volatile uint8_t _sensor;    // 0 off, 1 text, 2 EX + text
static volatile uint16_t _btn = 0x1FF;  // the device's last answer

static void _line_init(void)
{
  uint offset = pio_add_program(_pio, &jbox_rx_program);
  _sm_rx = pio_claim_unused_sm(_pio, true);
  pio_sm_config c = jbox_rx_program_get_default_config(offset);
  sm_config_set_in_pins(&c, JBOX_PIN);
  sm_config_set_in_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (8 * BAUD));
  pio_gpio_init(_pio, JBOX_PIN);
  gpio_pull_up(JBOX_PIN);
  pio_sm_init(_pio, _sm_rx, offset, &c);

  // TX: released, idle level (stop bit) on its output
  offset = pio_add_program(_pio, &jbox_tx_program);
  _sm_tx = pio_claim_unused_sm(_pio, true);
  c = jbox_tx_program_get_default_config(offset);
  sm_config_set_out_pins(&c, JBOX_PIN, 1);
  sm_config_set_set_pins(&c, JBOX_PIN, 1);
  sm_config_set_sideset_pins(&c, JBOX_PIN);
  sm_config_set_out_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (8 * BAUD));
  pio_sm_set_pins_with_mask(_pio, _sm_tx, 1u << JBOX_PIN, 1u << JBOX_PIN);
  pio_sm_set_pindirs_with_mask(_pio, _sm_tx, 0, 1u << JBOX_PIN);
  pio_sm_init(_pio, _sm_tx, offset, &c);

  pio_sm_set_enabled(_pio, _sm_rx, true);
  pio_sm_set_enabled(_pio, _sm_tx, true);
}

// 9 data bits + odd parity
static void _tx_word(uint16_t w)
{
  uint32_t par = (__builtin_popcount(w & 0x1FF) & 1) ^ 1;
  pio_sm_put(_pio, _sm_tx, (w & 0x1FF) | par << 9);
}

// EX CRC8 (x^8 + x^2 + x + 1) from the length byte on
static uint8_t _crc8(const uint8_t* p, int n)
{
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int b = 0; b < 8; b++) c = c & 0x80 ? (uint8_t)(c << 1) ^ 0x07 : (uint8_t)(c << 1);
  }
  return c;
}

// One EX packet after 0x7E 0x9F into p (from the length byte, CRC
// included): its length. k: the packet count
// bus: the EX Bus sensor, its own serial number and name
static int _ex(uint8_t* p, uint32_t k, bool bus)
{
  static const char* desc[3] = {"MPM test", "Volt", "Temp"};
  static const char* unit[3] = {"", "V", "\xB0" "C"};
  uint16_t serial = SENSOR_SERIAL + bus;
  int n = 1;
  p[n++] = serial & 0xFF;
  p[n++] = serial >> 8;
  p[n++] = SENSOR_DEVICE & 0xFF;
  p[n++] = SENSOR_DEVICE >> 8;
  p[n++] = 0;
  uint8_t type;
  if (k % 4 == 0) {
    uint8_t id = k / 4 % 3, dl = bus && !id ? 9 : strlen(desc[id]), ul = strlen(unit[id]);
    type = 0;
    p[n++] = id;
    p[n++] = dl << 3 | ul;
    memcpy(p + n, bus && !id ? "MPM exbus" : desc[id], dl);
    n += dl;
    memcpy(p + n, unit[id], ul);
    n += ul;
  } else {
    // id 1 int14, 1 decimal: 12.0..13.5 V; id 2 int6: 20..24 C
    uint16_t v = 120 + k % 16;
    type = 1;
    p[n++] = 0x11;
    p[n++] = v & 0xFF;
    p[n++] = 1 << 5 | (v >> 8 & 0x1F);
    p[n++] = 0x20;
    p[n++] = 20 + k % 5;
  }
  p[0] = type << 6 | n;  // bytes after it, the CRC's included
  p[n] = _crc8(p, n);
  return n + 1;
}

// 9 data bits + odd parity, waiting for room in the TX FIFO
static void _tx_word_blocking(uint16_t w)
{
  uint32_t par = (__builtin_popcount(w & 0x1FF) & 1) ^ 1;
  pio_sm_put_blocking(_pio, _sm_tx, (w & 0x1FF) | par << 9);
}

// The sensor's packet: [0x7E 0x9F EX] 0xFE text 0xFF (separators bit 8 =
// 0, the rest 1); returns when the last word is in the TX FIFO
static void _sensor_packet(uint32_t k)
{
  if (_sensor == 2) {
    uint8_t ex[32];
    int n = _ex(ex, k, false);
    _tx_word_blocking(0x07E);
    _tx_word_blocking(0x19F);
    for (int i = 0; i < n; i++) _tx_word_blocking(0x100 | ex[i]);
  }
  char text[TEXT_LEN + 1];
  uint16_t btn = _btn;
  snprintf(text, sizeof(text), "MPM test sensor %4.1fV btn %03x  ", (120 + k % 16) / 10.0,
           btn);
  _tx_word_blocking(0x0FE);
  for (int i = 0; i < TEXT_LEN; i++) _tx_word_blocking(0x100 | (uint8_t)text[i]);
  _tx_word_blocking(0x0FF);
}

// Core 1: words from the PIO; text packets to the screen queue, the rest
// grouped to the group queue (both dropped if full); the answer after each
// packet
static void _core1(void)
{
  group_t g = {0};
  screen_t s = {0};
  int text = -1;  // characters so far in a packet, -1 outside one
  uint32_t t_last = 0, t_answer = 0, t_echo = 0;
  bool answer = false;
  uint32_t t_sensor = 0, k = 0;
  for (;;) {
    uint32_t now = time_us_32();
    if (_sensor && (int32_t)(now - t_sensor) >= 0) {
      // All words in the FIFO, the last one out ~8 words (FIFO) later
      _sensor_packet(k++);
      uint32_t end = time_us_32() + 9 * WORD_US;
      t_echo = end + 200;
      t_sensor = end + SENSOR_GAP_US;
      answer = false;
      continue;
    }
    if (g.n && now - t_last > WORD_US + GAP_US) {
      queue_try_add(&_groups, &g);
      g.n = g.err = 0;
    }
    if (answer && !_sensor && (int32_t)(now - t_answer) >= 0) {
      answer = false;
      uint8_t b = 0xF0;
      if (_press_n) {
        b &= ~_press;
        _press_n--;
      }
      if (b != 0xF0 || _idle) {
        _tx_word(b);
        t_echo = now + ECHO_US;
      }
    }
    if (pio_sm_is_rx_fifo_empty(_pio, _sm_rx)) continue;
    uint32_t t = time_us_32() - PUSH_US;
    uint32_t w = pio_sm_get(_pio, _sm_rx) >> 21;
    if ((int32_t)(t - t_echo) < 0) continue;
    uint16_t d = w & 0x1FF;
    bool bad = !(w >> 10 & 1) || !(__builtin_popcount(w & 0x3FF) & 1);
    if (!bad && d == 0x0FE) {
      text = 0;
      s.t_us = t;
      continue;
    }
    if (text >= 0 && !bad && (d >> 8)) {
      if (text < TEXT_LEN) s.text[text++] = d & 0xFF;
      continue;
    }
    if (text >= 0 && !bad && d == 0x0FF) {
      s.text[text] = 0;
      queue_try_add(&_screens, &s);
      text = -1;
      answer = true;
      t_answer = t + WORD_US + ANSWER_US;
      continue;
    }
    text = -1;
    if (_sensor && !bad) _btn = d;
    if (g.n && t - t_last > WORD_US + GAP_US) {
      queue_try_add(&_groups, &g);
      g.n = g.err = 0;
    }
    if (g.n == 0) g.t_us = t;
    if (g.n < GROUP_MAX) g.w[g.n++] = d;
    g.err += bad;
    t_last = t;
  }
}

// Servo pulse meter on PULSE_PIN (pio1): 8 counts per us
static PIO _ppio = pio1;
static uint _sm_p, _off_p;
static pio_sm_config _cfg_p;

static void _pulse_init(void)
{
  uint offset = _off_p = pio_add_program(_ppio, &pulse_program);
  _sm_p = pio_claim_unused_sm(_ppio, true);
  pio_sm_config c = pulse_program_get_default_config(offset);
  sm_config_set_in_pins(&c, PULSE_PIN);
  sm_config_set_jmp_pin(&c, PULSE_PIN);
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 16e6f);
  pio_gpio_init(_ppio, PULSE_PIN);
  gpio_pull_down(PULSE_PIN);
  pio_sm_set_consecutive_pindirs(_ppio, _sm_p, PULSE_PIN, 1, false);
  _cfg_p = c;
  pio_sm_init(_ppio, _sm_p, offset, &c);
  pio_sm_set_enabled(_ppio, _sm_p, true);
}

#define EXBUS_BAUD 125000
static uint _sm_x, _sm_xt, _off_xr, _off_xt;
static bool _exbus_all, _exbus_sensor;
static uint32_t _exbus_delay = 500;  // us from the request's end to our answer
static int _ex(uint8_t* p, uint32_t k, bool bus);

static void _exbus_init(void)
{
  uint offset = _off_xr = pio_add_program(_ppio, &exbus_rx_program);
  _sm_x = pio_claim_unused_sm(_ppio, true);
  pio_sm_config c = exbus_rx_program_get_default_config(offset);
  sm_config_set_in_pins(&c, PULSE_PIN);
  sm_config_set_jmp_pin(&c, PULSE_PIN);
  sm_config_set_in_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (8.0f * EXBUS_BAUD));
  pio_sm_init(_ppio, _sm_x, offset, &c);
  pio_sm_set_enabled(_ppio, _sm_x, true);

  offset = _off_xt = pio_add_program(_ppio, &exbus_tx_program);
  _sm_xt = pio_claim_unused_sm(_ppio, true);
  c = exbus_tx_program_get_default_config(offset);
  sm_config_set_out_pins(&c, PULSE_PIN, 1);
  sm_config_set_set_pins(&c, PULSE_PIN, 1);
  sm_config_set_sideset_pins(&c, PULSE_PIN);
  sm_config_set_out_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (8.0f * EXBUS_BAUD));
  pio_sm_set_pins_with_mask(_ppio, _sm_xt, 1u << PULSE_PIN, 1u << PULSE_PIN);
  pio_sm_set_pindirs_with_mask(_ppio, _sm_xt, 0, 1u << PULSE_PIN);
  pio_sm_init(_ppio, _sm_xt, offset, &c);
  pio_sm_set_enabled(_ppio, _sm_xt, true);
}

static uint16_t _crc16(const uint8_t* d, int n)
{
  uint16_t c = 0;
  while (n--) {
    c ^= *d++;
    for (int k = 0; k < 8; k++) c = c & 1 ? (c >> 1) ^ 0x8408 : c >> 1;
  }
  return c;
}

static uint32_t _x_ex, _x_jb, _x_btn, _x_k;
static uint8_t _xb[128];  // received bytes not parsed yet
static int _xn;

// exbus master
#include "exbus_replay.h"
static uint32_t _m_baud;  // 0: off
static uint32_t _m_hold;  // delay the next cycle by this (us)
static bool _quiet;       // no output (in the bridge: the USB carries its bytes)
static int32_t _m_sync = -1;  // ms from the mark to the first answer (-1: none yet)
static uint32_t _m_synccyc;
#define QPRINTF(...) \
  do { \
    if (!_quiet) printf(__VA_ARGS__); \
  } while (0)
static uint32_t _m_t, _m_k, _m_low, _m_boot, _m_cyc, _m_ans;
static uint32_t _m_last;  // the last answer
static uint8_t _m_wait;   // 1: the next answer is the sync, 2: first the slave's silence (after a kick)
static bool _m_off, _m_echo;  // _m_echo: keep our own bytes (a test of the receiver)
static uint32_t _m_rx;                  // bytes received (not dropped)

static void _exbus_baud(uint32_t baud)
{
  float div = (float)clock_get_hz(clk_sys) / (8.0f * baud);
  pio_sm_set_clkdiv(_ppio, _sm_x, div);
  pio_sm_set_clkdiv(_ppio, _sm_xt, div);
}

static const uint8_t* _m_p;  // the cycle going out
static int _m_n;
static uint32_t _m_skip, _m_tput;  // our bytes still to come back (dropped), time of the last one queued

// The main loop calls this often: a cycle every 20 ms, queued without
// blocking so that the reader keeps up (our own bytes are skipped there)
static void _exbus_master_poll(void)
{
  if (!_m_baud) return;
  uint32_t t = time_us_32();
  while (_m_n && !pio_sm_is_tx_fifo_full(_ppio, _sm_xt)) {
    pio_sm_put(_ppio, _sm_xt, *_m_p++);
    _m_n--;
    if (!_m_echo) _m_skip++;
    _m_tput = t;
  }
  // An echo lost (bad stop bit): forget it once the line is quiet
  if (_m_skip && !_m_n && pio_sm_is_tx_fifo_empty(_ppio, _sm_xt) && t - _m_tput > 120000000 / _m_baud)
    _m_skip = 0;
  if (_m_n || t - _m_t < 20000) return;
  if (_m_hold) {  // this cycle _m_hold later: the phase moves
    _m_t = t - 20000 + _m_hold;
    _m_hold = 0;
    return;
  }
  _m_t = t - _m_t < 40000 ? _m_t + 20000 : t;
  // After a kick: no answer for 2 cycles = the slave has reset
  if (_m_wait == 2 && t - _m_last > 45000) {
    _m_wait = 1;
    QPRINTF("@m %lu reset %lu\n", (unsigned long)t, (unsigned long)(t - _m_boot) / 1000);
  }
  // The line between cycles: an unpowered slave holds our pull-up low
  if (!gpio_get(PULSE_PIN)) {
    if (++_m_low >= 3 && !_m_off) {
      _m_off = true;
      _m_wait = 0;
      QPRINTF("@m %lu off\n", (unsigned long)t);
    }
  } else {
    _m_low = 0;
    if (_m_off) {
      _m_off = false;
      _m_wait = 1;
      _m_boot = t;
      _m_cyc = 0;
      QPRINTF("@m %lu on\n", (unsigned long)t);
    }
  }
  _m_p = _exbus_replay[_m_k];
  _m_n = _exbus_replay_len[_m_k];
  if (++_m_k == EXBUS_REPLAY_N) _m_k = 0;
  _m_cyc++;
}

static void _exbus_master_answer(void)
{
  _m_ans++;
  uint32_t t = time_us_32();
  _m_last = t;
  if (_m_wait != 1) return;
  _m_wait = 0;
  _m_sync = (t - _m_boot) / 1000;
  _m_synccyc = _m_cyc;
  QPRINTF("@m %lu sync %lu %lu\n", (unsigned long)t, (unsigned long)(t - _m_boot) / 1000,
          (unsigned long)_m_cyc);
}

static bool _servo_on;
static int _servo_us;
static uint32_t _kick_t, _kick_phase;

// Non-blocking (the master must keep its timing): armed here, the bad pulse
// set just after the next wrap by _kick_poll
static uint8_t _kick_state;  // 1: wait for a wrap, 2: bad level set

static void _kick(void)
{
  if (!_servo_on) return;
  _kick_state = 1;
  _kick_t = 0;
}

static void _kick_poll(void)
{
  if (!_kick_state) return;
  uint slice = pwm_gpio_to_slice_num(JBOX_PIN);
  uint32_t t = time_us_32();
  if (_kick_state == 1) {
    if (pwm_get_counter(slice) > 1000) return;
    // Just after a wrap: the level takes effect at the next one (one bad pulse)
    pwm_set_gpio_level(JBOX_PIN, 500);
    _kick_t = t | 1;
    uint32_t at = t + 20000 - pwm_get_counter(slice);
    _kick_phase = _m_baud ? (at - _m_t) % 20000 : 0;
    _m_boot = at;  // the sync time counts from the bad pulse
    _m_cyc = 0;
    _m_wait = 2;
    _m_sync = -1;
    _kick_state = 2;
    QPRINTF("@ok kick %lu phase %lu live %d\n", (unsigned long)_kick_t, (unsigned long)_kick_phase,
           _m_baud && _kick_t - _m_last < 45000);
    return;
  }
  if (t - _kick_t < 25000) return;
  _kick_state = 0;
  if (_servo_on) pwm_set_gpio_level(JBOX_PIN, _servo_us);
}

static void _servo(int us)
{
  uint slice = pwm_gpio_to_slice_num(JBOX_PIN);
  if (us <= 0) {
    pwm_set_enabled(slice, false);
    pio_gpio_init(_pio, JBOX_PIN);
    _servo_on = false;
    return;
  }
  if (!_servo_on) {
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv(&c, clock_get_hz(clk_sys) / 1e6f);  // 1 us
    pwm_config_set_wrap(&c, 19999);                             // 20 ms
    pwm_init(slice, &c, false);
  }
  pwm_set_gpio_level(JBOX_PIN, us);
  _servo_us = us;
  if (!_servo_on) {
    gpio_set_function(JBOX_PIN, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
    _servo_on = true;
  }
}

// The answer to a request: 3B 01 len id <data id> <data len> data CRC16
static void _exbus_answer(const uint8_t* req)
{
  uint8_t a[64];
  int n = 6;
  if (req[4] == 0x3A) {
    a[n++] = 0x9F;
    n += _ex(a + n, _x_k++, true);
    _x_ex++;
  } else if (req[4] == 0x3B) {
    _x_btn = req[5] ? req[6] : 0x1FF;
    _x_jb++;
    char text[TEXT_LEN + 1];
    snprintf(text, sizeof(text), "MPM EXBus sens  btn %02lx  %4.1fV ",
             (unsigned long)(_x_btn & 0xFF), (120 + _x_k % 16) / 10.0);
    memcpy(a + n, text, TEXT_LEN);
    n += TEXT_LEN;
  } else {
    return;
  }
  a[0] = 0x3B;
  a[1] = 0x01;
  a[2] = n + 2;
  a[3] = req[3];
  a[4] = req[4];
  a[5] = n - 6;
  uint16_t c = _crc16(a, n);
  a[n++] = c & 0xFF;
  a[n++] = c >> 8;
  if (_exbus_delay) busy_wait_us_32(_exbus_delay);
  for (int i = 0; i < n; i++) pio_sm_put_blocking(_ppio, _sm_xt, a[i]);
  static uint32_t t_dump;
  if (time_us_32() - t_dump > 1000000) {
    t_dump = time_us_32();
    char out[8 + 3 * 64], *q = out;
    q += sprintf(q, "@a");
    for (int i = 0; i < n; i++) q += sprintf(q, " %02x", a[i]);
    puts(out);
  }
}

#define BRIDGE_BAUD 38400

static void _exbus_poll(void);

// The pulse meter's state machine receives, the spare one sends (pio1 has
// the EX Bus programs already)
static void _bridge(void)
{
  int us = _servo_on ? _servo_us : 0;
  _servo(0);
  static int smt = -1;
  if (smt < 0) smt = pio_claim_unused_sm(_ppio, true);
  uint smr = _sm_p;
  float div = (float)clock_get_hz(clk_sys) / (8.0f * BRIDGE_BAUD);
  pio_sm_set_enabled(_ppio, smr, false);
  pio_sm_config c = exbus_rx_program_get_default_config(_off_xr);
  sm_config_set_in_pins(&c, JBOX_PIN);
  sm_config_set_jmp_pin(&c, JBOX_PIN);
  sm_config_set_in_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
  sm_config_set_clkdiv(&c, div);
  pio_sm_init(_ppio, smr, _off_xr, &c);
  c = exbus_tx_program_get_default_config(_off_xt);
  sm_config_set_out_pins(&c, JBOX_PIN, 1);
  sm_config_set_set_pins(&c, JBOX_PIN, 1);
  sm_config_set_sideset_pins(&c, JBOX_PIN);
  sm_config_set_out_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  sm_config_set_clkdiv(&c, div);
  pio_sm_set_pins_with_mask(_ppio, smt, 1u << JBOX_PIN, 1u << JBOX_PIN);
  pio_sm_set_pindirs_with_mask(_ppio, smt, 0, 1u << JBOX_PIN);
  pio_sm_init(_ppio, smt, _off_xt, &c);
  pio_gpio_init(_ppio, JBOX_PIN);
  gpio_pull_up(JBOX_PIN);
  pio_sm_clear_fifos(_ppio, smr);
  pio_sm_set_enabled(_ppio, smr, true);
  pio_sm_set_enabled(_ppio, smt, true);
  printf("@ok bridge GP%u %u\n", JBOX_PIN, BRIDGE_BAUD);
  stdio_flush();
  uint32_t echo = 0, t_put = 0;
  _quiet = true;
  while (stdio_usb_connected()) {
    _exbus_master_poll();  // the master goes on (the slave reboots into it)
    _exbus_poll();
    if (!pio_sm_is_tx_fifo_full(_ppio, smt)) {
      int ch = getchar_timeout_us(0);
      if (ch >= 0) {
        pio_sm_put(_ppio, smt, ch);
        echo++;
        t_put = time_us_32();
      }
    }
    while (!pio_sm_is_rx_fifo_empty(_ppio, smr)) {
      uint8_t b = pio_sm_get(_ppio, smr) >> 24;
      if (echo) echo--;
      else putchar_raw(b);
    }
    // An echo lost (bad stop bit): forget it once the line is quiet
    if (echo && pio_sm_is_tx_fifo_empty(_ppio, smt) && time_us_32() - t_put > 100000000 / BRIDGE_BAUD)
      echo = 0;
  }
  pio_sm_set_enabled(_ppio, smt, false);
  pio_sm_set_enabled(_ppio, smr, false);
  pio_sm_init(_ppio, _sm_p, _off_p, &_cfg_p);
  pio_sm_set_enabled(_ppio, _sm_p, true);
  pio_gpio_init(_pio, JBOX_PIN);
  if (us) _servo(us);
  _quiet = false;
  // An ESCape32 bootloader left waiting starts the firmware on the servo's
  // first pulse: the sync time counts from here
  _m_boot = time_us_32();
  _m_cyc = 0;
  _m_wait = 1;
  _m_sync = -1;
}

static void _exbus_poll(void)
{
  uint8_t* b = _xb;
#define n _xn
  static uint32_t ok, bad, t0;
  static uint16_t ch[24];
  static int nch;
  while (!pio_sm_is_rx_fifo_empty(_ppio, _sm_x)) {
    uint8_t v = pio_sm_get(_ppio, _sm_x) >> 24;
    if (_m_skip) {
      _m_skip--;
      continue;
    }
    _m_rx++;
    if (n < (int)sizeof(_xb)) b[n++] = v;
    // Scan: a header with a whole packet, else drop a byte
    while (n >= 3) {
      int len = b[2];
      if ((b[0] != 0x3E && b[0] != 0x3B && b[0] != 0x3D) || (b[1] != 0x01 && b[1] != 0x03) || len < 8 ||
          len > 64) {
        memmove(b, b + 1, --n);
        continue;
      }
      if (n < len) break;
      if (_crc16(b, len - 2) == (b[len - 2] | b[len - 1] << 8)) {
        if (b[0] == 0x3D && b[1] == 0x01 && _exbus_sensor) _exbus_answer(b);
        if (b[0] == 0x3B && _m_baud) _exbus_master_answer();
        if (b[0] == 0x3D && !_exbus_sensor) b[4] == 0x3A ? _x_ex++ : _x_jb++;
        if (b[0] != 0x3D && b[4] == 0x31) {
          ok++;
          nch = b[5] / 2;
          if (nch > 24) nch = 24;
          for (int k = 0; k < nch; k++) ch[k] = b[6 + 2 * k] | b[7 + 2 * k] << 8;
          if (_exbus_all) {
            char out[32 + 24 * 10], *p = out;
            p += sprintf(p, "@x %lu 1 0", (unsigned long)time_us_32());
            for (int k = 0; k < nch; k++) p += sprintf(p, " %.3f", ch[k] / 8.0);
            puts(out);
          }
        }
        n -= len;
        memmove(b, b + len, n);
      } else {
        bad++;
        static uint32_t t_dump;
        if (b[0] == 0x3B && !_quiet && time_us_32() - t_dump > 1000000) {
          t_dump = time_us_32();
          char out[8 + 3 * 64], *q = out;
          q += sprintf(q, "@e");
          for (int i = 0; i < len; i++) q += sprintf(q, " %02x", b[i]);
          puts(out);
        }
        memmove(b, b + 1, --n);
      }
    }
  }
  uint32_t t = time_us_32();
  if (t - t0 < 1000000) return;
  t0 = t;
  if (_x_ex || _x_jb)
    printf("@r %lu %lu %lu %03lx\n", (unsigned long)t, (unsigned long)_x_ex, (unsigned long)_x_jb,
           (unsigned long)_x_btn);
  _x_ex = _x_jb = 0;
#undef n
  if (_m_baud) {
    if (!_quiet) printf("@m %lu %lu %lu %lu %lu %lu\n", (unsigned long)t, (unsigned long)_m_cyc, (unsigned long)_m_ans,
           (unsigned long)bad, (unsigned long)ok, (unsigned long)_m_rx);
    _m_ans = ok = bad = _m_rx = 0;
    return;
  }
  if (!ok && !bad) return;
  if (_exbus_all) {
    if (bad) printf("@x %lu 0 %lu\n", (unsigned long)t, (unsigned long)bad);
    ok = bad = 0;
    return;
  }
  char out[32 + 24 * 10], *p = out;
  p += sprintf(p, "@x %lu %lu %lu", (unsigned long)t, (unsigned long)ok, (unsigned long)bad);
  for (int k = 0; k < nch; k++) p += sprintf(p, " %.3f", ch[k] / 8.0);
  puts(out);
  ok = bad = 0;
}

static void _pulse_poll(void)
{
  static uint32_t n, sum, mn = UINT32_MAX, mx, t0;
  while (!pio_sm_is_rx_fifo_empty(_ppio, _sm_p)) {
    uint32_t v = pio_sm_get(_ppio, _sm_p);
    n++;
    sum += v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  uint32_t t = time_us_32();
  if (t - t0 < 1000000) return;
  t0 = t;
  if (n)
    printf("@p %lu %lu %.3f %.3f %.3f\n", (unsigned long)t, (unsigned long)n,
           sum / 8.0 / n, mn / 8.0, mx / 8.0);
  n = sum = mx = 0;
  mn = UINT32_MAX;
}

static void _command(char* line)
{
  char* arg = strtok(line, " ");
  if (!arg) return;
  if (!strcmp(arg, "k")) {
    char* keys = strtok(NULL, " ");
    char* n = strtok(NULL, " ");
    uint8_t m = 0;
    for (char* p = keys; p && *p; p++) {
      if (*p == 'l') m |= 0x80;
      else if (*p == 'd') m |= 0x40;
      else if (*p == 'u') m |= 0x20;
      else if (*p == 'r') m |= 0x10;
    }
    if (!m) {
      puts("@err usage: k <l|d|u|r...> [n]");
      return;
    }
    _press = m;
    _press_n = n ? atoi(n) : 2;
    printf("@ok k %02x %u\n", m, _press_n);
  } else if (!strcmp(arg, "idle")) {
    char* v = strtok(NULL, " ");
    _idle = !v || strcmp(v, "off");
    printf("@ok idle %s\n", _idle ? "on" : "off");
  } else if (!strcmp(arg, "sensor")) {
    char* v = strtok(NULL, " ");
    _sensor = !v || !strcmp(v, "ex") ? 2 : !strcmp(v, "text") ? 1 : 0;
    printf("@ok sensor %s\n", _sensor == 2 ? "ex" : _sensor ? "text" : "off");
  } else if (!strcmp(arg, "screen")) {
    puts("@ok screen");
  } else if (!strcmp(arg, "exbus")) {
    char* v = strtok(NULL, " ");
    if (v && !strcmp(v, "delay")) {
      char* w = strtok(NULL, " ");
      if (w) _exbus_delay = atoi(w);
    } else if (v && !strcmp(v, "sensor")) {
      char* w = strtok(NULL, " ");
      _exbus_sensor = !w || strcmp(w, "off");
      // The receiver releases the bus after its request: idle high (no
      // pull-up of its own), else our start bit has no edge
      if (_exbus_sensor) gpio_pull_up(PULSE_PIN);
      else gpio_pull_down(PULSE_PIN);
    } else if (v && !strcmp(v, "stat")) {
      printf("@ok exbus stat %ld %lu %lu\n", (long)_m_sync, (unsigned long)_m_synccyc,
             (unsigned long)(time_us_32() - _m_boot) / 1000);
      return;
    } else if (v && !strcmp(v, "shift")) {  // move the master's cycle later by <us>
      char* w = strtok(NULL, " ");
      _m_hold = w ? (uint32_t)atoi(w) % 20000 : 0;
      printf("@ok exbus shift %s\n", w ? w : "0");
      return;
    } else if (v && !strcmp(v, "master")) {
      char* w = strtok(NULL, " ");
      _m_baud = !w || !strcmp(w, "off") ? 0 : atoi(w) == 250 ? 250000 : 125000;
      char* x = strtok(NULL, " ");
      _m_echo = x && !strcmp(x, "echo");
      _exbus_baud(_m_baud ? _m_baud : EXBUS_BAUD);
      if (_m_baud) {
        _exbus_sensor = false;
        gpio_pull_up(PULSE_PIN);
        _m_t = _m_boot = time_us_32();
        _m_k = _m_low = _m_cyc = _m_ans = _m_skip = _m_n = 0;
        _m_off = false;
        _m_wait = 1;
      } else {
        gpio_pull_down(PULSE_PIN);
      }
      printf("@ok exbus master %lu\n", (unsigned long)_m_baud);
      return;
    } else if (v) {
      _exbus_all = !strcmp(v, "all");
    }
    printf("@ok exbus GP%u %u %s sensor %s delay %lu\n", PULSE_PIN, EXBUS_BAUD,
           _exbus_all ? "all" : "sec", _exbus_sensor ? "on" : "off", (unsigned long)_exbus_delay);
  } else if (!strcmp(arg, "kick")) {
    _kick();
  } else if (!strcmp(arg, "bridge")) {
    _bridge();
  } else if (!strcmp(arg, "servo")) {
    char* v = strtok(NULL, " ");
    int us = v && strcmp(v, "off") ? atoi(v) : 0;
    _servo(us);
    printf("@ok servo GP%u %d\n", JBOX_PIN, us);
  } else if (!strcmp(arg, "pulse")) {
    printf("@ok pulse GP%u\n", PULSE_PIN);
  } else {
    puts("@err commands: k <l|d|u|r...> [n], idle on|off, screen, sensor off|text|ex");
  }
}

static void _print_screen(const screen_t* s, unsigned n)
{
  char l[2][17];
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 16; j++) {
      char c = s->text[16 * i + j];
      l[i][j] = c >= 0x20 && c < 0x7F ? c : (c ? '.' : ' ');
    }
    l[i][16] = 0;
  }
  printf("@s %lu %u |%s|%s|\n", (unsigned long)s->t_us, n, l[0], l[1]);
}

int main(void)
{
  stdio_init_all();
  queue_init(&_groups, sizeof(group_t), 64);
  queue_init(&_screens, sizeof(screen_t), 64);
  _line_init();
  multicore_launch_core1(_core1);
  _pulse_init();
  _exbus_init();
  char cmd[64];
  int len = 0;
  screen_t last = {0};
  unsigned since = 0;
  for (;;) {
    group_t g;
    if (queue_try_remove(&_groups, &g) && !_servo_on) {
      char out[24 + 3 * GROUP_MAX + 16], *p = out;
      p += sprintf(p, "@g %lu ", (unsigned long)g.t_us);
      for (int i = 0; i < g.n; i++) p += sprintf(p, "%03x", g.w[i]);
      if (g.err) p += sprintf(p, " err=%u", g.err);
      puts(out);
    }
    screen_t s;
    if (queue_try_remove(&_screens, &s)) {
      since++;
      if (strcmp(s.text, last.text)) {
        _print_screen(&s, since);
        since = 0;
      }
      last = s;
    }
    _pulse_poll();
    _exbus_poll();
    _exbus_master_poll();
    _kick_poll();
    int c = getchar_timeout_us(0);
    if (c == '\r' || c == '\n') {
      cmd[len] = 0;
      if (len) {
        bool scr = !strcmp(cmd, "screen");
        _command(cmd);
        if (scr) _print_screen(&last, since);
      }
      len = 0;
    } else if (c >= 0 && len < (int)sizeof(cmd) - 1) {
      cmd[len++] = c;
    }
  }
}
