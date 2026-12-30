#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "access.h"
#include "bench.h"
#include "bench_fasst.h"
#include "bench_fhss.h"
#include "bench_jeti.h"
#include "fasst_frame.h"
#include "jeti_frame.h"
#include "tfhss.h"
#include "bench_port.h"
#include "board.h"
#include "frame.h"
#include "radio.h"
#include "sx1281.h"
#include "timer.h"
#include "uart.h"
#include "watchdog.h"

// Commands (one per line, numbers in decimal or 0x hex):
//
//   info                         @ok bench=1 sniffer=2 dev=cc2652 ... (cc2755: CC2755P10
//                                LaunchPad, platforms/cc27xx)
//   chip <cc2652|sx1281> [dbm]   radio for the PHY (applied at once and kept): the
//                                CC2652 RF core (default; the CC2755's radio on its
//                                LaunchPad, either name) or the SX1281 (MPM v2: GFSK
//                                125 kbps to 2 Mbps, TX power in dBm into the
//                                PA, default 0, max 2)
//   preset <name>                load a PHY preset (and its channel plan):
//                                nrf1m nrf2m nrf250k xn250k, CC2500 ones with
//                                their framing: frskyd frskyx frskyx2 frskyxeu
//                                frskyx2eu access hott hitec redpine
//                                redpineslow skyartec frskyv corona coronav2
//                                fdv3 ares radiolink ikea sfhss tfhss tfhssair,
//                                A7105 ones:
//                                flysky afhds2a hubsan bugs height pelikan
//                                kyosho kyoshohype wfly2 joysway, CYRF6936: dsm (data
//                                packets), dsmbind (bind packets: SDR), devo
//                                (32 chip SOP and data codes), gfsk1m (GFSK mode:
//                                PHY only, for hs6200 and rf2500), frskyl (FrSky L
//                                chip stream, prefix 4e: its first payload byte)
//   phy <rate> <dev_hz> <rx_bw> [preamble_bytes] [if_freq] [fsk]  custom PHY,
//                                2-GFSK or 2-FSK
//   pwr <word|default>           RF core TX power word (at once, SX1281: by the
//                                next preset/phy), default: RF_TX_POWER_DEFAULT
//                                (board.h)
//   syncthr <n>                  sync correlation threshold, 0 = auto: default
//                                (0x1F), strict (0x32) for weak RX sync words
//   ovr [word...]                up to 8 raw RF core override words added to
//                                the setup (register experiments), none = clear
//   sync <hex> [alt]             raw framing: sync word, 1 to 4 bytes; alt: a
//                                second RX sync word as long (RF core: either)
//   nrf <addr> [crc_bytes] [sync_bytes]  NRF24L01 framing, addr as written to
//                                TX_ADDR (LSByte first), 3 to 5 bytes, crc 0..2
//                                (default 2), address bytes used as sync word 2..4
//                                (default 4)
//   xn <crc> <scramble> <250k> [force_nrf] [enhanced]  XN297 framing and PHY
//                                (force_nrf: ignored, for MULTI-Module scripts)
//   xaddr <hex>                  XN297 address (as for XN297_SetTXAddr), 3..5 bytes
//   prefix [hex]                 known first payload bytes (none to clear): the RX
//                                sync word moves into them, see frame.h
//   cc2500 <sync> [crc] [var] [white] [fec] [msk]  CC2500 framing: sync word
//                                SYNC1 SYNC0 (twice for SYNC_MODE 3), CC2500 CRC
//                                (default 1, 2 = CC2400_EN), variable length
//                                (default 1): the
//                                payload starts with the length byte, as the
//                                CC2500 FIFO content. PN9 whitening, FEC, MSK
//                                bit inversion (default 0)
//   a7105 <id> [crc] [fec]       A7105 framing: ID (2 or 4 bytes, as given to
//                                A7105_WriteID), CRC (default 1), FEC (default 0)
//   cyrf <sop> <data_code> [seed] [crc] [len] [sdr] [data_chips] [invert]  CYRF6936
//                                framing: SOP code (8 bytes, 4 = 32 chip SOP,
//                                0 = no SOP) and data codes (16 bytes, SDR: 8)
//                                as given to CYRF_ConfigSOPCode() /
//                                CYRF_ConfigDataCode(), CRC seed (default 0),
//                                CRC16 (default 1), length field (default 1),
//                                SDR instead of 8DR (default 0), data code
//                                length 32 or 64 (default), all chips inverted
//                                (TX_INV, default 0). 8DR needs the SOP code,
//                                SDR 64 chips
//   hs6200 <addr> [crc] [scramble]  HS6200 framing (E01X): addr as given to
//                                HS6200_SetTXAddr(), 3 to 5 bytes, CRC and
//                                scrambling (default 1), no ack bit set
//   rf2500 <addr> [scramble] [crc]  RF2500 framing (E129: scrambled, 16 or 19
//                                bytes, E010R5: not): addr as given to
//                                RF2500_SetTXAddr(), 4 bytes, CRC (default 1)
//   esb <0|1> [dpl] [noack]      NRF Enhanced ShockBurst: packet control field, as
//                                sent by the nRF24L01+ with EN_AA or DYNPD set
//   ack <0|1> [retries] [window_us] [ack_max_len]  wait for an acknowledgment
//                                after each packet, as the nRF24L01+ with EN_AA:
//                                RX window after each TX, retransmissions
//   ch <n>                       channel: base + n * spacing of the channel plan
//                                (NRF: 2400 + n MHz)
//   chplan <base_hz> <spacing_hz>  channel plan (CC2500: FREQ and CHANSPC)
//   trim <khz>                   frequency correction added to ch and freq, signed
//                                (crystal offsets: the MULTI-Module CC2500 option)
//   peek <addr> [n] / poke <addr> <val>  read / write 32 bit words
//   autotrim [off | <offset_khz>]  trim follows the senders received: our
//                                frequency at theirs + offset_khz (default 0),
//                                from the modem's estimate (@rx foff=)
//   freq <khz>                   frequency in kHz
//   tx <hex>                     send one packet
//   txraw <hex>                  send air bytes as given after the sync word, no
//                                framing, up to 640 (802.15.4 spread in software)
//   txrxraw <rx_len> <window_us> <hex>  txraw, then receive one packet of rx_len
//                                air bytes for window_us (the RX sync word):
//                                @raw, or @noreply
//   txp <period_us> <count> <hex>  send periodically, count 0 = forever
//   seq <idx>                    8 bit counter at byte idx for txp, 255 = off
//   rx <len> [fixed]             receive continuously, len = payload size
//                                (length field: maximum size). With a length
//                                field (NRF dynamic payload, XN297 enhanced,
//                                CC2500 variable length), the RF core ends
//                                each packet at its length; fixed: receive
//                                the maximum length instead
//   rxraw <len> [dbm]            receive continuously, len air bytes after the
//                                sync word, no framing: @raw; with dbm, each
//                                capture waits for the RSSI at or above -dbm
//                                (RF core carrier sense, CC26xx): with a short
//                                sync word (1 byte) a capture started by energy,
//                                nothing assumed about the framing
//   rssitrace [ms] [dbm] [gap_us]  bursts at or above -dbm (default 70) on the
//                                current channel for ms (default 1000):
//                                @burst <us> <len_us> max=<dBm> (gaps up to
//                                gap_us, default 30, merged; us from t0= in
//                                the @ok, micros() as @rx / @raw), then @end
//                                rssitrace
//   fhtab <n>                    hop table of n hops (1..64), all unknown, no
//                                candidate codes
//   fhhop <i> <ch> [code hex]    hop i: bench dsm channel (2401 + ch MHz) and
//                                its 64-chip code (8 bytes as DSM_pncodes),
//                                none: searched by fhrx among the candidates
//   fhcand <i> <code hex>        candidate code i (0..47) for that search
//   fhrx [secs] [period_ns] [frame_bits] [start] [raw]  follower of a
//                                preamble-less 64-chip DSSS hopper (Sanwa
//                                FHSS-1) over the table, blocking: @fh lines
//                                (bench_fhss.h); raw 1: the hops without a
//                                code from raw captures (@fhraw), no search
//   fhgap <mode> [ms] [dbm] [...]  gap survey of the next fhrx runs (bench_fhss.h):
//                                0 off, 1 [first] [last]: RSSI sweeps (@fhgs), 2
//                                <ch>...: raw captures (@fhgraw), for ms (default
//                                700) once 2 coded hops in a row are missed
//   fhtx [secs] [period_ns] [header] [sweep] [E A T R 5 6 7 8]
//                                FHSS-1 transmitter on that table (Sanwa
//                                frames, bench_fhss.h), blocking
//   fhbind <secs> <on_ms> <every_ms> <packet: 11 bytes hex>  bind bursts in the
//                                first secs of the next fhtx runs (0: none; fhtab
//                                clears it)
//   fhprobe <n> <hop> <reps> <lead_ms> <silent> <pad>  the next fhtx runs send
//                                fhcand's codes 0..n-1 on that hop (bench_fhss.h:
//                                does a receiver take them?), 0: off (fhtab too)
//   rssiscan [first] [last] [ms] [dbm]  RSSI survey on the current PHY and channel
//                                plan, channels first..last (default 0..83), ms
//                                each (default 200): @rssi <ch> <MHz>
//                                busy=<windows at or above -dbm (default 70)>/<128
//                                us windows> max=<dBm>, then @end rssiscan (systems
//                                not known yet: which channels, how busy)
//   stop                         stop the current job
//   hang                         spin without feeding the watchdog (its test:
//                                "# mpm-v2 bench ready reset=system" a few
//                                seconds later where there is one, CC26xx)
//   sched <period_us> [n]        alarm chain on absolute deadlines (previous +
//                                period, timer_set_alarm()), n alarms (default
//                                100): @timing sched_late, callback start after
//                                its deadline. An rx job goes on meanwhile
//   timing [n] [len] [lead]      RF core latencies on the current PHY, framing
//                                and channel, n runs each (default 20), len
//                                byte payloads (default 16): @timing <what> n= min=
//                                avg= max= (us), @edges <what>: the PA (and
//                                LaunchPad: LNA) enable edges of the first run;
//                                lead: the RX then TX-at-a-time cases, us
//                                (default 400)
//
// Events: @rx <time_us> <ch> <hex> [crc=ok|bad] rssi=<dBm> [foff=<khz>] [pid=<n>]
//           time_us: when the sync word was found (CC2652: RF core timer)
//           foff: sender's carrier above ours, estimate
//         @raw <time_us> <ch> <hex> rssi=<dBm> (rxraw)
//         @trim <khz> (autotrim changed the trim)
//         @ack <time_us> <ch> <hex> tries=<n> rssi=<dBm> (ack payloads)
//         @ev txdone <n>

#define BENCH_BAUDRATE 921600
#define BENCH_WATCHDOG_MS 2000
#define LINE_MAX_LEN 1400  // txraw: up to 640 bytes in hex
#define SEQ_OFF 255
// TI specifies 2360 to 2500 MHz, Redpine hops up to 2502 MHz
#define FREQ_MAX_KHZ 2510000

typedef enum { JOB_IDLE, JOB_TXP, JOB_RX } job_t;

static char _line[LINE_MAX_LEN + 1];
static uint32_t _line_len;

static radio_phy_t _phy;
static char _phy_name[16] = "none";
static bool _phy_ok;
static uint16_t _tx_power = RF_TX_POWER_DEFAULT;
static uint8_t _sync_threshold;
static bool _sx;  // chip sx1281
static int8_t _sx_dbm = SX1281_TX_DBM_DEFAULT;
#define SYNC_THRESHOLD_STRICT 0x32

static uint32_t _freq_khz = 2440000;
static int _channel = 40;
static uint32_t _ch_base_hz = 2400000000;
static uint32_t _ch_spacing_hz = 1000000;
static int32_t _trim_khz;
// autotrim: mean of AUTOTRIM_PACKETS estimates, applied when it is
// AUTOTRIM_MIN_KHZ off (estimate steps of 0.5 to 4 kHz, noise of about 2).
// Scale errors of the estimate (+-20%) only add a step or two
#define AUTOTRIM_PACKETS 8
#define AUTOTRIM_MIN_KHZ 5
#define TRIM_MAX_KHZ 500
static bool _autotrim;
static int32_t _autotrim_offset;
static int32_t _autotrim_sum;
static uint8_t _autotrim_n;

// TI default sync word
static frame_t _frame = {
    .type = FRAME_RAW,
    .addr = {0x93, 0x0B, 0x51, 0xDE},
    .addr_len = 4,
};
static bool _frame_ok;

static job_t _job;
static uint8_t _tx_buf[FRAME_PAYLOAD_MAX];
static uint8_t _raw_buf[640];  // txraw: air bytes after the sync word, no framing
static uint8_t _tx_len;
static uint32_t _tx_period;
static uint32_t _tx_count;
static uint32_t _tx_next;
static uint32_t _tx_late_max;  // us, worst txp packet start after its slot
static uint8_t _seq_idx = SEQ_OFF;
static uint8_t _seq;
static uint8_t _rx_len;
static bool _rx_fixed;  // the maximum length even with a length field
static uint16_t _rx_raw;  // rxraw: air bytes after the sync word, printed as received
static int8_t _rx_raw_min = RADIO_RSSI_NONE;  // rxraw: carrier sense level, NONE = off
static uint32_t _raw_sync_alt;                // raw framing: second RX sync word, 0 = none

static uint32_t _stat_tx;
static uint32_t _stat_rx;
static uint32_t _stat_err;

// RF activity LED (bench_port_led()): each packet sent or received lights it
// for LED_HOLD_US, so that a packet stream looks steady and a single packet
// still shows
#define LED_HOLD_US 20000

static bench_led_t _led_state;
static uint32_t _led_until;

static void _led_event(bench_led_t state)
{
  _led_until = micros() + LED_HOLD_US;
  if (state == _led_state) return;
  _led_state = state;
  bench_port_led(state);
}

static void _led_poll()
{
  if (_led_state == BENCH_LED_IDLE || micros_before(_led_until)) return;
  _led_state = BENCH_LED_IDLE;
  bench_port_led(BENCH_LED_IDLE);
}

// Acknowledgments (ESB): same framing as the data, empty or with a payload
// (dynamic payload length only). As the nRF24L01+, any valid ack is accepted:
// its packet id is not checked (it differs on acks of retransmissions).
static bool _ack_on;
static uint8_t _ack_retries = 3;
static uint32_t _ack_window = 500;
static uint8_t _ack_max_len = FRAME_NRF_PAYLOAD_MAX;
static frame_t _ack_frame;
static uint32_t _stat_acked;
static uint32_t _stat_retries;

static const char* const _frame_names[] = {"raw",  "nrf",    "xn297",  "cc2500", "a7105",
                                           "cyrf", "hs6200", "rf2500", "frskyl"};

//
// Output
//

static void _print(const char* str) { uart_print(UART0, str); }

static void _printf(const char* fmt, ...)
{
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  _print(buf);
}

static void _print_hex(const uint8_t* data, uint32_t len)
{
  static const char digits[] = "0123456789abcdef";
  for (uint32_t i = 0; i < len; i++) {
    uart_put_char_blocking(UART0, digits[data[i] >> 4]);
    uart_put_char_blocking(UART0, digits[data[i] & 0xF]);
  }
}

//
// Argument parsing
//

static char* _next_arg(char** args)
{
  char* p = *args;
  while (*p == ' ' || *p == '\t') p++;
  if (!*p) return NULL;

  char* start = p;
  while (*p && *p != ' ' && *p != '\t') p++;
  if (*p) *p++ = 0;
  *args = p;
  return start;
}

static bool _number(char** args, uint32_t* value)
{
  char* arg = _next_arg(args);
  if (!arg) return false;

  char* end;
  *value = strtoul(arg, &end, 0);
  return *end == 0;
}

static uint32_t _number_or(char** args, uint32_t def)
{
  uint32_t value;
  return _number(args, &value) ? value : def;
}

static int _hex_digit(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Rest of the line as bytes: "0a1b", "0a 1b" or "0x0a 0x1b". Returns -1 on error.
static int _hex(char* args, uint8_t* buf, uint32_t size)
{
  uint32_t len = 0;
  char* arg;
  while ((arg = _next_arg(&args))) {
    if (arg[0] == '0' && (arg[1] == 'x' || arg[1] == 'X')) arg += 2;
    uint32_t n = strlen(arg);
    if (n == 0 || n & 1) return -1;
    for (uint32_t i = 0; i < n; i += 2) {
      int hi = _hex_digit(arg[i]);
      int lo = _hex_digit(arg[i + 1]);
      if (hi < 0 || lo < 0 || len >= size) return -1;
      buf[len++] = (hi << 4) | lo;
    }
  }
  return len;
}

//
// Radio helpers
//

static void _set_sync_word()
{
  if (_sx) {
    sx1281_set_sync_word(frame_tx_sync(&_frame), frame_rx_sync(&_frame));
    return;
  }
  radio_set_sync_word(frame_tx_sync(&_frame), frame_rx_sync(&_frame));
  radio_set_rx_sync_alt(_frame.type == FRAME_RAW && _raw_sync_alt ? _raw_sync_alt
                                                                   : frame_rx_sync_alt(&_frame));
}

static radio_status_t _radio_init()
{
  if (_sx) {
    radio_off();
    return sx1281_init(&_phy, _sx_dbm);
  }
  sx1281_off();
  return radio_init(&_phy);
}

static radio_status_t _radio_set_frequency(uint32_t khz)
{
  return _sx ? sx1281_set_frequency(khz) : radio_set_frequency(khz);
}

static radio_status_t _radio_send(const uint8_t* data, uint16_t len)
{
  return _sx ? sx1281_send(data, len) : radio_send(data, len);
}

static radio_status_t _radio_rx_start(uint16_t len)
{
  return _sx ? sx1281_rx_start(len) : radio_rx_start(len);
}

static void _radio_rx_stop()
{
  if (_sx) sx1281_rx_stop();
  else radio_rx_stop();
}

static bool _radio_receive(radio_packet_t* pkt)
{
  return _sx ? sx1281_receive(pkt) : radio_receive(pkt);
}

static bool _apply_phy()
{
  _phy.sync_bits = frame_sync_bits(&_frame);
  _phy.tx_power = _tx_power;
  // Measured at 1 Mbps: 0x32 instead of 0x1F gets address 6565656565 from 50%
  // to 100%. Its sensitivity cost is not measured: only used when needed.
  _phy.sync_threshold = _sync_threshold ? _sync_threshold
                        : frame_rx_sync_weak(&_frame) ? SYNC_THRESHOLD_STRICT : 0;
  _phy_ok = _radio_init() == RADIO_OK &&
            _radio_set_frequency(_freq_khz + _trim_khz) == RADIO_OK;
  _set_sync_word();
  return _phy_ok;
}

static void _report_radio_error(const char* what)
{
  _printf("@err %s status=0x%04x\r\n", what, _sx ? sx1281_last_status() : radio_last_status());
}

static void _job_stop()
{
  if (_job == JOB_RX) _radio_rx_stop();
  _job = JOB_IDLE;
}

// Applies a framing change: the sync word size is part of the PHY setup
static bool _apply_frame()
{
  _job_stop();
  _frame_ok = frame_init(&_frame);
  if (!_frame_ok) return false;
  _ack_frame = _frame;
  _ack_on = _ack_on && _frame.type == FRAME_NRF && _frame.esb && frame_init(&_ack_frame);
  if (_phy_ok && !_apply_phy()) {
    _report_radio_error("radio init");
    return false;
  }
  return true;
}

typedef struct {
  bool acked;
  uint8_t tries;
  radio_packet_t pkt;
  uint8_t payload[FRAME_PAYLOAD_MAX];
  uint8_t len;
  uint16_t pcf;
} ack_t;

// Sends and waits for the ack, up to 1 + _ack_retries times
static radio_status_t _send_acked(const uint8_t* air, uint16_t n, ack_t* ack)
{
  uint8_t max_len = _ack_frame.dpl ? _ack_max_len : 0;
  uint16_t rx_len = frame_rx_len(&_ack_frame, max_len);
  for (ack->tries = 1; ack->tries <= 1 + _ack_retries; ack->tries++) {
    uint32_t sync = frame_rx_sync(&_ack_frame);
    radio_status_t st = _sx ? sx1281_send_rx(air, n, sync, rx_len, _ack_window, &ack->pkt)
                            : radio_send_rx(air, n, sync, rx_len, _ack_window, &ack->pkt);
    if (st == RADIO_NO_PACKET) continue;
    if (st != RADIO_OK) return st;
    if (frame_decode_pcf(&_ack_frame, ack->pkt.data, ack->pkt.len, max_len, ack->payload,
                         &ack->len, &ack->pcf) == FRAME_OK) {
      ack->acked = true;
      return RADIO_OK;
    }
  }
  ack->tries--;
  return RADIO_OK;
}

static bool _send_packet(const uint8_t* payload, uint8_t len, ack_t* ack)
{
  uint8_t air[RADIO_MAX_PKT_LEN];
  uint16_t n = frame_tx_data(&_frame, payload, len, air);
  radio_status_t st = RADIO_ERR_PARAM;
  if (n) st = _ack_on ? _send_acked(air, n, ack) : _radio_send(air, n);
  if (st != RADIO_OK) {
    _stat_err++;
    return false;
  }
  _stat_tx++;
  _led_event(BENCH_LED_TX);
  if (_ack_on) {
    _stat_retries += ack->tries - 1;
    if (ack->acked) _stat_acked++;
  }
  return true;
}

// Returns true if the frame is valid (CRC). channel: the one it came on
static bool _report_packet_on(const radio_packet_t* pkt, int channel)
{
  if (_rx_raw) {
    _led_event(BENCH_LED_RX);
    _printf("@raw %lu %d ", pkt->timestamp_us, channel);
    // A line of 1000 characters blocks some 11 ms: keep a long RX drained
    // in between (CC27xx FIFO)
    for (uint16_t i = 0; i < pkt->len; i += 32) {
      _print_hex(pkt->data + i, pkt->len - i < 32 ? pkt->len - i : 32);
      if (!_sx) radio_poll();
    }
    _printf(" rssi=%d\r\n", pkt->rssi);
    return false;
  }
  uint8_t payload[FRAME_PAYLOAD_MAX];
  uint8_t len;
  uint16_t pcf;
  frame_result_t res =
      frame_decode_pcf(&_frame, pkt->data, pkt->len, _rx_len, payload, &len, &pcf);

  _led_event(_frame.crc_len && res != FRAME_OK ? BENCH_LED_RX_BAD : BENCH_LED_RX);
  _printf("@rx %lu %d ", pkt->timestamp_us, channel);
  _print_hex(payload, len);
  if (_frame.crc_len) _printf(" crc=%s", res == FRAME_OK ? "ok" : "bad");
  _printf(" rssi=%d", pkt->rssi);
  if (pkt->freq_offset != RADIO_FREQ_OFFSET_NONE) _printf(" foff=%d", pkt->freq_offset);
  if ((_frame.type == FRAME_NRF && _frame.esb) || _frame.type == FRAME_HS6200)
    _printf(" pid=%u", (pcf >> 1) & 3);
  _print("\r\n");
  return res == FRAME_OK;
}

static bool _report_packet(const radio_packet_t* pkt) { return _report_packet_on(pkt, _channel); }

static void _report_ack(const ack_t* ack)
{
  _printf("@ack %lu %d ", ack->pkt.timestamp_us, _channel);
  _print_hex(ack->payload, ack->len);
  _printf(" tries=%u rssi=%d\r\n", ack->tries, ack->pkt.rssi);
}

static uint16_t _rx_var_len(const uint8_t* data, uint16_t n, void* ctx)
{
  (void)ctx;
  return frame_rx_var_len(&_frame, _rx_len, data, n);
}

static bool _rx_start()
{
  if (_rx_raw && _rx_raw_min != RADIO_RSSI_NONE)
    return !_sx && radio_rx_start_cs(_rx_raw, _rx_raw_min) == RADIO_OK;
  if (_rx_raw) return _radio_rx_start(_rx_raw) == RADIO_OK;
  uint8_t hdr_len = frame_rx_hdr_len(&_frame);
  uint16_t max_len = frame_rx_len(&_frame, _rx_len);
  if (!_sx && !_rx_fixed && hdr_len)
    return radio_rx_start_var(hdr_len, max_len, _rx_var_len, 0) == RADIO_OK;
  return _radio_rx_start(max_len) == RADIO_OK;
}

//
// Timing: RF core latencies, from its PA and LNA enable outputs. Their edges
// are timestamped in the board's interrupt (bench_port.h, get_ticks(), 48
// MHz): the CPU may be waiting in a radio call then
//

#define TIMING_EDGES 16
#define TIMING_NONE 0  // no edge found

typedef struct {
  uint32_t ticks;
  uint8_t signal;  // BENCH_EDGE_PA, BENCH_EDGE_LNA
  uint8_t level;
} edge_t;

static volatile edge_t _edges[TIMING_EDGES];
static volatile uint8_t _n_edges;

void bench_edge(uint32_t ticks, uint8_t signal, uint8_t level)
{
  if (_n_edges < TIMING_EDGES) _edges[_n_edges++] = (edge_t){ticks, signal, level};
}

static void _edges_clear()
{
  _n_edges = 0;
  bench_port_timing_mark();
}

// First edge of signal to level at or after ticks, TIMING_NONE if none
static uint32_t _edge(uint8_t signal, uint8_t level, uint32_t after)
{
  for (uint8_t i = 0; i < _n_edges; i++)
    if (_edges[i].signal == signal && _edges[i].level == level &&
        _timer_diff(_edges[i].ticks, after) >= 0)
      return _edges[i].ticks;
  return TIMING_NONE;
}

typedef struct {
  const char* name;
  uint32_t n, missed;
  int32_t min, max;  // ticks
  int64_t sum;
} tstat_t;

static void _tstat_add(tstat_t* s, uint32_t from, uint32_t to)
{
  watchdog_feed();  // timing: up to 1000 rounds a measurement
  if (from == TIMING_NONE || to == TIMING_NONE) {
    s->missed++;
    return;
  }
  int32_t d = _timer_diff(to, from);
  if (!s->n || d < s->min) s->min = d;
  if (!s->n || d > s->max) s->max = d;
  s->sum += d;
  s->n++;
}

// us with one decimal
static void _print_ticks(const char* name, int32_t ticks)
{
  int32_t t10 = ticks * 10 / 48;
  _printf(" %s=%s%ld.%ld", name, t10 < 0 ? "-" : "", labs(t10) / 10, labs(t10) % 10);
}

// The edges since t0 (first iteration of a measurement): pa+124.1 = PA
// enable rising 124.1 us after t0
static void _print_edges(const char* name, uint32_t t0)
{
  _printf("@edges %s", name);
  for (uint8_t i = 0; i < _n_edges; i++) {
    uint32_t t10 = _timer_diff(_edges[i].ticks, t0) * 10 / 48;
    _printf(" %s%c%lu.%lu", _edges[i].signal == BENCH_EDGE_PA ? "pa" : "lna",
            _edges[i].level ? '+' : '-', t10 / 10, t10 % 10);
  }
  _print("\r\n");
}

static void _tstat_print(const tstat_t* s)
{
  _printf("@timing %s n=%lu", s->name, s->n);
  if (s->n) {
    _print_ticks("min", s->min);
    _print_ticks("avg", (int32_t)(s->sum / (int64_t)s->n));
    _print_ticks("max", s->max);
  }
  if (s->missed) _printf(" missed=%lu", s->missed);
  _print("\r\n");
}

//
// Scheduler: timer_set_alarm() chained on absolute deadlines, as the MPM
// protocol callbacks (each returns the delay to the next)
//

static void _run_rx();

static uint32_t _sched_at;      // ticks
static uint32_t _sched_period;  // ticks
static volatile uint32_t _sched_left;
static tstat_t _sched_late;

static void _sched_alarm()
{
  _tstat_add(&_sched_late, _sched_at, get_ticks());
  if (--_sched_left == 0) return;
  _sched_at += _sched_period;
  timer_set_alarm(_sched_at, _sched_alarm);
}

static void _cmd_sched(char* args)
{
  uint32_t period, n = 100;
  if (!_number(&args, &period) || period < 10 || period > 10000000) {
    _print("@err usage: sched <period_us> [n]\r\n");
    return;
  }
  _number(&args, &n);
  if (n == 0) n = 1;

  _sched_late = (tstat_t){"sched_late"};
  _sched_period = us2ticks(period);
  _sched_left = n;
  _sched_at = get_ticks() + _sched_period;
  timer_set_alarm(_sched_at, _sched_alarm);
  uint32_t timeout = millis() + (uint32_t)((uint64_t)n * period / 1000) + 1000;
  while (_sched_left && millis_before(timeout)) {
    watchdog_feed();
    if (_job == JOB_RX) _run_rx();
  }
  timer_cancel_alarm();
  _tstat_print(&_sched_late);
  _printf("@ok sched period=%lu n=%lu left=%lu\r\n", period, n, _sched_left);
}

//
// Commands
//

static bool _need_phy()
{
  if (!_phy_ok) _print("@err no phy: use preset or phy first\r\n");
  if (_phy_ok && !_frame_ok) _print("@err framing not configured (address?)\r\n");
  return _phy_ok && _frame_ok;
}

static void _print_chip()
{
  _printf("chip=%s", _sx ? "sx1281" : bench_port_dev);
  if (_sx && _phy_ok) {
    const sx1281_mod_t* m = sx1281_mod();
    _printf(" dbm=%d sx_rate=%lu sx_bw=%lu sx_dev=%lu sx_bt=%s", _sx_dbm, m->rate, m->bw, m->dev,
            m->bt ? "0.5" : "off");
  }
}

// Raised when the sniffer page needs the new behaviour of a command (its
// "sniffer=" check): 2 = tfhssrx retunes before printing (SR's 1.2 ms frames),
// 3 = tfhssrx air (T-FHSS Air), 4 = tfhssrx follows a Surface bind, 5 = and
// hears its reply on the next list channel, 6 = rssiscan (Sanwa survey), 7 = rxraw
// carrier sense level, rssitrace, sync alt word (preamble-less WirelessUSB LS/LR),
// 8 = rxraw up to 1400 bytes (CC2652), rssitrace t0=, 9 = watchdog (CC26xx),
// "# mpm-v2 bench ready reset=<reason>" after a reset, 10 = fhrx follower
// with code search (fhtab, fhhop, fhcand: Sanwa FHSS-1), 11 = fhtx sends
// real FHSS-1 frames (32-bit header, values, sweep), 12 = fhrx raw: codes
// of the hops without one from raw captures (@fhraw), 13 = fhgap: RSSI
// sweeps / raw captures while fhrx's transmitter leaves its hops (Sanwa bind),
// 14 = fhbind: fhtx sends the bind packet (Sanwa FHSS-1), 15 = fhprobe: fhtx
// tries other codes on one hop
#define BENCH_SNIFFER_VERSION 15

static void _cmd_info()
{
  _printf("@ok bench=1 sniffer=%d dev=%s phy=%s rate=%lu dev_hz=%lu rx_bw=%u fsk=%d ch=%d freq=%lu "
          "chplan=%lu/%lu framing=%s esb=%d ack=%d pwr=0x%04x trim=%ld autotrim=%s hposc=%d ",
          BENCH_SNIFFER_VERSION, bench_port_dev, _phy_name, _phy.symbol_rate, _phy.deviation, _phy.rx_bw, _phy.fsk,
          _channel, _freq_khz, _ch_base_hz, _ch_spacing_hz, _frame_names[_frame.type],
          _frame.type == FRAME_NRF && _frame.esb, _ack_on, _tx_power, _trim_khz,
          _autotrim ? "on" : "off", radio_hposc_offset());
  _print_chip();
  _print("\r\n");
}

// Switches the radio, applied at once if a PHY is set up
static void _cmd_chip(char* args)
{
  char* name = _next_arg(&args);
  bool sx = name && !strcmp(name, "sx1281");
  uint32_t dbm = _number_or(&args, SX1281_TX_DBM_DEFAULT);
  if (!name || (!sx && strcmp(name, "cc2652") && strcmp(name, bench_port_dev)) ||
      (int32_t)dbm < -18 || (int32_t)dbm > SX1281_TX_DBM_MAX) {
    _printf("@err usage: chip <cc2652|sx1281> [dbm -18..%d]\r\n", SX1281_TX_DBM_MAX);
    return;
  }
  _job_stop();
  _sx = sx;
  _sx_dbm = (int32_t)dbm;
  if (_phy_ok && !_apply_phy()) {
    _report_radio_error("radio init");
    return;
  }
  _print("@ok ");
  _print_chip();
  _print("\r\n");
}

// PHY presets. nRF24L01: 160 kHz deviation at 250k/1M, 320 kHz at 2M. XN297 at
// 250 kbps: as the MULTI-Module CC2500 emulation (127 kHz). CC2500 ones: the
// MULTI-Module register settings (26 MHz crystal), with their channel plan
// (FREQ, CHANSPC) and framing (SYNC_MODE, CRC_EN, LENGTH_CONFIG).
typedef struct {
  const char* name;
  uint32_t rate;
  uint32_t deviation;
  uint8_t rx_bw;
  bool fsk;
  uint32_t ch_base_hz;
  uint32_t ch_spacing_hz;
  uint8_t sync_len;  // CC2500 framing: 2, 4 = sync word sent twice, A7105: ID
                     // length, 0 = keep the framing
  uint8_t cc2500;    // CC2500 / A7105 framing options, CC_*
  uint8_t preamble;  // preamble bytes, 0 = 4
  uint32_t sync;     // CC2500 SYNC1 SYNC0, 0 = 0xD391. A7105: ID
  bool ble_2m;       // RF core Bluetooth LE 2M PHY (radio_phy_t)
} preset_t;

#define CC_CRC 0x01
#define CC_VAR 0x02    // variable length
#define CC_WHITE 0x04  // whitening
#define CC_FEC 0x08
#define CC_MSK 0x10    // MSK: bits inverted
#define CC_CRC2400 0x20  // CRC_EN with CC2400_EN
#define CC_A7105 0x40    // A7105 framing (CC_CRC, CC_FEC)
#define CC_CYRF 0x80     // CYRF6936 framing (CC_CRC, CC_VAR), CC_FEC: SDR without SOP
#define CC_SOP32 CC_WHITE  // CYRF6936: 32 chip SOP code
#define CC_DATA32 CC_MSK   // CYRF6936: 32 chip data codes

#define NRF_CH_BASE 2400000000
#define NRF_CH_SPACING 1000000
#define FRSKY_CH_BASE 2403999848  // FREQ 0x5C7627
#define FRSKY_CH_SPACING 299927   // CHANSPC 0x7A, E=3
#define A7105_CH_BASE 2400000000
#define A7105_CH_SPACING 500000   // PLL_II CHR 0xF
#define CYRF_CH_BASE 2401000000   // measured: CHANNEL n at 2401 + n MHz
#define CYRF_CH_SPACING 1000000

// DSM codes of PN row 0, SOP column 0 (MULTI-Module DSM_set_sop_data_crc())
static const uint8_t _dsm_sop_code[8] = {0x03, 0xBC, 0x6E, 0x8A, 0xEF, 0xBD, 0xFE, 0xF8};
static const uint8_t _dsm_data_code[16] = {0x40, 0xBA, 0x97, 0xD5, 0x86, 0x4F, 0xCC, 0xD1,
                                           0xD7, 0xA1, 0x54, 0xB1, 0x5E, 0x89, 0xAE, 0x86};
// DSM bind packets: data code of PN row 0, column 8 (DSM_initialize_bind_phase())
#define DSM_BIND_CODE (_dsm_data_code + 8)
// Devo bind: SOP code DEVO_j6pro_sopcodes[0], the CYRF6936 default data codes
// (measured: Devo doesn't set them)
static const uint8_t _devo_sop_code[8] = {0x3C, 0x37, 0xCC, 0x91, 0xE2, 0xF8, 0xCC, 0x91};
static const uint8_t _cyrf_default_code[16] = {0x6F, 0xBE, 0x32, 0x01, 0xDB, 0xF1, 0x2B, 0x01,
                                               0xE3, 0x5C, 0xFA, 0x02, 0x97, 0x93, 0xF9, 0x02};

static const preset_t _presets[] = {
    {"nrf1m", 1000000, 160000, 97, false, NRF_CH_BASE, NRF_CH_SPACING},     // 1399 kHz
    {"nrf2m", 2000000, 320000, 100, false, NRF_CH_BASE, NRF_CH_SPACING},    // 2458 kHz
    // 2 Mbps on the Bluetooth LE 2M PHY (500 kHz deviation): the RF core
    // receives it, unlike its proprietary 2 Mbps PHY
    {"nrf2mble", 2000000, 500000, 100, false, NRF_CH_BASE, NRF_CH_SPACING, 0, 0, 0, 0, true},
    {"nrf250k", 250000, 160000, 94, false, NRF_CH_BASE, NRF_CH_SPACING},    // 882 kHz
    {"xn250k", 250000, 127000, 94, false, NRF_CH_BASE, NRF_CH_SPACING},     // 882 kHz
    // FrSky D: 31.04 kbps GFSK, 31.7 kHz deviation, CRC, sync 15/16
    {"frskyd", 31044, 31750, 85, false, FRSKY_CH_BASE, FRSKY_CH_SPACING, 2, CC_CRC | CC_VAR},  // 175 kHz
    // FrSky X (D16 v1): 70.0 kbps GFSK, 57.1 kHz deviation, sync 30/32, no CRC
    {"frskyx", 70023, 57000, 87, false, FRSKY_CH_BASE, FRSKY_CH_SPACING, 4, CC_VAR},  // 265 kHz
    // FrSky X v2: 77.0 kbps, CRC
    {"frskyx2", 76965, 57000, 87, false, FRSKY_CH_BASE, FRSKY_CH_SPACING, 4, CC_CRC | CC_VAR},
    // FrSky X LBT (EU): 100 kbps 2-FSK, 69.8 kHz deviation, 2405 MHz base. X v2
    // LBT: the same with CRC
    {"frskyxeu", 99976, 69750, 88, true, 2405000000, FRSKY_CH_SPACING, 4, CC_VAR},  // 307 kHz
    {"frskyx2eu", 99976, 69750, 88, true, 2405000000, FRSKY_CH_SPACING, 4, CC_CRC | CC_VAR},
    // FrSky ACCESS (access.h): 125 kbps 2-FSK, 69.8 kHz deviation (UNI ACCESS's
    // CC2500 setup: MDMCFG4/3 6C/3B, DEVIATN 53), sync D391 30/32, length,
    // CRC; the ISRM's plan, 2403.97 MHz + n x 300 kHz. Telemetry: cc2500 89cb89cb
    {"access", 124969, 69824, 89, true, ACCESS_CH_BASE_HZ, ACCESS_CH_SPACING_HZ, 4,
     CC_CRC | CC_VAR},  // 350 kHz
    // HoTT: 250 kbps MSK (as 2-FSK, 62.5 kHz), fixed length, CRC, whitening, FEC.
    // ch = CC2500 CHANNR ((hop + 1) * 3)
    {"hott", 249939, 62500, 91, true, 2403012390, 338013, 4,
     CC_CRC | CC_WHITE | CC_FEC | CC_MSK},  // 530 kHz
    // MSK with a partial phase step (DEVIATN M < 7: Hitec, Redpine, Skyartec)
    // as 2-FSK: the CC2500 wants more than the MSK deviation (rate / 4, Hitec:
    // 99.5%, 0.2 x rate: 71%, 0.3 to 0.64 x rate: 100%), the CC2652 receiver
    // less than 0.4 x rate (Skyartec), with a 350 kHz filter: 0.32 x rate.
    // Hitec: 250 kbps MSK (2/8 phase step), 24 byte preamble, length, CRC,
    // whitening. Data packets: sync word from the ID (cc2500 command)
    {"hitec", 249939, 80000, 89, true, 2405599854, FRSKY_CH_SPACING, 4,
     CC_CRC | CC_VAR | CC_WHITE | CC_MSK, 24},  // 350 kHz
    // Redpine fast: 250 kbps MSK (1/8 phase step), length, CRC. Slow: 10 kbps
    // 2-FSK, 38 kHz deviation, other channel spacing
    {"redpine", 249939, 80000, 89, true, 2432999908, 271362, 4, CC_CRC | CC_VAR | CC_MSK},
    {"redpineslow", 9993, 38000, 85, true, 2432999908, 199951, 4, CC_CRC | CC_VAR},
    // Skyartec: 229 kbps MSK (1/8 phase step), length, CRC. Sync word: 7d7d
    // to bind, from the ID for data (cc2500 command)
    {"skyartec", 228516, 75000, 89, true, 2432999908, 199951, 4, CC_CRC | CC_VAR | CC_MSK, 0,
     0x7D7D},
    // FrSky V8: 27 kbps GFSK, 28.6 kHz deviation, 32 bit sync, length, CRC
    {"frskyv", 26978, 28500, 85, false, 2400999786, FRSKY_CH_SPACING, 4, CC_CRC | CC_VAR},
    // Corona V1 / V2 / Flydream V3: 100 kbps 2-FSK, length, CRC
    {"corona", 99976, 47500, 88, true, 2399999634, 399902, 4, CC_CRC | CC_VAR},
    {"coronav2", 99976, 50750, 88, true, 2405000000, 399902, 4, CC_CRC | CC_VAR},
    {"fdv3", 99976, 50750, 88, true, 2399999634, 399902, 4, CC_CRC | CC_VAR},
    // Ares: 50 kbps 2-FSK, 38 kHz deviation, length, CRC
    {"ares", 49988, 38000, 86, true, 2409999969, FRSKY_CH_SPACING, 4, CC_CRC | CC_VAR, 0, 0x5A60},
    // RadioLink: 38 kbps GFSK, 38 kHz deviation, length, CRC, whitening. Sync
    // DumboRC: badc, RC4G: aba5
    {"radiolink", 37987, 38000, 86, false, 2401999939, 399902, 4, CC_CRC | CC_VAR | CC_WHITE, 0,
     0xABCD},
    // IKEA Ansluta: 250 kbps MSK (2/8 phase step), length, CRC, FEC. ch 16
    {"ikea", 249939, 80000, 89, true, 2432999908, 199951, 4, CC_CRC | CC_VAR | CC_FEC | CC_MSK},
    // Futaba SFHSS: 128 kbps 2-FSK, 38 kHz deviation, fixed length, CC2400 CRC
    {"sfhss", 128143, 38000, 86, true, 2399999634, 249939, 4, CC_CRC2400},  // 220 kHz
    // Futaba T-FHSS (R334SBS firmware): 384 kbps MSK (1/8 phase step, as
    // Redpine), sync D391 16/16, 14 bytes fixed, no CC2500 CRC (CRC-16/MCRF4XX
    // in the payload). ch = CHANNR = 5 (n - 1), n = 1..31: 2407.5 + 2 (n - 1) MHz.
    // RX filter: code 91 receives nothing at 384 kbps, 92 and up do
    {"tfhss", 384033, 123000, 93, true, 2407499786, 399902, 2, CC_MSK},
    // T-FHSS Air (T18SZ firmware): 128 kbps 2-FSK, 38 kHz deviation (as
    // S-FHSS), sync D391 16/16, 17 bytes (TX) / 20 (replies) fixed, no CC2500
    // CRC; the T-FHSS channels
    {"tfhssair", 128143, 38000, 86, true, 2407499786, 399902, 2, 0},
    // A7105 (DATA_RATE 0x0E: 500 kbps / (n + 1), TX_II 0x2B), ch = PLL_I.
    // Deviation: the A7105 receives best at 250 kHz (186 kHz: 2.4% CRC errors
    // without FEC, 250 kHz: 0.6%, 140 / 300 kHz: worse).
    // FlySky: 500 kbps, CRC. AFHDS2A: CRC, FEC
    {"flysky", 500000, 250000, 97, false, A7105_CH_BASE, A7105_CH_SPACING, 4, CC_A7105 | CC_CRC, 0,
     0x5475C52A},  // 1399 kHz
    {"afhds2a", 500000, 250000, 97, false, A7105_CH_BASE, A7105_CH_SPACING, 4,
     CC_A7105 | CC_CRC | CC_FEC, 0, 0x5475C52A},
    // Hubsan: 100 kbps, no CRC
    {"hubsan", 100000, 250000, 94, false, A7105_CH_BASE, A7105_CH_SPACING, 4, CC_A7105, 0,
     0x55201041},  // 882 kHz
    // Other A7105 protocols (CODE_I CRCS, FECS; DATA_RATE): IDs of A7105_Init()
    // or 5475C52A (bind ID of the FlySky family, a7105 command for others)
    {"bugs", 250000, 250000, 94, false, A7105_CH_BASE, A7105_CH_SPACING, 4, CC_A7105 | CC_CRC, 0,
     0x5475C52A},
    {"height", 250000, 250000, 94, false, A7105_CH_BASE, A7105_CH_SPACING, 4,
     CC_A7105 | CC_CRC | CC_FEC, 0, 0x25A53C45},
    {"pelikan", 250000, 250000, 94, false, A7105_CH_BASE, A7105_CH_SPACING, 4, CC_A7105, 0,
     0x06230623},
    {"kyosho", 500000, 250000, 97, false, A7105_CH_BASE, A7105_CH_SPACING, 4,
     CC_A7105 | CC_CRC | CC_FEC, 0, 0x5475C52A},
    {"kyoshohype", 250000, 250000, 94, false, A7105_CH_BASE, A7105_CH_SPACING, 4,
     CC_A7105 | CC_CRC | CC_FEC, 0, 0x5475C52A},
    {"wfly2", 500000, 250000, 97, false, A7105_CH_BASE, A7105_CH_SPACING, 4, CC_A7105 | CC_CRC, 0,
     0x5475C52A},
    {"joysway", 500000, 250000, 97, false, A7105_CH_BASE, A7105_CH_SPACING, 4, CC_A7105 | CC_CRC,
     0, 0x5475C52A},
    // CYRF6936 DSM data packets: 1 Mchip/s GFSK, SOP code, length, CRC (seed
    // 0: cyrf command for others), PN row 0 codes. ch = CYRF CHANNEL
    {"dsm", 1000000, 250000, 97, false, CYRF_CH_BASE, CYRF_CH_SPACING, 8,
     CC_CYRF | CC_CRC | CC_VAR, 1},  // the CYRF preamble is in the frame
    // DSM bind: SDR (1 bit per 64 chips), no SOP, length or CRC: 16 bytes = 1 KB
    {"dsmbind", 1000000, 250000, 97, false, CYRF_CH_BASE, CYRF_CH_SPACING, 8, CC_CYRF | CC_FEC, 1},
    // Walkera Devo: 32 chip SOP and data codes, length, CRC (seed 0 as in bind)
    {"devo", 1000000, 250000, 97, false, CYRF_CH_BASE, CYRF_CH_SPACING, 8,
     CC_CYRF | CC_CRC | CC_VAR | CC_SOP32 | CC_DATA32, 1},
    // CYRF6936 GFSK mode (E01X, E129, E010R5): 1 Mbps, CHANNEL n at 2400 + n
    // MHz (measured, TX_OFFSET 0). The 0xAA preamble byte is in the frame
    {"gfsk1m", 1000000, 250000, 97, false, NRF_CH_BASE, NRF_CH_SPACING, 0, 0, 1},
    // FrSky L: 125 kbaud 2-FSK, 47.6 kHz deviation, no sync word: the frame is a
    // chip stream (frskyl framing), FrSky channels
    {"frskyl", 124969, 47500, 88, true, FRSKY_CH_BASE, FRSKY_CH_SPACING},
};

static void _set_cc2500_frame(const uint8_t* sync, uint8_t sync_len, uint8_t options)
{
  _frame.type = FRAME_CC2500;
  memcpy(_frame.addr, sync, sync_len);
  _frame.addr_len = sync_len;
  _frame.crc_len = options & CC_CRC ? 2 : 0;
  _frame.var_len = options & CC_VAR;
  _frame.whitening = options & CC_WHITE;
  _frame.fec = options & CC_FEC;
  _frame.invert = options & CC_MSK;
  _frame.cc2400_crc = options & CC_CRC2400;
  if (_frame.cc2400_crc) _frame.crc_len = 2;
  _frame.prefix_len = 0;
  _frame_ok = frame_init(&_frame);
  _ack_on = false;
}

static void _set_a7105_frame(const uint8_t* id, uint8_t id_len, uint8_t options)
{
  _frame.type = FRAME_A7105;
  memcpy(_frame.addr, id, id_len);
  _frame.addr_len = id_len;
  _frame.crc_len = options & CC_CRC ? 2 : 0;
  _frame.fec = options & CC_FEC;
  _frame.var_len = _frame.whitening = _frame.invert = _frame.cc2400_crc = false;
  _frame.prefix_len = 0;
  _frame_ok = frame_init(&_frame);
  _ack_on = false;
}

// sop: NULL for none. data_code: 16 bytes, SDR: 8
static void _set_cyrf_frame(const uint8_t* sop, const uint8_t* data_code, uint16_t seed,
                            uint8_t options, bool invert)
{
  _frame.type = FRAME_CYRF;
  _frame.sop = sop != NULL;
  _frame.sdr = options & CC_FEC;
  _frame.sop32 = options & CC_SOP32;
  _frame.data32 = options & CC_DATA32;
  memset(_frame.sop_code, 0, sizeof(_frame.sop_code));
  if (sop) memcpy(_frame.sop_code, sop, sizeof(_frame.sop_code));
  memset(_frame.data_code, 0, sizeof(_frame.data_code));
  memcpy(_frame.data_code, data_code, _frame.sdr ? 8 : sizeof(_frame.data_code));
  _frame.crc_seed = seed;
  _frame.crc_len = options & CC_CRC ? 2 : 0;
  _frame.var_len = options & CC_VAR;
  _frame.invert = invert;
  _frame.fec = _frame.whitening = _frame.cc2400_crc = false;
  _frame.prefix_len = 0;
  _frame_ok = frame_init(&_frame);
  _ack_on = false;
}

// FrSky L packets start with 0x4E: a known prefix for the RX sync word
static void _set_frskyl_frame()
{
  _frame.type = FRAME_FRSKYL;
  _frame.crc_len = 0;
  _frame.prefix[0] = 0x4E;
  _frame.prefix_len = 1;
  _frame_ok = frame_init(&_frame);
  _ack_on = false;
}

static bool _set_frequency(uint32_t khz);

static uint32_t _ch_khz(uint32_t ch)
{
  return (_ch_base_hz + (uint64_t)ch * _ch_spacing_hz + 500) / 1000;
}

static bool _load_preset(const char* name)
{
  const preset_t* p = NULL;
  for (uint32_t i = 0; i < sizeof(_presets) / sizeof(_presets[0]); i++)
    if (!strcmp(name, _presets[i].name)) p = &_presets[i];
  if (!p) {
    _printf("@err unknown preset %s\r\n", name);
    return false;
  }

  _job_stop();
  _phy = (radio_phy_t){
      .symbol_rate = p->rate,
      .deviation = p->deviation,
      .rx_bw = p->rx_bw,
      .preamble_bytes = p->preamble ? p->preamble : 4,
      .if_freq = 0x8000,  // RF core default
      .fsk = p->fsk,
      .ble_2m = p->ble_2m,
  };
  strncpy(_phy_name, name, sizeof(_phy_name) - 1);
  _ch_base_hz = p->ch_base_hz;
  _ch_spacing_hz = p->ch_spacing_hz;
  if (_channel >= 0) _freq_khz = _ch_khz(_channel);
  if (!strcmp(name, "frskyl")) {
    _set_frskyl_frame();
  } else if (p->cc2500 & CC_CYRF) {
    if (p->cc2500 & CC_FEC) _set_cyrf_frame(NULL, DSM_BIND_CODE, 0, p->cc2500, false);
    else if (p->cc2500 & CC_DATA32)
      _set_cyrf_frame(_devo_sop_code, _cyrf_default_code, 0, p->cc2500, false);
    else _set_cyrf_frame(_dsm_sop_code, _dsm_data_code, 0, p->cc2500, false);
  } else if (p->sync_len && (p->cc2500 & CC_A7105)) {
    const uint8_t id[] = {p->sync >> 24, p->sync >> 16, p->sync >> 8, p->sync};
    _set_a7105_frame(id, p->sync_len, p->cc2500);
  } else if (p->sync_len) {
    uint16_t sw = p->sync ? p->sync : 0xD391;  // CC2500 default
    const uint8_t sync[] = {sw >> 8, sw & 0xFF, sw >> 8, sw & 0xFF};
    _set_cc2500_frame(sync, p->sync_len, p->cc2500);
  }
  if (!_apply_phy()) {
    _report_radio_error("radio init");
    return false;
  }
  return true;
}

static void _cmd_preset(char* args)
{
  char* name = _next_arg(&args);
  if (!name) {
    _print("@err usage: preset <name>:");
    for (uint32_t i = 0; i < sizeof(_presets) / sizeof(_presets[0]); i++)
      _printf(" %s", _presets[i].name);
    _print("\r\n");
    return;
  }
  if (_load_preset(name)) _printf("@ok preset=%s\r\n", name);
}

static void _cmd_phy(char* args)
{
  uint32_t rate, dev, bw;
  if (!_number(&args, &rate) || !_number(&args, &dev) || !_number(&args, &bw)) {
    _print("@err usage: phy <rate> <dev_hz> <rx_bw> [preamble_bytes] [if_freq] [fsk]\r\n");
    return;
  }

  _job_stop();
  _phy.symbol_rate = rate;
  _phy.deviation = dev;
  _phy.rx_bw = bw;
  _phy.preamble_bytes = _number_or(&args, 4);
  _phy.if_freq = _number_or(&args, 0x8000);
  _phy.fsk = _number_or(&args, 0);
  strcpy(_phy_name, "custom");
  if (!_apply_phy()) {
    _report_radio_error("radio init");
    return;
  }
  _print("@ok phy=custom\r\n");
}

static void _cmd_syncthr(char* args)
{
  uint32_t thr;
  if (_number(&args, &thr) && thr < 0x80) _sync_threshold = thr;
  _job_stop();
  if (_phy_ok && !_apply_phy()) {
    _report_radio_error("radio init");
    return;
  }
  _printf("@ok syncthr=0x%02x\r\n", _sync_threshold);
}

// Read 32 bit words. RF core: some registers hang the bus (docs/rf-core-notes.md)
static void _cmd_peek(char* args)
{
  uint32_t addr, n = 1;
  if (!_number(&args, &addr) || (addr & 3)) {
    _print("@err usage: peek <addr> [n]\r\n");
    return;
  }
  _number(&args, &n);
  _print("@ok");
  for (uint32_t i = 0; i < n && i < 16; i++) _printf(" %08lx", *(volatile uint32_t*)(addr + 4 * i));
  _print("\r\n");
}

// Write a 32 bit word. RF core: see _cmd_peek(); some modem registers written
// during RX stop it until the next setup
static void _cmd_poke(char* args)
{
  uint32_t addr, val;
  if (!_number(&args, &addr) || (addr & 3) || !_number(&args, &val)) {
    _print("@err usage: poke <addr> <val>\r\n");
    return;
  }
  *(volatile uint32_t*)addr = val;
  _printf("@ok %08lx\r\n", *(volatile uint32_t*)addr);
}

// Extra RF core override words, applied at once and kept until "ovr" alone
static void _cmd_ovr(char* args)
{
  uint32_t words[RADIO_EXTRA_OVERRIDES];
  uint8_t n = 0;
  while (n < RADIO_EXTRA_OVERRIDES && _number(&args, &words[n])) n++;
  radio_set_extra_overrides(words, n);
  _job_stop();
  if (_phy_ok && !_apply_phy()) {
    _report_radio_error("radio init");
    return;
  }
  _printf("@ok ovr=%u\r\n", n);
}

static void _cmd_pwr(char* args)
{
  uint32_t pwr;
  while (*args == ' ' || *args == '\t') args++;
  if (!strncmp(args, "default", 7)) _tx_power = RF_TX_POWER_DEFAULT;
  else if (_number(&args, &pwr)) _tx_power = pwr;
  // At once on the CC2652 (the SX1281: at the next preset or phy)
  if (_phy_ok && !_sx && radio_set_tx_power(_tx_power) != RADIO_OK) {
    _report_radio_error("pwr");
    return;
  }
  _printf("@ok pwr=0x%04x\r\n", _tx_power);
}

static void _cmd_sync(char* args)
{
  uint8_t buf[4], alt[4];
  char* word = _next_arg(&args);
  char* alt_word = _next_arg(&args);
  int len = word ? _hex(word, buf, sizeof(buf)) : -1;
  int alt_len = alt_word ? _hex(alt_word, alt, sizeof(alt)) : 0;
  if (len <= 0 || (alt_word && alt_len != len)) {
    _print("@err usage: sync <hex> [rx alt hex], 1 to 4 bytes (alt: as long)\r\n");
    return;
  }

  _frame.type = FRAME_RAW;
  memcpy(_frame.addr, buf, len);
  _frame.addr_len = len;
  _frame.prefix_len = 0;
  _raw_sync_alt = 0;
  if (alt_word) {
    // The same layout as the main word's (frame_rx_sync())
    frame_t f = _frame;
    memcpy(f.addr, alt, len);
    if (frame_init(&f)) _raw_sync_alt = frame_rx_sync(&f);
  }
  if (!_apply_frame()) return;
  _printf("@ok framing=raw sync=%08lx bits=%u", frame_tx_sync(&_frame), frame_sync_bits(&_frame));
  if (_raw_sync_alt) _printf(" alt=%08lx", _raw_sync_alt);
  _print("\r\n");
}

static void _cmd_nrf(char* args)
{
  char* addr = _next_arg(&args);
  uint8_t buf[FRAME_ADDR_MAX];
  int len = addr ? _hex(addr, buf, sizeof(buf)) : -1;
  uint32_t crc = _number_or(&args, 2);
  uint32_t sync = _number_or(&args, 4);
  if (len < 3 || crc > 2 || sync < 2 || sync > 4) {
    _print("@err usage: nrf <addr: 3..5 bytes, TX_ADDR order> [crc_bytes 0..2] "
           "[sync_bytes 2..4]\r\n");
    return;
  }

  _frame.type = FRAME_NRF;
  _frame.esb = false;
  memcpy(_frame.addr, buf, len);
  _frame.addr_len = len;
  _frame.crc_len = crc;
  _frame.sync_bytes = sync;
  if (!_apply_frame()) {
    if (!_frame_ok) _print("@err bad nrf framing\r\n");
    return;
  }
  _printf("@ok framing=nrf addr_len=%d crc=%lu sync=%u\r\n", len, crc, _frame.sync_len);
}

static void _cmd_xn(char* args)
{
  uint32_t crc, scramble, rate_250k;
  if (!_number(&args, &crc) || !_number(&args, &scramble) || !_number(&args, &rate_250k)) {
    _print("@err usage: xn <crc> <scramble> <250k> [force_nrf] [enhanced]\r\n");
    return;
  }
  _number_or(&args, 0);  // force_nrf
  uint32_t enhanced = _number_or(&args, 0);

  _frame.type = FRAME_XN297;
  _frame.crc_len = crc ? 2 : 0;
  _frame.scramble = scramble;
  _frame.enhanced = enhanced;
  _frame.pid = 0;
  if (enhanced) _frame.prefix_len = 0;
  if (!_load_preset(rate_250k ? "xn250k" : "nrf1m")) return;
  // Valid once the address is set
  _apply_frame();
  _printf("@ok xn297 rate=%s enhanced=%lu\r\n", rate_250k ? "250k" : "1m", enhanced);
}

static void _cmd_xaddr(char* args)
{
  uint8_t buf[FRAME_ADDR_MAX];
  int len = _hex(args, buf, sizeof(buf));
  if (_frame.type != FRAME_XN297 || len < 3) {
    _print("@err usage: xn first, then xaddr <3..5 bytes>\r\n");
    return;
  }
  memcpy(_frame.addr, buf, len);
  _frame.addr_len = len;
  if (!_apply_frame()) {
    if (!_frame_ok) _print("@err bad xn297 framing\r\n");
    return;
  }
  _printf("@ok xaddr len=%d\r\n", len);
}

static void _cmd_prefix(char* args)
{
  uint8_t buf[FRAME_PREFIX_MAX];
  int len = _hex(args, buf, sizeof(buf));
  if (len < 0) {
    _printf("@err usage: prefix [hex], up to %d bytes\r\n", FRAME_PREFIX_MAX);
    return;
  }
  memcpy(_frame.prefix, buf, len);
  _frame.prefix_len = len;
  if (!_apply_frame()) {
    if (!_frame_ok) _print("@err prefix not supported with this framing\r\n");
    return;
  }
  _printf("@ok prefix=%d\r\n", len);
}

static void _cmd_cc2500(char* args)
{
  char* sync = _next_arg(&args);
  uint8_t buf[4];
  int len = sync ? _hex(sync, buf, sizeof(buf)) : -1;
  uint8_t options = 0;
  uint32_t crc = _number_or(&args, 1);
  if (crc == 1) options |= CC_CRC;
  if (crc == 2) options |= CC_CRC2400;
  if (_number_or(&args, 1)) options |= CC_VAR;
  if (_number_or(&args, 0)) options |= CC_WHITE;
  if (_number_or(&args, 0)) options |= CC_FEC;
  if (_number_or(&args, 0)) options |= CC_MSK;
  if (len != 2 && len != 4) {
    _print("@err usage: cc2500 <sync: 2 bytes, 4 for SYNC_MODE 3> [crc] [var] [white] [fec] "
           "[msk]\r\n");
    return;
  }

  _job_stop();
  _set_cc2500_frame(buf, len, options);
  if (!_frame_ok) {
    _print("@err bad cc2500 framing\r\n");
    return;
  }
  if (_phy_ok && !_apply_phy()) {
    _report_radio_error("radio init");
    return;
  }
  _printf("@ok framing=cc2500 sync=%08lx crc=%d var=%d white=%d fec=%d msk=%d rx_sync=%08lx\r\n",
          frame_tx_sync(&_frame), _frame.cc2400_crc ? 2 : _frame.crc_len != 0, _frame.var_len,
          _frame.whitening,
          _frame.fec, _frame.invert, frame_rx_sync(&_frame));
}

static void _cmd_a7105(char* args)
{
  char* id = _next_arg(&args);
  uint8_t buf[4];
  int len = id ? _hex(id, buf, sizeof(buf)) : -1;
  uint8_t options = 0;
  if (_number_or(&args, 1)) options |= CC_CRC;
  if (_number_or(&args, 0)) options |= CC_FEC;
  if (len != 2 && len != 4) {
    _print("@err usage: a7105 <id: 2 or 4 bytes> [crc] [fec]\r\n");
    return;
  }

  _job_stop();
  _set_a7105_frame(buf, len, options);
  if (!_frame_ok) {
    _print("@err bad a7105 framing\r\n");
    return;
  }
  if (_phy_ok && !_apply_phy()) {
    _report_radio_error("radio init");
    return;
  }
  _printf("@ok framing=a7105 id=%08lx crc=%d fec=%d rx_sync=%08lx\r\n", frame_tx_sync(&_frame),
          _frame.crc_len != 0, _frame.fec, frame_rx_sync(&_frame));
}

static void _cmd_cyrf(char* args)
{
  char* sop = _next_arg(&args);
  char* data = _next_arg(&args);
  uint8_t sop_buf[8], data_buf[16];
  bool no_sop = sop && !strcmp(sop, "0");
  memset(sop_buf, 0, sizeof(sop_buf));
  int sop_len = no_sop ? 8 : sop ? _hex(sop, sop_buf, sizeof(sop_buf)) : -1;
  int data_len = data ? _hex(data, data_buf, sizeof(data_buf)) : -1;
  uint32_t seed = _number_or(&args, 0);
  uint8_t options = sop_len == 4 ? CC_SOP32 : 0;
  if (_number_or(&args, 1)) options |= CC_CRC;
  if (_number_or(&args, 1)) options |= CC_VAR;
  if (_number_or(&args, 0)) options |= CC_FEC;
  uint32_t chips = _number_or(&args, 64);
  if (chips == 32) options |= CC_DATA32;
  bool invert = _number_or(&args, 0);
  if ((sop_len != 8 && sop_len != 4) || data_len != (options & CC_FEC ? 8 : 16) ||
      seed > 0xFFFF || (chips != 32 && chips != 64)) {
    _print("@err usage: cyrf <sop: 8 bytes, 4: 32 chips, 0: none> <data code: 16 bytes, sdr: 8> "
           "[seed] [crc] [len] [sdr] [data_chips] [invert]\r\n");
    return;
  }

  _job_stop();
  _set_cyrf_frame(no_sop ? NULL : sop_buf, data_buf, seed, options, invert);
  if (!_frame_ok) {
    _print("@err bad cyrf framing\r\n");
    return;
  }
  if (_phy_ok && !_apply_phy()) {
    _report_radio_error("radio init");
    return;
  }
  _printf("@ok framing=cyrf sop=%d seed=%04x crc=%d len=%d sdr=%d chips=%d invert=%d "
          "tx_sync=%08lx rx_sync=%08lx\r\n",
          _frame.sop ? (_frame.sop32 ? 32 : 64) : 0, _frame.crc_seed, _frame.crc_len != 0,
          _frame.var_len, _frame.sdr, _frame.data32 ? 32 : 64, _frame.invert,
          frame_tx_sync(&_frame), frame_rx_sync(&_frame));
}

static void _cmd_hs6200(char* args)
{
  char* addr = _next_arg(&args);
  uint8_t buf[FRAME_ADDR_MAX];
  int len = addr ? _hex(addr, buf, sizeof(buf)) : -1;
  uint32_t crc = _number_or(&args, 1);
  uint32_t scramble = _number_or(&args, 1);
  if (len < 3) {
    _print("@err usage: hs6200 <addr: 3..5 bytes> [crc] [scramble]\r\n");
    return;
  }

  _frame.type = FRAME_HS6200;
  memcpy(_frame.addr, buf, len);
  _frame.addr_len = len;
  _frame.crc_len = crc ? 2 : 0;
  _frame.scramble = scramble;
  _frame.noack = true;  // as the MULTI-Module
  _frame.pid = 0;
  _frame.prefix_len = 0;
  if (!_apply_frame()) {
    if (!_frame_ok) _print("@err bad hs6200 framing\r\n");
    return;
  }
  _printf("@ok framing=hs6200 addr_len=%d crc=%d scramble=%d tx_sync=%08lx rx_sync=%08lx\r\n",
          len, _frame.crc_len != 0, _frame.scramble, frame_tx_sync(&_frame),
          frame_rx_sync(&_frame));
}

static void _cmd_rf2500(char* args)
{
  char* addr = _next_arg(&args);
  uint8_t buf[4];
  int len = addr ? _hex(addr, buf, sizeof(buf)) : -1;
  uint32_t scramble = _number_or(&args, 0);
  uint32_t crc = _number_or(&args, 1);
  if (len != 4) {
    _print("@err usage: rf2500 <addr: 4 bytes> [scramble] [crc]\r\n");
    return;
  }

  _frame.type = FRAME_RF2500;
  memcpy(_frame.addr, buf, len);
  _frame.addr_len = len;
  _frame.crc_len = crc ? 2 : 0;
  _frame.scramble = scramble;
  _frame.prefix_len = 0;
  if (!_apply_frame()) {
    if (!_frame_ok) _print("@err bad rf2500 framing\r\n");
    return;
  }
  _printf("@ok framing=rf2500 crc=%d scramble=%d tx_sync=%08lx rx_sync=%08lx\r\n",
          _frame.crc_len != 0, _frame.scramble, frame_tx_sync(&_frame), frame_rx_sync(&_frame));
}

static void _cmd_esb(char* args)
{
  uint32_t on;
  if (_frame.type != FRAME_NRF || !_number(&args, &on)) {
    _print("@err usage: nrf first, then esb <0|1> [dpl] [noack]\r\n");
    return;
  }
  _frame.esb = on;
  _frame.dpl = _number_or(&args, 1);
  _frame.noack = _number_or(&args, 0);
  _frame.pid = 0;
  if (!_apply_frame()) {
    if (!_frame_ok) _print("@err bad esb framing (prefix?)\r\n");
    return;
  }
  _printf("@ok esb=%lu dpl=%u noack=%u\r\n", on, _frame.dpl, _frame.noack);
}

static void _cmd_ack(char* args)
{
  uint32_t on;
  if (!_number(&args, &on)) {
    _print("@err usage: ack <0|1> [retries] [window_us] [ack_max_len]\r\n");
    return;
  }
  uint32_t retries = _number_or(&args, _ack_retries);
  uint32_t window = _number_or(&args, _ack_window);
  uint32_t max_len = _number_or(&args, _ack_max_len);
  if (on && (_frame.type != FRAME_NRF || !_frame.esb)) {
    _print("@err ack needs esb framing\r\n");
    return;
  }
  if (retries > 15 || window < 100 || window > 100000 || max_len > FRAME_NRF_PAYLOAD_MAX) {
    _print("@err bad ack parameters\r\n");
    return;
  }
  _job_stop();
  _ack_retries = retries;
  _ack_window = window;
  _ack_max_len = max_len;
  _ack_on = on;
  _printf("@ok ack=%lu retries=%u window=%lu max_len=%u\r\n", on, _ack_retries, _ack_window,
          _ack_max_len);
}

static bool _set_frequency(uint32_t khz)
{
  job_t job = _job;
  if (job == JOB_RX) _radio_rx_stop();

  _freq_khz = khz;
  bool ok = !_phy_ok || _radio_set_frequency(khz + _trim_khz) == RADIO_OK;
  if (ok && job == JOB_RX) ok = _rx_start();
  if (!ok) {
    _job = JOB_IDLE;
    _report_radio_error("frequency");
  }
  return ok;
}

static void _cmd_ch(char* args)
{
  uint32_t ch;
  if (!_number(&args, &ch) || ch > 255 || _ch_khz(ch) > FREQ_MAX_KHZ) {
    _print("@err usage: ch <n>, up to 2510 MHz\r\n");
    return;
  }
  uint32_t khz = _ch_khz(ch);
  _channel = ch;
  if (_set_frequency(khz)) _printf("@ok ch=%lu freq=%lu\r\n", ch, khz);
}

static void _autotrim_reset()
{
  _autotrim_sum = 0;
  _autotrim_n = 0;
}

// Returns true when the trim changed
static bool _autotrim_packet(const radio_packet_t* pkt)
{
  if (pkt->freq_offset == RADIO_FREQ_OFFSET_NONE) return false;
  _autotrim_sum += pkt->freq_offset + _autotrim_offset;
  if (++_autotrim_n < AUTOTRIM_PACKETS) return false;

  int32_t step = _autotrim_sum / AUTOTRIM_PACKETS;
  _autotrim_reset();
  if (step > -AUTOTRIM_MIN_KHZ && step < AUTOTRIM_MIN_KHZ) return false;
  int32_t trim = _trim_khz + step;
  if (trim > TRIM_MAX_KHZ) trim = TRIM_MAX_KHZ;
  if (trim < -TRIM_MAX_KHZ) trim = -TRIM_MAX_KHZ;
  if (trim == _trim_khz) return false;
  _trim_khz = trim;
  return true;
}

static void _cmd_autotrim(char* args)
{
  uint32_t offset = 0;
  char* p = args;
  while (*p == ' ') p++;
  if (!strncmp(p, "off", 3)) {
    _autotrim = false;
  } else if (!*p || (_number(&args, &offset) && (int32_t)offset >= -TRIM_MAX_KHZ &&
                     (int32_t)offset <= TRIM_MAX_KHZ)) {
    _autotrim = true;
    _autotrim_offset = (int32_t)offset;
  } else {
    _print("@err usage: autotrim [off | <offset_khz>]\r\n");
    return;
  }
  _autotrim_reset();
  if (_autotrim) _printf("@ok autotrim=%ld trim=%ld\r\n", _autotrim_offset, _trim_khz);
  else _printf("@ok autotrim=off trim=%ld\r\n", _trim_khz);
}

static void _cmd_trim(char* args)
{
  uint32_t trim;
  if (_number(&args, &trim) && (int32_t)trim >= -TRIM_MAX_KHZ && (int32_t)trim <= TRIM_MAX_KHZ) {
    _trim_khz = (int32_t)trim;
    _autotrim_reset();
    if (!_set_frequency(_freq_khz)) return;
  }
  _printf("@ok trim=%ld\r\n", _trim_khz);
}

static void _cmd_chplan(char* args)
{
  uint32_t base, spacing;
  if (!_number(&args, &base) || !_number(&args, &spacing) || base < 2360000000 ||
      base > 2500000000 || spacing > 10000000) {
    _print("@err usage: chplan <base_hz> <spacing_hz>\r\n");
    return;
  }
  _ch_base_hz = base;
  _ch_spacing_hz = spacing;
  _printf("@ok chplan base=%lu spacing=%lu\r\n", base, spacing);
}

static void _cmd_freq(char* args)
{
  uint32_t khz;
  if (!_number(&args, &khz) || khz < 2360000 || khz > FREQ_MAX_KHZ) {
    _print("@err usage: freq <2360000..2510000 kHz>\r\n");
    return;
  }
  _channel = -1;
  if (_set_frequency(khz)) _printf("@ok freq=%lu\r\n", khz);
}

static bool _parse_payload(char* args)
{
  int len = _hex(args, _tx_buf, sizeof(_tx_buf));
  if (len <= 0 || !frame_len_ok(&_frame, len)) {
    _print("@err bad payload\r\n");
    return false;
  }
  _tx_len = len;
  return true;
}

static void _cmd_tx(char* args)
{
  if (!_need_phy() || !_parse_payload(args)) return;

  _job_stop();
  ack_t ack = {0};
  if (!_send_packet(_tx_buf, _tx_len, &ack)) {
    _report_radio_error("tx");
    return;
  }
  if (!_ack_on) {
    _print("@ok tx\r\n");
    return;
  }
  _printf("@ok tx pid=%u acked=%u tries=%u", _frame.tx_pid, ack.acked, ack.tries);
  if (ack.acked) {
    _printf(" ack_pcf=0x%03x ack_rssi=%d ack=", ack.pcf, ack.pkt.rssi);
    _print_hex(ack.payload, ack.len);
  } else if (ack.pkt.len) {
    _print(" last_rx=");  // last packet received in the ack window, if any
    _print_hex(ack.pkt.data, ack.pkt.len);
  }
  _print("\r\n");
}

// Air bytes as they are after the sync word (no framing), up to 640: for
// frames the framing code can't build, spread in software (802.15.4 MSK)
static void _cmd_txraw(char* args)
{
  if (!_need_phy()) return;
  int len = _hex(args, _raw_buf, sizeof(_raw_buf));
  if (len <= 0) {
    _print("@err usage: txraw <hex (up to 640 bytes)>\r\n");
    return;
  }
  _job_stop();
  if (_radio_send(_raw_buf, len) != RADIO_OK) {
    _report_radio_error("txraw");
    return;
  }
  _print("@ok txraw\r\n");
}

// txraw with a reply window: a frame and its answer (Jeti bind, doc/jeti.md)
static void _cmd_txrxraw(char* args)
{
  if (!_need_phy()) return;
  uint32_t rx_len, window;
  int len;
  if (!_number(&args, &rx_len) || !_number(&args, &window) || rx_len == 0 ||
      rx_len > RADIO_MAX_PKT_LEN || (len = _hex(args, _raw_buf, sizeof(_raw_buf))) <= 0) {
    _print("@err usage: txrxraw <rx_len> <window_us> <hex (up to 640 bytes)>\r\n");
    return;
  }
  _job_stop();
  static radio_packet_t pkt;
  radio_status_t st =
      radio_send_rx(_raw_buf, len, frame_rx_sync(&_frame), rx_len, window, &pkt);
  if (st == RADIO_NO_PACKET) {
    _print("@noreply\r\n");
    return;
  }
  if (st != RADIO_OK) {
    _report_radio_error("txrxraw");
    return;
  }
  _printf("@raw %lu %d ", pkt.timestamp_us, _channel);
  _print_hex(pkt.data, pkt.len);
  _printf(" rssi=%d\r\n", pkt.rssi);
}

static void _cmd_txp(char* args)
{
  uint32_t period, count;
  if (!_number(&args, &period) || !_number(&args, &count) || period < 500) {
    _print("@err usage: txp <period_us (>= 500)> <count> <hex>\r\n");
    return;
  }
  if (!_need_phy() || !_parse_payload(args)) return;

  _job_stop();
  _tx_period = period;
  _tx_count = count;
  _tx_next = micros();
  _tx_late_max = 0;
  _seq = 0;
  _stat_tx = _stat_rx = _stat_err = _stat_acked = _stat_retries = 0;
  sx1281_clear_stats();
  _job = JOB_TXP;
  _print("@ok txp\r\n");
}

static void _cmd_seq(char* args)
{
  uint32_t idx;
  if (!_number(&args, &idx) || idx > 255) {
    _print("@err usage: seq <idx|255>\r\n");
    return;
  }
  _seq_idx = idx;
  _printf("@ok seq=%lu\r\n", idx);
}

static void _cmd_rx(char* args)
{
  uint32_t len;
  if (!_number(&args, &len) || len == 0 || len > FRAME_PAYLOAD_MAX) {
    _print("@err usage: rx <payload_len> [fixed]\r\n");
    return;
  }
  char* opt = _next_arg(&args);
  bool fixed = opt && !strcmp(opt, "fixed");
  if (!_need_phy()) return;
  _rx_raw = 0;
  uint16_t air_len = frame_rx_len(&_frame, len);
  if (air_len == 0 || air_len > RADIO_MAX_PKT_LEN) {
    _print("@err bad rx length for this framing (prefix?)\r\n");
    return;
  }

  _job_stop();
  _rx_len = len;
  _rx_fixed = fixed;
  _stat_tx = _stat_rx = _stat_err = 0;
  if (!_rx_start()) {
    _report_radio_error("rx");
    return;
  }
  _job = JOB_RX;
  _printf("@ok rx len=%lu sync=%08lx", len, frame_rx_sync(&_frame));
  if (frame_rx_sync_alt(&_frame)) _printf(",%08lx", frame_rx_sync_alt(&_frame));
  _printf(" syncthr=0x%02x", _phy.sync_threshold);
  if (!_sx && !fixed && frame_rx_hdr_len(&_frame)) _printf(" var=%u", frame_rx_hdr_len(&_frame));
  _print("\r\n");
}

// Long raw capture: len air bytes after the sync word, no framing
static void _cmd_rxraw(char* args)
{
  uint32_t len, dbm = 0;
  bool ok = _number(&args, &len);
  if (ok) dbm = _number_or(&args, 0);
  if (!ok || len == 0 || len > RADIO_MAX_PKT_LEN || dbm > 127) {
    _print("@err usage: rxraw <air_len> [-dBm carrier sense level, e.g. 70]\r\n");
    return;
  }
  if (!_need_phy()) return;
  _job_stop();
  _rx_raw = len;
  _rx_raw_min = dbm ? -(int)dbm : RADIO_RSSI_NONE;
  _stat_tx = _stat_rx = _stat_err = 0;
  if (!_rx_start()) {
    _rx_raw = 0;
    _report_radio_error("rxraw");
    return;
  }
  _job = JOB_RX;
  _printf("@ok rxraw len=%lu", len);
  if (dbm) _printf(" min=%d", _rx_raw_min);
  _print("\r\n");
}

// FASST 10ch TX experiment (bench_fasst.c), blocking
static void _cmd_fasst(char* args)
{
  fasst_cfg_t cfg = {.tx_power = _tx_power};
  cfg.secs = _number_or(&args, 10);
  cfg.invert = _number_or(&args, 0);
  cfg.chip_rate = _number_or(&args, 1500000);
  cfg.deviation = _number_or(&args, 500000);
  cfg.fs_every = _number_or(&args, 0);
  cfg.sweep = _number_or(&args, 2);
  cfg.step = _number_or(&args, FASST_HOP_STEP);
  cfg.id = _number_or(&args, FASST_ID_DEFAULT);
  cfg.ch7 = _number_or(&args, 0);
  if (cfg.secs == 0 || cfg.secs > 600 || cfg.deviation > 511750 || cfg.chip_rate < 1000000 ||
      cfg.chip_rate > 2000000 || (cfg.fs_every && cfg.fs_every < (cfg.ch7 ? 2 : 6)) || cfg.step == 0 ||
      (cfg.step > 36 && (cfg.step <= FASST_FRANCE_STEP || cfg.step > FASST_FRANCE_STEP + FASST_FRANCE_HOPS))) {
    _print("@err usage: fasst [secs] [invert] [chip_rate] [dev_hz] [fs_every] [sweep] [step] [id] [7ch]\r\n");
    return;
  }
  _job_stop();
  _printf("@ok fasst secs=%lu invert=%u rate=%lu dev=%lu fs_every=%lu sweep=%u step=%u id=%08lx "
          "7ch=%u\r\n",
          cfg.secs, cfg.invert, cfg.chip_rate, cfg.deviation, cfg.fs_every, cfg.sweep, cfg.step,
          cfg.id, cfg.ch7);
  fasst_run(&cfg, _printf);
  if (_phy_ok && !_apply_phy()) _report_radio_error("radio init");
}

// FASSTest 14CH TX experiment (bench_fasst.c), blocking
static void _cmd_fasstest(char* args)
{
  fasstest_cfg_t cfg = {.tx_power = _tx_power};
  cfg.secs = _number_or(&args, 10);
  cfg.row = _number_or(&args, 0);
  cfg.sweep = _number_or(&args, 2);
  uint32_t id = _number_or(&args, 0x088AAFFB), id45 = _number_or(&args, 0);  // the T14SG's
  cfg.link_secs = _number_or(&args, 0);
  cfg.pages = _number_or(&args, 0);
  uint32_t rx = _number_or(&args, 0x08A18240);  // the lent R7008SB's serial
  for (int i = 0; i < 4; i++) cfg.rx[i] = rx >> (24 - 8 * i);
  for (int i = 0; i < 4; i++) cfg.id[i] = id >> (24 - 8 * i);
  cfg.id[4] = id45 >> 8;
  cfg.id[5] = id45;
  // The receiver keeps ID0..3 as 9 decimal digits (fasst_frame.h)
  if (cfg.secs == 0 || cfg.secs > 600 || cfg.row > 45 || cfg.link_secs > 600 || id == 0 ||
      id > 999999999 || cfg.pages >> FASSTEST_PAGES) {
    _print("@err usage: fasstest [secs] [row] [sweep] [id0..3] [id4..5] [link_secs] [pages] "
           "[rx]\r\n");
    return;
  }
  _job_stop();
  _printf("@ok fasstest secs=%lu row=%u code=%u sweep=%u id=%08lx%04lx link=%lu pages=0x%x "
          "rx=%08lx\r\n",
          cfg.secs, cfg.row, fasstest_code(cfg.row >= 23, cfg.row % 23), cfg.sweep, id,
          id45 & 0xFFFF, cfg.link_secs, cfg.pages, rx);
  fasstest_run(&cfg, _printf);
  if (_phy_ok && !_apply_phy()) _report_radio_error("radio init");
}

// A newline from the host ends a blocking run (the byte taken)
// The blocking runs call it in their loops: the watchdog fed there too
static bool _host_stop()
{
  watchdog_feed();
  return uart_rx_fifo_available(UART0) && uart_get_char(UART0) == '\n';
}

// Futaba S-FHSS TX, blocking (preset sfhss, then back to it): per 6.8 ms
// hop on channel n (CHANNR 6 n + 16) two 13-byte packets 1.6 ms apart,
// the next n = n + code + 2 mod 31 skipping 30. mode 0 as the T14SG
// (ch1..4 command 00, ch5..8 09), 1 as the MPM's Futaba_cc2500.ino (the
// halves' order alternating per hop, bit 1 set). Values in us (1520
// centre, grow down): ch1 swept 1100..1940, ch2 1100, ch3 1940, others
// 1520. With fs_ms: every fs_ms one hop of F/S packets (command bit 2)
// carrying the raw 12-bit words w1..w8 (default the T14SG's)
static void _sfhss_packet(uint8_t* p, uint16_t id, uint16_t b34, uint8_t n, uint8_t code,
                          const uint16_t* ch, uint8_t cmd)
{
  p[0] = 0x81;
  p[1] = id >> 8;
  p[2] = id;
  p[3] = b34 >> 8;
  p[4] = b34;
  p[5] = n << 3 | (ch[0] >> 9 & 7);
  p[6] = ch[0] >> 1;
  p[7] = ch[0] << 7 | (ch[1] >> 5 & 0x7F);
  p[8] = ch[1] << 3 | (ch[2] >> 9 & 7);
  p[9] = ch[2] >> 1;
  p[10] = ch[2] << 7 | (ch[3] >> 5 & 0x7F);
  p[11] = ch[3] << 3 | (code >> 2 & 7);
  p[12] = code << 6 | cmd;
}

static void _cmd_sfhss(char* args)
{
  static const uint16_t fs_t14sg[8] = {0x950, 0x8DF, 0x800, 0xB5A, 0x800, 0x8CE, 0x800, 0x803};
  uint32_t secs = _number_or(&args, 30), mode = _number_or(&args, 0);
  uint32_t id = _number_or(&args, 0xFBAF), code = _number_or(&args, 13);
  uint32_t b34 = _number_or(&args, 0x8A08), fs_ms = _number_or(&args, 0);
  uint16_t fs[8];
  for (int i = 0; i < 8; i++) fs[i] = _number_or(&args, fs_t14sg[i]) & 0xFFF;
  if (secs == 0 || secs > 600 || mode > 1 || id > 0xFFFF || code > 31 || b34 > 0xFFFF ||
      (fs_ms && fs_ms < 100)) {
    _print("@err usage: sfhss [secs] [mode] [id] [code] [b34] [fs_ms] [w1..w8]\r\n");
    return;
  }
  if (!_load_preset("sfhss")) return;
  _printf("@ok sfhss secs=%lu mode=%lu id=%04lx code=%lu b34=%04lx fs_ms=%lu fs=", secs, mode, id,
          code, b34, fs_ms);
  for (int i = 0; i < 8; i++) _printf("%03x%s", fs[i], i < 7 ? " " : "\r\n");

  uint16_t ch[8] = {1520, 1100, 1940, 1520, 1520, 1520, 1520, 1520};
  int sweep = 4;
  // One buffer per packet: the RF core reads it when the packet starts
  uint8_t pkt[13], air[2][RADIO_MAX_PKT_LEN];
  uint8_t n = 0;
  uint32_t hops = secs * 1000000 / 6800, late = 0, errors = 0, fs_hops = 0, counter = 0;
  uint32_t t = micros() + 2000, fs_next = t;
  uint32_t h = 0;
  for (; h < hops && !_host_stop(); h++) {
    if (radio_set_frequency_start(_ch_khz(6 * n + 16) + _trim_khz) != RADIO_OK) errors++;
    if (ch[0] + sweep > 1940 || ch[0] + sweep < 1100) sweep = -sweep;
    ch[0] += sweep;
    bool fs_hop = fs_ms && (int32_t)(t - fs_next) >= 0;
    if (fs_hop) {
      fs_next = t + fs_ms * 1000;
      fs_hops++;
    }
    for (int k = 0; k < 2; k++) {
      // The half: T14SG ch1..4 then ch5..8; MPM counter & 1 (+1 per DATA2)
      counter += mode == 1 && k == 1;
      uint8_t half = mode == 1 ? counter & 1 : k;
      uint8_t cmd = k | half << 3 | (fs_hop ? 0x04 : mode == 1 ? 0x02 : 0);
      _sfhss_packet(pkt, id, b34, n, code, (fs_hop ? fs : ch) + 4 * half, cmd);
      uint16_t len = frame_tx_data(&_frame, pkt, sizeof(pkt), air[k]);
      if (!micros_before(t - 200)) late++;
      if (!len || radio_tx_start_at(air[k], len, t + 1600 * k) != RADIO_OK) errors++;
    }
    t += 6800;
    n += code + 2;
    if (n > 29) {
      if (n < 31) n += code + 2;
      n -= 31;
    }
  }
  if (radio_tx_wait() != RADIO_OK) errors++;
  _printf("@ok sfhss hops=%lu late=%lu errors=%lu fs_hops=%lu\r\n", h, late, errors, fs_hops);
  if (!_apply_phy()) _report_radio_error("radio init");
}

static radio_status_t _tfhss_channel(uint8_t n)
{
  _channel = 5 * (n - 1);
  return _radio_set_frequency(_ch_khz(_channel) + _trim_khz);
}

// Futaba T-FHSS test TX for tfhssrx (tfhss.h): our guess of the timing, not
// the real thing. One servo packet (type) per hop on channel n, reps packets
// 700 us apart, hops period_us apart along a row (255: the 16-channel
// list); ID 12345678, x 5A, b5..b8 01..04 as the loopback reference.
// air = 1: T-FHSS Air frames instead (tfhss.h; type ignored): servo frames
// (ch1 sweeping, the channel halves in turn), plain link frames on the list
// (row 255); TX ID 123456789, x 5A
static void _cmd_tfhss_air(uint32_t secs, uint32_t row, uint32_t period, uint32_t reps);

static void _cmd_tfhss(char* args)
{
  uint32_t secs = _number_or(&args, 10), row = _number_or(&args, 8);
  uint32_t period = _number_or(&args, 4000), type = _number_or(&args, 0);
  uint32_t reps = _number_or(&args, 1), is_air = _number_or(&args, 0);
  if (secs == 0 || secs > 600 || (row >= TFHSS_ROWS && row != TFHSS_ROW_LIST) || period < 1000 ||
      period > 100000 || type >= TFHSS_TYPE_REPLY || reps == 0 || reps > 2 ||
      reps * (is_air ? 1600 : 700) > period || is_air > 1) {
    _print("@err usage: tfhss [secs] [row] [period_us] [type] [reps] [air]\r\n");
    return;
  }
  if (is_air) {
    _cmd_tfhss_air(secs, row, period, reps);
    return;
  }
  if (!_load_preset("tfhss")) return;
  _printf("@ok tfhss secs=%lu row=%lu period=%lu type=%lu reps=%lu\r\n", secs, row, period, type,
          reps);

  uint8_t key[TFHSS_DATA_LEN] = {0, 0, 0x12, 0x34, 0x56, 0x78, 0x5A, 0, 1, 2, 3, 4};
  uint8_t field = row == TFHSS_ROW_LIST ? 0 : row;
  uint8_t plain[TFHSS_DATA_LEN] = {type | (field & 7) << 5, field >> 3};
  // One buffer per packet: the RF core reads it when the packet starts
  uint8_t pkt[TFHSS_PACKET_LEN], air[2][RADIO_MAX_PKT_LEN];
  uint16_t value = 2048;
  int sweep = 16;
  uint32_t hops = secs * 1000000 / period, late = 0, errors = 0, h = 0;
  uint32_t t = micros() + 2000;
  for (; h < hops && !_host_stop(); h++) {
    uint8_t n = tfhss_channel(row, h % (row == TFHSS_ROW_LIST ? 16 : TFHSS_CHANNELS));
    _channel = 5 * (n - 1);
    if (radio_set_frequency_start(_ch_khz(_channel) + _trim_khz) != RADIO_OK) errors++;
    if (value + sweep > 3072 || value + sweep < 1024) sweep = -sweep;
    value += sweep;
    plain[2] = h;
    plain[3] = value << 4;
    plain[4] = value >> 4;
    key[7] = n;
    tfhss_packet(pkt, plain, key);
    for (uint32_t r = 0; r < reps; r++) {
      uint16_t len = frame_tx_data(&_frame, pkt, sizeof(pkt), air[r]);
      if (!micros_before(t - 200)) late++;
      if (!len || radio_tx_start_at(air[r], len, t + 700 * r) != RADIO_OK) errors++;
    }
    t += period;
  }
  if (radio_tx_wait() != RADIO_OK) errors++;
  _printf("@ok tfhss hops=%lu late=%lu errors=%lu\r\n", h, late, errors);
  if (!_apply_phy()) _report_radio_error("radio init");
}

static void _cmd_tfhss_air(uint32_t secs, uint32_t row, uint32_t period, uint32_t reps)
{
  if (!_load_preset("tfhssair")) return;
  _printf("@ok tfhss secs=%lu row=%lu period=%lu air=1 reps=%lu\r\n", secs, row, period, reps);
  // TX ID 123456789 = 075BCD15, little-endian on air
  const uint8_t id[4] = {0x15, 0xCD, 0x5B, 0x07}, x = 0x5A;
  uint8_t key[TFHSS_AIR_DATA_LEN] = {0}, plain[TFHSS_AIR_DATA_LEN];
  for (int i = 1; i < TFHSS_AIR_DATA_LEN; i++) {
    int m = (i - 1) % 6;
    key[i] = m < 4 ? id[m] : x;  // n at 6 and 12 per packet
  }
  bool link = row == TFHSS_ROW_LIST;
  uint8_t pkt[TFHSS_AIR_LEN], air[2][RADIO_MAX_PKT_LEN];
  int16_t ch1 = 640, sweep = 8;
  uint32_t hops = secs * 1000000 / period, late = 0, errors = 0, h = 0;
  uint32_t t = micros() + 2000;
  for (; h < hops && !_host_stop(); h++) {
    uint8_t n = tfhss_channel(row, h % (link ? 16 : TFHSS_CHANNELS));
    _channel = 5 * (n - 1);
    if (radio_set_frequency_start(_ch_khz(_channel) + _trim_khz) != RADIO_OK) errors++;
    memset(plain, 0, sizeof(plain));
    if (link) {
      plain[0] = 0xF8;
      memcpy(plain + 1, id, 4);
      plain[5] = x;
      plain[6] = n;
      tfhss_air_packet(pkt, plain, (const uint8_t[TFHSS_AIR_DATA_LEN]){0});
    } else {
      // 9 slots of 11 bits (us - 880), LSB first: ch1..6 / ch11..16, ch7, ch8, ch9 / ch10
      bool half = h & 1;
      if (ch1 + sweep > 1140 || ch1 + sweep < 140) sweep = -sweep;
      ch1 += sweep;
      for (int i = 0, bit = 0; i < 9; i++) {
        uint16_t v = i == 0 && !half ? ch1 : 640;
        for (int j = 0; j < 11; j++, bit++)
          if (v >> j & 1) plain[1 + bit / 8] |= 1 << (bit % 8);
      }
      plain[0] = row << 3 | ((h & 7) == 0 ? 0x04 : 0);
      if (half) {
        plain[13] |= 0x08;
        plain[14] = 0x3F;
      }
      key[6] = key[12] = n;
      tfhss_air_packet(pkt, plain, key);
    }
    for (uint32_t r = 0; r < reps; r++) {
      uint16_t len = frame_tx_data(&_frame, pkt, sizeof(pkt), air[r]);
      if (!micros_before(t - 200)) late++;
      if (!len || radio_tx_start_at(air[r], len, t + 1600 * r) != RADIO_OK) errors++;
    }
    t += period;
  }
  if (radio_tx_wait() != RADIO_OK) errors++;
  _printf("@ok tfhss hops=%lu late=%lu errors=%lu\r\n", h, late, errors);
  if (!_apply_phy()) _report_radio_error("radio init");
}

// T-FHSS RX, blocking (docs/bench.md): parked on channel n, or following the
// hops. A TX packet (type below TFHSS_TYPE_REPLY, row field 0..30) gives the
// next channel from its row (the 16-channel list on every other try: the
// receiver's other mode) and the TX's key syndrome; the next TX packet on
// that channel with the same key syndrome confirms the lock. After each TX
// packet the RX goes straight to the next channel, before printing the
// packet (a line blocks the loop for some 350 us at 921600 baud, too long
// for SR's 1.2 ms frames): the receiver's replies come there, about 1.9 ms
// after the TX packet and before the TX's own. Hop period unknown: back to
// n after TFHSS_WAIT_US without a TX packet; the shortest of
// TFHSS_PERIOD_SAMPLES times between TX packets on consecutive hops is the
// period (one may span a whole cycle of short hops). Then a hop without its
// TX packet by TFHSS_LATE_US after the expected sync word moves on, same
// timing, TFHSS_CHANNELS in a row: parked again.
// air = 1: T-FHSS Air (tfhss.h): 20 bytes read (TX packets: 17), row = byte
// 0 >> 3, 31 = a plain link frame on the list; nothing tells a TX packet
// from a reply but the lock, and the reply comes first on a channel (5..9 ms
// after the TX packet on the one before): before locking, the RX stays
// TFHSS_AIR_SETTLE_US after the last TX-like packet, the last one wins
#define TFHSS_WAIT_US 50000
#define TFHSS_PERIOD_SAMPLES 4
// After the expected sync word: the packet (14 bytes at 384 kbps, 290 us),
// radio_receive()'s delay and some slack. At most the period minus the
// retune time (500 us on the CC2652; SR: 1200 us)
#define TFHSS_LATE_US 500
// Air: 20 bytes at 128 kbps, 1.25 ms
#define TFHSS_AIR_LATE_US 1600
#define TFHSS_AIR_SETTLE_US 10500
// Surface bind (plain type 8 / 9 packets, from the sync word): straight to
// the next list channel, where the receiver replies (it hops first, then
// ~840 us: R334SBS fffe96b8) and the TX's next bind packet comes 3 ms after
// this one (4PM Plus: channel 1 every 48 ms = 16 x 3 ms); none there 600 us
// late: parked again
#define TFHSS_BIND_PERIOD_US 3000
#define TFHSS_BIND_LATE_US 600
// fakerx = 1 (Surface, follow): a receiver in link mode then linked, to test
// a TX with replies (doc/futaba.md, the MULTI bench's fake R334SBS): to a
// plain bind packet the bind reply (type 24 / 25, the packet's ID, x and
// channel byte, our ID TFHSS_FAKE_RX_ID, plain) on the next list channel;
// a bind packet with byte 1 bit 7 after a reply = linked (no more bind
// replies). Linked, each TX packet is checked with the full key 00 00 ID x
// n RXID (data_ok / data_bad) and a good servo packet (type 0) gets the
// telemetry reply (type 16, group << 4, 4 S.BUS2 slots: slot 0 = 5.0 V,
// bytes 10 / 11 = 40 05 every other one, else 00 64 = link quality 100 %),
// keyed 00 00 RXID x n ID, on the next channel of the row. Both replies go
// out reply_us after the packet's sync word (R334SBS: 1906 us between the
// sync words), TFHSS_TX_SYNC_US = the start-to-sync time of radio_tx_start_at()
#define TFHSS_FAKE_RX_ID 231602546UL  // tegots123's R334SBS
#define TFHSS_REPLY_US 1906
#define TFHSS_TX_SYNC_US 227  // 102 us PA start + 4 preamble + 2 sync bytes at 384 kbps

// A reply waiting for the next hop: sent on channel n before the RX starts
static uint8_t _tf_reply[RADIO_MAX_PKT_LEN], _tf_reply_n;
static uint16_t _tf_reply_len;
static uint32_t _tf_reply_at, _tf_replies_sent, _tf_replies_late;

static void _tfhss_reply(const uint8_t* plain, const uint8_t* key, uint8_t n, uint32_t at)
{
  uint8_t pkt[TFHSS_PACKET_LEN];
  tfhss_packet(pkt, plain, key);
  _tf_reply_len = frame_tx_data(&_frame, pkt, sizeof(pkt), _tf_reply);
  _tf_reply_n = n;
  _tf_reply_at = at;
}

// RX on channel n (the reply first if one waits for n)
static void _tfhss_hop(uint8_t n, uint16_t rx_len)
{
  _radio_rx_stop();
  _tfhss_channel(n);
  if (_tf_reply_len && _tf_reply_n == n) {
    if (!micros_before(_tf_reply_at - 150)) _tf_replies_late++;
    if (radio_tx_start_at(_tf_reply, _tf_reply_len, _tf_reply_at) == RADIO_OK) _tf_replies_sent++;
  }
  _tf_reply_len = 0;
  _radio_rx_start(rx_len);
}

// A packet's sender: TX (*row, *syn = its key syndrome on channel c) or not
static bool _tfhss_tx(const uint8_t* p, bool air, bool list, uint8_t c, uint8_t* row,
                      uint16_t* syn)
{
  if (!air) {
    *row = list ? TFHSS_ROW_LIST : tfhss_row(p);
    *syn = tfhss_key_syndrome(p, c);
    return tfhss_type(p) < TFHSS_TYPE_REPLY && tfhss_row(p) < TFHSS_ROWS;
  }
  uint8_t r = tfhss_air_row(p);
  if (r == TFHSS_AIR_ROW_LINK) {
    *row = TFHSS_ROW_LIST;
    *syn = tfhss_air_key_syndrome(p, TFHSS_AIR_LEN, 0);  // plain: 0
    return *syn == 0;
  }
  *row = r;
  *syn = tfhss_air_key_syndrome(p, TFHSS_AIR_LEN, c);
  return true;
}

static void _cmd_tfhssrx(char* args)
{
  uint32_t secs = _number_or(&args, 10), park = _number_or(&args, 10);
  uint32_t follow = _number_or(&args, 1), air = _number_or(&args, 0);
  uint32_t fakerx = _number_or(&args, 0), reply_us = _number_or(&args, TFHSS_REPLY_US);
  if (secs > 3600 || park == 0 || park > TFHSS_CHANNELS || follow > 1 || air > 1 || fakerx > 1 ||
      (fakerx && (air || !follow)) || reply_us < 600 || reply_us > 2600) {
    _print("@err usage: tfhssrx [secs] [n] [follow] [air] [fakerx] [reply_us]\r\n");
    return;
  }
  if (!_load_preset(air ? "tfhssair" : "tfhss")) return;
  uint32_t late_us = air ? TFHSS_AIR_LATE_US : TFHSS_LATE_US;
  _rx_len = air ? TFHSS_AIR_REPLY_LEN : TFHSS_PACKET_LEN;
  _rx_fixed = true;
  uint16_t rx_len = frame_rx_len(&_frame, _rx_len);
  uint8_t c = park;
  if (_tfhss_channel(c) != RADIO_OK || _radio_rx_start(rx_len) != RADIO_OK) {
    _report_radio_error("tfhssrx");
    return;
  }
  _printf("@ok tfhssrx secs=%lu n=%lu follow=%lu air=%lu fakerx=%lu\r\n", secs, park, follow, air,
          fakerx);
  // fakerx: our ID, the TX's ID and x from its bind packets, linked
  const uint8_t rx_id[4] = {(uint8_t)TFHSS_FAKE_RX_ID, (uint8_t)(TFHSS_FAKE_RX_ID >> 8),
                            (uint8_t)(TFHSS_FAKE_RX_ID >> 16), (uint8_t)(TFHSS_FAKE_RX_ID >> 24)};
  uint8_t tx_id[4] = {0}, tx_x = 0;
  bool replied = false, linked = false;
  uint32_t bind_replies = 0, data_ok = 0, data_bad = 0, telem = 0;
  _tf_reply_len = 0;
  _tf_replies_sent = _tf_replies_late = 0;

  // Locked on a TX: its key syndrome, the row (or TFHSS_ROW_LIST); the
  // channel hop_c first heard at t_hop; misses hops since. Air before
  // locking: the candidate TX packet (cand), heard at t_cand
  bool locked = false, confirmed = false, try_list = false, cand = false;
  uint8_t row = 0, hop_c = 0, cand_row = 0;
  uint16_t key_syn = 0, cand_syn = 0;
  uint32_t t_hop = 0, t_deadline = 0, misses = 0, t_cand = 0;
  uint32_t period = 0, period_min = 0, samples = 0;
  uint32_t packets = 0, tx = 0, replies = 0, missed = 0, locks = 0, tries = 0, restarts = 0;
  // Surface bind followed: the last bind packet's sync time
  bool bind = false;
  uint32_t t_bind = 0, binds = 0, bind_hops = 0, bind_lost = 0;
  radio_packet_t pkt;
  uint32_t t_end = micros() + secs * 1000000;
  while ((secs == 0 || micros_before(t_end)) && !_host_stop()) {
    bool lock = false;
    uint16_t syn = 0;
    uint8_t prow = 0;
    if (_radio_receive(&pkt)) {
      int rx_channel = _channel;
      uint8_t p[FRAME_PAYLOAD_MAX], len;
      uint16_t pcf;
      bool move = false;
      if (frame_decode_pcf(&_frame, pkt.data, pkt.len, _rx_len, p, &len, &pcf) != FRAME_SHORT &&
          len >= _rx_len) {
        packets++;
        if (!air && follow && (tfhss_type(p) & 0x1E) == 8 && tfhss_syndrome(p) == 0) {
          // A plain bind packet: the next list channel at once (the reply,
          // then the TX's next bind packet)
          bind_hops += bind;
          binds++;
          tx++;
          bind = true;
          t_bind = pkt.timestamp_us;
          locked = cand = false;
          c = tfhss_next(TFHSS_ROW_LIST, c);
          if (fakerx && (p[1] & 0x80) && replied) linked = true;
          if (fakerx && !linked && !(replied && (p[1] & 0x80))) {
            uint8_t r[TFHSS_DATA_LEN], zero[TFHSS_DATA_LEN] = {0};
            memcpy(tx_id, p + 2, 4);
            tx_x = p[6];
            r[0] = tfhss_type(p) == 9 ? 25 : 24;
            r[1] = ((p[1] >> 4 & 7) == 1) << 4;
            memcpy(r + 2, p + 2, 5);
            r[7] = p[7] & 0x1F;
            memcpy(r + 8, rx_id, 4);
            _tfhss_reply(r, zero, c, pkt.timestamp_us + reply_us - TFHSS_TX_SYNC_US);
            replied = true;
            bind_replies++;
          }
          _tfhss_hop(c, rx_len);
          _report_packet_on(&pkt, rx_channel);
          continue;
        }
        bool is_tx = _tfhss_tx(p, air, try_list, c, &prow, &syn);
        bool mine = is_tx && (!locked || syn == key_syn);
        if (fakerx && linked && is_tx && (tfhss_type(p) & 0x1E) == 0) {
          // Servo packet: the full key; type 0 -> the telemetry reply on the next channel
          uint8_t key[TFHSS_DATA_LEN] = {0, 0, tx_id[0], tx_id[1], tx_id[2], tx_id[3], tx_x, c,
                                         rx_id[0], rx_id[1], rx_id[2], rx_id[3]};
          uint8_t pl[TFHSS_DATA_LEN];
          for (int i = 0; i < TFHSS_DATA_LEN; i++) pl[i] = p[i] ^ key[i];
          bool ok = tfhss_crc(pl, TFHSS_DATA_LEN, 0xFFFF) == (p[12] | p[13] << 8);
          ok ? data_ok++ : data_bad++;
          if (ok && tfhss_type(p) == 0) {
            uint8_t n = tfhss_next(prow, c), g = telem & 7, r[TFHSS_DATA_LEN] = {0};
            uint8_t rkey[TFHSS_DATA_LEN] = {0, 0, rx_id[0], rx_id[1], rx_id[2], rx_id[3], tx_x, n,
                                            tx_id[0], tx_id[1], tx_id[2], tx_id[3]};
            r[0] = TFHSS_TYPE_REPLY;
            r[1] = g << 4;
            if (g == 0) {
              r[2] = 0xC0;
              r[3] = 50;
            }
            if (telem & 1) {
              r[10] = 0x40;
              r[11] = 5;
            } else {
              r[11] = 100;
            }
            _tfhss_reply(r, rkey, n, pkt.timestamp_us + reply_us - TFHSS_TX_SYNC_US);
            telem++;
          }
        }
        tx += is_tx && (!air || mine);
        replies += air ? locked && !mine : tfhss_type(p) >= TFHSS_TYPE_REPLY;
        move = follow && mine;
        if (move && air && !locked) {
          // Before locking: wait for a later one on this channel
          cand = true;
          cand_row = prow;
          cand_syn = syn;
          t_cand = pkt.timestamp_us;
          move = false;
        }
      }
      if (move) {
        if (!locked) {
          lock = true;
          t_hop = pkt.timestamp_us;
        } else if (c != hop_c) {
          // The first TX packet on a new hop
          uint32_t dt = pkt.timestamp_us - t_hop;
          if (!confirmed) {
            confirmed = true;
            locks++;
            _printf("@lock %lu n=%u row=%u key=%04x\r\n", pkt.timestamp_us, c, prow, key_syn);
          }
          if (!period) {
            if (!samples++ || dt < period_min) period_min = dt;
            if (samples == TFHSS_PERIOD_SAMPLES) {
              period = period_min;
              _printf("@period %lu us=%lu\r\n", pkt.timestamp_us, period);
            }
          } else if (misses == 0 && dt < period_min * 3 / 2) {
            period = (7 * period + dt) / 8;
            if (dt < period_min) period_min = dt;
          }
          hop_c = c;
          t_hop = pkt.timestamp_us;
          misses = 0;
        }
        if (!lock) {
          row = prow;
          c = tfhss_next(row, c);
          _tfhss_hop(c, rx_len);
          t_deadline = period ? t_hop + period + (period - period_min) + late_us
                              : micros() + TFHSS_WAIT_US;
        }
      }
      _report_packet_on(&pkt, rx_channel);
    } else if (bind && !micros_before(t_bind + TFHSS_BIND_PERIOD_US + TFHSS_BIND_LATE_US)) {
      bind = false;
      bind_lost++;
      c = park;
      _tfhss_hop(c, rx_len);
    } else if (cand && !micros_before(t_cand + TFHSS_AIR_SETTLE_US)) {
      lock = true;
      prow = cand_row;
      syn = cand_syn;
      t_hop = t_cand;
    } else if (locked && !micros_before(t_deadline)) {
      // No TX packet on this hop
      missed += confirmed;
      if (!confirmed || !period || ++misses >= TFHSS_CHANNELS) {
        if (!confirmed && !air) try_list = !try_list;
        locked = false;
        c = park;
      } else {
        c = tfhss_next(row, c);
        t_deadline = t_hop + (misses + 1) * period + (period - period_min) + late_us;
      }
      _tfhss_hop(c, rx_len);
    } else if (!radio_rx_active()) {
      restarts++;
      _radio_rx_start(rx_len);
    }
    if (lock) {
      // Locks on a first TX packet (syn, prow) heard on c at t_hop
      locked = true;
      confirmed = false;
      cand = false;
      tries++;
      key_syn = syn;
      hop_c = c;
      misses = 0;
      row = prow;
      c = tfhss_next(row, c);
      _tfhss_hop(c, rx_len);
      t_deadline = micros() + TFHSS_WAIT_US;
    }
  }
  _radio_rx_stop();
  _printf("@end tfhssrx packets=%lu tx=%lu replies=%lu missed=%lu locks=%lu tries=%lu period=%lu "
          "period_min=%lu restarts=%lu binds=%lu bind_hops=%lu bind_lost=%lu\r\n",
          packets, tx, replies, missed, locks, tries, period, period_min, restarts, binds, bind_hops,
          bind_lost);
  if (fakerx)
    _printf("@ev fakerx bind_replies=%lu linked=%u data_ok=%lu data_bad=%lu telem=%lu sent=%lu "
            "late=%lu\r\n",
            bind_replies, linked, data_ok, data_bad, telem, _tf_replies_sent, _tf_replies_late);
  _tfhss_channel(park);
}

// FrSky ACCESS RX (access.h, doc/access.md), blocking: the TX's control
// frames (sync D391) and the receivers' replies (89CB, the alternative RX
// sync word) on one channel, or following the hops. Every frame printed as
//   @af <t> <ch> <frame> hw=<ok|bad> crc=<ok|bad|-> rssi=<dBm> [foff=<kHz>]
//       [id=<id>.<byte 2> key=<k> hop=<index>/<skip> at=<cur|next|-> mode=<m>]
//       [rx_rssi=<dBm> | adc=<n>]
// frame: the bytes after the length byte, as sent (XOR not undone); hw: the
// CC2500 CRC; crc: the frame's own (D16) CRC; the bracket for a control
// frame (33 or 23 bytes, not 03 01): at = cur if the hop index is the
// channel the frame came on, next if it is the one after (else -); for a
// reply (18 bytes, not 03 01): byte 3, the RSSI the receiver measures or
// an ADC value (bit 7 clear).
// Parked on ch, or (ch 255) scanning: ch 100, 101... every ACCESS_PARK_US
// (one channel in 5 is on a TX's hop list: id % 5). follow: a control frame
// with a good CRC locks on its id, the RX hops with the TX from the hop
// state (each frame tells it), staying on the frame's channel for the reply
// first (tlm, not in race mode) up to ACCESS_TLM_US after it. A hop without
// its frame by ACCESS_LATE_US after its expected sync word moves on (period:
// measured, from nominal 6975 / 3975 us); ACCESS_HOPS in a row: lost.
// accstrx [secs] [ch] [follow] [lbt]: the same for ACCST D16 v2 (presets
// frskyx2 / frskyx2eu): same id, hop table (LBT: other skips), hop state
// and CRC, no XOR, 29-byte frames every ~9 ms, printed as @xf with
// mode=fcc|lbt; one sync word, replies not waited for (no tlm)
#define ACCESS_PARK_US 400000  // one cycle of 47 hops is 328 ms
#define ACCESS_SCAN_FIRST 100
// The frame reaches radio_receive() after its last byte: a control frame
// (33 bytes, length and CRC) takes 2.3 ms after the sync word
#define ACCESS_LATE_US (700 + 2600)
#define ACCESS_TLM_US 6300
#define ACCESS_PERIOD_US 6975
#define ACCESS_RACE_PERIOD_US 3975

static radio_status_t _access_channel(uint8_t ch)
{
  _channel = ch;
  return _radio_set_frequency(_ch_khz(ch) + _trim_khz);
}

static void _access_retune(uint8_t ch)
{
  _radio_rx_stop();
  _access_channel(ch);
  _rx_start();
}

// accessrx and accstrx: d16 = 0 ACCESS, 1 ACCST D16 FCC, 2 ACCST D16 LBT
static void _frsky_follow(char* args, bool accst)
{
  const char* cmd = accst ? "accstrx" : "accessrx";
  const char* tag = accst ? "@xf" : "@af";
  uint32_t secs = _number_or(&args, 10), park = _number_or(&args, 255);
  uint32_t follow = _number_or(&args, 1), opt = _number_or(&args, accst ? 0 : 1);
  bool scan = park == 255;
  if (secs > 3600 || (park > ACCESS_BIND_CH && !scan) || follow > 1 || opt > 1 || _sx) {
    _printf("@err usage: %s [secs] [ch, 255 = scan] [follow] %s (chip cc2652)\r\n", cmd,
            accst ? "[lbt]" : "[tlm]");
    return;
  }
  uint32_t d16 = accst ? 1 + opt : 0, tlm = accst ? 0 : opt;
  if (!_load_preset(d16 == 1 ? "frskyx2" : d16 == 2 ? "frskyx2eu" : "access")) return;
  if (!d16) radio_set_rx_sync_alt((uint32_t)ACCESS_SYNC_RX << 16 | ACCESS_SYNC_RX);
  _rx_len = ACCESS_FRAME_MAX + 1;  // the length byte too
  _rx_fixed = false;
  _rx_raw = 0;
  uint8_t c = scan ? ACCESS_SCAN_FIRST : park;
  if (_access_channel(c) != RADIO_OK || !_rx_start()) {
    _report_radio_error(cmd);
    radio_set_rx_sync_alt(0);
    return;
  }
  if (accst)
    _printf("@ok accstrx secs=%lu ch=%lu follow=%lu lbt=%lu\r\n", secs, park, follow, d16 == 2);
  else
    _printf("@ok accessrx secs=%lu ch=%lu follow=%lu tlm=%lu\r\n", secs, park, follow, tlm);

  // Locked on lock_id (its table): listening for hop index li, expected
  // at t_exp; after a control frame on its channel until t_tlm (wait_tlm)
  uint8_t table[ACCESS_HOPS];
  bool locked = false, wait_tlm = false, have_table = false;
  uint16_t lock_id = 0, table_id = 0;
  uint8_t skip = 1, li = 0, last_ci = 0, misses = 0;
  uint32_t period = ACCESS_PERIOD_US, t_exp = 0, t_tlm = 0, t_last = 0, t_park = micros();
  // D16: 38 bytes at 100 kbps (3 ms after the sync word), cycle 47 x 9 ms
  uint32_t late_us = d16 ? 700 + 3300 : ACCESS_LATE_US;
  uint32_t park_us = d16 ? 450000 : ACCESS_PARK_US;
  uint32_t frames = 0, control = 0, telemetry = 0, setup = 0, hw_bad = 0, crc_bad = 0;
  uint32_t missed = 0, locks = 0, lost = 0, restarts = 0, at_cur = 0, at_next = 0, at_none = 0;
  radio_packet_t pkt;
  uint32_t t_end = micros() + secs * 1000000;
  while ((secs == 0 || micros_before(t_end)) && !_host_stop()) {
    if (_radio_receive(&pkt)) {
      uint8_t rx_ch = _channel;
      uint8_t p[FRAME_PAYLOAD_MAX], len;
      uint16_t pcf;
      frame_result_t res = frame_decode_pcf(&_frame, pkt.data, pkt.len, _rx_len, p, &len, &pcf);
      if (res == FRAME_SHORT || len < 2) continue;
      frames++;
      _led_event(res == FRAME_OK ? BENCH_LED_RX : BENCH_LED_RX_BAD);
      const uint8_t* f = p + 1;
      uint8_t n = len - 1;
      bool is_setup = n >= 2 && access_is_setup(f);
      bool tlm_len = n == ACCESS_TELEMETRY_LEN && !is_setup;
      uint8_t key_rx = tlm_len ? access_key_rx(access_id(f)) : 0;
      bool hw = res == FRAME_OK;
      bool crc = n >= 5 && (tlm_len ? access_tlm_crc_ok(f, n, key_rx) : access_crc_ok(f, n));
      hw_bad += !hw;
      crc_bad += hw && !crc;
      bool is_control = crc && !is_setup &&
                        (d16 ? n == ACCESS_D16_LEN
                             : (n == ACCESS_CONTROL_LEN || n == ACCESS_RACE_LEN));
      bool is_tlm = crc && !is_setup && !d16 && n == ACCESS_TELEMETRY_LEN;
      setup += crc && is_setup;
      control += is_control;
      telemetry += is_tlm;
      uint8_t key = 0, idx = 0, sk = 0, mode = 0;
      const char* at = "-";
      if (is_control) {
        uint16_t id = access_id(f);
        key = d16 ? 0 : access_key_tx(id);
        access_hop_state(f, key, &idx, &sk);
        mode = d16 ? 0 : access_mode(f, key);
        if (!have_table || table_id != id) {
          access_hop_table_ex(id, d16 == 2, table);
          table_id = id;
          have_table = true;
        }
        uint8_t pidx = (idx + ACCESS_HOPS - (sk ? sk : 1) % ACCESS_HOPS) % ACCESS_HOPS;
        int ci = -1;
        if (idx < ACCESS_HOPS && table[idx] == rx_ch) {
          at = "cur";
          at_cur++;
          ci = idx;
        } else if (idx < ACCESS_HOPS && table[pidx] == rx_ch) {
          at = "next";
          at_next++;
          ci = pidx;
        } else {
          at_none++;
        }
        if (follow && ci >= 0 && (!locked || id == lock_id)) {
          if (locked && sk == skip) {
            uint8_t k = access_hops_between(last_ci, ci, sk);
            uint32_t dt = pkt.timestamp_us - t_last;
            if (k > 0 && k <= 4) {
              dt /= k;
              if (dt > period * 3 / 4 && dt < period * 5 / 4) period = (7 * period + dt) / 8;
            }
          } else if (!locked) {
            locks++;
            period = d16                        ? ACCESS_D16_PERIOD_US
                     : mode == ACCESS_MODE_RACE ? ACCESS_RACE_PERIOD_US
                                                : ACCESS_PERIOD_US;
            _printf("@lock %lu ch=%u id=%04x.%02x skip=%u at=%s\r\n", pkt.timestamp_us, rx_ch, id,
                    f[2], sk, at);
          }
          locked = true;
          lock_id = id;
          skip = sk;
          last_ci = ci;
          t_last = pkt.timestamp_us;
          misses = 0;
          li = access_next(ci, skip);
          t_exp = t_last + period;
          if (tlm && mode != ACCESS_MODE_RACE) {
            wait_tlm = true;
            t_tlm = t_last + ACCESS_TLM_US;
          } else {
            wait_tlm = false;
            _access_retune(table[li]);
          }
        }
      } else if (is_tlm && locked && wait_tlm && access_id(f) == lock_id) {
        // The reply: on to the next hop at once
        wait_tlm = false;
        _access_retune(table[li]);
      }
      _printf("%s %lu %u ", tag, pkt.timestamp_us, rx_ch);
      _print_hex(f, n);
      _printf(" hw=%s crc=%s rssi=%d", hw ? "ok" : "bad", n >= 5 ? (crc ? "ok" : "bad") : "-",
              pkt.rssi);
      if (pkt.freq_offset != RADIO_FREQ_OFFSET_NONE) _printf(" foff=%d", pkt.freq_offset);
      if (is_control)
        _printf(" id=%04x.%02x key=%02x hop=%u/%u at=%s mode=%s", access_id(f), f[2], key, idx, sk,
                at,
                d16 == 1                   ? "fcc"
                : d16 == 2                 ? "lbt"
                : mode == ACCESS_MODE_RACE ? "race"
                : mode == ACCESS_MODE_24CH ? "24"
                : mode == ACCESS_MODE_16CH ? "16"
                                           : "8");
      if (is_tlm) {
        uint8_t b3 = f[3] ^ key_rx;
        if (b3 & 0x80) _printf(" rx_rssi=%d", (b3 & 0x7F) - 120);
        else _printf(" adc=%u", b3);
      }
      _print("\r\n");
    } else if (wait_tlm && !micros_before(t_tlm)) {
      wait_tlm = false;
      _access_retune(table[li]);
    } else if (locked && !wait_tlm && !micros_before(t_exp + late_us)) {
      // No frame on hop li
      missed++;
      if (++misses >= ACCESS_HOPS) {
        locked = false;
        lost++;
        c = scan ? ACCESS_SCAN_FIRST : park;
        t_park = micros();
        _printf("@lost %lu\r\n", t_park);
        _access_retune(c);
      } else {
        li = access_next(li, skip);
        t_exp += period;
        _access_retune(table[li]);
      }
    } else if (!locked && scan && !micros_before(t_park + park_us)) {
      c = c >= ACCESS_SCAN_FIRST + 9 ? ACCESS_SCAN_FIRST : c + 1;
      t_park = micros();
      _access_retune(c);
    } else if (!radio_rx_active()) {
      restarts++;
      _rx_start();
    }
  }
  _radio_rx_stop();
  radio_set_rx_sync_alt(0);
  _printf("@end %s frames=%lu control=%lu telemetry=%lu setup=%lu hw_bad=%lu crc_bad=%lu "
          "missed=%lu locks=%lu lost=%lu period=%lu at_cur=%lu at_next=%lu at_none=%lu "
          "restarts=%lu\r\n",
          cmd, frames, control, telemetry, setup, hw_bad, crc_bad, missed, locks, lost, period, at_cur,
          at_next, at_none, restarts);
}

// FASST RX (bench_fasst.c), blocking
static void _cmd_fasstrx(char* args)
{
  fasst_rx_cfg_t cfg;
  cfg.secs = _number_or(&args, 10);
  cfg.k = _number_or(&args, 0);
  cfg.bytes = _number_or(&args, FASST_PACKET_LEN + 1);
  cfg.rx_bw = _number_or(&args, 100);
  cfg.sync_threshold = _number_or(&args, 0);
  cfg.follow = _number_or(&args, 1);
  uint32_t fasstest = _number_or(&args, 0);
  cfg.fasstest = fasstest != 0;
  cfg.chips = fasstest == 2 ? FASST_BARKER_7 : FASST_BARKER_11;
  cfg.stop = _host_stop;
  if (cfg.secs > 3600 || cfg.k >= (cfg.fasstest ? FASSTEST_CHANNELS : FASST_HOPS) || cfg.bytes == 0 ||
      cfg.bytes > FASST_RX_BYTES_MAX || cfg.rx_bw < 64 || cfg.rx_bw > 103 || cfg.sync_threshold > 0x7F || fasstest > 2) {
    _print("@err usage: fasstrx [secs] [k] [bytes] [rx_bw] [syncthr] [follow] [fasstest]\r\n");
    return;
  }
  _job_stop();
  _printf("@ok fasstrx secs=%lu k=%u bytes=%u rx_bw=%u syncthr=0x%02x follow=%u fasstest=%lu "
          "chips=%u sync=%08lx\r\n",
          cfg.secs, cfg.k, cfg.bytes, cfg.rx_bw, cfg.sync_threshold, cfg.follow, fasstest, cfg.chips,
          fasst_rx_sync_word(cfg.chips));
  fasst_rx_run(&cfg, _printf);
  if (_phy_ok && !_apply_phy()) _report_radio_error("radio init");
}

// Hop table for fhrx / fhtx (bench_fhss.c)
static void _cmd_fhtab(char* args)
{
  uint32_t n;
  if (!_number(&args, &n) || n == 0 || n > FHSS_HOPS) {
    _printf("@err usage: fhtab <hops 1..%d>\r\n", FHSS_HOPS);
    return;
  }
  for (int i = 0; i < FHSS_HOPS; i++) dsss_hop_table[i] = (dsss_hop_t){.ch = FHSS_CH_NONE};
  dsss_hop_count = n;
  dsss_hop_cand_count = 0;
  dsss_hop_bind.secs = 0;
  dsss_hop_probe.n = 0;
  _printf("@ok fhtab hops=%u\r\n", dsss_hop_count);
}

static void _cmd_fhhop(char* args)
{
  uint32_t i, ch;
  uint8_t code[8];
  int n = 0;
  if (!_number(&args, &i) || i >= dsss_hop_count || !_number(&args, &ch) || ch > 82 ||
      ((n = _hex(args, code, sizeof(code))) != 0 && n != sizeof(code))) {
    _print("@err usage: fhhop <i (below fhtab's n)> <ch 0..82> [code: 8 bytes hex]\r\n");
    return;
  }
  dsss_hop_table[i] = (dsss_hop_t){.ch = ch, .code = n ? dsss_hop_code(code) : 0};
  _printf("@ok fhhop %lu ch=%lu code=%08lx%08lx\r\n", i, ch, (uint32_t)(dsss_hop_table[i].code >> 32),
          (uint32_t)dsss_hop_table[i].code);
}

static void _cmd_fhcand(char* args)
{
  uint32_t i;
  uint8_t code[8];
  if (!_number(&args, &i) || i >= FHSS_CANDS || i > dsss_hop_cand_count ||
      _hex(args, code, sizeof(code)) != sizeof(code)) {
    _printf("@err usage: fhcand <i 0..%d, in turn> <code: 8 bytes hex>\r\n", FHSS_CANDS - 1);
    return;
  }
  dsss_hop_cand[i] = dsss_hop_code(code);
  if (i == dsss_hop_cand_count) dsss_hop_cand_count++;
  _printf("@ok fhcand %lu cands=%u\r\n", i, dsss_hop_cand_count);
}

// Gap survey of the next fhrx runs (bench_fhss.h)
static void _cmd_fhgap(char* args)
{
  dsss_hop_gap_t g = {0};
  uint32_t mode = _number_or(&args, 0);
  g.mode = mode;
  g.ms = _number_or(&args, 700);
  g.dbm = -(int)_number_or(&args, 65);
  bool ok = mode <= 2 && g.ms > 0 && g.ms <= 2000;
  if (mode == 1) {
    g.first = _number_or(&args, 0);
    g.last = _number_or(&args, 82);
    ok = ok && g.first <= g.last && g.last <= 82;
  } else if (mode == 2) {
    uint32_t ch;
    g.max_raw = 16;
    while (g.n_chs < FHSS_GAP_CHS && _number(&args, &ch)) {
      if (ch > 82) ok = false;
      g.chs[g.n_chs++] = ch;
    }
    ok = ok && g.n_chs;
  }
  if (!ok) {
    _print("@err usage: fhgap 0 | fhgap 1 [ms] [-dBm] [first] [last] | fhgap 2 [ms] [-dBm] <ch> [ch...]\r\n");
    return;
  }
  dsss_hop_gap = g;
  _printf("@ok fhgap mode=%u ms=%u dbm=%d first=%u last=%u chs=%u\r\n", g.mode, g.ms, g.dbm, g.first,
          g.last, g.n_chs);
}

// Preamble-less 64-chip DSSS follower (bench_fhss.c), blocking
static void _cmd_fhrx(char* args)
{
  dsss_hop_rx_cfg_t cfg = {.stop = _host_stop};
  cfg.secs = _number_or(&args, 10);
  cfg.period_ns = _number_or(&args, 23717500);
  cfg.frame_bits = _number_or(&args, 162);
  cfg.start = _number_or(&args, 0);
  uint32_t raw = _number_or(&args, 0);
  cfg.raw = raw == 1;
  if (_sx || raw > 1 || cfg.period_ns < 2000000 || cfg.period_ns > 200000000 || cfg.frame_bits < 40 ||
      cfg.frame_bits > 170 || cfg.start >= FHSS_HOPS) {
    _print("@err usage: fhrx [secs] [period_ns] [frame_bits 40..170] [start hop] [raw 0|1] (CC26xx radio)\r\n");
    return;
  }
  _job_stop();
  _printf("@ok fhrx secs=%lu period_ns=%lu frame_bits=%u start=%u hops=%u raw=%u\r\n", cfg.secs,
          cfg.period_ns, cfg.frame_bits, cfg.start, dsss_hop_count, cfg.raw);
  dsss_hop_rx_run(&cfg, _printf);
  if (_phy_ok && !_apply_phy()) _report_radio_error("radio init");
}

// Bind bursts of the next fhtx runs (bench_fhss.h)
static void _cmd_fhbind(char* args)
{
  dsss_hop_bind_t b = {0};
  uint32_t secs, on, every;
  bool ok = _number(&args, &secs) && secs <= 600;
  if (ok && secs) {
    ok = _number(&args, &on) && _number(&args, &every) && on > 0 && on <= every && every <= 60000 &&
         _hex(args, b.packet, sizeof(b.packet)) == sizeof(b.packet);
    b.secs = secs;
    b.on_ms = on;
    b.every_ms = every;
  }
  if (!ok) {
    _printf("@err usage: fhbind 0 | fhbind <secs 1..600> <on_ms> <every_ms, 60000 at most> <packet: %d bytes hex>\r\n",
            FHSS_BIND_BYTES);
    return;
  }
  dsss_hop_bind = b;
  _printf("@ok fhbind secs=%u on_ms=%u every_ms=%u packet=", b.secs, b.on_ms, b.every_ms);
  _print_hex(b.packet, sizeof(b.packet));
  _print("\r\n");
}

// Probe of the next fhtx runs (bench_fhss.h)
static void _cmd_fhprobe(char* args)
{
  uint32_t v[6] = {0};
  bool ok = _number(&args, &v[0]) && v[0] <= dsss_hop_cand_count;
  if (ok && v[0]) {
    for (int i = 1; i < 6; i++) ok = ok && _number(&args, &v[i]);
    ok = ok && v[1] < dsss_hop_count && v[2] && v[2] <= 255 && v[3] <= 60000 && v[4] < dsss_hop_count &&
         v[5] <= FHSS_PROBE_PAD && v[5] % 8 == 0;
  }
  if (!ok) {
    _printf("@err usage: fhprobe 0 | fhprobe <codes, fhcand's %u at most> <hop> <cycles each> <lead_ms>"
            " <silent hops after it> <pad chips 0|8|16|24>\r\n", dsss_hop_cand_count);
    return;
  }
  dsss_hop_probe = (dsss_hop_probe_t){.n = v[0], .hop = v[1], .reps = v[2], .lead_ms = v[3], .silent = v[4], .pad = v[5]};
  _printf("@ok fhprobe n=%lu hop=%lu reps=%lu lead_ms=%lu silent=%lu pad=%lu\r\n", v[0], v[1], v[2], v[3], v[4], v[5]);
}

// FHSS-1 transmitter on the hop table (bench_fhss.c), blocking
static void _cmd_fhtx(char* args)
{
  dsss_hop_tx_cfg_t cfg = {.stop = _host_stop, .tx_power = _tx_power};
  static const uint16_t rest[8] = {1215, 1215, 736, 1215, 1215, 1215, 1215, 1215};
  cfg.secs = _number_or(&args, 10);
  cfg.period_ns = _number_or(&args, 23717500);
  cfg.header = _number_or(&args, 0x8E57AB98);  // RDS 8000 (doc/sanwa)
  cfg.sweep = _number_or(&args, 0);
  bool ok = true;
  for (int i = 0; i < 8; i++) {
    cfg.values[i] = _number_or(&args, rest[i]);
    ok = ok && cfg.values[i] < 2048;
  }
  if (_sx || !ok || cfg.period_ns < 12000000 || cfg.period_ns > 200000000) {
    _print("@err usage: fhtx [secs] [period_ns 12..200 ms] [header 32 bits] [sweep 0|1]"
           " [values E A T R 5 6 7 8, 0..2047] (CC26xx radio)\r\n");
    return;
  }
  _job_stop();
  _printf("@ok fhtx secs=%lu period_ns=%lu hops=%u header=%08lx sweep=%u values=%u %u %u %u %u %u %u %u\r\n",
          cfg.secs, cfg.period_ns, dsss_hop_count, cfg.header, cfg.sweep, cfg.values[0],
          cfg.values[1], cfg.values[2], cfg.values[3], cfg.values[4], cfg.values[5], cfg.values[6],
          cfg.values[7]);
  dsss_hop_tx_run(&cfg, _printf);
  if (_phy_ok && !_apply_phy()) _report_radio_error("radio init");
}

// Jeti Duplex follower (bench_jeti.c), blocking
static void _cmd_jetirx(char* args)
{
  jeti_rx_cfg_t cfg = {.stop = _host_stop};
  cfg.secs = _number_or(&args, 10);
  cfg.ch = _number_or(&args, 16);
  uint32_t follow = _number_or(&args, 1);
  cfg.follow = follow & 1;
  cfg.hw = follow & 2;
  cfg.frame_len = _number_or(&args, 384);
  cfg.burst_at = _number_or(&args, 0);
  cfg.burst_len = _number_or(&args, 150);
  cfg.burst_every = _number_or(&args, 2);
  cfg.pre_at = -(int16_t)_number_or(&args, 0);
  if (cfg.secs > 3600 || cfg.ch < 11 || cfg.ch > 26 || cfg.frame_len < 64 || follow > 3 ||
      (cfg.hw && !RADIO_IEEE) ||
      cfg.frame_len > RADIO_MAX_PKT_LEN || cfg.burst_len > 400 || cfg.burst_every == 0 ||
      (cfg.hw && (cfg.burst_at || cfg.pre_at) && cfg.burst_len > 125)) {
    _print("@err usage: jetirx [secs] [ch 11..26] [follow: 1 follow, 2 IEEE hardware] [len] "
           "[burst_at_us burst_len burst_every [pre_us]]\r\n");
    return;
  }
  _job_stop();
  _printf("@ok jetirx secs=%lu ch=%u follow=%u hw=%u len=%u\r\n", cfg.secs, cfg.ch, cfg.follow,
          cfg.hw, cfg.frame_len);
  jeti_rx_run(&cfg, _printf);
  if (_phy_ok && !_apply_phy()) _report_radio_error("radio init");
}

// Energy scan on the Jeti channels (2405 + 5 n MHz, the Jeti PHY's RX):
// per channel for ms, 128 us windows (802.15.4 CCA), the RSSI's maximum
// per window; printed as "@ed <n> <MHz> busy=<windows at dbm and above>/
// <windows> max=<dBm>"
static void _cmd_edscan(char* args)
{
  uint32_t ms = _number_or(&args, 500);
  int dbm = -(int)_number_or(&args, 70);
  if (ms == 0 || ms > 10000) {
    _print("@err usage: edscan [ms per channel] [-dBm threshold, e.g. 70]\r\n");
    return;
  }
  _job_stop();
  radio_phy_t phy;
  jeti_phy(&phy, 0);
  if (radio_init(&phy) != RADIO_OK) {
    _report_radio_error("radio init");
    return;
  }
  radio_set_sync_word(JETI_SYNC, JETI_SYNC);
  _printf("@ok edscan ms=%lu dbm=%d\r\n", ms, dbm);
  for (uint8_t n = 0; n < JETI_CHANNELS && !_host_stop(); n++) {
    radio_set_frequency(jeti_freq_khz(n));
    radio_rx_start(JETI_PSDU_MAX);
    uint32_t t0 = micros(), windows = 0, busy = 0;
    int8_t top = RADIO_RSSI_NONE;
    while (micros() - t0 < ms * 1000) {
      uint32_t w0 = micros();
      int8_t max = RADIO_RSSI_NONE;
      while (micros() - w0 < 128) {
        int8_t r = radio_rssi();
        if (r > max) max = r;
      }
      if (max == RADIO_RSSI_NONE) continue;
      windows++;
      busy += max >= dbm;
      if (max > top) top = max;
      if (!radio_rx_active()) radio_rx_start(JETI_PSDU_MAX);  // ended by a packet
    }
    radio_rx_stop();
    _printf("@ed %u %lu busy=%lu/%lu max=%d\r\n", n, jeti_freq_khz(n) / 1000, busy, windows, top);
  }
  _print("@end edscan\r\n");
  if (_phy_ok && !_apply_phy()) _report_radio_error("radio init");
}

// RSSI survey on the current PHY (edscan's loop for any channel plan), blocking
static void _cmd_rssiscan(char* args)
{
  uint32_t first = _number_or(&args, 0), last = _number_or(&args, 83);
  uint32_t ms = _number_or(&args, 200);
  int dbm = -(int)_number_or(&args, 70);
  if (last < first || last > 255 || _ch_khz(last) > FREQ_MAX_KHZ || ms == 0 || ms > 10000) {
    _print("@err usage: rssiscan [first] [last] [ms per channel] [-dBm threshold, e.g. 70]\r\n");
    return;
  }
  if (_sx) {
    _print("@err rssiscan: CC26xx radio only\r\n");
    return;
  }
  if (!_need_phy()) return;
  _job_stop();
  _printf("@ok rssiscan first=%lu last=%lu ms=%lu dbm=%d\r\n", first, last, ms, dbm);
  for (uint32_t n = first; n <= last && !_host_stop(); n++) {
    uint32_t khz = _ch_khz(n);
    radio_set_frequency(khz + _trim_khz);
    radio_rx_start(RADIO_MAX_PKT_LEN);
    uint32_t t0 = micros(), windows = 0, busy = 0;
    int8_t top = RADIO_RSSI_NONE;
    while (micros() - t0 < ms * 1000) {
      uint32_t w0 = micros();
      int8_t max = RADIO_RSSI_NONE;
      while (micros() - w0 < 128) {
        int8_t r = radio_rssi();
        if (r > max) max = r;
      }
      if (max == RADIO_RSSI_NONE) continue;
      windows++;
      busy += max >= dbm;
      if (max > top) top = max;
      if (!radio_rx_active()) radio_rx_start(RADIO_MAX_PKT_LEN);  // ended by a packet
    }
    radio_rx_stop();
    _printf("@rssi %lu %lu busy=%lu/%lu max=%d\r\n", n, khz / 1000, busy, windows, top);
  }
  _print("@end rssiscan\r\n");
  if (!_apply_phy()) _report_radio_error("radio init");
}

// Burst timing on the current channel (packet length, period, dwell of an
// unknown system), blocking: RSSI polled as fast as it comes (a few us),
// runs at or above the threshold kept in RAM and printed at the end
#define RSSITRACE_MAX 600

static void _cmd_rssitrace(char* args)
{
  static struct {
    uint32_t t;
    uint32_t len;
    int8_t max;
  } bursts[RSSITRACE_MAX];
  uint32_t ms = _number_or(&args, 1000);
  int dbm = -(int)_number_or(&args, 70);
  uint32_t gap = _number_or(&args, 30);
  if (ms == 0 || ms > 10000 || gap > 10000) {
    _print("@err usage: rssitrace [ms] [-dBm threshold, e.g. 70] [merge gap_us]\r\n");
    return;
  }
  if (_sx) {
    _print("@err rssitrace: CC26xx radio only\r\n");
    return;
  }
  if (!_need_phy()) return;
  _job_stop();
  radio_rx_start(RADIO_MAX_PKT_LEN);
  uint32_t t0 = micros(), samples = 0, n = 0, lost = 0, last = t0;
  _printf("@ok rssitrace ch=%d ms=%lu dbm=%d gap=%lu t0=%lu\r\n", _channel, ms, dbm, gap, t0);
  uint32_t start = 0, end = 0;  // current burst: first and last sample at or above
  int8_t top = RADIO_RSSI_NONE;
  bool in = false;
  while (micros() - t0 < ms * 1000 && !_host_stop()) {
    int8_t r = radio_rssi();
    uint32_t t = micros();
    if (r == RADIO_RSSI_NONE) {
      if (!radio_rx_active()) radio_rx_start(RADIO_MAX_PKT_LEN);  // ended by a packet
      continue;
    }
    samples++;
    last = t;
    if (r >= dbm) {
      if (!in) {
        in = true;
        start = t;
        top = r;
      }
      end = t;
      if (r > top) top = r;
    } else if (in && t - end > gap) {
      in = false;
      if (n < RSSITRACE_MAX) {
        bursts[n].t = start - t0;
        bursts[n].len = end - start;
        bursts[n].max = top;
        n++;
      } else {
        lost++;
      }
    }
  }
  radio_rx_stop();
  for (uint32_t i = 0; i < n; i++)
    _printf("@burst %lu %lu max=%d\r\n", bursts[i].t, bursts[i].len, bursts[i].max);
  _printf("@end rssitrace bursts=%lu lost=%lu open=%d samples=%lu sample_us=%lu\r\n", n, lost,
          in, samples, samples ? (last - t0) / samples : 0);
  if (!_apply_phy()) _report_radio_error("radio init");
}

// FASSTest receiver emulator (bench_fasst.c), blocking
static void _cmd_ftrx(char* args)
{
  fasstest_em_cfg_t cfg = {.tx_power = _tx_power, .stop = _host_stop};
  cfg.secs = _number_or(&args, 0);
  uint32_t rx = _number_or(&args, 0x08A18240);  // the lent R7008SB's serial
  uint32_t id = _number_or(&args, 0), id45 = _number_or(&args, 0);
  cfg.ch12 = _number_or(&args, 0);
  cfg.park = _number_or(&args, FASSTEST_LINK_CHANNEL(0));
  for (int i = 0; i < 4; i++) cfg.rx[i] = rx >> (24 - 8 * i);
  for (int i = 0; i < 4; i++) cfg.id[i] = id >> (24 - 8 * i);
  cfg.id[4] = id45 >> 8;
  cfg.id[5] = id45;
  if (cfg.secs > 3600 || cfg.park >= FASSTEST_CHANNELS) {
    _print("@err usage: ftrx [secs] [rx] [id0..3] [id4..5] [ch12] [park]\r\n");
    return;
  }
  _job_stop();
  _printf("@ok ftrx secs=%lu rx=%08lx id=%08lx%04lx ch12=%u park=%u\r\n", cfg.secs, rx, id,
          id45 & 0xFFFF, cfg.ch12, cfg.park);
  fasstest_em_run(&cfg, _printf);
  if (_phy_ok && !_apply_phy()) _report_radio_error("radio init");
}

// Time to settle after a radio call before reading the edges, us
#define TIMING_SETTLE_US 300
// RX running, then TX at an absolute time this far ahead (FrSky X V1 FCC:
// about 400 us between the telemetry read and the next TX), us
#define TIMING_LEAD_US 400

static void _cmd_timing(char* args)
{
  uint32_t n = _number_or(&args, 20);
  uint32_t len = _number_or(&args, 16);
  uint32_t lead = _number_or(&args, TIMING_LEAD_US);
  if (n == 0 || n > 1000 || len == 0 || len > FRAME_PAYLOAD_MAX || lead > 5000) {
    _print("@err usage: timing [n (1..1000)] [payload_len (1..200)] [lead_us (0..5000)]\r\n");
    return;
  }
  if (_sx) {
    _print("@err timing: cc2652 only\r\n");
    return;
  }
  if (!_need_phy()) return;
  _job_stop();
  if (!bench_port_timing(true)) {
    _print("@err timing: no PA enable pin on this board\r\n");
    return;
  }

  // A packet of the current framing (its length byte first if it has one)
  uint8_t payload[FRAME_PAYLOAD_MAX];
  for (uint32_t i = 0; i < len; i++) payload[i] = 0x5A ^ i;
  payload[0] = len - 1;
  uint8_t buf[RADIO_MAX_PKT_LEN];
  uint16_t air_len = frame_tx_data(&_frame, payload, len, buf);
  uint16_t rx_len = frame_rx_len(&_frame, len);
  if (!air_len) {
    bench_port_timing(false);
    _print("@err timing: payload length not valid for the framing\r\n");
    return;
  }
  uint32_t f0 = _freq_khz + _trim_khz;
  uint32_t f1 = f0 + 20000 <= FREQ_MAX_KHZ ? f0 + 20000 : f0 - 20000;
  uint32_t sync = frame_rx_sync(&_frame);
  radio_packet_t pkt;
  uint32_t t0, t1, t2, on, off;

  uint32_t air = (_phy.preamble_bytes * 8 + _phy.sync_bits + air_len * 8) * 1000000ULL /
                 _phy.symbol_rate;
  _printf("@timing airtime_us=%lu air_bytes=%u payload=%lu\r\n", air, air_len, len);

  // PHY setup: power up, patch, setup command, synthesizer
  tstat_t init = {"init"};
  for (uint32_t i = 0; i < n && i < 10; i++) {
    t0 = get_ticks();
    radio_init(&_phy);
    _tstat_add(&init, t0, get_ticks());
  }
  radio_set_frequency(f0);

  // Channel change (CMD_FS) while idle: 20 MHz hops, the same frequency
  tstat_t fs = {"fs"}, fs_same = {"fs_same"};
  for (uint32_t i = 0; i < n; i++) {
    t0 = get_ticks();
    radio_set_frequency(i & 1 ? f0 : f1);
    _tstat_add(&fs, t0, get_ticks());
  }
  for (uint32_t i = 0; i < n; i++) {
    t0 = get_ticks();
    radio_set_frequency(f0);
    _tstat_add(&fs_same, t0, get_ticks());
  }

  // TX: call, start of the PA enable, PA on, end seen by radio_tx_wait()
  tstat_t tx_call = {"tx_call"}, tx_start = {"tx_start"}, tx_pa = {"tx_pa"},
          tx_end = {"tx_end"};
  for (uint32_t i = 0; i < n; i++) {
    _edges_clear();
    t0 = get_ticks();
    radio_tx_start(buf, air_len);
    t1 = get_ticks();
    radio_tx_wait();
    t2 = get_ticks();
    delay_us(TIMING_SETTLE_US);
    on = _edge(BENCH_EDGE_PA, 1, t0);
    off = on == TIMING_NONE ? TIMING_NONE : _edge(BENCH_EDGE_PA, 0, on);
    _tstat_add(&tx_call, t0, t1);
    _tstat_add(&tx_start, t0, on);
    _tstat_add(&tx_pa, on, off);
    _tstat_add(&tx_end, off, t2);
    if (!i) _print_edges("tx", t0);
  }

  // Hop then TX: radio_set_frequency() + radio_tx_start() to the PA enable
  tstat_t hop_tx = {"hop_tx"};
  for (uint32_t i = 0; i < n; i++) {
    _edges_clear();
    t0 = get_ticks();
    radio_set_frequency(i & 1 ? f0 : f1);
    radio_tx_start(buf, air_len);
    radio_tx_wait();
    delay_us(TIMING_SETTLE_US);
    _tstat_add(&hop_tx, t0, _edge(BENCH_EDGE_PA, 1, t0));
  }
  radio_set_frequency(f0);

  // Tuned ahead (radio_set_frequency_start(), settled), then TX: the TX
  // without its synthesizer start, radio_tx_start() to the PA enable
  tstat_t fs_tx = {"fs_tx"};
  for (uint32_t i = 0; i < n; i++) {
    radio_set_frequency_start(i & 1 ? f0 : f1);
    delay_us(TIMING_SETTLE_US);
    _edges_clear();
    t0 = get_ticks();
    radio_tx_start(buf, air_len);
    radio_tx_wait();
    delay_us(TIMING_SETTLE_US);
    _tstat_add(&fs_tx, t0, _edge(BENCH_EDGE_PA, 1, t0));
  }
  radio_set_frequency(f0);

  // RX running, then TX: radio_tx_start() (stops RX) to the PA enable
  tstat_t rx_tx = {"rx_tx"};
  for (uint32_t i = 0; i < n; i++) {
    radio_rx_start(rx_len);
    delay_us(TIMING_SETTLE_US);
    _edges_clear();
    t0 = get_ticks();
    radio_tx_start(buf, air_len);
    radio_tx_wait();
    delay_us(TIMING_SETTLE_US);
    _tstat_add(&rx_tx, t0, _edge(BENCH_EDGE_PA, 1, t0));
  }

  // RX running, then hop and TX, as FrSky X between the telemetry and the
  // next packet: radio_set_frequency() (stops RX) + radio_tx_start() to the
  // PA enable
  tstat_t rx_hop_tx = {"rx_hop_tx"};
  for (uint32_t i = 0; i < n; i++) {
    radio_rx_start(rx_len);
    delay_us(TIMING_SETTLE_US);
    _edges_clear();
    t0 = get_ticks();
    radio_set_frequency(i & 1 ? f0 : f1);
    radio_tx_start(buf, air_len);
    radio_tx_wait();
    delay_us(TIMING_SETTLE_US);
    _tstat_add(&rx_hop_tx, t0, _edge(BENCH_EDGE_PA, 1, t0));
  }
  radio_set_frequency(f0);

  // RX running, then TX at an absolute time lead us ahead, without and with
  // a hop first: the PA enable from that time (tx_at: the same from idle;
  // more = the RX stop and the hop didn't fit in the lead)
  tstat_t rx_tx_at = {"rx_tx_at"}, rx_hop_tx_at = {"rx_hop_tx_at"};
  for (uint32_t k = 0; k < 2; k++) {
    for (uint32_t i = 0; i < n; i++) {
      radio_rx_start(rx_len);
      delay_us(TIMING_SETTLE_US);
      _edges_clear();
      bool masked = bench_port_irq_disable();
      t0 = get_ticks();
      uint32_t at = micros() + lead;
      if (!masked) bench_port_irq_enable();
      if (k) radio_set_frequency(i & 1 ? f0 : f1);
      radio_tx_start_at(buf, air_len, at);
      radio_tx_wait();
      delay_us(TIMING_SETTLE_US);
      _tstat_add(k ? &rx_hop_tx_at : &rx_tx_at, t0 + us2ticks(lead), _edge(BENCH_EDGE_PA, 1, t0));
    }
  }
  radio_set_frequency(f0);

  // TX at an absolute time (radio_tx_start_at(), 1 ms ahead): the PA enable
  // from that time
  tstat_t tx_at = {"tx_at"};
  for (uint32_t i = 0; i < n; i++) {
    _edges_clear();
    bool masked = bench_port_irq_disable();
    t0 = get_ticks();
    uint32_t at = micros() + 1000;
    if (!masked) bench_port_irq_enable();
    radio_tx_start_at(buf, air_len, at);
    radio_tx_wait();
    delay_us(TIMING_SETTLE_US);
    _tstat_add(&tx_at, t0 + us2ticks(1000), _edge(BENCH_EDGE_PA, 1, t0));
  }

  // Instant RSSI: radio_rx_start() to the first valid radio_rssi(), one call
  tstat_t rssi_valid = {"rssi_valid"}, rssi_call = {"rssi_call"};
  int rssi_min = 127, rssi_max = -128;
  for (uint32_t i = 0; i < n; i++) {
    t0 = get_ticks();
    radio_rx_start(rx_len);
    int8_t rssi;
    do {
      t1 = get_ticks();
      rssi = radio_rssi();
      t2 = get_ticks();
    } while (rssi == RADIO_RSSI_NONE && _timer_diff(t2, t0) < (int32_t)us2ticks(5000));
    _tstat_add(&rssi_valid, t0, rssi == RADIO_RSSI_NONE ? TIMING_NONE : t2);
    _tstat_add(&rssi_call, t1, t2);
    if (rssi != RADIO_RSSI_NONE && rssi < rssi_min) rssi_min = rssi;
    if (rssi != RADIO_RSSI_NONE && rssi > rssi_max) rssi_max = rssi;
    radio_rx_stop();
  }

  // RX start and stop calls; with the LNA enable: when RX is on and off
  tstat_t rx_call = {"rx_call"}, rx_on = {"rx_on"}, rx_stop = {"rx_stop"},
          rx_off = {"rx_off"};
  tstat_t hop_rx = {"hop_rx"}, tx_rx = {"tx_rx"}, chain_tx_rx = {"chain_tx_rx"},
          chain_window = {"chain_window"};
  for (uint32_t i = 0; i < n; i++) {
    _edges_clear();
    t0 = get_ticks();
    radio_rx_start(rx_len);
    t1 = get_ticks();
    delay_us(TIMING_SETTLE_US);
    t2 = get_ticks();
    radio_rx_stop();
    uint32_t t3 = get_ticks();
    delay_us(TIMING_SETTLE_US);
    _tstat_add(&rx_call, t0, t1);
    _tstat_add(&rx_stop, t2, t3);
    if (bench_port_timing_lna()) {
      _tstat_add(&rx_on, t0, _edge(BENCH_EDGE_LNA, 1, t0));
      _tstat_add(&rx_off, t2, _edge(BENCH_EDGE_LNA, 0, t2));
      if (!i) _print_edges("rx", t0);
    }
  }
  if (bench_port_timing_lna()) {
    // RX hop: RX running, radio_set_frequency() + radio_rx_start() to RX on
    radio_rx_start(rx_len);
    for (uint32_t i = 0; i < n; i++) {
      delay_us(TIMING_SETTLE_US);
      _edges_clear();
      t0 = get_ticks();
      radio_set_frequency(i & 1 ? f0 : f1);
      radio_rx_start(rx_len);
      delay_us(TIMING_SETTLE_US);
      _tstat_add(&hop_rx, t0, _edge(BENCH_EDGE_LNA, 1, t0));
    }
    radio_rx_stop();
    radio_set_frequency(f0);

    // TX then RX, as a protocol would: radio_tx_wait() + radio_rx_start(),
    // from the end of the PA enable to RX on
    for (uint32_t i = 0; i < n; i++) {
      _edges_clear();
      t0 = get_ticks();
      radio_tx_start(buf, air_len);
      radio_tx_wait();
      radio_rx_start(rx_len);
      delay_us(TIMING_SETTLE_US);
      radio_rx_stop();
      off = _edge(BENCH_EDGE_PA, 0, t0);
      _tstat_add(&tx_rx, off, off == TIMING_NONE ? TIMING_NONE : _edge(BENCH_EDGE_LNA, 1, off));
      if (!i) _print_edges("tx_rx", t0);
    }

    // Chained TX -> RX (radio_send_rx(), ESB acks), 200 us window, no answer
    for (uint32_t i = 0; i < n && air_len <= 255 && rx_len <= 255; i++) {
      _edges_clear();
      t0 = get_ticks();
      radio_send_rx(buf, air_len, sync, rx_len, 200, &pkt);
      delay_us(TIMING_SETTLE_US);
      off = _edge(BENCH_EDGE_PA, 0, t0);
      on = off == TIMING_NONE ? TIMING_NONE : _edge(BENCH_EDGE_LNA, 1, off);
      _tstat_add(&chain_tx_rx, off, on);
      _tstat_add(&chain_window, on,
                 on == TIMING_NONE ? TIMING_NONE : _edge(BENCH_EDGE_LNA, 0, on));
      if (!i) _print_edges("chain", t0);
    }
  }

  bench_port_timing(false);
  const tstat_t* all[] = {&init,    &fs,          &fs_same,      &tx_call,    &tx_start,
                          &tx_pa,   &tx_end,      &hop_tx,       &fs_tx,      &rx_tx,
                          &rx_hop_tx,
                          &rx_tx_at, &rx_hop_tx_at, &tx_at,
                          &rx_call, &rx_stop,     &rx_on,        &rx_off,     &hop_rx,
                          &tx_rx,   &chain_tx_rx, &chain_window, &rssi_valid, &rssi_call};
  for (uint32_t i = 0; i < sizeof(all) / sizeof(all[0]); i++)
    if (all[i]->n || all[i]->missed) _tstat_print(all[i]);
  _printf("@timing rssi_dbm min=%d max=%d\r\n", rssi_min, rssi_max);

  if (!_apply_phy()) {
    _report_radio_error("radio init");
    return;
  }
  _print("@ok timing\r\n");
}

static void _cmd_stop()
{
  bool was_rx = _job == JOB_RX;
  _job_stop();
  _printf("@ok stop tx=%lu rx=%lu err=%lu", _stat_tx, _stat_rx, _stat_err);
  if (_stat_tx) _printf(" late_max=%lu", _tx_late_max);
  if (_ack_on) _printf(" acked=%lu retries=%lu", _stat_acked, _stat_retries);
  if (_sx) {
    sx1281_stats_t st;
    sx1281_rx_stats(&st);
    _printf(" sx_ok=%lu sx_rearm=%lu sx_busy=%lu sx_last=0x%02x/0x%04x", st.ok, st.rearm, st.busy,
            st.last_status, st.last_irq);
    _printf(" sx_txfail=%lu", st.tx_fail);
    if (_ack_on)
      _printf(" sx_ack=%lu/%lu/%lu sx_turn=%lu", st.ack_rx, st.ack_timeout, st.ack_none,
              st.turn_max);
  }
  if (was_rx && !_sx) {
    radio_rx_stats_t st;
    radio_rx_stats(&st);
    _printf(" rf_ok=%u rf_nok=%u rf_buf_full=%u", st.ok, st.nok, st.buf_full);
  }
  _print("\r\n");
}

static void _process_line(char* line)
{
  char* args = line;
  char* cmd = _next_arg(&args);
  if (!cmd) return;

  if (!strcmp(cmd, "info")) _cmd_info();
  else if (!strcmp(cmd, "chip")) _cmd_chip(args);
  else if (!strcmp(cmd, "preset")) _cmd_preset(args);
  else if (!strcmp(cmd, "phy")) _cmd_phy(args);
  else if (!strcmp(cmd, "pwr")) _cmd_pwr(args);
  else if (!strcmp(cmd, "syncthr")) _cmd_syncthr(args);
  else if (!strcmp(cmd, "ovr")) _cmd_ovr(args);
  else if (!strcmp(cmd, "peek")) _cmd_peek(args);
  else if (!strcmp(cmd, "poke")) _cmd_poke(args);
  else if (!strcmp(cmd, "sync")) _cmd_sync(args);
  else if (!strcmp(cmd, "nrf")) _cmd_nrf(args);
  else if (!strcmp(cmd, "xn")) _cmd_xn(args);
  else if (!strcmp(cmd, "xaddr")) _cmd_xaddr(args);
  else if (!strcmp(cmd, "prefix")) _cmd_prefix(args);
  else if (!strcmp(cmd, "hs6200")) _cmd_hs6200(args);
  else if (!strcmp(cmd, "rf2500")) _cmd_rf2500(args);
  else if (!strcmp(cmd, "esb")) _cmd_esb(args);
  else if (!strcmp(cmd, "ack")) _cmd_ack(args);
  else if (!strcmp(cmd, "ch")) _cmd_ch(args);
  else if (!strcmp(cmd, "chplan")) _cmd_chplan(args);
  else if (!strcmp(cmd, "trim")) _cmd_trim(args);
  else if (!strcmp(cmd, "autotrim")) _cmd_autotrim(args);
  else if (!strcmp(cmd, "cc2500")) _cmd_cc2500(args);
  else if (!strcmp(cmd, "a7105")) _cmd_a7105(args);
  else if (!strcmp(cmd, "cyrf")) _cmd_cyrf(args);
  else if (!strcmp(cmd, "freq")) _cmd_freq(args);
  else if (!strcmp(cmd, "tx")) _cmd_tx(args);
  else if (!strcmp(cmd, "txp")) _cmd_txp(args);
  else if (!strcmp(cmd, "txraw")) _cmd_txraw(args);
  else if (!strcmp(cmd, "txrxraw")) _cmd_txrxraw(args);
  else if (!strcmp(cmd, "seq")) _cmd_seq(args);
  else if (!strcmp(cmd, "rx")) _cmd_rx(args);
  else if (!strcmp(cmd, "rxraw")) _cmd_rxraw(args);
  else if (!strcmp(cmd, "stop")) _cmd_stop();
  else if (!strcmp(cmd, "timing")) _cmd_timing(args);
  else if (!strcmp(cmd, "sched")) _cmd_sched(args);
  else if (!strcmp(cmd, "fasst")) _cmd_fasst(args);
  else if (!strcmp(cmd, "sfhss")) _cmd_sfhss(args);
  else if (!strcmp(cmd, "tfhss")) _cmd_tfhss(args);
  else if (!strcmp(cmd, "tfhssrx")) _cmd_tfhssrx(args);
  else if (!strcmp(cmd, "accessrx")) _frsky_follow(args, false);
  else if (!strcmp(cmd, "accstrx")) _frsky_follow(args, true);
  else if (!strcmp(cmd, "fasstrx")) _cmd_fasstrx(args);
  else if (!strcmp(cmd, "jetirx")) _cmd_jetirx(args);
  else if (!strcmp(cmd, "fhtab")) _cmd_fhtab(args);
  else if (!strcmp(cmd, "fhhop")) _cmd_fhhop(args);
  else if (!strcmp(cmd, "fhcand")) _cmd_fhcand(args);
  else if (!strcmp(cmd, "fhgap")) _cmd_fhgap(args);
  else if (!strcmp(cmd, "fhrx")) _cmd_fhrx(args);
  else if (!strcmp(cmd, "fhtx")) _cmd_fhtx(args);
  else if (!strcmp(cmd, "fhbind")) _cmd_fhbind(args);
  else if (!strcmp(cmd, "fhprobe")) _cmd_fhprobe(args);
  else if (!strcmp(cmd, "edscan")) _cmd_edscan(args);
  else if (!strcmp(cmd, "rssiscan")) _cmd_rssiscan(args);
  else if (!strcmp(cmd, "rssitrace")) _cmd_rssitrace(args);
  else if (!strcmp(cmd, "fasstest")) _cmd_fasstest(args);
  else if (!strcmp(cmd, "ftrx")) _cmd_ftrx(args);
  else if (!strcmp(cmd, "hang")) {
    _print("@ok hang\r\n");
    while (true) {
    }
  }
  else if (!bench_port_command(cmd, args)) _printf("@err unknown command %s\r\n", cmd);
}

__attribute__((weak)) bool bench_port_command(const char* cmd, char* args)
{
  (void)cmd;
  (void)args;
  return false;
}

static void _poll_uart()
{
  while (uart_rx_fifo_available(UART0)) {
    char c = uart_get_char(UART0);
    if (c == '\r' || c == '\n') {
      _line[_line_len] = 0;
      // Strip comments, as in the host scripts
      char* comment = strchr(_line, '#');
      if (comment) *comment = 0;
      _process_line(_line);
      _line_len = 0;
    } else if (_line_len < LINE_MAX_LEN) {
      _line[_line_len++] = c;
    }
  }
}

//
// Jobs
//

static void _run_txp()
{
  if (micros_before(_tx_next)) return;
  uint32_t late = micros() - _tx_next;
  if (late > _tx_late_max) _tx_late_max = late;
  _tx_next += _tx_period;

  if (_seq_idx < _tx_len) _tx_buf[_seq_idx] = _seq++;
  ack_t ack = {0};
  if (_send_packet(_tx_buf, _tx_len, &ack) && ack.acked && ack.len) _report_ack(&ack);

  if (_tx_count && _stat_tx + _stat_err >= _tx_count) {
    _job = JOB_IDLE;
    _printf("@ev txdone %lu\r\n", _stat_tx);
  }
}

static void _run_rx()
{
  radio_packet_t pkt;
  bool retune = false;
  if (!_sx) radio_poll();  // long packets: the RX FIFO drained as they come
  while (_radio_receive(&pkt)) {
    _stat_rx++;
    if (_report_packet(&pkt) && _autotrim) retune |= _autotrim_packet(&pkt);
  }
  if (retune) {
    _printf("@trim %ld\r\n", _trim_khz);
    _set_frequency(_freq_khz);
    return;
  }

  // RX ends on errors (e.g. queue overflow), and after each capture with
  // carrier sense (rxraw with a level): restart it, after taking a packet
  // that came since (the restart clears the queue)
  if (!_sx && !radio_rx_active()) {
    if (_rx_raw && _rx_raw_min != RADIO_RSSI_NONE) {
      while (_radio_receive(&pkt)) {
        _stat_rx++;
        _report_packet(&pkt);
      }
    } else {
      _stat_err++;
    }
    if (!_rx_start()) {
      _job = JOB_IDLE;
      _report_radio_error("rx restart");
    }
  }
}

void bench_loop()
{
  uart_device_t dev = {
      .mode = UART_8N1,
      .baud_rate = BENCH_BAUDRATE,
      .rx = SERIAL_RX_IOD,
      .tx = SERIAL_TX_IOD,
      .cts = IOID_UNUSED,
      .rts = IOID_UNUSED,
  };
  uart_init(UART0, &dev);
  _frame_ok = frame_init(&_frame);
  // The reset reason: the host sees a restart in the middle of a run (a
  // watchdog reset: "system")
  _printf("\r\n# mpm-v2 bench ready reset=%s\r\n", reset_reason());
  // A stuck radio or bus (the sniffer page's Sanwa recordings, 2026-12-01):
  // a reset after BENCH_WATCHDOG_MS without the main loop or a blocking run
  // (_host_stop()) feeding it
  watchdog_start(BENCH_WATCHDOG_MS);

  while (true) {
    watchdog_feed();
    _poll_uart();
    _led_poll();

    switch (_job) {
      case JOB_TXP:
        _run_txp();
        break;
      case JOB_RX:
        _run_rx();
        break;
      default:
        break;
    }
  }
}
