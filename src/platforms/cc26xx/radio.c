#include <driverlib/gpio.h>
#include <driverlib/interrupt.h>
#include <driverlib/prcm.h>
#include <driverlib/rfc.h>
#include <inc/hw_rfc_rat.h>
#include <driverlib/rf_ble_mailbox.h>
#include <driverlib/rf_data_entry.h>
#include "platform.h"  // RADIO_IEEE
#if RADIO_IEEE
#include <driverlib/rf_ieee_cmd.h>
#include <driverlib/rf_ieee_mailbox.h>
#endif
#include <driverlib/rf_mailbox.h>
#include <driverlib/rf_prop_cmd.h>
#include <driverlib/rf_prop_mailbox.h>

#include <string.h>

#include "board.h"
#include "cc26xx_compat.h"
#include "radio.h"
#include "rf_chip.h"
#include "timer.h"

#define CMD_TIMEOUT_US 20000

// RAT ticks (4 MHz) per us
#define RAT_TICKS_PER_US 4

// RX queue: 4 general entries, packet + appended RSSI and timestamp (RAT
// time of the sync word)
#define RX_ENTRIES 4
// Header: pNextEntry, status, config, length; and pktStatus, nextIndex for
// partial read entries (variable length RX)
#define RX_ENTRY_HDR_LEN 12
#define RX_APPENDED 5  // RSSI, timestamp
#define RX_ENTRY_SIZE ((RX_ENTRY_HDR_LEN + RADIO_MAX_PKT_LEN + RX_APPENDED + 3) & ~3)

// The modem's frequency estimate (rf_chip_foff()): about 61 counts per
// deviation, positive when the sender is above the receive frequency
// (docs/rf-core-notes.md)
#define FOFF_COUNTS_PER_DEVIATION 61

static uint32_t _extra_overrides[RADIO_EXTRA_OVERRIDES];
static uint8_t _n_extra_overrides;

static bool _ble_2m;  // Bluetooth LE 2M PHY (rf_chip_setup())
#define _ble (RF_CHIP_BLE_2M && _ble_2m)
// IEEE 802.15.4 (radio_phy_t ieee): CMD_IEEE_TX / CMD_IEEE_RX, PSDUs without
// the FCS, one frame per RX entry after its length byte
static bool _ieee_phy;
#define _ieee (RADIO_IEEE && _ieee_phy)
#define IEEE_PSDU_MAX 125  // 127 with the FCS
#if RADIO_IEEE
static rfc_CMD_IEEE_TX_t _ieee_tx;
static rfc_CMD_IEEE_RX_t _ieee_rx;
static rfc_ieeeRxOutput_t _ieee_out;
#endif

static rfc_CMD_FS_t _fs;
static rfc_CMD_PROP_TX_t _tx;
static rfc_CMD_PROP_RX_t _rx;
static rfc_CMD_PROP_TX_ADV_t _tx_adv;
static rfc_CMD_PROP_RX_ADV_t _rx_adv;
static rfc_radioOp_t* _tx_op;  // _tx or _tx_adv
static rfc_radioOp_t* _rx_op;  // _rx or _rx_adv
static rfc_propRxOutput_t _rx_out;

static uint32_t _freq_khz;
static bool _rx_running;
static bool _tx_running;  // radio_tx_start() not waited for yet
static bool _fs_running;  // radio_set_frequency_start() not waited for yet

static uint8_t _rx_entries[RX_ENTRIES][RX_ENTRY_SIZE] __attribute__((aligned(4)));
static dataQueue_t _rx_queue;
static uint8_t _rx_next;
static uint16_t _rx_len;
static bool _rx_repeat;
// Fixed length RX: the modem's estimate read per packet (packets up to
// FOFF_MAX_LEN, the ones reported with it). Not for long raw captures
// (rxraw, rssitrace): nothing reports it, and a read as the command ends
// hangs the bus (rf_chip_foff()'s clock check, then the read)
#define FOFF_MAX_LEN 255
static bool _rx_foff_on;
// Variable length RX (radio_rx_start_var()): one packet per RX command, in a
// partial read entry (_var_cur). The RF core interrupts after the first
// _var_hdr_len bytes, _var_len_fn() gives the length (CMD_PROP_SET_LEN), and
// the end of the command starts RX again on the next entry, unless it is not
// read yet (_var_stalled: radio_receive() starts it). The RF core sets the
// entry finished itself at the end of the command, before its interrupt:
// _var_ready marks the packets to read. The RF core writes the bytes into the
// entry as they come: radio_receive_early() takes the packet once its last
// byte is in (_var_taken: not kept at the end of the command)
static bool _var;
static uint8_t _var_hdr_len;
static uint16_t _var_max_len;
static radio_len_fn_t _var_len_fn;
static void* _var_ctx;
static uint8_t _var_cur;
static bool _var_len_set;  // CMD_PROP_SET_LEN sent for the current packet
static bool _var_drop;     // not a valid length: ended at once, dropped
static bool _var_taken;    // taken by radio_receive_early()
static uint16_t _var_pkt_len;  // the current packet's length (CMD_PROP_SET_LEN)
// Its RSSI, sampled by radio_receive_early() while it comes in: once its
// last byte is in, the command has often ended (no instant RSSI)
static int8_t _var_rssi;
static bool _var_stalled;
static bool _var_once;  // radio_rx_start_var_once(): ends after a packet
// radio_rx_start_cs(): carrier sense, then one packet (not in the CC26x0
// headers)
#ifdef CMD_PROP_CS
#define RADIO_CS 1
static rfc_CMD_PROP_CS_t _cs;
#else
#define RADIO_CS 0
#endif
static bool _cs_on;
static uint16_t _var_len[RX_ENTRIES];
static volatile bool _var_ready[RX_ENTRIES];
#define VAR_IRQS (IRQ_RX_N_DATA_WRITTEN | IRQ_LAST_COMMAND_DONE)
// Frequency estimate of each finished entry, from the RX entry interrupt:
// DEMMAFC0 or FOFF_NONE, _rx_foff_set: entry done
static volatile int16_t _rx_foff[RX_ENTRIES];
static volatile bool _rx_foff_set[RX_ENTRIES];
static uint32_t _foff_deviation;  // Hz, scale of the estimate
// RX timestamps: the RF core gives the sync word detection minus the
// configured preamble and sync word (TI's nominal packet start); this adds
// them back (measured, docs/rf-core-notes.md#timing)
static uint32_t _ts_sync_us;

static uint32_t _tx_sync;
static uint32_t _rx_sync;
static uint32_t _rx_sync_alt;
static uint16_t _last_status;
static bool _powered;

// Fields written by the RF core must be read as volatile
#define RF_STATUS(op) (*(volatile uint16_t*)&(op)->status)
#define ENTRY_STATUS(e) (*(volatile uint8_t*)&(e)->status)

static bool _cmd_done(uint16_t status) { return status >= DONE_OK; }

static bool _cmd_ok(uint16_t status)
{
#if RADIO_IEEE
  if (status == IEEE_DONE_OK) return true;
#endif
  return status == DONE_OK || status == PROP_DONE_OK || status == BLE_DONE_OK;
}

// Submit a radio operation
static radio_status_t _submit_op(rfc_radioOp_t* op)
{
  op->status = IDLE;
  uint32_t cmdsta = RFCDoorbellSendTo((uint32_t)op);
  if ((cmdsta & 0xFF) != CMDSTA_Done) {
    _last_status = cmdsta;
    return RADIO_ERR_CMD;
  }
  return RADIO_OK;
}

// Wait for the end of a submitted operation
static radio_status_t _wait_op(rfc_radioOp_t* op)
{
  uint32_t timeout = micros() + CMD_TIMEOUT_US;
  while (!_cmd_done(RF_STATUS(op))) {
    if (micros_after(timeout)) {
      _last_status = RF_STATUS(op);
      return RADIO_ERR_TIMEOUT;
    }
  }

  _last_status = op->status;
  return _cmd_ok(op->status) ? RADIO_OK : RADIO_ERR_CMD;
}

// Submit a radio operation and wait for its end
static radio_status_t _run_op(rfc_radioOp_t* op)
{
  radio_status_t st = _submit_op(op);
  return st == RADIO_OK ? _wait_op(op) : st;
}

// RF core registers may only be accessed while its power domain is on
static bool _domain_on()
{
  return PRCMPowerDomainsAllOn(PRCM_DOMAIN_RFCORE) == PRCM_DOMAIN_POWER_ON;
}

static void _power_down()
{
  // The interrupt reads RF core registers
  IntDisable(INT_RFC_CPE_0);
  if (_domain_on()) RFCClockDisable();

  PRCMDomainDisable(PRCM_DOMAIN_RFCORE);
  PRCMLoadSet();
  while (!PRCMLoadGet()) {
  }

  PRCMPowerDomainOff(PRCM_DOMAIN_RFCORE);
  while (PRCMPowerDomainsAllOff(PRCM_DOMAIN_RFCORE) != PRCM_DOMAIN_POWER_OFF) {
  }
#if defined(FEM_CSD)
  // Front end asleep (its CPS and CTX low with the RF core off)
  GPIO_clearDio(FEM_CSD);
#endif
  _powered = false;
  _rx_running = false;
  _tx_running = false;
}

// Doorbell commands from outside the interrupt while RX runs: the variable
// length RX interrupt sends commands too
static uint32_t _doorbell(uint32_t cmd)
{
  IntDisable(INT_RFC_CPE_0);
  uint32_t cmdsta = RFCDoorbellSendTo(cmd);
  IntEnable(INT_RFC_CPE_0);
  return cmdsta;
}

// Submit an immediate command without waiting for the RF core to take it: it
// takes the length of a packet only about 100 us after its sync word
// (measured). The next doorbell command waits for it (RFCDoorbellSendTo())
static void _doorbell_post(uint32_t cmd)
{
  while (HWREG(RFC_DBELL_BASE + RFC_DBELL_O_CMDR) != 0) {
  }
  RFCAckIntClear();
  HWREG(RFC_DBELL_BASE + RFC_DBELL_O_CMDR) = cmd;
}

// Start the RX command on the entry _var_cur, if read
static void _var_start()
{
  rfc_dataEntryPartial_t* e = (rfc_dataEntryPartial_t*)_rx_entries[_var_cur];
  _var_stalled = _var_ready[_var_cur];
  if (_var_stalled) return;

  e->status = DATA_ENTRY_PENDING;
  _var_rssi = RADIO_RSSI_NONE;
  memset(&e->pktStatus, 0, sizeof(e->pktStatus));
  e->nextIndex = 0;
  _rx_queue.pCurrEntry = (uint8_t*)e;
  _rx_queue.pLastEntry = (uint8_t*)e;
  _var_len_set = false;
  _var_drop = false;
  _var_taken = false;
  _rx_foff[_var_cur] = FOFF_NONE;
  _rx_op->status = IDLE;
  uint32_t cmdsta = RFCDoorbellSendTo((uint32_t)_rx_op);
  if ((cmdsta & 0xFF) != CMDSTA_Done) {
    _last_status = cmdsta;
    _rx_running = false;
  }
}

// End of a variable length RX command: keep its packet, and start RX again
static void _var_done(bool restart)
{
  uint16_t status = RF_STATUS(_rx_op);
  rfc_dataEntryPartial_t* e = (rfc_dataEntryPartial_t*)_rx_entries[_var_cur];
  bool got = status == PROP_DONE_OK && _var_len_set && !_var_drop;
  if (got && !_var_taken && e->nextIndex >= RX_APPENDED) {
    _var_len[_var_cur] = e->nextIndex - RX_APPENDED;
    _rx_foff_set[_var_cur] = true;
    _var_ready[_var_cur] = true;
    _var_cur = (_var_cur + 1) % RX_ENTRIES;
  }
  if (!restart) return;
  // One packet (taken early or kept): the RX ends there
  if (_var_once && got) {
    _rx_running = false;
    return;
  }

  // Packet errors: next packet. Others (parameters, overflow): stop
  if ((status & 0xFF00) != (PROP_DONE_OK & 0xFF00) && status != PROP_ERROR_RXFULL) {
    _last_status = status;
    _rx_running = false;
    return;
  }
  _var_start();
}

// Variable length RX: the length after the first bytes, the end of the packet
static void _var_isr()
{
  uint32_t flags = HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFCPEIFG) & VAR_IRQS;
  RFCCpeIntClear(flags);
  if (!_rx_running) return;

  if (_cmd_done(RF_STATUS(_rx_op))) {
    _var_done(true);
    return;
  }
  rfc_dataEntryPartial_t* e = (rfc_dataEntryPartial_t*)_rx_entries[_var_cur];
  uint16_t n = *(volatile uint16_t*)&e->nextIndex;
  if (_var_len_set || n < _var_hdr_len) return;

  _var_len_set = true;
  _rx_foff[_var_cur] = rf_chip_foff();
  uint16_t len = _var_len_fn(&e->rxData, n, _var_ctx);
  // Not valid: end it at once and drop it (CMD_PROP_RESTART_RX leaves its
  // bytes in the entry, ahead of the next packet). Already received: end there
  _var_drop = !len || len > _var_max_len;
  static rfc_CMD_PROP_SET_LEN_t set_len = {.commandNo = CMD_PROP_SET_LEN};
  set_len.rxLen = _var_drop || len < n ? n : len;
  _var_pkt_len = set_len.rxLen;
  _doorbell_post((uint32_t)&set_len);
}

// Fixed length RX, RX entry done: keep the modem frequency estimate of the
// packet. Read only during a repeated RX with a free entry left, which goes on
// after the packet (a packet without a free entry ends it, as CMD_ABORT, sent
// after _rx_running = false)
static void _cpe0_isr()
{
  if (_var) {
    _var_isr();
    return;
  }
  RFCCpeIntClear(IRQ_RX_ENTRY_DONE);

  int free = 0;
  for (int i = 0; i < RX_ENTRIES; i++)
    if (ENTRY_STATUS((rfc_dataEntryGeneral_t*)_rx_entries[i]) != DATA_ENTRY_FINISHED) free++;
  int16_t foff = FOFF_NONE;
  if (_rx_foff_on && _rx_running && _rx_repeat && free && RF_STATUS(_rx_op) == ACTIVE)
    foff = rf_chip_foff();

  for (int i = 0; i < RX_ENTRIES; i++) {
    if (ENTRY_STATUS((rfc_dataEntryGeneral_t*)_rx_entries[i]) == DATA_ENTRY_FINISHED &&
        !_rx_foff_set[i]) {
      _rx_foff[i] = foff;
      _rx_foff_set[i] = true;
    }
  }
}

static radio_status_t _power_up(bool ble, bool ieee)
{
  rf_chip_mode();

  // Start from a powered off RF core: it survives a CPU only reset (debugger)
  _power_down();

  PRCMPowerDomainOn(PRCM_DOMAIN_RFCORE);
  while (!_domain_on()) {
  }
  PRCMDomainEnable(PRCM_DOMAIN_RFCORE);
  PRCMLoadSet();
  while (!PRCMLoadGet()) {
  }

  HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFCPEIFG) = 0;
  RFCClockEnable();

  uint32_t timeout = micros() + CMD_TIMEOUT_US;
  while (!(HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFCPEIFG) &
           RFC_DBELL_RFCPEIFG_BOOT_DONE)) {
    if (micros_after(timeout)) return RADIO_ERR_BOOT;
  }
  HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFCPEIFG) = 0;

  // Only RX entry done to CPE0 (the other flags are set but not enabled)
  static bool isr;
  if (!isr) {
    isr = true;
    IntRegister(INT_RFC_CPE_0, _cpe0_isr);
  }
  HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFCPEIEN) = IRQ_RX_ENTRY_DONE;
  RFCCpe0IntSelect(IRQ_RX_ENTRY_DONE);
  RFCCpeIntClear(IRQ_RX_ENTRY_DONE);
  IntPendClear(INT_RFC_CPE_0);
  IntEnable(INT_RFC_CPE_0);

  if (ieee) rf_chip_patch_ieee();
  else rf_chip_patch(ble);

  if ((RFCDoorbellSendTo(CMDR_DIR_CMD(CMD_PING)) & 0xFF) != CMDSTA_Done)
    return RADIO_ERR_BOOT;

  if ((RFCDoorbellSendTo(CMDR_DIR_CMD(CMD_START_RAT)) & 0xFF) != CMDSTA_Done)
    return RADIO_ERR_BOOT;

#if defined(FEM_CSD)
  // Front end on: LNA during RX (CPS), PA during TX (CTX), both from the RF
  // core (board.c), bypass in between
  GPIO_setDio(FEM_CSD);
#endif
  _powered = true;
  return RADIO_OK;
}

static void _init_fs()
{
  memset(&_fs, 0, sizeof(_fs));
  _fs.commandNo = CMD_FS;
  _fs.startTrigger.triggerType = TRIG_NOW;
  _fs.condition.rule = COND_NEVER;
  _fs.frequency = _freq_khz / 1000;
  _fs.fractFreq = (uint16_t)(((_freq_khz % 1000) << 16) / 1000);
}

static radio_status_t _run_fs()
{
  _init_fs();
  return _run_op((rfc_radioOp_t*)&_fs);
}

// Wait for the CMD_FS of radio_set_frequency_start()
static radio_status_t _fs_wait()
{
  if (!_fs_running) return RADIO_OK;
  _fs_running = false;
  return _wait_op((rfc_radioOp_t*)&_fs);
}

radio_status_t radio_init(const radio_phy_t* phy)
{
  if (phy->ieee && (!RADIO_IEEE || phy->ble_2m)) return RADIO_ERR_PARAM;
  if (phy->ble_2m && !RF_CHIP_BLE_2M) return RADIO_ERR_PARAM;
  if (phy->ble_2m && phy->sync_bits != 32) return RADIO_ERR_PARAM;
  if (!phy->ieee && (phy->deviation > 511750 || phy->sync_bits < 8 || phy->sync_bits > 32 ||
                     phy->preamble_bytes == 0 || phy->preamble_bytes > 32 ||
                     phy->rx_bw < 64 || phy->rx_bw > 103))
    return RADIO_ERR_PARAM;

  if (_powered) radio_off();
  _fs_running = false;
  rf_chip_hposc_init();

  _ble_2m = phy->ble_2m;
  _ieee_phy = phy->ieee;
  // Bluetooth LE 2M PHY (500 kHz deviation): measured as 326 kHz
  _foff_deviation = _ble ? 326000 : phy->deviation;
  // Bluetooth LE 2M: its own 2 byte preamble and 32 bit access address
  // IEEE 802.15.4: the RF core's timestamp, as it comes
  _ts_sync_us = _ieee ? 0
                : _ble ? 24
                       : (phy->preamble_bytes * 8 + phy->sync_bits) * 1000000ULL / phy->symbol_rate;
  radio_status_t st = _power_up(_ble, _ieee);
  if (st != RADIO_OK) return st;

  rfc_radioOp_t* setup = _ieee ? rf_chip_setup_ieee(phy, _extra_overrides, _n_extra_overrides)
                               : rf_chip_setup(phy, _ble, _extra_overrides, _n_extra_overrides);
  st = _run_op(setup);
  if (st == RADIO_OK && _freq_khz) st = _run_fs();
  return st;
}

void radio_off()
{
  if (!_powered) return;
  radio_tx_wait();
  radio_rx_stop();
  RFCSynthPowerDown();
  _power_down();
}

radio_status_t radio_set_frequency(uint32_t freq_khz)
{
  _freq_khz = freq_khz;
  if (!_powered) return RADIO_OK;  // tuned by radio_init()
  radio_tx_wait();
  radio_rx_stop();
  rf_chip_hposc_update();
  return _run_fs();
}

radio_status_t radio_set_frequency_start(uint32_t freq_khz)
{
  _freq_khz = freq_khz;
  if (!_powered) return RADIO_OK;  // tuned by radio_init()
  radio_tx_wait();
  radio_rx_stop();
  rf_chip_hposc_update();
  _init_fs();
  radio_status_t st = _submit_op((rfc_radioOp_t*)&_fs);
  _fs_running = st == RADIO_OK;
  return st;
}

void radio_set_sync_word(uint32_t tx_sync, uint32_t rx_sync)
{
  _tx_sync = tx_sync;
  _rx_sync = rx_sync;
}

void radio_set_rx_sync_alt(uint32_t rx_sync) { _rx_sync_alt = rx_sync; }

static void _init_tx(const uint8_t* data, uint16_t len)
{
#if RADIO_IEEE
  if (_ieee) {
    // The PHR and the FCS added by the RF core
    memset(&_ieee_tx, 0, sizeof(_ieee_tx));
    _ieee_tx.commandNo = CMD_IEEE_TX;
    _ieee_tx.startTrigger.triggerType = TRIG_NOW;
    _ieee_tx.condition.rule = COND_NEVER;
    _ieee_tx.payloadLen = len;
    _ieee_tx.pPayload = (uint8_t*)data;
    _tx_op = (rfc_radioOp_t*)&_ieee_tx;
    return;
  }
#endif
  if (len > 255 || _ble) {
    memset(&_tx_adv, 0, sizeof(_tx_adv));
    _tx_adv.commandNo = CMD_PROP_TX_ADV;
    _tx_adv.startTrigger.triggerType = TRIG_NOW;
    _tx_adv.condition.rule = COND_NEVER;
    _tx_adv.pktLen = len;
    _tx_adv.preTrigger.triggerType = TRIG_NOW;  // one preamble, as configured
    _tx_adv.syncWord = _tx_sync;
    _tx_adv.pPkt = (uint8_t*)data;
    _tx_op = (rfc_radioOp_t*)&_tx_adv;
    return;
  }
  memset(&_tx, 0, sizeof(_tx));
  _tx.commandNo = CMD_PROP_TX;
  _tx.startTrigger.triggerType = TRIG_NOW;
  _tx.condition.rule = COND_NEVER;
  _tx.pktConf.bUseCrc = 0;
  _tx.pktConf.bVarLen = 0;
  _tx.pktLen = len;
  _tx.syncWord = _tx_sync;
  _tx.pPkt = (uint8_t*)data;
  _tx_op = (rfc_radioOp_t*)&_tx;
}

// micros() time to RAT time: both run from the HF clock, read together
static uint32_t _micros_to_rat(uint32_t us)
{
  bool masked = IntMasterDisable();
  uint32_t now_rat = HWREG(RFC_RAT_BASE + RFC_RAT_O_RATCNT);
  uint32_t now_us = micros();
  if (!masked) IntMasterEnable();
  return now_rat + (int32_t)(us - now_us) * RAT_TICKS_PER_US;
}

radio_status_t radio_tx_start_at(const uint8_t* data, uint16_t len, uint32_t at_us)
{
  if (!_powered) return RADIO_ERR_PARAM;
  if (len == 0 || len > (_ieee ? IEEE_PSDU_MAX : RADIO_MAX_PKT_LEN)) return RADIO_ERR_PARAM;

  radio_tx_wait();
  radio_rx_stop();
  _init_tx(data, len);
  if (at_us) {
    _tx_op->startTrigger.triggerType = TRIG_ABSTIME;
    _tx_op->startTrigger.pastTrig = 1;  // late: at once
    _tx_op->startTime = _micros_to_rat(at_us);
  }
  radio_status_t st = _submit_op(_tx_op);
  _tx_running = st == RADIO_OK;
  return st;
}

radio_status_t radio_tx_start(const uint8_t* data, uint16_t len)
{
  return radio_tx_start_at(data, len, 0);
}

bool radio_tx_done() { return !_tx_running || _cmd_done(RF_STATUS(_tx_op)); }

radio_status_t radio_tx_wait()
{
  radio_status_t st = _fs_wait();
  if (!_tx_running) return st;
  _tx_running = false;
  return _wait_op(_tx_op);
}

radio_status_t radio_send(const uint8_t* data, uint16_t len)
{
  radio_status_t st = radio_tx_start(data, len);
  return st == RADIO_OK ? radio_tx_wait() : st;
}

static void _init_rx_queue(uint16_t len)
{
  for (int i = 0; i < RX_ENTRIES; i++) {
    rfc_dataEntryGeneral_t* e = (rfc_dataEntryGeneral_t*)_rx_entries[i];
    e->pNextEntry = _rx_entries[(i + 1) % RX_ENTRIES];
    e->status = DATA_ENTRY_PENDING;
    e->config.type = DATA_ENTRY_TYPE_GEN;
    e->config.lenSz = 0;
    e->length = len + RX_APPENDED;
    _rx_foff_set[i] = false;
  }
  _rx_queue.pCurrEntry = _rx_entries[0];
  _rx_queue.pLastEntry = 0;  // circular
  _rx_next = 0;
  _rx_len = len;
}

// Variable length RX: partial read entries, one per packet
static void _init_var_queue(uint8_t hdr_len, uint16_t max_len)
{
  for (int i = 0; i < RX_ENTRIES; i++) {
    rfc_dataEntryPartial_t* e = (rfc_dataEntryPartial_t*)_rx_entries[i];
    e->pNextEntry = 0;
    e->status = DATA_ENTRY_PENDING;
    e->config.type = DATA_ENTRY_TYPE_PARTIAL;
    e->config.lenSz = 0;
    // An interrupt every irqIntv bytes (0: 16): the first one at or just
    // after hdr_len bytes
    uint8_t n = (hdr_len + 15) / 16;
    e->config.irqIntv = ((hdr_len + n - 1) / n) & 0x0F;
    e->length = sizeof(e->pktStatus) + sizeof(e->nextIndex) + max_len + RX_APPENDED;
    _rx_foff_set[i] = false;
    _var_ready[i] = false;
  }
  _rx_next = 0;
  _var_cur = 0;
}

// repeat: continuous reception, else stop after the first packet. len 0:
// unlimited (variable length RX)
#if RADIO_IEEE
// IEEE 802.15.4 RX: every frame with a good FCS (no frame filtering), its
// PSDU without the FCS after a length byte (lenSz 1: the bytes after it,
// RSSI and timestamp included)
static void _init_ieee_rx()
{
  for (int i = 0; i < RX_ENTRIES; i++) {
    rfc_dataEntryGeneral_t* e = (rfc_dataEntryGeneral_t*)_rx_entries[i];
    e->config.lenSz = 1;
    e->length = 1 + IEEE_PSDU_MAX + RX_APPENDED;
  }
  memset(&_ieee_out, 0, sizeof(_ieee_out));
  memset(&_ieee_rx, 0, sizeof(_ieee_rx));
  _ieee_rx.commandNo = CMD_IEEE_RX;
  _ieee_rx.startTrigger.triggerType = TRIG_NOW;
  _ieee_rx.condition.rule = COND_NEVER;
  _ieee_rx.channel = 0;  // the CMD_FS frequency
  _ieee_rx.rxConfig.bAutoFlushCrc = 1;
  _ieee_rx.rxConfig.bAutoFlushIgn = 1;
  _ieee_rx.rxConfig.bAppendRssi = 1;
  _ieee_rx.rxConfig.bAppendTimestamp = 1;
  _ieee_rx.pRxQ = &_rx_queue;
  _ieee_rx.pOutput = &_ieee_out;
  _ieee_rx.frameFiltOpt.frameFiltEn = 0;
  _ieee_rx.frameFiltOpt.maxFrameVersion = 3;
  _ieee_rx.frameTypes.bAcceptFt0Beacon = 1;
  _ieee_rx.frameTypes.bAcceptFt1Data = 1;
  _ieee_rx.frameTypes.bAcceptFt2Ack = 1;
  _ieee_rx.frameTypes.bAcceptFt3MacCmd = 1;
  _ieee_rx.frameTypes.bAcceptFt4Reserved = 1;
  _ieee_rx.frameTypes.bAcceptFt5Reserved = 1;
  _ieee_rx.frameTypes.bAcceptFt6Reserved = 1;
  _ieee_rx.frameTypes.bAcceptFt7Reserved = 1;
  // radio_cca(): energy (ours: the threshold per call), correlator, SFD
  _ieee_rx.ccaOpt.ccaEnEnergy = 1;
  _ieee_rx.ccaOpt.ccaEnCorr = 1;
  _ieee_rx.ccaOpt.ccaEnSync = 1;
  _ieee_rx.ccaOpt.ccaCorrThr = 3;
  _ieee_rx.ccaRssiThr = -70;
  _ieee_rx.endTrigger.triggerType = TRIG_NEVER;
  _rx_op = (rfc_radioOp_t*)&_ieee_rx;
}
#endif

static void _init_rx(uint32_t sync_word, uint32_t sync_alt, uint16_t len, bool repeat)
{
  _cs_on = false;
  _init_rx_queue(len);
  _rx_repeat = repeat;
  _rx_foff_on = len <= FOFF_MAX_LEN;
  _var = false;
  memset(&_rx_out, 0, sizeof(_rx_out));
  HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFCPEIEN) = IRQ_RX_ENTRY_DONE;
#if RADIO_IEEE
  if (_ieee) {
    _init_ieee_rx();
    return;
  }
#endif

  // Fixed length: no header, no length field
  if (len == 0 || len > 255 || sync_alt || _ble) {
    memset(&_rx_adv, 0, sizeof(_rx_adv));
    _rx_adv.commandNo = CMD_PROP_RX_ADV;
    _rx_adv.startTrigger.triggerType = TRIG_NOW;
    _rx_adv.condition.rule = COND_NEVER;
    _rx_adv.pktConf.bRepeatOk = repeat;
    _rx_adv.pktConf.bRepeatNok = repeat;
    _rx_adv.rxConf.bAutoFlushIgnored = 1;
    _rx_adv.rxConf.bAppendRssi = 1;
    _rx_adv.rxConf.bAppendTimestamp = 1;
    _rx_adv.syncWord0 = sync_word;
    _rx_adv.syncWord1 = sync_alt;
    _rx_adv.maxPktLen = len;
    _rx_adv.endTrigger.triggerType = TRIG_NEVER;
    _rx_adv.pQueue = &_rx_queue;
    _rx_adv.pOutput = (uint8_t*)&_rx_out;
    _rx_op = (rfc_radioOp_t*)&_rx_adv;
    return;
  }
  memset(&_rx, 0, sizeof(_rx));
  _rx.commandNo = CMD_PROP_RX;
  _rx.startTrigger.triggerType = TRIG_NOW;
  _rx.condition.rule = COND_NEVER;
  _rx.pktConf.bRepeatOk = repeat;
  _rx.pktConf.bRepeatNok = repeat;
  _rx.pktConf.bUseCrc = 0;
  _rx.pktConf.bVarLen = 0;
  _rx.rxConf.bAutoFlushIgnored = 1;
  _rx.rxConf.bAppendRssi = 1;
  _rx.rxConf.bAppendTimestamp = 1;
  _rx.syncWord = sync_word;
  _rx.maxPktLen = len;
  _rx.endTrigger.triggerType = TRIG_NEVER;
  _rx.pQueue = &_rx_queue;
  _rx.pOutput = (uint8_t*)&_rx_out;
  _rx_op = (rfc_radioOp_t*)&_rx;
}

// Wait for the RX command to be running
static radio_status_t _wait_rx_active()
{
  uint32_t timeout = micros() + CMD_TIMEOUT_US;
  while (RF_STATUS(_rx_op) < ACTIVE) {
    if (micros_after(timeout)) return RADIO_ERR_TIMEOUT;
  }
  _last_status = RF_STATUS(_rx_op);
  return _last_status == ACTIVE ? RADIO_OK : RADIO_ERR_CMD;
}

radio_status_t radio_rx_start(uint16_t len)
{
  if (!_powered) return RADIO_ERR_PARAM;
  if (len == 0 || len > RADIO_MAX_PKT_LEN) return RADIO_ERR_PARAM;

  radio_tx_wait();
  radio_rx_stop();
  _init_rx(_rx_sync, _rx_sync_alt, len, true);

  _rx_op->status = IDLE;
  uint32_t cmdsta = RFCDoorbellSendTo((uint32_t)_rx_op);
  if ((cmdsta & 0xFF) != CMDSTA_Done) {
    _last_status = cmdsta;
    return RADIO_ERR_CMD;
  }
  _rx_running = true;
  return _wait_rx_active();
}

radio_status_t radio_rx_start_cs(uint16_t len, int8_t rssi_dbm)
{
#if !RADIO_CS
  (void)len;
  (void)rssi_dbm;
  return RADIO_ERR_PARAM;
#else
  if (!_powered || _ieee || _ble) return RADIO_ERR_PARAM;
  if (len == 0 || len > RADIO_MAX_PKT_LEN) return RADIO_ERR_PARAM;

  radio_tx_wait();
  radio_rx_stop();
  _init_rx(_rx_sync, _rx_sync_alt, len, false);

  // Carrier sense until the RSSI is at or above rssi_dbm (two readings in a
  // row), then the RX command (result TRUE = busy: on to the next command)
  memset(&_cs, 0, sizeof(_cs));
  _cs.commandNo = CMD_PROP_CS;
  _cs.startTrigger.triggerType = TRIG_NOW;
  _cs.condition.rule = COND_STOP_ON_FALSE;
  _cs.pNextOp = _rx_op;
  _cs.csConf.bEnaRssi = 1;
  _cs.csConf.busyOp = 1;  // end on busy
  _cs.csConf.idleOp = 0;  // keep sensing while idle
  _cs.rssiThr = rssi_dbm;
  _cs.numRssiIdle = 1;
  _cs.numRssiBusy = 2;
  _cs.csEndTrigger.triggerType = TRIG_NEVER;
  _cs_on = true;

  _rx_op->status = IDLE;
  _cs.status = IDLE;
  uint32_t cmdsta = RFCDoorbellSendTo((uint32_t)&_cs);
  if ((cmdsta & 0xFF) != CMDSTA_Done) {
    _cs_on = false;
    _last_status = cmdsta;
    return RADIO_ERR_CMD;
  }
  _rx_running = true;
  uint32_t timeout = micros() + CMD_TIMEOUT_US;
  while (RF_STATUS(&_cs) < ACTIVE) {
    if (micros_after(timeout)) return RADIO_ERR_TIMEOUT;
  }
  _last_status = RF_STATUS(&_cs);
  return _last_status == ACTIVE || _cmd_done(_last_status) ? RADIO_OK : RADIO_ERR_CMD;
#endif
}

static radio_status_t _rx_start_var(uint8_t hdr_len, uint16_t max_len, radio_len_fn_t len_fn,
                                    void* ctx, bool once)
{
  if (!_powered) return RADIO_ERR_PARAM;
  if (hdr_len == 0 || hdr_len > 32 || max_len < hdr_len || max_len > RADIO_MAX_PKT_LEN ||
      !len_fn)
    return RADIO_ERR_PARAM;
  // The Bluetooth LE PHY ends short packets with an error when their length
  // comes after their end (measured): the maximum length. IEEE 802.15.4:
  // the PHR's length
  if (_ble || _ieee) return radio_rx_start(max_len);

  radio_tx_wait();
  radio_rx_stop();
  _init_rx(_rx_sync, _rx_sync_alt, 0, false);
  _init_var_queue(hdr_len, max_len);
  _var_hdr_len = hdr_len;
  _var_max_len = max_len;
  _var_len_fn = len_fn;
  _var_ctx = ctx;
  _var_once = once;

  IntDisable(INT_RFC_CPE_0);
  _var = true;
  HWREG(RFC_DBELL_BASE + RFC_DBELL_O_RFCPEIEN) = VAR_IRQS;
  RFCCpe0IntSelect(VAR_IRQS);
  RFCCpeIntClear(VAR_IRQS);
  _rx_running = true;
  _var_start();
  IntEnable(INT_RFC_CPE_0);
  // A first packet may end it already: the interrupt starts the next one
  radio_status_t st = _wait_rx_active();
  if (!_rx_running && !(once && st == RADIO_OK)) return RADIO_ERR_CMD;
  return st == RADIO_ERR_TIMEOUT ? st : RADIO_OK;
}

radio_status_t radio_rx_start_var(uint8_t hdr_len, uint16_t max_len, radio_len_fn_t len_fn,
                                  void* ctx)
{
  return _rx_start_var(hdr_len, max_len, len_fn, ctx, false);
}

radio_status_t radio_rx_start_var_once(uint8_t hdr_len, uint16_t max_len,
                                       radio_len_fn_t len_fn, void* ctx)
{
  return _rx_start_var(hdr_len, max_len, len_fn, ctx, true);
}

radio_status_t radio_send_rx(const uint8_t* data, uint16_t len, uint32_t rx_sync,
                             uint16_t rx_len, uint32_t window_us, radio_packet_t* pkt)
{
  if (!_powered || _ieee) return RADIO_ERR_PARAM;
  // Short packets only: acknowledgments
  if (len == 0 || len > 255 || rx_len == 0 || rx_len > 255) return RADIO_ERR_PARAM;

  radio_tx_wait();
  radio_rx_stop();
  _init_tx(data, len);
  _init_rx(rx_sync, 0, rx_len, false);

  // RX right after TX, until a packet or the end of the window (from the RX
  // start)
  _tx_op->condition.rule = COND_STOP_ON_FALSE;
  _tx_op->pNextOp = _rx_op;
  if (_rx_op == (rfc_radioOp_t*)&_rx_adv) {
    _rx_adv.endTrigger.triggerType = TRIG_REL_START;
    _rx_adv.endTime = window_us * RAT_TICKS_PER_US;
  } else {
    _rx.endTrigger.triggerType = TRIG_REL_START;
    _rx.endTime = window_us * RAT_TICKS_PER_US;
  }

  radio_status_t st = _run_op(_tx_op);
  if (st != RADIO_OK) return st;

  // The TX status is final when the RX command starts
  uint32_t timeout = micros() + window_us + CMD_TIMEOUT_US;
  while (!_cmd_done(RF_STATUS(_rx_op))) {
    if (micros_after(timeout)) {
      _last_status = RF_STATUS(_rx_op);
      RFCDoorbellSendTo(CMDR_DIR_CMD(CMD_ABORT));
      return RADIO_ERR_TIMEOUT;
    }
  }
  _last_status = _rx_op->status;
  if (_last_status == PROP_DONE_RXTIMEOUT) return RADIO_NO_PACKET;
  if (!_cmd_ok(_last_status)) return RADIO_ERR_CMD;
  return radio_receive(pkt) ? RADIO_OK : RADIO_NO_PACKET;
}

// radio_rx_start_cs(): the RX command only runs after the carrier sense
// (else it stays IDLE)
static bool _rx_chain_done()
{
#if RADIO_CS
  if (!_cs_on) return _cmd_done(RF_STATUS(_rx_op));
  uint16_t cs = RF_STATUS(&_cs);
  if (!_cmd_done(cs)) return false;
  // Busy: the RX command comes next (IDLE until the RF core starts it)
  return cs != PROP_DONE_BUSY || _cmd_done(RF_STATUS(_rx_op));
#else
  return _cmd_done(RF_STATUS(_rx_op));
#endif
}

void radio_rx_stop()
{
  if (!_powered || !_rx_running) return;
  IntDisable(INT_RFC_CPE_0);
  _rx_running = false;
  if (!_rx_chain_done()) {
    RFCDoorbellSendTo(CMDR_DIR_CMD(CMD_ABORT));
    uint32_t timeout = micros() + CMD_TIMEOUT_US;
    while (!_rx_chain_done() && micros_before(timeout)) {
    }
  }
  _cs_on = false;
  // A packet that ended before the abort
  if (_var && !_var_stalled) _var_done(false);
  IntEnable(INT_RFC_CPE_0);
}

void radio_poll() {}

// Variable length RX: between two packets, or stalled, the command is done
bool radio_rx_active()
{
  if (!_powered || !_rx_running) return false;
  if (_cs_on) return !_rx_chain_done();  // sensing, or the capture after it
  return _var || RF_STATUS(_rx_op) == ACTIVE;
}

// RAT time to micros(): both run from the HF clock, read together
static uint32_t _rat_to_micros(uint32_t rat)
{
  bool masked = IntMasterDisable();
  uint32_t now_rat = HWREG(RFC_RAT_BASE + RFC_RAT_O_RATCNT);
  uint32_t now_us = micros();
  if (!masked) IntMasterEnable();
  return now_us - (now_rat - rat) / RAT_TICKS_PER_US;
}

bool radio_receive(radio_packet_t* pkt)
{
  rfc_dataEntryGeneral_t* e = (rfc_dataEntryGeneral_t*)_rx_entries[_rx_next];
  if (_var ? !_var_ready[_rx_next] : ENTRY_STATUS(e) != DATA_ENTRY_FINISHED) return false;

  uint8_t* data = _var ? &((rfc_dataEntryPartial_t*)e)->rxData : &e->data;
  uint16_t len = _var ? _var_len[_rx_next] : _rx_len;
  if (_ieee) {
    len = data[0] >= RX_APPENDED ? data[0] - RX_APPENDED : 0;
    data++;
  }
  pkt->len = len;
  memcpy(pkt->data, data, len);
  pkt->rssi = (int8_t)data[len];
  uint8_t* ts = data + len + 1;
  uint32_t rat = ts[0] | ts[1] << 8 | ts[2] << 16 | (uint32_t)ts[3] << 24;
  pkt->timestamp_us = _powered ? _rat_to_micros(rat) + _ts_sync_us : micros();
  int16_t foff = _rx_foff_set[_rx_next] && !_ieee ? _rx_foff[_rx_next] : FOFF_NONE;
  pkt->freq_offset = foff == FOFF_NONE ? RADIO_FREQ_OFFSET_NONE
                     : (int16_t)(foff * (int32_t)_foff_deviation /
                                 (FOFF_COUNTS_PER_DEVIATION * 1000));

  // Pending first: the interrupt only sets finished entries
  ENTRY_STATUS(e) = DATA_ENTRY_PENDING;
  _rx_foff_set[_rx_next] = false;
  _var_ready[_rx_next] = false;
  _rx_next = (_rx_next + 1) % RX_ENTRIES;
  if (_var) {
    IntDisable(INT_RFC_CPE_0);
    if (_rx_running && _var_stalled) _var_start();
    IntEnable(INT_RFC_CPE_0);
  }
  return true;
}

bool radio_receive_early(radio_packet_t* pkt)
{
  if (!_var) return false;
  IntDisable(INT_RFC_CPE_0);
  rfc_dataEntryPartial_t* e = (rfc_dataEntryPartial_t*)_rx_entries[_var_cur];
  uint16_t len = _var_pkt_len;
  bool in = _rx_running && !_var_stalled && _var_len_set && !_var_drop && !_var_taken &&
            RF_STATUS(_rx_op) == ACTIVE && *(volatile uint16_t*)&e->nextIndex >= len;
  if (in) {
    memcpy(pkt->data, &e->rxData, len);
    _var_taken = true;
  }
  bool coming = !in && _rx_running && _var_len_set && !_var_drop && !_var_taken;
  int16_t foff = _rx_foff[_var_cur];
  IntEnable(INT_RFC_CPE_0);
  if (coming) {
    int8_t rssi = radio_rssi();
    if (rssi != RADIO_RSSI_NONE) _var_rssi = rssi;
  }
  if (!in) return false;

  pkt->len = len;
  pkt->rssi = _var_rssi != RADIO_RSSI_NONE ? _var_rssi : radio_rssi();
  pkt->timestamp_us = micros();
  pkt->freq_offset = foff == FOFF_NONE ? RADIO_FREQ_OFFSET_NONE
                     : (int16_t)(foff * (int32_t)_foff_deviation /
                                 (FOFF_COUNTS_PER_DEVIATION * 1000));
  return true;
}

radio_status_t radio_set_tx_power(uint16_t tx_power)
{
  if (!_powered) return RADIO_ERR_PARAM;
  radio_tx_wait();
  static rfc_CMD_SET_TX_POWER_t cmd = {.commandNo = CMD_SET_TX_POWER};
  cmd.txPower = tx_power;
  uint32_t cmdsta = _doorbell((uint32_t)&cmd);
  if ((cmdsta & 0xFF) != CMDSTA_Done) {
    _last_status = cmdsta;
    return RADIO_ERR_CMD;
  }
  return RADIO_OK;
}

int8_t radio_rssi()
{
  if (!radio_rx_active() || RF_STATUS(_rx_op) != ACTIVE) return RADIO_RSSI_NONE;
  uint32_t cmdsta = _doorbell(CMDR_DIR_CMD(CMD_GET_RSSI));
  if ((cmdsta & 0xFF) != CMDSTA_Done) return RADIO_RSSI_NONE;
  return (int8_t)(cmdsta >> 16);  // RADIO_RSSI_NONE (-128) until valid
}

uint8_t radio_cca(int8_t rssi_dbm)
{
#if RADIO_IEEE
  if (!_ieee || !radio_rx_active() || RF_STATUS(_rx_op) != ACTIVE) return RADIO_CCA_INVALID;
  // An immediate command: the running CMD_IEEE_RX's CCA state
  static rfc_CMD_IEEE_CCA_REQ_t cmd;
  memset(&cmd, 0, sizeof(cmd));
  cmd.commandNo = CMD_IEEE_CCA_REQ;
  uint32_t cmdsta = _doorbell((uint32_t)&cmd);
  if ((cmdsta & 0xFF) != CMDSTA_Done || cmd.currentRssi == RADIO_RSSI_NONE)
    return RADIO_CCA_INVALID;
  uint8_t f = 0;
  if (cmd.currentRssi >= rssi_dbm) f |= RADIO_CCA_ENERGY;
  if (cmd.ccaInfo.ccaCorr == 1) f |= RADIO_CCA_SIGNAL;
  if (cmd.ccaInfo.ccaSync) f |= RADIO_CCA_FRAME;
  return f;
#else
  (void)rssi_dbm;
  return RADIO_CCA_INVALID;
#endif
}

void radio_rx_stats(radio_rx_stats_t* stats)
{
#if RADIO_IEEE
  if (_ieee) {
    stats->ok = _ieee_out.nRxBeacon + _ieee_out.nRxData + _ieee_out.nRxAck +
                _ieee_out.nRxMacCmd + _ieee_out.nRxReserved;
    stats->nok = _ieee_out.nRxNok;
    stats->buf_full = _ieee_out.nRxBufFull;
    return;
  }
#endif
  stats->ok = _rx_out.nRxOk;
  stats->nok = _rx_out.nRxNok;
  stats->buf_full = _rx_out.nRxBufFull;
}

void radio_set_extra_overrides(const uint32_t* words, uint8_t n)
{
  if (n > RADIO_EXTRA_OVERRIDES) n = RADIO_EXTRA_OVERRIDES;
  memcpy(_extra_overrides, words, n * sizeof(uint32_t));
  _n_extra_overrides = n;
}

uint16_t radio_last_status() { return _last_status; }

int16_t radio_hposc_offset() { return rf_chip_hposc_offset(); }
