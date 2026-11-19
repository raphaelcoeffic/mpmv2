// ACCESS: CRC as MULTI-Module FrSkyX_crc() (Python copy), the hop table of
// id 0x1234 (the traced formula, in Python), keys, hop state, and the
// framing: D391's frame decodes the telemetry too (bench accessrx listens
// to both sync words at once)
#include <string.h>
#include "test.h"
#include "access.h"
#include "frame.h"

static void cc2500(frame_t* f, uint16_t sync)
{
  memset(f, 0, sizeof(*f));
  f->type = FRAME_CC2500;
  f->addr[0] = f->addr[2] = sync >> 8;
  f->addr[1] = f->addr[3] = sync & 0xFF;
  f->addr_len = 4;
  f->crc_len = 2;
  f->var_len = true;
  CHECK(frame_init(f));
}

int main(void)
{
  uint8_t d[10];
  for (int i = 0; i < 10; i++) d[i] = i;
  CHECK(access_crc(d, 10) == 0xBED3);
  CHECK(access_crc((const uint8_t*)"123456789", 9) == 0x604A);

  uint8_t t[ACCESS_HOPS], want[ACCESS_HOPS];
  access_hop_table(0x1234, t);
  hex("004b96e1418cd73782cd2d78c3236eb91964af0f5ca505509be64691de3c87d2327dc82873be1e69b4145faa0a55a0",
      want);
  CHECK(!memcmp(t, want, ACCESS_HOPS));
  // Every id: 47 distinct channels of one residue, none of the skipped ones
  for (uint32_t id = 0; id < 0x10000; id += 7) {
    access_hop_table(id, t);
    uint8_t seen[240] = {0};
    for (int i = 0; i < ACCESS_HOPS; i++) {
      CHECK(t[i] < 237 && !seen[t[i]]);
      seen[t[i]] = 1;
      CHECK(t[i] != 3 && t[i] != 4 && t[i] != 46 && t[i] != 47 && t[i] != 220 && t[i] != 221);
    }
  }

  CHECK(access_key_tx(0x1234) == 0x2F);
  CHECK(access_key_rx(0x1234) == 0xD8);
  CHECK(access_key_len(0x2F) == 7);
  CHECK(access_key_len(0x81) == 3);

  // A control frame: id 1234, index 10, skip 13, 16 channels, CRC
  uint8_t f[ACCESS_CONTROL_LEN] = {0x34, 0x12, 0x56};
  uint16_t st = 10 | 13 << 6;
  uint8_t key = access_key_tx(0x1234);
  f[3] = st & 0xFF;
  f[4] = st >> 8;
  f[5] = 0x40 | 1;
  for (int i = 3; i < 3 + access_key_len(key); i++) f[i] ^= key;
  uint16_t crc = access_crc(f + 2, ACCESS_CONTROL_LEN - 4);
  f[31] = crc >> 8;
  f[32] = crc & 0xFF;
  CHECK(access_crc_ok(f, ACCESS_CONTROL_LEN));
  f[20] ^= 1;
  CHECK(!access_crc_ok(f, ACCESS_CONTROL_LEN));
  uint8_t idx, skip;
  access_hop_state(f, key, &idx, &skip);
  CHECK(idx == 10 && skip == 13);
  CHECK(access_mode(f, key) == ACCESS_MODE_16CH);
  CHECK(access_next(46, 13) == 12);
  CHECK(access_next(5, 0) == 6);
  CHECK(access_hops_between(10, access_next(access_next(10, 13), 13), 13) == 2);

  // Captured from an X9 Lite ISRM and the RX6R (ACCESS 2.1.8): a control
  // frame on ch 103 (hop 19/7, 24 ch) and its reply
  uint8_t cf[ACCESS_CONTROL_LEN], tf[ACCESS_TELEMETRY_LEN];
  hex("a1f70667b534b400040440000cc00004400004400004400004408820fe0000e608", cf);
  hex("a1f706a71100fe7e1a1003f1e90000002885", tf);
  CHECK(access_crc_ok(cf, ACCESS_CONTROL_LEN));
  key = access_key_tx(access_id(cf));
  CHECK(key == 0xB4);
  access_hop_state(cf, key, &idx, &skip);
  CHECK(idx == 19 && skip == 7);
  access_hop_table(access_id(cf), t);
  CHECK(t[19] == 103);
  CHECK(access_mode(cf, key) == ACCESS_MODE_24CH);
  CHECK(!access_crc_ok(tf, ACCESS_TELEMETRY_LEN));
  CHECK(access_tlm_crc_ok(tf, ACCESS_TELEMETRY_LEN, access_key_rx(0xF7A1)));
  CHECK((tf[3] ^ access_key_rx(0xF7A1)) == 0xE4);  // RSSI 100: -20 dBm

  // Telemetry on 89CB89CB as the alternative RX sync word: D391's frame
  // decodes it when its RX sync word is the whole sync word (data start =
  // header end, no known byte checked after it)
  frame_t a;
  cc2500(&a, ACCESS_SYNC_TX);
  CHECK(frame_rx_sync(&a) == 0xD391D391u);
  CHECK(a.rx_start == a.hdr_len && a.known_len == a.hdr_len);
  return test_done();
}
