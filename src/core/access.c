// FrSky ACCESS 2.4 GHz frames and hops (access.h, doc/access.md)
#include "access.h"

void access_hop_table(uint16_t id, uint8_t table[ACCESS_HOPS])
{
  access_hop_table_ex(id, false, table);
}

void access_hop_table_ex(uint16_t id, bool lbt, uint8_t table[ACCESS_HOPS])
{
  // ISRM 0x9310 / RX6R 0x99f0; ACCST D16 LBT: other skips (MULTI FrSkyX2_init_hop)
  uint8_t s = id % 46;
  if (s == 11 || s == 34) s++;
  uint8_t base = id % 5;
  for (uint8_t i = 0; i < ACCESS_HOPS; i++) {
    uint8_t ch = (uint8_t)(((s + 1) * i % 47) * 5 + base);
    if (lbt) {
      if (ch <= 1 || ch == 43 || ch == 44 || ch == 87 || ch == 88 || ch == 129 || ch == 130 ||
          ch == 173 || ch == 174)
        ch += 2;
      else if (ch >= 216 && ch <= 218)
        ch += 3;
      table[i] = ch;
      continue;
    }
    switch (ch) {
      case 3: case 4: case 46: case 47: case 90: case 91:
      case 133: case 134: case 176: case 177: case 220: case 221:
        ch += 2;
        break;
    }
    table[i] = ch;
  }
}

uint8_t access_key_tx(uint16_t id) { return (uint8_t)(id * 0xD7) ^ 0x83; }

uint8_t access_key_rx(uint16_t id) { return (uint8_t)(id * 0xD7) ^ 0x74; }

uint8_t access_key_len(uint8_t key)
{
  uint8_t n = key & 7;
  return n < 3 ? 3 : n;
}

// FrSkyX_CRCTable(): 16 entries for the low nibble, 0x1081 x the high one
static const uint16_t _crc_short[16] = {0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD,
                                        0x6536, 0x74BF, 0x8C48, 0x9DC1, 0xAF5A, 0xBED3,
                                        0xCA6C, 0xDBE5, 0xE97E, 0xF8F7};

uint16_t access_crc(const uint8_t* p, uint8_t n)
{
  uint16_t crc = 0;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t v = (uint8_t)(crc >> 8) ^ p[i];
    crc = (uint16_t)(crc << 8) ^ _crc_short[v & 0x0F] ^ (uint16_t)(0x1081 * (v >> 4));
  }
  return crc;
}

bool access_crc_ok(const uint8_t* f, uint8_t len)
{
  if (len < 5) return false;
  return access_crc(f + 2, len - 4) == (f[len - 2] << 8 | f[len - 1]);
}

bool access_tlm_crc_ok(const uint8_t* f, uint8_t len, uint8_t key)
{
  if (len < 5 || len > ACCESS_FRAME_MAX) return false;
  // CRC over f[2], plain f[3], f[4] .. f[len - 3]
  uint8_t buf[ACCESS_FRAME_MAX];
  for (uint8_t i = 2; i < len - 2; i++) buf[i - 2] = f[i];
  buf[1] = f[3] ^ key;
  return access_crc(buf, len - 4) == (f[len - 2] << 8 | f[len - 1]);
}

void access_hop_state(const uint8_t* f, uint8_t key, uint8_t* index, uint8_t* skip)
{
  // Bytes 3 and 4 are always under the key (it covers 3 bytes at least)
  uint16_t st = (uint8_t)(f[3] ^ key) | (uint8_t)(f[4] ^ key) << 8;
  *index = st & 0x3F;
  *skip = (st >> 6) & 0x3F;
}

uint8_t access_hops_between(uint8_t a, uint8_t b, uint8_t skip)
{
  uint8_t i = a;
  for (uint8_t k = 0; k < ACCESS_HOPS; k++) {
    if (i == b) return k;
    i = access_next(i, skip);
  }
  return ACCESS_HOPS;
}

uint8_t access_mode(const uint8_t* f, uint8_t key)
{
  return (f[5] ^ key) & 0xC0;  // the key covers bytes 3..5 at least
}
