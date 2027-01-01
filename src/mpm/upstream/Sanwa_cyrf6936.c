#include "mpm_compat.h"  // mpm-v2
/*
 This project is free software: you can redistribute it and/or modify
 it under the terms of the GNU General Public License as published by
 the Free Software Foundation, either version 3 of the License, or
 (at your option) any later version.

 Multiprotocol is distributed in the hope that it will be useful,
 but WITHOUT ANY WARRANTY; without even the implied warranty of
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 GNU General Public License for more details.

 You should have received a copy of the GNU General Public License
 along with Multiprotocol.  If not, see <http://www.gnu.org/licenses/>.
 
 */
// Compatible with Sanwa / Airtronics FHSS-1 receivers: 92224, 92124 (TX: RDS8000, Aero Sport 5)

#if defined(SANWA_CYRF6936_INO)

#include "iface_cyrf6936.h"

//#define SANWA_FORCE_ID

#define SANWA_PACKET_SIZE		20
#define SANWA_BIND_PACKET_SIZE	11
#define SANWA_BIND_CHANNEL		1
#define SANWA_FIRST_CHANNEL		14
#define SANWA_NUM_CHANNELS		51
#define SANWA_PACKET_PERIOD		23645
#define SANWA_REFILL_TIME		3000	// The 16 bytes CYRF buffer has room for the last 4 after 2.1ms and is empty after 8.2ms
#define SANWA_BIND_DELAY		1350	// The bind packets start later than the normal ones
#define SANWA_BIND_COUNT		85		// 2s

enum {
	SANWA_BIND = 0,
	SANWA_DATA1,
	SANWA_DATA2,
};

// Data codes: 0..40 = DSM_pncodes, 41..44 = SANWA_pncodes
const uint8_t PROGMEM SANWA_code_list[64] = {
	20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 35, 31, 32, 41, 10,
	11, 33, 12, 34, 42, 13, 14, 43, 44, 15, 16, 17, 18, 19, 20, 21,
	22, 23, 24, 25, 26,  0,  1,  2, 33,  3,  4,  5,  6,  7,  8,  9,
	41, 10, 11, 33, 12, 34, 42, 13, 14, 43, 44, 15, 16, 17, 18, 19,
};
const uint8_t PROGMEM SANWA_pncodes[][8] = {
	{ 0x38, 0xB3, 0x31, 0xAB, 0x24, 0x78, 0xA6, 0xBD },
	{ 0xF6, 0xCE, 0x0D, 0x12, 0xE3, 0x66, 0xA6, 0x94 },
	{ 0x93, 0x9C, 0x4E, 0x14, 0x1A, 0x39, 0xCF, 0xE6 },
	{ 0xC9, 0x2C, 0x06, 0x93, 0x86, 0xB9, 0x9E, 0xD7 },
};

static void __attribute__((unused)) SANWA_load_code(uint8_t num)
{
	const uint8_t *src = num > 40 ? SANWA_pncodes[num-41] : DSM_pncodes[num];
	uint8_t code[16];
	for(uint8_t i=0; i<8; i++)
		code[i] = code[i+8] = pgm_read_byte_near(&src[i]);
	CYRF_ConfigDataCode(code);
}

static uint8_t __attribute__((unused)) SANWA_lcg(uint8_t val)
{
	return (13*val + rf_ch_num) & 0x3F;
}

static void __attribute__((unused)) SANWA_next_hop()
{
	do
		hopping_frequency_no = SANWA_lcg(hopping_frequency_no);
	while(hopping_frequency_no >= SANWA_NUM_CHANNELS);
}

// The bind at the normal power, not CYRF_BIND_POWER (33dB down)
static void __attribute__((unused)) SANWA_SetPower()
{
	bool binding = IS_BIND_IN_PROGRESS;
	BIND_DONE;						// CYRF_SetPower(): the normal power
	CYRF_SetPower(0x38);			// 64 chips SDR
	if(binding)
		BIND_IN_PROGRESS;
}

static void __attribute__((unused)) SANWA_send_packet(uint8_t length)
{
	SANWA_SetPower();
	CYRF_WriteRegister(CYRF_01_TX_LENGTH, length);
	CYRF_WriteRegister(CYRF_02_TX_CTRL, 0x40);				// Clear the buffer
	CYRF_WriteRegisterMulti(CYRF_20_TX_BUFFER, packet, length > 16 ? 16 : length);
	CYRF_WriteRegister(CYRF_02_TX_CTRL, 0x80);				// Start to send
}

static void __attribute__((unused)) SANWA_send_bind_packet()
{
	packet[0] = 0x07;
	packet[1] = 0x06;
	packet[2] = 0x01;
	packet[3] = 0x12;
	memcpy(&packet[4], rx_tx_addr, 4);
	packet[8] = 0x89;
	packet[9] = 0x89 ^ rx_tx_addr[0] ^ rx_tx_addr[1] ^ rx_tx_addr[2] ^ rx_tx_addr[3];
	packet[10]= 0x12;
	SANWA_send_packet(SANWA_BIND_PACKET_SIZE);
}

static void __attribute__((unused)) SANWA_send_data_packet()
{
	SANWA_load_code(pgm_read_byte_near(&SANWA_code_list[SANWA_lcg(hopping_frequency_no)]));
	CYRF_ConfigRFChannel(SANWA_FIRST_CHANNEL + hopping_frequency_no);

	memcpy(packet, rx_tx_addr, 4);
	for(uint8_t i=0; i<8; i++)
	{	// 11 bits value: us=500+val/1.2, CRC5: poly 0x05, init 0
		uint16_t val = (uint16_t)convert_channel_16b_nolimit(CH_EATR[i], 586, 1814, false) << 5;
		uint16_t crc5 = val;
		for(uint8_t j=0; j<11; j++)
		{
			if(crc5 & 0x8000)
				crc5 ^= 0x9400;								// 0x25<<10
			crc5 <<= 1;
		}
		val |= crc5 >> 11;
		packet[4+i*2] = val >> 8;
		packet[5+i*2] = val;
	}
	SANWA_send_packet(SANWA_PACKET_SIZE);
}

static void __attribute__((unused)) SANWA_RF_init()
{
	CYRF_WriteRegister(CYRF_28_CLK_EN, 0x02);
	CYRF_WriteRegister(CYRF_32_AUTO_CAL_TIME, 0x3C);
	CYRF_WriteRegister(CYRF_35_AUTOCAL_OFFSET, 0x14);
	CYRF_WriteRegister(CYRF_06_RX_CFG, 0x48);
	CYRF_WriteRegister(CYRF_1B_TX_OFFSET_LSB, 0x55);
	CYRF_WriteRegister(CYRF_1C_TX_OFFSET_MSB, 0x05);
	CYRF_WriteRegister(CYRF_39_ANALOG_CTRL, 0x01);			// Synth settling time for all channels is the same as for slow channels
	CYRF_WriteRegister(CYRF_10_FRAMING_CFG, 0x4A);			// No SOP, no length
	CYRF_WriteRegister(CYRF_1F_TX_OVERRIDE, 0x04);			// No CRC
	SANWA_SetPower();
	CYRF_SetTxRxMode(TX_EN);
}

static void __attribute__((unused)) SANWA_config_bind()
{
	CYRF_WritePreamble(0xAAAA03);							// 48 alternating chips
	SANWA_load_code(0);
	CYRF_ConfigRFChannel(SANWA_BIND_CHANNEL);
}

static void __attribute__((unused)) SANWA_initialize_txid()
{
	#ifdef SANWA_FORCE_ID
		memcpy(rx_tx_addr, (uint8_t *)"\x2F\x4B\x50\x33", 4);
	#endif
	rf_ch_num = rx_tx_addr[0] ^ rx_tx_addr[1] ^ rx_tx_addr[2] ^ rx_tx_addr[3];
	if((rf_ch_num & 0x01) == 0)
	{	// Must be odd to go through all the channels, not using rx_tx_addr[3] since it has the RX_num
		rx_tx_addr[0] ^= 0x01;
		rf_ch_num ^= 0x01;
	}
	rf_ch_num &= 0x3F;
}

uint16_t SANWA_callback()
{
	if(phase == SANWA_DATA2)
	{	// The 16 first bytes are partly sent, add the end of the packet
		CYRF_WriteRegisterMulti(CYRF_20_TX_BUFFER, &packet[16], SANWA_PACKET_SIZE - 16);
		phase = SANWA_DATA1;
		return SANWA_PACKET_PERIOD - SANWA_REFILL_TIME;
	}
	#ifdef MULTI_SYNC
		telemetry_set_input_sync(SANWA_PACKET_PERIOD);
	#endif
	if(phase == SANWA_BIND)
	{
		SANWA_send_bind_packet();
		SANWA_next_hop();									// The hops go on during the bind
		if(--bind_counter)
			return SANWA_PACKET_PERIOD;
		BIND_DONE;
		phase = SANWA_DATA1;
		return SANWA_PACKET_PERIOD - SANWA_BIND_DELAY;
	}
	CYRF_WritePreamble(0xAAAA00);							// No preamble
	SANWA_send_data_packet();
	SANWA_next_hop();
	phase = SANWA_DATA2;
	return SANWA_REFILL_TIME;
}

void SANWA_init()
{
	SANWA_initialize_txid();
	SANWA_RF_init();
	hopping_frequency_no = 0;
	if(IS_BIND_IN_PROGRESS)
	{
		SANWA_config_bind();
		bind_counter = SANWA_BIND_COUNT;
		phase = SANWA_BIND;
	}
	else
		phase = SANWA_DATA1;
}

#endif

/*
Sanwa / Airtronics FHSS-1
-------------------------
CYRF6936 (or CYWUSB6934) 64 chips SDR: 15.625kbps, no SOP, no length, no CRC16, no preamble.
One packet every 23.6ms on 51 channels, 14 to 64:
  C = (ID0 ^ ID1 ^ ID2 ^ ID3) & 0x3F, must be odd -> 32 hop sequences
  next = (13 * n + C) & 0x3F, again if >= 51. Channel = 14 + n
  data code = list[(13 * n + C) & 0x3F], see SANWA_code_list
Packet, 20 bytes: ID0..ID3 then 8 channels E,A,T,R,5,6,7,8 of 2 bytes, high byte first:
  value<<5 | CRC5(value), value 11 bits: us = 500 + value / 1.2
Bind packet, 11 bytes, on channel 1 with data code 0 and a preamble of 48 alternating chips:
  07 06 01 12 ID0 ID1 ID2 ID3 89 XOR(ID0..ID3,89) 12
*/
