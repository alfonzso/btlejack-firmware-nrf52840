#ifndef RADIO_SNIFF_H
#define RADIO_SNIFF_H

#include <stdint.h>
#include <stdbool.h>

/* Disable the RADIO peripheral and wait until it is fully stopped. */
void radio_sniff_disable(void);

/* --- btlejack access-address scanning (1M PHY) --- */

/* Exact equivalent of radio_set_sniff(): configure the radio for promiscuous
 * capture on the given channel (BASE0=0, PREFIX0=0xAA, BALEN=1). */
void radio_btlejack_sniff_aa(uint8_t channel);

/* Same, letting the caller pick BASE0 behind the 0xAA prefix. */
void radio_btlejack_sniff_aa_ex(uint8_t channel, uint32_t base0);

/* Full control over BASE0, PREFIX0, and PCNF1.BALEN (0..4) on BLE 1M PHY. */
void radio_btlejack_sniff_aa_cfg(uint8_t channel, uint32_t base0, uint8_t prefix0, uint8_t balen);

/* Non-blocking: if a new hit is available (EVENTS_END), copy 10 raw bytes and
 * the RSSI, restart reception and return true. Otherwise return false. */
bool radio_btlejack_poll(uint8_t out[10], uint8_t * p_rssi);

/* --- BLE 2M PHY promiscuous AA capture & full-packet hardware RX --- */

/* BLE 2M PHY capture. If balen == 1 and base0 == 0 and prefix0 == 0, listens
 * simultaneously on both 16-bit 2M preambles (0xAA+0xAA and 0x55+0x55).
 * If balen == 3, uses standard 16-bit PLEN for 32-bit AA verification. */
void radio_btlejack_sniff_2m(uint8_t channel, uint8_t balen, uint32_t base0, uint8_t prefix0);

/* Initialize TIMER0 at 1 MHz (1 us ticks) and PPI ch0:
 * RADIO->EVENTS_ADDRESS -> TIMER0->TASKS_CAPTURE[0]. */
void radio_timer_init(void);

/* Read the current 32-bit microsecond timestamp from TIMER0. */
uint32_t radio_timer_now_us(void);

/* Start full BLE 2M PHY RX on `channel` with hardware 32-bit AA, whitening,
 * variable-length PDU framing (up to 255 bytes), and 24-bit CRC. */
void radio_ble2m_rx_start(uint8_t channel, uint32_t aa, uint32_t crc_init);

/* Non-blocking poll for a full BLE 2M packet. Returns true if EVENTS_END fired.
 * `*p_crc_ok` reports 24-bit CRC status; `*p_ts_us` is the hardware ADDRESS
 * timestamp; `out_pdu` receives [hdr0][len][payload...] (max 257 bytes). */
bool radio_ble2m_poll(uint8_t * out_pdu, uint8_t * p_len, uint8_t * p_rssi,
                      uint32_t * p_ts_us, bool * p_crc_ok);

#endif
