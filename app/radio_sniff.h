#ifndef RADIO_SNIFF_H
#define RADIO_SNIFF_H

#include <stdint.h>
#include <stdbool.h>

/* Disable the RADIO peripheral and wait until it is fully stopped. */
void radio_sniff_disable(void);

/* --- btlejack access-address scanning (SNIFF_AA phase) --- */

/* Exact equivalent of radio_set_sniff(): configure the radio for promiscuous
 * capture on the given (data) channel. Read hits with radio_btlejack_poll(). */
void radio_btlejack_sniff_aa(uint8_t channel);

/* Same, but lets the caller pick the BASE0 value behind the 0xAA prefix.
 * base0 = 0x00000000 is btlejack's stock config; 0xAA000000 matches a longer
 * preamble run and (empirically, on this hardware) latches real packets. */
void radio_btlejack_sniff_aa_ex(uint8_t channel, uint32_t base0);

/* Non-blocking: if a new hit is available (EVENTS_END), copy 10 raw bytes and
 * the RSSI, restart reception and return true. Otherwise return false. */
bool radio_btlejack_poll(uint8_t out[10], uint8_t * p_rssi);

#endif
