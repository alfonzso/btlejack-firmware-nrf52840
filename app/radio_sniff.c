#include "radio_sniff.h"

#include <string.h>

#include "nrf.h"
#include "nrf_radio.h"
#include "nrf_delay.h"

/* BLE channel index -> absolute frequency in MHz. */
static uint16_t channel_to_frequency(uint8_t channel)
{
    if (channel == 37) return 2402;
    if (channel == 38) return 2426;
    if (channel == 39) return 2480;
    if (channel <= 10) return 2404 + 2 * channel;
    return 2406 + 2 * channel;
}

void radio_sniff_disable(void)
{
    NRF_RADIO->TASKS_DISABLE = 1;
    while (NRF_RADIO->EVENTS_DISABLED == 0) {}
    NRF_RADIO->EVENTS_DISABLED = 0;
}

/* Exact port of radio_set_sniff() from virtualabs/btlejack-firmware-nrf52
 * (source/radio.cpp): pseudo-address set to the BLE preamble pattern
 * (BASE0=0, PREFIX0=0xAA, BALEN=1), CRC disabled, whitening disabled, fixed
 * 10 raw bytes per hit. The receiver latches onto the preamble and collects
 * raw candidate bytes for off-line access-address recovery. Continuous RX. */
static uint8_t s_aa_buffer[10];

void radio_btlejack_sniff_aa(uint8_t channel)
{
    radio_btlejack_sniff_aa_ex(channel, 0x00000000);
}

void radio_btlejack_sniff_aa_ex(uint8_t channel, uint32_t base0)
{
    radio_sniff_disable();

    NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_HFCLKSTART = 1;
    while (NRF_CLOCK->EVENTS_HFCLKSTARTED == 0) {}

    NRF_RADIO->TXPOWER   = (RADIO_TXPOWER_TXPOWER_0dBm << RADIO_TXPOWER_TXPOWER_Pos);
    NRF_RADIO->TXADDRESS = 0;
    NRF_RADIO->RXADDRESSES = 1;
    NRF_RADIO->FREQUENCY = channel_to_frequency(channel) - 2400;
    NRF_RADIO->MODE = (RADIO_MODE_MODE_Ble_1Mbit << RADIO_MODE_MODE_Pos);

    NRF_RADIO->BASE0   = base0;
    NRF_RADIO->PREFIX0 = 0xAA;        /* preamble as pseudo-address */
    NRF_RADIO->PCNF0   = 0x00000000;  /* LFLEN=0, S0LEN=0, S1LEN=0 */
    NRF_RADIO->PCNF1   = 0x00010A0A;  /* STATLEN=10, MAXLEN=10, BALEN=1, little, WHITEEN=0 */

    NRF_RADIO->CRCCNF  = 0x0;         /* CRC disabled */
    NRF_RADIO->CRCINIT = 0xFFFF;
    NRF_RADIO->CRCPOLY = 0x11021;

    NRF_RADIO->PACKETPTR = (uint32_t)s_aa_buffer;
    NRF_RADIO->SHORTS = RADIO_SHORTS_ADDRESS_RSSISTART_Msk;

    NRF_RADIO->EVENTS_READY = 0;
    NRF_RADIO->TASKS_RXEN = 1;
    while (NRF_RADIO->EVENTS_READY == 0) {}

    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->TASKS_START = 1;
}

bool radio_btlejack_poll(uint8_t out[10], uint8_t * p_rssi)
{
    if (NRF_RADIO->EVENTS_END == 0)
    {
        return false;
    }
    NRF_RADIO->EVENTS_END = 0;
    *p_rssi = nrf_radio_rssi_sample_get();
    memcpy(out, s_aa_buffer, 10);
    NRF_RADIO->TASKS_START = 1; /* keep receiving */
    return true;
}
