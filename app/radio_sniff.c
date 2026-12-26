#include "radio_sniff.h"

#include <string.h>

#include "nrf.h"
#include "nrf_radio.h"

/* BLE channel index -> absolute frequency in MHz. */
static uint16_t channel_to_frequency(uint8_t channel)
{
    if (channel == 37) return 2402;
    if (channel == 38) return 2426;
    if (channel == 39) return 2480;
    if (channel <= 10) return 2404 + 2 * channel;
    return 2406 + 2 * channel;
}

static void ensure_hfclk(void)
{
    if ((NRF_CLOCK->HFCLKSTAT & (CLOCK_HFCLKSTAT_SRC_Msk | CLOCK_HFCLKSTAT_STATE_Msk)) !=
        ((CLOCK_HFCLKSTAT_SRC_Xtal << CLOCK_HFCLKSTAT_SRC_Pos) |
         (CLOCK_HFCLKSTAT_STATE_Running << CLOCK_HFCLKSTAT_STATE_Pos)))
    {
        NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
        NRF_CLOCK->TASKS_HFCLKSTART = 1;
        while (NRF_CLOCK->EVENTS_HFCLKSTARTED == 0) {}
    }
}

void radio_sniff_disable(void)
{
    NRF_RADIO->TASKS_DISABLE = 1;
    while (NRF_RADIO->EVENTS_DISABLED == 0) {}
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->SHORTS = 0;
}

/* --- 1M PHY promiscuous AA capture (port of btlejack radio_set_sniff) --- */

static uint8_t s_aa_buffer[10];

void radio_btlejack_sniff_aa(uint8_t channel)
{
    radio_btlejack_sniff_aa_cfg(channel, 0x00000000u, 0xAA, 1);
}

void radio_btlejack_sniff_aa_ex(uint8_t channel, uint32_t base0)
{
    radio_btlejack_sniff_aa_cfg(channel, base0, 0xAA, 1);
}

void radio_btlejack_sniff_aa_cfg(uint8_t channel, uint32_t base0, uint8_t prefix0, uint8_t balen)
{
    radio_sniff_disable();
    ensure_hfclk();

    NRF_RADIO->TXPOWER     = (RADIO_TXPOWER_TXPOWER_0dBm << RADIO_TXPOWER_TXPOWER_Pos);
    NRF_RADIO->TXADDRESS   = 0;
    NRF_RADIO->RXADDRESSES = 1;
    NRF_RADIO->FREQUENCY   = channel_to_frequency(channel) - 2400;
    NRF_RADIO->MODE        = (RADIO_MODE_MODE_Ble_1Mbit << RADIO_MODE_MODE_Pos);

    NRF_RADIO->BASE0   = base0;
    NRF_RADIO->PREFIX0 = prefix0;
    NRF_RADIO->PCNF0   = 0x00000000; /* LFLEN=0, S0LEN=0, S1LEN=0, PLEN=8bit */
    NRF_RADIO->PCNF1   = (((uint32_t)(balen & 0x7u)) << 16) | 0x00000A0Au;

    NRF_RADIO->CRCCNF  = 0x0;
    NRF_RADIO->CRCINIT = 0xFFFF;
    NRF_RADIO->CRCPOLY = 0x11021;

    NRF_RADIO->PACKETPTR = (uint32_t)s_aa_buffer;
    NRF_RADIO->SHORTS    = RADIO_SHORTS_ADDRESS_RSSISTART_Msk;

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
    NRF_RADIO->TASKS_START = 1;
    return true;
}

/* --- BLE 2M PHY promiscuous AA capture --- */

void radio_btlejack_sniff_2m(uint8_t channel, uint8_t balen, uint32_t base0, uint8_t prefix0)
{
    radio_sniff_disable();
    ensure_hfclk();

    NRF_RADIO->TXPOWER   = (RADIO_TXPOWER_TXPOWER_0dBm << RADIO_TXPOWER_TXPOWER_Pos);
    NRF_RADIO->TXADDRESS = 0;
    NRF_RADIO->FREQUENCY = channel_to_frequency(channel) - 2400;
    NRF_RADIO->MODE      = (RADIO_MODE_MODE_Ble_2Mbit << RADIO_MODE_MODE_Pos);

    if (balen == 1 && base0 == 0 && prefix0 == 0)
    {
        /* Match both 16-bit BLE 2M preambles at once:
         * addr0 = 0xAA 0xAA, addr1 = 0x55 0x55. */
        NRF_RADIO->RXADDRESSES = 0x03;
        NRF_RADIO->BASE0       = 0xAA000000u;
        NRF_RADIO->BASE1       = 0x55000000u;
        NRF_RADIO->PREFIX0     = 0x000055AAu;
        NRF_RADIO->PCNF0       = (RADIO_PCNF0_PLEN_8bit << RADIO_PCNF0_PLEN_Pos);
    }
    else
    {
        NRF_RADIO->RXADDRESSES = 0x01;
        NRF_RADIO->BASE0       = base0;
        NRF_RADIO->PREFIX0     = prefix0;
        NRF_RADIO->PCNF0       = (balen == 3)
            ? (RADIO_PCNF0_PLEN_16bit << RADIO_PCNF0_PLEN_Pos)
            : (RADIO_PCNF0_PLEN_8bit << RADIO_PCNF0_PLEN_Pos);
    }
    NRF_RADIO->PCNF1 = (((uint32_t)(balen & 0x7u)) << 16) | 0x00000A0Au;

    NRF_RADIO->CRCCNF  = 0x0;
    NRF_RADIO->CRCINIT = 0xFFFF;
    NRF_RADIO->CRCPOLY = 0x11021;

    NRF_RADIO->PACKETPTR = (uint32_t)s_aa_buffer;
    NRF_RADIO->SHORTS    = RADIO_SHORTS_ADDRESS_RSSISTART_Msk;

    NRF_RADIO->EVENTS_READY = 0;
    NRF_RADIO->TASKS_RXEN = 1;
    while (NRF_RADIO->EVENTS_READY == 0) {}

    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->TASKS_START = 1;
}

/* --- Hardware 1 MHz timer + full BLE 2M packet RX (whitening + 24-bit CRC) --- */

static uint8_t s_ble_buf[260];

void radio_timer_init(void)
{
    ensure_hfclk();
    NRF_TIMER0->TASKS_STOP = 1;
    NRF_TIMER0->TASKS_CLEAR = 1;
    NRF_TIMER0->MODE = TIMER_MODE_MODE_Timer;
    NRF_TIMER0->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
    NRF_TIMER0->PRESCALER = 4; /* 16 MHz / 2^4 = 1 MHz (1 us/tick) */
    NRF_TIMER0->TASKS_START = 1;

    /* PPI channel 0: capture TIMER0->CC[0] at the hardware EVENTS_ADDRESS instant. */
    NRF_PPI->CH[0].EEP = (uint32_t)&NRF_RADIO->EVENTS_ADDRESS;
    NRF_PPI->CH[0].TEP = (uint32_t)&NRF_TIMER0->TASKS_CAPTURE[0];
    NRF_PPI->CHENSET = (1UL << 0);
}

uint32_t radio_timer_now_us(void)
{
    NRF_TIMER0->TASKS_CAPTURE[1] = 1;
    return NRF_TIMER0->CC[1];
}

void radio_ble2m_rx_start(uint8_t channel, uint32_t aa, uint32_t crc_init)
{
    radio_sniff_disable();
    ensure_hfclk();

    NRF_RADIO->TXPOWER     = (RADIO_TXPOWER_TXPOWER_0dBm << RADIO_TXPOWER_TXPOWER_Pos);
    NRF_RADIO->TXADDRESS   = 0;
    NRF_RADIO->RXADDRESSES = 1;
    NRF_RADIO->FREQUENCY   = channel_to_frequency(channel) - 2400;
    NRF_RADIO->MODE        = (RADIO_MODE_MODE_Ble_2Mbit << RADIO_MODE_MODE_Pos);

    NRF_RADIO->BASE0   = (aa & 0x00FFFFFFu) << 8;
    NRF_RADIO->PREFIX0 = (aa >> 24) & 0xFFu;

    NRF_RADIO->PCNF0 = (8UL << RADIO_PCNF0_LFLEN_Pos) |
                       (1UL << RADIO_PCNF0_S0LEN_Pos) |
                       (0UL << RADIO_PCNF0_S1LEN_Pos) |
                       (RADIO_PCNF0_PLEN_16bit << RADIO_PCNF0_PLEN_Pos);
    NRF_RADIO->PCNF1 = (255UL << RADIO_PCNF1_MAXLEN_Pos) |
                       (0UL << RADIO_PCNF1_STATLEN_Pos) |
                       (3UL << RADIO_PCNF1_BALEN_Pos) |
                       (RADIO_PCNF1_ENDIAN_Little << RADIO_PCNF1_ENDIAN_Pos) |
                       (RADIO_PCNF1_WHITEEN_Enabled << RADIO_PCNF1_WHITEEN_Pos);

    NRF_RADIO->DATAWHITEIV = (channel & 0x3Fu) | 0x40u;

    NRF_RADIO->CRCCNF  = (RADIO_CRCCNF_LEN_Three << RADIO_CRCCNF_LEN_Pos) |
                         (RADIO_CRCCNF_SKIPADDR_Skip << RADIO_CRCCNF_SKIPADDR_Pos);
    NRF_RADIO->CRCPOLY = 0x00065Bu;
    NRF_RADIO->CRCINIT = crc_init & 0x00FFFFFFu;

    NRF_RADIO->PACKETPTR = (uint32_t)s_ble_buf;
    NRF_RADIO->SHORTS    = RADIO_SHORTS_ADDRESS_RSSISTART_Msk;

    NRF_RADIO->EVENTS_READY = 0;
    NRF_RADIO->TASKS_RXEN = 1;
    while (NRF_RADIO->EVENTS_READY == 0) {}

    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->TASKS_START = 1;
}

bool radio_ble2m_poll(uint8_t * out_pdu, uint8_t * p_len, uint8_t * p_rssi,
                      uint32_t * p_ts_us, bool * p_crc_ok)
{
    if (NRF_RADIO->EVENTS_END == 0)
    {
        return false;
    }
    NRF_RADIO->EVENTS_END = 0;
    *p_crc_ok = (NRF_RADIO->CRCSTATUS == RADIO_CRCSTATUS_CRCSTATUS_CRCOk);
    *p_ts_us  = NRF_TIMER0->CC[0];
    *p_rssi   = nrf_radio_rssi_sample_get();
    uint8_t plen = s_ble_buf[1];
    out_pdu[0] = s_ble_buf[0];
    out_pdu[1] = plen;
    if (plen > 0) memcpy(&out_pdu[2], &s_ble_buf[2], plen);
    *p_len = plen;
    NRF_RADIO->TASKS_START = 1;
    return true;
}
