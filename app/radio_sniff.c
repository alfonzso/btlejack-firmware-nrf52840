#include "radio_sniff.h"

#include <string.h>

#include "nrf.h"
#include "nrf_radio.h"
#include "nrf_delay.h"

/* BLE csatornaindex -> abszolut frekvencia MHz-ben (nrf_radio_frequency_set
 * ezt az abszolut erteket varja, NEM a 2400 MHz-tol szamitott eltolast!). */
static uint16_t channel_to_frequency(uint8_t channel)
{
    if (channel == 37) return 2402;
    if (channel == 38) return 2426;
    if (channel == 39) return 2480;
    if (channel <= 10) return 2404 + 2 * channel;
    return 2406 + 2 * channel;
}

/* Az általános hirdetési (advertising) hozzáférési cím: 0x8E89BED6.
 * A Nordic regiszterek a legfelső bájtot a PREFIX-be, az alsó hármat a
 * BASE-be várják, a BASE regiszter saját alsó bájtja ilyenkor nem számít. */
#define ADV_ACCESS_ADDRESS_PREFIX 0x8Eu
#define ADV_ACCESS_ADDRESS_BASE   0x89BED600u

static radio_sniff_packet_t * mp_rx_buffer; /* RADIO->PACKETPTR erre mutat */

void radio_sniff_configure(uint8_t channel, bool promiscuous)
{
    NRF_RADIO->TASKS_DISABLE = 1;
    while (NRF_RADIO->EVENTS_DISABLED == 0) {}
    NRF_RADIO->EVENTS_DISABLED = 0;

    nrf_radio_mode_set(NRF_RADIO_MODE_BLE_1MBIT);
    nrf_radio_frequency_set(channel_to_frequency(channel));

    nrf_radio_packet_conf_t packet_conf;
    memset(&packet_conf, 0, sizeof(packet_conf));
    packet_conf.lflen      = 8;    /* a PDU LENGTH mezeje 8 bites */
    packet_conf.s0len      = 1;    /* a PDU elso fejlec-bajtja (tipus) */
    packet_conf.s1len      = 0;
    packet_conf.plen       = NRF_RADIO_PREAMBLE_LENGTH_8BIT;
    packet_conf.maxlen     = sizeof(mp_rx_buffer->data);
    packet_conf.statlen    = 0;
    packet_conf.big_endian = false; /* BLE: a legkisebb helyiertek jon eloszor */
    packet_conf.whiteen    = true;  /* BLE adatcsatornakon mindig van feherites */

    if (promiscuous)
    {
        /* A dokumentalt Goodspeed/Cauquil-fele trukk (Btlejack is ezt
         * hasznalja nRF51-en): a cimet a BLE preambulum mintajara (0xAA =
         * 10101010) allitjuk, BALEN=0 mellett -- NEM egy veletlenszeru
         * rossz cimre. Az otlet szerint ez a minta konnyen "becsapja" a
         * korrelatort, igy szinte minden csomagra racsap. */
        packet_conf.balen = 0;
        nrf_radio_base0_set(0xAAAAAAAAu);
        nrf_radio_prefix0_set(0xAAu);
    }
    else
    {
        /* Kontroll: a hivatalos, pontos cim szerinti vetel a hirdetesi
         * csatorna ismert cimere. Ennek mukodnie KELL, ha a kodunk es a
         * huzalozas rendben van -- ezzel kulonitjuk el a "a trukk nem
         * mukodik" hibat a "a tesztprogramunk hibas" hibatol. */
        packet_conf.balen = 3;
        nrf_radio_base0_set(ADV_ACCESS_ADDRESS_BASE);
        nrf_radio_prefix0_set(ADV_ACCESS_ADDRESS_PREFIX);
    }

    nrf_radio_packet_configure(&packet_conf);
    nrf_radio_rxaddresses_set(1u << 0); /* a 0. logikai cimen figyelünk */

    /* A BLE CRC a cimet nem szamolja bele; ha a trukk miatt nincs ismert
     * cimunk, ez amugy sem lesz ervenyes, de nem szurunk ra. */
    nrf_radio_crc_configure(3, NRF_RADIO_CRC_ADDR_SKIP, 0x0000065Bu);
    NRF_RADIO->CRCINIT = 0x555555u;

    /* A PDU fejlec+payload a csatornaindexszel van "feherítve" (whitening);
     * enelkul a hossz/tipus bajtok is ertelmetlenek es a CRC sose stimmel. */
    NRF_RADIO->DATAWHITEIV = channel & 0x3Fu;

    NRF_RADIO->SHORTS =
        (NRF_RADIO_SHORT_READY_START_MASK) |
        (NRF_RADIO_SHORT_ADDRESS_RSSISTART_MASK) |
        (NRF_RADIO_SHORT_DISABLED_RSSISTOP_MASK);
}

bool radio_sniff_receive_one(radio_sniff_packet_t * p_packet, uint32_t timeout_us)
{
    mp_rx_buffer = p_packet;
    nrf_radio_packetptr_set(p_packet->data);

    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->TASKS_RXEN = 1;

    uint32_t waited = 0;
    while (NRF_RADIO->EVENTS_END == 0)
    {
        nrf_delay_us(20);
        waited += 20;
        if (waited >= timeout_us)
        {
            NRF_RADIO->TASKS_DISABLE = 1;
            while (NRF_RADIO->EVENTS_DISABLED == 0) {}
            NRF_RADIO->EVENTS_DISABLED = 0;
            return false;
        }
    }
    NRF_RADIO->EVENTS_END = 0;

    p_packet->rssi    = nrf_radio_rssi_sample_get();
    p_packet->crc_ok  = (NRF_RADIO->CRCSTATUS == 1);
    p_packet->len     = p_packet->data[1]; /* S0(1) + LENGTH(1) utan */
    p_packet->data_len = p_packet->len + 2;
    if (p_packet->data_len > sizeof(p_packet->data))
    {
        p_packet->data_len = sizeof(p_packet->data);
    }

    NRF_RADIO->TASKS_DISABLE = 1;
    while (NRF_RADIO->EVENTS_DISABLED == 0) {}
    NRF_RADIO->EVENTS_DISABLED = 0;
    return true;
}

void radio_sniff_disable(void)
{
    NRF_RADIO->TASKS_DISABLE = 1;
    while (NRF_RADIO->EVENTS_DISABLED == 0) {}
    NRF_RADIO->EVENTS_DISABLED = 0;
}

static uint8_t s_raw_buffer[10];

/* A https://github.com/virtualabs/btlejack-firmware-nrf52 source/radio.cpp
 * radio_set_sniff()-jenek pontos portolasa (eredetileg nRF51-re irva, de a
 * repo nRF52-re keszult es ugyanazokat a regisztereket hasznalja). */
void radio_sniff_configure_btlejack_raw(uint8_t channel, uint32_t base, uint8_t prefix, uint8_t balen)
{
    radio_sniff_disable();

    NRF_RADIO->TXPOWER = (RADIO_TXPOWER_TXPOWER_0dBm << RADIO_TXPOWER_TXPOWER_Pos);
    NRF_RADIO->TXADDRESS = 0;
    NRF_RADIO->RXADDRESSES = 1;

    NRF_RADIO->FREQUENCY = channel_to_frequency(channel) - 2400;
    NRF_RADIO->MODE = (RADIO_MODE_MODE_Ble_1Mbit << RADIO_MODE_MODE_Pos);

    NRF_RADIO->BASE0 = base;
    NRF_RADIO->PREFIX0 = prefix;

    NRF_RADIO->PCNF0 = 0x00000000; /* LFLEN=0, S0LEN=0, S1LEN=0 */
    NRF_RADIO->PCNF1 = 0x00000A0A | ((uint32_t)balen << 16); /* 10 bajt, little, WHITEEN=0 */

    NRF_RADIO->CRCCNF = 0x0; /* CRC teljesen kikapcsolva */
    NRF_RADIO->CRCINIT = 0xFFFF;
    NRF_RADIO->CRCPOLY = 0x11021;

    NRF_RADIO->PACKETPTR = (uint32_t)s_raw_buffer;

    NRF_RADIO->SHORTS = RADIO_SHORTS_ADDRESS_RSSISTART_Msk;

    NRF_RADIO->EVENTS_READY = 0;
    NRF_RADIO->TASKS_RXEN = 1;
    while (NRF_RADIO->EVENTS_READY == 0) {}

    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->TASKS_START = 1;
}

bool radio_sniff_receive_raw(uint8_t out[10], uint8_t * p_rssi, uint32_t timeout_us)
{
    uint32_t waited = 0;
    while (NRF_RADIO->EVENTS_END == 0)
    {
        nrf_delay_us(2);
        waited += 2;
        if (waited >= timeout_us)
        {
            return false;
        }
    }
    NRF_RADIO->EVENTS_END = 0;
    *p_rssi = nrf_radio_rssi_sample_get();
    memcpy(out, s_raw_buffer, 10);
    /* END utan a radio RXIDLE-ben all: ujrainditas nelkul nincs tobb csomag. */
    NRF_RADIO->TASKS_START = 1;
    return true;
}

/* === btlejack SNIFF_AA: a radio_set_sniff() pontos masa (BASE0=0,
 * PREFIX0=0xAA, PCNF1=0x00010A0A, CRC ki, feherites ki), folyamatos vetel. === */
static uint8_t s_aa_buffer[10];

void radio_btlejack_sniff_aa(uint8_t channel)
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

    NRF_RADIO->BASE0   = 0x00000000;
    NRF_RADIO->PREFIX0 = 0xAA;        /* preambulum mint al-cim */
    NRF_RADIO->PCNF0   = 0x00000000;  /* LFLEN=0, S0LEN=0, S1LEN=0 */
    NRF_RADIO->PCNF1   = 0x00010A0A;  /* STATLEN=10, MAXLEN=10, BALEN=1, little, WHITEEN=0 */

    NRF_RADIO->CRCCNF  = 0x0;         /* CRC kikapcsolva */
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
    NRF_RADIO->TASKS_START = 1; /* folyamatos vetel */
    return true;
}
