#ifndef RADIO_SNIFF_H
#define RADIO_SNIFF_H

#include <stdint.h>
#include <stdbool.h>

/* A kapott csomag, ahogy a RADIO visszaadja: a PDU fejléce (2 bájt) és a
 * utána jövő payload, plusz a mérőszámok. */
typedef struct
{
    uint8_t  len;       /* a PDU fejlécben lévő LENGTH mező */
    uint8_t  data[48];  /* fejléc (2) + payload, lemásolva a RADIO pufferből */
    uint8_t  data_len;  /* hány bájt érvényes a data[]-ban */
    uint8_t  rssi;      /* -dBm */
    bool     crc_ok;
} radio_sniff_packet_t;

/* channel: BLE csatornaindex (0-39). promiscuous: true = a gyanús BALEN=0
 * trükk, false = a hivatalos, pontos cím szerinti vétel (kontroll teszt). */
void radio_sniff_configure(uint8_t channel, bool promiscuous);

/* Egyszer felveszi a rádiót (RXEN), és ha `timeout_us` alatt csomag jön,
 * kitölti p_packet-et és true-val tér vissza. */
bool radio_sniff_receive_one(radio_sniff_packet_t * p_packet, uint32_t timeout_us);

void radio_sniff_disable(void);

/* A valodi btlejack-firmware-nrf52 radio_set_sniff()-jenek pontos
 * regisztereivel: CRC KIKAPCSOLVA, nincs hosszmezo, fix 10 bajtos
 * "csomagok", feherites kikapcsolva, BALEN=1 PREFIX0=0xAA BASE0=0 cim.
 * Nem dekodol ervenyes PDU-kat -- nyers jelolt bajtokat gyujt, amiket a
 * valodi eszkoz kesobb statisztikailag elemez. */
void radio_sniff_configure_btlejack_raw(uint8_t channel, uint32_t base, uint8_t prefix, uint8_t balen);

/* Folyamatos vetel: a rádió egyszer indul, utana minden END esemenynel
 * (ami ennel a modnal barmilyen "talalatot" jelenthet, nem csak valodi
 * csomagot) kiolvassa a fix 10 bajtot ujrainditas nelkul. */
bool radio_sniff_receive_raw(uint8_t out[10], uint8_t * p_rssi, uint32_t timeout_us);

#endif

/* --- btlejack access-address kereses (SNIFF_AA fazis) --- */
/* A radio_set_sniff() pontos masa: beallitja a radiot egy adott (adat)csatornara
 * promiszkuusz vetelre. Utana radio_btlejack_poll()-lal kell olvasni. */
void radio_btlejack_sniff_aa(uint8_t channel);
/* Nem-blokkolo: ha van uj "talalat" (EVENTS_END), kimasol 10 nyers bajtot es az
 * RSSI-t, ujrainditja a vetelt, true-val ter vissza. Kulonben azonnal false. */
bool radio_btlejack_poll(uint8_t out[10], uint8_t * p_rssi);
