/* btlejack-kompatibilis firmware nRF52840 USB dongle-ra (Nordic SDK, USB CDC).
 *
 * A btlejack soros protokollt beszeli, igy a hivatalos btlejack eszkozzel
 * hasznalhato: `btlejack -d /dev/ttyACM0 -s`. Jelenleg a VERSION, RESET es
 * SCAN_AA (access-address kereses) parancsokat valositja meg; a tovabbi
 * fazisok (CRCInit, csatornaterkep, kovetes) kovetkeznek.
 *
 * A protokoll es az algoritmus a virtualabs/btlejack(-firmware-nrf52)
 * projektekbol szarmazik (MIT). */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "nrf.h"
#include "nrf_drv_clock.h"
#include "nrf_delay.h"
#include "app_error.h"
#include "app_usbd.h"
#include "app_usbd_core.h"
#include "app_usbd_cdc_acm.h"
#include "app_usbd_serial_num.h"

#include "radio_sniff.h"

#define CDC_ACM_COMM_INTERFACE  0
#define CDC_ACM_COMM_EPIN       NRF_DRV_USBD_EPIN2
#define CDC_ACM_DATA_INTERFACE  1
#define CDC_ACM_DATA_EPIN       NRF_DRV_USBD_EPIN1
#define CDC_ACM_DATA_EPOUT      NRF_DRV_USBD_EPOUT1

/* --- btlejack protokoll konstansok --- */
#define PREAMBLE          0xBC
#define F_CMD             0x01
#define F_RESP            0x02
#define F_NOTIFICATION    0x04

#define OP_VERSION        0x01
#define OP_RESET          0x02
#define OP_SCAN_AA        0x03

#define OP_DEBUG          0x0E  /* diagnosztika: AA-kereses a hirdetesi csatornakon */
#define N_ACCESS_ADDRESS  0x00

#ifndef USBD_POWER_DETECTION
#define USBD_POWER_DETECTION true
#endif

#define FW_VERSION_MAJOR  3
#define FW_VERSION_MINOR  0

static void cdc_acm_user_ev_handler(app_usbd_class_inst_t const * p_inst,
                                     app_usbd_cdc_acm_user_event_t event);

APP_USBD_CDC_ACM_GLOBAL_DEF(m_app_cdc_acm,
                             cdc_acm_user_ev_handler,
                             CDC_ACM_COMM_INTERFACE,
                             CDC_ACM_DATA_INTERFACE,
                             CDC_ACM_COMM_EPIN,
                             CDC_ACM_DATA_EPIN,
                             CDC_ACM_DATA_EPOUT,
                             APP_USBD_CDC_COMM_PROTOCOL_AT_V250);

/* --- USB RX gyuru (a CDC handlerbol toltjuk, a fociklus uriti) --- */
#define RXRING 512
static uint8_t         m_rx_byte[1];
static volatile uint8_t g_rx[RXRING];
static volatile uint16_t g_rx_head, g_rx_tail;
static volatile bool   g_tx_pending;

static void rx_push(uint8_t b)
{
    uint16_t next = (g_rx_head + 1) % RXRING;
    if (next != g_rx_tail) { g_rx[g_rx_head] = b; g_rx_head = next; }
}
static bool rx_pop(uint8_t * b)
{
    if (g_rx_head == g_rx_tail) return false;
    *b = g_rx[g_rx_tail];
    g_rx_tail = (g_rx_tail + 1) % RXRING;
    return true;
}

/* --- binaris, blokkolo USB kuldes --- */
static void usb_write_raw(const uint8_t * p, size_t len)
{
    while (len > 0)
    {
        size_t chunk = (len > NRF_DRV_USBD_EPSIZE) ? NRF_DRV_USBD_EPSIZE : len;
        ret_code_t ret;
        do
        {
            while (app_usbd_event_queue_process()) {}
            ret = app_usbd_cdc_acm_write(&m_app_cdc_acm, p, chunk);
        } while (ret != NRF_SUCCESS);

        g_tx_pending = true;
        while (g_tx_pending) { while (app_usbd_event_queue_process()) {} }
        p += chunk;
        len -= chunk;
    }
}

/* btlejack keret: [0xBC][op|flags<<4][len_l][len_h][data...][crc] */
static void send_packet(uint8_t op, const uint8_t * data, uint16_t len, uint8_t flags)
{
    uint8_t frame[5 + 272];
    if (len > 272) len = 272;
    frame[0] = PREAMBLE;
    frame[1] = (op & 0x0F) | ((flags & 0x0F) << 4);
    frame[2] = len & 0xFF;
    frame[3] = (len >> 8) & 0xFF;
    for (uint16_t i = 0; i < len; i++) frame[4 + i] = data[i];
    uint8_t crc = 0xFF;
    for (uint16_t i = 0; i < 4 + len; i++) crc ^= frame[i];
    frame[4 + len] = crc;
    usb_write_raw(frame, 5 + len);
}

static void notify_access_address(uint32_t aa, uint8_t channel, uint8_t rssi)
{
    uint8_t buf[6];
    buf[0] = channel;
    buf[1] = rssi;
    buf[2] = aa & 0xFF;
    buf[3] = (aa >> 8) & 0xFF;
    buf[4] = (aa >> 16) & 0xFF;
    buf[5] = (aa >> 24) & 0xFF;
    send_packet(N_ACCESS_ADDRESS, buf, 6, F_NOTIFICATION);
}

/* --- dewhitening (helpers.cpp pontos masa) --- */
static uint8_t swap_bits(uint8_t b)
{
    uint8_t o = 0;
    for (int i = 0; i < 8; i++) { o <<= 1; o |= (b & (1 << i)) ? 1 : 0; }
    return o;
}
static void dewhiten(uint8_t * data, int len, int channel)
{
    uint8_t lfsr = swap_bits((uint8_t)channel) | 2;
    for (int i = 0; i < len; i++)
    {
        uint8_t c = swap_bits(data[i]);
        for (int j = 7; j >= 0; j--)
        {
            if (lfsr & 0x80) { lfsr ^= 0x11; c ^= (1 << j); }
            lfsr <<= 1;
        }
        data[i] = swap_bits(c);
    }
}

/* --- seen_aa: jelolt hozzaferesi cimek szamlaloja (sequence/main.cpp masa) --- */
#define MAX_QUEUE_LEN 1024
static uint32_t s_cand_aa[MAX_QUEUE_LEN];
static uint8_t  s_count_aa[MAX_QUEUE_LEN];
static int      s_n_aa;

static int seen_aa(uint32_t aa)
{
    for (int i = 0; i < s_n_aa; i++)
    {
        if (s_cand_aa[i] == aa)
        {
            if (s_count_aa[i] < 5) s_count_aa[i]++;
            return s_count_aa[i];
        }
    }
    if (s_n_aa < MAX_QUEUE_LEN)
    {
        s_cand_aa[s_n_aa] = aa;
        s_count_aa[s_n_aa] = 1;
        s_n_aa++;
        return 1;
    }
    /* tele: feldobjuk a feleet (a legkevesbe latottakat dobjuk) */
    for (int i = 0; i < s_n_aa - 1; i++)
        for (int j = i + 1; j < s_n_aa; j++)
            if (s_count_aa[i] < s_count_aa[j])
            {
                uint8_t x = s_count_aa[i]; s_count_aa[i] = s_count_aa[j]; s_count_aa[j] = x;
                uint32_t z = s_cand_aa[i]; s_cand_aa[i] = s_cand_aa[j]; s_cand_aa[j] = z;
            }
    s_n_aa = MAX_QUEUE_LEN / 2;
    s_cand_aa[s_n_aa] = aa;
    s_count_aa[s_n_aa] = 1;
    s_n_aa++;
    return 1;
}

/* --- SCAN_AA allapot --- */
static bool    g_scanning;
static uint8_t g_channel;
static uint32_t g_pktcount;
static bool    g_diag_adv;   /* true: csak a hirdetesi csatornak (37/38/39) */

static void scan_start(bool diag_adv)
{
    s_n_aa = 0;
    g_diag_adv = diag_adv;
    g_channel = diag_adv ? 37 : 0;
    g_pktcount = 0;
    radio_btlejack_sniff_aa(g_channel);
    g_scanning = true;
}

/* A btlejack RADIO_IRQHandler SNIFF_AA aganak pontos logikaja. */
static void scan_poll(void)
{
    uint8_t raw[10], rssi;
    if (!radio_btlejack_poll(raw, &rssi)) return;

    g_pktcount++;

    uint8_t pdu[2] = { raw[4], raw[5] };
    dewhiten(pdu, 2, g_channel);
    if (((pdu[0] & 0xF3) == 1) && (pdu[1] == 0))
    {
        uint32_t aa = raw[0] | (raw[1] << 8) | (raw[2] << 16) | ((uint32_t)raw[3] << 24);
        if (seen_aa(aa) > 1) notify_access_address(aa, g_channel, rssi);
    }
    else
    {
        for (int k = 0; k < 2; k++)
        {
            for (int i = 0; i < 9; i++) raw[i] = (raw[i] >> 1) | ((raw[i + 1] & 0x01) << 7);
            uint8_t p2[2] = { raw[4], raw[5] };
            dewhiten(p2, 2, g_channel);
            if (((p2[0] & 0xF3) == 1) && (p2[1] == 0))
            {
                uint32_t aa = raw[0] | (raw[1] << 8) | (raw[2] << 16) | ((uint32_t)raw[3] << 24);
                if (seen_aa(aa) > 1) notify_access_address(aa, g_channel, rssi);
            }
        }
    }

    if (g_pktcount > 100)
    {
        if (g_diag_adv)
            g_channel = (g_channel == 39) ? 37 : (g_channel + 1); /* 37->38->39 */
        else
            g_channel = (g_channel + 1) % 37;
        radio_btlejack_sniff_aa(g_channel);
        g_pktcount = 0;
    }
}

/* --- parancskezeles --- */
static void handle_command(uint8_t op, const uint8_t * data, uint16_t len, uint8_t flags)
{
    (void)data; (void)len;
    if (!(flags & F_CMD)) return;

    switch (op)
    {
        case OP_VERSION:
        {
            uint8_t v[2] = { FW_VERSION_MAJOR, FW_VERSION_MINOR };
            send_packet(OP_VERSION, v, 2, F_RESP);
            break;
        }
        case OP_RESET:
            g_scanning = false;
            radio_sniff_disable();
            send_packet(OP_RESET, NULL, 0, F_RESP);
            break;
        case OP_SCAN_AA:
            send_packet(OP_SCAN_AA, NULL, 0, F_RESP);
            scan_start(false);
            break;
        case OP_DEBUG: /* diagnosztika: AA-kereses a hirdetesi csatornakon */
            send_packet(OP_DEBUG, NULL, 0, F_RESP);
            scan_start(true);
            break;
        default:
            break;
    }
}

/* --- keret-osszerako (link.cpp readPacket logikaja) --- */
static uint8_t  m_frame[5 + 272];
static uint16_t m_flen;

/* Szoftveres DFU: ha a "dfu" ASCII token erkezik (keretformatumon kivul),
 * ujrainditunk a bootloaderbe, igy nem kell a fizikai gombot nyomni. */
static void enter_bootloader(void)
{
    radio_sniff_disable();
    NRF_POWER->GPREGRET = 0xB1; /* Nordic bootloader: DFU keres */
    NVIC_SystemReset();
}
static void check_dfu_token(uint8_t b)
{
    static const char tok[] = "dfu";
    static uint8_t pos;
    if (b == (uint8_t)tok[pos]) { pos++; if (tok[pos] == 0) enter_bootloader(); }
    else pos = (b == (uint8_t)tok[0]) ? 1 : 0;
}

static void frame_feed(uint8_t b)
{
    check_dfu_token(b);
    if (m_flen == 0 && b != PREAMBLE) return; /* szinkronizalas a 0xBC-re */
    if (m_flen < sizeof(m_frame)) m_frame[m_flen++] = b;

    if (m_flen >= 5)
    {
        uint16_t pkt = m_frame[2] | (m_frame[3] << 8);
        if (pkt > 272) { m_flen = 0; return; }
        if (m_flen >= pkt + 5)
        {
            uint8_t crc = 0xFF;
            for (int i = 0; i < pkt + 4; i++) crc ^= m_frame[i];
            if (crc == m_frame[pkt + 4])
            {
                uint8_t op = m_frame[1] & 0x0F;
                uint8_t fl = (m_frame[1] >> 4) & 0x0F;
                handle_command(op, &m_frame[4], pkt, fl);
            }
            m_flen = 0;
        }
    }
}

static void cdc_acm_user_ev_handler(app_usbd_class_inst_t const * p_inst,
                                     app_usbd_cdc_acm_user_event_t event)
{
    (void)p_inst;
    switch (event)
    {
        case APP_USBD_CDC_ACM_USER_EVT_PORT_OPEN:
            UNUSED_RETURN_VALUE(app_usbd_cdc_acm_read(&m_app_cdc_acm, m_rx_byte, 1));
            break;
        case APP_USBD_CDC_ACM_USER_EVT_TX_DONE:
            g_tx_pending = false;
            break;
        case APP_USBD_CDC_ACM_USER_EVT_RX_DONE:
        {
            ret_code_t ret;
            do
            {
                rx_push(m_rx_byte[0]);
                ret = app_usbd_cdc_acm_read(&m_app_cdc_acm, m_rx_byte, 1);
            } while (ret == NRF_SUCCESS);
            break;
        }
        default:
            break;
    }
}

static void usbd_user_ev_handler(app_usbd_event_type_t event)
{
    switch (event)
    {
        case APP_USBD_EVT_STOPPED:        app_usbd_disable(); break;
        case APP_USBD_EVT_POWER_DETECTED: if (!nrf_drv_usbd_is_enabled()) app_usbd_enable(); break;
        case APP_USBD_EVT_POWER_REMOVED:  app_usbd_stop(); break;
        case APP_USBD_EVT_POWER_READY:    app_usbd_start(); break;
        default: break;
    }
}

int main(void)
{
    ret_code_t ret = nrf_drv_clock_init();
    APP_ERROR_CHECK(ret);
    nrf_drv_clock_lfclk_request(NULL);

    static const app_usbd_config_t usbd_config = {
        .ev_state_proc = usbd_user_ev_handler
    };
    app_usbd_serial_num_generate();
    ret = app_usbd_init(&usbd_config);
    APP_ERROR_CHECK(ret);

    app_usbd_class_inst_t const * class_cdc_acm = app_usbd_cdc_acm_class_inst_get(&m_app_cdc_acm);
    ret = app_usbd_class_append(class_cdc_acm);
    APP_ERROR_CHECK(ret);

    if (USBD_POWER_DETECTION)
    {
        ret = app_usbd_power_events_enable();
        APP_ERROR_CHECK(ret);
    }
    else
    {
        app_usbd_enable();
        app_usbd_start();
    }

    for (;;)
    {
        while (app_usbd_event_queue_process()) {}

        uint8_t b;
        while (rx_pop(&b)) frame_feed(b);

        if (g_scanning) scan_poll();
    }
}
