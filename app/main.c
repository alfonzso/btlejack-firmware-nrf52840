/* btlejack-compatible firmware for the nRF52840 USB dongle (Nordic SDK, USB CDC).
 *
 * Speaks the btlejack serial protocol over native USB CDC:
 *   - VERSION, RESET, SCAN_AA (1M PHY access-address recovery)
 *   - BLE 2M PHY passive recovery & real-time CSA #2 connection following
 *     (OP_DEBUG_2M, OP_RX_2M, OP_FOLLOW_2M) with hardware TIMER0/PPI timestamps,
 *     whitening, 24-bit CRC, and automatic LL_CHANNEL_MAP_IND /
 *     LL_CONNECTION_UPDATE_IND tracking.
 *
 * Protocol and 1M SNIFF_AA logic are derived from virtualabs/btlejack(-firmware-nrf52)
 * (MIT). */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "nrf.h"
#include "nrf_drv_clock.h"
#include "app_error.h"
#include "app_usbd.h"
#include "app_usbd_core.h"
#include "app_usbd_cdc_acm.h"
#include "app_usbd_serial_num.h"

#include "nrf_gpio.h"
#include "radio_sniff.h"

#define CDC_ACM_COMM_INTERFACE  0
#define CDC_ACM_COMM_EPIN       NRF_DRV_USBD_EPIN2
#define CDC_ACM_DATA_INTERFACE  1
#define CDC_ACM_DATA_EPIN       NRF_DRV_USBD_EPIN1
#define CDC_ACM_DATA_EPOUT      NRF_DRV_USBD_EPOUT1

/* --- btlejack protocol constants --- */
#define PREAMBLE          0xBC
#define F_CMD             0x01
#define F_RESP            0x02
#define F_NOTIFICATION    0x04

#define OP_VERSION        0x01
#define OP_RESET          0x02
#define OP_SCAN_AA        0x03

#define OP_FOLLOW_2M      0x09  /* follow a live BLE 2M CSA #2 connection */
#define OP_RX_2M          0x0A  /* full hardware BLE 2M RX on a single channel */
#define OP_DEBUG_2M       0x0B  /* diagnostic: BLE 2M PHY raw capture */
#define OP_DEBUG_RAW      0x0D  /* diagnostic: BLE 1M PHY raw 10-byte captures */
#define OP_DEBUG          0x0E  /* diagnostic: 1M AA recovery on advertising channels */
#define OP_STATS          0x0F  /* diagnostic: return [pktcount:u32][sent:u32][min_rssi:u8] */
#define N_ACCESS_ADDRESS  0x00
#define N_BLE_PKT         0x0A  /* [ts_us:4][counter:2][ch:1][rssi:1][hdr0:1][len:1][payload...] */
#define N_RAW             0x0D  /* notification: [channel][rssi][10 raw bytes] */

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

/* --- USB RX ring (filled from the CDC handler, drained by the main loop) --- */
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

/* --- binary, blocking USB write --- */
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

/* btlejack frame: [0xBC][op|flags<<4][len_l][len_h][data...][crc] */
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

/* --- dewhitening (exact port of helpers.cpp) --- */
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

/* --- seen_aa: candidate access-address counter (port of sequence/main.cpp) --- */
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
    /* full: drop the half that was seen least often */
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

/* --- SCAN_AA state --- */
static bool    g_scanning;
static uint8_t g_channel;
static uint32_t g_pktcount;
static bool    g_diag_adv;   /* true: advertising channels only (37/38/39) */
static bool    g_raw_dump;   /* true: stream raw captures on a fixed channel */
static uint32_t g_raw_sent;
static uint8_t g_raw_rssi_max;
static uint8_t g_raw_min_rssi;

/* --- BLE 2M full-packet RX & CSA #2 follower state --- */
static bool     g_rx2m;
static uint8_t  g_rx2m_ch;
static uint8_t  g_rx2m_flags;

static bool     g_follow;
static uint32_t g_fol_aa;
static uint32_t g_fol_crc;
static uint16_t g_fol_cid;
static uint64_t g_fol_chm;
static uint8_t  g_fol_used[37];
static uint8_t  g_fol_nused;
static uint32_t g_fol_int_us;
static uint16_t g_fol_counter;
static uint32_t g_fol_anchor_us;
static uint8_t  g_fol_flags;
static uint16_t g_fol_missed;

static bool     g_fol_has_chm;
static uint64_t g_fol_pend_chm;
static uint16_t g_fol_pend_chm_inst;

static bool     g_fol_has_upd;
static uint32_t g_fol_pend_int_us;
static uint32_t g_fol_pend_winoff_us;
static uint32_t g_fol_pend_winsize_us;
static uint16_t g_fol_pend_upd_inst;

static uint32_t g_fol_extra_win_us;

static void fol_rebuild_used(void)
{
    g_fol_nused = 0;
    for (uint8_t c = 0; c < 37; c++)
    {
        if ((g_fol_chm >> c) & 1ULL) g_fol_used[g_fol_nused++] = c;
    }
    if (g_fol_nused == 0) { g_fol_used[0] = 0; g_fol_nused = 1; }
}

static uint16_t csa2_perm(uint16_t v)
{
    uint8_t lo = swap_bits((uint8_t)(v & 0xFFu));
    uint8_t hi = swap_bits((uint8_t)((v >> 8) & 0xFFu));
    return (uint16_t)(((uint16_t)hi << 8) | lo);
}

static uint16_t csa2_mam(uint16_t a, uint16_t b)
{
    return (uint16_t)((17u * (uint32_t)a + (uint32_t)b) & 0xFFFFu);
}

static uint8_t csa2_channel(uint16_t counter)
{
    uint16_t prn_e = counter ^ g_fol_cid;
    for (int i = 0; i < 3; i++)
    {
        prn_e = csa2_perm(prn_e);
        prn_e = csa2_mam(prn_e, g_fol_cid);
    }
    prn_e ^= g_fol_cid;
    uint8_t unmapped = (uint8_t)(prn_e % 37u);
    if ((g_fol_chm >> unmapped) & 1ULL) return unmapped;
    return g_fol_used[((uint32_t)g_fol_nused * (uint32_t)prn_e) >> 16];
}

static void send_ble_pkt(uint32_t ts_us, uint16_t counter, uint8_t ch, uint8_t rssi,
                         const uint8_t * pdu, uint8_t plen)
{
    uint8_t buf[10 + 255];
    buf[0] = ts_us & 0xFF;
    buf[1] = (ts_us >> 8) & 0xFF;
    buf[2] = (ts_us >> 16) & 0xFF;
    buf[3] = (ts_us >> 24) & 0xFF;
    buf[4] = counter & 0xFF;
    buf[5] = (counter >> 8) & 0xFF;
    buf[6] = ch;
    buf[7] = rssi;
    buf[8] = pdu[0];
    buf[9] = plen;
    if (plen > 0) memcpy(&buf[10], &pdu[2], plen);
    send_packet(N_BLE_PKT, buf, (uint16_t)(10 + plen), F_NOTIFICATION);
}

static void rx2m_poll(void)
{
    uint8_t pdu[258], plen, rssi;
    uint32_t ts_us;
    bool crc_ok;
    if (!radio_ble2m_poll(pdu, &plen, &rssi, &ts_us, &crc_ok)) return;
    g_pktcount++;
    if (rssi < g_raw_min_rssi) g_raw_min_rssi = rssi;
    if (!crc_ok && !(g_rx2m_flags & 2)) return;
    if (plen == 0 && !(g_rx2m_flags & 1)) return;
    send_ble_pkt(ts_us, 0, g_rx2m_ch, rssi, pdu, plen);
    g_raw_sent++;
}

typedef struct {
    uint32_t ts_us;
    uint8_t  rssi;
    uint8_t  plen;
    uint8_t  pdu[258];
} fol_ev_pkt_t;

static fol_ev_pkt_t s_fol_q[8];

static void follow_step(void)
{
    uint32_t lead_us = 1200u + (uint32_t)(g_fol_missed < 20 ? g_fol_missed : 20) * 500u;
    uint32_t win_us  = 2500u + g_fol_extra_win_us + (uint32_t)(g_fol_missed < 20 ? g_fol_missed : 20) * 600u;

    uint32_t wake_us = g_fol_anchor_us - lead_us;
    if ((int32_t)(radio_timer_now_us() - wake_us) < 0) return;

    /* Apply any scheduled LL updates at their exact instant. */
    if (g_fol_has_chm && g_fol_counter == g_fol_pend_chm_inst)
    {
        g_fol_chm = g_fol_pend_chm;
        fol_rebuild_used();
        g_fol_has_chm = false;
    }
    if (g_fol_has_upd && g_fol_counter == g_fol_pend_upd_inst)
    {
        g_fol_int_us = g_fol_pend_int_us;
        g_fol_anchor_us += g_fol_pend_winoff_us;
        g_fol_extra_win_us = g_fol_pend_winsize_us + 2500u;
        g_fol_has_upd = false;
        /* Re-check wake time if window offset pushed anchor forward. */
        if ((int32_t)(radio_timer_now_us() - (g_fol_anchor_us - lead_us)) < 0) return;
    }

    uint8_t ch = csa2_channel(g_fol_counter);
    radio_ble2m_rx_start(ch, g_fol_aa, g_fol_crc);

    uint32_t deadline_us = g_fol_anchor_us + win_us;
    uint8_t qn = 0;
    bool got_any = false;
    uint32_t last_end_us = 0;

    for (;;)
    {
        uint8_t pdu[258], plen, rssi;
        uint32_t ts_us;
        bool crc_ok;
        if (radio_ble2m_poll(pdu, &plen, &rssi, &ts_us, &crc_ok))
        {
            g_pktcount++;
            if (crc_ok)
            {
                if (!got_any)
                {
                    got_any = true;
                    g_fol_anchor_us = ts_us;
                    g_fol_missed = 0;
                    g_fol_extra_win_us = 0;
                }
                last_end_us = radio_timer_now_us();

                /* Track LL_CHANNEL_MAP_IND (0x01) and LL_CONNECTION_UPDATE_IND (0x00). */
                if ((pdu[0] & 3u) == 3u)
                {
                    if (plen >= 8 && pdu[2] == 0x01)
                    {
                        uint64_t nm = 0;
                        for (int i = 0; i < 5; i++) nm |= ((uint64_t)pdu[3 + i]) << (8 * i);
                        g_fol_pend_chm = nm;
                        g_fol_pend_chm_inst = (uint16_t)pdu[8] | ((uint16_t)pdu[9] << 8);
                        g_fol_has_chm = true;
                    }
                    else if (plen >= 12 && pdu[2] == 0x00)
                    {
                        g_fol_pend_winsize_us = (uint32_t)pdu[3] * 1250u;
                        g_fol_pend_winoff_us  = (uint32_t)((uint16_t)pdu[4] | ((uint16_t)pdu[5] << 8)) * 1250u;
                        g_fol_pend_int_us     = (uint32_t)((uint16_t)pdu[6] | ((uint16_t)pdu[7] << 8)) * 1250u;
                        g_fol_pend_upd_inst   = (uint16_t)pdu[12] | ((uint16_t)pdu[13] << 8);
                        g_fol_has_upd = true;
                    }
                }

                if ((plen > 0 || (g_fol_flags & 1)) && qn < 8)
                {
                    s_fol_q[qn].ts_us = ts_us;
                    s_fol_q[qn].rssi  = rssi;
                    s_fol_q[qn].plen  = plen;
                    s_fol_q[qn].pdu[0] = pdu[0];
                    s_fol_q[qn].pdu[1] = plen;
                    if (plen > 0) memcpy(&s_fol_q[qn].pdu[2], &pdu[2], plen);
                    qn++;
                }
            }
        }

        uint32_t now = radio_timer_now_us();
        if (got_any)
        {
            /* T_IFS is 150 us; a max 255B 2M packet is ~1.1 ms. 1400 us quiet = event done. */
            if ((int32_t)(now - (last_end_us + 1400u)) >= 0) break;
        }
        else
        {
            if ((int32_t)(now - deadline_us) >= 0) break;
        }
    }

    radio_sniff_disable();

    uint16_t ev_counter = g_fol_counter;
    if (!got_any && g_fol_missed < 60000) g_fol_missed++;
    g_fol_counter++;
    g_fol_anchor_us += g_fol_int_us;

    /* Flush buffered packets over USB during the quiet gap before the next event. */
    for (uint8_t i = 0; i < qn; i++)
    {
        send_ble_pkt(s_fol_q[i].ts_us, ev_counter, ch, s_fol_q[i].rssi,
                     s_fol_q[i].pdu, s_fol_q[i].plen);
        g_raw_sent++;
    }
}

static void scan_start(bool diag_adv)
{
    g_rx2m = false;
    g_follow = false;
    s_n_aa = 0;
    g_diag_adv = diag_adv;
    g_raw_dump = false;
    g_raw_min_rssi = 255;
    g_channel = diag_adv ? 37 : 0;
    g_pktcount = 0;
    radio_btlejack_sniff_aa(g_channel);
    g_scanning = true;
}

static void scan_start_raw(uint8_t channel, uint32_t base0, uint8_t prefix0, uint8_t balen, uint8_t rssi_max)
{
    g_rx2m = false;
    g_follow = false;
    g_raw_dump = true;
    g_raw_sent = 0;
    g_raw_rssi_max = rssi_max;
    g_raw_min_rssi = 255;
    g_channel = channel;
    g_pktcount = 0;
    radio_btlejack_sniff_aa_cfg(g_channel, base0, prefix0, balen);
    g_scanning = true;
}

/* Exact logic of the SNIFF_AA branch of btlejack's RADIO_IRQHandler. */
static void scan_poll(void)
{
    uint8_t raw[10], rssi;
    if (!radio_btlejack_poll(raw, &rssi)) return;

    g_pktcount++;
    if (rssi < g_raw_min_rssi) g_raw_min_rssi = rssi;

    if (g_raw_dump)
    {
        if (rssi <= g_raw_rssi_max)
        {
            if (g_raw_sent < 400)
            {
                uint8_t buf[12];
                buf[0] = g_channel;
                buf[1] = rssi;
                for (int i = 0; i < 10; i++) buf[2 + i] = raw[i];
                send_packet(N_RAW, buf, 12, F_NOTIFICATION);
                g_raw_sent++;
            }
            else if (g_raw_rssi_max == 255)
            {
                g_scanning = false;
                radio_sniff_disable();
            }
        }
        return;
    }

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
            g_channel = (g_channel == 39) ? 37 : (g_channel + 1); /* 37 -> 38 -> 39 */
        else
            g_channel = (g_channel + 1) % 37;
        radio_btlejack_sniff_aa(g_channel);
        g_pktcount = 0;
    }
}

/* --- command handling --- */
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
            g_rx2m = false;
            g_follow = false;
            radio_sniff_disable();
            send_packet(OP_RESET, NULL, 0, F_RESP);
            break;
        case OP_FOLLOW_2M:
        {
            /* 23 bytes: [aa:4][crc:3][chm:5][int_us:4][counter:2][anchor_us:4][flags:1] */
            if (len == 23)
            {
                g_scanning = false;
                g_rx2m = false;
                g_fol_aa = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
                g_fol_crc = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                            ((uint32_t)data[6] << 16);
                g_fol_cid = (uint16_t)(((g_fol_aa >> 16) ^ g_fol_aa) & 0xFFFFu);
                g_fol_chm = 0;
                for (int i = 0; i < 5; i++) g_fol_chm |= ((uint64_t)data[7 + i]) << (8 * i);
                fol_rebuild_used();
                g_fol_int_us = (uint32_t)data[12] | ((uint32_t)data[13] << 8) |
                               ((uint32_t)data[14] << 16) | ((uint32_t)data[15] << 24);
                g_fol_counter = (uint16_t)data[16] | ((uint16_t)data[17] << 8);
                g_fol_anchor_us = (uint32_t)data[18] | ((uint32_t)data[19] << 8) |
                                  ((uint32_t)data[20] << 16) | ((uint32_t)data[21] << 24);
                g_fol_flags = data[22];
                g_fol_missed = 0;
                g_fol_has_chm = false;
                g_fol_has_upd = false;
                g_fol_extra_win_us = 0;
                g_pktcount = 0;
                g_raw_sent = 0;
                g_raw_min_rssi = 255;
                /* Project anchor forward into the near future if it lies in the past. */
                if (g_fol_int_us >= 7500u)
                {
                    uint32_t now = radio_timer_now_us();
                    while ((int32_t)(g_fol_anchor_us - (now + 2500u)) < 0)
                    {
                        g_fol_anchor_us += g_fol_int_us;
                        g_fol_counter++;
                    }
                }
                send_packet(OP_FOLLOW_2M, NULL, 0, F_RESP);
                g_follow = true;
            }
            break;
        }
        case OP_RX_2M:
        {
            /* 9 bytes: [ch:1][aa:4][crc:3][flags:1] */
            if (len == 9)
            {
                g_scanning = false;
                g_follow = false;
                uint8_t ch = data[0];
                uint32_t aa = (uint32_t)data[1] | ((uint32_t)data[2] << 8) |
                              ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 24);
                uint32_t crc = (uint32_t)data[5] | ((uint32_t)data[6] << 8) |
                               ((uint32_t)data[7] << 16);
                g_rx2m_ch = ch;
                g_rx2m_flags = data[8];
                g_pktcount = 0;
                g_raw_sent = 0;
                g_raw_min_rssi = 255;
                send_packet(OP_RX_2M, NULL, 0, F_RESP);
                radio_ble2m_rx_start(ch, aa, crc);
                g_rx2m = true;
            }
            break;
        }
        case OP_SCAN_AA:
            send_packet(OP_SCAN_AA, NULL, 0, F_RESP);
            scan_start(false);
            break;
        case OP_DEBUG: /* diagnostic: AA recovery on the advertising channels */
            send_packet(OP_DEBUG, NULL, 0, F_RESP);
            scan_start(true);
            break;
        case OP_DEBUG_RAW: /* diagnostic: stream raw 10-byte captures.
                            * payload[0]=channel (default 37),
                            * payload[1]=variant:
                            *   0 -> BASE0=0x00000000, PREFIX0=0xAA, BALEN=1 (btlejack stock)
                            *   1 -> BASE0=0xAA000000, PREFIX0=0xAA, BALEN=1 (long 0xAA run)
                            *   2 -> BASE0=0x55000000, PREFIX0=0x55, BALEN=1 (long 0x55 run)
                            *   3 -> BASE0=0x00000000, PREFIX0=0xAA, BALEN=0 (8-bit 0xAA)
                            *   4 -> BASE0=0x00000000, PREFIX0=0x55, BALEN=0 (8-bit 0x55)
                            *   5 -> BASE0=0x00000000, PREFIX0=0x55, BALEN=1 (0x00 + 0x55)
                            * payload[2]=rssi_max (default 255 = all; e.g. 82 = >= -82 dBm only) */
        {
            uint8_t ch  = (len >= 1) ? data[0] : 37;
            uint8_t var = (len >= 2) ? data[1] : 0;
            uint8_t rmax = (len >= 3) ? data[2] : 255;
            uint32_t b0; uint8_t pfx; uint8_t balen = 1;
            if (len == 8)
            {
                balen = data[1];
                rmax  = data[2];
                pfx   = data[3];
                b0    = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                        ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
            }
            else
            {
                switch (var)
                {
                    case 1:  b0 = 0xAA000000u; pfx = 0xAA; balen = 1; break;
                    case 2:  b0 = 0x55000000u; pfx = 0x55; balen = 1; break;
                    case 3:  b0 = 0x00000000u; pfx = 0xAA; balen = 0; break;
                    case 4:  b0 = 0x00000000u; pfx = 0x55; balen = 0; break;
                    case 5:  b0 = 0x00000000u; pfx = 0x55; balen = 1; break;
                    default: b0 = 0x00000000u; pfx = 0xAA; balen = 1; break;
                }
            }
            send_packet(OP_DEBUG_RAW, NULL, 0, F_RESP);
            scan_start_raw(ch, b0, pfx, balen, rmax);
            break;
        }
        case OP_DEBUG_2M:
        {
            /* payload (8 bytes): [ch:1][balen:1][rssi_max:1][prefix0:1][base0:4] */
            if (len == 8)
            {
                uint8_t ch    = data[0];
                uint8_t balen = data[1];
                uint8_t rmax  = data[2];
                uint8_t pfx   = data[3];
                uint32_t b0   = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                                ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
                send_packet(OP_DEBUG_2M, NULL, 0, F_RESP);
                g_rx2m = false;
                g_follow = false;
                g_raw_dump = true;
                g_raw_sent = 0;
                g_raw_rssi_max = rmax;
                g_raw_min_rssi = 255;
                g_channel = ch;
                g_pktcount = 0;
                radio_btlejack_sniff_2m(ch, balen, b0, pfx);
                g_scanning = true;
            }
            break;
        }
        case OP_STATS:
        {
            uint8_t s[9];
            s[0] = g_pktcount & 0xFF;
            s[1] = (g_pktcount >> 8) & 0xFF;
            s[2] = (g_pktcount >> 16) & 0xFF;
            s[3] = (g_pktcount >> 24) & 0xFF;
            s[4] = g_raw_sent & 0xFF;
            s[5] = (g_raw_sent >> 8) & 0xFF;
            s[6] = (g_raw_sent >> 16) & 0xFF;
            s[7] = (g_raw_sent >> 24) & 0xFF;
            s[8] = g_raw_min_rssi;
            send_packet(OP_STATS, s, 9, F_RESP);
            break;
        }
        default:
            break;
    }
}

/* --- frame assembler (link.cpp readPacket logic) --- */
static uint8_t  m_frame[5 + 272];
static uint16_t m_flen;

/* Software DFU: if the ASCII token "dfu" arrives (outside the frame format),
 * reboot into the bootloader so no physical button press is needed.
 *
 * The factory nRF52840-dongle bootloader does NOT honour the GPREGRET enter
 * method, only PINRESET and BUTTON_PIN. So we self-trigger a pin reset by
 * driving the dedicated RESET line (P0.19) low -- exactly what pressing the
 * dongle's reset button does. The bootloader then enters DFU. */
/* PCA10059 BSP_SELF_PINRESET_PIN = P0.19: the GPIO wired to the dongle's
 * RESET line. Driving it low triggers a true pin reset, which the factory
 * bootloader's PINRESET enter method turns into DFU. */
#define RESET_PIN NRF_GPIO_PIN_MAP(0, 19)
static void enter_bootloader(void)
{
    radio_sniff_disable();
    nrf_gpio_cfg_output(RESET_PIN);
    nrf_gpio_pin_clear(RESET_PIN);     /* pull RESET low -> pin reset -> DFU */
    for (;;) { __NOP(); }              /* wait for the pin reset to fire */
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
    if (m_flen == 0 && b != PREAMBLE) return; /* sync on 0xBC */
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

    radio_timer_init();

    for (;;)
    {
        while (app_usbd_event_queue_process()) {}

        uint8_t b;
        while (rx_pop(&b)) frame_feed(b);

        if (g_scanning) scan_poll();
        if (g_rx2m)     rx2m_poll();
        if (g_follow)   follow_step();
    }
}
