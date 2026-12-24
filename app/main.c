/* cgm-sniffer radio-probe: minimalis teszt, ami kiprobalja, hogy a
 * dongle (nRF52840) raadoja el tud-e kapni BLE csomagokat a cim elore
 * ismerete nelkul (ez kellene egy mar futo kapcsolat lehallgatasahoz).
 *
 * USB CDC ACM soros vonalon fogad parancsokat, 115200 8N1-kent latszik:
 *   n<csatorna>   kontroll: hivatalos cim szerinti vetel a 37/38/39
 *                 hirdetesi csatornan. Ennek sok csomagot KELL mutatnia.
 *   p<csatorna>   a gyanus trukk (BALEN=0) ugyanazon a csatornan.
 * Pelda: "n37" aztan ures sor, majd "p37".
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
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

#define READ_SIZE 1
static char            m_rx_buffer[READ_SIZE];
static char            m_line[32];
static uint8_t         m_line_len;
static bool            m_line_ready;
static volatile bool   g_tx_pending;

static void usb_write_blocking(const char * p_str)
{
    size_t len = strlen(p_str);
    while (len > 0)
    {
        size_t chunk = (len > NRF_DRV_USBD_EPSIZE) ? NRF_DRV_USBD_EPSIZE : len;
        ret_code_t ret;
        do
        {
            while (app_usbd_event_queue_process()) {}
            ret = app_usbd_cdc_acm_write(&m_app_cdc_acm, p_str, chunk);
        } while (ret != NRF_SUCCESS);

        g_tx_pending = true;
        while (g_tx_pending)
        {
            while (app_usbd_event_queue_process()) {}
        }
        p_str += chunk;
        len   -= chunk;
    }
}

static void cdc_acm_user_ev_handler(app_usbd_class_inst_t const * p_inst,
                                     app_usbd_cdc_acm_user_event_t event)
{
    switch (event)
    {
        case APP_USBD_CDC_ACM_USER_EVT_PORT_OPEN:
            UNUSED_RETURN_VALUE(app_usbd_cdc_acm_read(&m_app_cdc_acm, m_rx_buffer, READ_SIZE));
            break;
        case APP_USBD_CDC_ACM_USER_EVT_TX_DONE:
            g_tx_pending = false;
            break;
        case APP_USBD_CDC_ACM_USER_EVT_RX_DONE:
        {
            ret_code_t ret;
            do
            {
                char c = m_rx_buffer[0];
                if (c == '\r' || c == '\n')
                {
                    if (m_line_len > 0) { m_line[m_line_len] = 0; m_line_ready = true; }
                }
                else if (m_line_len < sizeof(m_line) - 1)
                {
                    m_line[m_line_len++] = c;
                }
                ret = app_usbd_cdc_acm_read(&m_app_cdc_acm, m_rx_buffer, READ_SIZE);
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
        case APP_USBD_EVT_STOPPED:
            app_usbd_disable();
            break;
        case APP_USBD_EVT_POWER_DETECTED:
            if (!nrf_drv_usbd_is_enabled()) { app_usbd_enable(); }
            break;
        case APP_USBD_EVT_POWER_REMOVED:
            app_usbd_stop();
            break;
        case APP_USBD_EVT_POWER_READY:
            app_usbd_start();
            break;
        default:
            break;
    }
}

static void hex_append(char * buf, uint8_t byte)
{
    static const char digits[] = "0123456789abcdef";
    size_t n = strlen(buf);
    buf[n]     = digits[byte >> 4];
    buf[n + 1] = digits[byte & 0xF];
    buf[n + 2] = ' ';
    buf[n + 3] = 0;
}

/* Lefuttat egy sniffelest `seconds` masodpercig a `channel` csatornan, a
 * `promiscuous` mod szerint, es minden elkapott csomagot kiir. */
static void run_sniff(uint8_t channel, bool promiscuous, uint32_t seconds)
{
    char line[220];
    uint32_t total = 0;
    uint32_t crc_ok_count = 0;

    snprintf(line, sizeof(line), "\r\n--- %s csatorna=%u, %lus ---\r\n",
             promiscuous ? "PROBA (p, BALEN=0)" : "KONTROLL (n, ismert cim)",
             channel, (unsigned long)seconds);
    usb_write_blocking(line);

    radio_sniff_configure(channel, promiscuous);

    uint32_t attempts = seconds * 50; /* kb. 20 ms / probalkozas */
    for (uint32_t i = 0; i < attempts; i++)
    {
        radio_sniff_packet_t pkt;
        if (radio_sniff_receive_one(&pkt, 20000))
        {
            total++;
            if (pkt.crc_ok) crc_ok_count++;

            if (total <= 25) /* ne arasszuk el a sort, csak az elso par */
            {
                char hex[180];
                hex[0] = 0;
                uint8_t n = pkt.data_len;
                if (n > 40) n = 40;
                for (uint8_t b = 0; b < n; b++) hex_append(hex, pkt.data[b]);
                snprintf(line, sizeof(line), "#%lu rssi=-%u crc=%u len=%u  %s\r\n",
                         (unsigned long)total, pkt.rssi, pkt.crc_ok, pkt.len, hex);
                usb_write_blocking(line);
            }
        }
    }
    radio_sniff_disable();

    snprintf(line, sizeof(line), "osszesen: %lu csomag, ebbol %lu helyes CRC-vel\r\n",
             (unsigned long)total, (unsigned long)crc_ok_count);
    usb_write_blocking(line);
}

/* A valodi btlejack-firmware-nrf52 modszere: nincs CRC, nincs hosszmezo,
 * fix 10 nyers bajt minden "talalatnal". Nem dekodol ervenyes PDU-t --
 * csak kiirja a nyers bajtokat es az RSSI-t, hogy latszodjon, van-e
 * ismetlodo minta (valodi jel) vagy csak veletlenszeru zaj. */
typedef struct { uint32_t aa; uint16_t count; uint8_t best_rssi; } aa_entry_t;
#define AA_MAX 2048
static aa_entry_t m_aa[AA_MAX];

static uint8_t swap_bits(uint8_t v)
{
    uint8_t r = 0;
    for (uint8_t i = 0; i < 8; i++) if (v & (1u << i)) r |= 0x80u >> i;
    return r;
}

static void dewhiten(uint8_t * p, uint8_t len, uint8_t channel)
{
    uint8_t lfsr = swap_bits(channel) | 2;
    while (len--)
    {
        uint8_t d = swap_bits(*p);
        for (uint8_t i = 0x80; i; i >>= 1)
        {
            if (lfsr & 0x80) { lfsr ^= 0x11; d ^= i; }
            lfsr <<= 1;
        }
        *p++ = swap_bits(d);
    }
}

/* Ures adat-PDU-t (LLID=1, hossz=0) keres a nyers bajtokban, 0-2 bit eltolassal. */
static void run_sniff_raw(uint8_t channel, uint32_t seconds, uint32_t base, uint8_t prefix, uint8_t balen)
{
    char line[120];
    uint32_t total = 0, strong = 0, candidates = 0, n_aa = 0, dropped = 0;
    uint32_t adv[5] = {0}, n_dump = 0;
    static uint8_t dump[20][11];

    snprintf(line, sizeof(line), "\r\n--- AA kereses csatorna=%u, %lus ---\r\n",
             channel, (unsigned long)seconds);
    usb_write_blocking(line);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    radio_sniff_configure_btlejack_raw(channel, base, prefix, balen);

    for (uint32_t ms = 0; ms < seconds * 1000; ms += 10)
    {
        uint32_t t0 = DWT->CYCCNT;
        while (DWT->CYCCNT - t0 < 640000u)
        {
            uint8_t raw[10], rssi;
            if (!radio_sniff_receive_raw(raw, &rssi, 1000)) continue;
            total++;
            if (rssi < 80)
            {
                strong++;
                if (n_dump < 20) { memcpy(dump[n_dump], raw, 10); dump[n_dump++][10] = rssi; }
            }
            bool found = false;
            for (uint8_t shift = 0; shift < 5; shift++)
            {
                if (shift)
                {
                    for (uint8_t i = 0; i < 9; i++) raw[i] = (raw[i] >> 1) | (raw[i + 1] << 7);
                    raw[9] >>= 1;
                }
                uint32_t aa = raw[0] | raw[1] << 8 | raw[2] << 16 | (uint32_t)raw[3] << 24;
                if (aa == 0x8E89BED6u) adv[shift]++;
                if (found) continue;
                uint8_t pdu[2] = { raw[4], raw[5] };
                dewhiten(pdu, 2, channel);
                if ((pdu[0] & 0xF3) != 1 || pdu[1] != 0) continue;
                candidates++;
                found = true;
                uint32_t k = 0;
                while (k < n_aa && m_aa[k].aa != aa) k++;
                if (k == n_aa)
                {
                    if (n_aa == AA_MAX) { dropped++; break; }
                    m_aa[n_aa++] = (aa_entry_t){ aa, 0, 255 };
                }
                m_aa[k].count++;
                if (rssi < m_aa[k].best_rssi) m_aa[k].best_rssi = rssi;
                break;
            }
        }
    }
    radio_sniff_disable();

    snprintf(line, sizeof(line), "nyers=%lu eros=%lu jelolt=%lu kulonbozo=%lu eldobott=%lu\r\n",
             (unsigned long)total, (unsigned long)strong, (unsigned long)candidates,
             (unsigned long)n_aa, (unsigned long)dropped);
    usb_write_blocking(line);
    for (uint32_t k = 0; k < n_aa; k++)
    {
        if (m_aa[k].count < 2 && m_aa[k].best_rssi >= 80) continue;
        snprintf(line, sizeof(line), "AA=%08lx db=%u rssi=-%u\r\n",
                 (unsigned long)m_aa[k].aa, m_aa[k].count, m_aa[k].best_rssi);
        usb_write_blocking(line);
    }
    snprintf(line, sizeof(line), "hirdetesi cim eltolasonkent: %lu %lu %lu %lu %lu\r\n",
             (unsigned long)adv[0], (unsigned long)adv[1], (unsigned long)adv[2],
             (unsigned long)adv[3], (unsigned long)adv[4]);
    usb_write_blocking(line);
    for (uint32_t k = 0; k < n_dump; k++)
    {
        char hex[40];
        hex[0] = 0;
        for (uint8_t b = 0; b < 10; b++) hex_append(hex, dump[k][b]);
        snprintf(line, sizeof(line), "eros -%u  %s\r\n", dump[k][10], hex);
        usb_write_blocking(line);
    }
    usb_write_blocking("KESZ\r\n");
}

static void handle_line(const char * line)
{
    if (strcmp(line, "dfu") == 0)
    {
        /* PCA10059: a P0.19 a RESET labra van kotve; labreset = DFU mod. */
        NRF_POWER->GPREGRET = 0xB1;
        NRF_P0->OUTCLR = 1u << 19;
        NRF_P0->PIN_CNF[19] = GPIO_PIN_CNF_DIR_Output;
        nrf_delay_ms(100);
        NVIC_SystemReset();
    }
    if (line[0] == 'b')
    {
        /* b<csatorna>,<mp>,<base hex>,<prefix hex>,<balen> */
        char * p;
        uint32_t channel = strtoul(line + 1, &p, 10), seconds = 20, base = 0, prefix = 0xAA, balen = 1;
        if (*p == ',') seconds = strtoul(p + 1, &p, 10);
        if (*p == ',') base = strtoul(p + 1, &p, 16);
        if (*p == ',') prefix = strtoul(p + 1, &p, 16);
        if (*p == ',') balen = strtoul(p + 1, &p, 10);
        if (channel <= 39 && balen <= 4) run_sniff_raw(channel, seconds, base, prefix, balen);
        return;
    }

    if ((line[0] != 'n' && line[0] != 'p') || line[1] == 0)
    {
        usb_write_blocking("? parancs: n<csatorna>, p<csatorna> vagy b<csatorna>, pl. n37\r\n");
        return;
    }
    bool promiscuous = (line[0] == 'p');
    int channel = atoi(line + 1);
    if (channel < 0 || channel > 39)
    {
        usb_write_blocking("? a csatorna 0 es 39 kozott legyen\r\n");
        return;
    }
    run_sniff((uint8_t)channel, promiscuous, 8);
}

int main(void)
{
    ret_code_t ret = nrf_drv_clock_init();
    APP_ERROR_CHECK(ret);
    nrf_drv_clock_lfclk_request(NULL);
    while (!nrf_drv_clock_lfclk_is_running()) {}

    /* USB-hez (es a radio BLE modjaihoz) a HFCLK kristalynak futnia kell. */
    nrf_drv_clock_hfclk_request(NULL);
    while (!nrf_drv_clock_hfclk_is_running()) {}

    app_usbd_serial_num_generate();

    static const app_usbd_config_t usbd_config = { .ev_state_proc = usbd_user_ev_handler };
    ret = app_usbd_init(&usbd_config);
    APP_ERROR_CHECK(ret);

    app_usbd_class_inst_t const * class_cdc_acm = app_usbd_cdc_acm_class_inst_get(&m_app_cdc_acm);
    ret = app_usbd_class_append(class_cdc_acm);
    APP_ERROR_CHECK(ret);

    ret = app_usbd_power_events_enable();
    APP_ERROR_CHECK(ret);

    while (true)
    {
        while (app_usbd_event_queue_process()) {}

        if (m_line_ready)
        {
            m_line_ready = false;
            handle_line(m_line);
            m_line_len = 0;
        }

        __WFE();
    }
}
