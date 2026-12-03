/*
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include <stdio.h>
#include <math.h>
#include "gnss.h"

//============================================================================
// Receive buffer
// isr puts bytes in, main takes them out
//============================================================================
#define BUF_SIZE 1024
static volatile uint8_t  rxbuf[BUF_SIZE];
static volatile uint16_t rx_head = 0;   // isr writes here
static volatile uint16_t rx_tail = 0;   // main reads here

static void gnss_rx_isr(void) {
    while (uart_is_readable(GNSS_UART)) {
        uint8_t c = uart_getc(GNSS_UART);
        uint16_t next = (rx_head + 1) % BUF_SIZE;
        if (next != rx_tail) {          // drop byte if full
            rxbuf[rx_head] = c;
            rx_head = next;
        }
    }
}

// get one byte, false if empty
static bool rxbuf_get(uint8_t *c) {
    if (rx_tail == rx_head)
        return false;
    *c = rxbuf[rx_tail];
    rx_tail = (rx_tail + 1) % BUF_SIZE;
    return true;
}

//============================================================================
// UART setup
//============================================================================
static void init_gnss_uart(void) {
    uart_init(GNSS_UART, GNSS_BAUD);
    gpio_set_function(GNSS_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(GNSS_RX_PIN, GPIO_FUNC_UART);
    uart_set_format(GNSS_UART, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(GNSS_UART, false, false);
    uart_set_fifo_enabled(GNSS_UART, true);
}

static void init_gnss_irq(void) {
    irq_set_exclusive_handler(GNSS_IRQ, gnss_rx_isr);
    irq_set_enabled(GNSS_IRQ, true);
    uart_set_irqs_enabled(GNSS_UART, true, false);   // rx only
}

//============================================================================
// UBX send
// B5 62 | class | id | len (2 bytes) | payload | CK_A CK_B
//============================================================================
static void ubx_checksum(const uint8_t *data, int len, uint8_t *ck_a, uint8_t *ck_b) {
    uint8_t a = 0, b = 0;
    for (int i = 0; i < len; i++) {
        a = a + data[i];
        b = b + a;
    }
    *ck_a = a;
    *ck_b = b;
}

static void ubx_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
    uint8_t msg[108];
    if (len > 100) return;
    msg[0] = 0xB5;
    msg[1] = 0x62;
    msg[2] = cls;
    msg[3] = id;
    msg[4] = len & 0xFF;
    msg[5] = len >> 8;
    for (int i = 0; i < len; i++)
        msg[6 + i] = payload[i];
    // checksum skips the B5 62
    ubx_checksum(&msg[2], len + 4, &msg[6 + len], &msg[7 + len]);
    uart_write_blocking(GNSS_UART, msg, len + 8);
}

//============================================================================
// UBX parser
// one byte per call
// returns 1 = NAV-PVT, 2 = ACK, 3 = NAK, 0 = not done
//============================================================================
enum { WAIT_B5, WAIT_62, GET_CLASS, GET_ID, GET_LEN1, GET_LEN2, GET_PAYLOAD, GET_CKA, GET_CKB };

static int     state = WAIT_B5;
static uint8_t msgbuf[100];       // class, id, len, len, payload
static int     msglen;
static int     msgidx;
static uint8_t rx_cka;
static uint8_t ack_class, ack_id;

// little endian bytes -> int
static int32_t get_i32(const uint8_t *p) {
    return (int32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24));
}

static int ubx_parse(uint8_t c, gnss_fix_t *fix) {
    switch (state) {
    case WAIT_B5:
        if (c == 0xB5) state = WAIT_62;
        break;
    case WAIT_62:
        if (c == 0x62)      state = GET_CLASS;
        else if (c != 0xB5) state = WAIT_B5;
        break;
    case GET_CLASS: msgbuf[0] = c; state = GET_ID;   break;
    case GET_ID:    msgbuf[1] = c; state = GET_LEN1; break;
    case GET_LEN1:  msgbuf[2] = c; state = GET_LEN2; break;
    case GET_LEN2:
        msgbuf[3] = c;
        msglen = msgbuf[2] | (msgbuf[3] << 8);
        msgidx = 0;
        if (msglen > 96) { state = WAIT_B5; break; }   // too big
        state = (msglen == 0) ? GET_CKA : GET_PAYLOAD;
        break;
    case GET_PAYLOAD:
        msgbuf[4 + msgidx] = c;
        msgidx++;
        if (msgidx >= msglen) state = GET_CKA;
        break;
    case GET_CKA:
        rx_cka = c;
        state = GET_CKB;
        break;
    case GET_CKB: {
        state = WAIT_B5;
        uint8_t a, b;
        ubx_checksum(msgbuf, msglen + 4, &a, &b);
        if (a != rx_cka || b != c) return 0;   // bad checksum

        uint8_t cls = msgbuf[0];
        uint8_t id  = msgbuf[1];
        uint8_t *p  = &msgbuf[4];

        // NAV-PVT 01 07
        if (cls == 0x01 && id == 0x07 && msglen == 92) {
            fix->fix_type = p[20];
            fix->num_sats = p[23];
            fix->lon      = get_i32(&p[24]);
            fix->lat      = get_i32(&p[28]);
            fix->speed    = get_i32(&p[60]);
            fix->heading  = get_i32(&p[64]);
            return 1;
        }
        // ACK 05 01, NAK 05 00
        if (cls == 0x05 && msglen == 2) {
            ack_class = p[0];
            ack_id    = p[1];
            return (id == 0x01) ? 2 : 3;
        }
        break;
    }
    }
    return 0;
}

//============================================================================
// Config
// send, wait 1s for ACK, try 3 times
//============================================================================
static bool ubx_config(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
    gnss_fix_t junk;
    uint8_t c;
    for (int tries = 0; tries < 3; tries++) {
        ubx_send(cls, id, payload, len);
        absolute_time_t timeout = make_timeout_time_ms(1000);
        while (!time_reached(timeout)) {
            if (!rxbuf_get(&c)) continue;
            int r = ubx_parse(c, &junk);
            if ((r == 2 || r == 3) && ack_class == cls && ack_id == id)
                return (r == 2);
        }
    }
    return false;
}

bool init_gnss(void) {
    init_gnss_uart();
    init_gnss_irq();
    sleep_ms(1000);   // let module boot

    bool ok = true;

    // NMEA off: GGA GLL GSA GSV RMC VTG
    for (uint8_t nmea = 0; nmea <= 5; nmea++) {
        uint8_t off[3] = { 0xF0, nmea, 0 };
        ok &= ubx_config(0x06, 0x01, off, 3);
    }

    // NAV-PVT on
    uint8_t pvt_on[3] = { 0x01, 0x07, 1 };
    ok &= ubx_config(0x06, 0x01, pvt_on, 3);

    // 5Hz (200ms)
    uint8_t rate[6] = { 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00 };
    ok &= ubx_config(0x06, 0x08, rate, 6);

    return ok;
}

//============================================================================
// Get fix
// true if a new NAV-PVT came in
//============================================================================
bool gnss_get_fix(gnss_fix_t *fix) {
    uint8_t c;
    bool got_fix = false;
    while (rxbuf_get(&c)) {
        if (ubx_parse(c, fix) == 1)
            got_fix = true;
    }
    return got_fix;
}

//============================================================================
// Distance in meters
// flat earth, fine for short distances
//============================================================================
float gnss_distance(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2) {
    float dy = (lat2 - lat1) * 1e-7f * 111320.0f;
    float dx = (lon2 - lon1) * 1e-7f * 111320.0f * cosf(lat1 * 1e-7f * 3.14159265f / 180.0f);
    return sqrtf(dx * dx + dy * dy);
}

//============================================================================
// Format
// "lat,lon" with 6 decimals
//============================================================================
static int format_coord(int32_t v, char *buf, int len) {
    int32_t micro = (v >= 0) ? (v + 5) / 10 : (v - 5) / 10;   // round to 6 decimals
    const char *sign = (micro < 0) ? "-" : "";
    if (micro < 0) micro = -micro;
    return snprintf(buf, len, "%s%ld.%06ld", sign,
                    (long)(micro / 1000000), (long)(micro % 1000000));
}

void gnss_format(const gnss_fix_t *fix, char *out, int len) {
    int n = format_coord(fix->lat, out, len);
    if (n < 0 || n >= len - 1) return;
    out[n] = ',';
    format_coord(fix->lon, out + n + 1, len - n - 1);
}

//============================================================================
// Float lat/lon
// call gnss_update() every loop
//============================================================================
static float last_lat = 0;
static float last_lon = 0;

bool gnss_update(void) {
    gnss_fix_t fix;

    if (!gnss_get_fix(&fix))
        return false;
    if (fix.fix_type < 3)       // need 3D fix
        return false;

    last_lat = fix.lat / 1e7f;
    last_lon = fix.lon / 1e7f;
    return true;
}

float gnss_lat(void) { return last_lat; }
float gnss_lon(void) { return last_lon; }
*/