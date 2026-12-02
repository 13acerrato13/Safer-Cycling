#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include <stdio.h>
#include <math.h>
#include "gnss.h"

//============================================================================
// Receive buffer
//
// At 9600 baud we get ~960 bytes/sec from the module. The uart hardware FIFO
// is only 32 bytes, so if main is busy for a bit we'd lose data. The rx
// interrupt copies each byte into this circular buffer instead, and main
// reads from it whenever it gets around to it.
//
// head = where the ISR writes next, tail = where main reads next.
// head == tail means the buffer is empty.
//============================================================================
#define BUF_SIZE 1024
volatile uint8_t  rxbuf[BUF_SIZE];
volatile uint16_t rx_head = 0;
volatile uint16_t rx_tail = 0;

void gnss_rx_isr(void) {
    // keep reading until the fifo is empty, more than one byte can be
    // waiting by the time we get here
    while (uart_is_readable(GNSS_UART)) {
        uint8_t c = uart_getc(GNSS_UART);
        uint16_t next = (rx_head + 1) % BUF_SIZE;
        // if the buffer is full just drop the byte
        if (next != rx_tail) {
            rxbuf[rx_head] = c;
            rx_head = next;
        }
    }
}

// pull one byte out of the buffer, returns false if nothing is there
bool rxbuf_get(uint8_t *c) {
    if (rx_tail == rx_head)
        return false;
    *c = rxbuf[rx_tail];
    rx_tail = (rx_tail + 1) % BUF_SIZE;
    return true;
}

//============================================================================
// UART setup
//============================================================================
void init_gnss_uart(void) {
    uart_init(GNSS_UART, GNSS_BAUD);
    gpio_set_function(GNSS_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(GNSS_RX_PIN, GPIO_FUNC_UART);
    uart_set_format(GNSS_UART, 8, 1, UART_PARITY_NONE);   // 8N1
    uart_set_hw_flow(GNSS_UART, false, false);            // no CTS/RTS on this module
    uart_set_fifo_enabled(GNSS_UART, true);
}

void init_gnss_irq(void) {
    irq_set_exclusive_handler(GNSS_IRQ, gnss_rx_isr);
    irq_set_enabled(GNSS_IRQ, true);
    // rx interrupt on, tx interrupt off (we send with blocking writes)
    uart_set_irqs_enabled(GNSS_UART, true, false);
}

//============================================================================
// UBX messages
//
// The module talks NMEA (text) by default, but we switch it to UBX (binary)
// because it's easier to parse and one message (NAV-PVT) has everything.
//
// Every UBX message looks like:
//   B5 62 | class | id | length (2 bytes, little endian) | payload | CK_A CK_B
//
// The checksum is run over class, id, length and payload (not the B5 62).
//============================================================================
void ubx_checksum(const uint8_t *data, int len, uint8_t *ck_a, uint8_t *ck_b) {
    uint8_t a = 0, b = 0;
    for (int i = 0; i < len; i++) {
        a = a + data[i];
        b = b + a;
    }
    *ck_a = a;
    *ck_b = b;
}

void ubx_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
    uint8_t msg[108];   // big enough for any message we parse (92 + 8)
    if (len > 100) return;
    msg[0] = 0xB5;
    msg[1] = 0x62;
    msg[2] = cls;
    msg[3] = id;
    msg[4] = len & 0xFF;
    msg[5] = len >> 8;
    for (int i = 0; i < len; i++)
        msg[6 + i] = payload[i];
    ubx_checksum(&msg[2], len + 4, &msg[6 + len], &msg[7 + len]);
    uart_write_blocking(GNSS_UART, msg, len + 8);
}

//============================================================================
// UBX parser
//
// Bytes come in one at a time so this is a state machine. Each call moves
// one step through the message. Anything that isn't UBX (like leftover NMEA
// text before we turn it off) just gets skipped because it never matches B5 62.
//
// Returns:
//   1 = got a NAV-PVT (position) message
//   2 = got an ACK      3 = got a NAK
//   0 = nothing finished yet
//============================================================================
enum { WAIT_B5, WAIT_62, GET_CLASS, GET_ID, GET_LEN1, GET_LEN2, GET_PAYLOAD, GET_CKA, GET_CKB };

int     state = WAIT_B5;
uint8_t msgbuf[100];       // class, id, len, len, then payload. NAV-PVT payload is 92
int     msglen;
int     msgidx;
uint8_t rx_cka;
uint8_t ack_class, ack_id; // which message an ACK/NAK was for

// payload is little endian, so build the int from the bytes
int32_t get_i32(const uint8_t *p) {
    return (int32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24));
}

int ubx_parse(uint8_t c, gnss_fix_t *fix) {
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
        // too long for our buffer, not a message we care about
        if (msglen > 96) { state = WAIT_B5; break; }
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
        // make sure the message wasn't corrupted
        uint8_t a, b;
        ubx_checksum(msgbuf, msglen + 4, &a, &b);
        if (a != rx_cka || b != c) return 0;

        uint8_t cls = msgbuf[0];
        uint8_t id  = msgbuf[1];
        uint8_t *p  = &msgbuf[4];

        // NAV-PVT (class 01 id 07). offsets are from the u-blox M8 protocol spec
        if (cls == 0x01 && id == 0x07 && msglen == 92) {
            fix->fix_type = p[20];
            fix->num_sats = p[23];
            fix->lon      = get_i32(&p[24]);
            fix->lat      = get_i32(&p[28]);
            fix->speed    = get_i32(&p[60]);
            fix->heading  = get_i32(&p[64]);
            return 1;
        }
        // ACK (05 01) or NAK (05 00). payload is the class/id being answered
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
//
// Send a config message, then watch the incoming bytes for up to 1 second
// for the module to ACK it. Try 3 times before giving up.
//============================================================================
bool ubx_config(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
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
    sleep_ms(1000);   // give the module time to boot

    bool ok = true;

    // CFG-MSG (06 01): turn off the default NMEA sentences
    // F0 xx is the NMEA message, last byte is the rate (0 = off)
    // 00 GGA, 01 GLL, 02 GSA, 03 GSV, 04 RMC, 05 VTG
    for (uint8_t nmea = 0; nmea <= 5; nmea++) {
        uint8_t off[3] = { 0xF0, nmea, 0 };
        ok &= ubx_config(0x06, 0x01, off, 3);
    }

    // CFG-MSG: turn on NAV-PVT (01 07), send it every fix
    uint8_t pvt_on[3] = { 0x01, 0x07, 1 };
    ok &= ubx_config(0x06, 0x01, pvt_on, 3);

    // CFG-RATE (06 08): 200ms between fixes = 5Hz (default is 1Hz)
    // 0x00C8 = 200ms, nav rate 1, time ref 1 (GPS time)
    uint8_t rate[6] = { 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00 };
    ok &= ubx_config(0x06, 0x08, rate, 6);

    // these settings are lost when power is off, so this runs every boot
    return ok;
}

//============================================================================
// Call this from the main loop. Goes through whatever the ISR has buffered
// and returns true if a new position came in.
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
// Distance in meters between two points (lat/lon in degrees * 10^7).
// 1 degree of latitude is ~111320 m. Longitude lines get closer together
// away from the equator so that part gets scaled by cos(latitude).
// Treats the ground as flat, which is fine for distances on a bike ride.
//============================================================================
float gnss_distance(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2) {
    float dy = (lat2 - lat1) * 1e-7f * 111320.0f;
    float dx = (lon2 - lon1) * 1e-7f * 111320.0f * cosf(lat1 * 1e-7f * 3.14159265f / 180.0f);
    return sqrtf(dx * dx + dy * dy);
}

//============================================================================
// Turn a fix into text in the same format as the route file:
//   40.458439,-86.939562
//
// lat/lon are stored as degrees * 10^7. Round to 6 decimals (degrees * 10^6)
// then print the whole part and the decimal part as two integers. Doing it
// with integers avoids float rounding (a float only has ~7 digits).
//============================================================================
// write one coordinate (degrees * 10^7) into buf as "-86.939562"
int format_coord(int32_t v, char *buf, int len) {
    // round to the nearest 10^-6 degree
    int32_t micro = (v >= 0) ? (v + 5) / 10 : (v - 5) / 10;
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
