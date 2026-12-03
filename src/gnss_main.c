#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "gnss.h"

//============================================================================
// GNSS_TEST 1 = test mode: prints wiring check, config result, fix status
// GNSS_TEST 0 = normal mode: only prints "lat,lon" lines like the route file
//============================================================================
#define GNSS_TEST 1

#if GNSS_TEST
// Step 1: print whatever the module sends for a few seconds, before any config.
// Readable "$GN..." lines = wiring and baud are fine.
// 0 bytes = check 3V3/GND and that breakout TX goes to GP25.
// Garbage = wrong baud rate.
void raw_dump(int ms) {
    uart_init(GNSS_UART, GNSS_BAUD);
    gpio_set_function(GNSS_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(GNSS_RX_PIN, GPIO_FUNC_UART);

    int count = 0;
    absolute_time_t end = make_timeout_time_ms(ms);
    while (!time_reached(end)) {
        if (uart_is_readable(GNSS_UART)) {
            putchar(uart_getc(GNSS_UART));
            count++;
        }
    }
    printf("\n%d bytes received\n", count);
}
#endif
/*
int main() {
    stdio_init_all();

    gnss_fix_t fix;
    char line[32];

#if GNSS_TEST
    sleep_ms(3000);   // time to open the serial monitor
    printf("\n--- step 1: raw output (5 s) ---\n");
    raw_dump(5000);

    printf("\n--- step 2: config ---\n");
    // ok = module ACKed every command. FAILED but step 1 worked =
    // the Pico can hear the module but not talk to it: check breakout RX -> GP24
    printf("gnss config: %s\n", init_gnss() ? "ok" : "FAILED");

    printf("\n--- step 3: positions (go outside, first fix ~30 s) ---\n");
    absolute_time_t next_status = make_timeout_time_ms(1000);
    int fixes = 0;

    for (;;) {
        if (gnss_get_fix(&fix)) {
            fixes++;
            if (fix.fix_type >= 3) {
                gnss_format(&fix, line, sizeof(line));
                printf("%s  sats=%d  speed=%.1f m/s\n",
                       line, fix.num_sats, fix.speed / 1000.0);
            }
        }
        // once a second, say what's happening even with no fix
        if (time_reached(next_status)) {
            if (fixes == 0)
                printf("no data from module\n");
            else if (fix.fix_type < 3)
                printf("no fix yet, sats=%d\n", fix.num_sats);
            fixes = 0;
            next_status = make_timeout_time_ms(1000);
        }
    }
#else
    init_gnss();
    for (;;) {
        if (!gnss_get_fix(&fix))
            continue;
        if (fix.fix_type < 3)      // only send good fixes
            continue;
        gnss_format(&fix, line, sizeof(line));
        printf("%s\n", line);
    }
#endif
}
*/