/*
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "gnss.h"
#include "HC-05_PWM.h"

// 1 = test mode (status prints), 0 = normal
#define GNSS_TEST 1

// check for a bluetooth message, doesn't wait
void check_bluetooth(void) {
    char word[32];
    if (read_HC_05(word, sizeof(word))) {
        printf("Recieved: %s\n", word);
    }
}

int main() {
    stdio_init_all();
    init_HC_05();

    float lat, lon;

#if GNSS_TEST
    sleep_ms(3000);   // time to open serial monitor

    printf("gnss config: %s\n", init_gnss() ? "ok" : "FAILED");
    printf("waiting for fix (go outside)\n");

    gnss_fix_t fix;
    absolute_time_t next_status = make_timeout_time_ms(1000);
    int fixes = 0;

    for (;;) {
        // gnss
        if (gnss_get_fix(&fix)) {
            fixes++;
            if (fix.fix_type >= 3) {
                lat = fix.lat / 1e7f;
                lon = fix.lon / 1e7f;
                printf("%.6f,%.6f  sats=%d\n", lat, lon, fix.num_sats);
            }
        }

        // bluetooth
        check_bluetooth();
 
        // status every second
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
        // gnss
        if (gnss_update()) {
            lat = gnss_lat();
            lon = gnss_lon();
            printf("%.6f,%.6f\n", lat, lon);
        }

        // bluetooth
        check_bluetooth();
    }
#endif
}
*/