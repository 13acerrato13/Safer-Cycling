#ifndef GNSS_H
#define GNSS_H

#include <stdint.h>
#include <stdbool.h>

// SAM-M8Q breakout wiring
// TX  -> GP25 (uart1 rx)
// RX  -> GP24 (uart1 tx)
// 3V3 -> 3V3 (NOT 5V, max is 3.6V)
// GND -> GND
// uart0 (GP0/GP1) is already used by the HC-05
#define GNSS_UART     uart1
#define GNSS_IRQ      UART1_IRQ
#define GNSS_TX_PIN   4
#define GNSS_RX_PIN   5
#define GNSS_BAUD     9600   // module default is 9600 8N1

// one position reading from the module
typedef struct {
    uint8_t  fix_type;   // 0 = no fix, 2 = 2D, 3 = 3D. only trust 3
    uint8_t  num_sats;
    int32_t  lat;        // degrees * 10^7
    int32_t  lon;        // degrees * 10^7
    int32_t  speed;      // mm/s
    int32_t  heading;    // degrees * 10^5
} gnss_fix_t;

bool init_gnss(void);
bool gnss_get_fix(gnss_fix_t *fix);
void  gnss_format(const gnss_fix_t *fix, char *out, int len);
float gnss_distance(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2);

#endif
