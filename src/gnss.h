#ifndef GNSS_H
#define GNSS_H

#include <stdint.h>
#include <stdbool.h>

// SAM-M8Q
// TX  -> GP5
// RX  -> GP4
// 3V3 -> 3V3
// GND -> GND
#define GNSS_UART     uart1
#define GNSS_IRQ      UART1_IRQ
#define GNSS_TX_PIN   4
#define GNSS_RX_PIN   5
#define GNSS_BAUD     9600

typedef struct {
    uint8_t  fix_type;   // 3 = 3D fix
    uint8_t  num_sats;
    int32_t  lat;        // deg * 1e7
    int32_t  lon;        // deg * 1e7
    int32_t  speed;      // mm/s
    int32_t  heading;    // deg * 1e5
} gnss_fix_t;

bool  init_gnss(void);
bool  gnss_get_fix(gnss_fix_t *fix);
void  gnss_format(const gnss_fix_t *fix, char *out, int len);
float gnss_distance(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2);

bool  gnss_update(void);
float gnss_lat(void);
float gnss_lon(void);

#endif