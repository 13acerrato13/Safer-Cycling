#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "gnss.c"
#include "HC-05_PWM.c"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include <math.h>
#include "gnss.h"
#include "hardware/pwm.h"
#include "HC05PWM.h"


#define I2C0_SDA 16
#define I2C0_SCL 17
#define ADDR 0x53

#define TURN_LEFT 0
#define TURN_RIGHT 1
#define TURN_BACKWARD 2
#define CONTINUE_FORWARD 3

#define TURN_ERROR_MARGIN 0.00002 //A little more than 7 feet

#define PWM_PIN 47


uint8_t tag_data[4200];
unsigned long last_hash = 0;

uint8_t *GPX;
int text_len = 0;

float map[4][2];

/*
i2c_start initializes i2c on Microcontroller
*/
void i2c_start(){
//Initialize i2c, initialize pins, enable pull up
i2c_init(i2c0, 400000);
gpio_set_function(I2C0_SDA, GPIO_FUNC_I2C);
gpio_set_function(I2C0_SCL, GPIO_FUNC_I2C);
gpio_pull_up(I2C0_SDA);
gpio_pull_up(I2C0_SCL);
}

/*
read_tag takes address to read, length of data to be read as inputs and returns 1 or -1 if read works

Purpose of this funciton is to first write to address that we want to read from, then read from that same address.
This gives us raw data from the NFC
*/
int read_tag(int address, int length){
//Write to addr to make sure not busy/decide where to get data from, then read
uint8_t addr_bytes[2] = {address >> 8, address & 255}; //Address lsb
if(!i2c_write_timeout_us(i2c0, ADDR, addr_bytes, 2, true, 20000)){
return -1;
}
return i2c_read_timeout_us(i2c0, ADDR, tag_data, length, false, 20000+length*200) >= 0;
}

/*
Get data utilizes read_tag to get header data and payload data from the nfc. It then parses the data
and changes the global variable GPX to the actual data we want from the NFC, alongside text_len to the
length of the gpx file in bytes.
*/
void get_data(){
if(!read_tag(8, 16)) return; //read_tag(8,16) reads 16 bytes from header skipping first 8 bytes
int header_len = 2; //default header length
int msg_len = tag_data[1]; //tag_data[1] holds message length
if(msg_len == 255){ //if tag_data[1] = 0xFF, length will be in next two bytes
msg_len = (tag_data[2] << 8) | tag_data[3];
header_len = 4;
}

if(!read_tag(8, header_len + msg_len)) return; //skip CC, read header+message (header + NDEF + payload)


//add up all tag values and if the same as last time don't need to print/save
//save space instead of storing extra copy of prev_tag_data
unsigned long hash = 0;
for(int i = 0; i < header_len + msg_len; i++) hash += tag_data[i];
if(hash == last_hash) return;
last_hash = hash;


uint8_t *record = tag_data + header_len; //skip header
int short_record = record[0] & 0x10; //Short record is 1 if payload is 255 bytes or less
int type_len = record[1]; //Length of 'payload type' in bytes
int payload_len;
uint8_t *payload;

//payload length is going to be one or 4 bytes
if(short_record){
payload_len = record[2];
payload = record + 3 + type_len;
} else {
payload_len = (record[2] << 24) | (record[3] << 16) | (record[4] << 8) | record[5];
payload = record + 6 + type_len;
}

//skip status byte and a language code
int text_offset = 3;

text_len = payload_len - text_offset;
printf("\n%.*s\n", text_len, (char *)payload + text_offset);

GPX = payload+text_offset;
}

/*
   Init button 26 for gpio input
   */
void init_tracking_button(){
gpio_init(26);
gpio_set_dir(26, false);
gpio_init(22);
gpio_set_dir(22, true);
}
/*
   Checks gpio 26 state
   */
int start_tracking(){
return gpio_get(26);
}

float distance_to_turn(float lat_map, float long_map, float lat_gnss, float long_gnss){
float long_diff = long_map - long_gnss;
float lat_diff = lat_map - lat_gnss;
float long_squared = pow((double)long_diff, 2);
float lat_squared = pow((double)lat_diff, 2);

float dist = sqrt((long_squared+lat_squared));

return dist;
}


void convert_to_array(uint8_t* gps_file){
  int curr_count = 0;
  int lat_or_long = 0;
  int step = 0;
  char* endptr;
  while(step<4){
  map[step][lat_or_long] = strtof(gps_file+curr_count, &endptr);

  while((char)(gps_file[curr_count]) != ','){
    curr_count++;
  }
  curr_count+=2;
  if(lat_or_long == 1){
    lat_or_long = 0;
    step++;
  } else {
    lat_or_long=1;
  }
  }

}


uint32_t period = 100;

void check_bluetooth(void) {
    char word[32];
    if (read_HC_05(word, sizeof(word))) {
        printf("Recieved: %s\n", word);
    }
}

void init_HC_05(){
    gpio_init(0);
    gpio_init(1);
    gpio_set_function(1, GPIO_FUNC_UART);
    gpio_set_function(0, GPIO_FUNC_UART);
    uart_init(uart0,115200);
    uart_set_fifo_enabled(uart0,1);
}

void init_pwm_static(int pin) {
    // fill in
    gpio_set_dir(pin, GPIO_OUT);
    gpio_set_function(pin, GPIO_FUNC_PWM);

    uint slice = pwm_gpio_to_slice_num(pin);
    uint channel = pwm_gpio_to_channel(pin);

    pwm_set_clkdiv(slice,150);
    pwm_set_wrap(slice, period - 1);
    pwm_set_enabled(slice, true);
    pwm_set_chan_level(slice, channel, (period/2));

}

void change_pwm(float distance, int pin){
    uint slice = pwm_gpio_to_slice_num(pin);
    uint channel = pwm_gpio_to_channel(pin);
  /*
    if(distance<(275*10^-6)){
        uint16_t new_duty = period*(0.5 + 0.5*(1 - (distance/(275*10^-6))));
        pwm_set_chan_level(slice, channel, new_duty);
    }
  */
  uint wrap = 100000*distance;
  pwm_set_wrap(slice, wrap-1);
  if(distance != 0){
  pwm_set_chan_level(slice, channel, wrap/2);
  } else {
    pwm_set_chan_level(slice, channel, wrap/2);
  }

}

int read_HC_05(char* msg,int length){
    char buff[length];
    int temp = 0;

    while(uart_is_readable(uart0)){
        char c = uart_getc(uart0);

        if(c == '\n'){
            buff[temp] = '\0';
            strncpy(msg,buff,length-1);
            msg[length - 1] = '\0';
            temp = 0;
            return 1;
        }
        if(c != '\r'){
            if(temp<length-1){
                buff[temp++] = c;
            }else{
                temp = 0;
                return 0;
            }
        }
    }
    return 0;
}

void write_HC_05(char* output){
    if(output == NULL){
        return;
    }
    uart_puts(uart0,output);
    uart_putc_raw(uart0, '\n');
}

void read_three_user(char out[4]){
    int count = 0;
    while (count<3){
        int c = getchar();
        if((c!='\r')&&(c!='\n')){
            out[count] = (char) c;
            putchar(c);
            count++;
        }
    }
    out[3] = '\0';
    printf("\r\n");

}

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

int calculate_turn_direction(float lat_map_nxt, float long_map_nxt, float lat_map, float long_map, float lat_gnss, float long_gnss){

    //first find out which direction your going into next turn
    float long_calc_nxt = long_map_nxt - long_map;
    float lat_calc_nxt = lat_map_nxt - lat_map;

    float long_calc = long_map - long_gnss;
    float lat_calc = lat_map - lat_gnss;
    
    //first if are you heading more NS or EW
    if(long_calc>=lat_calc){
        //more EW
        if(long_calc>0){
            //most east
            if(lat_calc_nxt>0){
                //north is left
                return 0;
            }else{
                //south is right
                return 1;
            }
        }else{
            //most west
            if(lat_calc_nxt>0){
                //north is right
                return 1;
            }else{
                //south is left
                return 0;
            }
        }
    }else{
        //more NS
        if(lat_calc>0){
            //more north
            if(long_calc_nxt>0){
                //east is right
                return 1;
            }else{
                //west is left
                return 0;
            }
        }else{
            //more south
            if(long_calc_nxt>0){
                //east is left
                return 0;
            }else{
                //west is right
                return 1;
            }
        }
    }
    

    return -1;
}


int main(){

/*
**************************************************
THE BOARD WITH THE GNSS AND RFID IS THE LEFT WRIST
**************************************************
*/

//float dist_to_turn = 0;

stdio_init_all();
sleep_ms(3000);
i2c_start();
init_tracking_button();
init_gnss();
init_HC_05();
init_pwm_static(PWM_PIN);
sleep_ms(2000);

int total_turns = 0;
float gn_lat = 0;
float gn_long = 0;
float turn_distance = 1;
int turn_direction = 0;

//Poll rfid for data, wait until start button has been pressed
while(!start_tracking()){
sleep_ms(100);
get_data();


char test[4] = "Test";

write_HC_05(test);

}


  gpio_put(22, 1);
  printf("Start Travelling\n");
  convert_to_array(GPX);
    
  /*
  While 4 turns have not been made
  */
  while(total_turns < 4){

    //Get GPS data
    if (gnss_update()) {
            gn_lat = gnss_lat();
            gn_long = gnss_lon();
            //printf("%.6f,%.6f\n", gn_lat, gn_long);
    }

    //Find distance to next turn
    turn_distance = distance_to_turn(map[total_turns][0], map[total_turns][1], gn_lat, gn_long);

    //Check if we are close enough to turn to move to next
    if(turn_distance < TURN_ERROR_MARGIN){
      printf("Turn!");
      total_turns++;
    }

    //If we aren't, continue sending data to other wristband
    else{
      sleep_ms(100);
      printf("Turn is %f feet away\n", turn_distance*365228); 
      
      //If only destination remains, vibrate both wrists until reach
      if(total_turns == 2){
        //Write distance to other wristband
        char write = (char)turn_distance;
        write_HC_05(write);

        change_pwm(turn_distance, PWM_PIN);
      }

      //Otherwise, figure out which direction to turn and send instructions
      else{
        turn_direction = calculate_turn_direction(map[total_turns+1][0], map[total_turns+1][1], map[total_turns][0], map[total_turns][1], gn_lat, gn_long);
        //Right = Send signal to right band
        if(turn_direction == TURN_RIGHT){
          printf("\nTurn right\n");
          //Write distance to right motor
          char write = (char)turn_distance;
          write_HC_05(write);

          //Clear left motor distance
          change_pwm(0, PWM_PIN);
        }
        //Otherwise turn is left. Ignore edge cases for now (coming straight on, needing to turn around, angle, etc.)
        else{
          //Clear right motor distance
          printf("\nTurn left\n");
          char write = '0';
          write_HC_05(write);

          //Write distance to right motor
          change_pwm(0.9, PWM_PIN);
        }
      }
    }
  }
}
