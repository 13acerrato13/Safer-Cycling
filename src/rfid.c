#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdlib.h>
#include <string.h>
#include "miniz.h"


#define I2C0_SDA 16
#define I2C0_SCL 17
#define ADDR 0x53

uint8_t tag_data[4200];
unsigned long last_hash = 0;

uint8_t *GPX;
int text_len = 0;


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

    


    
/*
Header example in order 
(CC) E2 40 00 01 00 00 04 00  (TLV) 03 09  (Record header) D1 01 05 54  02 65 6E  48 69  FE


E2 40 00 01 00 00 04 00 - Capability container E2 = NFC Forum type 5 tage, 2-byte block addresses. 40 = version and access, 01 = support multiple reading blocks. 04 00 = 1024*8 bytes

Following is NDEF?

03 - TLV header (type length value), 03 means NDEF message is next -> tag_data[0]

09 - Message length, 9 bytes -> tag_data[1]

D1 - Record flag (Mesage begin, message end, chunked record, Short record, ID field present, last 3 bits Type name format)

01 - How many bytes the type field has, 01 for text (type length)

05 - Payload length (status byte + en + Hi)

54 - Payload type (T for text/ascii, U for URL, etc)

02 - Encoding (UTF - 8, UTF - 16), and Length o flanguage code (2-byte language code)

65 6E - Language code (en)

48 69 (text - "Hi")

FE - Terminator
*/