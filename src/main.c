#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>


#define I2C0_SDA 16
#define I2C0_SCL 17
#define ADDR 0x53

#define TURN_LEFT 0
#define TURN_RIGHT 1
#define TURN_BACKWARD 2
#define CONTINUE_FORWARD 3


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

int calculate_turn_direction(float lat_map_nxt, float long_map_nxt, float lat_map, float long_map, float lat_gnss, float long_gnss){
    float long_calc_nxt = long_map_nxt - long_map;
    float lat_calc_nxt = lat_map_nxt - lat_map;

    float long_calc = long_map - long_gnss;
    float lat_calc = lat_map - lat_gnss;
    

    //++
    

    //+-
    
    //-+
    
    //--

    return -1;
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


int main(){
    //float dist_to_turn = 0;
  
    stdio_init_all();
    sleep_ms(3000);
    i2c_start();
    init_tracking_button();


      while(!start_tracking()){
        sleep_ms(100); //Poll every 100 milliseconds (change to interrupt?)
        get_data();
      }
      gpio_put(22, 1);
      /*
      while(!destination_met()){
        dist_to_turn = distance_to_turn(long_map, lat_map, long_gnss, lat_gnss);
      }
        */
      printf("Out");
      printf("\n%.*s\n", text_len, GPX);


      convert_to_array(GPX);
      
      for(int i = 0; i<4; i++){
        for(int j = 0; j<2; j++){
          printf("\nMap step = %d lat/long = %d is: %f\n", i, j, map[i][j]);
        }
      }
}