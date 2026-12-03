#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "gnss.c"
#include "HC-05_PWM.c"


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

int total_turns = 0;
float gn_lat = 0;
float gn_long = 0;
float turn_distance = 1;
int turn_direction = 0;

//Poll rfid for data, wait until start button has been pressed
while(!start_tracking()){
sleep_ms(100);
get_data();
}


  gpio_put(22, 1);
  printf("Start Travelling");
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
      printf("Turn is %f feet away", turn_distance*365228);

      //If only destination remains, vibrate both wrists until reach
      if(total_turns == 2){
        //Write distance to other wristband
        char* write = (char)turn_distance;
        write_HC_05(write);

        change_pwm(turn_distance, PWM_PIN);
      }

      //Otherwise, figure out which direction to turn and send instructions
      else{
        turn_direction = calculate_turn_direction(map[total_turns+1][0], map[total_turns+1][1], map[total_turns][0], map[total_turns][1], gn_lat, gn_long);
        
        //Right = Send signal to right band
        if(turn_direction == TURN_RIGHT){
          //Write distance to right motor
          char* write = (char)turn_distance;
          write_HC_05(write);

          //Clear left motor distance
          change_pwm(0, PWM_PIN);
        }
        //Otherwise turn is left. Ignore edge cases for now (coming straight on, needing to turn around, angle, etc.)
        else{
          //Clear right motor distance
          char* write = 0;
          write_HC_05(write);

          //Write distance to right motor
          change_pwm(turn_distance, PWM_PIN);
        }
      }
    }
  }
}
