#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdlib.h>
#include <string.h>
#include "rfid.c"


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


int calculate_turn_direction(float long_map_curr, float lat_map_curr, float long_map, float lat_map, float long_gnss, float lat_gnss){
    float long_calc = long_map - long_gnss;
    
    //++
    

    //+-
    
    //-+
    
    //--

}


int main(){
    stdio_init_all();
    sleep_ms(3000);
    i2c_start();
    init_tracking_button();


      while(!start_tracking()){
        sleep_ms(100); //Poll every 100 milliseconds (change to interrupt?)
        get_data();
      }


      while(!destination_met()){

      }
      printf("Out");
      printf("%d", text_len);
      printf("\n%.*s\n", text_len, GPX);
}