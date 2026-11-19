#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"


void i2c_start(){
    i2c_init(i2c0, 4800);
}

int setup_rfid(){
    
}
//Initialize i2c
//Set correct baudrate


//Write to rfid address
//RFID set to read mode
//RFID enable interrupts


//When interrupt occurs, read from rfid

//Clear RFID registers, allow new data file to be read


int main(){
    

    return 0;
}