<<<<<<< HEAD
<<<<<<< HEAD
/*
=======
>>>>>>> 66f13d0127936b9f74b3768176a526c56bc7a095
=======

>>>>>>> e55ccf879299e98b4df17525c6da0783d2fee593
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/pwm.h"
#include "HC05PWM.h"

#define RX = 5;
#define TX = 4;
#define UART_INST = UART_INSTANCE(TX);
uint32_t period = 100;


void init_HC_05(){
    gpio_init(RX);
    gpio_init(TX);
    gpio_set_function(RX, GPIO_FUNC_UART);
    gpio_set_function(TX, GPIO_FUNC_UART);
    uart_init(UART_INST,115200);
    uart_set_fifo_enabled(UART_INST,1);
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

}

void change_pwm(float distance, int pin){
    uint slice = pwm_gpio_to_slice_num(pin);
    uint channel = pwm_gpio_to_channel(pin);

    if(distance<(275*10^-6)){
        uint16_t new_duty = period(0.5 + 0.5(1 - (distance/(275*10^-6)));
        pwm_set_chan_level(slice, channel, new_duty);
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
    uart_puts(uart1,output);
    uart_putc_raw(uart1, '\n');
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
<<<<<<< HEAD
<<<<<<< HEAD
}

*/
=======
}
>>>>>>> 66f13d0127936b9f74b3768176a526c56bc7a095
=======
}

int calculate_turn_direction(float lat_map_nxt, float long_map_nxt, float lat_map, float long_map, float lat_gnss, float long_gnss){

    //first find out which direction your going into next turn
    float long_calc_nxt = long_map_nxt - long_map;
    float lat_calc_nxt = lat_map_nxt - lat_map;

    float long_calc = long_map - long_gnss;
    float lat_calc = lat_map - lat_gnss;
    
    //first if are you heading more NS or EW
    if(long_calc=>lat_calc){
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
    }else(long_calc<lat_calc){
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
>>>>>>> e55ccf879299e98b4df17525c6da0783d2fee593
