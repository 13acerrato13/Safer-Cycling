<<<<<<< HEAD
/*
=======
>>>>>>> 66f13d0127936b9f74b3768176a526c56bc7a095
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/pwm.h"
#include "HC-05_PWM.h"

uint32_t period = 100;

void init_HC_05(){
    gpio_init(0);
    gpio_init(1);
    gpio_set_function(0, GPIO_FUNC_UART);
    gpio_set_function(1, GPIO_FUNC_UART);
    uart_init(uart0,115200);
    uart_set_fifo_enabled(uart0,1);     // keep the 32 byte FIFO on so bytes wait while the loop is busy
}

void init_pwm_static(int pin) {
    // fill in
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

// buff and temp are static so a message that comes in over
// several calls gets put back together instead of thrown away
int read_HC_05(char* msg,int length){
    static char buff[32];
    static int temp = 0;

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
            if(temp < (int)sizeof(buff) - 1){
                buff[temp++] = c;
            }else{
                temp = 0;       // too long, start over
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
        int c = getchar_timeout_us(100000);
        if(c == PICO_ERROR_TIMEOUT){    // nothing typed yet, keep waiting
            continue;
        }
        out[count] = (char)c;
        printf("%c",out[count]);
        count++;
    }
    out[3] = '\0';
    printf("\r\n");
<<<<<<< HEAD
}

*/
=======
}
>>>>>>> 66f13d0127936b9f74b3768176a526c56bc7a095
