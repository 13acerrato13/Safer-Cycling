
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"

#define location_length

void init_HC_05(){
    gpio_init(0);
    gpio_init(1);
    gpio_set_function(0, GPIO_FUNC_UART);
    gpio_set_function(1, GPIO_FUNC_UART);
    uart_init(uart0,115200);
    uart_set_format(uart0,8,1,false);
    uart_set_fifo_enabled(uart0,1);
    printf("Uart for HC-05 Started");
}

void init_pwm_static(uint32_t period, uint32_t duty_cycle,int pin) {
    // fill in
    gpio_set_dir(pin, GPIO_OUT);
    gpio_set_function(pin, GPIO_FUNC_PWM);

    uint slice = pwm_gpio_to_slice_num(pin);
    uint channel = pwm_gpio_to_channel(pin);

    pwm_set_clkdiv(slice,150);
    pwm_set_wrap(slice, period - 1);
    pwm_set_chan_level(slice, channel, duty_cycle);
    pwm_set_enabled(slice, true);

}

void change_pwm(int current_loc, int next_loc, int pin){
    uint slice = pwm_gpio_to_slice_num(pin);
    uint channel = pwm_gpio_to_channel(pin);
    int period = 100;

    int new_duty = ((period * (1- abs((current_loc - next_loc)/next_loc))));
    pwm_set_chan_level(slice, channel, new_duty);

}

int read_HC_05(char* msg,int length){
    char buff[length];
    int temp;

    while(uart_is_readable(uart0)){
        char c = uart_getc(uart0);

        if(c == '/n'){
            strncpy(msg,buff,length-1);
            return 0;
        }
        if(temp<length-1){
            buff[temp] = c;
            temp++;
        }else{
            return 1;
        }
    }
    return 1;
}

void write_HC_05(char* duty){
    uart_puts(uart0,duty);
    uart_putc_raw(uart0, '\n');
}

int recieve_main(){
    init_HC_05();

    char* location;
    int length;

    for(;;){
        if(read_HC_05(&location,length)){
            printf("Got: %s\n",location);
        }
        sleep_ms(1);
    }
}

int sender_main(){
    init_HC_05();

    char* msg;
    for(;;){
        write_HC_05(msg);
        printf("Sent: %s\n",msg);
        sleep_ms(1);
    }
}