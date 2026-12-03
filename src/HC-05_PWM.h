#ifndef HC_05_PWM_H
#define HC_05_PWM_H

#include <stdint.h>

// HC-05 on uart0: HC-05 TXD -> GP1, HC-05 RXD -> GP0
void init_HC_05();
int  read_HC_05(char* msg,int length);   // 1 = full line came in
void write_HC_05(char* output);          // sends output + '\n'
void read_three_user(char out[4]);

void init_pwm_static(uint32_t period, uint32_t duty_cycle,int pin);
void change_pwm(int new_duty, int pin);

#endif