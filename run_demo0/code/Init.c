/*
 * Init.c
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */
#include "Init.h"

void camera_ips_init(void){
    mt9v03x_init ();
    ips200_init(IPS200_TYPE);
    ips200_show_string(0, 0, "mt9v03x init.");
    while(1)
    {
        if(mt9v03x_init())
            ips200_show_string(0, 80, "mt9v03x reinit.");
        else
            break;
        system_delay_ms(500);                                                   // 短延时快速闪灯表示异常
    }
    ips200_show_string(0, 16, "init success.");
}

void all_pwm_init(void)
{
    pwm_init (STEER, 50, 0);
    pwm_init (PH1, 17000, 0);
    pwm_init (PH2, 17000, 0);

//    pwm_set_duty (STEER, 730);
//    pwm_set_duty (PH1, 1800);
//    pwm_set_duty (PH2, 1800);
}

void all_pit_init(void)  //中断定时器初始化
{

    pit_ms_init(CCU60_CH0, 10);//舵机
    pit_ms_init(CCU60_CH1, 20);//电机

    pit_start(CCU60_CH0);  //打开定时器
    pit_start(CCU60_CH1);  //打开定时器
}
