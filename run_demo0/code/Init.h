/*
 * Init.h
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */

#ifndef CODE_INIT_H_
#define CODE_INIT_H_
#include "zf_common_headfile.h"

#define IPS200_TYPE     (IPS200_TYPE_PARALLEL8)                                       // 双排排针 并口两寸屏 这里宏定义填写 IPS200_TYPE_PARALLEL8
#define STEER        (ATOM0_CH5_P21_7)
#define PH1          (ATOM0_CH0_P21_2)
#define PH2          (ATOM0_CH2_P21_4)


void camera_ips_init(void);
void all_pwm_init(void);
void all_pit_init(void);


#endif /* CODE_INIT_H_ */
