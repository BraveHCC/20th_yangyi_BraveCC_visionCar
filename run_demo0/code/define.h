/*
 * define.h
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */

#ifndef CODE_DEFINE_H_
#define CODE_DEFINE_H_

#include "zf_common_headfile.h"

#define AT_IMAGE(img, x, y)          ((img)->data[(y)*(img)->step+(x)])
#define AT                  AT_IMAGE
#define DEF_IMAGE(ptr, w, h)         {.data=ptr, .width=w, .height=h, .step=w}
#define MT9V03X_CSI_W                MT9V03X_W
#define MT9V03X_CSI_H                MT9V03X_H
//#define POINTS_MAX_LEN  (MT9V03X_CSI_H)   //图像高度
#define POINTS_MAX_LEN  (120)   //图像高度
#define FAR_POINTS_MAX_LEN  (POINTS_MAX_LEN)
#define ROAD_WIDTH      (0.45)
#define SMOTOR_RATE     (2.4)
#define PID_CREATE(_kp, _ki, _kd, _low_pass, max_p, max_i, max_d) \
    {                                    \
        .kp = _kp,                       \
        .ki = _ki,                       \
        .kd = _kd,                       \
        .low_pass = _low_pass,           \
        .out_p = 0,                      \
        .out_i = 0,                      \
        .out_d = 0,                      \
        .p_max = max_p,                  \
        .i_max = max_i,                  \
        .d_max = max_d,                  \
    }

extern float begin_x;
extern float begin_y;
extern float block_size;
extern float clip_value;
extern float line_blur_kernel;
extern float sample_dist;
extern float angle_dist;
extern float pixel_per_meter;
extern float aim_distance;
extern float angle;
extern float t_steer;
extern float K;




typedef struct image {
    uint8_t *data;
    uint32_t width;   //图像的宽
    uint32_t height;  //图像的高
    uint32_t step;
} image_t;
extern image_t img_raw;

enum track_type_e {
    TRACK_LEFT = 0,
    TRACK_RIGHT = 1,
};
extern enum track_type_e track_type;

enum garage_type_e {
    GARAGE_NONE = 0,                        // 非车库模式
    GARAGE_OUT_LEFT, GARAGE_OUT_RIGHT,      // 出库，陀螺仪转过45°，即出库完毕
    GARAGE_FOUND_LEFT, GARAGE_FOUND_RIGHT,  // 发现车库，即斑马线+单侧L角点(未使用)
    GARAGE_IN_LEFT, GARAGE_IN_RIGHT,        // 进库，发现车库后判断第几次，从而决定是否进库
    GARAGE_PASS_LEFT, GARAGE_PASS_RIGHT,    // 不进库，发现车库后判断第几次，从而决定是否进库
    GARAGE_STOP,                            // 进库完毕，停车
    GARAGE_NUM,
};
extern enum garage_type_e garage_type;

enum cross_type_e {
    CROSS_NONE = 0,     // 非十字模式
    CROSS_BEGIN = 1,        // 找到左右两个L角点
    CROSS_IN = 2,           // 两个L角点很近，即进入十字内部(此时切换远线控制)
    CROSS_NUM = 3,
};
extern enum cross_type_e cross_type;

enum circle_type_e {
    CIRCLE_NONE = 0,                            // 非圆环模式
    CIRCLE_LEFT_BEGIN, CIRCLE_RIGHT_BEGIN,      // 圆环开始，识别到单侧L角点另一侧长直道。
    CIRCLE_LEFT_IN, CIRCLE_RIGHT_IN,            // 圆环进入，即走到一侧直道，一侧圆环的位置。
    CIRCLE_LEFT_RUNNING, CIRCLE_RIGHT_RUNNING,  // 圆环内部。
    CIRCLE_LEFT_OUT, CIRCLE_RIGHT_OUT,          // 准备出圆环，即识别到出环处的L角点。
    CIRCLE_LEFT_END, CIRCLE_RIGHT_END,          // 圆环结束，即再次走到单侧直道的位置。
    CIRCLE_NUM,                                 //
};
extern enum circle_type_e circle_type;

typedef struct {
    float kp;    //P         1.5
    float ki;    //I         0
    float kd;    //D         1.0
    float i_max; //integrator_max  //15
    float p_max; //integrator_max   //5
    float d_max; //integrator_max  15

    float low_pass;    //    0.8

    float out_p;       //0
    float out_i;       //0
    float out_d;       //0

    float error;
    float pre_error;
    float pre_pre_error;
} pid_param_t;
extern pid_param_t servo_pid;

// 原图左右边线
extern int ipts0[POINTS_MAX_LEN][2];
extern int ipts1[POINTS_MAX_LEN][2];
extern int ipts0_num, ipts1_num;
// 变换后左右边线
extern float rpts0[POINTS_MAX_LEN][2];
extern float rpts1[POINTS_MAX_LEN][2];
extern int rpts0_num, rpts1_num;
// 变换后左右边线+滤波
extern float rpts0b[POINTS_MAX_LEN][2];
extern float rpts1b[POINTS_MAX_LEN][2];
extern int rpts0b_num, rpts1b_num;
// 变换后左右边线+等距采样
extern float rpts0s[POINTS_MAX_LEN][2];
extern float rpts1s[POINTS_MAX_LEN][2];
extern int rpts0s_num, rpts1s_num;
// 左右边线局部角度变化率
extern float rpts0a[POINTS_MAX_LEN];
extern float rpts1a[POINTS_MAX_LEN];
extern int rpts0a_num, rpts1a_num;
// 左右边线局部角度变化率+非极大抑制
extern float rpts0an[POINTS_MAX_LEN];
extern float rpts1an[POINTS_MAX_LEN];
extern int rpts0an_num, rpts1an_num;
// 左/右中线
extern float rptsc0[POINTS_MAX_LEN][2];
extern float rptsc1[POINTS_MAX_LEN][2];
extern int rptsc0_num, rptsc1_num;
// 中线
extern float (*rpts)[2];
extern int rpts_num;
// 归一化中线
extern float rptsn[POINTS_MAX_LEN][2];
extern int rptsn_num;

// L角点
extern int Lpt0_rpts0s_id, Lpt1_rpts1s_id;
extern bool Lpt0_found, Lpt1_found;

//以下为十字控制寻远线操作,算法与常规寻线相同

extern bool far_Lpt0_found, far_Lpt1_found;
extern int far_Lpt0_rpts0s_id, far_Lpt1_rpts1s_id;
//原图远线左右边线
extern int far_ipts0[FAR_POINTS_MAX_LEN][2];
extern int far_ipts1[FAR_POINTS_MAX_LEN][2];
extern int far_ipts0_num, far_ipts1_num;
//变换后左右远边线
extern float far_rpts0[FAR_POINTS_MAX_LEN][2];
extern float far_rpts1[FAR_POINTS_MAX_LEN][2];
extern int far_rpts0_num, far_rpts1_num;
//变换后左右远边线+滤波
extern float far_rpts0b[FAR_POINTS_MAX_LEN][2];
extern float far_rpts1b[FAR_POINTS_MAX_LEN][2];
extern int far_rpts0b_num, far_rpts1b_num;
//变换后左右远边线+等距采样
extern float far_rpts0s[FAR_POINTS_MAX_LEN][2];
extern float far_rpts1s[FAR_POINTS_MAX_LEN][2];
extern int far_rpts0s_num, far_rpts1s_num;
// 左右远边线局部角度变化率
extern float far_rpts0a[FAR_POINTS_MAX_LEN];
extern float far_rpts1a[FAR_POINTS_MAX_LEN];
extern int far_rpts0a_num, far_rpts1a_num;
// 左右远边线局部角度变化率+非极大抑制
extern float far_rpts0an[FAR_POINTS_MAX_LEN];
extern float far_rpts1an[FAR_POINTS_MAX_LEN];
extern int far_rpts0an_num, far_rpts1an_num;

extern bool is_straight0;
extern bool is_straight1;
extern int thres;

#endif /* CODE_DEFINE_H_ */
