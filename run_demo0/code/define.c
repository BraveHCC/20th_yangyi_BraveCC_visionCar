/*
 * define.c
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */
#include "define.h"

 float begin_x = 16;
 float begin_y = 70;
 float block_size = 7;
 float clip_value = 2;
 float line_blur_kernel = 7;
 float sample_dist = 0.02;
 float angle_dist = 0.2;
 float pixel_per_meter = 102;
 float aim_distance = 0.68;
 int thres = 0;
 float angle = 0;
 float t_steer = 730;
 float K = 2.65;


image_t img_raw = DEF_IMAGE(NULL, MT9V03X_CSI_W, MT9V03X_CSI_H);
pid_param_t servo_pid = PID_CREATE(1.0, 0, 1.0, 0.8, 15, 5, 15);

enum track_type_e track_type = TRACK_LEFT;
enum garage_type_e garage_type = GARAGE_NONE;
enum cross_type_e cross_type = CROSS_NONE;
enum circle_type_e circle_type = CIRCLE_NONE;


// 原图左右边线
 int ipts0[POINTS_MAX_LEN][2];
 int ipts1[POINTS_MAX_LEN][2];
 int ipts0_num, ipts1_num;
// 变换后左右边线
 float rpts0[POINTS_MAX_LEN][2];
 float rpts1[POINTS_MAX_LEN][2];
 int rpts0_num, rpts1_num;
// 变换后左右边线+滤波
 float rpts0b[POINTS_MAX_LEN][2];
 float rpts1b[POINTS_MAX_LEN][2];
 int rpts0b_num, rpts1b_num;
// 变换后左右边线+等距采样
 float rpts0s[POINTS_MAX_LEN][2];
 float rpts1s[POINTS_MAX_LEN][2];
 int rpts0s_num, rpts1s_num;
// 左右边线局部角度变化率
 float rpts0a[POINTS_MAX_LEN];
 float rpts1a[POINTS_MAX_LEN];
 int rpts0a_num, rpts1a_num;
// 左右边线局部角度变化率+非极大抑制
 float rpts0an[POINTS_MAX_LEN];
 float rpts1an[POINTS_MAX_LEN];
 int rpts0an_num, rpts1an_num;
// 左/右中线
 float rptsc0[POINTS_MAX_LEN][2];
 float rptsc1[POINTS_MAX_LEN][2];
 int rptsc0_num, rptsc1_num;
// 中线
 float (*rpts)[2];
 int rpts_num;
// 归一化中线
 float rptsn[POINTS_MAX_LEN][2];
 int rptsn_num;

// L角点
 int Lpt0_rpts0s_id, Lpt1_rpts1s_id;
 bool Lpt0_found = 1;
 bool Lpt1_found = 1;

//以下为十字控制寻远线操作,算法与常规寻线相同

 bool far_Lpt0_found, far_Lpt1_found;
 int far_Lpt0_rpts0s_id, far_Lpt1_rpts1s_id;
//原图远线左右边线
 int far_ipts0[FAR_POINTS_MAX_LEN][2];
 int far_ipts1[FAR_POINTS_MAX_LEN][2];
 int far_ipts0_num, far_ipts1_num;
//变换后左右远边线
 float far_rpts0[FAR_POINTS_MAX_LEN][2];
 float far_rpts1[FAR_POINTS_MAX_LEN][2];
 int far_rpts0_num, far_rpts1_num;
//变换后左右远边线+滤波
 float far_rpts0b[FAR_POINTS_MAX_LEN][2];
 float far_rpts1b[FAR_POINTS_MAX_LEN][2];
 int far_rpts0b_num, far_rpts1b_num;
//变换后左右远边线+等距采样
 float far_rpts0s[FAR_POINTS_MAX_LEN][2];
 float far_rpts1s[FAR_POINTS_MAX_LEN][2];
 int far_rpts0s_num, far_rpts1s_num;
// 左右远边线局部角度变化率
 float far_rpts0a[FAR_POINTS_MAX_LEN];
 float far_rpts1a[FAR_POINTS_MAX_LEN];
 int far_rpts0a_num, far_rpts1a_num;
// 左右远边线局部角度变化率+非极大抑制
 float far_rpts0an[FAR_POINTS_MAX_LEN];
 float far_rpts1an[FAR_POINTS_MAX_LEN];
 int far_rpts0an_num, far_rpts1an_num;

 bool is_straight0 = 1;
 bool is_straight1 = 1;
