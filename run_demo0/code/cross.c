/*
 * cross.c
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */
#include "cross.h"

int not_have_line = 0;
int far_x1 = 40, far_x2 = 145, far_y1, far_y2;

//双L角点,切十字模式
void check_cross(void) {
    bool Xfound = Lpt0_found && Lpt1_found;
    if (cross_type == CROSS_NONE && Xfound) cross_type = CROSS_BEGIN;
}

void run_cross(void) {
    bool Xfound = Lpt0_found && Lpt1_found;

    //检测到十字，先按照近线走
    if (cross_type == CROSS_BEGIN) {
        if (Lpt0_found) {
            rptsc0_num = rpts0s_num = Lpt0_rpts0s_id ;   //截断左线[中线]
        }
        if (Lpt1_found) {
            rptsc1_num = rpts1s_num = Lpt1_rpts1s_id ;   //截断右线【中线】
        }

        aim_distance = 0.4;
        //近角点过少，进入远线控制 <5
        if ((Xfound && (Lpt0_rpts0s_id < 0.3 / sample_dist || Lpt1_rpts1s_id < 0.3 / sample_dist)) || (rpts1_num <30 && rpts0_num<30)) {
            cross_type = CROSS_IN;
        }
    }
        //远线控制进十字,begin_y渐变靠近防丢线
    else if (cross_type == CROSS_IN) {
        //寻远线,算法与近线相同
        cross_farline();

        if (rpts1s_num < 10 && rpts0s_num < 10) { not_have_line++; }
        if (not_have_line > 2 && rpts1s_num > 15 && rpts0s_num > 15) {
            cross_type = CROSS_NONE;
            not_have_line = 0;
        }
        if (far_Lpt1_found) { track_type = TRACK_RIGHT; }
        else if (far_Lpt0_found) { track_type = TRACK_LEFT; }
        else if (not_have_line > 0 && rpts1s_num < 5) { track_type = TRACK_RIGHT; }
        else if (not_have_line > 0 && rpts0s_num < 5) { track_type = TRACK_LEFT; }
        ips200_show_int (1, 200, not_have_line, 4);
    }
}

void cross_farline(void) {
    int cross_width = 4;
//    far_x1 = cross_width, far_x2 = img_raw.width -cross_width;
    far_y1 = 0, far_y2 = 0;


    //********************//
    int y1 = begin_y;
    if(Lpt0_found){
        y1 = (int)Get_Y(rpts0s[Lpt0_rpts0s_id][0],rpts0s[Lpt0_rpts0s_id][1]) -5;
        far_x1 = (int)Get_X(rpts0s[Lpt0_rpts0s_id][0],rpts0s[Lpt0_rpts0s_id][1]);
//        cout<<888<<endl;
    }else{
        far_x1 = 40;
//        cout<<888<<endl;
    }
    //*******************//
    int y2 = begin_y;
    if(Lpt1_found){
        y2 = (int)Get_Y(rpts1s[Lpt1_rpts1s_id][0],rpts1s[Lpt1_rpts1s_id][1]) -5;
        far_x2 = (int)Get_X(rpts1s[Lpt1_rpts1s_id][0],rpts1s[Lpt1_rpts1s_id][1]);
    }else{
        far_x2 = 145;
    }
    //*******************//



    bool white_found = false;
    far_ipts0_num = sizeof(far_ipts0) / sizeof(far_ipts0[0]);


    //在（x2,begin_y)
    //向上找到黑线（路边界）   **左边**     若改为far_x1 = 0,则为从边界找
    for (; y1 > 0; y1--) {      //int far_x1 = 86, far_x2 = 280    376*240
        //先黑后白，先找white   AT_IMAGE(&img_raw, far_x1, y1),找far_x1，y1处的像素值
        if (AT_IMAGE(&img_raw, far_x1, y1) >= thres) { white_found = true; }   //如果是白，继续向上找  cross_width=4
        if (AT_IMAGE(&img_raw, far_x1, y1) < thres && (white_found || far_x1 == cross_width)) {   //如果是黑
            far_y1 = y1;
            break;
        }
    }

    //从找到角点位置开始寻找
    if (AT_IMAGE(&img_raw, far_x1, far_y1 + 1) >= thres)
        findline_lefthand_adaptive(block_size, clip_value, far_x1, far_y1 + 1, far_ipts0, &far_ipts0_num);
    else far_ipts0_num = 0;    //***以上为左线


//    int y2 = begin_y;

    white_found = false;
    far_ipts1_num = sizeof(far_ipts1) / sizeof(far_ipts1[0]);    //图像高度

    //全白  far_x2 = 0,从边界找
    for (; y2 > 0; y2--) {     //在（x2,begin_y)向上找黑线
        //先黑后白，先找white
        if (AT_IMAGE(&img_raw, far_x2, y2) >= thres) { white_found = true; }
        if (AT_IMAGE(&img_raw, far_x2, y2) < thres && (white_found || far_x2 == img_raw.width - cross_width)) {
            far_y2 = y2;
            break;
        }
    }

    //从找到角点位置开始寻找
    if (AT_IMAGE(&img_raw, far_x2, far_y2 + 1) >= thres)
        findline_righthand_adaptive(block_size, clip_value, far_x2, far_y2 + 1, far_ipts1, &far_ipts1_num);
    else far_ipts1_num = 0;


    // 去畸变+透视变换
    for (int i = 0; i < far_ipts0_num; i++) {
        far_rpts0[i][0] = map_x[far_ipts0[i][1]][far_ipts0[i][0]];
        far_rpts0[i][1] = map_y[far_ipts0[i][1]][far_ipts0[i][0]];
    }
    far_rpts0_num = far_ipts0_num;
    for (int i = 0; i < far_ipts1_num; i++) {
        far_rpts1[i][0] = map_x[far_ipts1[i][1]][far_ipts1[i][0]];
        far_rpts1[i][1] = map_y[far_ipts1[i][1]][far_ipts1[i][0]];
    }
    far_rpts1_num = far_ipts1_num;


    // 边线滤波
    blur_points(far_rpts0, far_rpts0_num, far_rpts0b, (int) round(line_blur_kernel));
    far_rpts0b_num = far_rpts0_num;
    blur_points(far_rpts1, far_rpts1_num, far_rpts1b, (int) round(line_blur_kernel));
    far_rpts1b_num = far_rpts1_num;

    // 边线等距采样
    far_rpts0s_num = sizeof(far_rpts0s) / sizeof(far_rpts0s[0]);
    resample_points(far_rpts0b, far_rpts0b_num, far_rpts0s, &far_rpts0s_num, sample_dist * pixel_per_meter);
    far_rpts1s_num = sizeof(far_rpts1s) / sizeof(far_rpts1s[0]);
    resample_points(far_rpts1b, far_rpts1b_num, far_rpts1s, &far_rpts1s_num, sample_dist * pixel_per_meter);

    // 边线局部角度变化率
    local_angle_points(far_rpts0s, far_rpts0s_num, far_rpts0a, (int) round(angle_dist / sample_dist));
    far_rpts0a_num = far_rpts0s_num;
    local_angle_points(far_rpts1s, far_rpts1s_num, far_rpts1a, (int) round(angle_dist / sample_dist));
    far_rpts1a_num = far_rpts1s_num;

    // 角度变化率非极大抑制
    nms_angle(far_rpts0a, far_rpts0a_num, far_rpts0an, (int) round(angle_dist / sample_dist) * 2 + 1);
    far_rpts0an_num = far_rpts0a_num;
    nms_angle(far_rpts1a, far_rpts1a_num, far_rpts1an, (int) round(angle_dist / sample_dist) * 2 + 1);
    far_rpts1an_num = far_rpts1a_num;

    // 找远线上的L角点
    far_Lpt0_found = far_Lpt1_found = false;
    for (int i = 0; i < MIN(far_rpts0s_num, 80); i++) {
        if (far_rpts0an[i] == 0) continue;
        int im1 = clip(i - (int) round(angle_dist / sample_dist), 0, far_rpts0s_num - 1);
        int ip1 = clip(i + (int) round(angle_dist / sample_dist), 0, far_rpts0s_num - 1);
        float conf = fabs(far_rpts0a[i]) - (fabs(far_rpts0a[im1]) + fabs(far_rpts0a[ip1])) / 2;
        if (45. / 180. * PI < conf && conf < 110. / 180. * PI && i < 100) {
            far_Lpt0_rpts0s_id = i;
            far_Lpt0_found = true;
            break;
        }
    }
    for (int i = 0; i < MIN(far_rpts1s_num, 80); i++) {
        if (far_rpts1an[i] == 0) continue;
        int im1 = clip(i - (int) round(angle_dist / sample_dist), 0, far_rpts1s_num - 1);
        int ip1 = clip(i + (int) round(angle_dist / sample_dist), 0, far_rpts1s_num - 1);
        float conf = fabs(far_rpts1a[i]) - (fabs(far_rpts1a[im1]) + fabs(far_rpts1a[ip1])) / 2;

        if (45. / 180. * PI < conf && conf < 110. / 180. * PI && i < 100) {
            far_Lpt1_rpts1s_id = i;
            far_Lpt1_found = true;
            break;
        }
    }
}
