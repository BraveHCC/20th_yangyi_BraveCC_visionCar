/*
 * control.c
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */

#include "control.h"

void run(void){
    img_raw.data = mt9v03x_image[0];
    // 开始处理摄像头图像
    process_image();    // 边线提取&处理
    find_corners();     // 角点提取&筛选

    // 预瞄距离,动态效果更佳
    aim_distance = 0.58;   //****把总的视为1

    // 单侧线少，切换巡线方向  切外向圆
    if (rpts0s_num < rpts1s_num / 2 && rpts0s_num < 60) {
        track_type = TRACK_RIGHT;
    } else if (rpts1s_num < rpts0s_num / 2 && rpts1s_num < 60) {
        track_type = TRACK_LEFT;
    } else if (rpts0s_num < 20 && rpts1s_num > rpts0s_num) {
        track_type = TRACK_RIGHT;
    } else if (rpts1s_num < 20 && rpts0s_num > rpts1s_num) {
        track_type = TRACK_LEFT;
    }

//    // 车库斑马线检查(斑马线优先级高，最先检查)
//    check_garage();

    // 分别检查十字 三叉 和圆环, 十字优先级最高
    if (garage_type == GARAGE_NONE)
        check_cross();      //*******识别
//    if (garage_type == GARAGE_NONE && cross_type == CROSS_NONE)
//        check_circle();
    //根据检查结果执行模式
    if (cross_type != CROSS_NONE) run_cross();      //*******识别后
//    if (circle_type != CIRCLE_NONE) run_circle();
//    if (garage_type != GARAGE_NONE) run_garage();

    // ***中线跟踪       CROSS_BEGIN        CROSS_IN    ********十字配合中线跟踪
    if (cross_type != CROSS_IN) {
        if (track_type == TRACK_LEFT) {
            rpts = rptsc0;    //跟踪左中线
            rpts_num = rptsc0_num;
        } else {
            rpts = rptsc1;    //跟踪右中线
            rpts_num = rptsc1_num;
        }
    } else {
        //十字根据远线控制
        if (track_type == TRACK_LEFT) {   //*****far_rpts0s + far_Lpt0_rpts0s_id  远线截断，跟踪左远线
            track_leftline(far_rpts0s + far_Lpt0_rpts0s_id+3, far_rpts0s_num - far_Lpt0_rpts0s_id-3, rpts,
                           (int) round(angle_dist / sample_dist), pixel_per_meter * ROAD_WIDTH*K / 2);
            rpts_num = far_rpts0s_num - far_Lpt0_rpts0s_id;
        } else {     //跟踪右远线  中线
            track_rightline(far_rpts1s + far_Lpt1_rpts1s_id+3, far_rpts1s_num - far_Lpt1_rpts1s_id-3, rpts,
                            (int) round(angle_dist / sample_dist), pixel_per_meter * ROAD_WIDTH*K / 2);
            rpts_num = far_rpts1s_num - far_Lpt1_rpts1s_id;
        }
    }

    // 车轮对应点(纯跟踪起始点)  MT9V03X_CSI_H高度240   188，187
    float cx = map_x[MT9V03X_CSI_W / 2 +3][(int) (MT9V03X_CSI_H * 0.78f)];   //float mapx[240][376]
    float cy = map_y[MT9V03X_CSI_W / 2 +3][(int) (MT9V03X_CSI_H * 0.78f)];

    // 找最近点(起始点中线归一化)
    float min_dist = 1e10;
    int begin_id = -1;
    for (int i = 0; i < rpts_num; i++) {
        float dx = rpts[i][0] - cx;
        float dy = rpts[i][1] - cy;
        float dist = sqrt(dx * dx + dy * dy);
        if (dist < min_dist) {
            min_dist = dist;
            begin_id = i;
        }
    }

    // 特殊模式下，不找最近点(由于边线会绕一圈回来，导致最近点为边线最后一个点，从而中线无法正常生成)
    if (garage_type == GARAGE_IN_LEFT || garage_type == GARAGE_IN_RIGHT || cross_type == CROSS_IN) begin_id = 0;

    // 中线有点，同时最近点不是最后几个点
    if (begin_id >= 0 && rpts_num - begin_id >= 3) {
        // 归一化中线
        rpts[begin_id][0] = cx;
        rpts[begin_id][1] = cy;
        rptsn_num = sizeof(rptsn) / sizeof(rptsn[0]);
        //  中线等距采样
        resample_points(rpts + begin_id, rpts_num - begin_id, rptsn, &rptsn_num, sample_dist * pixel_per_meter);

        // 远预锚点位置
        int aim_idx = clip(round(aim_distance / sample_dist), 0, rptsn_num - 1);
        // 近预锚点位置
//        int aim_idx_near = clip(round(0.25 / sample_dist), 0, rptsn_num - 1);

        // 计算远锚点偏差值  atan2f(dx, dy) 返回 dx 和 dy 形成的向量与正x轴之间的角度（以弧度为单位）
        float dx = rptsn[aim_idx][0] - cx;
        float dy = cy - rptsn[aim_idx][1] + 0.2 * pixel_per_meter;
        float dn = sqrt(dx * dx + dy * dy);
//        float error = -atan2f(dx, dy) * 180 / PI;
//        assert(!isnan(error));

        // 纯跟踪算法(只考虑远点)
        float pure_angle = -atanf(pixel_per_meter * 2 * 0.2 * dx / dn / dn) / PI * 180 / SMOTOR_RATE;
        angle = pid_solve(pure_angle);
        angle = MINMAX(angle, -14.5, 14.5);
        t_steer = servp_duty(86.45 + angle);
        pwm_set_duty (STEER, t_steer);

    } else {
        // 中线点过少(出现问题)，则不控制舵机
        rptsn_num = 0;
    }

}

int16 servp_duty(float angle)
{
    return angle*5.5555+250;
}
