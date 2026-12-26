/*
 * process.c
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */
#include "process.h"

//*****Otsu阈值计算
int OtsuAlgThreshold()     //Otsu阈值计算
{

    int T=0;             //Otsu算法阈值
    double varValue=0;   //类间方差中间值保存
    double w0=0;         //前景像素点数所占比例
    double w1=0;         //背景像素点数所占比例
    double u0=0;         //前景平均灰度
    double u1=0;         //背景平均灰度
    double Histogram[256]={0}; //灰度直方图，下标是灰度值，保存内容是灰度值对应的像素点总数
    uint8_t *data=img_raw.data;
    double totalNum=(double)img_raw.height*img_raw.width; //像素总数

    //计算灰度直方图分布，Histogram数组下标是灰度值，保存内容是灰度值对应像素点数
    for(int i=0;i<img_raw.height;i++)
    {
        for(int j=0;j<img_raw.width;j++)
        {
            Histogram[data[i*img_raw.step+j]]++;
        }
    }
    for(int i=0;i<255;i++)
    {
        //每次遍历之前初始化各变量
        w1=0;       u1=0;       w0=0;       u0=0;
        //***********背景各分量值计算**************************
        for(int j=0;j<=i;j++) //背景部分各值计算
        {
            w1+=Histogram[j];  //背景部分像素点总数
            u1+=j*Histogram[j]; //背景部分像素总灰度和
        }
        if(w1==0) //背景部分像素点数为0时退出
        {
            continue;
        }
        u1=u1/w1; //背景像素平均灰度
        w1=w1/totalNum; // 背景部分像素点数所占比例


        //***********前景各分量值计算**************************
        for(int k=i+1;k<255;k++)
        {
            w0+=Histogram[k];  //前景部分像素点总数
            u0+=k*Histogram[k]; //前景部分像素总灰度和
        }
//        if(w0==0) //前景部分像素点数为0时退出
//        {
//            break;
//        }
        u0=u0/w0; //前景像素平均灰度
        w0=w0/totalNum; // 前景部分像素点数所占比例


        //***********类间方差计算******************************
        //******公式：g=ω0(μ0-μ)^2+ω1(μ1-μ)^2
        double varValueI=w0*w1*(u1-u0)*(u1-u0); //当前类间方差计算
        //********找出最大类间方差
        if(varValue<varValueI)
        {
            varValue=varValueI;
            T=i;
        }
    }
    return T;
}


void process_image(void) {
// 原图找左右边线
//***** 0黑色 * 255白色
//ipts0原图迷宫法扫线得到的左边线数据存到该数组里
    thres = OtsuAlgThreshold();
    int x1 = img_raw.width / 2 - begin_x, y1 = begin_y;
    ipts0_num = sizeof(ipts0) / sizeof(ipts0[0]);  //值为240

    for (; x1 > 10; x1--) if (AT_IMAGE(&img_raw, x1 - 1, y1) < thres) break;  //找到当前位置的左边为黑色的像素点
      if (AT_IMAGE(&img_raw, x1, y1) >= thres)  //如果当前位置为白
        findline_lefthand_adaptive(block_size, clip_value, x1, y1, ipts0, &ipts0_num);
    else ipts0_num = 0;
    int x2 = img_raw.width / 2 + begin_x, y2 = begin_y;
    ipts1_num = sizeof(ipts1) / sizeof(ipts1[0]);
    for (; x2 < img_raw.width - 5; x2++) if (AT_IMAGE(&img_raw, x2 + 1, y2) < thres) break;
    if (AT_IMAGE(&img_raw, x2, y2) >= thres)  //如果当前位置为白
        findline_righthand_adaptive(block_size, clip_value, x2, y2, ipts1, &ipts1_num);
    else ipts1_num = 0;

    // 去畸变+透视变换
    for (int i = 0; i < ipts0_num; i++) {
        rpts0[i][0] = map_x[ipts0[i][1]][ipts0[i][0]];
        rpts0[i][1] = map_y[ipts0[i][1]][ipts0[i][0]];
    }
    rpts0_num = ipts0_num;
    for (int i = 0; i < ipts1_num; i++) {
        rpts1[i][0] = map_x[ipts1[i][1]][ipts1[i][0]];
        rpts1[i][1] = map_y[ipts1[i][1]][ipts1[i][0]];
    }
    rpts1_num = ipts1_num;

    // 边线滤波       rpts0b边线滤波后数组
    blur_points(rpts0, rpts0_num, rpts0b, (int) round(line_blur_kernel));
    rpts0b_num = rpts0_num;
    blur_points(rpts1, rpts1_num, rpts1b, (int) round(line_blur_kernel));
    rpts1b_num = rpts1_num;

    // 边线等距采样   rpts0s   rpts1s等距采样后的边线数组
        // float pixel_per_meter俯视图中，每个像素对应的长度    sample_dist边线等距采样的间距
    rpts0s_num = sizeof(rpts0s) / sizeof(rpts0s[0]);  //高度
    resample_points(rpts0b, rpts0b_num, rpts0s, &rpts0s_num, sample_dist * pixel_per_meter);  //102*0.02=2.04
    rpts1s_num = sizeof(rpts1s) / sizeof(rpts1s[0]);
    resample_points(rpts1b, rpts1b_num, rpts1s, &rpts1s_num, sample_dist * pixel_per_meter);

    // 边线局部角度变化率   rpts0a   rpts1a
    local_angle_points(rpts0s, rpts0s_num, rpts0a, (int) round(angle_dist / sample_dist));
    rpts0a_num = rpts0s_num;
    local_angle_points(rpts1s, rpts1s_num, rpts1a, (int) round(angle_dist / sample_dist));
    rpts1a_num = rpts1s_num;

    // 角度变化率非极大抑制
    nms_angle(rpts0a, rpts0a_num, rpts0an, (int) round(angle_dist / sample_dist) * 2 + 1);
    rpts0an_num = rpts0a_num;
    nms_angle(rpts1a, rpts1a_num, rpts1an, (int) round(angle_dist / sample_dist) * 2 + 1);
    rpts1an_num = rpts1a_num;

    // 左右中线跟踪
    track_leftline(rpts0s, rpts0s_num, rptsc0, (int) round(angle_dist / sample_dist), pixel_per_meter * ROAD_WIDTH* K / 2);
    rptsc0_num = rpts0s_num;
    track_rightline(rpts1s, rpts1s_num, rptsc1, (int) round(angle_dist / sample_dist), pixel_per_meter * ROAD_WIDTH* K / 2);
    rptsc1_num = rpts1s_num;
}

void find_corners(void) {   //角点提取&筛选
    // 识别Y,L拐点     Lpt0_found，Lpt1_found左右近处拐点
    Lpt0_found = Lpt1_found = false;
    is_straight0 = rpts0s_num > 1. / sample_dist;
    is_straight1 = rpts1s_num > 1. / sample_dist;
    for (int i = 0; i < rpts0s_num; i++) {    //i<120
        if (rpts0an[i] == 0) continue;    //angle_dist   2   ;sample_dist  0.02
        int im1 = clip(i - (int) round(angle_dist / sample_dist), 0, rpts0s_num - 1);//(i-100,0,120-1)
        int ip1 = clip(i + (int) round(angle_dist / sample_dist), 0, rpts0s_num - 1);//(i+100,0,120-1)
        float conf = fabs(rpts0a[i]) - (fabs(rpts0a[im1]) + fabs(rpts0a[ip1])) / 2;

        //L角点阈值
        if (Lpt0_found == false && 65. / 180. * PI < conf && conf < 140. / 180. * PI && i < 0.8 / sample_dist) {
            Lpt0_rpts0s_id = i;
            Lpt0_found = true;
        }
        //长直道阈值
        if (conf > 5. / 180. * PI && i < 1.0 / sample_dist) is_straight0 = false;
        if (Lpt0_found == true && is_straight0 == false) break;
    }

    for (int i = 0; i < rpts1s_num; i++) {
        if (rpts1an[i] == 0) continue;
        int im1 = clip(i - (int) round(angle_dist / sample_dist), 0, rpts1s_num - 1);
        int ip1 = clip(i + (int) round(angle_dist / sample_dist), 0, rpts1s_num - 1);
        float conf = fabs(rpts1a[i]) - (fabs(rpts1a[im1]) + fabs(rpts1a[ip1])) / 2;

        if (Lpt1_found == false && 65. / 180. * PI < conf && conf < 140. / 180. * PI && i < 0.8 / sample_dist) {
            Lpt1_rpts1s_id = i;
            Lpt1_found = true;   //记录第一个L角点位置
        }

        if (conf > 5. / 180. * PI && i < 1.0 / sample_dist) is_straight1 = false;

        if (Lpt1_found == true && is_straight1 == false) break;
    }

}



//***左手巡线
void findline_lefthand_adaptive(int block_size, int clip_value, int x, int y, int pts[][2], int *num)
{
//    assert(img && img->data);
//    assert(num && *num >= 0);
//    assert(block_size > 1 && block_size % 2 == 1);
    int half = block_size / 2;
    int step = 0, dir = 0, turn = 0;   //**step：走过的长度，小于num最大储存（ipts0的最大储存量） *
    //** half < x && x < img->width - half - 1 && half < y && y < img->height - half - 1 边界 *
    while (step < *num && half + 5 < x && x < img_raw.width - half - 5 && half < y && y < img_raw.height - half - 1 && turn < 4) {
        int local_thres = 0;
        //*********自适应二值化，当前像素点周围block*block区域二值化
        for (int dy = -half; dy <= half; dy++) {
            for (int dx = -half; dx <= half; dx++) {
                local_thres += AT(&img_raw, x + dx, y + dy);  //(img)->data[(y + dy)*(img)->step+(x + dx)]计算block*block区域的总像素值
            }
        }
        local_thres /= block_size * block_size;        //计算block*block区域的阈值
        local_thres -= clip_value;                     //计算block*block区域的阈值


//        int current_value = AT(img, x, y);             //(img)->data[(y)*(img)->step+(x)]  当前（x,y）位置上的灰度值
        int front_value = AT(&img_raw, x + dir_front[dir][0], y + dir_front[dir][1]);    //（x,y）位置向前一个（x，y+1）位置上的灰度值
        int frontleft_value = AT(&img_raw, x + dir_frontleft[dir][0], y + dir_frontleft[dir][1]);  //前左位置上的灰度值
        if (front_value < local_thres) {   //（x，y+1）比（x,y）位置上灰度值小，即（x，y+1）是黑色，前是黑色
            dir = (dir + 1) % 4;    //dir=1
            turn++;                      //向右转向
        } else if (frontleft_value < local_thres) {   //前左黑色
            x += dir_front[dir][0];
            y += dir_front[dir][1];    //向前进一个像素
            pts[step][0] = x;
            pts[step][1] = y;        //记录该像素位置
            //**********向右转
            step++;
            turn = 0;
        } else {                           //前和前左都是白色
            x += dir_frontleft[dir][0];
            y += dir_frontleft[dir][1];    //前进到 前左 像素点
            dir = (dir + 3) % 4;
            pts[step][0] = x;
            pts[step][1] = y;         //记录该像素位置
            step++;
            turn = 0;
        }
    }
    *num = step;
}

void findline_righthand_adaptive(int block_size, int clip_value, int x, int y, int pts[][2], int *num)   //右手巡线
{
//    assert(img && img->data);
//    assert(num && *num >= 0);
//    assert(block_size > 1 && block_size % 2 == 1);
    int half = block_size / 2;
    int step = 0, dir = 0, turn = 0;
    while (step < *num && half + 5 < x && x < img_raw.width - half - 5 && 0 < y && y < img_raw.height - 1 && turn < 4) {
        int local_thres = 0;
        for (int dy = -half; dy <= half; dy++) {
            for (int dx = -half; dx <= half; dx++) {
                local_thres += AT(&img_raw, x + dx, y + dy);
            }
        }
        local_thres /= block_size * block_size;
        local_thres -= clip_value;

        int front_value = AT(&img_raw, x + dir_front[dir][0], y + dir_front[dir][1]);
        int frontright_value = AT(&img_raw, x + dir_frontright[dir][0], y + dir_frontright[dir][1]);
        if (front_value < local_thres) {
            dir = (dir + 3) % 4;
            turn++;
        } else if (frontright_value < local_thres) {
            x += dir_front[dir][0];
            y += dir_front[dir][1];
            pts[step][0] = x;
            pts[step][1] = y;
            step++;
            turn = 0;
        } else {
            x += dir_frontright[dir][0];
            y += dir_frontright[dir][1];
            dir = (dir + 1) % 4;
            pts[step][0] = x;
            pts[step][1] = y;
            step++;
            turn = 0;
        }
    }
    *num = step;
}

////***** 点集三角滤波
void blur_points(float pts_in[][2], int num, float pts_out[][2], int kernel)
{
    int half = kernel / 2;           //kernel = 7，half = 3
    for (int i = 0; i < num; i++) {
        pts_out[i][0] = pts_out[i][1] = 0;
        for (int j = -half; j <= half; j++) {   //clip(int x, int low, int up)
            pts_out[i][0] += (float)pts_in[clip(i + j, 0, num - 1)][0] * (half + 1 - abs(j));
            pts_out[i][1] += (float)pts_in[clip(i + j, 0, num - 1)][1] * (half + 1 - abs(j));
        }
        pts_out[i][0] /= (2 * half + 2) * (half + 1) / 2;
        pts_out[i][1] /= (2 * half + 2) * (half + 1) / 2;
    }
}
////*** 点集等距采样  使走过的采样前折线段的距离为`dist`
void resample_points(float pts_in[][2], int num1, float pts_out[][2], int *num2, float dist)
{
    int remain = 0, len = 0;
    for(int i=0; i<num1-1 && len < *num2; i++){
        float x0 = pts_in[i][0];
        float y0 = pts_in[i][1];
        float dx = pts_in[i+1][0] - x0;
        float dy = pts_in[i+1][1] - y0;
        float dn = sqrt(dx*dx+dy*dy);
        dx /= dn;
        dy /= dn;

        while(remain < dn && len < *num2){
            x0 += dx * remain;
            pts_out[len][0] = x0;
            y0 += dy * remain;
            pts_out[len][1] = y0;

            len++;
            dn -= remain;
            remain = dist;
        }
        remain -= dn;
    }
    *num2 = len;
}
////*** 点集局部角度变化率
////*** 输出  弧度制  角度
void local_angle_points(float pts_in[][2], int num, float angle_out[], int dist)
{
    for (int i = 0; i < num; i++) {
        if (i <= 0 || i >= num - 1) {
            angle_out[i] = 0;
            continue;
        }
        float dx1 = pts_in[i][0] - pts_in[clip(i - dist, 0, num - 1)][0];
        float dy1 = pts_in[i][1] - pts_in[clip(i - dist, 0, num - 1)][1];
        float dn1 = sqrtf(dx1 * dx1 + dy1 * dy1);
        float dx2 = pts_in[clip(i + dist, 0, num - 1)][0] - pts_in[i][0];
        float dy2 = pts_in[clip(i + dist, 0, num - 1)][1] - pts_in[i][1];
        float dn2 = sqrtf(dx2 * dx2 + dy2 * dy2);
        float c1 = dx1 / dn1;
        float s1 = dy1 / dn1;
        float c2 = dx2 / dn2;
        float s2 = dy2 / dn2;
        angle_out[i] = atan2f(c1 * s2 - c2 * s1, c2 * c1 + s2 * s1);   //弧度制
    }
}
////*** 角度变化率非极大抑制
void nms_angle(float angle_in[], int num, float angle_out[], int kernel)
{
//    assert(kernel % 2 == 1);
    int half = kernel / 2;
    for (int i = 0; i < num; i++) {
        angle_out[i] = angle_in[i];
        for (int j = -half; j <= half; j++) {
            if (fabs(angle_in[clip(i + j, 0, num - 1)]) > fabs(angle_out[i])) {
                angle_out[i] = 0;
                break;
            }
        }
    }
}

////    dist = 45.9   67.5    approx_num = 10
void track_leftline(float pts_in[][2], int num, float pts_out[][2], int approx_num, float dist)
{
    for (int i = 0; i < num; i++) {
        float dx = pts_in[clip(i + approx_num, 0, num - 1)][0] - pts_in[clip(i - approx_num, 0, num - 1)][0];
        float dy = pts_in[clip(i + approx_num, 0, num - 1)][1] - pts_in[clip(i - approx_num, 0, num - 1)][1];
        float dn = sqrt(dx * dx + dy * dy);
        dx /= dn;
        dy /= dn;
        pts_out[i][0] = pts_in[i][0] - dy * dist;
        pts_out[i][1] = pts_in[i][1] + dx * dist;
    }
}
//// 右边线跟踪中线
void track_rightline(float pts_in[][2], int num, float pts_out[][2], int approx_num, float dist)
{
    for (int i = 0; i < num; i++) {
        float dx = pts_in[clip(i + approx_num, 0, num - 1)][0] - pts_in[clip(i - approx_num, 0, num - 1)][0];
        float dy = pts_in[clip(i + approx_num, 0, num - 1)][1] - pts_in[clip(i - approx_num, 0, num - 1)][1];
        float dn = sqrt(dx * dx + dy * dy);
        dx=dx / dn;
        dy=dy / dn;
        pts_out[i][0] = pts_in[i][0] + dy * dist;
        pts_out[i][1] = pts_in[i][1] - dx * dist;
    }
}

//*****防撞保护
void hit_protect(int thres)
{
    int x = 94, y = 70,num = 0;
    int half = 10;
//    for (int dy = -half; dy < half; dy++)
    for(int dx = -half;dx < half;dx++)
    {
        if (AT_IMAGE(&img_raw, x + dx, y) <= thres) num++;
    }

    if(num >= 16)
    {
        pwm_all_channel_close ();
        while(1){};
    }
}
