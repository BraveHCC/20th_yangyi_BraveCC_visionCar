/*
 * process.h
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */

#ifndef CODE_PROCESS_H_
#define CODE_PROCESS_H_
#include "zf_common_headfile.h"

void process_image(void);
void find_corners(void);

void blur_points(float pts_in[][2], int num, float pts_out[][2], int kernel);
void resample_points(float pts_in[][2], int num1, float pts_out[][2], int *num2, float dist);
void local_angle_points(float pts_in[][2], int num, float angle_out[], int dist);
void nms_angle(float angle_in[], int num, float angle_out[], int kernel);
void track_leftline(float pts_in[][2], int num, float pts_out[][2], int approx_num, float dist);
void track_rightline(float pts_in[][2], int num, float pts_out[][2], int approx_num, float dist);
int OtsuAlgThreshold();
void findline_lefthand_adaptive(int block_size, int clip_value, int x, int y, int pts[][2], int *num);
void findline_righthand_adaptive(int block_size, int clip_value, int x, int y, int pts[][2], int *num);
void hit_protect(int thres);//防撞保护

#endif /* CODE_PROCESS_H_ */
