/*
 * draw.h
 *
 *  Created on: 2024Äê11ÔÂ9ÈÕ
 *      Author: h-cc
 */

#ifndef CODE_DRAW_H_
#define CODE_DRAW_H_
#include "zf_common_headfile.h"

#define PICOFFSET -100
#define PICWIDTH 188
#define PICHEIGHT 120
#define RATIO 3


void draw_ori_line(void);
void draw_line(void);
void draw_aim(void);
void draw_ori_point(int x,int y);
void draw_point2(int x,int y);
void draw_point(int x,int y);
void draw_far_line(void);
float Get_X(float x,float y);
float Get_Y(float x,float y);

#endif /* CODE_DRAW_H_ */
