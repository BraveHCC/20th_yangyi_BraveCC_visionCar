/*
 * function.c
 *
 *  Created on: 2024年11月8日
 *      Author: h-cc
 */

#include "function.h"


//这个函数 clip 是用来将一个整数 x 限制在给定的上下界 low 和 up 之间。
//如果 x 的值小于 low，则函数返回 low；如果 x 的值大于 up，则函数返回 up；否则，函数返回 x 本身。
int clip(int x, int low, int up) {
    return x > up ? up : x < low ? low : x;
}
