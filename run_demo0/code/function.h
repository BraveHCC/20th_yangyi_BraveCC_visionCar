/*
 * function.h
 *
 *  Created on: 2024Äê11ÔÂ8ÈÕ
 *      Author: h-cc
 */

#ifndef CODE_FUNCTION_H_
#define CODE_FUNCTION_H_
#include "zf_common_headfile.h"

#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
#define MINMAX(input, low, upper) MIN(MAX(input, low), upper)

int clip(int x, int low, int up);


#endif /* CODE_FUNCTION_H_ */
