#pragma once

#include <math.h>

/*sroad.h*/

typedef struct{         //道番号i上に交差地点番号jが存在することを示す
    int count;          //道上に存在する交差地点の数
    int *internumber;   //交差地点番号
}Interonroad;

void sroad(void);
double mathDistance(double, double, double, double);