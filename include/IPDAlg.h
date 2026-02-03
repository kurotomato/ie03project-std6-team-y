#pragma once

/*IPDAlg.h*/

#include "../include/main.h"

typedef struct{
    double interX, interY;              //交差地点のx,y座標
    int pointnum_1, pointnum_2;         //どの辺の上に存在するか   
}IPcheck;

void IPDAlg(void);