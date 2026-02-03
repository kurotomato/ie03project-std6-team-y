#pragma once

/*main.h*/

typedef struct{
    int num;                        //隣接地点の個数
    int visit;                      //訪問済みかどうかのチェック,未(0)済(1)
    int pointnum_1;                 //どの辺の上にこの地点が存在するか
    int pointnum_2;                 //どの辺の上にこの地点が存在するか(交差地点のみ)
    int delete;                     //グラフからこのNodeが消されている状態(1)か消されていないか(0)
    int *Nodenum;                   //隣接するNode番号
    int prev;                       //最短経路時に一個前のnodeを記録
    double cost;                    //コスト
    double xycd[3];                 //自身のx[1],y[2]座標
    double *Nodedis;                //隣接するNodeとの距離
}Node;

typedef struct{
    int N;                          //座標数N 
    int M;                          //道の数M
    int P;                          //追加地点座標数P
    int Q;                          //最短路問い合わせ数Q
    int inum;                       //交差点数inum
    int Pinum;                      //追加地点によって生成された交差地点数Pinum
    int *k;                         //求める最短路の数k
    int **road;                     //2地点ABを結ぶ道road [i][1]->A, [i][2]->B 
    char **s;                       //最短路の始点番号s
    char **d;                       //最短路の終点番号d
}Information;