/*sroad.c*/

#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include <string.h>
#include "../include/main.h"
#include "../include/sroad.h"
#include "../include/FM.h"

extern Node *node, *addnode;
extern Information info;
extern FILE *f;

void preDijkstra(int);                                                              //重み付きグラフ"ダイクストラ法"の準備
void Dijkstra(void);                                                                //ダイクストラ法の計算
void soutput(int, double, char *);                                                  //最短路用のアウトプット
void inversionint(int, int *, int *);                                               //配列を逆順に入れ替える
void makevia(int, int, char **, int **, int *, int *);                               //経由地配列を作成  
void YenKSP(int, int, int);                                                         //Yen's algorithmの実装

Node *copynode;
Interonroad *interonroad;

void sroad(){
    int min, max;    
    int dx1, dx2, dy1, dy2, node_on_road = 0;                                       //グラフ作成時に使用する。辺を構成する両端の地点の大きい方と小さい方を区別する

    interonroad = (Interonroad *)malloc((info.M + 1) * sizeof(Interonroad));

    for(int i = 0; i <= info.M; i++){
        interonroad[i].count = 0;
        interonroad[i].internumber = (int *)malloc(2 * sizeof(int));
    }

    if(info.Q != 0) printf("-最短距離の計算のための準備を開始\n");

    for(int i = info.N + 1; i <= info.N + info.inum; i++){                                      //交差地点の入力
        interonroad[node[i].pointnum_1].count++;                                                //道にある交差地点数をプラス1
        interonroad[node[i].pointnum_1].internumber = (int *)realloc(interonroad[node[i].pointnum_1].internumber, (interonroad[node[i].pointnum_1].count + 1) * sizeof(int));
        interonroad[node[i].pointnum_1].internumber[interonroad[node[i].pointnum_1].count] = i; //この交差地点がいる道に対して交差地点の番号を登録
                                                                                                //交差しているもう片方の道に対して上と同様の処理
        interonroad[node[i].pointnum_2].count++;
        interonroad[node[i].pointnum_2].internumber = (int *)realloc(interonroad[node[i].pointnum_2].internumber, (interonroad[node[i].pointnum_2].count + 1) * sizeof(int));
        interonroad[node[i].pointnum_2].internumber[interonroad[node[i].pointnum_2].count] = i;
    }

    for(int i = 1; i <= info.M; i++){
        node_on_road = 0;
        if(node[info.road[i][1]].xycd[1] < node[info.road[i][2]].xycd[1]){      //道iを作る二つの座標の大小比較、重み付きグラフで端に置くための処理
            min = info.road[i][1];                                           
            max = info.road[i][2];
        }
        else if(node[info.road[i][1]].xycd[1] == node[info.road[i][2]].xycd[1] && node[info.road[i][1]].xycd[2] < node[info.road[i][2]].xycd[2]){
            min = info.road[i][1];
            max = info.road[i][2];
        }
        else{
            min = info.road[i][2];
            max = info.road[i][1];
        }

        //道i上にある与えられた地点を探す
        for(int j = 1; j <= info.N; j++){
            if(j != min && j != max){
                dx1 = node[j].xycd[1] - node[min].xycd[1];
                dy1 = node[j].xycd[2] - node[min].xycd[2];
                dx2 = node[max].xycd[1] - node[j].xycd[1];
                dy2 = node[max].xycd[2] - node[j].xycd[2];

                if(dx1 * dy2 == dx2 * dy1 && node[j].xycd[1] > node[min].xycd[1] && node[max].xycd[1] > node[j].xycd[1]){
                    node_on_road = j;
                }
            }
        }
        //ここまで
        
        for(int j = 1; j <= interonroad[i].count; j++){
            if(j == 1){                                                             
                if(node_on_road != 0 && node[interonroad[i].internumber[j]].xycd[1] > node[node_on_road].xycd[1]){
                    //道の端と道上にある与えられた地点を接続
                    node[min].num++;
                    node[min].Nodedis = (double *)realloc(node[min].Nodedis, (node[min].num + 1) * sizeof(double));
                    node[min].Nodenum = (int *)realloc(node[min].Nodenum, (node[min].num + 1) * sizeof(int));
                    node[min].Nodenum[node[min].num] = node_on_road;                              
                    node[min].Nodedis[node[min].num] = mathDistance(node[node_on_road].xycd[1], node[node_on_road].xycd[2], node[min].xycd[1], node[min].xycd[2]);
                    node[node_on_road].num++;
                    node[node_on_road].Nodedis = (double *)realloc(node[node_on_road].Nodedis, (node[node_on_road].num + 1) * sizeof(double));
                    node[node_on_road].Nodenum = (int *)realloc(node[node_on_road].Nodenum, (node[node_on_road].num + 1) * sizeof(int));
                    node[node_on_road].Nodenum[node[node_on_road].num] = min;                                 
                    node[node_on_road].Nodedis[node[node_on_road].num] = node[min].Nodedis[node[min].num];

                    //道上にある与えられた地点と道上の交差地点で一番x座標が小さい地点を接続
                    node[node_on_road].num++;
                    node[node_on_road].Nodedis = (double *)realloc(node[node_on_road].Nodedis, (node[node_on_road].num + 1) * sizeof(double));
                    node[node_on_road].Nodenum = (int *)realloc(node[node_on_road].Nodenum, (node[node_on_road].num + 1) * sizeof(int));
                    node[node_on_road].Nodenum[node[node_on_road].num] = interonroad[i].internumber[j];                               
                    node[node_on_road].Nodedis[node[node_on_road].num] = mathDistance(node[interonroad[i].internumber[j]].xycd[1], node[interonroad[i].internumber[j]].xycd[2], node[node_on_road].xycd[1], node[node_on_road].xycd[2]);                  
                    node[interonroad[i].internumber[j]].num++;                     //交差地点に対しても道の端の地点を登録
                    node[interonroad[i].internumber[j]].Nodedis = (double *)realloc(node[interonroad[i].internumber[j]].Nodedis, (node[interonroad[i].internumber[j]].num + 1) * sizeof(double));
                    node[interonroad[i].internumber[j]].Nodenum = (int *)realloc(node[interonroad[i].internumber[j]].Nodenum, (node[interonroad[i].internumber[j]].num + 1) * sizeof(int));
                    node[interonroad[i].internumber[j]].Nodenum[node[interonroad[i].internumber[j]].num] = node_on_road;
                    node[interonroad[i].internumber[j]].Nodedis[node[interonroad[i].internumber[j]].num] = node[node_on_road].Nodedis[node[node_on_road].num];
                }
                //交差地点の中で一番x座標が小さい地点と道の端の地点を接続
                else{
                    node[min].num++;
                    node[min].Nodedis = (double *)realloc(node[min].Nodedis, (node[min].num + 1) * sizeof(double));
                    node[min].Nodenum = (int *)realloc(node[min].Nodenum, (node[min].num + 1) * sizeof(int));
                    node[min].Nodenum[node[min].num] = interonroad[i].internumber[j];   //隣接地点として交差地点番号を登録
                    node[min].Nodedis[node[min].num] = mathDistance(node[interonroad[i].internumber[j]].xycd[1], node[interonroad[i].internumber[j]].xycd[2], node[min].xycd[1], node[min].xycd[2]);                   //地点同士の間の距離の計算

                    node[interonroad[i].internumber[j]].num++;                     //交差地点に対しても道の端の地点を登録
                    node[interonroad[i].internumber[j]].Nodedis = (double *)realloc(node[interonroad[i].internumber[j]].Nodedis, (node[interonroad[i].internumber[j]].num + 1) * sizeof(double));
                    node[interonroad[i].internumber[j]].Nodenum = (int *)realloc(node[interonroad[i].internumber[j]].Nodenum, (node[interonroad[i].internumber[j]].num + 1) * sizeof(int));
                    node[interonroad[i].internumber[j]].Nodenum[node[interonroad[i].internumber[j]].num] = min;
                    node[interonroad[i].internumber[j]].Nodedis[node[interonroad[i].internumber[j]].num] = node[min].Nodedis[node[min].num];
                }
            }
            if(j == interonroad[i].count){ 
                 //道上の与えられた地点と道の端を接続
                if(node_on_road != 0 && node[interonroad[i].internumber[j]].xycd[1] < node[node_on_road].xycd[1]){
                    node[max].num++;
                    node[max].Nodedis = (double *)realloc(node[max].Nodedis, (node[max].num + 1) * sizeof(double));
                    node[max].Nodenum = (int *)realloc(node[max].Nodenum, (node[max].num + 1) * sizeof(int));
                    node[max].Nodenum[node[max].num] = node_on_road;                               
                    node[max].Nodedis[node[max].num] = mathDistance(node[node_on_road].xycd[1], node[node_on_road].xycd[2], node[max].xycd[1], node[max].xycd[2]);
                    node[node_on_road].num++;
                    node[node_on_road].Nodedis = (double *)realloc(node[node_on_road].Nodedis, (node[node_on_road].num + 1) * sizeof(double));
                    node[node_on_road].Nodenum = (int *)realloc(node[node_on_road].Nodenum, (node[node_on_road].num + 1) * sizeof(int));
                    node[node_on_road].Nodenum[node[node_on_road].num] = max;                                  
                    node[node_on_road].Nodedis[node[node_on_road].num] = node[max].Nodedis[node[max].num];

                    node[node_on_road].num++;
                    node[node_on_road].Nodedis = (double *)realloc(node[node_on_road].Nodedis, (node[node_on_road].num + 1) * sizeof(double));
                    node[node_on_road].Nodenum = (int *)realloc(node[node_on_road].Nodenum, (node[node_on_road].num + 1) * sizeof(int));
                    node[node_on_road].Nodenum[node[node_on_road].num] = interonroad[i].internumber[j];                             
                    node[node_on_road].Nodedis[node[node_on_road].num] = mathDistance(node[interonroad[i].internumber[j]].xycd[1], node[interonroad[i].internumber[j]].xycd[2], node[node_on_road].xycd[1], node[node_on_road].xycd[2]);                  
                    node[interonroad[i].internumber[j]].num++;                     //交差地点に対しても道の端の地点を登録
                    node[interonroad[i].internumber[j]].Nodedis = (double *)realloc(node[interonroad[i].internumber[j]].Nodedis, (node[interonroad[i].internumber[j]].num + 1) * sizeof(double));
                    node[interonroad[i].internumber[j]].Nodenum = (int *)realloc(node[interonroad[i].internumber[j]].Nodenum, (node[interonroad[i].internumber[j]].num + 1) * sizeof(int));

                    node[interonroad[i].internumber[j]].Nodenum[node[interonroad[i].internumber[j]].num] = node_on_road;
                    node[interonroad[i].internumber[j]].Nodedis[node[interonroad[i].internumber[j]].num] = node[node_on_road].Nodedis[node[node_on_road].num];
                }
                //交差地点の中で一番x座標が大きい地点と道の端の地点を繋ぐ
                else{
                    node[max].num++;
                    node[max].Nodedis = (double *)realloc(node[max].Nodedis, (node[max].num + 1) * sizeof(double));
                    node[max].Nodenum = (int *)realloc(node[max].Nodenum, (node[max].num + 1) * sizeof(int));
                    node[max].Nodenum[node[max].num] = interonroad[i].internumber[j];
                    node[max].Nodedis[node[max].num] = mathDistance(node[interonroad[i].internumber[j]].xycd[1], node[interonroad[i].internumber[j]].xycd[2], node[max].xycd[1], node[max].xycd[2]);

                    node[interonroad[i].internumber[j]].num++;
                    node[interonroad[i].internumber[j]].Nodedis = (double *)realloc(node[interonroad[i].internumber[j]].Nodedis, (node[interonroad[i].internumber[j]].num + 1) * sizeof(double));
                    node[interonroad[i].internumber[j]].Nodenum = (int *)realloc(node[interonroad[i].internumber[j]].Nodenum, (node[interonroad[i].internumber[j]].num + 1) * sizeof(int));                   
                    node[interonroad[i].internumber[j]].Nodenum[node[interonroad[i].internumber[j]].num] = max;
                    node[interonroad[i].internumber[j]].Nodedis[node[interonroad[i].internumber[j]].num] = node[max].Nodedis[node[max].num];
                }
            }
            else{
                //j-->node_on_road-->j+1の順に接続
                if(node_on_road != 0 && node[interonroad[i].internumber[j]].xycd[1] < node[node_on_road].xycd[1] && node[interonroad[i].internumber[j + 1]].xycd[1] > node[node_on_road].xycd[1]){
                    node[node_on_road].num++;
                    node[node_on_road].Nodedis = (double *)realloc(node[node_on_road].Nodedis, (node[node_on_road].num + 1) * sizeof(double));
                    node[node_on_road].Nodenum = (int *)realloc(node[node_on_road].Nodenum, (node[node_on_road].num + 1) * sizeof(int));
                    node[node_on_road].Nodenum[node[node_on_road].num] = interonroad[i].internumber[j];                                
                    node[node_on_road].Nodedis[node[node_on_road].num] = mathDistance(node[interonroad[i].internumber[j]].xycd[1], node[interonroad[i].internumber[j]].xycd[2], node[node_on_road].xycd[1], node[node_on_road].xycd[2]);                  
                    node[interonroad[i].internumber[j]].num++;                     //交差地点に対しても道の端の地点を登録
                    node[interonroad[i].internumber[j]].Nodedis = (double *)realloc(node[interonroad[i].internumber[j]].Nodedis, (node[interonroad[i].internumber[j]].num + 1) * sizeof(double));
                    node[interonroad[i].internumber[j]].Nodenum = (int *)realloc(node[interonroad[i].internumber[j]].Nodenum, (node[interonroad[i].internumber[j]].num + 1) * sizeof(int));
                    node[interonroad[i].internumber[j]].Nodenum[node[interonroad[i].internumber[j]].num] = node_on_road;
                    node[interonroad[i].internumber[j]].Nodedis[node[interonroad[i].internumber[j]].num] = node[node_on_road].Nodedis[node[node_on_road].num];

                    node[node_on_road].num++;
                    node[node_on_road].Nodedis = (double *)realloc(node[node_on_road].Nodedis, (node[node_on_road].num + 1) * sizeof(double));
                    node[node_on_road].Nodenum = (int *)realloc(node[node_on_road].Nodenum, (node[node_on_road].num + 1) * sizeof(int));
                    node[node_on_road].Nodenum[node[node_on_road].num] = interonroad[i].internumber[j + 1];                                
                    node[node_on_road].Nodedis[node[node_on_road].num] = mathDistance(node[interonroad[i].internumber[j + 1]].xycd[1], node[interonroad[i].internumber[j + 1]].xycd[2], node[node_on_road].xycd[1], node[node_on_road].xycd[2]);                  
                    node[interonroad[i].internumber[j + 1]].num++;                     //交差地点に対しても道の端の地点を登録
                    node[interonroad[i].internumber[j + 1]].Nodedis = (double *)realloc(node[interonroad[i].internumber[j + 1]].Nodedis, (node[interonroad[i].internumber[j + 1]].num + 1) * sizeof(double));
                    node[interonroad[i].internumber[j + 1]].Nodenum = (int *)realloc(node[interonroad[i].internumber[j + 1]].Nodenum, (node[interonroad[i].internumber[j + 1]].num + 1) * sizeof(int));

                    node[interonroad[i].internumber[j + 1]].Nodenum[node[interonroad[i].internumber[j + 1]].num] = node_on_road;
                    node[interonroad[i].internumber[j + 1]].Nodedis[node[interonroad[i].internumber[j + 1]].num] = node[node_on_road].Nodedis[node[node_on_road].num];
                }
                //j-->j+1の順に接続
                else{
                    node[interonroad[i].internumber[j]].num++;
                    node[interonroad[i].internumber[j]].Nodedis = (double *)realloc(node[interonroad[i].internumber[j]].Nodedis, (node[interonroad[i].internumber[j]].num + 1) * sizeof(double));
                    node[interonroad[i].internumber[j]].Nodenum = (int *)realloc(node[interonroad[i].internumber[j]].Nodenum, (node[interonroad[i].internumber[j]].num + 1) * sizeof(int));
                    node[interonroad[i].internumber[j]].Nodenum[node[interonroad[i].internumber[j]].num] = interonroad[i].internumber[j + 1];
                    node[interonroad[i].internumber[j]].Nodedis[node[interonroad[i].internumber[j]].num] = mathDistance(node[interonroad[i].internumber[j]].xycd[1], node[interonroad[i].internumber[j]].xycd[2], node[interonroad[i].internumber[j + 1]].xycd[1], node[interonroad[i].internumber[j + 1]].xycd[2]);

                    node[interonroad[i].internumber[j + 1]].num++;
                    node[interonroad[i].internumber[j + 1]].Nodedis = (double *)realloc(node[interonroad[i].internumber[j + 1]].Nodedis, (node[interonroad[i].internumber[j + 1]].num + 1) * sizeof(double));
                    node[interonroad[i].internumber[j + 1]].Nodenum = (int *)realloc(node[interonroad[i].internumber[j + 1]].Nodenum, (node[interonroad[i].internumber[j + 1]].num + 1) * sizeof(int));             
                    node[interonroad[i].internumber[j + 1]].Nodenum[node[interonroad[i].internumber[j + 1]].num] = interonroad[i].internumber[j];
                    node[interonroad[i].internumber[j + 1]].Nodedis[node[interonroad[i].internumber[j + 1]].num] = node[interonroad[i].internumber[j]].Nodedis[node[interonroad[i].internumber[j]].num];
                }
            }
        }
        if(node_on_road != 0){
            interonroad[i].count++;
            interonroad[i].internumber = (int *)realloc(interonroad[i].internumber, (interonroad[i].count + 1) * sizeof(int));
            interonroad[i].internumber[interonroad[i].count] = node_on_road;
        }
    }
    
    for(int i = 1; i <= info.M; i++){                                    //道上に交差地点のない道番号iを構成する2地点を隣接するNodeとして登録
        if(interonroad[i].count == 0){
            node[info.road[i][1]].num++;                                     //隣接数+1
                                                                        //reallocで隣接が増えた分配列を確保
            node[info.road[i][1]].Nodedis = (double *)realloc(node[info.road[i][1]].Nodedis, (node[info.road[i][1]].num + 1) * sizeof(double));
            node[info.road[i][1]].Nodenum = (int *)realloc(node[info.road[i][1]].Nodenum, (node[info.road[i][1]].num + 1) * sizeof(int));
            node[info.road[i][1]].Nodenum[node[info.road[i][1]].num] = info.road[i][2];//隣接する地点番号を入力

            node[info.road[i][2]].num++;                                     //もう片方の地点でも同じ処理
            node[info.road[i][2]].Nodedis = (double *)realloc(node[info.road[i][2]].Nodedis, (node[info.road[i][2]].num + 1) * sizeof(double));
            node[info.road[i][2]].Nodenum = (int *)realloc(node[info.road[i][2]].Nodenum, (node[info.road[i][2]].num + 1) * sizeof(int));
            node[info.road[i][2]].Nodenum[node[info.road[i][2]].num] = info.road[i][1];
            node[info.road[i][1]].Nodedis[node[info.road[i][1]].num] = node[info.road[i][2]].Nodedis[node[info.road[i][2]].num] = mathDistance(node[info.road[i][1]].xycd[1], node[info.road[i][1]].xycd[2], node[info.road[i][2]].xycd[1], node[info.road[i][2]].xycd[2]);
        }
    }

    copynode = (Node *)malloc((info.N + info.inum + 1) * sizeof(Node));

    for(int i = 0; i <= (info.N + info.inum); i++){
        copynode[i].Nodedis = (double *)malloc((node[i].num + 1) * sizeof(double));
    }
    
    for(int i = 1; i <= (info.N + info.inum); i++){       //コピーの値をセット
        copynode[i].cost = DBL_MAX;
        copynode[i].visit = 0;
        for(int j = 1; j <= node[i].num; j++){
            copynode[i].Nodedis[j] = node[i].Nodedis[j];
        }
    }

    if(info.Q != 0) printf("-準備完了\n");
    if(info.Q != 0) printf("-重み付きグラフを用いた最短距離計算を開始\n");

    for(int i = 1; i <= info.Q; i++){
        fprintf(f, "--------------------------\n");
        printf("--------------------------\n");
        preDijkstra(i);
    }

    if(info.Q != 0) fprintf(f, "--------------------------\n");
    if(info.Q != 0) printf("--------------------------\n");
    if(info.Q != 0) printf("-計算完了\n");

    for(int i = 0; i <= (info.N + info.inum); i++) free(copynode[i].Nodedis);
    free(copynode);

    return;
}

double mathDistance(double x_1, double y_1, double x_2, double y_2){
    double x, y;
    x = (x_1 - x_2) * (x_1 - x_2);
    y = (y_1 - y_2) * (y_1 - y_2);
    return sqrt(x + y);
}

void preDijkstra(int q_num){
    int start, end;                                     //重み付きグラフの始点start, 終点end
    char sd[10];                                         //sとdが変更されないようにする用
    
    for(int l = 1; l <= info.N + info.inum; l++){
        node[l].cost = copynode[l].cost;
        node[l].visit = copynode[l].visit;
    }
    
    if(info.s[q_num][0] == 'C'){                        //始点を決めそのコストを0にしておく
        for(int i = 1; i < 10; i++){                     //一文字ずらして数字だけにする
            sd[i - 1] = info.s[q_num][i];
        }
        sd[9] = '\0';
        start = atoi(sd);
        fprintf(f, "%d: C%d -> ", q_num, start);
        printf("%d: C%d -> ", q_num, start);
        if(start > info.inum){                          //始点が存在しなければ終了
            fprintf(f, "\n");
            printf("\n");
            soutput(0, 0, '\0');
            return;
        }
        start += info.N;

        node[start].cost = 0;
        copynode[start].cost = 0;
    }
    else{
        start = atoi(info.s[q_num]);
        fprintf(f, "%d: %d -> ", q_num, start);
        printf("%d: %d -> ", q_num, start);
        if(start > info.N){                     //始点が存在しなければ終了  
            fprintf(f, "\n");
            printf("\n");
            soutput(0, 0, '\0');
            return;
        }

        node[start].cost = 0;
        copynode[start].cost = 0;
    }

    if(info.d[q_num][0] == 'C'){                     //終点を決める
        for(int i = 1; i < 10; i++){
            sd[i - 1] = info.d[q_num][i];
        }
        sd[9] = '\0';
        end = atoi(sd);
        fprintf(f, "C%d\n", end);
        printf("C%d\n", end);
        if(end > info.inum){                         //終点が存在しなければ終了
            soutput(0, 0, '\0');
            return;
        }
        end += info.N;
    }
    else{
        end = atoi(info.d[q_num]);
        fprintf(f, "%d\n", end);
        printf("%d\n", end);
        if(end > info.N){                            //終点が存在しなければ終了
            soutput(0, 0, '\0');
            return;
        }
    }

    YenKSP(start, end, q_num);
    
    return;
}

void Dijkstra(){
    int count = 0;
    double ccost = 0;
    int minnode;                                                    //最小のコストを持つ地点を入れる

    while(count != (info.N + info.inum)){
        ccost = DBL_MAX;
        for(int i = 1; i <= (info.N + info.inum); i++){             //まだ訪れていない地点のうち、最小のコストを持つ地点を見つける
            if(ccost > node[i].cost && node[i].visit == 0 && node[i].delete == 0){
                minnode = i;
                ccost = node[i].cost;
            }
        }
        if(ccost == DBL_MAX) break;                                 //訪れていない地点がなくなったら終了

        node[minnode].visit = 1;                                    //訪問済みに変更
        for(int i = 1; i <= node[minnode].num; i++){                //隣接先のコストより、自身のコスト+隣接先との距離が小さかった場合その値を隣接先のコストに代入する
            if(node[minnode].Nodedis[i] == DBL_MAX) continue;
            if((node[minnode].cost + node[minnode].Nodedis[i]) < node[node[minnode].Nodenum[i]].cost && node[node[minnode].Nodenum[i]].delete == 0){
                node[node[minnode].Nodenum[i]].cost = (node[minnode].cost + node[minnode].Nodedis[i]);
                node[node[minnode].Nodenum[i]].prev = minnode;   //どこからきたのかを記録
            }
        }
        count++;
    }
    return;
}

void soutput(int check, double cost, char *vialine){
    if(check == 0){
        fprintf(f, "   NA\n");
        printf("   NA\n");
    }
    else{
        if(cost < 10){
            fprintf(f," %.5f\n", cost);
            printf(" %.5f\n", cost);
        }
        else if(cost < 100){
            fprintf(f, " %.4f\n", cost);
            printf(" %.4f\n", cost);
        }
        else if(cost < 1000){
            fprintf(f, " %.3f\n", cost);
            printf(" %.3f\n", cost);
        }
        else if(cost < 10000){
            fprintf(f, " %.2f\n", cost);
            printf(" %.2f\n", cost);
        }
        else if(cost < 100000){
            fprintf(f, " %.1f\n", cost);
            printf(" %.1f\n", cost);
        }
        else{
            fprintf(f, " %f\n", cost);
            printf(" %f\n", cost);
        }
        
        fprintf(f, "         %s\n", vialine);
        printf("         %s\n", vialine);
    }
    return;
}

void inversionint(int length, int *renum, int *oldnum){

    for(int i = 0; i < length; i++){
        renum[i] = oldnum[length - 1 - i];
    }

    return;
}

void makevia(int end, int savecount, char **viaroad, int **int_via_road, int *len_int_list, int *len){
    int count = 0, cost, length;        //経由地点の数
    int *via_order;                     //経由地点を順番に入れる,それが交差か与か
    int *inv_via_order;                 //並び変えた後の配列
    int *prev_save;
    char inttochar[12];

    via_order = (int *)malloc(sizeof(int));
    prev_save = (int *)malloc(sizeof(int));

    cost = node[end].cost;
    while(cost != 0){               //終点から始点に向かって逆順に経由地を取得
        count++;
        via_order = (int *)realloc(via_order, count * sizeof(int));
        via_order[count - 1] = end;
        prev_save = (int *)realloc(prev_save, count * sizeof(int));
        prev_save[count - 1] = end;

        cost = node[end].cost;
        end = node[end].prev;
    }
    len_int_list[savecount] = count;
                                    //経由地の順番を始点から終点に並べ替える
    inv_via_order = (int *)malloc(count * sizeof(int));
    inversionint(count, inv_via_order, via_order);
    int_via_road[savecount] = (int *)realloc(int_via_road[savecount], count * sizeof(int));
    inversionint(count, int_via_road[savecount], prev_save);
                                    //結果の文字列を作成する
    free(viaroad[savecount]);
    viaroad[savecount] = (char *)malloc(64 * sizeof(char));
    viaroad[savecount][0] = '\0';
    length = 0;

    for(int i = 0; i < count; i++){
        if(inv_via_order[i] > info.N){      //info.Nより大きければ交差地点なのでCを追加
            length += 1;
            viaroad[savecount] = (char *)realloc(viaroad[savecount], (length + 1) * sizeof(char));
            strcat(viaroad[savecount], "C");
            inv_via_order[i] -= info.N;     //info.N + nの交差地点をnとする
        }
        snprintf(inttochar, 11, "%d", inv_via_order[i]);
        if(inv_via_order[i] > 99999999) length += 10;
        else if(inv_via_order[i] > 9999999) length += 9;
        else if(inv_via_order[i] > 999999) length += 8;
        else if(inv_via_order[i] > 99999) length += 7;
        else if(inv_via_order[i] > 9999) length += 6;
        else if(inv_via_order[i] > 999) length += 5;
        else if(inv_via_order[i] > 99) length += 4;
        else if(inv_via_order[i] > 9) length += 3;
        else length += 2;
        viaroad[savecount] = (char *)realloc(viaroad[savecount], (length + 1) * sizeof(char));
        strcat(viaroad[savecount], inttochar);
        strcat(viaroad[savecount], " ");
    }
    len[savecount] = length;

    free(via_order);
    free(inv_via_order);
    return;
}

void YenKSP(int start, int end, int q_num){
    int squrNode, pathcheck, maxc;
    int *rootPath;
    double rootLength = 0, max;
    //第k短路を求める用の変数や配列, A:最終的な結果を保存する, B:最短路の候補を保存する
    double *Dmin;                           //A配列: k番目までの最短距離を保存する
    char **viaroad;                         //A配列: 第k短路の道順(例: "C1 C2 2 C4")を保存する
    int **int_viaroad;                      //A配列: 第k短路の道順をcharに変えない状態で保存する
    char **via_list;                        //B配列: 最短路の候補の道順を保存する
    int **int_via_list;                     //B配列: 最短距離の道順を数値で保存しておく
    double *Dmin_list;                      //B配列: 最短路の候補の距離を保存する
    int **len_int_list;                     //なん個経由地点があるか、[0]がA配列、[1]がB配列
    int **len;                              //char配列の長さを保存, [0]がviaroad, [1]がvia_list

    rootPath = (int *)malloc(2 * sizeof(int));
    Dmin = (double *)malloc((info.k[q_num] + 1) * sizeof(double)); 
    viaroad = (char **)malloc((info.k[q_num] + 1) * sizeof(char *)); 
    int_viaroad = (int **)malloc((info.k[q_num] + 1) * sizeof(int *));
    via_list = (char **)malloc((info.k[q_num] + 1) * sizeof(char *)); 
    Dmin_list = (double *)malloc((info.k[q_num] + 1) * sizeof(double)); 
    int_via_list = (int **)malloc((info.k[q_num] + 1) * sizeof(int *)); 
    len_int_list = (int **)malloc(2 * sizeof(int *));
    len = (int **)malloc(2 * sizeof(int *));

    for(int i = 0; i <= info.k[q_num]; i++){
        Dmin[i] = DBL_MAX;
        viaroad[i] = (char *)malloc(1000000000 * sizeof(char));
        int_viaroad[i] = (int *)malloc(1000000000 * sizeof(int));
        via_list[i] = (char *)malloc(1000000000 * sizeof(char)); 
        Dmin_list[i] = DBL_MAX; 
        int_via_list[i] = (int *)malloc(100000000 * sizeof(int));  
    }
    for(int i = 0; i < 2; i++){
        len_int_list[i] = (int *)malloc((info.k[q_num] + 1) * sizeof(int));
        len[i] = (int *)malloc((info.k[q_num] + 1) * sizeof(int));
    }

    Dijkstra();                                         //第1短路
    
    if(node[end].cost == DBL_MAX){                      //終点までの道が存在しなければ終了
        soutput(0, 0, '\0');
        free(rootPath);
        free(Dmin);
        free(Dmin_list);
        for(int i = 0; i <= info.k[q_num]; i++){
            free(viaroad[i]);
            free(via_list[i]); 
            free(int_via_list[i]); 
        }
        free(viaroad);
        free(via_list); 
        free(int_via_list); 
        for(int i = 0; i < 2; i++) free(len_int_list[i]);
        free(len_int_list);
        return;
    }

    Dmin[1] = node[end].cost;
    makevia(end, 1, viaroad, int_viaroad, len_int_list[0], len[0]);
    fprintf(f, "    1SP:");
    printf("    1SP:");
    soutput(1, Dmin[1], viaroad[1]);

    for(int i = 2; i <= info.k[q_num]; i++){
        for(int j = 1; j < len_int_list[0][i - 1]; j++){
            for(int l = 1; l <= info.N + info.inum; l++){
                node[l].cost = copynode[l].cost;
                node[l].visit = copynode[l].visit;
            }
            squrNode = int_viaroad[i - 1][j - 1];                              //squrNodeとしてA[k]のi番目のnodeを記録
            rootPath = (int *)realloc(rootPath, j * sizeof(int));
            rootLength = 0;
            for(int l = 0; l < j; l++) {
                rootPath[l] = int_viaroad[i - 1][l];                            //rootPathとして始点からsqurNodeまでの道順を記録
                if(l + 1 != j){
                    node[int_viaroad[i - 1][l + 1]].prev = rootPath[l];
                    for(int m = 1; m <= node[rootPath[l]].num; m++){            //squrNodeまでの最短距離を記録
                        if(node[rootPath[l]].Nodenum[m] == int_viaroad[i - 1][l + 1]) rootLength += node[rootPath[l]].Nodedis[m];
                    }
                    node[int_viaroad[i - 1][l + 1]].cost = rootLength;
                }
            }
            for(int l = 1; l < i; l++){                                         //Aに入ってるすべてのルートにおいて、rootPathがおなじならその一つ先を無限にする
                pathcheck = 1;
                for(int m = 0; m < j; m++){
                    if(rootPath[m] != int_viaroad[l][m]) pathcheck = 0;
                }
                if(pathcheck == 1){
                    for(int m = 1; m <= node[squrNode].num; m++){
                        if(node[squrNode].Nodenum[m] == int_viaroad[l][j]) node[squrNode].Nodedis[m] = DBL_MAX;
                    }
                    for(int m = 1; m <= node[int_viaroad[l][j]].num; m++){
                        if(node[int_viaroad[l][j]].Nodenum[m] == squrNode) node[int_viaroad[l][j]].Nodedis[m] = DBL_MAX;
                    }
                }
            }
            for(int l = 0; l < j - 1; l++){
                node[rootPath[l]].delete = 1;                                   //rootPathに含まれるnode(squrNode以外)をグラフから削除
            }
            
            Dijkstra();                                                         //squrNode -> endのダイクストラ法
            
            max = node[end].cost;
            maxc = -1;
            for(int l = 1; l <= info.k[q_num]; l++){
                if(max < Dmin_list[l]){
                    max = Dmin_list[l];
                    maxc = l;
                }
            }

            if(maxc != -1){
                Dmin_list[maxc] = node[end].cost;
                makevia(end, maxc, via_list, int_via_list, len_int_list[1], len[1]);
            }

            for(int l = 0; l < j - 1; l++){
                node[rootPath[l]].delete = 0;                                   //rootPathに含まれるnode(squrNode以外)をグラフから復活
            }
            for(int l = 0; l < i; l++){                                         //無限にした辺を復活
                for(int m = 1; m <= node[squrNode].num; m++){
                    if(node[squrNode].Nodenum[m] == int_viaroad[l][j]) node[squrNode].Nodedis[m] = copynode[squrNode].Nodedis[m];
                }
                for(int m = 1; m <= node[int_viaroad[l][j + 1]].num; m++){
                    if(node[int_viaroad[l][j]].Nodenum[m] == squrNode) node[int_viaroad[l][j]].Nodedis[m] = copynode[int_viaroad[l][j]].Nodedis[m];
                }
            }
        }
        max = DBL_MAX;
        maxc = -1;
        for(int l = 1; l < info.k[q_num]; l++){
            for(int m = 1; m < i; m++){
                if(Dmin[m] == Dmin_list[l]){
                    Dmin_list[l] = DBL_MAX;
                }
            }
            if(max > Dmin_list[l]){
                max = Dmin_list[l];
                maxc = l;
            }
        }
        if(maxc == -1) break;

        viaroad[i] = (char *)realloc(viaroad[i], (len[1][maxc] + 2) * sizeof(char));
        int_viaroad[i] = (int *)realloc(int_viaroad[i], (len_int_list[1][maxc] + 2) * sizeof(int));
        

        strcpy(viaroad[i], via_list[maxc]);         //B内で一番短いpathをA[k+1]に入れる
        for(int j = 0; j < len_int_list[1][maxc]; j++){
            int_viaroad[i][j] = int_via_list[maxc][j];
        }
        len_int_list[0][i] = len_int_list[1][maxc];
        Dmin[i] = Dmin_list[maxc];
        Dmin_list[maxc] = DBL_MAX;                  //取り出したBを削除

        fprintf(f, "    %dSP:", i);
        printf("    %dSP:", i);
        soutput(1, Dmin[i], viaroad[i]);
    }

    copynode[start].cost = DBL_MAX;
    for(int i = 1; i <= info.N + info.inum; i++){
        for(int j = 1; j <= node[i].num; j++){
            node[i].Nodedis[j] = copynode[i].Nodedis[j];
        }
    }
    for(int i = 0; i <= info.k[q_num]; i++){
        free(viaroad[i]);
        free(int_viaroad[i]);
        free(via_list[i]); 
        free(int_via_list[i]);  
    }
    for(int i = 0; i < 2; i++){
        free(len_int_list[i]);
        free(len[i]);
    }
    free(Dmin);
    free(Dmin_list);
    free(viaroad);
    free(via_list);
    free(int_viaroad);
    free(int_via_list);
    free(len_int_list);
    free(len);
    free(rootPath);
    return;
}