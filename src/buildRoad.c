/*buildRoad.c*/

#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include "../include/main.h"
#include "../include/buildRoad.h"
#include "../include/sroad.h"
#include "../include/FM.h"

double innerP(double, double, double, double);
void boutput(double, double, int);

extern Node *node, *addnode;
extern Information info;
extern Interonroad *interonroad;
extern FILE *f;

/*
追加する頂点をP, 辺Mの頂点をA,Bとする
内積AP・AB < 0 -> APが最短
内積BP・BA < 0 -> BPが最短
そうでない場合　-> その辺との垂線が最短

すべての辺に対して以上の操作を行う
最短の距離とその点のみ記録する
チェックが終わったらnodeに追加地点とそれと辺の接続地点を追加
接続地点がすでに存在する地点なら追加しない
*/
void buildRoad(){
    double a, b, c;                                     //ax + by + c = 0
    double x1, y1, x2, y2, px, py;                      //道を構成する地点1,地点2,追加地点
    double v[4][2];                                     //ベクトル用
    double dis, mindis, minx, miny, x, y;               //最小の距離とその交差地点
    int check = 0, num, rnum;                           //接続先が与えられた地点なら0それ以外なら1, 接続する既存の地点num, 接続する交差地点の存在する道番号 
    double minintx, mininty, maxintx, maxinty;
    int minnode, maxnode;

    fprintf(f, "-追加地点接続時の交差地点を出力\n--------------------------\n");
    printf("-追加地点を道路網に接続\n");
    printf("-接続時の交差地点を出力\n");
    printf("--------------------------\n");

    reaNode(info.N + info.inum, info.P);
    info.Pinum = 0;

    for(int i = 1; i <= info.P; i++){                   //追加地点の数分ループ
        mindis = DBL_MAX;
        px = addnode[i].xycd[1];
        py = addnode[i].xycd[2];
        for(int j = 1; j <= info.M; j++){               //道の数分ループ
            x1 = node[info.road[j][1]].xycd[1];
            y1 = node[info.road[j][1]].xycd[2];
            x2 = node[info.road[j][2]].xycd[1];
            y2 = node[info.road[j][2]].xycd[2];

            v[0][0] = px - x1;  //AP
            v[0][1] = py - y1;  
            v[1][0] = x2 - x1;  //AB
            v[1][1] = y2 - y1;
            v[2][0] = px - x2;  //BP
            v[2][1] = py - y2;
            v[3][0] = x1 - x2;  //BA
            v[3][1] = y1 - y2;

            if(innerP(v[0][0], v[0][1], v[1][0], v[1][1]) < 0){
                dis = mathDistance(x1, y1, px, py);
                if(mindis > dis){
                    mindis = dis;
                    minx = x1;
                    miny = y1;
                    check = 0;
                    num = info.road[j][1];
                }
            }
            else if(innerP(v[2][0], v[2][1], v[3][0], v[3][1]) < 0){
                dis = mathDistance(x2, y2, px, py);
                if(mindis > dis){
                    mindis = dis;
                    minx = x2;
                    miny = y2;
                    check = 0;
                    num = info.road[j][2];
                }
            }
            else{
                a = (y2 - y1) / (x2 - x1);                  //道の傾きを求める
                b = 1;
                c = (-1 * a * x1) + y1;
                a *= -1;
                c *= -1;

                x = (b * b * px) - (a * b * py) - (a * c);
                x /= (a * a) + (b * b);

                y = (-1 * a * b * px) + (a * a * py) - (b * c);
                y /= (a * a) + (b * b);

                dis = mathDistance(px, py, x, y);

                if(mindis > dis){
                    mindis = dis;
                    minx = x;
                    miny = y;
                    check = 1;
                    rnum = j;
                }
            }
        }

        if(check == 0){                                 //既存の地点と接続する場合
            node[info.N + info.inum + i].xycd[1] = px;  //追加地点をnodeに入れる
            node[info.N + info.inum + i].xycd[2] = py;
            node[info.N + info.inum + i].num++;
            node[info.N + info.inum + i].Nodenum[node[info.N + info.inum + i].num] = num;
            node[info.N + info.inum + i].Nodedis[node[info.N + info.inum + i].num] = mindis;

            node[num].num++;                            //接続される既存の地点側に追加地点を追加
            node[num].Nodedis = (double *)realloc(node[num].Nodedis, (node[num].num + 1) * sizeof(double));
            node[num].Nodenum = (int *)realloc(node[num].Nodenum, (node[num].num + 1) * sizeof(int));
            node[num].Nodenum[node[num].num] = info.N + info.inum + i;
            node[num].Nodedis[node[num].num] = mindis;

            info.M++;                                   //新しく作成した道を追加
            info.road = (int **)realloc(info.road, (info.M + 1) * sizeof(int *));
            info.road[info.M] = (int *)malloc(3 * sizeof(int));
            info.road[info.M][1] = info.N + info.inum + i;
            info.road[info.M][2] = num;
            interonroad = (Interonroad *)realloc(interonroad, (info.M + 1) * sizeof(Interonroad));
            interonroad[info.M].count = 0;
            interonroad[info.M].internumber = (int *)malloc(2 * sizeof(int));

            boutput(minx, miny, i);
        }
        else{
            reaNode(info.N + info.inum + info.P + info.Pinum, 1);
            info.Pinum++;
            node[info.N + info.inum + i].xycd[1] = px;  //追加地点をnodeに入れる
            node[info.N + info.inum + i].xycd[2] = py;
            node[info.N + info.inum + i].num++;
            node[info.N + info.inum + i].Nodenum[node[info.N + info.inum + i].num] = info.N + info.inum + info.P + info.Pinum;
            node[info.N + info.inum + i].Nodedis[node[info.N + info.inum + i].num] = mindis;
                                                        //交差地点側にも追加地点を接続
            node[info.N + info.inum + info.P + info.Pinum].xycd[1] = minx;
            node[info.N + info.inum + info.P + info.Pinum].xycd[2] = miny;
            node[info.N + info.inum + info.P + info.Pinum].num++;
            node[info.N + info.inum + info.P + info.Pinum].Nodenum[node[info.N + info.inum + info.P + info.Pinum].num] = info.N + info.inum + i;
            node[info.N + info.inum + info.P + info.Pinum].Nodedis[node[info.N + info.inum + info.P + info.Pinum].num] = mindis;
                                                        //道上の地点と交差地点を接続する
            minintx = 0;
            mininty = 0;
            minnode = -1;
            maxnode = -1;
            for(int j = 1; j <= interonroad[rnum].count; j++){
                                                        //交差地点の左右に接続する地点を探す minnode--交差地点--maxnode
                if(minx > node[interonroad[rnum].internumber[j]].xycd[1] && minintx < node[interonroad[rnum].internumber[j]].xycd[1]){
                    minintx = node[interonroad[rnum].internumber[j]].xycd[1];
                    mininty = node[interonroad[rnum].internumber[j]].xycd[2];
                    minnode = interonroad[rnum].internumber[j];
                }
                else if(minx > node[interonroad[rnum].internumber[j]].xycd[1] && minintx == node[interonroad[rnum].internumber[j]].xycd[1] && mininty < node[interonroad[rnum].internumber[j]].xycd[2]){
                    minintx = node[interonroad[rnum].internumber[j]].xycd[1];
                    mininty = node[interonroad[rnum].internumber[j]].xycd[2];
                    minnode = interonroad[rnum].internumber[j];
                }
            }
            if(minnode == -1){
                if(node[info.road[rnum][1]].xycd[1] < node[info.road[rnum][2]].xycd[1]){
                    minnode = info.road[rnum][1];     
                }
                else if(node[info.road[rnum][1]].xycd[1] == node[info.road[rnum][2]].xycd[1] && node[info.road[rnum][1]].xycd[2] < node[info.road[rnum][2]].xycd[2]){
                    minnode = info.road[rnum][1];
                }
                else{
                    minnode = info.road[rnum][2];
                }
            }
            for(int j = 1; j <= node[minnode].num; j++){
                for(int l = 1; l <= interonroad[rnum].count; l++){
                    if(interonroad[rnum].internumber[l] == node[minnode].Nodenum[j]){
                        maxnode = node[minnode].Nodenum[j];
                    }
                }
            }

            for(int j = 1; j <= node[minnode].num; j++){
                if(node[minnode].Nodenum[j] == maxnode){
                    node[minnode].Nodenum[j] = info.N + info.inum + info.P + info.Pinum;
                    node[minnode].Nodedis[j] = mathDistance(minx, miny, node[minnode].xycd[1], node[minnode].xycd[2]);

                    node[info.N + info.inum + info.P + info.Pinum].num++;
                    node[info.N + info.inum + info.P + info.Pinum].Nodenum = (int *)realloc(node[info.N + info.inum + info.P + info.Pinum].Nodenum, (node[info.N + info.inum + info.P + info.Pinum].num + 1) * sizeof(int));
                    node[info.N + info.inum + info.P + info.Pinum].Nodedis = (double *)realloc(node[info.N + info.inum + info.P + info.Pinum].Nodedis, (node[info.N + info.inum + info.P + info.Pinum].num + 1) * sizeof(double));
                    node[info.N + info.inum + info.P + info.Pinum].Nodenum[node[info.N + info.inum + info.P + info.Pinum].num] = minnode;
                    node[info.N + info.inum + info.P + info.Pinum].Nodedis[node[info.N + info.inum + info.P + info.Pinum].num] = node[minnode].Nodedis[j];
                }
            }
            for(int j = 1; j <= node[maxnode].num; j++){
                if(node[maxnode].Nodenum[j] == minnode){
                    node[maxnode].Nodenum[j] = info.N + info.inum + info.P + info.Pinum;
                    node[maxnode].Nodedis[j] = mathDistance(minx, miny, node[maxnode].xycd[1], node[maxnode].xycd[2]);

                    node[info.N + info.inum + info.P + info.Pinum].num++;
                    node[info.N + info.inum + info.P + info.Pinum].Nodenum = (int *)realloc(node[info.N + info.inum + info.P + info.Pinum].Nodenum, (node[info.N + info.inum + info.P + info.Pinum].num + 1) * sizeof(int));
                    node[info.N + info.inum + info.P + info.Pinum].Nodedis = (double *)realloc(node[info.N + info.inum + info.P + info.Pinum].Nodedis, (node[info.N + info.inum + info.P + info.Pinum].num + 1) * sizeof(double));
                    node[info.N + info.inum + info.P + info.Pinum].Nodenum[node[info.N + info.inum + info.P + info.Pinum].num] = maxnode;
                    node[info.N + info.inum + info.P + info.Pinum].Nodedis[node[info.N + info.inum + info.P + info.Pinum].num] = node[maxnode].Nodedis[j];
                }
            }
            info.M++;                                   //新しく作成した道を追加
            info.road = (int **)realloc(info.road, (info.M + 1) * sizeof(int *));
            info.road[info.M] = (int *)malloc(3 * sizeof(int));
            info.road[info.M][1] = info.N + info.inum + info.P + info.Pinum;
            info.road[info.M][2] = info.N + info.inum + i;
            interonroad = (Interonroad *)realloc(interonroad, (info.M + 1) * sizeof(Interonroad));
            interonroad[info.M].count = 0;
            interonroad[info.M].internumber = (int *)malloc(2 * sizeof(int));
            boutput(minx, miny, i);
        }
    }

    fprintf(f, "--------------------------\n");
    printf("--------------------------\n");
    printf("-接続完了\n");

    for(int i = 0; i <= info.M; i++){
        free(interonroad[i].internumber);
    }
    free(interonroad);

    return;

}

double innerP(double x1, double y1, double x2, double y2){
    return (x1 * x2) + (y1 * y2);
}

void boutput(double A, double B, int i){
    fprintf(f, "%d: %.5f %.5f\n", i, A, B);
    printf("%d: %.5f %.5f\n", i, A, B);
    return;
}
