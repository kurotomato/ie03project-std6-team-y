/*IPDAlg.c*/

#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include "../include/main.h"
#include "../include/IPDAlg.h"
#include "../include/FM.h"

double mathS(double *, double *);                           //sを計算
double mathT(double *, double *);                           //tを計算
void mergeSort(int, int, IPcheck *);                        //マージソート
void merge(int, int, int, IPcheck *);                       //マージソート
void output(int, IPcheck *);                                //結果の表示
void saveInternode(IPcheck *);                              //得た交差地点の情報をinternodeに保存する

extern Node *node;
extern Information info;
extern FILE *f;

void IPDAlg(){
    int count = 0;                  //交差点数のカウント
    double x[5], y[5];              //交差地点検出道のx,y座標
    double s, t;                    //交差地点検出に使うパラメーターs, t
    IPcheck *ipcheck = NULL;        //交差点情報を一時保存

    printf("--------------------------\n");
    printf("-交差地点の検出を開始\n");

    ipcheck = (IPcheck *)malloc(sizeof(IPcheck));

    for(int i = 1; i < info.M; i++){         //検出開始

        x[1] = node[info.road[i][1]].xycd[1];       //一つ目の道を構成する地点のx,y座標を入力
        y[1] = node[info.road[i][1]].xycd[2];

        x[2] = node[info.road[i][2]].xycd[1];
        y[2] = node[info.road[i][2]].xycd[2];

        for(int j = i + 1; j <= info.M; j++){

            x[3] = node[info.road[j][1]].xycd[1];  //二つ目の道を構成する地点のx,y座標を入力
            y[3] = node[info.road[j][1]].xycd[2];

            x[4] = node[info.road[j][2]].xycd[1];
            y[4] = node[info.road[j][2]].xycd[2];

            s = mathS(x, y);

            if(s > 0 && s < 1){         //0 < s < 1
                t = mathT(x, y);

                if(t > 0 && t < 1){     //0 < t < 1
                    count++;
                                        //ipcheckの長さを1増やす
                    ipcheck = (IPcheck *)realloc(ipcheck, (count + 1) * sizeof(IPcheck)); 

                                        //計算結果とこの交差地点がどの道の上に存在するかを保存
                    ipcheck[count].interX = (x[1] + ((x[2] - x[1]) * s));
                    ipcheck[count].interY = (y[1] + ((y[2] - y[1]) * s));
                    ipcheck[count].pointnum_1 = i;
                    ipcheck[count].pointnum_2 = j; 

                }
            }  
        }
    }

    mergeSort(0, count, ipcheck);        //x座標の小さい順にマージソート

    output(count, ipcheck);
    
    printf("-検出完了\n");

    info.inum = count;               //交差地点の数をinumに保存

    saveInternode(ipcheck);

    free(ipcheck);

    return;
}

double mathS(double *x, double *y){
    double nume, deno, ans;

    nume = ((x[3] - x[1]) * (y[4] - y[3]) - ((x[4] - x[3]) * (y[3] - y[1])));
    deno = ((x[2] - x[1]) * (y[4] - y[3]) - ((x[4] - x[3]) * (y[2] - y[1])));

    ans = nume / deno;

    return ans;
}

double mathT(double *x, double *y){
    double nume, deno, ans;

    nume = ((x[1] - x[3]) * (y[2] - y[1]) - ((x[2] - x[1]) * (y[1] - y[3])));
    deno = ((x[4] - x[3]) * (y[2] - y[1]) - ((x[2] - x[1]) * (y[4] - y[3])));

    ans = nume / deno;

    return ans;
}

void mergeSort(int left, int right, IPcheck *ipcheck){
    int mid;
    if(left + 1 < right){
        mid = (left + right) / 2;
        mergeSort(left, mid, ipcheck);
        mergeSort(mid, right, ipcheck);
        merge(left, mid, right, ipcheck);
    }

    return;
}

void merge(int left, int mid, int right, IPcheck *ipcheck){
    int n1, n2, ri = 0, li = 0;
    IPcheck *l, *r; 

    n1 = mid - left;
    n2 = right - mid;

    l = (IPcheck *)malloc((n1 + 1) * sizeof(IPcheck));
    r = (IPcheck *)malloc((n2 + 1) * sizeof(IPcheck));

    for(int i = 0; i < n1; i++){
        l[i] = ipcheck[left + i + 1];
    }

    for(int i = 0; i < n2; i++){
        r[i] = ipcheck[mid + i + 1];
    }

    l[n1].interX = l[n1].interY = r[n2].interX = r[n2].interY = DBL_MAX;

    for(int i = (left + 1); i <= right; i++){
        if(l[li].interX < r[ri].interX){
            ipcheck[i] = l[li];
            li++;
        }
        else if(l[li].interX == r[ri].interX){
            if(l[li].interY <= r[ri].interY){
                ipcheck[i] = l[li];
                li++;
            }
        }
        else{
            ipcheck[i] = r[ri];
            ri++;
        }
    }

    free(l);
    free(r);

    return;
    
}

void output(int count, IPcheck *ipcheck){
    fprintf(f, "交差地点一覧\n--------------------------\n");
    printf("--------------------------\n");
    if(count == 0){
        fprintf(f, "NA\n");
        printf("NA\n");
    }
    else{
        for(int i = 1; i <= count; i++){
            fprintf(f, "%d: %.5f %.5f\n", i, ipcheck[i].interX, ipcheck[i].interY);
            printf("%d: %.5f %.5f\n", i, ipcheck[i].interX, ipcheck[i].interY);
        }
    }
    
    fprintf(f, "--------------------------\n");
    printf("--------------------------\n");

    return;
}

void saveInternode(IPcheck *ipcheck){
    reaNode(info.N, info.inum);
    for(int i = info.N + 1; i <= info.N + info.inum; i++){
        node[i].xycd[1] = ipcheck[i - info.N].interX;
        node[i].xycd[2] = ipcheck[i - info.N].interY;
        node[i].pointnum_1 = ipcheck[i - info.N].pointnum_1;
        node[i].pointnum_2 = ipcheck[i - info.N].pointnum_2;
    }

    return;
}