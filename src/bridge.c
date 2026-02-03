/*bridge.c*/

#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include "../include/main.h"
#include "../include/bridge.h"

void dfs(int, int);
void poutput(int, int **);

extern Node *node;
extern Information info;
extern FILE *f;

int time = 0;
int *ord, *low;
/*
low link
dfsでの順番をord[idx],low[idx]にいれる
dfsで進んでいる時にすでに到達済みの頂点が見つかった場合その頂点のord[]と自分のlow[]を比較し、
ord[相手] < low[自分]の時low[自分] = ord[相手]にする
dfsで戻るときにlow[子] < low[自分]の時low[自分] = low[相手]にする

頂点数ループ
    辺の数ループ
        各辺でord[]が小さい方をU,大きい方をVとする
        ord[U] < low[V]のときそれは橋
        その辺の端点を保存
橋の端点を保存した配列内の重複を削除
アウトプット
*/

void bridge(){
    int **result;
    int n, U, V, bridge_count = 0, check = 0;

    n = info.N + info.inum + info.P + info.Pinum;

    ord = (int *)malloc((n + 1) * sizeof(int));
    low = (int *)malloc((n + 1) * sizeof(int));
    result = (int **)malloc(sizeof(int *));
    result[0] = (int *)malloc(2 * sizeof(int));

    printf("-幹線道路の検出を開始\n");
    
    time = 0;
    
    for(int i = 1; i <= n; i++) node[i].visit = 0;      //訪問済みかどうかをリセット

    for(int i = 1; i <= n; i++){
        if(node[i].visit == 0) dfs(i, -1);
    }
    

    for(int i = 1; i <= n; i++){
        for(int j = 1; j <= node[i].num; j++){
            check = 0;
            if(ord[i] < ord[node[i].Nodenum[j]]){       //各辺でord[]が小さい方をU,大きい方をVとする
                U = i;
                V = node[i].Nodenum[j];
            }
            else{
                U = node[i].Nodenum[j];
                V = i;
            }

            if(ord[U] < low[V]){
                for(int k = 1; k <= bridge_count; k++){
                    if(result[k][0] == U && result[k][1] == V){
                        check = 1;
                        break;
                    }
                }
                if(check == 1) continue;

                bridge_count++;
                result = (int **)realloc(result, (bridge_count + 1) * sizeof(int *));
                result[bridge_count] = (int *)malloc(2 * sizeof(int));

                result[bridge_count][0] = U;
                result[bridge_count][1] = V;
            }
        }
    }

    fprintf(f, "-幹線道路の端点を出力\n--------------------------\n");
    printf("-幹線道路の端点を出力\n");
    printf("--------------------------\n");
    poutput(bridge_count, result);

    return;
}

void dfs(int v, int parent){
    node[v].visit = 1;
    time++;
    ord[v] = low[v] = time;                             //dfsでの順番をord[idx],low[idx]にいれる

    for(int i = 1; i <= node[v].num; i++){              //再帰を使ってdfs
        if(node[v].Nodenum[i] == parent) continue;
        if(node[node[v].Nodenum[i]].visit == 0){
            dfs(node[v].Nodenum[i], v);               
            if(low[v] > low[node[v].Nodenum[i]]){       //dfsで戻るときにlow[子] < low[自分]の時low[自分] = low[相手]にする
                low[v] = low[node[v].Nodenum[i]];
            }
        }
        else{
            if(ord[node[v].Nodenum[i]] < low[v]){       //dfsで進んでいる時にすでに到達済みの頂点が見つかった場合その頂点のord[]と自分のlow[]を比較し、
                low[v] = ord[node[v].Nodenum[i]];       //ord[相手] < low[自分]の時low[自分] = ord[相手]にする
            }
        }
    }
    return;
}

void poutput(int bridge_count, int **result){

    if(bridge_count == 0){
        fprintf(f, "NA\n");
        printf("NA\n");
    }
    for(int i = 1; i <= bridge_count; i++){
        fprintf(f, "%d:", i);
        printf("%d:", i);
        for(int j = 0; j < 2; j++){    
            if(result[i][j] <= info.N) {
                fprintf(f, " %-7d ", result[i][j]);
                printf(" %-7d ", result[i][j]);                                                         //端点が与えられた地点の時
            }
            else if(result[i][j] > info.N && result[i][j] <= info.N + info.inum) {
                fprintf(f, " C%-7d", result[i][j] - info.N);
                printf(" C%-7d", result[i][j] - info.N);                                                //端点が交差地点の時
            }
            else if(result[i][j] > info.N + info.inum && result[i][j] <= info.N + info.inum + info.P) {
                fprintf(f, " %-7d ", result[i][j] - info.inum);
                printf(" %-7d ", result[i][j] - info.inum);                                             //端点が追加地点の時
            }
            else if(result[i][j] > info.N + info.inum + info.P) {
                fprintf(f, " C%-7d", result[i][j] - (info.N + info.P));
                printf(" C%-7d", result[i][j] - (info.N + info.P));                                     //端点が追加地点によって生成された交差地点の時
            }
        }
        fprintf(f, "\n");
        printf("\n");
    }

    fprintf(f, "--------------------------\n");
    printf("--------------------------\n");
    printf("-検出完了\n");

    return;
}