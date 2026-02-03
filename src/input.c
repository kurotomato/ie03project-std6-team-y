/*input.c*/

#include <stdio.h>
#include <stdlib.h>
#include "../include/main.h"
#include "../include/FM.h"

void sInput(void);
void fInput(void);

extern Node *node, *addnode;
extern Information info;

void input(int fori){   //foriが0ならば標準入力から入力、1ならばファイルから入力

    if(fori == 0) sInput();
    else if(fori == 1) fInput();

    return;
}

void sInput(){

    printf("-標準入力モードで実行開始\n");
    printf("-座標の数N、道の数M、追加地点の座標の数P、経路問い合わせの数Qを順番に入力してください：\n");
    scanf("%d %d %d %d", &info.N, &info.M, &info.P, &info.Q);   
      
    makeNode();  
    makeaddnode(); 
    makeInformation();

    printf("-座標の入力をしてください(%d個):\n", info.N);
    for(int i = 1; i <= info.N; i++){
        scanf("%lf %lf", &node[i].xycd[1], &node[i].xycd[2]);
    }

    printf("-道の情報を入力してください(%d個):\n", info.M);

    
    for(int i = 1; i <= info.M; i++){
        scanf("%d %d", &info.road[i][1], &info.road[i][2]);
    }

    if(info.P != 0){
        printf("-追加地点の座標を入力してください(%d個):\n", info.P);
        for(int i = 1; i <= info.P; i++){
            scanf("%lf %lf", &addnode[i].xycd[1], &addnode[i].xycd[2]);
        }
    }

    if(info.Q != 0){
        printf("-経路の問い合わせを入力してください(%d個):\n", info.Q);
        for(int i = 1; i <= info.Q; i++){
            scanf("%s %s %d", info.s[i], info.d[i], &info.k[i]);
        }
    }

    return;
}

void fInput(){
    FILE *fp;

    printf("-ファイル読み込みモードで実行開始\n");

    fp = fopen("testdata.txt", "r");

    fscanf(fp, "%d %d %d %d", &info.N, &info.M, &info.P, &info.Q);   
      
    makeNode();   
    makeaddnode();
    makeInformation();

    for(int i = 1; i <= info.N; i++){
        fscanf(fp, "%lf %lf", &node[i].xycd[1], &node[i].xycd[2]);
    }
    
    for(int i = 1; i <= info.M; i++){
        fscanf(fp, "%d %d", &info.road[i][1], &info.road[i][2]);
    }

    if(info.P != 0){
        for(int i = 1; i <= info.P; i++){
            fscanf(fp, "%lf %lf", &addnode[i].xycd[1], &addnode[i].xycd[2]);
        }
    }

    if(info.Q != 0){
        for(int i = 1; i <= info.Q; i++){
            fscanf(fp, "%s %s %d", info.s[i], info.d[i], &info.k[i]);
        }
    }

    fclose(fp);

    return;
}