/*main.c*/

/*基本1origin*/

#include <stdio.h>
#include <stdlib.h>
#include "../include/main.h"
#include "../include/input.h"
#include "../include/IPDAlg.h"
#include "../include/sroad.h"
#include "../include/FM.h"  
#include "../include/buildRoad.h" 
#include "../include/bridge.h"

Node *node, *addnode, *internode;             //与えられた地点の情報を入れる配列node, 交差地点の情報を入れる配列internode
Information info;
FILE *f;

int main(int argc, char *argv[]){
    printf("-道路建設計画支援システムを開始します\n");
    f = fopen("result.txt", "w");
    if(f == NULL){
        perror("Cannot open result.txt\n");
        exit(1);
    }

    input(atoi(argv[1]));

    IPDAlg();

    sroad();

    if(info.P != 0) buildRoad();

    bridge();

    FM();

    fprintf(f, "--------------------------\n");
    printf("--------------------------\n");

    fclose(f);

    printf("-道路建設計画支援システムを終了します\n");

    return 0;
}

