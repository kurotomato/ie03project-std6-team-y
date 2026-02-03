/*FM.c*/

#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include "../include/main.h"
#include "../include/FM.h"

extern Node *node, *addnode;
extern Information info;

void FM(){
    for(int i = 0; i <= info.N + info.inum + info.P + info.Pinum; i++){
        free(node[i].Nodedis);
        free(node[i].Nodenum);
    }
    free(node);

    for(int i = 0; i <= info.P; i++){
        free(addnode[i].Nodedis);
        free(addnode[i].Nodenum);
    }
    free(addnode);

    for(int i = 0; i <= info.M; i++){
        free(info.road[i]);
    }
    free(info.road);

    for(int i = 0; i <= info.Q; i++){
        free(info.s[i]);
        free(info.d[i]);
    }
    free(info.s);
    free(info.d);
    free(info.k);

    return;
}

void makeInformation(){
    info.road = (int **)malloc((info.M + 1) * sizeof(int *));

    for(int i = 1; i <= info.M; i++){
        info.road[i] = (int *)malloc(3 * sizeof(int));
    }

    info.s = (char **)malloc((info.Q + 1) * sizeof(char *));
    info.d = (char **)malloc((info.Q + 1) * sizeof(char *));
    info.k = (int *)malloc((info.Q + 1) * sizeof(int));

    for(int i = 0; i <= info.Q; i++){                //7桁まで許容
        info.s[i] = (char *)malloc(7 * sizeof(char));
        info.d[i] = (char *)malloc(7 * sizeof(char));
    }

    info.inum = 0;
    info.Pinum = 0;

    return;
}

void makeNode(){
    node = (Node *)malloc((info.N + 1) * sizeof(Node));
    for(int i = 0; i <= info.N; i++){
        node[i].Nodenum = (int *)malloc(2 * sizeof(int));
        node[i].Nodedis = (double *)malloc(2 * sizeof(double));
        node[i].num = 0;
        node[i].visit = 0;
        node[i].cost = DBL_MAX;
        node[i].delete = 0;
    }

    // printf("node size = %d\n", info.N);

    return;
}

void makeaddnode(){
    addnode = (Node *)malloc((info.P + 1) * sizeof(Node));
    for(int i = 0; i <= info.P; i++){
        addnode[i].Nodenum = (int *)malloc(2 * sizeof(int));
        addnode[i].Nodedis = (double *)malloc(2 * sizeof(double));
        addnode[i].num = 0;
        addnode[i].visit = 0;
        addnode[i].cost = DBL_MAX;
        addnode[i].delete = 0;
    }

    return;
}

void reaNode(int bnum, int anum){
    node = (Node *)realloc(node, (bnum + anum + 1) * sizeof(Node));
    for(int i = bnum + 1; i <= bnum + anum; i++){
        node[i].Nodenum = (int *)malloc(2 * sizeof(int));
        node[i].Nodenum[0] = 0;
        node[i].Nodedis = (double *)malloc(2 * sizeof(double));
        node[i].Nodedis[0] = 0;
        node[i].num = 0;
        node[i].visit = 0;
        node[i].cost = DBL_MAX;
        node[i].delete = 0;
    }

    // printf("node size = %d\n", bnum + anum);
    return;
}