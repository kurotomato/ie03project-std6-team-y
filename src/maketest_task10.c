#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

int randNum(int, int);
void randMatNroad(int, int, int, int, int, int **, int **);
void randMat(int, int, int, int **);
void randMatQ(int, int, int, int **);
int checkInter(int, int, int **, int **);
double mathS(double *, double *);
double mathT(double *, double *);

int main(){
    int minN, maxN, N;
    int xM, yM, M;
    int minXY, maxXY;
    int minP, maxP, P;
    int minQ, maxQ, Q;
    int **mN, **mM, **mP, **mQ;
    char buff[256];
    int randnum, check = 0;
    FILE *fp;
    srand((unsigned int) time(NULL));

    //制約
    minN = 2;
    maxN = 100000;
    minXY = 0;
    maxXY = 1000000;
    minP = 0;
    maxP = 1000;
    minQ = 0;
    maxQ = 1000;

    while(!check){
        //制約に沿った入力の個数を決める
        N = randNum(minN, maxN);
        N *= 2;                 //Nを偶数化
        M = N / 2;
        P = randNum(minP, maxP);
        Q = randNum(minQ, maxQ);

        xM = randNum(0, M);     //縦に垂直な線分の数
        yM = M - xM;            //横に垂直な線分の数

        //上で決めた個数に合わせて配列の動的確保を行う
        mN = (int **)malloc(N * sizeof(int *));
        for(int i = 0; i < N; i++) mN[i] = (int *)malloc(2 * sizeof(int));
        mM = (int **)malloc(M * sizeof(int *));
        for(int i = 0; i < M; i++) mM[i] = (int *)malloc(2 * sizeof(int));
        mP = (int **)malloc(P * sizeof(int *));
        for(int i = 0; i < P; i++) mP[i] = (int *)malloc(2 * sizeof(int));
        mQ = (int **)malloc(Q * sizeof(int *));
        for(int i = 0; i < Q; i++) mQ[i] = (int *)malloc(3 * sizeof(int));

    
        //ランダムにインプットを作成
        randMatNroad(minXY, maxXY, N, xM, yM, mN, mM);
        randMat(minXY, maxXY, P, mP);
        randMatQ(1, N, Q, mQ);

        //交差地点の数をチェック
        check = checkInter(N, M, mN, mM);

        if(!check){
        for(int i = 0; i < N; i++) free(mN[i]);
        free(mN);
        for(int i = 0; i < M; i++) free(mM[i]);
        free(mM);
        for(int i = 0; i < P; i++) free(mP[i]);
        free(mP);
        for(int i = 0; i < Q; i++) free(mQ[i]);
        free(mQ);
        }
    }

    //最終的な出力を保存するファイルを開く
    fp = fopen("testdata.txt", "w");
    if(fp == NULL){
        perror("fail: Failed to open file.");
        return 1;
    }

    //作成したインプットをテキストファイルに出力
    if(fprintf(fp, "%d %d %d %d\n", N, M, P, Q) < 0){
        perror("fail: Failed to write to file.");
        return 1;
    }

    //N個の座標の出力
    for(int i = 0; i < N; i++){
        if(fprintf(fp, "%d %d\n", mN[i][0], mN[i][1]) < 0){
            perror("fail: Failed to write to file.");
            return 1;
        }
    }

    //M個の道の情報の出力
    for(int i = 0; i < M; i++){
        if(fprintf(fp, "%d %d\n", mM[i][0], mM[i][1]) < 0){
            perror("fail: Failed to write to file.");
            return 1;
        }
    }

    //P個の追加の座標の出力
    for(int i = 0; i < P; i++){
        if(fprintf(fp, "%d %d\n", mP[i][0], mP[i][1]) < 0){
            perror("fail: Failed to write to file.");
            return 1;
        }
    }

    //Q個の経路問い合わせを出力
    for(int i = 0; i < Q; i++){
        //sの出力
        randnum = rand();
        if(randnum % 2 == 0){
            if(fprintf(fp, "%d ", mQ[i][0]) < 0){
                perror("fail: Failed to write to file.");
                return 1;
            }
        }
        else if(randnum % 2 == 1){
            if(fprintf(fp, "C%d ", mQ[i][0]) < 0){
                perror("fail: Failed to write to file.");
                return 1;
            }
        }
        
        //d,kの出力
        randnum = rand();
        if(randnum % 2 == 0){
            if(fprintf(fp, "%d %d\n", mQ[i][1], mQ[i][2]) < 0){
                perror("fail: Failed to write to file.");
                return 1;
            }
        }
        else if(randnum % 2 == 1){
            if(fprintf(fp, "C%d %d\n", mQ[i][1], mQ[i][2]) < 0){
                perror("fail: Failed to write to file.");
                return 1;
            }
        }
    }

    printf("success: Made random input.\n");

    //動的確保した配列を開放
    for(int i = 0; i < N; i++) free(mN[i]);
    free(mN);
    for(int i = 0; i < M; i++) free(mM[i]);
    free(mM);
    for(int i = 0; i < P; i++) free(mP[i]);
    free(mP);
    for(int i = 0; i < Q; i++) free(mQ[i]);
    free(mQ);

    fclose(fp);

    return 0;

}

int randNum(int min, int max){
    int randnum;
    if(min == 0 && max == 0) return 0;

    randnum = (rand() % (max - min + 1)) + min;

    return randnum;
}

void randMatNroad(int min, int max, int num, int xM, int yM, int **matN, int **matM){
    int flag = 0, count = 0;
    if(num == 0) return;

    for(int i = 0; i + 1 < num && i < 2 * xM; i = i + 2){
        flag = 0;
        while(!flag){
            matN[i][0] = (rand() % (max - min + 1)) + min;
            matN[i][1] = (rand() % (max - min + 1)) + min;
            flag = 1;
            //重複があった場合やり直しを行う
            for(int j = 0; j < i; j++){
                if(matN[j][0] == matN[i][0]){
                    if(matN[j][1] == matN[i][1]){
                        flag = 0;
                        break;
                    }
                }
            }

            if(flag){
                matN[i + 1][0] = matN[i][0];
                matN[i + 1][1] = (rand() % (max - min + 1)) + min;
                //重複があった場合やり直しを行う
                for(int j = 0; j < i; j++){
                    if(matN[j][0] == matN[i + 1][0]){
                        if(matN[j][1] == matN[i + 1][1]){
                            flag = 0;
                            break;
                        }
                    }
                }
            }
        }
    }

    for(int i = 2 * xM; i + 1 < num; i = i + 2){
        flag = 0;
        while(!flag){
            matN[i][0] = (rand() % (max - min + 1)) + min;
            matN[i][1] = (rand() % (max - min + 1)) + min;
            flag = 1;
            //重複があった場合やり直しを行う
            for(int j = 0; j < i; j++){
                if(matN[j][0] == matN[i][0]){
                    if(matN[j][1] == matN[i][1]){
                        flag = 0;
                        break;
                    }
                }
            }

            if(flag){
                matN[i + 1][0] = (rand() % (max - min + 1)) + min;
                matN[i + 1][1] = matN[i][1];
                //重複があった場合やり直しを行う
                for(int j = 0; j < i; j++){
                    if(matN[j][0] == matN[i + 1][0]){
                        if(matN[j][1] == matN[i + 1][1]){
                            flag = 0;
                            break;
                        }
                    }
                }
            }
        }
    }

    for(int i = 1; i < num - 4; i = i + 2){
        matM[count][0] = i;
        matM[count][1] = i + 1;
        count++;
    }

    return;
}

void randMat(int min, int max, int num, int **mat){
    int flag = 0;
    if(num == 0) return;
    
    for(int i = 0; i < num; i++){
        flag = 0;
        while(!flag){
            mat[i][0] = (rand() % (max - min + 1)) + min;
            mat[i][1] = (rand() % (max - min + 1)) + min;
            flag = 1;
            //重複があった場合やり直しを行う
            for(int j = 0; j < i; j++){
                if(mat[j][0] == mat[i][0]){
                    if(mat[j][1] == mat[i][1]){
                        flag = 0;
                        break;
                    }
                }
            }
        }
    }

    return;
}

void randMatQ(int min, int max, int num, int **mat){
    if(num == 0) return;

    for(int i = 0; i < num; i++){
        mat[i][0] = (rand() % (max - min + 1)) + min;   //s
        mat[i][1] = (rand() % (max - min + 1)) + min;   //d
        mat[i][2] = (rand() % (10 - 1 + 1)) + 1;        //k
    }

    return;
}

//交差地点数が100000を超えたら0,そうでなければ1を返す
int checkInter(int N, int M, int **mN, int **mM){
    int count = 0;                  //交差点数のカウント
    double x[5], y[5];              //交差地点検出道のx,y座標
    double s, t;                    //交差地点検出に使うパラメーターs, t

    for(int i = 0; i < M - 4; i++){         //検出開始

        x[1] = mN[mM[i][0]][0];       //一つ目の道を構成する地点のx,y座標を入力
        y[1] = mN[mM[i][0]][1];

        x[2] = mN[mM[i][1]][0];
        y[2] = mN[mM[i][1]][1];

        for(int j = i + 1; j <= M - 5; j++){

            x[3] = mN[mM[j][0]][0];   //二つ目の道を構成する地点のx,y座標を入力
            y[3] = mN[mM[j][0]][1];

            x[4] = mN[mM[j][1]][0];
            y[4] = mN[mM[j][1]][1];

            s = mathS(x, y);

            if(s > 0 && s < 1){         //0 < s < 1
                t = mathT(x, y);

                if(t > 0 && t < 1){     //0 < t < 1
                    count++;
                    if(count >= 100000){
                        printf("miss: The number of intersection point is larger than 100000. Make random number again.\n");
                        return 0;
                    }
                }
            }  
        }
    }
    return 1;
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
