# 実行ファイル
TARGET	= test

# コンパイル対象のプログラムファイル
SRCS	= main.c input.c FM.c IPDAlg.c sroad.c buildRoad.c bridge.c

# オブジェクトファイル
OBJS	= $(SRCS:.c = .o)

# コンパイラ
CC		= gcc

# メインシステムのコンパイル
$(TARGET): $(OBJS)
	$(CC) -o $@ $(OBJS) -lm
$(OBJS): $(SRCS)
	$(CC) -c $(SRCS)

# テストデータの作成
gtest: maketest.o
	$(CC) -o gtest maketest.o
maketest.o: maketest.c
	$(CC) -c maketest.c

gtest10: maketest_task10.o
	$(CC) -o gtest10 maketest_task10.o
maketest_task10.o: maketest_task10.c
	$(CC) -c maketest_task10.c

# オブジェクトファイルの削除
clean:
	rm -f main.o sroad.o input.o IPDAlg.o FM.o buildRoad.o bridge.o

gclean:
	rm -f maketest.o

gclean10:
	rm -f maketest_task10.o
