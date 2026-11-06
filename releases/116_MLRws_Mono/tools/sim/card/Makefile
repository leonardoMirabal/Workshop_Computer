# Host card: main.cpp's MLRCard (grid keys, record state machine) around the
# real engine (mlr.c), driven by card.cpp's scenarios.
#   make            ./card at 24 kHz
RATE ?= 24000
SRC  := ../../..
DEFS := -Istubs -I../stubs -I$(SRC) -DMLR_SAMPLE_RATE_HZ=$(RATE)u -DMLR_MONITOR_DEFAULT_MODE=2 \
        -DMLR_FIRMWARE_RESERVE=163840 -DMLR_TRACK_FLASH_SIZE=319488 -DMLR_COLD_FUNC= -DCONV_FLASH_FUNC= \
        -DMLR_SIM
WARN := -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unused-private-field
CXXWARN := -Wno-unknown-attributes -Wno-return-type
card: card.cpp host_card.h sim_card.c $(SRC)/main.cpp $(SRC)/mlr.c $(wildcard $(SRC)/*.h) $(wildcard stubs/*.h stubs/*/*.h ../stubs/*.h ../stubs/*/*.h)
	$(CC) -O1 -g -std=gnu11 $(WARN) $(DEFS) -c -o mlr.o $(SRC)/mlr.c
	$(CC) -O1 -g -std=gnu11 $(WARN) $(DEFS) -c -o sim_card.o sim_card.c
	$(CXX) -O1 -g -std=gnu++17 $(WARN) $(CXXWARN) $(DEFS) '-Dsection(x)=used' -o $@ card.cpp mlr.o sim_card.o -lm
clean:
	rm -rf card *.o card.dSYM
.PHONY: clean
