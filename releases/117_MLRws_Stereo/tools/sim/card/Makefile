# Host card: main.cpp's MLRCard (grid keys, record state machine, the rig's
# perf commands and rec_state) around the real engine (mlr.c), driven by
# card.cpp's scenarios. main.cpp builds as in the perf firmware
# (MLR_PERF_PROFILING: the rig commands); mlr.c as in tools/sim (MLR_SIM
# counters, background erase), on the 16 MB layout by default.
#   make                 ./card (16 MB, 32 kHz)
#   make FLASH_MB=2      ./card2
RATE ?= 32000
FLASH_MB ?= 16
SUF  := $(if $(filter-out 16,$(FLASH_MB)),$(FLASH_MB),)
SRC  := ../../..
DEFS := -Istubs -I../stubs -I.. -I$(SRC) -DMLR_SAMPLE_RATE_HZ=$(RATE)u -DMLR_MONITOR_DEFAULT_MODE=2 \
        -DMLR_FIRMWARE_RESERVE=163840 -DMLR_FLASH_BYTES='($(FLASH_MB)u*1024u*1024u)' \
        -DMLR_COLD_FUNC= -DCONV_FLASH_FUNC= -DMLR_SIM -DMLR_ERASE_SUSPEND=1
WARN := -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unused-private-field
CXXWARN := -Wno-unknown-attributes -Wno-return-type
OBJ  := obj$(SUF)
card$(SUF): card.cpp host_card.h sim_card.c sim_perf.c sim_card.h $(SRC)/main.cpp $(SRC)/mlr.c $(SRC)/mix_block.c \
            $(wildcard $(SRC)/*.h) $(wildcard stubs/*.h stubs/*/*.h ../stubs/*.h ../stubs/*/*.h ../sim_*.h)
	mkdir -p $(OBJ)
	$(CC) -O1 -g -std=gnu11 $(WARN) $(DEFS) -c -o $(OBJ)/mlr.o $(SRC)/mlr.c
	$(CC) -O1 -g -std=gnu11 $(WARN) $(DEFS) -c -o $(OBJ)/mix_block.o $(SRC)/mix_block.c
	$(CC) -O1 -g -std=gnu11 $(WARN) $(DEFS) -c -o $(OBJ)/sim_card.o sim_card.c
	$(CC) -O1 -g -std=gnu11 $(WARN) $(DEFS) -DMLR_PERF_PROFILING -c -o $(OBJ)/sim_perf.o sim_perf.c
	$(CXX) -O1 -g -std=gnu++17 $(WARN) $(CXXWARN) $(DEFS) -DMLR_PERF_PROFILING '-Dsection(x)=used' -o $@ card.cpp \
	       $(OBJ)/mlr.o $(OBJ)/mix_block.o $(OBJ)/sim_card.o $(OBJ)/sim_perf.o -lm
clean:
	rm -rf card card2 obj obj2 *.dSYM
.PHONY: clean
