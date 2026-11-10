# Host card: main.cpp's MLRCard (grid keys, record state machine, the rig's
# perf commands and rec_state) around the real engine (mlr.c), driven by
# card.cpp's scenarios. main.cpp builds as in the perf firmware
# (MLR_PERF_PROFILING: the rig commands); mlr.c as in tools/sim (MLR_SIM
# counters, background erase), on the 16 MB layout by default.
#   make                 ./card (16 MB, 32 kHz)
#   make FLASH_MB=2      ./card2
#   make monkey          ./monkey, the card monkey (-O2), and ./monkey_asan
#                        (AddressSanitizer + UndefinedBehaviorSanitizer, any
#                        UB aborts); run them through monkey.py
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
MDEPS := monkey.cpp host_card.h sim_card.c sim_perf.c sim_card.h $(SRC)/main.cpp $(SRC)/mlr.c $(SRC)/mix_block.c \
         $(SRC)/pcm12.h $(wildcard $(SRC)/*.h) $(wildcard stubs/*.h stubs/*/*.h ../stubs/*.h ../stubs/*/*.h ../sim_*.h)
define MONKEY
$(1): $(MDEPS)
	mkdir -p $(2)
	$$(CC) $(3) -std=gnu11 $$(WARN) $$(DEFS) -c -o $(2)/mlr.o $$(SRC)/mlr.c
	$$(CC) $(3) -std=gnu11 $$(WARN) $$(DEFS) -c -o $(2)/mix_block.o $$(SRC)/mix_block.c
	$$(CC) $(3) -std=gnu11 $$(WARN) $$(DEFS) -c -o $(2)/sim_card.o sim_card.c
	$$(CC) $(3) -std=gnu11 $$(WARN) $$(DEFS) -DMLR_PERF_PROFILING -c -o $(2)/sim_perf.o sim_perf.c
	$$(CXX) $(3) -std=gnu++17 $$(WARN) $$(CXXWARN) $$(DEFS) -DMLR_PERF_PROFILING '-Dsection(x)=used' -o $$@ monkey.cpp \
	       $(2)/mlr.o $(2)/mix_block.o $(2)/sim_card.o $(2)/sim_perf.o -lm
endef
SAN := -O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=undefined
$(eval $(call MONKEY,monkey,obj_m,-O2 -g))
$(eval $(call MONKEY,monkey_asan,obj_ma,$(SAN)))
monkeys: monkey monkey_asan

clean:
	rm -rf card card2 monkey monkey_asan obj obj2 obj_m obj_ma *.dSYM
.PHONY: clean monkeys
