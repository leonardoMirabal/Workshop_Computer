# Monkey (random) test of the engine (mlr.c), kept apart from the
# simulator's Makefile:  make -f monkey.mk   (both builds)
#   monkey       fast build (-O2)
#   monkey_asan  AddressSanitizer + UndefinedBehaviorSanitizer, -O1 -g. Any
#                UB aborts.
# Run them through monkey.py (seeds, replay, shrinking).
RATE ?= 24000
SRC  := ../..
DEFS := -Istubs -I$(SRC) -DMLR_SAMPLE_RATE_HZ=$(RATE)u -DMLR_MONITOR_DEFAULT_MODE=2 \
        -DMLR_FIRMWARE_RESERVE=163840 -DMLR_TRACK_FLASH_SIZE=319488 -DMLR_COLD_FUNC= -DCONV_FLASH_FUNC= \
        -DMLR_SIM
WARN := -std=gnu11 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable
DEPS := monkey.c $(SRC)/mlr.c $(wildcard $(SRC)/*.h) stubs/sim_counters.h

all: monkey monkey_asan

monkey: $(DEPS)
	$(CC) -O2 -g $(WARN) $(DEFS) -o $@ monkey.c $(SRC)/mlr.c -lm

monkey_asan: $(DEPS)
	$(CC) -O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=undefined \
	      $(WARN) $(DEFS) -o $@ monkey.c $(SRC)/mlr.c -lm

clean:
	rm -rf monkey monkey_asan monkey.dSYM monkey_asan.dSYM

.PHONY: all clean
