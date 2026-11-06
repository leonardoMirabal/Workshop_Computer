# Monkey (random) test of the engine (mlr.c), kept apart from the
# simulator's Makefile:  make -f monkey.mk   (both builds)
#   monkey       fast build (-O2)
#   monkey_asan  AddressSanitizer + UndefinedBehaviorSanitizer, -O1 -g. Any
#                UB aborts.
# FLASH_MB=16 builds the 16 MB card layout as monkey16 / monkey_asan16
# (default 2: monkey / monkey_asan). SUS=0 builds plain 4 KB erases
# (MLR_ERASE_SUSPEND 0) as monkey_plain, monkey_asan16_plain, ...
# Ring counters start 16384 frames below the rebase point (mlr.c
# RING_REBASE_AT), so a track that plays half a second gets rebased.
# Run them through monkey.py (seeds, replay, shrinking).
RATE ?= 32000
FLASH_MB ?= 2
SUS ?= 1
SUF  := $(if $(filter-out 2,$(FLASH_MB)),$(FLASH_MB),)$(if $(filter 0,$(SUS)),_plain,)
SRC  := ../..
DEFS := -Istubs -I$(SRC) -DMLR_SAMPLE_RATE_HZ=$(RATE)u -DMLR_MONITOR_DEFAULT_MODE=2 \
        -DMLR_FIRMWARE_RESERVE=163840 -DMLR_FLASH_BYTES='($(FLASH_MB)u*1024u*1024u)' \
        -DMLR_COLD_FUNC= -DCONV_FLASH_FUNC= -DMLR_SIM \
        -DMLR_RING_BASE_LEAD=16384u -DMLR_ERASE_SUSPEND=$(SUS)
WARN := -std=gnu11 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable
DEPS := monkey.c sim_flash_sus.h $(SRC)/mlr.c $(wildcard $(SRC)/mix_block.c) $(wildcard $(SRC)/*.h) $(wildcard stubs/*.h stubs/*/*.h)

all: monkey$(SUF) monkey_asan$(SUF)

monkey$(SUF): $(DEPS)
	$(CC) -O2 -g $(WARN) $(DEFS) -o $@ monkey.c $(SRC)/mlr.c $(wildcard $(SRC)/mix_block.c) -lm

monkey_asan$(SUF): $(DEPS)
	$(CC) -O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=undefined \
	      $(WARN) $(DEFS) -o $@ monkey.c $(SRC)/mlr.c $(wildcard $(SRC)/mix_block.c) -lm

clean:
	rm -rf monkey monkey_asan monkey16 monkey_asan16 monkey*_plain *.dSYM

.PHONY: all clean
