# Host build of the MLRws engine (mlr.c) for regression tests.
#   make                 ./sim at 24 kHz (make RATE=32000 for 32 kHz)
RATE ?= 24000
SRC  := ../..
CFLAGS := -O2 -std=gnu11 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable \
          -Istubs -I$(SRC) -DMLR_SAMPLE_RATE_HZ=$(RATE)u -DMLR_MONITOR_DEFAULT_MODE=2 \
          -DMLR_FIRMWARE_RESERVE=163840 -DMLR_TRACK_FLASH_SIZE=319488 -DMLR_COLD_FUNC= -DCONV_FLASH_FUNC= \
          -DMLR_SIM
sim: sim.c adpcm_model.h $(SRC)/mlr.c $(wildcard $(SRC)/*.h) $(wildcard stubs/*.h stubs/*/*.h)
	$(CC) $(CFLAGS) -o $@ sim.c $(SRC)/mlr.c -lm
clean:
	rm -f sim
.PHONY: sim
