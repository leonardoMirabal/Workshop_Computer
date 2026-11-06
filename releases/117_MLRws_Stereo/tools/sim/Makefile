# Host build of the MLRws engine (mlr.c) for regression tests.
#   make                 2 MB card layout: ./sim
#   make FLASH_MB=16     16 MB card layout: ./sim16
#   make SUS=0           plain 4 KB erases (MLR_ERASE_SUSPEND 0): ./sim_plain, ./sim16_plain
RATE ?= 32000
FLASH_MB ?= 2
SUS ?= 1
SUF  := $(if $(filter-out 2,$(FLASH_MB)),$(FLASH_MB),)$(if $(filter 0,$(SUS)),_plain,)
SRC  := ../..
SIMC := sim.c
CFLAGS := -O2 -std=gnu11 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable \
          -Istubs -I$(SRC) -DMLR_SAMPLE_RATE_HZ=$(RATE)u -DMLR_MONITOR_DEFAULT_MODE=2 \
          -DMLR_FIRMWARE_RESERVE=163840 -DMLR_FLASH_BYTES='($(FLASH_MB)u*1024u*1024u)' \
          -DMLR_COLD_FUNC= -DCONV_FLASH_FUNC= -DMLR_SIM -DMLR_ERASE_SUSPEND=$(SUS)
sim$(SUF): $(SIMC) sim_flash_sus.h $(SRC)/mlr.c $(wildcard $(SRC)/*.h) $(wildcard stubs/*.h stubs/*/*.h)
	$(CC) $(CFLAGS) -o $@ $(SIMC) $(SRC)/mlr.c $(wildcard $(SRC)/mix_block.c)
clean:
	rm -f sim sim16 sim_plain sim16_plain
.PHONY: sim$(SUF)
