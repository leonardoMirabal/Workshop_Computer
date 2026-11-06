# Host test of the block mixer kernel (../../mix_block.c), kept apart from
# the simulator's Makefile:  make -f mix_block.mk test
SRC    := ../..
CFLAGS := -O2 -std=gnu11 -Wall -Wextra -Wno-unused-parameter -I$(SRC) -DMLR_SAMPLE_RATE_HZ=32000u

test_mix_block: test_mix_block.c $(SRC)/mix_block.c $(SRC)/mix_block.h
	$(CC) $(CFLAGS) -o $@ test_mix_block.c $(SRC)/mix_block.c

# The kernel's lpf_coef tables must match mlr.c's, lpf_tanh the test's
# scalar copy (mlr.c has no ladder any more).
tables:
	python3 check_mix_block_tables.py $(SRC)/mlr.c $(SRC)/mix_block.c test_mix_block.c

test: test_mix_block tables
	./test_mix_block 6000 1
	./test_mix_block 6000 7

clean:
	rm -f test_mix_block

.PHONY: test tables clean
