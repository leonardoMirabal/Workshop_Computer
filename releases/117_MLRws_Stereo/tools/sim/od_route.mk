# Host test of the overdub's input routing (od_route.h):
#   make -f od_route.mk test
SRC := ../..
CFLAGS := -O1 -g -std=gnu11 -Wall -Wextra -fsanitize=address,undefined -Istubs -I$(SRC) \
          -DMLR_SAMPLE_RATE_HZ=32000u -DMLR_FLASH_BYTES='(16u*1024u*1024u)' -DMLR_SIM

test_od_route: test_od_route.c $(SRC)/od_route.h $(SRC)/mlr.h
	$(CC) $(CFLAGS) -o $@ test_od_route.c

test: test_od_route
	./test_od_route

clean:
	rm -rf test_od_route test_od_route.dSYM

.PHONY: test clean
