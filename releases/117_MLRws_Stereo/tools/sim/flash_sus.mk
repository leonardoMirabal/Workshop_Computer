# Host test of the background erase driver (flash_sus.c) against a fake chip:
#   make -f flash_sus.mk && ./flash_sus_test [monkey calls] [seed]
SRC := ../..
CFLAGS := -O1 -g -std=gnu11 -Wall -Wextra -fsanitize=address,undefined -I. -I$(SRC) -DFLASH_SUS_HOST

flash_sus_test: flash_sus_test.c flash_sus_host.h $(SRC)/flash_sus.c $(SRC)/flash_sus.h
	$(CC) $(CFLAGS) -o $@ flash_sus_test.c $(SRC)/flash_sus.c

clean:
	rm -rf flash_sus_test flash_sus_test.dSYM
