/* Host test of the overdub's input routing (od_route.h), as main.cpp's
 * audio loop calls it:  make -f od_route.mk test
 *   stereo mode, stereo track: In 1 into L, In 2 into R
 *   stereo mode, mono track:   In 1 + In 2 (the grid's source there)
 *   dual mono, mono track:     the arm key's input (In 1, In 2 or A+B)
 *   dual mono, stereo track:   that one source into both channels
 * with Knob X (0..255) and 12-bit saturation, over random inputs. The
 * engine side (L and R of a stereo pass mixed on their own) is the
 * simulator's stereood* scenarios. */
#include <stdio.h>
#include <stdlib.h>
#include "mlr.h"
#include "od_route.h"

static int fails;
static void check(const char *what, int got, int want, int in1, int in2, int lvl)
{
	if (got == want) return;
	if (fails++ < 10)
		fprintf(stderr, "FAIL %s: in1 %d in2 %d level %d: got %d, want %d\n", what, in1, in2, lvl, got, want);
}

static int sat12(int v) { return v > 2047 ? 2047 : v < -2048 ? -2048 : v; }
static int gain(int v, int lvl) { return sat12((v * lvl) >> 8); }

int main(void)
{
	srand(12345);
	long n = 0;
	for (int k = 0; k < 200000; k++) {
		int in1 = rand() % 4096 - 2048, in2 = rand() % 4096 - 2048;
		if (k < 4) { in1 = k & 1 ? 2047 : -2048; in2 = k & 2 ? 2047 : -2048; }  /* the rails */
		int lvl = k % 7 == 0 ? 255 : rand() % 256;
		int16_t l, r;

		od_route(true, 2u, (uint8_t)MLR_CH_AB, in1, in2, (uint16_t)lvl, &l, &r);
		check("stereo mode, stereo track, L", l, gain(in1, lvl), in1, in2, lvl);
		check("stereo mode, stereo track, R", r, gain(in2, lvl), in1, in2, lvl);

		od_route(true, 1u, (uint8_t)MLR_CH_AB, in1, in2, (uint16_t)lvl, &l, &r);
		check("stereo mode, mono track", l, gain(sat12(in1 + in2), lvl), in1, in2, lvl);

		static const uint8_t chs[] = { MLR_CH_A, MLR_CH_B, MLR_CH_AB };
		for (int c = 0; c < 3; c++) {
			int src = chs[c] == MLR_CH_A ? in1 : chs[c] == MLR_CH_B ? in2 : sat12(in1 + in2);
			od_route(false, 1u, chs[c], in1, in2, (uint16_t)lvl, &l, &r);
			check("dual mono, mono track", l, gain(src, lvl), in1, in2, lvl);
			od_route(false, 2u, chs[c], in1, in2, (uint16_t)lvl, &l, &r);
			check("dual mono, stereo track, L", l, gain(src, lvl), in1, in2, lvl);
			check("dual mono, stereo track, R", r, gain(src, lvl), in1, in2, lvl);
		}
		n++;
	}
	/* In 1 and In 2 never cross over in stereo mode */
	int16_t l, r;
	od_route(true, 2u, (uint8_t)MLR_CH_AB, 1000, -500, 256, &l, &r);
	check("stereo mode, L is In 1", l, 1000, 1000, -500, 256);
	check("stereo mode, R is In 2", r, -500, 1000, -500, 256);
	printf("%ld input pairs, %d failures\n%s\n", n, fails, fails ? "FAIL" : "PASS: overdub input routing");
	return fails ? 1 : 0;
}
