#include <string.h>
#include "detector.h"
#include "model_weights.h"

#define RELEASE_LEVEL 0.5f
#define RELEASE_RUNS  3 /* quiet decisions (0.3 s) before the next movement counts as new */

void detector_init(struct detector *d)
{
	memset(d, 0, sizeof(*d));
}

void detector_reset_window(struct detector *d)
{
	d->head = 0;
	d->filled = 0;
	d->since_run = 0;
}

bool detector_push(struct detector *d, const struct imu_sample *s, float *confidence)
{
	float f[DET_FEATURES];
	float p;

	d->buf[d->head] = *s;
	d->head = (d->head + 1) % DET_WINDOW;
	if (d->filled < DET_WINDOW) {
		d->filled++;
	}
	if (++d->since_run < DET_HOP || d->filled < DET_WINDOW) {
		return false;
	}
	d->since_run = 0;

	features_compute(d->buf, d->head, f);
	p = model_run(f);
	*confidence = p;

	if (d->active) {
		d->quiet = p < RELEASE_LEVEL ? d->quiet + 1 : 0;
		if (d->quiet >= RELEASE_RUNS) {
			d->active = false;
		}
		return false;
	}
	if (p >= MODEL_THRESHOLD) {
		d->active = true;
		d->quiet = 0;
		return true;
	}
	return false;
}
