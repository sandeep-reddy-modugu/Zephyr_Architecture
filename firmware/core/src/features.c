/* Must match ml/features.py exactly; ml/test_parity.py checks that. */
#include <math.h>
#include "detector.h"

static float norm3(const float v[3])
{
	return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static float step(const float a[3], const float b[3])
{
	const float d[3] = {a[0] - b[0], a[1] - b[1], a[2] - b[2]};

	return norm3(d);
}

/* w is a ring buffer whose oldest sample is at index start. */
void features_compute(const struct imu_sample *w, int start, float out[DET_FEATURES])
{
	float ma[3] = {0}, mg[3] = {0};
	float va = 0, vg = 0, mag_min = INFINITY, mag_max = 0, dev_max = 0;
	float da_max = 0, da_sum = 0, dg_max = 0, dg_sum = 0;
	const struct imu_sample *prev = 0;

	for (int i = 0; i < DET_WINDOW; i++) {
		for (int k = 0; k < 3; k++) {
			ma[k] += w[i].acc[k] / DET_WINDOW;
			mg[k] += w[i].gyro[k] / DET_WINDOW;
		}
	}
	for (int i = 0; i < DET_WINDOW; i++) {
		const struct imu_sample *s = &w[(start + i) % DET_WINDOW];
		const float mag = norm3(s->acc);
		const float a = step(s->acc, ma);
		const float g = step(s->gyro, mg);

		va += a * a;
		vg += g * g;
		mag_min = fminf(mag_min, mag);
		mag_max = fmaxf(mag_max, mag);
		dev_max = fmaxf(dev_max, g);
		if (prev) {
			const float da = step(s->acc, prev->acc);
			const float dg = step(s->gyro, prev->gyro);

			da_max = fmaxf(da_max, da);
			dg_max = fmaxf(dg_max, dg);
			da_sum += da;
			dg_sum += dg;
		}
		prev = s;
	}

	const float f[DET_FEATURES] = {
		sqrtf(va / DET_WINDOW), mag_max - mag_min, da_max, da_sum / (DET_WINDOW - 1),
		sqrtf(vg / DET_WINDOW), dev_max, dg_max, dg_sum / (DET_WINDOW - 1),
	};

	for (int i = 0; i < DET_FEATURES; i++) {
		out[i] = logf(f[i] + 1e-3f);
	}
}
