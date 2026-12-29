/* Movement detector: sliding window -> features -> neural network -> one event per movement. */
#pragma once
#include <stdbool.h>
#include "ports.h"

#define DET_WINDOW   50 /* samples, 0.5 s. Same as WINDOW in ml/features.py */
#define DET_HOP      10 /* samples between decisions, 0.1 s */
#define DET_FEATURES 8

struct detector {
	struct imu_sample buf[DET_WINDOW];
	int head;
	int filled;
	int since_run;
	int quiet;
	bool active;
};

void detector_init(struct detector *d);

/* Feed one sample. Returns true once when a movement starts. *confidence is updated on each decision. */
bool detector_push(struct detector *d, const struct imu_sample *s, float *confidence);

/* Forget the window, e.g. after samples were lost. */
void detector_reset_window(struct detector *d);

/* Building blocks, exposed for the parity test against the Python code. */
void features_compute(const struct imu_sample *w, int start, float out[DET_FEATURES]);
float model_run(const float features[DET_FEATURES]);
