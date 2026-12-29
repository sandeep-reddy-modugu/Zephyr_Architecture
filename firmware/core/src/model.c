/* Small neural network (8 inputs, two ReLU layers, one sigmoid output). Weights: ml/train.py. */
#include <math.h>
#include "detector.h"
#include "model_weights.h"

_Static_assert(MODEL_IN == DET_FEATURES, "model and feature code disagree");

static void dense_relu(const float *in, int n_in, const float *w, const float *b, float *out, int n_out)
{
	for (int o = 0; o < n_out; o++) {
		float s = b[o];

		for (int i = 0; i < n_in; i++) {
			s += w[o * n_in + i] * in[i];
		}
		out[o] = s > 0 ? s : 0;
	}
}

float model_run(const float features[DET_FEATURES])
{
	float x[MODEL_IN], h1[MODEL_H1], h2[MODEL_H2];
	float z = model_b3;

	for (int i = 0; i < MODEL_IN; i++) {
		x[i] = (features[i] - model_mean[i]) / model_std[i];
	}
	dense_relu(x, MODEL_IN, &model_w1[0][0], model_b1, h1, MODEL_H1);
	dense_relu(h1, MODEL_H1, &model_w2[0][0], model_b2, h2, MODEL_H2);
	for (int i = 0; i < MODEL_H2; i++) {
		z += model_w3[i] * h2[i];
	}
	return 1.0f / (1.0f + expf(-z));
}
