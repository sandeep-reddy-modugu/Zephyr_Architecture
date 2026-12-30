/* Application logic of the sensor node: what to sample, when to publish, when to alert. */
#pragma once
#include "detector.h"
#include "ports.h"

#define NODE_SAMPLE_PERIOD_MS 10 /* the model expects 100 Hz */

struct node_config {
	uint16_t gyro_every;   /* publish gyro every N samples, 10 = 10 Hz */
	uint16_t env_every;    /* publish temperature/humidity every N samples, 100 = 1 Hz */
	bool stream_raw;       /* also publish every IMU sample on "raw", to record training data */
};

struct node {
	struct node_config cfg;
	const struct node_ports *ports;
	struct detector det;
	uint32_t tick;
	uint32_t imu_errors;
	uint32_t env_errors;
	uint32_t movements;
	float last_confidence;
	int raw_len;
	int raw_count;
	char raw[640];
};

void node_init(struct node *n, const struct node_config *cfg, const struct node_ports *ports);

/* Call every NODE_SAMPLE_PERIOD_MS. */
void node_step(struct node *n);

/* Write the "motion" message for an event that happened age_ms ago. Returns its length. */
int node_format_motion(char *b, size_t size, const struct motion_event *event, uint32_t age_ms);
