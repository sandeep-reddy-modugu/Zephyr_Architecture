/*
 * The only things the application needs from the outside world.
 * A platform (Zephyr, STM32 HAL + FreeRTOS, a PC test, ...) fills in struct node_ports.
 * No OS or chip header may ever be included in core/.
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct imu_sample {
	float acc[3];  /* g */
	float gyro[3]; /* deg/s */
};

struct env_sample {
	float temperature; /* deg C */
	float humidity;    /* %RH */
	bool has_temperature;
	bool has_humidity;
};

struct motion_event {
	uint32_t seq;      /* 1, 2, 3 ... since the node started */
	float confidence; /* 0..1 */
};

struct node_ports {
	void *ctx; /* handed back to every call */

	/* Read one sample. Return 0 on success, negative on error. */
	int (*imu_read)(void *ctx, struct imu_sample *out);
	int (*env_read)(void *ctx, struct env_sample *out);

	/* Send one telemetry message; losing one is harmless. topic is relative ("gyro"). Must not block. */
	int (*publish)(void *ctx, const char *topic, const char *payload, size_t len);

	/*
	 * Take over delivery of one movement event. Must not block, and must not lose the event when
	 * the connection is down (see outbox.h). Format it with node_format_motion().
	 */
	void (*report)(void *ctx, const struct motion_event *event);

	/* Local indication of a movement (LED, buzzer). May be NULL. */
	void (*alert)(void *ctx, float confidence);
};
