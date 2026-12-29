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

struct node_ports {
	void *ctx; /* handed back to every call */

	/* Read one sample. Return 0 on success, negative on error. */
	int (*imu_read)(void *ctx, struct imu_sample *out);
	int (*env_read)(void *ctx, struct env_sample *out);

	/* Send one message. topic is relative ("gyro"); must not block. Negative if not sent. */
	int (*publish)(void *ctx, const char *topic, const char *payload, size_t len);

	/* Local indication of a movement (LED, buzzer). May be NULL. */
	void (*alert)(void *ctx, float confidence);
};
