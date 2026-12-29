/* Services the Zephyr platform offers to main.c. Each one lives in its own file and can be swapped. */
#pragma once
#include <stdbool.h>
#include "ports.h"

/* sensors_zephyr.c (real parts, chosen in devicetree) or sensors_sim.c */
int sensors_init(void);
int sensors_imu_read(void *ctx, struct imu_sample *out);
int sensors_env_read(void *ctx, struct env_sample *out);

/* link_mqtt.c */
int link_init(void);
int link_publish(void *ctx, const char *topic, const char *payload, size_t len);
bool link_connected(void);
void link_restart(void);

/* settings.c: kept in flash, changed from the serial shell */
struct node_settings {
	char broker[64];
	char topic[32];
	uint16_t port;
};
void settings_load_node(struct node_settings *out);
int settings_save_node(const struct node_settings *in);
