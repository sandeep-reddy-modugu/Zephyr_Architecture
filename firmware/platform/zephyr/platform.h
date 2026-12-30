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
void link_report(void *ctx, const struct motion_event *event);
void link_backlog(int *waiting, uint32_t *dropped);
bool link_connected(void);
void link_restart(void);

/* health.c: a thread that calls health_watch() must call health_alive() within the timeout, or the board restarts */
void health_init(void);
int health_watch(uint32_t timeout_ms);
void health_alive(int channel);
const char *health_reset_reason(void);

/* settings.c: kept in flash, changed from the serial shell */
struct node_settings {
	char broker[64];
	char topic[32];
	uint16_t port;
};
void settings_load_node(struct node_settings *out);
int settings_save_node(const struct node_settings *in);
