/* Connects the portable application (core/) to Zephyr and runs it at 100 Hz. */
#include <stdlib.h>
#include <string.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include <zephyr/app_version.h>

#include "node.h"
#include "platform.h"

LOG_MODULE_REGISTER(node, LOG_LEVEL_INF);

static struct node node;
static uint32_t late;
static uint32_t step_us_max;

/* LEDs are optional: led0 = connected to the broker, led2 (or led1) = movement. */
static const struct gpio_dt_spec led_link = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led0), gpios, {0});
#if DT_NODE_EXISTS(DT_ALIAS(led2))
static const struct gpio_dt_spec led_alert = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
#else
static const struct gpio_dt_spec led_alert = GPIO_DT_SPEC_GET_OR(DT_ALIAS(led1), gpios, {0});
#endif

static void led(const struct gpio_dt_spec *l, int on)
{
	if (l->port) {
		gpio_pin_set_dt(l, on);
	}
}

static void alert_off(struct k_work *w)
{
	led(&led_alert, 0);
}
static K_WORK_DELAYABLE_DEFINE(alert_off_work, alert_off);

static void alert(void *ctx, float confidence)
{
	LOG_WRN("MOVEMENT DETECTED (%d%%)%s", (int)(confidence * 100),
		link_connected() ? "" : " - will be sent when the broker is back");
	led(&led_alert, 1);
	k_work_reschedule(&alert_off_work, K_SECONDS(1));
}

int main(void)
{
	static const struct node_ports ports = {
		.imu_read = sensors_imu_read,
		.env_read = sensors_env_read,
		.publish = link_publish,
		.report = link_report,
		.alert = alert,
	};
	static const struct node_config cfg = {
		.gyro_every = 10,
		.env_every = 100,
		.stream_raw = IS_ENABLED(CONFIG_NODE_STREAM_RAW),
	};
	struct k_timer tick;
	int wdt;

	LOG_INF("motion node %s", APP_VERSION_STRING);
	health_init();
	if (led_link.port) {
		gpio_pin_configure_dt(&led_link, GPIO_OUTPUT_INACTIVE);
	}
	if (led_alert.port) {
		gpio_pin_configure_dt(&led_alert, GPIO_OUTPUT_INACTIVE);
	}
	if (sensors_init() < 0) {
		LOG_ERR("IMU not found: check the shield/wiring. Carrying on without it.");
	}
	link_init();
	node_init(&node, &cfg, &ports);

	wdt = health_watch(10000);
	k_timer_init(&tick, NULL, NULL);
	k_timer_start(&tick, K_MSEC(NODE_SAMPLE_PERIOD_MS), K_MSEC(NODE_SAMPLE_PERIOD_MS));
	while (1) {
		const uint32_t n = k_timer_status_sync(&tick);
		const uint32_t t0 = k_cycle_get_32();

		late += n > 1 ? n - 1 : 0;
		node_step(&node);
		step_us_max = MAX(step_us_max, k_cyc_to_us_ceil32(k_cycle_get_32() - t0));
		led(&led_link, link_connected());
		health_alive(wdt);
	}
	return 0;
}

/* Serial shell: "node status", "node broker 192.168.1.20 1883", "node topic sensors" */

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	struct node_settings s;
	uint32_t dropped;
	int waiting;

	settings_load_node(&s);
	link_backlog(&waiting, &dropped);
	shell_print(sh, "firmware    %s, last reset: %s", APP_VERSION_STRING, health_reset_reason());
	shell_print(sh, "broker      %s:%u (%s)", s.broker, s.port, link_connected() ? "connected" : "NOT connected");
	shell_print(sh, "base topic  %s", s.topic);
	shell_print(sh, "samples     %u, IMU errors %u, temperature sensor errors %u, late %u", node.tick,
		    node.imu_errors, node.env_errors, late);
	shell_print(sh, "movements   %u, model output now %d%%", node.movements, (int)(node.last_confidence * 100));
	shell_print(sh, "undelivered %d movements waiting, %u dropped", waiting, dropped);
	shell_print(sh, "longest step %u us of %u", step_us_max, NODE_SAMPLE_PERIOD_MS * 1000);
	return 0;
}

static int save(const struct shell *sh, const struct node_settings *s)
{
	const int rc = settings_save_node(s);

	if (rc == -ENOTSUP) {
		shell_warn(sh, "active until reset (no flash area for settings on this board)");
	} else if (rc < 0) {
		shell_error(sh, "could not save: %d", rc);
	} else {
		shell_print(sh, "saved");
	}
	link_restart();
	return 0;
}

static int cmd_broker(const struct shell *sh, size_t argc, char **argv)
{
	struct node_settings s;
	const long port = argc > 2 ? strtol(argv[2], NULL, 10) : 1883;

	settings_load_node(&s);
	if (strlen(argv[1]) >= sizeof(s.broker) || port < 1 || port > 65535) {
		shell_error(sh, "bad address or port");
		return -EINVAL;
	}
	strcpy(s.broker, argv[1]);
	s.port = port;
	return save(sh, &s);
}

static int cmd_topic(const struct shell *sh, size_t argc, char **argv)
{
	struct node_settings s;

	settings_load_node(&s);
	if (strlen(argv[1]) >= sizeof(s.topic) || strpbrk(argv[1], "#+")) {
		shell_error(sh, "bad topic");
		return -EINVAL;
	}
	strcpy(s.topic, argv[1]);
	return save(sh, &s);
}

SHELL_STATIC_SUBCMD_SET_CREATE(node_cmds,
	SHELL_CMD_ARG(status, NULL, "Show what the node is doing", cmd_status, 1, 0),
	SHELL_CMD_ARG(broker, NULL, "<address> [port]  Set the MQTT broker", cmd_broker, 2, 1),
	SHELL_CMD_ARG(topic, NULL, "<base topic>  Same as in the dashboard", cmd_topic, 2, 0),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(node, &node_cmds, "Sensor node", NULL);
