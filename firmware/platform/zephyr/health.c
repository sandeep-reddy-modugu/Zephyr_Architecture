/*
 * Restarts the board if a thread stops responding. Each thread has its own software watchdog; the
 * hardware watchdog behind it catches the case where the whole system hangs.
 */
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/task_wdt/task_wdt.h>

#include "platform.h"

LOG_MODULE_REGISTER(health, LOG_LEVEL_INF);

static const char *reason = "unknown";

void health_init(void)
{
	const struct device *hw = DEVICE_DT_GET_OR_NULL(DT_ALIAS(watchdog0));
	uint32_t cause = 0;
	int rc;

	if (hwinfo_get_reset_cause(&cause) == 0) {
		/* Several bits can be set; the most telling one first. */
		reason = cause & RESET_WATCHDOG ? "watchdog"
		       : cause & RESET_SOFTWARE ? "software"
		       : cause & (RESET_POR | RESET_BROWNOUT) ? "power"
		       : cause & RESET_PIN ? "button"
		       : "other";
		(void)hwinfo_clear_reset_cause();
	}
	LOG_INF("last reset: %s", reason);

	if (hw && !device_is_ready(hw)) {
		hw = NULL;
	}
	rc = task_wdt_init(hw);
	if (rc < 0) {
		LOG_ERR("hardware watchdog failed (%d), using the software one only", rc);
		(void)task_wdt_init(NULL);
	}
}

int health_watch(uint32_t timeout_ms)
{
	const int channel = task_wdt_add(timeout_ms, NULL, NULL); /* NULL = reboot */

	if (channel < 0) {
		LOG_ERR("no watchdog for this thread: %d", channel);
	}
	return channel;
}

void health_alive(int channel)
{
	(void)task_wdt_feed(channel);
}

const char *health_reset_reason(void)
{
	return reason;
}
