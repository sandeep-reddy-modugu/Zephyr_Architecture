/*
 * Simulated sensors: lets you test the model, network and dashboard before the real ones arrive.
 * A jolt happens every CONFIG_NODE_SIM_JOLT_PERIOD seconds and whenever the user button is pressed.
 */
#include <math.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>

#include "node.h"
#include "platform.h"

LOG_MODULE_REGISTER(sensors, LOG_LEVEL_INF);

static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET_OR(DT_ALIAS(sw0), gpios, {0});
static uint32_t n;
static uint32_t jolt_at;
static bool was_pressed;

static float noise(float amplitude)
{
	return amplitude * ((int32_t)sys_rand32_get() / 2147483648.0f);
}

int sensors_imu_read(void *ctx, struct imu_sample *out)
{
	const float t = n * (NODE_SAMPLE_PERIOD_MS / 1000.0f);
	const uint32_t period = CONFIG_NODE_SIM_JOLT_PERIOD * 1000 / NODE_SAMPLE_PERIOD_MS;
	const bool pressed = button.port && gpio_pin_get_dt(&button) > 0;
	float ring = 0;

	n++;
	if ((pressed && !was_pressed) || (period && n % period == 0)) {
		jolt_at = n;
		LOG_INF("simulating a jolt");
	}
	was_pressed = pressed;
	if (jolt_at && n - jolt_at < 60) {
		const float dt = (n - jolt_at) * (NODE_SAMPLE_PERIOD_MS / 1000.0f);

		ring = expf(-dt / 0.05f) * cosf(75.0f * dt);
	}
	out->acc[0] = noise(0.006f) + 1.2f * ring;
	out->acc[1] = noise(0.006f);
	out->acc[2] = 1.0f + noise(0.006f) + 0.8f * ring;
	out->gyro[0] = 3.0f * sinf(t * 0.5f) + noise(0.2f) + 90.0f * ring;
	out->gyro[1] = 2.0f * cosf(t * 0.3f) + noise(0.2f) - 40.0f * ring;
	out->gyro[2] = noise(0.2f);
	return 0;
}

int sensors_env_read(void *ctx, struct env_sample *out)
{
	const float t = n * (NODE_SAMPLE_PERIOD_MS / 1000.0f);

	*out = (struct env_sample){22.0f + 2.0f * sinf(t / 60) + noise(0.05f),
				   45.0f + 5.0f * sinf(t / 90) + noise(0.2f), true, true};
	return 0;
}

int sensors_init(void)
{
	if (button.port) {
		gpio_pin_configure_dt(&button, GPIO_INPUT);
	}
	LOG_WRN("SIMULATED sensors - the values are not real");
	return 0;
}
