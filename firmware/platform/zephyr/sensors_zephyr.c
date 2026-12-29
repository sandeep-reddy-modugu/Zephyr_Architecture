/*
 * Real sensors through Zephyr's generic sensor API. The parts are named only in devicetree
 * (sensors/<name>.overlay), through two aliases:
 *   imu0 - any driver with ACCEL_XYZ and GYRO_XYZ
 *   env0 - any driver with AMBIENT_TEMP and, if it has it, HUMIDITY
 */
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "platform.h"

LOG_MODULE_REGISTER(sensors, LOG_LEVEL_INF);

static const struct device *const imu = DEVICE_DT_GET(DT_ALIAS(imu0));
static const struct device *const env = DEVICE_DT_GET(DT_ALIAS(env0));

/* A temperature conversion takes several ms, so it runs beside the 100 Hz loop. */
static struct env_sample env_latest;
static int env_status = -ENODATA;
static struct k_spinlock env_lock;

static void env_work_fn(struct k_work *w);
static K_WORK_DELAYABLE_DEFINE(env_work, env_work_fn);

static void env_work_fn(struct k_work *w)
{
	struct sensor_value v;
	struct env_sample s = {0};
	int rc = sensor_sample_fetch(env);

	if (rc == 0) {
		if (sensor_channel_get(env, SENSOR_CHAN_AMBIENT_TEMP, &v) == 0) {
			s.temperature = sensor_value_to_float(&v);
			s.has_temperature = true;
		}
		if (sensor_channel_get(env, SENSOR_CHAN_HUMIDITY, &v) == 0) {
			s.humidity = sensor_value_to_float(&v);
			s.has_humidity = true;
		}
	}
	K_SPINLOCK(&env_lock) {
		env_latest = s;
		env_status = rc;
	}
	k_work_reschedule(&env_work, K_SECONDS(1));
}

int sensors_env_read(void *ctx, struct env_sample *out)
{
	int rc = 0;

	K_SPINLOCK(&env_lock) {
		*out = env_latest;
		rc = env_status;
	}
	return rc;
}

int sensors_imu_read(void *ctx, struct imu_sample *out)
{
	struct sensor_value a[3], g[3];
	int rc;

	if (!device_is_ready(imu)) {
		return -ENODEV;
	}
	rc = sensor_sample_fetch(imu);
	rc = rc ? rc : sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, a);
	rc = rc ? rc : sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, g);
	if (rc) {
		return rc;
	}
	for (int i = 0; i < 3; i++) {
		out->acc[i] = sensor_value_to_float(&a[i]) / 9.80665f;    /* m/s^2 -> g */
		out->gyro[i] = sensor_value_to_float(&g[i]) * 57.2957795f; /* rad/s -> deg/s */
	}
	return 0;
}

int sensors_init(void)
{
	if (device_is_ready(env)) {
		k_work_reschedule(&env_work, K_NO_WAIT);
	} else {
		LOG_ERR("temperature sensor %s not found", env->name);
	}
	if (!device_is_ready(imu)) {
		return -ENODEV;
	}
	LOG_INF("using IMU %s, temperature %s", imu->name, env->name);
	return 0;
}
