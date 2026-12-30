#include <math.h>
#include <stdio.h>
#include <string.h>
#include "node.h"

#define RAW_BATCH 10 /* samples per "raw" message */

/* Fixed-point formatting: "%f" is often left out of embedded C libraries. */
static int put(char *b, size_t n, const char *pre, float v, int decimals, const char *post)
{
	const long scale = decimals == 3 ? 1000 : 100;
	const long x = lroundf(v * scale);
	const long a = x < 0 ? -x : x;

	return snprintf(b, n, "%s%s%ld.%0*ld%s", pre, x < 0 ? "-" : "", a / scale, decimals, a % scale, post);
}

void node_init(struct node *n, const struct node_config *cfg, const struct node_ports *ports)
{
	memset(n, 0, sizeof(*n));
	n->cfg = *cfg;
	n->ports = ports;
	detector_init(&n->det);
}

static void send(struct node *n, const char *topic, const char *b, int len)
{
	(void)n->ports->publish(n->ports->ctx, topic, b, (size_t)len);
}

static void publish_gyro(struct node *n, const struct imu_sample *s)
{
	char b[80];
	int l = put(b, sizeof(b), "{\"x\":", s->gyro[0], 2, ",");

	l += put(b + l, sizeof(b) - l, "\"y\":", s->gyro[1], 2, ",");
	l += put(b + l, sizeof(b) - l, "\"z\":", s->gyro[2], 2, "}");
	send(n, "gyro", b, l);
}

static void publish_env(struct node *n)
{
	struct env_sample e = {0};
	char b[48];

	if (n->ports->env_read(n->ports->ctx, &e) < 0) {
		n->env_errors++;
		return;
	}
	if (e.has_temperature) {
		send(n, "temperature", b, put(b, sizeof(b), "{\"temperature\":", e.temperature, 2, "}"));
	}
	if (e.has_humidity) {
		send(n, "humidity", b, put(b, sizeof(b), "{\"humidity\":", e.humidity, 2, "}"));
	}
}

static void stream_raw(struct node *n, const struct imu_sample *s)
{
	for (int k = 0; k < 6; k++) {
		const float v = k < 3 ? s->acc[k] : s->gyro[k - 3];

		n->raw_len += put(n->raw + n->raw_len, sizeof(n->raw) - n->raw_len, "", v, k < 3 ? 3 : 2,
				  k < 5 ? "," : "\n");
	}
	if (++n->raw_count == RAW_BATCH) {
		send(n, "raw", n->raw, n->raw_len);
		n->raw_len = 0;
		n->raw_count = 0;
	}
}

int node_format_motion(char *b, size_t size, const struct motion_event *event, uint32_t age_ms)
{
	const int l = put(b, size, "{\"event\":\"movement_detected\",\"confidence\":", event->confidence, 2, "");

	return l + snprintf(b + l, size - l, ",\"seq\":%lu,\"age_ms\":%lu}", (unsigned long)event->seq,
			    (unsigned long)age_ms);
}

void node_step(struct node *n)
{
	struct imu_sample s;

	n->tick++;
	if (n->ports->imu_read(n->ports->ctx, &s) < 0) {
		n->imu_errors++;
		detector_reset_window(&n->det);
		n->raw_len = 0; /* never record across a gap */
		n->raw_count = 0;
	} else {
		if (detector_push(&n->det, &s, &n->last_confidence)) {
			n->movements++;
			n->ports->report(n->ports->ctx,
					 &(struct motion_event){n->movements, n->last_confidence});
			if (n->ports->alert) {
				n->ports->alert(n->ports->ctx, n->last_confidence);
			}
		}
		if (n->tick % n->cfg.gyro_every == 0) {
			publish_gyro(n, &s);
		}
		if (n->cfg.stream_raw) {
			stream_raw(n, &s);
		}
	}
	if (n->tick % n->cfg.env_every == 0) {
		publish_env(n);
	}
}
