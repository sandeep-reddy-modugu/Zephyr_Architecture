/*
 * Runs the real application logic on a PC with fake ports. No board, no RTOS.
 * From firmware/:  sh tests/run.sh
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "node.h"
#include "outbox.h"

static struct imu_sample imu;
static struct env_sample env = {21.5f, 0, true, false};
static int imu_rc, n_gyro, n_temp, n_hum, n_motion, n_raw, n_alert;
static char last_gyro[80], last_temp[48], last_motion[128], last_raw[700];

static int imu_read(void *c, struct imu_sample *o) { (void)c; *o = imu; return imu_rc; }
static int env_read(void *c, struct env_sample *o) { (void)c; *o = env; return 0; }
static void alert(void *c, float p) { (void)c; assert(p >= 0.9f); n_alert++; }
static int publish(void *c, const char *t, const char *p, size_t len)
{
	(void)c;
	assert(strlen(p) == len);
	if (!strcmp(t, "gyro")) { n_gyro++; strcpy(last_gyro, p); }
	else if (!strcmp(t, "temperature")) { n_temp++; strcpy(last_temp, p); }
	else if (!strcmp(t, "humidity")) { n_hum++; }
	else if (!strcmp(t, "raw")) { n_raw++; strcpy(last_raw, p); }
	else { assert(0); }
	return 0;
}

static void report(void *c, const struct motion_event *e)
{
	(void)c;
	n_motion++;
	assert(e->seq == (uint32_t)n_motion);
	assert((size_t)node_format_motion(last_motion, sizeof(last_motion), e, 1500) == strlen(last_motion));
}

static void push(struct outbox *o, uint32_t seq)
{
	outbox_push(o, &(struct motion_event){seq, 0.95f}, seq * 10);
}

static void test_outbox(void)
{
	struct outbox o;
	struct outbox_entry e;

	outbox_init(&o);
	assert(!outbox_peek(&o, &e));
	outbox_ack(&o, 1);                      /* nothing there: no effect */
	assert(o.count == 0);

	push(&o, 1);
	push(&o, 2);
	assert(outbox_peek(&o, &e) && e.event.seq == 1 && e.time_ms == 10);
	assert(outbox_peek(&o, &e) && e.event.seq == 1); /* kept until confirmed */
	outbox_ack(&o, 1);
	outbox_ack(&o, 1);                      /* confirmed twice: must not remove event 2 */
	assert(outbox_peek(&o, &e) && e.event.seq == 2);
	outbox_ack(&o, 2);
	assert(!outbox_peek(&o, &e));

	for (uint32_t s = 1; s <= OUTBOX_SIZE + 3; s++) { /* long outage: the newest are kept */
		push(&o, s);
	}
	assert(o.count == OUTBOX_SIZE && o.dropped == 3);
	outbox_ack(&o, 1);                      /* confirmation of an event dropped meanwhile */
	for (uint32_t s = 4; s <= OUTBOX_SIZE + 3; s++) {
		assert(outbox_peek(&o, &e) && e.event.seq == s);
		outbox_ack(&o, s);
	}
	assert(o.count == 0);
}

static void test_format(void)
{
	char b[128]; /* same size as in link_mqtt.c; worst case must fit */
	const struct motion_event e = {UINT32_MAX, 1.0f};

	node_format_motion(b, sizeof(b), &e, UINT32_MAX);
	assert(!strcmp(b, "{\"event\":\"movement_detected\",\"confidence\":1.00,"
			  "\"seq\":4294967295,\"age_ms\":4294967295}"));
}

static void run(struct node *n, int steps, float jolt)
{
	for (int i = 0; i < steps; i++) {
		const float w = 0.004f * sinf(i * 1.9f);

		imu = (struct imu_sample){{w, -w, 1 + w + jolt * expf(-i / 4.0f) * cosf(i * 1.2f)},
					  {0.5f, -0.25f, 0.1f * sinf(i * 0.7f)}};
		node_step(n);
	}
}

int main(void)
{
	const struct node_ports ports = {0, imu_read, env_read, publish, report, alert};
	const struct node_config cfg = {10, 100, true};
	struct node n;

	test_outbox();
	test_format();

	node_init(&n, &cfg, &ports);
	run(&n, 1000, 0);                       /* 10 s at rest */
	assert(n_motion == 0 && n_gyro == 100 && n_temp == 10 && n_hum == 0 && n_raw == 100);
	assert(!strcmp(last_temp, "{\"temperature\":21.50}"));
	assert(strstr(last_gyro, "{\"x\":0.50,\"y\":-0.25,\"z\":"));
	run(&n, 300, 1.5f);                     /* one knock, one event */
	assert(n_motion == 1 && n_alert == 1);
	run(&n, 300, 1.5f);                     /* a second knock is a second event */
	assert(n_motion == 2);
	printf("%s\n", last_motion);

	imu_rc = -5;                            /* sensor unplugged: no events, still alive */
	run(&n, 200, 1.5f);
	assert(n_motion == 2 && n.imu_errors == 200);
	for (int i = 0; i < 500; i++) {         /* flaky wiring must not corrupt anything */
		imu_rc = i % 7 ? 0 : -5;
		node_step(&n);
	}
	imu_rc = 0;
	run(&n, 300, 0);
	assert(n_motion == 2);

	n.raw_len = n.raw_count = 0;            /* worst-case values must fit the raw buffer */
	for (int i = 0; i < 40; i++) {
		imu = (struct imu_sample){{-16, -16, -16}, {-2000, -2000, -2000}};
		node_step(&n);
	}
	assert(strstr(last_raw, "-16.000,-16.000,-16.000,-2000.00,-2000.00,-2000.00\n"));
	assert(last_raw[strlen(last_raw) - 1] == '\n' && strlen(last_raw) == 510);
	puts("OK");
	return 0;
}
