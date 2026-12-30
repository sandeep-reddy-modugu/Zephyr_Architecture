/*
 * MQTT link: takes messages from the 100 Hz loop and sends them from its own thread.
 * Telemetry is sent once (QoS 0) and dropped when there is no connection. Movement events are kept until
 * the broker confirms them (QoS 1), so one can arrive late or, rarely, twice with the same seq.
 */
#include <stdio.h>
#include <string.h>
#include <zephyr/app_version.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/dhcpv4.h>
#include <zephyr/net/mqtt.h>
#include <zephyr/net/socket.h>

#include "node.h"
#include "outbox.h"
#include "platform.h"

LOG_MODULE_REGISTER(link, LOG_LEVEL_INF);

#define ACK_TIMEOUT_MS 10000
#define WATCHDOG_MS    60000 /* longer than a failed name lookup and connection attempt */

struct msg {
	char topic[12];
	uint16_t len;
	char data[CONFIG_NODE_MAX_PAYLOAD];
};

K_MSGQ_DEFINE(queue, sizeof(struct msg), 8, 4);
static K_SEM_DEFINE(wake, 0, 1); /* something to send */

static struct outbox outbox;
static struct k_spinlock outbox_lock;

/* The event sent but not yet confirmed. Used by the link thread only. */
static struct {
	bool active;
	uint32_t seq;
	uint16_t message_id;
	int64_t sent_ms;
} inflight;

static struct mqtt_client client;
static struct sockaddr_storage broker;
static struct node_settings cfg;
static uint8_t rx_buf[256], tx_buf[256];
static char client_id[24];
static char status_topic[sizeof(cfg.topic) + sizeof("/status")];
static volatile bool connected;
static atomic_t restart;

bool link_connected(void)
{
	return connected;
}

void link_restart(void)
{
	atomic_set(&restart, 1);
}

int link_publish(void *ctx, const char *topic, const char *payload, size_t len)
{
	static struct msg m, dropped; /* only called from the sampling loop */

	if (!connected) {
		return -ENOTCONN;
	}
	if (len > sizeof(m.data) || strlen(topic) >= sizeof(m.topic)) {
		return -EMSGSIZE;
	}
	strcpy(m.topic, topic);
	memcpy(m.data, payload, len);
	m.len = len;
	while (k_msgq_put(&queue, &m, K_NO_WAIT) != 0) {
		k_msgq_get(&queue, &dropped, K_NO_WAIT); /* full: newest data wins */
	}
	k_sem_give(&wake);
	return 0;
}

void link_report(void *ctx, const struct motion_event *event)
{
	K_SPINLOCK(&outbox_lock) {
		outbox_push(&outbox, event, k_uptime_get());
	}
	k_sem_give(&wake);
}

void link_backlog(int *waiting, uint32_t *dropped)
{
	K_SPINLOCK(&outbox_lock) {
		*waiting = outbox.count;
		*dropped = outbox.dropped;
	}
}

static void on_event(struct mqtt_client *c, const struct mqtt_evt *e)
{
	if (e->type == MQTT_EVT_CONNACK && e->result == 0) {
		connected = true;
	} else if (e->type == MQTT_EVT_DISCONNECT) {
		connected = false;
	} else if (e->type == MQTT_EVT_PUBACK && e->result == 0 && inflight.active &&
		   e->param.puback.message_id == inflight.message_id) {
		inflight.active = false;
		K_SPINLOCK(&outbox_lock) {
			outbox_ack(&outbox, inflight.seq);
		}
	}
}

static int resolve(void)
{
	const struct zsock_addrinfo hints = {.ai_family = AF_INET, .ai_socktype = SOCK_STREAM};
	struct zsock_addrinfo *res = NULL;
	char port[6];
	int rc;

	snprintf(port, sizeof(port), "%u", cfg.port);
	rc = zsock_getaddrinfo(cfg.broker, port, &hints, &res);
	if (rc != 0 || res == NULL) {
		return -EHOSTUNREACH;
	}
	memcpy(&broker, res->ai_addr, res->ai_addrlen);
	zsock_freeaddrinfo(res);
	return 0;
}

static int wait_readable(int timeout_ms)
{
	struct zsock_pollfd p = {.fd = client.transport.tcp.sock, .events = ZSOCK_POLLIN};

	return zsock_poll(&p, 1, timeout_ms);
}

static int link_open(void)
{
	/* The broker publishes this for us if we disappear. */
	static struct mqtt_utf8 will_message = MQTT_UTF8_LITERAL("{\"online\":false}");
	static struct mqtt_topic will_topic;
	const struct zsock_timeval tv = {.tv_sec = 3};
	const int one = 1;
	int rc = resolve();

	if (rc) {
		return rc;
	}
	mqtt_client_init(&client);
	client.broker = &broker;
	client.evt_cb = on_event;
	client.client_id.utf8 = (uint8_t *)client_id;
	client.client_id.size = strlen(client_id);
	client.protocol_version = MQTT_VERSION_3_1_1;
	client.rx_buf = rx_buf;
	client.rx_buf_size = sizeof(rx_buf);
	client.tx_buf = tx_buf;
	client.tx_buf_size = sizeof(tx_buf);
	client.transport.type = MQTT_TRANSPORT_NON_SECURE;

	will_topic.topic.utf8 = (uint8_t *)status_topic;
	will_topic.topic.size = snprintf(status_topic, sizeof(status_topic), "%s/status", cfg.topic);
	will_topic.qos = MQTT_QOS_1_AT_LEAST_ONCE;
	client.will_topic = &will_topic;
	client.will_message = &will_message;
	client.will_retain = 1;

	rc = mqtt_connect(&client);
	if (rc) {
		return rc;
	}
	/* A pulled cable must not block us for minutes; an alert must not wait for more data. */
	(void)zsock_setsockopt(client.transport.tcp.sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
	(void)zsock_setsockopt(client.transport.tcp.sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

	if (wait_readable(5000) > 0) {
		mqtt_input(&client);
	}
	if (!connected) {
		mqtt_abort(&client);
		return -ECONNREFUSED;
	}
	return 0;
}

static int send_msg(const struct msg *m)
{
	char topic[sizeof(cfg.topic) + sizeof(m->topic) + 1];
	struct mqtt_publish_param p = {0};

	p.message.topic.topic.size = snprintf(topic, sizeof(topic), "%s/%s", cfg.topic, m->topic);
	p.message.topic.topic.utf8 = (uint8_t *)topic;
	p.message.topic.qos = MQTT_QOS_0_AT_MOST_ONCE;
	p.message.payload.data = (uint8_t *)m->data;
	p.message.payload.len = m->len;
	return mqtt_publish(&client, &p);
}

static int send_online(void)
{
	char b[96];
	struct mqtt_publish_param p = {.retain_flag = 1};

	p.message.topic.topic.utf8 = (uint8_t *)status_topic;
	p.message.topic.topic.size = strlen(status_topic);
	p.message.payload.data = (uint8_t *)b;
	p.message.payload.len = snprintf(b, sizeof(b), "{\"online\":true,\"firmware\":\"%s\",\"last_reset\":\"%s\"}",
					 APP_VERSION_STRING, health_reset_reason());
	return mqtt_publish(&client, &p);
}

/* Send the oldest undelivered event, one at a time. */
static int send_event(void)
{
	char topic[sizeof(cfg.topic) + sizeof("/motion")];
	char b[128];
	struct mqtt_publish_param p = {0};
	struct outbox_entry e;
	bool found = false;
	const int64_t now = k_uptime_get();

	if (inflight.active) {
		return now - inflight.sent_ms > ACK_TIMEOUT_MS ? -ETIMEDOUT : 0;
	}
	K_SPINLOCK(&outbox_lock) {
		found = outbox_peek(&outbox, &e);
	}
	if (!found) {
		return 0;
	}
	inflight.active = true;
	inflight.seq = e.event.seq;
	inflight.message_id = e.event.seq % UINT16_MAX + 1; /* 0 is not allowed */
	inflight.sent_ms = now;

	p.message_id = inflight.message_id;
	p.message.topic.qos = MQTT_QOS_1_AT_LEAST_ONCE;
	p.message.topic.topic.size = snprintf(topic, sizeof(topic), "%s/motion", cfg.topic);
	p.message.topic.topic.utf8 = (uint8_t *)topic;
	p.message.payload.data = (uint8_t *)b;
	p.message.payload.len = node_format_motion(b, sizeof(b), &e.event, (uint32_t)MAX(now - e.time_ms, 0));
	return mqtt_publish(&client, &p);
}

static void run_connected(int wdt)
{
	static struct msg m;
	int rc;

	inflight.active = false; /* unconfirmed on the last connection: send again */
	rc = send_online();

	while (connected && rc == 0 && !atomic_cas(&restart, 1, 0)) {
		health_alive(wdt);
		k_sem_take(&wake, K_MSEC(200));
		rc = send_event();
		while (rc == 0 && k_msgq_get(&queue, &m, K_NO_WAIT) == 0) {
			rc = send_msg(&m);
		}
		if (rc == 0 && wait_readable(0) > 0) {
			rc = mqtt_input(&client);
		}
		if (rc == 0) {
			rc = mqtt_live(&client);
			rc = rc == -EAGAIN ? 0 : rc; /* "nothing to do yet" */
		}
	}
	if (connected) {
		mqtt_abort(&client);
	}
	connected = false;
	LOG_WRN("disconnected from broker (%d)", rc);
}

static void link_thread(void *a, void *b, void *c)
{
	const int wdt = health_watch(WATCHDOG_MS);

	while (1) {
		int rc;

		health_alive(wdt);
		atomic_clear(&restart);
		settings_load_node(&cfg);
		k_msgq_purge(&queue);
		rc = link_open();
		if (rc == 0) {
			LOG_INF("connected to %s:%u as %s, publishing to %s/...", cfg.broker, cfg.port, client_id,
				cfg.topic);
			run_connected(wdt);
		} else {
			LOG_WRN("no connection to %s:%u (%d), retrying", cfg.broker, cfg.port, rc);
		}
		for (int i = 0; i < 20 && !atomic_get(&restart); i++) {
			k_msleep(100);
		}
	}
}
K_THREAD_DEFINE(link_tid, 4096, link_thread, NULL, NULL, NULL, 7, 0, K_TICKS_FOREVER);

#if defined(CONFIG_NET_DHCPV4)
static struct net_mgmt_event_callback ip_cb;

static void on_ip(struct net_mgmt_event_callback *cb, uint64_t event, struct net_if *iface)
{
	char a[NET_IPV4_ADDR_LEN];
	const struct net_if_ipv4 *v4 = iface->config.ip.ipv4;

	LOG_INF("node address: %s", net_addr_ntop(AF_INET, &v4->unicast[0].ipv4.address.in_addr, a, sizeof(a)));
}

static void ip_init(void)
{
	struct net_if *iface = net_if_get_default();
	struct in_addr ip, mask;

	net_mgmt_init_event_callback(&ip_cb, on_ip, NET_EVENT_IPV4_ADDR_ADD);
	net_mgmt_add_event_callback(&ip_cb);
	if (sizeof(CONFIG_NODE_STATIC_IP) > 1) {
		if (net_addr_pton(AF_INET, CONFIG_NODE_STATIC_IP, &ip) == 0 &&
		    net_addr_pton(AF_INET, "255.255.255.0", &mask) == 0) {
			net_if_ipv4_addr_add(iface, &ip, NET_ADDR_MANUAL, 0);
			net_if_ipv4_set_netmask_by_addr(iface, &ip, &mask);
		} else {
			LOG_ERR("bad CONFIG_NODE_STATIC_IP");
		}
	} else {
		net_dhcpv4_start(iface);
	}
}
#else
static void ip_init(void)
{
}
#endif

int link_init(void)
{
	uint8_t id[12] = {0};

	/* Same board, same id, so that several nodes can share one broker. */
	const ssize_t n = hwinfo_get_device_id(id, sizeof(id));
	uint32_t h = 2166136261u;

	for (ssize_t i = 0; i < n; i++) {
		h = (h ^ id[i]) * 16777619u;
	}
	snprintf(client_id, sizeof(client_id), "imu-node-%08x", h);
	outbox_init(&outbox);
	ip_init();
	k_thread_start(link_tid);
	return 0;
}
