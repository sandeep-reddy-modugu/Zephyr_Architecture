/*
 * Broker address and topic, stored in the board's "scratch" flash partition. That sector is far
 * away from the program, so the settings survive flashing a new firmware.
 */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>

#include "platform.h"

#define MAGIC 0x4e4f4431 /* "NOD1" */

struct record {
	uint32_t magic;
	struct node_settings s;
	uint32_t crc;
} __aligned(32);

static struct node_settings current;
static bool loaded;
static K_MUTEX_DEFINE(lock);

#if defined(CONFIG_FLASH_MAP) && PARTITION_EXISTS(scratch_partition)
static int store(struct record *r, bool write)
{
	const struct flash_area *fa;
	int rc = flash_area_open(PARTITION_ID(scratch_partition), &fa);

	if (rc) {
		return rc;
	}
	if (write) {
		rc = flash_area_erase(fa, 0, fa->fa_size);
		rc = rc ? rc : flash_area_write(fa, 0, r, sizeof(*r));
	} else {
		rc = flash_area_read(fa, 0, r, sizeof(*r));
	}
	flash_area_close(fa);
	return rc;
}
#else
static int store(struct record *r, bool write)
{
	return -ENOTSUP;
}
#endif

void settings_load_node(struct node_settings *out)
{
	struct record r;

	k_mutex_lock(&lock, K_FOREVER);
	if (!loaded) {
		strcpy(current.broker, CONFIG_NODE_BROKER);
		strcpy(current.topic, CONFIG_NODE_TOPIC);
		current.port = CONFIG_NODE_BROKER_PORT;
		if (store(&r, false) == 0 && r.magic == MAGIC &&
		    r.crc == crc32_ieee((uint8_t *)&r.s, sizeof(r.s))) {
			current = r.s;
		}
		loaded = true;
	}
	*out = current;
	k_mutex_unlock(&lock);
}

int settings_save_node(const struct node_settings *in)
{
	struct record r;
	int rc;

	memset(&r, 0, sizeof(r));
	r.magic = MAGIC;
	r.s = *in;
	r.crc = crc32_ieee((uint8_t *)&r.s, sizeof(r.s));

	k_mutex_lock(&lock, K_FOREVER);
	current = *in;
	loaded = true;
	rc = store(&r, true);
	k_mutex_unlock(&lock);
	return rc;
}
