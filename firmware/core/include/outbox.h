/*
 * Movement events waiting to be delivered. An event stays here until the receiver has confirmed it,
 * so it survives a lost connection. Not thread-safe: the platform must lock around these calls.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "ports.h"

#define OUTBOX_SIZE 32

struct outbox_entry {
	struct motion_event event;
	int64_t time_ms; /* when it happened, on the platform's own clock */
};

struct outbox {
	struct outbox_entry entry[OUTBOX_SIZE];
	int head; /* oldest */
	int count;
	uint32_t dropped;
};

void outbox_init(struct outbox *o);

/* Add an event. If the outbox is full, the oldest one is dropped and counted. */
void outbox_push(struct outbox *o, const struct motion_event *event, int64_t time_ms);

/* Copy the oldest event without removing it. Returns false if there is none. */
bool outbox_peek(const struct outbox *o, struct outbox_entry *out);

/* Event seq was delivered. Ignored if it is no longer the oldest, i.e. it was dropped meanwhile. */
void outbox_ack(struct outbox *o, uint32_t seq);
