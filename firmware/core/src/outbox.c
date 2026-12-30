#include <string.h>
#include "outbox.h"

static void remove_oldest(struct outbox *o)
{
	o->head = (o->head + 1) % OUTBOX_SIZE;
	o->count--;
}

void outbox_init(struct outbox *o)
{
	memset(o, 0, sizeof(*o));
}

void outbox_push(struct outbox *o, const struct motion_event *event, int64_t time_ms)
{
	if (o->count == OUTBOX_SIZE) {
		remove_oldest(o);
		o->dropped++;
	}
	o->entry[(o->head + o->count) % OUTBOX_SIZE] = (struct outbox_entry){*event, time_ms};
	o->count++;
}

bool outbox_peek(const struct outbox *o, struct outbox_entry *out)
{
	if (o->count == 0) {
		return false;
	}
	*out = o->entry[o->head];
	return true;
}

void outbox_ack(struct outbox *o, uint32_t seq)
{
	if (o->count > 0 && o->entry[o->head].event.seq == seq) {
		remove_oldest(o);
	}
}
