/* What the threads share. The server thread writes app_status and the main thread shows it;
 * a line that is briefly half old and half new does no harm. */
#ifndef APP_H
#define APP_H

#include <ppu-types.h>

typedef struct {
	const char *state;
	char client[24];
	u32 particles, workers;
	u32 frames;             /* frames sent since the app started */
	u32 compute_us;         /* of the last frame */
} app_status_t;

extern volatile int app_quitting;
extern volatile app_status_t app_status;

/* Thread entry point: serves clients until app_quitting. */
void server_run(void *unused);

#endif
