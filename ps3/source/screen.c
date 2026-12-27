#include <malloc.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <ppu-types.h>
#include <rsx/gcm_sys.h>
#include <rsx/rsx.h>
#include <sysutil/video.h>

#include "font.h"
#include "screen.h"

#define COMMAND_SIZE    0x80000
#define HOST_SIZE       (1024 * 1024)
#define BUFFERS         2
#define LABEL           255
#define BACKGROUND      0x000b0e14
#define TEXT            0x00e8eef7

static gcmContextData *context;
static void *host_memory;
static u32 *pixels[BUFFERS];
static u32 width, height, scale, current;

static char text[SCREEN_ROWS][SCREEN_COLUMNS + 1];
static char shown[BUFFERS][SCREEN_ROWS][SCREEN_COLUMNS + 1]; /* what each buffer has on it */

static void wait_until_idle(void)
{
	static u32 value = 1;

	value++;
	rsxSetWriteBackendLabel(context, LABEL, value);
	rsxFlushBuffer(context);
	while (*(vu32 *)gcmGetLabelAddress(LABEL) != value) usleep(30);
}

int screen_start(void)
{
	videoState state;
	videoResolution resolution;
	videoConfiguration configuration;
	u32 i, j, offset;

	host_memory = memalign(1024 * 1024, HOST_SIZE);
	if (!host_memory) return 0;
	rsxInit(&context, COMMAND_SIZE, HOST_SIZE, host_memory);
	if (!context) return 0;

	if (videoGetState(0, 0, &state) != 0 || state.state != 0) return 0;
	if (videoGetResolution(state.displayMode.resolution, &resolution) != 0) return 0;
	width = resolution.width;
	height = resolution.height;
	scale = height / 240;
	if (scale < 1) scale = 1;

	memset(&configuration, 0, sizeof(configuration));
	configuration.resolution = state.displayMode.resolution;
	configuration.format = VIDEO_BUFFER_FORMAT_XRGB;
	configuration.pitch = width * 4;
	configuration.aspect = state.displayMode.aspect;
	wait_until_idle();
	if (videoConfigure(0, &configuration, NULL, 0) != 0) return 0;

	gcmSetFlipMode(GCM_FLIP_VSYNC);
	for (i = 0; i < BUFFERS; i++) {
		pixels[i] = rsxMemalign(64, width * height * 4);
		if (!pixels[i] || rsxAddressToOffset(pixels[i], &offset) != 0) return 0;
		if (gcmSetDisplayBuffer(i, offset, width * 4, width, height) != 0) return 0;
		for (j = 0; j < width * height; j++) pixels[i][j] = BACKGROUND;
	}

	gcmResetFlipStatus();
	gcmSetFlip(context, BUFFERS - 1);
	rsxFlushBuffer(context);
	gcmSetWaitFlip(context);
	return 1;
}

void screen_stop(void)
{
	gcmSetWaitFlip(context);
	rsxFinish(context, 1);
}

void screen_print(int row, const char *format, ...)
{
	va_list arguments;

	va_start(arguments, format);
	vsnprintf(text[row], sizeof(text[row]), format, arguments);
	va_end(arguments);
}

static void draw_row(u32 *buffer, int row)
{
	const u32 cell_width = FONT_WIDTH + 1, line_height = FONT_HEIGHT + 5;
	const u32 left = width / 12, top = height / 8 + row * line_height * scale;
	const u32 length = strlen(text[row]);
	u32 px, py;

	for (py = 0; py < FONT_HEIGHT * scale && top + py < height; py++) {
		u32 *line = buffer + (top + py) * width + left;
		for (px = 0; px < SCREEN_COLUMNS * cell_width * scale && left + px < width; px++) {
			const u32 column = px / scale;
			const u32 at = column / cell_width;
			int on = 0;
			if (at < length) on = font_pixel(text[row][at], column % cell_width, py / scale);
			line[px] = on ? TEXT : BACKGROUND;
		}
	}
}

void screen_flip(void)
{
	int row;

	while (gcmGetFlipStatus() != 0) usleep(200);
	gcmResetFlipStatus();

	for (row = 0; row < SCREEN_ROWS; row++) {
		if (strcmp(text[row], shown[current][row]) == 0) continue;
		draw_row(pixels[current], row);
		strcpy(shown[current][row], text[row]);
	}
	__asm__ volatile("sync" ::: "memory");

	if (gcmSetFlip(context, current) == 0) {
		rsxFlushBuffer(context);
		gcmSetWaitFlip(context);
	}
	current = (current + 1) % BUFFERS;
}
