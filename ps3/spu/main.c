/* The SPU side: waits for commands and passes them to the solver they are for. */

#include "solver.h"

extern void spu_thread_exit(uint32_t);

vec_float4 big[4][VECTORS] __attribute__((aligned(128)));
vec_float4 more[MORE_VECTORS] __attribute__((aligned(128)));
job_t job;
static job_done_t done;

void wait_for(uint32_t tag)
{
	mfc_write_tag_mask(1 << tag);
	mfc_read_tag_status_all();
}

void wait_for_dma(void)
{
	wait_for(TAG);
}

void start_get(void *to, uint32_t from, uint32_t size, uint32_t tag)
{
	mfc_getf(to, from, size, tag, 0, 0);
}

void start_put(const void *from, uint32_t to, uint32_t size, uint32_t tag)
{
	mfc_putf((void *)from, to, size, tag, 0, 0);
}

void get(void *to, uint32_t from, uint32_t size)
{
	char *p = to;
	while (size > 0) {
		uint32_t part = size < MAX_DMA ? size : MAX_DMA;
		mfc_get(p, from, part, TAG, 0, 0);
		p += part;
		from += part;
		size -= part;
	}
}

void put(const void *from, uint32_t to, uint32_t size)
{
	const char *p = from;
	while (size > 0) {
		uint32_t part = size < MAX_DMA ? size : MAX_DMA;
		mfc_put((void *)p, to, part, TAG, 0, 0);
		p += part;
		to += part;
		size -= part;
	}
}

int main(uint64_t job_ea, uint64_t done_ea, uint64_t unused1, uint64_t unused2)
{
	(void)unused1;
	(void)unused2;

	for (;;) {
		uint32_t command = spu_read_signal1();
		if (command == COMMAND_QUIT) break;

		spu_write_decrementer(0xffffffff);
		get(&job, job_ea, sizeof(job));
		wait_for_dma();
		if (command == COMMAND_GRAVITY_LOAD || command == COMMAND_GRAVITY_FORCES) gravity_command(command);
		else if (command >= COMMAND_RIGID_FIRST) rigid_command(command);
		else if (command >= COMMAND_BODIES_FIRST) bodies_command(command);
		else liquid_command(command);

		done.ticks = 0xffffffff - spu_read_decrementer();
		done.sequence++;
		/* The fence puts this after the results in main memory. */
		mfc_putf(&done, done_ea, 16, TAG, 0, 0);
		wait_for_dma();
	}

	spu_thread_exit(0);
	return 0;
}
