/* Starts the SPU threads and hands them commands. */

#include <string.h>

#include <ppu-asm.h>
#include <sys/spu.h>
#include <sys/systime.h>

#include "spus.h"

extern const u8 spu_program[]; /* spu_program.S */

#define SPU_TIMEOUT_S   30  /* one SPU alone takes about 22 for the most gravity there can be */

job_t spu_jobs[MAX_WORKERS] CACHE_ALIGNED;
static volatile job_done_t done[MAX_WORKERS];
static u32 sequence[MAX_WORKERS]; /* commands sent to each SPU */
static u64 busy[MAX_WORKERS];

static sysSpuImage image;
static sys_spu_group_t group;
static sys_spu_thread_t threads[MAX_WORKERS];

s32 spus_start(void)
{
	sysSpuThreadAttribute attribute = { "solver", 8, SPU_THREAD_ATTR_NONE };
	sysSpuThreadGroupAttribute group_attribute = { 8, "solver", 0, { 0 } };
	sysSpuThreadArgument argument;
	s32 error;
	u32 i;

	error = sysSpuInitialize(MAX_WORKERS, 0);
	if (error) return error;
	error = sysSpuImageImport(&image, spu_program, 0);
	if (error) return error;
	error = sysSpuThreadGroupCreate(&group, MAX_WORKERS, 100, &group_attribute);
	if (error) return error;

	for (i = 0; i < MAX_WORKERS; i++) {
		memset(&argument, 0, sizeof(argument));
		argument.arg0 = ADDRESS(&spu_jobs[i]);
		argument.arg1 = ADDRESS(&done[i]);
		error = sysSpuThreadInitialize(&threads[i], group, i, &image, &attribute, &argument);
		if (error) return error;
		error = sysSpuThreadSetConfiguration(threads[i], SPU_SIGNAL1_OVERWRITE | SPU_SIGNAL2_OVERWRITE);
		if (error) return error;
	}
	return sysSpuThreadGroupStart(group);
}

void spus_stop(void)
{
	u32 i, cause, status;

	for (i = 0; i < MAX_WORKERS; i++) sysSpuThreadWriteSignal(threads[i], 0, COMMAND_QUIT);
	sysSpuThreadGroupJoin(group, &cause, &status);
	sysSpuThreadGroupDestroy(group);
	sysSpuImageClose(&image);
}

int spus_run(u32 command, u32 workers)
{
	const u64 deadline = __gettime() + SPU_TIMEOUT_S * sysGetTimebaseFrequency();
	u32 i;

	__asm__ volatile("sync" ::: "memory"); /* our stores first, then the signal */
	for (i = 0; i < workers; i++) {
		sequence[i]++;
		if (sysSpuThreadWriteSignal(threads[i], 0, command)) return 0;
	}
	for (i = 0; i < workers; i++) {
		while (done[i].sequence != sequence[i]) {
			__asm__ volatile("or 31,31,31"); /* let the other hardware thread go first */
			if (__gettime() > deadline) return 0;
		}
	}
	__asm__ volatile("lwsync" ::: "memory"); /* results are read after the flags */
	for (i = 0; i < workers; i++) busy[i] += done[i].ticks;
	return 1;
}

void spus_reset_times(void)
{
	memset(busy, 0, sizeof(busy));
}

void spus_report(solver_frame *frame, u64 total, u64 force)
{
	const u64 frequency = sysGetTimebaseFrequency();
	u32 i;

	frame->compute_us = total * 1000000 / frequency;
	frame->force_us = force * 1000000 / frequency;
	frame->integrate_us = (total - force) * 1000000 / frequency;
	/* An SPU's decrementer runs at the PPU's timebase frequency. */
	for (i = 0; i < MAX_WORKERS; i++) frame->worker_us[i] = busy[i] * 1000000 / frequency;
}
