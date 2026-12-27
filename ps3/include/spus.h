/* The SPU threads, and what every solver built on them has in common. */
#ifndef SPUS_H
#define SPUS_H

#include <ppu-types.h>
#include "job.h"

#define ADDRESS(p)      ((u32)(size_t)(p))
#define CACHE_ALIGNED   __attribute__((aligned(128)))

typedef struct {
	u32 step;               /* counted from the start of the run */
	u32 compute_us, force_us, integrate_us; /* what these cover is in docs/PROTOCOL.md */
	u32 worker_us[MAX_WORKERS];
} solver_frame;

/* One per SPU. Fill in before a command; the SPU reads it at the start of each. */
extern job_t spu_jobs[MAX_WORKERS];

/* Starts the SPU threads. Returns 0, or the system's error code. */
s32 spus_start(void);
void spus_stop(void);

/* Has the first `workers` SPUs carry out a command and waits until all have.
 * Returns 0 if they stopped answering. */
int spus_run(u32 command, u32 workers);

/* Time each SPU has been busy since the last reset, and the conversion of timebase ticks. */
void spus_reset_times(void);
void spus_report(solver_frame *frame, u64 total_ticks, u64 force_ticks);

/* The slice of `padded` particles that worker i of n gets, in whole chunks. */
static inline u32 slice_start(u32 padded, u32 i, u32 n)
{
	return padded / CHUNK * i / n * CHUNK;
}

#endif
