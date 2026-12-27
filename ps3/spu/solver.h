/* Shared by the parts of the SPU program. */
#ifndef SOLVER_H
#define SOLVER_H

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include "job.h"

#define TAG         1
#define MAX_DMA     16384
#define VECTORS     (MAX_PARTICLES / 4)

/* Room for four numbers per particle: half of the SPU's memory. Each solver uses it as it
 * likes, and must fetch what it needs again after its LOAD command. */
extern vec_float4 big[4][VECTORS];

/* The same for buffers and smaller things: 38 KB. */
#define MORE_VECTORS    2400
extern vec_float4 more[MORE_VECTORS];

extern job_t job; /* fetched before every command */

void wait_for_dma(void);
void get(void *to, uint32_t from, uint32_t size);
void put(const void *from, uint32_t to, uint32_t size);

/* The same for up to MAX_DMA bytes, under a tag that can be waited for separately. Each starts
 * only when earlier transfers with that tag are done. */
void start_get(void *to, uint32_t from, uint32_t size, uint32_t tag);
void start_put(const void *from, uint32_t to, uint32_t size, uint32_t tag);
void wait_for(uint32_t tag);

/* The same as slice_start in spus.h. */
static inline uint32_t slice_start(uint32_t padded, uint32_t i, uint32_t n)
{
	return padded / CHUNK * i / n * CHUNK;
}

void gravity_command(uint32_t command);
void liquid_command(uint32_t command);
void bodies_command(uint32_t command);
void rigid_command(uint32_t command);

static inline __attribute__((always_inline)) float add_up(vec_float4 v)
{
	return spu_extract(v, 0) + spu_extract(v, 1) + spu_extract(v, 2) + spu_extract(v, 3);
}

/* 1 / sqrt(v). The estimate is good to 12 bits; one Newton-Raphson step makes it nearly full
 * single precision. */
static inline __attribute__((always_inline)) vec_float4 inverse_root(vec_float4 v)
{
	const vec_float4 e = spu_rsqrte(v);
	const vec_float4 error = spu_nmsub(spu_mul(v, e), e, spu_splats(1.0f));
	return spu_madd(spu_mul(e, spu_splats(0.5f)), error, e);
}

#endif
