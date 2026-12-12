/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host stand-in for QNX <sys/slog2.h> (see ../README). */
#ifndef NTO_STUB_SYS_SLOG2_H
#define NTO_STUB_SYS_SLOG2_H

#include <stdint.h>

#define SLOG2_INFO 5
#define SLOG2_MAX_BUFFERS 4

typedef void *slog2_buffer_t;

typedef struct {
	const char *buffer_name;
	int num_pages;
} slog2_buffer_config_t;

typedef struct {
	int num_buffers;
	const char *buffer_set_name;
	uint8_t verbosity_level;
	slog2_buffer_config_t buffer_config[SLOG2_MAX_BUFFERS];
	uint32_t max_retries;
} slog2_buffer_set_config_t;

int slog2_register(const slog2_buffer_set_config_t *config,
		   slog2_buffer_t *handles, uint32_t flags);
int slog2c(slog2_buffer_t buffer, uint16_t code, uint8_t severity,
	   const char *data);

#endif
