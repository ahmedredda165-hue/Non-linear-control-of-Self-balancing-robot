/* logger.h - preallocated in-memory log, written to CSV when the run ends.
 * No file I/O happens inside the control path. */
#ifndef LOGGER_H
#define LOGGER_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    double t;              /* s, from Uno timestamps */
    uint16_t seq;
    uint8_t flags, missed;
    float theta, thetadot; /* rad, rad/s (offset removed) */
    float x, xdot;  /* estimated position (display only) and wheel speed */
    float s, tau, duty;
    float vbat;
    uint16_t rtt_us, uno_loop_us, pi_us;
} LogRow;

typedef struct {
    LogRow *rows;
    size_t count, capacity;
    int full_warned;
} Logger;

int logger_init(Logger *lg, size_t capacity);
void logger_add(Logger *lg, const LogRow *r);
int logger_write_csv(const Logger *lg, const char *path);
void logger_free(Logger *lg);

#endif
