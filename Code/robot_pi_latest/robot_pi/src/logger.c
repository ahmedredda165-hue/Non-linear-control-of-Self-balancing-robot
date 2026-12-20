/* logger.c */
#include "logger.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int logger_init(Logger *lg, size_t capacity)
{
    lg->rows = calloc(capacity, sizeof(LogRow));
    lg->count = 0;
    lg->capacity = lg->rows ? capacity : 0;
    lg->full_warned = 0;
    if (lg->rows) memset(lg->rows, 0, capacity * sizeof(LogRow)); /* touch pages now (mlockall) */
    return lg->rows ? 0 : -1;
}

void logger_add(Logger *lg, const LogRow *r)
{
    if (lg->count < lg->capacity) {
        lg->rows[lg->count++] = *r;
    } else if (!lg->full_warned) {
        lg->full_warned = 1;
        fprintf(stderr, "log buffer full - later samples are not logged\n");
    }
}

int logger_write_csv(const Logger *lg, const char *path)
{
    size_t i;
    FILE *f = fopen(path, "w");
    if (!f) {
        perror(path);
        return -1;
    }
    fprintf(f, "t,seq,flags,missed,theta,thetadot,x_est,xdot_est,s,tau,duty,vbat,rtt_us,uno_loop_us,pi_us\n");
    for (i = 0; i < lg->count; i++) {
        const LogRow *r = &lg->rows[i];
        fprintf(f, "%.6f,%u,%u,%u,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.4f,%.3f,%u,%u,%u\n",
                r->t, r->seq, r->flags, r->missed, r->theta, r->thetadot, r->x, r->xdot, r->s, r->tau, r->duty, r->vbat, r->rtt_us, r->uno_loop_us, r->pi_us);
    }
    fclose(f);
    return 0;
}

void logger_free(Logger *lg)
{
    free(lg->rows);
    lg->rows = NULL;
    lg->count = lg->capacity = 0;
}
