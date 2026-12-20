/* params.c - load "name = value" lines from the config file */
#include "params.h"

#include <ctype.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    const char *name;
    size_t offset;
} Field;

#define F(n) {#n, offsetof(RobotParams, n)}
static const Field fields[] = {
    F(M), F(m), F(l), F(R), F(J), F(I), F(cw), F(g), F(tau_max),
    F(lambda_b), F(lambda_bv), F(K_b), F(phi_b),
    F(Ra), F(Kt), F(Ke), F(N), F(duty_max), F(v_drop), F(vbat_nominal), F(vbat_min),
    F(theta_offset_deg), F(arm_window_deg), F(auto_arm_hold_s),
};
#undef F
#define NFIELDS (sizeof(fields) / sizeof(fields[0]))

void params_defaults(RobotParams *p)
{
    memset(p, 0, sizeof(*p));
    /* Team 11 robot (M, m, R measured; l, J, I still the proposal's Table I values) */
    p->M = 0.55; p->m = 0.60; p->l = 0.15; p->R = 0.0325;
    p->J = 5e-4; p->I = 0.01; p->cw = 1e-3; p->g = 9.81;
    p->tau_max = 0.15;          /* 2 x TT motor stall torque at ~5.8 V */
    /* Balance SMC, tutorial design s = (d/dt + 8)^2 z1 */
    p->lambda_b = 5.4951; p->lambda_bv = 3.4580; p->K_b = 8.0; p->phi_b = 1.0;
    /* Motors: yellow TT 130, 1:48 (datasheet values) */
    p->Ra = 5.0; p->Kt = 0.00136; p->Ke = 0.00522; p->N = 48.0;
    p->duty_max = 0.7; p->v_drop = 2.0; p->vbat_nominal = 11.1; p->vbat_min = 10.5;
    /* Sensing and arming */
    p->theta_offset_deg = -4.0; p->arm_window_deg = 5.0; p->auto_arm_hold_s = 1.0;
    strcpy(p->port, "/dev/robot_uno");
    p->baud = 500000;
}

int params_set(RobotParams *p, const char *name, const char *value)
{
    char *end;
    size_t i;
    if (strcmp(name, "port") == 0) {
        snprintf(p->port, sizeof(p->port), "%s", value);
        return 0;
    }
    if (strcmp(name, "baud") == 0) {
        p->baud = atoi(value);
        return p->baud > 0 ? 0 : -1;
    }
    for (i = 0; i < NFIELDS; i++) {
        if (strcmp(name, fields[i].name) == 0) {
            double v = strtod(value, &end);
            if (end == value) return -1;
            *(double *)((char *)p + fields[i].offset) = v;
            return 0;
        }
    }
    return -1;
}

/* Settings of the removed encoder / position mode. Old robot.conf files may still
 * contain them, so they are skipped instead of stopping the program. */
static int is_retired(const char *name)
{
    static const char *const retired[] = {"balance_only", "lambda0", "lambda1", "lambda2", "lambda3",
                                          "K", "phi", "enc_cpr", "xdot_cutoff_hz", "v_max"};
    size_t i;
    for (i = 0; i < sizeof(retired) / sizeof(retired[0]); i++)
        if (strcmp(name, retired[i]) == 0) return 1;
    return 0;
}

static char *trim(char *s)
{
    char *e;
    while (isspace((unsigned char)*s)) s++;
    e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = '\0';
    return s;
}

int params_load(RobotParams *p, const char *path)
{
    char line[256];
    int lineno = 0, errors = 0;
    FILE *f = fopen(path, "r");
    if (!f) {
        perror(path);
        return -1;
    }
    while (fgets(line, sizeof(line), f)) {
        char *hash, *eq, *name, *value;
        lineno++;
        if ((hash = strchr(line, '#'))) *hash = '\0';
        name = trim(line);
        if (*name == '\0') continue;
        eq = strchr(name, '=');
        if (!eq) {
            fprintf(stderr, "%s:%d: expected 'name = value'\n", path, lineno);
            errors++;
            continue;
        }
        *eq = '\0';
        value = trim(eq + 1);
        name = trim(name);
        if (is_retired(name)) continue; /* old encoder/position settings: ignored */
        if (params_set(p, name, value) != 0) {
            fprintf(stderr, "%s:%d: unknown or invalid '%s'\n", path, lineno, name);
            errors++;
        }
    }
    fclose(f);
    return errors ? -1 : 0;
}

void params_print(const RobotParams *p, FILE *f)
{
    size_t i;
    for (i = 0; i < NFIELDS; i++)
        fprintf(f, "  %-17s = %g\n", fields[i].name,
                *(const double *)((const char *)p + fields[i].offset));
    fprintf(f, "  %-17s = %s\n  %-17s = %d\n", "port", p->port, "baud", p->baud);
}
