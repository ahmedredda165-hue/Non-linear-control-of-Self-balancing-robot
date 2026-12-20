/* params.h - robot parameters loaded from config/robot.conf */
#ifndef PARAMS_H
#define PARAMS_H

#include <stdio.h>

typedef struct {
    /* Robot model */
    double M, m, l, R, J, I, cw, g;
    double tau_max; /* total torque limit of both motors [N m] */

    /* Balance SMC: s = lambda_bv * xdot_hat + lambda_b * theta + thetadot */
    double lambda_b, lambda_bv;
    double K_b;   /* switching gain       */
    double phi_b; /* boundary layer width */

    /* Motors and driver (eq. 36) */
    double Ra, Kt, Ke, N;
    double duty_max;     /* 0..1 */
    double v_drop;       /* voltage lost in the H-bridge (L298N ~2 V) [V] */
    double vbat_nominal; /* battery voltage used in the calculations [V] */
    double vbat_min;     /* low-battery warning, only with a divider [V] */

    /* Sensing and arming */
    double theta_offset_deg; /* tilt reading at the true balance point [deg] */
    double arm_window_deg;   /* arming allowed while |theta| (offset-corrected) is below this [deg] */
    double auto_arm_hold_s;  /* -a mode: hold upright this long before it arms itself [s] */

    /* Serial link */
    char port[128];
    int baud;
} RobotParams;

void params_defaults(RobotParams *p);
int params_load(RobotParams *p, const char *path);                  /* 0 = ok */
int params_set(RobotParams *p, const char *name, const char *value); /* 0 = ok */
void params_print(const RobotParams *p, FILE *f);

#endif
