/* smc.c - balance SMC law, wheel-speed estimate, torque to duty */
#include "smc.h"

#include <math.h>

void smc_setup(SmcGains *g, const RobotParams *p)
{
    g->a = p->M + p->m + p->J / (p->R * p->R);
    g->b = p->cw / (p->R * p->R);
    g->Ip = p->I + p->m * p->l * p->l;
    g->ml = p->m * p->l;
    g->mgl = p->m * p->g * p->l;
    g->R = p->R;
    g->l1 = p->lambda_b;
    g->l2 = p->lambda_bv;
    g->K = p->K_b;
    g->phi = p->phi_b;
    g->tau_max = p->tau_max;
}

static double sat(double v)
{
    return v > 1.0 ? 1.0 : (v < -1.0 ? -1.0 : v);
}

void smc_compute(const SmcGains *g, const SmcState *st, SmcOutput *out)
{
    const double sn = sin(st->theta), cs = cos(st->theta);
    const double c = g->ml * cs;               /* off-diagonal of M(theta) */
    const double det = g->a * g->Ip - c * c;   /* > 0 for all theta        */

    /* h(q, qdot) and b_tau of the equations of motion */
    const double h1 = -g->b * st->xdot + g->ml * st->thetadot * st->thetadot * sn;
    const double h2 = g->mgl * sn;
    const double bt1 = 1.0 / g->R, bt2 = -1.0;

    /* f = M^-1 h (motion without torque), gvec = M^-1 b_tau (effect of torque) */
    const double f1 = (g->Ip * h1 - c * h2) / det;
    const double f2 = (-c * h1 + g->a * h2) / det;
    const double g1 = (g->Ip * bt1 - c * bt2) / det;
    const double g2 = (-c * bt1 + g->a * bt2) / det;

    /* sliding variable, and sdot = F + G * tau */
    out->s = g->l2 * st->xdot + g->l1 * st->theta + st->thetadot;
    out->F = g->l2 * f1 + g->l1 * st->thetadot + f2;
    out->G = g->l2 * g1 + g2;

    if (fabs(out->G) < 1e-6) { /* cannot happen for a valid model; be safe */
        out->tau_raw = 0.0;
    } else {
        out->tau_raw = (-out->F - g->K * sat(out->s / g->phi)) / out->G;
    }

    out->saturated = fabs(out->tau_raw) > g->tau_max;
    out->tau = out->saturated ? copysign(g->tau_max, out->tau_raw) : out->tau_raw;
}

double wheel_speed_update(const SmcGains *g, const RobotParams *p, double xdot_hat,
                          double theta, double thetadot, double duty_applied, double vbat, double dt)
{
    const int steps = 5; /* back-EMF makes this stiff (~ -190 rad/s): use 1 ms sub-steps */
    const double h = dt / steps;
    const double km = 2.0 * p->N * p->Kt / p->Ra;       /* torque per volt, both motors */
    const double kb = 2.0 * p->N * p->N * p->Kt * p->Ke / p->Ra; /* back-EMF torque per rad/s */
    const double sn = sin(theta), c = g->ml * cos(theta);
    const double det = g->a * g->Ip - c * c;
    double V, tau, h1, h2, xddot;
    int i;
    if (vbat < 1.0) vbat = p->vbat_nominal;
    V = hbridge_motor_voltage(p, duty_applied * vbat);
    for (i = 0; i < steps; i++) {
        tau = km * V - kb * (xdot_hat / p->R - thetadot);
        h1 = -g->b * xdot_hat + g->ml * thetadot * thetadot * sn + tau / g->R;
        h2 = g->mgl * sn - tau;
        xddot = (g->Ip * h1 - c * h2) / det;
        xdot_hat += h * xddot;
    }
    return xdot_hat;
}

#define VDROP_BAND 0.5

double hbridge_compensate(const RobotParams *p, double v_motor)
{
    return v_motor + p->v_drop * sat(v_motor / VDROP_BAND);
}

double hbridge_motor_voltage(const RobotParams *p, double v_applied)
{
    double knee = VDROP_BAND + p->v_drop; /* applied voltage at the end of the band */
    if (v_applied > knee) return v_applied - p->v_drop;
    if (v_applied < -knee) return v_applied + p->v_drop;
    return v_applied * VDROP_BAND / knee;
}

double torque_to_duty(const RobotParams *p, double tau, double xdot, double thetadot, double vbat)
{
    /* V = Ra/(2 N Kt) * tau + Ke N (xdot/R - thetadot), eq. (36) */
    double v = p->Ra / (2.0 * p->N * p->Kt) * tau + p->Ke * p->N * (xdot / p->R - thetadot);
    double duty;
    if (vbat < 1.0) vbat = p->vbat_nominal;
    duty = hbridge_compensate(p, v) / vbat;
    if (duty > p->duty_max) duty = p->duty_max;
    if (duty < -p->duty_max) duty = -p->duty_max;
    return duty;
}
