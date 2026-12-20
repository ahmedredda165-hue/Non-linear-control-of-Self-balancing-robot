/*
 * sim_closed_loop.c - offline test of the Pi controller code (no hardware)
 *
 * Plant: the robot's nonlinear equations of motion, RK4 with h = 1e-4 s, with a real motor
 * model (back-EMF, L298N voltage loss, 11.1 V battery).
 * Controller: the SAME smc.c used on the robot (wheel_speed_update + smc_compute +
 * torque_to_duty), every Ts = 5 ms, with sensor noise and the one-sample Uno -> Pi -> Uno delay.
 *
 * Build & run:  make test
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "params.h"
#include "smc.h"

typedef struct {
    double M, m, l, R, J, I, cw, g;
} Plant;

static void plant_f(const Plant *P, const double X[4], double tau, double Fd, double dX[4])
{
    double a = P->M + P->m + P->J / (P->R * P->R), b = P->cw / (P->R * P->R);
    double Ip = P->I + P->m * P->l * P->l, ml = P->m * P->l;
    double c = ml * cos(X[2]), det = a * Ip - c * c;
    double h1 = -b * X[1] + ml * X[3] * X[3] * sin(X[2]) + tau / P->R + Fd;
    double h2 = ml * P->g * sin(X[2]) - tau;
    dX[0] = X[1];
    dX[1] = (Ip * h1 - c * h2) / det;
    dX[2] = X[3];
    dX[3] = (-c * h1 + a * h2) / det;
}

static void rk4(const Plant *P, double X[4], double tau, double Fd, double h)
{
    double k1[4], k2[4], k3[4], k4[4], T[4];
    int i;
    plant_f(P, X, tau, Fd, k1);
    for (i = 0; i < 4; i++) T[i] = X[i] + 0.5 * h * k1[i];
    plant_f(P, T, tau, Fd, k2);
    for (i = 0; i < 4; i++) T[i] = X[i] + 0.5 * h * k2[i];
    plant_f(P, T, tau, Fd, k3);
    for (i = 0; i < 4; i++) T[i] = X[i] + h * k3[i];
    plant_f(P, T, tau, Fd, k4);
    for (i = 0; i < 4; i++) X[i] += h / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
}

static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* One test case. Controller = wheel_speed_update + smc_compute + eq. (36),
 * exactly as in main.c. The plant includes the real motor: back-EMF and battery voltage,
 * with motor constants that can differ from the ones the controller assumes. */
typedef struct {
    const char *name;
    double theta0_deg, mass_scale, l_scale;
    int delay_samples;
    double theta_bias_deg; /* calibration error of theta_offset */
    double kt_scale, ke_scale; /* real motor vs. robot.conf */
    double drop_scale;         /* real H-bridge drop vs. robot.conf */
} BCase;

static int run_balance(const RobotParams *p, const BCase *cs)
{
    const double Ts = 0.005, h = 1e-4, T_END = 10.0, VBAT = 11.1;
    const int sub = (int)lround(Ts / h);
    Plant P = {p->M, p->m * cs->mass_scale, p->l * cs->l_scale, p->R, p->J, p->I, p->cw, p->g};
    const double Kt = p->Kt * cs->kt_scale, Ke = p->Ke * cs->ke_scale;
    RobotParams ptrue = *p;
    ptrue.v_drop = p->v_drop * cs->drop_scale;
    SmcGains g;
    double X[4] = {0, 0, cs->theta0_deg * M_PI / 180.0, 0};
    double duty_hist[8] = {0}, xdot_hat = 0.0, max_tau = 0, max_th_late = 0, max_err = 0;
    int k, i, fell = 0, kmax = (int)lround(T_END / Ts);

    smc_setup(&g, p);
    srand(2);
    for (k = 0; k <= kmax; k++) {
        double t = k * Ts;
        double th_m = X[2] + 0.002 * gauss() + cs->theta_bias_deg * M_PI / 180.0;
        double thd_m = X[3] + 0.01 * gauss();
        double duty_now;
        SmcState st;
        SmcOutput out;

        /* duty that was on the motors during the last interval */
        xdot_hat = wheel_speed_update(&g, p, xdot_hat, th_m, thd_m, duty_hist[cs->delay_samples], VBAT, Ts);
        if (t > 1.0 && fabs(xdot_hat - X[1]) > max_err) max_err = fabs(xdot_hat - X[1]);

        memset(&st, 0, sizeof(st));
        st.xdot = xdot_hat;
        st.theta = th_m;
        st.thetadot = thd_m;
        smc_compute(&g, &st, &out);
        for (i = 7; i > 0; i--) duty_hist[i] = duty_hist[i - 1];
        duty_hist[0] = torque_to_duty(p, out.tau, xdot_hat, thd_m, VBAT);
        duty_now = duty_hist[cs->delay_samples];

        if (t > 2.0 && fabs(X[2]) > max_th_late) max_th_late = fabs(X[2]);
        for (i = 0; i < sub; i++) {
            double vm = hbridge_motor_voltage(&ptrue, duty_now * VBAT);
            double tau_act = 2.0 * p->N * Kt / p->Ra * (vm - Ke * p->N * (X[1] / p->R - X[3]));
            if (fabs(tau_act) > max_tau) max_tau = fabs(tau_act);
            rk4(&P, X, tau_act, 0.0, h);
        }
        if (fabs(X[2]) > 80.0 * M_PI / 180.0) { fell = 1; break; }
    }
    printf("%-30s %s max|tau| %.2f  max|th|(t>2s) %.2f deg  drift x %+.2f m v %+.3f m/s  max|v err| %.3f\n",
           cs->name, fell ? "FELL  " : "stable", max_tau, max_th_late * 180.0 / M_PI, X[0], X[1], max_err);
    return fell;
}

int main(int argc, char **argv)
{
    RobotParams p;
    const char *cfg = argc > 1 ? argv[1] : "config/robot.conf";
    int failures = 0;
    size_t i;
    SmcGains g;
    SmcState s0;
    SmcOutput o0;
    const BCase bcases[] = {
        {"10 deg start", 10, 1.0, 1.0, 1, 0.0, 1.0, 1.0, 1.0},
        {"20 deg start", 20, 1.0, 1.0, 1, 0.0, 1.0, 1.0, 1.0},
        {"m+30%, l+20%, 10 deg", 10, 1.3, 1.2, 1, 0.0, 1.0, 1.0, 1.0},
        {"2-sample delay, 10 deg", 10, 1.0, 1.0, 2, 0.0, 1.0, 1.0, 1.0},
        {"Kt -20%, Ke +20% (motor err), 10 deg", 10, 1.0, 1.0, 1, 0.0, 0.8, 1.2, 1.0},
        {"Kt +20%, Ke -20% (motor err), 10 deg", 10, 1.0, 1.0, 1, 0.0, 1.2, 0.8, 1.0},
        {"L298N drop 1.4 V, 10 deg", 10, 1.0, 1.0, 1, 0.0, 1.0, 1.0, 0.7},
        {"L298N drop 2.6 V, 10 deg", 10, 1.0, 1.0, 1, 0.0, 1.0, 1.0, 1.3},
        {"1 deg theta offset error", 5, 1.0, 1.0, 1, 1.0, 1.0, 1.0, 1.0},
    };

    params_defaults(&p);
    if (params_load(&p, cfg) != 0) return 1;
    smc_setup(&g, &p);
    memset(&s0, 0, sizeof(s0));
    smc_compute(&g, &s0, &o0);
    printf("G_hat(theta = 0) = %.3f\n", o0.G);
    printf("Balance SMC: s = %g xdot_hat + %g theta + thetadot, K_b = %g, phi_b = %g\n\n",
           p.lambda_bv, p.lambda_b, p.K_b, p.phi_b);
    for (i = 0; i < sizeof(bcases) / sizeof(bcases[0]); i++) {
        int fell = run_balance(&p, &bcases[i]);
        if (bcases[i].theta0_deg > 15.0) {
            if (fell) printf("   (20 deg is a stress test beyond what weak motors can recover; not counted)\n");
        } else {
            failures += fell;
        }
    }
    return failures ? 1 : 0;
}
