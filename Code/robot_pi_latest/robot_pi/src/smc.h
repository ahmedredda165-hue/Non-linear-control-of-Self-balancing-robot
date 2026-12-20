/* smc.h - balance sliding mode controller (MCTR903 procedure, no encoders)
 *   s = lambda_bv * xdot_hat + lambda_b * theta + thetadot
 *   tau = (-F_hat - K sat(s/phi)) / G_hat
 */
#ifndef SMC_H
#define SMC_H

#include "params.h"

typedef struct {
    double a, b, Ip, ml, mgl, R; /* nominal model constants */
    double l1, l2;               /* lambda_b (theta), lambda_bv (xdot) */
    double K, phi, tau_max;
} SmcGains;

typedef struct {
    double xdot, theta, thetadot; /* xdot = estimated wheel speed */
} SmcState;

typedef struct {
    double s;       /* sliding variable                */
    double F, G;    /* F_hat and G_hat: sdot = F + G*u */
    double tau_raw; /* control law before saturation   */
    double tau;     /* after +-tau_max                 */
    int saturated;
} SmcOutput;

void smc_setup(SmcGains *g, const RobotParams *p);
void smc_compute(const SmcGains *g, const SmcState *st, SmcOutput *out);

/* Wheel speed estimated from the motor model (no encoders). Integrates the x-row of the
 * model over dt with the torque the motors actually produce for the applied duty,
 * including back-EMF. Returns the new xdot_hat. */
double wheel_speed_update(const SmcGains *g, const RobotParams *p, double xdot_hat,
                          double theta, double thetadot, double duty_applied, double vbat, double dt);

/* H-bridge drop model: the motor sees V_motor when the bridge output is V_applied.
 * Smooth around zero (band of 0.5 V) so the compensation does not chatter. */
double hbridge_compensate(const RobotParams *p, double v_motor);      /* V_motor -> V_applied */
double hbridge_motor_voltage(const RobotParams *p, double v_applied); /* inverse */

/* eq. (36): total torque -> duty in [-duty_max, duty_max], incl. back-EMF and H-bridge drop */
double torque_to_duty(const RobotParams *p, double tau, double xdot, double thetadot, double vbat);

#endif
