/*
 * main.c - High-level controller (Raspberry Pi 4), Team 11 self-balancing robot
 *
 * Event-driven: every STATE packet from the Uno (200 Hz) triggers one control step:
 *   estimate x, xdot -> update xd ramp -> SMC -> torque-to-duty -> reply CMD.
 * The Uno is the clock; this program never runs its own 5 ms timer.
 *
 * Usage:  sudo ./robot_pi [-c config/robot.conf] [-m] [-o logs]
 *   -m  monitor mode: never balances (link test + sensor checks; "spin" still allowed)
 *   -a  auto-arm: arms by itself once the robot is held upright for auto_arm_hold_s,
 *       and re-arms the same way after a fall. For running with no screen or keyboard.
 *
 * Keyboard commands (type + Enter):
 *   a            arm (robot must be held upright, |theta| < 5 deg)
 *   d            disarm
 *   spin <duty>  open-loop motor test: duty in [-0.5, 0.5] for 1 s (wheels OFF the ground)
 *   set <name> <value>   change a parameter live (e.g. set phi_b 0.8)
 *   show         print parameters
 *   q            quit (disarms and writes the log)
 */
#define _GNU_SOURCE /* CPU_SET, sched_setaffinity */
#include <errno.h>
#include <math.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "logger.h"
#include "params.h"
#include "protocol.h"
#include "serial_port.h"
#include "smc.h"

_Static_assert(sizeof(StatePacket) == 22, "StatePacket must be 22 bytes");
_Static_assert(sizeof(CmdPacket) == 5, "CmdPacket must be 5 bytes");

#define RT_PRIORITY 80
#define RT_CPU 3                      /* isolate with isolcpus=3 (see README) */
#define LOG_CAPACITY (200 * 60 * 30)  /* 30 minutes at 200 Hz */
#define ARM_TIMEOUT_S 2.0
#define SPIN_TIME_S 1.0

typedef struct {
    RobotParams p;
    SmcGains gains;
    Logger log;
    int fd;
    int monitor;
    int auto_arm;
    double upright_time;   /* how long the robot has been held upright (auto-arm) */

    /* run state */
    int was_armed;
    uint8_t last_flags;
    double xdot_hat, x_hat;   /* balance-only mode: estimated wheel speed / position */
    double duty_hist[2];      /* duty computed 1 and 2 samples ago */
    int arm_request;
    double arm_request_time;
    int disarm_count; /* send DISARM in the next N packets */
    int spin_active;
    double spin_duty, spin_end;

    /* statistics */
    int have_seq;
    uint16_t last_seq;
    unsigned long rx_count, lost;
    double last_rx_time;
    int link_warned;
    uint16_t rtt_max, pi_max;
    double rtt_sum;
    unsigned long rtt_n;
    double t_origin;
    uint32_t t_prev_us;
    int t_init;
    SmcOutput last_out;
    double last_x, last_theta;
} Ctx;

static volatile sig_atomic_t g_quit = 0;
static void on_signal(int sig) { (void)sig; g_quit = 1; }

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void setup_realtime(void)
{
    struct sched_param sp;
    cpu_set_t set;
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
        perror("warning: mlockall failed (run with sudo or raise memlock limit)");
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = RT_PRIORITY;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
        perror("warning: SCHED_FIFO failed (run with sudo or set rtprio limit)");
    CPU_ZERO(&set);
    CPU_SET(RT_CPU, &set);
    if (sched_setaffinity(0, sizeof(set), &set) != 0)
        perror("warning: CPU affinity failed");
}

static void print_flags(uint8_t f)
{
    if (f & FLAG_FAULT_TILT) printf(" TILT-CUTOFF");
    if (f & FLAG_FAULT_COMM) printf(" COMM-TIMEOUT");
    if (f & FLAG_FAULT_IMU) printf(" IMU-FAULT");
    if (f & FLAG_BUTTON) printf(" STOP-BUTTON");
}

static void send_cmd(Ctx *c, uint16_t seq, double duty, uint8_t cmd)
{
    CmdPacket pk;
    uint8_t frame[sizeof(CmdPacket) + PROTO_OVERHEAD];
    uint8_t n;
    pk.seq = seq;
    pk.duty = (int16_t)lround(duty * 1000.0);
    pk.cmd = cmd;
    n = proto_encode(MSG_CMD, &pk, sizeof(pk), frame);
    if (serial_write_all(c->fd, frame, n) != 0) perror("serial write");
}

/* One control step per received state packet */
static void on_state(Ctx *c, const StatePacket *st)
{
    const double t_start = now_s();
    const RobotParams *p = &c->p;
    const int armed = (st->flags & FLAG_ARMED) != 0;
    const uint8_t new_faults = (uint8_t)(st->flags & ~c->last_flags &
                                         (FLAG_FAULT_TILT | FLAG_FAULT_COMM | FLAG_FAULT_IMU | FLAG_BUTTON));
    double theta, thetadot, x, xdot, dt, duty = 0.0, vbat;
    uint8_t cmd = CMD_NONE;
    SmcOutput out;
    LogRow row;

    memset(&out, 0, sizeof(out));

    /* --- link statistics --- */
    if (c->have_seq) {
        uint16_t gap = (uint16_t)(st->seq - c->last_seq);
        if (gap > 1 && gap < 1000) c->lost += gap - 1u;   /* larger jump = Uno restarted */
        else if (gap >= 1000) printf("Uno restarted (watchdog or power) - motors were switched off\n");
    }
    c->have_seq = 1;
    c->last_seq = st->seq;
    c->rx_count++;
    c->last_rx_time = t_start;
    if (c->link_warned) {
        printf("link to Uno back\n");
        c->link_warned = 0;
    }
    if (st->rtt_us > 0) {
        c->rtt_sum += st->rtt_us;
        c->rtt_n++;
        if (st->rtt_us > c->rtt_max) c->rtt_max = st->rtt_us;
    }
    if (!c->t_init) {
        c->t_init = 1;
        c->t_origin = 0.0;
        c->t_prev_us = st->t_us;
    }
    dt = (uint32_t)(st->t_us - c->t_prev_us) * 1e-6;   /* wrap-safe, from Uno time stamps */
    c->t_origin += dt;
    c->t_prev_us = st->t_us;
    if (dt < 1e-3 || dt > 5e-2) dt = 0.005;               /* first packet or after a gap */

    /* --- state estimate --- */
    theta = st->theta - p->theta_offset_deg * M_PI / 180.0;
    thetadot = st->theta_dot;
    vbat = st->vbat_mv * 1e-3;
    /* No encoders: wheel speed from the motor model, driven by the duty that was on the
     * motors during the last interval (computed 2 samples ago, applied 1 sample ago). */
    if (armed && c->was_armed) {
        c->xdot_hat = wheel_speed_update(&c->gains, p, c->xdot_hat, theta, thetadot,
                                         c->duty_hist[1], vbat, dt);
        c->x_hat += c->xdot_hat * dt;
    } else {
        c->xdot_hat = 0.0;
        c->x_hat = 0.0;
    }
    xdot = c->xdot_hat;
    x = c->x_hat; /* for display/log only: drifts, never used by the controller */

    /* --- arm / disarm transitions reported by the Uno --- */
    if (armed && !c->was_armed) {
        c->xdot_hat = c->x_hat = 0.0;
        c->duty_hist[0] = c->duty_hist[1] = 0.0;
        c->arm_request = 0;
        printf("ARMED%s\n", c->spin_active ? " (spin test)" : "");
    }
    if (!armed && c->was_armed) {
        printf("DISARMED");
        print_flags(st->flags);
        printf("\n");
        c->spin_active = 0;
    }
    if (new_faults) {
        printf("Uno reports:");
        print_flags(new_faults);
        printf("\n");
    }
    c->was_armed = armed;
    c->last_flags = st->flags;

    /* --- auto-arm: held upright for auto_arm_hold_s -> request arming --- */
    if (c->auto_arm && !c->monitor && !armed && !c->arm_request && !c->spin_active) {
        if (fabs(theta) < p->arm_window_deg * M_PI / 180.0) c->upright_time += dt;
        else c->upright_time = 0.0;
        if (c->upright_time >= p->auto_arm_hold_s) {
            printf("auto-arm: upright for %.1f s, arming\n", c->upright_time);
            c->arm_request = 1;
            c->arm_request_time = t_start;
            c->upright_time = 0.0;
        }
    } else {
        c->upright_time = 0.0;
    }

    /* --- control --- */
    if (armed && c->spin_active) {
        duty = c->spin_duty;
        if (t_start > c->spin_end) {
            c->spin_active = 0;
            c->disarm_count = 5;
        }
    } else if (armed) {
        SmcState s;
        s.xdot = xdot;
        s.theta = theta;
        s.thetadot = thetadot;
        smc_compute(&c->gains, &s, &out);
        duty = torque_to_duty(p, out.tau, xdot, thetadot, vbat);
    }

    /* --- command to the Uno --- */
    if (c->disarm_count > 0) {
        cmd = CMD_DISARM;
        c->disarm_count--;
        duty = 0.0;
    } else if (c->arm_request && !armed) {
        /* The Pi checks the OFFSET-CORRECTED angle against arm_window_deg.
         * Latched faults (e.g. an earlier tilt cut-off) are cleared first with a DISARM. */
        const uint8_t latched = (uint8_t)(st->flags & (FLAG_FAULT_TILT | FLAG_FAULT_COMM | FLAG_FAULT_IMU));
        const int upright = fabs(theta) < p->arm_window_deg * M_PI / 180.0;
        cmd = latched ? CMD_DISARM : (upright ? CMD_ARM : CMD_NONE);
        if (t_start - c->arm_request_time > ARM_TIMEOUT_S) {
            printf("arm refused: th=%.1f deg (must be within +-%.0f), raw Uno angle %.1f deg, IMU %s",
                   theta * 180.0 / M_PI, p->arm_window_deg, st->theta * 180.0 / M_PI,
                   (st->flags & FLAG_IMU_OK) ? "ok" : "NOT OK");
            print_flags(st->flags);
            printf("\n");
            c->arm_request = 0;
            c->spin_active = 0;
        }
    }
    send_cmd(c, st->seq, duty, cmd);
    c->duty_hist[1] = c->duty_hist[0];
    c->duty_hist[0] = (cmd == CMD_DISARM || !armed) ? 0.0 : duty;

    /* --- log --- */
    {
        double pi_us = (now_s() - t_start) * 1e6;
        if (pi_us > c->pi_max) c->pi_max = (uint16_t)(pi_us > 65535 ? 65535 : pi_us);
        row.t = c->t_origin;
        row.seq = st->seq;
        row.flags = st->flags;
        row.missed = st->missed;
        row.theta = (float)theta;
        row.thetadot = (float)thetadot;
        row.x = (float)x;
        row.xdot = (float)xdot;
        row.s = (float)out.s;
        row.tau = (float)out.tau;
        row.duty = (float)duty;
        row.vbat = (float)vbat;
        row.rtt_us = st->rtt_us;
        row.uno_loop_us = st->loop_us;
        row.pi_us = (uint16_t)(pi_us > 65535 ? 65535 : pi_us);
        logger_add(&c->log, &row);
    }
    c->last_out = out;
    c->last_x = x;
    c->last_theta = theta;

    /* --- status line, 2 Hz --- */
    if (c->rx_count % 100 == 0) {
        printf("%s th=%6.2fdeg x~=%6.3f s=%7.3f tau=%6.3f | rtt avg %4.0f max %4u us | "
               "pi max %3u us | uno %4u us | lost %lu | %.2f V%s\n",
               armed ? "[ARMED]" : "[idle ]", theta * 180.0 / M_PI, x, out.s, out.tau,
               c->rtt_n ? c->rtt_sum / c->rtt_n : 0.0, c->rtt_max, c->pi_max, st->loop_us,
               c->lost, vbat > 1.0 ? vbat : p->vbat_nominal, vbat > 1.0 ? "" : " (set, not measured)");
        if (vbat > 1.0 && vbat < p->vbat_min) printf("WARNING: battery low (%.2f V)\n", vbat);
        c->rtt_sum = 0;
        c->rtt_n = 0;
        c->rtt_max = 0;
        c->pi_max = 0;
    }
}

static void handle_command(Ctx *c, char *line)
{
    char name[64], value[128];
    double v;
    line[strcspn(line, "\r\n")] = '\0';

    if (strcmp(line, "a") == 0) {
        if (c->monitor) {
            printf("monitor mode: balancing disabled\n");
            return;
        }
        c->arm_request = 1;
        c->arm_request_time = now_s();
        printf("arming...\n");
    } else if (strcmp(line, "d") == 0) {
        c->arm_request = 0;
        c->spin_active = 0;
        c->disarm_count = 5;
    } else if (sscanf(line, "spin %lf", &v) == 1) {
        if (fabs(v) > 0.5) {
            printf("spin duty limited to +-0.5\n");
            return;
        }
        c->spin_duty = v;
        c->spin_active = 1;
        c->spin_end = now_s() + SPIN_TIME_S;
        c->arm_request = 1;
        c->arm_request_time = now_s();
        printf("spin test: duty %.2f for %.1f s (wheels off the ground!) - waiting for ARMED...\n", v, SPIN_TIME_S);
    } else if (sscanf(line, "set %63s %127s", name, value) == 2) {
        if (params_set(&c->p, name, value) == 0) {
            smc_setup(&c->gains, &c->p);
            printf("%s = %s\n", name, value);
        } else {
            printf("unknown parameter '%s'\n", name);
        }
    } else if (strcmp(line, "show") == 0) {
        params_print(&c->p, stdout);
    } else if (strcmp(line, "q") == 0) {
        g_quit = 1;
    } else if (line[0] != '\0') {
        printf("commands: a | d | spin <duty> | set <name> <value> | show | q\n");
    }
}

static void make_log_path(const char *dir, char *out, size_t n)
{
    time_t t = time(NULL);
    struct tm tmv;
    localtime_r(&t, &tmv);
    mkdir(dir, 0755);
    snprintf(out, n, "%s/run_%04d%02d%02d_%02d%02d%02d.csv", dir, tmv.tm_year + 1900,
             tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

int main(int argc, char **argv)
{
    static Ctx c; /* static: zero-initialized, not on the stack */
    const char *cfg = "config/robot.conf";
    const char *logdir = "logs";
    ProtoParser parser;
    char logpath[256];
    int stdin_open = 1;
    int opt;

    while ((opt = getopt(argc, argv, "c:mao:")) != -1) {
        if (opt == 'c') cfg = optarg;
        else if (opt == 'm') c.monitor = 1;
        else if (opt == 'a') c.auto_arm = 1;
        else if (opt == 'o') logdir = optarg;
        else {
            fprintf(stderr, "usage: %s [-c config] [-m] [-a] [-o logdir]\n", argv[0]);
            return 1;
        }
    }

    params_defaults(&c.p);
    if (params_load(&c.p, cfg) != 0) {
        fprintf(stderr, "fix %s first\n", cfg);
        return 1;
    }
    smc_setup(&c.gains, &c.p);
    if (logger_init(&c.log, LOG_CAPACITY) != 0) {
        fprintf(stderr, "out of memory for log\n");
        return 1;
    }
    {
        SmcState s0;
        SmcOutput o0;
        memset(&s0, 0, sizeof(s0));
        smc_compute(&c.gains, &s0, &o0);
        printf("G_hat(theta=0) = %.2f (must stay far from 0)\n", o0.G);
    }

    setvbuf(stdout, NULL, _IOLBF, 0); /* line by line, also when run as a service */
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    setup_realtime();

    c.fd = serial_open(c.p.port, c.p.baud);
    if (c.fd < 0) return 1;
    proto_parser_init(&parser);
    printf("waiting for the Uno on %s (it resets when the port opens, then calibrates ~2 s: keep the robot still)\n",
           c.p.port);
    if (c.monitor) printf("MONITOR MODE: balancing disabled\n");
    if (c.auto_arm && !c.monitor)
        printf("AUTO-ARM: hold the robot upright (|th| < %.0f deg) for %.1f s and it arms by itself\n",
               c.p.arm_window_deg, c.p.auto_arm_hold_s);
    printf("Balance SMC (no encoders, wheel speed estimated, the robot may drift slowly)\n");
    c.last_rx_time = now_s();

    while (!g_quit) {
        fd_set rf;
        struct timeval tv;
        int r, maxfd = c.fd > STDIN_FILENO ? c.fd : STDIN_FILENO;
        FD_ZERO(&rf);
        FD_SET(c.fd, &rf);
        if (stdin_open) FD_SET(STDIN_FILENO, &rf);
        tv.tv_sec = 0;
        tv.tv_usec = 50000;
        r = select(maxfd + 1, &rf, NULL, NULL, &tv);
        if (r < 0) {
            if (errno == EINTR) continue;
            perror("select");
            break;
        }
        if (r > 0 && FD_ISSET(c.fd, &rf)) {
            uint8_t buf[256];
            ssize_t n = read(c.fd, buf, sizeof(buf));
            ssize_t i;
            if (n < 0 && errno != EAGAIN && errno != EINTR) {
                perror("serial read (Uno unplugged?)");
                break;
            }
            for (i = 0; i < n; i++) {
                if (proto_parse_byte(&parser, buf[i]) && parser.type == MSG_STATE &&
                    parser.len == sizeof(StatePacket)) {
                    StatePacket st;
                    memcpy(&st, parser.buf, sizeof(st));
                    on_state(&c, &st);
                }
            }
        }
        if (r > 0 && FD_ISSET(STDIN_FILENO, &rf)) {
            char line[256];
            if (fgets(line, sizeof(line), stdin)) handle_command(&c, line);
            else stdin_open = 0; /* no keyboard (service): stop watching stdin */
        }
        if (!c.link_warned && now_s() - c.last_rx_time > 0.5) {
            printf("no data from the Uno for 0.5 s%s\n", c.rx_count ? "" : " (still booting?)");
            c.link_warned = 1;
        }
    }

    /* shut down: disarm (reply to the latest seq so the Uno accepts it) */
    {
        int i;
        for (i = 0; i < 5; i++) {
            send_cmd(&c, c.last_seq, 0.0, CMD_DISARM);
            usleep(5000);
        }
    }
    serial_close(c.fd);
    if (parser.crc_errors) printf("CRC errors: %u\n", parser.crc_errors);
    make_log_path(logdir, logpath, sizeof(logpath));
    if (c.log.count > 0 && logger_write_csv(&c.log, logpath) == 0)
        printf("log: %s (%zu samples)\n", logpath, c.log.count);
    logger_free(&c.log);
    return 0;
}
