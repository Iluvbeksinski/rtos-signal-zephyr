#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <stdint.h>
#include <math.h>

/*
  RTOS signal + EKF payload demo (QEMU):
  - control thread (prio 0): periodic timer, jitter/deadline stats, produces IMU measurements
  - worker thread  (prio 2): runs EKF predict+update per measurement
  - load thread    (prio 5): background CPU load
  - bounded message passing via k_msgq

  Notes:
  - We PRINT scaled integers (mrad, mrad/s) to avoid needing float printf support.
*/

#define PERIOD_MS        10      // 100 Hz
#define DEADLINE_MS      2       // pretend control "job" must finish within 2ms
#define Q_DEPTH          32

// Work knobs (increase to force overload / deadline misses)
#define CONTROL_WORK_ITERS  2000
#define WORKER_WORK_ITERS   8000
#define LOAD_WORK_ITERS     40000

// ------------ Message passed from control -> worker ------------
struct imu_meas {
    uint32_t seq;
    uint32_t t_release_cyc;
    float    dt;          // seconds
    float    gyro_rate;   // rad/s (measured)
    float    accel_angle; // rad   (measured "angle" from accel)
};

K_MSGQ_DEFINE(raw_q, sizeof(struct imu_meas), Q_DEPTH, 4);

// ------------ Timing helpers ------------
static inline uint32_t cyc_per_sec(void) {
    return (uint32_t)sys_clock_hw_cycles_per_sec();
}

static inline uint32_t ms_to_cyc(uint32_t ms) {
    return (uint32_t)((uint64_t)ms * cyc_per_sec() / 1000ULL);
}

// ------------ 2-state EKF: [angle, bias] ------------
struct ekf2 {
    float angle; // rad
    float bias;  // rad/s

    // covariance P (2x2)
    float P00, P01;
    float P10, P11;

    // tunables
    float q_angle;
    float q_bias;
    float r_meas;
};

static void ekf_init(struct ekf2 *e) {
    e->angle = 0.0f;
    e->bias  = 0.0f;

    e->P00 = 1.0f; e->P01 = 0.0f;
    e->P10 = 0.0f; e->P11 = 1.0f;

    // Feel free to tune these later
    e->q_angle = 1e-3f;
    e->q_bias  = 1e-5f;
    e->r_meas  = 2e-2f;
}

// Predict: angle += (gyro - bias)*dt; bias random walk
static void ekf_predict(struct ekf2 *e, float gyro_meas, float dt) {
    e->angle += (gyro_meas - e->bias) * dt;

    // F = [[1, -dt],
    //      [0,  1 ]]
    float F00 = 1.0f, F01 = -dt;
    float F10 = 0.0f, F11 = 1.0f;

    float P00 = e->P00, P01 = e->P01, P10 = e->P10, P11 = e->P11;

    // FP = F*P
    float FP00 = F00*P00 + F01*P10;
    float FP01 = F00*P01 + F01*P11;
    float FP10 = F10*P00 + F11*P10;
    float FP11 = F10*P01 + F11*P11;

    // P = FP*F^T
    float newP00 = FP00*F00 + FP01*F01;
    float newP01 = FP00*F10 + FP01*F11;
    float newP10 = FP10*F00 + FP11*F01;
    float newP11 = FP10*F10 + FP11*F11;

    // Q (simple): add noise on angle and bias
    newP00 += e->q_angle;
    newP11 += e->q_bias;

    e->P00 = newP00; e->P01 = newP01;
    e->P10 = newP10; e->P11 = newP11;
}

// Update: z = angle + noise; H = [1,0]
static void ekf_update(struct ekf2 *e, float z_angle) {
    float y = z_angle - e->angle;     // innovation
    float S = e->P00 + e->r_meas;     // innovation covariance

    float K0 = e->P00 / S;
    float K1 = e->P10 / S;

    e->angle += K0 * y;
    e->bias  += K1 * y;

    // P = (I - K H) P
    float P00 = e->P00, P01 = e->P01, P10 = e->P10, P11 = e->P11;

    e->P00 = (1.0f - K0) * P00;
    e->P01 = (1.0f - K0) * P01;
    e->P10 = P10 - K1 * P00;
    e->P11 = P11 - K1 * P01;
}

// ------------ Threads + timer ------------
static struct k_timer tick_timer;

static void control_thread(void *, void *, void *);
static void worker_thread(void *, void *, void *);
static void load_thread(void *, void *, void *);

#define STACK_SZ 1024
K_THREAD_STACK_DEFINE(control_stack, STACK_SZ);
K_THREAD_STACK_DEFINE(worker_stack,  STACK_SZ);
K_THREAD_STACK_DEFINE(load_stack,    STACK_SZ);
static struct k_thread control_tcb, worker_tcb, load_tcb;

// Zephyr priority: lower number = higher priority (for preemptible threads)
#define PRIO_CONTROL 0
#define PRIO_WORKER  2
#define PRIO_LOAD    5

static void control_thread(void *a, void *b, void *c)
{
    const uint32_t period_cyc   = ms_to_cyc(PERIOD_MS);
    const uint32_t deadline_cyc = ms_to_cyc(DEADLINE_MS);

    k_timer_init(&tick_timer, NULL, NULL);
    k_timer_start(&tick_timer, K_MSEC(PERIOD_MS), K_MSEC(PERIOD_MS));

    uint32_t start = k_cycle_get_32();
    uint32_t expected = start + period_cyc;

    int32_t jitter_min = INT32_MAX, jitter_max = INT32_MIN;
    int64_t jitter_sum = 0;
    uint32_t n = 0, deadline_miss = 0;

    // Simulated motion parameters
    float dt = (float)PERIOD_MS / 1000.0f;
    float t = 0.0f;
    const float A = 0.7f;    // rad amplitude
    const float w = 1.2f;    // rad/s
    const float true_bias = 0.08f; // rad/s

    while (1) {
        k_timer_status_sync(&tick_timer);

        uint32_t t_rel = k_cycle_get_32();
        int32_t jitter = (int32_t)(t_rel - expected);
        expected += period_cyc;

        if (jitter < jitter_min) jitter_min = jitter;
        if (jitter > jitter_max) jitter_max = jitter;
        jitter_sum += jitter;
        n++;

        uint32_t t0 = k_cycle_get_32();

        // ---- generate simulated IMU measurements ----
        t += dt;

        float true_angle = A * sinf(w * t);
        float true_rate  = A * w * cosf(w * t);

        // cheap deterministic "noise" (just sinusoidal terms)
        float gyro_meas = true_rate + true_bias + 0.02f * sinf(17.0f * t);
        float accel_meas_angle = true_angle + 0.03f * sinf(13.0f * t);

        struct imu_meas m = {
            .seq = n,
            .t_release_cyc = t_rel,
            .dt = dt,
            .gyro_rate = gyro_meas,
            .accel_angle = accel_meas_angle
        };

        // bounded queue policy: drop old, keep newest
        while (k_msgq_put(&raw_q, &m, K_NO_WAIT) != 0) {
            k_msgq_purge(&raw_q);
        }

        // ---- simulate some control work ----
        volatile uint32_t acc = 0;
        for (uint32_t i = 0; i < CONTROL_WORK_ITERS; i++) {
            acc ^= (i * 2654435761u);
        }

        uint32_t exec = k_cycle_get_32() - t0;
        if (exec > deadline_cyc) deadline_miss++;

        if ((n % (1000 / PERIOD_MS)) == 0) {
            int32_t avg = (int32_t)(jitter_sum / (int64_t)n);
            printk("[control] n=%u jitter(cyc) min=%d avg=%d max=%d deadline_miss=%u\n",
                   n, jitter_min, avg, jitter_max, deadline_miss);
        }
    }
}

static void worker_thread(void *a, void *b, void *c)
{
    struct ekf2 ekf;
    ekf_init(&ekf);

    struct imu_meas m;

    while (1) {
        k_msgq_get(&raw_q, &m, K_FOREVER);

        // EKF runs here (this is your "payload" workload)
        ekf_predict(&ekf, m.gyro_rate, m.dt);
        ekf_update(&ekf, m.accel_angle);

        // simulate processing cost
        volatile uint32_t acc = 0;
        for (uint32_t i = 0; i < WORKER_WORK_ITERS; i++) {
            acc += (i ^ (uint32_t)(m.seq));
        }

        if ((m.seq % 200) == 0) {
            // Print scaled integers to avoid float printf config
            int32_t angle_mrad   = (int32_t)(ekf.angle * 1000.0f);
            int32_t bias_mradps  = (int32_t)(ekf.bias  * 1000.0f);
            printk("[ekf] seq=%u angle=%d mrad bias=%d mrad/s\n",
                   m.seq, angle_mrad, bias_mradps);
        }
    }
}

static void load_thread(void *a, void *b, void *c)
{
    while (1) {
        volatile uint32_t x = 0;
        for (uint32_t i = 0; i < LOAD_WORK_ITERS; i++) {
            x += i;
        }
        k_msleep(5);
    }
}

int main(void)
{
    printk("rtos_signal: Zephyr RTOS + msgq + timer + jitter/deadline + EKF worker (QEMU)\n");

    k_thread_create(&control_tcb, control_stack, STACK_SZ, control_thread,
                    NULL, NULL, NULL, PRIO_CONTROL, 0, K_NO_WAIT);

    k_thread_create(&worker_tcb, worker_stack, STACK_SZ, worker_thread,
                    NULL, NULL, NULL, PRIO_WORKER, 0, K_NO_WAIT);

    k_thread_create(&load_tcb, load_stack, STACK_SZ, load_thread,
                    NULL, NULL, NULL, PRIO_LOAD, 0, K_NO_WAIT);

    return 0;
}
