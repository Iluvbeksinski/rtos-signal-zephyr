#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <stdint.h>

#define PERIOD_MS   10
#define DEADLINE_MS 2
#define Q_DEPTH     32

struct sample {
    uint32_t seq;
    uint32_t t_release_cyc;
    int32_t  value;
};

K_MSGQ_DEFINE(raw_q, sizeof(struct sample), Q_DEPTH, 4);

static inline uint32_t cyc_per_sec(void) {
    return (uint32_t)sys_clock_hw_cycles_per_sec();
}
static inline uint32_t ms_to_cyc(uint32_t ms) {
    return (uint32_t)((uint64_t)ms * cyc_per_sec() / 1000ULL);
}

static struct k_timer tick_timer;

static void control_thread(void *, void *, void *);
static void worker_thread(void *, void *, void *);
static void load_thread(void *, void *, void *);

#define STACK_SZ 1024
K_THREAD_STACK_DEFINE(control_stack, STACK_SZ);
K_THREAD_STACK_DEFINE(worker_stack,  STACK_SZ);
K_THREAD_STACK_DEFINE(load_stack,    STACK_SZ);
static struct k_thread control_tcb, worker_tcb, load_tcb;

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

        struct sample s = { .seq = n, .t_release_cyc = t_rel, .value = (int32_t)(n % 100) };
        while (k_msgq_put(&raw_q, &s, K_NO_WAIT) != 0) {
            k_msgq_purge(&raw_q);
        }

        volatile uint32_t acc = 0;
        for (uint32_t i = 0; i < 2000; i++) acc ^= (i * 2654435761u);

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
    struct sample s;
    while (1) {
        k_msgq_get(&raw_q, &s, K_FOREVER);

        volatile uint32_t acc = 0;
        for (uint32_t i = 0; i < 8000; i++) acc += (i ^ (uint32_t)s.value);

        if ((s.seq % 200) == 0) {
            printk("[worker ] processed seq=%u value=%d\n", s.seq, s.value);
        }
    }
}

static void load_thread(void *a, void *b, void *c)
{
    while (1) {
        volatile uint32_t x = 0;
        for (uint32_t i = 0; i < 40000; i++) x += i;
        k_msleep(5);
    }
}

int main(void)
{
    printk("rtos_signal: Zephyr threads + msgq + timer + jitter stats (QEMU)\n");

    k_thread_create(&control_tcb, control_stack, STACK_SZ, control_thread,
                    NULL, NULL, NULL, PRIO_CONTROL, 0, K_NO_WAIT);

    k_thread_create(&worker_tcb, worker_stack, STACK_SZ, worker_thread,
                    NULL, NULL, NULL, PRIO_WORKER, 0, K_NO_WAIT);

    k_thread_create(&load_tcb, load_stack, STACK_SZ, load_thread,
                    NULL, NULL, NULL, PRIO_LOAD, 0, K_NO_WAIT);

    return 0;
}
