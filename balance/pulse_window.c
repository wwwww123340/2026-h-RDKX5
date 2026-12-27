// Gate a preconfigured 40% PWM for a bounded number of pulses.
// Keep the stop write independent of the Python interpreter and its GIL.
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdint.h>
#include <time.h>
#include <unistd.h>

static int64_t now_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts)) return -1;
    return (int64_t)ts.tv_sec*1000000000 + ts.tv_nsec;
}

// Shared implementation. period_ns is the configured PWM period.
// Return errno (positive) on failure. Times are relative to start.
static int run_window(int fd, int steps, int64_t period_ns, int64_t times[3]) {
    if (steps<1 || steps>64 || !times || period_ns<250000 || period_ns>12500000)
        return EINVAL;
    int64_t start=now_ns();
    if (start<0) return EIO;
    int64_t end=start+period_ns*steps-period_ns/2;
    struct timespec deadline={.tv_sec=end/1000000000, .tv_nsec=end%1000000000};
    int err=0;
    if (pwrite(fd,"1",1,0)!=1) err=EIO;
    int64_t on=now_ns();
    if (!err && on>=start && on<end)
        err=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&deadline,NULL);
    else if (!err) err=ETIMEDOUT;
    int64_t wake=now_ns();
    // Includes interrupted sleeps and failed starts. Never retry the start.
    ssize_t stopped;
    do { stopped=pwrite(fd,"0",1,0); } while (stopped<0 && errno==EINTR);
    int64_t off=now_ns();
    times[0]=on-start;
    times[1]=wake-start;
    times[2]=off-start;
    if (stopped!=1 || off<wake || wake<on) return EIO;
    if (err) return err;
    if (off-start>=period_ns*steps ||
            wake-on<(steps-1)*period_ns+(period_ns*2)/5)
        return ETIMEDOUT;
    return 0;
}

// Original 80 Hz window, 1..4 microsteps (used by the homing service).
int pulse_window(int fd, int steps, int64_t times[3]) {
    if (steps<1 || steps>4) return EINVAL;
    return run_window(fd, steps, 12500000LL, times);
}

// Fast window for the encoder angle servo: 1..64 pulses at the configured period.
int pulse_window_n(int fd, int steps, int64_t period_ns, int64_t times[3]) {
    return run_window(fd, steps, period_ns, times);
}
