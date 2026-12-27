// Linux GPIO v2 edge recorder, X5 BOARD 11/13/15/22. Input only.
#include <linux/gpio.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static int64_t millis(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec/1000000;
}

int main(int argc, char **argv) {
    int ms = argc>=2 ? atoi(argv[1]) : 500;
    if (ms < 10 || ms > 150000) return 2;
    int chip = open("/dev/gpiochip4", O_RDONLY | O_CLOEXEC);
    if (chip<0) { perror("gpiochip4"); return 1; }
    struct gpio_v2_line_request r = {
        .offsets={1,0,9,8}, .consumer="beam-encoder", .num_lines=4,
        .event_buffer_size=8192,
        .config.flags=GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING |
                      GPIO_V2_LINE_FLAG_EDGE_FALLING
    };
    if (ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &r)<0) {
        /* The kernel may reject large suggestions; fall back to the old size. */
        r.event_buffer_size=1024;
        if (ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &r)<0) { perror("request"); return 1; }
    }
    struct gpio_v2_line_values v={.mask=15};
    if (ioctl(r.fd,GPIO_V2_LINE_GET_VALUES_IOCTL,&v)<0) { perror("levels"); return 1; }
    printf("start %llu\n",v.bits);
    fflush(stdout);
    struct pollfd p={.fd=r.fd,.events=POLLIN};
    int64_t deadline=millis()+ms;
    struct gpio_v2_line_event events[64];
    while (millis()<deadline) {
        int ret=poll(&p,1,20);
        if (ret<0) { perror("poll"); return 1; }
        if (!ret) continue;
        ssize_t n=read(r.fd,events,sizeof events);
        if(n<=0){perror("read");return 1;}
        for (size_t i=0;i<(size_t)n/sizeof(events[0]);++i) {
            struct gpio_v2_line_event *e=&events[i];
            printf("%llu %u %u %u\n",e->timestamp_ns,e->offset,e->id,e->seqno);
        }
        /* Flush every drained batch so the consumer sees fresh counts with
         * minimal latency; waiting for seqno%8==0 could delay up to ~80 ms. */
        fflush(stdout);
    }
    close(r.fd);
    close(chip);
    return 0;
}
