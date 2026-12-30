/*
 * 龙芯 2K0301 核心板外接 LED 点灯练习（LoongOS / Linux）。
 * GPIO88 -> 1k欧姆电阻 -> LED正极，LED负极 -> 核心板GND。
 * 高电平亮，低电平灭；不操作板载三色灯。
 * 寄存器地址与GPIO复用规则来自工作区内的龙邱 SDK。
 * 编译和上传步骤见同目录 README.md。
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define GPIO_BASE ((uintptr_t)0x16104000U)
#define MUX_BASE  ((uintptr_t)0x16000490U)
#ifndef LED_GPIO
#define LED_GPIO 88U /* 核心板标记88的GPIO，不是第88个排针。 */
#endif
#if LED_GPIO < 0 || LED_GPIO > 89
#error LED_GPIO must be between 0 and 89; check the core board pinout before changing it
#endif
#define LED_MASK ((uint32_t)1U << (LED_GPIO % 32U))
#define MUX_SHIFT ((LED_GPIO % 16U) * 2U)
#define MUX_MASK ((uint32_t)3U << MUX_SHIFT)

static volatile sig_atomic_t stop_requested = 0;

struct Mapping {
    void *base;
    size_t size;
    volatile uint32_t *registers;
};

static void request_stop(int signum)
{
    (void)signum;
    stop_requested = 1;
}

/* 保留映射基址供munmap使用；兼容板上不同的Linux页大小。 */
static int map_registers(int fd, uintptr_t physical, size_t span, struct Mapping *map)
{
    const long page = sysconf(_SC_PAGESIZE);
    if (page <= 0) {
        fprintf(stderr, "Cannot obtain Linux page size\n");
        return -1;
    }
    const uintptr_t start = physical - physical % (uintptr_t)page;
    const size_t offset = (size_t)(physical - start);
    map->size = ((offset + span + (size_t)page - 1U) / (size_t)page) * (size_t)page;
    map->base = mmap(NULL, map->size, PROT_READ | PROT_WRITE,
                     MAP_SHARED, fd, (off_t)start);
    if (map->base == MAP_FAILED) {
        perror("mmap /dev/mem");
        return -1;
    }
    map->registers = (volatile uint32_t *)((unsigned char *)map->base + offset);
    return 0;
}

/* 只修改指定的位，保留同一寄存器中其他GPIO的当前值。 */
static void update_bits(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    __sync_synchronize();
    *reg = (*reg & ~mask) | (value & mask);
    __sync_synchronize();
}

static void delay_half_second(void)
{
    struct timespec remaining = {0, 500000000L};
    while (!stop_requested && nanosleep(&remaining, &remaining) < 0 && errno == EINTR) {
        /* 信号打断后，按剩余时间继续等待。 */
    }
}

int main(int argc, char **argv)
{
    if (argc > 2) {
        fprintf(stderr, "Usage: %s [--dry-run|--help]\n", argv[0]);
        return 2;
    }
    if (argc == 2) {
        if (strcmp(argv[1], "--help") == 0) {
            printf("Usage: %s [--dry-run|--help]\n", argv[0]);
            printf("External LED on GPIO%u, active HIGH.\n", (unsigned)LED_GPIO);
            puts("Blink 5 times, 500 ms on / 500 ms off, then leave LOW.");
            return 0;
        }
        if (strcmp(argv[1], "--dry-run") == 0) {
            printf("External LED GPIO%u, active HIGH. Hardware untouched.\n", (unsigned)LED_GPIO);
            return 0;
        }
        fprintf(stderr, "Unknown option: %s\n", argv[1]);
        return 2;
    }

#if !defined(__loongarch__) && !defined(__loongarch64) && !defined(__loongarch64__)
    fprintf(stderr, "Hardware access requires LoongArch Linux; use --dry-run here.\n");
    return 1;
#endif

    const int fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (fd < 0) { perror("open /dev/mem (run as root)"); return 1; }
    struct Mapping gpio;
    struct Mapping mux;
    if (map_registers(fd, GPIO_BASE, 0x1CU, &gpio) < 0) {
        close(fd);
        return 1;
    }
    if (map_registers(fd, MUX_BASE + (LED_GPIO / 16U) * 4U, 4U, &mux) < 0) {
        munmap(gpio.base, gpio.size);
        close(fd);
        return 1;
    }
    close(fd);
    signal(SIGINT, request_stop);
    signal(SIGTERM, request_stop);

    /* 对齐32位访问：每组32个GPIO；OEN位0=输出，OUT从基址+0x10开始。 */
    volatile uint32_t *const direction = gpio.registers + LED_GPIO / 32U;
    volatile uint32_t *const output = gpio.registers + 0x10U / sizeof(uint32_t) + LED_GPIO / 32U;
    update_bits(output, LED_MASK, 0); /* 先准备低电平，外接LED熄灭 */
    update_bits(direction, LED_MASK, 0); /* 配置输出 */
    update_bits(mux.registers, MUX_MASK, 0); /* 复用值0=普通GPIO */

    for (unsigned count = 0; count < 5U && !stop_requested; ++count) {
        update_bits(output, LED_MASK, LED_MASK);
        printf("GPIO%u HIGH, LED ON  (%u/5)\n", (unsigned)LED_GPIO, count + 1U);
        fflush(stdout);
        delay_half_second();
        update_bits(output, LED_MASK, 0);
        puts("GPIO LOW, LED OFF");
        fflush(stdout);
        delay_half_second();
    }
    update_bits(output, LED_MASK, 0);
    munmap(mux.base, mux.size);
    munmap(gpio.base, gpio.size);
    puts("Done. External LED off.");
    return 0;
}
