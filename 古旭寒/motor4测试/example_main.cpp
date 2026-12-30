#include "motor4.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <thread>

namespace {
volatile std::sig_atomic_t stop_requested = 0;
void RequestStop(int) { stop_requested = 1; } // 信号处理器不做 MMIO、互斥锁或 printf。

bool ParseInt(const char* text, int& value)
{
    if (text == NULL || *text == '\0') return false;
    errno = 0;
    char* end = NULL;
    const long parsed = std::strtol(text, &end, 10);
    if (errno != 0 || *end != '\0' || parsed < std::numeric_limits<int>::min() ||
        parsed > std::numeric_limits<int>::max()) return false;
    value = static_cast<int>(parsed);
    return true;
}

void Usage()
{
    std::puts(
        "Motor4: 2K0301 brushed DC motors, PWM+DIR, ATIM CH1..4\n"
        "No arguments / --dry-run: print configuration; never open /dev/mem.\n"
        "  --run M1 M2 M3 M4   Explicitly run signed duty commands (-10000..10000).\n"
        "  --seconds N         Test duration, 1..10 seconds (default 2).\n"
        "  --limit N           Absolute duty limit, 1..10000 (default 2000 = 20%).\n"
        "  --freq N            Common PWM frequency in Hz (default 6400).\n"
        "  --invert N          Reverse logical direction of motor 1..4; repeatable.\n"
        "  --enable-pin N      Optional common EN/STBY GPIO (default disconnected).\n"
        "  --enable-low        EN/STBY is active-low (default active-high).\n"
        "  --pwm-low           PWM input is active-low (default active-high).\n"
        "  --stop              Initialize this hardware to stopped; cannot preempt owner.\n"
        "  --help              Show this text.\n"
        "Examples:\n"
        "  ./motor4_demo --dry-run\n"
        "  ./motor4_demo --run 1000 0 0 0 --seconds 2\n"
        "  ./motor4_demo --run 1000 1000 1000 1000 --seconds 2\n"
        "Ctrl+C / SIGTERM requests orderly stop. Not a hardware emergency stop.\n");
}
}

int main(int argc, char** argv)
{
    chuhe::Motor4Config config;
    std::array<int, 4> commands = {{0, 0, 0, 0}};
    bool run = false;
    bool stop_only = false;
    bool dry_run = false;
    int seconds = 2;
    for (int i = 1; i < argc; ++i) {
        const char* arg = argv[i];
        if (std::strcmp(arg, "--help") == 0) { Usage(); return 0; }
        if (std::strcmp(arg, "--dry-run") == 0) { dry_run = true; continue; }
        if (std::strcmp(arg, "--stop") == 0) { stop_only = true; continue; }
        if (std::strcmp(arg, "--pwm-low") == 0) { config.pwm_active_high = false; continue; }
        if (std::strcmp(arg, "--enable-low") == 0) { config.enable_active_high = false; continue; }
        if (std::strcmp(arg, "--run") == 0) {
            if (run || i + 4 >= argc) { std::fputs("--run requires four integer duties\n", stderr); return 2; }
            run = true;
            for (unsigned m = 0; m < 4; ++m) {
                if (!ParseInt(argv[++i], commands[m]) || commands[m] < -10000 || commands[m] > 10000) {
                    std::fputs("duty must be -10000..10000\n", stderr); return 2;
                }
            }
            continue;
        }
        int value;
        if (i + 1 >= argc || !ParseInt(argv[i + 1], value)) {
            std::fprintf(stderr, "unknown option / missing integer: %s\n", arg); return 2;
        }
        ++i;
        if (std::strcmp(arg, "--seconds") == 0 && value >= 1 && value <= 10) seconds = value;
        else if (std::strcmp(arg, "--limit") == 0 && value >= 1 && value <= 10000) config.max_duty = value;
        else if (std::strcmp(arg, "--freq") == 0 && value > 0) config.pwm_hz = static_cast<std::uint32_t>(value);
        else if (std::strcmp(arg, "--enable-pin") == 0 && value >= 0 && value < 90) config.enable_gpio = value;
        else if (std::strcmp(arg, "--invert") == 0 && value >= 1 && value <= 4) config.reverse_dir[value - 1] = true;
        else { std::fprintf(stderr, "invalid option or value: %s\n", arg); return 2; }
    }
    if ((run && stop_only) || (dry_run && (run || stop_only))) {
        std::fputs("choose exactly one of --run, --stop, --dry-run\n", stderr); return 2;
    }
    std::printf("PWM GPIO: 81 82 83 76; DIR GPIO: %d %d %d %d\n",
                config.dir_gpio[0], config.dir_gpio[1], config.dir_gpio[2], config.dir_gpio[3]);
    std::printf("frequency=%lu Hz, duty-limit=%d/10000, PWM-active=%s, EN-pin=%d (%s)\n",
                static_cast<unsigned long>(config.pwm_hz), config.max_duty,
                config.pwm_active_high ? "HIGH" : "LOW", config.enable_gpio,
                config.enable_active_high ? "HIGH" : "LOW");
    std::printf("reverse-dir=%d %d %d %d\n", config.reverse_dir[0], config.reverse_dir[1],
                config.reverse_dir[2], config.reverse_dir[3]);
    if (!run && !stop_only) {
        std::puts("DRY RUN ONLY: hardware untouched. Use --help for deliberate test commands.");
        return 0;
    }

    std::signal(SIGINT, RequestStop);
    std::signal(SIGTERM, RequestStop);
    std::unique_ptr<chuhe::MotorIo> io = chuhe::MakeLinuxMotorIo();
    chuhe::Motor4 motors(*io);
    std::string error;
    if (!motors.Init(config, error)) {
        std::fprintf(stderr, "Init failed: %s\n", error.c_str()); return 1;
    }
    if (stop_only || stop_requested) {
        motors.Stop();
        std::puts("Motor outputs stopped."); return 0;
    }
    if (!motors.Arm(error)) { std::fprintf(stderr, "Arm failed: %s\n", error.c_str()); return 1; }
    std::printf("RUN for up to %d seconds; requested duties=%d %d %d %d (limited).\n",
                seconds, commands[0], commands[1], commands[2], commands[3]);
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
    int result = 0;
    while (!stop_requested && std::chrono::steady_clock::now() < end) {
        if (motors.CheckTimeout()) {
            std::fputs("Command watchdog expired; stopped.\n", stderr); result = 1; break;
        }
        if (!motors.SetAll(commands, error)) {
            std::fprintf(stderr, "SetAll failed: %s\n", error.c_str()); result = 1; break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    motors.Stop();
    std::puts("Motor outputs stopped; driver truth table determines coast/brake behavior.");
    return result;
}
