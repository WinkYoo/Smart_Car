#include "motor4.hpp"
#include "motor4_registers.hpp"

#include <algorithm>

namespace chuhe {

Motor4::Motor4(MotorIo& io) : io_(io) {}
Motor4::~Motor4() { Close(); }

bool Motor4::Validate(const Motor4Config& config, std::string& error)
{
    if (config.clock_hz == 0 || config.pwm_hz == 0) {
        error = "clock_hz and pwm_hz must be nonzero"; return false;
    }
    const std::uint32_t ticks = config.clock_hz / config.pwm_hz;
    // 保守约束 ARR/CCR 在 16 位内，并让精度至少为 1000 个计数。
    if (ticks < 1000U || ticks > 65535U) {
        error = "timer period must be 1000..65535 ticks (default: 160MHz / 6400Hz)";
        return false;
    }
    if (config.max_duty < 1 || config.max_duty > 10000 ||
        config.timeout_ms < 20U || config.timeout_ms > 5000U ||
        config.reverse_pause_ms < 1U || config.reverse_pause_ms > 1000U) {
        error = "invalid duty limit, timeout or reversal pause"; return false;
    }
    std::array<bool, 90> used = {{false}};
    for (unsigned i = 0; i < 4; ++i) used[reg::PWM_GPIO[i]] = true;
    for (unsigned i = 0; i < 4; ++i) {
        const int pin = config.dir_gpio[i];
        if (pin < 0 || pin >= 90 || used[pin]) {
            error = "DIR GPIO out of range, repeated, or conflicts with PWM"; return false;
        }
        used[pin] = true;
    }
    if (config.enable_gpio < -1 || config.enable_gpio >= 90 ||
        (config.enable_gpio >= 0 && used[config.enable_gpio])) {
        error = "EN GPIO invalid or conflicts with another motor pin"; return false;
    }
    error.clear();
    return true;
}

void Motor4::WritePin(int gpio, bool high)
{
    const std::uintptr_t address = reg::Out(gpio);
    const std::uint32_t old = io_.Read32(address);
    io_.Write32(address, high ? old | reg::Bit(gpio) : old & ~reg::Bit(gpio));
}

void Motor4::SetPinMux(int gpio, std::uint32_t mux)
{
    const std::uintptr_t address = reg::Mux(gpio);
    const unsigned shift = reg::MuxShift(gpio);
    io_.Write32(address, (io_.Read32(address) & ~(3U << shift)) | (mux << shift));
}

void Motor4::SetPinOutput(int gpio, bool high)
{
    // 先准备输出锁存值，然后使能 GPIO 输出并接入引脚，避免先输出旧电平。
    WritePin(gpio, high);
    io_.Write32(reg::Oen(gpio), io_.Read32(reg::Oen(gpio)) & ~reg::Bit(gpio));
    SetPinMux(gpio, 0);
}

void Motor4::WriteEnable(bool enable)
{
    if (config_.enable_gpio >= 0) {
        WritePin(config_.enable_gpio, enable == config_.enable_active_high);
    }
}

void Motor4::Quiesce()
{
    WriteEnable(false);
    // 停止时由 GPIO 明确输出 PWM 的无效电平，不依赖外设关闭后的浮空电平。
    for (unsigned i = 0; i < 4; ++i) {
        SetPinOutput(reg::PWM_GPIO[i], !config_.pwm_active_high);
    }
    io_.Write32(reg::CCER, 0);
    io_.Write32(reg::BDTR, 0);
    io_.Write32(reg::CR1, 0x80U); // ARPE=1，CEN=0。
    for (unsigned i = 0; i < 4; ++i) io_.Write32(reg::Ccr(i), 0);
    io_.Write32(reg::EGR, 1);
    applied_.fill(0);
}

void Motor4::Activate()
{
    // PWM 模式1，正极性输出有效高脉冲；反极性对应有效低。
    const std::uint32_t polarity = config_.pwm_active_high ? 0U : 0x2222U;
    io_.Write32(reg::CCER, 0x1111U | polarity);
    io_.Write32(reg::BDTR, 1U << 15); // MOE=1；不启用互补输出。
    io_.Write32(reg::CR1, 0x81U);    // ARPE=1，CEN=1。
    for (unsigned i = 0; i < 4; ++i) {
        SetPinMux(reg::PWM_GPIO[i], reg::PWM_MUX[i]);
    }
    WriteEnable(true);
}

bool Motor4::Init(const Motor4Config& config, std::string& error)
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (initialized_) { error = "already initialized; call Close first"; return false; }
    if (!Validate(config, error)) return false;
    if (!io_.Open(error)) return false;
    config_ = config;
    ticks_ = config.clock_hz / config.pwm_hz;
    if (config_.enable_gpio >= 0) {
        SetPinOutput(config_.enable_gpio, !config_.enable_active_high);
    }
    Quiesce();
    for (unsigned i = 0; i < 4; ++i) {
        SetPinOutput(config_.dir_gpio[i], config_.reverse_dir[i]);
    }
    // 与本地 SDK 相同，按其 ATIM 输入时钟/预分频初始状态计算 ARR。
    // 不改未在本地头文件定义的寄存器；上板须测量实际 PWM 频率。
    io_.Write32(reg::CNT, 0);
    io_.Write32(reg::ARR, ticks_ - 1U);
    io_.Write32(reg::CCMR1, 0x6868U); // CH1/2 输出，PWM1，CCR预装载。
    io_.Write32(reg::CCMR2, 0x6868U); // CH3/4。
    io_.Write32(reg::EGR, 1);
    last_sign_.fill(0);
    last_command_ms_ = io_.NowMs();
    initialized_ = true;
    armed_ = false;
    error.clear();
    return true;
}

bool Motor4::Arm(std::string& error)
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (!initialized_) { error = "call Init first"; return false; }
    if (armed_) { error = "already armed"; return false; }
    Quiesce();
    // 保留上一非零方向，用于 Stop 后立即反转时的换向等待。
    Activate();
    last_command_ms_ = io_.NowMs();
    armed_ = true;
    error.clear();
    return true;
}

bool Motor4::SetAll(const std::array<int, 4>& duty, std::string& error)
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (!initialized_ || !armed_) { error = "not armed"; return false; }
    const std::uint64_t command_ms = io_.NowMs();
    if (command_ms - last_command_ms_ >= config_.timeout_ms) {
        StopLocked(); error = "command timed out; Arm again"; return false;
    }
    std::array<int, 4> next;
    bool reversing = false;
    for (unsigned i = 0; i < 4; ++i) {
        if (duty[i] < -10000 || duty[i] > 10000) {
            StopLocked(); error = "duty outside -10000..10000"; return false;
        }
        next[i] = std::max(-config_.max_duty, std::min(config_.max_duty, duty[i]));
        const int sign = (next[i] > 0) - (next[i] < 0);
        if (sign != 0 && last_sign_[i] != 0 && sign != last_sign_[i]) reversing = true;
    }
    if (reversing) {
        Quiesce();
        io_.SleepMs(config_.reverse_pause_ms);
    }
    // 换向等待或线程调度可能耗尽本次命令的有效期，不能恢复过期输出。
    if (io_.NowMs() - command_ms >= config_.timeout_ms) {
        StopLocked(); error = "command expired during update; Arm again"; return false;
    }
    for (unsigned i = 0; i < 4; ++i) {
        const int sign = (next[i] > 0) - (next[i] < 0);
        if (sign != 0) {
            WritePin(config_.dir_gpio[i], (sign > 0) != config_.reverse_dir[i]);
            last_sign_[i] = sign;
        }
        const unsigned magnitude = static_cast<unsigned>(next[i] < 0 ? -next[i] : next[i]);
        const std::uint32_t compare = static_cast<std::uint32_t>(
            (static_cast<std::uint64_t>(ticks_) * magnitude) / 10000U);
        io_.Write32(reg::Ccr(i), compare);
    }
    // 同时装载四路新占空比；不在运行中修改公共频率。
    io_.Write32(reg::EGR, 1);
    if (reversing) Activate();
    applied_ = next;
    last_command_ms_ = command_ms;
    error.clear();
    return true;
}

void Motor4::StopLocked()
{
    if (initialized_) Quiesce();
    armed_ = false;
}

bool Motor4::CheckTimeout()
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (initialized_ && armed_ && io_.NowMs() - last_command_ms_ >= config_.timeout_ms) {
        StopLocked(); return true;
    }
    return false;
}

void Motor4::Stop()
{
    std::lock_guard<std::mutex> guard(mutex_);
    StopLocked();
}

void Motor4::Close()
{
    std::lock_guard<std::mutex> guard(mutex_);
    if (!initialized_) return;
    StopLocked();
    io_.Close();
    initialized_ = false;
}

bool Motor4::IsArmed() const
{
    std::lock_guard<std::mutex> guard(mutex_);
    return armed_;
}

std::array<int, 4> Motor4::AppliedDuty() const
{
    std::lock_guard<std::mutex> guard(mutex_);
    return applied_;
}

} // namespace chuhe
