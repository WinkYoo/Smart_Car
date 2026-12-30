#ifndef CHUHE_MOTOR4_HPP
#define CHUHE_MOTOR4_HPP

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace chuhe {

// ATIM 的四路统一管理；GPIO 编号沿用本地龙邱 2K0301 核心板例程。
struct Motor4Config {
    std::uint32_t clock_hz = 160000000U;
    std::uint32_t pwm_hz = 6400U;
    std::array<int, 4> dir_gpio = {{21, 22, 23, 24}};
    std::array<bool, 4> reverse_dir = {{false, false, false, false}};
    bool pwm_active_high = true;
    int enable_gpio = -1;              // -1=未连接统一 EN/STBY；其电平由硬件处理。
    bool enable_active_high = true;
    int max_duty = 2000;               // 万分比；2000=20%，不是目标转速。
    std::uint32_t reverse_pause_ms = 100;
    std::uint32_t timeout_ms = 300;      // 需周期调用 CheckTimeout，非独立硬件看门狗。
};

// 便于在电脑上以模拟寄存器验证；实车使用 MakeLinuxMotorIo()。
class MotorIo {
public:
    virtual ~MotorIo() {}
    virtual bool Open(std::string& error) = 0;
    virtual void Close() = 0;
    virtual std::uint32_t Read32(std::uintptr_t address) = 0;
    virtual void Write32(std::uintptr_t address, std::uint32_t value) = 0;
    virtual void SleepMs(std::uint32_t ms) = 0;
    virtual std::uint64_t NowMs() const = 0;
};

class Motor4 {
public:
    explicit Motor4(MotorIo& io);
    ~Motor4();
    Motor4(const Motor4&) = delete;
    Motor4& operator=(const Motor4&) = delete;

    // 构造不访问硬件；Init 成功后仍停止，Arm 后才能接受非零命令。
    bool Init(const Motor4Config& config, std::string& error);
    bool Arm(std::string& error);
    // 输入范围 -10000..10000，按 max_duty 限幅。顺序为 M1、M2、M3、M4。
    // 任一路实际换向时先让四路输出归零，等待 reverse_pause_ms 再更新方向。
    // 等待期间命令过期则保持停止并撤销 Arm；本调用持锁，Stop 需等待其返回。
    bool SetAll(const std::array<int, 4>& duty, std::string& error);
    // 超时后停车并撤销 Arm。必须由控制循环/监测线程定期调用。
    bool CheckTimeout();
    // 停止驱动信号并撤销 Arm；实际滑行/制动由驱动器真值表决定。
    void Stop();
    void Close();
    bool IsArmed() const;
    std::array<int, 4> AppliedDuty() const;

private:
    static bool Validate(const Motor4Config& config, std::string& error);
    void SetPinMux(int gpio, std::uint32_t mux);
    void SetPinOutput(int gpio, bool high);
    void WritePin(int gpio, bool high);
    void WriteEnable(bool enable);
    void Quiesce();
    void Activate();
    void StopLocked();
    MotorIo& io_;
    mutable std::mutex mutex_;
    Motor4Config config_;
    bool initialized_ = false;
    bool armed_ = false;
    std::uint32_t ticks_ = 0;
    std::uint64_t last_command_ms_ = 0;
    std::array<int, 4> last_sign_ = {{0, 0, 0, 0}};
    std::array<int, 4> applied_ = {{0, 0, 0, 0}};
};

// Linux 后端独占 ATIM；需 /dev/mem 权限。Windows 上仅用于编译测试，不可调用。
std::unique_ptr<MotorIo> MakeLinuxMotorIo();

} // namespace chuhe
#endif
