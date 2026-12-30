#ifndef CHUHE_MOTOR4_REGISTERS_HPP
#define CHUHE_MOTOR4_REGISTERS_HPP

#include <array>
#include <cstdint>

namespace chuhe { namespace reg {
// 来自本地 LQ_ATIM_PWM.hpp、LQ_HW_GPIO.hpp 和 LQ_MAP_ADDR.hpp。
static const std::uintptr_t ATIM = 0x16118000U;
static const std::uintptr_t GPIO = 0x16104000U;
static const std::uintptr_t MUX = 0x16000490U;
static const std::uintptr_t CR1 = ATIM + 0x00U;
static const std::uintptr_t EGR = ATIM + 0x14U;
static const std::uintptr_t CCMR1 = ATIM + 0x18U;
static const std::uintptr_t CCMR2 = ATIM + 0x1CU;
static const std::uintptr_t CCER = ATIM + 0x20U;
static const std::uintptr_t CNT = ATIM + 0x24U;
static const std::uintptr_t ARR = ATIM + 0x2CU;
static const std::uintptr_t CCR1 = ATIM + 0x34U;
static const std::uintptr_t BDTR = ATIM + 0x44U;
static const std::array<int, 4> PWM_GPIO = {{81, 82, 83, 76}};
static const std::array<std::uint32_t, 4> PWM_MUX = {{3U, 3U, 3U, 1U}};

// SDK 每 8 个 GPIO 对应一个字节；这里用对齐 32 位访问四个连续字节，
// 位号采用 gpio%32，避免将未对齐的字节地址强转成 uint32_t*。
inline std::uintptr_t Out(int gpio) { return GPIO + 0x10U + (gpio / 32) * 4U; }
inline std::uintptr_t Oen(int gpio) { return GPIO + (gpio / 32) * 4U; }
inline std::uint32_t Bit(int gpio) { return std::uint32_t(1) << (gpio % 32); }
inline std::uintptr_t Mux(int gpio) { return MUX + (gpio / 16) * 4U; }
inline unsigned MuxShift(int gpio) { return static_cast<unsigned>(gpio % 16) * 2U; }
inline std::uintptr_t Ccr(unsigned channel) { return CCR1 + channel * 4U; }

} } // namespace chuhe::reg
#endif
