#include "motor4.hpp"
#include "motor4_registers.hpp"

#if defined(__linux__)
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <sys/file.h>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace chuhe {
namespace {
class LinuxMotorIo : public MotorIo {
    struct Mapping {
        std::uintptr_t physical;
        std::size_t length;
        void* base;
    };
    std::vector<Mapping> maps_;
    int lock_fd_ = -1;

    bool MapRegion(int fd, std::uintptr_t physical, std::size_t length, std::string& error)
    {
        const long page = sysconf(_SC_PAGESIZE);
        if (page <= 0) { error = "cannot obtain Linux page size"; return false; }
        const std::uintptr_t page_size = static_cast<std::uintptr_t>(page);
        const std::uintptr_t base = physical - physical % page_size;
        const std::size_t offset = static_cast<std::size_t>(physical - base);
        const std::size_t size = ((offset + length + page_size - 1) / page_size) * page_size;
        void* pointer = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED,
                             fd, static_cast<off_t>(base));
        if (pointer == MAP_FAILED) {
            error = std::string("mmap /dev/mem: ") + std::strerror(errno);
            return false;
        }
        Mapping mapping = {base, size, pointer};
        maps_.push_back(mapping);
        return true;
    }

    volatile std::uint32_t* Locate(std::uintptr_t address)
    {
        if (address % 4U != 0) throw std::runtime_error("unaligned MMIO access");
        for (std::size_t i = 0; i < maps_.size(); ++i) {
            const Mapping& map = maps_[i];
            if (address >= map.physical && address - map.physical <= map.length - 4U) {
                return reinterpret_cast<volatile std::uint32_t*>(
                    static_cast<unsigned char*>(map.base) + (address - map.physical));
            }
        }
        throw std::runtime_error("MMIO address not mapped");
    }

public:
    ~LinuxMotorIo() override { Close(); }
    bool Open(std::string& error) override
    {
#if !defined(__loongarch__) && !defined(__loongarch64) && !defined(__loongarch64__)
        error = "real MMIO is only enabled for LoongArch Linux; use --dry-run on this machine";
        return false;
#else
        if (lock_fd_ >= 0) { error = "backend already open"; return false; }
        lock_fd_ = open("/run/lock/chuhe-motor4-atim.lock",
                        O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (lock_fd_ < 0) {
            error = std::string("open ATIM lock (check /run/lock and permissions): ") + std::strerror(errno);
            return false;
        }
        if (flock(lock_fd_, LOCK_EX | LOCK_NB) < 0) {
            error = "ATIM already owned by another Motor4 process";
            Close(); return false;
        }
        const int mem_fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
        if (mem_fd < 0) {
            error = std::string("open /dev/mem (root / firmware support required): ") + std::strerror(errno);
            Close(); return false;
        }
        const bool ok = MapRegion(mem_fd, reg::ATIM, 0x48, error) &&
                        MapRegion(mem_fd, reg::GPIO, 0x2C, error) &&
                        MapRegion(mem_fd, reg::MUX, 0x18, error);
        close(mem_fd);
        if (!ok) { Close(); return false; }
        error.clear();
        return true;
#endif
    }
    void Close() override
    {
        for (std::size_t i = 0; i < maps_.size(); ++i) munmap(maps_[i].base, maps_[i].length);
        maps_.clear();
        if (lock_fd_ >= 0) {
            flock(lock_fd_, LOCK_UN);
            close(lock_fd_);
            lock_fd_ = -1;
        }
    }
    std::uint32_t Read32(std::uintptr_t address) override
    {
        __sync_synchronize();
        const std::uint32_t value = *Locate(address);
        __sync_synchronize();
        return value;
    }
    void Write32(std::uintptr_t address, std::uint32_t value) override
    {
        __sync_synchronize();
        *Locate(address) = value;
        __sync_synchronize();
    }
    void SleepMs(std::uint32_t ms) override { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
    std::uint64_t NowMs() const override
    {
        return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    }
};
} // namespace
std::unique_ptr<MotorIo> MakeLinuxMotorIo() { return std::unique_ptr<MotorIo>(new LinuxMotorIo); }
} // namespace chuhe

#else
namespace chuhe {
namespace {
class UnavailableIo : public MotorIo {
public:
    bool Open(std::string& error) override { error = "hardware backend requires LoongArch Linux"; return false; }
    void Close() override {}
    std::uint32_t Read32(std::uintptr_t) override { return 0; }
    void Write32(std::uintptr_t, std::uint32_t) override {}
    void SleepMs(std::uint32_t) override {}
    std::uint64_t NowMs() const override { return 0; }
};
}
std::unique_ptr<MotorIo> MakeLinuxMotorIo() { return std::unique_ptr<MotorIo>(new UnavailableIo); }
}
#endif
