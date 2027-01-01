/**
 * @file sim_bridge.cpp
 * @brief SimBridgeBackend 与 lockstep cord_clock_t 实现（零堆分配热路径）。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE 1
#endif

#include "sim_bridge.hpp"

#include <cord/shm_layout.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <linux/futex.h>
#include <memory>
#include <new>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

namespace cord::hald {

namespace {

constexpr uint32_t kSimMaxBuses = 8u;
constexpr uint64_t kLockCheckIntervalNs = 1000000ULL;

int32_t errno_to_code(int err) noexcept {
    switch (err) {
    case ENOENT:
        return CORD_ERR_NOENT;
    case EACCES:
    case EPERM:
        return CORD_ERR_PERM;
    case ENOMEM:
        return CORD_ERR_NOMEM;
    case EBUSY:
    case EAGAIN:
        return CORD_ERR_BUSY;
    default:
        return CORD_ERR_IO;
    }
}

inline uint32_t load_u32_acquire(const uint32_t* ptr) noexcept {
    return __atomic_load_n(ptr, __ATOMIC_ACQUIRE);
}

inline void store_u32_release(uint32_t* ptr, uint32_t value) noexcept {
    __atomic_store_n(ptr, value, __ATOMIC_RELEASE);
}

inline uint64_t load_u64_acquire(const uint64_t* ptr) noexcept {
    return __atomic_load_n(ptr, __ATOMIC_ACQUIRE);
}

int32_t futex_wait_word(const uint32_t* addr, uint32_t expected, uint32_t timeout_ms) noexcept {
    struct timespec ts{};
    ts.tv_sec = static_cast<time_t>(timeout_ms / 1000u);
    ts.tv_nsec = static_cast<long>((timeout_ms % 1000u) * 1000000u);
    const long rc =
        ::syscall(SYS_futex, reinterpret_cast<uintptr_t>(addr), FUTEX_WAIT, expected, &ts, nullptr, 0u);
    if (rc == 0L) {
        return CORD_OK;
    }
    if (errno == EAGAIN || errno == EINTR) {
        return CORD_OK;
    }
    if (errno == ETIMEDOUT) {
        return CORD_ERR_TIMEOUT;
    }
    return CORD_ERR_IO;
}

void futex_wake_word(uint32_t* addr) noexcept {
    (void)::syscall(SYS_futex, reinterpret_cast<uintptr_t>(addr), FUTEX_WAKE, 0x7fffffff, nullptr, nullptr,
                    0u);
}

void set_error(std::string* error, const char* message) {
    if (error != nullptr) {
        *error = message;
    }
}

bool valid_plant_id(const std::string& id) noexcept {
    if (id.empty() || id.size() > 48u || id == "." || id == "..") {
        return false;
    }
    for (char ch : id) {
        const bool ok = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') ||
                        ch == '_' || ch == '-' || ch == '.';
        if (!ok) {
            return false;
        }
    }
    return true;
}

std::string runtime_root() {
    const char* env = std::getenv("CORD_RUNTIME_DIR");
    if (env != nullptr && env[0] != '\0') {
        return std::string(env);
    }
    return std::string("/run/cord");
}

int32_t verify_lock_held(const std::string& lock_path) {
    const int fd = ::open(lock_path.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        return errno_to_code(errno);
    }
    struct flock fl{};
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 1;
    const int rc = ::fcntl(fd, F_OFD_GETLK, &fl);
    const int err = errno;
    (void)::close(fd);
    if (rc != 0) {
        return errno_to_code(err);
    }
    if (fl.l_type == F_UNLCK) {
        return CORD_ERR_PEER_DEAD;
    }
    return CORD_OK;
}

bool cmd_valid(const cord_hal_mech_cmd_t& cmd) noexcept {
    return cmd.mode <= CORD_ACT_MODE_HOLD && std::isfinite(cmd.q_des) && std::isfinite(cmd.dq_des) &&
           std::isfinite(cmd.tau_ff) && std::isfinite(cmd.kp) && std::isfinite(cmd.kd) &&
           std::isfinite(cmd.torque_limit);
}

cord_hal_mech_cmd_t disable_cmd() noexcept {
    cord_hal_mech_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_DISABLE;
    return cmd;
}

uint64_t clock_now_ns(const cord_clock_t* fallback) noexcept {
    if (fallback != nullptr && fallback->now_mono_ns != nullptr) {
        return fallback->now_mono_ns(fallback->ctx);
    }
    return cord_now_mono_ns();
}

}  // namespace

struct SimBridgeBackend::Impl {
    SimBridgeConfig cfg;
    bool initialized = false;
    bool started = false;
    bool lockstep = true;
    uint32_t timeout_ms = 500u;

    int shm_fd = -1;
    int hal_lock_fd = -1;
    cord_sim_plant_t* plant = nullptr;
    std::string shm_path;
    std::string lock_path;
    std::string hal_lock_path;

    /* P0 #2：对端崩溃/卡死后的粘性故障标志与期望回执 */
    bool peer_faulted = false;
    uint32_t expected_tick_ack = 0u;

    /* P1 #5：复位后单调时钟映射，保证 now_mono_ns / 时间戳永不倒流 */
    mutable uint32_t last_reset_seq = 0u;
    mutable uint64_t last_raw_sim_time_ns = 0u;
    mutable uint64_t mono_offset_ns = 0u;
    mutable uint64_t last_lock_check_ns = 0u;
    uint64_t last_wall_sim_time_ns = 0u;
    uint64_t last_wall_progress_mono_ns = 0u;

    uint32_t heartbeat = 0u;
    uint32_t tx_frames = 0u;
    uint32_t rx_frames = 0u;
    uint32_t rx_seq[CORD_SIM_MAX_ACTUATORS]{};
    uint32_t tx_disable_seq[CORD_SIM_MAX_ACTUATORS]{};
    uint32_t actual_sent_mode[CORD_SIM_MAX_ACTUATORS]{};
    uint32_t online[CORD_SIM_MAX_ACTUATORS]{};
    uint32_t has_rx[CORD_SIM_MAX_ACTUATORS]{};
    uint64_t last_rx_ns[CORD_SIM_MAX_ACTUATORS]{};
    bool quiesced[kSimMaxBuses]{};
    uint32_t quiesce_count[kSimMaxBuses]{};
    bool quiesce_any = false;

    void release_hal_lock() noexcept {
        if (hal_lock_fd >= 0) {
            struct flock fl{};
            fl.l_type = F_UNLCK;
            fl.l_whence = SEEK_SET;
            fl.l_start = 0;
            fl.l_len = 1;
            (void)::fcntl(hal_lock_fd, F_OFD_SETLK, &fl);
            (void)::close(hal_lock_fd);
            hal_lock_fd = -1;
        }
    }

    void cleanup() noexcept {
        if (plant != nullptr) {
            if (started) {
                write_all_disable_snapshot();
                store_u32_release(&plant->hdr.hal_connected, 0u);
            }
            (void)::munmap(plant, sizeof(cord_sim_plant_t));
            plant = nullptr;
        }
        release_hal_lock();
        if (shm_fd >= 0) {
            (void)::close(shm_fd);
            shm_fd = -1;
        }
        initialized = false;
        started = false;
        peer_faulted = false;
        expected_tick_ack = 0u;
    }

    /* 单调映射：reset_seq 变化或 raw 回退时累加偏移，保证返回值永不倒流 */
    uint64_t apply_mono_clock(uint64_t raw, uint32_t rs) const noexcept {
        const uint64_t prev_mapped = last_raw_sim_time_ns + mono_offset_ns;
        if (rs != last_reset_seq || raw < last_raw_sim_time_ns) {
            if ((raw + mono_offset_ns) < prev_mapped) {
                mono_offset_ns = prev_mapped - raw;
            }
            last_reset_seq = rs;
        }
        last_raw_sim_time_ns = raw;
        return raw + mono_offset_ns;
    }

    uint64_t update_mono_clock() const noexcept {
        if (!lockstep || plant == nullptr) {
            return clock_now_ns(cfg.fallback_clock);
        }
        uint64_t raw = last_raw_sim_time_ns;
        uint32_t rs = last_reset_seq;
        for (uint32_t attempt = 0u; attempt < 1000u; ++attempt) {
            const uint32_t s1 = cord_sim_seqlock_begin_read(&plant->hdr.state_seqlock);
            if ((s1 & 1u) != 0u) {
                continue;
            }
            const uint64_t r = load_u64_acquire(&plant->hdr.sim_time_ns);
            const uint32_t seq = load_u32_acquire(&plant->hdr.reset_seq);
            const uint32_t s2 = cord_sim_seqlock_end_read(&plant->hdr.state_seqlock);
            if (s1 == s2) {
                raw = r;
                rs = seq;
                break;
            }
        }
        return apply_mono_clock(raw, rs);
    }

    bool healthy() const noexcept {
        if (plant == nullptr || !initialized || !started || peer_faulted) {
            return false;
        }
        if (load_u32_acquire(&plant->hdr.plant_alive) == 0u) {
            return false;
        }
        if (lockstep) {
            const uint32_t ack = load_u32_acquire(&plant->hdr.sim_tick_ack);
            if (ack != expected_tick_ack) {
                return false;
            }
        }
        return true;
    }

    bool read_state_snapshot(cord_hal_mech_state_t* states, cord_imu_t* imus,
                             cord_hal_safety_din_t* din, uint64_t* out_sim_time_ns = nullptr,
                             uint32_t* out_reset_seq = nullptr) const noexcept {
        if (plant == nullptr) {
            return false;
        }
        const uint32_t act_count = cfg.actuator_count;
        const uint32_t imu_count = cfg.imu_count;
        const std::size_t state_words =
            static_cast<std::size_t>(act_count) * sizeof(cord_hal_mech_state_t) / sizeof(uint32_t);
        const std::size_t imu_words =
            static_cast<std::size_t>(imu_count) * sizeof(cord_imu_t) / sizeof(uint32_t);
        const std::size_t din_words = sizeof(cord_hal_safety_din_t) / sizeof(uint32_t);
        uint32_t local[CORD_SIM_SNAPSHOT_MAX_WORDS]{};
        for (uint32_t attempt = 0u; attempt < 1000u; ++attempt) {
            const uint32_t s1 = cord_sim_seqlock_begin_read(&plant->hdr.state_seqlock);
            if ((s1 & 1u) != 0u) {
                continue;
            }
            if (states != nullptr && act_count > 0u) {
                cord_sim_words_load_acquire(local, reinterpret_cast<const uint32_t*>(plant->state_actuators),
                                            state_words);
                std::memcpy(states, local, state_words * sizeof(uint32_t));
            }
            if (imus != nullptr && imu_count > 0u) {
                cord_sim_words_load_acquire(local, reinterpret_cast<const uint32_t*>(plant->state_imus),
                                            imu_words);
                std::memcpy(imus, local, imu_words * sizeof(uint32_t));
            }
            if (din != nullptr) {
                cord_sim_words_load_acquire(local, reinterpret_cast<const uint32_t*>(&plant->safety_din),
                                            din_words);
                std::memcpy(din, local, din_words * sizeof(uint32_t));
            }
            const uint64_t snap_time = load_u64_acquire(&plant->hdr.sim_time_ns);
            const uint32_t snap_reset = load_u32_acquire(&plant->hdr.reset_seq);
            const uint32_t s2 = cord_sim_seqlock_end_read(&plant->hdr.state_seqlock);
            if (s1 == s2) {
                if (out_sim_time_ns != nullptr) {
                    *out_sim_time_ns = snap_time;
                }
                if (out_reset_seq != nullptr) {
                    *out_reset_seq = snap_reset;
                }
                return true;
            }
        }
        return false;
    }

    bool read_safety_din_snapshot(cord_hal_safety_din_t* din) const noexcept {
        if (plant == nullptr || din == nullptr) {
            return false;
        }
        const std::size_t din_words = sizeof(cord_hal_safety_din_t) / sizeof(uint32_t);
        uint32_t local[sizeof(cord_hal_safety_din_t) / sizeof(uint32_t)]{};
        for (uint32_t attempt = 0u; attempt < 1000u; ++attempt) {
            const uint32_t s1 = cord_sim_seqlock_begin_read(&plant->hdr.state_seqlock);
            if ((s1 & 1u) != 0u) {
                continue;
            }
            cord_sim_words_load_acquire(local, reinterpret_cast<const uint32_t*>(&plant->safety_din),
                                        din_words);
            const uint32_t s2 = cord_sim_seqlock_end_read(&plant->hdr.state_seqlock);
            if (s1 == s2) {
                std::memcpy(din, local, din_words * sizeof(uint32_t));
                return true;
            }
        }
        return false;
    }

    void write_cmd_snapshot(const cord_hal_mech_cmd_t* cmds, uint32_t count) noexcept {
        if (plant == nullptr) {
            return;
        }
        const std::size_t bytes = static_cast<std::size_t>(count) * sizeof(cord_hal_mech_cmd_t);
        const std::size_t words = bytes / sizeof(uint32_t);
        uint32_t local[CORD_SIM_MAX_ACTUATORS * sizeof(cord_hal_mech_cmd_t) / sizeof(uint32_t)]{};
        std::memcpy(local, cmds, bytes);
        const uint32_t odd = cord_sim_seqlock_begin_write(&plant->hdr.cmd_seqlock);
        cord_sim_words_store_release(reinterpret_cast<uint32_t*>(plant->cmd_actuators), local, words);
        cord_sim_seqlock_end_write(&plant->hdr.cmd_seqlock, odd);
    }

    /* P1 #7：立即向 SHM 落盘全轴 DISABLE 并更新实发回执 */
    void write_all_disable_snapshot() noexcept {
        if (plant == nullptr) {
            return;
        }
        cord_hal_mech_cmd_t scratch[CORD_SIM_MAX_ACTUATORS]{};
        const uint32_t count = cfg.actuator_count;
        for (uint32_t i = 0u; i < count; ++i) {
            scratch[i] = disable_cmd();
        }
        write_cmd_snapshot(scratch, count);
        for (uint32_t i = 0u; i < count; ++i) {
            actual_sent_mode[i] = CORD_ACT_MODE_DISABLE;
            ++tx_disable_seq[i];
        }
    }
};

SimBridgeBackend::SimBridgeBackend() : impl_(new (std::nothrow) Impl()) {
}

SimBridgeBackend::~SimBridgeBackend() {
    if (impl_ != nullptr) {
        impl_->cleanup();
        delete impl_;
        impl_ = nullptr;
    }
}

int32_t SimBridgeBackend::init(const SimBridgeConfig& config, std::string* error) {
    if (impl_ == nullptr) {
        return CORD_ERR_NOMEM;
    }
    Impl& impl = *impl_;
    if (impl.initialized) {
        return CORD_ERR_BUSY;
    }
    if (!valid_plant_id(config.plant_id)) {
        set_error(error, "plant_id 非法");
        return CORD_ERR_INVAL;
    }
    if (config.actuator_count == 0u || config.actuator_count > CORD_SIM_MAX_ACTUATORS) {
        set_error(error, "actuator_count 必须在 1..64");
        return CORD_ERR_INVAL;
    }
    if (config.imu_count > CORD_SIM_MAX_IMUS) {
        set_error(error, "imu_count 必须在 0..4");
        return CORD_ERR_INVAL;
    }
    if (config.step_dt_ns == 0u) {
        set_error(error, "step_dt_ns 必须非零");
        return CORD_ERR_INVAL;
    }
    impl.cfg = config;
    impl.timeout_ms = (config.timeout_ms == 0u) ? 500u : config.timeout_ms;
    const std::string root = runtime_root();
    impl.shm_path = root + "/shm/sim_plant_" + config.plant_id;
    impl.lock_path = root + "/locks/sim_plant_" + config.plant_id + ".lock";
    impl.hal_lock_path = root + "/locks/sim_plant_" + config.plant_id + ".hal.lock";

    int32_t rc = verify_lock_held(impl.lock_path);
    if (rc != CORD_OK) {
        set_error(error, rc == CORD_ERR_PEER_DEAD ? "cord-simd 未持有仿真私有锁" : "无法打开仿真私有锁文件");
        return rc;
    }
    /* P2 #8：O_NOFOLLOW + S_ISREG 强校验 */
    const int fd = ::open(impl.shm_path.c_str(), O_RDWR | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) {
        set_error(error, "无法打开 SimPlantPDI 私有 SHM");
        return errno_to_code(errno);
    }
    struct stat st{};
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) ||
        st.st_size < static_cast<off_t>(sizeof(cord_sim_plant_t))) {
        (void)::close(fd);
        set_error(error, "SimPlantPDI 私有 SHM 非常规文件或尺寸非法");
        return CORD_ERR_CORRUPT;
    }
    void* mapped = ::mmap(nullptr, sizeof(cord_sim_plant_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (mapped == MAP_FAILED) {
        (void)::close(fd);
        set_error(error, "SimPlantPDI 私有 SHM mmap 失败");
        return errno_to_code(errno);
    }
    impl.shm_fd = fd;
    impl.plant = static_cast<cord_sim_plant_t*>(mapped);
    cord_sim_plant_hdr_t& hdr = impl.plant->hdr;
    const uint32_t magic = load_u32_acquire(&hdr.magic);
    if (magic != CORD_SIM_PLANT_MAGIC) {
        impl.cleanup();
        set_error(error, "SimPlantPDI magic 校验失败");
        return CORD_ERR_CORRUPT;
    }
    if (hdr.abi_version != CORD_SIM_PLANT_ABI_VERSION ||
        hdr.struct_size != static_cast<uint32_t>(sizeof(cord_sim_plant_hdr_t))) {
        impl.cleanup();
        set_error(error, "SimPlantPDI ABI 版本不匹配");
        return CORD_ERR_ABI_MISMATCH;
    }
    if (hdr.layout_hash != CORD_SIM_PLANT_LAYOUT_HASH) {
        impl.cleanup();
        set_error(error, "SimPlantPDI layout_hash 不匹配");
        return CORD_ERR_LAYOUT_MISMATCH;
    }
    if (hdr.actuator_count != config.actuator_count || hdr.imu_count != config.imu_count) {
        impl.cleanup();
        set_error(error, "SimPlantPDI 轴/IMU 数量与配置不匹配");
        return CORD_ERR_INVAL;
    }
    if (hdr.step_dt_ns != config.step_dt_ns) {
        impl.cleanup();
        set_error(error, "SimPlantPDI step_dt_ns 与配置不匹配");
        return CORD_ERR_INVAL;
    }
    if (hdr.lockstep_mode > CORD_SIM_LOCKSTEP_MODE_TICK) {
        impl.cleanup();
        set_error(error, "SimPlantPDI lockstep_mode 非法");
        return CORD_ERR_INVAL;
    }
    const bool header_lockstep = (hdr.lockstep_mode == CORD_SIM_LOCKSTEP_MODE_TICK);
    if (header_lockstep != config.lockstep) {
        impl.cleanup();
        set_error(error, "SimPlantPDI lockstep_mode 与配置不匹配");
        return CORD_ERR_INVAL;
    }
    impl.lockstep = header_lockstep;
    for (uint32_t i = 0u; i < CORD_SIM_MAX_ACTUATORS; ++i) {
        impl.rx_seq[i] = 0u;
        impl.tx_disable_seq[i] = 0u;
        impl.actual_sent_mode[i] = CORD_ACT_MODE_DISABLE;
        impl.online[i] = 0u;
        impl.has_rx[i] = 0u;
        impl.last_rx_ns[i] = 0u;
    }
    for (uint32_t i = 0u; i < kSimMaxBuses; ++i) {
        impl.quiesced[i] = false;
        impl.quiesce_count[i] = 0u;
    }
    impl.quiesce_any = false;
    impl.heartbeat = 0u;
    impl.tx_frames = 0u;
    impl.rx_frames = 0u;
    impl.peer_faulted = false;
    impl.expected_tick_ack = 0u;
    impl.last_reset_seq = load_u32_acquire(&hdr.reset_seq);
    impl.last_raw_sim_time_ns = load_u64_acquire(&hdr.sim_time_ns);
    impl.mono_offset_ns = 0u;
    impl.last_lock_check_ns = 0u;
    impl.hal_lock_fd = -1;
    impl.initialized = true;
    return CORD_OK;
}

int32_t SimBridgeBackend::start() {
    if (impl_ == nullptr || !impl_->initialized || impl_->plant == nullptr) {
        return CORD_ERR_INVAL;
    }
    Impl& impl = *impl_;
    if (impl.started) {
        return CORD_OK;
    }
    if (load_u32_acquire(&impl.plant->hdr.plant_alive) == 0u) {
        return CORD_ERR_PEER_DEAD;
    }
    /* P2 #9：非阻塞 OFD 写锁防止双 cord-hald 挂载同一 plant_id */
    const int fd = ::open(impl.hal_lock_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0660);
    if (fd < 0) {
        return errno_to_code(errno);
    }
    (void)::fchmod(fd, 0660);
    struct flock fl{};
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 1;
    if (::fcntl(fd, F_OFD_SETLK, &fl) != 0) {
        const int err = errno;
        (void)::close(fd);
        return (err == EAGAIN || err == EACCES) ? CORD_ERR_BUSY : errno_to_code(err);
    }
    impl.hal_lock_fd = fd;
    for (uint32_t i = 0u; i < kSimMaxBuses; ++i) {
        impl.quiesced[i] = false;
    }
    impl.quiesce_any = false;
    impl.peer_faulted = false;
    impl.expected_tick_ack = load_u32_acquire(&impl.plant->hdr.sim_tick_ack);
    impl.last_lock_check_ns = 0u;
    impl.last_wall_sim_time_ns = load_u64_acquire(&impl.plant->hdr.sim_time_ns);
    impl.last_wall_progress_mono_ns = cord_now_mono_ns();
    /* P1 #7：start 先写一帧安全 DISABLE */
    impl.write_all_disable_snapshot();
    impl.started = true;
    store_u32_release(&impl.plant->hdr.hal_connected, 1u);
    return CORD_OK;
}

void SimBridgeBackend::stop() {
    if (impl_ == nullptr || !impl_->initialized) {
        return;
    }
    Impl& impl = *impl_;
    if (!impl.started) {
        impl.release_hal_lock();
        return;
    }
    if (impl.plant != nullptr) {
        /* P1 #7：stop 立即向 SHM 落盘全轴 DISABLE 并更新回执 */
        impl.write_all_disable_snapshot();
        store_u32_release(&impl.plant->hdr.hal_connected, 0u);
    }
    impl.release_hal_lock();
    impl.started = false;
}

int32_t SimBridgeBackend::read_all(cord_hal_si_frame_t* out_frame, cord_hal_bus_rx_meta_t* out_bus_meta,
                                   uint32_t bus_count) {
    if (impl_ == nullptr || !impl_->initialized || out_frame == nullptr || impl_->plant == nullptr) {
        return CORD_ERR_INVAL;
    }
    Impl& impl = *impl_;
    cord_hal_mech_state_t states[CORD_SIM_MAX_ACTUATORS]{};
    cord_imu_t imus[CORD_SIM_MAX_IMUS]{};
    cord_hal_safety_din_t din{};
    uint64_t snap_sim_time = 0u;
    uint32_t snap_reset_seq = 0u;
    if (!impl.read_state_snapshot(states, imus, &din, &snap_sim_time, &snap_reset_seq)) {
        return CORD_ERR_AGAIN;
    }
    const uint64_t now =
        impl.lockstep ? impl.apply_mono_clock(snap_sim_time, snap_reset_seq) : now_mono_ns();
    if (impl.lockstep) {
        const uint64_t offset = impl.mono_offset_ns;
        for (uint32_t i = 0u; i < impl.cfg.actuator_count; ++i) {
            states[i].stamp_mono_ns += offset;
        }
        for (uint32_t i = 0u; i < impl.cfg.imu_count; ++i) {
            imus[i].stamp_mono_ns += offset;
        }
        din.stamp_mono_ns += offset;
    }
    const bool is_healthy = impl.healthy();
    ++impl.rx_frames;
    ++impl.heartbeat;

    const uint32_t act_cap = (out_frame->actuators != nullptr) ? out_frame->actuator_count : 0u;
    const uint32_t act_fill = std::min(act_cap, impl.cfg.actuator_count);
    if (out_frame->actuators != nullptr) {
        for (uint32_t i = 0u; i < act_fill; ++i) {
            out_frame->actuators[i] = states[i];
        }
    }
    out_frame->actuator_count = act_fill;

    const uint32_t imu_cap = (out_frame->imus != nullptr) ? out_frame->imu_count : 0u;
    const uint32_t imu_fill = std::min(imu_cap, impl.cfg.imu_count);
    if (out_frame->imus != nullptr) {
        for (uint32_t i = 0u; i < imu_fill; ++i) {
            out_frame->imus[i] = imus[i];
        }
    }
    out_frame->imu_count = imu_fill;
    out_frame->ft_count = 0u;
    out_frame->hand_count = 0u;

    for (uint32_t i = 0u; i < act_fill; ++i) {
        if (is_healthy) {
            ++impl.rx_seq[i];
            impl.online[i] = 1u;
            impl.has_rx[i] = 1u;
            impl.last_rx_ns[i] = now;
        } else {
            /* P0 #2：!healthy 时严禁递增 rx_seq */
            impl.online[i] = 0u;
            impl.has_rx[i] = 0u;
        }
    }

    if (out_bus_meta != nullptr && bus_count > 0u) {
        for (uint32_t b = 0u; b < bus_count; ++b) {
            cord_hal_bus_rx_meta_t meta{};
            meta.stamp_mono_ns = now;
            meta.dc_offset_ns = 0;
            meta.wkc_expected = 1u;
            meta.wkc_actual = is_healthy ? 1u : 0u;
            meta.slaves_responding = is_healthy ? 1u : 0u;
            meta.al_states = is_healthy ? 8u : 0u;
            meta.bus_heartbeat = impl.heartbeat;
            meta.flags = is_healthy ? 0u : 1u;
            out_bus_meta[b] = meta;
        }
    }
    return CORD_OK;
}

int32_t SimBridgeBackend::write_all(const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns) {
    if (impl_ == nullptr || !impl_->initialized || cmd == nullptr || impl_->plant == nullptr) {
        return CORD_ERR_INVAL;
    }
    Impl& impl = *impl_;
    cord_hal_mech_cmd_t scratch[CORD_SIM_MAX_ACTUATORS]{};
    const uint32_t count = impl.cfg.actuator_count;
    for (uint32_t i = 0u; i < count; ++i) {
        cord_hal_mech_cmd_t selected = disable_cmd();
        if (cmd->actuators != nullptr && i < cmd->actuator_count) {
            const cord_hal_mech_cmd_t& candidate = cmd->actuators[i];
            if (cmd_valid(candidate)) {
                selected = candidate;
            }
        }
        if (impl.quiesce_any) {
            selected = disable_cmd();
        }
        scratch[i] = selected;
        impl.actual_sent_mode[i] = selected.mode;
        if (selected.mode == CORD_ACT_MODE_DISABLE) {
            ++impl.tx_disable_seq[i];
        }
    }
    impl.write_cmd_snapshot(scratch, count);
    if (!impl.quiesce_any) {
        ++impl.tx_frames;
    }
    if (out_pll_delta_ns != nullptr) {
        *out_pll_delta_ns = 0;
    }
    return CORD_OK;
}

int32_t SimBridgeBackend::get_tx_receipts(cord_hal_tx_receipt_t* out_receipts, uint32_t count) const {
    if (impl_ == nullptr || !impl_->initialized || out_receipts == nullptr) {
        return CORD_ERR_INVAL;
    }
    const Impl& impl = *impl_;
    const uint32_t fill = std::min(count, impl.cfg.actuator_count);
    const uint64_t now = now_mono_ns();
    const bool is_healthy = impl.healthy();
    for (uint32_t i = 0u; i < fill; ++i) {
        cord_hal_tx_receipt_t receipt{};
        receipt.local_rx_mono_ns = (impl.last_rx_ns[i] != 0u) ? impl.last_rx_ns[i] : now;
        receipt.actual_sent_mode = impl.actual_sent_mode[i];
        receipt.tx_disable_seq = impl.tx_disable_seq[i];
        receipt.rx_seq = impl.rx_seq[i];
        receipt.online = (is_healthy && impl.online[i] != 0u) ? 1u : 0u;
        receipt.has_rx = (is_healthy && impl.has_rx[i] != 0u) ? 1u : 0u;
        receipt.reserved = 0u;
        out_receipts[i] = receipt;
    }
    return CORD_OK;
}

int32_t SimBridgeBackend::read_safety_din(cord_hal_safety_din_t* out_din) const {
    if (impl_ == nullptr || !impl_->initialized || out_din == nullptr) {
        return CORD_ERR_INVAL;
    }
    const Impl& impl = *impl_;
    const uint64_t now = impl.update_mono_clock();
    cord_hal_safety_din_t din{};
    if (!impl.read_safety_din_snapshot(&din)) {
        din.stamp_mono_ns = now;
        din.din_valid_mask = 0u;
    } else if (impl.lockstep) {
        din.stamp_mono_ns += impl.mono_offset_ns;
    }
    *out_din = din;
    return CORD_OK;
}

int32_t SimBridgeBackend::get_bus_diag(cord_hal_bus_diag_t* out_diags, uint32_t bus_count) const {
    if (impl_ == nullptr || !impl_->initialized || out_diags == nullptr) {
        return CORD_ERR_INVAL;
    }
    const Impl& impl = *impl_;
    const bool is_healthy = impl.healthy();
    for (uint32_t i = 0u; i < bus_count; ++i) {
        cord_hal_bus_diag_t diag{};
        diag.struct_size = static_cast<uint32_t>(sizeof(diag));
        if (!impl.started) {
            diag.bus_state = CORD_HAL_BUS_STATE_STOPPED;
        } else if (!is_healthy) {
            diag.bus_state = CORD_HAL_BUS_STATE_BUS_OFF;
        } else {
            diag.bus_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
        }
        diag.bus_heartbeat = impl.heartbeat;
        diag.cap_flags = CORD_HAL_BUS_CAP_HW_WATCHDOG | CORD_HAL_BUS_CAP_DC_PLL;
        diag.tx_frames = impl.tx_frames;
        diag.rx_frames = impl.rx_frames;
        diag.tx_errors = 0u;
        diag.rx_errors = 0u;
        diag.dropped_frames = 0u;
        diag.hw_watchdog_verified = 1u;
        out_diags[i] = diag;
    }
    return CORD_OK;
}

int32_t SimBridgeBackend::quiesce_tx(uint32_t bus_idx) {
    if (impl_ == nullptr || !impl_->initialized) {
        return CORD_ERR_INVAL;
    }
    if (bus_idx >= kSimMaxBuses) {
        return CORD_ERR_RANGE;
    }
    Impl& impl = *impl_;
    if (!impl.quiesced[bus_idx]) {
        impl.quiesced[bus_idx] = true;
        ++impl.quiesce_count[bus_idx];
    }
    impl.quiesce_any = true;
    /* P1 #7：立即落盘全轴 DISABLE 并更新回执 */
    if (impl.plant != nullptr) {
        impl.write_all_disable_snapshot();
    }
    return CORD_OK;
}

uint64_t SimBridgeBackend::now_mono_ns() const noexcept {
    if (impl_ == nullptr || !impl_->initialized || impl_->plant == nullptr) {
        return 0u;
    }
    return impl_->update_mono_clock();
}

int32_t SimBridgeBackend::wait_next_tick(uint64_t target_ns, int64_t pll_delta_ns, uint64_t* out_actual_ns) {
    if (impl_ == nullptr || !impl_->initialized || impl_->plant == nullptr) {
        return CORD_ERR_INVAL;
    }
    Impl& impl = *impl_;
    if (impl.peer_faulted) {
        return CORD_ERR_PEER_DEAD;
    }
    if (!impl.lockstep) {
        (void)pll_delta_ns;
        if (load_u32_acquire(&impl.plant->hdr.plant_alive) == 0u) {
            impl.peer_faulted = true;
            return CORD_ERR_PEER_DEAD;
        }
        const uint64_t now0 = cord_now_mono_ns();
        if (impl.last_lock_check_ns == 0u || (now0 - impl.last_lock_check_ns) >= kLockCheckIntervalNs * 50u) {
            impl.last_lock_check_ns = now0;
            const int32_t lrc = verify_lock_held(impl.lock_path);
            if (lrc == CORD_ERR_PEER_DEAD || lrc == CORD_ERR_NOENT) {
                impl.peer_faulted = true;
                return CORD_ERR_PEER_DEAD;
            }
        }
        const uint64_t now = clock_now_ns(impl.cfg.fallback_clock);
        if (target_ns > now) {
            struct timespec ts{};
            ts.tv_sec = static_cast<time_t>(target_ns / 1000000000ULL);
            ts.tv_nsec = static_cast<long>(target_ns % 1000000000ULL);
            for (;;) {
                const int rc = ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
                if (rc == 0) {
                    break;
                }
                if (rc == EINTR) {
                    continue;
                }
                return CORD_ERR_TIMEOUT;
            }
        }
        if (load_u32_acquire(&impl.plant->hdr.plant_alive) == 0u) {
            impl.peer_faulted = true;
            return CORD_ERR_PEER_DEAD;
        }
        const uint64_t wall_now = cord_now_mono_ns();
        const uint64_t cur_sim_time = load_u64_acquire(&impl.plant->hdr.sim_time_ns);
        if (cur_sim_time != impl.last_wall_sim_time_ns) {
            impl.last_wall_sim_time_ns = cur_sim_time;
            impl.last_wall_progress_mono_ns = wall_now;
        } else if (impl.last_wall_progress_mono_ns != 0u && wall_now > impl.last_wall_progress_mono_ns &&
                   (wall_now - impl.last_wall_progress_mono_ns) >=
                       static_cast<uint64_t>(impl.timeout_ms) * 1000000ULL) {
            impl.peer_faulted = true;
            return CORD_ERR_TIMEOUT;
        }
        if (out_actual_ns != nullptr) {
            *out_actual_ns = clock_now_ns(impl.cfg.fallback_clock);
        }
        return CORD_OK;
    }
    if (!impl.started) {
        return CORD_ERR_PERM;
    }
    const uint32_t prev_req = load_u32_acquire(&impl.plant->hdr.sim_tick_req);
    uint32_t next_req = prev_req + 1u;
    if (next_req == 0u) {
        next_req = 1u;
    }
    store_u32_release(&impl.plant->hdr.sim_tick_req, next_req);
    futex_wake_word(&impl.plant->hdr.sim_tick_req);
    const uint64_t timeout_ns = static_cast<uint64_t>(impl.timeout_ms) * 1000000ULL;
    const uint64_t deadline = cord_now_mono_ns() + timeout_ns;
    uint64_t last_lock_check = 0u;
    for (;;) {
        const uint32_t ack = load_u32_acquire(&impl.plant->hdr.sim_tick_ack);
        if (ack == next_req) {
            impl.expected_tick_ack = next_req;
            const uint64_t mapped = impl.update_mono_clock();
            if (out_actual_ns != nullptr) {
                *out_actual_ns = mapped;
            }
            return CORD_OK;
        }
        if (load_u32_acquire(&impl.plant->hdr.plant_alive) == 0u) {
            impl.peer_faulted = true;
            return CORD_ERR_PEER_DEAD;
        }
        const uint64_t now = cord_now_mono_ns();
        if (last_lock_check == 0u || (now - last_lock_check) >= kLockCheckIntervalNs) {
            last_lock_check = now;
            const int32_t lrc = verify_lock_held(impl.lock_path);
            if (lrc == CORD_ERR_PEER_DEAD || lrc == CORD_ERR_NOENT) {
                impl.peer_faulted = true;
                return CORD_ERR_PEER_DEAD;
            }
        }
        if (now >= deadline) {
            impl.peer_faulted = true;
            return CORD_ERR_TIMEOUT;
        }
        const uint64_t remain_ns = deadline - now;
        uint32_t slice_ms = static_cast<uint32_t>((remain_ns + 999999ULL) / 1000000ULL);
        if (slice_ms == 0u) {
            slice_ms = 1u;
        }
        if (slice_ms > 20u) {
            slice_ms = 20u;
        }
        (void)futex_wait_word(&impl.plant->hdr.sim_tick_ack, ack, slice_ms);
    }
}

void SimBridgeBackend::bind_clock(cord_clock_t* out_clock) const noexcept {
    if (out_clock == nullptr) {
        return;
    }
    *out_clock = clock();
}

cord_clock_t SimBridgeBackend::clock() const noexcept {
    cord_clock_t out{};
    out.abi_version = CORD_ABI_VERSION;
    out.struct_size = static_cast<uint32_t>(sizeof(cord_clock_t));
    out.ctx = const_cast<SimBridgeBackend*>(this);
    out.now_mono_ns = nullptr;
    out.wait_next_tick = nullptr;
    const cord_clock_t* base = get_sim_bridge_clock();
    if (base != nullptr) {
        out = *base;
        out.ctx = const_cast<SimBridgeBackend*>(this);
    }
    return out;
}

bool SimBridgeBackend::is_started() const noexcept {
    return impl_ != nullptr && impl_->started;
}

bool SimBridgeBackend::is_lockstep() const noexcept {
    return impl_ != nullptr && impl_->lockstep;
}

uint64_t SimBridgeBackend::sim_time_ns() const noexcept {
    if (impl_ == nullptr || impl_->plant == nullptr) {
        return 0u;
    }
    return load_u64_acquire(&impl_->plant->hdr.sim_time_ns);
}

uint32_t SimBridgeBackend::reset_seq() const noexcept {
    if (impl_ == nullptr || impl_->plant == nullptr) {
        return 0u;
    }
    return load_u32_acquire(&impl_->plant->hdr.reset_seq);
}

uint32_t SimBridgeBackend::quiesce_count(uint32_t bus_idx) const noexcept {
    if (impl_ == nullptr || bus_idx >= kSimMaxBuses) {
        return 0u;
    }
    return impl_->quiesce_count[bus_idx];
}

namespace {

uint64_t sim_clock_now_cb(void* ctx) {
    if (ctx == nullptr) {
        return 0u;
    }
    return static_cast<SimBridgeBackend*>(ctx)->now_mono_ns();
}

int32_t sim_clock_wait_cb(void* ctx, uint64_t target_ns, int64_t pll_delta_ns, uint64_t* out_actual_ns) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    return static_cast<SimBridgeBackend*>(ctx)->wait_next_tick(target_ns, pll_delta_ns, out_actual_ns);
}

int32_t sim_ops_create(const void* cfg, void** out_ctx) {
    if (cfg == nullptr || out_ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    *out_ctx = nullptr;
    try {
        SimBridgeBackend* backend = new (std::nothrow) SimBridgeBackend();
        if (backend == nullptr) {
            return CORD_ERR_NOMEM;
        }
        const int32_t rc = backend->init(*static_cast<const SimBridgeConfig*>(cfg), nullptr);
        if (rc != CORD_OK) {
            delete backend;
            return rc;
        }
        *out_ctx = backend;
        return CORD_OK;
    } catch (...) {
        return CORD_ERR_IO;
    }
}

void sim_ops_destroy(void* ctx) {
    try {
        delete static_cast<SimBridgeBackend*>(ctx);
    } catch (...) {
    }
}

int32_t sim_ops_start(void* ctx) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    try {
        return static_cast<SimBridgeBackend*>(ctx)->start();
    } catch (...) {
        return CORD_ERR_IO;
    }
}

void sim_ops_stop(void* ctx) {
    if (ctx == nullptr) {
        return;
    }
    try {
        static_cast<SimBridgeBackend*>(ctx)->stop();
    } catch (...) {
    }
}

int32_t sim_ops_read_all(void* ctx, cord_hal_si_frame_t* out_frame, cord_hal_bus_rx_meta_t* out_bus_meta,
                         uint32_t bus_count) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    try {
        return static_cast<SimBridgeBackend*>(ctx)->read_all(out_frame, out_bus_meta, bus_count);
    } catch (...) {
        return CORD_ERR_IO;
    }
}

int32_t sim_ops_write_all(void* ctx, const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    try {
        return static_cast<SimBridgeBackend*>(ctx)->write_all(cmd, out_pll_delta_ns);
    } catch (...) {
        return CORD_ERR_IO;
    }
}

int32_t sim_ops_get_tx_receipts(const void* ctx, cord_hal_tx_receipt_t* out_receipts, uint32_t count) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    try {
        return static_cast<const SimBridgeBackend*>(ctx)->get_tx_receipts(out_receipts, count);
    } catch (...) {
        return CORD_ERR_IO;
    }
}

int32_t sim_ops_read_safety_din(const void* ctx, cord_hal_safety_din_t* out_din) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    try {
        return static_cast<const SimBridgeBackend*>(ctx)->read_safety_din(out_din);
    } catch (...) {
        return CORD_ERR_IO;
    }
}

int32_t sim_ops_get_bus_diag(const void* ctx, cord_hal_bus_diag_t* out_diags, uint32_t bus_count) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    try {
        return static_cast<const SimBridgeBackend*>(ctx)->get_bus_diag(out_diags, bus_count);
    } catch (...) {
        return CORD_ERR_IO;
    }
}

int32_t sim_ops_quiesce_tx(void* ctx, uint32_t bus_idx) {
    if (ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    try {
        return static_cast<SimBridgeBackend*>(ctx)->quiesce_tx(bus_idx);
    } catch (...) {
        return CORD_ERR_IO;
    }
}

}  // namespace

const cord_hal_backend_ops_t* get_sim_bridge_backend_ops() noexcept {
    static const cord_hal_backend_ops_t kOps = {
        CORD_ABI_VERSION,        static_cast<uint32_t>(sizeof(cord_hal_backend_ops_t)),
        sim_ops_create,          sim_ops_destroy,
        sim_ops_start,           sim_ops_stop,
        sim_ops_read_all,        sim_ops_write_all,
        sim_ops_get_tx_receipts, sim_ops_read_safety_din,
        sim_ops_get_bus_diag,    sim_ops_quiesce_tx,
    };
    return &kOps;
}

const cord_clock_t* get_sim_bridge_clock() noexcept {
    static const cord_clock_t kClock = {
        CORD_ABI_VERSION,  static_cast<uint32_t>(sizeof(cord_clock_t)), nullptr, sim_clock_now_cb,
        sim_clock_wait_cb,
    };
    return &kClock;
}

}  // namespace cord::hald
