/**
 * @file test_real_backend.cpp
 * @brief RealBackend 无硬件闭环单测：多总线装配、rx/tx 双上下文隔离、失能回执、
 *        异步断链隔离、quiesce/diag 转发、创建回滚、igh 缺失 fail-closed 与 MasterLoop 端到端。
 */
#include "actuator_registry.h"
#include "cia402_actuator.h"
#include "hal_ctrl_queue.hpp"
#include "master_loop.hpp"
#include "mit_can_actuator.h"
#include "rdt_loader.hpp"
#include "real_backend.hpp"

#include <cord/barrier.h>
#include <cord/bus/can_bus.hpp>
#include <cord/channel.h>
#include <cord/pod/joint.h>
#include <cord/shm_layout.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>
using namespace cord::hald;

namespace {
uint32_t g_checks = 0u;
uint32_t g_fails = 0u;
#define CHECK(cond)                                                                \
    do {                                                                           \
        ++g_checks;                                                                \
        if (!(cond)) {                                                             \
            ++g_fails;                                                             \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                          \
    } while (false)

struct FakeClock {
    uint64_t now_ns = 1000000000ULL;
};
uint64_t fake_now(void* ctx) {
    return static_cast<FakeClock*>(ctx)->now_ns;
}
int32_t fake_wait(void* ctx, uint64_t target_ns, int64_t pll_delta_ns, uint64_t* out_actual_ns) {
    (void)pll_delta_ns;
    FakeClock* fc = static_cast<FakeClock*>(ctx);
    if (target_ns > fc->now_ns)
        fc->now_ns = target_ns;
    else
        fc->now_ns += 1000000ULL;
    if (out_actual_ns != nullptr)
        *out_actual_ns = fc->now_ns;
    return CORD_OK;
}
cord_clock_t make_clock(FakeClock* fc) {
    cord_clock_t clk{};
    clk.abi_version = CORD_ABI_VERSION;
    clk.struct_size = static_cast<uint32_t>(sizeof(clk));
    clk.ctx = fc;
    clk.now_mono_ns = fake_now;
    clk.wait_next_tick = fake_wait;
    return clk;
}

struct FakeActuatorWire {
    double q;
    double dq;
    double tau;
    uint32_t mode;
    uint32_t fault;
    uint32_t seq;
    uint32_t pad;
};
struct FakeImuWire {
    double quat[4];
    double gyro[3];
    uint32_t seq;
    uint32_t flags;
};
struct FakeCmdWire {
    uint32_t mode;
    uint32_t seq;
    double q_des;
    double tau_ff;
    uint32_t pad;
};
static_assert(sizeof(FakeActuatorWire) <= 64u, "actuator wire fits frame");
static_assert(sizeof(FakeImuWire) == 64u, "imu wire is 64B");

struct FakeDriverState {
    uint32_t created = 0u, destroyed = 0u, create_calls = 0u, fail_on_create_call = 0u;
    uint32_t rx_calls = 0u, imu_rx_calls = 0u, encode_calls = 0u, safe_disable_calls = 0u;
    uint32_t bind_pdo_calls = 0u, cross_access_violations = 0u, last_disable_reason = 0u;
    uint32_t last_actual_mode = 0u;
    cord_hal_rx_hint_t last_hint{};
    cord_hal_mech_cmd_t last_cmd{};
    std::vector<uint32_t> events;
};
FakeDriverState g_drv;

struct FakeSyncBus;
struct FakeAsyncBus;
struct FakeBusRegistry {
    std::vector<FakeSyncBus*> sync_buses;
    std::vector<FakeAsyncBus*> async_buses;
    uint32_t sync_created = 0u, sync_destroyed = 0u, async_created = 0u, async_destroyed = 0u;
};
FakeBusRegistry g_buses;
void reset_globals() {
    g_drv = FakeDriverState{};
    g_buses = FakeBusRegistry{};
}

struct FakeDevSim {
    cord::bus::BusDeviceBind bind{};
    uint32_t device_class = CORD_HAL_DEV_CLASS_ACTUATOR;
    FakeActuatorWire act{0.0, 0.0, 0.0, 0u, 0u, 0u, 0u};
    uint32_t imu_seq = 0u, last_tx_seq = 0u, last_tx_count = 0u, last_tx_mode = 0u;
    uint32_t rx_seq = 0u, disable_seq = 0u;
    bool has_tx_seq = false;
    cord_hal_frame_t last_tx_frame{};
};
void publish_device_rx(FakeDevSim& ds, uint32_t hb) {
    cord_hal_frame_t frame{};
    frame.stamp_mono_ns = 1000000000ULL + static_cast<uint64_t>(hb) * 1000000ULL;
    frame.id = 0x100u + ds.bind.device_index;
    if (ds.device_class == CORD_HAL_DEV_CLASS_IMU) {
        FakeImuWire wire{};
        wire.quat[0] = 1.0;
        wire.seq = ++ds.imu_seq;
        wire.flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
        frame.len = static_cast<uint32_t>(sizeof(wire));
        std::memcpy(frame.data, &wire, sizeof(wire));
    } else {
        ++ds.act.seq;
        frame.len = static_cast<uint32_t>(sizeof(FakeActuatorWire));
        std::memcpy(frame.data, &ds.act, sizeof(FakeActuatorWire));
    }
    if (ds.bind.rx_mailbox != nullptr) {
        (void)ds.bind.rx_mailbox->publish(frame, CORD_RX_F_COMMIT);
        ++ds.rx_seq;
        if (ds.bind.rx_seq_out != nullptr)
            cord_store_u32(ds.bind.rx_seq_out, ds.rx_seq);
    }
}
bool drain_device_tx(FakeDevSim& ds, uint32_t& out_frames) {
    if (ds.bind.tx_mailbox == nullptr)
        return false;
    cord::bus::MailboxEntry entry{};
    uint32_t seq = 0u;
    if (!ds.bind.tx_mailbox->try_read_latest(entry, &seq))
        return false;
    if (ds.has_tx_seq && seq == ds.last_tx_seq)
        return false;
    ds.has_tx_seq = true;
    ds.last_tx_seq = seq;
    ds.last_tx_count = 1u;
    ds.last_tx_mode = entry.mode_hint;
    ds.last_tx_frame = entry.frame;
    if (ds.bind.actual_sent_mode_out != nullptr)
        cord_store_u32(ds.bind.actual_sent_mode_out, entry.mode_hint);
    if (entry.is_disable_frame != 0u) {
        ++ds.disable_seq;
        if (ds.bind.tx_disable_seq_out != nullptr)
            cord_store_u32(ds.bind.tx_disable_seq_out, ds.disable_seq);
    }
    out_frames += 1u;
    return true;
}
int32_t attach_common(std::vector<FakeDevSim>& devs, const void* bind_cfg) {
    if (bind_cfg == nullptr)
        return CORD_ERR_INVAL;
    const auto* in = static_cast<const cord::bus::BusDeviceBind*>(bind_cfg);
    if (in->struct_size != static_cast<uint32_t>(sizeof(cord::bus::BusDeviceBind)) ||
        in->rx_mailbox == nullptr || in->tx_mailbox == nullptr ||
        in->actual_sent_mode_out == nullptr || in->tx_disable_seq_out == nullptr ||
        in->rx_seq_out == nullptr)
        return CORD_ERR_INVAL;
    for (const FakeDevSim& existing : devs)
        if (existing.bind.device_index == in->device_index)
            return CORD_ERR_BUSY;
    FakeDevSim sim;
    sim.bind = *in;
    devs.push_back(sim);
    return CORD_OK;
}
void configure_empty(cord_hal_pdo_map_t* map) {
    if (map == nullptr)
        return;
    *map = cord_hal_pdo_map_t{};
    map->struct_size = static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t));
}
int32_t diag_from(bool started, bool connected, uint32_t hb, uint32_t caps, uint32_t tx_f, uint32_t rx_f,
                  cord_hal_bus_diag_t* diag) {
    if (diag == nullptr)
        return CORD_ERR_INVAL;
    *diag = cord_hal_bus_diag_t{};
    diag->struct_size = static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t));
    if (!connected)
        diag->bus_state = CORD_HAL_BUS_STATE_BUS_OFF;
    else
        diag->bus_state = started ? CORD_HAL_BUS_STATE_ERROR_ACTIVE : CORD_HAL_BUS_STATE_STOPPED;
    diag->bus_heartbeat = hb;
    diag->cap_flags = caps;
    diag->tx_frames = tx_f;
    diag->rx_frames = rx_f;
    if ((caps & CORD_HAL_BUS_CAP_HW_WATCHDOG) != 0u)
        diag->hw_watchdog_verified = 1u;
    return CORD_OK;
}
struct FakeSyncBus {
    cord::bus::EcBusConfig cfg{};
    bool started = false, quiesced = false, auto_publish_rx = true;
    uint32_t hb = 0u, tx_frames = 0u, rx_frames = 0u, quiesce_count = 0u, stop_count = 0u;
    int64_t pll_delta = 4321;
    cord_cia402_pdo_entry_t pdo_entries[2] = {
        {0u, 0x6040u, 0u, 16u, 0u, 0u, 0u},
        {0u, 0x6041u, 0u, 16u, 0u, 1u, 0u},
    };
    std::vector<FakeDevSim> devs;
};
struct FakeAsyncBus {
    cord::bus::CanBusConfig cfg{};
    bool started = false, connected = true, quiesced = false;
    uint32_t hb = 0u, tx_frames = 0u, rx_frames = 0u, quiesce_count = 0u, stop_count = 0u;
    std::vector<FakeDevSim> devs;
    int32_t pump_rx() {
        if (!started || !connected)
            return CORD_ERR_IO;
        ++hb;
        for (FakeDevSim& ds : devs) {
            publish_device_rx(ds, hb);
            ++rx_frames;
        }
        return CORD_OK;
    }
    uint32_t drain_all_tx() {
        if (!started || !connected)
            return 0u;
        uint32_t total = 0u;
        for (FakeDevSim& ds : devs) {
            uint32_t frames = 0u;
            if (drain_device_tx(ds, frames))
                total += frames;
        }
        tx_frames += total;
        return total;
    }
};

int32_t sync_create(const void* cfg, void** out_bus) {
    if (cfg == nullptr || out_bus == nullptr)
        return CORD_ERR_INVAL;
    const auto* in = static_cast<const cord::bus::EcBusConfig*>(cfg);
    if (in->struct_size != static_cast<uint32_t>(sizeof(cord::bus::EcBusConfig)) ||
        in->bus_name[0] == '\0' || in->cycle_us == 0u)
        return CORD_ERR_INVAL;
    auto* bus = new (std::nothrow) FakeSyncBus();
    if (bus == nullptr)
        return CORD_ERR_NOMEM;
    bus->cfg = *in;
    ++g_buses.sync_created;
    g_drv.events.push_back(3u);
    g_buses.sync_buses.push_back(bus);
    *out_bus = bus;
    return CORD_OK;
}
void sync_destroy(void* ctx) {
    if (ctx == nullptr)
        return;
    auto* bus = static_cast<FakeSyncBus*>(ctx);
    auto& vec = g_buses.sync_buses;
    vec.erase(std::remove(vec.begin(), vec.end(), bus), vec.end());
    ++g_buses.sync_destroyed;
    g_drv.events.push_back(4u);
    delete bus;
}
int32_t sync_attach(void* ctx, const void* b) {
    return ctx ? attach_common(static_cast<FakeSyncBus*>(ctx)->devs, b) : CORD_ERR_INVAL;
}
int32_t sync_configure(void* ctx, cord_hal_pdo_map_t* map) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    if (map != nullptr) {
        auto* bus = static_cast<FakeSyncBus*>(ctx);
        map->struct_size = static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t));
        map->entry_count = 2u;
        map->domain_offset = 0u;
        map->entries = bus->pdo_entries;
    }
    return CORD_OK;
}
int32_t sync_start(void* ctx) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    auto* bus = static_cast<FakeSyncBus*>(ctx);
    if (bus->started)
        return CORD_ERR_BUSY;
    bus->started = true;
    return CORD_OK;
}
int32_t sync_quiesce(void* ctx) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    auto* bus = static_cast<FakeSyncBus*>(ctx);
    bus->quiesced = true;
    ++bus->quiesce_count;
    return CORD_OK;
}
void sync_stop(void* ctx) {
    if (ctx == nullptr)
        return;
    auto* bus = static_cast<FakeSyncBus*>(ctx);
    if (bus->started)
        ++bus->stop_count;
    bus->started = false;
}
int32_t sync_cycle_rx(void* ctx, cord_hal_bus_rx_meta_t* meta) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    auto* bus = static_cast<FakeSyncBus*>(ctx);
    if (!bus->started)
        return CORD_ERR_INVAL;
    ++bus->hb;
    ++bus->rx_frames;
    if (bus->auto_publish_rx) {
        for (FakeDevSim& ds : bus->devs)
            publish_device_rx(ds, bus->hb);
    }
    if (meta != nullptr) {
        *meta = cord_hal_bus_rx_meta_t{};
        meta->stamp_mono_ns = 1000000000ULL + static_cast<uint64_t>(bus->hb) * 1000000ULL;
        meta->wkc_expected = 1u;
        meta->wkc_actual = 1u;
        meta->slaves_responding = 1u;
        meta->al_states = 8u;
        meta->bus_heartbeat = bus->hb;
    }
    return CORD_OK;
}
int32_t sync_cycle_tx(void* ctx, int64_t* delta) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    auto* bus = static_cast<FakeSyncBus*>(ctx);
    if (!bus->started)
        return CORD_ERR_INVAL;
    if (bus->quiesced) {
        if (delta != nullptr)
            *delta = 0;
        return CORD_OK;
    }
    for (FakeDevSim& ds : bus->devs) {
        uint32_t frames = 0u;
        if (drain_device_tx(ds, frames))
            bus->tx_frames += frames;
    }
    if (delta != nullptr)
        *delta = bus->pll_delta;
    return CORD_OK;
}
int32_t sync_get_diag(const void* ctx, cord_hal_bus_diag_t* diag) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    const auto* bus = static_cast<const FakeSyncBus*>(ctx);
    return diag_from(bus->started, true, bus->hb, CORD_HAL_BUS_CAP_HW_WATCHDOG | CORD_HAL_BUS_CAP_DC_PLL,
                     bus->tx_frames, bus->rx_frames, diag);
}
int32_t async_create(const void* cfg, void** out_bus) {
    if (cfg == nullptr || out_bus == nullptr)
        return CORD_ERR_INVAL;
    const auto* in = static_cast<const cord::bus::CanBusConfig*>(cfg);
    if (in->struct_size != static_cast<uint32_t>(sizeof(cord::bus::CanBusConfig)) ||
        in->bus_name[0] == '\0' || in->ifname[0] == '\0' || in->cycle_us == 0u)
        return CORD_ERR_INVAL;
    auto* bus = new (std::nothrow) FakeAsyncBus();
    if (bus == nullptr)
        return CORD_ERR_NOMEM;
    bus->cfg = *in;
    ++g_buses.async_created;
    g_buses.async_buses.push_back(bus);
    *out_bus = bus;
    return CORD_OK;
}
void async_destroy(void* ctx) {
    if (ctx == nullptr)
        return;
    auto* bus = static_cast<FakeAsyncBus*>(ctx);
    auto& vec = g_buses.async_buses;
    vec.erase(std::remove(vec.begin(), vec.end(), bus), vec.end());
    ++g_buses.async_destroyed;
    delete bus;
}
int32_t async_attach(void* ctx, const void* b) {
    return ctx ? attach_common(static_cast<FakeAsyncBus*>(ctx)->devs, b) : CORD_ERR_INVAL;
}
int32_t async_configure(void* ctx, cord_hal_pdo_map_t* map) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    configure_empty(map);
    return CORD_OK;
}
int32_t async_start(void* ctx) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    auto* bus = static_cast<FakeAsyncBus*>(ctx);
    if (bus->started)
        return CORD_ERR_BUSY;
    bus->started = true;
    return CORD_OK;
}
int32_t async_quiesce(void* ctx) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    auto* bus = static_cast<FakeAsyncBus*>(ctx);
    bus->quiesced = true;
    ++bus->quiesce_count;
    return CORD_OK;
}
void async_stop(void* ctx) {
    if (ctx == nullptr)
        return;
    auto* bus = static_cast<FakeAsyncBus*>(ctx);
    if (bus->started)
        ++bus->stop_count;
    bus->started = false;
}
int32_t async_get_diag(const void* ctx, cord_hal_bus_diag_t* diag) {
    if (ctx == nullptr)
        return CORD_ERR_INVAL;
    const auto* bus = static_cast<const FakeAsyncBus*>(ctx);
    return diag_from(bus->started, bus->connected, bus->hb, CORD_HAL_BUS_CAP_ASYNC_TXN, bus->tx_frames,
                     bus->rx_frames, diag);
}
const cord_hal_bus_ops_t kSyncOps = {CORD_HAL_ABI_VERSION,
                                     static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)),
                                     sync_create,
                                     sync_destroy,
                                     sync_attach,
                                     sync_configure,
                                     sync_start,
                                     sync_quiesce,
                                     sync_stop,
                                     sync_cycle_rx,
                                     sync_cycle_tx,
                                     nullptr,
                                     nullptr,
                                     sync_get_diag,
                                     nullptr};
const cord_hal_bus_ops_t kAsyncOps = {CORD_HAL_ABI_VERSION,
                                      static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)),
                                      async_create,
                                      async_destroy,
                                      async_attach,
                                      async_configure,
                                      async_start,
                                      async_quiesce,
                                      async_stop,
                                      nullptr,
                                      nullptr,
                                      nullptr,
                                      nullptr,
                                      async_get_diag,
                                      nullptr};

constexpr uint32_t kCtxMagic = 0x5A5A1234u;
constexpr uint32_t kRoMagic = 0x5A5A5678u;
struct FakeDrvCtx {
    uint32_t magic = 0u, device_index = 0u, device_class = 0u, class_slot = 0u, pdo_entries = 0u, calls = 0u;
    bool is_rx = false;
};
struct FakeRoShared {
    uint32_t magic = 0u, device_index = 0u, device_class = 0u;
    char compatible[64] = {};
    cord_hal_drv_caps_t caps{};
};
bool check_drv_ctx(void* ptr, bool want_rx) {
    if (ptr == nullptr) {
        ++g_drv.cross_access_violations;
        return false;
    }
    auto* ctx = static_cast<FakeDrvCtx*>(ptr);
    if (ctx->magic != kCtxMagic || ctx->is_rx != want_rx) {
        ++g_drv.cross_access_violations;
        return false;
    }
    return true;
}
int32_t fake_create_pair(const void* cfg_ptr, void** out_rx, void** out_tx, const void** out_ro) {
    if (cfg_ptr == nullptr || out_rx == nullptr || out_tx == nullptr || out_ro == nullptr)
        return CORD_ERR_INVAL;
    const auto* cfg = static_cast<const RealDeviceConfig*>(cfg_ptr);
    if (cfg->struct_size != static_cast<uint32_t>(sizeof(RealDeviceConfig)))
        return CORD_ERR_INVAL;
    ++g_drv.create_calls;
    if (g_drv.fail_on_create_call != 0u && g_drv.create_calls == g_drv.fail_on_create_call)
        return CORD_ERR_IO;
    auto* rx = new (std::nothrow) FakeDrvCtx();
    auto* tx = new (std::nothrow) FakeDrvCtx();
    auto* ro = new (std::nothrow) FakeRoShared();
    if (rx == nullptr || tx == nullptr || ro == nullptr) {
        delete rx;
        delete tx;
        delete ro;
        return CORD_ERR_NOMEM;
    }
    rx->magic = kCtxMagic;
    rx->is_rx = true;
    rx->device_index = cfg->device_index;
    rx->device_class = cfg->device_class;
    rx->class_slot = cfg->class_slot;
    tx->magic = kCtxMagic;
    tx->is_rx = false;
    tx->device_index = cfg->device_index;
    tx->device_class = cfg->device_class;
    tx->class_slot = cfg->class_slot;
    ro->magic = kRoMagic;
    ro->device_index = cfg->device_index;
    ro->device_class = cfg->device_class;
    std::memcpy(ro->compatible, cfg->compatible, sizeof(ro->compatible));
    ro->caps.struct_size = static_cast<uint32_t>(sizeof(cord_hal_drv_caps_t));
    if (cfg->device_class == CORD_HAL_DEV_CLASS_ACTUATOR)
        ro->caps.cap_flags = CORD_HAL_DRV_CAP_POLL_ON_DISABLE | CORD_HAL_DRV_CAP_ENABLE_CONFIRM |
                             CORD_HAL_DRV_CAP_MODE_READBACK | CORD_HAL_DRV_CAP_DRIVER_TORQUE_LIMIT;
    else if (cfg->device_class == CORD_HAL_DEV_CLASS_PERIPH)
        ro->caps.cap_flags = CORD_HAL_DRV_CAP_SAFETY_DIN;
    ++g_drv.created;
    g_drv.events.push_back(1u);
    *out_rx = rx;
    *out_tx = tx;
    *out_ro = ro;
    return CORD_OK;
}
int32_t fake_bind_pdo(void* rx_ctx, void* tx_ctx, const cord_hal_pdo_map_t* map) {
    if (!check_drv_ctx(rx_ctx, true) || !check_drv_ctx(tx_ctx, false))
        return CORD_ERR_INVAL;
    if (map == nullptr || map->struct_size != static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t)))
        return CORD_ERR_INVAL;
    auto* rx = static_cast<FakeDrvCtx*>(rx_ctx);
    auto* tx = static_cast<FakeDrvCtx*>(tx_ctx);
    if (rx->device_index != tx->device_index) {
        ++g_drv.cross_access_violations;
        return CORD_ERR_INVAL;
    }
    rx->pdo_entries = map->entry_count;
    tx->pdo_entries = map->entry_count;
    ++g_drv.bind_pdo_calls;
    return CORD_OK;
}
void fake_destroy_pair(void* rx_ctx, void* tx_ctx, const void* ro_shared) {
    if (rx_ctx == nullptr || tx_ctx == nullptr || rx_ctx == tx_ctx) {
        ++g_drv.cross_access_violations;
        return;
    }
    auto* rx = static_cast<FakeDrvCtx*>(rx_ctx);
    auto* tx = static_cast<FakeDrvCtx*>(tx_ctx);
    if (rx->magic != kCtxMagic || !rx->is_rx || tx->magic != kCtxMagic || tx->is_rx) {
        ++g_drv.cross_access_violations;
        return;
    }
    if (ro_shared != nullptr) {
        auto* ro = static_cast<const FakeRoShared*>(ro_shared);
        if (ro->magic != kRoMagic)
            ++g_drv.cross_access_violations;
        delete ro;
    }
    delete rx;
    delete tx;
    ++g_drv.destroyed;
    g_drv.events.push_back(2u);
}
int32_t fake_get_caps(const void* ro_shared, cord_hal_drv_caps_t* out_caps) {
    if (ro_shared == nullptr || out_caps == nullptr)
        return CORD_ERR_INVAL;
    const auto* ro = static_cast<const FakeRoShared*>(ro_shared);
    if (ro->magic != kRoMagic) {
        ++g_drv.cross_access_violations;
        return CORD_ERR_INVAL;
    }
    *out_caps = ro->caps;
    return CORD_OK;
}
int32_t fake_act_rx_decode(void* rx_ctx, const cord_hal_frame_t* in_frame, cord_hal_mech_state_t* out_state,
                           uint32_t* out_rx_flags) {
    if (!check_drv_ctx(rx_ctx, true))
        return CORD_ERR_INVAL;
    if (in_frame == nullptr || out_state == nullptr || out_rx_flags == nullptr)
        return CORD_ERR_INVAL;
    auto* ctx = static_cast<FakeDrvCtx*>(rx_ctx);
    if (in_frame->len != static_cast<uint32_t>(sizeof(FakeActuatorWire)) ||
        in_frame->id != 0x100u + ctx->device_index) {
        ++g_drv.cross_access_violations;
        return CORD_ERR_INVAL;
    }
    FakeActuatorWire wire{};
    std::memcpy(&wire, in_frame->data, sizeof(wire));
    ++g_drv.rx_calls;
    *out_state = cord_hal_mech_state_t{};
    out_state->stamp_mono_ns = in_frame->stamp_mono_ns;
    out_state->q_mech = wire.q;
    out_state->dq_mech = wire.dq;
    out_state->tau_mech = wire.tau;
    out_state->mode_actual = wire.mode;
    out_state->fault_code = wire.fault;
    out_state->status_word = 0x0027u;
    *out_rx_flags = CORD_RX_F_COMMIT;
    return CORD_OK;
}
int32_t fake_act_rx_actual_mode(const void* rx_ctx, uint32_t* out_mode) {
    if (rx_ctx == nullptr || out_mode == nullptr)
        return CORD_ERR_INVAL;
    *out_mode = 0u;
    return CORD_OK;
}
int32_t fake_act_tx_encode(void* tx_ctx, const cord_hal_mech_cmd_t* cmd, cord_hal_frame_t* out_frames,
                           uint32_t max_frames, uint32_t* out_count, uint32_t* out_actual_sent_mode) {
    if (!check_drv_ctx(tx_ctx, false))
        return CORD_ERR_INVAL;
    if (cmd == nullptr || out_frames == nullptr || out_count == nullptr || out_actual_sent_mode == nullptr ||
        max_frames == 0u)
        return CORD_ERR_INVAL;
    auto* ctx = static_cast<FakeDrvCtx*>(tx_ctx);
    ++g_drv.encode_calls;
    g_drv.last_cmd = *cmd;
    g_drv.last_actual_mode = cmd->mode;
    FakeCmdWire wire{};
    wire.mode = cmd->mode;
    wire.seq = ++ctx->calls;
    wire.q_des = cmd->q_des;
    wire.tau_ff = cmd->tau_ff;
    cord_hal_frame_t frame{};
    frame.stamp_mono_ns = 2000000000ULL;
    frame.id = 0x200u + ctx->device_index;
    frame.len = static_cast<uint32_t>(sizeof(wire));
    std::memcpy(frame.data, &wire, sizeof(wire));
    out_frames[0] = frame;
    *out_count = 1u;
    *out_actual_sent_mode = cmd->mode;
    return CORD_OK;
}
int32_t fake_act_tx_safe_disable(void* tx_ctx, const cord_hal_rx_hint_t* rx_hint, uint32_t reason,
                                 cord_hal_frame_t* out_frames, uint32_t max_frames, uint32_t* out_count,
                                 uint32_t* out_should_send, uint32_t* out_actual_sent_mode) {
    if (!check_drv_ctx(tx_ctx, false))
        return CORD_ERR_INVAL;
    if (rx_hint == nullptr || out_frames == nullptr || out_count == nullptr || out_should_send == nullptr ||
        out_actual_sent_mode == nullptr || max_frames == 0u)
        return CORD_ERR_INVAL;
    auto* ctx = static_cast<FakeDrvCtx*>(tx_ctx);
    ++g_drv.safe_disable_calls;
    g_drv.last_disable_reason = reason;
    g_drv.last_hint = *rx_hint;
    g_drv.last_actual_mode = CORD_ACT_MODE_DISABLE;
    FakeCmdWire wire{};
    wire.mode = CORD_ACT_MODE_DISABLE;
    wire.seq = ++ctx->calls;
    wire.q_des = rx_hint->mech_pos;
    cord_hal_frame_t frame{};
    frame.stamp_mono_ns = 2000000000ULL;
    frame.id = 0x200u + ctx->device_index;
    frame.len = static_cast<uint32_t>(sizeof(wire));
    std::memcpy(frame.data, &wire, sizeof(wire));
    out_frames[0] = frame;
    *out_count = 1u;
    *out_should_send = 1u;
    *out_actual_sent_mode = CORD_ACT_MODE_DISABLE;
    return CORD_OK;
}
int32_t fake_imu_rx_decode(void* rx_ctx, const cord_hal_frame_t* in_frame, cord_imu_t* out_imu,
                           uint32_t* out_rx_flags) {
    if (!check_drv_ctx(rx_ctx, true))
        return CORD_ERR_INVAL;
    if (in_frame == nullptr || out_imu == nullptr || out_rx_flags == nullptr)
        return CORD_ERR_INVAL;
    auto* ctx = static_cast<FakeDrvCtx*>(rx_ctx);
    if (in_frame->len != static_cast<uint32_t>(sizeof(FakeImuWire)) ||
        in_frame->id != 0x100u + ctx->device_index) {
        ++g_drv.cross_access_violations;
        return CORD_ERR_INVAL;
    }
    FakeImuWire wire{};
    std::memcpy(&wire, in_frame->data, sizeof(wire));
    ++g_drv.imu_rx_calls;
    *out_imu = cord_imu_t{};
    out_imu->stamp_mono_ns = in_frame->stamp_mono_ns;
    for (uint32_t i = 0u; i < 4u; ++i)
        out_imu->quat[i] = wire.quat[i];
    for (uint32_t i = 0u; i < 3u; ++i)
        out_imu->gyro[i] = wire.gyro[i];
    out_imu->accel[2] = 9.81;
    out_imu->update_seq = wire.seq;
    out_imu->sensor_id = ctx->class_slot;
    out_imu->status_flags = wire.flags;
    out_imu->temp_c = 30.0f;
    *out_rx_flags = CORD_RX_F_COMMIT;
    return CORD_OK;
}
const cord_hal_drv_base_ops_t kBaseOps = {CORD_HAL_ABI_VERSION,
                                          static_cast<uint32_t>(sizeof(cord_hal_drv_base_ops_t)),
                                          fake_create_pair,
                                          fake_bind_pdo,
                                          fake_destroy_pair,
                                          fake_get_caps,
                                          nullptr,
                                          nullptr,
                                          nullptr};
const cord_hal_actuator_ops_t kActuatorOps = {
    CORD_HAL_ABI_VERSION,     static_cast<uint32_t>(sizeof(cord_hal_actuator_ops_t)),
    fake_act_rx_decode,       fake_act_rx_actual_mode,
    fake_act_tx_encode,       nullptr,
    fake_act_tx_safe_disable, nullptr};
const cord_hal_imu_ops_t kImuOps = {CORD_HAL_ABI_VERSION, static_cast<uint32_t>(sizeof(cord_hal_imu_ops_t)),
                                    fake_imu_rx_decode};

std::vector<BusPluginEntry> make_bus_plugins() {
    std::vector<BusPluginEntry> plugins;
    BusPluginEntry sync_entry;
    sync_entry.kind = "igh";
    sync_entry.ops = &kSyncOps;
    plugins.push_back(sync_entry);
    BusPluginEntry async_entry;
    async_entry.kind = "socketcan";
    async_entry.ops = &kAsyncOps;
    plugins.push_back(async_entry);
    return plugins;
}
std::vector<DriverPluginEntry> make_driver_plugins() {
    std::vector<DriverPluginEntry> plugins;
    DriverPluginEntry act;
    act.compatible = "fake_actuator";
    act.device_class = CORD_HAL_DEV_CLASS_ACTUATOR;
    act.base_ops = &kBaseOps;
    act.actuator_ops = &kActuatorOps;
    plugins.push_back(act);
    DriverPluginEntry imu;
    imu.compatible = "fake_imu";
    imu.device_class = CORD_HAL_DEV_CLASS_IMU;
    imu.base_ops = &kBaseOps;
    imu.imu_ops = &kImuOps;
    plugins.push_back(imu);
    return plugins;
}
void init_rdt_base(LoadedRdt& rdt) {
    rdt = LoadedRdt{};
    rdt.robot_model = "test_robot";
    rdt.robot_id = "test_bot";
    rdt.node_id = "test_node";
    rdt.backend = "real";
    rdt.hashes.layout_hash = 0x1234ULL;
    rdt.hashes.ic_layout_hash = 0x5678ULL;
    rdt.hashes.layout_hash_hex = "0000000000001234";
    rdt.hashes.ic_layout_hash_hex = "0000000000005678";
    rdt.hashes.calibration_hash = "1111111111111111111111111111111111111111111111111111111111111111";
    rdt.safety_page.active_domain_mask = 1u;
    rdt.safety_page.global_critical_mask = 1u;
    rdt.safety_page.domain_slot_count = 1u;
    RdtDomain domain;
    domain.name = "main";
    domain.domain_id = 0u;
    domain.fault_scope = "global";
    domain.cycle_us = 1000u;
    domain.heartbeat_timeout_ms = 20u;
    domain.control_service = "cord/sys/control/rpc";
    rdt.domains.push_back(domain);
}
void add_bus(LoadedRdt& rdt, const char* name, const char* type, bool dc = false) {
    RdtBus bus;
    bus.name = name;
    bus.domain = "main";
    bus.type = type;
    bus.cycle_us = 1000u;
    bus.dc_enabled = dc;
    rdt.buses.push_back(bus);
}
RdtDevice make_device(const char* name, const char* cls, const char* bus, const char* compatible) {
    RdtDevice dev;
    dev.name = name;
    dev.channel_instance = name;
    dev.cls = cls;
    dev.joint_type = "revolute";
    dev.exec_class = "rt";
    dev.compatible = compatible;
    dev.bus = bus;
    dev.domain = "main";
    dev.direction = 1;
    dev.safety_critical = true;
    dev.required_for_start = true;
    dev.enable_confirm_timeout_ms = 200u;
    dev.has_pos_limit = true;
    dev.pos_min = -1.0;
    dev.pos_max = 1.0;
    dev.has_effort_limit = true;
    dev.effort_limit = 30.0;
    dev.has_velocity_limit = true;
    dev.velocity_limit = 5.0;
    return dev;
}
void configure_multibus_rdt(LoadedRdt& rdt) {
    init_rdt_base(rdt);
    rdt.domains[0].bus_names = {"syncbus", "asyncbus"};
    add_bus(rdt, "syncbus", "igh", true);
    add_bus(rdt, "asyncbus", "socketcan", false);
    rdt.devices.push_back(make_device("axis0", "rotary_actuator", "syncbus", "fake_actuator"));
    rdt.devices.push_back(make_device("imu0", "imu", "syncbus", "fake_imu"));
    rdt.devices.push_back(make_device("axis1", "rotary_actuator", "asyncbus", "fake_actuator"));
}
FakeSyncBus* sync_bus(size_t index = 0u) {
    return index < g_buses.sync_buses.size() ? g_buses.sync_buses[index] : nullptr;
}
FakeAsyncBus* async_bus(size_t index = 0u) {
    return index < g_buses.async_buses.size() ? g_buses.async_buses[index] : nullptr;
}
FakeDevSim* find_dev(std::vector<FakeDevSim>& devs, uint32_t device_index) {
    for (FakeDevSim& ds : devs)
        if (ds.bind.device_index == device_index)
            return &ds;
    return nullptr;
}
struct DirectFixture {
    FakeClock fake{};
    cord_clock_t clock{};
    LoadedRdt rdt;
    RealBackendConfig cfg;
    std::vector<BusPluginEntry> bus_plugins;
    std::vector<DriverPluginEntry> driver_plugins;
    const cord_hal_backend_ops_t* ops = nullptr;
    void* ctx = nullptr;
    uint32_t fail_on_create_call = 0u;
    int32_t create() {
        reset_globals();
        g_drv.fail_on_create_call = fail_on_create_call;
        clock = make_clock(&fake);
        bus_plugins = make_bus_plugins();
        driver_plugins = make_driver_plugins();
        cfg = RealBackendConfig{};
        cfg.rdt = &rdt;
        cfg.domain_name = "main";
        cfg.bus_plugins = &bus_plugins;
        cfg.driver_plugins = &driver_plugins;
        cfg.igh_plugin_path = "/tmp/cord-missing-igh-plugin.so";
        cfg.enable_dlopen_igh = true;
        cfg.clock = &clock;
        ops = get_real_backend_ops();
        const int32_t rc = ops->create(&cfg, &ctx);
        if (rc != CORD_OK)
            ctx = nullptr;
        return rc;
    }
    ~DirectFixture() {
        if (ctx != nullptr && ops != nullptr) {
            ops->destroy(ctx);
            ctx = nullptr;
        }
    }
};

void test_multibus_closed_loop_and_disable() {
    DirectFixture fx;
    configure_multibus_rdt(fx.rdt);
    CHECK(fx.create() == CORD_OK);
    CHECK(fx.ctx != nullptr);
    CHECK(g_buses.sync_created == 1u && g_buses.async_created == 1u);
    CHECK(g_drv.created == 3u && g_drv.destroyed == 0u);
    CHECK(g_drv.bind_pdo_calls == 2u);
    CHECK(fx.ops->start(fx.ctx) == CORD_OK);
    FakeSyncBus* sb = sync_bus(0u);
    FakeAsyncBus* ab = async_bus(0u);
    CHECK(sb != nullptr && ab != nullptr && sb->started && ab->started);
    FakeDevSim* sim0 = find_dev(sb->devs, 0u);
    FakeDevSim* sim_imu = find_dev(sb->devs, 2u);
    FakeDevSim* sim1 = find_dev(ab->devs, 1u);
    CHECK(sim0 != nullptr && sim1 != nullptr && sim_imu != nullptr);
    if (sim0 == nullptr || sim1 == nullptr || sim_imu == nullptr)
        return;
    sim_imu->device_class = CORD_HAL_DEV_CLASS_IMU;
    CHECK(sb->cfg.cycle_us == 1000u && sb->cfg.dc_enabled == 1u);
    CHECK(std::strcmp(sb->cfg.bus_name, "syncbus") == 0);
    CHECK(std::strcmp(ab->cfg.bus_name, "asyncbus") == 0);
    CHECK(std::strcmp(ab->cfg.ifname, "asyncbus") == 0);
    CHECK(ab->cfg.can_fd == 0u && ab->cfg.cycle_us == 1000u);
    CHECK(sim0->bind.can_tx_id == 1u && sim0->bind.can_rx_id == 0x101u &&
          sim0->bind.can_rx_mask == 0xFFFFFFFFu);
    sim0->act.q = 0.25;
    sim0->act.dq = 0.5;
    sim0->act.tau = 1.0;
    sim1->act.q = -0.1;
    sim1->act.dq = -0.2;
    sim1->act.tau = 0.3;
    CHECK(ab->pump_rx() == CORD_OK);
    cord_hal_mech_state_t states[2]{};
    cord_imu_t imus[1]{};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 2u;
    frame.imus = imus;
    frame.imu_count = 1u;
    cord_hal_bus_rx_meta_t meta[2]{};
    fx.fake.now_ns += 1000000ULL;
    CHECK(fx.ops->read_all(fx.ctx, &frame, meta, 2u) == CORD_OK);
    CHECK(std::fabs(states[0].q_mech - 0.25) < 1e-12);
    CHECK(std::fabs(states[1].q_mech + 0.1) < 1e-12);
    CHECK((imus[0].status_flags & CORD_SENSOR_F_ONLINE) != 0u);
    CHECK(frame.actuator_count == 2u && frame.imu_count == 1u);
    CHECK(meta[0].wkc_expected == 1u && meta[0].wkc_actual == 1u && meta[0].bus_heartbeat > 0u);
    CHECK(meta[1].bus_heartbeat > 0u);
    cord_hal_tx_receipt_t receipts[2]{};
    CHECK(fx.ops->get_tx_receipts(fx.ctx, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].online == 1u && receipts[0].has_rx == 1u && receipts[0].rx_seq == 1u);
    CHECK(receipts[1].online == 1u && receipts[1].has_rx == 1u && receipts[1].rx_seq == 1u);
    CHECK(receipts[0].local_rx_mono_ns == fx.fake.now_ns);
    cord_hal_mech_cmd_t cmds[2]{};
    cmds[0].mode = CORD_ACT_MODE_CSP;
    cmds[0].q_des = 0.3;
    cmds[1].mode = CORD_ACT_MODE_HOLD;
    cord_hal_si_cmd_t cmd{};
    cmd.actuators = cmds;
    cmd.actuator_count = 2u;
    int64_t pll_delta = 0;
    fx.fake.now_ns += 1000000ULL;
    CHECK(fx.ops->write_all(fx.ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(pll_delta == sb->pll_delta);
    CHECK(ab->drain_all_tx() == 1u);
    CHECK(sim1->last_tx_count == 1u && sim1->last_tx_mode == CORD_ACT_MODE_HOLD);
    CHECK(fx.ops->get_tx_receipts(fx.ctx, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].actual_sent_mode == CORD_ACT_MODE_CSP);
    CHECK(receipts[1].actual_sent_mode == CORD_ACT_MODE_HOLD);
    CHECK(receipts[0].tx_disable_seq == 0u && receipts[1].tx_disable_seq == 0u);
    for (uint32_t i = 0u; i < 3u; ++i) {
        sim0->act.q += 0.01;
        CHECK(ab->pump_rx() == CORD_OK);
        fx.fake.now_ns += 1000000ULL;
        CHECK(fx.ops->read_all(fx.ctx, &frame, meta, 2u) == CORD_OK);
        CHECK(fx.ops->write_all(fx.ctx, &cmd, &pll_delta) == CORD_OK);
    }
    CHECK(fx.ops->get_tx_receipts(fx.ctx, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].rx_seq == 4u && receipts[1].rx_seq == 4u);
    const uint32_t sd_before = g_drv.safe_disable_calls;
    const uint32_t seq0_before = receipts[0].tx_disable_seq;
    const uint32_t seq1_before = receipts[1].tx_disable_seq;
    cmds[0].mode = CORD_ACT_MODE_DISABLE;
    cmds[1].mode = CORD_ACT_MODE_DISABLE;
    fx.fake.now_ns += 1000000ULL;
    CHECK(fx.ops->write_all(fx.ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(ab->drain_all_tx() == 1u);
    CHECK(g_drv.safe_disable_calls == sd_before + 2u);
    CHECK(fx.ops->get_tx_receipts(fx.ctx, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].actual_sent_mode == CORD_ACT_MODE_DISABLE);
    CHECK(receipts[1].actual_sent_mode == CORD_ACT_MODE_DISABLE);
    CHECK(receipts[0].tx_disable_seq == seq0_before + 1u);
    CHECK(receipts[1].tx_disable_seq == seq1_before + 1u);
    CHECK(std::fabs(g_drv.last_hint.mech_pos + 0.1) < 1e-12);
    fx.fake.now_ns += 1000000ULL;
    CHECK(fx.ops->write_all(fx.ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(ab->drain_all_tx() == 1u);
    CHECK(fx.ops->get_tx_receipts(fx.ctx, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].tx_disable_seq == seq0_before + 2u);
    CHECK(receipts[1].tx_disable_seq == seq1_before + 2u);
    CHECK(g_drv.cross_access_violations == 0u);
    fx.ops->stop(fx.ctx);
    CHECK(!sb->started && !ab->started);
    CHECK(sb->stop_count == 1u && ab->stop_count == 1u);
    CHECK(ab->quiesce_count == 0u);
}

void test_async_disconnect_isolated() {
    DirectFixture fx;
    configure_multibus_rdt(fx.rdt);
    CHECK(fx.create() == CORD_OK);
    CHECK(fx.ops->start(fx.ctx) == CORD_OK);
    FakeSyncBus* sb = sync_bus(0u);
    FakeAsyncBus* ab = async_bus(0u);
    FakeDevSim* sim0 = find_dev(sb->devs, 0u);
    FakeDevSim* sim1 = find_dev(ab->devs, 1u);
    CHECK(sim0 != nullptr && sim1 != nullptr);
    if (sim0 == nullptr || sim1 == nullptr)
        return;
    sim0->act.q = 0.2;
    sim1->act.q = -0.2;
    CHECK(ab->pump_rx() == CORD_OK);
    cord_hal_mech_state_t states[2]{};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 2u;
    cord_hal_bus_rx_meta_t meta[2]{};
    fx.fake.now_ns += 1000000ULL;
    CHECK(fx.ops->read_all(fx.ctx, &frame, meta, 2u) == CORD_OK);
    cord_hal_tx_receipt_t receipts[2]{};
    CHECK(fx.ops->get_tx_receipts(fx.ctx, receipts, 2u) == CORD_OK);
    const uint32_t sync_seq = receipts[0].rx_seq;
    const uint32_t async_seq = receipts[1].rx_seq;
    CHECK(receipts[0].online == 1u && receipts[1].online == 1u);
    ab->connected = false;
    CHECK(ab->pump_rx() == CORD_ERR_IO);
    sim0->act.q = 0.35;
    fx.fake.now_ns += 1000000ULL;
    CHECK(fx.ops->read_all(fx.ctx, &frame, meta, 2u) == CORD_OK);
    CHECK(std::fabs(states[0].q_mech - 0.35) < 1e-12);
    CHECK(fx.ops->get_tx_receipts(fx.ctx, receipts, 2u) == CORD_OK);
    CHECK(receipts[0].online == 1u && receipts[0].rx_seq == sync_seq + 1u);
    CHECK(receipts[1].online == 0u && receipts[1].has_rx == 0u && receipts[1].rx_seq == async_seq);
    CHECK(meta[0].wkc_actual == meta[0].wkc_expected);
    cord_hal_mech_cmd_t cmds[2]{};
    cmds[0].mode = CORD_ACT_MODE_HOLD;
    cmds[1].mode = CORD_ACT_MODE_HOLD;
    cord_hal_si_cmd_t cmd{};
    cmd.actuators = cmds;
    cmd.actuator_count = 2u;
    int64_t pll_delta = 0;
    CHECK(fx.ops->write_all(fx.ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(pll_delta == sb->pll_delta);
}

void test_quiesce_and_diag_forwarding() {
    DirectFixture fx;
    configure_multibus_rdt(fx.rdt);
    CHECK(fx.create() == CORD_OK);
    CHECK(fx.ops->start(fx.ctx) == CORD_OK);
    FakeSyncBus* sb = sync_bus(0u);
    FakeAsyncBus* ab = async_bus(0u);
    CHECK(sb != nullptr && ab != nullptr);
    if (sb == nullptr || ab == nullptr)
        return;
    CHECK(ab->pump_rx() == CORD_OK);
    cord_hal_bus_diag_t diags[2]{};
    CHECK(fx.ops->get_bus_diag(fx.ctx, diags, 2u) == CORD_OK);
    CHECK(diags[0].struct_size == static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t)));
    CHECK(diags[0].bus_state == CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    CHECK(diags[0].bus_heartbeat == sb->hb);
    CHECK(diags[1].bus_state == CORD_HAL_BUS_STATE_ERROR_ACTIVE);
    CHECK(diags[1].bus_heartbeat == ab->hb);
    CHECK(diags[1].cap_flags == CORD_HAL_BUS_CAP_ASYNC_TXN);
    CHECK(fx.ops->quiesce_tx(fx.ctx, 1u) == CORD_OK);
    CHECK(ab->quiesced && ab->quiesce_count == 1u);
    CHECK(fx.ops->quiesce_tx(fx.ctx, 0u) == CORD_OK);
    CHECK(sb->quiesced && sb->quiesce_count == 1u);
    CHECK(fx.ops->quiesce_tx(fx.ctx, 7u) == CORD_ERR_RANGE);
}

void test_rollback_on_device_create_failure() {
    DirectFixture fx;
    init_rdt_base(fx.rdt);
    fx.rdt.domains[0].bus_names = {"syncbus"};
    add_bus(fx.rdt, "syncbus", "igh", true);
    fx.rdt.devices.push_back(make_device("axis0", "rotary_actuator", "syncbus", "fake_actuator"));
    fx.rdt.devices.push_back(make_device("axis1", "rotary_actuator", "syncbus", "fake_actuator"));
    fx.fail_on_create_call = 2u;
    CHECK(fx.create() == CORD_ERR_IO);
    CHECK(fx.ctx == nullptr);
    CHECK(g_drv.create_calls == 2u);
    CHECK(g_drv.created == 1u && g_drv.destroyed == 1u);
    CHECK(g_buses.sync_created == 1u && g_buses.sync_destroyed == 1u);
    CHECK(g_buses.sync_buses.empty());
    CHECK(g_drv.events.size() == 4u);
    if (g_drv.events.size() == 4u) {
        CHECK(g_drv.events[0] == 3u);
        CHECK(g_drv.events[1] == 1u);
        CHECK(g_drv.events[2] == 2u);
        CHECK(g_drv.events[3] == 4u);
    }
    CHECK(g_drv.cross_access_violations == 0u);
}

void test_igh_dlopen_missing_fail_closed() {
    DirectFixture fx;
    init_rdt_base(fx.rdt);
    fx.rdt.domains[0].bus_names = {"ecbus"};
    add_bus(fx.rdt, "ecbus", "igh", true);
    fx.rdt.devices.push_back(make_device("axis0", "rotary_actuator", "ecbus", "fake_actuator"));
    fx.bus_plugins = make_bus_plugins();
    fx.bus_plugins.erase(fx.bus_plugins.begin());
    fx.driver_plugins = make_driver_plugins();
    reset_globals();
    fx.clock = make_clock(&fx.fake);
    fx.cfg = RealBackendConfig{};
    fx.cfg.rdt = &fx.rdt;
    fx.cfg.domain_name = "main";
    fx.cfg.bus_plugins = &fx.bus_plugins;
    fx.cfg.driver_plugins = &fx.driver_plugins;
    fx.cfg.igh_plugin_path = "/tmp/cord-real-backend-absent-igh-99999.so";
    fx.cfg.enable_dlopen_igh = true;
    fx.cfg.clock = &fx.clock;
    fx.ops = get_real_backend_ops();
    CHECK(::access(fx.cfg.igh_plugin_path.c_str(), F_OK) != 0);
    void* ctx = nullptr;
    CHECK(fx.ops->create(&fx.cfg, &ctx) == CORD_ERR_NOENT);
    CHECK(ctx == nullptr);
    CHECK(g_buses.sync_created == 0u && g_buses.sync_destroyed == 0u);
    CHECK(g_drv.created == 0u && g_drv.destroyed == 0u);
}

void test_master_loop_end_to_end() {
    char tmpl[96];
    std::snprintf(tmpl, sizeof(tmpl), "/tmp/cord-hald-real-%d-XXXXXX", static_cast<int>(::getpid()));
    char* made = ::mkdtemp(tmpl);
    CHECK(made != nullptr);
    if (made == nullptr)
        return;
    const std::string runtime_dir = std::string(made) + "/run";
    (void)::mkdir(runtime_dir.c_str(), 0700);
    (void)::setenv("CORD_RUNTIME_DIR", runtime_dir.c_str(), 1);
    (void)::setenv("CORD_ALLOW_NON_TMPFS", "1", 1);
    FakeClock fake;
    cord_clock_t clock = make_clock(&fake);
    LoadedRdt rdt;
    init_rdt_base(rdt);
    rdt.domains[0].bus_names = {"syncbus"};
    rdt.domains[0].group_names = {"main"};
    add_bus(rdt, "syncbus", "igh", true);
    rdt.devices.push_back(make_device("axis0", "rotary_actuator", "syncbus", "fake_actuator"));
    RdtGroup group;
    group.name = "main";
    group.domain = "main";
    group.fault_scope = "global";
    group.cmd_timeout_ms = 30u;
    group.cmd_timeout_action = "fault";
    group.state_ring_depth = 16u;
    group.cmd_ring_depth = 16u;
    RdtSlot slot;
    slot.slot = 0u;
    slot.joint_name = "joint0";
    slot.source = "direct";
    slot.ref = "axis0";
    slot.direction = 1;
    slot.has_pos_limit = true;
    slot.pos_min = -1.0;
    slot.pos_max = 1.0;
    slot.has_effort_limit = true;
    slot.effort_limit = 30.0;
    slot.has_velocity_limit = true;
    slot.velocity_limit = 5.0;
    group.slots.push_back(slot);
    rdt.actuator_groups.push_back(group);
    LoadedCalibration calib;
    calib.loaded = true;
    calib.corrupt_locked = false;
    calib.zero_initialized = false;
    calib.robot_model = "test_robot";
    reset_globals();
    std::vector<BusPluginEntry> bus_plugins = make_bus_plugins();
    std::vector<DriverPluginEntry> driver_plugins = make_driver_plugins();
    RealBackendConfig real_cfg;
    real_cfg.rdt = &rdt;
    real_cfg.domain_name = "main";
    real_cfg.bus_plugins = &bus_plugins;
    real_cfg.driver_plugins = &driver_plugins;
    real_cfg.igh_plugin_path = "/tmp/cord-missing-igh-plugin.so";
    real_cfg.enable_dlopen_igh = false;
    real_cfg.clock = &clock;
    MasterLoop loop;
    MasterLoopConfig loop_cfg;
    loop_cfg.rdt = &rdt;
    loop_cfg.calibration = &calib;
    loop_cfg.domain_name = "main";
    loop_cfg.global_session_id = 0x2001u;
    loop_cfg.domain_session_id = 0x1001u;
    loop_cfg.clock = &clock;
    loop_cfg.backend_ops = get_real_backend_ops();
    loop_cfg.backend_cfg = &real_cfg;
    loop_cfg.backend_ctx = nullptr;
    loop_cfg.owns_backend_ctx = false;
    std::string error;
    CHECK(loop.init(loop_cfg, &error) == CORD_OK);
    if (loop.snapshot_status().fsm_state == CORD_FSM_INIT)
        return;
    CHECK(g_drv.created == 1u && g_buses.sync_created == 1u);
    auto tick = [&]() {
        fake.now_ns += 1000000ULL;
        CHECK(loop.step_once() == CORD_OK);
    };
    for (uint32_t i = 0u; i < 12u; ++i) {
        if (loop.snapshot_status().sub_state ==
            static_cast<uint32_t>(cord::core::FsmSubState::kDisabledConfirmed))
            break;
        tick();
    }
    CHECK(loop.snapshot_status().fsm_state == CORD_FSM_DISABLED);
    CHECK(loop.snapshot_status().sub_state ==
          static_cast<uint32_t>(cord::core::FsmSubState::kDisabledConfirmed));
    uint32_t request_id = 1u;
    CtrlRequest hold_req;
    hold_req.request_id = request_id;
    hold_req.op = static_cast<uint32_t>(CtrlOp::kStateSet);
    hold_req.arg_u32 = CORD_FSM_HOLDING;
    CHECK(loop.submit_ctrl(hold_req));
    CtrlReply reply{};
    bool got_reply = false;
    for (uint32_t i = 0u; i < 6u && !got_reply; ++i) {
        tick();
        while (loop.pop_ctrl_reply(reply))
            if (reply.request_id == request_id)
                got_reply = true;
    }
    CHECK(got_reply && reply.status == CORD_OK);
    for (uint32_t i = 0u; i < 12u; ++i) {
        if (loop.snapshot_status().sub_state == static_cast<uint32_t>(cord::core::FsmSubState::kHoldingReady))
            break;
        tick();
    }
    CHECK(loop.snapshot_status().fsm_state == CORD_FSM_HOLDING);
    CHECK(loop.snapshot_status().sub_state == static_cast<uint32_t>(cord::core::FsmSubState::kHoldingReady));
    request_id = 2u;
    CtrlRequest run_req;
    run_req.request_id = request_id;
    run_req.op = static_cast<uint32_t>(CtrlOp::kStateSet);
    run_req.arg_u32 = CORD_FSM_RUN;
    CHECK(loop.submit_ctrl(run_req));
    got_reply = false;
    for (uint32_t i = 0u; i < 4u && !got_reply; ++i) {
        tick();
        while (loop.pop_ctrl_reply(reply))
            if (reply.request_id == request_id)
                got_reply = true;
    }
    CHECK(got_reply && reply.status == CORD_OK);
    CHECK(loop.snapshot_status().fsm_state == CORD_FSM_RUN);
    loop.request_fast_estop();
    for (uint32_t i = 0u; i < 8u; ++i)
        tick();
    CHECK(loop.snapshot_status().fsm_state == CORD_FSM_ESTOP);
    FakeSyncBus* sb = sync_bus(0u);
    CHECK(sb != nullptr);
    if (sb != nullptr)
        CHECK(sb->quiesce_count > 0u);
    CHECK(g_drv.safe_disable_calls > 0u);
    loop.shutdown();
    CHECK(g_drv.created == g_drv.destroyed);
    CHECK(g_buses.sync_created == g_buses.sync_destroyed);
    CHECK(g_buses.sync_buses.empty());
    CHECK(g_drv.cross_access_violations == 0u);
}

void publish_raw_rx(FakeDevSim& ds, const cord_hal_frame_t& frame, uint32_t rx_flags = CORD_RX_F_COMMIT) {
    if (ds.bind.rx_mailbox == nullptr)
        return;
    (void)ds.bind.rx_mailbox->publish(frame, rx_flags);
}

cord_hal_frame_t make_cia402_txpdo(uint16_t status_word, int8_t mode_disp, int32_t pos_counts, uint64_t ts) {
    cord_hal_frame_t f{};
    f.stamp_mono_ns = ts;
    f.id = 1u;
    f.len = 24u;
    f.data[0] = static_cast<uint8_t>(status_word & 0xFFu);
    f.data[1] = static_cast<uint8_t>((status_word >> 8) & 0xFFu);
    f.data[2] = static_cast<uint8_t>(mode_disp);
    uint32_t u = 0u;
    std::memcpy(&u, &pos_counts, sizeof(u));
    f.data[8] = static_cast<uint8_t>(u & 0xFFu);
    f.data[9] = static_cast<uint8_t>((u >> 8) & 0xFFu);
    f.data[10] = static_cast<uint8_t>((u >> 16) & 0xFFu);
    f.data[11] = static_cast<uint8_t>((u >> 24) & 0xFFu);
    return f;
}

uint16_t rd_u16_le_test(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

int32_t rd_i32_le_test(const uint8_t* p) {
    const uint32_t u = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                       (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
    int32_t v = 0;
    std::memcpy(&v, &u, sizeof(v));
    return v;
}

void test_builtin_device_core_cia402_and_mit_enable_cycle() {
    reset_globals();
    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);
    CHECK(cord_actuator_register_all(&core) == CORD_OK);

    /* 1. 不存在的总线引用必须返回 CORD_ERR_NOENT，不得静默回退到 bus 0 */
    LoadedRdt bad_rdt;
    init_rdt_base(bad_rdt);
    bad_rdt.domains[0].bus_names = {"syncbus"};
    add_bus(bad_rdt, "syncbus", "igh", true);
    bad_rdt.devices.push_back(make_device("axis_bad", "rotary_actuator", "missing_bus", CORD_CIA402_COMPATIBLE));
    FakeClock fake{};
    cord_clock_t clk = make_clock(&fake);
    std::vector<BusPluginEntry> bus_plugins = make_bus_plugins();
    RealBackendConfig bad_cfg{};
    bad_cfg.rdt = &bad_rdt;
    bad_cfg.domain_name = "main";
    bad_cfg.device_core = &core;
    bad_cfg.bus_plugins = &bus_plugins;
    bad_cfg.enable_dlopen_igh = false;
    bad_cfg.clock = &clk;
    void* bad_ctx = nullptr;
    const cord_hal_backend_ops_t* ops = get_real_backend_ops();
    CHECK(ops->create(&bad_cfg, &bad_ctx) == CORD_ERR_NOENT);
    CHECK(bad_ctx == nullptr);

    /* 2. 内置 L1 CiA-402 + MIT-CAN 经 DeviceCore 端到端装配 + 使能序列 + 失能重使能 */
    LoadedRdt rdt;
    init_rdt_base(rdt);
    rdt.domains[0].bus_names = {"syncbus", "asyncbus"};
    add_bus(rdt, "syncbus", "igh", true);
    add_bus(rdt, "asyncbus", "socketcan", false);
    rdt.devices.push_back(make_device("axis_cia", "rotary_actuator", "syncbus", CORD_CIA402_COMPATIBLE));
    rdt.devices.push_back(make_device("axis_mit", "rotary_actuator", "asyncbus", CORD_MIT_CAN_COMPATIBLE));

    RealBackendConfig cfg{};
    cfg.rdt = &rdt;
    cfg.domain_name = "main";
    cfg.device_core = &core;
    cfg.bus_plugins = &bus_plugins;
    cfg.enable_dlopen_igh = false;
    cfg.clock = &clk;
    void* ctx = nullptr;
    CHECK(ops->create(&cfg, &ctx) == CORD_OK);
    CHECK(ctx != nullptr);
    if (ctx == nullptr)
        return;
    CHECK(ops->start(ctx) == CORD_OK);

    FakeSyncBus* sb = sync_bus(0u);
    FakeAsyncBus* ab = async_bus(0u);
    CHECK(sb != nullptr && ab != nullptr);
    FakeDevSim* cia_sim = (sb != nullptr) ? find_dev(sb->devs, 0u) : nullptr;
    FakeDevSim* mit_sim = (ab != nullptr) ? find_dev(ab->devs, 1u) : nullptr;
    CHECK(cia_sim != nullptr && mit_sim != nullptr);
    if (cia_sim == nullptr || mit_sim == nullptr) {
        ops->destroy(ctx);
        return;
    }

    cord_hal_mech_state_t states[2]{};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 2u;
    cord_hal_bus_rx_meta_t meta[2]{};

    /* 关闭 FakeSyncBus 自动发假帧，手推真实 CiA-402 TxPDO 走完整闭环 read_all -> write_all */
    sb->auto_publish_rx = false;
    const int32_t init_pos_counts = 524288; /* 0.5 rad @ 1048576 counts/rad */
    fake.now_ns += 1000000ULL;
    publish_raw_rx(*cia_sim, make_cia402_txpdo(0x0040u, 8, init_pos_counts, fake.now_ns));
    CHECK(ops->read_all(ctx, &frame, meta, 2u) == CORD_OK);
    CHECK(std::fabs(states[0].q_mech - 0.5) < 1e-6);

    cord_hal_mech_cmd_t cmds[2]{};
    cmds[0].mode = CORD_ACT_MODE_CSP;
    cmds[0].q_des = 0.75;
    cmds[1].mode = CORD_ACT_MODE_MIT;
    cmds[1].q_des = 0.25;
    cmds[1].kp = 20.0;
    cmds[1].kd = 1.0;
    cord_hal_si_cmd_t cmd{};
    cmd.actuators = cmds;
    cmd.actuator_count = 2u;
    int64_t pll_delta = 0;

    /* 拍 1 (0x0040 SWITCH_ON_DISABLED)：CiA-402 发 0x0006 且目标位置保持 524288（不跳零）；MIT-CAN 发 0xFF..0xFC */
    CHECK(ops->write_all(ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(rd_u16_le_test(cia_sim->last_tx_frame.data) == 0x0006u);
    CHECK(rd_i32_le_test(&cia_sim->last_tx_frame.data[4]) == init_pos_counts);
    CHECK(ab->drain_all_tx() == 1u);
    CHECK(mit_sim->last_tx_frame.len == 8u && mit_sim->last_tx_frame.data[7] == CORD_MIT_CAN_CMD_ENABLE);

    /* 拍 2 (0x0021 READY_TO_SWITCH_ON)：CiA-402 发 0x0007 且不跳零；MIT-CAN 已 armed，切入正常 MIT 帧 */
    fake.now_ns += 1000000ULL;
    publish_raw_rx(*cia_sim, make_cia402_txpdo(0x0021u, 8, init_pos_counts, fake.now_ns));
    CHECK(ops->read_all(ctx, &frame, meta, 2u) == CORD_OK);
    CHECK(ops->write_all(ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(rd_u16_le_test(cia_sim->last_tx_frame.data) == 0x0007u);
    CHECK(rd_i32_le_test(&cia_sim->last_tx_frame.data[4]) == init_pos_counts);
    CHECK(ab->drain_all_tx() == 1u);
    CHECK(mit_sim->last_tx_frame.len == 8u && mit_sim->last_tx_frame.data[0] != 0xFFu);

    /* 拍 3 (0x0023 SWITCHED_ON)：CiA-402 发 0x000F 且仍锁定当前位置 */
    fake.now_ns += 1000000ULL;
    publish_raw_rx(*cia_sim, make_cia402_txpdo(0x0023u, 8, init_pos_counts, fake.now_ns));
    CHECK(ops->read_all(ctx, &frame, meta, 2u) == CORD_OK);
    CHECK(ops->write_all(ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(rd_u16_le_test(cia_sim->last_tx_frame.data) == 0x000Fu);
    CHECK(rd_i32_le_test(&cia_sim->last_tx_frame.data[4]) == init_pos_counts);

    /* 拍 4 (0x0027 OPERATION_ENABLED)：CiA-402 闭环确认使能，切入正常 CSP (0.75 rad = 786432 counts) */
    fake.now_ns += 1000000ULL;
    publish_raw_rx(*cia_sim, make_cia402_txpdo(0x0027u, 8, init_pos_counts, fake.now_ns));
    CHECK(ops->read_all(ctx, &frame, meta, 2u) == CORD_OK);
    CHECK(ops->write_all(ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(rd_u16_le_test(cia_sim->last_tx_frame.data) == 0x000Fu);
    CHECK(rd_i32_le_test(&cia_sim->last_tx_frame.data[4]) == 786432);

    /* 失能：CiA-402 发 0x0000，MIT-CAN 发 0xFF..0xFD */
    cmds[0].mode = CORD_ACT_MODE_DISABLE;
    cmds[1].mode = CORD_ACT_MODE_DISABLE;
    CHECK(ops->write_all(ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(rd_u16_le_test(cia_sim->last_tx_frame.data) == 0x0000u);
    CHECK(ab->drain_all_tx() == 1u);
    CHECK(mit_sim->last_tx_frame.data[7] == CORD_MIT_CAN_CMD_DISABLE);

    /* 重新使能 (回到 0x0040)：CiA-402 必须从 0x0006 重走，MIT-CAN 必须重新发 0xFF..0xFC */
    fake.now_ns += 1000000ULL;
    publish_raw_rx(*cia_sim, make_cia402_txpdo(0x0040u, 8, init_pos_counts, fake.now_ns));
    CHECK(ops->read_all(ctx, &frame, meta, 2u) == CORD_OK);
    cmds[0].mode = CORD_ACT_MODE_CSP;
    cmds[1].mode = CORD_ACT_MODE_MIT;
    CHECK(ops->write_all(ctx, &cmd, &pll_delta) == CORD_OK);
    CHECK(rd_u16_le_test(cia_sim->last_tx_frame.data) == 0x0006u);
    CHECK(rd_i32_le_test(&cia_sim->last_tx_frame.data[4]) == init_pos_counts);
    CHECK(ab->drain_all_tx() == 1u);
    CHECK(mit_sim->last_tx_frame.data[7] == CORD_MIT_CAN_CMD_ENABLE);

    ops->stop(ctx);
    ops->destroy(ctx);
}

/* ── 真实 CanBusBase + MockCanTransport 联调测试底座 ── */

class MockCanTransport final : public cord::bus::ICanTransport {
public:
    int32_t open(const cord::bus::CanBusConfig& cfg, std::string* startup_diag) noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        cfg_ = cfg;
        opened_ = true;
        ++open_count_;
        if (open_rc_ != CORD_OK && startup_diag != nullptr)
            startup_diag->append("mock can open failure");
        return open_rc_;
    }

    void close() noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        opened_ = false;
    }

    void wake_rx() noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        woke_ = true;
        cv_.notify_all();
    }

    int32_t recv_frame(cord::bus::CanRxPacket& out_pkt, uint32_t timeout_ms) noexcept override {
        std::unique_lock<std::mutex> lock(mu_);
        if (woke_) {
            woke_ = false;
            return CORD_ERR_AGAIN;
        }
        if (rx_.empty()) {
            cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms == 0u ? 1u : timeout_ms),
                         [this] { return woke_ || !rx_.empty() || !opened_; });
        }
        if (woke_) {
            woke_ = false;
            return CORD_ERR_AGAIN;
        }
        if (!opened_)
            return CORD_ERR_IO;
        if (!rx_.empty()) {
            out_pkt = rx_.front();
            rx_.pop_front();
            return CORD_OK;
        }
        return CORD_ERR_AGAIN;
    }

    int32_t send_frame(const cord_hal_frame_t& frame) noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        if (fail_tx_) {
            ++failed_tx_;
            return CORD_ERR_IO;
        }
        if (sent_.size() < 256u) {
            sent_.push_back(frame);
        }
        ++sent_count_;
        return CORD_OK;
    }

    void push_rx(const cord::bus::CanRxPacket& pkt) {
        std::lock_guard<std::mutex> lock(mu_);
        rx_.push_back(pkt);
        cv_.notify_all();
    }
    void set_fail_tx(bool fail) {
        std::lock_guard<std::mutex> lock(mu_);
        fail_tx_ = fail;
    }
    uint32_t sent_count() const {
        std::lock_guard<std::mutex> lock(mu_);
        return sent_count_;
    }
    uint32_t failed_tx() const {
        std::lock_guard<std::mutex> lock(mu_);
        return failed_tx_;
    }
    cord_hal_frame_t sent_frame(uint32_t idx) const {
        std::lock_guard<std::mutex> lock(mu_);
        if (idx < sent_.size())
            return sent_[idx];
        return cord_hal_frame_t{};
    }

private:
    mutable std::mutex mu_{};
    std::condition_variable cv_{};
    std::deque<cord::bus::CanRxPacket> rx_{};
    std::vector<cord_hal_frame_t> sent_{};
    cord::bus::CanBusConfig cfg_{};
    bool opened_ = false;
    bool woke_ = false;
    bool fail_tx_ = false;
    int32_t open_rc_ = CORD_OK;
    uint32_t open_count_ = 0u;
    uint32_t sent_count_ = 0u;
    uint32_t failed_tx_ = 0u;
};

MockCanTransport* g_mock_can = nullptr;
cord::bus::CanBusConfig g_mock_can_cfg{};

int32_t mock_can_create(const void* cfg, void** out_bus) {
    if (cfg == nullptr || out_bus == nullptr)
        return CORD_ERR_INVAL;
    *out_bus = nullptr;
    const auto* in = static_cast<const cord::bus::CanBusConfig*>(cfg);
    if (in->struct_size != static_cast<uint32_t>(sizeof(cord::bus::CanBusConfig)) ||
        in->bus_name[0] == '\0')
        return CORD_ERR_INVAL;
    g_mock_can_cfg = *in;
    auto transport = std::make_unique<MockCanTransport>();
    auto* raw = transport.get();
    auto* bus = new (std::nothrow) cord::bus::CanBusBase(*in, std::move(transport));
    if (bus == nullptr)
        return CORD_ERR_NOMEM;
    g_mock_can = raw;
    *out_bus = bus;
    return CORD_OK;
}
void mock_can_destroy(void* bus) {
    if (bus != nullptr)
        delete static_cast<cord::bus::CanBusBase*>(bus);
    g_mock_can = nullptr;
}
int32_t mock_can_attach(void* bus, const void* bind_cfg) {
    if (bus == nullptr || bind_cfg == nullptr)
        return CORD_ERR_INVAL;
    const auto* bind = static_cast<const cord::bus::BusDeviceBind*>(bind_cfg);
    if (bind->struct_size != static_cast<uint32_t>(sizeof(cord::bus::BusDeviceBind)))
        return CORD_ERR_INVAL;
    return static_cast<cord::bus::CanBusBase*>(bus)->attach(*bind);
}
int32_t mock_can_configure(void* bus, cord_hal_pdo_map_t* out_pdo_map) {
    return (bus != nullptr) ? static_cast<cord::bus::CanBusBase*>(bus)->configure(out_pdo_map)
                            : CORD_ERR_INVAL;
}
int32_t mock_can_start(void* bus) {
    return (bus != nullptr) ? static_cast<cord::bus::CanBusBase*>(bus)->start() : CORD_ERR_INVAL;
}
int32_t mock_can_quiesce(void* bus) {
    return (bus != nullptr) ? static_cast<cord::bus::CanBusBase*>(bus)->quiesce_tx() : CORD_ERR_INVAL;
}
void mock_can_stop(void* bus) {
    if (bus != nullptr)
        static_cast<cord::bus::CanBusBase*>(bus)->stop();
}
int32_t mock_can_get_diag(const void* bus, cord_hal_bus_diag_t* out_diag) {
    return (bus != nullptr && out_diag != nullptr)
               ? static_cast<const cord::bus::CanBusBase*>(bus)->get_diag(*out_diag)
               : CORD_ERR_INVAL;
}
int32_t mock_can_collect_diag(const void* bus, char* out_buf, uint32_t buf_cap) {
    return (bus != nullptr) ? static_cast<const cord::bus::CanBusBase*>(bus)->collect_startup_diag(out_buf,
                                                                                                    buf_cap)
                            : CORD_ERR_INVAL;
}
const cord_hal_bus_ops_t kMockCanBusOps = {
    CORD_HAL_ABI_VERSION,
    static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t)),
    mock_can_create,
    mock_can_destroy,
    mock_can_attach,
    mock_can_configure,
    mock_can_start,
    mock_can_quiesce,
    mock_can_stop,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    mock_can_get_diag,
    mock_can_collect_diag,
};

template <typename Pred>
bool wait_until(Pred pred, uint32_t max_ms = 500u) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(max_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred())
            return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return pred();
}

void push_mit_feedback(MockCanTransport& transport, uint32_t feedback_id) {
    cord::bus::CanRxPacket pkt{};
    pkt.is_error_frame = false;
    pkt.error_bus_state = CORD_HAL_BUS_STATE_ERROR_ACTIVE;
    pkt.frame.id = feedback_id;
    pkt.frame.len = 8u;
    const uint16_t pos_raw = 34078u; /* ~0.5 rad in default ±12.5 rad range */
    pkt.frame.data[0] = 1u;
    pkt.frame.data[1] = static_cast<uint8_t>((pos_raw >> 8) & 0xFFu);
    pkt.frame.data[2] = static_cast<uint8_t>(pos_raw & 0xFFu);
    pkt.frame.data[3] = 0u;
    pkt.frame.data[4] = 0u;
    pkt.frame.data[5] = 0u;
    pkt.frame.data[6] = 30u;
    pkt.frame.data[7] = 0u;
    transport.push_rx(pkt);
}

void test_real_can_bus_mit_receipts_and_disconnect() {
    reset_globals();
    g_mock_can = nullptr;
    g_mock_can_cfg = cord::bus::CanBusConfig{};
    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);
    CHECK(cord_actuator_register_all(&core) == CORD_OK);

    LoadedRdt rdt;
    init_rdt_base(rdt);
    rdt.domains[0].bus_names = {"canbus"};
    add_bus(rdt, "canbus", "socketcan", false);
    rdt.devices.push_back(make_device("axis_mit", "rotary_actuator", "canbus", CORD_MIT_CAN_COMPATIBLE));

    FakeClock fake{};
    cord_clock_t clk = make_clock(&fake);
    std::vector<BusPluginEntry> bus_plugins;
    BusPluginEntry can_entry;
    can_entry.kind = "socketcan";
    can_entry.ops = &kMockCanBusOps;
    bus_plugins.push_back(can_entry);

    RealBackendConfig cfg{};
    cfg.rdt = &rdt;
    cfg.domain_name = "main";
    cfg.device_core = &core;
    cfg.bus_plugins = &bus_plugins;
    cfg.enable_dlopen_igh = false;
    cfg.clock = &clk;
    const cord_hal_backend_ops_t* ops = get_real_backend_ops();
    void* ctx = nullptr;
    CHECK(ops->create(&cfg, &ctx) == CORD_OK);
    CHECK(ctx != nullptr);
    if (ctx == nullptr)
        return;
    MockCanTransport* mock = g_mock_can;
    CHECK(mock != nullptr);
    CHECK(std::strcmp(g_mock_can_cfg.bus_name, "canbus") == 0);
    CHECK(std::strcmp(g_mock_can_cfg.ifname, "canbus") == 0);
    CHECK(g_mock_can_cfg.cycle_us == 1000u && g_mock_can_cfg.can_fd == 0u);
    CHECK(ops->start(ctx) == CORD_OK);
    if (mock == nullptr) {
        ops->stop(ctx);
        ops->destroy(ctx);
        return;
    }

    push_mit_feedback(*mock, 0x101u);
    cord_hal_mech_state_t states[1]{};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 1u;
    cord_hal_bus_rx_meta_t meta[1]{};
    bool got_rx = false;
    for (uint32_t i = 0u; i < 300u && !got_rx; ++i) {
        fake.now_ns += 1000000ULL;
        const int32_t rrc = ops->read_all(ctx, &frame, meta, 1u);
        CHECK(rrc == CORD_OK);
        if (rrc == CORD_OK && states[0].q_mech > 0.4 && states[0].q_mech < 0.6)
            got_rx = true;
        else
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(got_rx);
    cord_hal_tx_receipt_t rcpt[1]{};
    CHECK(ops->get_tx_receipts(ctx, rcpt, 1u) == CORD_OK);
    CHECK(rcpt[0].online == 1u && rcpt[0].has_rx == 1u);

    cord_hal_mech_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_MIT;
    cmd.q_des = 0.25;
    cmd.kp = 20.0;
    cmd.kd = 1.0;
    cmd.torque_limit = 30.0;
    cmd.cmd_flags = CORD_JCMD_F_VALID;
    cord_hal_si_cmd_t si{};
    si.actuators = &cmd;
    si.actuator_count = 1u;
    int64_t delta = 0;

    /* 第一拍：使能魔数帧 0xFF..0xFC */
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(wait_until([&] { return mock->sent_count() >= 1u; }));
    CHECK(mock->sent_count() == 1u);
    cord_hal_frame_t sent = mock->sent_frame(0u);
    CHECK(sent.id == 1u && sent.len == 8u && sent.data[7] == CORD_MIT_CAN_CMD_ENABLE);

    /* 第二拍：正常 MIT 控制帧，真实 TX 线程刷出后回执字才推进 actual_sent_mode */
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    bool got_mit_mode = wait_until([&] {
        cord_hal_tx_receipt_t tmp[1]{};
        if (ops->get_tx_receipts(ctx, tmp, 1u) != CORD_OK || tmp[0].actual_sent_mode != CORD_ACT_MODE_MIT)
            return false;
        rcpt[0] = tmp[0];
        return true;
    });
    CHECK(got_mit_mode);
    CHECK(mock->sent_count() >= 2u && rcpt[0].tx_disable_seq == 0u);
    sent = mock->sent_frame(1u);
    CHECK(sent.id == 1u && sent.len == 8u);

    /* 失能：真实 TX 线程刷出后 tx_disable_seq 才 +1 */
    cmd.mode = CORD_ACT_MODE_DISABLE;
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    bool got_disable = wait_until([&] {
        cord_hal_tx_receipt_t tmp[1]{};
        if (ops->get_tx_receipts(ctx, tmp, 1u) != CORD_OK || tmp[0].tx_disable_seq != 1u)
            return false;
        rcpt[0] = tmp[0];
        return true;
    });
    CHECK(got_disable);
    CHECK(rcpt[0].actual_sent_mode == CORD_ACT_MODE_DISABLE);
    const uint32_t sent_before_fail = mock->sent_count();

    /* 断链发送失败：失能帧未刷出，tx_disable_seq 绝不得被伪造推进 */
    mock->set_fail_tx(true);
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(wait_until([&] { return mock->failed_tx() >= 1u; }));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(ops->get_tx_receipts(ctx, rcpt, 1u) == CORD_OK);
    CHECK(rcpt[0].tx_disable_seq == 1u);
    CHECK(mock->sent_count() == sent_before_fail);

    ops->stop(ctx);
    ops->destroy(ctx);
}

void test_nan_encode_publishes_safe_disable_frame() {
    reset_globals();
    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);
    CHECK(cord_actuator_register_all(&core) == CORD_OK);

    LoadedRdt rdt;
    init_rdt_base(rdt);
    rdt.domains[0].bus_names = {"canbus"};
    add_bus(rdt, "canbus", "socketcan", false);
    rdt.devices.push_back(make_device("axis_mit", "rotary_actuator", "canbus", CORD_MIT_CAN_COMPATIBLE));

    FakeClock fake{};
    cord_clock_t clk = make_clock(&fake);
    std::vector<BusPluginEntry> bus_plugins = make_bus_plugins();
    RealBackendConfig cfg{};
    cfg.rdt = &rdt;
    cfg.domain_name = "main";
    cfg.device_core = &core;
    cfg.bus_plugins = &bus_plugins;
    cfg.enable_dlopen_igh = false;
    cfg.clock = &clk;
    const cord_hal_backend_ops_t* ops = get_real_backend_ops();
    void* ctx = nullptr;
    CHECK(ops->create(&cfg, &ctx) == CORD_OK);
    CHECK(ctx != nullptr);
    if (ctx == nullptr)
        return;
    CHECK(ops->start(ctx) == CORD_OK);
    FakeAsyncBus* ab = async_bus(0u);
    CHECK(ab != nullptr);
    FakeDevSim* sim = (ab != nullptr) ? find_dev(ab->devs, 0u) : nullptr;
    CHECK(sim != nullptr);
    if (ab == nullptr || sim == nullptr) {
        ops->stop(ctx);
        ops->destroy(ctx);
        return;
    }

    cord_hal_mech_cmd_t cmd{};
    cmd.mode = CORD_ACT_MODE_MIT;
    cmd.q_des = 0.1;
    cmd.kp = 1.0;
    cmd.kd = 0.1;
    cmd.torque_limit = 30.0;
    cmd.cmd_flags = CORD_JCMD_F_VALID;
    cord_hal_si_cmd_t si{};
    si.actuators = &cmd;
    si.actuator_count = 1u;
    int64_t delta = 0;

    /* 第一拍完成使能 arming */
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(ab->drain_all_tx() == 1u);

    /* NaN 拒帧返回 INVAL，但安全失能帧必须仍发布到真实 DevTxMailbox */
    cmd.q_des = std::numeric_limits<double>::quiet_NaN();
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_ERR_INVAL);
    cord::bus::MailboxEntry entry{};
    uint32_t seq = 0u;
    CHECK(sim->bind.tx_mailbox != nullptr &&
          sim->bind.tx_mailbox->try_read_latest(entry, &seq));
    CHECK(entry.is_disable_frame == 1u);
    CHECK(entry.mode_hint == CORD_ACT_MODE_DISABLE);
    CHECK(entry.frame.len == 8u && entry.frame.id == 1u);
    for (uint32_t i = 0u; i < 7u; ++i)
        CHECK(entry.frame.data[i] == 0xFFu);
    CHECK(entry.frame.data[7] == CORD_MIT_CAN_CMD_DISABLE);

    cord_hal_tx_receipt_t rcpt[1]{};
    CHECK(ops->get_tx_receipts(ctx, rcpt, 1u) == CORD_OK);
    CHECK(rcpt[0].tx_disable_seq == 0u);
    CHECK(ab->drain_all_tx() == 1u);
    CHECK(ops->get_tx_receipts(ctx, rcpt, 1u) == CORD_OK);
    CHECK(rcpt[0].tx_disable_seq == 1u && rcpt[0].actual_sent_mode == CORD_ACT_MODE_DISABLE);

    /* NaN 触发安全失能后必须复位 enable_armed，下一拍有效指令需重新走使能序列 */
    cmd.q_des = 0.2;
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    uint32_t seq2 = 0u;
    CHECK(sim->bind.tx_mailbox->try_read_latest(entry, &seq2) && seq2 > seq);
    CHECK(entry.frame.len == 8u && entry.frame.data[7] == CORD_MIT_CAN_CMD_ENABLE);

    ops->stop(ctx);
    ops->destroy(ctx);
}

void test_fault_clear_two_step_via_real_backend() {
    reset_globals();
    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);
    CHECK(cord_actuator_register_all(&core) == CORD_OK);

    LoadedRdt rdt;
    init_rdt_base(rdt);
    rdt.domains[0].bus_names = {"syncbus"};
    add_bus(rdt, "syncbus", "igh", true);
    rdt.devices.push_back(make_device("axis_cia_0", "rotary_actuator", "syncbus", CORD_CIA402_COMPATIBLE));
    rdt.devices.push_back(make_device("axis_cia_1", "rotary_actuator", "syncbus", CORD_CIA402_COMPATIBLE));

    FakeClock fake{};
    cord_clock_t clk = make_clock(&fake);
    std::vector<BusPluginEntry> bus_plugins = make_bus_plugins();
    RealBackendConfig cfg{};
    cfg.rdt = &rdt;
    cfg.domain_name = "main";
    cfg.device_core = &core;
    cfg.bus_plugins = &bus_plugins;
    cfg.enable_dlopen_igh = false;
    cfg.clock = &clk;
    const cord_hal_backend_ops_t* ops = get_real_backend_ops();
    void* ctx = nullptr;
    CHECK(ops->create(&cfg, &ctx) == CORD_OK);
    CHECK(ctx != nullptr);
    if (ctx == nullptr)
        return;
    CHECK(ops->start(ctx) == CORD_OK);
    FakeSyncBus* sb = sync_bus(0u);
    FakeDevSim* sim0 = (sb != nullptr) ? find_dev(sb->devs, 0u) : nullptr;
    FakeDevSim* sim1 = (sb != nullptr) ? find_dev(sb->devs, 1u) : nullptr;
    CHECK(sb != nullptr && sim0 != nullptr && sim1 != nullptr);
    if (sb == nullptr || sim0 == nullptr || sim1 == nullptr) {
        ops->stop(ctx);
        ops->destroy(ctx);
        return;
    }
    sb->auto_publish_rx = false;

    /* 仅轴 0 进入 CiA-402 FAULT 态，轴 1 保持正常 SwitchOnDisabled */
    const int32_t pos_counts = 524288;
    fake.now_ns += 1000000ULL;
    publish_raw_rx(*sim0, make_cia402_txpdo(0x0008u, 8, pos_counts, fake.now_ns));
    publish_raw_rx(*sim1, make_cia402_txpdo(0x0040u, 8, pos_counts, fake.now_ns));
    cord_hal_mech_state_t states[2]{};
    cord_hal_si_frame_t frame{};
    frame.actuators = states;
    frame.actuator_count = 2u;
    cord_hal_bus_rx_meta_t meta[1]{};
    CHECK(ops->read_all(ctx, &frame, meta, 1u) == CORD_OK);
    CHECK(states[0].fault_code != 0u && states[1].fault_code == 0u);

    /* 从后台线程触发跨线程清错（由 TSan 验证 Release/Acquire 可见性） */
    RealBackend* rb = static_cast<RealBackend*>(ctx);
    std::thread ctrl_thr([rb]() { (void)rb->request_fault_clear(42u); });
    ctrl_thr.join();

    cord_hal_mech_cmd_t cmds[2]{};
    cmds[0].mode = CORD_ACT_MODE_DISABLE;
    cmds[0].cmd_flags = CORD_JCMD_F_VALID;
    cmds[1].mode = CORD_ACT_MODE_DISABLE;
    cmds[1].cmd_flags = CORD_JCMD_F_VALID;
    cord_hal_si_cmd_t si{};
    si.actuators = cmds;
    si.actuator_count = 2u;
    int64_t delta = 0;

    /* 第一拍：轴 0 发 CiA-402 FaultReset 0x0080，健康轴 1 同步 clear_seq 但不发 0x0080 */
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(rd_u16_le_test(sim0->last_tx_frame.data) == 0x0080u);
    CHECK(rd_u16_le_test(sim1->last_tx_frame.data) != 0x0080u);

    /* 硬件在第一拍后立即清除轴 0 故障位（status=0x0040），第二拍仍必须补发 0x0000 完成 0->1->0 上升沿 */
    fake.now_ns += 1000000ULL;
    publish_raw_rx(*sim0, make_cia402_txpdo(0x0040u, 8, pos_counts, fake.now_ns));
    publish_raw_rx(*sim1, make_cia402_txpdo(0x0040u, 8, pos_counts, fake.now_ns));
    CHECK(ops->read_all(ctx, &frame, meta, 1u) == CORD_OK);
    CHECK(states[0].fault_code == 0u);
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(rd_u16_le_test(sim0->last_tx_frame.data) == 0x0000u);

    /* 第三拍：轴 1 事后突发新故障，未发新清错时绝不得消费旧 clear_seq(42) 隐式清错 */
    fake.now_ns += 1000000ULL;
    publish_raw_rx(*sim0, make_cia402_txpdo(0x0040u, 8, pos_counts, fake.now_ns));
    publish_raw_rx(*sim1, make_cia402_txpdo(0x0008u, 8, pos_counts, fake.now_ns));
    CHECK(ops->read_all(ctx, &frame, meta, 1u) == CORD_OK);
    CHECK(states[1].fault_code != 0u);
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(rd_u16_le_test(sim1->last_tx_frame.data) != 0x0080u);

    /* 第四/五/六拍：通过命令位上升沿清轴 1 故障（持续置位 3 拍不得发生 0x0080 乒乓重发） */
    cmds[1].cmd_flags = CORD_JCMD_F_VALID | kRealCmdFlagFaultClear;
    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(rd_u16_le_test(sim1->last_tx_frame.data) == 0x0080u);

    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(rd_u16_le_test(sim1->last_tx_frame.data) == 0x0000u);

    fake.now_ns += 1000000ULL;
    CHECK(ops->write_all(ctx, &si, &delta) == CORD_OK);
    CHECK(rd_u16_le_test(sim1->last_tx_frame.data) != 0x0080u);

    ops->stop(ctx);
    ops->destroy(ctx);
}

void test_can_bus_multi_class_attach_no_id_collision() {
    reset_globals();
    g_mock_can = nullptr;
    g_mock_can_cfg = cord::bus::CanBusConfig{};
    cord_hal_device_core_t core{};
    cord_hal_device_core_init(&core);
    CHECK(cord_actuator_register_all(&core) == CORD_OK);

    LoadedRdt rdt;
    init_rdt_base(rdt);
    rdt.domains[0].bus_names = {"canbus"};
    add_bus(rdt, "canbus", "socketcan", false);
    rdt.devices.push_back(make_device("axis_mit", "rotary_actuator", "canbus", CORD_MIT_CAN_COMPATIBLE));
    rdt.devices.push_back(make_device("imu_0", "imu", "canbus", "fake_imu"));

    FakeClock fake{};
    cord_clock_t clk = make_clock(&fake);
    std::vector<BusPluginEntry> bus_plugins = {{"socketcan", &kMockCanBusOps}};
    std::vector<DriverPluginEntry> drv_plugins = make_driver_plugins();
    RealBackendConfig cfg{};
    cfg.rdt = &rdt;
    cfg.domain_name = "main";
    cfg.device_core = &core;
    cfg.bus_plugins = &bus_plugins;
    cfg.driver_plugins = &drv_plugins;
    cfg.enable_dlopen_igh = false;
    cfg.clock = &clk;
    const cord_hal_backend_ops_t* ops = get_real_backend_ops();
    void* ctx = nullptr;
    CHECK(ops->create(&cfg, &ctx) == CORD_OK);
    CHECK(ctx != nullptr);
    if (ctx != nullptr) {
        CHECK(ops->start(ctx) == CORD_OK);
        ops->stop(ctx);
        ops->destroy(ctx);
    }
}

}  // namespace

int main() {
    test_multibus_closed_loop_and_disable();
    test_async_disconnect_isolated();
    test_quiesce_and_diag_forwarding();
    test_rollback_on_device_create_failure();
    test_igh_dlopen_missing_fail_closed();
    test_master_loop_end_to_end();
    test_builtin_device_core_cia402_and_mit_enable_cycle();
    test_real_can_bus_mit_receipts_and_disconnect();
    test_nan_encode_publishes_safe_disable_frame();
    test_fault_clear_two_step_via_real_backend();
    test_can_bus_multi_class_attach_no_id_collision();
    if (g_fails != 0u) {
        std::fprintf(stderr, "test_real_backend: %u/%u checks failed\n", g_fails, g_checks);
        return 1;
    }
    std::printf("test_real_backend: %u checks passed\n", g_checks);
    return 0;
}
