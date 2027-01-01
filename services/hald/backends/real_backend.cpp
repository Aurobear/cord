/**
 * @file real_backend.cpp
 * @brief 真机硬件后端实现：多总线/驱动工厂装配、lgpl 动态插件加载与零分配 1kHz 热路径。
 *
 * 仅通过冻结纯 C ABI 与 hald 自有插件表装配总线与设备驱动，物理隔离
 * rx_ctx/tx_ctx/ro_shared，并以无锁邮箱交换帧与回执；不承载安全裁决。
 */
#include "real_backend.hpp"

#include "cia402_actuator.h"
#include "mit_can_actuator.h"

#include <cord/error.h>
#include <cord/shm_layout.h>

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <memory>
#include <new>
#include <string>
#include <unistd.h>
#include <utility>
#include <vector>
namespace cord::hald {
namespace {
constexpr uint64_t kOfflineTimeoutNs = 50ULL * 1000000ULL;
constexpr uint32_t kDisableReasonNormal = 0u;
using BusPluginEntryFn = const cord_hal_bus_ops_t* (*)(void);
void log_fail(const std::string& text) {
    std::fprintf(stderr, "cord-hald: RealBackend: %s\n", text.c_str());
}
template <std::size_t N>
void copy_cstr(char (&dst)[N], const std::string& src) noexcept {
    std::memset(dst, 0, N);
    const std::size_t n = (src.size() < N - 1u) ? src.size() : (N - 1u);
    if (n > 0u)
        std::memcpy(dst, src.data(), n);
}
std::string to_lower(std::string text) {
    for (char& ch : text)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return text;
}
bool bus_type_is_ec(const std::string& type) {
    const std::string low = to_lower(type);
    return low == "igh" || low == "ethercat" || low == "ec" || low == "ecat";
}
bool bus_type_is_can_fd(const std::string& type) {
    const std::string low = to_lower(type);
    return low == "canfd" || low == "can_fd" || low == "socketcan_fd";
}
bool bus_type_is_can(const std::string& type) {
    const std::string low = to_lower(type);
    return low == "can" || low == "socketcan" || bus_type_is_can_fd(low);
}
bool bus_type_is_serial(const std::string& type) {
    const std::string low = to_lower(type);
    return low == "serial" || low == "serial_peripheral" || low == "uart" || low == "rs485" ||
           low == "rs232" || low == "half_duplex" || low == "serial_half_duplex" ||
           low == "rs485_half_duplex";
}
bool bus_type_is_half_duplex(const std::string& type) {
    const std::string low = to_lower(type);
    return low == "serial_peripheral" || low == "rs485" || low == "half_duplex" ||
           low == "serial_half_duplex" || low == "rs485_half_duplex";
}
bool bus_kind_matches(const std::string& kind, const std::string& type) {
    const std::string k = to_lower(kind);
    const std::string t = to_lower(type);
    if (k == t)
        return true;
    if (bus_type_is_can(t))
        return k == "can" || k == "socketcan" || k == "canfd" || k == "can_fd" || k == "socketcan_fd";
    if (bus_type_is_serial(t))
        return k == "serial" || k == "serial_peripheral" || k == "posix_serial";
    if (bus_type_is_ec(t))
        return k == "igh" || k == "ethercat" || k == "ec" || k == "ecat";
    return false;
}

uint32_t class_of_device(const RdtDevice& dev) {
    if (dev.cls == "rotary_actuator" || dev.cls == "linear_actuator" || dev.cls == "actuator")
        return CORD_HAL_DEV_CLASS_ACTUATOR;
    if (dev.cls == "imu")
        return CORD_HAL_DEV_CLASS_IMU;
    if (dev.cls == "ft_sensor" || dev.cls == "ft")
        return CORD_HAL_DEV_CLASS_FT;
    if (dev.cls == "hand" || dev.cls == "dexterous_hand")
        return CORD_HAL_DEV_CLASS_HAND;
    if (dev.cls == "peripheral" || dev.cls == "periph" || dev.cls == "io_bank")
        return CORD_HAL_DEV_CLASS_PERIPH;
    return 0u;
}

bool abi_ok(uint32_t abi_version, uint32_t struct_size, uint32_t expected) noexcept {
    return abi_version == CORD_HAL_ABI_VERSION && struct_size == expected;
}

bool driver_ops_ok(uint32_t class_id, const DriverPluginEntry& entry) {
    const cord_hal_drv_base_ops_t* base = entry.base_ops;
    if (base == nullptr ||
        !abi_ok(base->abi_version, base->struct_size, static_cast<uint32_t>(sizeof(*base))) ||
        base->create_pair == nullptr || base->destroy_pair == nullptr) {
        return false;
    }
    switch (class_id) {
    case CORD_HAL_DEV_CLASS_ACTUATOR:
        return entry.actuator_ops != nullptr &&
               abi_ok(entry.actuator_ops->abi_version, entry.actuator_ops->struct_size,
                      static_cast<uint32_t>(sizeof(*entry.actuator_ops))) &&
               entry.actuator_ops->rx_decode != nullptr && entry.actuator_ops->tx_encode != nullptr;
    case CORD_HAL_DEV_CLASS_IMU:
        return entry.imu_ops != nullptr &&
               abi_ok(entry.imu_ops->abi_version, entry.imu_ops->struct_size,
                      static_cast<uint32_t>(sizeof(*entry.imu_ops))) &&
               entry.imu_ops->rx_decode != nullptr;
    case CORD_HAL_DEV_CLASS_FT:
        return entry.ft_ops != nullptr &&
               abi_ok(entry.ft_ops->abi_version, entry.ft_ops->struct_size,
                      static_cast<uint32_t>(sizeof(*entry.ft_ops))) &&
               entry.ft_ops->rx_decode != nullptr;
    case CORD_HAL_DEV_CLASS_HAND:
        return entry.hand_ops != nullptr &&
               abi_ok(entry.hand_ops->abi_version, entry.hand_ops->struct_size,
                      static_cast<uint32_t>(sizeof(*entry.hand_ops))) &&
               entry.hand_ops->rx_decode != nullptr && entry.hand_ops->tx_encode != nullptr;
    case CORD_HAL_DEV_CLASS_PERIPH:
        return entry.periph_ops == nullptr ||
               abi_ok(entry.periph_ops->abi_version, entry.periph_ops->struct_size,
                      static_cast<uint32_t>(sizeof(*entry.periph_ops)));
    default:
        return false;
    }
}

std::string adjacent_igh_plugin_path() {
    char buf[4096]{};
    const ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1u);
    if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf) - 1u) {
        return {};
    }
    buf[n] = '\0';
    const std::string exe(buf);
    const std::size_t slash = exe.find_last_of('/');
    if (slash == std::string::npos) {
        return {};
    }
    const std::string candidate = exe.substr(0u, slash) + "/../lib/cord/plugins/libcord-bus-igh.so";
    char resolved[4096]{};
    if (::realpath(candidate.c_str(), resolved) == nullptr) {
        return {};
    }
    return std::string(resolved);
}

int32_t dlopen_igh_once(const std::string& path, const cord_hal_bus_ops_t** out_ops, void** out_handle) {
    *out_ops = nullptr;
    *out_handle = nullptr;
    void* handle = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (handle == nullptr) {
        const char* reason = dlerror();
        log_fail("无法加载 igh 动态插件: " + path + " (" + (reason != nullptr ? reason : "unknown") + ")");
        return CORD_ERR_NOENT;
    }
    dlerror();
    void* symbol = dlsym(handle, "cord_hal_bus_plugin_entry");
    if (symbol == nullptr) {
        log_fail("igh 插件缺少 cord_hal_bus_plugin_entry 导出符号: " + path);
        (void)dlclose(handle);
        return CORD_ERR_NOENT;
    }
    const BusPluginEntryFn entry_fn = reinterpret_cast<BusPluginEntryFn>(symbol);
    const cord_hal_bus_ops_t* ops = entry_fn();
    if (ops == nullptr) {
        log_fail("igh 插件入口返回空函数表: " + path);
        (void)dlclose(handle);
        return CORD_ERR_NOENT;
    }
    if (!abi_ok(ops->abi_version, ops->struct_size, static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t))) ||
        ops->create == nullptr || ops->destroy == nullptr) {
        log_fail("igh 插件 ABI 校验失败: " + path);
        (void)dlclose(handle);
        return CORD_ERR_ABI_MISMATCH;
    }
    *out_ops = ops;
    *out_handle = handle;
    return CORD_OK;
}

int32_t open_igh_plugin(const std::string& path, const cord_hal_bus_ops_t** out_ops, void** out_handle) {
    /* 显式路径（含 '/'）严格 fail-closed：绝不回退，且保留真实 ABI 错配错误码。 */
    if (!path.empty() && path.find('/') != std::string::npos) {
        return dlopen_igh_once(path, out_ops, out_handle);
    }
    /* 默认裸文件名：优先加载经 realpath 规范化的二进制邻近插件，防止 LD_LIBRARY_PATH 抢先劫持。 */
    const std::string adjacent = adjacent_igh_plugin_path();
    if (!adjacent.empty()) {
        const int32_t arc = dlopen_igh_once(adjacent, out_ops, out_handle);
        if (arc == CORD_OK || arc == CORD_ERR_ABI_MISMATCH) {
            return arc;
        }
    }
    if (!path.empty()) {
        return dlopen_igh_once(path, out_ops, out_handle);
    }
    return CORD_ERR_NOENT;
}

void log_startup_diag(const cord_hal_bus_ops_t* ops, const void* ctx, const std::string& bus_name,
                      const char* phase, int32_t rc) {
    if (ops == nullptr || ops->collect_startup_diag == nullptr || ctx == nullptr) {
        return;
    }
    char diag[512]{};
    if (ops->collect_startup_diag(ctx, diag, static_cast<uint32_t>(sizeof(diag))) == CORD_OK && diag[0] != '\0') {
        log_fail("总线 " + std::string(phase) + " 诊断: bus=" + bus_name + " rc=" + std::to_string(rc) +
                 " diag=" + diag);
    }
}

struct DevicePlan {
    const RdtDevice* device = nullptr;
    std::string bus_name;
    uint32_t bus_index = 0u;
    uint32_t class_id = 0u;
    uint32_t class_slot = 0u;
    uint32_t direction = 1u;
    uint32_t joint_type = 0u;
    uint32_t safety_critical = 1u;
    uint32_t enable_confirm_timeout_ms = 200u;
};

uint32_t parse_bus_kind_enum(const std::string& type) {
    const std::string low = to_lower(type);
    if (bus_type_is_ec(low))
        return CORD_HAL_BUS_KIND_ETHERCAT;
    if (low == "canfd" || low == "can_fd" || low == "socketcan_fd")
        return CORD_HAL_BUS_KIND_CANFD;
    if (low == "can" || low == "socketcan")
        return CORD_HAL_BUS_KIND_CAN;
    if (low == "serial" || low == "serial_peripheral" || low == "uart" || low == "rs485" || low == "rs232" ||
        low == "half_duplex" || low == "serial_half_duplex" || low == "rs485_half_duplex")
        return CORD_HAL_BUS_KIND_SERIAL;
    if (low == "mock")
        return CORD_HAL_BUS_KIND_MOCK;
    return CORD_HAL_BUS_KIND_NONE;
}

bool rx_flags_committed(uint32_t rx_flags) noexcept {
    return ((rx_flags & CORD_RX_F_INCOMPLETE) == 0u) || ((rx_flags & CORD_RX_F_COMMIT) != 0u);
}

}  // namespace

uint64_t RealBackend::now_ns() const {
    if (clock_ != nullptr && clock_->now_mono_ns != nullptr)
        return clock_->now_mono_ns(clock_->ctx);
    return cord_now_mono_ns();
}

int32_t RealBackend::build_buses(const std::vector<std::string>& bus_names, uint32_t domain_id,
                                 uint32_t domain_cycle_us) {
    for (const std::string& bus_name : bus_names) {
        const RdtBus* rdt_bus = nullptr;
        for (const RdtBus& cand : rdt_.buses) {
            if (cand.name == bus_name) {
                rdt_bus = &cand;
                break;
            }
        }
        const std::string bus_type = (rdt_bus != nullptr) ? rdt_bus->type : std::string("unknown");
        uint32_t cycle_us =
            (rdt_bus != nullptr && rdt_bus->cycle_us != 0u) ? rdt_bus->cycle_us : domain_cycle_us;
        if (cycle_us == 0u)
            cycle_us = 1000u;
        const bool dc_enabled = (rdt_bus != nullptr) && rdt_bus->dc_enabled;
        const cord_hal_bus_ops_t* ops = nullptr;
        void* dl_handle = nullptr;
        if (device_core_ != nullptr) {
            const uint32_t bk = parse_bus_kind_enum(bus_type);
            const cord_hal_bus_type_desc_t* bdesc = cord_hal_find_bus_type(device_core_, bk);
            if (bdesc == nullptr)
                bdesc = cord_hal_find_bus_type_by_name(device_core_, bus_type.c_str());
            if (bdesc != nullptr)
                ops = bdesc->ops;
        }
        if (ops == nullptr) {
            for (const BusPluginEntry& entry : bus_plugins_) {
                if (entry.ops != nullptr && bus_kind_matches(entry.kind, bus_type)) {
                    ops = entry.ops;
                    break;
                }
            }
        }
        if (ops == nullptr) {
            if (bus_type_is_ec(bus_type) && enable_dlopen_igh_) {
                const int32_t drc = open_igh_plugin(igh_plugin_path_, &ops, &dl_handle);
                if (drc != CORD_OK)
                    return drc;
            } else {
                log_fail("未找到匹配总线插件: bus=" + bus_name + " type=" + bus_type);
                return CORD_ERR_NOENT;
            }
        }
        if (!abi_ok(ops->abi_version, ops->struct_size, static_cast<uint32_t>(sizeof(cord_hal_bus_ops_t))) ||
            ops->create == nullptr || ops->destroy == nullptr) {
            log_fail("总线插件 ABI 校验失败: bus=" + bus_name);
            if (dl_handle != nullptr)
                (void)dlclose(dl_handle);
            return CORD_ERR_ABI_MISMATCH;
        }
        auto bus = std::make_unique<RealBusRuntime>();
        bus->name = bus_name;
        bus->type = bus_type;
        bus->cycle_us = cycle_us;
        bus->domain_id = domain_id;
        bus->dc_enabled = dc_enabled;
        bus->ops = ops;
        bus->dl_handle = dl_handle;
        bus->is_sync = bus_type_is_ec(bus_type) || (ops->cycle_rx != nullptr && ops->cycle_tx != nullptr);
        void* bus_ctx = nullptr;
        int32_t rc = CORD_OK;
        if (bus_type_is_ec(bus_type)) {
            cord::bus::EcBusConfig ec_cfg{};
            cord::bus::copy_cstr(ec_cfg.bus_name, bus_name.c_str());
            ec_cfg.cycle_us = cycle_us;
            ec_cfg.dc_enabled = dc_enabled ? 1u : 0u;
            rc = ops->create(&ec_cfg, &bus_ctx);
        } else if (bus_type_is_can(bus_type)) {
            cord::bus::CanBusConfig can_cfg{};
            cord::bus::copy_cstr(can_cfg.bus_name, bus_name.c_str());
            cord::bus::copy_cstr(can_cfg.ifname, bus_name.c_str());
            can_cfg.cycle_us = cycle_us;
            can_cfg.can_fd = bus_type_is_can_fd(bus_type) ? 1u : 0u;
            rc = ops->create(&can_cfg, &bus_ctx);
        } else if (bus_type_is_serial(bus_type)) {
            cord::bus::SerialBusConfig serial_cfg{};
            cord::bus::copy_cstr(serial_cfg.bus_name, bus_name.c_str());
            cord::bus::copy_cstr(serial_cfg.device_path, bus_name.c_str());
            serial_cfg.duplex_mode = bus_type_is_half_duplex(bus_type) ? cord::bus::SerialDuplexMode::kHalfDuplex
                                                                       : cord::bus::SerialDuplexMode::kFullDuplex;
            serial_cfg.cycle_us = cycle_us;
            rc = ops->create(&serial_cfg, &bus_ctx);
        } else {
            log_fail("不支持的总线类型: bus=" + bus_name + " type=" + bus_type);
            if (dl_handle != nullptr)
                (void)dlclose(dl_handle);
            return CORD_ERR_UNSUPPORTED;
        }
        if (rc != CORD_OK || bus_ctx == nullptr) {
            log_fail("总线 create 失败: bus=" + bus_name + " rc=" + std::to_string(rc));
            log_startup_diag(ops, bus_ctx, bus_name, "create", rc);
            if (bus_ctx != nullptr && ops->destroy != nullptr)
                ops->destroy(bus_ctx);
            if (dl_handle != nullptr)
                (void)dlclose(dl_handle);
            return (rc != CORD_OK) ? rc : CORD_ERR_IO;
        }
        bus->ctx = bus_ctx;
        if (primary_sync_bus_ < 0 && bus->is_sync)
            primary_sync_bus_ = static_cast<int32_t>(buses_.size());
        buses_.push_back(std::move(bus));
    }
    return CORD_OK;
}

int32_t RealBackend::build_devices(const std::vector<AxisSpec>& specs,
                                   const std::vector<std::string>& bus_names) {
    std::vector<DevicePlan> plans;
    std::vector<std::string> axis_names;
    axis_names.reserve(specs.size());
    uint32_t slot = 0u;
    for (const AxisSpec& spec : specs) {
        const RdtDevice* rdt_dev = nullptr;
        for (const RdtDevice& cand : rdt_.devices) {
            if (cand.name == spec.device_name) {
                rdt_dev = &cand;
                break;
            }
        }
        if (rdt_dev == nullptr) {
            log_fail("RDT 执行器设备缺失: " + spec.device_name);
            return CORD_ERR_NOENT;
        }
        DevicePlan plan;
        plan.device = rdt_dev;
        plan.bus_name = spec.bus_name.empty() ? bus_names[0] : spec.bus_name;
        plan.class_id = CORD_HAL_DEV_CLASS_ACTUATOR;
        plan.class_slot = slot++;
        plan.direction = (rdt_dev->direction < 0) ? static_cast<uint32_t>(-1) : 1u;
        plan.joint_type = parse_joint_type(rdt_dev->joint_type);
        plan.safety_critical = rdt_dev->safety_critical ? 1u : 0u;
        plan.enable_confirm_timeout_ms = rdt_dev->enable_confirm_timeout_ms;
        plans.push_back(plan);
        axis_names.push_back(rdt_dev->name);
    }
    actuator_count_ = slot;
    uint32_t imu_slot = 0u;
    uint32_t ft_slot = 0u;
    uint32_t hand_slot = 0u;
    for (const RdtDevice& rdt_dev : rdt_.devices) {
        if (!rdt_dev.domain.empty() && rdt_dev.domain != domain_name_)
            continue;
        bool is_axis = false;
        for (const std::string& axis_name : axis_names) {
            if (axis_name == rdt_dev.name) {
                is_axis = true;
                break;
            }
        }
        if (is_axis)
            continue;
        const uint32_t class_id = class_of_device(rdt_dev);
        if (class_id == 0u)
            continue;
        DevicePlan plan;
        plan.device = &rdt_dev;
        plan.bus_name = rdt_dev.bus.empty() ? bus_names[0] : rdt_dev.bus;
        plan.class_id = class_id;
        plan.direction = (rdt_dev.direction < 0) ? static_cast<uint32_t>(-1) : 1u;
        plan.joint_type = parse_joint_type(rdt_dev.joint_type);
        plan.safety_critical = rdt_dev.safety_critical ? 1u : 0u;
        plan.enable_confirm_timeout_ms = rdt_dev.enable_confirm_timeout_ms;
        if (class_id == CORD_HAL_DEV_CLASS_IMU)
            plan.class_slot = imu_slot++;
        else if (class_id == CORD_HAL_DEV_CLASS_FT)
            plan.class_slot = ft_slot++;
        else if (class_id == CORD_HAL_DEV_CLASS_HAND)
            plan.class_slot = hand_slot++;
        else
            plan.class_slot = 0u;
        plans.push_back(plan);
    }
    imu_count_ = imu_slot;
    ft_count_ = ft_slot;
    hand_count_ = hand_slot;

    devices_.reserve(plans.size());
    tx_frame_pool_.assign(plans.size() * static_cast<std::size_t>(kRealMaxTxFramesPerDevice),
                          cord_hal_frame_t{});
    for (DevicePlan& plan : plans) {
        uint32_t bus_index = 0u;
        bool bus_found = false;
        for (std::size_t bi = 0u; bi < buses_.size(); ++bi) {
            if (buses_[bi]->name == plan.bus_name) {
                bus_index = static_cast<uint32_t>(bi);
                bus_found = true;
                break;
            }
        }
        if (!bus_found) {
            log_fail("设备引用了不存在的总线: device=" + plan.device->name + " bus=" + plan.bus_name);
            return CORD_ERR_NOENT;
        }
        plan.bus_index = bus_index;
        cord_hal_dev_spec_t dev_spec{};
        dev_spec.bus_kind = parse_bus_kind_enum(buses_[plan.bus_index]->type);
        if (dev_spec.bus_kind == CORD_HAL_BUS_KIND_NONE) {
            dev_spec.bus_kind = CORD_HAL_BUS_KIND_MOCK;
        }
        dev_spec.device_class = plan.class_id;
        dev_spec.name = plan.device->name.c_str();
        dev_spec.compatible = plan.device->compatible.c_str();
        dev_spec.driver_override = nullptr;

        auto rt = std::make_unique<RealDeviceRuntime>();
        rt->bus_name = plan.bus_name;
        const uint32_t dev_index = static_cast<uint32_t>(devices_.size());
        rt->frame_offset = dev_index * kRealMaxTxFramesPerDevice;
        const int32_t init_rc =
            cord_hal_device_init(&rt->dev, &dev_spec, dev_index, plan.bus_index, plan.class_slot);
        if (init_rc != CORD_OK) {
            log_fail("通用设备对象初始化失败: device=" + plan.device->name +
                     " rc=" + std::to_string(init_rc));
            return init_rc;
        }

        bool bound = false;
        if (device_core_ != nullptr) {
            const int32_t mrc = cord_hal_device_match_and_bind(device_core_, &rt->dev, &dev_spec);
            if (mrc == CORD_OK) {
                bound = true;
            } else if (mrc == CORD_ERR_INVAL) {
                log_fail("DeviceCore 拦截跨总线/跨设备类错配: device=" + plan.device->name +
                         " compatible=" + plan.device->compatible +
                         " bus=" + buses_[plan.bus_index]->type);
                return CORD_ERR_INVAL;
            } else if (mrc == CORD_ERR_ABI_MISMATCH) {
                log_fail("驱动描述符 ABI 校验失败: device=" + plan.device->name);
                return CORD_ERR_ABI_MISMATCH;
            }
        }
        if (!bound) {
            const DriverPluginEntry* selected = nullptr;
            for (const DriverPluginEntry& entry : driver_plugins_) {
                if (entry.compatible == plan.device->compatible && entry.device_class == plan.class_id) {
                    selected = &entry;
                    break;
                }
            }
            if (selected == nullptr || selected->base_ops == nullptr) {
                log_fail("未找到匹配驱动插件: device=" + plan.device->name +
                         " compatible=" + plan.device->compatible + " class=" + std::to_string(plan.class_id));
                return CORD_ERR_NOENT;
            }
            if (!driver_ops_ok(plan.class_id, *selected)) {
                log_fail("驱动子表 ABI 校验失败: compatible=" + selected->compatible);
                return CORD_ERR_ABI_MISMATCH;
            }
            const void* class_ops = nullptr;
            switch (plan.class_id) {
            case CORD_HAL_DEV_CLASS_ACTUATOR:
                class_ops = selected->actuator_ops;
                break;
            case CORD_HAL_DEV_CLASS_IMU:
                class_ops = selected->imu_ops;
                break;
            case CORD_HAL_DEV_CLASS_FT:
                class_ops = selected->ft_ops;
                break;
            case CORD_HAL_DEV_CLASS_HAND:
                class_ops = selected->hand_ops;
                break;
            case CORD_HAL_DEV_CLASS_PERIPH:
                class_ops = selected->periph_ops;
                break;
            default:
                break;
            }
            const int32_t brc =
                cord_hal_device_bind_ops(&rt->dev, selected->base_ops, class_ops, nullptr);
            if (brc != CORD_OK) {
                log_fail("驱动子表绑定失败: device=" + plan.device->name + " rc=" + std::to_string(brc));
                return brc;
            }
        }

        /* 两条绑定路径汇合后统一校验必需热路径回调，杜绝空指针解引用 */
        bool hot_ops_ok = true;
        switch (rt->dev.device_class) {
        case CORD_HAL_DEV_CLASS_ACTUATOR:
            hot_ops_ok = (rt->dev.actuator_ops != nullptr &&
                          rt->dev.actuator_ops->rx_decode != nullptr &&
                          rt->dev.actuator_ops->tx_encode != nullptr);
            break;
        case CORD_HAL_DEV_CLASS_IMU:
            hot_ops_ok = (rt->dev.imu_ops != nullptr && rt->dev.imu_ops->rx_decode != nullptr);
            break;
        case CORD_HAL_DEV_CLASS_FT:
            hot_ops_ok = (rt->dev.ft_ops != nullptr && rt->dev.ft_ops->rx_decode != nullptr);
            break;
        case CORD_HAL_DEV_CLASS_HAND:
            hot_ops_ok = (rt->dev.hand_ops != nullptr &&
                          rt->dev.hand_ops->rx_decode != nullptr &&
                          rt->dev.hand_ops->tx_encode != nullptr);
            break;
        case CORD_HAL_DEV_CLASS_PERIPH:
            hot_ops_ok = true;
            break;
        default:
            hot_ops_ok = false;
            break;
        }
        if (!hot_ops_ok) {
            log_fail("驱动缺少必需热路径回调: device=" + plan.device->name +
                     " compatible=" + plan.device->compatible);
            return CORD_ERR_ABI_MISMATCH;
        }

        RealBusRuntime& bus = *buses_[plan.bus_index];
        const cord_hal_bus_type_desc_t* bus_desc =
            (device_core_ != nullptr) ? cord_hal_find_bus_type(device_core_, rt->dev.bus_kind) : nullptr;
        (void)cord_hal_device_attach_bus(&rt->dev, bus_desc, bus.ctx);

        const cord_hal_drv_base_ops_t* base_ops = rt->dev.base_ops;
        RealDeviceConfig dev_cfg;
        dev_cfg.device_class = plan.class_id;
        dev_cfg.device_index = rt->dev.device_index;
        dev_cfg.class_slot = plan.class_slot;
        dev_cfg.domain_id = bus.domain_id;
        dev_cfg.bus_index = plan.bus_index;
        dev_cfg.direction = plan.direction;
        dev_cfg.joint_type = plan.joint_type;
        dev_cfg.safety_critical = plan.safety_critical;
        dev_cfg.enable_confirm_timeout_ms = plan.enable_confirm_timeout_ms;
        dev_cfg.driver_data = rt->dev.driver_data;
        copy_cstr(dev_cfg.device_name, plan.device->name);
        copy_cstr(dev_cfg.compatible, plan.device->compatible);
        copy_cstr(dev_cfg.bus_name, rt->bus_name);

        int32_t crc = CORD_ERR_INVAL;
        if (base_ops == cord_drv_cia402_base_ops()) {
            cord_cia402_cfg_t cia_cfg{};
            cord_cia402_cfg_defaults(&cia_cfg);
            cia_cfg.device_id = rt->dev.device_index;
            cia_cfg.node_id = static_cast<uint16_t>(plan.class_slot + 1u);
            if (plan.enable_confirm_timeout_ms != 0u)
                cia_cfg.default_enable_grace_ms = plan.enable_confirm_timeout_ms;
            if (plan.device->has_effort_limit && plan.device->effort_limit > 0.0)
                cia_cfg.rated_torque_nm = plan.device->effort_limit;
            crc = cord_hal_device_probe(&rt->dev, &cia_cfg);
        } else if (base_ops == cord_drv_mit_can_base_ops()) {
            cord_mit_can_cfg_t mit_cfg{};
            cord_mit_can_cfg_defaults(&mit_cfg);
            mit_cfg.can_id = plan.class_slot + 1u;
            mit_cfg.feedback_id = 0x101u + plan.class_slot;
            if (plan.enable_confirm_timeout_ms != 0u)
                mit_cfg.default_enable_grace_ms = plan.enable_confirm_timeout_ms;
            if (plan.device->has_effort_limit && plan.device->effort_limit > 0.0) {
                mit_cfg.t_min = -plan.device->effort_limit;
                mit_cfg.t_max = plan.device->effort_limit;
            }
            crc = cord_hal_device_probe(&rt->dev, &mit_cfg);
        } else {
            crc = cord_hal_device_probe(&rt->dev, &dev_cfg);
        }
        if (crc != CORD_OK) {
            log_fail("驱动 probe/create_pair 失败: device=" + std::string(rt->dev.name) +
                     " rc=" + std::to_string(crc));
            return (crc != CORD_OK) ? crc : CORD_ERR_IO;
        }
        if (rt->dev.rx_ctx == nullptr || rt->dev.tx_ctx == nullptr || rt->dev.rx_ctx == rt->dev.tx_ctx) {
            log_fail("驱动 create_pair 未返回物理分离的 rx_ctx/tx_ctx: device=" + std::string(rt->dev.name));
            cord_hal_device_destroy(&rt->dev);
            return CORD_ERR_INVAL;
        }
        if (bus.ops == nullptr || bus.ops->attach == nullptr) {
            log_fail("总线不支持 attach: bus=" + bus.name);
            cord_hal_device_destroy(&rt->dev);
            return CORD_ERR_UNSUPPORTED;
        }
        rt->bind = cord::bus::BusDeviceBind{};
        rt->bind.struct_size = static_cast<uint32_t>(sizeof(cord::bus::BusDeviceBind));
        rt->bind.device_index = rt->dev.device_index;
        if (plan.class_id == CORD_HAL_DEV_CLASS_ACTUATOR) {
            rt->bind.can_tx_id = plan.class_slot + 1u;
            rt->bind.can_rx_id = 0x101u + plan.class_slot;
        } else {
            rt->bind.can_tx_id = 0x200u + (plan.class_id << 5u) + rt->dev.device_index;
            rt->bind.can_rx_id = 0x300u + (plan.class_id << 5u) + rt->dev.device_index;
        }
        rt->bind.can_rx_mask = 0xFFFFFFFFu;
        rt->bind.rx_mailbox = &rt->rx_mailbox;
        rt->bind.tx_mailbox = &rt->tx_mailbox;
        rt->bind.actual_sent_mode_out = &rt->bus_actual_sent_mode;
        rt->bind.tx_disable_seq_out = &rt->bus_tx_disable_seq;
        rt->bind.rx_seq_out = &rt->bus_rx_seq;
        const int32_t arc = bus.ops->attach(bus.ctx, &rt->bind);
        if (arc != CORD_OK) {
            log_fail("总线 attach 失败: bus=" + bus.name + " device=" + std::string(rt->dev.name) +
                     " rc=" + std::to_string(arc));
            cord_hal_device_destroy(&rt->dev);
            return (arc != CORD_OK) ? arc : CORD_ERR_IO;
        }
        devices_.push_back(std::move(rt));
    }
    actuator_devs_.assign(actuator_count_, nullptr);
    hand_devs_.assign(hand_count_, nullptr);
    for (std::unique_ptr<RealDeviceRuntime>& rt : devices_) {
        if (rt->dev.device_class == CORD_HAL_DEV_CLASS_ACTUATOR &&
            rt->dev.class_slot < actuator_devs_.size())
            actuator_devs_[rt->dev.class_slot] = rt.get();
        else if (rt->dev.device_class == CORD_HAL_DEV_CLASS_HAND &&
                 rt->dev.class_slot < hand_devs_.size())
            hand_devs_[rt->dev.class_slot] = rt.get();
    }
    return CORD_OK;
}

int32_t RealBackend::configure_and_bind() {
    for (std::size_t bi = 0u; bi < buses_.size(); ++bi) {
        RealBusRuntime& bus = *buses_[bi];
        bus.pdo_map = cord_hal_pdo_map_t{};
        if (bus.ops->configure != nullptr) {
            cord_hal_pdo_map_t map{};
            map.struct_size = static_cast<uint32_t>(sizeof(cord_hal_pdo_map_t));
            const int32_t crc = bus.ops->configure(bus.ctx, &map);
            if (crc == CORD_OK)
                bus.pdo_map = map;
            else if (crc != CORD_ERR_UNSUPPORTED) {
                log_fail("总线 configure 失败: bus=" + bus.name + " rc=" + std::to_string(crc));
                log_startup_diag(bus.ops, bus.ctx, bus.name, "configure", crc);
                return crc;
            }
        }
        const bool has_pdo = (bus.pdo_map.entry_count > 0u) || (bus.pdo_map.entries != nullptr);
        if (!bus.is_sync || !has_pdo)
            continue;
        for (std::unique_ptr<RealDeviceRuntime>& rt : devices_) {
            if (rt->dev.bus_index != static_cast<uint32_t>(bi))
                continue;
            const int32_t brc = cord_hal_device_bind_pdo(&rt->dev, &bus.pdo_map);
            if (brc != CORD_OK) {
                log_fail("驱动 bind_pdo 失败: device=" + std::string(rt->dev.name) +
                         " rc=" + std::to_string(brc));
                return brc;
            }
        }
    }
    return CORD_OK;
}

int32_t RealBackend::init(const RealBackendConfig& cfg) {
    if (initialized_)
        destroy_all();
    if (cfg.rdt == nullptr || cfg.domain_name.empty()) {
        log_fail("RealBackend 配置缺少 rdt 或 domain_name");
        return CORD_ERR_INVAL;
    }
    rdt_ = *cfg.rdt;
    domain_name_ = cfg.domain_name;
    clock_ = cfg.clock;
    device_core_ = cfg.device_core;
    igh_plugin_path_ = cfg.igh_plugin_path;
    enable_dlopen_igh_ = cfg.enable_dlopen_igh;
    bus_plugins_.clear();
    driver_plugins_.clear();
    if (cfg.bus_plugins != nullptr)
        bus_plugins_ = *cfg.bus_plugins;
    if (cfg.driver_plugins != nullptr)
        driver_plugins_ = *cfg.driver_plugins;
    const RdtDomain* dom = find_domain(rdt_, domain_name_);
    if (dom == nullptr) {
        log_fail("RDT 中未找到 Domain: " + domain_name_);
        return CORD_ERR_NOENT;
    }
    LoadedCalibration dummy_calib;
    std::vector<AxisSpec> specs;
    std::vector<std::string> bus_names;
    std::string error_text;
    const int32_t ax_rc = build_domain_axes(rdt_, domain_name_, dummy_calib, specs, &bus_names, &error_text);
    if (ax_rc != CORD_OK && ax_rc != CORD_ERR_NOENT) {
        log_fail("解析域内轴规格失败: " + error_text);
        return ax_rc;
    }
    if (bus_names.empty()) {
        bus_names = dom->bus_names;
        if (bus_names.empty()) {
            for (const RdtBus& rdt_bus : rdt_.buses)
                if (rdt_bus.domain == domain_name_)
                    bus_names.push_back(rdt_bus.name);
        }
        if (bus_names.empty())
            bus_names.push_back("main");
    }
    const uint32_t domain_cycle_us = (dom->cycle_us == 0u) ? 1000u : dom->cycle_us;
    int32_t rc = build_buses(bus_names, dom->domain_id, domain_cycle_us);
    if (rc == CORD_OK)
        rc = build_devices(specs, bus_names);
    if (rc == CORD_OK) {
        /* 静态依赖拓扑校验：bus(supplier) -> device(consumer) 必须无环 */
        const uint32_t bus_n = static_cast<uint32_t>(buses_.size());
        const uint32_t dev_n = static_cast<uint32_t>(devices_.size());
        const uint32_t total_nodes = bus_n + dev_n;
        if (total_nodes > 0u && total_nodes <= CORD_HAL_MAX_TOPO_NODES) {
            std::vector<cord_hal_dep_edge_t> edges;
            edges.reserve(dev_n);
            for (uint32_t i = 0u; i < dev_n; ++i) {
                edges.push_back(cord_hal_dep_edge_t{devices_[i]->dev.bus_index, bus_n + i});
            }
            std::vector<uint32_t> topo_order(total_nodes, 0u);
            rc = cord_hal_topo_sort(total_nodes, edges.data(), static_cast<uint32_t>(edges.size()),
                                    topo_order.data());
        }
    }
    if (rc == CORD_OK)
        rc = configure_and_bind();
    if (rc != CORD_OK) {
        destroy_all();
        return rc;
    }
    initialized_ = true;
    return CORD_OK;
}

void RealBackend::stop() {
    for (std::size_t i = devices_.size(); i > 0u; --i) {
        RealDeviceRuntime& rt = *devices_[i - 1u];
        (void)cord_hal_device_stop(&rt.dev);
        rt.enable_armed = false;
        rt.init_steps_sent = 0u;
        rt.fault_clear_steps_remaining = 0u;
        rt.prev_cmd_fault_clear_flag = false;
        rt.rx_hint = cord_hal_rx_hint_t{};
        rt.receipt.online = 0u;
        rt.receipt.has_rx = 0u;
    }
    for (std::size_t i = buses_.size(); i > 0u; --i) {
        RealBusRuntime& bus = *buses_[i - 1u];
        if (bus.started) {
            if (bus.ops != nullptr && bus.ops->stop != nullptr && bus.ctx != nullptr)
                bus.ops->stop(bus.ctx);
            bus.started = false;
        }
    }
    started_ = false;
}

void RealBackend::destroy_all() {
    if (started_ || !buses_.empty())
        stop();
    /* 1. 先逆序销毁驱动双上下文（保留 RealDeviceRuntime 邮箱与回执内存存活） */
    for (std::size_t i = devices_.size(); i > 0u; --i) {
        cord_hal_device_destroy(&devices_[i - 1u]->dev);
    }
    /* 2. 再逆序销毁总线上下文与动态插件句柄（此时已绑定邮箱指针仍有效，杜绝 UAF） */
    for (std::size_t i = buses_.size(); i > 0u; --i) {
        RealBusRuntime& bus = *buses_[i - 1u];
        if (bus.ctx != nullptr && bus.ops != nullptr && bus.ops->destroy != nullptr)
            bus.ops->destroy(bus.ctx);
        bus.ctx = nullptr;
        if (bus.dl_handle != nullptr) {
            (void)dlclose(bus.dl_handle);
            bus.dl_handle = nullptr;
        }
    }
    /* 3. 最后释放容器与帧池 */
    devices_.clear();
    actuator_devs_.clear();
    hand_devs_.clear();
    tx_frame_pool_.clear();
    buses_.clear();
    actuator_count_ = 0u;
    imu_count_ = 0u;
    ft_count_ = 0u;
    hand_count_ = 0u;
    primary_sync_bus_ = -1;
    __atomic_store_n(&fault_clear_req_seq_, 0u, __ATOMIC_RELEASE);
    initialized_ = false;
    started_ = false;
}

int32_t RealBackend::start() {
    if (!initialized_)
        return CORD_ERR_INVAL;
    for (std::size_t i = 0u; i < buses_.size(); ++i) {
        RealBusRuntime& bus = *buses_[i];
        if (bus.ops != nullptr && bus.ops->start != nullptr) {
            const int32_t rc = bus.ops->start(bus.ctx);
            if (rc != CORD_OK) {
                log_fail("总线 start 失败: bus=" + bus.name + " rc=" + std::to_string(rc));
                log_startup_diag(bus.ops, bus.ctx, bus.name, "start", rc);
                for (std::size_t j = i; j > 0u; --j) {
                    RealBusRuntime& started_bus = *buses_[j - 1u];
                    if (started_bus.started && started_bus.ops != nullptr && started_bus.ops->stop != nullptr)
                        started_bus.ops->stop(started_bus.ctx);
                    started_bus.started = false;
                }
                return rc;
            }
        }
        bus.started = true;
    }
    for (std::size_t i = 0u; i < devices_.size(); ++i) {
        const int32_t drc = cord_hal_device_start(&devices_[i]->dev);
        if (drc != CORD_OK) {
            log_fail("设备 start 失败: device=" + std::string(devices_[i]->dev.name) +
                     " rc=" + std::to_string(drc));
            for (std::size_t j = i; j > 0u; --j) {
                (void)cord_hal_device_stop(&devices_[j - 1u]->dev);
            }
            for (std::size_t bi = buses_.size(); bi > 0u; --bi) {
                RealBusRuntime& started_bus = *buses_[bi - 1u];
                if (started_bus.started && started_bus.ops != nullptr && started_bus.ops->stop != nullptr)
                    started_bus.ops->stop(started_bus.ctx);
                started_bus.started = false;
            }
            return drc;
        }
    }
    started_ = true;
    return CORD_OK;
}

int32_t RealBackend::read_all(cord_hal_si_frame_t* out_frame, cord_hal_bus_rx_meta_t* out_bus_meta,
                              uint32_t bus_count) {
    if (!initialized_ || out_frame == nullptr)
        return CORD_ERR_INVAL;
    const uint64_t now = now_ns();
    if (out_bus_meta != nullptr && bus_count > 0u)
        std::memset(out_bus_meta, 0, sizeof(cord_hal_bus_rx_meta_t) * static_cast<std::size_t>(bus_count));
    for (std::size_t bi = 0u; bi < buses_.size(); ++bi) {
        RealBusRuntime& bus = *buses_[bi];
        cord_hal_bus_rx_meta_t meta{};
        bool link_up = true;
        if (bus.ops != nullptr && bus.ops->cycle_rx != nullptr) {
            const int32_t rc = bus.ops->cycle_rx(bus.ctx, &meta);
            if (rc == CORD_OK) {
                if (meta.stamp_mono_ns == 0u)
                    meta.stamp_mono_ns = now;
                bus.last_hb = meta.bus_heartbeat;
            } else {
                meta = cord_hal_bus_rx_meta_t{};
                meta.stamp_mono_ns = now;
                meta.wkc_expected = 1u;
                meta.wkc_actual = 0u;
                meta.bus_heartbeat = bus.last_hb;
                meta.flags = 1u;
                link_up = false;
            }
        } else {
            cord_hal_bus_diag_t diag{};
            bool got_diag = false;
            if (bus.ops != nullptr && bus.ops->get_diag != nullptr)
                got_diag = (bus.ops->get_diag(bus.ctx, &diag) == CORD_OK);
            meta.stamp_mono_ns = now;
            if (got_diag) {
                meta.bus_heartbeat = diag.bus_heartbeat;
                const bool bad = diag.bus_state == CORD_HAL_BUS_STATE_BUS_OFF ||
                                 diag.bus_state == CORD_HAL_BUS_STATE_STOPPED;
                meta.flags = bad ? 1u : 0u;
                link_up = !bad;
                bus.last_hb = diag.bus_heartbeat;
            } else {
                ++bus.fallback_hb;
                meta.bus_heartbeat = bus.fallback_hb;
            }
        }
        bus.link_up = link_up;
        if (out_bus_meta != nullptr && bi < static_cast<std::size_t>(bus_count))
            out_bus_meta[bi] = meta;
    }
    const uint32_t act_cap = (out_frame->actuators != nullptr) ? out_frame->actuator_count : 0u;
    const uint32_t imu_cap = (out_frame->imus != nullptr) ? out_frame->imu_count : 0u;
    const uint32_t ft_cap = (out_frame->ft_sensors != nullptr) ? out_frame->ft_count : 0u;
    const uint32_t hand_cap = (out_frame->hands != nullptr) ? out_frame->hand_count : 0u;
    for (std::unique_ptr<RealDeviceRuntime>& rt_ptr : devices_) {
        RealDeviceRuntime& rt = *rt_ptr;
        cord_hal_device_t& dev = rt.dev;
        const RealBusRuntime& bus = *buses_[dev.bus_index];
        cord_hal_frame_t rx_frame{};
        uint32_t rx_flags_mailbox = 0u;
        uint32_t seq = 0u;
        if (bus.link_up &&
            rt.rx_mailbox.try_read_latest(rx_frame, &seq, &rx_flags_mailbox) && seq != rt.last_mailbox_seq) {
            rt.last_mailbox_seq = seq;
            const bool commit =
                ((rx_flags_mailbox & CORD_RX_F_INCOMPLETE) == 0u) ||
                ((rx_flags_mailbox & CORD_RX_F_COMMIT) != 0u);
            bool decoded = false;
            if (commit) {
                switch (dev.device_class) {
                case CORD_HAL_DEV_CLASS_ACTUATOR: {
                    cord_hal_mech_state_t state{};
                    uint32_t rx_flags = 0u;
                    if (dev.actuator_ops != nullptr &&
                        dev.actuator_ops->rx_decode(dev.rx_ctx, &rx_frame, &state, &rx_flags) == CORD_OK &&
                        rx_flags_committed(rx_flags)) {
                        rt.actuator_state = state;
                        rt.rx_hint.mech_pos = state.q_mech;
                        rt.rx_hint.mech_vel = state.dq_mech;
                        rt.rx_hint.status_word = state.status_word;
                        rt.rx_hint.fault_code = state.fault_code;
                        rt.rx_hint.vendor_error = state.vendor_error;
                        rt.rx_hint.actual_mode = state.mode_actual;
                        rt.rx_hint.flags = state.flags;
                        rt.rx_hint.stamp_mono_ns = state.stamp_mono_ns;
                        decoded = true;
                    }
                    break;
                }
                case CORD_HAL_DEV_CLASS_IMU: {
                    cord_imu_t state{};
                    uint32_t rx_flags = 0u;
                    if (dev.imu_ops != nullptr &&
                        dev.imu_ops->rx_decode(dev.rx_ctx, &rx_frame, &state, &rx_flags) == CORD_OK &&
                        rx_flags_committed(rx_flags)) {
                        rt.imu_state = state;
                        decoded = true;
                    }
                    break;
                }
                case CORD_HAL_DEV_CLASS_FT: {
                    cord_ft_sensor_t state{};
                    uint32_t rx_flags = 0u;
                    if (dev.ft_ops != nullptr &&
                        dev.ft_ops->rx_decode(dev.rx_ctx, &rx_frame, &state, &rx_flags) == CORD_OK &&
                        rx_flags_committed(rx_flags)) {
                        rt.ft_state = state;
                        decoded = true;
                    }
                    break;
                }
                case CORD_HAL_DEV_CLASS_HAND: {
                    cord_hand_state_t state{};
                    uint32_t rx_flags = 0u;
                    if (dev.hand_ops != nullptr &&
                        dev.hand_ops->rx_decode(dev.rx_ctx, &rx_frame, &state, &rx_flags) == CORD_OK &&
                        rx_flags_committed(rx_flags)) {
                        rt.hand_state = state;
                        decoded = true;
                    }
                    break;
                }
                default:
                    decoded = (dev.device_class == CORD_HAL_DEV_CLASS_PERIPH);
                    break;
                }
            }
            if (decoded) {
                cord_hal_device_note_rx(&dev, now);
                rt.receipt.local_rx_mono_ns = now;
                rt.receipt.rx_seq = dev.rx_seq;
                rt.receipt.has_rx = 1u;
                rt.receipt.online = 1u;
            }
        }
        if (!bus.link_up) {
            rt.receipt.online = 0u;
            rt.receipt.has_rx = 0u;
        } else {
            const uint32_t default_ms = static_cast<uint32_t>(kOfflineTimeoutNs / 1000000ULL);
            const uint32_t timeout_ms =
                (dev.device_class != CORD_HAL_DEV_CLASS_ACTUATOR && dev.offline_timeout_ms != 0u)
                    ? dev.offline_timeout_ms
                    : default_ms;
            const uint32_t fresh = cord_hal_device_check_fresh(&dev, now, timeout_ms);
            rt.receipt.online = fresh;
            rt.receipt.has_rx = fresh;
        }
        /* 与总线发布序（先写 mode 再写 disable_seq）严格反向配对：先 Acquire 读 seq，再 Acquire 读 mode。 */
        const uint32_t disable_seq = __atomic_load_n(&rt.bus_tx_disable_seq, __ATOMIC_ACQUIRE);
        const uint32_t sent_mode = __atomic_load_n(&rt.bus_actual_sent_mode, __ATOMIC_ACQUIRE);
        rt.receipt.tx_disable_seq = disable_seq;
        rt.receipt.actual_sent_mode = sent_mode;
        if (out_frame->actuators != nullptr && dev.device_class == CORD_HAL_DEV_CLASS_ACTUATOR &&
            dev.class_slot < act_cap)
            out_frame->actuators[dev.class_slot] = rt.actuator_state;
        else if (out_frame->imus != nullptr && dev.device_class == CORD_HAL_DEV_CLASS_IMU &&
                 dev.class_slot < imu_cap)
            out_frame->imus[dev.class_slot] = rt.imu_state;
        else if (out_frame->ft_sensors != nullptr && dev.device_class == CORD_HAL_DEV_CLASS_FT &&
                 dev.class_slot < ft_cap)
            out_frame->ft_sensors[dev.class_slot] = rt.ft_state;
        else if (out_frame->hands != nullptr && dev.device_class == CORD_HAL_DEV_CLASS_HAND &&
                 dev.class_slot < hand_cap)
            out_frame->hands[dev.class_slot] = rt.hand_state;
    }
    out_frame->actuator_count = std::min(act_cap, actuator_count_);
    out_frame->imu_count = std::min(imu_cap, imu_count_);
    out_frame->ft_count = std::min(ft_cap, ft_count_);
    out_frame->hand_count = std::min(hand_cap, hand_count_);
    return CORD_OK;
}

int32_t RealBackend::write_all(const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns) {
    if (!initialized_ || cmd == nullptr)
        return CORD_ERR_INVAL;
    int32_t first_error = CORD_OK;
    auto publish_frame = [](cord::bus::DevTxMailbox& mbox, const cord_hal_frame_t& frame,
                            uint32_t mode_hint, bool is_disable) {
        (void)mbox.publish(frame, mode_hint, is_disable);
    };
    const uint32_t clear_seq = __atomic_load_n(&fault_clear_req_seq_, __ATOMIC_ACQUIRE);
    for (std::size_t si = 0u; si < actuator_devs_.size(); ++si) {
        RealDeviceRuntime* rt_ptr = actuator_devs_[si];
        if (rt_ptr == nullptr)
            continue;
        RealDeviceRuntime& rt = *rt_ptr;
        cord_hal_device_t& dev = rt.dev;
        cord_hal_mech_cmd_t disable_cmd{};
        disable_cmd.mode = CORD_ACT_MODE_DISABLE;
        const cord_hal_mech_cmd_t* in_cmd = &disable_cmd;
        if (cmd->actuators != nullptr && si < static_cast<std::size_t>(cmd->actuator_count))
            in_cmd = &cmd->actuators[si];
        cord_hal_frame_t* frames = &tx_frame_pool_[rt.frame_offset];
        uint32_t count = 0u;
        uint32_t actual_mode = in_cmd->mode;
        const bool want_disable = (in_cmd->mode == CORD_ACT_MODE_DISABLE);
        bool is_disable = want_disable;
        bool encoded = false;
        bool published = false;
        int32_t rc = CORD_OK;
        if (want_disable) {
            rt.enable_armed = false;
            rt.init_steps_sent = 0u;
        }

        /* 每拍无条件同步全局 clear_seq 与命令位上升沿，防止健康轴在未来新故障时误消费旧请求。 */
        bool seq_triggered = false;
        if (clear_seq != rt.last_seen_clear_seq) {
            rt.last_seen_clear_seq = clear_seq;
            seq_triggered = (clear_seq != 0u);
        }
        const bool cmd_requests_clear = ((in_cmd->cmd_flags & kRealCmdFlagFaultClear) != 0u);
        const bool cmd_clear_rising = cmd_requests_clear && !rt.prev_cmd_fault_clear_flag;
        rt.prev_cmd_fault_clear_flag = cmd_requests_clear;

        /* 显式硬件清错优先：支持 CiA-402 两拍 0x0080 -> 0x0000（第 2 拍不受 fault_code==0 截断）与 MIT-CAN 单帧 0xFF..0xFB。 */
        if (dev.actuator_ops->tx_fault_clear_step != nullptr) {
            if (rt.fault_clear_steps_remaining == 0u && (seq_triggered || cmd_clear_rising) &&
                rt.rx_hint.fault_code != 0u) {
                rt.next_clear_token = (rt.next_clear_token == 0xFFFFFFFFu) ? 1u : (rt.next_clear_token + 1u);
                rt.active_clear_req_seq = rt.next_clear_token;
                rt.fault_clear_steps_remaining =
                    ((dev.caps.cap_flags & CORD_HAL_DRV_CAP_ASYNC_FAULT_CLEAR) != 0u) ? 2u : 1u;
            }
            if (rt.fault_clear_steps_remaining > 0u) {
                uint32_t should_send = 0u;
                count = 0u;
                const int32_t frc = dev.actuator_ops->tx_fault_clear_step(
                    dev.tx_ctx, &rt.rx_hint, rt.active_clear_req_seq, now_ns(), frames,
                    kRealMaxTxFramesPerDevice, &count, &should_send);
                if (frc == CORD_OK) {
                    if (should_send == 0u || count == 0u) {
                        count = 0u;
                        rt.fault_clear_steps_remaining = 0u;
                    } else {
                        if (count > kRealMaxTxFramesPerDevice)
                            count = kRealMaxTxFramesPerDevice;
                        for (uint32_t fi = 0u; fi < count; ++fi)
                            publish_frame(rt.tx_mailbox, frames[fi], CORD_ACT_MODE_DISABLE, false);
                        cord_hal_device_note_tx(&dev);
                        published = true;
                        encoded = true;
                        actual_mode = CORD_ACT_MODE_DISABLE;
                        is_disable = false;
                        --rt.fault_clear_steps_remaining;
                    }
                } else if (frc != CORD_ERR_UNSUPPORTED) {
                    if (first_error == CORD_OK)
                        first_error = frc;
                    rt.fault_clear_steps_remaining = 0u;
                    count = 0u;
                } else {
                    rt.fault_clear_steps_remaining = 0u;
                    count = 0u;
                }
            }
        }

        if (!encoded) {
            rc = CORD_OK;
            if (want_disable && dev.actuator_ops->tx_safe_disable != nullptr) {
                uint32_t should_send = 0u;
                uint32_t safe_mode = CORD_ACT_MODE_DISABLE;
                rc = dev.actuator_ops->tx_safe_disable(dev.tx_ctx, &rt.rx_hint, kDisableReasonNormal, frames,
                                                       kRealMaxTxFramesPerDevice, &count, &should_send,
                                                       &safe_mode);
                if (rc == CORD_OK) {
                    encoded = true;
                    actual_mode = safe_mode;
                    is_disable = true;
                    if (should_send == 0u)
                        count = 0u;
                } else if (rc != CORD_ERR_UNSUPPORTED) {
                    if (first_error == CORD_OK)
                        first_error = rc;
                    count = 0u;
                } else {
                    rc = CORD_OK;
                    count = 0u;
                }
            }
            if (!want_disable && !rt.enable_armed && dev.actuator_ops->tx_init_step != nullptr) {
                const bool has_init_seq = (dev.caps.cap_flags & CORD_HAL_DRV_CAP_INIT_SEQUENCE) != 0u;
                const bool sw_enabled = (dev.has_rx != 0u) && ((rt.rx_hint.status_word & 0x006Fu) == 0x0027u);
                if (has_init_seq && sw_enabled) {
                    rt.enable_armed = true;
                } else {
                    uint32_t should_send = 0u;
                    const int32_t irc = dev.actuator_ops->tx_init_step(
                        dev.tx_ctx, &rt.rx_hint, now_ns(), frames, kRealMaxTxFramesPerDevice, &count,
                        &should_send);
                    if (irc == CORD_OK) {
                        encoded = true;
                        is_disable = false;
                        actual_mode = CORD_ACT_MODE_DISABLE;
                        if (should_send == 0u)
                            count = 0u;
                        rt.init_steps_sent += 1u;
                        if (!has_init_seq) {
                            rt.enable_armed = true;
                        } else if (dev.has_rx == 0u && rt.init_steps_sent >= 3u) {
                            rt.enable_armed = true;
                        }
                    } else if (irc != CORD_ERR_UNSUPPORTED) {
                        if (first_error == CORD_OK)
                            first_error = irc;
                        rc = irc;
                        count = 0u;
                    } else {
                        rt.enable_armed = true;
                    }
                }
            }
        }
        if (!encoded && rc == CORD_OK) {
            uint32_t enc_mode = want_disable ? CORD_ACT_MODE_DISABLE : in_cmd->mode;
            count = 0u;
            const int32_t erc = dev.actuator_ops->tx_encode(dev.tx_ctx, in_cmd, frames,
                                                            kRealMaxTxFramesPerDevice, &count, &enc_mode);
            if (erc == CORD_OK) {
                encoded = true;
                actual_mode = enc_mode;
                is_disable = want_disable || (enc_mode == CORD_ACT_MODE_DISABLE);
                if (is_disable) {
                    rt.enable_armed = false;
                    rt.init_steps_sent = 0u;
                }
            } else {
                if (first_error == CORD_OK)
                    first_error = erc;
                /* 驱动拒帧但已产出安全失能帧时必须照常发布并复位使能态，绝不静默丢弃。 */
                if (count > 0u && enc_mode == CORD_ACT_MODE_DISABLE) {
                    encoded = true;
                    actual_mode = enc_mode;
                    is_disable = true;
                    rt.enable_armed = false;
                    rt.init_steps_sent = 0u;
                } else {
                    count = 0u;
                }
            }
        }
        if (count > kRealMaxTxFramesPerDevice)
            count = kRealMaxTxFramesPerDevice;
        if (!published && encoded && count > 0u) {
            for (uint32_t fi = 0u; fi < count; ++fi)
                publish_frame(rt.tx_mailbox, frames[fi], actual_mode, is_disable);
            cord_hal_device_note_tx(&dev);
        }
    }
    for (std::size_t hi = 0u; hi < hand_devs_.size(); ++hi) {
        RealDeviceRuntime* rt_ptr = hand_devs_[hi];
        if (rt_ptr == nullptr || rt_ptr->dev.hand_ops == nullptr)
            continue;
        RealDeviceRuntime& rt = *rt_ptr;
        cord_hal_device_t& dev = rt.dev;
        cord_hand_cmd_t disable_hand{};
        disable_hand.mode = CORD_ACT_MODE_DISABLE;
        const cord_hand_cmd_t* hand_cmd = &disable_hand;
        if (cmd->hands != nullptr && hi < static_cast<std::size_t>(cmd->hand_count))
            hand_cmd = &cmd->hands[hi];
        cord_hal_frame_t* frames = &tx_frame_pool_[rt.frame_offset];
        uint32_t count = 0u;
        const bool is_disable = (hand_cmd->mode == CORD_ACT_MODE_DISABLE);
        bool encoded = false;
        bool published = false;
        int32_t rc = CORD_OK;
        if (is_disable && dev.hand_ops->tx_safe_disable != nullptr) {
            uint32_t should_send = 0u;
            rc = dev.hand_ops->tx_safe_disable(dev.tx_ctx, &rt.rx_hint, frames, kRealMaxTxFramesPerDevice,
                                               &count, &should_send);
            if (rc == CORD_OK) {
                encoded = true;
                if (should_send == 0u)
                    count = 0u;
            } else if (rc != CORD_ERR_UNSUPPORTED) {
                if (first_error == CORD_OK)
                    first_error = rc;
                count = 0u;
            } else {
                rc = CORD_OK;
                count = 0u;
            }
        }
        if (!encoded && rc == CORD_OK) {
            count = 0u;
            const int32_t erc =
                dev.hand_ops->tx_encode(dev.tx_ctx, hand_cmd, frames, kRealMaxTxFramesPerDevice, &count);
            if (erc == CORD_OK) {
                encoded = true;
            } else {
                if (first_error == CORD_OK)
                    first_error = erc;
                if (is_disable && count > 0u) {
                    encoded = true;
                } else {
                    count = 0u;
                }
            }
        }
        if (count > kRealMaxTxFramesPerDevice)
            count = kRealMaxTxFramesPerDevice;
        if (!published && encoded && count > 0u) {
            for (uint32_t fi = 0u; fi < count; ++fi)
                publish_frame(rt.tx_mailbox, frames[fi], hand_cmd->mode, is_disable);
            cord_hal_device_note_tx(&dev);
        }
    }
    int64_t pll_delta = 0;
    bool have_pll = false;
    for (std::size_t bi = 0u; bi < buses_.size(); ++bi) {
        RealBusRuntime& bus = *buses_[bi];
        if (bus.ops == nullptr || bus.ops->cycle_tx == nullptr)
            continue;
        int64_t delta = 0;
        const int32_t rc = bus.ops->cycle_tx(bus.ctx, &delta);
        if (rc != CORD_OK) {
            if (first_error == CORD_OK)
                first_error = rc;
        } else if (static_cast<int32_t>(bi) == primary_sync_bus_) {
            pll_delta = delta;
            have_pll = true;
        }
    }
    if (out_pll_delta_ns != nullptr)
        *out_pll_delta_ns = have_pll ? pll_delta : 0;
    return first_error;
}

int32_t RealBackend::get_tx_receipts(cord_hal_tx_receipt_t* out_receipts, uint32_t count) const {
    if (out_receipts == nullptr)
        return CORD_ERR_INVAL;
    const uint32_t fill = std::min(count, actuator_count_);
    for (uint32_t i = 0u; i < fill; ++i) {
        const RealDeviceRuntime* dev = actuator_devs_[i];
        if (dev != nullptr) {
            out_receipts[i] = dev->receipt;
            const uint32_t disable_seq = __atomic_load_n(&dev->bus_tx_disable_seq, __ATOMIC_ACQUIRE);
            const uint32_t sent_mode = __atomic_load_n(&dev->bus_actual_sent_mode, __ATOMIC_ACQUIRE);
            out_receipts[i].tx_disable_seq = disable_seq;
            out_receipts[i].actual_sent_mode = sent_mode;
        } else {
            out_receipts[i] = cord_hal_tx_receipt_t{};
        }
    }
    return CORD_OK;
}

int32_t RealBackend::request_fault_clear(uint32_t req_seq) {
    if (!initialized_ || req_seq == 0u)
        return CORD_ERR_INVAL;
    __atomic_store_n(&fault_clear_req_seq_, req_seq, __ATOMIC_RELEASE);
    return CORD_OK;
}

int32_t RealBackend::read_safety_din(cord_hal_safety_din_t* out_din) const {
    if (out_din == nullptr)
        return CORD_ERR_INVAL;
    cord_hal_safety_din_t merged{};
    merged.stamp_mono_ns = now_ns();
    for (const std::unique_ptr<RealDeviceRuntime>& rt_ptr : devices_) {
        const cord_hal_device_t& dev = rt_ptr->dev;
        if (dev.periph_ops == nullptr || dev.periph_ops->read_safety_din == nullptr)
            continue;
        const bool supports =
            (dev.caps_valid != 0u) ? ((dev.caps.cap_flags & CORD_HAL_DRV_CAP_SAFETY_DIN) != 0u) : true;
        if (!supports)
            continue;
        cord_hal_safety_din_t sub{};
        if (dev.periph_ops->read_safety_din(dev.rx_ctx, &sub) == CORD_OK) {
            merged.hw_estop_asserted |= sub.hw_estop_asserted;
            merged.sto_active |= sub.sto_active;
            merged.din_valid_mask |= sub.din_valid_mask;
            merged.din_raw_bits |= sub.din_raw_bits;
            if (sub.stamp_mono_ns > merged.stamp_mono_ns)
                merged.stamp_mono_ns = sub.stamp_mono_ns;
        }
    }
    *out_din = merged;
    return CORD_OK;
}

int32_t RealBackend::get_bus_diag(cord_hal_bus_diag_t* out_diags, uint32_t bus_count) const {
    if (out_diags == nullptr)
        return CORD_ERR_INVAL;
    for (uint32_t i = 0u; i < bus_count; ++i) {
        cord_hal_bus_diag_t diag{};
        diag.struct_size = static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t));
        if (i < static_cast<uint32_t>(buses_.size())) {
            const RealBusRuntime& bus = *buses_[i];
            if (bus.ops != nullptr && bus.ops->get_diag != nullptr &&
                bus.ops->get_diag(bus.ctx, &diag) == CORD_OK) {
                if (diag.struct_size == 0u)
                    diag.struct_size = static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t));
            } else {
                diag = cord_hal_bus_diag_t{};
                diag.struct_size = static_cast<uint32_t>(sizeof(cord_hal_bus_diag_t));
                diag.bus_state = bus.started ? CORD_HAL_BUS_STATE_ERROR_ACTIVE : CORD_HAL_BUS_STATE_STOPPED;
                diag.bus_heartbeat = bus.last_hb;
            }
        } else {
            diag.bus_state = CORD_HAL_BUS_STATE_STOPPED;
        }
        out_diags[i] = diag;
    }
    return CORD_OK;
}

int32_t RealBackend::quiesce_tx(uint32_t bus_idx) {
    if (!initialized_)
        return CORD_ERR_INVAL;
    if (bus_idx >= static_cast<uint32_t>(buses_.size()))
        return CORD_ERR_RANGE;
    RealBusRuntime& bus = *buses_[bus_idx];
    if (bus.ops == nullptr || bus.ops->quiesce_tx == nullptr)
        return CORD_ERR_UNSUPPORTED;
    const int32_t rc = bus.ops->quiesce_tx(bus.ctx);
    if (rc == CORD_OK)
        bus.quiesced = true;
    return rc;
}

namespace {
int32_t real_ops_create(const void* cfg, void** out_ctx) {
    if (cfg == nullptr || out_ctx == nullptr)
        return CORD_ERR_INVAL;
    *out_ctx = nullptr;
    RealBackend* backend = new (std::nothrow) RealBackend();
    if (backend == nullptr)
        return CORD_ERR_NOMEM;
    const int32_t rc = backend->init(*static_cast<const RealBackendConfig*>(cfg));
    if (rc != CORD_OK) {
        backend->destroy_all();
        delete backend;
        return rc;
    }
    *out_ctx = backend;
    return CORD_OK;
}
void real_ops_destroy(void* ctx) {
    if (ctx == nullptr)
        return;
    RealBackend* backend = static_cast<RealBackend*>(ctx);
    backend->destroy_all();
    delete backend;
}
int32_t real_ops_start(void* ctx) {
    return (ctx != nullptr) ? static_cast<RealBackend*>(ctx)->start() : CORD_ERR_INVAL;
}
void real_ops_stop(void* ctx) {
    if (ctx != nullptr)
        static_cast<RealBackend*>(ctx)->stop();
}
int32_t real_ops_read_all(void* ctx, cord_hal_si_frame_t* out_frame, cord_hal_bus_rx_meta_t* out_bus_meta,
                          uint32_t bus_count) {
    return (ctx != nullptr) ? static_cast<RealBackend*>(ctx)->read_all(out_frame, out_bus_meta, bus_count)
                            : CORD_ERR_INVAL;
}
int32_t real_ops_write_all(void* ctx, const cord_hal_si_cmd_t* cmd, int64_t* out_pll_delta_ns) {
    return (ctx != nullptr) ? static_cast<RealBackend*>(ctx)->write_all(cmd, out_pll_delta_ns)
                            : CORD_ERR_INVAL;
}
int32_t real_ops_get_tx_receipts(const void* ctx, cord_hal_tx_receipt_t* out_receipts, uint32_t count) {
    return (ctx != nullptr) ? static_cast<const RealBackend*>(ctx)->get_tx_receipts(out_receipts, count)
                            : CORD_ERR_INVAL;
}
int32_t real_ops_read_safety_din(const void* ctx, cord_hal_safety_din_t* out_din) {
    return (ctx != nullptr) ? static_cast<const RealBackend*>(ctx)->read_safety_din(out_din) : CORD_ERR_INVAL;
}
int32_t real_ops_get_bus_diag(const void* ctx, cord_hal_bus_diag_t* out_diags, uint32_t bus_count) {
    return (ctx != nullptr) ? static_cast<const RealBackend*>(ctx)->get_bus_diag(out_diags, bus_count)
                            : CORD_ERR_INVAL;
}
int32_t real_ops_quiesce_tx(void* ctx, uint32_t bus_idx) {
    return (ctx != nullptr) ? static_cast<RealBackend*>(ctx)->quiesce_tx(bus_idx) : CORD_ERR_INVAL;
}

}  // namespace

const cord_hal_backend_ops_t* get_real_backend_ops() noexcept {
    static const cord_hal_backend_ops_t kOps = {
        CORD_ABI_VERSION,         static_cast<uint32_t>(sizeof(cord_hal_backend_ops_t)),
        real_ops_create,          real_ops_destroy,
        real_ops_start,           real_ops_stop,
        real_ops_read_all,        real_ops_write_all,
        real_ops_get_tx_receipts, real_ops_read_safety_din,
        real_ops_get_bus_diag,    real_ops_quiesce_tx,
    };
    return &kOps;
}

}  // namespace cord::hald
