/**
 * @file periphd_runtime.cpp
 * @brief cord-periphd 单一 IO 线程运行时实现（复用 device_core / topo_sort / drv_periph / SerialBusBase）。
 */

#include "periphd_runtime.hpp"

#include "manifest_writer.hpp"
#include "periph/power_bms_io.h"

#include <cord/error.h>

#include <chrono>
#include <cstring>
#include <ctime>
#include <utility>

namespace cord::periphd {

namespace {

constexpr uint32_t kChannelRingDepth = 4u;
constexpr uint32_t kRemovableAbsentThreshold = 3u;
constexpr uint32_t kTopoNodeBus = 0u;
constexpr uint32_t kTopoNodePower = 1u;
constexpr uint32_t kTopoNodeBatL = 2u;
constexpr uint32_t kTopoNodeBatR = 3u;
constexpr uint32_t kTopoNodeIoAux = 4u;
constexpr uint32_t kTopoNodeCount = 5u;

void sleep_ms(uint32_t ms) noexcept {
    struct timespec ts{};
    ts.tv_sec = static_cast<time_t>(ms / 1000u);
    ts.tv_nsec = static_cast<long>((ms % 1000u) * 1000000u);
    (void)::nanosleep(&ts, nullptr);
}

int32_t create_snapshot_chan(cord_chan_t* ch, const std::string& name, uint32_t stride_bytes,
                             uint32_t flags) noexcept {
    cord_chan_opts_t opts CORD_CHAN_OPTS_INIT;
    opts.flags = flags;
    opts.slot_stride_bytes = stride_bytes;
    opts.slot_count = 1u;
    opts.ring_depth = kChannelRingDepth;
    return cord_chan_create(ch, name.c_str(), &opts);
}

/* 按波特率估算 64B 往返线上传输时间 + 调度裕量，防止 TxnPool 在慢波特率下抢先废弃有效应答 */
uint32_t compute_txn_budget_ms(uint32_t resp_timeout_ms, uint32_t baudrate_bps,
                               uint32_t inter_byte_timeout_us) noexcept {
    const uint32_t baud = (baudrate_bps >= 9600u) ? baudrate_bps : 9600u;
    /* 10 bit/byte, 最坏 64B TX + 64B RX = 128B -> 1280 bits */
    const uint32_t wire_ms = ((1280u * 1000u) + baud - 1u) / baud;
    const uint32_t inter_ms = (inter_byte_timeout_us + 999u) / 1000u;
    return resp_timeout_ms + wire_ms + inter_ms + 25u;
}

uint32_t compute_effective_inter_byte_us(uint32_t configured_us, uint32_t baudrate_bps) noexcept {
    const uint32_t baud = (baudrate_bps >= 9600u) ? baudrate_bps : 9600u;
    /* Modbus RTU T3.5 最小静默窗口约 38.5 bit 时间，低波特率下自动抬高下限避免半帧截断 */
    const uint32_t t35_us = static_cast<uint32_t>((39ull * 1000000ull + baud - 1u) / baud);
    const uint32_t floor_us = (t35_us > 1000u) ? t35_us : 1000u;
    return (configured_us >= floor_us) ? configured_us : floor_us;
}

}  // namespace

PeriphdRuntime::PeriphdRuntime(PeriphdConfig cfg) noexcept : cfg_(std::move(cfg)) {
}

PeriphdRuntime::~PeriphdRuntime() noexcept {
    stop();
    cleanup_init_resources();
}

void PeriphdRuntime::cleanup_init_resources() noexcept {
    /* 按 topo_sort 逆序释放设备消费者与底层总线，避免 init 半途失败泄漏静态槽或 SHM fd */
    if (topo_count_ == kTopoNodeCount) {
        for (uint32_t rev = topo_count_; rev > 0u; --rev) {
            const uint32_t node = topo_order_[rev - 1u];
            if (node == kTopoNodePower) {
                destroy_device_slot(dev_power_);
            } else if (node == kTopoNodeBatL) {
                destroy_device_slot(dev_bat_l_);
            } else if (node == kTopoNodeBatR) {
                destroy_device_slot(dev_bat_r_);
            } else if (node == kTopoNodeIoAux) {
                destroy_device_slot(dev_io_aux_);
            } else if (node == kTopoNodeBus) {
                serial_bus_.reset();
            }
        }
    } else {
        destroy_device_slot(dev_io_aux_);
        destroy_device_slot(dev_bat_r_);
        destroy_device_slot(dev_bat_l_);
        destroy_device_slot(dev_power_);
        serial_bus_.reset();
    }

    rpc_host_.reset();
    if (safety_client_) {
        safety_client_->close();
        safety_client_.reset();
    }

    if (ch_io_cmd_open_) {
        cord_chan_close(&ch_io_cmd_);
        ch_io_cmd_open_ = false;
    }
    if (ch_io_state_open_) {
        cord_chan_close(&ch_io_state_);
        ch_io_state_open_ = false;
    }
    if (ch_bat_r_open_) {
        cord_chan_close(&ch_bat_r_);
        ch_bat_r_open_ = false;
    }
    if (ch_bat_l_open_) {
        cord_chan_close(&ch_bat_l_);
        ch_bat_l_open_ = false;
    }
    if (ch_power_open_) {
        cord_chan_close(&ch_power_);
        ch_power_open_ = false;
    }
    topo_count_ = 0u;
    initialized_ = false;
}

int32_t PeriphdRuntime::setup_device_slot(DeviceSlot& slot, const char* name, const char* compatible,
                                          uint32_t device_id, uint8_t slave_addr,
                                          bool has_safety_din) noexcept {
    if (slave_addr == 0u) {
        slot.enabled = false;
        return CORD_OK;
    }

    cord_hal_dev_spec_t spec{};
    spec.bus_kind = CORD_HAL_BUS_KIND_SERIAL;
    spec.device_class = CORD_HAL_DEV_CLASS_PERIPH;
    spec.name = name;
    spec.compatible = compatible;

    int32_t rc = cord_hal_device_init(&slot.dev, &spec, device_id, 0u, device_id);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = cord_hal_device_match_and_bind(&dev_core_, &slot.dev, &spec);
    if (rc != CORD_OK || slot.dev.driver == nullptr || slot.dev.driver_data == nullptr ||
        slot.dev.base_ops == nullptr || slot.dev.periph_ops == nullptr) {
        cord_hal_device_destroy(&slot.dev);
        return (rc != CORD_OK) ? rc : CORD_ERR_NOENT;
    }
    rc = cord_hal_device_attach_bus(&slot.dev, nullptr, serial_bus_.get());
    if (rc != CORD_OK) {
        cord_hal_device_destroy(&slot.dev);
        return rc;
    }

    const uint32_t kind = *static_cast<const uint32_t*>(slot.dev.driver_data);
    cord_periph_cfg_t pcfg{};
    cord_periph_cfg_defaults(&pcfg, kind);
    pcfg.device_id = device_id;
    pcfg.hal_session_id = cfg_.hal_session_id;
    pcfg.slave_addr = slave_addr;
    pcfg.has_safety_din = has_safety_din ? 1u : 0u;
    if (kind == CORD_PERIPH_KIND_POWER) {
        pcfg.rail_count = cfg_.power_rail_count;
    }

    rc = cord_hal_device_probe(&slot.dev, &pcfg);
    if (rc != CORD_OK) {
        cord_hal_device_destroy(&slot.dev);
        return rc;
    }

    slot.enabled = true;
    slot.kind = kind;
    slot.slave_addr = slave_addr;
    return CORD_OK;
}

void PeriphdRuntime::destroy_device_slot(DeviceSlot& slot) noexcept {
    if (slot.enabled) {
        (void)cord_hal_device_stop(&slot.dev);
        cord_hal_device_destroy(&slot.dev);
    }
    slot = DeviceSlot{};
}

int32_t PeriphdRuntime::init(std::string* err_out) noexcept {
    try {
        if (initialized_) {
            return CORD_ERR_BUSY;
        }
        if (cfg_.serial_device.empty()) {
            if (err_out != nullptr) {
                *err_out = "serial_device must not be empty";
            }
            return CORD_ERR_INVAL;
        }

        /* 0. 构建显式 DAG（bus supplier -> 4 peripheral consumers）并用 L1 Kahn 拓扑排序冻结启停序 */
        const cord_hal_dep_edge_t edges[4] = {
            {kTopoNodeBus, kTopoNodePower},
            {kTopoNodeBus, kTopoNodeBatL},
            {kTopoNodeBus, kTopoNodeBatR},
            {kTopoNodeBus, kTopoNodeIoAux},
        };
        if (cord_hal_topo_sort(kTopoNodeCount, edges, 4u, topo_order_) != CORD_OK) {
            if (err_out != nullptr) {
                *err_out = "failed to compute peripheral DAG topo order";
            }
            return CORD_ERR_INVAL;
        }
        topo_count_ = kTopoNodeCount;

        /* 1. 向 L1 DeviceCore 注册串口总线族与外设驱动 */
        cord_hal_device_core_init(&dev_core_);
        const int32_t reg_rc = cord_hal_register_driver(&dev_core_, cord_drv_periph_desc());
        if (reg_rc != CORD_OK) {
            cleanup_init_resources();
            return reg_rc;
        }

        /* 2. 按拓扑正序初始化：先配置半双工共享串口（supplier），再撮合并创建各外设实例（consumers） */
        for (uint32_t i = 0u; i < topo_count_; ++i) {
            const uint32_t node = topo_order_[i];
            int32_t rc = CORD_OK;
            if (node == kTopoNodeBus) {
                cord::bus::SerialBusConfig bcfg{};
                cord::bus::copy_cstr(bcfg.bus_name, "periph_rs485");
                cord::bus::copy_cstr(bcfg.device_path, cfg_.serial_device.c_str());
                bcfg.duplex_mode = cord::bus::SerialDuplexMode::kHalfDuplex;
                bcfg.baudrate_bps = cfg_.baudrate_bps;
                bcfg.enable_rs485_ioctl = cfg_.enable_rs485_ioctl;
                bcfg.turnaround_delay_us = cfg_.turnaround_delay_us;
                bcfg.inter_byte_timeout_us =
                    compute_effective_inter_byte_us(cfg_.inter_byte_timeout_us, cfg_.baudrate_bps);
                bcfg.cycle_us = 2000u;
                bcfg.rx_poll_timeout_ms = cfg_.resp_timeout_ms;
                bcfg.io_thread.rt_priority = 0; /* SCHED_OTHER，非 RT */
                if (!cfg_.housekeeping_cpus.empty()) {
                    bcfg.io_thread.cpu_core = cfg_.housekeeping_cpus[0];
                }
                serial_bus_ = std::make_unique<cord::bus::SerialBusBase>(
                    bcfg, cord::bus::make_posix_serial_transport());
                rc = serial_bus_->configure(nullptr);
                if (rc != CORD_OK && err_out != nullptr) {
                    char diag[256]{};
                    (void)serial_bus_->collect_startup_diag(diag, static_cast<uint32_t>(sizeof(diag)));
                    *err_out = std::string("serial bus configure failed: ") + diag;
                }
            } else if (node == kTopoNodePower) {
                rc = setup_device_slot(dev_power_, "power_main", CORD_PERIPH_COMPAT_POWER, 1u,
                                       cfg_.power_slave_addr, cfg_.enable_estop_report);
            } else if (node == kTopoNodeBatL) {
                rc = setup_device_slot(dev_bat_l_, "battery_l", CORD_PERIPH_COMPAT_BMS, 1u,
                                       cfg_.battery_l_slave_addr, false);
            } else if (node == kTopoNodeBatR) {
                rc = setup_device_slot(dev_bat_r_, "battery_r", CORD_PERIPH_COMPAT_BMS, 2u,
                                       cfg_.battery_r_slave_addr, false);
            } else if (node == kTopoNodeIoAux) {
                rc = setup_device_slot(dev_io_aux_, "io_aux", CORD_PERIPH_COMPAT_IO_BANK, 1u,
                                       cfg_.io_aux_slave_addr, false);
            }
            if (rc != CORD_OK) {
                cleanup_init_resources();
                return rc;
            }
        }

        /* 3. 创建外设 SNAPSHOT_RING 状态通道与读者侧 cmd 通道 */
        int32_t rc = create_snapshot_chan(&ch_power_, cfg_.ch_power_state,
                                          static_cast<uint32_t>(sizeof(cord_power_state_t)), 0u);
        if (rc != CORD_OK) {
            cleanup_init_resources();
            return rc;
        }
        ch_power_open_ = true;

        rc = create_snapshot_chan(&ch_bat_l_, cfg_.ch_battery_l_state,
                                  static_cast<uint32_t>(sizeof(cord_battery_state_t)), 0u);
        if (rc != CORD_OK) {
            cleanup_init_resources();
            return rc;
        }
        ch_bat_l_open_ = true;

        rc = create_snapshot_chan(&ch_bat_r_, cfg_.ch_battery_r_state,
                                  static_cast<uint32_t>(sizeof(cord_battery_state_t)), 0u);
        if (rc != CORD_OK) {
            cleanup_init_resources();
            return rc;
        }
        ch_bat_r_open_ = true;

        rc = create_snapshot_chan(&ch_io_state_, cfg_.ch_io_aux_state,
                                  static_cast<uint32_t>(sizeof(cord_io_bank_t)), 0u);
        if (rc != CORD_OK) {
            cleanup_init_resources();
            return rc;
        }
        ch_io_state_open_ = true;

        rc = create_snapshot_chan(&ch_io_cmd_, cfg_.ch_io_aux_cmd,
                                  static_cast<uint32_t>(sizeof(cord_io_bank_t)),
                                  CORD_CHAN_F_CREATE_READER_OWNED);
        if (rc != CORD_OK) {
            cleanup_init_resources();
            return rc;
        }
        ch_io_cmd_open_ = true;

        /* 4. 构造安全页只 open 客户端（绝不 create）与独占 RPC 服务主机 */
        if (cfg_.enable_safety_page) {
            safety_client_ =
                std::make_unique<SafetyClient>(cfg_.safety_page_name, cfg_.periphd_safety_slot,
                                               cfg_.safety_heartbeat_timeout_ms, cfg_.enable_estop_report);
        }

        rpc_host_ = std::make_unique<PeriphdServiceHost>(
            cfg_.rpc_service_name, cfg_.housekeeping_cpus,
            [this](bool set_full, uint32_t mask, uint32_t idx, bool en, uint32_t timeout_ms) {
                return enqueue_rail_request(set_full, mask, idx, en, timeout_ms);
            },
            [this]() { return diag_snapshot(); });

        /* 5. 持锁原子写出 manifest.d/periphd.json */
        std::string m_err;
        if (!write_periphd_manifest_atomic(cfg_, &m_err)) {
            if (err_out != nullptr) {
                *err_out = m_err;
            }
            cleanup_init_resources();
            return CORD_ERR_IO;
        }

        initialized_ = true;
        return CORD_OK;
    } catch (...) {
        cleanup_init_resources();
        if (err_out != nullptr) {
            *err_out = "unexpected exception during periphd init";
        }
        return CORD_ERR_IO;
    }
}

int32_t PeriphdRuntime::start(std::string* err_out) noexcept {
    if (!initialized_) {
        return CORD_ERR_INVAL;
    }
    if (running_.load(std::memory_order_acquire)) {
        return CORD_ERR_BUSY;
    }

    int32_t rc = serial_bus_->start();
    if (rc != CORD_OK) {
        if (err_out != nullptr) {
            *err_out = "failed to start half-duplex serial bus";
        }
        return rc;
    }

    auto stop_devices_reverse = [this](uint32_t upto_idx) noexcept {
        for (uint32_t rev = upto_idx; rev > 0u; --rev) {
            const uint32_t node = topo_order_[rev - 1u];
            if (node == kTopoNodePower && dev_power_.enabled) {
                (void)cord_hal_device_stop(&dev_power_.dev);
            } else if (node == kTopoNodeBatL && dev_bat_l_.enabled) {
                (void)cord_hal_device_stop(&dev_bat_l_.dev);
            } else if (node == kTopoNodeBatR && dev_bat_r_.enabled) {
                (void)cord_hal_device_stop(&dev_bat_r_.dev);
            } else if (node == kTopoNodeIoAux && dev_io_aux_.enabled) {
                (void)cord_hal_device_stop(&dev_io_aux_.dev);
            }
        }
    };

    /* 按拓扑正序启动各通用设备实例；任一失败按逆序回滚并停总线 */
    for (uint32_t i = 0u; i < topo_count_; ++i) {
        DeviceSlot* s = nullptr;
        if (topo_order_[i] == kTopoNodePower) {
            s = &dev_power_;
        } else if (topo_order_[i] == kTopoNodeBatL) {
            s = &dev_bat_l_;
        } else if (topo_order_[i] == kTopoNodeBatR) {
            s = &dev_bat_r_;
        } else if (topo_order_[i] == kTopoNodeIoAux) {
            s = &dev_io_aux_;
        }
        if (s != nullptr && s->enabled) {
            rc = cord_hal_device_start(&s->dev);
            if (rc != CORD_OK) {
                stop_devices_reverse(i);
                serial_bus_->stop();
                if (err_out != nullptr) {
                    *err_out = "failed to start peripheral device instance";
                }
                return rc;
            }
        }
    }

    rc = rpc_host_->start();
    if (rc != CORD_OK) {
        stop_devices_reverse(topo_count_);
        serial_bus_->stop();
        if (err_out != nullptr) {
            *err_out = "failed to start periphd RPC host";
        }
        return rc;
    }

    running_.store(true, std::memory_order_release);
    if (::pthread_create(&io_thread_, nullptr, &PeriphdRuntime::io_thread_entry, this) != 0) {
        running_.store(false, std::memory_order_release);
        rpc_host_->stop();
        stop_devices_reverse(topo_count_);
        serial_bus_->stop();
        if (err_out != nullptr) {
            *err_out = "failed to spawn periphd io thread";
        }
        return CORD_ERR_IO;
    }
    io_thread_started_ = true;
    return CORD_OK;
}

void PeriphdRuntime::stop() noexcept {
    running_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lk(rail_mu_);
        rail_cv_.notify_all();
    }
    if (io_thread_started_) {
        (void)::pthread_join(io_thread_, nullptr);
        io_thread_started_ = false;
    }
    /* 按拓扑逆序停用各通用设备实例 */
    for (uint32_t rev = topo_count_; rev > 0u; --rev) {
        const uint32_t node = topo_order_[rev - 1u];
        if (node == kTopoNodePower && dev_power_.enabled) {
            (void)cord_hal_device_stop(&dev_power_.dev);
        } else if (node == kTopoNodeBatL && dev_bat_l_.enabled) {
            (void)cord_hal_device_stop(&dev_bat_l_.dev);
        } else if (node == kTopoNodeBatR && dev_bat_r_.enabled) {
            (void)cord_hal_device_stop(&dev_bat_r_.dev);
        } else if (node == kTopoNodeIoAux && dev_io_aux_.enabled) {
            (void)cord_hal_device_stop(&dev_io_aux_.dev);
        }
    }
    if (rpc_host_) {
        rpc_host_->stop();
    }
    if (serial_bus_) {
        serial_bus_->stop();
    }
    if (safety_client_) {
        safety_client_->close();
    }
}

void* PeriphdRuntime::io_thread_entry(void* arg) noexcept {
    auto* self = static_cast<PeriphdRuntime*>(arg);
    if (self != nullptr) {
        apply_housekeeping_affinity(self->cfg_.housekeeping_cpus);
        (void)::pthread_setname_np(::pthread_self(), "cord-periph-io");
        self->io_loop();
    }
    return nullptr;
}

int32_t PeriphdRuntime::transact_frame(const cord_hal_frame_t& tx_frame, cord_hal_frame_t& out_rx_frame,
                                       uint32_t timeout_ms) noexcept {
    if (!running_.load(std::memory_order_acquire)) {
        return CORD_ERR_AGAIN;
    }
    if (!serial_bus_ || tx_frame.len == 0u || tx_frame.len > cord::bus::kMaxTxnPayloadBytes) {
        return CORD_ERR_INVAL;
    }
    const uint32_t resp_ms = (timeout_ms == 0u) ? 40u : timeout_ms;
    const uint32_t eff_inter_us =
        compute_effective_inter_byte_us(cfg_.inter_byte_timeout_us, cfg_.baudrate_bps);
    const uint32_t txn_budget_ms = compute_txn_budget_ms(resp_ms, cfg_.baudrate_bps, eff_inter_us);

    cord::bus::BusTxnReq req{};
    req.op = cord::bus::TxnOp::kRawFrame;
    req.timeout_ms = txn_budget_ms;
    req.data_bytes = tx_frame.len;
    std::memcpy(req.data, tx_frame.data, tx_frame.len);

    uint32_t req_id = 0u;
    const int32_t src = serial_bus_->submit_req(req, req_id);
    if (src != CORD_OK) {
        return src;
    }

    auto extract_resp = [&](const cord::bus::BusTxnResp& resp) -> int32_t {
        if (resp.status == cord::bus::TxnStatus::kCompleted && resp.err_code == CORD_OK) {
            std::memset(&out_rx_frame, 0, sizeof(out_rx_frame));
            out_rx_frame.stamp_mono_ns = cord_now_mono_ns();
            out_rx_frame.id = tx_frame.id;
            out_rx_frame.bus_kind = CORD_HAL_BUS_KIND_SERIAL;
            out_rx_frame.len = resp.data_bytes;
            if (resp.data_bytes > 0u) {
                std::memcpy(out_rx_frame.data, resp.data, resp.data_bytes);
            }
            return CORD_OK;
        }
        return (resp.err_code != CORD_OK) ? resp.err_code : CORD_ERR_TIMEOUT;
    };

    const uint64_t deadline_ns =
        cord_now_mono_ns() + (static_cast<uint64_t>(txn_budget_ms) + 20ull) * 1000000ull;
    while (running_.load(std::memory_order_acquire)) {
        cord::bus::BusTxnResp resp{};
        const int32_t prc = serial_bus_->poll_req(req_id, resp);
        if (prc == CORD_ERR_AGAIN) {
            if (cord_now_mono_ns() >= deadline_ns) {
                /* SCHED_OTHER 调度抖动后必须补一次收尾 poll_req，回收已转 kStateDone 的 TxnPool 槽 */
                cord::bus::BusTxnResp final_resp{};
                const int32_t frc = serial_bus_->poll_req(req_id, final_resp);
                if (frc == CORD_OK) {
                    return extract_resp(final_resp);
                }
                return CORD_ERR_TIMEOUT;
            }
            sleep_ms(1u);
            continue;
        }
        if (prc != CORD_OK) {
            return prc;
        }
        return extract_resp(resp);
    }
    /* 停机退出前顺手回收已完成槽位 */
    cord::bus::BusTxnResp stop_resp{};
    (void)serial_bus_->poll_req(req_id, stop_resp);
    return CORD_ERR_AGAIN;
}

RailRpcResult PeriphdRuntime::enqueue_rail_request(bool set_full_mask, uint32_t rail_mask, uint32_t rail_idx,
                                                   bool rail_enable, uint32_t timeout_ms) noexcept {
    /* RPC 线程绝不裸读 io_thread 私有影子态，降级/忙/超时回报一律走 diag_mu_ 只读快照 */
    const auto fallback_result = [this](int32_t st) {
        const PeriphdDiagSnapshot snap = diag_snapshot();
        return RailRpcResult{st, snap.rail_enable_mask, snap.rail_known_mask};
    };

    std::unique_lock<std::mutex> lk(rail_mu_);
    if (!running_.load(std::memory_order_acquire)) {
        lk.unlock();
        return fallback_result(CORD_ERR_AGAIN);
    }
    /* 上一笔请求仍在执行或待取时拒绝新请求，彻底杜绝超时后旧结果劫持新请求 */
    if (pending_rail_.active || pending_rail_.in_flight) {
        lk.unlock();
        return fallback_result(CORD_ERR_BUSY);
    }

    const uint64_t my_seq = next_rail_req_seq_++;
    pending_rail_ = PendingRailOp{};
    pending_rail_.active = true;
    pending_rail_.in_flight = false;
    pending_rail_.req_seq = my_seq;
    pending_rail_.set_full_mask = set_full_mask;
    pending_rail_.rail_mask = rail_mask;
    pending_rail_.rail_idx = rail_idx;
    pending_rail_.rail_enable = rail_enable;
    pending_rail_.completed = false;
    rail_cv_.notify_one();

    const bool done = rail_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [this, my_seq]() {
        return (pending_rail_.completed && pending_rail_.req_seq == my_seq) ||
               !running_.load(std::memory_order_acquire);
    });
    if (!done || !pending_rail_.completed || pending_rail_.req_seq != my_seq) {
        if (pending_rail_.req_seq == my_seq) {
            pending_rail_.active = false;
        }
        lk.unlock();
        return fallback_result(CORD_ERR_TIMEOUT);
    }
    const RailRpcResult res = pending_rail_.result;
    pending_rail_.active = false;
    pending_rail_.completed = false;
    return res;
}

void PeriphdRuntime::process_pending_rail_op() noexcept {
    PendingRailOp local{};
    {
        std::lock_guard<std::mutex> lk(rail_mu_);
        if (!pending_rail_.active || pending_rail_.completed || pending_rail_.in_flight) {
            return;
        }
        pending_rail_.in_flight = true;
        local = pending_rail_;
    }

    RailRpcResult res{};
    const uint32_t rail_count =
        (cfg_.power_rail_count >= 1u && cfg_.power_rail_count <= 16u) ? cfg_.power_rail_count : 4u;
    const uint32_t valid_bits = (rail_count >= 16u) ? 0xFFFFu : ((1u << rail_count) - 1u);

    if (!running_.load(std::memory_order_acquire)) {
        res.status = CORD_ERR_AGAIN;
        res.applied_mask = shadow_rail_desired_mask_;
        res.known_mask = shadow_rail_known_mask_;
    } else if (!dev_power_.enabled) {
        res.status = CORD_ERR_UNSUPPORTED;
        res.applied_mask = shadow_rail_desired_mask_;
        res.known_mask = shadow_rail_known_mask_;
    } else if ((local.set_full_mask && (local.rail_mask & ~valid_bits) != 0u) ||
               (!local.set_full_mask && local.rail_idx >= rail_count)) {
        /* 严格与配置 power_rail_count 对齐，杜绝 4+ 号轨被下轮 poll 抹 0 误断电 */
        res.status = CORD_ERR_RANGE;
        res.applied_mask = shadow_rail_desired_mask_;
        res.known_mask = shadow_rail_known_mask_;
    } else if (!local.set_full_mask && !power_polled_once_) {
        /* 首轮 poll_power_board 完成前拒单轨 RMW，防重启首拍用全 0 影子掩码误关其它带电轨 */
        res.status = CORD_ERR_AGAIN;
        res.applied_mask = shadow_rail_desired_mask_;
        res.known_mask = shadow_rail_known_mask_;
    } else {
        uint32_t target_mask = shadow_rail_desired_mask_;
        if (local.set_full_mask) {
            target_mask = local.rail_mask & valid_bits;
        } else {
            const uint32_t bit = 1u << local.rail_idx;
            if (local.rail_enable) {
                target_mask |= bit;
            } else {
                target_mask &= ~bit;
            }
        }

        cord_periph_tx_cmd_t cmd{};
        cmd.struct_size = static_cast<uint32_t>(sizeof(cmd));
        cmd.op = CORD_PERIPH_TX_OP_SET_RAIL_MASK;
        cmd.rail_enable_mask = target_mask;

        cord_hal_frame_t tx_f{};
        uint32_t tx_cnt = 0u;
        int32_t rc = dev_power_.dev.periph_ops->tx_encode(dev_power_.dev.tx_ctx, &cmd, sizeof(cmd), &tx_f, 1u,
                                                          &tx_cnt);
        if (rc == CORD_OK && tx_cnt == 1u) {
            cord_hal_device_note_tx(&dev_power_.dev);
            cord_hal_frame_t rx_f{};
            rc = transact_frame(tx_f, rx_f, cfg_.resp_timeout_ms);
            if (rc == CORD_OK) {
                cord_power_state_t dummy{};
                uint32_t rx_flags = 0u;
                rc = dev_power_.dev.periph_ops->rx_decode(dev_power_.dev.rx_ctx, &rx_f, &dummy, sizeof(dummy),
                                                          &rx_flags);
                if (rc == CORD_OK && rx_flags != 0u) {
                    /* 收到 Modbus 异常帧(0x86)或滞后读包而非 0x06 写回显，绝不伪造成功 */
                    rc = ((dummy.status_flags & CORD_SENSOR_F_FAULT) != 0u) ? CORD_ERR_IO : CORD_ERR_CORRUPT;
                }
            }
            /* 仅硬件明确确认写入后才推进 io_thread 私有影子态，防止超时失败污染带电状态 */
            if (rc == CORD_OK) {
                shadow_rail_desired_mask_ = target_mask;
                shadow_rail_known_mask_ |= valid_bits;
            }
        }
        res.status = rc;
        res.applied_mask = shadow_rail_desired_mask_;
        res.known_mask = shadow_rail_known_mask_;
    }

    {
        std::lock_guard<std::mutex> lk(rail_mu_);
        if (pending_rail_.req_seq == local.req_seq) {
            pending_rail_.in_flight = false;
            if (pending_rail_.active) {
                pending_rail_.result = res;
                pending_rail_.completed = true;
                rail_cv_.notify_all();
            }
        } else {
            pending_rail_.in_flight = false;
        }
    }
}

void PeriphdRuntime::process_io_aux_cmd() noexcept {
    if (!running_.load(std::memory_order_acquire) || !dev_io_aux_.enabled || !ch_io_cmd_open_) {
        return;
    }
    /* 每拍最多排空 4 帧，避免快速下发 IO 时 50-200ms 队列积压 */
    constexpr uint32_t kMaxIoCmdPerCycle = 4u;
    for (uint32_t i = 0u; i < kMaxIoCmdPerCycle && running_.load(std::memory_order_acquire); ++i) {
        cord_io_bank_t cmd_pod{};
        cord_frame_meta_t meta CORD_FRAME_META_INIT;
        uint32_t missed = 0u;
        const int32_t rc =
            cord_chan_read_next(&ch_io_cmd_, &io_cmd_cursor_, &cmd_pod, sizeof(cmd_pod), &meta, &missed);
        if (rc != CORD_OK) {
            break;
        }

        cord_periph_tx_cmd_t pcmd{};
        pcmd.struct_size = static_cast<uint32_t>(sizeof(pcmd));
        pcmd.op = CORD_PERIPH_TX_OP_SET_IO_BANK;
        pcmd.io_cmd = cmd_pod;

        cord_hal_frame_t tx_f{};
        uint32_t tx_cnt = 0u;
        if (dev_io_aux_.dev.periph_ops->tx_encode(dev_io_aux_.dev.tx_ctx, &pcmd, sizeof(pcmd), &tx_f, 1u,
                                                  &tx_cnt) == CORD_OK &&
            tx_cnt == 1u) {
            cord_hal_device_note_tx(&dev_io_aux_.dev);
            cord_hal_frame_t rx_f{};
            (void)transact_frame(tx_f, rx_f, cfg_.resp_timeout_ms);
        }
    }
}

void PeriphdRuntime::poll_power_board(uint64_t now_ns) noexcept {
    if (!running_.load(std::memory_order_acquire) || !dev_power_.enabled) {
        return;
    }
    cord_hal_frame_t tx_f{};
    uint32_t tx_cnt = 0u;
    if (dev_power_.dev.periph_ops->tx_encode(dev_power_.dev.tx_ctx, nullptr, 0u, &tx_f, 1u, &tx_cnt) !=
            CORD_OK ||
        tx_cnt != 1u) {
        return;
    }

    cord_hal_device_note_tx(&dev_power_.dev);
    cord_hal_frame_t rx_f{};
    const int32_t trc = transact_frame(tx_f, rx_f, cfg_.resp_timeout_ms);
    cord_power_state_t next = last_power_;
    bool decoded_ok = false;

    if (trc == CORD_OK) {
        uint32_t rx_flags = 0u;
        if (dev_power_.dev.periph_ops->rx_decode(dev_power_.dev.rx_ctx, &rx_f, &next, sizeof(next),
                                                 &rx_flags) == CORD_OK &&
            (rx_flags & CORD_RX_F_COMMIT) != 0u) {
            decoded_ok = true;
            cord_hal_device_note_rx(&dev_power_.dev, now_ns);
            /* 无硬件回读的电源轨由本 io_thread 私有影子状态补齐并单向发布 */
            const uint32_t hw_known = next.rail_known_mask;
            const uint32_t shadow_only = shadow_rail_known_mask_ & ~hw_known;
            next.rail_enable_mask =
                (next.rail_enable_mask & hw_known) | (shadow_rail_desired_mask_ & shadow_only);
            next.rail_known_mask = hw_known | shadow_only;
            shadow_rail_known_mask_ = next.rail_known_mask;
            shadow_rail_desired_mask_ = next.rail_enable_mask;

            cord_hal_safety_din_t din{};
            if (dev_power_.dev.periph_ops->read_safety_din(dev_power_.dev.rx_ctx, &din) == CORD_OK &&
                (din.din_valid_mask & 0x1u) != 0u) {
                last_hw_estop_asserted_ = (din.hw_estop_asserted != 0u);
            }
        }
    }

    if (!decoded_ok) {
        /* 慢串口超时/拔线：只标 STALE 告警，绝不误升级全局急停 */
        cord_hal_device_note_timeout(&dev_power_.dev);
        next.stamp_mono_ns = now_ns;
        next.update_seq = last_power_.update_seq + 1u;
        next.hal_session_id = cfg_.hal_session_id;
        next.board_id = 1u;
        next.status_flags = (next.status_flags & ~CORD_SENSOR_F_VALID) | CORD_SENSOR_F_STALE;
        next.fault_code = CORD_FAULT_BUS_PERIPH_STALE;
        next.rail_enable_mask = shadow_rail_desired_mask_;
        next.rail_known_mask = shadow_rail_known_mask_;
        last_hw_estop_asserted_ = false;
    }

    if (!running_.load(std::memory_order_acquire)) {
        return;
    }
    power_polled_once_ = true;
    last_power_ = next;
    cord_frame_meta_t meta CORD_FRAME_META_INIT;
    meta.write_mono_ns = now_ns;
    meta.writer_session_id = cfg_.hal_session_id;
    (void)cord_chan_write(&ch_power_, &last_power_, sizeof(last_power_), &meta);
}

void PeriphdRuntime::poll_battery(DeviceSlot& slot, cord_chan_t& chan, cord_battery_state_t& cached,
                                  uint32_t battery_id, uint64_t now_ns) noexcept {
    if (!running_.load(std::memory_order_acquire) || !slot.enabled) {
        return;
    }
    cord_hal_frame_t tx_f{};
    uint32_t tx_cnt = 0u;
    if (slot.dev.periph_ops->tx_encode(slot.dev.tx_ctx, nullptr, 0u, &tx_f, 1u, &tx_cnt) != CORD_OK ||
        tx_cnt != 1u) {
        return;
    }

    cord_hal_device_note_tx(&slot.dev);
    cord_hal_frame_t rx_f{};
    const int32_t trc = transact_frame(tx_f, rx_f, cfg_.resp_timeout_ms);
    cord_battery_state_t next = cached;
    bool decoded_ok = false;

    if (trc == CORD_OK) {
        uint32_t rx_flags = 0u;
        if (slot.dev.periph_ops->rx_decode(slot.dev.rx_ctx, &rx_f, &next, sizeof(next), &rx_flags) ==
                CORD_OK &&
            (rx_flags & CORD_RX_F_COMMIT) != 0u) {
            decoded_ok = true;
            cord_hal_device_note_rx(&slot.dev, now_ns);
        }
    }

    if (!decoded_ok) {
        cord_hal_device_note_timeout(&slot.dev);
        next.stamp_mono_ns = now_ns;
        next.update_seq = cached.update_seq + 1u;
        next.hal_session_id = cfg_.hal_session_id;
        next.battery_id = battery_id;
        next.status_flags = (next.status_flags & ~CORD_SENSOR_F_VALID) | CORD_SENSOR_F_STALE;
        if (slot.dev.consecutive_timeouts >= kRemovableAbsentThreshold) {
            next.status_flags |= CORD_SENSOR_F_REMOVABLE_ABSENT;
            next.presence_state = 0u;
        }
        next.fault_code = CORD_FAULT_BUS_PERIPH_STALE;
    }

    if (!running_.load(std::memory_order_acquire)) {
        return;
    }
    cached = next;
    cord_frame_meta_t meta CORD_FRAME_META_INIT;
    meta.write_mono_ns = now_ns;
    meta.writer_session_id = cfg_.hal_session_id;
    (void)cord_chan_write(&chan, &cached, sizeof(cached), &meta);
}

void PeriphdRuntime::poll_io_bank(uint64_t now_ns) noexcept {
    if (!running_.load(std::memory_order_acquire) || !dev_io_aux_.enabled) {
        return;
    }
    cord_hal_frame_t tx_f{};
    uint32_t tx_cnt = 0u;
    if (dev_io_aux_.dev.periph_ops->tx_encode(dev_io_aux_.dev.tx_ctx, nullptr, 0u, &tx_f, 1u, &tx_cnt) !=
            CORD_OK ||
        tx_cnt != 1u) {
        return;
    }

    cord_hal_device_note_tx(&dev_io_aux_.dev);
    cord_hal_frame_t rx_f{};
    const int32_t trc = transact_frame(tx_f, rx_f, cfg_.resp_timeout_ms);
    cord_io_bank_t next = last_io_;
    bool decoded_ok = false;

    if (trc == CORD_OK) {
        uint32_t rx_flags = 0u;
        if (dev_io_aux_.dev.periph_ops->rx_decode(dev_io_aux_.dev.rx_ctx, &rx_f, &next, sizeof(next),
                                                  &rx_flags) == CORD_OK &&
            (rx_flags & CORD_RX_F_COMMIT) != 0u) {
            decoded_ok = true;
            cord_hal_device_note_rx(&dev_io_aux_.dev, now_ns);
        }
    }

    if (!decoded_ok) {
        cord_hal_device_note_timeout(&dev_io_aux_.dev);
        next.stamp_mono_ns = now_ns;
        next.update_seq = last_io_.update_seq + 1u;
        next.hal_session_id = cfg_.hal_session_id;
        next.bank_id = 1u;
        next.status_flags = (next.status_flags & ~CORD_SENSOR_F_VALID) | CORD_SENSOR_F_STALE;
        next.fault_code = CORD_FAULT_BUS_PERIPH_STALE;
    }

    if (!running_.load(std::memory_order_acquire)) {
        return;
    }
    last_io_ = next;
    cord_frame_meta_t meta CORD_FRAME_META_INIT;
    meta.write_mono_ns = now_ns;
    meta.writer_session_id = cfg_.hal_session_id;
    (void)cord_chan_write(&ch_io_state_, &last_io_, sizeof(last_io_), &meta);
}

void PeriphdRuntime::publish_safety(uint64_t now_ns) noexcept {
    if (!safety_client_) {
        return;
    }
    uint32_t fault_bits = 0u;
    if ((last_power_.status_flags & (CORD_SENSOR_F_STALE | CORD_SENSOR_F_FAULT)) != 0u) {
        fault_bits |= (1u << 0);
    }
    if ((last_bat_l_.status_flags & (CORD_SENSOR_F_STALE | CORD_SENSOR_F_FAULT)) != 0u) {
        fault_bits |= (1u << 1);
    }
    if ((last_bat_r_.status_flags & (CORD_SENSOR_F_STALE | CORD_SENSOR_F_FAULT)) != 0u) {
        fault_bits |= (1u << 2);
    }
    if ((last_io_.status_flags & (CORD_SENSOR_F_STALE | CORD_SENSOR_F_FAULT)) != 0u) {
        fault_bits |= (1u << 3);
    }
    const bool fault_active = (fault_bits != 0u);
    (void)safety_client_->publish(last_hw_estop_asserted_, fault_active, fault_bits, now_ns);
}

void PeriphdRuntime::update_diag_snapshot() noexcept {
    cord_hal_bus_diag_t bdiag{};
    if (serial_bus_) {
        (void)serial_bus_->get_diag(bdiag);
    }
    const SafetyClientStats sstats = safety_client_ ? safety_client_->stats() : SafetyClientStats{};

    std::lock_guard<std::mutex> lk(diag_mu_);
    diag_snap_.bus_state = bdiag.bus_state;
    diag_snap_.tx_frames = bdiag.tx_frames;
    diag_snap_.rx_frames = bdiag.rx_frames;
    diag_snap_.rx_errors = bdiag.rx_errors;
    diag_snap_.rail_enable_mask = shadow_rail_desired_mask_;
    diag_snap_.rail_known_mask = shadow_rail_known_mask_;
    diag_snap_.power_status_flags = last_power_.status_flags;
    diag_snap_.battery_l_status_flags = last_bat_l_.status_flags;
    diag_snap_.battery_r_status_flags = last_bat_r_.status_flags;
    diag_snap_.io_aux_status_flags = last_io_.status_flags;
    diag_snap_.safety_connected = sstats.connected;
    diag_snap_.safety_rebind_count = sstats.rebind_count;
    diag_snap_.poll_cycles = poll_cycles_;
    safety_snap_ = sstats;
}

void PeriphdRuntime::io_loop() noexcept {
    /* 启动首拍先完成一次电源板硬件轮询再放行单轨 RMW RPC，防止全 0 影子掩码误关其它带电轨 */
    if (running_.load(std::memory_order_acquire)) {
        poll_power_board(cord_now_mono_ns());
    }
    while (running_.load(std::memory_order_acquire)) {
        const uint64_t cycle_start_ns = cord_now_mono_ns();

        process_pending_rail_op();
        if (!running_.load(std::memory_order_acquire)) {
            break;
        }
        process_io_aux_cmd();
        if (!running_.load(std::memory_order_acquire)) {
            break;
        }

        const uint64_t now_ns = cord_now_mono_ns();
        poll_power_board(now_ns);
        if (!running_.load(std::memory_order_acquire)) {
            break;
        }
        poll_battery(dev_bat_l_, ch_bat_l_, last_bat_l_, 1u, cord_now_mono_ns());
        if (!running_.load(std::memory_order_acquire)) {
            break;
        }
        poll_battery(dev_bat_r_, ch_bat_r_, last_bat_r_, 2u, cord_now_mono_ns());
        if (!running_.load(std::memory_order_acquire)) {
            break;
        }
        poll_io_bank(cord_now_mono_ns());
        if (!running_.load(std::memory_order_acquire)) {
            break;
        }

        publish_safety(cord_now_mono_ns());
        poll_cycles_ += 1u;
        update_diag_snapshot();

        const uint64_t elapsed_ms = (cord_now_mono_ns() - cycle_start_ns) / 1000000ull;
        if (elapsed_ms < cfg_.poll_period_ms && running_.load(std::memory_order_acquire)) {
            const uint32_t remain_ms = cfg_.poll_period_ms - static_cast<uint32_t>(elapsed_ms);
            std::unique_lock<std::mutex> lk(rail_mu_);
            (void)rail_cv_.wait_for(lk, std::chrono::milliseconds(remain_ms), [this]() {
                return !running_.load(std::memory_order_acquire) ||
                       (pending_rail_.active && !pending_rail_.completed);
            });
        }
    }
}

PeriphdDiagSnapshot PeriphdRuntime::diag_snapshot() const noexcept {
    std::lock_guard<std::mutex> lk(diag_mu_);
    return diag_snap_;
}

SafetyClientStats PeriphdRuntime::safety_stats() const noexcept {
    std::lock_guard<std::mutex> lk(diag_mu_);
    return safety_snap_;
}

}  // namespace cord::periphd
