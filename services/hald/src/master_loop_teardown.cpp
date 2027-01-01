/**
 * @file master_loop_teardown.cpp
 * @brief MasterLoop 三段式静默排空与对外线程安全方法实现。
 */

#include "master_loop_internal.hpp"

#include <cord/error.h>

#include <array>
#include <cstring>
#include <string>

namespace cord::hald {

void MasterLoop::Impl::reset_group_fault_latches() {
    group_fault_summary = 0u;
    for (GroupRuntime& group : groups) {
        group.faulted = false;
        group.fault_code = 0u;
        group.timeout_holding = false;
        group.stale_since_ns = 0u;
        group.cmd_busy_streak = 0u;
    }
    for (TransformRuntime& rt : transforms) {
        core::mech_group_init(rt.mech_state, rt.default_bypass);
        rt.has_last_valid = false;
        rt.hold_this_tick = false;
        rt.last_diag_status = 0xFFFFFFFFu;
    }
}

int32_t MasterLoop::Impl::teardown_impl() {
    if (torn_down) {
        return CORD_OK;
    }
    const uint64_t now = now_ns();
    if (!initialized || backend_ctx == nullptr) {
        cleanup_partial_init();
        torn_down = true;
        publish_status(now);
        return CORD_OK;
    }
    /* 阶段 1：停准入（递增 epoch 并置 CMD_INHIBIT） */
    admitting = false;
    stop_admission_requested.store(false, std::memory_order_relaxed);
    const uint32_t before_epoch = fsm.active_epoch();
    if (fsm.state() != CORD_FSM_DISABLED && fsm.state() != CORD_FSM_ESTOP) {
        core::FsmTickInputs fin = last_fsm_inputs;
        fin.now_mono_ns = now;
        fin.calib_corrupt_locked = calib.corrupt_locked;
        fin.cal_tx_busy = cal_tx.busy();
        (void)fsm.request_state(CORD_FSM_DISABLED, fin, false);
    }
    teardown_epoch = (fsm.active_epoch() > before_epoch) ? fsm.active_epoch() : (before_epoch + 1u);
    teardown_epoch_active = true;
    sync_revision_from_fsm();
    step_write_safety_page(now);
    /* 阶段 2：结算在途失能帧（保持总线与映射存活） */
    if (backend_ops != nullptr && backend_ops->get_bus_diag != nullptr) {
        (void)backend_ops->get_bus_diag(backend_ctx, bus_diags.data(), num_buses());
    }
    std::array<uint32_t, kHalMaxBuses> baseline{};
    std::array<bool, kHalMaxBuses> bus_done{};
    for (uint32_t b = 0u; b < num_buses(); ++b) {
        baseline[b] = min_seq_on_bus(b, false);
        bus_done[b] = false;
    }
    const uint64_t phase_start = now_ns();
    for (uint32_t iter = 0u; iter < 2000u; ++iter) {
        bool all_done = true;
        for (uint32_t b = 0u; b < num_buses(); ++b) {
            if (bus_done[b]) {
                continue;
            }
            if (busy_dead(b, bus_diags)) {
                bus_done[b] = true;
                continue;
            }
            const uint64_t bus_limit_ns = static_cast<uint64_t>(bus_timeout_ns(b)) * 1000000ULL;
            if (now_ns() >= phase_start && (now_ns() - phase_start) >= bus_limit_ns) {
                bus_done[b] = true;
                continue;
            }
            all_done = false;
        }
        if (all_done) {
            break;
        }
        for (uint32_t i = 0u; i < num_axes(); ++i) {
            cord_hal_mech_cmd_t disable{};
            disable.mode = CORD_ACT_MODE_DISABLE;
            axis_cmds_out[i] = disable;
        }
        cord_hal_si_cmd_t cmd{};
        cmd.actuators = axis_cmds_out.data();
        cmd.actuator_count = num_axes();
        int64_t pll = 0;
        if (backend_ops->write_all != nullptr) {
            (void)backend_ops->write_all(backend_ctx, &cmd, &pll);
        }
        cord_hal_tx_receipt_t post[kHalMaxAxes];
        std::memset(post, 0, sizeof(post));
        if (backend_ops->get_tx_receipts != nullptr) {
            (void)backend_ops->get_tx_receipts(backend_ctx, post, num_axes());
        }
        for (uint32_t b = 0u; b < num_buses(); ++b) {
            if (bus_done[b]) {
                continue;
            }
            bool mode_ok = true;
            bool any = false;
            uint32_t min_delta = 0xFFFFFFFFu;
            for (uint32_t i = 0u; i < num_axes(); ++i) {
                if (axes[i].bus_index != b) {
                    continue;
                }
                any = true;
                if (post[i].online == 0u) {
                    continue;
                }
                if (post[i].actual_sent_mode != CORD_ACT_MODE_DISABLE) {
                    mode_ok = false;
                }
                const uint32_t delta = post[i].tx_disable_seq - baseline[b];
                if (delta < min_delta) {
                    min_delta = delta;
                }
            }
            if (!any) {
                bus_done[b] = true;
            } else if (mode_ok && min_delta >= 2u) {
                bus_done[b] = true;
            }
        }
        if (clock != nullptr && clock->wait_next_tick != nullptr) {
            uint64_t actual = 0u;
            const uint64_t target = now_ns() + static_cast<uint64_t>(cycle_us) * 1000ULL;
            (void)clock->wait_next_tick(clock->ctx, target, 0, &actual);
        }
    }
    /* 阶段 3：DAG 逆序释放（quiesce_tx → stop 后端 → 关闭通道/安全页 → 销毁后端） */
    if (backend_ops != nullptr && backend_ops->quiesce_tx != nullptr) {
        for (uint32_t b = 0u; b < num_buses(); ++b) {
            if (busy_dead(b, bus_diags)) {
                continue;
            }
            (void)backend_ops->quiesce_tx(backend_ctx, b);
        }
    }
    if (backend_ops != nullptr && backend_ops->stop != nullptr && backend_started) {
        backend_ops->stop(backend_ctx);
        backend_started = false;
    }
    cal_tx.abort();
    pending_cal_valid = false;
    close_channels();
    step_write_safety_page(now_ns());
    if (safety_open) {
        cord_safety_close(&safety_handle);
        safety_open = false;
    }
    if (safety_global_open) {
        cord_safety_close(&safety_global_handle);
        safety_global_open = false;
    }
    if (owns_backend_ctx && backend_ops != nullptr && backend_ops->destroy != nullptr &&
        backend_ctx != nullptr) {
        backend_ops->destroy(backend_ctx);
    }
    backend_ctx = nullptr;
    owns_backend_ctx = false;
    for (TransformRuntime& rt : transforms) {
        if (rt.ops != nullptr && rt.ctx != nullptr) {
            rt.ops->destroy(rt.ctx);
            rt.ctx = nullptr;
        }
    }
    torn_down = true;
    publish_status(now_ns());
    return CORD_OK;
}

MasterLoop::MasterLoop() : impl_(new Impl()) {
}

MasterLoop::~MasterLoop() {
    if (impl_ != nullptr) {
        (void)impl_->teardown_impl();
        delete impl_;
        impl_ = nullptr;
    }
}

void MasterLoop::shutdown() noexcept {
    if (impl_ != nullptr) {
        (void)impl_->teardown_impl();
    }
}

int32_t MasterLoop::step_once() {
    if (impl_ == nullptr || !impl_->initialized || impl_->torn_down) {
        return CORD_ERR_PERM;
    }
    (void)impl_->step_impl();
    return CORD_OK;
}

int32_t MasterLoop::run(const std::atomic<bool>* stop_flag, uint32_t max_ticks) {
    if (impl_ == nullptr || !impl_->initialized) {
        return CORD_ERR_PERM;
    }
    uint64_t next_tick_ns = impl_->now_ns();
    uint32_t ticks = 0u;
    const uint64_t cycle_ns = static_cast<uint64_t>(impl_->cycle_us) * 1000ULL;
    for (;;) {
        if (stop_flag != nullptr && stop_flag->load(std::memory_order_acquire)) {
            break;
        }
        if (max_ticks != 0u && ticks >= max_ticks) {
            break;
        }
        next_tick_ns += cycle_ns;
        if (impl_->clock != nullptr && impl_->clock->wait_next_tick != nullptr) {
            uint64_t actual = 0u;
            const int32_t wrc = impl_->clock->wait_next_tick(impl_->clock->ctx, next_tick_ns, 0, &actual);
            if (wrc == CORD_OK && actual > next_tick_ns) {
                next_tick_ns = actual;
            }
        }
        if (stop_flag != nullptr && stop_flag->load(std::memory_order_acquire)) {
            break;
        }
        if (impl_->step_impl()) {
            ++ticks;
        } else {
            break;
        }
    }
    (void)impl_->teardown_impl();
    return CORD_OK;
}

int32_t MasterLoop::quiescent_teardown() {
    if (impl_ == nullptr) {
        return CORD_ERR_INVAL;
    }
    return impl_->teardown_impl();
}

void MasterLoop::request_fast_estop() noexcept {
    if (impl_ != nullptr) {
        impl_->fast_estop_requested.store(true, std::memory_order_release);
    }
}

void MasterLoop::request_stop_admission() noexcept {
    if (impl_ != nullptr) {
        impl_->stop_admission_requested.store(true, std::memory_order_release);
    }
}

bool MasterLoop::submit_ctrl(const CtrlRequest& request) noexcept {
    if (impl_ == nullptr) {
        return false;
    }
    return impl_->req_queue.try_push(request);
}

bool MasterLoop::pop_ctrl_reply(CtrlReply& reply) noexcept {
    if (impl_ == nullptr) {
        return false;
    }
    return impl_->reply_queue.try_pop(reply);
}

DomainStatus MasterLoop::snapshot_status() const {
    DomainStatus copy;
    if (impl_ == nullptr) {
        return copy;
    }
    for (uint32_t attempt = 0u; attempt < 256u; ++attempt) {
        const uint32_t idx = impl_->active_slot.load(std::memory_order_seq_cst) & detail::kStatusSlotMask;
        impl_->slot_readers[idx].fetch_add(1u, std::memory_order_seq_cst);
        if ((impl_->active_slot.load(std::memory_order_seq_cst) & detail::kStatusSlotMask) != idx) {
            impl_->slot_readers[idx].fetch_sub(1u, std::memory_order_seq_cst);
            continue;
        }
        copy = impl_->status_slots[idx];
        impl_->slot_readers[idx].fetch_sub(1u, std::memory_order_seq_cst);
        return copy;
    }
    const uint32_t idx = impl_->active_slot.load(std::memory_order_seq_cst) & detail::kStatusSlotMask;
    impl_->slot_readers[idx].fetch_add(1u, std::memory_order_seq_cst);
    copy = impl_->status_slots[idx];
    impl_->slot_readers[idx].fetch_sub(1u, std::memory_order_seq_cst);
    return copy;
}

uint32_t MasterLoop::fsm_state() const {
    return snapshot_status().fsm_state;
}

bool MasterLoop::admitting() const noexcept {
    return impl_ != nullptr && impl_->admitting;
}

bool MasterLoop::torn_down() const noexcept {
    return impl_ != nullptr && impl_->torn_down;
}

const LoadedRdt& MasterLoop::rdt() const {
    return impl_->rdt;
}

const LoadedCalibration& MasterLoop::calibration() const {
    return impl_->calib;
}

uint32_t MasterLoop::domain_id() const noexcept {
    return impl_ == nullptr ? 0u : impl_->domain_id;
}

uint32_t MasterLoop::domain_session_id() const noexcept {
    return impl_ == nullptr ? 0u : impl_->domain_session_id;
}

uint32_t MasterLoop::global_session_id() const noexcept {
    return impl_ == nullptr ? 0u : impl_->global_session_id;
}

uint32_t MasterLoop::axis_count() const noexcept {
    return impl_ == nullptr ? 0u : static_cast<uint32_t>(impl_->axes.size());
}

uint32_t MasterLoop::group_count() const noexcept {
    return impl_ == nullptr ? 0u : static_cast<uint32_t>(impl_->groups.size());
}

uint32_t MasterLoop::transform_count() const noexcept {
    return impl_ == nullptr ? 0u : static_cast<uint32_t>(impl_->transforms.size());
}

int32_t MasterLoop::find_axis_index(const std::string& device_name) const {
    if (impl_ == nullptr) {
        return -1;
    }
    return impl_->find_axis(device_name);
}

int32_t MasterLoop::find_transform_index(const std::string& transform_name) const {
    if (impl_ == nullptr) {
        return -1;
    }
    return impl_->find_transform(transform_name);
}

double MasterLoop::axis_zero_offset(uint32_t axis) const {
    if (impl_ == nullptr || axis >= impl_->axes.size()) {
        return 0.0;
    }
    return impl_->axes[axis].zero_offset;
}

double MasterLoop::axis_position_joint(uint32_t axis) const {
    if (impl_ == nullptr || axis >= impl_->axes.size()) {
        return 0.0;
    }
    return impl_->axes[axis].q;
}

double MasterLoop::calibration_zero(const std::string& device_name) const {
    if (impl_ == nullptr) {
        return 0.0;
    }
    return impl_->calib.zero_for(device_name);
}

uint32_t MasterLoop::calibration_entry_count() const {
    return impl_ == nullptr ? 0u : static_cast<uint32_t>(impl_->calib.entries.size());
}

double MasterLoop::calibration_entry_zero(uint32_t index) const {
    if (impl_ == nullptr || index >= impl_->calib.entries.size()) {
        return 0.0;
    }
    return impl_->calib.entries[index].zero_offset;
}

uint32_t MasterLoop::replay_injected_commands() const {
    if (impl_ == nullptr || impl_->backend_ops == nullptr || impl_->backend_ctx == nullptr) {
        return 0u;
    }
    return 0u;
}

uint32_t MasterLoop::replay_applied_states() const {
    return 0u;
}

}  // namespace cord::hald
