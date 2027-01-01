/**
 * @file control_service_host.cpp
 * @brief 控制面 SVC_RING 轮询、JSON 幂等信封、槽 0 急停快捷通路与标定慢写 worker。
 *
 * 唯一职责：非 RT 单线程轮询请求 + 独立 worker 执行标定 5 步原子写，
 * 保证槽 0 急停不被慢操作阻塞并直接置位 MasterLoop 原子急停标志。
 */

#include "control_service_host.hpp"

#include "manifest_writer.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace cord::hald {

namespace {

constexpr uint32_t kDedupCapacity = 128u;
constexpr uint32_t kSvcPollTimeoutMs = 2u;
constexpr uint32_t kServicePayloadCap = 65536u;

const char* reason_to_string(uint32_t reason) {
    switch (static_cast<CtrlReason>(reason)) {
    case CtrlReason::kOk:
        return "ok";
    case CtrlReason::kInvalidArgument:
        return "invalid_argument";
    case CtrlReason::kStateRejected:
        return "state_rejected";
    case CtrlReason::kRevisionConflict:
        return "revision_conflict";
    case CtrlReason::kSessionMismatch:
        return "session_mismatch";
    case CtrlReason::kNotSupported:
        return "not_supported";
    case CtrlReason::kBusy:
        return "busy";
    case CtrlReason::kHardwareFault:
        return "hardware_fault";
    }
    return "invalid_argument";
}

const char* fsm_state_name(uint32_t state) {
    switch (state) {
    case CORD_FSM_INIT:
        return "init";
    case CORD_FSM_DISABLED:
        return "disabled";
    case CORD_FSM_HOLDING:
        return "holding";
    case CORD_FSM_RUN:
        return "run";
    case CORD_FSM_FAULT:
        return "fault";
    case CORD_FSM_ESTOP:
        return "estop";
    default:
        return "unknown";
    }
}

std::string make_envelope(bool accepted, const char* reason, uint32_t revision, const std::string& message,
                          const std::string& extra_fields = {}) {
    std::string out;
    out.reserve(160u + extra_fields.size());
    out += "{\"accepted\":";
    out += accepted ? "true" : "false";
    out += ",\"reason_code\":\"";
    out += reason;
    out += "\",\"current_revision\":";
    out += std::to_string(revision);
    out += ",\"message\":\"";
    out += json::escape_string(message);
    out += "\"";
    if (!extra_fields.empty()) {
        out.push_back(',');
        out += extra_fields;
    }
    out.push_back('}');
    return out;
}

std::string fault_record_json(const core::FaultRecord& rec) {
    char hexbuf[32];
    std::snprintf(hexbuf, sizeof(hexbuf), "\"0x%08x\"", static_cast<unsigned int>(rec.fault_code));
    std::string out = "{\"stamp_mono_ns\":";
    out += std::to_string(rec.stamp_mono_ns);
    out += ",\"fault_code\":";
    out += hexbuf;
    out += ",\"severity\":";
    out += std::to_string(static_cast<uint32_t>(rec.severity));
    out += ",\"axis_or_bus\":";
    out += std::to_string(rec.axis_or_bus);
    out += ",\"vendor_code\":";
    out += std::to_string(rec.vendor_code);
    out += ",\"fsm_state\":";
    out += std::to_string(rec.fsm_state);
    out += ",\"epoch\":";
    out += std::to_string(rec.epoch);
    out.push_back('}');
    return out;
}

std::string request_id_string(const json::Value& root) {
    const json::Value* node = root.find("request_id");
    if (node == nullptr) {
        return {};
    }
    if (node->type == json::Type::kString) {
        return node->string_value;
    }
    if (node->type == json::Type::kNumber) {
        return node->raw_number;
    }
    return {};
}

uint32_t json_u32_field(const json::Value& root, const char* key, uint32_t fallback) {
    const json::Value* node = root.find(key);
    if (node == nullptr) {
        return fallback;
    }
    if (node->type == json::Type::kNumber) {
        if (node->raw_number.empty()) {
            return fallback;
        }
        errno = 0;
        char* end = nullptr;
        const unsigned long long v = std::strtoull(node->raw_number.c_str(), &end, 10);
        if (errno != 0 || end == nullptr || *end != '\0') {
            return fallback;
        }
        return static_cast<uint32_t>(v);
    }
    if (node->type == json::Type::kString) {
        errno = 0;
        char* end = nullptr;
        const unsigned long long v = std::strtoull(node->string_value.c_str(), &end, 10);
        if (errno != 0 || end == nullptr || *end != '\0') {
            return fallback;
        }
        return static_cast<uint32_t>(v);
    }
    return fallback;
}

bool json_has_field(const json::Value& root, const char* key) {
    return root.find(key) != nullptr;
}

bool json_bool_field(const json::Value& root, const char* key, bool fallback) {
    const json::Value* node = root.find(key);
    if (node == nullptr) {
        return fallback;
    }
    if (node->type == json::Type::kBool) {
        return node->bool_value;
    }
    if (node->type == json::Type::kNumber) {
        return node->number_value != 0.0;
    }
    return fallback;
}

uint32_t parse_state_field(const json::Value& root) {
    const json::Value* state = root.find("state");
    if (state == nullptr) {
        state = root.find("target_state");
    }
    if (state == nullptr) {
        return 0xFFFFFFFFu;
    }
    if (state->type == json::Type::kNumber) {
        if (state->number_value < 0.0 || state->number_value > 5.0) {
            return 0xFFFFFFFFu;
        }
        return static_cast<uint32_t>(state->number_value);
    }
    if (state->type == json::Type::kString) {
        const std::string& s = state->string_value;
        if (s == "init")
            return CORD_FSM_INIT;
        if (s == "disabled")
            return CORD_FSM_DISABLED;
        if (s == "holding")
            return CORD_FSM_HOLDING;
        if (s == "run")
            return CORD_FSM_RUN;
        if (s == "fault")
            return CORD_FSM_FAULT;
        if (s == "estop")
            return CORD_FSM_ESTOP;
    }
    return 0xFFFFFFFFu;
}

bool state_is_safety_degradation(const json::Value& root, const std::string& op) {
    if (op == "estop" || op == "shutdown_begin") {
        return true;
    }
    if (op == "state_set") {
        const uint32_t st = parse_state_field(root);
        return st == CORD_FSM_ESTOP || st == CORD_FSM_DISABLED;
    }
    return false;
}

}  // namespace

struct ControlServiceHost::Impl {
    enum class PendingStage : uint32_t {
        kNone = 0u,
        kWaitMaster = 1u,
        kWaitPrepare = 2u,
        kWaitWorker = 3u,
        kWaitCommit = 4u,
        kWaitAbort = 5u,
    };

    struct DedupEntry {
        bool valid = false;
        std::string request_id;
        std::string response;
    };

    struct Pending {
        bool active = false;
        cord_svc_token_t tok{};
        uint32_t call_id = 0u;
        std::string request_id;
        std::string op;
        PendingStage stage = PendingStage::kNone;
        uint32_t axis = 0u;
        bool calib_whole = false;
        double calib_zero = 0.0;
        bool has_calib_zero = false;
        std::array<double, kCtrlReplyMaxValues> calib_values{};
        std::array<uint32_t, kCtrlReplyMaxValues> calib_axes{};
        uint32_t calib_value_count = 0u;
        uint64_t deadline_ns = 0u;
        uint32_t crc = 0u;
        int32_t worker_status = 0;
    };

    Config cfg;
    MasterLoop* master = nullptr;
    cord_svc_t svc{};
    bool svc_open = false;
    std::atomic<bool> service_stop{false};
    std::thread service_thread;
    std::thread worker_thread;
    std::vector<char> req_buf;

    std::array<DedupEntry, kDedupCapacity> dedup{};
    uint32_t dedup_next = 0u;
    std::array<Pending, CORD_SVC_SLOT_COUNT> pending{};

    std::vector<std::string> axis_names;
    std::vector<std::string> axis_joint_types;
    std::vector<CalibrationEntry> calibration_entries;
    uint64_t start_mono_ns = 0u;

    std::mutex worker_mutex;
    std::condition_variable worker_cv;
    bool worker_has_job = false;
    bool worker_stop = false;
    uint32_t job_call_id = 0u;
    std::vector<CalibrationEntry> job_entries;
    std::string job_path;
    std::string job_robot_model;
    std::string job_calibration_hash;
    bool worker_done = false;
    uint32_t done_call_id = 0u;
    int32_t done_status = 0;
    uint32_t done_crc = 0u;
    std::atomic<uint32_t> test_slow_delay_ms{0u};
    std::atomic<bool> slow_worker_active{false};
    std::atomic<bool> worker_stop_requested{false};

    uint64_t clock_now_ns() const { return cord_now_mono_ns(); }

    void dedup_store(const std::string& request_id, const std::string& response) {
        if (request_id.empty()) {
            return;
        }
        DedupEntry& entry = dedup[dedup_next % kDedupCapacity];
        entry.valid = true;
        entry.request_id = request_id;
        entry.response = response;
        dedup_next = (dedup_next + 1u) % kDedupCapacity;
    }

    bool dedup_lookup(const std::string& request_id, std::string& response) const {
        if (request_id.empty()) {
            return false;
        }
        for (const DedupEntry& entry : dedup) {
            if (entry.valid && entry.request_id == request_id) {
                response = entry.response;
                return true;
            }
        }
        return false;
    }

    void reply_token(const cord_svc_token_t& tok, const std::string& response) {
        (void)cord_svc_reply(&svc, &tok, CORD_OK, response.data(), static_cast<uint32_t>(response.size()));
    }

    void finalize_pending(uint32_t slot, const std::string& response) {
        if (slot >= pending.size()) {
            return;
        }
        Pending& p = pending[slot];
        reply_token(p.tok, response);
        dedup_store(p.request_id, response);
        p.active = false;
        p.stage = PendingStage::kNone;
        p.deadline_ns = 0u;
    }

    void begin_pending(uint32_t slot, const cord_svc_token_t& tok, const std::string& request_id,
                       const std::string& op, PendingStage stage) {
        Pending& p = pending[slot];
        p = Pending{};
        p.active = true;
        p.tok = tok;
        p.call_id = tok.call_id;
        p.request_id = request_id;
        p.op = op;
        p.stage = stage;
        const uint32_t timeout_ms = (tok.timeout_ms == 0u) ? 50u : tok.timeout_ms;
        p.deadline_ns =
            clock_now_ns() + static_cast<uint64_t>(std::max<uint32_t>(timeout_ms, 50u)) * 1000000ULL;
    }

    void submit_ctrl_and_pend(uint32_t slot, const CtrlRequest& request, PendingStage stage) {
        Pending& p = pending[slot];
        p.call_id = request.request_id;
        p.stage = stage;
        if (!master->submit_ctrl(request)) {
            finalize_pending(slot, make_envelope(false, "busy", master->snapshot_status().domain_revision,
                                                 "control queue full"));
        }
    }

    std::string master_reply_response(const CtrlReply& reply, const std::string& extra = {}) const {
        const bool ok = (reply.status == CORD_OK && reply.reason == static_cast<uint32_t>(CtrlReason::kOk));
        const char* reason = reason_to_string(reply.reason);
        std::string message = ok ? "ok" : reason;
        if (reply.status != CORD_OK && ok) {
            message = cord_err_str(reply.status);
        }
        return make_envelope(ok, reason, reply.current_revision, message, extra);
    }

    void handle_emergency(const cord_svc_token_t& tok, const char* data, uint32_t len) {
        const DomainStatus status = master->snapshot_status();
        json::Value root;
        std::string parse_err;
        if (!json::parse_text(std::string(data, len), root, &parse_err) || !root.is_object()) {
            reply_token(tok,
                        make_envelope(false, "invalid_argument", status.domain_revision, "malformed json"));
            return;
        }
        const std::string op = root.get_string("op");
        const uint32_t target = json_u32_field(root, "target_hal_session_id", 0u);
        if (target != 0u && target != cfg.domain_session_id && target != cfg.global_session_id) {
            reply_token(tok, make_envelope(false, "session_mismatch", status.domain_revision,
                                           "target session mismatch"));
            return;
        }
        uint32_t target_state = 0xFFFFFFFFu;
        if (op == "estop") {
            target_state = CORD_FSM_ESTOP;
        } else if (op == "shutdown_begin") {
            target_state = CORD_FSM_DISABLED;
        } else if (op == "state_set") {
            target_state = parse_state_field(root);
        } else {
            reply_token(tok, make_envelope(false, "not_supported", status.domain_revision,
                                           "slot 0 reserved for safety degradation"));
            return;
        }
        if (target_state == CORD_FSM_ESTOP) {
            master->request_fast_estop();
            reply_token(tok, make_envelope(true, "ok", status.domain_revision, "estop accepted"));
            return;
        }
        if (target_state == CORD_FSM_DISABLED) {
            CtrlRequest req;
            req.request_id = tok.call_id;
            req.op = static_cast<uint32_t>(CtrlOp::kStateSet);
            req.arg_u32 = CORD_FSM_DISABLED;
            if (!master->submit_ctrl(req)) {
                reply_token(tok, make_envelope(false, "busy", status.domain_revision, "control queue full"));
                return;
            }
            reply_token(tok, make_envelope(true, "ok", status.domain_revision, "disable requested"));
            return;
        }
        reply_token(tok, make_envelope(false, "invalid_argument", status.domain_revision,
                                       "unsupported slot 0 state"));
    }

    std::string build_state_get(const DomainStatus& status) const {
        std::string extra;
        extra += "\"domain\":\"" + json::escape_string(cfg.domain_name) + "\"";
        extra += ",\"domain_id\":" + std::to_string(master->domain_id());
        extra += ",\"fsm_state\":" + std::to_string(status.fsm_state);
        extra += ",\"fsm_state_name\":\"" + std::string(fsm_state_name(status.fsm_state)) + "\"";
        extra += ",\"sub_state\":" + std::to_string(status.sub_state);
        extra += ",\"active_epoch\":" + std::to_string(status.active_epoch);
        extra += ",\"domain_revision\":" + std::to_string(status.domain_revision);
        extra += ",\"fault_code_hex\":\"";
        {
            char buf[24];
            std::snprintf(buf, sizeof(buf), "0x%08x", static_cast<unsigned int>(status.fault_code));
            extra += buf;
        }
        extra += "\",\"fault_summary_bits\":" + std::to_string(status.fault_summary_bits);
        extra += ",\"domain_flags\":" + std::to_string(status.domain_flags);
        extra += ",\"cmd_inhibit\":" + std::string(status.cmd_inhibit != 0u ? "true" : "false");
        extra += ",\"calib_locked\":" + std::string(status.calib_locked != 0u ? "true" : "false");
        extra += ",\"session_changed\":" + std::string(status.session_changed != 0u ? "true" : "false");
        extra += ",\"group_fault_mask\":" + std::to_string(status.group_fault_mask);
        extra += ",\"hal_session_id\":" + std::to_string(cfg.domain_session_id);
        extra += ",\"heartbeat\":" + std::to_string(status.heartbeat);
        extra += ",\"tick_count\":" + std::to_string(status.tick_count);
        return make_envelope(true, "ok", status.domain_revision, "ok", extra);
    }

    std::string build_manifest_get(const DomainStatus& status) const {
        const std::string manifest =
            build_manifest_json(cfg.rdt, cfg.calibration, cfg.producer, cfg.domain_name, cfg.service_name);
        std::string extra = "\"manifest\":";
        extra += manifest;
        return make_envelope(true, "ok", status.domain_revision, "ok", extra);
    }

    std::string build_fault_list(const DomainStatus& status) const {
        std::string extra = "\"faults\":[";
        for (uint32_t i = 0u; i < status.recent_fault_count; ++i) {
            if (i != 0u) {
                extra.push_back(',');
            }
            extra += fault_record_json(status.recent_faults[i]);
        }
        extra += "],\"dropped\":";
        extra += std::to_string(status.fault_dropped);
        extra += ",\"pending\":";
        extra += std::to_string(status.fault_pending);
        extra += ",\"blackbox_frozen\":";
        extra += status.fault_blackbox_frozen != 0u ? "true" : "false";
        return make_envelope(true, "ok", status.domain_revision, "ok", extra);
    }

    std::string build_fault_snapshot(const DomainStatus& status) const {
        std::string extra = "\"first_fault\":";
        if (status.fault_first_valid != 0u) {
            extra += fault_record_json(status.first_fault);
        } else {
            extra += "null";
        }
        extra += ",\"estop_trigger\":";
        if (status.fault_blackbox_frozen != 0u) {
            extra += fault_record_json(status.estop_trigger);
        } else {
            extra += "null";
        }
        extra += ",\"dropped\":";
        extra += std::to_string(status.fault_dropped);
        extra += ",\"pending\":";
        extra += std::to_string(status.fault_pending);
        extra += ",\"blackbox_frozen\":";
        extra += status.fault_blackbox_frozen != 0u ? "true" : "false";
        return make_envelope(true, "ok", status.domain_revision, "ok", extra);
    }

    std::string build_diag(const DomainStatus& status) const {
        const uint64_t now = cord_now_mono_ns();
        const uint64_t uptime_ms = (now >= start_mono_ns) ? ((now - start_mono_ns) / 1000000ULL) : 0u;
        char hash_buf[32];
        std::snprintf(hash_buf, sizeof(hash_buf), "%016llx",
                      static_cast<unsigned long long>(cfg.rdt.hashes.layout_hash));
        std::string extra = "\"process\":\"" + json::escape_string(cfg.process_name) + "\"";
        extra += ",\"pid\":" + std::to_string(static_cast<uint32_t>(::getpid()));
        extra += ",\"uptime_ms\":" + std::to_string(uptime_ms);
        extra += ",\"layout_hash\":\"" + std::string(hash_buf) + "\"";
        extra += ",\"hal_session_id\":" + std::to_string(cfg.domain_session_id);
        extra += ",\"domains\":[{\"domain_id\":" + std::to_string(master->domain_id());
        extra += ",\"fsm_state\":" + std::to_string(status.fsm_state);
        extra += ",\"active_epoch\":" + std::to_string(status.active_epoch);
        extra += ",\"cycle_max_us\":" + std::to_string(status.cycle_max_ns / 1000ULL);
        extra += ",\"overrun_count\":" + std::to_string(status.overrun_count);
        extra += ",\"fault_dropped_count\":" + std::to_string(status.fault_dropped) + "}]";
        extra += ",\"threads\":[{\"name\":\"control_service\",\"mlockall_ok\":false}]";
        extra += ",\"buses\":[";
        bool first = true;
        for (const RdtBus& bus : cfg.rdt.buses) {
            if (bus.domain != cfg.domain_name) {
                continue;
            }
            if (!first) {
                extra.push_back(',');
            }
            first = false;
            extra += "{\"name\":\"" + json::escape_string(bus.name) + "\",\"online\":true}";
        }
        extra += "]";
        return make_envelope(true, "ok", status.domain_revision, "ok", extra);
    }

    const std::string* find_axis_name(uint32_t axis) const {
        if (axis >= axis_names.size()) {
            return nullptr;
        }
        return &axis_names[axis];
    }

    int32_t resolve_axis(const json::Value& root) const {
        const json::Value* node = root.find("axis");
        if (node == nullptr)
            node = root.find("joint");
        if (node == nullptr)
            node = root.find("joint_name");
        if (node == nullptr)
            node = root.find("device");
        if (node == nullptr)
            node = root.find("name");
        if (node == nullptr) {
            return -1;
        }
        if (node->type == json::Type::kNumber) {
            const double v = node->number_value;
            if (v < 0.0 || v >= static_cast<double>(axis_names.size())) {
                return -1;
            }
            return static_cast<int32_t>(v);
        }
        if (node->type == json::Type::kString) {
            const std::string& text = node->string_value;
            int32_t idx = master->find_axis_index(text);
            if (idx >= 0) {
                return idx;
            }
            for (const RdtGroup& group : cfg.rdt.actuator_groups) {
                if (group.domain != cfg.domain_name) {
                    continue;
                }
                for (const RdtSlot& slot : group.slots) {
                    if (slot.joint_name == text && slot.source == "direct") {
                        return master->find_axis_index(slot.ref);
                    }
                }
            }
        }
        return -1;
    }

    void merge_calibration_values(std::vector<CalibrationEntry>& entries,
                                  const std::array<double, kCtrlReplyMaxValues>& values,
                                  const std::array<uint32_t, kCtrlReplyMaxValues>& values_axes,
                                  uint32_t count) const {
        const uint32_t bounded = std::min(count, kCtrlReplyMaxValues);
        for (uint32_t i = 0u; i < bounded; ++i) {
            const uint32_t axis_idx = values_axes[i];
            const double value = values[i];
            const std::string* name = find_axis_name(axis_idx);
            if (name == nullptr) {
                continue;
            }
            std::string joint_type = "revolute";
            if (axis_idx < axis_joint_types.size()) {
                joint_type = axis_joint_types[axis_idx];
            }
            bool found = false;
            for (CalibrationEntry& entry : entries) {
                if (entry.name == *name) {
                    entry.zero_offset = value;
                    entry.joint_type = joint_type;
                    found = true;
                    break;
                }
            }
            if (!found) {
                CalibrationEntry entry;
                entry.name = *name;
                entry.joint_type = joint_type;
                entry.zero_offset = value;
                entries.push_back(std::move(entry));
            }
        }
    }

    bool start_worker_job(uint32_t call_id, const Pending& p) {
        std::lock_guard<std::mutex> lock(worker_mutex);
        if (worker_has_job) {
            return false;
        }
        job_call_id = call_id;
        std::vector<CalibrationEntry> merged = calibration_entries;
        merge_calibration_values(merged, p.calib_values, p.calib_axes, p.calib_value_count);
        job_entries = std::move(merged);
        job_path = cfg.rdt.calibration.path;
        job_robot_model = cfg.rdt.robot_model;
        job_calibration_hash = cfg.rdt.hashes.calibration_hash;
        worker_has_job = true;
        worker_cv.notify_one();
        return true;
    }

    void process_worker_completion() {
        uint32_t done_id = 0u;
        int32_t done_rc = 0;
        uint32_t done_crc_local = 0u;
        {
            std::lock_guard<std::mutex> lock(worker_mutex);
            if (!worker_done) {
                return;
            }
            done_id = done_call_id;
            done_rc = done_status;
            done_crc_local = done_crc;
        }
        int32_t target_slot = -1;
        for (uint32_t slot = 0u; slot < pending.size(); ++slot) {
            const Pending& p = pending[slot];
            if (!p.active || p.call_id != done_id || p.stage != PendingStage::kWaitWorker) {
                continue;
            }
            target_slot = static_cast<int32_t>(slot);
            break;
        }
        if (target_slot < 0) {
            std::lock_guard<std::mutex> lock(worker_mutex);
            if (worker_done && done_call_id == done_id) {
                worker_done = false;
            }
            return;
        }
        const uint32_t slot = static_cast<uint32_t>(target_slot);
        Pending& p = pending[slot];
        CtrlRequest req;
        req.request_id = p.call_id;
        req.op = (done_rc == CORD_OK) ? static_cast<uint32_t>(CtrlOp::kCalCommit)
                                      : static_cast<uint32_t>(CtrlOp::kCalAbort);
        if (!master->submit_ctrl(req)) {
            /* 队列满：保留 worker_done 与 pending，下一轮继续重试，绝不卡死 cal_tx */
            return;
        }
        {
            std::lock_guard<std::mutex> lock(worker_mutex);
            if (worker_done && done_call_id == done_id) {
                worker_done = false;
            }
        }
        p.crc = done_crc_local;
        p.worker_status = done_rc;
        p.stage = (done_rc == CORD_OK) ? PendingStage::kWaitCommit : PendingStage::kWaitAbort;
    }

    void process_master_replies() {
        CtrlReply reply;
        while (master->pop_ctrl_reply(reply)) {
            int32_t found_slot = -1;
            for (uint32_t slot = 0u; slot < pending.size(); ++slot) {
                if (pending[slot].active && pending[slot].call_id == reply.request_id) {
                    found_slot = static_cast<int32_t>(slot);
                    break;
                }
            }
            if (found_slot < 0) {
                continue;
            }
            const uint32_t slot = static_cast<uint32_t>(found_slot);
            Pending& p = pending[slot];
            switch (p.stage) {
            case PendingStage::kWaitMaster: {
                std::string extra;
                if (reply.value_count == 0u && reply.value_f64 != 0.0) {
                    char buf[64];
                    std::snprintf(buf, sizeof(buf), "%.17g", reply.value_f64);
                    extra = "\"value\":";
                    extra += buf;
                }
                finalize_pending(slot, master_reply_response(reply, extra));
                break;
            }
            case PendingStage::kWaitPrepare: {
                if (reply.status == CORD_OK && reply.reason == static_cast<uint32_t>(CtrlReason::kOk)) {
                    p.calib_value_count = std::min(reply.value_count, kCtrlReplyMaxValues);
                    for (uint32_t i = 0u; i < p.calib_value_count; ++i) {
                        p.calib_values[i] = reply.values[i];
                        p.calib_axes[i] = reply.value_axes[i];
                    }
                    p.stage = PendingStage::kWaitWorker;
                    if (!start_worker_job(p.call_id, p)) {
                        CtrlRequest abort_req;
                        abort_req.request_id = p.call_id;
                        abort_req.op = static_cast<uint32_t>(CtrlOp::kCalAbort);
                        (void)master->submit_ctrl(abort_req);
                        finalize_pending(slot,
                                         make_envelope(false, "busy", master->snapshot_status().domain_revision,
                                                       "calibration writer busy"));
                    }
                } else {
                    finalize_pending(slot, master_reply_response(reply));
                }
                break;
            }
            case PendingStage::kWaitCommit: {
                std::string extra;
                if (reply.status == CORD_OK && reply.reason == static_cast<uint32_t>(CtrlReason::kOk)) {
                    merge_calibration_values(calibration_entries, p.calib_values, p.calib_axes,
                                             p.calib_value_count);
                    cfg.calibration.entries = calibration_entries;
                }
                if (reply.status == CORD_OK) {
                    extra = "\"calibration_crc32c\":" + std::to_string(p.crc);
                }
                finalize_pending(slot, master_reply_response(reply, extra));
                break;
            }
            case PendingStage::kWaitAbort: {
                const DomainStatus status = master->snapshot_status();
                finalize_pending(slot, make_envelope(false, "hardware_fault", status.domain_revision,
                                                     "calibration atomic write failed"));
                break;
            }
            default:
                break;
            }
        }
    }

    void handle_normal(const cord_svc_token_t& tok, const char* data, uint32_t len) {
        const DomainStatus status = master->snapshot_status();
        json::Value root;
        std::string parse_err;
        if (!json::parse_text(std::string(data, len), root, &parse_err) || !root.is_object()) {
            reply_token(tok,
                        make_envelope(false, "invalid_argument", status.domain_revision, "malformed json"));
            return;
        }
        const std::string op = root.get_string("op");
        if (op.empty()) {
            reply_token(tok, make_envelope(false, "invalid_argument", status.domain_revision, "missing op"));
            return;
        }
        const std::string domain = root.get_string("domain", "all");
        if (!domain.empty() && domain != "all" && domain != cfg.domain_name) {
            reply_token(tok, make_envelope(false, "not_supported", status.domain_revision, "unknown domain"));
            return;
        }
        const bool degradation = state_is_safety_degradation(root, op);
        std::string request_id = request_id_string(root);
        if (request_id.empty()) {
            request_id = std::to_string(tok.call_id);
        }
        if (!degradation) {
            std::string cached;
            if (dedup_lookup(request_id, cached)) {
                reply_token(tok, cached);
                return;
            }
        }
        const bool use_global = (domain.empty() || domain == "all");
        const uint32_t expected_session = use_global ? cfg.global_session_id : cfg.domain_session_id;
        const uint32_t target_session = json_u32_field(root, "target_hal_session_id", 0u);
        if (target_session != 0u && target_session != expected_session) {
            reply_token(tok, make_envelope(false, "session_mismatch", status.domain_revision,
                                           "target session mismatch"));
            return;
        }
        if (target_session == 0u && !degradation) {
            reply_token(tok, make_envelope(false, "session_mismatch", status.domain_revision,
                                           "target session required"));
            return;
        }
        if (!degradation && json_has_field(root, "expected_revision")) {
            const uint32_t expected_rev = json_u32_field(root, "expected_revision", 0u);
            if (expected_rev != status.domain_revision) {
                reply_token(tok, make_envelope(false, "revision_conflict", status.domain_revision,
                                               "expected_revision mismatch"));
                return;
            }
        }
        const uint32_t slot = tok.slot_idx;
        if (slot == 0u || slot >= pending.size()) {
            reply_token(tok, make_envelope(false, "not_supported", status.domain_revision,
                                           "invalid slot for normal request"));
            return;
        }
        if (pending[slot].active) {
            reply_token(tok, make_envelope(false, "busy", status.domain_revision, "slot busy"));
            return;
        }
        auto complete_now = [&](const std::string& response) {
            reply_token(tok, response);
            if (!degradation) {
                dedup_store(request_id, response);
            }
        };
        if (op == "state_get") {
            complete_now(build_state_get(status));
            return;
        }
        if (op == "manifest_get") {
            complete_now(build_manifest_get(status));
            return;
        }
        if (op == "fault_list") {
            complete_now(build_fault_list(status));
            return;
        }
        if (op == "fault_snapshot") {
            complete_now(build_fault_snapshot(status));
            return;
        }
        if (op == "diag") {
            complete_now(build_diag(status));
            return;
        }
        if (op == "state_set" || op == "estop" || op == "shutdown_begin") {
            uint32_t target_state = 0xFFFFFFFFu;
            if (op == "estop") {
                target_state = CORD_FSM_ESTOP;
            } else if (op == "shutdown_begin") {
                target_state = CORD_FSM_DISABLED;
            } else {
                target_state = parse_state_field(root);
            }
            if (target_state > CORD_FSM_ESTOP) {
                complete_now(
                    make_envelope(false, "invalid_argument", status.domain_revision, "invalid state"));
                return;
            }
            begin_pending(slot, tok, request_id, op, PendingStage::kWaitMaster);
            CtrlRequest req;
            req.request_id = tok.call_id;
            req.op = static_cast<uint32_t>(CtrlOp::kStateSet);
            req.arg_u32 = target_state;
            submit_ctrl_and_pend(slot, req, PendingStage::kWaitMaster);
            return;
        }
        if (op == "fault_clear") {
            begin_pending(slot, tok, request_id, op, PendingStage::kWaitMaster);
            CtrlRequest req;
            req.request_id = tok.call_id;
            req.op = static_cast<uint32_t>(CtrlOp::kFaultClear);
            submit_ctrl_and_pend(slot, req, PendingStage::kWaitMaster);
            return;
        }
        if (op == "effort_limit_set") {
            const int32_t axis_idx = resolve_axis(root);
            const json::Value* limit_node = root.find("limit");
            if (limit_node == nullptr)
                limit_node = root.find("effort_limit");
            if (limit_node == nullptr)
                limit_node = root.find("torque_limit");
            if (limit_node == nullptr)
                limit_node = root.find("torque_nm");
            if (limit_node == nullptr)
                limit_node = root.find("value");
            if (axis_idx < 0 || limit_node == nullptr || limit_node->type != json::Type::kNumber ||
                !std::isfinite(limit_node->number_value)) {
                complete_now(make_envelope(false, "invalid_argument", status.domain_revision,
                                           "invalid axis or limit"));
                return;
            }
            begin_pending(slot, tok, request_id, op, PendingStage::kWaitMaster);
            CtrlRequest req;
            req.request_id = tok.call_id;
            req.op = static_cast<uint32_t>(CtrlOp::kEffortLimitSet);
            req.arg_u32 = static_cast<uint32_t>(axis_idx);
            req.value_f64 = limit_node->number_value;
            submit_ctrl_and_pend(slot, req, PendingStage::kWaitMaster);
            return;
        }
        if (op == "mech_mode_set") {
            const std::string transform_name = root.get_string(
                "transform",
                root.get_string("mechanism",
                                root.get_string("mech", root.get_string("ref", root.get_string("name")))));
            int32_t tf_idx = transform_name.empty() ? -1 : master->find_transform_index(transform_name);
            bool bypass = false;
            const std::string mode = root.get_string("mode", root.get_string("target"));
            if (mode == "bypass") {
                bypass = true;
            } else if (mode == "solved") {
                bypass = false;
            } else if (json_has_field(root, "bypass")) {
                bypass = json_bool_field(root, "bypass", false);
            } else {
                tf_idx = -1;
            }
            if (tf_idx < 0) {
                complete_now(make_envelope(false, "invalid_argument", status.domain_revision,
                                           "invalid transform or mode"));
                return;
            }
            begin_pending(slot, tok, request_id, op, PendingStage::kWaitMaster);
            CtrlRequest req;
            req.request_id = tok.call_id;
            req.op = static_cast<uint32_t>(CtrlOp::kMechModeSet);
            req.arg_u32 = static_cast<uint32_t>(tf_idx);
            req.aux_u32 = bypass ? 1u : 0u;
            submit_ctrl_and_pend(slot, req, PendingStage::kWaitMaster);
            return;
        }
        if (op == "calibrate") {
            const std::string action = root.get_string("action", "zero");
            if (action == "verify") {
                std::string extra = "\"action\":\"verify\",\"calib_locked\":";
                extra += (status.calib_locked != 0u) ? "true" : "false";
                extra += ",\"entry_count\":" + std::to_string(calibration_entries.size());
                complete_now(make_envelope(status.calib_locked == 0u,
                                           status.calib_locked == 0u ? "ok" : "hardware_fault",
                                           status.domain_revision,
                                           status.calib_locked == 0u ? "calibration valid" : "calibration locked",
                                           extra));
                return;
            }
            if (action != "zero") {
                complete_now(make_envelope(false, "not_supported", status.domain_revision,
                                           "unsupported calibrate action: " + action));
                return;
            }
            if (status.calib_locked != 0u) {
                complete_now(make_envelope(false, "state_rejected", status.domain_revision,
                                           "calibration locked"));
                return;
            }
            const int32_t axis_idx = resolve_axis(root);
            if (axis_idx < 0) {
                complete_now(
                    make_envelope(false, "invalid_argument", status.domain_revision, "invalid axis"));
                return;
            }
            const bool whole =
                json_bool_field(root, "whole_transform", json_bool_field(root, "whole", false));
            const bool has_zero = json_has_field(root, "zero_offset");
            double zero = 0.0;
            if (has_zero) {
                const json::Value* z = root.find("zero_offset");
                if (z == nullptr || z->type != json::Type::kNumber || !std::isfinite(z->number_value)) {
                    complete_now(make_envelope(false, "invalid_argument", status.domain_revision,
                                               "invalid zero_offset"));
                    return;
                }
                zero = z->number_value;
            }
            begin_pending(slot, tok, request_id, op, PendingStage::kWaitPrepare);
            Pending& p = pending[slot];
            p.axis = static_cast<uint32_t>(axis_idx);
            p.calib_whole = whole;
            p.calib_zero = zero;
            p.has_calib_zero = has_zero;
            CtrlRequest req;
            req.request_id = tok.call_id;
            req.op = static_cast<uint32_t>(CtrlOp::kCalPrepare);
            req.arg_u32 = static_cast<uint32_t>(axis_idx);
            req.aux_u32 = (has_zero ? 0u : kCalFlagZeroCurrent) | (whole ? kCalFlagWholeTransform : 0u);
            req.value_f64 = zero;
            submit_ctrl_and_pend(slot, req, PendingStage::kWaitPrepare);
            return;
        }
        complete_now(make_envelope(false, "not_supported", status.domain_revision, "unsupported op"));
    }

    void expire_pending() {
        const uint64_t now = clock_now_ns();
        for (uint32_t slot = 0u; slot < pending.size(); ++slot) {
            Pending& p = pending[slot];
            if (!p.active || p.deadline_ns == 0u || now < p.deadline_ns) {
                continue;
            }
            if (p.stage == PendingStage::kWaitPrepare || p.stage == PendingStage::kWaitWorker ||
                p.stage == PendingStage::kWaitCommit || p.stage == PendingStage::kWaitAbort) {
                CtrlRequest abort_req;
                abort_req.request_id = p.call_id;
                abort_req.op = static_cast<uint32_t>(CtrlOp::kCalAbort);
                (void)master->submit_ctrl(abort_req);
            }
            finalize_pending(slot, make_envelope(false, "timeout",
                                                 master->snapshot_status().domain_revision,
                                                 "request timeout"));
        }
    }

    void service_loop() {
        while (!service_stop.load(std::memory_order_acquire)) {
            process_master_replies();
            process_worker_completion();
            expire_pending();
            if (service_stop.load(std::memory_order_acquire)) {
                break;
            }
            cord_svc_token_t tok{};
            tok.struct_size = static_cast<uint32_t>(sizeof(tok));
            uint32_t req_len = 0u;
            const int32_t rc =
                cord_svc_poll_req(&svc, &tok, req_buf.data(), static_cast<uint32_t>(req_buf.size()), &req_len,
                                  kSvcPollTimeoutMs);
            if (rc == CORD_OK) {
                if (tok.slot_idx == 0u) {
                    handle_emergency(tok, req_buf.data(), req_len);
                } else {
                    handle_normal(tok, req_buf.data(), req_len);
                }
            } else if (rc == CORD_ERR_SESSION_CHANGED || rc == CORD_ERR_PEER_DEAD || rc == CORD_ERR_INVAL) {
                break;
            }
        }
    }

    void worker_loop() {
        for (;;) {
            uint32_t call_id = 0u;
            std::vector<CalibrationEntry> entries;
            std::string path;
            std::string robot_model;
            std::string calibration_hash;
            {
                std::unique_lock<std::mutex> lock(worker_mutex);
                worker_cv.wait(lock, [this]() { return worker_stop || worker_has_job; });
                if (worker_stop && !worker_has_job) {
                    break;
                }
                call_id = job_call_id;
                entries = job_entries;
                path = job_path;
                robot_model = job_robot_model;
                calibration_hash = job_calibration_hash;
                worker_has_job = false;
            }
            slow_worker_active.store(true, std::memory_order_release);
            const uint32_t delay_ms = test_slow_delay_ms.load(std::memory_order_acquire);
            uint32_t remaining_ms = delay_ms;
            while (remaining_ms > 0u && !worker_stop_requested.load(std::memory_order_acquire)) {
                const uint32_t slice = (remaining_ms > 5u) ? 5u : remaining_ms;
                std::this_thread::sleep_for(std::chrono::milliseconds(slice));
                remaining_ms -= slice;
            }
            int32_t rc = CORD_ERR_BUSY;
            uint32_t crc = 0u;
            if (!worker_stop_requested.load(std::memory_order_acquire)) {
                std::string err;
                rc = write_calibration_atomic(path, robot_model, calibration_hash, entries, &crc, &err);
            }
            {
                std::lock_guard<std::mutex> lock(worker_mutex);
                worker_done = true;
                done_call_id = call_id;
                done_status = rc;
                done_crc = crc;
            }
            slow_worker_active.store(false, std::memory_order_release);
        }
    }
};

ControlServiceHost::ControlServiceHost() : impl_(new Impl()) {
}

ControlServiceHost::~ControlServiceHost() {
    stop();
    if (impl_ != nullptr) {
        if (impl_->svc_open) {
            cord_svc_close(&impl_->svc);
            impl_->svc_open = false;
        }
        delete impl_;
        impl_ = nullptr;
    }
}

int32_t ControlServiceHost::init(const Config& config, std::string* error) {
    if (impl_ == nullptr || config.master == nullptr) {
        if (error != nullptr) {
            *error = "ControlServiceHost 缺少 MasterLoop";
        }
        return CORD_ERR_INVAL;
    }
    Impl& im = *impl_;
    im.cfg = config;
    im.master = config.master;
    im.svc_open = false;
    im.service_stop.store(false, std::memory_order_relaxed);
    im.worker_stop = false;
    im.worker_has_job = false;
    im.worker_done = false;
    im.dedup_next = 0u;
    for (auto& entry : im.dedup) {
        entry.valid = false;
        entry.request_id.clear();
        entry.response.clear();
    }
    for (auto& p : im.pending) {
        p.active = false;
        p.stage = Impl::PendingStage::kNone;
    }
    im.req_buf.resize(kServicePayloadCap);
    im.start_mono_ns = cord_now_mono_ns();
    im.calibration_entries = config.calibration.entries;
    im.axis_names.clear();
    im.axis_joint_types.clear();
    {
        std::vector<AxisSpec> specs;
        std::string axis_error;
        if (build_domain_axes(config.rdt, config.domain_name, config.calibration, specs, nullptr,
                              &axis_error) == CORD_OK) {
            for (const AxisSpec& spec : specs) {
                im.axis_names.push_back(spec.device_name);
                im.axis_joint_types.push_back(spec.joint_type == 1u
                                                  ? "prismatic"
                                                  : (spec.joint_type == 2u ? "continuous" : "revolute"));
            }
        }
    }
    cord_svc_opts_t opts = CORD_SVC_OPTS_INIT;
    opts.flags = 0u;
    opts.max_payload_bytes = kServicePayloadCap;
    const int32_t rc = cord_svc_create(&im.svc, config.service_name.c_str(), &opts);
    if (rc != CORD_OK) {
        if (error != nullptr) {
            *error = "创建控制面服务失败: " + std::string(cord_err_str(rc));
        }
        return rc;
    }
    im.svc_open = true;
    return CORD_OK;
}

int32_t ControlServiceHost::start() {
    if (impl_ == nullptr || !impl_->svc_open) {
        return CORD_ERR_INVAL;
    }
    impl_->service_stop.store(false, std::memory_order_relaxed);
    impl_->worker_stop_requested.store(false, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(impl_->worker_mutex);
        impl_->worker_stop = false;
    }
    impl_->service_thread = std::thread([this]() { impl_->service_loop(); });
    impl_->worker_thread = std::thread([this]() { impl_->worker_loop(); });
    return CORD_OK;
}

void ControlServiceHost::stop() {
    if (impl_ == nullptr) {
        return;
    }
    impl_->service_stop.store(true, std::memory_order_release);
    impl_->worker_stop_requested.store(true, std::memory_order_release);
    if (impl_->service_thread.joinable()) {
        impl_->service_thread.join();
    }
    {
        std::lock_guard<std::mutex> lock(impl_->worker_mutex);
        impl_->worker_stop = true;
    }
    impl_->worker_cv.notify_all();
    if (impl_->worker_thread.joinable()) {
        impl_->worker_thread.join();
    }
}

void ControlServiceHost::set_test_slow_op_delay_ms(uint32_t delay_ms) {
    if (impl_ != nullptr) {
        impl_->test_slow_delay_ms.store(delay_ms, std::memory_order_release);
    }
}

bool ControlServiceHost::test_slow_worker_active() const {
    return impl_ != nullptr && impl_->slow_worker_active.load(std::memory_order_acquire);
}

}  // namespace cord::hald
