/**
 * @file periphd_service.cpp
 * @brief cord-periphd 独占控制面服务环（cord/sys/periph/rpc）主机实现。
 */

#include "periphd_service.hpp"

#include "periphd_config.hpp"

#include <cstring>
#include <sstream>
#include <utility>

namespace cord::periphd {

namespace {

constexpr uint32_t kRpcMaxPayloadBytes = 512u;
constexpr uint32_t kRpcPollTimeoutMs = 20u;

}  // namespace

PeriphdServiceHost::PeriphdServiceHost(std::string service_name, std::vector<int32_t> housekeeping_cpus,
                                       RailRequestFn on_rail_req, DiagSnapshotFn on_diag) noexcept
    : service_name_(std::move(service_name)),
      housekeeping_cpus_(std::move(housekeeping_cpus)),
      on_rail_req_(std::move(on_rail_req)),
      on_diag_(std::move(on_diag)) {
}

PeriphdServiceHost::~PeriphdServiceHost() noexcept {
    stop();
}

int32_t PeriphdServiceHost::start() noexcept {
    if (running_.load(std::memory_order_acquire)) {
        return CORD_ERR_BUSY;
    }
    /* 硬红线：绝不争抢 cord-hald 独占的 cord/sys/control/rpc */
    if (service_name_.empty() || service_name_ == "cord/sys/control/rpc") {
        return CORD_ERR_INVAL;
    }

    cord_svc_opts_t opts CORD_SVC_OPTS_INIT;
    opts.max_payload_bytes = kRpcMaxPayloadBytes;
    const int32_t rc = cord_svc_create(&svc_, service_name_.c_str(), &opts);
    if (rc != CORD_OK) {
        return rc;
    }
    svc_created_ = true;
    running_.store(true, std::memory_order_release);

    if (::pthread_create(&thread_, nullptr, &PeriphdServiceHost::thread_entry, this) != 0) {
        running_.store(false, std::memory_order_release);
        cord_svc_close(&svc_);
        svc_created_ = false;
        return CORD_ERR_IO;
    }
    thread_started_ = true;
    return CORD_OK;
}

void PeriphdServiceHost::stop() noexcept {
    running_.store(false, std::memory_order_release);
    if (thread_started_) {
        (void)::pthread_join(thread_, nullptr);
        thread_started_ = false;
    }
    if (svc_created_) {
        cord_svc_close(&svc_);
        svc_created_ = false;
    }
}

void* PeriphdServiceHost::thread_entry(void* arg) noexcept {
    auto* self = static_cast<PeriphdServiceHost*>(arg);
    if (self != nullptr) {
        apply_housekeeping_affinity(self->housekeeping_cpus_);
        (void)::pthread_setname_np(::pthread_self(), "cord-periph-rpc");
        self->run_loop();
    }
    return nullptr;
}

void PeriphdServiceHost::run_loop() noexcept {
    char req_buf[kRpcMaxPayloadBytes + 1u]{};
    while (running_.load(std::memory_order_acquire)) {
        cord_svc_token_t tok CORD_SVC_TOKEN_INIT;
        uint32_t req_bytes = 0u;
        const int32_t rc =
            cord_svc_poll_req(&svc_, &tok, req_buf, kRpcMaxPayloadBytes, &req_bytes, kRpcPollTimeoutMs);
        if (rc == CORD_ERR_AGAIN || rc == CORD_ERR_TIMEOUT) {
            continue;
        }
        if (rc != CORD_OK) {
            continue;
        }
        if (req_bytes > kRpcMaxPayloadBytes) {
            req_bytes = kRpcMaxPayloadBytes;
        }
        req_buf[req_bytes] = '\0';
        try {
            handle_request(tok, std::string(req_buf, req_bytes));
        } catch (...) {
            const char* err_json = "{\"ok\":false,\"error\":\"internal\"}";
            (void)cord_svc_reply(&svc_, &tok, CORD_ERR_IO, err_json,
                                 static_cast<uint32_t>(std::strlen(err_json)));
        }
    }
}

void PeriphdServiceHost::handle_request(const cord_svc_token_t& tok, const std::string& req_json) noexcept {
    try {
        std::string op;
        if (!json_extract_string(req_json, "op", op)) {
            const char* bad = "{\"ok\":false,\"error\":\"missing_op\"}";
            (void)cord_svc_reply(&svc_, &tok, CORD_ERR_INVAL, bad, static_cast<uint32_t>(std::strlen(bad)));
            return;
        }

        if (op == "diag") {
            const PeriphdDiagSnapshot snap = on_diag_ ? on_diag_() : PeriphdDiagSnapshot{};
            std::ostringstream oss;
            oss << "{\"ok\":true"
                << ",\"bus_state\":" << snap.bus_state << ",\"tx_frames\":" << snap.tx_frames
                << ",\"rx_frames\":" << snap.rx_frames << ",\"rx_errors\":" << snap.rx_errors
                << ",\"rail_enable_mask\":" << snap.rail_enable_mask
                << ",\"rail_known_mask\":" << snap.rail_known_mask
                << ",\"power_status_flags\":" << snap.power_status_flags
                << ",\"battery_l_status_flags\":" << snap.battery_l_status_flags
                << ",\"battery_r_status_flags\":" << snap.battery_r_status_flags
                << ",\"io_aux_status_flags\":" << snap.io_aux_status_flags
                << ",\"safety_connected\":" << (snap.safety_connected ? "true" : "false")
                << ",\"safety_rebind_count\":" << snap.safety_rebind_count
                << ",\"poll_cycles\":" << snap.poll_cycles << "}";
            const std::string resp = oss.str();
            const uint32_t len = (resp.size() <= kRpcMaxPayloadBytes) ? static_cast<uint32_t>(resp.size())
                                                                      : kRpcMaxPayloadBytes;
            (void)cord_svc_reply(&svc_, &tok, CORD_OK, resp.data(), len);
            return;
        }

        if (op == "power_rail") {
            uint64_t mask_val = 0u;
            uint64_t rail_idx = 0u;
            bool rail_enable = false;
            const bool has_mask = json_extract_uint64(req_json, "rail_mask", mask_val);
            const bool has_idx = json_extract_uint64(req_json, "rail", rail_idx) &&
                                 json_extract_bool(req_json, "enable", rail_enable);
            if ((!has_mask && !has_idx) || (has_mask && has_idx)) {
                const char* bad = "{\"ok\":false,\"error\":\"invalid_power_rail_args\"}";
                (void)cord_svc_reply(&svc_, &tok, CORD_ERR_INVAL, bad,
                                     static_cast<uint32_t>(std::strlen(bad)));
                return;
            }
            if (has_mask && mask_val > 0xFFFFu) {
                const char* bad = "{\"ok\":false,\"error\":\"rail_mask_out_of_range\"}";
                (void)cord_svc_reply(&svc_, &tok, CORD_ERR_RANGE, bad,
                                     static_cast<uint32_t>(std::strlen(bad)));
                return;
            }
            if (has_idx && rail_idx >= 16u) {
                const char* bad = "{\"ok\":false,\"error\":\"rail_index_out_of_range\"}";
                (void)cord_svc_reply(&svc_, &tok, CORD_ERR_RANGE, bad,
                                     static_cast<uint32_t>(std::strlen(bad)));
                return;
            }

            uint32_t wait_ms = 500u;
            if (tok.timeout_ms > 0u) {
                wait_ms = (tok.timeout_ms > 30u) ? (tok.timeout_ms - 20u) : tok.timeout_ms;
                if (wait_ms > 2000u) {
                    wait_ms = 2000u;
                }
            }
            const RailRpcResult res =
                on_rail_req_ ? on_rail_req_(has_mask, static_cast<uint32_t>(mask_val),
                                            static_cast<uint32_t>(rail_idx), rail_enable, wait_ms)
                             : RailRpcResult{CORD_ERR_UNSUPPORTED, 0u, 0u};
            std::ostringstream oss;
            oss << "{\"ok\":" << (res.status == CORD_OK ? "true" : "false") << ",\"status\":" << res.status
                << ",\"rail_enable_mask\":" << res.applied_mask << ",\"rail_known_mask\":" << res.known_mask
                << "}";
            const std::string resp = oss.str();
            const uint32_t len = (resp.size() <= kRpcMaxPayloadBytes) ? static_cast<uint32_t>(resp.size())
                                                                      : kRpcMaxPayloadBytes;
            (void)cord_svc_reply(&svc_, &tok, res.status, resp.data(), len);
            return;
        }

        const char* unsup = "{\"ok\":false,\"error\":\"unsupported_op\"}";
        (void)cord_svc_reply(&svc_, &tok, CORD_ERR_UNSUPPORTED, unsup,
                             static_cast<uint32_t>(std::strlen(unsup)));
    } catch (...) {
        const char* err_json = "{\"ok\":false,\"error\":\"exception\"}";
        (void)cord_svc_reply(&svc_, &tok, CORD_ERR_IO, err_json,
                             static_cast<uint32_t>(std::strlen(err_json)));
    }
}

}  // namespace cord::periphd
