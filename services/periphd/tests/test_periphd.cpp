/**
 * @file test_periphd.cpp
 * @brief cord-periphd PTY 端到端集成测试（RS-485 半双工轮询、RPC 影子态、断线隔离、安全页重连、不连坐）。
 */

#include "common/byte_order.h"
#include "common/modbus_rtu.h"
#include "manifest_writer.hpp"
#include "periph/power_bms_io.h"
#include "periphd_config.hpp"
#include "periphd_runtime.hpp"
#include "periphd_service.hpp"
#include "safety_client.hpp"

#include <cord/channel.h>
#include <cord/safety.h>
#include <cord/service.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <poll.h>
#include <pty.h>
#include <sstream>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace {

int g_failures = 0;

#define TEST_CHECK(cond)                                                           \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures += 1;                                                       \
        }                                                                          \
    } while (0)

struct FakeRs485Bus {
    int master_fd = -1;
    std::atomic<bool> stop{false};
    std::atomic<bool> simulate_unplug{false};
    std::atomic<bool> reject_rail_write{false};
    std::atomic<uint32_t> hw_estop{0u};
    std::atomic<uint32_t> power_rail_mask{0u};
    std::atomic<uint32_t> io_digital_bits{0x0001u};
    std::atomic<uint32_t> io_write_count{0u};
    std::atomic<uint32_t> rail_write_count{0u};
    std::thread worker;

    void start(int fd) {
        master_fd = fd;
        worker = std::thread([this]() { run(); });
    }

    void join() {
        stop.store(true, std::memory_order_release);
        if (worker.joinable()) {
            worker.join();
        }
    }

    void run() {
        uint8_t buf[64]{};
        while (!stop.load(std::memory_order_acquire)) {
            struct pollfd pfd{};
            pfd.fd = master_fd;
            pfd.events = POLLIN;
            const int prc = ::poll(&pfd, 1, 10);
            if (prc <= 0 || (pfd.revents & POLLIN) == 0) {
                continue;
            }
            const ssize_t n = ::read(master_fd, buf, sizeof(buf));
            if (n <= 0) {
                continue;
            }
            if (simulate_unplug.load(std::memory_order_acquire)) {
                /* 模拟 485 拔线/无应答，只丢弃请求不回包 */
                continue;
            }
            const uint32_t len = static_cast<uint32_t>(n);
            if (len < 8u || cord_modbus_verify_crc(buf, len) == 0u) {
                continue;
            }

            const uint8_t slave = buf[0];
            const uint8_t fc = buf[1];
            uint8_t resp[64]{};
            uint32_t resp_len = 0u;

            if (slave == 1u && fc == CORD_MODBUS_FC_READ_HOLDING) {
                cord_power_state_t st{};
                st.bus_v = 48.0f;
                st.bus_i = 5.5f;
                st.status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
                /* 故意只回读低 2 位（0x03），高 2 位（bit2/bit3）验证 io_thread 私有影子态保持 */
                st.rail_enable_mask = power_rail_mask.load(std::memory_order_acquire) & 0x03u;
                st.rail_known_mask = 0x03u;
                st.fan_rpm_0 = 2400u;
                st.rail_v[0] = 24.0f;
                st.temp_c[0] = 35.0f;
                (void)cord_periph_build_power_resp(1u, &st, hw_estop.load(std::memory_order_acquire), 0u, 0u,
                                                   resp, sizeof(resp), &resp_len);
            } else if (slave == 1u && fc == CORD_MODBUS_FC_WRITE_SINGLE) {
                if (reject_rail_write.load(std::memory_order_acquire)) {
                    /* 模拟从站返回 Modbus 异常帧 0x86 (Illegal Data Value) */
                    resp[0] = 1u;
                    resp[1] =
                        static_cast<uint8_t>(CORD_MODBUS_FC_WRITE_SINGLE | CORD_MODBUS_FC_EXCEPTION_MASK);
                    resp[2] = 0x03u;
                    const uint16_t ecrc = cord_modbus_crc16(resp, 3u);
                    cord_wr_u16_le(&resp[3], ecrc);
                    resp_len = 5u;
                } else {
                    const uint16_t val = cord_rd_u16_be(&buf[4]);
                    power_rail_mask.store(val, std::memory_order_release);
                    rail_write_count.fetch_add(1u, std::memory_order_acq_rel);
                    std::memcpy(resp, buf, 8u);
                    resp_len = 8u;
                }
            } else if ((slave == 2u || slave == 3u) && fc == CORD_MODBUS_FC_READ_INPUT) {
                cord_battery_state_t bst{};
                bst.pack_v = 50.4f;
                bst.pack_i = -2.2f;
                bst.soc_pct = (slave == 2u) ? 88.0f : 76.0f;
                bst.soh_pct = 99.0f;
                bst.cell_min_v = 3.60f;
                bst.cell_max_v = 3.62f;
                bst.temp_min_c = 24.0f;
                bst.temp_max_c = 27.0f;
                bst.mos_temp_c = 31.0f;
                bst.cycle_count = 15u;
                bst.cell_count = 14u;
                bst.presence_state = 1u;
                bst.status_flags = CORD_SENSOR_F_ONLINE | CORD_SENSOR_F_VALID;
                (void)cord_periph_build_bms_resp(slave, &bst, 0u, resp, sizeof(resp), &resp_len);
            } else if (slave == 4u && fc == CORD_MODBUS_FC_READ_INPUT) {
                cord_io_bank_t io{};
                io.digital_bits = io_digital_bits.load(std::memory_order_acquire);
                io.digital_valid_mask = 0xFFFFu;
                io.analog[0] = 2.50f;
                (void)cord_periph_build_io_resp(4u, &io, resp, sizeof(resp), &resp_len);
            } else if (slave == 4u && fc == CORD_MODBUS_FC_WRITE_MULTIPLE && len >= 15u) {
                const uint16_t lo = cord_rd_u16_be(&buf[7]);
                const uint16_t hi = cord_rd_u16_be(&buf[9]);
                io_digital_bits.store(static_cast<uint32_t>(lo) | (static_cast<uint32_t>(hi) << 16),
                                      std::memory_order_release);
                io_write_count.fetch_add(1u, std::memory_order_acq_rel);
                /* 0x10 标准 8B 响应：[slave, 0x10, start_hi, start_lo, cnt_hi, cnt_lo, crc] */
                std::memcpy(resp, buf, 6u);
                const uint16_t crc = cord_modbus_crc16(resp, 6u);
                cord_wr_u16_le(&resp[6], crc);
                resp_len = 8u;
            }

            if (resp_len > 0u) {
                const ssize_t ignored = ::write(master_fd, resp, resp_len);
                (void)ignored;
            }
        }
    }
};

void test_guard_rails(const std::string& rt_dir) {
    /* 1. 严禁争抢 cord/sys/control/rpc */
    cord::periphd::PeriphdServiceHost bad_host("cord/sys/control/rpc", {}, nullptr, nullptr);
    TEST_CHECK(bad_host.start() == CORD_ERR_INVAL);

    /* 2. P0 回归：写入 manifest 前即使线程残留 errno=EINVAL 也绝不得在 F_OFD_SETLKW 后误入 F_SETLKW 自死锁 */
    {
        cord::periphd::PeriphdConfig mcfg{};
        mcfg.runtime_dir = rt_dir;
        std::string merr;
        errno = EINVAL;
        TEST_CHECK(cord::periphd::write_periphd_manifest_atomic(mcfg, &merr));
    }

    /* 3. P1-6 回归：JSON 严格拒绝负数绕回、尾随垃圾、多总线 RDT 严禁误抓 IMU 串口 */
    {
        uint64_t val = 0u;
        TEST_CHECK(!cord::periphd::json_extract_uint64("{\"rail_mask\":\"-1\"}", "rail_mask", val));
        TEST_CHECK(!cord::periphd::json_extract_uint64("{\"rail_mask\":\"5abc\"}", "rail_mask", val));
        TEST_CHECK(!cord::periphd::json_extract_uint64("{\"rail_mask\":-1}", "rail_mask", val));
        bool bval = false;
        TEST_CHECK(!cord::periphd::json_extract_bool("{\"enable\":true123}", "enable", bval));

        const std::string rdt_file = rt_dir + "/test_rdt.json";
        {
            std::ofstream ofs(rdt_file);
            ofs << "{\n"
                << "  \"node_id\": \"node_a\",\n"
                << "  \"buses\": [{\"name\": \"imu_bus\", \"serial_device\": \"/dev/ttyIMU0\"}],\n"
                << "  \"safety_page\": {\"periphd_safety_slot\": 9},\n"
                << "  \"periph\": {\"serial_device\": \"/dev/ttyPERIPH0\", \"baudrate_bps\": 9600}\n"
                << "}\n";
        }
        cord::periphd::PeriphdConfig rcfg{};
        std::string rerr;
        TEST_CHECK(cord::periphd::load_periphd_config_from_rdt(rdt_file, rcfg, &rerr));
        TEST_CHECK(rcfg.serial_device == "/dev/ttyPERIPH0");
        TEST_CHECK(rcfg.periphd_safety_slot == 9u);
        TEST_CHECK(rcfg.baudrate_bps == 9600u);
    }

    /* 4. 若槽位被错误挂入 global_critical_mask，SafetyClient 必须拒绝写入 */
    const std::string crit_page = "cord/sys/safety/crit_test";
    cord_safety_t owner{};
    cord_safety_opts_t sopts CORD_SAFETY_OPTS_INIT;
    sopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    sopts.active_domain_mask = (1u << 0) | (1u << 11);
    sopts.global_critical_mask = (1u << 0) | (1u << 11); /* 故意违规把 slot 11 放入 critical */
    sopts.estop_only_mask = 0u;
    TEST_CHECK(cord_safety_create(&owner, crit_page.c_str(), &sopts) == CORD_OK);

    cord::periphd::SafetyClient client(crit_page, 11u, 500u, true);
    TEST_CHECK(client.publish(false, false, 0u, cord_now_mono_ns()) == CORD_ERR_INCOMPAT_FLAGS);
    TEST_CHECK(client.stats().misconfigured_critical);
    TEST_CHECK(!client.stats().connected);
    cord_safety_close(&owner);
}

void test_end_to_end_pty(const std::string& rt_dir) {
    int master_fd = -1;
    int slave_fd = -1;
    char slave_name[128]{};
    TEST_CHECK(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr) == 0);
    if (master_fd < 0 || slave_fd < 0) {
        return;
    }

    struct termios tio{};
    if (::tcgetattr(master_fd, &tio) == 0) {
        ::cfmakeraw(&tio);
        (void)::tcsetattr(master_fd, TCSANOW, &tio);
    }
    if (::tcgetattr(slave_fd, &tio) == 0) {
        ::cfmakeraw(&tio);
        (void)::tcsetattr(slave_fd, TCSANOW, &tio);
    }

    FakeRs485Bus bus;
    bus.start(master_fd);

    /* 先由“主 hald”创建安全页：slot 0 属于 global_critical_mask，slot 11 仅属 estop_only_mask */
    const std::string safety_name = "cord/sys/safety/state";
    cord_safety_t hald_safety{};
    cord_safety_opts_t sopts CORD_SAFETY_OPTS_INIT;
    sopts.flags = CORD_SAFETY_F_WRITER_GLOBAL;
    sopts.active_domain_mask = (1u << 0) | (1u << 11);
    sopts.global_critical_mask = (1u << 0);
    sopts.estop_only_mask = (1u << 11);
    TEST_CHECK(cord_safety_create(&hald_safety, safety_name.c_str(), &sopts) == CORD_OK);

    cord::periphd::PeriphdConfig cfg{};
    cfg.runtime_dir = rt_dir;
    cfg.serial_device = slave_name;
    cfg.poll_period_ms = 20u;
    cfg.resp_timeout_ms = 40u;
    cfg.turnaround_delay_us = 100u;
    cfg.inter_byte_timeout_us = 2000u;
    cfg.periphd_safety_slot = 11u;
    cfg.safety_page_name = safety_name;
    cfg.rpc_service_name = "cord/sys/periph/rpc";
    cfg.ch_power_state = "cord/periph/power_main/state";
    cfg.ch_battery_l_state = "cord/periph/battery_l/state";
    cfg.ch_battery_r_state = "cord/periph/battery_r/state";
    cfg.ch_io_aux_state = "cord/periph/io_aux/state";
    cfg.ch_io_aux_cmd = "cord/periph/io_aux/cmd";

    cord::periphd::PeriphdRuntime runtime(cfg);
    std::string err;
    TEST_CHECK(runtime.init(&err) == CORD_OK);
    if (!err.empty()) {
        std::fprintf(stderr, "init err: %s\n", err.c_str());
    }
    TEST_CHECK(runtime.start(&err) == CORD_OK);

    /* 1. 验证 manifest.d/periphd.json 原子落地 */
    {
        std::ifstream ifs(rt_dir + "/manifest.d/periphd.json");
        TEST_CHECK(ifs.is_open());
        std::ostringstream oss;
        oss << ifs.rdbuf();
        const std::string mtext = oss.str();
        TEST_CHECK(mtext.find("\"producer\": \"periphd\"") != std::string::npos);
        TEST_CHECK(mtext.find(cfg.rpc_service_name) != std::string::npos);
    }

    /* 2. 打开数据面通道等待正常轮询数据 */
    cord_chan_t ch_power{};
    cord_chan_t ch_bat_l{};
    cord_chan_t ch_io_st{};
    cord_chan_t ch_io_cmd{};
    cord_chan_opts_t ropts CORD_CHAN_OPTS_INIT;
    TEST_CHECK(cord_chan_open(&ch_power, cfg.ch_power_state.c_str(), &ropts) == CORD_OK);
    TEST_CHECK(cord_chan_open(&ch_bat_l, cfg.ch_battery_l_state.c_str(), &ropts) == CORD_OK);
    TEST_CHECK(cord_chan_open(&ch_io_st, cfg.ch_io_aux_state.c_str(), &ropts) == CORD_OK);
    cord_chan_opts_t wopts CORD_CHAN_OPTS_INIT;
    wopts.flags = CORD_CHAN_F_OPEN_WRITER;
    TEST_CHECK(cord_chan_open(&ch_io_cmd, cfg.ch_io_aux_cmd.c_str(), &wopts) == CORD_OK);

    cord_power_state_t pstate{};
    cord_battery_state_t bstate{};
    cord_frame_meta_t meta CORD_FRAME_META_INIT;
    bool got_live = false;
    for (int i = 0; i < 60; ++i) {
        if (cord_chan_read_latest(&ch_power, &pstate, sizeof(pstate), &meta) == CORD_OK &&
            (pstate.status_flags & CORD_SENSOR_F_VALID) != 0u &&
            cord_chan_read_latest(&ch_bat_l, &bstate, sizeof(bstate), &meta) == CORD_OK &&
            (bstate.status_flags & CORD_SENSOR_F_VALID) != 0u) {
            got_live = true;
            break;
        }
        ::usleep(20000u);
    }
    TEST_CHECK(got_live);
    TEST_CHECK(std::fabs(static_cast<double>(pstate.bus_v) - 48.0) < 0.2);
    TEST_CHECK(std::fabs(static_cast<double>(bstate.soc_pct) - 88.0) < 0.5);

    /* 3. 验证独占 RPC power_rail（含无硬件回读 bit2 的影子态保持）与 diag */
    cord_svc_t rpc_cli{};
    cord_svc_opts_t c_opts CORD_SVC_OPTS_INIT;
    TEST_CHECK(cord_svc_open(&rpc_cli, cfg.rpc_service_name.c_str(), &c_opts) == CORD_OK);

    const char* rail_req = "{\"op\":\"power_rail\",\"rail_mask\":5}";
    char rpc_resp[512]{};
    uint32_t rpc_resp_len = 0u;
    TEST_CHECK(cord_svc_call(&rpc_cli, rail_req, static_cast<uint32_t>(std::strlen(rail_req)), rpc_resp,
                             sizeof(rpc_resp) - 1u, &rpc_resp_len, 1000u) == CORD_OK);
    rpc_resp[rpc_resp_len] = '\0';
    TEST_CHECK(std::strstr(rpc_resp, "\"ok\":true") != nullptr);
    TEST_CHECK(bus.rail_write_count.load(std::memory_order_acquire) >= 1u);

    /* 电源板仅回读低 2 位(0x03)，但 io_thread 影子态应保留 bit2，最终发布 rail_enable_mask==5 */
    bool shadow_ok = false;
    for (int i = 0; i < 40; ++i) {
        if (cord_chan_read_latest(&ch_power, &pstate, sizeof(pstate), &meta) == CORD_OK &&
            pstate.rail_enable_mask == 5u && (pstate.rail_known_mask & 0x0Fu) == 0x0Fu) {
            shadow_ok = true;
            break;
        }
        ::usleep(20000u);
    }
    TEST_CHECK(shadow_ok);

    /* 3b. P1-6 & P1-4 回归：非法/越界 rail_mask 必须被拒，从站返回 Modbus 0x86 异常绝不伪造成功且不篡改影子态
     */
    const char* bad_neg_req = "{\"op\":\"power_rail\",\"rail_mask\":\"-1\"}";
    TEST_CHECK(cord_svc_call(&rpc_cli, bad_neg_req, static_cast<uint32_t>(std::strlen(bad_neg_req)), rpc_resp,
                             sizeof(rpc_resp) - 1u, &rpc_resp_len, 1000u) == CORD_ERR_INVAL);
    const char* bad_ovf_req = "{\"op\":\"power_rail\",\"rail_mask\":65536}";
    TEST_CHECK(cord_svc_call(&rpc_cli, bad_ovf_req, static_cast<uint32_t>(std::strlen(bad_ovf_req)), rpc_resp,
                             sizeof(rpc_resp) - 1u, &rpc_resp_len, 1000u) == CORD_ERR_RANGE);
    /* P1-1A 回归：默认 power_rail_count=4，rail=4 及越界掩码 0x0010 必须被拒绝（CORD_ERR_RANGE） */
    const char* bad_rail4_req = "{\"op\":\"power_rail\",\"rail\":4,\"enable\":true}";
    TEST_CHECK(cord_svc_call(&rpc_cli, bad_rail4_req, static_cast<uint32_t>(std::strlen(bad_rail4_req)),
                             rpc_resp, sizeof(rpc_resp) - 1u, &rpc_resp_len, 1000u) == CORD_ERR_RANGE);
    const char* bad_mask4_req = "{\"op\":\"power_rail\",\"rail_mask\":16}";
    TEST_CHECK(cord_svc_call(&rpc_cli, bad_mask4_req, static_cast<uint32_t>(std::strlen(bad_mask4_req)),
                             rpc_resp, sizeof(rpc_resp) - 1u, &rpc_resp_len, 1000u) == CORD_ERR_RANGE);

    bus.reject_rail_write.store(true, std::memory_order_release);
    const char* rej_req = "{\"op\":\"power_rail\",\"rail_mask\":0}";
    TEST_CHECK(cord_svc_call(&rpc_cli, rej_req, static_cast<uint32_t>(std::strlen(rej_req)), rpc_resp,
                             sizeof(rpc_resp) - 1u, &rpc_resp_len, 1000u) == CORD_ERR_IO);
    bus.reject_rail_write.store(false, std::memory_order_release);
    TEST_CHECK(runtime.diag_snapshot().rail_enable_mask == 5u);

    /* 验证 io_aux/cmd 下发到 485 从站并回读生效 */
    cord_io_bank_t io_cmd{};
    io_cmd.digital_bits = 0x00A5u;
    io_cmd.digital_valid_mask = 0xFFFFu;
    TEST_CHECK(cord_chan_write(&ch_io_cmd, &io_cmd, sizeof(io_cmd), &meta) == CORD_OK);
    cord_io_bank_t io_st{};
    bool io_applied = false;
    for (int i = 0; i < 40; ++i) {
        if (cord_chan_read_latest(&ch_io_st, &io_st, sizeof(io_st), &meta) == CORD_OK &&
            io_st.digital_bits == 0x00A5u) {
            io_applied = true;
            break;
        }
        ::usleep(20000u);
    }
    TEST_CHECK(io_applied && bus.io_write_count.load(std::memory_order_acquire) >= 1u);

    /* 4. 验证安全页正常心跳与 hald 重启替换 inode 时的 CORD_ERR_SESSION_CHANGED 自动重连 */
    cord_safety_snapshot_t snap{};
    snap.struct_size = static_cast<uint32_t>(sizeof(snap));
    bool safety_online = false;
    for (int i = 0; i < 40; ++i) {
        if (cord_safety_read(&hald_safety, &snap) == CORD_OK &&
            (snap.domains[11].domain_flags & CORD_DOM_F_ONLINE) != 0u && snap.domains[11].heartbeat > 0u) {
            safety_online = true;
            break;
        }
        ::usleep(20000u);
    }
    TEST_CHECK(safety_online);
    TEST_CHECK((snap.domains[11].domain_flags & CORD_DOM_F_ESTOP_ASSERTED) == 0u);

    /* 模拟主 hald 重启：旧 hald 退出释放锁，新 hald 重建同名安全页触发旧 inode superseded=1 */
    cord_safety_close(&hald_safety);
    cord_safety_t hald_safety_new{};
    TEST_CHECK(cord_safety_create(&hald_safety_new, safety_name.c_str(), &sopts) == CORD_OK);

    bool rebound = false;
    for (int i = 0; i < 50; ++i) {
        if (cord_safety_read(&hald_safety_new, &snap) == CORD_OK && snap.domains[11].heartbeat > 0u &&
            runtime.safety_stats().rebind_count >= 1u) {
            rebound = true;
            break;
        }
        ::usleep(20000u);
    }
    TEST_CHECK(rebound);

    /* 5. 验证电源板急停置位经 estop_only_mask 上报，再复位 */
    bus.hw_estop.store(1u, std::memory_order_release);
    bool estop_seen = false;
    for (int i = 0; i < 40; ++i) {
        if (cord_safety_read(&hald_safety_new, &snap) == CORD_OK &&
            (snap.domains[11].domain_flags & CORD_DOM_F_ESTOP_ASSERTED) != 0u) {
            estop_seen = true;
            break;
        }
        ::usleep(20000u);
    }
    TEST_CHECK(estop_seen);

    bus.hw_estop.store(0u, std::memory_order_release);
    bool estop_cleared = false;
    for (int i = 0; i < 40; ++i) {
        if (cord_safety_read(&hald_safety_new, &snap) == CORD_OK &&
            (snap.domains[11].domain_flags & CORD_DOM_F_ESTOP_ASSERTED) == 0u) {
            estop_cleared = true;
            break;
        }
        ::usleep(20000u);
    }
    TEST_CHECK(estop_cleared);

    /* 6. 模拟 485 拔线/阻塞：必须标 STALE + 可拆卸电池 ABSENT，且绝不误升全局急停 */
    bus.simulate_unplug.store(true, std::memory_order_release);
    bool stale_isolated = false;
    for (int i = 0; i < 60; ++i) {
        if (cord_chan_read_latest(&ch_power, &pstate, sizeof(pstate), &meta) == CORD_OK &&
            (pstate.status_flags & CORD_SENSOR_F_STALE) != 0u &&
            cord_chan_read_latest(&ch_bat_l, &bstate, sizeof(bstate), &meta) == CORD_OK &&
            (bstate.status_flags & CORD_SENSOR_F_REMOVABLE_ABSENT) != 0u) {
            stale_isolated = true;
            break;
        }
        ::usleep(30000u);
    }
    TEST_CHECK(stale_isolated);
    TEST_CHECK(cord_safety_read(&hald_safety_new, &snap) == CORD_OK);
    TEST_CHECK((snap.domains[11].domain_flags & CORD_DOM_F_ESTOP_ASSERTED) == 0u);

    /* 7. 验证 diag RPC 返回安全页重连次数与运行态 */
    const char* diag_req = "{\"op\":\"diag\"}";
    TEST_CHECK(cord_svc_call(&rpc_cli, diag_req, static_cast<uint32_t>(std::strlen(diag_req)), rpc_resp,
                             sizeof(rpc_resp) - 1u, &rpc_resp_len, 1000u) == CORD_OK);
    rpc_resp[rpc_resp_len] = '\0';
    TEST_CHECK(std::strstr(rpc_resp, "\"ok\":true") != nullptr);
    TEST_CHECK(std::strstr(rpc_resp, "\"safety_connected\":true") != nullptr);

    /* 8. 停机（模拟 periphd 失联）后验证安全页 global_critical_mask 不含 slot 11，不连坐 1kHz 运控域 */
    cord_svc_close(&rpc_cli);
    cord_chan_close(&ch_power);
    cord_chan_close(&ch_bat_l);
    cord_chan_close(&ch_io_st);
    cord_chan_close(&ch_io_cmd);
    runtime.stop();

    cord_safety_info_t sinfo CORD_SAFETY_INFO_INIT;
    TEST_CHECK(cord_safety_get_info(&hald_safety_new, &sinfo) == CORD_OK);
    TEST_CHECK((sinfo.global_critical_mask & (1u << 11)) == 0u);
    TEST_CHECK((sinfo.estop_only_mask & (1u << 11)) != 0u);
    TEST_CHECK(cord_safety_read(&hald_safety_new, &snap) == CORD_OK);
    TEST_CHECK(snap.global.global_estop_latch == 0u);

    cord_safety_close(&hald_safety_new);
    bus.join();
    ::close(slave_fd);
    ::close(master_fd);
}

}  // namespace

int main() {
    const std::string pid_str = std::to_string(static_cast<long>(::getpid()));
    const std::string rt_dir = "/dev/shm/cord-periphd-test-" + pid_str;
    (void)::setenv("CORD_RUNTIME_DIR", rt_dir.c_str(), 1);

    test_guard_rails(rt_dir);
    test_end_to_end_pty(rt_dir);

    std::error_code ec;
    (void)std::filesystem::remove_all(rt_dir, ec);

    if (g_failures != 0) {
        std::fprintf(stderr, "test_periphd FAILED (%d failures)\n", g_failures);
        return 1;
    }
    std::printf("test_periphd PASSED\n");
    return 0;
}
