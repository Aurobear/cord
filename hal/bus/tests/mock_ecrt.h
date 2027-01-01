#ifndef MOCK_ECRT_H
#define MOCK_ECRT_H

/* 仅测试使用：IgH ecrt.h 桩库控制接口。 */

#include <stdint.h>

#define MOCK_ECRT_API __attribute__((visibility("default")))

typedef struct mock_ecrt_stats_s {
    uint32_t request_master_calls;
    uint32_t create_domain_calls;
    uint32_t slave_config_calls;
    uint32_t pdos_config_calls;
    uint32_t watchdog_config_calls;
    uint32_t sdo_request_create_calls;
    uint32_t last_sdo_write_size;
    uint32_t last_sdo_timeout_ms;
    uint32_t activate_calls;
    uint32_t deactivate_calls;
    uint32_t release_calls;
    uint32_t receive_calls;
    uint32_t send_calls;
    uint32_t domain_process_calls;
    uint32_t domain_queue_calls;
    uint32_t dc_app_time_calls;
    uint32_t dc_sync_ref_calls;
    uint32_t dc_sync_slave_calls;
    uint32_t sdo_read_calls;
    uint32_t sdo_write_calls;
    uint32_t sdo_index_calls;
    uint32_t sdo_timeout_calls;
} mock_ecrt_stats_t;

MOCK_ECRT_API void mock_ecrt_reset(void);
MOCK_ECRT_API void mock_ecrt_get_stats(mock_ecrt_stats_t* out_stats);
MOCK_ECRT_API void mock_ecrt_set_wkc(uint32_t wkc_actual);
MOCK_ECRT_API void mock_ecrt_set_master_state(uint32_t slaves_responding, uint32_t al_states,
                                              uint32_t link_up);
MOCK_ECRT_API void mock_ecrt_set_sdo_payload(const uint8_t* data, uint32_t len);
MOCK_ECRT_API void mock_ecrt_set_sdo_fail(uint32_t fail);
MOCK_ECRT_API void mock_ecrt_set_sdo_delay_polls(uint32_t polls);
MOCK_ECRT_API uint32_t mock_ecrt_domain_size(void);

#endif /* MOCK_ECRT_H */
