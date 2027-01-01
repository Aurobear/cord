#define EC_PUBLIC_API __attribute__((visibility("default")))

#include "mock_ecrt.h"

#include <ecrt.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MOCK_MAX_SLAVES 64u
#define MOCK_MAX_SDO_REQ 320u
#define MOCK_MAX_SDO_DATA 64u
#define MOCK_DOMAIN_BYTES 4096u
#define MOCK_PDO_STRIDE 4u

struct ec_master {
    int reserved;
};

struct ec_domain {
    uint8_t data[MOCK_DOMAIN_BYTES];
    size_t size;
};

struct ec_slave_config {
    uint16_t alias;
    uint16_t position;
    uint32_t vendor_id;
    uint32_t product_code;
};

struct ec_sdo_request {
    const struct ec_slave_config* owner;
    uint16_t index;
    uint8_t subindex;
    uint32_t timeout_ms;
    uint8_t data[MOCK_MAX_SDO_DATA];
    size_t data_size;
    size_t reserved_size;
    size_t pending_len;
    ec_request_state_t state;
    uint32_t busy_polls;
};

static struct ec_master g_master;
static struct ec_domain g_domain;
static struct ec_slave_config g_slaves[MOCK_MAX_SLAVES];
static struct ec_sdo_request g_sdo_reqs[MOCK_MAX_SDO_REQ];
static uint32_t g_slave_count;
static uint32_t g_sdo_count;
static uint32_t g_pdo_offset;
static uint32_t g_wkc_actual;
static uint32_t g_slaves_responding;
static uint32_t g_al_states;
static uint32_t g_link_up;
static uint32_t g_sdo_fail;
static uint32_t g_sdo_delay_polls;
static uint8_t g_sdo_payload[MOCK_MAX_SDO_DATA];
static uint32_t g_sdo_payload_len;
static mock_ecrt_stats_t g_stats;

void mock_ecrt_reset(void) {
    memset(&g_master, 0, sizeof(g_master));
    memset(&g_domain, 0, sizeof(g_domain));
    memset(g_slaves, 0, sizeof(g_slaves));
    memset(g_sdo_reqs, 0, sizeof(g_sdo_reqs));
    memset(&g_stats, 0, sizeof(g_stats));
    memset(g_sdo_payload, 0, sizeof(g_sdo_payload));
    g_slave_count = 0u;
    g_sdo_count = 0u;
    g_pdo_offset = 0u;
    g_wkc_actual = 3u;
    g_slaves_responding = 1u;
    g_al_states = 8u;
    g_link_up = 1u;
    g_sdo_fail = 0u;
    g_sdo_delay_polls = 2u;
    g_sdo_payload_len = 0u;
}

void mock_ecrt_get_stats(mock_ecrt_stats_t* out_stats) {
    if (out_stats == NULL) {
        return;
    }
    *out_stats = g_stats;
}

void mock_ecrt_set_wkc(uint32_t wkc_actual) { g_wkc_actual = wkc_actual; }

void mock_ecrt_set_master_state(uint32_t slaves_responding, uint32_t al_states, uint32_t link_up) {
    g_slaves_responding = slaves_responding;
    g_al_states = al_states;
    g_link_up = link_up;
}

void mock_ecrt_set_sdo_payload(const uint8_t* data, uint32_t len) {
    if (len > MOCK_MAX_SDO_DATA) {
        len = MOCK_MAX_SDO_DATA;
    }
    if (data == NULL || len == 0u) {
        g_sdo_payload_len = 0u;
        return;
    }
    memcpy(g_sdo_payload, data, (size_t)len);
    g_sdo_payload_len = len;
}

void mock_ecrt_set_sdo_fail(uint32_t fail) { g_sdo_fail = fail; }

void mock_ecrt_set_sdo_delay_polls(uint32_t polls) { g_sdo_delay_polls = polls; }

uint32_t mock_ecrt_domain_size(void) { return (uint32_t)g_domain.size; }

EC_PUBLIC_API unsigned int ecrt_version_magic(void) { return (unsigned int)ECRT_VERSION_MAGIC; }

EC_PUBLIC_API ec_master_t* ecrt_request_master(unsigned int master_index) {
    (void)master_index;
    g_stats.request_master_calls++;
    return &g_master;
}

EC_PUBLIC_API ec_domain_t* ecrt_master_create_domain(ec_master_t* master) {
    (void)master;
    g_stats.create_domain_calls++;
    g_pdo_offset = 0u;
    g_domain.size = 0u;
    return &g_domain;
}

EC_PUBLIC_API ec_slave_config_t* ecrt_master_slave_config(ec_master_t* master, uint16_t alias,
                                                          uint16_t position, uint32_t vendor_id,
                                                          uint32_t product_code) {
    uint32_t i;
    (void)master;
    g_stats.slave_config_calls++;
    for (i = 0u; i < g_slave_count; ++i) {
        if (g_slaves[i].alias == alias && g_slaves[i].position == position) {
            g_slaves[i].vendor_id = vendor_id;
            g_slaves[i].product_code = product_code;
            return &g_slaves[i];
        }
    }
    if (g_slave_count >= MOCK_MAX_SLAVES) {
        return NULL;
    }
    g_slaves[g_slave_count].alias = alias;
    g_slaves[g_slave_count].position = position;
    g_slaves[g_slave_count].vendor_id = vendor_id;
    g_slaves[g_slave_count].product_code = product_code;
    g_slave_count++;
    return &g_slaves[g_slave_count - 1u];
}

EC_PUBLIC_API int ecrt_slave_config_dc(ec_slave_config_t* sc, uint16_t assign_activate, uint32_t sync0_cycle,
                                       int32_t sync0_shift, uint32_t sync1_cycle, int32_t sync1_shift) {
    (void)assign_activate;
    (void)sync0_cycle;
    (void)sync0_shift;
    (void)sync1_cycle;
    (void)sync1_shift;
    return sc == NULL ? -1 : 0;
}

EC_PUBLIC_API int ecrt_slave_config_watchdog(ec_slave_config_t* sc, uint16_t watchdog_divider,
                                             uint16_t watchdog_intervals) {
    (void)watchdog_divider;
    (void)watchdog_intervals;
    if (sc == NULL) {
        return -1;
    }
    g_stats.watchdog_config_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_slave_config_pdos(ec_slave_config_t* sc, unsigned int n_syncs,
                                         const ec_sync_info_t syncs[]) {
    (void)n_syncs;
    if (sc == NULL || syncs == NULL) {
        return -1;
    }
    g_stats.pdos_config_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_slave_config_sdo(ec_slave_config_t* sc, uint16_t index, uint8_t subindex,
                                        const uint8_t* data, size_t size) {
    (void)index;
    (void)subindex;
    (void)data;
    (void)size;
    return sc == NULL ? -1 : 0;
}

EC_PUBLIC_API int ecrt_slave_config_complete_sdo(ec_slave_config_t* sc, uint16_t index, const uint8_t* data,
                                                 size_t size) {
    (void)index;
    (void)data;
    (void)size;
    return sc == NULL ? -1 : 0;
}

EC_PUBLIC_API int ecrt_slave_config_reg_pdo_entry(ec_slave_config_t* sc, uint16_t entry_index,
                                                  uint8_t entry_subindex, ec_domain_t* domain,
                                                  unsigned int* bit_position) {
    int offset;
    (void)entry_index;
    (void)entry_subindex;
    (void)domain;
    if (sc == NULL) {
        return -1;
    }
    offset = (int)g_pdo_offset;
    g_pdo_offset += MOCK_PDO_STRIDE;
    if (g_pdo_offset > MOCK_DOMAIN_BYTES) {
        return -1;
    }
    g_domain.size = (size_t)g_pdo_offset;
    if (bit_position != NULL) {
        *bit_position = 0u;
    }
    return offset;
}

EC_PUBLIC_API ec_sdo_request_t* ecrt_slave_config_create_sdo_request(ec_slave_config_t* sc, uint16_t index,
                                                                     uint8_t subindex, size_t size) {
    ec_sdo_request_t* req;
    if (sc == NULL) {
        return NULL;
    }
    g_stats.sdo_request_create_calls++;
    if (g_sdo_count >= MOCK_MAX_SDO_REQ) {
        return NULL;
    }
    req = &g_sdo_reqs[g_sdo_count];
    g_sdo_count++;
    memset(req, 0, sizeof(*req));
    req->owner = sc;
    req->index = index;
    req->subindex = subindex;
    req->reserved_size = size > (size_t)MOCK_MAX_SDO_DATA ? (size_t)MOCK_MAX_SDO_DATA : size;
    req->data_size = req->reserved_size;
    req->state = EC_REQUEST_UNUSED;
    return req;
}

EC_PUBLIC_API int ecrt_master_activate(ec_master_t* master) {
    (void)master;
    g_stats.activate_calls++;
    g_domain.size = (size_t)g_pdo_offset;
    return 0;
}

EC_PUBLIC_API uint8_t* ecrt_domain_data(const ec_domain_t* domain) {
    (void)domain;
    return g_domain.data;
}

EC_PUBLIC_API size_t ecrt_domain_size(const ec_domain_t* domain) {
    (void)domain;
    return g_domain.size;
}

EC_PUBLIC_API int ecrt_master_receive(ec_master_t* master) {
    (void)master;
    g_stats.receive_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_domain_process(ec_domain_t* domain) {
    (void)domain;
    g_stats.domain_process_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_domain_state(const ec_domain_t* domain, ec_domain_state_t* state) {
    (void)domain;
    if (state == NULL) {
        return -1;
    }
    state->working_counter = (unsigned int)g_wkc_actual;
    state->wc_state =
        (g_wkc_actual >= 3u) ? EC_WC_COMPLETE : ((g_wkc_actual > 0u) ? EC_WC_INCOMPLETE : EC_WC_ZERO);
    state->redundancy_active = 0u;
    return 0;
}

EC_PUBLIC_API int ecrt_master_state(const ec_master_t* master, ec_master_state_t* state) {
    (void)master;
    if (state == NULL) {
        return -1;
    }
    state->slaves_responding = (unsigned int)g_slaves_responding;
    state->al_states = (unsigned int)(g_al_states & 0x0Fu);
    if (g_link_up != 0u) {
        state->link_up = 1u;
    } else {
        state->link_up = 0u;
    }
    return 0;
}

EC_PUBLIC_API int ecrt_domain_queue(ec_domain_t* domain) {
    (void)domain;
    g_stats.domain_queue_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_master_application_time(ec_master_t* master, uint64_t app_time) {
    (void)master;
    (void)app_time;
    g_stats.dc_app_time_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_master_sync_reference_clock(ec_master_t* master) {
    (void)master;
    g_stats.dc_sync_ref_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_master_sync_slave_clocks(ec_master_t* master) {
    (void)master;
    g_stats.dc_sync_slave_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_master_send(ec_master_t* master) {
    (void)master;
    g_stats.send_calls++;
    return 0;
}

EC_PUBLIC_API int ecrt_master_deactivate(ec_master_t* master) {
    (void)master;
    g_stats.deactivate_calls++;
    return 0;
}

EC_PUBLIC_API void ecrt_release_master(ec_master_t* master) {
    (void)master;
    g_stats.release_calls++;
}

EC_PUBLIC_API int ecrt_sdo_request_timeout(ec_sdo_request_t* req, uint32_t timeout) {
    if (req == NULL) {
        return -1;
    }
    g_stats.sdo_timeout_calls++;
    g_stats.last_sdo_timeout_ms = timeout;
    req->timeout_ms = timeout;
    return 0;
}

EC_PUBLIC_API int ecrt_sdo_request_index(ec_sdo_request_t* req, uint16_t index, uint8_t subindex) {
    if (req == NULL) {
        return -1;
    }
    g_stats.sdo_index_calls++;
    req->index = index;
    req->subindex = subindex;
    return 0;
}

EC_PUBLIC_API uint8_t* ecrt_sdo_request_data(const ec_sdo_request_t* req) {
    if (req == NULL) {
        return NULL;
    }
    return (uint8_t*)req->data;
}

EC_PUBLIC_API size_t ecrt_sdo_request_data_size(const ec_sdo_request_t* req) {
    if (req == NULL) {
        return 0u;
    }
    return req->data_size;
}

EC_PUBLIC_API ec_request_state_t ecrt_sdo_request_state(ec_sdo_request_t* req) {
    if (req == NULL) {
        return EC_REQUEST_ERROR;
    }
    if (req->state == EC_REQUEST_BUSY) {
        if (req->busy_polls > 0u) {
            req->busy_polls--;
        }
        if (req->busy_polls == 0u) {
            if (g_sdo_fail != 0u) {
                req->state = EC_REQUEST_ERROR;
                req->data_size = 0u;
            } else {
                req->state = EC_REQUEST_SUCCESS;
                req->data_size = req->pending_len;
            }
        }
    }
    return req->state;
}

EC_PUBLIC_API int ecrt_sdo_request_write(ec_sdo_request_t* req) {
    if (req == NULL || req->state == EC_REQUEST_BUSY) {
        return -1;
    }
    g_stats.sdo_write_calls++;
    g_stats.last_sdo_write_size = (uint32_t)req->reserved_size;
    req->pending_len = 0u;
    req->state = EC_REQUEST_BUSY;
    req->busy_polls = g_sdo_delay_polls;
    return 0;
}

EC_PUBLIC_API int ecrt_sdo_request_read(ec_sdo_request_t* req) {
    if (req == NULL || req->state == EC_REQUEST_BUSY) {
        return -1;
    }
    g_stats.sdo_read_calls++;
    if (g_sdo_payload_len > 0u) {
        memcpy(req->data, g_sdo_payload, (size_t)g_sdo_payload_len);
    }
    req->pending_len = (size_t)g_sdo_payload_len;
    if (req->pending_len > req->reserved_size) {
        req->pending_len = req->reserved_size;
    }
    req->state = EC_REQUEST_BUSY;
    req->busy_polls = g_sdo_delay_polls;
    return 0;
}
