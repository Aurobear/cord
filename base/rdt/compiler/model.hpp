// RDT 编译内部 IR 数据模型与跨阶段内部函数声明。
#pragma once

#include "pipeline.hpp"
#include "value_access.hpp"
#include "yaml_parser.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace cord::rdt::detail {

struct DomainDef {
    std::string name;
    int id = 0;
    std::string fault_scope = "local";
    int cycle_us = 1000;
    int heartbeat_timeout_ms = 20;
    std::vector<std::string> cascade_from;
    std::string host_core = "linux";
    std::string process_mode = "shared";
    bool has_binding = false;
    std::string clock_source;
    std::string clock_bus;
    int clock_period_us = 0;
    bool dc_pll_enabled = false;
    int thread_cpu = -1;
    int line = 0;
};

struct BusDef {
    std::string name;
    std::string domain;
    std::string type;
    int cycle_us = 1000;
    bool dc_enabled = false;
    int bitrate = 0;
    bool can_fd = false;
    int min_frame_gap_us = 0;
    std::string electrical;
    std::string duplex;
    int baudrate = 0;
    int line = 0;
};

struct DeviceDef {
    std::string name;
    std::string channel_instance;
    Value v;
    std::string cls;
    std::string joint_type = "revolute";
    std::string exec_class = "rt";
    std::string compatible;
    std::string bus;
    bool safety_critical = false;
    bool required_for_start = false;
    std::string frame_id;
    std::string slot;
    int direction = 1;
    std::string domain_name;
    int domain_id = -1;
    uint64_t frame_id_hash = 0;
    bool has_frame_hash = false;
    int line = 0;
};

struct GroupSlotDef {
    int slot = 0;
    std::string joint_name;
    std::string source;
    std::string ref;
    int output_index = -1;
    int direction = 1;
    bool ignore = false;
    bool sparse = false;
    std::string joint_type = "revolute";
    Value val;
};

struct ActuatorGroupDef {
    std::string name;
    std::string domain;
    std::string fault_scope;
    int state_ring_depth = 16;
    int cmd_ring_depth = 16;
    int cmd_timeout_ms = 30;
    std::string cmd_timeout_action = "fault";
    std::vector<GroupSlotDef> slots;
    struct SubGroup {
        std::string name;
        int start_slot = 0;
        int count = 0;
    };
    std::vector<SubGroup> subgroups;
    int line = 0;
};

struct TransformInputDef {
    int axis = 0;
    std::string device;
    int direction = 1;
    double fixed_offset = 0.0;
};

struct TransformDef {
    std::string name;
    std::string kind;
    Value params;
    bool allow_cross_bus = false;
    std::string default_mode;
    std::vector<TransformInputDef> inputs;
    std::vector<std::string> output_types;
    struct Lim {
        double min = 0.0;
        double max = 0.0;
        bool present = false;
    };
    std::vector<Lim> limits;
    std::vector<int> out_dir;
    int line = 0;
};

struct ChannelDef {
    std::string name;
    std::string domain;
    std::string kind;
    std::string slot_type;
    std::string c_struct;
    std::string shm_path;
    uint32_t stride = 0;
    uint32_t count = 1;
    uint32_t ring_depth = 0;
    uint64_t total_bytes = 0;
    uint64_t schema_hash = 0;
    uint64_t blob_slot_bytes = 0;
    uint32_t max_readers = 32;
    uint32_t max_payload_bytes = 0;
    bool ic_shm = false;
    Value slots;
    Value groups;
    uint32_t action_max_horizon = 0;
    uint32_t action_dof_count = 0;
    uint32_t action_step_format = 0;
    uint32_t action_step_stride = 0;
};

struct ServiceDef {
    std::string name;
    std::string domain;
    std::string kind = "svc_ring";
    std::string c_struct = "cord_svc_slot_hdr_t";
    std::string shm_path;
    uint32_t stride = 128;
    uint32_t count = 8;
    uint32_t ring_depth = 8;
    uint32_t max_payload_bytes = 65536;
    uint64_t total_bytes = 0;
    uint64_t schema_hash = 0;
    bool ic_shm = false;
};

struct CompileContext {
    PipelineInput in;
    Diagnostics diag;
    Value robot;
    Value deploy;
    Value abi;
    std::string sha_robot;
    std::string sha_deploy;
    std::string sha_abi;

    std::vector<DomainDef> domains;
    std::vector<BusDef> buses;
    std::vector<DeviceDef> devices;
    std::vector<ActuatorGroupDef> groups;
    std::vector<TransformDef> transforms;
    std::vector<ChannelDef> channels;
    std::vector<ServiceDef> services;

    int periphd_slot = -1;
    uint32_t active_mask = 0;
    uint32_t global_mask = 0;
    uint32_t estop_mask = 0;
    int domain_slot_count = 0;

    HashDigest layout_hash;
    HashDigest ic_layout_hash;
    HashDigest calibration_hash;
};


inline const DeviceDef* find_device(const CompileContext& c, const std::string& name) {
    for (const DeviceDef& d : c.devices) {
        if (d.name == name) {
            return &d;
        }
    }
    return nullptr;
}
inline const BusDef* find_bus(const CompileContext& c, const std::string& name) {
    for (const BusDef& b : c.buses) {
        if (b.name == name) {
            return &b;
        }
    }
    return nullptr;
}
inline const DomainDef* find_domain(const CompileContext& c, const std::string& name) {
    for (const DomainDef& d : c.domains) {
        if (d.name == name) {
            return &d;
        }
    }
    return nullptr;
}
inline const TransformDef* find_transform(const CompileContext& c, const std::string& name) {
    for (const TransformDef& t : c.transforms) {
        if (t.name == name) {
            return &t;
        }
    }
    return nullptr;
}

inline bool domain_is_rtos(const CompileContext& c, const std::string& domain_name) {
    const DomainDef* d = find_domain(c, domain_name);
    return d != nullptr && d->host_core == "rtos";
}

inline const Value* abi_struct(const CompileContext& c, const std::string& name) {
    const Value* structs = c.abi.find("structs");
    if (structs == nullptr || !structs->is_seq()) {
        return nullptr;
    }
    for (const Value& s : structs->seq) {
        if (get_string(s, "name") == name) {
            return &s;
        }
    }
    return nullptr;
}

inline uint32_t abi_struct_size(const CompileContext& c, const std::string& name, uint32_t fallback) {
    const Value* s = abi_struct(c, name);
    if (s == nullptr) {
        return fallback;
    }
    return static_cast<uint32_t>(get_int(*s, "size", static_cast<int64_t>(fallback)));
}

// ------------------------- 跨阶段内部函数声明 -------------------------

bool parse_and_schema_check(CompileContext& c);
void expand_profiles(CompileContext& c);

void check_sdos_duplicates(const Value& sdos, const std::string& path, Diagnostics& diag);
void check_sdos_zero_offset(const Value& sdos, const std::string& path, Diagnostics& diag);
void process_sdos_merge(Value& base_map, const Value& over_map, const std::string& path, Diagnostics& diag);

void build_layout_defs(CompileContext& c);
void build_layout_and_hashes(CompileContext& c);

void check_profile_templates(CompileContext& c);
void check_bus_bindings(CompileContext& c);
void check_ethercat_topology(CompileContext& c);
void check_can_id_ranges(CompileContext& c);
void check_serial_protocol(CompileContext& c);
void check_safety_limits(CompileContext& c);
void check_actuator_exclusivity(CompileContext& c);
void check_parallel_transforms(CompileContext& c);
void check_domain_and_group_isolation(CompileContext& c);
void check_safety_critical_required(CompileContext& c);
void check_exec_class_isolation(CompileContext& c);
void check_cpu_irq_isolation(CompileContext& c);
void check_linkd_routes(CompileContext& c);
void check_master_clock(CompileContext& c);
void check_calibration_policy(CompileContext& c);
void check_perception_and_blob(CompileContext& c);
void check_channel_naming(CompileContext& c);
void check_periphd_safety_slot(CompileContext& c);
void check_all_invariants(CompileContext& c);

bool emit_resolved_json(const CompileContext& c, const std::string& path, Diagnostics& diag);
bool emit_rtos_header(const CompileContext& c, const std::string& path, Diagnostics& diag);

}  // namespace cord::rdt::detail
