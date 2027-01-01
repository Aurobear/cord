/**
 * @file parallel_ankle_2dof.cpp
 * @brief 2-DOF 并联踝解析光滑机构模型：解析 IK、牛顿 FK、精确 Jacobian/奇异度与 J^T 力矩映射。
 */

#include "cord/core/transforms.hpp"

#include <cmath>
#include <limits>

namespace cord::core {

namespace {

constexpr uint32_t kAnkleDof = 2u;
constexpr double kCoupling = 0.1;
constexpr double kBoundTolerance = 1e-9;
constexpr double kResidualTolerance = 1e-12;

/* 默认只读配置（cfg == NULL 时使用；无任何全局可变状态）。 */
const ParallelAnkleConfig kDefaultConfig{};

struct Jacobian2x2 {
    double j00 = 0.0;
    double j01 = 0.0;
    double j10 = 0.0;
    double j11 = 0.0;
};

struct MatrixMetrics {
    double sigma_min = 0.0;
    double cond_number = 0.0;
};

bool config_finite(const ParallelAnkleConfig& cfg) noexcept {
    return std::isfinite(cfg.d_bar) && std::isfinite(cfg.l_arm) && std::isfinite(cfg.side_sign) &&
           std::isfinite(cfg.pitch_min) && std::isfinite(cfg.pitch_max) && std::isfinite(cfg.roll_min) &&
           std::isfinite(cfg.roll_max) && std::isfinite(cfg.min_sigma) && cfg.l_arm > 0.0 &&
           cfg.pitch_min < cfg.pitch_max && cfg.roll_min < cfg.roll_max && cfg.max_iterations > 0u;
}

double ankle_ratio(const ParallelAnkleConfig& cfg) noexcept {
    return cfg.d_bar / cfg.l_arm;
}

/* 关节域 (pitch, roll) -> 执行器域 (act_q0, act_q1)。 */
void forward_map(const ParallelAnkleConfig& cfg, double pitch, double roll, double& act0,
                 double& act1) noexcept {
    const double ratio = ankle_ratio(cfg);
    const double coupling = ratio + kCoupling * std::sin(pitch);
    const double roll_term = coupling * roll;
    act0 = cfg.side_sign * (pitch + roll_term);
    act1 = cfg.side_sign * (pitch - roll_term);
}

/* 解析 Jacobian J = ∂act_q/∂joint_q。 */
Jacobian2x2 forward_jacobian(const ParallelAnkleConfig& cfg, double pitch, double roll) noexcept {
    const double ratio = ankle_ratio(cfg);
    const double coupling = ratio + kCoupling * std::sin(pitch);
    const double d_roll_term_d_pitch = kCoupling * std::cos(pitch) * roll;
    const double d_roll_term_d_roll = coupling;
    const double side = cfg.side_sign;

    Jacobian2x2 jacobian{};
    jacobian.j00 = side * (1.0 + d_roll_term_d_pitch);
    jacobian.j01 = side * d_roll_term_d_roll;
    jacobian.j10 = side * (1.0 - d_roll_term_d_pitch);
    jacobian.j11 = side * (-d_roll_term_d_roll);
    return jacobian;
}

MatrixMetrics compute_metrics(const Jacobian2x2& jacobian) noexcept {
    MatrixMetrics metrics{};
    const double a = jacobian.j00 * jacobian.j00 + jacobian.j10 * jacobian.j10;
    const double b = jacobian.j00 * jacobian.j01 + jacobian.j10 * jacobian.j11;
    const double d = jacobian.j01 * jacobian.j01 + jacobian.j11 * jacobian.j11;
    const double trace_half = 0.5 * (a + d);
    const double diff_half = 0.5 * (a - d);
    const double discriminant = std::sqrt(diff_half * diff_half + b * b);
    double lambda_max = trace_half + discriminant;
    double lambda_min = trace_half - discriminant;
    if (lambda_max < 0.0) {
        lambda_max = 0.0;
    }
    if (lambda_min < 0.0) {
        lambda_min = 0.0;
    }
    const double sigma_max = std::sqrt(lambda_max);
    metrics.sigma_min = std::sqrt(lambda_min);
    if (metrics.sigma_min > 0.0) {
        metrics.cond_number = sigma_max / metrics.sigma_min;
    } else {
        metrics.cond_number = std::numeric_limits<double>::infinity();
    }
    return metrics;
}

void clear_diag(cord_hal_transform_diag_t* diag) noexcept {
    if (diag == nullptr) {
        return;
    }
    diag->sigma_min = 0.0;
    diag->cond_number = 0.0;
    diag->status = CORD_HAL_TRANSFORM_OK;
    diag->iterations = 0u;
    diag->reserved[0] = 0u;
    diag->reserved[1] = 0u;
}

void set_diag_failure(cord_hal_transform_diag_t* diag, uint32_t status, uint32_t iterations) noexcept {
    if (diag == nullptr) {
        return;
    }
    diag->status = status;
    diag->iterations = iterations;
}

bool joint_in_bounds(const ParallelAnkleConfig& cfg, double pitch, double roll) noexcept {
    return pitch >= (cfg.pitch_min - kBoundTolerance) && pitch <= (cfg.pitch_max + kBoundTolerance) &&
           roll >= (cfg.roll_min - kBoundTolerance) && roll <= (cfg.roll_max + kBoundTolerance);
}

bool solve_2x2(const Jacobian2x2& jacobian, double rhs0, double rhs1, double& delta0,
               double& delta1) noexcept {
    const double det = jacobian.j00 * jacobian.j11 - jacobian.j01 * jacobian.j10;
    if (!std::isfinite(det) || std::fabs(det) < 1e-18) {
        return false;
    }
    delta0 = (jacobian.j11 * rhs0 - jacobian.j01 * rhs1) / det;
    delta1 = (-jacobian.j10 * rhs0 + jacobian.j00 * rhs1) / det;
    return true;
}

int32_t transform_create(const void* cfg_ptr, void** out_ctx) noexcept {
    if (out_ctx == nullptr) {
        return CORD_ERR_INVAL;
    }
    if (cfg_ptr == nullptr) {
        *out_ctx = const_cast<ParallelAnkleConfig*>(&kDefaultConfig);
        return CORD_OK;
    }
    const auto* cfg = static_cast<const ParallelAnkleConfig*>(cfg_ptr);
    if (!config_finite(*cfg)) {
        *out_ctx = nullptr;
        return CORD_ERR_INVAL;
    }
    /* 无堆分配：直接把调用方持有的只读配置指针作为上下文。 */
    *out_ctx = const_cast<void*>(cfg_ptr);
    return CORD_OK;
}

void transform_destroy(void* ctx) noexcept {
    (void)ctx;
}

int32_t transform_fk(const void* ctx, const double* act_q, const double* act_dq, const double* act_tau,
                     uint32_t act_count, double* out_jnt_q, double* out_jnt_dq, double* out_jnt_tau,
                     uint32_t jnt_count, cord_hal_transform_diag_t* out_diag) noexcept {
    clear_diag(out_diag);
    if (ctx == nullptr || act_q == nullptr || out_jnt_q == nullptr) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_DIM_MISMATCH, 0u);
        return CORD_ERR_INVAL;
    }
    if (act_count != kAnkleDof || jnt_count != kAnkleDof) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_DIM_MISMATCH, 0u);
        return CORD_ERR_INVAL;
    }
    if (!std::isfinite(act_q[0]) || !std::isfinite(act_q[1])) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NON_FINITE, 0u);
        return CORD_ERR_INVAL;
    }

    const auto& cfg = *static_cast<const ParallelAnkleConfig*>(ctx);
    const double side = cfg.side_sign;
    double pitch = 0.0;
    double roll = 0.0;
    if (std::fabs(side) > 1e-12) {
        const double q0 = act_q[0] / side;
        const double q1 = act_q[1] / side;
        pitch = 0.5 * (q0 + q1);
        const double ratio = ankle_ratio(cfg);
        if (std::fabs(ratio) > 1e-12) {
            roll = 0.5 * (q0 - q1) / ratio;
        }
    }

    uint32_t iterations = 0u;
    bool converged = false;
    for (uint32_t iter = 0u; iter < cfg.max_iterations; ++iter) {
        const Jacobian2x2 jacobian = forward_jacobian(cfg, pitch, roll);
        const MatrixMetrics metrics = compute_metrics(jacobian);
        if (!std::isfinite(metrics.sigma_min) || !(metrics.sigma_min >= cfg.min_sigma)) {
            if (out_diag != nullptr) {
                out_diag->sigma_min = metrics.sigma_min;
                out_diag->cond_number = metrics.cond_number;
            }
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_SINGULARITY, iterations);
            return CORD_ERR_RANGE;
        }

        double act0 = 0.0;
        double act1 = 0.0;
        forward_map(cfg, pitch, roll, act0, act1);
        const double residual0 = act_q[0] - act0;
        const double residual1 = act_q[1] - act1;
        if (std::fabs(residual0) < kResidualTolerance && std::fabs(residual1) < kResidualTolerance) {
            converged = true;
            break;
        }
        double delta0 = 0.0;
        double delta1 = 0.0;
        if (!solve_2x2(jacobian, residual0, residual1, delta0, delta1)) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_SINGULARITY, iterations);
            return CORD_ERR_RANGE;
        }
        pitch += delta0;
        roll += delta1;
        ++iterations;
        if (!std::isfinite(pitch) || !std::isfinite(roll)) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NON_FINITE, iterations);
            return CORD_ERR_INVAL;
        }
    }

    if (!converged) {
        double act0 = 0.0;
        double act1 = 0.0;
        forward_map(cfg, pitch, roll, act0, act1);
        const double residual0 = std::fabs(act_q[0] - act0);
        const double residual1 = std::fabs(act_q[1] - act1);
        if (!(residual0 < 1e-9 && residual1 < 1e-9)) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NO_CONVERGE, iterations);
            return CORD_ERR_RANGE;
        }
    }

    if (!joint_in_bounds(cfg, pitch, roll)) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_OUT_OF_SPACE, iterations);
        return CORD_ERR_RANGE;
    }

    const Jacobian2x2 jacobian = forward_jacobian(cfg, pitch, roll);
    const MatrixMetrics metrics = compute_metrics(jacobian);
    if (out_diag != nullptr) {
        out_diag->sigma_min = metrics.sigma_min;
        out_diag->cond_number = metrics.cond_number;
        out_diag->iterations = iterations;
    }
    if (!std::isfinite(metrics.sigma_min) || !(metrics.sigma_min >= cfg.min_sigma)) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_SINGULARITY, iterations);
        return CORD_ERR_RANGE;
    }

    out_jnt_q[0] = pitch;
    out_jnt_q[1] = roll;

    /* 速度：dq_joint = J^{-1} dq_act；力矩：tau_joint = J^T tau_act。 */
    if (act_dq != nullptr && out_jnt_dq != nullptr) {
        if (!std::isfinite(act_dq[0]) || !std::isfinite(act_dq[1])) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NON_FINITE, iterations);
            return CORD_ERR_INVAL;
        }
        double dq_joint0 = 0.0;
        double dq_joint1 = 0.0;
        if (!solve_2x2(jacobian, act_dq[0], act_dq[1], dq_joint0, dq_joint1)) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_SINGULARITY, iterations);
            return CORD_ERR_RANGE;
        }
        out_jnt_dq[0] = dq_joint0;
        out_jnt_dq[1] = dq_joint1;
    }
    if (act_tau != nullptr && out_jnt_tau != nullptr) {
        if (!std::isfinite(act_tau[0]) || !std::isfinite(act_tau[1])) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NON_FINITE, iterations);
            return CORD_ERR_INVAL;
        }
        out_jnt_tau[0] = jacobian.j00 * act_tau[0] + jacobian.j10 * act_tau[1];
        out_jnt_tau[1] = jacobian.j01 * act_tau[0] + jacobian.j11 * act_tau[1];
    }
    if (out_diag != nullptr) {
        out_diag->status = CORD_HAL_TRANSFORM_OK;
    }
    return CORD_OK;
}

int32_t transform_ik(const void* ctx, const double* jnt_q_des, const double* jnt_dq_des,
                     const double* jnt_tau_des, const double* jnt_q_fb, const double* act_q_fb,
                     uint32_t jnt_count, uint32_t act_count, uint32_t bypass_mode, double* out_act_q,
                     double* out_act_dq, double* out_act_tau, cord_hal_transform_diag_t* out_diag) noexcept {
    clear_diag(out_diag);
    (void)jnt_q_fb;
    (void)act_q_fb;
    if (ctx == nullptr || jnt_q_des == nullptr || out_act_q == nullptr) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_DIM_MISMATCH, 0u);
        return CORD_ERR_INVAL;
    }
    if (jnt_count != kAnkleDof || act_count != kAnkleDof) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_DIM_MISMATCH, 0u);
        return CORD_ERR_INVAL;
    }
    if (!std::isfinite(jnt_q_des[0]) || !std::isfinite(jnt_q_des[1])) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NON_FINITE, 0u);
        return CORD_ERR_INVAL;
    }

    const auto& cfg = *static_cast<const ParallelAnkleConfig*>(ctx);

    if (bypass_mode != 0u) {
        out_act_q[0] = jnt_q_des[0];
        out_act_q[1] = jnt_q_des[1];
        if (out_act_dq != nullptr && jnt_dq_des != nullptr) {
            out_act_dq[0] = jnt_dq_des[0];
            out_act_dq[1] = jnt_dq_des[1];
        }
        if (out_act_tau != nullptr && jnt_tau_des != nullptr) {
            out_act_tau[0] = jnt_tau_des[0];
            out_act_tau[1] = jnt_tau_des[1];
        }
        if (out_diag != nullptr) {
            out_diag->sigma_min = 1.0;
            out_diag->cond_number = 1.0;
            out_diag->status = CORD_HAL_TRANSFORM_OK;
            out_diag->iterations = 0u;
        }
        return CORD_OK;
    }

    if (!joint_in_bounds(cfg, jnt_q_des[0], jnt_q_des[1])) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_OUT_OF_SPACE, 0u);
        return CORD_ERR_RANGE;
    }

    const Jacobian2x2 jacobian = forward_jacobian(cfg, jnt_q_des[0], jnt_q_des[1]);
    const MatrixMetrics metrics = compute_metrics(jacobian);
    if (out_diag != nullptr) {
        out_diag->sigma_min = metrics.sigma_min;
        out_diag->cond_number = metrics.cond_number;
    }
    if (!std::isfinite(metrics.sigma_min) || !(metrics.sigma_min >= cfg.min_sigma)) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_SINGULARITY, 0u);
        return CORD_ERR_RANGE;
    }

    double act0 = 0.0;
    double act1 = 0.0;
    forward_map(cfg, jnt_q_des[0], jnt_q_des[1], act0, act1);
    out_act_q[0] = act0;
    out_act_q[1] = act1;

    if (out_act_dq != nullptr && jnt_dq_des != nullptr) {
        if (!std::isfinite(jnt_dq_des[0]) || !std::isfinite(jnt_dq_des[1])) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NON_FINITE, 0u);
            return CORD_ERR_INVAL;
        }
        out_act_dq[0] = jacobian.j00 * jnt_dq_des[0] + jacobian.j01 * jnt_dq_des[1];
        out_act_dq[1] = jacobian.j10 * jnt_dq_des[0] + jacobian.j11 * jnt_dq_des[1];
    }
    if (out_act_tau != nullptr && jnt_tau_des != nullptr) {
        if (!std::isfinite(jnt_tau_des[0]) || !std::isfinite(jnt_tau_des[1])) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NON_FINITE, 0u);
            return CORD_ERR_INVAL;
        }
        /* 力矩映射 τ_a = J^{-T} τ_j（等效 FK Jacobian^T，保证虚功守恒）。 */
        Jacobian2x2 transposed{};
        transposed.j00 = jacobian.j00;
        transposed.j01 = jacobian.j10;
        transposed.j10 = jacobian.j01;
        transposed.j11 = jacobian.j11;
        double tau0 = 0.0;
        double tau1 = 0.0;
        if (!solve_2x2(transposed, jnt_tau_des[0], jnt_tau_des[1], tau0, tau1)) {
            set_diag_failure(out_diag, CORD_HAL_TRANSFORM_SINGULARITY, 0u);
            return CORD_ERR_RANGE;
        }
        out_act_tau[0] = tau0;
        out_act_tau[1] = tau1;
    }
    if (out_diag != nullptr) {
        out_diag->status = CORD_HAL_TRANSFORM_OK;
    }
    return CORD_OK;
}

int32_t transform_ik_zero_pose(const void* ctx, const double* jnt_zero, uint32_t jnt_count,
                               double* out_act_zero, uint32_t act_count,
                               cord_hal_transform_diag_t* out_diag) noexcept {
    clear_diag(out_diag);
    if (ctx == nullptr || jnt_zero == nullptr || out_act_zero == nullptr) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_DIM_MISMATCH, 0u);
        return CORD_ERR_INVAL;
    }
    if (jnt_count != kAnkleDof || act_count != kAnkleDof) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_DIM_MISMATCH, 0u);
        return CORD_ERR_INVAL;
    }
    if (!std::isfinite(jnt_zero[0]) || !std::isfinite(jnt_zero[1])) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_NON_FINITE, 0u);
        return CORD_ERR_INVAL;
    }
    const auto& cfg = *static_cast<const ParallelAnkleConfig*>(ctx);
    if (!joint_in_bounds(cfg, jnt_zero[0], jnt_zero[1])) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_OUT_OF_SPACE, 0u);
        return CORD_ERR_RANGE;
    }
    const Jacobian2x2 jacobian = forward_jacobian(cfg, jnt_zero[0], jnt_zero[1]);
    const MatrixMetrics metrics = compute_metrics(jacobian);
    if (out_diag != nullptr) {
        out_diag->sigma_min = metrics.sigma_min;
        out_diag->cond_number = metrics.cond_number;
    }
    if (!std::isfinite(metrics.sigma_min) || !(metrics.sigma_min >= cfg.min_sigma)) {
        set_diag_failure(out_diag, CORD_HAL_TRANSFORM_SINGULARITY, 0u);
        return CORD_ERR_RANGE;
    }
    forward_map(cfg, jnt_zero[0], jnt_zero[1], out_act_zero[0], out_act_zero[1]);
    if (out_diag != nullptr) {
        out_diag->status = CORD_HAL_TRANSFORM_OK;
    }
    return CORD_OK;
}

const cord_hal_transform_ops_t kParallelAnkleOps = {
    (CORD_ABI_MAJOR << 16) | CORD_ABI_MINOR,
    static_cast<uint32_t>(sizeof(cord_hal_transform_ops_t)),
    kAnkleDof,
    kAnkleDof,
    transform_create,
    transform_destroy,
    transform_fk,
    transform_ik,
    transform_ik_zero_pose,
};

}  // namespace

const cord_hal_transform_ops_t* parallel_ankle_2dof_ops() noexcept {
    return &kParallelAnkleOps;
}

const cord_hal_transform_ops_t* find_transform_ops(const char* kind) noexcept {
    if (kind == nullptr) {
        return nullptr;
    }
    static constexpr char kKindName[] = "parallel_ankle_2dof";
    const char* lhs = kind;
    const char* rhs = kKindName;
    while (*lhs != '\0' && *rhs != '\0' && *lhs == *rhs) {
        ++lhs;
        ++rhs;
    }
    if (*lhs == '\0' && *rhs == '\0') {
        return &kParallelAnkleOps;
    }
    return nullptr;
}

}  // namespace cord::core
