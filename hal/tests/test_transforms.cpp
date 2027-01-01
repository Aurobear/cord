/**
 * @file test_transforms.cpp
 * @brief L1 并联踝变换纯核心单测：FK/IK 往返、J^T 虚功守恒、零位映射与拒绝分支。
 */

#include "cord/core/transforms.hpp"

#include <cmath>
#include <cstdio>

namespace {

int failures = 0;

#define CORD_TEST_CHECK(condition)                                                    \
    do {                                                                              \
        if (!(condition)) {                                                           \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
            ++failures;                                                               \
        }                                                                             \
    } while (0)

using namespace cord::core;

void test_ops_and_lookup() {
    const cord_hal_transform_ops_t* ops = parallel_ankle_2dof_ops();
    CORD_TEST_CHECK(ops != nullptr);
    CORD_TEST_CHECK(find_transform_ops("parallel_ankle_2dof") == ops);
    CORD_TEST_CHECK(find_transform_ops("parallel_ankle_2dof_x") == nullptr);
    CORD_TEST_CHECK(find_transform_ops("unknown") == nullptr);
    CORD_TEST_CHECK(find_transform_ops(nullptr) == nullptr);
    CORD_TEST_CHECK(ops->input_dof == 2u);
    CORD_TEST_CHECK(ops->output_dof == 2u);
    CORD_TEST_CHECK(ops->struct_size == static_cast<uint32_t>(sizeof(cord_hal_transform_ops_t)));
}

void test_create_and_validation() {
    const cord_hal_transform_ops_t* ops = parallel_ankle_2dof_ops();
    void* ctx = nullptr;
    CORD_TEST_CHECK(ops->create(nullptr, nullptr) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(ops->create(nullptr, &ctx) == CORD_OK);
    CORD_TEST_CHECK(ctx != nullptr);
    ops->destroy(ctx);

    ParallelAnkleConfig bad{};
    bad.max_iterations = 0u;
    ctx = nullptr;
    CORD_TEST_CHECK(ops->create(&bad, &ctx) == CORD_ERR_INVAL);
    CORD_TEST_CHECK(ctx == nullptr);
    bad = ParallelAnkleConfig{};
    bad.l_arm = 0.0;
    CORD_TEST_CHECK(ops->create(&bad, &ctx) == CORD_ERR_INVAL);
}

void test_roundtrip_and_metrics() {
    const cord_hal_transform_ops_t* ops = parallel_ankle_2dof_ops();
    ParallelAnkleConfig cfg{};
    cfg.d_bar = 0.05;
    cfg.l_arm = 0.045;
    cfg.side_sign = -1.0;
    cfg.min_sigma = 1e-3;
    cfg.max_iterations = 20u;
    void* ctx = nullptr;
    CORD_TEST_CHECK(ops->create(&cfg, &ctx) == CORD_OK);

    const double poses[5][2] = {
        {0.0, 0.0}, {0.3, 0.1}, {-0.5, 0.2}, {0.6, -0.3}, {-0.85, 0.35},
    };
    for (uint32_t index = 0u; index < 5u; ++index) {
        const double pitch = poses[index][0];
        const double roll = poses[index][1];
        const double jnt_q[2] = {pitch, roll};
        const double jnt_dq[2] = {0.4, -0.2};
        const double jnt_tau[2] = {1.5, -0.7};
        double act_q[2] = {0.0, 0.0};
        double act_dq[2] = {0.0, 0.0};
        double act_tau[2] = {0.0, 0.0};
        cord_hal_transform_diag_t diag{};
        const int32_t ik_ret =
            ops->ik(ctx, jnt_q, jnt_dq, jnt_tau, nullptr, nullptr, 2u, 2u, 0u, act_q, act_dq, act_tau, &diag);
        CORD_TEST_CHECK(ik_ret == CORD_OK);
        CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_OK);
        CORD_TEST_CHECK(diag.sigma_min > 0.0);
        CORD_TEST_CHECK(diag.cond_number >= 1.0);

        double out_q[2] = {0.0, 0.0};
        double out_dq[2] = {0.0, 0.0};
        double out_tau[2] = {0.0, 0.0};
        cord_hal_transform_diag_t fk_diag{};
        const int32_t fk_ret = ops->fk(ctx, act_q, act_dq, act_tau, 2u, out_q, out_dq, out_tau, 2u, &fk_diag);
        CORD_TEST_CHECK(fk_ret == CORD_OK);
        CORD_TEST_CHECK(fk_diag.status == CORD_HAL_TRANSFORM_OK);
        CORD_TEST_CHECK(std::fabs(out_q[0] - pitch) < 1e-9);
        CORD_TEST_CHECK(std::fabs(out_q[1] - roll) < 1e-9);
        CORD_TEST_CHECK(std::fabs(out_dq[0] - jnt_dq[0]) < 1e-9);
        CORD_TEST_CHECK(std::fabs(out_dq[1] - jnt_dq[1]) < 1e-9);
        CORD_TEST_CHECK(std::fabs(out_tau[0] - jnt_tau[0]) < 1e-9);
        CORD_TEST_CHECK(std::fabs(out_tau[1] - jnt_tau[1]) < 1e-9);

        /* J^T 虚功守恒：τ_a·dq_a == τ_j·dq_j。 */
        const double act_power = act_tau[0] * act_dq[0] + act_tau[1] * act_dq[1];
        const double jnt_power = jnt_tau[0] * jnt_dq[0] + jnt_tau[1] * jnt_dq[1];
        CORD_TEST_CHECK(std::fabs(act_power - jnt_power) < 1e-9);
    }

    /* ik_zero_pose 与 IK 输出一致。 */
    const double jnt_zero[2] = {0.2, -0.1};
    double zero_out[2] = {0.0, 0.0};
    cord_hal_transform_diag_t zero_diag{};
    CORD_TEST_CHECK(ops->ik_zero_pose(ctx, jnt_zero, 2u, zero_out, 2u, &zero_diag) == CORD_OK);
    CORD_TEST_CHECK(zero_diag.status == CORD_HAL_TRANSFORM_OK);
    double ik_ref_q[2] = {0.0, 0.0};
    cord_hal_transform_diag_t ik_diag{};
    CORD_TEST_CHECK(ops->ik(ctx, jnt_zero, nullptr, nullptr, nullptr, nullptr, 2u, 2u, 0u, ik_ref_q, nullptr,
                            nullptr, &ik_diag) == CORD_OK);
    CORD_TEST_CHECK(std::fabs(zero_out[0] - ik_ref_q[0]) < 1e-12);
    CORD_TEST_CHECK(std::fabs(zero_out[1] - ik_ref_q[1]) < 1e-12);

    ops->destroy(ctx);
}

void test_rejections() {
    const cord_hal_transform_ops_t* ops = parallel_ankle_2dof_ops();
    ParallelAnkleConfig cfg{};
    void* ctx = nullptr;
    CORD_TEST_CHECK(ops->create(&cfg, &ctx) == CORD_OK);

    double act_q[2] = {0.0, 0.0};
    double act_dq[2] = {0.0, 0.0};
    double act_tau[2] = {0.0, 0.0};
    double jnt_dq[2] = {0.0, 0.0};
    double jnt_tau[2] = {0.0, 0.0};
    cord_hal_transform_diag_t diag{};

    /* 越界拒绝 OUT_OF_SPACE。 */
    const double out_of_bounds[2] = {cfg.pitch_max + 0.01, 0.0};
    const int32_t ret_ik = ops->ik(ctx, out_of_bounds, jnt_dq, jnt_tau, nullptr, nullptr, 2u, 2u, 0u, act_q,
                                   act_dq, act_tau, &diag);
    CORD_TEST_CHECK(ret_ik != CORD_OK);
    CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_OUT_OF_SPACE);

    const int32_t ret_zero = ops->ik_zero_pose(ctx, out_of_bounds, 2u, act_q, 2u, &diag);
    CORD_TEST_CHECK(ret_zero != CORD_OK);
    CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_OUT_OF_SPACE);

    /* 非有限拒绝。 */
    const double nan_q[2] = {std::nan(""), 0.0};
    const int32_t ret_nan =
        ops->ik(ctx, nan_q, jnt_dq, jnt_tau, nullptr, nullptr, 2u, 2u, 0u, act_q, act_dq, act_tau, &diag);
    CORD_TEST_CHECK(ret_nan != CORD_OK);
    CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_NON_FINITE);

    const double inf_act[2] = {0.0, std::numeric_limits<double>::infinity()};
    double out_q[2] = {0.0, 0.0};
    double out_dq[2] = {0.0, 0.0};
    double out_tau[2] = {0.0, 0.0};
    const int32_t ret_fk_nan = ops->fk(ctx, inf_act, nullptr, nullptr, 2u, out_q, out_dq, out_tau, 2u, &diag);
    CORD_TEST_CHECK(ret_fk_nan != CORD_OK);
    CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_NON_FINITE);

    /* 维度不匹配拒绝。 */
    const double finite_q[2] = {0.1, 0.0};
    const int32_t ret_dim =
        ops->ik(ctx, finite_q, jnt_dq, jnt_tau, nullptr, nullptr, 1u, 2u, 0u, act_q, act_dq, act_tau, &diag);
    CORD_TEST_CHECK(ret_dim != CORD_OK);
    CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_DIM_MISMATCH);

    /* bypass 直通（越界目标亦透传）。 */
    const double bypass_q[2] = {10.0, -5.0};
    const double bypass_dq[2] = {1.0, 2.0};
    const double bypass_tau[2] = {3.0, 4.0};
    double by_act_q[2] = {0.0, 0.0};
    double by_act_dq[2] = {0.0, 0.0};
    double by_act_tau[2] = {0.0, 0.0};
    const int32_t ret_bypass = ops->ik(ctx, bypass_q, bypass_dq, bypass_tau, nullptr, nullptr, 2u, 2u, 1u,
                                       by_act_q, by_act_dq, by_act_tau, &diag);
    CORD_TEST_CHECK(ret_bypass == CORD_OK);
    CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_OK);
    CORD_TEST_CHECK(by_act_q[0] == 10.0 && by_act_q[1] == -5.0);
    CORD_TEST_CHECK(by_act_dq[0] == 1.0 && by_act_dq[1] == 2.0);
    CORD_TEST_CHECK(by_act_tau[0] == 3.0 && by_act_tau[1] == 4.0);

    ops->destroy(ctx);

    /* 奇异判定：提高 min_sigma 阈值应返回 SINGULARITY。 */
    ParallelAnkleConfig singular_cfg{};
    singular_cfg.min_sigma = 2.0;
    void* singular_ctx = nullptr;
    CORD_TEST_CHECK(ops->create(&singular_cfg, &singular_ctx) == CORD_OK);
    const int32_t ret_singular = ops->ik(singular_ctx, finite_q, jnt_dq, jnt_tau, nullptr, nullptr, 2u, 2u,
                                         0u, act_q, act_dq, act_tau, &diag);
    CORD_TEST_CHECK(ret_singular != CORD_OK);
    CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_SINGULARITY);

    const int32_t ret_fk_singular =
        ops->fk(singular_ctx, finite_q, nullptr, nullptr, 2u, out_q, out_dq, out_tau, 2u, &diag);
    CORD_TEST_CHECK(ret_fk_singular != CORD_OK);
    CORD_TEST_CHECK(diag.status == CORD_HAL_TRANSFORM_SINGULARITY);
    ops->destroy(singular_ctx);
}

}  // namespace

int main() {
    test_ops_and_lookup();
    test_create_and_validation();
    test_roundtrip_and_metrics();
    test_rejections();
    if (failures != 0) {
        std::fprintf(stderr, "test_transforms: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("test_transforms: ALL PASS\n");
    return 0;
}
