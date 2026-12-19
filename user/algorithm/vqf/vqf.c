//
// Created by mot on 2026/10/5.
//

#include "vqf.h"
// Copyright (c) 2024 Hugo Chiang
// SPDX-License-Identifier: MIT

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "arm_math.h"

_Static_assert(sizeof(vqf_real_t) == sizeof(float32_t), "VQF CMSIS-DSP path requires 32-bit float vqf_real_t");

#define VQF_EPS         FLT_EPSILON
#define VQF_NAN         ((vqf_double_t)NAN)
#define VQF_SQRT2_D     1.41421356237309504880
#define VQF_PI_D        3.14159265358979323846
#define VQF_PI_F        3.14159265358979323846f
#define VQF_DEG2RAD_F   0.01745329251994329577f
#define VQF_RAD2CDEG_F  5729.57795130823208768f /* 180 * 100 / pi */
#define VQF_CDEG2RAD_F  0.00017453292519943296f /* pi / (100 * 180) */

typedef struct vqf_params_s
{
    vqf_real_t tauAcc;
    vqf_real_t tauMag;
    bool motionBiasEstEnabled;
    bool restBiasEstEnabled;
    bool magDistRejectionEnabled;
    vqf_real_t biasSigmaInit;
    vqf_real_t biasForgettingTime;
    vqf_real_t biasClip;
    vqf_real_t biasSigmaMotion;
    vqf_real_t biasVerticalForgettingFactor;
    vqf_real_t biasSigmaRest;
    vqf_real_t restMinT;
    vqf_real_t restFilterTau;
    vqf_real_t restThGyr;
    vqf_real_t restThAcc;
    vqf_real_t magCurrentTau;
    vqf_real_t magRefTau;
    vqf_real_t magNormTh;
    vqf_real_t magDipTh;
    vqf_real_t magNewTime;
    vqf_real_t magNewFirstTime;
    vqf_real_t magNewMinGyr;
    vqf_real_t magMinUndisturbedTime;
    vqf_real_t magMaxRejectionTime;
    vqf_real_t magRejectionFactor;
} vqf_params_t;

/* CMSIS-DSP DF2T 系数排列为 {b0, b1, b2, -a1, -a2}（反馈项符号与 scipy.signal.lfilter 相反）。 */
typedef struct vqf_coeffs_s
{
    vqf_real_t gyrTs;
    vqf_real_t accTs;
    vqf_real_t magTs;
    vqf_double_t accLpCoeffs[5];
    vqf_real_t kMag;
    vqf_real_t biasP0;
    vqf_real_t biasV;
    vqf_real_t biasMotionW;
    vqf_real_t biasVerticalW;
    vqf_real_t biasRestW;
    vqf_double_t restGyrLpCoeffs[5];
    vqf_double_t restAccLpCoeffs[5];
    vqf_real_t kMagRef;
    vqf_double_t magNormDipLpCoeffs[5];
} vqf_coeffs_t;

typedef struct vqf_state_s
{
    vqf_real_t gyrQuat[4];
    vqf_real_t accQuat[4];
    vqf_real_t delta;
    bool restDetected;
    bool magDistDetected;
    vqf_real_t lastAccLp[3];
    vqf_double_t accLpState[3 * 2];
    vqf_real_t lastAccCorrAngularRate;
    vqf_real_t kMagInit;
    vqf_real_t lastMagDisAngle;
    vqf_real_t lastMagCorrAngularRate;
    vqf_real_t bias[3];
    vqf_real_t biasP[9];
    vqf_double_t motionBiasEstRLpState[9 * 2];
    vqf_double_t motionBiasEstBiasLpState[2 * 2];
    vqf_real_t restLastSquaredDeviations[2];
    vqf_real_t restT;
    vqf_real_t restLastGyrLp[3];
    vqf_double_t restGyrLpState[3 * 2];
    vqf_real_t restLastAccLp[3];
    vqf_double_t restAccLpState[3 * 2];
    vqf_real_t magRefNorm;
    vqf_real_t magRefDip;
    vqf_real_t magUndisturbedT;
    vqf_real_t magRejectT;
    vqf_real_t magCandidateNorm;
    vqf_real_t magCandidateDip;
    vqf_real_t magCandidateT;
    vqf_real_t magNormDip[2];
    vqf_double_t magNormDipLpState[2 * 2];
} vqf_state_t;

static vqf_params_t params;
static vqf_coeffs_t coeffs;
static vqf_state_t state;

static void init_params(void)
{
    params.tauAcc = 3.0f;
    params.tauMag = 9.0f;
    params.motionBiasEstEnabled = true;
    params.restBiasEstEnabled = true;
    params.magDistRejectionEnabled = true;
    params.biasSigmaInit = 0.5f;
    params.biasForgettingTime = 100.0f;
    params.biasClip = 2.0f;
    params.biasSigmaMotion = 0.1f;
    params.biasVerticalForgettingFactor = 0.0001f;
    params.biasSigmaRest = 0.03f;
    params.restMinT = 1.5f;
    params.restFilterTau = 0.5f;
    params.restThGyr = 2.0f;
    params.restThAcc = 0.5f;
    params.magCurrentTau = 0.05f;
    params.magRefTau = 20.0f;
    params.magNormTh = 0.1f;
    params.magDipTh = 10.0f;
    params.magNewTime = 20.0f;
    params.magNewFirstTime = 5.0f;
    params.magNewMinGyr = 20.0f;
    params.magMinUndisturbedTime = 0.5f;
    params.magMaxRejectionTime = 60.0f;
    params.magRejectionFactor = 2.0f;
}

static void vqf_fill_real(vqf_real_t *dst, size_t n, vqf_real_t val)
{
    for (size_t i = 0; i < n; i++)
    {
        dst[i] = val;
    }
}

static void vqf_fill_double(vqf_double_t *dst, size_t n, vqf_double_t val)
{
    for (size_t i = 0; i < n; i++)
    {
        dst[i] = val;
    }
}

static inline vqf_real_t vqf_square(vqf_real_t x)
{
    return x * x;
}

static inline vqf_real_t vqf_max(vqf_real_t a, vqf_real_t b)
{
    return (a > b) ? a : b;
}

static inline vqf_real_t vqf_min(vqf_real_t a, vqf_real_t b)
{
    return (a < b) ? a : b;
}

static inline vqf_real_t vqf_sqrt(vqf_real_t x)
{
    float32_t out = 0.0f;
    (void)arm_sqrt_f32((float32_t)x, &out);
    return (vqf_real_t)out;
}

static inline vqf_real_t vqf_atan2(vqf_real_t y, vqf_real_t x)
{
    float32_t out = 0.0f;
    if (arm_atan2_f32((float32_t)y, (float32_t)x, &out) != ARM_MATH_SUCCESS)
    {
        return 0.0f;
    }
    return (vqf_real_t)out;
}

static inline vqf_real_t vqf_acos(vqf_real_t x)
{
    const vqf_real_t clamped = vqf_max(vqf_min(x, 1.0f), -1.0f);
    const vqf_real_t sin_val = vqf_sqrt(vqf_max(1.0f - clamped * clamped, 0.0f));
    return vqf_atan2(sin_val, clamped);
}

static inline vqf_real_t vqf_asin(vqf_real_t x)
{
    const vqf_real_t clamped = vqf_max(vqf_min(x, 1.0f), -1.0f);
    const vqf_real_t cos_val = vqf_sqrt(vqf_max(1.0f - clamped * clamped, 0.0f));
    return vqf_atan2(clamped, cos_val);
}

static vqf_real_t norm(const vqf_real_t *vec, size_t n)
{
    float32_t sum_sq = 0.0f;
    arm_dot_prod_f32((const float32_t *)vec, (const float32_t *)vec, (uint32_t)n, &sum_sq);
    return vqf_sqrt((vqf_real_t)sum_sq);
}

static void normalize(vqf_real_t *vec, size_t n)
{
    const vqf_real_t mag = norm(vec, n);
    if (mag < VQF_EPS)
    {
        return;
    }
    if (n == 4U)
    {
        arm_quaternion_normalize_f32((const float32_t *)vec, (float32_t *)vec, 1U);
    }
    else
    {
        arm_scale_f32((const float32_t *)vec, 1.0f / (float32_t)mag, (float32_t *)vec, (uint32_t)n);
    }
}

static void clip(vqf_real_t *vec, size_t n, vqf_real_t min_val, vqf_real_t max_val)
{
    for (size_t i = 0; i < n; i++)
    {
        if (vec[i] < min_val)
        {
            vec[i] = min_val;
        }
        else if (vec[i] > max_val)
        {
            vec[i] = max_val;
        }
    }
}

static void quatMultiply(const vqf_real_t *q1, const vqf_real_t *q2, vqf_real_t *out)
{
    float32_t tmp[4];
    arm_quaternion_product_single_f32((const float32_t *)q1, (const float32_t *)q2, tmp);
    memcpy(out, tmp, sizeof(tmp));
}

static void quatSetToIdentity(vqf_real_t *out)
{
    out[0] = 1.0f;
    out[1] = 0.0f;
    out[2] = 0.0f;
    out[3] = 0.0f;
}

static void quatApplyDelta(const vqf_real_t *q, vqf_real_t delta, vqf_real_t *out)
{
    const float32_t half = 0.5f * (float32_t)delta;
    const float32_t delta_quat[4] = {cosf(half), 0.0f, 0.0f, sinf(half)};
    quatMultiply(delta_quat, q, out);
}

static void quatRotate(const vqf_real_t *q, const vqf_real_t *v, vqf_real_t *out)
{
    const vqf_real_t x = (1.0f - 2.0f * q[2] * q[2] - 2.0f * q[3] * q[3]) * v[0]
                       + 2.0f * v[1] * (q[2] * q[1] - q[0] * q[3])
                       + 2.0f * v[2] * (q[0] * q[2] + q[3] * q[1]);
    const vqf_real_t y = 2.0f * v[0] * (q[0] * q[3] + q[2] * q[1])
                       + v[1] * (1.0f - 2.0f * q[1] * q[1] - 2.0f * q[3] * q[3])
                       + 2.0f * v[2] * (q[2] * q[3] - q[1] * q[0]);
    const vqf_real_t z = 2.0f * v[0] * (q[3] * q[1] - q[0] * q[2])
                       + 2.0f * v[1] * (q[0] * q[1] + q[3] * q[2])
                       + v[2] * (1.0f - 2.0f * q[1] * q[1] - 2.0f * q[2] * q[2]);
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

static vqf_real_t gainFromTau(vqf_real_t tau, vqf_real_t ts)
{
    if (tau < 0.0f)
    {
        return 0.0f;
    }
    if (tau == 0.0f)
    {
        return 1.0f;
    }
    return 1.0f - expf(-(float)ts / (float)tau);
}

/* 计算二阶 Butterworth 低通系数，直接以 CMSIS-DSP DF2T 符号约定存入 {b0, b1, b2, -a1, -a2}。 */
static void filterCoeffs(vqf_real_t tau, vqf_real_t ts, vqf_double_t out_coeffs[5])
{
    /* tau <= 0、ts <= 0 或 tau < ts/2（截止频率超过 90% 奈奎斯特频率）时改为直通，避免除零与 IIR 失稳。 */
    if (tau <= 0.0f || ts <= 0.0f || tau < 0.5f * ts)
    {
        out_coeffs[0] = (vqf_double_t)1.0;
        out_coeffs[1] = (vqf_double_t)0.0;
        out_coeffs[2] = (vqf_double_t)0.0;
        out_coeffs[3] = (vqf_double_t)0.0;
        out_coeffs[4] = (vqf_double_t)0.0;
        return;
    }

#ifdef VQF_TEST_F32_FILTER
    const float fc = (float)(VQF_SQRT2_D / (2.0 * VQF_PI_D)) / (float)tau;
    const float c = tanf(VQF_PI_F * fc * (float)ts);
    const float d = c * c + (float)VQF_SQRT2_D * c + 1.0f;
    const float b0 = (c * c) / d;
    const float a1 = 2.0f * (c * c - 1.0f) / d;
    const float a2 = (1.0f - (float)VQF_SQRT2_D * c + c * c) / d;
    out_coeffs[0] = b0;
    out_coeffs[1] = 2.0f * b0;
    out_coeffs[2] = b0;
    out_coeffs[3] = -a1;
    out_coeffs[4] = -a2;
#else
    const double fc = (VQF_SQRT2_D / (2.0 * VQF_PI_D)) / (double)tau;
    const double c = tan(VQF_PI_D * fc * (double)ts);
    const double d = c * c + VQF_SQRT2_D * c + 1.0;
    const double b0 = (c * c) / d;
    const double a1 = 2.0 * (c * c - 1.0) / d;
    const double a2 = (1.0 - VQF_SQRT2_D * c + c * c) / d;
    out_coeffs[0] = b0;
    out_coeffs[1] = 2.0 * b0;
    out_coeffs[2] = b0;
    out_coeffs[3] = -a1;
    out_coeffs[4] = -a2;
#endif
}

/* 稳态初值（y = x = x0）：coeffs = {b0, b1, b2, -a1, -a2}，故 d1 = x0*(1 - b0)，d2 = x0*(b2 + (-a2))。 */
static void filterInitialState(vqf_real_t x0, const vqf_double_t c[5], vqf_double_t *out)
{
    out[0] = (vqf_double_t)x0 * ((vqf_double_t)1.0 - c[0]);
    out[1] = (vqf_double_t)x0 * (c[2] + c[4]);
}

static void filterAdaptStateForCoeffChange(const vqf_real_t *last_y, size_t n,
                                           const vqf_double_t c_old[5], const vqf_double_t c_new[5],
                                           vqf_double_t *flt_state)
{
    if (isnan(flt_state[0]))
    {
        return;
    }
    for (size_t i = 0; i < n; i++)
    {
        flt_state[2U * i] += (c_old[0] - c_new[0]) * (vqf_double_t)last_y[i];
        flt_state[2U * i + 1U] += (c_old[1] - c_new[1] + c_old[3] - c_new[3]) * (vqf_double_t)last_y[i];
    }
}

static vqf_real_t filterStep(vqf_real_t x, const vqf_double_t c[5], vqf_double_t *flt_state)
{
#ifdef VQF_TEST_F32_FILTER
    const arm_biquad_cascade_df2T_instance_f32 inst = {1U, flt_state, c};
    float32_t in_sample = (float32_t)x;
    float32_t out_sample = 0.0f;
    arm_biquad_cascade_df2T_f32(&inst, &in_sample, &out_sample, 1U);
    return (vqf_real_t)out_sample;
#else
    const arm_biquad_cascade_df2T_instance_f64 inst = {1U, flt_state, c};
    float64_t in_sample = (float64_t)x;
    float64_t out_sample = 0.0;
    arm_biquad_cascade_df2T_f64(&inst, &in_sample, &out_sample, 1U);
    return (vqf_real_t)out_sample;
#endif
}

static void filterVec(const vqf_real_t *x, size_t n, vqf_real_t tau, vqf_real_t ts,
                      const vqf_double_t c[5], vqf_double_t *flt_state, vqf_real_t *out)
{
    /* 初始化阶段用前 tau 时长的均值求解稳态初始条件，避免依赖单一样本。 */
    if (isnan(flt_state[0]))
    {
        if (isnan(flt_state[1]))
        {
            flt_state[1] = 0.0;
            for (size_t i = 0; i < n; i++)
            {
                flt_state[2U + i] = 0.0;
            }
        }
        flt_state[1] += 1.0;
        for (size_t i = 0; i < n; i++)
        {
            flt_state[2U + i] += (vqf_double_t)x[i];
            out[i] = (vqf_real_t)(flt_state[2U + i] / flt_state[1]);
        }
        if (flt_state[1] * (vqf_double_t)ts >= (vqf_double_t)tau)
        {
            for (size_t i = 0; i < n; i++)
            {
                filterInitialState(out[i], c, flt_state + 2U * i);
            }
        }
        return;
    }

    for (size_t i = 0; i < n; i++)
    {
        out[i] = filterStep(x[i], c, flt_state + 2U * i);
    }
}

static void matrix3SetToScaledIdentity(vqf_real_t scale, vqf_real_t *out)
{
    out[0] = scale; out[1] = 0.0f;  out[2] = 0.0f;
    out[3] = 0.0f;  out[4] = scale; out[5] = 0.0f;
    out[6] = 0.0f;  out[7] = 0.0f;  out[8] = scale;
}

static void matrix3Multiply(const vqf_real_t *in1, const vqf_real_t *in2, vqf_real_t *out)
{
    float32_t tmp[9];
    arm_matrix_instance_f32 m1;
    arm_matrix_instance_f32 m2;
    arm_matrix_instance_f32 md;

    arm_mat_init_f32(&m1, 3U, 3U, (float32_t *)in1);
    arm_mat_init_f32(&m2, 3U, 3U, (float32_t *)in2);
    arm_mat_init_f32(&md, 3U, 3U, tmp);
    (void)arm_mat_mult_f32(&m1, &m2, &md);
    memcpy(out, tmp, sizeof(tmp));
}

static void matrix3MultiplyTpsFirst(const vqf_real_t *in1, const vqf_real_t *in2, vqf_real_t *out)
{
    float32_t t1[9];
    float32_t tmp[9];
    arm_matrix_instance_f32 m1;
    arm_matrix_instance_f32 mt;
    arm_matrix_instance_f32 m2;
    arm_matrix_instance_f32 md;

    arm_mat_init_f32(&m1, 3U, 3U, (float32_t *)in1);
    arm_mat_init_f32(&mt, 3U, 3U, t1);
    arm_mat_init_f32(&m2, 3U, 3U, (float32_t *)in2);
    arm_mat_init_f32(&md, 3U, 3U, tmp);
    (void)arm_mat_trans_f32(&m1, &mt);
    (void)arm_mat_mult_f32(&mt, &m2, &md);
    memcpy(out, tmp, sizeof(tmp));
}

static void matrix3MultiplyTpsSecond(const vqf_real_t *in1, const vqf_real_t *in2, vqf_real_t *out)
{
    float32_t t2[9];
    float32_t tmp[9];
    arm_matrix_instance_f32 m1;
    arm_matrix_instance_f32 m2;
    arm_matrix_instance_f32 mt;
    arm_matrix_instance_f32 md;

    arm_mat_init_f32(&m1, 3U, 3U, (float32_t *)in1);
    arm_mat_init_f32(&m2, 3U, 3U, (float32_t *)in2);
    arm_mat_init_f32(&mt, 3U, 3U, t2);
    arm_mat_init_f32(&md, 3U, 3U, tmp);
    (void)arm_mat_trans_f32(&m2, &mt);
    (void)arm_mat_mult_f32(&m1, &mt, &md);
    memcpy(out, tmp, sizeof(tmp));
}

/* 3x3 伴随矩阵求逆：W 对角含 4e10 量级垂直权重，余子式用 vqf_double_t 防止溢出且仅做 1 次除法。 */
static bool matrix3Inv(const vqf_real_t *in, vqf_real_t *out)
{
    const vqf_double_t a = (vqf_double_t)in[4] * (vqf_double_t)in[8] - (vqf_double_t)in[5] * (vqf_double_t)in[7];
    const vqf_double_t d = (vqf_double_t)in[2] * (vqf_double_t)in[7] - (vqf_double_t)in[1] * (vqf_double_t)in[8];
    const vqf_double_t g = (vqf_double_t)in[1] * (vqf_double_t)in[5] - (vqf_double_t)in[2] * (vqf_double_t)in[4];
    const vqf_double_t b = (vqf_double_t)in[5] * (vqf_double_t)in[6] - (vqf_double_t)in[3] * (vqf_double_t)in[8];
    const vqf_double_t e = (vqf_double_t)in[0] * (vqf_double_t)in[8] - (vqf_double_t)in[2] * (vqf_double_t)in[6];
    const vqf_double_t h = (vqf_double_t)in[2] * (vqf_double_t)in[3] - (vqf_double_t)in[0] * (vqf_double_t)in[5];
    const vqf_double_t c = (vqf_double_t)in[3] * (vqf_double_t)in[7] - (vqf_double_t)in[4] * (vqf_double_t)in[6];
    const vqf_double_t f = (vqf_double_t)in[1] * (vqf_double_t)in[6] - (vqf_double_t)in[0] * (vqf_double_t)in[7];
    const vqf_double_t i = (vqf_double_t)in[0] * (vqf_double_t)in[4] - (vqf_double_t)in[1] * (vqf_double_t)in[3];

    const vqf_double_t det = (vqf_double_t)in[0] * a + (vqf_double_t)in[1] * b + (vqf_double_t)in[2] * c;
    if (det >= -(vqf_double_t)VQF_EPS && det <= (vqf_double_t)VQF_EPS)
    {
        vqf_fill_real(out, 9U, 0.0f);
        return false;
    }

    const vqf_double_t inv_det = (vqf_double_t)1.0 / det;
    out[0] = (vqf_real_t)(a * inv_det);
    out[1] = (vqf_real_t)(d * inv_det);
    out[2] = (vqf_real_t)(g * inv_det);
    out[3] = (vqf_real_t)(b * inv_det);
    out[4] = (vqf_real_t)(e * inv_det);
    out[5] = (vqf_real_t)(h * inv_det);
    out[6] = (vqf_real_t)(c * inv_det);
    out[7] = (vqf_real_t)(f * inv_det);
    out[8] = (vqf_real_t)(i * inv_det);
    return true;
}

void updateGyrDt(const vqf_real_t *gyr, vqf_real_t dt)
{
    if (dt <= 0.0f)
    {
        dt = coeffs.gyrTs;
    }

    if (params.restBiasEstEnabled || params.magDistRejectionEnabled)
    {
        float32_t abs_gyr_lp[3];

        filterVec(gyr, 3U, params.restFilterTau, coeffs.gyrTs,
                  coeffs.restGyrLpCoeffs, state.restGyrLpState, state.restLastGyrLp);

        state.restLastSquaredDeviations[0] = vqf_square(gyr[0] - state.restLastGyrLp[0])
                                           + vqf_square(gyr[1] - state.restLastGyrLp[1])
                                           + vqf_square(gyr[2] - state.restLastGyrLp[2]);

        const vqf_real_t bias_clip = params.biasClip * VQF_DEG2RAD_F;
        arm_abs_f32((const float32_t *)state.restLastGyrLp, abs_gyr_lp, 3U);
        if (state.restLastSquaredDeviations[0] >= vqf_square(params.restThGyr * VQF_DEG2RAD_F)
            || abs_gyr_lp[0] > bias_clip || abs_gyr_lp[1] > bias_clip || abs_gyr_lp[2] > bias_clip)
        {
            state.restT = 0.0f;
            state.restDetected = false;
        }
    }

    const vqf_real_t gyr_no_bias[3] = {
        gyr[0] - state.bias[0],
        gyr[1] - state.bias[1],
        gyr[2] - state.bias[2]
    };

    const vqf_real_t gyr_norm = norm(gyr_no_bias, 3U);
    if (gyr_norm > VQF_EPS)
    {
        const float32_t half_angle = 0.5f * (float32_t)(gyr_norm * dt);
        vqf_real_t c;
        vqf_real_t s;
        if (half_angle < 0.1f)
        {
            /* 小角 3 项霍纳多项式达到 float32 机器精度（误差 < 2e-9），规避 512 点查表弦误差且免除除法。 */
            const float32_t x2 = half_angle * half_angle;
            c = 1.0f - x2 * (0.5f - x2 * (1.0f / 24.0f));
            s = 0.5f * dt * (1.0f - x2 * ((1.0f / 6.0f) - x2 * (1.0f / 120.0f)));
        }
        else
        {
            c = cosf(half_angle);
            s = sinf(half_angle) / gyr_norm;
        }
        const vqf_real_t step_quat[4] = {c, s * gyr_no_bias[0], s * gyr_no_bias[1], s * gyr_no_bias[2]};
        quatMultiply(state.gyrQuat, step_quat, state.gyrQuat);
        normalize(state.gyrQuat, 4U);
    }
}

void updateGyr(const vqf_real_t *gyr)
{
    updateGyrDt(gyr, coeffs.gyrTs);
}

void updateAcc(const vqf_real_t *acc)
{
    /* VQF 当前是单例且只由 INS_Task 调用；复用工作区避免滤波和偏置估计数组占用任务栈。 */
    static vqf_real_t acc_earth[3];
    static vqf_real_t acc_correction_quat[4];
    static vqf_real_t rotation_matrix[9];
    static vqf_real_t bias_lp[2];
    static vqf_real_t measurement_weight[3];
    static vqf_real_t measurement_error[3];
    static vqf_real_t kalman_gain[9];

    if (acc[0] == 0.0f && acc[1] == 0.0f && acc[2] == 0.0f)
    {
        return;
    }

    if (params.restBiasEstEnabled)
    {
        filterVec(acc, 3U, params.restFilterTau, coeffs.accTs,
                  coeffs.restAccLpCoeffs, state.restAccLpState, state.restLastAccLp);

        state.restLastSquaredDeviations[1] = vqf_square(acc[0] - state.restLastAccLp[0])
                                           + vqf_square(acc[1] - state.restLastAccLp[1])
                                           + vqf_square(acc[2] - state.restLastAccLp[2]);

        if (state.restLastSquaredDeviations[1] >= vqf_square(params.restThAcc))
        {
            state.restT = 0.0f;
            state.restDetected = false;
        }
        else
        {
            state.restT += coeffs.accTs;
            if (state.restT >= params.restMinT)
            {
                state.restDetected = true;
            }
        }
    }

    /* 惯性系下对加速度做二阶低通滤波，再旋转至 6D 地理系并归一化。 */
    quatRotate(state.gyrQuat, acc, acc_earth);
    filterVec(acc_earth, 3U, params.tauAcc, coeffs.accTs,
              coeffs.accLpCoeffs, state.accLpState, state.lastAccLp);

    quatRotate(state.accQuat, state.lastAccLp, acc_earth);
    normalize(acc_earth, 3U);

    /* 倾角修正（pitch / roll）。 */
    const vqf_real_t acc_earth_z = vqf_max(vqf_min(acc_earth[2], 1.0f), -1.0f);
    const vqf_real_t q_w = vqf_sqrt(0.5f * (acc_earth_z + 1.0f));
    if (q_w > 1e-6f)
    {
        acc_correction_quat[0] = q_w;
        acc_correction_quat[1] = 0.5f * acc_earth[1] / q_w;
        acc_correction_quat[2] = -0.5f * acc_earth[0] / q_w;
        acc_correction_quat[3] = 0.0f;
    }
    else
    {
        acc_correction_quat[0] = 0.0f;
        acc_correction_quat[1] = 1.0f;
        acc_correction_quat[2] = 0.0f;
        acc_correction_quat[3] = 0.0f;
    }
    quatMultiply(acc_correction_quat, state.accQuat, state.accQuat);
    normalize(state.accQuat, 4U);

    state.lastAccCorrAngularRate = vqf_acos(acc_earth_z) / coeffs.accTs;

    if (params.motionBiasEstEnabled || params.restBiasEstEnabled)
    {
        const vqf_real_t bias_clip = params.biasClip * VQF_DEG2RAD_F;

        getQuat6D(acc_correction_quat);
        rotation_matrix[0] = 1.0f - 2.0f * vqf_square(acc_correction_quat[2]) - 2.0f * vqf_square(acc_correction_quat[3]);
        rotation_matrix[1] = 2.0f * (acc_correction_quat[2] * acc_correction_quat[1] - acc_correction_quat[0] * acc_correction_quat[3]);
        rotation_matrix[2] = 2.0f * (acc_correction_quat[0] * acc_correction_quat[2] + acc_correction_quat[3] * acc_correction_quat[1]);
        rotation_matrix[3] = 2.0f * (acc_correction_quat[0] * acc_correction_quat[3] + acc_correction_quat[2] * acc_correction_quat[1]);
        rotation_matrix[4] = 1.0f - 2.0f * vqf_square(acc_correction_quat[1]) - 2.0f * vqf_square(acc_correction_quat[3]);
        rotation_matrix[5] = 2.0f * (acc_correction_quat[2] * acc_correction_quat[3] - acc_correction_quat[1] * acc_correction_quat[0]);
        rotation_matrix[6] = 2.0f * (acc_correction_quat[3] * acc_correction_quat[1] - acc_correction_quat[0] * acc_correction_quat[2]);
        rotation_matrix[7] = 2.0f * (acc_correction_quat[0] * acc_correction_quat[1] + acc_correction_quat[3] * acc_correction_quat[2]);
        rotation_matrix[8] = 1.0f - 2.0f * vqf_square(acc_correction_quat[1]) - 2.0f * vqf_square(acc_correction_quat[2]);

        arm_dot_prod_f32(&rotation_matrix[0], state.bias, 3U, &bias_lp[0]);
        arm_dot_prod_f32(&rotation_matrix[3], state.bias, 3U, &bias_lp[1]);

        filterVec(rotation_matrix, 9U, params.tauAcc, coeffs.accTs,
                  coeffs.accLpCoeffs, state.motionBiasEstRLpState, rotation_matrix);
        filterVec(bias_lp, 2U, params.tauAcc, coeffs.accTs,
                  coeffs.accLpCoeffs, state.motionBiasEstBiasLpState, bias_lp);

        if (state.restDetected && params.restBiasEstEnabled)
        {
            measurement_error[0] = state.restLastGyrLp[0] - state.bias[0];
            measurement_error[1] = state.restLastGyrLp[1] - state.bias[1];
            measurement_error[2] = state.restLastGyrLp[2] - state.bias[2];
            matrix3SetToScaledIdentity(1.0f, rotation_matrix);
            vqf_fill_real(measurement_weight, 3U, coeffs.biasRestW);
        }
        else if (params.motionBiasEstEnabled)
        {
            float32_t rb0 = 0.0f;
            float32_t rb1 = 0.0f;
            float32_t rb2 = 0.0f;
            arm_dot_prod_f32(&rotation_matrix[0], state.bias, 3U, &rb0);
            arm_dot_prod_f32(&rotation_matrix[3], state.bias, 3U, &rb1);
            arm_dot_prod_f32(&rotation_matrix[6], state.bias, 3U, &rb2);

            measurement_error[0] = -acc_earth[1] / coeffs.accTs + bias_lp[0] - rb0;
            measurement_error[1] = acc_earth[0] / coeffs.accTs + bias_lp[1] - rb1;
            measurement_error[2] = -rb2;
            measurement_weight[0] = coeffs.biasMotionW;
            measurement_weight[1] = coeffs.biasMotionW;
            measurement_weight[2] = coeffs.biasVerticalW;
        }
        else
        {
            vqf_fill_real(measurement_weight, 3U, -1.0f);
        }

        /* 卡尔曼零偏更新。 */
        if (state.biasP[0] < coeffs.biasP0) state.biasP[0] += coeffs.biasV;
        if (state.biasP[4] < coeffs.biasP0) state.biasP[4] += coeffs.biasV;
        if (state.biasP[8] < coeffs.biasP0) state.biasP[8] += coeffs.biasV;

        if (measurement_weight[0] >= 0.0f)
        {
            float32_t delta_bias[3];

            clip(measurement_error, 3U, -bias_clip, bias_clip);

            matrix3MultiplyTpsSecond(state.biasP, rotation_matrix, kalman_gain);
            matrix3Multiply(rotation_matrix, kalman_gain, kalman_gain);
            kalman_gain[0] += measurement_weight[0];
            kalman_gain[4] += measurement_weight[1];
            kalman_gain[8] += measurement_weight[2];
            matrix3Inv(kalman_gain, kalman_gain);
            matrix3MultiplyTpsFirst(rotation_matrix, kalman_gain, kalman_gain);
            matrix3Multiply(state.biasP, kalman_gain, kalman_gain);

            arm_dot_prod_f32(&kalman_gain[0], measurement_error, 3U, &delta_bias[0]);
            arm_dot_prod_f32(&kalman_gain[3], measurement_error, 3U, &delta_bias[1]);
            arm_dot_prod_f32(&kalman_gain[6], measurement_error, 3U, &delta_bias[2]);
            state.bias[0] += delta_bias[0];
            state.bias[1] += delta_bias[1];
            state.bias[2] += delta_bias[2];

            matrix3Multiply(kalman_gain, rotation_matrix, kalman_gain);
            matrix3Multiply(kalman_gain, state.biasP, kalman_gain);
            for (size_t i = 0; i < 9U; i++)
            {
                state.biasP[i] -= kalman_gain[i];
            }

            clip(state.bias, 3U, -bias_clip, bias_clip);
        }
    }
}

void updateMag(const vqf_real_t *mag)
{
    vqf_real_t mag_earth[3];
    vqf_real_t acc_gyr_quat[4];

    if (mag[0] == 0.0f && mag[1] == 0.0f && mag[2] == 0.0f)
    {
        return;
    }

    getQuat6D(acc_gyr_quat);
    quatRotate(acc_gyr_quat, mag, mag_earth);

    if (params.magDistRejectionEnabled)
    {
        state.magNormDip[0] = norm(mag_earth, 3U);
        state.magNormDip[1] = -vqf_asin(mag_earth[2] / state.magNormDip[0]);

        if (params.magCurrentTau > 0.0f)
        {
            filterVec(state.magNormDip, 2U, params.magCurrentTau, coeffs.magTs,
                      coeffs.magNormDipLpCoeffs, state.magNormDipLpState, state.magNormDip);
        }

        if (fabsf(state.magNormDip[0] - state.magRefNorm) < params.magNormTh * state.magRefNorm
            && fabsf(state.magNormDip[1] - state.magRefDip) < params.magDipTh * VQF_DEG2RAD_F)
        {
            state.magUndisturbedT += coeffs.magTs;
            if (state.magUndisturbedT >= params.magMinUndisturbedTime)
            {
                state.magDistDetected = false;
                state.magRefNorm += coeffs.kMagRef * (state.magNormDip[0] - state.magRefNorm);
                state.magRefDip += coeffs.kMagRef * (state.magNormDip[1] - state.magRefDip);
            }
        }
        else
        {
            state.magUndisturbedT = 0.0f;
            state.magDistDetected = true;
        }

        if (fabsf(state.magNormDip[0] - state.magCandidateNorm) < params.magNormTh * state.magCandidateNorm
            && fabsf(state.magNormDip[1] - state.magCandidateDip) < params.magDipTh * VQF_DEG2RAD_F)
        {
            if (norm(state.restLastGyrLp, 3U) >= params.magNewMinGyr * VQF_DEG2RAD_F)
            {
                state.magCandidateT += coeffs.magTs;
            }
            state.magCandidateNorm += coeffs.kMagRef * (state.magNormDip[0] - state.magCandidateNorm);
            state.magCandidateDip += coeffs.kMagRef * (state.magNormDip[1] - state.magCandidateDip);

            if (state.magDistDetected && (state.magCandidateT >= params.magNewTime
                || (state.magRefNorm == 0.0f && state.magCandidateT >= params.magNewFirstTime)))
            {
                state.magRefNorm = state.magCandidateNorm;
                state.magRefDip = state.magCandidateDip;
                state.magDistDetected = false;
                state.magUndisturbedT = params.magMinUndisturbedTime;
            }
        }
        else
        {
            state.magCandidateT = 0.0f;
            state.magCandidateNorm = state.magNormDip[0];
            state.magCandidateDip = state.magNormDip[1];
        }
    }

    state.lastMagDisAngle = vqf_atan2(mag_earth[0], mag_earth[1]) - state.delta;
    if (state.lastMagDisAngle > VQF_PI_F)
    {
        state.lastMagDisAngle -= 2.0f * VQF_PI_F;
    }
    else if (state.lastMagDisAngle < -VQF_PI_F)
    {
        state.lastMagDisAngle += 2.0f * VQF_PI_F;
    }

    vqf_real_t k = coeffs.kMag;
    if (params.magDistRejectionEnabled)
    {
        if (state.magDistDetected)
        {
            if (state.magRejectT <= params.magMaxRejectionTime)
            {
                state.magRejectT += coeffs.magTs;
                k = 0.0f;
            }
            else
            {
                k /= params.magRejectionFactor;
            }
        }
        else
        {
            state.magRejectT = vqf_max(state.magRejectT - params.magRejectionFactor * coeffs.magTs, 0.0f);
        }
    }

    if (state.kMagInit != 0.0f)
    {
        if (k < state.kMagInit)
        {
            k = state.kMagInit;
        }
        state.kMagInit = state.kMagInit / (state.kMagInit + 1.0f);
        if (state.kMagInit * params.tauMag < coeffs.magTs)
        {
            state.kMagInit = 0.0f;
        }
    }

    state.delta += k * state.lastMagDisAngle;
    state.lastMagCorrAngularRate = k * state.lastMagDisAngle / coeffs.magTs;

    if (state.delta > VQF_PI_F)
    {
        state.delta -= 2.0f * VQF_PI_F;
    }
    else if (state.delta < -VQF_PI_F)
    {
        state.delta += 2.0f * VQF_PI_F;
    }
}

void getQuat3D(vqf_real_t *out)
{
    memcpy(out, state.gyrQuat, sizeof(state.gyrQuat));
}

void getQuat6D(vqf_real_t *out)
{
    quatMultiply(state.accQuat, state.gyrQuat, out);
}

void getQuat9D(vqf_real_t *out)
{
    quatMultiply(state.accQuat, state.gyrQuat, out);
    quatApplyDelta(out, state.delta, out);
}

vqf_real_t getDelta(void)
{
    return state.delta;
}

vqf_real_t getBiasEstimate(vqf_real_t *out)
{
    float32_t abs_p[9];

    if (out != NULL)
    {
        memcpy(out, state.bias, sizeof(state.bias));
    }

    arm_abs_f32((const float32_t *)state.biasP, abs_p, 9U);
    const vqf_real_t sum1 = abs_p[0] + abs_p[1] + abs_p[2];
    const vqf_real_t sum2 = abs_p[3] + abs_p[4] + abs_p[5];
    const vqf_real_t sum3 = abs_p[6] + abs_p[7] + abs_p[8];
    const vqf_real_t p = vqf_min(vqf_max(vqf_max(sum1, sum2), sum3), coeffs.biasP0);
    return vqf_sqrt(p) * VQF_CDEG2RAD_F;
}

void setBiasEstimate(const vqf_real_t *bias, vqf_real_t sigma)
{
    memcpy(state.bias, bias, sizeof(state.bias));
    if (sigma > 0.0f)
    {
        const vqf_real_t p = vqf_square(sigma * VQF_RAD2CDEG_F);
        matrix3SetToScaledIdentity(p, state.biasP);
    }
}

bool getRestDetected(void)
{
    return state.restDetected;
}

bool getMagDistDetected(void)
{
    return state.magDistDetected;
}

void setTauAcc(vqf_real_t tau_acc)
{
    vqf_double_t new_coeffs[5];
    vqf_real_t r_last[9];
    vqf_real_t bias_lp_last[2];

    if (params.tauAcc == tau_acc)
    {
        return;
    }
    params.tauAcc = tau_acc;

    filterCoeffs(params.tauAcc, coeffs.accTs, new_coeffs);
    filterAdaptStateForCoeffChange(state.lastAccLp, 3U, coeffs.accLpCoeffs, new_coeffs, state.accLpState);

    for (size_t i = 0; i < 9U; i++)
    {
        r_last[i] = (vqf_real_t)state.motionBiasEstRLpState[2U * i];
    }
    filterAdaptStateForCoeffChange(r_last, 9U, coeffs.accLpCoeffs, new_coeffs, state.motionBiasEstRLpState);

    for (size_t i = 0; i < 2U; i++)
    {
        bias_lp_last[i] = (vqf_real_t)state.motionBiasEstBiasLpState[2U * i];
    }
    filterAdaptStateForCoeffChange(bias_lp_last, 2U, coeffs.accLpCoeffs, new_coeffs, state.motionBiasEstBiasLpState);

    memcpy(coeffs.accLpCoeffs, new_coeffs, sizeof(new_coeffs));
}

static void resetState(void)
{
    quatSetToIdentity(state.gyrQuat);
    quatSetToIdentity(state.accQuat);
    state.delta = 0.0f;

    state.restDetected = false;
    state.magDistDetected = true;

    vqf_fill_real(state.lastAccLp, 3U, 0.0f);
    vqf_fill_double(state.accLpState, 3U * 2U, VQF_NAN);
    state.lastAccCorrAngularRate = 0.0f;

    state.kMagInit = 1.0f;
    state.lastMagDisAngle = 0.0f;
    state.lastMagCorrAngularRate = 0.0f;

    vqf_fill_real(state.bias, 3U, 0.0f);
    matrix3SetToScaledIdentity(coeffs.biasP0, state.biasP);

    vqf_fill_double(state.motionBiasEstRLpState, 9U * 2U, VQF_NAN);
    vqf_fill_double(state.motionBiasEstBiasLpState, 2U * 2U, VQF_NAN);

    vqf_fill_real(state.restLastSquaredDeviations, 2U, 0.0f);
    state.restT = 0.0f;
    vqf_fill_real(state.restLastGyrLp, 3U, 0.0f);
    vqf_fill_double(state.restGyrLpState, 3U * 2U, VQF_NAN);
    vqf_fill_real(state.restLastAccLp, 3U, 0.0f);
    vqf_fill_double(state.restAccLpState, 3U * 2U, VQF_NAN);

    state.magRefNorm = 0.0f;
    state.magRefDip = 0.0f;
    state.magUndisturbedT = 0.0f;
    state.magRejectT = params.magMaxRejectionTime;
    state.magCandidateNorm = -1.0f;
    state.magCandidateDip = 0.0f;
    state.magCandidateT = 0.0f;
    vqf_fill_real(state.magNormDip, 2U, 0.0f);
    vqf_fill_double(state.magNormDipLpState, 2U * 2U, VQF_NAN);
}

static void setup(void)
{
    filterCoeffs(params.tauAcc, coeffs.accTs, coeffs.accLpCoeffs);
    coeffs.kMag = gainFromTau(params.tauMag, coeffs.magTs);

    coeffs.biasP0 = vqf_square(params.biasSigmaInit * 100.0f);
    coeffs.biasV = vqf_square(0.1f * 100.0f) * coeffs.accTs / params.biasForgettingTime;

    const vqf_real_t p_motion = vqf_square(params.biasSigmaMotion * 100.0f);
    coeffs.biasMotionW = vqf_square(p_motion) / coeffs.biasV + p_motion;
    coeffs.biasVerticalW = coeffs.biasMotionW / vqf_max(params.biasVerticalForgettingFactor, 1e-10f);

    const vqf_real_t p_rest = vqf_square(params.biasSigmaRest * 100.0f);
    coeffs.biasRestW = vqf_square(p_rest) / coeffs.biasV + p_rest;

    filterCoeffs(params.restFilterTau, coeffs.gyrTs, coeffs.restGyrLpCoeffs);
    filterCoeffs(params.restFilterTau, coeffs.accTs, coeffs.restAccLpCoeffs);

    coeffs.kMagRef = gainFromTau(params.magRefTau, coeffs.magTs);
    if (params.magCurrentTau > 0.0f)
    {
        filterCoeffs(params.magCurrentTau, coeffs.magTs, coeffs.magNormDipLpCoeffs);
    }
    else
    {
        vqf_fill_double(coeffs.magNormDipLpCoeffs, 5U, VQF_NAN);
    }

    resetState();
}

void initVqf(vqf_real_t gyrTs, vqf_real_t accTs, vqf_real_t magTs)
{
    init_params();

    coeffs.gyrTs = gyrTs;
    coeffs.accTs = (accTs > 0.0f) ? accTs : gyrTs;
    coeffs.magTs = (magTs > 0.0f) ? magTs : gyrTs;

    setup();
}
