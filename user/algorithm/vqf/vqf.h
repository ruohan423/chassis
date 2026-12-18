//
// Created by mot on 2026/10/5.
//

#ifndef VQF_VQF_H
#define VQF_VQF_H

#include <stdbool.h>

/* 对齐官方 VQF_SINGLE_PRECISION 语义：姿态与矩阵运算使用单精度（配合 Cortex-M4F FPU 与 CMSIS-DSP），
 * 二阶 Butterworth IIR 滤波器系数与状态保留 double，避免 b0 ≈ 3.47e-7 系数截断失真。
 * VQF_TEST_F32_FILTER 仅用于主机仿真回归对比单精度 IIR 截断误差，生产固件不得启用。 */
#ifndef VQF_SINGLE_PRECISION
#define VQF_SINGLE_PRECISION
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef float vqf_real_t;
#ifdef VQF_TEST_F32_FILTER
typedef float vqf_double_t;
#else
typedef double vqf_double_t;
#endif

/* 三轴输入均为调用方持有的只读数组，仅在调用期间借用；VQF 不保存输入指针。 */
void updateGyr(const vqf_real_t *gyr);
/* 允许传入实测采样间隔 dt（单位 s）进行陀螺四元数积分；dt <= 0 时回退名义周期 gyrTs。 */
void updateGyrDt(const vqf_real_t *gyr, vqf_real_t dt);
void updateAcc(const vqf_real_t *acc);
void updateMag(const vqf_real_t *mag);
/* 四元数输出由调用方提供，函数仅在调用期间写入四个元素，不保存指针。 */
void getQuat3D(vqf_real_t *out);
void getQuat6D(vqf_real_t *out);
void getQuat9D(vqf_real_t *out);
vqf_real_t getDelta(void);
/* out 可为 NULL；非 NULL 时写入三个偏置分量，函数不保存指针。 */
vqf_real_t getBiasEstimate(vqf_real_t *out);
/* bias 为调用方持有的三个只读偏置分量，仅在调用期间借用并复制。 */
void setBiasEstimate(const vqf_real_t *bias, vqf_real_t sigma);
bool getRestDetected(void);
bool getMagDistDetected(void);
void setTauAcc(vqf_real_t tau_acc);
void initVqf(vqf_real_t gyrTs, vqf_real_t accTs, vqf_real_t magTs);

#ifdef __cplusplus
}
#endif

#endif //VQF_VQF_H
