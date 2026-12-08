#ifndef SENTRY_CHASSIS_RLS_H
#define SENTRY_CHASSIS_RLS_H

#include <stdint.h>

#define RLS_DIM 2

typedef struct
{
    uint32_t dimension;
    float lambda;                        /* 遗忘因子 */
    float delta;                         /* 协方差初值尺度 */
    uint32_t lastUpdate;
    uint32_t updateCnt;
    float transMatrix[RLS_DIM][RLS_DIM]; /* 协方差矩阵 */
    float gainVector[RLS_DIM];           /* 更新增益 */
    float paramsVector[RLS_DIM];         /* 当前参数 */
    float defaultParamsVector[RLS_DIM];  /* 默认参数 */
    float output;
} RLS;

void RLS_construct(RLS *r, float delta_, float lambda_);
void RLS_init_param(RLS *r, float delta_, float lambda_, const float *initParam);
void RLS_reset(RLS *r);
const float *RLS_update(RLS *r, const float *sampleVector, float actualOutput, uint32_t nowTick);
void RLS_set_params(RLS *r, const float *updatedParams);
const float *RLS_get_params(const RLS *r);
float RLS_getOutput(const RLS *r);

#endif
