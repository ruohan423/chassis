// 二维二次约束规划求解，移植自 RMCS-main 的（菱形约束版本）。
#ifndef SENTRY_CHASSIS_QCP_SOLVER_H
#define SENTRY_CHASSIS_QCP_SOLVER_H

#include <stdint.h>

typedef struct
{
    float x;
    float y;
} qcp_point_t;

#define QCP_MAX_VERTICES 6U
#define QCP_RHOMBUS_MAX_VERTICES 5U

typedef struct
{
    qcp_point_t vertices[QCP_MAX_VERTICES];
    uint32_t count;
} qcp_polygon_t;

typedef struct
{
    float q00;
    float q01;
    float q11;
    float p0;
    float p1;
    float r;
} qcp_quadratic_t;

typedef struct
{
    qcp_polygon_t polygon;
    qcp_quadratic_t quadratic;
    qcp_point_t rhombus_vertices[QCP_RHOMBUS_MAX_VERTICES];
} qcp_workspace_t;

/* 在矩形、菱形和 6 系数二次约束交集内最大化 objective·(x,y)，无可行点返回零点。 */
qcp_point_t qcp_solve(qcp_point_t objective, float x_max, float y_max, float rhombus_right, float rhombus_top,
                      const float *quadratic, qcp_workspace_t *workspace);

#endif
