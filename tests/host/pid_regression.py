#!/usr/bin/env python3
"""物理时间型 PID 全结构体单元测试（含 ASan/UBSan）：
覆盖 pid_calculator_t、pid_position_t、pid_ffb_t、pid_dom_t、pid_increment_t
的物理单位时间解耦、分离区外方向性退饱和止于零、内外抗饱和、实测速率微分入口、
首拍零冲击、异常输入门控与观测字段。
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

SOURCE = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "pid.h"

static bool near(float a, float b, float eps)
{
    return fabsf(a - b) <= eps;
}

static void test_calculator_physical_dt_and_observability(void)
{
    pid_calculator_t fast_pid;
    pid_calculator_t slow_pid;
    pid_calculator_init(&fast_pid, 5.0f, 10.0f, 0.2f, 0.001f);
    pid_calculator_init(&slow_pid, 5.0f, 10.0f, 0.2f, 0.002f);

    /* 首拍不计微分，且完整记录 ref/fdb/error/分量。 */
    float u0 = pid_calculator_calculate(&slow_pid, 3.0f, 1.0f);
    assert(near(slow_pid.ref, 3.0f, 1e-6f) && near(slow_pid.fdb, 1.0f, 1e-6f));
    assert(near(slow_pid.error, 2.0f, 1e-6f));
    assert(near(slow_pid.p_out, 10.0f, 1e-6f));
    assert(near(slow_pid.i_out, 10.0f * 2.0f * 0.002f, 1e-6f));
    assert(slow_pid.d_out == 0.0f);
    assert(near(u0, slow_pid.output, 1e-6f));

    /* 相同误差持续 1 s：1000 Hz 与 500 Hz 累计物理积分输出完全一致（ki 单位解耦）。 */
    pid_calculator_reset(&fast_pid);
    pid_calculator_reset(&slow_pid);
    for (int i = 0; i < 1000; i++)
    {
        pid_calculator_calculate(&fast_pid, 1.0f, 0.0f);
    }
    for (int i = 0; i < 500; i++)
    {
        pid_calculator_calculate(&slow_pid, 1.0f, 0.0f);
    }
    assert(near(fast_pid.i_out, 10.0f, 1e-3f));
    assert(near(slow_pid.i_out, 10.0f, 1e-3f));
    assert(near(fast_pid.i_out, slow_pid.i_out, 1e-3f));

    /* 在线调 ki 无扰动：已积累的 i_out 不跳变。 */
    const float prev_i = slow_pid.i_out;
    slow_pid.ki = 20.0f;
    pid_calculator_calculate(&slow_pid, 1.0f, 1.0f);
    assert(near(slow_pid.i_out, prev_i, 1e-6f));

    /* 变步长与自定义回绕误差入口。 */
    pid_calculator_t err_pid;
    pid_calculator_init(&err_pid, 2.0f, 4.0f, 0.5f, 0.002f);
    float e1 = pid_calculator_update_error_dt(&err_pid, 3.1f, -3.1f, 0.08f, 0.01f);
    assert(near(err_pid.ref, 3.1f, 1e-6f) && near(err_pid.fdb, -3.1f, 1e-6f));
    assert(near(err_pid.error, 0.08f, 1e-6f));
    assert(err_pid.d_out == 0.0f);
    assert(near(e1, 2.0f * 0.08f + 4.0f * 0.08f * 0.01f, 1e-6f));
    float e2 = pid_calculator_update_error_dt(&err_pid, 3.1f, -3.0f, 0.18f, 0.01f);
    assert(near(err_pid.d_out, 0.5f * (0.18f - 0.08f) / 0.01f, 1e-5f));
    assert(near(e2, err_pid.p_out + err_pid.i_out + err_pid.d_out, 1e-5f));
}

static void test_calculator_split_directional_unwind_and_antiwindup(void)
{
    pid_calculator_t pid;
    pid_calculator_init(&pid, 1.0f, 100.0f, 0.0f, 0.01f);
    pid_calculator_set_limits(&pid, -2.0f, 2.0f, -1.5f, 1.5f, -3.0f, 3.0f);

    /* 分离区内先攒正积分到 +2.0。 */
    pid_calculator_calculate(&pid, 1.0f, 0.0f);
    assert(near(pid.i_out, 1.0f, 1e-6f) && !pid.i_frozen);
    pid_calculator_calculate(&pid, 1.0f, 0.0f);
    assert(near(pid.i_out, 2.0f, 1e-6f) && !pid.i_frozen);

    /* 分离区外正向大误差：同向冻结，不继续增大。 */
    pid_calculator_calculate(&pid, 5.0f, 0.0f);
    assert(near(pid.i_out, 2.0f, 1e-6f) && pid.i_frozen);

    /* 分离区外反向大误差（即使 p_out=-5 导致总输出负向饱和）：
     * 旧正积分必须允许立刻向 0 退饱和，且单拍跨过 0 时止于 0 不反跨。 */
    pid_calculator_calculate(&pid, -1.6f, 0.0f); /* i_step = -1.6 -> +0.4 */
    assert(near(pid.i_out, 0.4f, 1e-5f) && !pid.i_frozen);
    pid_calculator_calculate(&pid, -5.0f, 0.0f); /* p_out=-5 饱和，i_step=-5 -> 止于 0 */
    assert(near(pid.i_out, 0.0f, 1e-6f) && !pid.i_frozen);
    /* 已退回 0 后继续反向大误差：冻结于 0，不在分离区外反向积出负积分。 */
    pid_calculator_calculate(&pid, -5.0f, 0.0f);
    assert(near(pid.i_out, 0.0f, 1e-6f) && pid.i_frozen);

    /* 反向对称验证：负积分在正向大误差下退回 0 并止于 0。 */
    pid_calculator_reset(&pid);
    pid_calculator_calculate(&pid, -1.0f, 0.0f);
    assert(near(pid.i_out, -1.0f, 1e-6f));
    pid_calculator_calculate(&pid, 5.0f, 0.0f);
    assert(near(pid.i_out, 0.0f, 1e-6f) && !pid.i_frozen);
    pid_calculator_calculate(&pid, 5.0f, 0.0f);
    assert(near(pid.i_out, 0.0f, 1e-6f) && pid.i_frozen);

    /* 外部饱和（如 QCP 裁剪）：同向冻结，反向立刻退饱和；若仍外部负饱和则旧正积分退到 0 为止。 */
    pid_calculator_reset(&pid);
    pid_calculator_calculate(&pid, 1.0f, 0.0f); /* i_out = 1.0 */
    pid_calculator_set_ext_sat(&pid, 1);
    pid_calculator_calculate(&pid, 0.5f, 0.0f); /* 同向冻结 */
    assert(near(pid.i_out, 1.0f, 1e-6f) && pid.i_frozen);
    pid_calculator_calculate(&pid, -0.5f, 0.0f); /* 反向立刻退饱和 -> 0.5 */
    assert(near(pid.i_out, 0.5f, 1e-6f) && !pid.i_frozen);
    pid_calculator_set_ext_sat(&pid, -1);
    pid_calculator_calculate(&pid, -1.0f, 0.0f); /* 外部负饱和下旧正积分只退到 0 不反跨 */
    assert(near(pid.i_out, 0.0f, 1e-6f) && !pid.i_frozen);
    pid_calculator_calculate(&pid, -1.0f, 0.0f);
    assert(near(pid.i_out, 0.0f, 1e-6f) && pid.i_frozen);
}

static void test_calculator_rate_and_invalid_inputs(void)
{
    pid_calculator_t pid;
    pid_calculator_init(&pid, 3.0f, 10.0f, 0.4f, 0.002f);

    /* 实测速率微分入口：强制内部 error = ref - fdb，完整计算 P+I+D 且 d_out = -kd * fdb_rate，无设定值阶跃冲击。 */
    float u = pid_calculator_calculate_rate(&pid, 2.0f, 0.5f, 4.0f);
    assert(near(pid.ref, 2.0f, 1e-6f) && near(pid.fdb, 0.5f, 1e-6f));
    assert(near(pid.error, 1.5f, 1e-6f));
    assert(near(pid.p_out, 4.5f, 1e-6f));
    assert(near(pid.i_out, 10.0f * 1.5f * 0.002f, 1e-6f));
    assert(near(pid.d_out, -0.4f * 4.0f, 1e-6f));
    assert(near(u, pid.p_out + pid.i_out + pid.d_out, 1e-6f));

    float u_dt = pid_calculator_calculate_rate_dt(&pid, 2.0f, 0.5f, -2.0f, 0.01f);
    assert(near(pid.d_out, 0.8f, 1e-6f));
    assert(near(pid.i_out, 10.0f * 1.5f * 0.002f + 10.0f * 1.5f * 0.01f, 1e-6f));
    assert(near(u_dt, pid.p_out + pid.i_out + pid.d_out, 1e-6f));

    /* 非法输入返回 NaN 且不破坏既有内部状态。 */
    const float saved_i = pid.i_out;
    const float saved_out = pid.output;
    assert(isnan(pid_calculator_calculate(&pid, NAN, 0.0f)));
    assert(isnan(pid_calculator_calculate(&pid, 0.0f, INFINITY)));
    assert(isnan(pid_calculator_calculate_dt(&pid, 1.0f, 0.0f, 0.0f)));
    assert(isnan(pid_calculator_calculate_dt(&pid, 1.0f, 0.0f, -0.002f)));
    assert(isnan(pid_calculator_calculate_rate(&pid, 1.0f, 0.0f, NAN)));
    assert(near(pid.i_out, saved_i, 1e-6f) && near(pid.output, saved_out, 1e-6f));
}

static void test_other_pid_structs(void)
{
    /* 1. pid_position_t 与 pid_increment_t 严格逐拍累加等价（从第 1 拍起无微分冲击）。 */
    pid_position_t pos;
    pid_increment_t inc;
    pid_position_init(&pos, 2.0f, 5.0f, 0.1f, 0.01f);
    pid_increment_init(&inc, 2.0f, 5.0f, 0.1f, 0.01f);
    const float refs[] = {1.0f, 1.5f, 1.2f, 2.0f, 2.0f};
    const float fdbs[] = {0.0f, 0.3f, 0.8f, 1.1f, 1.6f};
    float inc_acc = 0.0f;
    for (unsigned i = 0; i < sizeof(refs) / sizeof(refs[0]); i++)
    {
        float u_pos = pid_position_calculate(&pos, refs[i], fdbs[i]);
        inc_acc += pid_increment_calculate(&inc, refs[i], fdbs[i]);
        assert(near(pos.ref, refs[i], 1e-6f) && near(pos.fdb, fdbs[i], 1e-6f));
        assert(near(inc.ref, refs[i], 1e-6f) && near(inc.fdb, fdbs[i], 1e-6f));
        if (i == 0)
        {
            assert(pos.d_out == 0.0f && inc.d_out == 0.0f);
        }
        assert(near(u_pos, inc_acc, 1e-4f));
    }

    /* 2. pid_ffb_t：首拍无前馈/微分冲击，次拍按 d(ref)/dt 输出前馈，具备 ref/fdb 与输出限幅抗饱和。 */
    pid_ffb_t ffb;
    pid_ffb_init(&ffb, 1.0f, 2.0f, 0.1f, 0.5f, 0.01f);
    pid_ffb_set_limits(&ffb, -5.0f, 5.0f, -10.0f, 10.0f);
    pid_ffb_calculate(&ffb, 1.0f, 0.0f);
    assert(near(ffb.ref, 1.0f, 1e-6f) && near(ffb.fdb, 0.0f, 1e-6f));
    assert(ffb.d_out == 0.0f && ffb.ff_out == 0.0f);
    pid_ffb_calculate(&ffb, 1.1f, 0.0f);
    assert(near(ffb.ff_out, 0.5f * 0.1f / 0.01f, 1e-4f));
    assert(isnan(pid_ffb_calculate_dt(&ffb, 1.0f, 0.0f, 0.0f)));

    /* 3. pid_dom_t：设定值阶跃时 d_out 为 0，仅随反馈变化产生 -kd * d(fdb)/dt。 */
    pid_dom_t dom;
    pid_dom_init(&dom, 2.0f, 4.0f, 0.2f, 0.01f);
    pid_dom_set_limits(&dom, -1.0f, 1.0f, -2.0f, 2.0f);
    pid_dom_calculate(&dom, 1.0f, 0.5f);
    assert(near(dom.ref, 1.0f, 1e-6f) && near(dom.fdb, 0.5f, 1e-6f) && dom.d_out == 0.0f);
    pid_dom_calculate(&dom, 5.0f, 0.5f); /* 设定值大幅阶跃，反馈未变 -> d_out 仍为 0 */
    assert(dom.d_out == 0.0f && dom.i_frozen);
    pid_dom_calculate(&dom, 5.0f, 0.6f); /* 反馈增加 0.1 -> d_out = -0.2 * 0.1 / 0.01 = -2.0 */
    assert(near(dom.d_out, -2.0f, 1e-4f));
    assert(isnan(pid_dom_calculate(&dom, NAN, 0.0f)));
}

int main(void)
{
    test_calculator_physical_dt_and_observability();
    test_calculator_split_directional_unwind_and_antiwindup();
    test_calculator_rate_and_invalid_inputs();
    test_other_pid_structs();
    puts("PID 全套件: 物理 dt 解耦、分离区方向性退饱和止零、内外抗饱和、速率微分入口、5 类结构体观测与首拍保护通过");
    return 0;
}
'''

if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='sentry-pid-regression-') as directory:
        directory = Path(directory)
        source = directory / 'pid_test.c'
        source.write_text(SOURCE)
        binary = directory / 'pid_test'
        subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=address,undefined', '-fno-pie', '-no-pie',
                        '-I' + str(ROOT / 'user/algorithm/pid'),
                        str(source), str(ROOT / 'user/algorithm/pid/pid.c'),
                        '-lm', '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
