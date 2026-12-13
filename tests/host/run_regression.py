#!/usr/bin/env python3
"""运行全部主机回归；--probes 额外执行未修复风险用例，失败时保留非零退出码。"""
from pathlib import Path
import argparse
import os
import resource
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--probes', action='store_true', help='附加已知风险复现，不把失败当作通过')
args = parser.parse_args()
environment = os.environ.copy()
if environment.get('CLAUDE_JOB_DIR'):
    environment['TMPDIR'] = str(Path(environment['CLAUDE_JOB_DIR']) / 'tmp')
environment['UBSAN_OPTIONS'] = 'halt_on_error=1'
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
suites = sorted(path for path in Path(__file__).parent.glob('*_regression.py')
                if path.name != Path(__file__).name)
cases = [(path.name, []) for path in suites]
if args.probes:
    cases += [('can_devices_regression.py', ['--case', 'enable-loss']),
              ('uart_regression.py', ['--case', 'judge-loss'])]
failures = []
for name, options in cases:
    label = ' '.join([name, *options])
    print('\n=== ' + label + ' ===', flush=True)
    result = subprocess.run([sys.executable, '-I', str(ROOT / 'tests/host' / name), *options],
                            cwd=ROOT, env=environment)
    if result.returncode:
        failures.append((label, result.returncode))
        print(f'FAIL {label}: 退出码 {result.returncode}', flush=True)
    else:
        print(f'PASS {label}', flush=True)
print(f'\n结果: {len(cases) - len(failures)}/{len(cases)} 个运行退出成功。', flush=True)
print('USB 为未接入目标的旧模块隔离测试；监督测试包含已知缺口观察，不代表硬件或系统监督合格。', flush=True)
for label, code in failures:
    print(f'未通过: {label}（{code}）', flush=True)
sys.exit(bool(failures))
