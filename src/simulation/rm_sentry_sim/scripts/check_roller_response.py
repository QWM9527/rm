#!/usr/bin/env python3
"""Run an isolated single-wheel cycle and compare roller response to the Isaac export."""
import math
import os
import re
import signal
import subprocess
import sys
import time
import uuid
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory

# Nearest 9.19, 9.30, 9.60, 9.70 and 10.00 s samples from the supplied
# reference/telemetry.json. The source baseline is subtracted before comparison.
TIMES = (9.19, 9.30, 9.60, 9.70, 10.00)
REFERENCE = (-0.000001, 0.173610, 1.173638, 1.333359, 1.333359)


def main():
    world = Path(get_package_share_directory('rm_sentry_sim')) / 'worlds/single_wheel_cycle.sdf'
    plugin = str(Path(get_package_prefix('rm_sentry_sim')) / 'lib')
    env = os.environ.copy()
    env['GZ_PARTITION'] = 'rollercheck_' + uuid.uuid4().hex
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(filter(None, [plugin, env.get('GZ_SIM_SYSTEM_PLUGIN_PATH')]))
    pattern = re.compile(r'roller t=([\d.]+) position=([-+\deE.]+) velocity=([-+\deE.]+)')
    records = []
    with subprocess.Popen(['gz', 'sim', '-s', '-r', '-v', '1', str(world)],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, bufsize=1, env=env, start_new_session=True) as proc:
        deadline = time.monotonic() + 90
        try:
            import selectors
            sel = selectors.DefaultSelector()
            sel.register(proc.stdout, selectors.EVENT_READ)
            while len(records) < len(TIMES) and time.monotonic() < deadline:
                if not sel.select(1):
                    if proc.poll() is not None:
                        break
                    continue
                line = proc.stdout.readline()
                if not line:
                    break
                match = pattern.search(line)
                if match:
                    records.append(tuple(map(float, match.groups())))
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
    if len(records) != len(TIMES):
        raise RuntimeError(f'Only received {len(records)} of {len(TIMES)} roller samples')
    base = records[0][1]
    errors = []
    print('Time (s)  Gazebo relative (rad)  Isaac relative (rad)  Difference (rad)')
    for record, target_t, ref in zip(records, TIMES, REFERENCE):
        t, position, velocity = record
        if not all(math.isfinite(v) for v in record) or abs(t-target_t) > 0.01:
            raise RuntimeError(f'Invalid or mistimed sample: {record}')
        observed, expected = position-base, ref-REFERENCE[0]
        error = abs(observed-expected)
        errors.append(error)
        print(f'{t:8.3f}  {observed:21.6f}  {expected:20.6f}  {error:16.6f}')
    print(f'Max absolute error: {max(errors):.6f} rad')
    if max(errors) > 0.03 or abs(records[-1][2]) > 0.05:
        raise SystemExit('FAIL: roller response outside preliminary comparison limits')
    print('PASS: roller pulse matches the Isaac reference within preliminary limits')


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, subprocess.SubprocessError) as exc:
        print(f'FAIL: {exc}', file=sys.stderr)
        raise SystemExit(1)
