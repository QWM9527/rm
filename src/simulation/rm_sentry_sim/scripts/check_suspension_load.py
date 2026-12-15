#!/usr/bin/env python3
"""Check a running single-wheel Gazebo bench by adding and clearing a 20 N load.

Run only against an isolated experimental bench.  This sends a persistent
force to the whole model's canonical link, then clears it even on failure.
"""
import argparse
import re
import subprocess
import time

WORLD = '/world/single_wheel_bench'
JOINTS = WORLD + '/model/single_wheel/joint_state'
ENTITY = 'name: "single_wheel" type: MODEL'


def run(*args):
    return subprocess.run(['gz', 'topic', *args], check=True, text=True,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=15).stdout


def sample():
    result = run('-e', '-t', JOINTS, '-n', '1')
    match = re.search(r'name: "W1_Suspension"(.*?)(?:\n}\n|\n  name:)', result, re.S)
    if not match:
        raise RuntimeError('Suspension joint not found in the received message')
    pos = re.search(r'\bposition:\s*([-+0-9.eE]+)', match.group(1))
    if not pos:
        raise RuntimeError('Suspension position not found in the received message')
    return float(pos.group(1))


def clear():
    run('-t', WORLD + '/wrench/clear', '-m', 'gz.msgs.Entity', '-p', ENTITY, '-n', '1')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--settle-seconds', type=float, default=3.0)
    args = parser.parse_args()
    if args.settle_seconds <= 0:
        parser.error('--settle-seconds must be positive')
    clear()
    time.sleep(args.settle_seconds)
    baseline = sample()
    try:
        run('-t', WORLD + '/wrench/persistent', '-m', 'gz.msgs.EntityWrench',
            '-p', 'entity: {' + ENTITY + '} wrench: {force: {z: -20}}', '-n', '1')
        time.sleep(args.settle_seconds)
        loaded = sample()
    finally:
        clear()
    time.sleep(args.settle_seconds)
    recovered = sample()
    delta = loaded - baseline
    print(f'Baseline: {baseline * 1000:.3f} mm')
    print(f'Loaded:   {loaded * 1000:.3f} mm')
    print(f'Recovered:{recovered * 1000:.3f} mm')
    print(f'Added compression: {delta * 1000:.3f} mm (ideal spring: 5.000 mm)')
    print(f'Recovery error: {abs(recovered-baseline) * 1000:.3f} mm')
    if not (0.004 <= delta <= 0.006 and abs(recovered-baseline) < 0.001):
        raise SystemExit('FAIL: load or recovery outside preliminary test limits')
    print('PASS: within preliminary test limits; not a hardware calibration')


if __name__ == '__main__':
    main()
