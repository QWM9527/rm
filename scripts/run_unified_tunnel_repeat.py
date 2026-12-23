#!/usr/bin/env python3
"""Repeat the isolated unified-tunnel verification in clean Gazebo/Nav2 stacks.

Each run starts a fresh scene and navigation stack (GUI and RViz disabled for
deterministic validation), waits for scene topics, then relies on
verify_sim_unified_tunnel.py to verify controller/planner/bt_navigator
lifecycle state and the NavigateToPose action server before sending goals.
Support processes and the two launch stacks are stopped between runs. All
per-run reports remain in sim_maps/; this wrapper writes an aggregate report.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
BASE_ENV = os.environ.copy()
BASE_ENV.update({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'})
LOG_DIR = Path('/tmp')

def now():
    return datetime.now().astimezone().isoformat(timespec='seconds')

def find_existing():
    result = subprocess.run(
        ['pgrep', '-af', r'gz sim|navigation_robot\.launch\.py|navigation_sim_experimental\.launch\.py|'
                            r'algorithm_gimbal|lio_cloud_adapter|terrain_analysis|tunnel_detector|'
                            r'controller_server|planner_server|bt_navigator|safety_supervisor|'
                            r'tunnel_gimbal_adapter|sim_navigation_gate|tactical_tree|'
                            r'wait_sim_nav_ready|wait_sim_scene_ready|verify_sim_unified_tunnel|'
                            r'lifecycle_manager|map_server|algorithm_localization|sim_velocity_odom|'
                            r'loam_interface|start_planner_when_localized|ros_gz_bridge|parameter_bridge|'
                            r'static_transform_publisher|rviz2|ros2-daemon'],
        capture_output=True, text=True)
    return [line for line in result.stdout.splitlines() if line.strip()]

def wait_scene(log, env, timeout=60):
    script = (
        'source scripts/use_sim_nav.sh >/dev/null 2>&1 && '
        f'timeout -k 5 {timeout + 5} python3 scripts/wait_sim_scene_ready.py --timeout {timeout}')
    try:
        return subprocess.run(['bash', '-c', script], cwd=REPO, env=env,
                              stdout=log, stderr=subprocess.STDOUT, timeout=timeout + 20).returncode == 0
    except subprocess.TimeoutExpired:
        return False

def wait_nav_ready(log, env, timeout=90):
    script = (
        'source scripts/use_sim_nav.sh >/dev/null 2>&1 && '
        f'timeout -k 5 {timeout + 5} python3 scripts/wait_sim_nav_ready.py --timeout {timeout}')
    try:
        return subprocess.run(['bash', '-c', script], cwd=REPO, env=env,
                              stdout=log, stderr=subprocess.STDOUT, timeout=timeout + 20).returncode == 0
    except subprocess.TimeoutExpired:
        return False

def group_alive(pgid):
    result = subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True)
    return bool(result.stdout.strip())

def stop_group(process):
    if process is None:
        return
    pgid = process.pid
    for sig, wait_seconds in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            # ros2 launch forwards SIGINT to children. Signalling the whole
            # group here would interrupt their shutdown handlers a second time.
            if sig == signal.SIGINT and process.poll() is None:
                process.send_signal(sig)
            else:
                os.killpg(pgid, sig)
        except ProcessLookupError:
            pass
        end = time.monotonic() + wait_seconds
        while time.monotonic() < end:
            if process.poll() is not None and not group_alive(pgid):
                return
            time.sleep(0.2)
    if process.poll() is None:
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            pass

def run_one(index, total, base_domain, run_id):
    log_path = LOG_DIR / f'rm_unified_tunnel_repeat_{int(time.time())}_run{index}.log'
    scene = nav = None
    env = BASE_ENV.copy()
    domain_id = base_domain + index - 1
    partition = f'rm_arena_tunnel_isolated_{run_id}_{index}'
    env.update({
        'ROS_DOMAIN_ID': str(domain_id),
        'GZ_PARTITION': partition,
        'RM_UNIFIED_TUNNEL_ISOLATED': '1',
        'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4',
    })
    result = {'index': index, 'status': 'failed', 'log': str(log_path),
              'ros_domain_id': domain_id, 'gz_partition': partition}
    before = set((REPO / 'sim_maps').glob('unified_tunnel_*.json'))
    try:
        with log_path.open('w') as log:
            scene = subprocess.Popen(
                ['bash', 'scripts/run_navigation_robot.sh', 'gui:=false',
                 'spawn_pose:=-4.6 2.0 0.082 0'],
                cwd=REPO, env=env, stdin=subprocess.DEVNULL,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            if not wait_scene(log, env):
                raise RuntimeError('scene clock/odom/lidar streams did not become ready')
            nav_attempts = 0
            while nav_attempts < 3:
                nav_attempts += 1
                nav = subprocess.Popen(
                    ['bash', 'scripts/run_navigation_stack.sh',
                     'tunnel_accumulation_seconds:=3.0',
                     'tunnel_min_observed_cells:=6',
                     'tunnel_min_observed_span_m:=0.1', 'rviz:=false'],
                    cwd=REPO, env=env, stdin=subprocess.DEVNULL,
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                if wait_nav_ready(log, env):
                    break
                stop_group(nav)
                nav = None
            result['nav_ready_attempts'] = nav_attempts
            if nav is None:
                raise RuntimeError('Nav2 lifecycle or localization TF did not become ready after retries')
            proc = subprocess.run(
                ['bash', '-c', 'source scripts/use_sim_nav.sh >/dev/null 2>&1 && '
                               'python3 scripts/verify_sim_unified_tunnel.py'],
                cwd=REPO, env=env, stdout=log, stderr=subprocess.STDOUT,
                timeout=240)
            result['returncode'] = proc.returncode
            after = set((REPO / 'sim_maps').glob('unified_tunnel_*.json'))
            new_reports = sorted(after - before, key=lambda p: p.stat().st_mtime_ns)
            if new_reports:
                report_path = new_reports[-1]
                result['report'] = str(report_path.relative_to(REPO))
                try:
                    report = json.loads(report_path.read_text())
                    result.update(
                        status=report.get('status', 'failed'),
                        reason=report.get('reason'),
                        tunnel_started_at_s=report.get('tunnel_started_at_s'),
                        tunnel_completion_at_s=report.get('tunnel_completion_at_s'),
                        duration_s=report.get('duration_s'),
                        path_length_m=report.get('path_length_m'),
                        max_speed_mps=report.get('max_speed_mps'),
                        fold_entry=report.get('fold_entry'),
                        pass_entry=report.get('pass_entry'),
                        safety_states=report.get('safety_states'),
                    )
                except Exception as exc:
                    result['reason'] = f'Could not read report: {exc}'
            else:
                result['reason'] = 'No unified_tunnel report was created'
            if proc.returncode != 0 or result.get('status') != 'passed':
                result['status'] = 'failed'
    except Exception as exc:
        result['reason'] = f'{type(exc).__name__}: {exc}'
    finally:
        stop_group(nav)
        if scene is not None and scene.poll() is None:
            # Ask only this run's isolated Gazebo server to stop before
            # falling back to signals for the launch process and bridges.
            try:
                subprocess.run(
                    ['bash', '-c', 'source scripts/use_sim_nav.sh && '
                     'gz service -s /server_control --reqtype gz.msgs.ServerControl '
                     '--reptype gz.msgs.Boolean --timeout 1500 --req "stop: true"'],
                    cwd=REPO, env=env, timeout=5, capture_output=True)
                scene.wait(timeout=3)
            except (OSError, subprocess.TimeoutExpired):
                pass
        stop_group(scene)
        time.sleep(1.0)
        leftovers = find_existing()
        if leftovers:
            result['leftover_processes'] = leftovers
            result['status'] = 'failed'
            result['reason'] = result.get('reason') or 'Simulation processes remained after cleanup'
        print(f'Run {index}/{total}: {result.get("status")} '
              f'{(result.get("reason") or "")}', flush=True)
        if result.get('report'):
            print(f'  report: {result["report"]}', flush=True)
    return result

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--runs', type=int, default=3)
    args = parser.parse_args()
    if args.runs < 1:
        raise SystemExit('--runs must be positive')
    existing = find_existing()
    if existing:
        raise SystemExit('Refusing to run with existing simulation processes:\n' + '\n'.join(existing))
    started = time.time()
    base_domain = 130 + (int(started) % 60)
    run_id = int(started)
    aggregate = {
        'scope': 'Repeated isolated unified Nav2 tunnel verification; each run uses a fresh '
                 'simplified Gazebo scene, Nav2 stack, distinct ROS domain/Gazebo partition and '
                 'FastDDS UDPv4 built-in transport configured for its processes; '
                 'synthetic referee/health/localization/'
                 'interlock and exit-clearance inputs; user-assumed 80 degree passage; no real firing',
        'started_at': now(),
        'runs_requested': args.runs,
        'runs': [],
    }
    try:
        for index in range(1, args.runs + 1):
            aggregate['runs'].append(run_one(index, args.runs, base_domain, run_id))
    finally:
        aggregate['finished_at'] = now()
        aggregate['elapsed_s'] = time.time() - started
        aggregate['passed'] = sum(1 for r in aggregate['runs'] if r.get('status') == 'passed')
        aggregate['failed'] = len(aggregate['runs']) - aggregate['passed']
        aggregate['status'] = 'passed' if aggregate['passed'] == args.runs else 'failed'
        output = REPO / 'sim_maps' / f'unified_tunnel_repeat_{time.time_ns()}.json'
        output.write_text(json.dumps(aggregate, indent=2))
        print(json.dumps({k: v for k, v in aggregate.items() if k != 'runs'}, indent=2))
        print('aggregate', output)
    if aggregate['status'] != 'passed':
        raise SystemExit(1)

if __name__ == '__main__':
    main()
