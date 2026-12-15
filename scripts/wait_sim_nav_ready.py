#!/usr/bin/env python3
"""Wait for Nav2 lifecycle activation and localization TF readiness."""
import argparse
import os
import sys
import time

import rclpy
from lifecycle_msgs.srv import GetState
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=90.0)
    args = parser.parse_args()

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = Node('wait_sim_nav_ready')
    names = ('controller_server', 'planner_server', 'bt_navigator')
    clients = {name: node.create_client(GetState, f'/{name}/get_state') for name in names}
    active = {}
    pending = {}
    tf_buffer = Buffer()
    _listener = TransformListener(tf_buffer, node)
    end = time.monotonic() + args.timeout
    tf_ok = False
    while time.monotonic() < end:
        for name, client in clients.items():
            if active.get(name):
                continue
            if name not in pending:
                if client.service_is_ready():
                    pending[name] = (client.call_async(GetState.Request()), time.monotonic())
            else:
                future, started_at = pending[name]
                if future.done():
                    try:
                        if future.result().current_state.id == 3:
                            active[name] = True
                    except Exception:
                        pass
                    pending.pop(name, None)
                elif time.monotonic() - started_at > 2.0:
                    # A lost or delayed GetState response must not freeze the
                    # probe: the lifecycle manager can already have activated
                    # the node while this client waits forever on a stale
                    # future. Drop it and retry the state request.
                    pending.pop(name, None)
        try:
            tf_buffer.lookup_transform('sim_lio_map', 'sim_lio_imu', Time())
            tf_ok = True
        except TransformException:
            tf_ok = False
        if len(active) == len(names) and tf_ok:
            print('ready: lifecycle=controller_server,planner_server,bt_navigator active; '
                  'tf=sim_lio_map->sim_lio_imu', flush=True)
            return 0
        # TransformListener receives TF at high rate; spin_once alone can keep
        # returning immediately and burn a core while Nav2 is trying to
        # activate. Rate-limit the probe so it does not compete with the
        # lifecycle managers for CPU during startup.
        time.sleep(0.2)
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f'not_ready: lifecycle={active} tf={tf_ok}', file=sys.stderr, flush=True)
    return 1


if __name__ == '__main__':
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    # Leave via os._exit: destroying a node with pending lifecycle service
    # futures can hang under the same load that caused readiness to time out.
    os._exit(code)
