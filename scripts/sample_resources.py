"""Sample explicit Linux PIDs. Example: python3 scripts/sample_resources.py 123 456 > usage.csv

Requires python3-psutil. CPU 100% means one core. RSS includes shared pages.
Only the requested processes are measured, without child process discovery.
"""
import argparse
import csv
import math
import sys
import time

import psutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pids', type=int, nargs='+')
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--interval', type=float, default=.5)
    args = parser.parse_args()
    if not (0 < args.interval <= args.seconds < math.inf):
        parser.error('require 0 < interval <= seconds < infinity')
    try:
        processes = [psutil.Process(pid) for pid in dict.fromkeys(args.pids)]
        for proc in processes:
            proc.cpu_percent()
    except (psutil.Error, ValueError) as exc:
        parser.error(str(exc))
    writer = csv.writer(sys.stdout)
    writer.writerow(['elapsed_s', 'pid', 'name', 'cpu_percent', 'rss_mib'])
    start = time.monotonic()
    while processes and time.monotonic() < start + args.seconds:
        time.sleep(min(args.interval, max(0., start + args.seconds - time.monotonic())))
        for proc in processes.copy():
            try:
                if not proc.is_running() or proc.status() == psutil.STATUS_ZOMBIE:
                    processes.remove(proc)
                    continue
                writer.writerow([round(time.monotonic()-start, 3), proc.pid, proc.name(),
                                 proc.cpu_percent(), round(proc.memory_info().rss/2**20, 2)])
            except psutil.NoSuchProcess:
                processes.remove(proc)
        sys.stdout.flush()


if __name__ == '__main__':
    main()
