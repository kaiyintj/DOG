"""Sample the resources used by one local Gazebo launch."""

import os
from pathlib import Path
import subprocess
import sys
import time

import psutil

from semantic_mapping.runtime.timing import Timing


def node_name(process):
    command = process.cmdline()
    for value in command:
        if value.startswith('__node:='):
            return value.split(':=', 1)[1]
    return next((Path(value).name for value in command if '/lib/' in value
                 and not value.startswith('-')), process.name())


def gpu_sample():
    try:
        result = subprocess.run(
            ['nvidia-smi', '--query-gpu=index,memory.used,utilization.gpu',
             '--format=csv,noheader,nounits'], capture_output=True, text=True,
            check=True, timeout=0.9)
        return [dict(index=int(device), memory_mib=int(memory), utilization_pct=int(utilization))
                for device, memory, utilization in
                (line.split(',') for line in result.stdout.splitlines())]
    except (OSError, subprocess.SubprocessError, ValueError):
        return None


def main():
    root = psutil.Process(int(sys.argv[1]))
    observer = psutil.Process(os.getppid())
    trace = Timing('system')
    cached = {}
    deadline = time.monotonic()
    while root.is_running():
        now = time.time_ns()
        tasks = []
        processes = [observer, root, *root.children(recursive=True)]
        present = {}
        for current in processes:
            process = cached.get(current.pid, current)
            try:
                cpu = process.cpu_percent()
                tasks.append(dict(pid=process.pid, node=node_name(process),
                                  cpu_pct=cpu if process.pid in cached else None,
                                  rss_mib=process.memory_info().rss / 2**20))
                present[process.pid] = process
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        cached = present
        trace.emit('sample', wall_ns=now, processes=tasks, gpu=gpu_sample())
        deadline += 1.
        time.sleep(max(0., deadline - time.monotonic()))


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, psutil.NoSuchProcess):
        pass
