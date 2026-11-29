"""Optional per-episode wall and simulation timing for the OVN runs."""

from functools import wraps
import json
import os
import time


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Timing:
    def __init__(self, source):
        path = os.environ.get('OVN_TIMING_PATH')
        self.fd = os.open(path, os.O_APPEND | os.O_WRONLY | os.O_CREAT, 0o644) if path else None
        self.source = source
        self.previous_clock = None
        self.clock_count = 0
        self.max_clock_gap_ns = 0

    def __bool__(self):
        return self.fd is not None

    def emit(self, event, *, wall_ns=None, **values):
        if self.fd is None:
            return
        record = dict(source=self.source, event=event,
                      wall_ns=time.time_ns() if wall_ns is None else wall_ns, **values)
        os.write(self.fd, (json.dumps(record, separators=(',', ':'), allow_nan=False) + '\n').encode())

    def clock(self, stamp):
        wall = time.time_ns()
        if self.previous_clock is not None:
            self.max_clock_gap_ns = max(self.max_clock_gap_ns, wall - self.previous_clock)
        self.previous_clock = wall
        self.clock_count += 1
        if self.clock_count % 10 == 0:
            self.emit('clock', wall_ns=wall, sim_ns=stamp_ns(stamp),
                      max_gap_ns=self.max_clock_gap_ns)
            self.max_clock_gap_ns = 0


def manager_tick(callback):
    @wraps(callback)
    def timed(node):
        if not getattr(node, 'timing', None):
            return callback(node)
        wall = time.time_ns()
        started = time.perf_counter_ns()
        state = node.state
        try:
            return callback(node)
        finally:
            node.timing.emit('tick', start_wall_ns=wall, sim_ns=node.get_clock().now().nanoseconds,
                             elapsed_ms=(time.perf_counter_ns() - started) / 1e6, state=state)
    return timed
