"""Contact-audit evidence, independent of a running simulator or ROS node."""

from dataclasses import dataclass
from pathlib import Path
import shlex


@dataclass(frozen=True)
class ContactEvidence:
    """Parsed v5 audit; model allowance does not establish normal foot contact."""

    heartbeats: tuple = ()
    forbidden_events: tuple = ()
    world: str = ''
    scope: str = 'model_allowlist'

    def coverage(self, start_sim, end_sim, max_gap_sec=.5, edge_tolerance_sec=.5):
        """Check actual heartbeat coverage, including internal gaps."""
        times = self.heartbeats
        relevant = [t for t in times if start_sim - edge_tolerance_sec <= t
                    <= end_sim + edge_tolerance_sec]
        monotonic = all(b >= a for a, b in zip(times, times[1:]))
        gaps = [b - a for a, b in zip(relevant, relevant[1:])]
        first = relevant[0] if relevant else None
        last = relevant[-1] if relevant else None
        maximum = max(gaps, default=0.)
        covered = (bool(relevant) and end_sim >= start_sim and monotonic
                   and first <= start_sim + edge_tolerance_sec
                   and last >= end_sim - edge_tolerance_sec
                   and maximum <= max_gap_sec)
        forbidden = [event for event in self.forbidden_events
                     if start_sim <= event['sim_sec'] <= end_sim]
        return {'covered': covered, 'first_heartbeat_sim': first, 'last_heartbeat_sim': last,
                'max_heartbeat_gap_sec': maximum, 'monotonic': monotonic,
                'heartbeat_count': len(relevant), 'scope': self.scope,
                'forbidden_count': len(forbidden),
                'forbidden_models': sorted({event['model'] for event in forbidden})}


def read_contact_audit(path):
    """Read the existing S/F/G format once; legacy allowed links are unresolved."""
    beats, forbidden, world = [], [], ''
    with Path(path).open() as stream:
        for number, line in enumerate(stream, 1):
            tokens = shlex.split(line)
            if not tokens:
                continue
            if tokens[0] == 'S' and len(tokens) == 2:
                world = tokens[1]
            elif tokens[0] == 'G' and len(tokens) == 6:
                beats.append(int(tokens[1]) + int(tokens[2]) / 1e9)
            elif tokens[0] == 'F' and len(tokens) == 7:
                forbidden.append({'sim_sec': int(tokens[1]) + int(tokens[2]) / 1e9,
                                  'model': tokens[3], 'collision1': tokens[4],
                                  'collision2': tokens[5], 'depth_m': float(tokens[6])})
            else:
                raise ValueError(f'Unsupported contact audit record at line {number}')
    return ContactEvidence(tuple(beats), tuple(forbidden), world)
