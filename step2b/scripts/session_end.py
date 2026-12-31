"""Recognize only a complete, run-bound Explorer recovery-budget event."""
import re
import time

EXHAUSTED = 'EXPLORATION_RECOVERY_EXHAUSTED'
EVENT = re.compile(
    r'\[frontier_explorer\]: EXPLORATION_SESSION_STOP_REQUESTED '
    r'event_name=EXPLORATION_SESSION_STOP_REQUESTED reason="(EXPLORATION_RECOVERY_EXHAUSTED:[A-Z0-9_]+)" '
    r'reason_category=RECOVERY_BUDGET_EXHAUSTED run_id="([^"]+)"\s+'
    r'session_id="([^"]+)" monotonic_timestamp_ns=(\d+) source_component=frontier_explorer_core ')


class ExplorerEvents:
    def __init__(self, stream, episode, start_ns):
        self.stream = stream
        self.episode = episode
        self.start_ns = start_ns
        self.partial = ''

    def poll(self):
        lines = (self.partial + self.stream.read()).split('\n')
        self.partial = lines.pop()
        for line in lines:
            m = EVENT.search(line)
            if m and m[2] == self.episode and self.start_ns <= int(m[4]):
                return dict(reason=m[1], episode=m[2], session=m[3], event_ns=int(m[4]))


class ExhaustionMonitor:
    """Extend Native's spin while its start-to-terminal wait is active."""
    def run(self):
        with self.explorer_log.open(errors='replace') as stream:
            self.reader = ExplorerEvents(stream, self.ep, time.monotonic_ns())
            try:
                return super().run()
            except RecoveryExhausted as exc:
                self.record_exhaustion(exc.args[0])
                return EXHAUSTED
            finally:
                self.reader = None

    def spin(self):
        super().spin()
        reader = getattr(self, 'reader', None)
        if reader and len(self.events) < 3:
            event = reader.poll()
            if event:
                raise RecoveryExhausted(event)


class RecoveryExhausted(Exception):
    pass
