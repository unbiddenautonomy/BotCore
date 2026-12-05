"""
The motion arbiter's choice, with no ROS: which base command goes on, if any.

Sources are in priority order. A source counts while its last command is younger
than its timeout. Motion enable counts while its last message says true and is
younger than its timeout; otherwise the output is zero. Times are seconds.
"""


class Arbiter:

    def __init__(self, sources, enable_timeout=0.2):
        """Take sources as a list of (name, timeout) in priority order, highest first."""
        self._timeouts = dict(sources)
        self._order = [name for name, _ in sources]
        self._last = {}
        self._enable = None
        self.enable_timeout = enable_timeout

    def on_command(self, name, command, now):
        self._last[name] = (command, now)

    def on_enable(self, value, now):
        self._enable = (bool(value), now)

    def enabled(self, now):
        return (self._enable is not None and self._enable[0]
                and now - self._enable[1] <= self.enable_timeout)

    def choose(self, now):
        """Return (source name or None, command or None). None command means send zero."""
        if not self.enabled(now):
            return None, None
        for name in self._order:
            if name in self._last:
                command, stamp = self._last[name]
                if now - stamp <= self._timeouts[name]:
                    return name, command
        return None, None
