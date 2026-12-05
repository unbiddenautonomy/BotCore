"""
GoToPlace decisions with no ROS: when to pause, and what each Nav2 outcome means.

SkillCode values are mirrored here so the module stays importable without ROS.
"""
SUCCESS, NOT_FOUND, UNREACHABLE, GRASP_FAILED, BLOCKED, TIMEOUT, PREEMPTED, \
    SAFETY_STOP, UNSUPPORTED, FAULT = range(10)

# Nav2 error code ranges (nav2_msgs/action/ComputePathToPose and FollowPath).
FOLLOW_PATH_ERRORS = range(100, 200)
COMPUTE_PATH_ERRORS = range(200, 300)


def code_for_nav_failure(error_code):
    """Return (SkillCode, detail) for a NavigateToPose goal that aborted with error_code."""
    if error_code in COMPUTE_PATH_ERRORS:
        return UNREACHABLE, f'no path to the place (Nav2 planner error {error_code})'
    if error_code in FOLLOW_PATH_ERRORS:
        return BLOCKED, f'could not follow the path (Nav2 controller error {error_code})'
    return FAULT, f'navigation failed (Nav2 error {error_code})'


class PauseClock:
    """Track motion enable, and how long a skill has been paused for want of it."""

    def __init__(self, enable_timeout=0.2, pause_limit=30.0):
        self.enable_timeout = enable_timeout
        self.pause_limit = pause_limit
        self._enable = None
        self._paused_since = None

    def on_enable(self, value, now):
        self._enable = (bool(value), now)

    def enabled(self, now):
        return (self._enable is not None and self._enable[0]
                and now - self._enable[1] <= self.enable_timeout)

    def step(self, now):
        """Return 'run', 'paused', or 'safety_stop' for this moment."""
        if self.enabled(now):
            self._paused_since = None
            return 'run'
        if self._paused_since is None:
            self._paused_since = now
        if now - self._paused_since > self.pause_limit:
            return 'safety_stop'
        return 'paused'
