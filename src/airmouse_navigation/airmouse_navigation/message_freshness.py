"""Validation for ROS message timestamps against the active ROS clock."""

FUTURE_TOLERANCE_NS = 100_000_000
NANOSECONDS_PER_SECOND = 1_000_000_000


def validate_stamp(stamp, now_ns, timeout_sec, previous_stamp_ns=None):
    """Return a message timestamp in nanoseconds or raise ValueError."""
    try:
        sec = stamp.sec
        nanosec = stamp.nanosec
    except AttributeError as exc:
        raise ValueError('invalid timestamp') from exc

    if sec < 0 or nanosec < 0 or nanosec >= NANOSECONDS_PER_SECOND:
        raise ValueError('invalid timestamp')
    stamp_ns = sec * NANOSECONDS_PER_SECOND + nanosec
    if stamp_ns == 0:
        raise ValueError('zero timestamp')
    if previous_stamp_ns is not None and stamp_ns <= previous_stamp_ns:
        raise ValueError('non-increasing timestamp')

    age_ns = now_ns - stamp_ns
    if age_ns > timeout_sec * NANOSECONDS_PER_SECOND:
        raise ValueError('expired timestamp')
    if age_ns < -FUTURE_TOLERANCE_NS:
        raise ValueError('future timestamp')
    return stamp_ns
