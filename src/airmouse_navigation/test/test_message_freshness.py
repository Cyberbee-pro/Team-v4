from types import SimpleNamespace

from airmouse_navigation.message_freshness import validate_stamp


def stamp(sec, nanosec=0):
    return SimpleNamespace(sec=sec, nanosec=nanosec)


def test_accepts_fresh_stamp_and_small_future_skew():
    now_ns=10_000_000_000
    assert validate_stamp(stamp(9,500_000_000),now_ns,.5)==9_500_000_000
    assert validate_stamp(stamp(10,100_000_000),now_ns,.5)==10_100_000_000


def test_rejects_zero_invalid_expired_and_significantly_future_stamps():
    now_ns=10_000_000_000
    for msg,timeout,expected in (
            (stamp(0),.5,'zero timestamp'),
            (stamp(-1),.5,'invalid timestamp'),
            (stamp(10,1_000_000_000),.5,'invalid timestamp'),
            (stamp(9),.5,'expired timestamp'),
            (stamp(10,100_000_001),.5,'future timestamp')):
        try:
            validate_stamp(msg,now_ns,timeout)
        except ValueError as exc:
            assert str(exc)==expected
        else:
            raise AssertionError(f'expected {expected}')


def test_rejects_out_of_order_and_duplicate_stamps():
    try:
        validate_stamp(stamp(9,999_999_999),10_000_000_000,1.,10_000_000_000)
    except ValueError as exc:
        assert str(exc)=='non-increasing timestamp'
    else:
        raise AssertionError('expected out-of-order timestamp rejection')

    try:
        validate_stamp(stamp(10),10_000_000_000,1.,10_000_000_000)
    except ValueError as exc:
        assert str(exc)=='non-increasing timestamp'
    else:
        raise AssertionError('expected duplicate timestamp rejection')
