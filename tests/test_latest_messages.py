import threading

from agibot_x2.latest_messages import LatestMessages


def decode(raw):
    return {"decoded": bytes(raw)}


def test_nothing_before_the_first_message():
    assert LatestMessages().latest("/imu", decode) is None


def test_a_message_is_decoded_once_and_only_when_asked_for():
    box = LatestMessages()
    calls = []

    def counting(raw):
        calls.append(raw)
        return decode(raw)

    # 500 Hz of IMU with nobody reading costs no decoding
    for i in range(500):
        box.store("/imu", b"m%d" % i, now=i / 500)
    assert calls == []

    first, at = box.latest("/imu", counting)
    assert first == {"decoded": b"m499"} and at == 499 / 500
    again, _ = box.latest("/imu", counting)
    # the same object, which the lidar relies on to tell a new scan from the one it converted
    assert again is first
    assert calls == [b"m499"]

    box.store("/imu", b"next", now=2.0)
    newer, at = box.latest("/imu", counting)
    assert newer == {"decoded": b"next"} and newer is not first and at == 2.0
    assert len(calls) == 2


def test_topics_are_kept_apart():
    box = LatestMessages()
    box.store("/a", b"1", 0.0)
    box.store("/b", b"2", 0.0)
    assert box.latest("/a", decode)[0] == {"decoded": b"1"}
    assert box.latest("/b", decode)[0] == {"decoded": b"2"}


def test_a_message_stored_already_decoded_is_handed_back_as_it_is():
    box = LatestMessages()
    msg = object()
    box.store("/a", msg, 1.0, decoded=True)

    def never(raw):
        raise AssertionError("must not decode")

    assert box.latest("/a", never) == (msg, 1.0)
    assert box.stats(2.0)["/a"]["mean_bytes"] == 0


def test_callers_that_ask_together_get_one_object():
    box = LatestMessages()
    box.store("/cloud", b"x" * 1000, 0.0)
    gate = threading.Event()
    got = []

    def slow(raw):
        gate.wait(2)
        return decode(raw)

    threads = [threading.Thread(target=lambda: got.append(box.latest("/cloud", slow)[0])) for _ in range(4)]
    for t in threads:
        t.start()
    gate.set()
    for t in threads:
        t.join(5)
    assert len(got) == 4 and all(g is got[0] for g in got)
    assert box.stats(1.0)["/cloud"]["decoded"] == 1


def test_stats_give_the_rate_since_the_last_call():
    box = LatestMessages()
    for i in range(100):
        box.store("/imu", b"12345678", now=i * 0.01, source="main" if i % 4 else "local")
    box.latest("/imu", decode)
    s = box.stats(now=1.0)["/imu"]
    assert s["messages"] == 100 and s["per_s"] == 100.0 and s["mean_bytes"] == 8 and s["decoded"] == 1
    assert s["by_node"] == {"main": 75, "local": 25}

    for i in range(20):
        box.store("/imu", b"12345678", now=1.0 + i * 0.1)
    s = box.stats(now=3.0)["/imu"]
    # 20 more in the 2 s since the last call, not 120 over 3 s
    assert s["messages"] == 120 and s["per_s"] == 10.0 and s["seconds"] == 2.0
