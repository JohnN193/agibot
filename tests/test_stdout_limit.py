import os
import threading

from agibot_x2.stdout_limit import LineLimiter, forward_limited

FRAG = (
    "2026-12-08 18:19:{s:02d}.019 [Warning] [47375] [RTPS_MSG_IN] (ID:28147252697{s:04d}) "
    "Reader 01.0f.b2.34.92.b8.4e.0a.00.00.00.00|0.0.1b.4 received DATA_FRAG from unknown "
    "writer01.0f.b2.34.23.0b.62.28.00.00.00.00|0.0.11.3 (StatelessReader.cpp:867) -> processDataFragMsg"
)


def test_a_repeated_line_gets_through_a_few_times_then_is_counted():
    lim = LineLimiter(burst=3, window=60)
    out = [lim.feed(FRAG.format(s=i), now=i * 0.1) for i in range(50)]
    assert [len(o) for o in out[:3]] == [1, 1, 1]
    assert all(o == [] for o in out[3:])
    # the next window opens with the count for the last one, then the line itself
    after = lim.feed(FRAG.format(s=51), now=61.0)
    assert len(after) == 2
    assert after[0].startswith("held back 47 more lines like this one in 60s: ") and "DATA_FRAG" in after[0]
    assert after[1] == FRAG.format(s=51)


def test_different_lines_are_not_held_back_by_a_flood():
    lim = LineLimiter(burst=1, window=60)
    assert lim.feed(FRAG.format(s=1), 0.0) != []
    assert lim.feed(FRAG.format(s=2), 0.1) == []
    assert lim.feed("loading aimdk_msgs from the robot firmware", 0.2) == ["loading aimdk_msgs from the robot firmware"]
    assert lim.feed("[Error] [RTPS_MSG_IN] something else went wrong", 0.3) == ["[Error] [RTPS_MSG_IN] something else went wrong"]


def test_a_flood_that_stops_still_gets_counted():
    lim = LineLimiter(burst=1, window=60)
    for i in range(10):
        lim.feed(FRAG.format(s=i), i * 0.1)
    assert lim.flush(30.0) == []
    done = lim.flush(61.0)
    assert len(done) == 1 and done[0].startswith("held back 9 more lines")
    # and the line is new again afterwards
    assert lim.flush(200.0) == []
    assert lim.feed(FRAG.format(s=11), 201.0) == [FRAG.format(s=11)]


def test_a_line_that_stays_under_the_burst_gets_no_count():
    lim = LineLimiter(burst=3, window=60)
    lim.feed("ready", 0.0)
    lim.feed("ready", 1.0)
    assert lim.flush(61.0) == []


def test_lines_that_never_repeat_do_not_fill_the_table():
    lim = LineLimiter(burst=1, window=60)
    words = ["alpha", "beta", "gamma", "delta"]
    n = LineLimiter.MAX_KINDS + 50
    # no digits, so each is a kind of its own
    lines = ["-".join(words[(i >> (2 * k)) & 3] for k in range(6)) for i in range(n)]
    assert len(set(lines)) == n
    assert all(lim.feed(line, 0.0) == [line] for line in lines)
    assert len(lim._kinds) == LineLimiter.MAX_KINDS


def test_forward_limited_copies_through_a_pipe():
    src_r, src_w = os.pipe()
    dst_r, dst_w = os.pipe()
    t = threading.Thread(target=forward_limited, args=(src_r, dst_w, LineLimiter(burst=2, window=60)))
    t.start()
    os.write(src_w, "".join(FRAG.format(s=i) + "\n" for i in range(20)).encode())
    # a line split across two writes is still one line
    os.write(src_w, b"module ")
    os.write(src_w, b"started\nno newline at the end")
    os.close(src_w)
    t.join(timeout=10)
    assert not t.is_alive()
    os.close(dst_w)
    got = b""
    while chunk := os.read(dst_r, 65536):
        got += chunk
    lines = got.decode().splitlines()
    assert lines == [FRAG.format(s=0), FRAG.format(s=1), "module started", "no newline at the end"]
