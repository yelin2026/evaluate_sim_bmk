"""SleepGuard: 还在动就被判休眠的物体要唤醒（mi3 手提包停在半空，2026-12-16），真正停住的不管。"""
from bmk.adapters.sleep_guard import SleepGuard

DT = 1 / 120


class IO:
    def __init__(self, seq):
        self.seq, self.i, self.woken = seq, 0, 0

    def bodies(self):
        return ["/o"]

    def asleep(self, k):
        return self.seq[self.i][0]

    def position(self, k):
        return (0.0, 0.0, self.seq[self.i][1])

    def wake(self, k):
        self.woken += 1


def run(seq):
    io = IO(seq)
    g = SleepGuard(io)
    for i in range(len(seq)):
        io.i = i
        g.step(DT, i * DT)
    return io.woken, g.events


def test_asleep_while_moving_is_woken():
    n, ev = run([(False, 1.03), (False, 1.029), (False, 1.028), (True, 1.027)])
    assert n == 1 and ev[0]["body"] == "/o" and ev[0]["speed"] > 0.1
    # the pose of the sleeping step may already be the old one: the step before counts too
    assert run([(False, 1.03), (False, 1.029), (True, 1.029)])[0] == 1


def test_resting_body_may_sleep():
    assert run([(False, 0.5)] * 5 + [(True, 0.5)] * 50)[0] == 0
    assert run([(False, 0.5), (False, 0.49995), (True, 0.4999)])[0] == 0       # creeping at 6 mm/s
    assert run([(True, 0.5)] * 20)[0] == 0                                     # asleep from the start


def test_again_after_a_wake():
    fall = [(False, 1.0), (False, 0.999), (True, 0.998), (False, 0.997), (False, 0.995), (True, 0.993), (False, 0.99)]
    assert run(fall)[0] == 2
