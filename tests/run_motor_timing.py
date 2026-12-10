#!/usr/bin/env python3
"""Check PA2/PA3 direction and TIM2 compare writes in the linked car ELF.

Board runs the real control, scheduler and BSP code. The trace observes
software writes, not a physical PWM waveform or the wheels' mechanical stop.
"""
import argparse
from pathlib import Path

from unicorn import UC_HOOK_MEM_WRITE
from run_firmware_tests import Board, ROOT, A, T2


DEADTIME_MS = 100
PINS = (1 << 2, 1 << 3)
CCR = (T2 + 0x34, T2 + 0x38)


class MotorTrace:
    def __init__(self, path, sign):
        b = self.board = Board(path)
        b.run(300)
        b.control(1)
        for seq in range(2, 10):
            b.control(seq, sign * 1000)
        b.run(-b.time % 10)  # Start the test on a 10 ms control boundary.
        assert all(b.word(reg) > 0 for reg in CCR)
        assert self.directions() == (sign, sign)
        self.old_sign = sign
        self.edges = []
        self.writes = []
        b.hook('HAL_GPIO_WritePin', self.gpio)
        b.uc.hook_add(UC_HOOK_MEM_WRITE, self.compare, begin=CCR[0], end=CCR[1] + 3)

    def directions(self):
        odr = self.board.word(A + 12)
        return tuple(1 if odr & pin else -1 for pin in PINS)

    def gpio(self, port, pins, high, unused):
        b = self.board
        if port == A and pins in PINS:
            channel = PINS.index(pins)
            if bool(b.word(A + 12) & pins) != bool(high):
                # Capture the old compare at the *instant* DIR changes. A
                # later zero in this same control cycle must not hide a glitch.
                self.edges.append((b.time, channel, b.word(CCR[channel])))
        return b.gpio_write(port, pins, high, unused)

    def compare(self, cpu, access, address, size, value, user):
        channel = CCR.index(address)
        self.writes.append((self.board.time, channel, value, self.directions()[channel]))

    def limit(self, cap):
        b = self.board
        assert b.call('VehicleControl_RequestLimit', cap, b.status().revision, 0) == 0
        assert b.status().limit == cap

    def check_reversal(self, stopped_at):
        b = self.board
        resume_at = stopped_at + DEADTIME_MS
        b.run(resume_at - 1 - b.time)
        assert not self.edges, ('early DIR edge (ms, motor, CCR)', self.edges)
        assert self.directions() == (self.old_sign, self.old_sign) and b.zero()
        assert {ch for t, ch, value, _ in self.writes if t == stopped_at and not value} == {0, 1}
        assert all(value == 0 for _, _, value, _ in self.writes), self.writes
        b.run(1)
        assert sorted(self.edges) == [(resume_at, 0, 0), (resume_at, 1, 0)], self.edges
        # ARR=999 in Board, so the first 10 permille step is exactly 10.
        expected = -self.old_sign
        assert self.directions() == (expected, expected)
        resumed = [(ch, value, sign) for t, ch, value, sign in self.writes if t == resume_at and value]
        assert sorted(resumed) == [(0, 10, expected), (1, 10, expected)], resumed
        assert all(b.word(reg) == 10 for reg in CCR)


def reverse(path, old_sign):
    trace = MotorTrace(path, old_sign)
    b = trace.board
    stopped_at = b.time + 10
    b.control(10, -old_sign * 1000)
    trace.limit(75)  # Lowering the limit during deadtime must leave DIR alone.
    trace.check_reversal(stopped_at)
    b.run(100)
    assert all(b.word(reg) == 75 for reg in CCR)


def zero_limit(path):
    trace = MotorTrace(path, -1)
    b = trace.board
    stopped_at = b.time
    trace.limit(0)
    assert b.zero() and b.status().mode == 1 and not b.status().locks
    trace.limit(75)
    b.control(10, 1000)
    assert b.zero() and b.status().mode == 1
    b.control(11)
    assert b.zero() and b.status().mode == 3
    b.control(12, 1000)
    trace.check_reversal(stopped_at)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', nargs='?', type=Path, default=ROOT / 'build/car/DRV8701_F103.elf')
    path = parser.parse_args().elf
    for sign, name in ((-1, 'reverse to forward'), (1, 'forward to reverse')):
        reverse(path, sign)
        print(f'PASS motor ARM ELF: {name}, both CCRs zero and DIR held for 100 ms, new cap honored')
    zero_limit(path)
    print('PASS motor ARM ELF: zero limit, fresh center and no early DIR edge after restoring limit')
    print('3/3 motor timing groups passed. Physical PWM timing remains untested.')


if __name__ == '__main__':
    main()
