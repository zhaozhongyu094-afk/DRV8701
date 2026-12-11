#!/usr/bin/env python3
"""Run the linked handset HSP2 save/load code against virtual dual-page Flash.

Only HAL Flash operations are fault-injected. Snapshots at erase and halfword
boundaries are booted in fresh Handset instances, discarding all previous RAM.
This tests persistent byte patterns, not physical brownout or Flash timing.
"""
import argparse
from pathlib import Path
import struct
import zlib

from run_firmware_tests import ROOT, SCRATCH
from run_paired_firmware_tests import Handset


PAGE0, PAGE1, PAGE_SIZE = 0x0800F800, 0x0800FC00, 1024
COMMIT, RECORD_SIZE = 46, 48
HAL_OK, HAL_ERROR, HAL_TIMEOUT = 0, 1, 3
# StickConfig in RAM: axis pairs for min, center, max and deadband, then
# throttle/steer axis, signs, response, calibration flag and steering gain.
CONFIG = struct.Struct('<8HBBbbBBB')
PRESET = CONFIG.pack(0, 0, 2000, 2050, 4095, 4095, 75, 50, 1, 0, 1, 1, 0, 0, 60)
FIRST = CONFIG.pack(130, 90, 2000, 2050, 3860, 3760, 70, 40, 1, 0, 1, 1, 0, 1, 20)
OLD = CONFIG.pack(100, 125, 2010, 2020, 3930, 3970, 61, 53, 0, 1, -1, 1, 1, 1, 85)
NEW = CONFIG.pack(125, 120, 2070, 2100, 3900, 3830, 90, 35, 1, 0, 1, -1, 0, 1, 100)


class FlashHandset(Handset):
    def __init__(self, path, image=None, fault=None):
        self.fault = fault
        self.locked = True
        self.target = None
        self.writes = []
        self.snapshots = []
        super().__init__(path, flash=image)
        self.hook('HAL_FLASH_Unlock', self.unlock)
        self.hook('HAL_FLASH_Lock', self.lock)

    def image(self):
        return bytes(self.uc.mem_read(PAGE0, 2 * PAGE_SIZE))

    def expect(self, expected, dirty):
        ptr = self.call('HandsetParameters_Get')
        actual = bytes(self.uc.mem_read(ptr, CONFIG.size))
        assert actual == expected, (self.fault, CONFIG.unpack(actual), CONFIG.unpack(expected))
        assert self.call('HandsetParameters_InputReady', ptr) == 1
        # The unreferenced Dirty() getter can be stripped by --gc-sections.
        assert self.uc.mem_read(self.symbol['s_dirty'], 1)[0] == dirty, self.fault
        assert self.locked, self.fault

    def apply(self, config):
        self.uc.mem_write(SCRATCH, config)
        assert self.call('HandsetParameters_Apply', SCRATCH) == 1
        self.expect(config, 1)

    def unlock(self, *_):
        assert self.locked
        if self.fault == 'unlock':
            return HAL_ERROR
        self.locked = False
        return HAL_OK

    def lock(self, *_):
        assert not self.locked
        self.locked = True
        return HAL_OK

    def erase(self, ptr, error, *_):
        kind, _, self.target, count = struct.unpack('<IIII', self.uc.mem_read(ptr, 16))
        assert not self.locked and kind == 0 and count == 1 and self.target in (PAGE0, PAGE1)
        self.writes.clear()
        self.snapshots.clear()
        if self.fault == 'erase':
            return HAL_ERROR
        if self.fault == 'partial-erase':
            self.uc.mem_write(self.target, b'\xff' * 20)
            return HAL_TIMEOUT
        marker = bytes(self.uc.mem_read(self.target + COMMIT, 2))
        super().erase(ptr, error)
        if self.fault == 'stale-marker':
            self.uc.mem_write(self.target + COMMIT, marker)
        self.snapshots.append(self.image())
        return HAL_OK

    def program(self, kind, address, value, high):
        offset = address - self.target
        assert not self.locked and kind == 1 and offset == len(self.writes) * 2
        assert 0 <= offset < RECORD_SIZE
        self.writes.append(offset)
        if self.fault == ('fail', offset):
            return HAL_ERROR
        if self.fault == ('skip', offset):
            return HAL_OK  # Simulate a silent missing halfword.
        if self.fault == 'partial-commit' and offset == COMMIT:
            super().program(kind, address, value | 0xFF00, high)
            return HAL_TIMEOUT
        super().program(kind, address, value, high)
        self.snapshots.append(self.image())
        if self.fault == 'late-timeout' and offset == COMMIT:
            return HAL_TIMEOUT  # Bytes reached Flash before the late error.
        return HAL_OK


def save(board, value, page, seq):
    board.apply(value)
    assert board.call('HandsetParameters_Save') == 1, board.fault
    board.expect(value, 0)
    assert board.target == page and board.writes == list(range(0, RECORD_SIZE, 2))
    record = bytes(board.uc.mem_read(page, RECORD_SIZE))
    assert struct.unpack_from('<4sHHI', record) == (b'HSP2', 2, RECORD_SIZE, seq)
    assert struct.unpack_from('<IHH', record, 40) == (zlib.crc32(record[:40]), 0, 0xA55A)
    return board.image()


def seed(path):
    blank = FlashHandset(path, fault=('fail', COMMIT))
    blank.expect(PRESET, 1)
    blank.apply(FIRST)
    assert blank.call('HandsetParameters_Save') == 0
    blank.expect(FIRST, 1)
    board = FlashHandset(path, blank.image())
    board.expect(PRESET, 1)
    first = save(board, FIRST, PAGE0, 1)
    image = save(board, OLD, PAGE1, 2)
    assert first[:PAGE_SIZE] == image[:PAGE_SIZE]
    restored = FlashHandset(path, image)
    restored.expect(OLD, 0)
    assert restored.call('HandsetParameters_Save') == 1
    assert restored.target is None and restored.image() == image
    print('PASS preset axes, interrupted first save, two calibrated HSP2 records and clean no-op save')
    return image


def interrupted(path, image):
    board = FlashHandset(path, image)
    new_image = save(board, NEW, PAGE0, 3)
    assert len(board.snapshots) == 25  # Erase, then 24 programmed halfwords.
    for index, snapshot in enumerate(board.snapshots):
        assert snapshot[PAGE_SIZE:] == image[PAGE_SIZE:], index
        FlashHandset(path, snapshot).expect(NEW if index == 24 else OLD, 0)
    print('PASS 25 cold boots after erase and each halfword, new calibration only after commit')
    return new_image


def failures(path, image):
    defects = ['unlock', 'erase', 'partial-erase', 'partial-commit']
    defects += [('fail', i) for i in range(0, RECORD_SIZE, 2)]
    for fault in defects:
        board = FlashHandset(path, image, fault)
        board.apply(NEW)
        assert board.call('HandsetParameters_Save') == 0, fault
        board.expect(NEW, 1)
        assert board.image()[PAGE_SIZE:] == image[PAGE_SIZE:], fault
        FlashHandset(path, board.image()).expect(OLD, 0)
    board.fault = None
    assert board.call('HandsetParameters_Save') == 1
    board.expect(NEW, 0)
    FlashHandset(path, board.image()).expect(NEW, 0)
    print('PASS 28 HAL failures including partial erase/commit, original page intact, retry saves RAM edits')


def corruptions(path, image):
    for gain in (0, 19, 22, 101):
        record = bytearray(image)
        record[34] = gain
        struct.pack_into('<I', record, 40, zlib.crc32(record[:40]))
        # Original v2 used zero here. Preserve its calibration and use the new
        # preset gain. Invalid nonzero values must fall back to the other page.
        expected = NEW[:-1] + PRESET[-1:] if gain == 0 else OLD
        FlashHandset(path, bytes(record)).expect(expected, 0)
    for position in (8, 12, 31, 40, 46):
        damaged = bytearray(image)
        damaged[position] ^= 1
        FlashHandset(path, bytes(damaged)).expect(OLD, 0)
    damaged = bytearray(image)
    damaged[28] = damaged[29]  # A duplicate axis with a correct CRC must still fail validation.
    struct.pack_into('<I', damaged, 40, zlib.crc32(damaged[:40]))
    FlashHandset(path, bytes(damaged)).expect(OLD, 0)
    damaged = bytearray(image)
    damaged[40] ^= 1
    damaged[PAGE_SIZE + 40] ^= 1
    FlashHandset(path, bytes(damaged)).expect(PRESET, 1)
    print('PASS CRC, data, commit and axis validation, previous calibration or uncalibrated presets')


def menu_result(path, image, fault, success):
    """Inject decoded buttons. Capture the real modal text passed to the OLED renderer."""
    board = FlashHandset(path, image, fault)
    board.apply(NEW)
    frames = []
    board.hook('Dashboard_Draw', lambda ptr, *_: frames.append(bytes(board.uc.mem_read(ptr, 200))))
    # CHORD opens local settings, K1 wraps to DEFAULTS then SAVE HANDSET, K1 HOLD saves.
    events = iter((16, 1, 1, 4))
    board.hook('Key_GetEvents', lambda *_: next(events, 0))
    for _ in range(120):
        board.tick()
    expected = b'HANDSET SAVED\0' if success else b'SAVE ERROR\0'
    assert frames and b'RESULT\0' in frames[-1] and expected in frames[-1], (fault, frames[-1:])
    board.expect(NEW, int(not success))
    snapshot = board.image()
    assert snapshot[PAGE_SIZE:] == image[PAGE_SIZE:], fault
    FlashHandset(path, snapshot).expect(NEW if success else OLD, 0)
    if fault == 'stale-marker':
        assert not board.writes
    if isinstance(fault, tuple) and fault[0] == 'skip':
        assert COMMIT not in board.writes, fault


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf', type=Path, default=ROOT / 'build/handheld/Handheld_F103.elf')
    path = parser.parse_args().elf
    image = seed(path)
    new_image = interrupted(path, image)
    failures(path, image)
    corruptions(path, new_image)
    for fault in (None, ('fail', COMMIT), ('skip', 44), ('skip', 18), 'stale-marker', 'late-timeout'):
        menu_result(path, image, fault, fault in (None, 'late-timeout'))
    damaged = bytearray(new_image)
    damaged[44] ^= 1
    FlashHandset(path, bytes(damaged)).expect(OLD, 0)
    print('PASS modal result agrees with reboot, including silent halfword loss and late commit timeout')


if __name__ == '__main__':
    main()
