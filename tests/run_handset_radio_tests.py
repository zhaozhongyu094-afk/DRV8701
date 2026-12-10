#!/usr/bin/env python3
"""Exercise the linked handset NRF24L01 driver with an SPI byte/FIFO model.

The paired harness supplies the MCU and ADC. The radio hooks are removed:
byte exchange and GPIO are the only substituted operations on the radio path.
No physical RF propagation, signal timing or real hardware is simulated.
"""
from pathlib import Path
from typing import NamedTuple
import argparse
import struct

from run_paired_firmware_tests import Handset, CP_DRIVE
from run_firmware_tests import ROOT, A, SCRATCH
from run_radio_driver_tests import (Radio, CONTROL_ADDRESS, REPLY_ADDRESS,
                                    CONFIG, STATUS, RX_ADDR_P0, TX_ADDR,
                                    TX_DS, MAX_RT, PAYLOAD)


class Stats(NamedTuple):
    acknowledged: int
    max_rt: int
    timeouts: int
    spi_errors: int
    recoveries: int
    ready: int


class HandsetRadio(Radio):
    """Reuse the car model's NRF register semantics, with handset pins and roles."""
    def __init__(self, path, missing=None):
        b = self.board = Handset(path)
        for name in tuple(b.hooks):
            if name.startswith('NRF24L01_'):
                b.uc.hook_del(b.hooks.pop(name))
        self.regs = {STATUS: bytearray(1)}
        self.rx = []
        self.tx_payload = bytearray()
        self.transmitted = []
        self.command = None
        self.selected = self.ce = False
        self.index = self.byte_count = 0
        self.completion = TX_DS
        self.missing = missing  # fixed MISO readback when disconnected
        b.hook('HAL_GPIO_WritePin', self.gpio)
        b.hook('NRF24L01_SPI_SwapByte', self.swap_byte)
        assert {n for n in b.hooks if n.startswith('NRF24L01_')} == {'NRF24L01_SPI_SwapByte'}
        b.call('NRF24L01_Init')
        if missing is None:
            self.settle()

    def gpio(self, port, pins, high, unused):
        self.board.gpio_write(port, pins, high, unused)
        if port == A and pins == 1 << 9:  # CSN
            if high and self.selected and self.command == 0x61:
                assert self.index == 32 and self.rx, 'partial or empty RX FIFO read'
                self.rx.pop(0)
            self.selected = not high
            self.command = None
            self.index = 0
        elif port == A and pins == 1 << 8:  # CE
            self.ce = bool(high)
            if high and self.missing is None and not self.value(CONFIG) & 1:
                assert self.value(CONFIG) == 0x0E and len(self.tx_payload) == 32
                assert bytes(self.regs[TX_ADDR]) == bytes(self.regs[RX_ADDR_P0]) == CONTROL_ADDRESS
                self.transmitted.append(bytes(self.tx_payload))
                self.regs[STATUS][0] |= self.completion
                if self.completion == TX_DS:
                    self.tx_payload.clear()
        return 0

    def swap_byte(self, value, *_):
        assert self.selected
        self.byte_count += 1
        if self.missing is not None:
            return self.missing
        return self.exchange(bytes([value & 255]))[0]

    def stats(self):
        self.board.call('NRF24L01_GetStats', SCRATCH)
        return Stats(*struct.unpack('<5IB', self.board.uc.mem_read(SCRATCH, 21)))

    def service(self, ms=0):
        self.advance(ms)
        return self.board.call('NRF24L01_ServiceTx')

    def send(self, packet=PAYLOAD):
        self.board.uc.mem_write(self.board.symbol['NRF24L01_TxPacket'], packet)
        return self.board.call('NRF24L01_Send')

    def assert_receive_ready(self):
        assert not self.board.call('NRF24L01_Busy') and self.stats().ready
        assert not self.selected and self.ce and self.value(CONFIG) == 0x0F
        assert bytes(self.regs[RX_ADDR_P0]) == REPLY_ADDRESS
        assert not self.tx_payload and not self.value(STATUS) & 0x30

    def settle(self):
        assert not self.stats().ready and not self.send()
        assert self.service(2) == 0 and not self.stats().ready
        assert self.service(1) == 0
        self.assert_receive_ready()

    def recover(self):
        before = self.stats()
        assert not before.ready and not self.ce and not self.board.call('NRF24L01_Busy')
        self.missing = None
        attempts = len(self.transmitted)
        count = self.byte_count
        assert not self.send() and not self.board.call('NRF24L01_Receive')
        assert self.service(249) == 0 and self.byte_count == count
        assert self.service(1) == 0 and self.byte_count > count
        self.settle()
        assert self.stats() == before._replace(recoveries=before.recoveries + 1, ready=1)
        assert len(self.transmitted) == attempts and not self.rx, 'stale FIFO after recovery'

    def read_packet(self, packet):
        self.assert_receive_ready()
        self.rx.append(packet)
        self.regs[STATUS][0] |= 0x40
        b = self.board
        assert b.call('NRF24L01_Receive') == 1
        assert bytes(b.uc.mem_read(b.symbol['NRF24L01_RxPacket'], 32)) == packet
        assert not self.rx and not self.value(STATUS) & 0x40
        assert not b.call('NRF24L01_Receive')

    def round_trip_again(self):
        fresh = bytes(reversed(PAYLOAD))
        self.read_packet(PAYLOAD)
        self.completion = TX_DS
        before = self.stats()
        assert self.send(fresh) == 1 and self.transmitted[-1] == fresh
        assert self.service() == 1 and self.service() == 0
        assert self.stats() == before._replace(acknowledged=before.acknowledged + 1)
        self.read_packet(fresh)


def initial_disconnect(path):
    for stuck in (0, 0xFF):
        r = HandsetRadio(path, missing=stuck)
        assert r.stats() == Stats(0, 0, 0, 1, 0, 0)
        assert not r.send() and r.service(249) == 0
        assert r.stats().spi_errors == 1
        assert r.service(1) == 0 and r.stats() == Stats(0, 0, 0, 2, 0, 0)
        r.recover()
        assert not r.transmitted
        r.round_trip_again()


def completion_and_retries(path):
    r = HandsetRadio(path)
    for i, outcome in enumerate((TX_DS, MAX_RT, MAX_RT, TX_DS)):
        r.completion = outcome
        assert r.send() == 1 and r.transmitted == [PAYLOAD] * (i + 1)
        assert r.board.call('NRF24L01_Busy')
        assert not r.send() and not r.board.call('NRF24L01_Receive')
        assert r.service() == (1 if outcome == TX_DS else 2)
        assert r.service() == 0
        r.read_packet(PAYLOAD)
    assert r.stats() == Stats(2, 2, 0, 0, 0, 1)
    r.round_trip_again()


def tx_timeout(path):
    for delay in (0, 0xFFFFFFFA):
        r = HandsetRadio(path)
        r.advance(delay)
        r.completion = 0
        assert r.send() and r.transmitted == [PAYLOAD]
        assert r.service(4) == 0 and r.board.call('NRF24L01_Busy')
        assert r.service(1) == 3 and r.stats() == Stats(0, 0, 1, 0, 0, 0)
        r.recover()
        r.round_trip_again()
        assert r.transmitted == [PAYLOAD, bytes(reversed(PAYLOAD))]


def interrupted_spi(path):
    r = HandsetRadio(path)
    r.completion = 0
    assert r.send()
    r.missing = 0xFF
    assert r.service() == 3 and r.stats() == Stats(0, 0, 0, 1, 0, 0)
    r.recover()
    r.missing = 0xFF
    assert not r.board.call('NRF24L01_Receive')
    assert r.stats() == Stats(0, 0, 0, 2, 1, 0)
    r.recover()
    r.round_trip_again()


def idle_probe(path):
    r = HandsetRadio(path)
    r.rx.append(PAYLOAD)
    r.regs[STATUS][0] |= 0x40
    assert r.service(997) == 0  # 3 ms settling + 997 ms to the first probe
    assert r.rx == [PAYLOAD] and r.value(STATUS) & 0x40 and r.ce
    assert r.board.call('NRF24L01_Receive') == 1
    # CONFIG, EN_AA, EN_RXADDR, SETUP_AW, SETUP_RETR, RF_CH, RF_SETUP,
    # RX_PW_P0 and the last byte of the five-byte reply address.
    for i, reg in enumerate((CONFIG, 1, 2, 3, 4, 5, 6, 0x11, RX_ADDR_P0)):
        r.regs[reg][-1] ^= 2 if reg == 6 else 1
        assert r.service(996 if i else 999) == 0 and r.stats().ready
        assert r.service(1) == 0 and not r.stats().ready, ('missed drift', reg)
        assert r.stats().spi_errors == i + 1
        r.recover()
    r.round_trip_again()


def foreground_recovery(path):
    # Run the real Handset_Task loop, with GPIO/SPI, ADC and OLED simulated.
    r = HandsetRadio(path, missing=0xFF)
    for _ in range(249):
        r.board.tick()
    assert not r.transmitted
    r.missing = None
    for _ in range(80):
        r.board.tick()
    assert r.stats().recoveries == 1 and r.stats().acknowledged
    assert r.transmitted and all(p[2] == CP_DRIVE for p in r.transmitted)
    assert all(p[20:24] == bytes(4) for p in r.transmitted)
    r.board.adc[1] = 3700
    for _ in range(80):
        r.board.tick()
    assert struct.unpack_from('<h', r.transmitted[-1], 20)[0] > 0
    r.assert_receive_ready()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', nargs='?', type=Path, default=ROOT / 'build/handheld/Handheld_F103.elf')
    path = parser.parse_args().elf
    tests = [
        ('initial open/short MISO, repeated 250 ms retries and 3 ms settling', initial_disconnect),
        ('TX_DS and repeated MAX_RT restore PRX, counters and subsequent RX/TX', completion_and_retries),
        ('5 ms TX timeout including tick wrap, no stale payload replay', tx_timeout),
        ('SPI disappearance during TX and RX, retry and clean recovery', interrupted_spi),
        ('idle health probe preserves RX and detects nine configuration changes', idle_probe),
        ('actual handset foreground resumes neutral then throttle after recovery', foreground_recovery),
    ]
    for description, test in tests:
        test(path)
        print('PASS handset radio ARM ELF: ' + description, flush=True)
    print(f'{len(tests)}/{len(tests)} handset radio groups passed. Physical RF timing remains untested.')


if __name__ == '__main__':
    main()
