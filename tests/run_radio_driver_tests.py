#!/usr/bin/env python3
"""Execute the linked car NRF driver against a small SPI register/FIFO model.

Unlike the application tests, no Nrf24_* function is stubbed. GPIO and HAL SPI
are the boundary: the actual Cortex-M3 driver performs every address, payload,
timeout and cleanup operation. This is fault injection, not an RF/electrical
timing, range, or physical-board test.

One separate group also executes the real HAL_SPI_TransmitReceive ARM function
with healthy SPI flags and a controlled HAL tick edge; HAL SPI is not stubbed
in that group.
"""
from pathlib import Path
import argparse
import struct
import sys

from unicorn.arm_const import UC_ARM_REG_SP
from run_firmware_tests import Board, ROOT, B, SCRATCH


HAL_OK, HAL_ERROR, HAL_TIMEOUT = 0, 1, 3
CONFIG, STATUS, RX_ADDR_P0, TX_ADDR, FIFO_STATUS = 0, 7, 0x0A, 0x10, 0x17
TX_DS, MAX_RT = 0x20, 0x10
CONTROL_ADDRESS = bytes.fromhex('d7 52 43 33 a1')
REPLY_ADDRESS = bytes.fromhex('d7 52 43 33 b2')
PAYLOAD = bytes(range(32))


class Radio:
    def __init__(self, path):
        self.board = Board(path)
        b = self.board
        for name in tuple(b.hooks):
            if name.startswith('Nrf24_'):
                b.uc.hook_del(b.hooks.pop(name))
        self.regs = {STATUS: bytearray([0])}
        self.rx = []
        self.tx_payload = bytearray()
        self.transmitted = []
        self.command = None
        self.index = 0
        self.selected = False
        self.ce = False
        self.completion = TX_DS
        self.failures = []
        self.fail_all = False
        self.cross_tick = False
        self.calls = []
        b.hook('HAL_GPIO_WritePin', self.gpio)
        b.hook('HAL_SPI_TransmitReceive', self.spi)
        b.hook('HAL_SPI_Receive', self.receive_spi)
        b.hook('HAL_Delay', lambda *_: 0)
        assert b.call('Nrf24_Init', b.symbol['hspi2']) == HAL_OK
        self.assert_receive_ready()
        b.uc.mem_write(SCRATCH, PAYLOAD)

    def value(self, reg):
        if reg == STATUS:
            return (self.regs[STATUS][0] & 0x70) | (0 if self.rx else 0x0E)
        if reg == FIFO_STATUS:
            return (0 if self.rx else 1) | (0 if self.tx_payload else 0x10)
        return self.regs.get(reg, bytearray([0]))[0]

    def gpio(self, port, pins, high, unused):
        self.board.gpio_write(port, pins, high, unused)
        if port == B and pins == 1 << 12:  # CSN: one NRF command per assertion
            if high:
                if self.command == 0x61 and self.index >= 32 and self.rx:
                    self.rx.pop(0)
                self.selected = False
            else:
                self.selected = True
                self.command = None
                self.index = 0
        if port == B and pins == 1:  # CE
            self.ce = bool(high)
            if high and not self.value(CONFIG) & 1 and self.tx_payload:
                self.transmitted.append(bytes(self.tx_payload))
                self.regs[STATUS][0] |= self.completion
        return HAL_OK

    def exchange(self, data):
        assert self.selected, 'SPI transaction without CSN'
        output = bytearray()
        for value in data:
            status = self.value(STATUS)
            if self.command is None:
                self.command = value
                self.index = 0
                if value == 0xE1:
                    self.tx_payload.clear()
                elif value == 0xE2:
                    self.rx.clear()
                elif value == 0xA0:
                    self.tx_payload.clear()
                output.append(status)
                continue
            command, index = self.command, self.index
            self.index += 1
            if command & 0xE0 == 0x20:
                reg = command & 31
                buf = self.regs.setdefault(reg, bytearray())
                while len(buf) <= index:
                    buf.append(0)
                if reg == STATUS:
                    buf[index] &= ~value
                else:
                    buf[index] = value
                output.append(status)
            elif command & 0xE0 == 0:
                reg = command & 31
                buf = self.regs.get(reg, bytearray([0]))
                output.append(self.value(reg) if index == 0 else
                              (buf[index] if index < len(buf) else 0))
            elif command == 0x61:
                output.append(self.rx[0][index] if self.rx and index < 32 else 0)
            elif command == 0xA0:
                self.tx_payload.append(value)
                output.append(status)
            else:
                output.append(status)
        return bytes(output)

    def result(self, data, timeout):
        command = self.command if self.command is not None else data[0]
        self.calls.append((command, len(data), timeout))
        if self.fail_all:
            return HAL_TIMEOUT
        if self.failures and self.failures[0][0] == command:
            return self.failures.pop(0)[1]
        # The repository's HAL checks tick_delta >= Timeout in every 8-bit
        # loop iteration. A normal short transfer may span one SysTick edge.
        if self.cross_tick:
            self.advance(1)
            if timeout <= 1:
                return HAL_TIMEOUT
        return HAL_OK

    def spi(self, handle, tx, rx, size):
        del handle
        b = self.board
        timeout = b.word(b.uc.reg_read(UC_ARM_REG_SP))  # fifth ABI argument
        data = bytes(b.uc.mem_read(tx, size))
        result = self.result(data, timeout)
        if result == HAL_OK:
            b.uc.mem_write(rx, self.exchange(data))
        return result

    def receive_spi(self, handle, rx, size, timeout):
        del handle
        data = b'\xff' * size
        result = self.result(data, timeout)
        if result == HAL_OK:
            self.board.uc.mem_write(rx, self.exchange(data))
        return result

    def fail_next(self, command, result):
        self.failures.append((command, result))

    def advance(self, ms):
        b = self.board
        b.time = (b.time + ms) & 0xFFFFFFFF
        b.word(b.symbol['uwTick'], b.time)

    def send(self):
        return self.board.call('Nrf24_SendTelemetry', SCRATCH, len(PAYLOAD))

    def service(self):
        self.board.call('Nrf24_Service')

    def assert_receive_ready(self):
        b = self.board
        assert not b.call('Nrf24_Busy'), 'driver remained busy'
        assert bytes(self.regs.get(RX_ADDR_P0, b'')) == CONTROL_ADDRESS, \
            ('PRX address was not restored', bytes(self.regs.get(RX_ADDR_P0, b'')).hex())
        assert bytes(self.regs.get(TX_ADDR, b'')) == CONTROL_ADDRESS
        assert self.value(CONFIG) == 0x0F and self.ce, 'receiver not listening'

    def round_trip_again(self):
        self.assert_receive_ready()
        incoming = bytes(reversed(PAYLOAD))
        self.rx.append(incoming)
        self.regs[STATUS][0] |= 0x40
        out = SCRATCH + 64
        assert self.board.call('Nrf24_Receive', out, 32) == 32
        assert bytes(self.board.uc.mem_read(out, 32)) == incoming
        assert not self.rx
        self.completion = TX_DS
        assert self.send() == HAL_OK
        assert self.transmitted[-1] == PAYLOAD
        self.service()
        self.assert_receive_ready()


def successful_completion(path):
    r = Radio(path)
    assert r.send() == HAL_OK
    assert r.board.call('Nrf24_Busy')
    assert bytes(r.regs[RX_ADDR_P0]) == REPLY_ADDRESS
    r.service()
    r.round_trip_again()


def retry_exhaustion(path):
    r = Radio(path)
    assert r.board.call('Nrf24_MaxRetries') == 0
    r.completion = MAX_RT
    assert r.send() == HAL_OK
    r.fail_next(0x27, HAL_ERROR)  # first cleanup fails after MAX_RT is read
    r.service()
    assert r.board.call('Nrf24_Busy')
    assert r.board.call('Nrf24_MaxRetries') == 1
    r.service()
    r.round_trip_again()
    assert r.board.call('Nrf24_MaxRetries') == 1, 'count MAX_RT once per packet'
    assert r.board.call('Nrf24_SpiErrors') == 1


def health_and_recovery(path):
    r = Radio(path)
    b = r.board
    r.rx.append(PAYLOAD)
    r.regs[STATUS][0] |= 0x40
    assert b.call('Nrf24_Healthy') and r.rx == [PAYLOAD]
    assert r.value(STATUS) & 0x40 and r.ce, 'probe must not drop FIFO/IRQ/PRX'
    for reg in (CONFIG, 1, 2, 3, 5, 6, 0x11, RX_ADDR_P0):
        # Detect a powered-down or partially reset radio even if HAL returns OK.
        index = len(r.regs[reg]) - 1
        r.regs[reg][index] ^= 0x02 if reg == 6 else 0x01
        assert not b.call('Nrf24_Healthy'), ('missed configuration drift', reg)
        r.regs[reg][index] ^= 0x02 if reg == 6 else 0x01
        assert b.call('Nrf24_Healthy')
    assert b.call('Nrf24_SpiErrors') == 0 and b.call('Nrf24_MaxRetries') == 0
    r.fail_next(CONFIG, HAL_TIMEOUT)
    before = len(r.calls)
    assert not b.call('Nrf24_Healthy') and len(r.calls) == before + 1
    assert b.call('Nrf24_SpiErrors') == 1
    assert r.rx == [PAYLOAD] and r.ce
    assert r.send() == HAL_OK
    before = len(r.calls)
    assert not b.call('Nrf24_Healthy') and len(r.calls) == before
    r.service()
    assert b.call('Nrf24_Healthy')
    r.completion = MAX_RT
    assert r.send() == HAL_OK
    r.service()
    r.regs[RX_ADDR_P0][:] = REPLY_ADDRESS
    assert not b.call('Nrf24_Healthy')
    r.fail_next(0x23, HAL_ERROR)
    assert b.call('Nrf24_Init', b.symbol['hspi2']) != HAL_OK
    assert not b.call('Nrf24_Healthy') and not r.ce
    assert b.call('Nrf24_Init', b.symbol['hspi2']) == HAL_OK
    assert b.call('Nrf24_Healthy')
    assert b.call('Nrf24_SpiErrors') == 2 and b.call('Nrf24_MaxRetries') == 1
    r.round_trip_again()


def tx_deadline(path):
    for start in (0, 0xFFFFFFFC):
        r = Radio(path)
        r.advance(start)
        r.completion = 0
        assert r.send() == HAL_OK
        r.advance(4)
        r.service()
        assert r.board.call('Nrf24_Busy'), '5 ms deadline fired too early'
        r.advance(1)
        r.service()
        r.round_trip_again()
        assert r.board.call('Nrf24_MaxRetries') == 0, 'timeout alone is not MAX_RT'


def payload_failures(path):
    for result in (HAL_ERROR, HAL_TIMEOUT):
        r = Radio(path)
        r.fail_next(0xA0, result)
        assert r.send() != HAL_OK
        assert not r.transmitted
        r.round_trip_again()
        assert r.board.call('Nrf24_SpiErrors') == 1


def setup_and_cleanup_failures(path):
    r = Radio(path)
    r.fail_next(0x2A, HAL_TIMEOUT)  # RX_ADDR_P0 after TX_ADDR was changed
    assert r.send() != HAL_OK, 'failed configuration must not start PTX'
    assert not r.transmitted
    r.round_trip_again()
    r = Radio(path)
    assert r.send() == HAL_OK
    r.fail_next(0x27, HAL_ERROR)  # cleanup STATUS write
    r.service()
    assert r.board.call('Nrf24_Busy') and not r.ce, \
        'failed cleanup must remain stopped/busy until restored'
    r.service()
    r.round_trip_again()
    r = Radio(path)
    r.fail_all = True
    before = len(r.calls)
    assert r.send() != HAL_OK
    assert len(r.calls) - before <= 2, 'failed SPI path performed a cascade of timeouts'
    assert r.board.call('Nrf24_Busy') and not r.ce
    before = len(r.calls)
    r.service()
    assert len(r.calls) - before <= 1
    r.fail_all = False
    r.service()
    r.round_trip_again()


def transaction_bounds(path):
    r = Radio(path)
    assert all(2 <= timeout <= 3 for _, _, timeout in r.calls), \
        ('SPI timeout must tolerate one tick edge and remain bounded', r.calls)
    # Command and five address bytes must share one HAL operation. With a
    # broken bus, this prevents six independent waits for a single register.
    assert any(cmd == 0x2A and length == 6 for cmd, length, _ in r.calls)
    r.cross_tick = True
    assert r.send() == HAL_OK, 'one SysTick edge spuriously failed a healthy transfer'
    r.service()
    r.round_trip_again()


def receive_failures(path):
    for command in (0x17, 0x61):
        r = Radio(path)
        r.rx.append(PAYLOAD)
        r.regs[STATUS][0] |= 0x40
        out = SCRATCH + 64
        r.board.uc.mem_write(out, b'\xa5' * 32)
        r.fail_next(command, HAL_TIMEOUT)
        assert r.board.call('Nrf24_Receive', out, 32) == 0
        assert bytes(r.board.uc.mem_read(out, 32)) == b'\xa5' * 32
        assert r.board.call('Nrf24_Receive', out, 32) == 32
        assert bytes(r.board.uc.mem_read(out, 32)) == PAYLOAD


def stop_with_failed_irq_clear(path):
    r = Radio(path)
    board = r.board
    board.run(300)
    for seq, throttle in ((1, 0), (2, 600)):
        axes = struct.pack('<hhH', throttle, 0, 0)
        r.rx.append(board.packet(0x10, seq, axes, flags=1))
        board.run(30)
    assert board.status().left > 0 and board.status().right > 0
    stop = board.packet(0x13, 9, b'\x01')
    r.rx.append(stop)
    r.regs[STATUS][0] |= 0x40
    r.fail_next(0x27, HAL_TIMEOUT)  # STATUS write after the FIFO was popped
    errors = board.call('Nrf24_SpiErrors')
    board.call('Communication_Task10ms')
    assert not r.rx and board.call('Nrf24_SpiErrors') == errors + 1
    assert board.status().locks & 2 and board.zero(), 'a complete STOP was discarded after FIFO pop'
    assert board.call('Nrf24_Receive', SCRATCH, 32) == 0, 'empty FIFO replayed the STOP'


def real_hal_tick_edge(path):
    for timeout, cross_tick, expected in ((1, False, HAL_OK),
                                          (1, True, HAL_TIMEOUT),
                                          (2, True, HAL_OK)):
        b = Board(path)
        assert 'HAL_SPI_TransmitReceive' not in b.hooks
        handle = b.symbol['hspi2']
        spi2 = 0x40003800
        # ABI from Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_spi.h:
        # Instance at 0; eleven uint32_t SPI_InitTypeDef fields at 4;
        # TxXferCount at 54, RxXferCount at 62, Lock at 80, State at 84,
        # ErrorCode at 88. Core/Inc/stm32f1xx_hal_conf.h disables callbacks,
        # so the 32-bit ARM SPI_HandleTypeDef is 92 bytes.
        b.uc.mem_write(handle, b'\0' * 92)
        b.word(handle, spi2)
        # Match MX_SPI2_Init: master, 2 lines, 8 bit, mode 0, software NSS,
        # prescaler 8, MSB first, no TI/CRC calculation, CRC polynomial 7.
        init = (0x104, 0, 0, 0, 0, 0x200, 0x10, 0, 0, 0, 7)
        b.uc.mem_write(handle + 4, struct.pack('<11I', *init))
        b.word(handle + 84, 1)  # HAL_SPI_STATE_READY; Lock remains unlocked.
        b.word(spi2, 0x354)     # Configured and enabled (SPE).
        b.word(spi2 + 8, 3)    # Healthy TXE=1, RXNE=1, BSY=0.
        b.uc.mem_write(SCRATCH, b'\x5a')
        b.uc.mem_write(SCRATCH + 16, b'\0')
        ticks = []

        def get_tick(*_):
            value = 100 + int(cross_tick and bool(ticks))
            ticks.append(value)
            return value

        b.hook('HAL_GetTick', get_tick)
        # Board.call fixes SP here. Timeout is the fifth AAPCS argument;
        # the first four are passed normally in R0-R3.
        b.word(0x20004E00, timeout)
        result = b.call('HAL_SPI_TransmitReceive', handle, SCRATCH, SCRATCH + 16, 1)
        assert result == expected, (timeout, ticks, result, expected)
        assert len(ticks) >= 2 and ticks[0] == 100
        assert all(tick == 100 + int(cross_tick) for tick in ticks[1:])
        # Even the 1 ms timeout case already moved the byte and exhausted
        # both counts: the loop's final >= Timeout check causes the failure.
        assert bytes(b.uc.mem_read(SCRATCH + 16, 1)) == b'\x5a'
        assert struct.unpack('<H', b.uc.mem_read(handle + 54, 2))[0] == 0
        assert struct.unpack('<H', b.uc.mem_read(handle + 62, 2))[0] == 0
        assert b.word(handle + 84) == 1 and b.word(handle + 80) == 0
        assert b.word(handle + 88) == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', nargs='?', type=Path, default=ROOT / 'build/car/DRV8701_F103.elf')
    args = parser.parse_args()
    tests = [
        ('TX_DS restores both control addresses and subsequent RX/TX', successful_completion),
        ('MAX_RT restores both control addresses and subsequent RX/TX', retry_exhaustion),
        ('idle PRX readback, configuration drift, SPI/MAX_RT counters survive recovery', health_and_recovery),
        ('5 ms TX deadline, including tick wrap, returns to PRX', tx_deadline),
        ('payload HAL_ERROR and HAL_TIMEOUT recover control reception', payload_failures),
        ('SPI setup/cleanup failures stay bounded and recover through Service', setup_and_cleanup_failures),
        ('burst SPI transactions tolerate one tick edge with bounded timeout', transaction_bounds),
        ('failed FIFO/payload reads cannot return stale or fabricated frames', receive_failures),
        ('a completed STOP survives failure to clear RX_DR', stop_with_failed_irq_clear),
        ('real HAL SPI: completed byte, one tick edge, 1 ms timeout versus 2 ms', real_hal_tick_edge),
    ]
    failed = 0
    for name, test in tests:
        try:
            test(args.elf)
        except AssertionError as error:
            failed += 1
            print('FAIL radio driver ARM ELF: ' + name + ': ' + str(error), flush=True)
        else:
            print('PASS radio driver ARM ELF: ' + name, flush=True)
    print(f'{len(tests) - failed}/{len(tests)} radio driver groups passed; physical RF timing remains a bench test.')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
