#!/usr/bin/env python3
"""Run the linked Cortex-M3 car ELF with emulated GPIO/timers and injected RF.

The actual application/control/packet/ISR code executes in Unicorn. Peripheral
HAL calls are deterministic stubs: this is NOT an electrical or RF range test.
"""
from pathlib import Path
import argparse
import ctypes
import json
import struct
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR

ROOT=Path(__file__).resolve().parents[1]
A,B,C=0x40010800,0x40010c00,0x40011000
T2,T3,T4=0x40000000,0x40000400,0x40000800
K1,K2,K3,K4,EC=(C,13),(B,5),(A,11),(A,12),(B,1)
ARG=(UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3)
SCRATCH=0x20004300
RETURN=0x10000000

def build_switches(path):
    return json.loads((path.parent/'build_report.json').read_text())['project_switches']

class Vehicle(ctypes.LittleEndianStructure):
    _fields_=[('mode',ctypes.c_uint32),('throttle',ctypes.c_int16),('steering',ctypes.c_int16),
              ('left',ctypes.c_int16),('right',ctypes.c_int16),('limit',ctypes.c_uint16),
              ('age',ctypes.c_uint16),('locks',ctypes.c_uint16),('link_lost',ctypes.c_uint8),
              ('estop',ctypes.c_uint8),('zero',ctypes.c_uint8),('verified',ctypes.c_uint8),
              ('revision',ctypes.c_uint32)]

class Board:
    def __init__(self,path,held=None,fault=False,radio_failures=0,flash=None,reset_flags=0):
        self.switches=build_switches(path)
        self.uc=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        self.time=0;self.rf=[];self.tx=[];self.serial=[]
        for addr,size in [(0x08000000,0x10000),(0x20000000,0x5000),(0x40000000,0x24000),
                          (0x1ffff000,0x1000),(0xe000e000,0x1000),(RETURN,0x1000)]:
            self.uc.mem_map(addr,size)
        self.uc.mem_write(0x08000000,b'\xff'*65536)
        with path.open('rb') as stream:
            elf=ELFFile(stream)
            self.symbol={s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols() if s.name}
            for s in elf.iter_sections():
                if s['sh_type']=='SHT_PROGBITS' and s['sh_flags']&2 and s['sh_addr']:
                    self.uc.mem_write(s['sh_addr'],s.data())
        for name,base in [('htim2',T2),('htim3',T3),('htim4',T4)]:self.word(self.symbol[name],base)
        self.word(T2+0x2c,999)
        self.word(0x40021024,2|reset_flags) # Ready LSI; register writes traced, oscillator not modeled.
        self.trace_watchdog()
        if flash is not None:self.uc.mem_write(0x0800f800,flash)
        for port in (A,B,C): self.word(port+8,0xffff);self.word(port+12,0xffff)
        if held:self.pin(*held,False)
        if fault:self.pin(B,3,False)
        for name in ('HAL_TIM_Encoder_Start','HAL_TIM_PWM_Start','HAL_UART_Receive_IT',
                     'HAL_UART_Transmit_IT','Nrf24_Init','Nrf24_Service','Nrf24_Busy',
                     'HAL_FLASH_Unlock','HAL_FLASH_Lock','HAL_GPIO_Init'):
            self.hook(name,lambda *_:0)
        for name in ('Oled_Init','HAL_I2C_IsDeviceReady'):self.hook(name,lambda *_:1)
        self.hook('HAL_GPIO_WritePin',self.gpio_write)
        self.radio_inits=0
        def init_radio(*_):
            self.radio_inits+=1
            return int(self.radio_inits<=radio_failures)
        self.hook('Nrf24_Init',init_radio)
        self.hook('Nrf24_Healthy',lambda *_:1)
        self.hook('Nrf24_Receive',self.receive)
        self.hook('Nrf24_FlushRx',self.flush)
        self.hook('Nrf24_SendTelemetry',self.transmit)
        self.hook('Communication_SendText',self.text)
        self.hook('HAL_FLASHEx_Erase',self.erase)
        self.hook('HAL_FLASH_Program',self.program)
        self.call('BspBuzzer_Init');self.call('App_Init')
    def trace_watchdog(self):
        self.iwdg=[]
        def write(cpu,access,addr,size,value,user):
            self.iwdg.append((addr-0x40003000,value))
        self.uc.hook_add(UC_HOOK_MEM_WRITE,write,begin=0x40003000,end=0x4000300b)
    def check_watchdog(self):
        assert self.iwdg[:5]==[(0,0xcccc),(0,0x5555),(4,4),(8,624),(0,0xaaaa)],self.iwdg[:5]
    def hook(self,name,fn):
        if name not in self.symbol:return
        if not hasattr(self,'hooks'):self.hooks={}
        if name in self.hooks:self.uc.hook_del(self.hooks.pop(name))
        addr=self.symbol[name]&~1
        def callback(cpu,pc,size,user):
            value=fn(*(cpu.reg_read(r) for r in ARG))
            if value is not None:cpu.reg_write(ARG[0],value)
            cpu.reg_write(UC_ARM_REG_PC,cpu.reg_read(UC_ARM_REG_LR))
        self.hooks[name]=self.uc.hook_add(UC_HOOK_CODE,callback,begin=addr,end=addr)
    def call(self,name,*args):
        self.uc.reg_write(UC_ARM_REG_SP,0x20004e00)
        self.uc.reg_write(UC_ARM_REG_LR,RETURN|1)
        for reg,value in zip(ARG,args):self.uc.reg_write(reg,value&0xffffffff)
        self.uc.emu_start(self.symbol[name]|1,RETURN,count=1000000)
        assert self.uc.reg_read(UC_ARM_REG_PC)==RETURN,('function stalled',name,hex(self.uc.reg_read(UC_ARM_REG_PC)))
        return self.uc.reg_read(ARG[0])
    def word(self,addr,value=None):
        if value is None:return struct.unpack('<I',self.uc.mem_read(addr,4))[0]
        self.uc.mem_write(addr,struct.pack('<I',value&0xffffffff))
    def pin(self,port,bit,high):
        value=self.word(port+8);self.word(port+8,value|1<<bit if high else value&~(1<<bit))
    def gpio_write(self,port,pins,high,_):
        value=self.word(port+12);self.word(port+12,value|pins if high else value&~pins)
        return 0
    def receive(self,ptr,capacity,*_):
        if not self.rf:return 0
        wire=self.rf.pop(0);assert len(wire)<=capacity;self.uc.mem_write(ptr,wire);return len(wire)
    def transmit(self,ptr,length,*_):self.tx.append(bytes(self.uc.mem_read(ptr,length)));return 0
    def flush(self,*_):self.rf.clear();return 0
    def text(self,ptr,*_):self.serial.append(bytes(self.uc.mem_read(ptr,240)).split(b'\0',1)[0].decode());return 0
    def erase(self,ptr,error,*_):
        _,_,addr,pages=struct.unpack('<IIII',self.uc.mem_read(ptr,16))
        assert addr in (0x0800f800,0x0800fc00) and pages==1
        self.uc.mem_write(addr,b'\xff'*1024);return 0
    def program(self,kind,addr,value,_):
        assert 0x0800f800<=addr<0x08010000 and not addr%2
        old=int.from_bytes(self.uc.mem_read(addr,2),'little')
        self.uc.mem_write(addr,struct.pack('<H',old&(value&0xffff)));return 0
    def run(self,ms,foreground=True):
        for _ in range(ms):
            self.time=(self.time+1)&0xffffffff;self.word(self.symbol['uwTick'],self.time)
            self.call('App_1msTick')
            if foreground:
                if self.time%10==0:self.call('App_Run')
                else:self.call('Communication_Poll')
                # Real main() polls continuously. This harness keeps the costly
                # control/UI pass at 10ms but services queued radio replies each
                # intervening millisecond; it is not a CPU-cycle timing model.
    def press(self,key,ms=65,foreground=True):
        self.pin(*key,False);self.run(ms,foreground);self.pin(*key,True);self.run(40,foreground)
    def status(self):
        self.call('VehicleControl_GetStatus',SCRATCH)
        return Vehicle.from_buffer_copy(bytes(self.uc.mem_read(SCRATCH,ctypes.sizeof(Vehicle))))
    def zero(self):return self.word(T2+0x34)==0 and self.word(T2+0x38)==0
    def cal_state(self):
        self.call('WheelCalibration_GetStatus',SCRATCH)
        return self.word(SCRATCH)
    def commission(self):
        self.run(300)
        if not self.switches['APP_ENABLE_CALIBRATION_WIZARD']:
            # Disabled, unreferenced entry points may be removed by --gc-sections.
            # Host actual-source tests also call both APIs and require UNSUPPORTED.
            for entry in ('WheelCalibration_Begin','VehicleControl_BeginCalibration'):
                if entry in self.symbol:
                    assert self.call(entry)==9
            assert self.status().mode==1 and not self.status().verified and self.zero()
            return
        assert self.call('WheelCalibration_Begin')==0
        assert self.call('VehicleControl_CalibrationPulse',0,100)!=0 # no CAL_SAFE bypass
        assert self.call('WheelCalibration_Confirm',0)==0
        for wheel in (0,1):
            assert self.call('WheelCalibration_Confirm',0)==0
            self.run(510);assert self.zero()
            assert self.call('WheelCalibration_Confirm',0)==0 # operator: stopped
            assert self.call('WheelCalibration_Confirm',wheel)==0 # observed wheel
            assert self.call('WheelCalibration_Confirm',0)==0 # forward confirmed
        assert self.cal_state()==12
        assert self.call('WheelCalibration_Confirm',1)==0 # skip encoder calibration
        assert self.call('WheelCalibration_Confirm',0)==0 # atomic apply
        assert self.status().mode==5 and not self.status().locks
        assert self.call('WheelCalibration_Confirm',0)==0 # save
        self.call('WheelCalibration_Close')
        assert self.status().mode==1 and not self.status().locks
        assert self.status().verified and self.zero()
    def packet(self,kind,seq,payload=b'',aux=0,boot=123,receiver=None,flags=0,version=3):
        if receiver is None:receiver=self.word(self.symbol['s_boot']) if kind in (0x14,0x15) else 0
        return struct.pack('<BBBBIIII',0xd7,version,kind,flags,boot,receiver,seq,aux)+payload.ljust(12,b'\0')
    def send(self,kind,seq,payload=b'',**kwargs):
        self.rf.append(self.packet(kind,seq,payload,**kwargs));self.run(12)
    def control(self,seq,throttle=0,steering=0,age=0,flags=1,**kwargs):
        self.send(0x10,seq,struct.pack('<hhH',throttle,steering,age),flags=flags,**kwargs)
    def driving(self):
        self.run(300)
        self.control(1)
        assert self.status().mode==3 and self.zero()
        for seq in range(2,30):self.control(seq,800,200)
        assert self.status().left>0 and self.status().right>0
    def cli(self,line):
        self.serial.clear()
        for c in (line+'\n').encode():
            self.uc.mem_write(self.symbol['s_uart_rx_byte'],bytes([c]));self.call('Communication_UartRxComplete')
        self.run(50);return ''.join(self.serial)


def test_stream(path):
    b=Board(path);b.run(300)
    b.control(1,800);assert b.status().mode==1 and b.zero()
    for bad in [dict(age=76),dict(flags=0),dict(version=2),dict(aux=1),dict(receiver=42),dict(boot=0)]:
        b.control(2,**bad)
        assert b.status().mode==1 and b.zero()
    b.control(2,1001);b.control(3,0,-1001)
    b.control(4);b.control(5,800);assert b.status().mode==3 and not b.zero()
    for _ in range(43):b.control(5,800)
    assert b.zero() and b.status().mode==1 and b.status().link_lost and not b.status().locks
    b.control(4);b.control(6,800);assert b.zero() and b.status().mode==1
    b.control(7);b.control(8,900);assert not b.zero()
    b.send(2,9);b.control(8,900);assert b.zero() and b.status().mode==1
    b.control(10);b.control(11,500);assert not b.zero()
    b.control(1,800,boot=124);assert b.zero() and not b.status().locks
    b.control(12,boot=123);b.control(13,900,boot=123);assert b.zero()
    b.control(2,boot=124);b.control(3,800,boot=124);assert not b.zero()
    print('PASS stream: non-neutral startup, invalid ADC/range/peer/version, duplicate expiry, PAUSE ordering, sender restart and recovery')
    b=Board(path);b.run(300)
    b.control(0xfffffffe);b.control(0xffffffff,600);b.control(0,700)
    assert b.status().throttle==700 and not b.zero()
    b.control(0xffffffff,400);assert b.status().throttle==700
    b.run(510)
    b.rf.extend(b.packet(0x10,seq,struct.pack('<hhH',v,0,0),flags=1) for seq,v in [(1,0),(2,900)])
    b.run(12);assert b.zero() and b.status().mode==1
    print('PASS sequence wrap and queued center + nonzero after outage cannot restart from backlog')

def test_restart_and_pause(path):
    b=Board(path);b.driving()
    b.rf=[b.packet(2,30),b.packet(0x10,31,struct.pack('<hhH',900,0,0),flags=1)]
    b.run(12)
    assert b.zero() and b.status().mode==1
    b.control(32);b.control(33,800);assert not b.zero()
    b.rf=[b.packet(2,30),b.packet(0x10,34,struct.pack('<hhH',800,0,0),flags=1)]
    b.run(12);assert not b.zero()
    print('PASS same-FIFO PAUSE before throttle is honored, old PAUSE cannot stop a newer stream')
    b.control(15000,800);b.run(510)
    b.control(1);b.control(2,800);b.control(3,800)
    assert b.status().mode==1 and b.zero()
    b.control(4);b.control(4);assert b.status().mode==1
    b.control(5);b.control(6,800)
    assert b.status().mode==3 and not b.zero()
    print('PASS repeated cold boot tag: reject lone replay and deflection; recover low counter on consecutive center samples')

def test_mixed_boot_fifo(path):
    b=Board(path);b.driving()
    def drive(boot,seq,throttle):
        return b.packet(0x10,seq,struct.pack('<hhH',throttle,0,0),flags=1,boot=boot)
    def batch(*frames):
        b.rf=list(frames);b.run(12)
        return b.status()
    b.control(1,boot=124);b.control(2,800,boot=124)
    assert not b.zero()
    old=drive(123,30,900)
    s=batch(b.packet(2,3,boot=124),old)
    assert b.zero() and s.mode==1, ('current PAUSE lost',s.mode,s.throttle)
    b.control(4,boot=124);b.control(5,800,boot=124)
    s=batch(drive(124,6,300),old)
    assert s.mode==3 and s.throttle==300, ('latest DRIVE lost',s.mode,s.throttle)
    s=batch(drive(124,8,500),old,drive(124,7,600))
    assert s.throttle==500, 'retired peer split newest-sequence comparison'
    s=batch(b.packet(2,9,boot=124),old,drive(124,10,900))
    assert b.zero() and s.mode==1, 'mixed PAUSE fence lost'
    b.control(11,boot=124);b.control(12,700,boot=124)
    assert not b.zero()
    s=batch(drive(125,1,600),drive(124,13,900))
    assert b.zero() and s.mode==1, ('reboot masked by old boot',s.mode,s.throttle)
    b.control(2,boot=125);b.control(3,600,boot=125)
    assert not b.zero()
    s=batch(drive(125,4,500),b.packet(0x13,1,b'\x01',boot=124),drive(126,1,800))
    assert s.locks and b.zero(), 'STOP must win across boots'
    print('PASS mixed-boot FIFO: current PAUSE, latest DRIVE, reboot, STOP priority')

def test_config(path):
    b=Board(path);b.run(300);b.send(2,1)
    rev=b.status().revision;data=struct.pack('<HI',250,rev)
    b.send(0x14,1,data,receiver=77);assert b.status().limit==300
    b.send(0x14,1,data);assert b.status().limit==250
    result=b.tx[-1];assert result[20:22]==b'\x14\x00'
    b.send(0x14,1,data);assert b.tx[-1][20:]==result[20:]
    b.send(0x14,2,data);assert b.tx[-1][21]==7
    b.send(0x15,1,struct.pack('<I',b.status().revision));assert b.tx[-1][21]==0
    old=bytes(b.uc.mem_read(0x0800f800,2048))
    b=Board(path,flash=old);assert b.status().limit==250 and not b.status().verified
    print('PASS addressed configuration, retries, stale revision conflict, flash persistence and honest defaults')
    b=Board(path);b.commission()
    if b.switches['APP_ENABLE_CALIBRATION_WIZARD']:
        old=bytes(b.uc.mem_read(0x0800f800,2048));b=Board(path,flash=old)
        assert b.status().verified and b.zero() and b.status().mode==1
        print('PASS optional wheel wizard, local save and reboot with retained mappings and no lock')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('elf',nargs='?',type=Path,default=ROOT/'build/car/DRV8701_F103.elf')
    path=p.parse_args().elf
    b=Board(path,held=K4,reset_flags=1<<29);b.check_watchdog();b.run(35,False)
    assert b.zero() and b.status().locks&1
    b.pin(*K4,True);b.run(300);assert b.call('VehicleControl_RequestUnlock')==0
    assert not b.status().verified and b.zero()
    for line in ('M1 RUN','M2 DUTY 300','DRIVE 1000 0'):
        assert 'UNSUPPORTED' in b.cli(line) and b.zero()
    assert b.call('App_ResetFlags')&(1<<29) and len(b.iwdg)>5
    print('PASS IWDG write order, feeds and reset flags; held K4, explicit unlock and CLI boundaries')
    b=Board(path,fault=True);b.run(100);assert b.zero() and b.status().locks==0
    b.pin(B,3,True);b.run(200);assert b.status().locks==0
    b.pin(B,3,False);b.call('App_FaultInputChanged',1<<3);assert b.zero() and b.status().locks&4
    print('PASS startup filter and later nFAULT lock')
    b=Board(path);b.driving()
    page=b.word(b.call('Panel_State'))
    b.press(K2);assert b.word(b.call('Panel_State'))==(page+1)%5 and b.status().mode==3
    b.control(30,800,200)
    b.pin(*K1,False);b.pin(*K4,False);b.run(1,False)
    assert b.zero()
    b.run(30,False);assert b.status().locks&1
    print('PASS page navigation and K4 chord without foreground')
    b=Board(path);b.driving();b.run(60,False)
    assert b.zero() and b.status().locks&0x10 and b.call('VehicleControl_RequestUnlock')!=0
    print('PASS stalled foreground stops on independent 1ms deadline')
    for position in range(3):
        b=Board(path);b.driving()
        b.rf=[b.packet(2,40),b.packet(0x10,41,struct.pack('<hhH',800,0,0),flags=1)]
        b.rf.insert(position,b.packet(0x13,5,b'\x01'));b.run(12)
        assert b.zero() and b.status().locks&2 and b.tx[-1][20:22]==b'\x13\x00'
        b.control(42);b.control(43,800);assert b.zero() and b.status().mode==6
    print('PASS explicit STOP wins every FIFO position and survives subsequent DRIVE')
    b=Board(path,radio_failures=2);b.run(240);assert b.radio_inits==1
    b.run(290);assert b.radio_inits==3
    b.control(1);b.control(2,800);assert not b.zero()
    b.hook('Nrf24_Healthy',lambda *_:0);b.run(1050)
    assert b.radio_inits>=4 and b.zero() and not b.status().locks
    b.hook('Nrf24_Healthy',lambda *_:1)
    b.control(3,600);assert b.zero()
    b.control(4);b.control(5,800);assert not b.zero()
    assert all(label in b.cli('NRF?') for label in ('CTRL_MS=', 'MAX_RT=', 'REINIT='))
    print('PASS two initial radio failures and later failed configuration check recover without reboot')
    test_stream(path)
    test_restart_and_pause(path)
    test_mixed_boot_fifo(path)
    test_config(path)
    print('All linked car checks passed (simulated peripherals).')

if __name__=='__main__':main()
