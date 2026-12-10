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
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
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
              ('session',ctypes.c_uint32),('revision',ctypes.c_uint32)]

class Board:
    def __init__(self,path,held=None,fault=False):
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
        self.word(0x40021024,2) # LSI ready: watchdog register behaviour is not simulated.
        for port in (A,B,C): self.word(port+8,0xffff);self.word(port+12,0xffff)
        if held:self.pin(*held,False)
        if fault:self.pin(B,3,False)
        for name in ('HAL_TIM_Encoder_Start','HAL_TIM_PWM_Start','HAL_UART_Receive_IT',
                     'HAL_UART_Transmit_IT','Nrf24_Init','Nrf24_Service','Nrf24_Busy',
                     'HAL_FLASH_Unlock','HAL_FLASH_Lock','HAL_GPIO_Init'):
            self.hook(name,lambda *_:0)
        for name in ('Oled_Init','HAL_I2C_IsDeviceReady'):self.hook(name,lambda *_:1)
        self.hook('HAL_GPIO_WritePin',self.gpio_write)
        self.hook('Nrf24_Receive',self.receive)
        self.hook('Nrf24_FlushRx',self.flush)
        self.hook('Nrf24_SendTelemetry',self.transmit)
        self.hook('Communication_SendText',self.text)
        self.hook('HAL_FLASHEx_Erase',self.erase)
        self.hook('HAL_FLASH_Program',self.program)
        self.call('BspBuzzer_Init');self.call('App_Init')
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
            if foreground and self.time%10==0:self.call('App_Run')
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
        assert self.status().locks==0x40
        assert self.call('WheelCalibration_Confirm',0)==0 # save
        self.call('WheelCalibration_Close')
        assert self.call('VehicleControl_RequestUnlock')==0
        assert self.status().verified and self.zero()
    def packet(self,kind,seq,payload=b'',session=0,boot=123,receiver=None,flags=0):
        if receiver is None:receiver=self.word(self.symbol['s_boot'])
        return struct.pack('<BBBBIIII',0xd7,2,kind,flags,boot,receiver,seq,session)+payload.ljust(12,b'\0')
    def send(self,kind,seq,payload=b'',**kwargs):
        self.rf.append(self.packet(kind,seq,payload,**kwargs));self.run(10)
    def arm(self):
        self.send(1,1,struct.pack('<I',15),receiver=0)
        self.send(0x11,1)
        assert self.status().mode==2
        session=self.status().session
        for seq in range(1,17):
            self.send(0x10,seq,struct.pack('<hhH',0,0,0),session=session,flags=1);self.run(15)
        assert self.status().mode==3 and self.zero()
        return session
    def driving(self):
        self.commission();s=self.arm()
        for seq in range(17,30):
            self.send(0x10,seq,struct.pack('<hhH',800,200,0),session=s,flags=1);self.run(15)
        assert self.status().left>0 and self.status().right>0
        return s
    def cli(self,line):
        self.serial.clear()
        for c in (line+'\n').encode():
            self.uc.mem_write(self.symbol['s_uart_rx_byte'],bytes([c]));self.call('Communication_UartRxComplete')
        self.run(50);return ''.join(self.serial)


def test_initial_discovery_and_arm_retry(path):
    b=Board(path);b.commission()
    # A local ARM may precede the first handset. Discovery must cancel that
    # unbound wait, not report the initial peer as a lost/replaced connection.
    assert b.call('VehicleControl_RequestArm')==1
    local_session=b.status().session
    b.send(1,1,struct.pack('<I',15),receiver=0)
    s=b.status()
    assert s.mode==1 and not s.locks and not s.session and b.zero(), \
        ('initial HELLO must return unbound ARM_WAIT to STANDBY',s.mode,s.locks,s.session)
    assert b.tx[-1][2]==0x80
    # Retries use the original request sequence and cached result. They must
    # neither allocate a new session nor extend the original ARM_WAIT deadline.
    b.send(0x11,1);session=b.status().session;started=b.time
    assert b.status().mode==2 and session and session!=local_session
    b.run(2000);b.send(0x11,1)
    assert b.status().mode==2 and b.status().session==session and b.zero()
    result=b.tx[-1]
    assert result[2]==0x84 and result[20:22]==b'\x11\x01'
    assert struct.unpack_from('<I',result,22)[0]==1
    assert struct.unpack_from('<I',result,16)[0]==session
    b.run(3000-(b.time-started))
    assert b.status().mode==1 and not b.status().session and not b.status().locks and b.zero()
    # A subsequent fresh request still completes the ordinary neutral handshake.
    b.send(0x11,2);new_session=b.status().session
    assert new_session and new_session!=session
    for seq in range(1,15):
        b.send(0x10,seq,struct.pack('<hhH',0,0,0),session=new_session,flags=1);b.run(15)
    assert b.status().mode==3 and b.zero()
    b.send(0x11,2)
    assert b.status().mode==3 and b.status().session==new_session and b.zero()
    print('PASS ARM ELF: initial discovery cancels only unbound local ARM; same-sequence retries preserve session and deadline')

def test_peer_change_and_stop_priority(path):
    for remote in (False,True):
        b=Board(path);b.commission()
        if remote:
            b.arm()
        else:
            b.send(1,1,struct.pack('<I',15),receiver=0);b.send(0x11,1)
            assert b.status().mode==2
        b.send(1,1,struct.pack('<I',15),receiver=0,boot=124)
        assert b.status().mode==6 and b.status().locks&8 and not b.status().session and b.zero()
    # The FIFO is drained before requests run: STOP dominates both a retry and
    # a new ARM, regardless of their arrival order in that hardware batch.
    for order in ((1,0x13,2),(2,0x13,1)):
        b=Board(path);b.commission()
        b.send(1,1,struct.pack('<I',15),receiver=0);b.send(0x11,1)
        assert b.status().mode==2
        b.rf.extend(b.packet(0x13,5,b'\x01') if item==0x13 else b.packet(0x11,item)
                    for item in order)
        b.run(10)
        assert b.status().mode==6 and b.status().locks&2 and not b.status().session and b.zero()
        result=b.tx[-1]
        assert result[2]==0x84 and result[20:22]==b'\x13\x00'
        assert struct.unpack_from('<I',result,22)[0]==5
    print('PASS ARM ELF: established-peer changes still lock; queued STOP outranks repeated and new ARM requests')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('elf',nargs='?',type=Path,default=ROOT/'build/car/DRV8701_F103.elf')
    path=p.parse_args().elf
    b=Board(path,held=K4);b.run(35,False)
    assert b.zero() and b.status().locks&1
    b.pin(*K4,True);b.run(300);assert b.call('VehicleControl_RequestUnlock')==0
    expected=5 if b.switches['APP_REQUIRE_WHEEL_CALIBRATION'] else 1
    assert b.call('VehicleControl_RequestArm')==expected
    assert not b.status().verified and b.zero() # permitting defaults never fabricates calibration
    b.call('VehicleControl_RequestDisarm')
    for line in ('M1 RUN','M2 DUTY 300','DRIVE 1000 0'):
        assert 'UNSUPPORTED' in b.cli(line) and b.zero()
    print('PASS ARM ELF: held-boot K4, explicit unlock, configured calibration gate, removed CLI bypasses')
    b=Board(path,fault=True);b.run(100);assert b.zero() and b.status().locks==0
    b.pin(B,3,True);b.run(200);assert b.status().locks==0
    b.pin(B,3,False);b.call('App_FaultInputChanged',1<<3);assert b.zero() and b.status().locks&4
    print('PASS ARM ELF: startup fault filter inhibits output; later nFAULT immediately locks both wheels')
    b=Board(path);session=b.driving()
    page=b.word(b.call('Panel_State'))
    b.press(K2);assert b.word(b.call('Panel_State'))==(page+1)%5 and b.status().mode==3
    b.send(0x10,30,struct.pack('<hhH',800,200,0),session=session,flags=1)
    b.pin(*K1,False);b.pin(*K4,False);b.run(1,False)
    assert b.zero()
    b.run(30,False);assert b.status().locks&1
    print('PASS ARM ELF: configured startup + V2 ARM/neutral/drive, read-only page navigation, K4 chord without foreground')
    b=Board(path);session=b.driving();b.run(60,False)
    assert b.zero() and b.status().locks&0x10 and b.call('VehicleControl_RequestUnlock')!=0
    print('PASS ARM ELF: stalled foreground locks on independent 1ms deadline; no simple unlock')
    b=Board(path);session=b.driving()
    for _ in range(55):b.send(2,100+_,b'\x00') # telemetry cannot extend valid drive lifetime
    assert b.zero() and b.status().locks&8
    b.send(0x10,99,struct.pack('<hhH',800,200,0),session=session,flags=1)
    assert b.zero() and b.status().mode==6
    print('PASS ARM ELF: POLL is not a drive heartbeat; reconnect/stale session cannot restart')
    b=Board(path);session=b.driving();b.send(0x13,5,b'\x01')
    assert b.zero() and b.status().locks&2
    b.send(0x10,99,struct.pack('<hhH',800,200,0),session=session,flags=1)
    assert b.zero()
    print('PASS ARM ELF: protocol STOP latches output zero; subsequent DRIVE cannot regain authority')
    test_initial_discovery_and_arm_retry(path)
    test_peer_change_and_stop_priority(path)
    print('All linked firmware integration checks passed (virtual peripherals; hardware acceptance still required).')

if __name__=='__main__':main()
