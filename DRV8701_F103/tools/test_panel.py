"""Run the car's compiled ARM code against sampled GPIO/timer inputs.

python -m pip install unicorn pyelftools
python tools/test_panel.py Objects/DRV8701_F103.axf
Optional --encoder-cpr N checks a build with both wheel CPR macros set to N.
"""
import argparse
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
                               UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR)

A, B, C = 0x40010800, 0x40010C00, 0x40011000
T2, T3, T4 = 0x40000000, 0x40000400, 0x40000800
K1, K2, K3, K4, EC = (C, 13), (B, 5), (A, 11), (A, 12), (B, 1)
ARG = [UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3]
SCRATCH = 0x20004400
RETURN = 0x10000000


class Board:
    def __init__(self, axf, boot_key=None, fault2=False):
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.time = 0
        self.sound_edges = []
        self.serial = []
        self.rf = []
        for address, size in [(0x08000000,0x10000),(0x20000000,0x5000),(0x40000000,0x24000),(RETURN,0x1000)]:
            self.uc.mem_map(address,size)
        self.uc.mem_write(0x08000000, b'\xff' * 65536)
        with axf.open('rb') as stream:
            elf = ELFFile(stream)
            self.symbol = {s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
            # Keil's --enum_is_int and the command-line build use different ABIs.
            self.wide_enum = elf.get_section_by_name('.symtab').get_symbol_by_name('s_panel')[0]['st_size'] == 12
            for section in elf.iter_sections():
                if section['sh_type']=='SHT_PROGBITS' and section['sh_flags'] & 2:
                    self.uc.mem_write(section['sh_addr'],section.data())
        for name, dev in [('htim2',T2),('htim3',T3),('htim4',T4)]:
            self.word(self.symbol[name],dev)
        self.word(T2+0x2c,999)
        for port in (A,B,C):
            self.word(port+8,0xffff)
            self.word(port+12,0xffff)
        if boot_key: self.pin(*boot_key,False)
        if fault2: self.pin(B,3,False)
        for name in ('HAL_TIM_Encoder_Start','HAL_TIM_PWM_Start','HAL_UART_Receive_IT',
                     'HAL_UART_Transmit_IT','Oled_Init','Oled_Update','Nrf24_Init',
                     'Nrf24_SendTelemetry','HAL_FLASH_Unlock','HAL_FLASH_Lock'):
            self.hook(name,lambda *_:0)
        self.hook('HAL_I2C_IsDeviceReady',lambda *_:1)
        self.hook('HAL_GPIO_WritePin',self.gpio_write)
        self.hook('Nrf24_Receive',self.receive)
        self.hook('Communication_SendText',self.text)
        self.hook('HAL_FLASHEx_Erase',self.erase)
        self.hook('HAL_FLASH_Program',self.program)
        self.call('BspBuzzer_Init')
        self.call('App_Init')

    def hook(self,name,fn):
        def callback(cpu,addr,size,userdata):
            result = fn(*(cpu.reg_read(reg) for reg in ARG))
            if result is not None: cpu.reg_write(ARG[0],result)
            cpu.reg_write(UC_ARM_REG_PC,cpu.reg_read(UC_ARM_REG_LR))
        addr=self.symbol[name] & ~1
        self.uc.hook_add(UC_HOOK_CODE,callback,begin=addr,end=addr)

    def call(self,name,*args):
        self.uc.reg_write(UC_ARM_REG_SP,0x20004e00)
        self.uc.reg_write(UC_ARM_REG_LR,RETURN|1)
        for reg,arg in zip(ARG,args): self.uc.reg_write(reg,arg & 0xffffffff)
        self.uc.emu_start(self.symbol[name]|1,RETURN,count=400000)
        assert self.uc.reg_read(UC_ARM_REG_PC)==RETURN,name
        return self.uc.reg_read(ARG[0])

    def word(self,addr,value=None):
        if value is None: return int.from_bytes(self.uc.mem_read(addr,4),'little')
        self.uc.mem_write(addr,struct.pack('<I',value & 0xffffffff))

    def pin(self,port,bit,high):
        value=self.word(port+8)
        self.word(port+8,(value | (1<<bit)) if high else (value & ~(1<<bit)))

    def gpio_write(self,port,pins,high,_):
        latch=self.word(port+12)
        self.word(port+12,latch | pins if high else latch & ~pins)
        if port==A and pins==1<<8:
            self.pin(A,8,high)
            if not self.sound_edges or self.sound_edges[-1][1]!=high:
                self.sound_edges.append((self.time,high))

    def receive(self,ptr,capacity,*_):
        if not self.rf: return 0
        frame=self.rf.pop(0)
        assert len(frame)<=capacity
        self.uc.mem_write(ptr,frame)
        return len(frame)

    def text(self,addr,*_):
        self.serial.append(bytes(self.uc.mem_read(addr,200)).split(b'\0',1)[0].decode('ascii'))

    def erase(self,ptr,err,*_):
        _,_,address,pages=struct.unpack('<4I',self.uc.mem_read(ptr,16))
        assert pages==1 and address in (0x0800f800,0x0800fc00)
        self.uc.mem_write(address,b'\xff'*1024)
        return 0

    def program(self,kind,address,value,_):
        assert 0x0800f800<=address<0x08010000 and address%2==0
        self.uc.mem_write(address,struct.pack('<H',value&65535))
        return 0

    def run(self,ms,foreground=True):
        for _ in range(ms):
            self.time+=1
            self.word(self.symbol['uwTick'],self.time)
            self.call('App_1msTick')
            if foreground and self.time%10==0: self.call('App_Run')

    def press(self,key,ms=65,foreground=True):
        self.pin(*key,False);self.run(ms,foreground)
        self.pin(*key,True);self.run(40,foreground)

    def phase(self,ab,samples=3,foreground=True):
        self.pin(A,4,ab&2);self.pin(A,5,ab&1);self.run(samples,foreground)

    def turn(self,direction=1,detents=1,edges=2,foreground=True):
        order=(3,1,0,2)
        index=order.index((self.word(A+8)>>4 & 1)*2+(self.word(A+8)>>5 & 1))
        for _ in range(detents*edges):
            index=(index+direction)%4
            self.phase(order[index],3,foreground)
        self.run(12,foreground)

    def command(self,cmd):
        self.serial.clear()
        for char in (cmd+'\n').encode('ascii'):
            self.uc.mem_write(self.symbol['s_uart_rx_byte'],bytes([char]))
            self.call('Communication_UartRxComplete')
        self.run(10)
        return ''.join(self.serial)

    def frame(self,steer,throttle):
        self.rf.append(bytes([steer,throttle,0,0]))
        self.run(10)

    def panel(self):
        fmt='<IIBB' if self.wide_enum else '<BBBB'
        return struct.unpack(fmt,self.uc.mem_read(self.call('Panel_State'),struct.calcsize(fmt)))

    def motor(self,i=0):
        self.call('MotorControl_GetStatus',i,SCRATCH)
        fmt='<IHbBh2xii' if self.wide_enum else '<BxHbBhii'
        return struct.unpack(fmt,self.uc.mem_read(SCRATCH,struct.calcsize(fmt)))

    def mode(self):
        self.call('VehicleControl_GetStatus',SCRATCH)
        return self.uc.mem_read(SCRATCH,1)[0]


def gestures(axf):
    b=Board(axf,boot_key=EC)
    b.run(950);b.pin(*EC,True);b.run(50)
    assert b.panel()[:2]==(0,0) and not b.motor()[3]
    for _ in range(8): b.pin(*K3,False);b.run(4);b.pin(*K3,True);b.run(3)
    b.run(40);assert b.panel()[0]==0
    b.press(K3,foreground=False);b.press(K3,foreground=False);b.call('Panel_Task')
    assert b.panel()[0]==0
    b.press(K3);assert b.panel()[0]==1
    b.press(EC,900,foreground=False);b.call('Panel_Task')
    assert b.panel()[1]==1 and not b.motor(1)[3]
    b.pin(*EC,False);b.run(42);b.turn();b.pin(*EC,True);b.run(40)
    assert not b.motor(1)[3] and b.motor(1)[1]==200
    b.pin(*K1,False);b.pin(*K2,False);b.run(60)
    b.pin(*K1,True);b.pin(*K2,True);b.run(40)
    assert not b.motor(0)[3] and not b.motor(1)[3]
    b.press(K3,880);assert b.call('VehicleControl_InDirectionSetup')==1
    b.press(K1);assert b.panel()[2]==1
    b.press(EC);assert b.call('Parameters_WheelMask')==1 and not b.motor()[3]
    assert not b.call('VehicleControl_InDirectionSetup')
    b.press(K3,880);b.press(K2);b.press(K4)
    assert b.call('Parameters_WheelMask')==1
    assert all(high for _,high in b.sound_edges)
    print('PASS button bounce, held boot, two taps, overdue foreground, held rotation, chords, settings save/cancel')


def knob_and_ownership(axf):
    b=Board(axf)
    b.turn();assert b.motor()[1]==225
    b.turn(-1);assert b.motor()[1]==200
    b.phase(1);b.phase(3);b.phase(1,1);b.phase(3);b.run(10)
    assert b.motor()[1]==200
    b.phase(1);b.phase(2);b.phase(0);b.run(10)
    assert b.motor()[1]==200
    b.turn(-1,6);assert b.motor()[1]==0
    b.turn();assert b.motor()[1]==100
    b.turn(1,22);assert b.motor()[1]==500 and not b.motor()[3]
    # No stale start/toggle survives a full foreground queue.
    b.press(K1);assert b.motor()[3]
    b.turn(-1,25,foreground=False);b.call('Panel_Task')
    assert not b.motor()[3] and b.motor()[1]==500
    b.frame(0,0);b.frame(0,3);assert b.mode()==1 and b.motor()[3]
    b.turn();assert b.mode()==1 and b.panel()[1]==1
    b.press(K3);assert b.mode()==1 and b.panel()[0]==1
    b.press(K1);assert b.mode()==0 and not b.motor()[3] and not b.motor(1)[3]
    assert b.motor()[1]==500 and b.motor()[2]==1
    b.frame(0,3);assert b.mode()==0
    b.frame(0,0);b.press(K1);assert b.motor()[3]
    b.frame(0,0);assert b.mode()==0 and b.motor()[3]
    b.run(505);b.frame(0,3);assert b.mode()==0
    b.frame(0,0);b.frame(0,3);assert b.mode()==1
    assert all(high for _,high in b.sound_edges)
    print('PASS detents, inverse, jumps, duty floor/ceiling, overflow stop, read-only navigation and neutral handover')


def sound_and_fault(axf):
    boot=Board(axf,fault2=True)
    boot.run(1300);assert boot.call('FaultManager_GetLatched')==2
    boot.press(K2);assert not boot.motor(1)[3] and all(high for _,high in boot.sound_edges)
    b=Board(axf)
    b.run(1100);b.press(K1);b.press(K2)
    b.run(120);assert b.word(T2+0x34)>0 and b.word(T2+0x38)>0
    b.pin(B,3,False);b.call('App_FaultInputChanged',1<<3);b.pin(B,3,True)
    assert b.word(T2+0x34)>0 and b.word(T2+0x38)==0
    assert b.call('FaultManager_ClearMask',2)==0
    b.call('MotorControl_Task10ms');assert b.word(T2+0x38)==0
    b.run(2000)
    assert b.call('FaultManager_GetLatched')==2 and b.sound_edges[-1][1]==1
    pulses=[t for t,on in b.sound_edges if not on]
    assert len(pulses)==1 and b.sound_edges[-1][0]-pulses[0]==80
    b.press(K2);assert not b.motor(1)[3] and b.call('FaultManager_GetLatched')==0
    b.press(K2);assert b.motor(1)[3]
    assert b.command('BEEP')=='OK\r\n'
    assert b.command('BEEP')=='BUSY\r\n'
    b.run(120)
    assert b.command('BEEP?')=='BEEP MS=0 PIN=1\r\n'
    b.run(1100);assert b.call('BspBuzzer_Beep',65000)==1
    assert b.call('BspBuzzer_RemainingMs')==200
    b.call('BspBuzzer_Beep',0);assert b.call('BspBuzzer_RemainingMs')==0 and b.sound_edges[-1][1]==1
    b.run(1250);assert b.call('BspBuzzer_Beep',100)==1
    b.uc.reg_write(UC_ARM_REG_SP,0x20004e00)
    b.uc.emu_start(b.symbol['HardFault_Handler']|1,RETURN,count=300)
    assert b.sound_edges[-1][1]==1 and b.word(T2+0x34)==0 and b.word(T2+0x38)==0
    print('PASS startup silence, brief M2 trip, individual PWM inhibit, single 80 ms alarm, separate clear/start, bounded/cancellable manual sound')


def reverse_guard(axf):
    b=Board(axf)
    b.frame(0,0);b.frame(0,2);b.run(100)
    assert b.word(T2+0x34)>0
    b.call('VehicleControl_Stop')
    b.frame(0,0x12)
    b.run(80)
    assert b.word(T2+0x34)==0
    b.run(10)
    assert b.word(T2+0x34)>0 and b.motor()[4]<0
    # A natural ramp down through zero must also retain the dead time.
    b.frame(0,0);assert b.motor()[4]==0
    b.frame(0,2);b.run(80);assert b.motor()[4]==0
    b.run(10);assert b.motor()[4]>0
    print('PASS 100 ms reversing interval across both an immediate stop and a neutral command')


def encoder(axf,cpr):
    b=Board(axf)
    b.word(T3+0x24,65530);b.call('BspEncoder_Reset',0)
    b.word(T3+0x24,8);b.run(35,False);b.call('MotorControl_Task10ms')
    m=b.motor();assert m[5]==14 and m[6]==(int(14*60000/(cpr*35)) if cpr else 0)
    b.word(T3+0x24,65530);b.run(20,False);b.call('MotorControl_Task10ms')
    assert b.motor()[5:]==(0,int(-14*60000/(cpr*20)) if cpr else 0)
    b.word(T3+0x24,400);b.call('BspEncoder_Reset',0)
    b.run(5,False);b.call('MotorControl_Task10ms');assert b.motor()[5:]==(0,0)
    assert b.motor(1)[5:]==(0,0)
    print('PASS TIM counter wrap in both directions, independent channels, reset between ticks and elapsed-time RPM (CPR=%d)' % cpr)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('axf',type=Path)
    parser.add_argument('--encoder-cpr',type=int,default=0)
    args=parser.parse_args()
    gestures(args.axf);knob_and_ownership(args.axf);sound_and_fault(args.axf)
    reverse_guard(args.axf);encoder(args.axf,args.encoder_cpr)
