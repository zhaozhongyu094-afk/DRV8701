#!/usr/bin/env python3
"""Link both real ARM applications via virtual NRF packets and sampled ADC.

No RF electrical timing, ADC analog accuracy or watchdog oscillation is modeled.
"""
from pathlib import Path
import struct
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from run_firmware_tests import Board, ROOT, A, B, C, RETURN, SCRATCH, build_switches

class Handset(Board):
    def __init__(self,path):
        self.switches=build_switches(path)
        self.uc=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        self.time=0;self.rf=[];self.tx=[];self.serial=[];self.peer=None
        self.adc=[2048,2048];self.pending_adc=None;self.ack_pending=0;self.radio=True
        self.adc_enabled=True
        for addr,size in [(0x08000000,0x10000),(0x20000000,0x5000),(0x40000000,0x24000),
                          (0x1ffff000,0x1000),(0xe000e000,0x1000),(RETURN,0x1000)]:self.uc.mem_map(addr,size)
        self.uc.mem_write(0x08000000,b'\xff'*65536)
        with path.open('rb') as stream:
            elf=ELFFile(stream)
            self.symbol={s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols() if s.name}
            for s in elf.iter_sections():
                if s['sh_type']=='SHT_PROGBITS' and s['sh_flags']&2 and s['sh_addr']:
                    self.uc.mem_write(s['sh_addr'],s.data())
        for port in (A,B,C):self.word(port+8,0xffff);self.word(port+12,0xffff)
        self.word(0x40021024,2)
        for n in ('HAL_ADCEx_Calibration_Start','HAL_ADC_Stop_DMA','NRF24L01_Busy',
                  'NRF24L01_FlushTx','OLED_UpdateArea','Dashboard_Draw',
                  'HAL_FLASH_Unlock','HAL_FLASH_Lock'):
            self.hook(n,lambda *_:0)
        self.hook('HAL_ADC_Start_DMA',self.adc_start)
        self.hook('NRF24L01_Send',self.send_rf)
        self.hook('NRF24L01_ServiceTx',self.service_tx)
        self.hook('NRF24L01_Receive',self.receive_rf)
        self.hook('NRF24L01_FlushRx',self.flush)
        self.hook('HAL_FLASHEx_Erase',self.erase)
        self.hook('HAL_FLASH_Program',self.program)
        self.call('Key_Init');self.call('Handset_Init')
    def adc_start(self,adc,ptr,length,_):
        assert length==2
        if self.adc_enabled:self.pending_adc=(adc,ptr)
        return 0
    def send_rf(self,*_):
        data=bytes(self.uc.mem_read(self.symbol['NRF24L01_TxPacket'],32));self.tx.append(data)
        if self.radio and self.peer is not None:
            self.peer.rf.append(data);self.ack_pending=1
        else:self.ack_pending=2
        return 1
    def service_tx(self,*_):
        value=self.ack_pending;self.ack_pending=0;return value
    def receive_rf(self,*_):
        if not self.rf:return 0
        data=self.rf.pop(0);self.uc.mem_write(self.symbol['NRF24L01_RxPacket'],data);return 1
    def state(self):return self.uc.mem_read(self.symbol['state'],1)[0]
    def tick(self):
        self.time=(self.time+1)&0xffffffff;self.word(self.symbol['uwTick'],self.time)
        self.call('Key_Service1ms')
        self.call('Handset_Task')
        if self.pending_adc:
            adc,ptr=self.pending_adc;self.pending_adc=None
            self.uc.mem_write(ptr,struct.pack('<HH',*self.adc));self.call('HAL_ADC_ConvCpltCallback',adc)
    def calibrated_fixture(self):
        # Known valid saved-calibration fixture; no physical calibration is implied.
        data=struct.pack('<8HBBbbBB',0,0,2048,2048,4095,4095,40,40,1,0,1,1,0,1)
        self.uc.mem_write(SCRATCH,data)
        assert self.call('HandsetParameters_Apply',SCRATCH)==1

class Pair:
    def __init__(self):
        self.car=Board(ROOT/'build/car/DRV8701_F103.elf');self.car.commission()
        self.remote=Handset(ROOT/'build/handheld/Handheld_F103.elf')
        assert self.car.switches==self.remote.switches, 'Paired firmware configuration mismatch'
        self.remote.peer=self.car
        self.car.hook('Nrf24_SendTelemetry',self.car_transmit)
    def car_transmit(self,ptr,length,*_):
        data=bytes(self.car.uc.mem_read(ptr,length));self.car.tx.append(data)
        if self.remote.radio:self.remote.rf.append(data)
        return 0
    def run(self,ms):
        for _ in range(ms):self.remote.tick();self.car.run(1)
    def key(self,bit,ms=850):
        self.remote.pin(B,bit,False);self.run(ms)
        self.remote.pin(B,bit,True);self.run(60)
    def arm(self):
        if self.remote.switches['APP_REQUIRE_STICK_CALIBRATION']:
            self.remote.calibrated_fixture()
        if self.remote.switches['APP_AUTO_ARM_ON_POWERUP']:
            self.run(1500)
        else:
            self.run(600)
            assert self.remote.state()==1,('standby',self.remote.state())
            self.key(1);self.run(500)
        assert self.car.status().mode==3 and self.remote.state()==3,('arm',self.car.status().mode,self.remote.state())
        assert self.car.zero()
    def drive(self):
        self.arm();self.remote.adc=[2450,3600];self.run(700)
        status=self.car.status()
        assert status.mode==3 and status.left>0 and status.right>0
        assert abs(status.left)<=300 and abs(status.right)<=300


def main():
    pair=Pair()
    quick_automatic=(pair.remote.switches['APP_AUTO_ARM_ON_POWERUP'] and
                     not pair.remote.switches['APP_REQUIRE_STICK_CALIBRATION'] and
                     not pair.car.switches['APP_REQUIRE_WHEEL_CALIBRATION'])
    if pair.remote.switches['APP_AUTO_ARM_ON_POWERUP']:
        pair.arm()
        ptr=pair.remote.call('HandsetParameters_Get')
        expected_cal=1 if pair.remote.switches['APP_REQUIRE_STICK_CALIBRATION'] else 0
        assert pair.remote.uc.mem_read(ptr+21,1)[0]==expected_cal
        if not pair.car.switches['APP_ENABLE_CALIBRATION_WIZARD']:
            assert not pair.car.status().verified
        assert pair.car.zero()
        print('PASS paired ARM ELFs: automatic initial ARM under configured calibration policy, honest flags and no boot motion')
    else:
        pair.run(500)
        assert pair.remote.state()==1 and pair.car.zero()
        if pair.remote.switches['APP_REQUIRE_STICK_CALIBRATION']:
            pair.key(1);assert pair.car.status().mode==1 and pair.car.zero()
        pair.arm()
        print('PASS paired ARM ELFs: explicit ARM under configured calibration policy')
    pair.remote.adc=[2450,3600];pair.run(700)
    assert pair.car.status().left>pair.car.status().right>0
    pair.key(10,65) # normal page navigation must not affect control ownership
    assert pair.remote.state()==3 and pair.car.status().mode==3
    pair.key(10,850);pair.run(500)
    assert pair.car.zero() and pair.car.status().locks&2 and pair.remote.state()==6
    assert pair.remote.uc.mem_read(pair.remote.symbol['stop_confirmed'],1)[0]==1
    print('PASS paired ARM ELFs: continuous ADC -> differential outputs, page navigation, long K2 STOP with matching RESULT + zero/lock snapshots')
    if pair.remote.switches['APP_AUTO_ARM_ON_POWERUP']:
        pair.remote.adc=[2048,2048];pair.run(600)
        assert pair.car.call('VehicleControl_RequestUnlock')==0
        pair.run(1200)
        assert pair.car.zero() and pair.car.status().mode==1 and pair.remote.state()==1
        print('PASS paired ARM ELFs: STOP then local unlock does not reuse the one-time automatic ARM')
    pair=Pair();pair.drive();pair.remote.adc_enabled=False;pair.run(800)
    assert pair.car.zero() and pair.car.status().mode==6 and pair.remote.state() in (5,6)
    print('PASS paired ARM ELFs: stalled ADC acquisition inhibits remote driving and stops the car')
    pair=Pair();pair.drive();pair.remote.radio=False;pair.run(1100)
    assert pair.car.zero() and pair.car.status().locks&8 and pair.remote.state()==5
    assert not pair.remote.uc.mem_read(pair.remote.symbol['stop_confirmed'],1)[0]
    pair.remote.radio=True;pair.run(1200)
    assert pair.car.zero() and pair.car.status().mode==6
    assert pair.remote.state() in (5,6)
    print('PASS paired ARM ELFs: disconnected STOP remains unconfirmed; car expires driving; reconnect never resumes motion')
    if quick_automatic:
        pair=Pair();pair.remote.adc=[2048,3600];pair.run(1800)
        assert pair.car.zero() and pair.car.status().mode==1
        assert not any(frame[2]==0x11 for frame in pair.remote.tx)
        pair.remote.adc=[2048,2048];pair.run(1500)
        assert pair.car.status().mode==3 and pair.remote.state()==3 and pair.car.zero()
        print('PASS paired ARM ELFs: deflected power-up cannot ARM; returning to neutral permits initial startup')
        pair=Pair();pair.remote.adc_enabled=False;pair.run(1800)
        assert pair.car.zero() and pair.car.status().mode==1
        assert not any(frame[2]==0x11 for frame in pair.remote.tx)
        print('PASS paired ARM ELFs: missing initial ADC samples cannot trigger automatic ARM')
        pair=Pair();pair.remote.pin(B,10,False);pair.run(1100)
        pair.remote.pin(B,10,True);pair.run(1000)
        assert pair.car.zero() and pair.car.status().mode==6
        assert not any(frame[2]==0x11 for frame in pair.remote.tx)
        print('PASS paired ARM ELFs: STOP held through initial connection prevents automatic ARM')
        pair=Pair();pair.arm();pair.key(1);pair.run(1300)
        assert pair.car.zero() and pair.car.status().mode==1 and pair.remote.state()==1
        pair.key(1);pair.run(500)
        assert pair.car.status().mode==3 and pair.remote.state()==3 and pair.car.zero()
        print('PASS paired ARM ELFs: manual DISARM stays disarmed; explicit K1 can re-arm later')
    print('All paired virtual-link checks passed; real RF/ADC/electrical timing remain bench tests.')

if __name__=='__main__':main()
