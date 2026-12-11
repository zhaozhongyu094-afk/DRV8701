#!/usr/bin/env python3
"""Link both real ARM applications via virtual packets and sampled ADC.

Finite directional packet loss, delay and replay exercise the protocol state
machines. An optional, explicitly assumed reply window models four short TX
opportunities while the handset has not yet returned to PRX. It is not a full
NRF timing model: auto-ACK state transitions, real CPU/SPI timing, the three-entry
radio FIFO, ADC analog accuracy and watchdog oscillation are NOT simulated.
"""
from pathlib import Path
import struct
import json
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from run_firmware_tests import Board, ROOT, A, B, C, RETURN, SCRATCH, build_switches

CP_PAUSE,CP_DRIVE,CP_STOP,CP_STATE,CP_WHEELS,CP_POWER,CP_RESULT=2,0x10,0x13,0x81,0x82,0x83,0x84
CP_STANDBY,CP_REMOTE,CP_LOCKED=1,3,6

class PacketRule:
    """Apply one bounded fault to matching application packets, in order."""
    def __init__(self,direction,kind,count,delay_ms,predicate):
        assert direction in ('up','down') and count>0
        assert delay_ms is None or delay_ms>=0
        self.direction=direction;self.kind=kind;self.remaining=count
        self.delay_ms=delay_ms;self.predicate=predicate;self.hits=[]
    def matches(self,direction,data):
        return (self.remaining and direction==self.direction and data[2]==self.kind
                and (self.predicate is None or self.predicate(data)))

class Handset(Board):
    def __init__(self,path,backup=0,flash=None):
        self.switches=build_switches(path)
        self.uc=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        self.time=0;self.rf=[];self.tx=[];self.serial=[];self.peer=None;self.link=None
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
        self.trace_watchdog()
        self.word(0x40006c04,backup)
        if flash is not None:self.uc.mem_write(0x0800f800,flash)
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
        if self.link is not None:self.ack_pending=1 if self.link('up',data) else 2
        elif self.radio and self.peer is not None:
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
class Pair:
    def __init__(self,car_phase_ms=0):
        assert 0<=car_phase_ms<10
        self.time=0;self.rules=[];self.pending=[];self.events=[];self.packet_order=0
        self.reply_window_us=0;self.remote_rx_ready_us=0;self.radio_attempts=[]
        self.car=Board(ROOT/'build/car/DRV8701_F103.elf');self.car.run(300)
        self.car.run(car_phase_ms)
        self.remote=Handset(ROOT/'build/handheld/Handheld_F103.elf')
        assert self.car.switches==self.remote.switches, 'Paired firmware configuration mismatch'
        self.remote.peer=self.car;self.remote.link=self.transmit
        self.car.hook('Nrf24_SendTelemetry',self.car_transmit)
    def car_transmit(self,ptr,length,*_):
        data=bytes(self.car.uc.mem_read(ptr,length));self.car.tx.append(data)
        self.transmit('down',data)
        return 0
    def drop_next(self,direction,kind,count=1,predicate=None):
        rule=PacketRule(direction,kind,count,None,predicate);self.rules.append(rule);return rule
    def delay_next(self,direction,kind,delay_ms,count=1,predicate=None):
        rule=PacketRule(direction,kind,count,delay_ms,predicate);self.rules.append(rule);return rule
    def deliver(self,direction,data):
        (self.car.rf if direction=='up' else self.remote.rf).append(data)
        if direction=='up':self.remote_rx_ready_us=self.time*1000+self.reply_window_us
        self.events.append((self.time,direction,'deliver',data))
    def enable_reply_window(self,recovery_us=3000):
        """Controlled assumption, not a measured hardware turnaround bound.

        After uplink acceptance the handset is assumed unavailable as PRX for
        recovery_us. A reverse burst has four possible packet starts spaced
        415us apart, with 165us airtime each (approximate 32B/2Mbps packet plus
        retry spacing). Any attempt starting after PRX recovery can succeed.
        This stands for delayed ACK/CPU service/PRX settling; the real drivers
        and their SPI errors are covered by separate driver-source tests.
        """
        assert recovery_us>=0;self.reply_window_us=recovery_us
    def inject(self,direction,data,delay_ms=0):
        """Replay an existing valid wire packet; preserve its original sequence."""
        assert direction in ('up','down') and len(data)==32 and delay_ms>=0
        self.packet_order+=1
        self.pending.append((self.time+delay_ms,self.packet_order,direction,bytes(data)))
    def transmit(self,direction,data):
        if not self.remote.radio:
            self.events.append((self.time,direction,'offline',data));return False
        for rule in self.rules:
            if rule.matches(direction,data):
                rule.remaining-=1;rule.hits.append((self.time,data))
                if rule.delay_ms is None:
                    self.events.append((self.time,direction,'drop',data));return False
                self.events.append((self.time,direction,'delay',data))
                self.inject(direction,data,rule.delay_ms);return True
        if direction=='down' and self.reply_window_us:
            for attempt in range(4):
                starts=self.time*1000+attempt*415
                available=starts>=self.remote_rx_ready_us
                self.radio_attempts.append((starts,attempt,available,data))
                if available:
                    # Quantize only delivery to the harness's 1ms scheduler.
                    delivered_ms=(starts+165+999)//1000
                    self.inject(direction,data,delivered_ms-self.time);return True
            self.events.append((self.time,direction,'early_reply_lost',data));return False
        self.deliver(direction,data);return True
    def pump(self):
        due=sorted(item for item in self.pending if item[0]<=self.time)
        self.pending=[item for item in self.pending if item[0]>self.time]
        for _,_,direction,data in due:
            if self.remote.radio:self.deliver(direction,data)
            else:self.events.append((self.time,direction,'offline',data))
    def run(self,ms):
        for _ in range(ms):
            self.time+=1;self.pump();self.remote.tick();self.car.run(1)
    def until(self,predicate,timeout_ms=2000):
        for _ in range(timeout_ms):
            if predicate():return
            self.run(1)
        assert predicate(),('paired condition timed out',self.time,self.car.status().mode,self.remote.state())
    def key(self,bit,ms=850):
        self.remote.pin(B,bit,False);self.run(ms)
        self.remote.pin(B,bit,True);self.run(60)
    def center(self):
        self.remote.adc=[2000,2050]
        self.run(300)
        assert self.car.status().mode==3 and self.remote.state()==3,('center',self.car.status().mode,self.remote.state())
        assert self.car.zero()
    def drive(self):
        self.center();self.remote.adc=[2450,3600];self.run(450)
        status=self.car.status()
        assert status.mode==3 and status.limit>=status.left>status.right>0
    def chord(self):
        for k in (1,10):self.remote.pin(B,k,False)
        self.run(1300)
        self.remote.pin(B,1,True);self.run(80)
        self.remote.pin(B,10,True);self.run(60)

def check_loss():
    pair=Pair();pair.drive()
    fault=pair.drop_next('down',CP_STATE,80)
    start=pair.time
    pair.until(lambda: pair.remote.time-pair.remote.word(pair.remote.symbol['car']+12)>=251)
    snapshot=timing_snapshot(pair)
    assert snapshot['state_age_ms']==251 and snapshot['adc_age_ms']<=75
    assert pair.car.status().age<=30 and not pair.car.zero() and not pair.car.status().locks
    snapshot.update(accepted_drive_age_ms=pair.car.status().age,left=pair.car.status().left,
                    right=pair.car.status().right,locks=pair.car.status().locks,
                    dropped_states=len(fault.hits))
    pair.remote.adc=[2000,1190];pair.run(750)
    assert pair.car.status().left<0 and pair.car.status().right<0
    assert not any(f[2]==CP_STOP for f in pair.remote.tx)
    assert all(f[2]==CP_DRIVE for t,d,a,f in pair.events if t>start and d=='up')
    print('PASS STATE only dropout: controls change sign without STOP, snapshot',json.dumps(snapshot,sort_keys=True))
    pair=Pair()
    for kind in (CP_STATE,CP_WHEELS,CP_POWER,CP_RESULT):pair.drop_next('down',kind,100)
    pair.drive();pair.run(600)
    assert not pair.car.zero() and pair.remote.word(pair.remote.symbol['car'])==0
    assert all(f[2] in (CP_DRIVE,CP_PAUSE) and f[8:12]==bytes(4) and f[16:20]==bytes(4) for f in pair.remote.tx)
    print('PASS one-way uplink from boot, no discovery or telemetry available')
    pair=Pair();pair.drive();rule=pair.drop_next('up',CP_DRIVE,60)
    age=pair.car.status().age
    pair.run(499-age)
    assert not pair.car.zero() and pair.car.status().age==499
    pair.run(1)
    assert pair.car.zero() and pair.car.status().age==500 and pair.car.status().mode==1 and not pair.car.status().locks
    rule.remaining=0;pair.run(300)
    assert pair.car.zero() and pair.car.status().mode==1
    pair.drive()
    assert not any(f[2]==CP_STOP for f in pair.remote.tx)
    print('PASS uplink interrupted: nonzero at 499 ms, zero at 500 ms, no latch or restart with deflected input, recovery after fresh center')
    pair=Pair();pair.drive();pair.remote.adc_enabled=False;pair.run(250)
    assert pair.car.zero() and pair.car.status().mode==1 and pair.remote.tx[-1][2]==CP_PAUSE
    pair.remote.adc_enabled=True;pair.run(300)
    assert pair.car.zero()
    pair.drive()
    print('PASS ADC outage pauses without fabricated center; recovery requires physical center')

def check_reboots():
    pair=Pair()
    pair.remote.adc=[2000,3600];pair.run(700)
    assert pair.car.zero() and pair.car.status().mode==1
    pair.drive()
    pair.car=Board(ROOT/'build/car/DRV8701_F103.elf')
    pair.car.hook('Nrf24_SendTelemetry',pair.car_transmit)
    pair.run(600)
    assert pair.car.zero() and pair.car.status().mode==1 and not pair.car.status().locks
    pair.drive()
    old=pair.remote.tx[-1]
    pair.remote=Handset(ROOT/'build/handheld/Handheld_F103.elf',backup=2)
    pair.remote.link=pair.transmit;pair.remote.adc=[2450,3600]
    pair.run(200)
    assert pair.car.zero() and not pair.car.status().locks
    pair.inject('up',old);pair.run(70);assert pair.car.zero()
    pair.drive();pair.remote.check_watchdog()
    print('PASS boot with deflection, car reboot, handset reboot, old packet replay, IWDG setup write order')
    pair=Pair();pair.remote.adc_enabled=False;pair.run(300)
    assert pair.car.zero() and all(f[2]==CP_PAUSE for f in pair.remote.tx)
    pair.remote.adc_enabled=True;pair.remote.adc=[2450,3600];pair.run(300)
    assert pair.car.zero()
    pair.drive()
    print('PASS no ADC samples at startup cannot release the center wait')
    pair=Pair();pair.remote.radio=False;pair.run(600)
    pair.remote.radio=True;pair.drive()
    assert {d[30] for d in pair.car.tx if d[2]==CP_POWER}=={0,1,2}
    assert all(not f[3] for f in pair.car.tx if f[2]==CP_POWER)
    assert all(not f[3] for f in pair.car.tx if f[2]==CP_WHEELS)
    assert all(pair.remote.word(pair.remote.symbol['car']+12+4*i) for i in range(5))
    print('PASS late peer, all three rail IDs delivered; invalid samples and uncalibrated RPM remain invalid')

def check_buttons():
    p=Pair();p.drive();p.key(10,65);p.key(1,850)
    assert not p.car.zero() and p.car.status().mode==3 and p.remote.state()==3
    p.key(10,850);p.run(400)
    assert p.car.zero() and p.car.status().locks&2 and p.remote.state()==6
    p.remote.adc=[2000,2050];p.run(250)
    assert p.car.status().locks&2 and p.car.zero()
    assert p.car.call('VehicleControl_RequestUnlock')==0
    p.drive()
    print('PASS page and long K1 preserve control, deliberate long K2 stays locked until local release and center')
    p=Pair();p.drive();p.remote.radio=False;p.key(10,850);p.run(1200)
    assert p.car.zero() and not p.car.status().locks and p.remote.state()!=6
    p.remote.radio=True
    p.until(lambda: p.car.status().locks & 2 and p.remote.state()==6, 600)
    assert p.car.zero()
    p.remote.adc=[2000,2050];p.run(250)
    assert p.car.status().locks & 2 and p.car.zero()
    assert p.car.call('VehicleControl_RequestUnlock')==0
    p.drive()
    print('PASS offline STOP persists through reconnection, local unlock and fresh center')
    p=Pair();p.center();p.remote.radio=False;p.chord()
    assert p.remote.state()==7 and not any(f[2]==CP_STOP for f in p.remote.tx)
    p.remote.radio=True;p.run(400);assert p.remote.state()==7 and p.car.zero()
    p.chord();p.drive()
    print('PASS offline chord enters local settings, staggered release and link changes cannot trigger STOP')

def check_steering_gain():
    p=Pair();p.center()
    p.remote.adc=[4095,2050];p.run(500)
    assert (p.car.status().left,p.car.status().right)==(180,-180)
    p.remote.adc=[2000,4095];p.run(700)
    assert (p.car.status().left,p.car.status().right)==(300,300)
    p.remote.adc=[2000,2050]
    p.until(p.car.zero,450)  # ADC filtering + radio delivery + 300 ms PWM ramp
    p.chord()
    position=3+int(p.remote.switches['APP_ENABLE_CALIBRATION_WIZARD'])
    for _ in range(position):p.key(10,65)
    p.key(1);p.key(1,65);p.key(1);p.key(1)  # enter, 60 -> 55%, apply, save
    assert p.car.zero()
    image=bytes(p.remote.uc.mem_read(0x0800f800,2048))
    assert image[34]==55
    p.remote=Handset(ROOT/'build/handheld/Handheld_F103.elf',backup=2,flash=image)
    p.remote.link=p.transmit
    p.center();p.remote.adc=[0,2050];p.run(500)
    assert (p.car.status().left,p.car.status().right)==(-165,165)
    print('PASS steering: 60% right pivot, 100% straight throttle, menu-save/reboot and 55% left pivot')

def check_offline_calibration():
    p=Pair()
    if not p.remote.switches['APP_ENABLE_CALIBRATION_WIZARD']:return
    p.remote.radio=False;p.remote.adc=[2000,2050];p.run(310)
    p.chord();p.key(1);assert p.remote.state()==8
    p.key(1)  # begin recording, no car available
    for index,axes in enumerate([[2000,2050],[2000,3800],[2000,280],[200,2050],[3800,2050],[2000,2050]]):
        p.remote.adc=axes;p.key(1)
        assert p.remote.uc.mem_read(p.remote.symbol['cal_step'],1)[0]==index+2
    p.key(1);p.key(1)
    assert not any(f[2]==CP_STOP for f in p.remote.tx)
    saved=bytes(p.remote.uc.mem_read(0x0800f800,2048))
    assert saved[:4]==b'HSP2' and saved[33]==1
    after=Handset(ROOT/'build/handheld/Handheld_F103.elf',flash=saved)
    ptr=after.call('HandsetParameters_Get')
    axes=struct.unpack('<6H',after.uc.mem_read(ptr,12))
    assert axes==(200,280,2000,2050,3800,3800),axes
    assert after.uc.mem_read(ptr+21,1)[0]==1
    print('PASS actual offline button/ADC calibration, Flash halfword program model and restored HSP2 after reboot')

def check_remote_limit():
    p=Pair();p.center();p.chord()
    assert p.car.status().mode==1 and p.remote.state()==7
    for _ in range(2+int(p.remote.switches['APP_ENABLE_CALIBRATION_WIZARD'])):p.key(10,65)
    p.key(1);p.key(10,65)
    lost=p.drop_next('down',CP_RESULT)
    p.key(1);p.run(350)
    assert lost.hits and p.car.status().limit==325 and p.car.zero()
    p.key(1);p.run(250)
    assert any(f[2]==0x15 for f in p.remote.tx)
    saved=bytes(p.car.uc.mem_read(0x0800f800,2048))
    assert Board(ROOT/'build/car/DRV8701_F103.elf',flash=saved).status().limit==325
    p.chord();p.drive()
    print('PASS RC LIMIT 30.0 to 32.5 percent, dropped RESULT, idempotent retry, save and reload')
    p=Pair();p.center();p.chord()
    for _ in range(2+int(p.remote.switches['APP_ENABLE_CALIBRATION_WIZARD'])):p.key(10,65)
    p.key(1);p.key(10,65)
    lost=p.drop_next('down',CP_RESULT,20);p.key(1);p.run(1200)
    assert len(lost.hits)>1 and p.car.zero() and not p.car.status().locks
    assert not any(f[2] in (CP_STOP,0x15) for f in p.remote.tx)
    p.chord();p.drive()
    print('PASS unconfirmed configuration times out without STOP, unintended save or a driving lock')

def timing_snapshot(pair):
    pair.remote.call('Rocker_Get',SCRATCH)
    sample=pair.remote.uc.mem_read(SCRATCH,20)
    return {'phase_car_tick':pair.car.time%10,'remote_tick':pair.remote.time,
            'state_age_ms':pair.remote.time-pair.remote.word(pair.remote.symbol['car']+12),
            'adc_age_ms':struct.unpack_from('<H',sample,4)[0],
            'handset_state':pair.remote.state(),'car_mode':pair.car.status().mode,
            'ack_ok':pair.remote.uc.mem_read(pair.remote.symbol['ack_sum'],1)[0],
            'ack_count':pair.remote.uc.mem_read(pair.remote.symbol['ack_count'],1)[0],
            'lost_state_replies':sum(action=='early_reply_lost' and frame[2]==CP_STATE
                                    for _,_,action,frame in pair.events)}


def reply_timing_checks():
    # Fixed, explicitly assumed PRX-recovery window. Sweep every integer phase
    # of the car's 10ms task against the handset's 20ms sends. Sub-ms phase,
    # RF auto-ACK state transitions and CPU-cycle timing remain bench/driver work.
    worst_state_age=0
    for phase in range(10):
        pair=Pair(car_phase_ms=phase);pair.center();pair.enable_reply_window()
        for _ in range(700):
            pair.run(1)
            age=pair.remote.time-pair.remote.word(pair.remote.symbol['car']+12)
            worst_state_age=max(worst_state_age,age)
            assert pair.remote.state()==3,('assumed reply-window failure',phase,timing_snapshot(pair))
        assert pair.car.status().mode==CP_REMOTE and pair.car.status().locks==0
        assert pair.radio_attempts and not any(action=='early_reply_lost' for _,_,action,_ in pair.events)
        assert max(attempt for _,attempt,_,_ in pair.radio_attempts)<=3
        if phase==3:
            lost=pair.drop_next('up',CP_STOP)
            pair.key(10,850);pair.run(500)
            assert len(lost.hits)==1 and pair.car.zero() and pair.car.status().locks&2
            assert pair.remote.state()==6
    assert worst_state_age<=250
    print(f'PASS paired ARM ELFs: assumed 3ms PRX recovery / four 165us attempts at 415us spacing, all ten task phases; max STATE age {worst_state_age}ms; STOP retry still confirms')


def reply_queue_checks():
    # These execute the real communication service from the ELF while the radio
    # submission stub returns selected HAL statuses. They test queue semantics,
    # independently of the approximate over-air window above.
    board=Board(ROOT/'build/car/DRV8701_F103.elf');board.commission()
    attempts=[];accepted=[];returns=[]
    def submit(ptr,length,*_):
        frame=bytes(board.uc.mem_read(ptr,length));result=returns.pop(0) if returns else 0
        attempts.append((board.time,result,frame))
        if result==0:accepted.append((board.time,frame));board.tx.append(frame)
        return result
    board.hook('Nrf24_SendTelemetry',submit)
    board.run(35);assert not attempts, 'No unsolicited reverse TX before a request'
    # Direct task invocation fixes the queue point exactly; ordinary paired
    # scenarios above still use the real 10ms task schedule.
    def receive(kind,seq,payload=b'',**kwargs):
        board.rf.append(board.packet(kind,seq,payload,**kwargs))
        board.call('Communication_Task10ms')
        return board.time
    queued=receive(2,0)
    assert not attempts
    board.run(1);assert not attempts, 'Reply must remain in PRX for the full two HAL ticks'
    board.run(1);assert len(accepted)==1 and accepted[-1][0]-queued>=2 and accepted[-1][1][2]==CP_STATE
    board.run(20);assert len(accepted)==1 and len(attempts)==1, 'No periodic unsolicited telemetry'

    returns.extend([2,1,0]) # HAL_BUSY, HAL_ERROR, then accepted locally.
    start=len(attempts);sent=len(accepted);queued=receive(2,1,b'\x00')
    board.run(4)
    tried=attempts[start:]
    assert [result for _,result,_ in tried]==[2,1,0]
    assert all(tick-queued>=2 for tick,_,_ in tried)
    assert len({frame for _,_,frame in tried})==1 and len(accepted)==sent+1
    assert accepted[-1][1][2]==CP_WHEELS

    # A busy transmitter cannot keep a stale snapshot queued indefinitely.
    returns.extend([2]*20);start=len(attempts);sent=len(accepted);queued=receive(2,2,b'\x00')
    board.run(30);tried=attempts[start:]
    assert tried and all(2<=tick-queued<10 and result==2 for tick,result,_ in tried)
    assert len(accepted)==sent
    count=len(attempts);board.run(20);assert len(attempts)==count
    returns.clear()

    # STOP replaces ordinary queued telemetry; later PAUSEs cannot displace the
    # pending STOP result. No motor command is needed to verify this priority.
    receive(2,3,b'\x00');receive(CP_STOP,8,b'\x01');receive(2,4,b'\x00')
    queued=board.time;sent=len(accepted);board.run(2)
    assert len(accepted)==sent+1 and accepted[-1][0]-queued>=2
    assert accepted[-1][1][2]==CP_RESULT and accepted[-1][1][20:22]==b'\x13\x00'
    assert board.status().locks&2 and board.zero()

    # A new peer must not receive an old peer's queued result, even when the old
    # result has higher priority than regular telemetry.
    receive(CP_STOP,9,b'\x01');sent=len(accepted)
    queued=receive(2,1,boot=124);board.run(2)
    assert len(accepted)==sent+1 and accepted[-1][0]-queued>=2
    assert accepted[-1][1][2]==CP_STATE and struct.unpack_from('<I',accepted[-1][1],8)[0]==124
    board.run(25);assert len(accepted)==sent+1
    print('PASS ARM ELF reply queue: two-tick guard, request-only TX, BUSY/error retention, 10ms stale expiry, STOP priority and peer isolation')

    # A due ordinary reply must not start PTX before this receive batch checks
    # for STOP. Unlike the general virtual-link stub, a successful submission
    # here really makes Nrf24_Busy true until a later driver service completes.
    board=Board(ROOT/'build/car/DRV8701_F103.elf');board.commission()
    board.send(2,0)
    busy=[False];submitted=[]
    board.hook('Nrf24_Busy',lambda *_:int(busy[0]))
    def start_tx(ptr,length,*_):
        submitted.append(bytes(board.uc.mem_read(ptr,length)));busy[0]=True
        return 0
    board.hook('Nrf24_SendTelemetry',start_tx)
    board.rf.append(board.packet(2,1,b'\x00'))
    board.call('Communication_Task10ms')
    assert not submitted and not busy[0]
    board.run(2,foreground=False) # Queue age is eligible; no foreground Poll yet.
    board.rf.append(board.packet(CP_STOP,10,b'\x01'))
    board.call('Communication_Task10ms')
    assert board.status().locks&2 and board.zero(), \
        ('due ordinary reply delayed queued STOP',board.status().mode,board.status().locks,
         [frame[2] for frame in submitted],busy[0],len(board.rf))
    assert not submitted, 'Drain and prioritize the RX batch before starting any queued TX'
    board.run(2)
    assert len(submitted)==1 and busy[0]
    assert submitted[0][2]==CP_RESULT and submitted[0][20:22]==b'\x13\x00'
    print('PASS ARM ELF reply queue: due ordinary reply cannot enter PTX ahead of a STOP already in the RX FIFO')


def main():
    check_loss()
    check_reboots()
    check_buttons()
    check_steering_gain()
    check_offline_calibration()
    check_remote_limit()
    reply_queue_checks()
    reply_timing_checks()
    print('PASS paired virtual link regression; not an RF measurement.')

if __name__=='__main__':main()
