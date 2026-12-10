#!/usr/bin/env python3
"""Optional longer virtual-transport regression. Wall clock and RF are not modeled."""
from hashlib import sha256
import json
from run_paired_firmware_tests import Pair, Handset, Board, ROOT, CP_STOP, CP_DRIVE, CP_STATE

def hashes():
    return {d:sha256((ROOT/'build'/d/(n+'.hex')).read_bytes()).hexdigest()
            for d,n in [('car','DRV8701_F103'),('handheld','Handheld_F103')]}

def main():
    before=hashes()
    p=Pair();p.center()
    t0=p.time
    p.events.clear()
    for second in range(300):
        p.remote.adc=[2350 if second%2 else 1750,3500]
        p.run(1000)
        s=p.car.status()
        assert not s.locks and s.mode==3 and s.age<=30
        assert s.left>0 and s.right>0 and (s.left>s.right)==bool(second%2)
        if second%60==59: print(f'PASS {second+1} s virtual control and telemetry',flush=True)
    frames=[d for t,way,how,d in p.events if way=='up' and how=='deliver']
    replies=[d for t,way,how,d in p.events if way=='down' and how=='deliver']
    assert not any(d[2]==CP_STOP for d in frames)
    assert all(d[2]==CP_DRIVE for d in frames) and len(frames)==15000
    assert sum(d[2]==CP_STATE for d in replies)>=7499
    print(json.dumps(dict(simulated_ms=p.time-t0,drive=len(frames),replies=len(replies),
                          state=sum(d[2]==CP_STATE for d in replies),stops=0,hex_sha256=before)))
    for i in range(5):
        p=Pair(i);p.drive()
        q=Pair(9-i);q.remote.radio=False;q.run(500+i*37)
        q.car=Board(ROOT/'build/car/DRV8701_F103.elf')
        q.car.hook('Nrf24_SendTelemetry',q.car_transmit)
        q.remote.radio=True;q.drive()
        p.car=Board(ROOT/'build/car/DRV8701_F103.elf')
        p.car.hook('Nrf24_SendTelemetry',p.car_transmit)
        p.run(620);assert p.car.zero() and not p.car.status().locks
        p.drive()
        p.remote=Handset(ROOT/'build/handheld/Handheld_F103.elf',backup=i+2)
        p.remote.link=p.transmit;p.remote.adc=[2450,3600]
        p.run(620);assert p.car.zero() and not p.car.status().locks
        p.drive()
    assert before==hashes(), 'firmware changed during this run'
    print('PASS 5 virtual trials each: car first, handset first, car reboot, handset reboot')
    print('Radio transport, elapsed milliseconds, ADC and GPIO are simulated. No hardware timings measured.')

if __name__=='__main__':main()
