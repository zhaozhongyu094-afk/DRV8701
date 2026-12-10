#!/usr/bin/env python3
"""Reproducible packet faults in the two linked ARM applications, not RF statistics."""
from collections import Counter
import json
import random
from run_paired_firmware_tests import Pair, CP_STOP, CP_DRIVE, CP_REMOTE, CP_STANDBY


def trial(seed,phase):
    rng=random.Random(seed)
    p=Pair(phase)
    p.drive()
    start=p.time
    stats=Counter()
    original=p.transmit

    def distort(direction,wire):
        # Independent loss plus two specified bursts. Duplicate and delayed
        # packets retain their on-wire sequence. No controls are synthesized.
        t=p.time-start
        blackout=(direction=='down' and 1200<=t<2600) or (direction=='up' and 3850<=t<3990)
        fault=rng.randrange(100)
        if blackout or fault<(12 if direction=='up' else 20):
            stats[direction+'_drop']+=1
            return False
        if fault<30:
            stats[direction+'_delay']+=1
            p.inject(direction,wire,rng.randint(28,73))
            return True
        if fault<41:
            stats[direction+'_duplicate']+=1
            p.inject(direction,wire,rng.randint(38,75))
        return original(direction,wire)

    p.transmit=p.remote.link=distort
    index=p.car.symbol['s_control_seq']
    previous=p.car.word(index)
    largest_age=0
    for step in range(600):
        if step%100==0:
            p.remote.adc=[2350 if step//100%2 else 1750,3500]
        p.run(10)
        status=p.car.status()
        seq=p.car.word(index)
        assert 0<=((seq-previous)&0xffffffff)<0x80000000, (seed,step,previous,seq)
        previous=seq
        largest_age=max(largest_age,status.age)
        assert status.mode==CP_REMOTE and not status.locks and status.age<500
        assert 0<status.left<=status.limit<=300 and 0<status.right<=status.limit
        if step%100==79:
            assert (status.left>status.right)==bool(step//100%2)
        if step==249:
            assert p.remote.time-p.remote.word(p.remote.symbol['car']+12)>1000
    assert all(stats[way+'_'+fault] for way in ('up','down') for fault in ('drop','duplicate','delay'))
    # Drain pending packets. Establish a fresh live sample before a measured
    # total uplink loss, then restore radio with the joystick still displaced.
    p.transmit=p.remote.link=original
    p.run(120)
    assert not p.pending and p.car.status().age<30
    loss=p.drop_next('up',CP_DRIVE,50)
    p.run(499-p.car.status().age)
    assert p.car.status().age==499 and not p.car.zero()
    p.run(1)
    assert p.car.status().age==500 and p.car.zero() and p.car.status().mode==CP_STANDBY
    loss.remaining=0
    p.run(320)
    assert p.car.zero() and p.car.status().mode==CP_STANDBY and not p.car.status().locks
    p.drive()
    assert all(w[2]!=CP_STOP for w in p.remote.tx)
    print('PASS seeded application packet faults',json.dumps(dict(seed=seed,phase_ms=phase,
          impaired_ms=6000,peak_drive_age_ms=largest_age,stops=0,**stats),sort_keys=True))


if __name__=='__main__':
    for args in [(8701,0),(103,5),(2464,9)]:
        trial(*args)
    print('PASS three 500 ms uplink cutoffs and fresh-center recoveries. Times and RF are simulated.')
