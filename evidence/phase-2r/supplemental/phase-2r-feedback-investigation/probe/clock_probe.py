#!/usr/bin/env python3
"""Read guest realtime, monotonic, and raw-monotonic clocks without setting them."""
import datetime
import json
import time

def read():
    return (time.monotonic(),time.time(),time.clock_gettime(time.CLOCK_MONOTONIC_RAW))
def log(kind,now,**fields):
    print(json.dumps(dict(kind=kind,monotonic=now[0],realtime=now[1],raw=now[2],
                          utc=datetime.datetime.utcfromtimestamp(now[1]).isoformat(),
                          **fields)),flush=True)

last=read()
start=last[0]
next_report=start
log('start',last)
while last[0]-start < 126:
    time.sleep(.02)
    now=read()
    md,rt,raw=(a-b for a,b in zip(now,last))
    if abs(rt-md)>.025 or abs(raw-md)>.025 or md>.15:
        log('anomaly',now,monotonic_delta=md,realtime_delta=rt,raw_delta=raw,
            realtime_minus_monotonic_delta=rt-md)
    if now[0]>=next_report:
        log('sample',now)
        next_report=now[0]+5
    last=now
log('end',last)
