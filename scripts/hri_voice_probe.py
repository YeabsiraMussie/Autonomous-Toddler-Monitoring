#!/usr/bin/env python3
"""Measure offline WAV generation by two Bionic engines."""
import argparse
import csv
import math
from pathlib import Path
import resource
import struct
import subprocess
import time
import wave

from hri_audio import PREFIX, synthesize


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('output',type=Path)
    args=cli.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    phrases={'greeting':'Hello! It is nice to see you.',
             'warning':"Let's pause here. A grown-up can help.",
             'quiet':'Okay. I will be quiet.'}
    rows=[]
    for engine in ('espeak-ng','flite'):
        for key,text in phrases.items():
            target=args.output/(engine+'-'+key+'.wav')
            baseline=resource.getrusage(resource.RUSAGE_CHILDREN)
            now=time.monotonic()
            if engine=='espeak-ng':
                synthesize(text,target)
            else:
                subprocess.run([str(PREFIX/'bin/flite'),'-voice','slt','-t',text,'-o',str(target)],
                               check=True,timeout=6)
            elapsed=time.monotonic()-now
            cpu=resource.getrusage(resource.RUSAGE_CHILDREN)
            with wave.open(str(target),'rb') as f:
                rate=f.getframerate()
                count=f.getnframes()
                raw=struct.unpack('<{}h'.format(count),f.readframes(count))
            rms=math.sqrt(sum(v*v for v in raw)/len(raw))
            rows.append(dict(file=target.name,engine=engine,message=key,generate_wall_s=elapsed,
                child_cpu_s=cpu.ru_utime+cpu.ru_stime-baseline.ru_utime-baseline.ru_stime,
                rate_hz=rate,frames=count,duration_s=count/rate,rms=rms,peak=max(map(abs,raw))))
    with (args.output/'waveforms.csv').open('w') as out:
        writer=csv.DictWriter(out,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__=='__main__':
    main()
