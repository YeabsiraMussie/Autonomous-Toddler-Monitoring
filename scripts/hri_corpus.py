#!/usr/bin/env python3
"""Generate and score labelled synthetic, held-out PCM16 fixtures."""
import argparse
import csv
from math import gcd
from pathlib import Path
import resource
import subprocess
import time
import wave

import numpy as np
from scipy.signal import resample_poly

from hri_audio import Decoder, PREFIX, synthesize


COMMANDS=('hello','stop','be quiet','sing a song','thank you','repeat')
UNKNOWN=('the kettle is blue','open the window please','a small bird is nearby','we can go outside')
CONTEXT=('do not stop','say hello to your friend','the sign says be quiet',
         'we can sing a song tomorrow','they will thank you later','the words repeat in this story')


def convert(source,destination,pace,snr,seed):
    with wave.open(str(source),'rb') as f:
        rate=round(f.getframerate()*pace)
        x=np.frombuffer(f.readframes(f.getnframes()),'<i2').astype(float)
    d=gcd(rate,16000)
    x=resample_poly(x,16000//d,rate//d)
    x=np.pad(x,(3200,4500))
    if snr is not None:
        noise=np.random.RandomState(seed).normal(size=len(x))
        x+=noise*np.sqrt(np.mean(x*x))/(10**(snr/20))
    with wave.open(str(destination),'wb') as f:
        f.setparams((1,2,16000,0,'NONE',''))
        f.writeframes(np.clip(x,-32768,32767).astype('<i2').tobytes())


def create(folder,challenge=False):
    folder.mkdir(parents=True,exist_ok=True)
    variants=[('flite','rms',1.,None),('flite','slt',.87,None),('flite','awb',1.12,12),
              ('espeak','en-us+m2',1.,None)]
    phrases=CONTEXT if challenge else COMMANDS+UNKNOWN
    rows=[]
    for j,(engine,voice,rate,snr) in enumerate(variants):
        for i,text in enumerate(phrases):
            source=folder/'generation.wav'
            if engine=='flite':
                subprocess.run([str(PREFIX/'bin/flite'),'-voice',voice,'-t',text,'-o',str(source)],
                               check=True,timeout=5)
            else:
                synthesize(text,source,162,85,voice)
            path=folder/('v{}-{:02d}.wav'.format(j,i))
            convert(source,path,rate,snr,seed=j*100+i)
            rows.append(dict(file=path.name,label=text,expected=text if not challenge and i<len(COMMANDS) else 'unknown',
                             engine=engine,voice=voice,synthetic=True,relative_pace=rate,snr_db=snr))
    source.unlink()
    return rows


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('--challenge',action='store_true')
    args=cli.parse_args()
    rows=create(args.folder,args.challenge)
    start=time.monotonic()
    decoder=Decoder()
    init=time.monotonic()-start
    start_cpu=time.process_time()
    for row in rows:
        begin=time.monotonic()
        text,confidence=decoder.decode(args.folder/row['file'])
        accepted=text in COMMANDS and confidence>=.02
        row.update(decoded=text,confidence=confidence,decision=text if accepted else 'unknown',
                   decode_s=time.monotonic()-begin)
    decoder.close()
    with (args.folder/'recognition.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.folder/'resources.txt').write_text('decoder_init_s={}\ndecode_process_cpu_s={}\npeak_rss_kib={}\n'.format(
        init,time.process_time()-start_cpu,resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))


if __name__=='__main__':
    main()
