#!/usr/bin/env python3
"""Evaluate the pinned Vosk C ABI with a fixed command grammar and unknown branch."""
import argparse
import csv
from pathlib import Path
import resource
import time

from hri_audio import COMMANDS, vosk_decoder




def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('library',type=Path)
    cli.add_argument('model',type=Path)
    args=cli.parse_args()
    with (args.folder/'recognition.csv').open() as f:
        rows=list(csv.DictReader(f))
    start=time.monotonic()
    engine,close=vosk_decoder(args.library,args.model)
    init=time.monotonic()-start
    cpu=time.process_time()
    for row in rows:
        begin=time.monotonic()
        text,score=engine(args.folder/row['file'])
        row.update(vosk_text=text,vosk_score=score,vosk_decision=text if text in COMMANDS and score>=.65 else 'unknown',
                   vosk_decode_s=time.monotonic()-begin)
    close()
    with (args.folder/'vosk-comparison.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.folder/'vosk-resources.txt').write_text('model_init_s={}\ndecode_process_cpu_s={}\npeak_rss_kib={}\n'.format(
        init,time.process_time()-cpu,resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))


if __name__=='__main__':
    main()
