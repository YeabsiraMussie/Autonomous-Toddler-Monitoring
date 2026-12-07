#!/usr/bin/env python3
"""Convert archived HRI JSONL to measured CSV comparisons and plots."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import statistics

from evaluate_qualification import graph


def csv_rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def write(path, rows):
    if rows:
        columns=list(dict.fromkeys(k for row in rows for k in row))
        with path.open('w') as f:
            out=csv.DictWriter(f,fieldnames=columns)
            out.writeheader()
            out.writerows(rows)


def recognition(folder,alternate):
    rows=csv_rows(folder/('vosk-comparison.csv' if alternate else 'recognition.csv'))
    decision='vosk_decision' if alternate else 'decision'
    timing='vosk_decode_s' if alternate else 'decode_s'
    summary={}
    for voice in sorted({r['voice'] for r in rows})+['all']:
        subset=[r for r in rows if voice=='all' or r['voice']==voice]
        known=[r for r in subset if r['expected']!='unknown']
        unknown=[r for r in subset if r['expected']=='unknown']
        latency=sorted(float(r[timing]) for r in subset)
        summary[voice]=dict(known=len(known),correct=sum(r['expected']==r[decision] for r in known),
            unknown=len(unknown),unknown_rejected=sum(r[decision]=='unknown' for r in unknown),
            false_activations=sum(r[decision]!='unknown' for r in unknown),
            false_stop_or_quiet=sum(r[decision] in ('stop','be quiet') for r in unknown),
            median_s=statistics.median(latency),p95_s=latency[math.ceil(len(latency)*.95)-1])
    return summary


def audio(folder,records):
    requests={r['data']['id']:r['data'] for r in records if r['topic']=='request'}
    first={}
    for row in records:
        d=row['data']
        if row['topic']=='caregiver':
            first.setdefault(d['id'],d)
    playback=[r['data'] for r in records if r['topic']=='playback']
    starts=[r for r in playback if r['outcome']=='started']
    rows=[]
    for d in starts:
        request=requests.get(d['id'],{})
        end=next((r for r in playback if r['id']==d['id'] and r['outcome'] not in ('queued','started')),None)
        rows.append(dict(id=d['id'],event_id=d['event_id'],response_key=request.get('response_key',''),
                         wav=d['wav_path'],generation_s=d['generation_s'],duration_s=d['duration_s'],
                         request_to_start_s=d['header']['stamp']-request['header']['stamp'] if request else None,
                         event_to_start_s=d['header']['stamp']-first[d['event_id']]['event_stamp']
                         if d['event_id'] in first else None,
                         terminal=end['outcome'] if end else 'unconfirmed'))
    write(folder/'playback-metrics.csv',rows)
    intents=[r['data'] for r in records if r['topic']=='intent']
    write(folder/'intent-metrics.csv',intents)
    caregiver=[dict(id=r['id'],kind=r['event_type'],event_stamp=r['event_stamp'],
                    latency_s=r['header']['stamp']-r['event_stamp']) for r in first.values()]
    write(folder/'caregiver-timing.csv',caregiver)
    interrupts=[]
    for p in playback:
        if p['outcome']!='interrupted':
            continue
        t=p['header']['stamp']
        hazards=[r['event_stamp'] for r in first.values() if r['event_type']=='hazard'
                 and 0<=t-r['event_stamp']<=.5]
        if hazards:
            interrupts.append(t-max(hazards))
    return dict(playback=Counter(r['outcome'] for r in playback),starts=rows,
                caregiver_first=caregiver,interrupt_s=interrupts,
                intents={r['id']:[r['intent'],r['disposition']] for r in intents},
                asr=[r['data'] for r in records if r['topic']=='asr'],
                states=Counter(r['data']['outcome'] for r in records if r['topic']=='status'),
                suppressed_events=[r['data']['id'] for r in records if r['topic']=='caregiver'
                                     and r['data']['playback_outcome']=='audio_suppressed'])


def navigation(folder):
    events=csv_rows(folder/'events.csv')
    commands=csv_rows(folder/'commands.csv')
    states=csv_rows(folder/'states.csv')
    checks=[]
    for case in ('hazard','lost','localization','sensor-loss'):
        event=next(r for r in events if r['case']==case and r['event'] in ('intervention','control'))
        t=float(event['stamp'])
        during=[r for r in commands if r['case']==case and float(r['stamp'])>=t]
        nonzero=[float(r['stamp'])-t for r in during if any(float(r[k]) for k in ('x','y','yaw'))]
        before=[r for r in states if float(r['stamp'])<t]
        active=before[-1]['goal_id'] if before else ''
        cancel=next((float(r['stamp'])-t for r in events if r['case']==case and
                    r['event']=='cancel' and r['id']==active and float(r['stamp'])>=t),None)
        checks.append(dict(case=case,active_before=bool(active),cancel_s=cancel,
            last_nonzero_s=max(nonzero,default=None),after_650ms=sum(v>=.65 for v in nonzero)))
    write(folder/'guard-timing.csv',checks)
    stamp=sorted(float(r['stamp']) for r in states)
    delta=sorted(b-a for a,b in zip(stamp,stamp[1:]) if b>a)
    return dict(faults=checks,state_samples=len(states),
                status_p95_interarrival_s=delta[math.ceil(len(delta)*.95)-1] if delta else None)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    args=parser.parse_args()
    out=dict(recognition={},runs={})
    for name in ('synthetic-corpus','context-negatives'):
        folder=args.root/name
        if (folder/'recognition.csv').exists():
            out['recognition'][name]={'pocketsphinx':recognition(folder,False)}
        if (folder/'vosk-comparison.csv').exists():
            out['recognition'][name]['vosk']=recognition(folder,True)
    curves=[]
    for folder in sorted(p.parent for p in args.root.glob('*/plan.txt')):
        path=folder/'report.json'
        run=dict(runtime=json.loads(path.read_text()) if path.exists() else dict(complete=False))
        log=folder/'interactions.jsonl'
        if log.exists():
            run.update(audio(folder,[json.loads(r) for r in log.read_text().splitlines()]))
            starts=run['starts']
            if starts and folder.name in ('decision','vosk-ros-retry','demonstration'):
                curves.append((folder.name,{'decision':'#285786','vosk-ros-retry':'#30833e','demonstration':'#8d4b39'}[folder.name],
                    [(i+1,1000*r['request_to_start_s']) for i,r in enumerate(starts)
                     if r['request_to_start_s'] is not None]))
        if (folder/'states.csv').exists():
            run.update(navigation(folder))
        out['runs'][folder.name]=run
    (args.root/'summary.json').write_text(json.dumps(out,indent=2,sort_keys=True)+'\n')
    if curves:
        graph(args.root/'playback-start.svg','Playback start latency (ms) by request index',curves)
    if 'synthetic-corpus' in out['recognition']:
        folder=args.root/'synthetic-corpus'
        if (folder/'vosk-comparison.csv').exists():
            r=csv_rows(folder/'vosk-comparison.csv')
            graph(args.root/'asr-latency.svg','Decoder wall latency (s) by synthetic clip index',[
                ('PocketSphinx','#8d4b39',[(i+1,float(v['decode_s'])) for i,v in enumerate(r)]),
                ('Vosk','#285786',[(i+1,float(v['vosk_decode_s'])) for i,v in enumerate(r)])])


if __name__=='__main__':
    main()
