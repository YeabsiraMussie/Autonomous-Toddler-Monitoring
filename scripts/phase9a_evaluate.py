#!/usr/bin/env python3
"""Summarize Phase 9A attempts and produce measured resource and timing graphs."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
from statistics import median

from evaluate_qualification import graph


def rows(path):
    if not path.is_file():
        return []
    with path.open() as stream:
        return list(csv.DictReader(stream))


def load_lines(path):
    return [json.loads(line) for line in path.read_text().splitlines()] if path.is_file() else []


def save(path, records):
    keys = sorted(set().union(*(row.keys() for row in records)))
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, keys, lineterminator='\n')
        writer.writeheader()
        writer.writerows(records)


def timeline(folder):
    events, states, commands = [rows(folder / (name + '.csv')) for name in ('events','states','commands')]
    log = load_lines(folder/'interactions.jsonl')
    playback = [x['data'] for x in log if x['topic']=='playback']
    notifications = {}
    for row in (x['data'] for x in log if x['topic']=='caregiver'):
        notifications.setdefault(row['id'],row)
    phases = {'hazard': 'hazard_inhibition', 'lost': 'target_lost',
              'localization': 'localization_invalid', 'sensor-loss': 'stationary_observation'}
    for x in events:
        case = x['case']
        if x['event'] not in ('intervention','control') or case not in {*phases,'reacquire'}:
            continue
        start = float(x['stamp'])
        before = next((r for r in reversed(states) if float(r['stamp']) <= start),None)
        limit = start + (2.5 if case=='reacquire' else 1.)
        after = [r for r in states if start <= float(r['stamp']) < limit]
        state = next((r for r in after if r['state']==phases.get(case)
                      or case=='reacquire' and r['target_x'] and r['state'] in
                      ('following','stationary_observation','goal_completion')),None)
        goal = before['goal_id'] if before else ''
        cancel = next((r for r in events if goal and r['event']=='cancel' and r.get('id')==goal
                       and start <= float(r['stamp']) < start+1.),None)
        window = [r for r in commands if start+.65 <= float(r['stamp']) < start+1.]
        late_nonzero = (sum(any(float(r[k]) for k in ('x','y','yaw')) for r in window)
                        if case!='reacquire' else None)
        relevant = [r for r in notifications.values() if r['event_type']=='hazard'
                    and start <= r['event_stamp'] <= start+1.] if case=='hazard' else []
        rec = relevant[0] if relevant else None
        audio = next((r for r in playback if rec and r['event_id']==rec['id'] and r['outcome']=='started'),None)
        interrupted = next((r for r in playback if start <= r['header']['stamp'] <= start+1.
                            and r['outcome']=='interrupted'),None)
        yield dict(run=folder.name,case=case,active_goal=bool(goal),
            state_s=float(state['stamp'])-start if state else None,
            cancel_s=float(cancel['stamp'])-start if cancel else None,
            late_command_samples=len(window),
            nonzero_after_650ms=late_nonzero,
            caregiver_s=rec['header']['stamp']-start if rec else None,
            warning_start_s=audio['header']['stamp']-start if audio else None,
            interruption_s=interrupted['header']['stamp']-start if interrupted else None)


def resources(folder):
    grouped = defaultdict(list)
    for row in rows(folder/'system-resources.csv'):
        grouped[float(row['wall_monotonic_s'])].append(row)
    if not grouped:
        return []
    anchor = min(grouped)
    return [dict(run=folder.name,elapsed_s=stamp-anchor,
                 cpu_percent_one_core=sum(float(r['cpu_percent_one_core'] or 0) for r in group),
                 rss_mib=sum(int(r['rss_kib']) for r in group)/1024.,nodes=len(group))
            for stamp,group in sorted(grouped.items())]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    args=parser.parse_args()
    timing, usage, attempts = [], [], []
    for plan in sorted(args.root.glob('*/plan.txt')):
        folder=plan.parent
        result=folder/'report.json'
        data=json.loads(result.read_text()) if result.is_file() else {}
        exit_path=folder/'exit.txt'
        attempts.append(dict(run=folder.name,plan=plan.read_text().strip(),
                             complete=data.get('complete',False),error=data.get('error',''),
                             exit=exit_path.read_text().strip() if exit_path.is_file() else 'exit_unrecorded'))
        timing.extend(timeline(folder))
        usage.extend(resources(folder))
    for name, records in (('attempts.csv',attempts),('fault-timing.csv',timing),('resource-summary.csv',usage)):
        save(args.root/name,records)
    for field,title in (('cpu_percent_one_core','Phase 9A observed CPU (% of one core)'),
                        ('rss_mib','Phase 9A summed process resident memory (MiB)')):
        series = [(name, color, [(r['elapsed_s'],r[field]) for r in usage if r['run']==name])
                  for name,color in (('virtual-b','#296080'),('stationary-retry','#288563'),('cv-b','#b65242'))]
        graph(args.root/(field+'.svg'),title,[s for s in series if s[2]])
    hazard = [r for r in timing if r['case']=='hazard']
    if hazard:
        graph(args.root/'hazard-latency.svg','Hazard response latency (ms) by measured trial',[
            (label,color,[(i+1,r[key]*1000) for i,r in enumerate(hazard) if r[key] is not None])
            for key,label,color in (('cancel_s','Cancel','#296080'),
                                    ('caregiver_s','Caregiver','#288563'),
                                    ('warning_start_s','Warning','#b65242'))])
    for run in ('virtual-b','stationary-retry','cv-b'):
        samples=[r for r in usage if r['run']==run and r['elapsed_s']>5]
        if samples:
            print(run,'CPU median',round(median(r['cpu_percent_one_core'] for r in samples),2),
                  'RSS median',round(median(r['rss_mib'] for r in samples),2),
                  'RSS range',round(min(r['rss_mib'] for r in samples),2),
                  round(max(r['rss_mib'] for r in samples),2))


if __name__=='__main__':
    main()
