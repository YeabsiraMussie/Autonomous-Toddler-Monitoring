#!/usr/bin/env python3
"""Summarize attempt states and plot streamed Phase 9A.1 soak observations."""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
from statistics import median

from evaluate_qualification import graph


def load_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def write_csv(path, names, rows):
    with path.open('w') as stream:
        writer=csv.DictWriter(stream, names, lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def series(values):
    ordered=sorted(values)
    return dict(median=median(ordered),p95=ordered[math.ceil(.95*len(ordered))-1],
                minimum=ordered[0],maximum=ordered[-1]) if ordered else {}


def summarize(root,attempt):
    folder=root/attempt
    rates=load_csv(folder/'rates.csv')
    if len(rates)<2:
        raise ValueError('Need two rate samples')
    start,end=rates[0],rates[-1]
    runtime=float(end['wall_s'])-float(start['wall_s'])
    ros=float(end['reference_s'])-float(start['reference_s'])
    rows=load_csv(folder/'system-resources.csv')
    groups,per_node=defaultdict(list),defaultdict(list)
    # The monitor starts before the fixture. Trim to the fixture's sampled duration.
    since=float(rows[-1]['wall_monotonic_s'])-runtime
    for row in rows:
        stamp=float(row['wall_monotonic_s'])-since
        if stamp<5:
            continue
        sample=(stamp,float(row['cpu_percent_one_core'] or 0),int(row['rss_kib'])/1024)
        groups[stamp].append(sample)
        per_node[row['node']].append(sample)
    aggregate=[dict(time=t,cpu_pct=sum(row[1] for row in g),rss_mib=sum(row[2] for row in g),nodes=len(g))
               for t,g in sorted(groups.items())]
    if aggregate:
        write_csv(root/'resource-trace.csv',list(aggregate[0]),aggregate)
        graph(root/'soak-cpu.svg','Integrated CPU percent of one core by elapsed seconds',
              [('Summed CPU','#2a638b',[(r['time'],r['cpu_pct']) for r in aggregate])])
        graph(root/'soak-rss.svg','Summed process RSS (MiB) by elapsed seconds',
              [('Summed RSS','#367d56',[(r['time'],r['rss_mib']) for r in aggregate])])
    nodes=[]
    for name,samples in sorted(per_node.items()):
        rss=[r[2] for r in samples]
        nodes.append(dict(node=name,cpu_pct_median=median(r[1] for r in samples),
                          rss_mib_first=rss[0],rss_mib_end=rss[-1],rss_mib_delta=rss[-1]-rss[0],
                          rss_mib_peak=max(rss)))
    if nodes:
        write_csv(root/'per-node.csv',list(nodes[0]),nodes)
    events=[json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    events=[e for e in events if e['wall_s']>=0]
    hazards=[e for e in events if e['event']=='hazard_assert']
    following_states=Counter(e['value'][0] for e in events if e['event']=='following')
    warm=[r for r in aggregate if r['time']>=120]
    windows=[e for e in events if e['event']=='hazard_window']
    timings=[]
    for marker in hazards:
        when=marker['wall_s']
        nearby=[e for e in events if when<=e['wall_s']<when+2]
        inhibit=next((e for e in nearby if e['event']=='following' and e['value'][0]=='hazard_inhibition'),None)
        before=next((e for e in reversed(events) if e['wall_s']<=when and e['event']=='following'),None)
        goal=before['value'][2] if before else None
        cancel=next((e for e in nearby if goal and e['event']=='cancel' and e.get('id')==goal),None)
        caregiver=next((e for e in nearby if e['event']=='caregiver' and e['kind']=='hazard'),None)
        timings.append(dict(cycle=marker['cycle'],wall_s=when,active_goal=bool(goal),
                            inhibition_s=inhibit['wall_s']-when if inhibit else None,
                            goal_cancel_s=cancel['wall_s']-when if cancel else None,
                            caregiver_s=caregiver['wall_s']-when if caregiver else None))
    if timings:
        write_csv(root/'hazard-timing.csv',list(timings[0]),timings)
        graph(root/'inhibition-timing.svg','Hazard to following inhibition (ms)',
              [('Observed','#225d8a',[(r['cycle']+1,r['inhibition_s']*1000) for r in timings
                                      if r['inhibition_s'] is not None])])
    pending,peak=set(),0
    for event in (e for e in events if e['event']=='playback'):
        outcome=event['outcome']
        if outcome=='queued':
            pending.add(event['id'])
        else:
            pending.discard(event['id'])
        peak=max(peak,len(pending))
    result_file=folder/'report.json'
    result=json.loads(result_file.read_text()) if result_file.is_file() else dict(complete=False)
    return dict(result=result,sampled_wall_s=runtime,sampled_reference_s=ros,reference_clock_ratio=ros/runtime,
                rate_hz={k:(int(end[k])-int(start[k]))/runtime for k in start
                         if k not in ('wall_s','reference_s','graph_ready','graph_isolated','timeline_entries')},
                unready_samples=sum(row['graph_ready']!='True' for row in rates),
                unisolated_samples=sum(row['graph_isolated']!='True' for row in rates),
                status_unchanged_samples=sum(a['system']==b['system'] for a,b in zip(rates,rates[1:])),
                active_goal_hazards=sum(row['active_goal'] for row in timings),
                matched_hazard_cancels=sum(row['goal_cancel_s'] is not None for row in timings),
                display_history_peak=max(int(r['timeline_entries']) for r in rates),
                observed_audio_pending_peak=peak,observed_audio_pending_end=len(pending),
                audio_outcomes=dict(Counter(e['outcome'] for e in events if e['event']=='playback')),
                decode_outcomes=dict(Counter(e['outcome'] for e in events if e['event']=='asr')),
                decode_wall_s=series([e['decode_s'] for e in events if e['event']=='asr' and e.get('decode_s')]),
                synthesis_wall_s=series([e['generation_s'] for e in events if e['event']=='playback'
                                         and e['outcome']=='started']),
                caregiver_receipt_from_event_stamp_s=series([e['local_latency_s'] for e in events
                                         if e['event']=='caregiver' and e['outcome'] in ('pending','caregiver_only')]),
                following_state_transitions=dict(following_states),
                hazards=len(hazards),hazard_windows=len(windows),
                hazard_windows_with_samples=sum(e['samples']>0 for e in windows),
                hazard_windows_with_unsuppressed_commands=sum(e['nonzero']>0 for e in windows),
                hazard_inhibition_s=series([r['inhibition_s'] for r in timings if r['inhibition_s'] is not None]),
                hazard_cancel_s=series([r['goal_cancel_s'] for r in timings if r['goal_cancel_s'] is not None]),
                cpu_pct=series([r['cpu_pct'] for r in aggregate]),rss_mib=series([r['rss_mib'] for r in aggregate]),
                rss_mib_first=aggregate[0]['rss_mib'] if aggregate else None,
                rss_mib_last=aggregate[-1]['rss_mib'] if aggregate else None,
                warmed_rss_mib=series([r['rss_mib'] for r in warm]),
                warmed_rss_mib_delta=(warm[-1]['rss_mib']-warm[0]['rss_mib']) if warm else None)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('--soak',default='soak-02')
    args=parser.parse_args()
    summary=summarize(args.root,args.soak)
    (args.root/'soak-summary.json').write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')
    attempts=[]
    for plan in sorted(args.root.glob('*/plan.txt')):
        directory=plan.parent
        exit_file=directory/'exit.txt'
        attempts.append(dict(run=directory.name,plan=plan.read_text().strip(),
                             exit=exit_file.read_text().strip() if exit_file.exists() else 'unrecorded'))
    write_csv(args.root/'attempts.csv',('run','plan','exit'),attempts)


if __name__=='__main__':
    main()
