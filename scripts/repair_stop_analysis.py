#!/usr/bin/env python3
"""Decompose stops with recorded supervisor events and unchanged stop metrics."""
import argparse
import csv
import gzip
import json
from pathlib import Path
from statistics import median

from evaluate_qualification import graph


def stop_intervals(directory):
    for path in sorted(directory.glob('*.jsonl.gz')):
        name = path.name[:-len('.jsonl.gz')]
        report = path.with_name(name + '.json')
        row = {'fixture': directory.name, 'trial': name}
        try:
            result = json.loads(report.read_text())
            with gzip.open(str(path), 'rt') as source:
                events = [json.loads(line) for line in source]
            row.update(completed=result['completed'], confirmed=result.get('confirmed', False))
            for field in ('mode', 'stop_sim_s', 'stop_wall_s', 'stop_path_m'):
                row[field] = result.get(field)
            req = next((x for x in events if x['kind'] == 'stop_request'), None)
            if req is None or not row['confirmed']:
                yield row
                continue
            states = [x for x in events if x['kind'] == 'status' and x['wall'] >= req['wall']]
            drain = next((x for x in states if x['values']['phase'] == 'draining'), None)
            stance = next((x for x in states if x['values']['phase'] == 'standing'
                           and drain and x['wall'] >= drain['wall']), None)
            idle = next((x for x in states if x['values']['phase'] == 'idle'
                         and stance and not x['values']['source'] and x['wall'] >= stance['wall']), None)
            violations = []
            end = next((x for x in events if x['kind'] in ('trial_end', 'observation_end')
                        and x['wall'] > req['wall']), None)
            if end:
                for event in events:
                    if not req['wall'] <= event['wall'] <= end['wall']:
                        continue
                    value = event['values']
                    if event['kind'] == 'body' and (value[6] >= .02 or value[7] >= .10):
                        violations.append((event['wall'], 'body'))
                    if event['kind'] == 'joints' and (len(value['velocity']) != 18 or
                                                       max(map(abs, value['velocity'])) >= .10):
                        violations.append((event['wall'], 'joint'))
            row['last_violation'] = max(violations)[1] if violations else ''
            for clock in ('sim', 'wall'):
                if drain:
                    row['dispatch_' + clock + '_s'] = drain[clock] - req[clock]
                if stance:
                    row['drain_' + clock + '_s'] = stance[clock] - drain[clock]
                    stop = req[clock] + row['stop_' + clock + '_s']
                    row['stance_to_still_' + clock + '_s'] = stop - stance[clock]
                    if idle:
                        row['still_to_idle_' + clock + '_s'] = idle[clock] - stop
        except (OSError, EOFError, ValueError, KeyError) as exc:
            row['error'] = type(exc).__name__ + ': ' + str(exc)
        yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('fixtures', nargs='+', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rows = [row for item in args.fixtures for row in stop_intervals(item)]
    keys = ['fixture', 'trial'] + sorted(set().union(*(row.keys() for row in rows)) - {'fixture', 'trial'})
    with (args.output / 'stop-intervals.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys, lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    usable = [row for row in rows if 'drain_sim_s' in row]
    series = []
    for field, label, color in (
            ('dispatch_sim_s', 'Dispatch', '#646875'),
            ('drain_sim_s', 'Drain', '#b53c34'),
            ('stance_to_still_sim_s', 'Standing transition', '#3c5896'),
            ('still_to_idle_sim_s', 'Hold confirmation', '#307451')):
        samples = [(i + 1, row[field]) for i, row in enumerate(usable) if field in row]
        if samples:
            series.append((label, color, samples))
            print(field, 'N', len(samples), 'median', round(median(s for _, s in samples), 4),
                  'maximum', round(max(s for _, s in samples), 4))
    if series:
        graph(args.output / 'stop-intervals.svg', 'Historical cancellation timing by sample (simulation seconds)', series)


if __name__ == '__main__':
    main()
