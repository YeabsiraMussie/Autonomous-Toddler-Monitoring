#!/usr/bin/env python3
"""Summarize an instrumented Gazebo GUI run over the ROS probe's time window."""
import argparse
import csv
import json
from pathlib import Path


def main(paths):
    print('run,startup_s,rtf,fps,scan_sim_hz,scan_wall_hz,server_cpu_pct,client_cpu_pct,'
          'server_rss_mib,client_rss_mib,host_cpu_pct,host_ram_used_mib,viewport')
    for path in paths:
        runtime = json.loads((path/'runtime.json').read_text())
        with (path/'frames.csv').open() as stream:
            rows = [r for r in csv.DictReader(stream)
                    if runtime['start'] <= float(r['monotonic_s']) <= runtime['end']]
        first,last = rows[0],rows[-1]
        elapsed = float(last['monotonic_s'])-float(first['monotonic_s'])
        frames = int(last['frames'])-int(first['frames'])
        res = runtime['resources']
        values = [runtime[field] for field in ('startup_seconds','rtf')]
        values += [frames/elapsed,runtime['scan_sim_hz'],runtime['scan_wall_hz']]
        values += [res[name][field] for field in ('cpu_percent','rss_median_mib')
                   for name in ('gzserver','gzclient')]
        values += [res['host'][field] for field in ('cpu_percent','ram_used_median_mib')]
        size = '×'.join((last['width'],last['height']))
        print(','.join([path.name]+['{:.4f}'.format(v) for v in values]+[size]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',type=Path,nargs='+')
    main(parser.parse_args().runs)
