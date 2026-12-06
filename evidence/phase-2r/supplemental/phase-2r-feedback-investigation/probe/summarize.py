from pathlib import Path
import csv
import json
import statistics
import sys

root=Path(sys.argv[1])
fields=['run','fault_wall','fault_sim','failed_checks','body_at_fault_s','joint_at_fault_s',
        'clock_at_fault_s','controller_at_fault_s','standing_at_fault_sim_s','max_body_gap_s',
        'max_joint_accepted_gap_s','max_clock_gap_s','max_controller_gap_s','max_tick_gap_s',
        'max_joint_stamp_age_sim_s','max_joint_future_sim_s','max_joint_target_error_rad',
        'max_joint_speed_rad_s','mean_host_busy_pct','median_gzserver_pct','median_gzclient_pct',
        'median_rviz_pct']
writer=csv.DictWriter(sys.stdout,fields)
writer.writeheader()
for log in sorted(root.glob('*-*.log')):
    rows=[json.loads(line.split('PHASE2R_DIAG ',1)[1])
          for line in log.read_text(errors='replace').splitlines() if 'PHASE2R_DIAG ' in line]
    settled=next((r['wall'] for r in rows if r['kind']=='settled'),None)
    if settled is None: continue
    valid=[r for r in rows if settled<=r['wall']<=settled+92]
    last=next((r for r in reversed(valid) if r['kind']=='sample'),None)
    if not last: continue
    fault=next((r for r in valid if r['kind']=='fault'),None)
    maxima=last['maxima']
    out={'run':log.stem}
    if fault:
        out.update(fault_wall=fault['wall'],fault_sim=fault['sim'],
                   failed_checks=' '.join(k for k,v in fault['checks'].items() if not v),
                   body_at_fault_s=fault['ages']['body'],joint_at_fault_s=fault['ages']['feedback'],
                   clock_at_fault_s=fault['ages']['clock'],controller_at_fault_s=fault['ages']['controllers'],
                   standing_at_fault_sim_s=fault['standing_age'])
    for key,metric in [('max_body_gap_s','body_raw_gap'),('max_joint_accepted_gap_s','joint_accepted_gap'),
                       ('max_clock_gap_s','clock_raw_gap'),('max_controller_gap_s','controllers_accepted_gap'),
                       ('max_tick_gap_s','tick_gap'),('max_joint_stamp_age_sim_s','joint_stamp_age'),
                       ('max_joint_future_sim_s','joint_stamp_future'),('max_joint_target_error_rad','joint_target_error'),
                       ('max_joint_speed_rad_s','joint_speed')]:
        if metric in maxima: out[key]=maxima[metric][0]
    cpufile=log.with_suffix('.cpu')
    if cpufile.exists():
        states=[]
        for line in cpufile.read_text().splitlines():
            fields=line.split()
            if fields[0]=='cpu':
                counters=list(map(int,fields[1:9]))
                states.append(dict(total=sum(counters),idle=sum(counters[3:5]),processes={}))
            elif fields[0] in ('gzserver','gzclient','rviz') and int(fields[2])>10000:
                states[-1]['processes'][fields[0]]=float(fields[1])
        out['mean_host_busy_pct']=100*(1-(states[-1]['idle']-states[0]['idle'])/
                                      (states[-1]['total']-states[0]['total']))
        for proc in ('gzserver','gzclient','rviz'):
            v=[x['processes'][proc] for x in states if proc in x['processes']]
            if v: out['median_'+proc+'_pct']=statistics.median(v)
    writer.writerow({k:round(v,6) if isinstance(v,float) else v for k,v in out.items()})
