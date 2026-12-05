#!/usr/bin/env python3
"""Render self-contained SVG plots from the recorded stability CSV files."""
import argparse
import csv
from pathlib import Path

LABELS = {'basic-headless':'Basic headless', 'realistic-headless':'Realistic headless',
          'realistic-gazebo':'Realistic Gazebo', 'realistic-both':'Realistic Gazebo + RViz',
          'realistic-both-long':'Realistic Gazebo + RViz (15 min)'}
BLUE, GRAY, RED, INK = '#237885', '#8b9aaa', '#a94132', '#162b39'
WHITE = '#ffffff'


def text(parts, x, y, label, size=13, **options):
    attrs = ' '.join('{}="{}"'.format(k.replace('_','-'),v) for k,v in options.items())
    parts.append('<text x="{}" y="{}" font-size="{}" fill="{}" {}>{}</text>'
                 .format(x,y,size,INK,attrs,label))


def rectangle(parts,x,y,width,height,fill):
    parts.append('<rect x="{:.1f}" y="{:.1f}" width="{:.1f}" height="{:.1f}" fill="{}"/>'
                 .format(x,y,width,height,fill))


def save(path,parts,width,height):
    path.write_text('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {} {}" '
                    'font-family="DejaVu Sans,sans-serif">\n{}\n</svg>\n'
                    .format(width,height,'\n'.join(parts)))


def gap_plot(before,after,path):
    width,height=900,385
    parts=[]
    rectangle(parts,0,0,width,height,WHITE)
    text(parts,30,36,'Maximum feedback gap before and after the timekeeping change',20)
    rectangle(parts,260,54,14,10,GRAY)
    text(parts,280,64,'Before (90 s observation)')
    rectangle(parts,500,54,14,10,BLUE)
    text(parts,520,64,'After (5 or 15 min observation)')
    x0,y0,scale=266,99,318
    for tick in (0,.25,.5,.75,1,1.25,1.5,1.75):
        x=x0+tick*scale
        stroke=RED if tick==.75 else '#dfebee'
        parts.append('<path d="M{} {} V{}" stroke="{}" stroke-width="{}"/>'
                     .format(x,y0-9,339,stroke,1.8 if tick==.75 else 1))
        text(parts,x,357,str(tick),11,text_anchor='middle')
    text(parts,x0+.75*scale,83,'0.750 s freshness limit',11,text_anchor='middle')
    for index,row in enumerate(after):
        key=row['run']
        y=y0+48*index
        text(parts,18,y+15,LABELS[key],12)
        if key in before:
            old=max(float(before[key][f]) for f in
                    ('max_joint_accepted_gap_s','max_body_gap_s','max_clock_gap_s'))
            rectangle(parts,x0,y,old*scale,10,GRAY)
            text(parts,x0+old*scale+5,y+9,'{:.3f}'.format(old),11)
        new=max(float(row[f]) for f in ('joint_gap_s','body_gap_s','clock_gap_s'))
        rectangle(parts,x0,y+15,new*scale,10,BLUE)
        text(parts,x0+new*scale+5,y+24,'{:.3f}'.format(new),11)
    text(parts,560,377,'Wall seconds',12,text_anchor='middle')
    save(path,parts,width,height)


def load_plot(after,path):
    width,height=900,342
    parts=[]
    rectangle(parts,0,0,width,height,WHITE)
    text(parts,30,36,'Guest CPU utilization and real-time factor after the change',20)
    text(parts,280,78,'Guest CPU utilization (%)',14)
    text(parts,595,78,'Real-time factor',14)
    for index,row in enumerate(after):
        y=100+43*index
        text(parts,18,y+16,LABELS[row['run']],12)
        for key,x,w,upper,color,fmt in (
                ('host_cpu_pct',280,230,100,BLUE,'{:.1f}%'),
                ('rtf',595,230,1.1,GRAY,'{:.3f}')):
            value=float(row[key])
            rectangle(parts,x,y,w,22,'#f0f5f6')
            rectangle(parts,x,y,w*min(value/upper,1),22,color)
            text(parts,x+w+6,y+16,fmt.format(value),12)
    text(parts,280,330,'Average over each disarmed window',11)
    save(path,parts,width,height)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('before',type=Path)
    parser.add_argument('after',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    with args.before.open() as file:
        before={row['run']:row for row in csv.DictReader(file)}
    with args.after.open() as file:
        after=list(csv.DictReader(file))
    args.output.mkdir(parents=True,exist_ok=True)
    gap_plot(before,after,args.output/'feedback-gaps.svg')
    load_plot(after,args.output/'runtime-load.svg')


if __name__=='__main__':
    main()
