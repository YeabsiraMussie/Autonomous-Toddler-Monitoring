#!/usr/bin/env python3
"""Synthetic ray probes for the existing height and minimum-range limits."""
import csv
import sys

import numpy as np

from evaluate_mapping import cast


def box(name,x,z,extents):
    return name,'obstacle',np.array([x,0.,z,0.]),np.array(extents)/2


def main():
    angles=np.linspace(-np.pi,np.pi,721)
    tall=box('target',.60,.21,[.24,.24,.42])
    probes=[
        ('tall',[tall],0),
        ('low-toy',[box('target',.60,.0225,[.24,.24,.045])],0),
        ('close-inside-minimum',[box('target',.075,.21,[.025,.025,.42])],0),
        ('occluded',[tall,box('occluder',.33,.21,[.15,.40,.42])],0),
        ('partially-obstructed',[tall],45),
    ]
    writer=csv.writer(sys.stdout)
    writer.writerow(['synthetic_case','target_rays','occluder_rays','masked_rays'])
    for name,boxes,mask in probes:
        _,_,names=cast(np.array([0.,0.,.16]),angles,boxes)
        masked=np.abs(angles)<=np.deg2rad(mask) if mask else np.zeros(len(angles),bool)
        writer.writerow([name,np.count_nonzero((names=='target')&~masked),
                         np.count_nonzero((names=='occluder')&~masked),np.count_nonzero(masked)])


if __name__=='__main__':
    main()
