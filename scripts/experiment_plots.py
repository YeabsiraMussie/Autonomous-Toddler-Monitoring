#!/usr/bin/env python
"""Render experiment CSVs off-line. Supports the VM's Python 2 Matplotlib."""
from __future__ import print_function

import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


MARKS = (
    ('command_start', 'Command start', '#32668a'),
    ('physical_movement_start', 'Movement onset', '#38896a'),
    ('cancellation_request', 'Cancel request', '#ac4d4d'),
    ('physical_stationarity', 'Physical stationarity', '#764a97'),
    ('supervisor_stop_confirmed', 'Supervisor idle', '#40474e'),
)
ACTUAL, COMMAND, ESTIMATE = '#247785', '#aa5543', '#525f9c'


def read(directory,name):
    path = os.path.join(directory,name+'.csv')
    if not os.path.isfile(path):
        return []
    with open(path) as stream:
        return list(csv.DictReader(stream))


def nums(rows,key):
    return [float(row[key]) for row in rows]


def times(rows,zero):
    return [float(row['stamp_sim_s'])-zero for row in rows]


def layout(rows,title):
    fig,axes = plt.subplots(rows,1,sharex=True,figsize=(9,2.45*rows+1.0),squeeze=False)
    fig.suptitle(title,fontsize=14)
    return fig,[r[0] for r in axes]


def finish(fig,axes,directory,name,events,zero):
    for index,ax in enumerate(axes):
        ax.grid(alpha=.2)
        bounds = ax.get_xlim()
        for key,label,color in MARKS:
            if key in events:
                x = events[key]['sim_s']-zero
                if bounds[0] <= x <= bounds[1]:
                    ax.axvline(x,color=color,ls=':',lw=1.0,alpha=.8,
                               label=label if index==0 else '_nolegend_')
        handles,labels = ax.get_legend_handles_labels()
        if handles:
            ax.legend(loc='best',fontsize=7,ncol=2,framealpha=.90)
    axes[-1].set_xlabel('Simulation seconds from first command')
    fig.tight_layout(rect=(0,0,1,.96))
    fig.savefig(os.path.join(directory,name+'.png'),dpi=140)
    plt.close(fig)


def components(directory, name, title, ground, other, label, color, events, zero):
    if not ground or not other:
        return
    fig,axes = layout(3,title)
    for ax,key,units in zip(axes,('vx_m_s','vy_m_s','wz_rad_s'),
                            ('Forward (m/s)','Sideways (m/s)','Yaw rate (rad/s)')):
        ax.plot(times(ground,zero),nums(ground,key),color=ACTUAL,label='Gazebo actual')
        ax.plot(times(other,zero),nums(other,key),color=color,label=label,alpha=.82)
        ax.set_ylabel(units)
    finish(fig,axes,directory,name,events,zero)


def main(directory):
    with open(os.path.join(directory,'report.json')) as file:
        events = json.load(file)['events']
    ground = read(directory,'ground_truth')
    if not ground or 'command_start' not in events:
        return
    zero = events['command_start']['sim_s']
    commands = read(directory,'commands')
    estimate = read(directory,'raw_odometry')
    aligned = read(directory,'odometry_comparison')
    components(directory,'command_vs_actual','Commanded and actual body-frame velocity',
               ground,commands,'Sent command',COMMAND,events,zero)
    components(directory,'estimate_vs_actual','Estimated and actual body-frame velocity',
               ground,estimate,'Raw odometry',ESTIMATE,events,zero)
    fig,axes = layout(2,'Actual speed over time')
    axes[0].plot(times(ground,zero),[math.hypot(x,y) for x,y in
                 zip(nums(ground,'vx_m_s'),nums(ground,'vy_m_s'))],color=ACTUAL)
    axes[0].set_ylabel('Planar speed (m/s)')
    axes[1].plot(times(ground,zero),nums(ground,'wz_rad_s'),color=ACTUAL)
    axes[1].set_ylabel('Yaw rate (rad/s)')
    finish(fig,axes,directory,'velocity',events,zero)
    distance = read(directory,'distance')
    if distance:
        fig,axes = layout(1,'Planar distance travelled')
        axes[0].plot(times(distance,zero),nums(distance,'cumulative_distance_m'),color=ACTUAL)
        axes[0].set_ylabel('Cumulative distance (m)')
        finish(fig,axes,directory,'distance',events,zero)
    fig,ax = plt.subplots(figsize=(6.5,5.7))
    ax.plot(nums(ground,'x_m'),nums(ground,'y_m'),color=ACTUAL,label='Gazebo actual')
    if aligned:
        ax.plot(nums(aligned,'estimated_x_m'),nums(aligned,'estimated_y_m'),color=ESTIMATE,
                ls='--',label='Raw odometry aligned at start')
    for key,label,color in MARKS:
        if key in events:
            point = min(ground,key=lambda r:abs(float(r['wall_s'])-events[key]['wall_s']))
            ax.scatter(float(point['x_m']),float(point['y_m']),s=26,color=color,label=label,zorder=3)
    ax.set_aspect('equal',adjustable='datalim')
    ax.set_xlabel('Gazebo X (m)')
    ax.set_ylabel('Gazebo Y (m)')
    ax.set_title('Planar robot trajectory')
    ax.grid(alpha=.2)
    ax.legend(loc='best',fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(directory,'trajectory.png'),dpi=140)
    plt.close(fig)
    if 'cancellation_request' in events:
        lo = events['cancellation_request']['wall_s']-.25
        joints = [r for r in read(directory,'joint_velocity') if float(r['wall_s'])>=lo]
        if joints:
            fig,axes = layout(1,'Measured joint velocities at cancellation and during stop')
            keys = [k for k in sorted(joints[0]) if k.endswith(('_LF','_LM','_LR','_RF','_RM','_RR'))]
            for key in keys:
                axes[0].plot(times(joints,zero),nums(joints,key),alpha=.70,lw=.8)
            for y in (-.10,.10):
                axes[0].axhline(y,color='#87949b',ls='--',lw=.8)
            axes[0].set_ylabel('18 joints (rad/s)')
            finish(fig,axes,directory,'joint_stop_velocity',events,zero)
    if aligned:
        fig,axes = layout(2,'Raw odometry error after planar origin alignment')
        axes[0].plot(times(aligned,zero),nums(aligned,'position_error_m'),color=ESTIMATE)
        axes[0].set_ylabel('Position error (m)')
        axes[1].plot(times(aligned,zero),nums(aligned,'yaw_error_rad'),color=ESTIMATE)
        axes[1].set_ylabel('Yaw error (rad)')
        finish(fig,axes,directory,'odometry_error',events,zero)


if __name__ == '__main__':
    main(sys.argv[1])
