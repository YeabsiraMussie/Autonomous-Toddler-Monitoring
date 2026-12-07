#!/usr/bin/env python3
"""Focused trials on the isolated Phase 6 reference, using only synthetic faults."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import xmlrpc.client

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

from measure_motion import wait_for
from navigation_trial import Trial, node_cpu, write_csv, values, xy


class Refinement(Trial):
    def __init__(self, output, world):
        super().__init__(output,world,True)
        self.decisions=[]
        self.validated=[]
        self.interventions=[]
        self.hazard=rospy.Publisher('/phase6/synthetic/hazard_inhibit',Bool,queue_size=1,latch=True)
        self.subs.extend([
            rospy.Subscriber('/phase6/validation/status',String,self.decision),
            rospy.Subscriber('/phase6/reference/validated_cmd_vel',Twist,self.validation),
        ])

    def decision(self,msg):
        self.decisions.append(json.loads(msg.data))

    def validation(self,msg):
        x,y,yaw=values(msg)
        self.validated.append(dict(sim=rospy.get_time(),x=x,y=y,yaw=yaw))

    def graph(self):
        super().graph()
        _,subs,_=rospy.get_master().getSystemState()[2]
        validated=set(dict(subs).get('/phase6/reference/validated_cmd_vel',[]))
        if validated!={'/navigation_reference',rospy.get_name()} or rospy.has_param('/robot_description'):
            raise RuntimeError('Unexpected validated command subscriber or robot model')

    def scenario(self,name,goal,duration,change=None,terminal=False):
        start=rospy.get_time()
        i=len(self.validated)
        if change:
            def wrapped():
                self.interventions.append(dict(case=name,stamp=rospy.get_time()))
                change()
        else:
            wrapped=None
        self.goal(name,goal,duration,terminal=terminal,intervene=wrapped)
        result=self.cases[-1]
        during=[r for r in self.validated[i:] if r['sim']<=start+result['elapsed_sim_s']]
        result['validated_nonzero']=sum(any(values) for values in ((r['x'],r['y'],r['yaw']) for r in during))
        result['validated_peak_x']=max([r['x'] for r in during]+[0.])
        result['validated_peak_abs_y']=max([abs(r['y']) for r in during]+[0.])
        after=[r for r in self.validated[i:] if r['sim']>start+result['elapsed_sim_s']
               and not any((r['x'],r['y'],r['yaw']))]
        result['validated_cancel_zero_s']=after[0]['sim']-start-result['elapsed_sim_s'] if after else None

    def run(self, full, heading, replay):
        self.initialize()
        if not self.client.wait_for_server(rospy.Duration(10.)):
            raise RuntimeError('move_base action unavailable')
        wait_for(lambda:self.decisions and self.hazard.get_num_connections(),8,'command validator')
        params=rospy.get_param('/move_base')
        dwa=params['DWAPlannerROS']
        outputs,subs,_=rospy.get_master().getSystemState()[2]
        graph=dict(publishers=outputs,subscribers=subs)
        (self.output/'validation-graph.json').write_text(json.dumps(graph,indent=2)+'\n')
        if set(dict(outputs).get('/phase6/reference/validated_cmd_vel',[]))!={'/navigation_guard'}:
            raise RuntimeError('Unexpected validated command publisher')
        guard='/navigation_guard'
        baseline=node_cpu(guard)
        begin=time.monotonic()
        x,y=xy(self.pose.pose.pose)
        destination=(x+.32*math.cos(heading),y+.32*math.sin(heading),heading)
        self.plan('forward',None,destination)
        self.scenario('forward',destination,3.)
        if replay:
            for name,goal in [('historical-sofa-zone',(1.95,0.,0.)),
                              ('historical-ball-route',(1.25,-.95,-1.6))]:
                self.plan(name,None,goal)
                self.scenario(name,goal,2.2)
        if full:
            self.plans_from_map()
            self.scenario('goal-arrival',(x+.16,y,0.),24,terminal=True)
            x,y=xy(self.pose.pose.pose)
            target=(x+.31,y,0.)
            self.scenario('invalid',(4.,4.,0.),5,terminal=True)
            self.scenario('hazard',target,1.5,lambda:self.hazard.publish(Bool(True)))
            self.hazard.publish(Bool(False))
            self.scenario('uncertainty',target,1.5,lambda:rospy.set_param('/phase6/reference/uncertain',True))
            rospy.set_param('/phase6/reference/uncertain',False)
            self.scenario('stale-stamps',target,1.5,lambda:rospy.set_param('/phase6/reference/stale_scan',True))
            rospy.set_param('/phase6/reference/stale_scan',False)
            self.scenario('missing-scan',target,1.5,lambda:self.scan_gate(False))
            self.scan_gate(True)
            for name,block in [('tall-detour',[x+.60,y,.23,.27,.42]),
                               ('low-toy',[x+.60,y,.23,.27,.045]),
                               ('blocked',[x+.49,y,.25,.55,.42]),
                               ('occluded',[x+.49,y,.24,.34,.42])]:
                rospy.set_param('/phase6/reference/block',block)
                if name=='occluded':
                    rospy.set_param('/phase6/reference/mask_deg',45)
                self.observe(.90)
                end=(x+.86,y,0.) if name in ('tall-detour','low-toy') else (block[0],y,0.)
                self.plan(name,None,end)
                self.scenario(name,end,1.7)
                rospy.set_param('/phase6/reference/block',[])
                rospy.set_param('/phase6/reference/mask_deg',0)
                self.observe(.70)
        elapsed=time.monotonic()-begin
        _,_,uri=rospy.get_master().lookupNode(guard)
        _,_,pid=xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
        rss=next(line for line in Path('/proc/{}/status'.format(pid)).read_text().splitlines() if line.startswith('VmRSS:'))
        return dict(controller_hz=params['controller_frequency'],dwa=dwa,heading=heading,
                    wall_s=elapsed,guard_cpu_pct=100*(node_cpu(guard)-baseline)/elapsed,guard_rss=rss)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('world',choices=('simple','realistic'))
    parser.add_argument('heading',type=float)
    parser.add_argument('--full',action='store_true')
    parser.add_argument('--replay',action='store_true')
    parser.add_argument('--vy-samples',type=int,required=True)
    args=parser.parse_args()
    port=os.environ.get('TODDLER_SIM_ROS_PORT')
    if not port or port=='11311' or os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:'+port:
        parser.error('Use the isolated reference master')
    def ready():
        try:
            return rospy.get_param('/phase6/mode','')=='virtual'
        except (OSError,rospy.ROSException):
            return False
    wait_for(ready,25,'reference launch')
    rospy.init_node('refinement_trial')
    trial=Refinement(args.output,args.world)
    result=dict(complete=False,world=args.world)
    try:
        assert rospy.get_param('/move_base/DWAPlannerROS/vy_samples')==args.vy_samples
        assert rospy.get_param('/move_base/controller_frequency')==4.
        assert rospy.get_param('/move_base/DWAPlannerROS/sim_time')==4.
        result.update(trial.run(args.full,args.heading,args.replay))
        result['complete']=True
    except Exception as ex:
        result['error']=repr(ex)
    finally:
        trial.client.cancel_all_goals()
        trial.hazard.publish(Bool(False))
        trial.save()
        write_csv(args.output/'guard.csv',trial.decisions)
        write_csv(args.output/'validated.csv',trial.validated)
        write_csv(args.output/'interventions.csv',trial.interventions)
        (args.output/'report.json').write_text(json.dumps(result,indent=2)+'\n')
    if not result['complete']:
        raise SystemExit(result['error'])


if __name__=='__main__':
    main()
