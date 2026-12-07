#!/usr/bin/env python3
"""Capture controlled synthetic following scenarios on a fresh reference master."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time
import xmlrpc.client

import numpy as np
import rospy
import yaml
from actionlib_msgs.msg import GoalID
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, Twist
from move_base_msgs.msg import MoveBaseActionGoal,MoveBaseActionResult
from std_msgs.msg import Bool,String
from std_srvs.srv import SetBool

from measure_motion import wait_for
from mapping_trial import node_cpu
from navigation_geometry import clearance_profile, entries, survey
from navigation_trial import write_csv
from toddler_sim.msg import TargetObservation

ROOT=Path(__file__).resolve().parents[1]


class Capture:
    def __init__(self,out,world):
        self.out=out
        self.world=world
        self.states=[]
        self.poses=[]
        self.commands=[]
        self.observations=[]
        self.reference=[]
        self.events=[]
        self.current='startup'
        self.ack=''
        self.control=rospy.Publisher('/phase7/synthetic/target_control',String,queue_size=1)
        self.hazard=rospy.Publisher('/phase6/synthetic/hazard_inhibit',Bool,queue_size=1,latch=True)
        self.subs=[
            rospy.Subscriber('/phase7/status',String,self.status),
            rospy.Subscriber('/phase7/synthetic/applied',String,self.applied),
            rospy.Subscriber('/phase7/target',TargetObservation,self.observation),
            rospy.Subscriber('/phase7/synthetic/reference_position',PointStamped,self.ideal),
            rospy.Subscriber('/phase6/reference/pose',PoseWithCovarianceStamped,self.pose),
            rospy.Subscriber('/phase6/reference/validated_cmd_vel',Twist,self.command),
            rospy.Subscriber('/move_base/goal',MoveBaseActionGoal,self.goal),
            rospy.Subscriber('/move_base/cancel',GoalID,lambda m:self.event('cancel',id=m.id)),
            rospy.Subscriber('/move_base/result',MoveBaseActionResult,lambda m:self.event(
                'result',id=m.status.goal_id.id,code=m.status.status)),
        ]

    def status(self,msg):
        d=json.loads(msg.data)
        g=d['goal']
        t=d['target']
        self.states.append(dict(stamp=d['stamp'],case=self.current,state=d['state'],reason=d['reason'],
            goal_id=g['id'] if g else '',goal_status=g['status'] if g else None,
            goal_x=g['pose'][0] if g else None,goal_y=g['pose'][1] if g else None,
            target_x=t[0] if t else None,target_y=t[1] if t else None,
            hazard=d['hazard'],guard=d['guard'],localization=d['localization']))

    def applied(self,msg):
        self.ack=msg.data

    def ideal(self,msg):
        self.reference.append(dict(stamp=msg.header.stamp.to_sec(),case=self.current,x=msg.point.x,y=msg.point.y))

    def observation(self,msg):
        self.observations.append(dict(stamp=rospy.get_time(),source_stamp=msg.header.stamp.to_sec(),
            case=self.current,target_id=msg.target_id,x=msg.metric_position.point.x,y=msg.metric_position.point.y,
            confidence=msg.confidence,sigma=msg.position_sigma_m,visible=msg.visible,metric=msg.has_metric_position))

    def event(self,event,**kwargs):
        self.events.append(dict(stamp=rospy.get_time(),case=self.current,event=event,**kwargs))

    def goal(self,msg):
        p=msg.goal.target_pose.pose.position
        self.event('goal',id=msg.goal_id.id,x=p.x,y=p.y)

    def pose(self,msg):
        p=msg.pose.pose.position
        self.poses.append(dict(stamp=msg.header.stamp.to_sec(),case=self.current,x=p.x,y=p.y))

    def command(self,msg):
        self.commands.append(dict(stamp=rospy.get_time(),case=self.current,
            x=msg.linear.x,y=msg.linear.y,yaw=msg.angular.z))

    def set(self,name,seconds=1.2,**kwargs):
        self.current=name
        self.event('control',**kwargs)
        serialized=json.dumps(kwargs,sort_keys=True)
        self.ack=''
        self.control.publish(String(data=serialized))
        wait_for(lambda:self.ack==serialized,3,'synthetic command acknowledgment')
        time.sleep(seconds)

    def intervention(self,name,call,seconds=1.3):
        self.current=name
        self.event('intervention')
        call()
        time.sleep(seconds)

    def active(self,seconds=5.):
        wait_for(lambda:self.states and self.states[-1]['goal_id'],seconds,'following goal')

    def screenshot(self):
        try:
            ws=subprocess.check_output(['xwininfo','-root','-tree'],timeout=4).decode()
            row=re.search(r'^\s*(0x[0-9a-f]+).*"following\.rviz.*RViz',ws,re.M)
            if row:
                subprocess.run(['import','-window',row[1],str(self.out/'live-following.png')],timeout=8,check=True)
        except (OSError,subprocess.SubprocessError) as err:
            self.event('screenshot_error',error=repr(err))

    def run(self,moving,visual):
        wait_for(lambda:self.states and self.poses and self.control.get_num_connections() and
                 self.hazard.get_num_connections()>=2,35,'reference and following graph')
        pubs,subs,services=rospy.get_master().getSystemState()[2]
        (self.out/'ros-graph.json').write_text(json.dumps(dict(publishers=pubs,subscribers=subs,services=services),indent=2)+'\n')
        if (set(dict(pubs).get('/phase6/reference/validated_cmd_vel',[]))!={'/navigation_guard'}
                or set(dict(subs).get('/phase6/reference/validated_cmd_vel',[]))!={'/navigation_reference',rospy.get_name()}
                or rospy.has_param('/robot_description') or not rospy.get_param('/phase7/enabled')):
            raise RuntimeError('Reference isolation verification failed')
        cpu=node_cpu('/following')
        started=time.monotonic()
        x,y=self.poses[-1]['x'],self.poses[-1]['y']
        self.set('stationary',x=x+1.,y=y,visible=True)
        self.intervention('hazard-stationary',lambda:self.hazard.publish(Bool(True)),.40)
        self.hazard.publish(Bool(False))
        self.set('moving-away',1.5,vx=.14)
        self.set('slow-target',1.2,vx=0.)
        self.set('temporary-occlusion',.55,visible=False)
        self.set('reacquisition',1.5,visible=True)
        self.active()
        if visual:
            self.screenshot()
        self.intervention('hazard-active',lambda:self.hazard.publish(Bool(True)))
        self.hazard.publish(Bool(False))
        self.set('noisy-target',1.3,noise=.015)
        self.set('confidence-drop',confidence=.3)
        self.set('confidence-intermittent',1.5,confidence=.95,intermittent=True)
        self.set('delayed-observation',delay=.80,intermittent=False)
        self.set('image-only',delay=0.,metric=False)
        self.set('conflicting-id',metric=True,target_id='different-track')
        self.set('valid-again',target_id='synthetic-child',noise=0.)
        self.intervention('localization-uncertain',lambda:rospy.set_param('/phase6/reference/uncertain',True))
        rospy.set_param('/phase6/reference/uncertain',False)
        self.set('pose-restored')
        self.intervention('sensor-loss',lambda:rospy.ServiceProxy('/phase6/enable_scan',SetBool)(False))
        rospy.ServiceProxy('/phase6/enable_scan',SetBool)(True)
        self.set('prepare-plan-hazard',0.,x=x+1.24,y=y,visible=True)
        try:
            wait_for(lambda:self.states and self.states[-1]['state']=='observation_position_planning',
                     2.5,'planning state')
            self.event('planning_window_seen')
        except RuntimeError:
            self.event('planning_window_missed')
        self.intervention('hazard-planning',lambda:self.hazard.publish(Bool(True)),.65)
        self.hazard.publish(Bool(False))
        self.set('local-reposition',14. if moving else 3.,x=x+1.18,y=y,visible=True)
        self.set('moving-toward',1.5,vx=-.13)
        self.set('direction-change',1.4,vx=0.,vy=.07)
        self.set('replacement-anchor',2.,x=x+1.46,y=y,vx=0.,vy=0.)
        try:
            self.active(3.)
            self.event('replacement_active_seen')
        except RuntimeError:
            self.event('replacement_active_missed')
        cursor=len(self.states)
        self.set('replacement-shift',0.,vx=.13,vy=0.)
        try:
            wait_for(lambda:any(r['reason']=='replacing_goal' for r in self.states[cursor:]),
                     3.5,'goal replacement transition')
            self.event('replacement_transition_seen')
        except RuntimeError:
            self.event('replacement_transition_missed')
        self.intervention('hazard-replacement-window',lambda:self.hazard.publish(Bool(True)),.75)
        self.hazard.publish(Bool(False))
        self.set('silence-anchor',1.7,vx=0.)
        self.set('publisher-silence',1.2,silent=True)
        self.set('publisher-restored',.75,silent=False)
        self.set('departed',1.4,visible=False,vx=0.,vy=0.)
        self.intervention('hazard-reacquire',lambda:self.hazard.publish(Bool(True)),.35)
        self.set('target-restored-under-hazard',.8,visible=True)
        self.hazard.publish(Bool(False))
        edge=(1.60,.20) if self.world=='realistic' else (.86,.55)
        self.set('near-furniture',2.,x=edge[0],y=edge[1],vy=.08)
        self.set('furniture-occlusion',.75,visible=False,vy=0.)
        self.set('inaccessible',3.1,x=3.5,y=3.4,visible=True)
        self.set('invalid-coordinate',1.2,x=12.)
        elapsed=time.monotonic()-started
        _,_,uri=rospy.get_master().lookupNode('/following')
        _,_,pid=xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
        rss=next(r for r in Path('/proc/{}/status'.format(pid)).read_text().splitlines() if r.startswith('VmRSS:'))
        return dict(config=rospy.get_param('/following'),wall_s=elapsed,cpu_pct=100*(node_cpu('/following')-cpu)/elapsed,rss=rss)

    def save(self):
        for name,rows in [('states',self.states),('pose',self.poses),('commands',self.commands),
                          ('observations',self.observations),('reference-target',self.reference),('events',self.events)]:
            write_csv(self.out/(name+'.csv'),rows)
        if self.poses:
            points=np.array([[p['x'],p['y']] for p in self.poses])
            registration=yaml.safe_load((ROOT/'config/localization_maps.yaml').read_text())[self.world]
            distances=clearance_profile(points,survey(ROOT,self.world),registration['world_to_map'])
            return dict(pose_excursion_m=float(np.max(np.linalg.norm(points-points[0],axis=1))),
                        survey_clearance_min_m=float(min(distances)),collision_entries=entries(distances<0),
                        near_entries=entries((distances>=0)&(distances<.08)))
        return {}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('world')
    parser.add_argument('--moving',action='store_true')
    parser.add_argument('--visual',action='store_true')
    args=parser.parse_args()
    port=os.environ.get('TODDLER_SIM_ROS_PORT')
    if not port or port=='11311' or os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:'+port:
        parser.error('Use a fresh loopback reference master')
    def configured():
        try:
            return rospy.get_param('/phase7/enabled',False)
        except (OSError,rospy.ROSException):
            return False
    wait_for(configured,30,'following launch')
    rospy.init_node('following_trial')
    capture=Capture(args.output,args.world)
    report=dict(world=args.world,moving=args.moving,complete=False)
    try:
        report.update(capture.run(args.moving,args.visual))
        report['complete']=True
    except Exception as ex:
        report['error']=repr(ex)
    finally:
        capture.hazard.publish(Bool(True))
        time.sleep(.15)
        report.update(capture.save())
        (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    if not report['complete']:
        raise SystemExit(report['error'])


if __name__=='__main__':
    main()
