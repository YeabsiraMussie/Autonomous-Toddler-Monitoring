#!/usr/bin/env python3
"""Run isolated stationary ROS navigation experiments and retain measurements."""
import argparse
import csv
import json
import math
import os
import re
import subprocess
from pathlib import Path
import time
import xmlrpc.client

import actionlib
import numpy as np
import rospy
import yaml
from actionlib_msgs.msg import GoalStatus
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import DeleteModel, SetModelState, SpawnModel
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from nav_msgs.srv import GetPlan
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool, Trigger
from tf2_msgs.msg import TFMessage

from evaluate_mapping import turn
from navigation_geometry import RADIUS, clearance, clearance_profile, dense, entries, survey
from mapping_trial import node_cpu
from measure_motion import wait_for
from qualification_metrics import compose_pose


DIAGNOSTIC = '/phase6/diagnostic/cmd_vel'
ROOT = Path(__file__).resolve().parents[1]


def stamped(x, y, yaw=0.):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    return p


def xy(pose):
    return pose.position.x, pose.position.y


def values(twist):
    return twist.linear.x, twist.linear.y, twist.angular.z


def write_csv(path, rows):
    if rows:
        fields = list(dict.fromkeys(k for row in rows for k in row))
        with path.open('w') as output:
            writer = csv.DictWriter(output, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)


def map_value(grid, point):
    origin = grid.info.origin.position
    i = math.floor((point[0]-origin.x)/grid.info.resolution)
    j = math.floor((point[1]-origin.y)/grid.info.resolution)
    if 0 <= i < grid.info.width and 0 <= j < grid.info.height:
        return grid.data[i+j*grid.info.width]
    return -2


class Trial:
    def __init__(self, output, world, virtual):
        self.output, self.world, self.virtual = output,world,virtual
        self.map = self.planning_map = self.global_grid = self.local_grid = self.pose = self.status = None
        self.progress = []
        self.commands = []
        self.paths = []
        self.events = []
        self.plans = []
        self.points = []
        self.cases = []
        self.scans = []
        self.costmap_ticks = []
        self.body = []
        self.tf_authorities = {}
        self.boxes = survey(ROOT, world)
        registration = yaml.safe_load((ROOT/'config/localization_maps.yaml').read_text())[world]
        self.alignment = registration['world_to_map']
        self.nominal = registration['nominal_world_to_map']
        pose_topic = '/phase6/reference/pose' if virtual else '/amcl_pose'
        self.subs = [
            rospy.Subscriber('/map', OccupancyGrid, self.store, 'map'),
            rospy.Subscriber('/phase6/planning_map', OccupancyGrid, self.store, 'planning_map'),
            rospy.Subscriber('/move_base/global_costmap/costmap', OccupancyGrid, self.store, 'global_grid'),
            rospy.Subscriber('/move_base/local_costmap/costmap', OccupancyGrid, self.store, 'local_grid'),
            rospy.Subscriber(pose_topic, PoseWithCovarianceStamped, self.store, 'pose'),
            rospy.Subscriber('/motion/status', String, self.supervisor),
            rospy.Subscriber('/simulation/ground_truth/odom', Odometry, self.truth),
            rospy.Subscriber('/tf', TFMessage, self.transforms),
            rospy.Subscriber('/tf_static', TFMessage, self.transforms),
            rospy.Subscriber('/phase6/obstacle_scan', LaserScan, self.scan),
            rospy.Subscriber(DIAGNOSTIC, Twist, self.command),
            rospy.Subscriber('/move_base/NavfnROS/plan', RosPath, self.path, 'global'),
            rospy.Subscriber('/move_base/DWAPlannerROS/local_plan', RosPath, self.path, 'local'),
        ]
        self.client = actionlib.SimpleActionClient('/move_base',MoveBaseAction)
        self.make_plan = rospy.ServiceProxy('/move_base/make_plan',GetPlan)
        self.scan_gate = rospy.ServiceProxy('/phase6/enable_scan',SetBool)

    def store(self, msg, name):
        setattr(self,name,msg)
        if name in ('global_grid','local_grid'):
            self.costmap_ticks.append(dict(layer=name,sim=rospy.get_time(),stamp=msg.header.stamp.to_sec(),
                wall=time.monotonic(),width=msg.info.width,height=msg.info.height,resolution=msg.info.resolution))
        if name=='pose':
            x,y=xy(msg.pose.pose)
            q=msg.pose.pose.orientation
            self.progress.append(dict(sim=msg.header.stamp.to_sec(),wall=time.monotonic(),x=x,y=y,
                                      yaw=math.atan2(2*q.w*q.z,1-2*q.z*q.z)))

    def truth(self, msg):
        x,y=xy(msg.pose.pose)
        self.body.append(dict(sim=msg.header.stamp.to_sec(),x=x,y=y))

    def transforms(self,msg):
        source=msg._connection_header.get('callerid')
        for edge in msg.transforms:
            if edge.header.frame_id=='map' and edge.child_frame_id=='odom':
                self.tf_authorities.setdefault('map_to_odom',set()).add(source)

    def supervisor(self, msg):
        self.status = json.loads(msg.data)
        self.event('supervisor', self.status)

    def event(self, name, data=None):
        self.events.append(dict(event=name,sim=rospy.get_time(),wall=time.monotonic(),data=data))

    def command(self, msg):
        x,y,yaw=values(msg)
        self.commands.append(dict(sim=rospy.get_time(),wall=time.monotonic(),x=x,y=y,yaw=yaw))

    def scan(self, msg):
        self.scans.append(dict(sim=rospy.get_time(),stamp=msg.header.stamp.to_sec(),
                               rays=len(msg.ranges),nan=sum(math.isnan(r) for r in msg.ranges)))

    def path(self, msg, kind):
        self.paths.append(dict(kind=kind,sim=rospy.get_time(),
                               points=[xy(p.pose) for p in msg.poses]))

    def check(self):
        if not self.virtual and (not self.status or self.status['phase']!='idle'
                                 or self.status['latch'] or self.status['source']):
            raise RuntimeError('Supervisor no longer reports a disarmed standing hold')

    def observe(self, duration):
        start=rospy.get_time()
        wall=time.monotonic()+max(15.,duration*6.)
        def elapsed():
            self.check()
            if time.monotonic()>wall:
                raise RuntimeError('Simulation observation timed out')
            return rospy.get_time()-start>=duration
        wait_for(elapsed,max(16.,duration*6.+1),'simulation observation')

    def graph(self):
        publishers, subscribers, services = rospy.get_master().getSystemState()[2]
        pubs, subs = dict(publishers),dict(subscribers)
        expected = {rospy.get_name(), '/navigation_reference'} if self.virtual else {rospy.get_name()}
        if '/navigation_guard' in subs.get(DIAGNOSTIC,[]):
            expected = {rospy.get_name(),'/navigation_guard'}
        leaked = sorted(k for k,v in pubs.items() if '/move_base' in v and k.endswith('cmd_vel') and k!=DIAGNOSTIC)
        actual = set(subs.get(DIAGNOSTIC,[]))
        tf={k:sorted(v) for k,v in self.tf_authorities.items()}
        report=dict(publishers=publishers,subscribers=subscribers,services=services,leaked=leaked,
                    diagnostic_subscribers=sorted(actual),tf_authorities=tf)
        (self.output/'ros-graph.json').write_text(json.dumps(report,indent=2)+'\n')
        physical = '/jethexa_controller' in {n for _,ns in subscribers+publishers for n in ns}
        if (set(pubs.get(DIAGNOSTIC,[]))!={'/move_base'} or actual!=expected or leaked
                or (self.virtual and physical)
                or tf.get('map_to_odom')!=['/navigation_reference' if self.virtual else '/amcl']):
            raise RuntimeError('Navigation velocity isolation graph mismatch')
        if not self.virtual and rospy.ServiceProxy('/motion/authorize_navigation',Trigger)().success:
            raise RuntimeError('Unexpected navigation authorization')

    def initialize(self):
        if self.virtual:
            wait_for(lambda:self.pose and self.map,35,'virtual pose and saved map')
        else:
            pub=rospy.Publisher('/initialpose',PoseWithCovarianceStamped,queue_size=1)
            wait_for(lambda:self.map and self.status and self.status['phase']=='idle'
                     and pub.get_num_connections(),65,'saved map and disarmed standing')
            self.check()
            spawn=rospy.get_param('/phase5/spawn')
            x,y,yaw=compose_pose(self.nominal,[float(v) for v in spawn])
            msg=PoseWithCovarianceStamped()
            msg.header.frame_id='map'
            msg.header.stamp=rospy.Time.now()
            msg.pose.pose=stamped(x,y,yaw).pose
            for i,var in ((0,.25**2),(7,.25**2),(35,.35**2)):
                msg.pose.covariance[i]=var
            pub.publish(msg)
            update=rospy.ServiceProxy('/request_nomotion_update',Empty)
            for _ in range(12):
                update()
                self.observe(.25)
            pub.unregister()
        wait_for(lambda:self.pose and self.planning_map and self.global_grid and self.local_grid,
                 40,'pose, planning map and both costmaps')
        if tuple(100 if v<0 else v for v in self.map.data)!=tuple(self.planning_map.data):
            raise RuntimeError('Planning map differs from the registered occupancy mask')
        self.event('unknown_mask_verified',sum(v<0 for v in self.map.data))
        rospy.wait_for_service('/move_base/make_plan', timeout=10)
        self.graph()

    def plan(self,name,start,goal):
        self.check()
        a=PoseStamped() if start is None else stamped(*start)
        b=stamped(*goal)
        begin=time.monotonic()
        try:
            pts=[xy(p.pose) for p in self.make_plan(a,b,0.).plan.poses]
            error=''
        except rospy.ServiceException as exc:
            pts,error=[],str(exc)
        latency=time.monotonic()-begin
        start_xy=xy(self.pose.pose.pose) if start is None else start[:2]
        dense_points=dense(np.array(pts)) if pts else np.empty((0,2))
        row=dict(case=name,start_x=start_xy[0],start_y=start_xy[1],goal_x=goal[0],goal_y=goal[1],
                 goal_cell=map_value(self.map,goal),goal_cost=map_value(self.global_grid,goal),
                 navfn_returned=bool(pts),wall_s=latency,points=len(pts),error=error,
                 path_m=sum(math.hypot(x-u,y-v) for (x,y),(u,v) in zip(pts[1:],pts)),
                 endpoint_error_m=math.hypot(pts[-1][0]-goal[0],pts[-1][1]-goal[1]) if pts else None,
                 clearance_m=clearance(dense_points,self.boxes,self.alignment),
                 touches_unknown_or_occupied=sum(map_value(self.map,p)!=0 for p in dense_points))
        self.plans.append(row)
        self.points.extend(dict(case=name,index=i,x=x,y=y) for i,(x,y) in enumerate(pts))

    def plans_from_map(self):
        x,y=xy(self.pose.pose.pose)
        for name,goal in [('short',(x+.45,y,0)),('short-repeat',(x+.45,y,0)),
                          ('long',(1.16,.28,0)),('around-furniture',(-1.14,.77,1.2)),
                          ('near-obstacle',(1.95,0,0)),('southeast',(1.25,-.95,-1.6)),
                          ('narrow-or-occluded',(.0,-1.6,-1.57)),('outside',(4.,4.,0)),('outside-grid',(20.,20.,0))]:
            self.plan(name,None,goal)
        for name, value in [('occupied',100),('unknown',-1)]:
            grid=self.map
            indices=[i for i,v in enumerate(grid.data) if v==value]
            ox,oy=xy(grid.info.origin)
            res=grid.info.resolution
            choices=[(ox+(i%grid.info.width+.5)*res,oy+(i//grid.info.width+.5)*res,0) for i in indices]
            goal=min(choices,key=lambda p:math.hypot(p[0]-x,p[1]-y))
            self.plan(name,None,goal)
        self.plan('independent-start-a',(-.4,-.3,1.57),(.65,.54,-.5))
        self.plan('independent-start-b',(.3,.4,-1.57),(-.80,-.6,2.0))
        self.plan('independent-heading',(-.4,-.3,-1.57),(.65,.54,.5))

    def screenshot(self):
        if not rospy.get_param('/phase6/visual',False):
            return
        try:
            windows=subprocess.check_output(['xwininfo','-root','-tree'],timeout=5).decode()
            match=re.search(r'^\s*(0x[0-9a-f]+).*"navigation(_reference)?\.rviz.*RViz',windows,re.M)
            if match:
                subprocess.run(['import','-window',match[1],str(self.output/'planning-rviz.png')],
                               check=True,timeout=12)
        except (OSError, subprocess.SubprocessError) as error:
            self.event('screenshot_error',str(error))

    def goal(self,name,destination,duration,terminal=False,intervene=None):
        goal=MoveBaseGoal(target_pose=stamped(*destination))
        goal.target_pose.header.stamp=rospy.Time.now()
        begin=rospy.get_time()
        i,j,k=len(self.commands),len(self.paths),len(self.progress)
        self.event('send_goal',dict(case=name,goal=destination))
        self.client.send_goal(goal)
        intervention=None
        try:
            if intervene:
                self.observe(.85)
                intervention=rospy.get_time()
                self.event('intervention',name)
                intervene()
            if terminal:
                deadline=time.monotonic()+max(20,duration*3)
                captured=False
                while rospy.get_time()-begin<duration and time.monotonic()<deadline:
                    self.check()
                    if self.client.get_state() in (GoalStatus.SUCCEEDED,GoalStatus.ABORTED,GoalStatus.REJECTED):
                        break
                    if name=='virtual-forward' and not captured and rospy.get_time()-begin>=1.5:
                        self.screenshot()
                        captured=True
                    time.sleep(.05)
            else:
                self.observe(duration)
                if name=='forward':
                    self.screenshot()
            state=self.client.get_state()
            cancel=rospy.get_time()
            self.event('cancel_goal',name)
            after=len(self.commands)
        finally:
            if self.client.get_state() in (GoalStatus.PENDING,GoalStatus.ACTIVE):
                self.client.cancel_goal()
        self.observe(1.05)
        rows=self.commands[i:after]
        zero=next((r['sim'] for r in self.commands[after:] if not any(r[k] for k in ('x','y','yaw'))),None)
        poses=np.array([[r['x'],r['y']] for r in self.progress[k:]]).reshape((-1,2))
        clear=clearance_profile(poses,self.boxes,self.alignment)
        block=rospy.get_param('/phase6/reference/block',[]) if self.virtual else []
        if block and len(poses):
            dx=np.abs(poses-np.array(block[:2]))-np.array(block[2:4])/2
            signed=np.linalg.norm(np.maximum(dx,0),axis=1)+np.minimum(np.max(dx,axis=1),0)
            clear=np.minimum(clear,signed-RADIUS)
        global_paths=[p for p in self.paths[j:] if p['kind']=='global' and p['points']]
        cross_track=None
        if self.virtual and len(poses) and global_paths:
            route=dense(np.array(global_paths[0]['points']))
            cross_track=float(np.max(np.min(np.linalg.norm(poses[:,None,:]-route[None,:,:],axis=2),axis=1)))
        later=[r for r in rows if intervention is not None and r['sim']>=intervention+1.]
        self.cases.append(dict(case=name,state=state,elapsed_sim_s=cancel-begin,commands=len(rows),
            nonzero_after_intervention_plus_1s=sum(any(r[k] for k in ('x','y','yaw')) for r in later) if
                intervention is not None else None,
            distinct_global_paths=len({tuple(p['points']) for p in global_paths}),
            nonzero=sum(any(r[k] for k in ('x','y','yaw')) for r in rows),
            max_translation=max([math.hypot(r['x'],r['y']) for r in rows]+[0.]),
            min_x=min([r['x'] for r in rows]+[0.]),max_y=max([abs(r['y']) for r in rows]+[0.]),
            max_yaw=max([abs(r['yaw']) for r in rows]+[0.]),
            global_paths=sum(r['kind']=='global' and bool(r['points']) for r in self.paths[j:]),
            local_paths=sum(r['kind']=='local' and bool(r['points']) for r in self.paths[j:]),
            cancel_zero_sim_s=None if zero is None else zero-cancel,
            trajectory_clearance_m=float(np.min(clear)) if len(clear) else None,
            cross_track_peak_m=cross_track,
            collision_entries=entries(clear<0) if self.virtual else None,
            near_collision_entries=entries((clear>=0)&(clear<.08)) if self.virtual else None,
            displacement_m=float(np.linalg.norm(poses[-1]-poses[0])) if len(poses)>1 else None))

    def obstacle(self,name,mx,my,size,height):
        # Map-to-world diagnostic placement uses the fixed Phase 5 registration.
        t=self.alignment
        center=turn(np.array([mx-t[0],my-t[1]]),-t[2])
        p=Pose()
        p.orientation.w=1.
        p.position.x,p.position.y=map(float,center)
        p.position.z=height/2
        xml=("<sdf version='1.6'><model name='block'><link name='body'><gravity>false</gravity>"
             "<kinematic>true</kinematic>{}</link></model></sdf>").format(''.join(
                 "<{0} name='b'><geometry><box><size>{1} {1} {2}</size></box></geometry></{0}>"
                 .format(kind,size,height) for kind in ('collision','visual')))
        response=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)(name,xml,'',p,'world')
        if not response.success:
            raise RuntimeError(response.status_message)
        return p

    def obstacle_trials(self):
        x,y=xy(self.pose.pose.pose)
        target=(x+.80,y,0.)
        for scenario, size, z, mx, my in [
                ('tall',.24,.42,x+.55,y),('low',.24,.045,x+.55,y),
                ('close-block',.38,.42,x+.53,y)]:
            name='phase6_'+scenario.replace('-','_')
            start=rospy.get_time()
            world_pose=self.obstacle(name,mx,my,size,z)
            self.event('spawn',dict(case=scenario,world_xy=xy(world_pose),x=mx,y=my,size=size,height=z))
            watch=[(mx-size/2,my),(mx-size/2+.04,my),(mx,my)]
            def cost():
                return max(map_value(self.global_grid,q) for q in watch)
            while rospy.get_time()-start<1.4 and cost()<100:
                self.observe(.10)
            marked=cost()>=100
            mark=rospy.get_time()-start if marked else None
            try:
                goal=(mx,my,0.) if scenario=='close-block' else target
                self.plan(scenario,None,goal)
                if scenario=='tall':
                    state=ModelState(model_name=name,pose=world_pose,reference_frame='world')
                    move=rospy.ServiceProxy('/gazebo/set_model_state',SetModelState)
                    def slide():
                        for step in range(5):
                            state.pose.position.y+=.11
                            moved=move(state)
                            self.event('obstacle_move',dict(step=step,success=moved.success,new_world_xy=xy(state.pose)))
                            self.observe(.20)
                    self.goal(scenario,goal,1.4,intervene=slide)
                    self.plan('after-obstacle-move',None,target)
                else:
                    self.goal(scenario,goal,1.4)
            finally:
                result=rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)(name)
                self.event('delete_obstacle',dict(case=scenario,success=result.success))
            clear_start=rospy.get_time()
            while rospy.get_time()-clear_start<1.6 and cost()>=100:
                self.observe(.10)
            self.event('costmap_response',dict(case=scenario,marked=marked,mark_sim_s=mark,
                       cleared=cost()<100,clear_sim_s=rospy.get_time()-clear_start if marked and cost()<100 else None))

    def execute(self, obstacles):
        self.initialize()
        crawl=rospy.get_param('/phase6/crawl',False)
        control_rate=rospy.get_param('/move_base/controller_frequency')
        horizon=rospy.get_param('/move_base/DWAPlannerROS/sim_time')
        self.event('planner_profile',dict(crawl=crawl,controller_hz=control_rate,rollout_s=horizon))
        if crawl and (control_rate!=4. or horizon!=4.):
            raise RuntimeError('Crawl profile did not reach move_base and DWA')
        body_start=len(self.body)
        wall, sim, cpu = time.monotonic(),rospy.get_time(),node_cpu('/move_base')
        self.plans_from_map()
        x,y=xy(self.pose.pose.pose)
        if self.virtual:
            for name,target,duration in [('virtual-forward',(x+.26,y,0.),40),
                     ('virtual-side',(x+.28,y+.23,0.),45),('virtual-invalid',(4.,4.,0.),8)]:
                self.goal(name,target,duration,terminal=True)
            x,y=xy(self.pose.pose.pose)
            self.goal('virtual-cancel',(x+.65,y,0.),2.)
            rospy.set_param('/phase6/reference/block',[x+.50,y,.25,.56])
            try:
                self.observe(.85)
                self.goal('virtual-blocked',(x+.50,y,0.),3.)
            finally:
                rospy.set_param('/phase6/reference/block',[])
            self.observe(1.)
            self.plan('virtual-route-cleared',None,(x+.45,y,0.))
            pose_gate=rospy.ServiceProxy('/phase6/reference/localized',SetBool)
            pose_gate(False)
            try:
                self.observe(1.0)
                self.goal('virtual-localization-loss',(x+.45,y,0.),3.)
            finally:
                pose_gate(True)
            self.observe(.8)
            self.goal('virtual-after-localization-return',(x+.16,y,0.),26,terminal=True)
        else:
            for name,goal in [('forward',(x+.70,y,0.)),('turn',(x,y,1.1)),
                              ('lateral',(x,y+.64,0.)),('combined',(x+.64,y+.37,.8))]:
                self.goal(name,goal,2.)
            self.goal('invalid-goal',(4.,4.,0.),5.,terminal=True)
            if obstacles:
                self.obstacle_trials()
            try:
                self.goal('scan-loss-active',(x+.65,y,0.),1.5,intervene=lambda:self.scan_gate(False))
                self.goal('missing-scan',(x+.65,y,0.),2.)
            finally:
                self.scan_gate(True)
        elapsed=time.monotonic()-wall
        _,_,uri=rospy.get_master().lookupNode('/move_base')
        _,_,pid=xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
        rss=next(line.strip() for line in Path('/proc/{}/status'.format(pid)).read_text().splitlines()
                 if line.startswith('VmRSS:'))
        received=self.body[body_start:]
        drift=max((math.hypot(r['x']-received[0]['x'],r['y']-received[0]['y']) for r in received),default=None)
        return dict(crawl=crawl,controller_hz=control_rate,rollout_s=horizon,body_excursion_m=drift,wall_s=elapsed,sim_s=rospy.get_time()-sim,rtf=(rospy.get_time()-sim)/elapsed,
                    cpu_pct=100*(node_cpu('/move_base')-cpu)/elapsed,rss=rss)

    def save(self):
        write_csv(self.output/'global.csv',self.plans)
        write_csv(self.output/'path_points.csv',self.points)
        write_csv(self.output/'velocity.csv',self.commands)
        write_csv(self.output/'goals.csv',self.cases)
        write_csv(self.output/'pose.csv',self.progress)
        write_csv(self.output/'gazebo_body.csv',self.body)
        write_csv(self.output/'scan_timing.csv',self.scans)
        write_csv(self.output/'costmap_timing.csv',self.costmap_ticks)
        for name, data in [('events',self.events),('paths',self.paths)]:
            (self.output/(name+'.json')).write_text(json.dumps(data)+'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--world',choices=('simple','realistic'),required=True)
    parser.add_argument('--virtual',action='store_true')
    parser.add_argument('--obstacles',action='store_true')
    args=parser.parse_args()
    port=os.environ.get('TODDLER_SIM_ROS_PORT','11425')
    if port=='11311' or os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:'+port:
        parser.error('Use the dedicated loopback simulation master')
    args.output.mkdir(parents=True,exist_ok=True)
    def configured():
        try:
            return rospy.has_param('/phase6/mode')
        except (OSError,rospy.ROSException):
            return False
    wait_for(configured,35,'isolated navigation launch')
    rospy.init_node('navigation_trial')
    expected='virtual' if args.virtual else 'stationary_jethexa'
    if rospy.get_param('/phase6/mode')!=expected:
        parser.error('Navigation launch mode does not match the trial')
    trial=Trial(args.output,args.world,args.virtual)
    result=dict(complete=False,world=args.world,mode=expected)
    try:
        result.update(trial.execute(args.obstacles))
        result['complete']=True
    except Exception as exc:
        result['error']=repr(exc)
    finally:
        trial.client.cancel_all_goals()
        trial.save()
        (args.output/'report.json').write_text(json.dumps(result,indent=2)+'\n')
    if not result['complete']:
        raise SystemExit(result['error'])


if __name__=='__main__':
    main()
