#!/usr/bin/env python3
"""Isolated fault tests for manager, dashboard and perception input loss."""
import argparse
import json
from pathlib import Path
import socket
import subprocess
import time
import xmlrpc.client

import rosgraph
import rosnode
import rospy
from std_msgs.msg import Bool, Header
from toddler_sim.msg import CaregiverEvent, MonitoringEvent

from following_trial import Capture
from measure_motion import wait_for


def reachable(name):
    try:
        uri=rosgraph.Master(rospy.get_name()).lookupNode(name)
        return xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())[0]==1
    except (OSError,rosgraph.MasterError,xmlrpc.client.Error):
        return False


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('case',choices=('manager','dashboard','perception','required_perception','planner','delayed_start'))
    parser.add_argument('--dashboard-port', default='18239')
    args=parser.parse_args()
    socket.setdefaulttimeout(2.)
    rospy.init_node('phase9a_trial')
    if (rospy.get_param('/phase9a/mode','')!='virtual' or rospy.has_param('/robot_description')
            or not rospy.get_param('/phase9a/jethexa_disarmed',False)):
        raise RuntimeError('Use the isolated reference launch')
    cap=Capture(args.directory,'realistic')
    records=[]
    sub=rospy.Subscriber('/hri/caregiver',CaregiverEvent,records.append)
    monitor=rospy.Publisher('/phase9a/perception/event',MonitoringEvent,queue_size=2)
    result=dict(case=args.case,complete=False)
    child=None
    try:
        wait_for(lambda:cap.states and cap.poses and cap.control.get_num_connections(),18,'reference graph')
        x,y=cap.poses[-1]['x'],cap.poses[-1]['y']
        cap.set('anchor',.8,x=x+1.,y=y,visible=True)
        cap.set('approach',2.,vx=.14)
        cap.set('settle',.2,vx=0.)
        cap.active(6.)
        active=cap.states[-1]['goal_id']
        result['active_before']=bool(active)
        if args.case in ('required_perception','planner'):
            node='/synthetic_target' if args.case=='required_perception' else '/move_base'
            start=time.monotonic()
            ros_stamp=rospy.get_time()
            sent,_=rosnode.kill_nodes([node])
            assert node in sent
            wait_for(lambda:not reachable('/navigation_reference'),25,'required-node stack shutdown')
            samples=[r for r in cap.commands if r['stamp']>=ros_stamp+.65]
            late=sum(any(r[k] for k in ('x','y','yaw')) for r in samples)
            result.update(recovery='full_system_restart',
                          reference_shutdown_wall_s=time.monotonic()-start,
                          late_samples=len(samples),late_nonzero=late)
            assert not late
            result['complete']=True
            return
        if args.case=='perception':
            cap.set('publisher-silence',1.4,silent=True)
            cap.set('publisher-restored',1.3,silent=False,visible=True)
            assert any(s['state']=='target_lost' for s in cap.states if s['case']=='publisher-silence')
            assert any(s['target_x'] is not None for s in cap.states if s['case']=='publisher-restored')
            result.update(recovery='no_restart_after_publication_restored')
            start=next(r['stamp'] for r in cap.events if r['case']=='publisher-silence' and r['event']=='control')
            samples=[r for r in cap.commands if start+.65<=r['stamp']<=start+1.3]
        else:
            delayed=args.case=='delayed_start'
            node='/phase9a_console' if args.case=='dashboard' else '/hri_manager'
            if delayed:
                assert not reachable(node)
            else:
                sent,_=rosnode.kill_nodes([node])
                assert node in sent
                # rosnode kill requests shutdown without removing master registration.
                wait_for(lambda:not reachable(node),7,'component termination')
            cap.intervention('hazard',lambda:cap.hazard.publish(Bool(data=True)),1.0)
            start=next(r['stamp'] for r in cap.events if r['case']=='hazard' and r['event']=='intervention')
            samples=[r for r in cap.commands if start+.65<=r['stamp']<=start+1.]
            assert any(s['state']=='hazard_inhibition' for s in cap.states)
            # Delay the restart while leaving the original guard and hazard source active.
            time.sleep(1.1)
            if delayed:
                command=['roslaunch',str(Path(__file__).resolve().parents[1]/'launch/hri.launch'),'asr_backend:=vosk',
                         'output:='+str(args.directory),'audio_inbox:='+str(args.directory/'inbox')]
            elif args.case=='manager':
                command=['rosrun','toddler_sim','hri_manager.py','__name:=hri_manager']
            else:
                command=['rosrun','toddler_sim','phase9a_console.py','__name:=phase9a_console',
                         '_dashboard:=true','_port:='+args.dashboard_port,
                         '_output:='+str(args.directory/'restart')]
            with (args.directory/'restart-process.txt').open('w') as log:
                child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
            wait_for(lambda:child.poll() is None and reachable(node),
                     12,'component restart')
            # A process's XML-RPC endpoint opens before its subscribers connect.
            # Wait for ROS graph registration as well as the restarted process.
            topic='/hri/caregiver' if args.case=='dashboard' else '/hri/monitoring'
            def registered():
                subscribers=dict(rosgraph.Master(rospy.get_name()).getSystemState()[1])
                return node in subscribers.get(topic,[])
            wait_for(registered,6,'restart subscriptions')
            wait_for(lambda:monitor.get_num_connections(),4,'monitoring adapter subscriber')
            time.sleep(.6)
            msg=MonitoringEvent(header=Header(stamp=rospy.Time.now()),id='post-restart-probe',
                                synthetic=True,event_type='risky_action',severity=2,confidence=.98)
            monitor.publish(msg)
            wait_for(lambda:any(r.id==msg.id for r in records),5,'post-restart caregiver event')
            if args.case=='dashboard':
                wait_for(lambda:(args.directory/'restart'/'system-resources.csv').exists(),5,'console recording')
            result['recovery']='delayed_initial_start' if delayed else 'controlled_component_restart'
        result['late_samples']=len(samples)
        result['late_nonzero']=sum(any(r[k] for k in ('x','y','yaw')) for r in samples)
        assert samples and not result['late_nonzero']
        result['cancelled_active_goal']=any(r['event']=='cancel' and r.get('id')==active for r in cap.events)
        assert result['cancelled_active_goal']
        result['complete']=True
    except Exception as exc:
        result['error']=repr(exc)
        raise
    finally:
        if child is not None:
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        cap.save()
        sub.unregister()
        (args.directory/'report.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    main()
