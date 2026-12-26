#!/usr/bin/env python3
"""Optional pinned pedsim_ros adapter. No goals or internal forces reach planner."""
import math
import threading
import time
from collections import OrderedDict
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, Vector3, PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Empty
from nav_msgs.msg import Odometry
from onboard_detector.msg import DynamicObstacles
from pedsim_msgs.msg import AgentStates
from plan_manage.msg import SocialSceneState

MAX_PEDESTRIANS = 5  # ConvexCorridor::kMaxPedestrians

def goal_token(msg):
    p = msg.pose.position
    q = msg.pose.orientation
    return '%d:%d:%d:%s:%.9g:%.9g:%.9g:%.9g:%.9g:%.9g:%.9g' % (
        msg.header.seq, msg.header.stamp.secs, msg.header.stamp.nsecs,
        msg.header.frame_id, p.x, p.y, p.z, q.x, q.y, q.z, q.w)

def fresh(stamp, now, age=.5):
    delta=(now-stamp).to_sec()
    return stamp.to_sec()>0 and 0<=delta<=age


def pedestrian_values(msg):
    people=sorted((a for a in msg.agent_states if a.type != 2), key=lambda a: a.id)
    if len(people)>MAX_PEDESTRIANS: raise ValueError('at most five pedestrians supported')
    if len({a.id for a in people})!=len(people): raise ValueError('duplicate pedestrian id')
    result=[]
    for a in people:
        if a.header.frame_id!=msg.header.frame_id or abs((a.header.stamp-msg.header.stamp).to_sec())>.05:
            raise ValueError('inconsistent agent header')
        p=a.pose.position;v=a.twist.linear
        if not all(math.isfinite(x) for x in [p.x,p.y,p.z,v.x,v.y,v.z]): raise ValueError('nonfinite agent')
        result.append((p,v))
    return result


class Bridge:
    def __init__(self):
        self.lock=threading.Lock();self.odoms=OrderedDict();self.inputs=OrderedDict();self.agents=OrderedDict()
        self.started=False;self.failed=False;self.last_now=None;self.last_pair=None
        self.simulation_time=rospy.get_param('/use_sim_time',False)
        self.last_input_received=None;self.last_agents_received=None
        self.last_input_stamp=None;self.last_agents_stamp=None
        self.last_watchdog_wall=time.monotonic();self.watchdog_gap_wall=None
        self.scene_revision=None;self.scene_cutoff=0;self.last_output=0
        self.auto_start=rospy.get_param('~auto_start',False)
        self.editor_required=rospy.get_param('~scene_editor_required',False)
        # Read readiness and startup mode from the same latched state.
        self.editor_ready=False
        self.editor_start_on_goal=False
        self.editor_goal_ack=None
        self.editor_state_sub=rospy.Subscriber('/pedsim_scene/state',SocialSceneState,self.on_editor_state,queue_size=1)
        self.editor_goal_ack_sub=rospy.Subscriber('/pedsim_scene/goal_ack',String,self.on_editor_goal_ack,queue_size=1)
        self.goal_time=None;self.goal_key=None;self.guard_state='';self.release_attempted=False;self.workflow_state=''
        self.status_pub=rospy.Publisher('~status',String,queue_size=1,latch=True)
        self.goal_sub=rospy.Subscriber('/move_base_simple/goal',PoseStamped,self.on_goal,queue_size=1)
        self.guard_sub=rospy.Subscriber('/pedsim_simulator/guard_status',String,self.on_guard,queue_size=1)
        self.tf=tf2_ros.TransformBroadcaster()
        self.pub=rospy.Publisher('/onboard_detector/dynamic_obstacles_info',DynamicObstacles,queue_size=1)
        self.odom_sub=rospy.Subscriber('/sim_odom',Odometry,self.on_odom,queue_size=20)
        self.input_sub=rospy.Subscriber('/pedsim_simulator/robot_input',Odometry,self.on_input,queue_size=20)
        self.agent_sub=rospy.Subscriber('/pedsim_simulator/simulated_agents',AgentStates,self.on_agents,queue_size=20)
        self.timer=rospy.Timer(rospy.Duration(.1),self.watchdog)

    def on_goal(self,msg):
        with self.lock:
            if self.goal_time is None and not self.started:
                self.goal_time=rospy.Time.now()
                self.goal_key=goal_token(msg)

    def on_editor_state(self,msg):
        with self.lock:
            self.editor_ready=msg.ready
            self.editor_start_on_goal=msg.start_on_goal

    def on_editor_goal_ack(self,msg):
        with self.lock:
            self.editor_goal_ack=msg.data

    def on_guard(self,msg):
        with self.lock:
            self.guard_state=msg.data.split()[0].replace('state=','',1) if msg.data.split() else ''
            if self.guard_state.startswith('LATCHED_'):self.fault('upstream '+self.guard_state)

    def fault(self,reason):
        if not self.failed:
            rospy.logwarn('pedsim input fault: %s; restart this round',reason)
            now=rospy.Time.now();wall=time.monotonic()
            def ros_age(stamp):
                return 'NA' if stamp is None else '%.3f'%(now-stamp).to_sec()
            def wall_age(stamp):
                return 'NA' if stamp is None else '%.3f'%(wall-stamp)
            odom=next(reversed(self.odoms.values())) if self.odoms else None
            rospy.logwarn(
                'pedsim fault evidence: pair_age_ros=%s odom_age_ros=%s '
                'input_stamp_age_ros=%s agents_stamp_age_ros=%s '
                'input_rx_age_wall=%s agents_rx_age_wall=%s watchdog_gap_wall=%s '
                'pending_input=%d pending_agents=%d odom_history=%d '
                'scene_revision=%s last_output=%d guard=%s',
                ros_age(self.last_pair),ros_age(odom.header.stamp if odom else None),
                ros_age(getattr(self,'last_input_stamp',None)),
                ros_age(getattr(self,'last_agents_stamp',None)),
                wall_age(getattr(self,'last_input_received',None)),
                wall_age(getattr(self,'last_agents_received',None)),
                getattr(self,'watchdog_gap_wall',None),len(self.inputs),len(self.agents),
                len(self.odoms),self.scene_revision,self.last_output,getattr(self,'guard_state',''))
        self.failed=True

    def workflow(self,now):
        if self.failed: state='FAULT_RESTART_ROUND'
        elif self.started: state='RUNNING'
        elif self.goal_time is None: state='WAIT_GOAL'
        elif self.editor_required and not self.editor_ready: state='WAIT_EDITOR_READY'
        elif (self.editor_required and self.editor_start_on_goal and
              (self.goal_key is None or self.editor_goal_ack != self.goal_key)):
            state='WAIT_EDITOR_START'
        elif not self.odoms: state='WAIT_PLANT'
        else:
            odom=next(reversed(self.odoms.values()))
            ready=fresh(odom.header.stamp,now) and odom.header.stamp>=self.goal_time and self.guard_state=='PAUSED_READY'
            state='WAIT_INPUT' if not ready else 'READY'
            if self.auto_start and ready and not self.release_attempted:
                # Exactly one attempt; no retry can clear a true guard latch.
                self.release_attempted=True
                try:
                    rospy.wait_for_service('/pedsim_simulator/unpause_simulation',timeout=.2)
                    rospy.ServiceProxy('/pedsim_simulator/unpause_simulation',Empty)()
                    state='WAIT_PAIRED_OUTPUT'
                except (rospy.ROSException,rospy.ServiceException):self.fault('initial unpause failed');state='FAULT_RESTART_ROUND'
            elif self.release_attempted:state='WAIT_PAIRED_OUTPUT'
        if state!=self.workflow_state:
            self.workflow_state=state;self.status_pub.publish(String(state));rospy.loginfo('pedsim: %s',state)

    def now_checked(self,stamp=None):
        now=rospy.Time.now()
        if self.last_now is not None and now<self.last_now:
            self.fault('ROS clock rollback');self.last_now=now;return now
        if stamp is not None and getattr(self,'simulation_time',False) and 0<(stamp-now).to_sec()<=.05:
            # /clock and source messages use separate connections. Briefly wait
            # for our clock callback, then apply the original freshness rules.
            deadline=time.monotonic()+.05
            while now<stamp and time.monotonic()<deadline and not rospy.is_shutdown():
                previous=now;time.sleep(.001);now=rospy.Time.now()
                if now<previous:self.fault('ROS clock rollback');break
        self.last_now=now
        return now

    def store(self,queue,key,msg):
        if key in queue and queue[key]!=msg:self.fault('conflicting duplicate batch');return
        queue[key]=msg
        if len(queue)>32:self.fault('pairing queue overflow');queue.popitem(last=False)

    def on_odom(self,msg):
        with self.lock:
            now=self.now_checked(msg.header.stamp);p=msg.pose.pose.position;q=msg.pose.pose.orientation
            if msg.header.frame_id!='world' or not fresh(msg.header.stamp,now) or not all(math.isfinite(x) for x in [p.x,p.y,p.z,q.x,q.y,q.z,q.w]):
                self.fault('invalid/stale robot odometry');return
            if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>1e-3:self.fault('invalid robot quaternion');return
            # Old odom is needed for exact input-stamp pairing, not latest pose.
            for key,old in list(self.odoms.items()):
                if not fresh(old.header.stamp,now):del self.odoms[key]
            self.store(self.odoms,msg.header.stamp.to_nsec(),msg)
            t=TransformStamped();t.header=msg.header;t.child_frame_id='pedsim_user'
            t.transform.translation.x=p.x;t.transform.translation.y=p.y;t.transform.rotation=q
            self.tf.sendTransform(t)
            self.match(now)

    def on_input(self,msg):
        with self.lock:
            self.last_input_received=time.monotonic();self.last_input_stamp=msg.header.stamp
            now=self.now_checked(msg.header.stamp)
            try:
                parts=msg.child_frame_id.split(':')
                if len(parts) not in (1,2) or any(not p.isdecimal() for p in parts):raise ValueError()
                key=int(parts[0]);revision=int(parts[1]) if len(parts)==2 else None
            except ValueError:self.fault('malformed batch/version evidence');return
            if key<=0:self.fault('invalid batch timestamp');return
            if key<self.scene_cutoff or key<=self.last_output:return
            if msg.header.frame_id!='world' or not fresh(msg.header.stamp,now):self.fault('invalid/stale used-TF evidence');return
            if revision is not None:
                if self.scene_revision is not None and revision<self.scene_revision:return
                if self.scene_revision is None or revision>self.scene_revision:
                    self.scene_revision=revision;self.scene_cutoff=key
                    # Keep new agents which arrived before their evidence. Odom
                    # history still proves the exact robot input used by them.
                    self.inputs=OrderedDict((k,v) for k,v in self.inputs.items() if k>=key)
                    self.agents=OrderedDict((k,v) for k,v in self.agents.items() if k>=key)
            elif self.scene_revision is not None:self.fault('scene version disappeared');return
            self.store(self.inputs,key,msg);self.match(now)

    def on_agents(self,msg):
        with self.lock:
            self.last_agents_received=time.monotonic();self.last_agents_stamp=msg.header.stamp
            now=self.now_checked(msg.header.stamp)
            key=msg.header.stamp.to_nsec()
            if key<self.scene_cutoff or key<=self.last_output:return
            if msg.header.frame_id!='world' or not fresh(msg.header.stamp,now):self.fault('invalid/stale agent batch');return
            try:pedestrian_values(msg)
            except ValueError:self.fault('invalid pedestrian values');return
            self.store(self.agents,key,msg);self.match(now)

    def match(self,now):
        if self.failed:return
        for key,msg in sorted(self.agents.items()):
            if key<=self.last_output:
                del self.agents[key];self.inputs.pop(key,None);continue
            if not fresh(msg.header.stamp,now):self.fault('unpaired agents expired');return
            evidence=self.inputs.get(key)
            if evidence is None:continue # normal cross-topic reordering, not dependency loss
            if not fresh(evidence.header.stamp,now):self.fault('paired used-TF evidence expired');return
            odom=self.odoms.get(evidence.header.stamp.to_nsec())
            if odom is None:continue
            p=odom.pose.pose.position;q=evidence.pose.pose.position
            if not all(math.isfinite(x) for x in [q.x,q.y,q.z]) or math.hypot(p.x-q.x,p.y-q.y)>1e-8:
                self.fault('used robot position does not match odometry');return
            # Compare orientation sign-invariantly as TF may negate quaternion.
            a=odom.pose.pose.orientation;b=evidence.pose.pose.orientation
            av=[a.x,a.y,a.z,a.w];bv=[b.x,b.y,b.z,b.w]
            if not all(math.isfinite(x) for x in bv) or min(sum((x-y)**2 for x,y in zip(av,bv)),sum((x+y)**2 for x,y in zip(av,bv)))>1e-12:
                self.fault('used robot orientation does not match odometry');return
            values=pedestrian_values(msg);out=DynamicObstacles();out.header=msg.header;out.num=len(values)
            if values:out.header=next(a.header for a in msg.agent_states if a.type!=2)
            for p,v in values:
                out.position.append(Vector3(p.x,p.y,p.z));out.velocity.append(Vector3(v.x,v.y,v.z));out.size.append(Vector3(.5,.5,1.7))
            self.pub.publish(out);self.started=True;self.last_pair=now;self.last_output=key
            del self.agents[key];del self.inputs[key]
        for key,msg in list(self.inputs.items()):
            if key<=self.last_output:
                del self.inputs[key];continue
            if not fresh(msg.header.stamp,now):self.fault('unpaired used-TF evidence expired');return

    def watchdog(self,_):
        with self.lock:
            wall=time.monotonic()
            previous=getattr(self,'last_watchdog_wall',None)
            self.watchdog_gap_wall=None if previous is None else wall-previous
            self.last_watchdog_wall=wall
            now=self.now_checked();self.match(now)
            if self.started:
                if not self.odoms or not fresh(next(reversed(self.odoms.values())).header.stamp,now):
                    self.fault('robot odometry heartbeat expired')
                elif not fresh(self.last_pair,now):
                    self.fault('paired simulation heartbeat expired')
            if hasattr(self,'auto_start'):self.workflow(now)
            if self.failed:rospy.logwarn_throttle(5.,'pedsim input evidence lost/invalid: restart bridge AND simulator; no empty fallback')

if __name__=='__main__':
    rospy.init_node('pedsim_single_bridge');Bridge();rospy.spin()
