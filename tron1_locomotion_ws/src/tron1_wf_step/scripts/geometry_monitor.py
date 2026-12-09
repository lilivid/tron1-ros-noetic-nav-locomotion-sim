#!/usr/bin/env python3
"""Conditional navigation geometry watchdog. No truth input and no motion control.

Joint encoders are interpolated to the actual LIO source stamp. Coverage is for
that coherent estimated state, not an assertion about the delayed current body.
The stop margin and source-age limits do not certify braking/latency excursion.
"""
import bisect, collections, hashlib, json, math, threading, time
import xml.etree.ElementTree as ET
import numpy as np
from geometry_freshness import FreshnessGate


def rotation_rpy(r, p, y):
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                     [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])


def origin(element):
    e=element.find('origin')
    if e is None:return np.zeros(3),np.eye(3)
    p=np.asarray(list(map(float,e.get('xyz','0 0 0').split())))
    return p,rotation_rpy(*map(float,e.get('rpy','0 0 0').split()))


def quaternion_matrix(q):
    q=np.asarray(q,dtype=float)
    if q.shape!=(4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1)>.02:
        raise ValueError('invalid_lio_quaternion')
    x,y,z,w=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


class GeometryModel:
    def __init__(self, xml, candidate):
        self.sha256=hashlib.sha256(xml.encode('utf8')).hexdigest()
        if candidate.get('urdf_sha256')!=self.sha256:raise ValueError('candidate_urdf_sha256_mismatch')
        g=candidate['geometry'];self.normals=np.asarray(g['halfplane_normals'],dtype=float)
        self.bounds=np.asarray(g['halfplane_bounds'],dtype=float)
        vertices=np.asarray(g['unpadded_vertices'],dtype=float)
        if self.normals.shape!=(len(self.bounds),2) or len(self.bounds)<3:raise ValueError('invalid_candidate_shape')
        if not all(np.isfinite(x).all() for x in (self.normals,self.bounds,vertices)):raise ValueError('nonfinite_candidate')
        if not np.allclose(np.linalg.norm(self.normals,axis=1),1,atol=1e-8):raise ValueError('nonunit_candidate_normals')
        if np.max(vertices@self.normals.T-self.bounds)>1e-7:raise ValueError('candidate_vertices_outside_bounds')
        self.n3=np.column_stack([self.normals,np.zeros(len(self.bounds))]);tree=ET.fromstring(xml)
        sensor=tree.find("gazebo[@reference='base_Link']/sensor[@type='ray']")
        if sensor is None:raise ValueError('missing_ray_sensor')
        sensor_pose=list(map(float,sensor.findtext('pose').split()))
        if not np.allclose(sensor_pose[3:],0,atol=1e-9):raise ValueError('unsupported_rotated_ray_sensor')
        self.sensor=np.asarray(sensor_pose[:3]);self.joints=[];self.required=[]
        remaining=list(tree.findall('joint'));known={'base_Link'}
        while remaining:
            before=len(remaining)
            for j in list(remaining):
                parent=j.find('parent').get('link');child=j.find('child').get('link')
                if parent not in known:continue
                kind=j.get('type');op,oR=origin(j);axis=None
                if kind in ('revolute','continuous'):
                    axis=np.asarray(list(map(float,j.find('axis').get('xyz').split())));axis/=np.linalg.norm(axis);self.required.append(j.get('name'))
                elif kind!='fixed':raise ValueError('unsupported_joint_type')
                self.joints.append((j.get('name'),parent,child,op,oR,axis));known.add(child);remaining.remove(j)
            if len(remaining)==before:raise ValueError('broken_joint_tree')
        self.shapes=[]
        for link in tree.findall('link'):
            for index,col in enumerate(link.findall('collision')):
                p,R=origin(col);geo=col.find('geometry');shape=None
                if geo.find('box')is not None:shape=('box',np.asarray(list(map(float,geo.find('box').get('size').split())))/2)
                elif geo.find('sphere')is not None:shape=('sphere',float(geo.find('sphere').get('radius')))
                elif geo.find('cylinder')is not None:
                    cy=geo.find('cylinder');shape=('cylinder',(float(cy.get('radius')),float(cy.get('length'))/2))
                else:raise ValueError('unsupported_collision_shape')
                self.shapes.append((link.get('name'),index,p,R,shape))
        self.offset_limit=float(candidate['domain']['fixed_projection_xy_offset_max_m'])

    def evaluate(self, q, quaternion, offset):
        if any(k not in q or not math.isfinite(q[k]) for k in self.required):raise ValueError('missing_or_invalid_joint')
        offset=np.asarray(offset,dtype=float)
        if offset.shape!=(2,) or not np.isfinite(offset).all() or np.linalg.norm(offset)>self.offset_limit+1e-9:raise ValueError('projection_outside_candidate_bound')
        R=quaternion_matrix(quaternion);yaw=math.atan2(R[1,0],R[0,0]);Y=rotation_rpy(0,0,-yaw);F=Y@R
        translation=-F@self.sensor+Y@np.array([offset[0],offset[1],0.])
        poses={'base_Link':(np.zeros(3),np.eye(3))}
        for name,parent,child,op,oR,axis in self.joints:
            pp,pR=poses[parent];cp=pp+pR@op;cR=pR@oR
            if axis is not None:
                x,y,z=axis;K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]]);c=math.cos(q[name]);s=math.sin(q[name]);cR=cR@(c*np.eye(3)+(1-c)*np.outer(axis,axis)+s*K)
            poses[child]=(cp,cR)
        worst={'margin_m':float('inf')}
        for link,index,cp,cR,shape in self.shapes:
            p,R=poses[link];center=F@(p+R@cp)+translation;local=self.n3@(F@R@cR)
            if shape[0]=='box':radius=np.abs(local)@shape[1]
            elif shape[0]=='sphere':radius=shape[1]
            else:
                r,h=shape[1];radius=r*np.sqrt(np.maximum(0,1-local[:,2]**2))+h*np.abs(local[:,2])
            margin=self.bounds-(self.n3@center+radius);i=int(np.argmin(margin))
            if margin[i]<worst['margin_m']:worst=dict(margin_m=float(margin[i]),link=link,collision=index,direction_index=i,direction_deg=float(math.degrees(math.atan2(self.normals[i,1],self.normals[i,0]))))
        return worst


def synchronized_joints(buffer, stamp, max_bracket=.08):
    """Linear encoder interpolation only within a real bracketing sample pair."""
    stamps=[v[0]for v in buffer];i=bisect.bisect_left(stamps,stamp)
    if i<len(buffer) and abs(stamps[i]-stamp)<1e-7:return buffer[i][1],0.
    if i==0 or i==len(buffer):raise ValueError('joint_source_not_bracketed')
    ta,qa=buffer[i-1];tb,qb=buffer[i]
    if tb<=ta or tb-ta>max_bracket or qa.keys()!=qb.keys():raise ValueError('invalid_joint_bracket')
    alpha=(stamp-ta)/(tb-ta)
    # Revolute values come from encoders, not wrapped angles; never invent a wrap.
    return {k:qa[k]+alpha*(qb[k]-qa[k])for k in qa},tb-ta


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool,String
    rospy.init_node('wf_navigation_geometry_monitor')
    stop=rospy.Publisher('/wf_step/emergency_stop',Bool,queue_size=1,latch=True)
    status=rospy.Publisher('/wf_step/geometry_monitor/status',String,queue_size=2,latch=True)
    ready=rospy.Publisher('/wf_step/geometry_monitor/ready',Bool,queue_size=1,latch=True);ready.publish(False)
    params={k:rospy.get_param('~'+k,v)for k,v in dict(rate=20.,max_lio_age=.25,max_joint_age=.10,max_source_skew=.25,max_joint_bracket=.08,startup_grace=30.,stop_margin=.02,armed=True,origin_poll_period=.5,transient_hold_enabled=False,max_transient_hold=.75,max_source_age_hard=.75,recovery_sample_count=3,recovery_span=.2).items()}
    try:
        freshness=FreshnessGate(params['transient_hold_enabled'],params['max_transient_hold'],params['max_source_age_hard'],params['recovery_sample_count'],params['recovery_span'])
        with open(rospy.get_param('~candidate_file'),'r',encoding='utf8')as f:candidate=json.load(f)
        model=GeometryModel(rospy.get_param('/robot_description'),candidate)
    except Exception as e:
        stop.publish(True);status.publish(json.dumps({'ready':False,'latched':True,'latched_stop':True,'sim_time':rospy.get_time(),'reason':'initialization:'+str(e)}));rospy.logerr('Geometry monitor initialization failed: %s',e);rospy.spin();return
    lock=threading.Lock();state={'lio':None,'joints':collections.deque(maxlen=300),'callback_error':None};contract=None;latched=None;armed_once=False;started=rospy.get_time();wall_started=time.monotonic();next_poll=-1.;ready_contract=None
    def joint_cb(m):
        stamp=m.header.stamp.to_sec();q=dict(zip(m.name,m.position))
        with lock:
            if len(m.name)!=len(m.position) or len(q)!=len(m.name) or not math.isfinite(stamp)or not all(math.isfinite(v)for v in q.values()):state['callback_error']='invalid_joint_message';return
            if state['joints'] and stamp<state['joints'][-1][0]-1e-7:state['callback_error']='joint_time_reversed';return
            if state['joints'] and stamp==state['joints'][-1][0]:state['joints'][-1]=(stamp,q)
            else:state['joints'].append((stamp,q))
    def lio_cb(m):
        q=m.pose.pose.orientation
        stamp=m.header.stamp.to_sec()
        with lock:
            try:
                if not math.isfinite(stamp):raise ValueError('invalid_lio_stamp')
                quaternion_matrix([q.x,q.y,q.z,q.w])
            except Exception as error:state['callback_error']=str(error);return
            if state['lio'] is not None and stamp<state['lio'][0]-1e-7:state['callback_error']='lio_time_reversed';return
            state['lio']=(stamp,[q.x,q.y,q.z,q.w],m.header.frame_id)
    rospy.Subscriber(rospy.get_param('~joint_topic','/joint_states'),JointState,joint_cb,queue_size=20,tcp_nodelay=True)
    rospy.Subscriber(rospy.get_param('~lio_topic','/Odometry'),Odometry,lio_cb,queue_size=2,tcp_nodelay=True)
    rate=rospy.Rate(float(params['rate']))
    while not rospy.is_shutdown():
        problem=None;result={};waiting=False;was_armed_once=armed_once
        with lock:
            lio=state['lio'];joints=list(state['joints']);cb_error=state['callback_error']
            # Sample the clock after both sensor snapshots, under the same lock.
            now=rospy.get_time()
        try:
            if cb_error:raise ValueError(cb_error)
            if now>=next_poll:
                value=rospy.get_param('/wf_step/navigation_origin',None);ready_contract=rospy.get_param('/wf_step/navigation_origin_ready',None);next_poll=now+float(params['origin_poll_period'])
                if contract is not None and value!=contract:raise ValueError('locked_origin_changed')
                if contract is None and isinstance(value,dict) and isinstance(ready_contract,dict) and ready_contract.get('ready'):
                    if value.get('mode')!='fixed_ground_projection_v1' or value.get('frame')!='camera_init' or ready_contract.get('contract_id')!=value.get('contract_id'):raise ValueError('invalid_origin_contract')
                    a,b,_=value['plane'];h=float(value['initial_lidar_clearance']);expected=np.array([-a*h/(1+a*a+b*b),-b*h/(1+a*a+b*b)])
                    if not np.allclose(expected,value['offset_xy'],atol=1e-8,rtol=0):raise ValueError('origin_plane_offset_mismatch')
                    if not started-.5<=float(value['created_at_sim'])<=now+.1:raise ValueError('origin_not_current_run')
                    contract=value
            if contract is None or lio is None or not joints:waiting=True;raise ValueError('awaiting_origin_or_sensors')
            if not isinstance(ready_contract,dict) or not ready_contract.get('ready') or ready_contract.get('contract_id')!=contract['contract_id']:raise ValueError('origin_ready_revoked')
            t,q,frame=lio;lio_age=now-t;joint_age=now-joints[-1][0];skew=joints[-1][0]-t
            result.update(lio_source_stamp=t,joint_latest_stamp=joints[-1][0],lio_age=lio_age,joint_age=joint_age,source_skew=skew,contract_id=contract['contract_id'])
            if frame!='camera_init':raise ValueError('lio_frame_mismatch')
            if lio_age<-.02:raise ValueError('lio_source_in_future')
            if joint_age<-.02:raise ValueError('joint_source_in_future')
            if skew<-.02:raise ValueError('negative_source_skew')
            if any(k not in joints[-1][1] for k in model.required):raise ValueError('missing_or_invalid_joint')
            if lio_age>float(params['max_lio_age']):raise ValueError('stale_lio')
            if joint_age>float(params['max_joint_age']):raise ValueError('stale_joints')
            if skew>float(params['max_source_skew']):raise ValueError('excessive_source_skew')
            joint_values,bracket=synchronized_joints(joints,t,float(params['max_joint_bracket']));result.update(model.evaluate(joint_values,q,contract['offset_xy']));result['joint_bracket_interval']=bracket
            if result['margin_m']<float(params['stop_margin']):raise ValueError('estimated_geometry_margin')
            armed_once=True
        except Exception as e:
            problem=str(e)
            if not armed_once and problem in ('joint_source_not_bracketed','stale_joints','stale_lio','excessive_source_skew'):waiting=True
        grace=(not armed_once and now-started<float(params['startup_grace']) and time.monotonic()-wall_started<max(60.,float(params['startup_grace'])*6))
        transient=problem in ('stale_lio','stale_joints','excessive_source_skew')
        if latched is None and was_armed_once and (problem is None or transient):
            gate=freshness.update(now,source_stamp=lio[0] if problem is None else None,
                                  transient_reason=problem,
                                  source_ages=(result['lio_age'],result['joint_age']))
            if gate['freshness_fault']:latched=gate['freshness_fault']
        elif problem and not (waiting and grace) and latched is None:
            latched=problem
        if latched and params['armed']:stop.publish(True)
        result.update(freshness.status(now))
        if latched:result['motion_hold']=True
        is_ready=bool(armed_once and not latched and not problem and not result['motion_hold']);ready.publish(is_ready)
        result.update(stamp=now,sim_time=now,ready=is_ready,latched=bool(latched),latched_stop=bool(latched),reason=latched or problem or ('recovering_fresh_data' if result['motion_hold'] else 'ok'),armed=bool(params['armed']),coherent_geometry_stamp=lio[0]if lio else None,parameters=params,truth_input=False,scope='Exact FK/primitive support at synchronized historical LIO source stamp; delayed current physical shape and stop excursion are not certified.')
        status.publish(json.dumps(result,allow_nan=False));rate.sleep()


if __name__=='__main__':main()
