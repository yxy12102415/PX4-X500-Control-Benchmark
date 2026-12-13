"""Isolated PX4 SITL only. One ROS 2 offboard node shared by all four policies."""
import csv,ctypes as ct,json,math,os,sys,time,threading
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor
from px4_msgs.msg import (VehicleStatus,VehicleCommand,VehicleCommandAck,
    VehicleLocalPosition,VehicleAttitude,VehicleAttitudeSetpoint,VehicleLandDetected,
    OffboardControlMode,TrajectorySetpoint)
from gz.transport13 import Node as Transport
from gz.msgs10.pose_v_pb2 import Pose_V

scene,method,folder=sys.argv[1:]
folder=Path(folder)
methods=['PID','NMPC','INDI','GP-NMPC']
assert os.environ.get('X500_SIM_ONLY')=='1' and set(os.listdir('/sys/class/net'))=={'lo'}
assert scene in ['gates','lsy'] and method in methods
ref=np.loadtxt('out/'+scene+'.txt')
start=ref[0,:3].copy()
start[2]=0.
lib=ct.CDLL('out/flight.so')
lib.init.argtypes=[ct.c_int,ct.c_char_p]
lib.init.restype=ct.c_void_p
array=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
lib.update.argtypes=[ct.c_void_p,ct.c_int,array,array]
lib.update.restype=None
session=lib.init(methods.index(method),f'out/{scene}.txt'.encode())
assert session
# Convert the motor speed model and the SITL PWM range to collective throttle.
def quaternion(f):
    # ENU force and fixed east heading -> PX4 FRD in NED.
    roll=-math.atan2(f[1],math.hypot(f[0],f[2]))
    pitch=-math.atan2(f[0],f[2])
    s=math.sqrt(.5)
    cr,sr,cp,sp=math.cos(roll/2),math.sin(roll/2),math.cos(pitch/2),math.sin(pitch/2)
    return [s*(cr*cp+sr*sp),s*(sr*cp-cr*sp),s*(cr*sp+sr*cp),s*(cr*cp-sr*sp)]
def unit(q):
    w,x,y,z=q
    return np.array([-2*(y*z-w*x),-2*(x*z+w*y),1-2*(x*x+y*y)])
for f in [np.array([1.,-2.,9.8]),np.array([0.,0.,9.8])]:
    assert np.allclose(unit(quaternion(f)),f/np.linalg.norm(f))

class Trial(Node):
    def __init__(self):
        super().__init__('x500_tracking')
        self.xyz=None
        self.lp=self.status=self.att=self.land=None
        self.events=[]
        self.truth=[]
        self.rows=[]
        self.gz=Transport()
        assert self.gz.subscribe(Pose_V,'/world/'+scene+'/dynamic_pose/info',self.observe)
        for cls,topic,field in [(VehicleStatus,'vehicle_status','status'),(VehicleAttitude,'vehicle_attitude','att'),
                             (VehicleLocalPosition,'vehicle_local_position','lp'),(VehicleLandDetected,'vehicle_land_detected','land')]:
            version=getattr(cls,'MESSAGE_VERSION',0)
            suffix=('_v'+str(version)) if version else ''
            self.create_subscription(cls,'/fmu/out/'+topic+suffix,lambda msg,key=field:setattr(self,key,msg),sensor)
        self.create_subscription(VehicleCommandAck,'/fmu/out/vehicle_command_ack',
            lambda m:self.note(f'ack {m.command} result {m.result}'),sensor)
        def pub(cls,t):return self.create_publisher(cls,'/fmu/in/'+t,5)
        self.hb=pub(OffboardControlMode,'offboard_control_mode')
        self.cmd=pub(VehicleCommand,'vehicle_command')
        self.tp=pub(TrajectorySetpoint,'trajectory_setpoint')
        self.ap=pub(VehicleAttitudeSetpoint,'vehicle_attitude_setpoint')
    def observe(self,m):
        stamp=m.header.stamp.sec+m.header.stamp.nsec*1.e-9
        for ob in m.pose:
            if ob.name=='x500_0':
                p=ob.position
                self.truth.append([stamp,p.x,p.y,p.z])
                self.xyz=(stamp,p.x,p.y,p.z)
                break
    def now(self):
        if os.environ.get("X500_GZ_TIME")=="1":
            return int(self.xyz[0]*1e6)
        return self.get_clock().now().nanoseconds//1000
    def note(self,s):
        t=self.xyz[0] if self.xyz else -1
        self.events.append([t,s])
        print(round(t,3),s,flush=True)
    def command(self,code,a=0.,b=0.):
        m=VehicleCommand()
        m.timestamp=self.now()
        m.command=code
        m.param1=float(a)
        m.param2=float(b)
        m.target_system=m.target_component=m.source_system=m.source_component=1
        m.from_external=True
        self.cmd.publish(m)
        self.note('command '+str(code))
    def publish(self,f=None):
        m=OffboardControlMode()
        m.timestamp=self.now()
        m.position=f is None
        m.attitude=f is not None
        self.hb.publish(m)
        if f is None:
            sp=TrajectorySetpoint()
            sp.timestamp=m.timestamp
            sp.position=[float(self.home[1]),float(self.home[0]),float(-self.home[2]-ref[0,2])]
            sp.velocity=sp.acceleration=sp.jerk=[math.nan]*3
            sp.yaw=math.pi/2
            sp.yawspeed=math.nan
            self.tp.publish(sp)
        else:
            sp=VehicleAttitudeSetpoint()
            sp.timestamp=m.timestamp
            sp.q_d=quaternion(f)
            throttle=(math.sqrt((2.+4*.016076923076923075)*np.linalg.norm(f)/(4*8.54858e-6))-150)/850
            sp.thrust_body=[0.,0.,-float(np.clip(throttle,.12,.95))]
            self.ap.publish(sp)
            return throttle
    def loop(self):
        stage='wait'
        last=-1
        action=-10.
        begin=time.monotonic()
        self.note('start '+scene+' '+method+' clock='+os.environ.get('X500_GZ_TIME','0'))
        while time.monotonic()-begin<180:
            rclpy.spin_once(self,timeout_sec=.004)
            if self.xyz is None or self.lp is None or self.status is None or self.att is None:
                if time.monotonic()-begin>42: raise RuntimeError('missing state '+str([x is None for x in (self.xyz,self.lp,self.status,self.att)]))
                continue
            t=self.xyz[0]
            if t-last<.0195:continue
            last=t
            l=self.lp
            p=np.array([l.y,l.x,-l.z])
            v=np.array([l.vy,l.vx,-l.vz])
            a=np.array([l.ay,l.ax,-l.az])
            st=self.status
            armed=st.arming_state==VehicleStatus.ARMING_STATE_ARMED
            off=st.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD
            if stage=='wait':
                if not (l.xy_valid and l.z_valid and l.v_xy_valid and l.v_z_valid and t>7):continue
                stage='pre'
                self.home=p.copy()
                t0=t
                self.note('home '+str(self.home))
            if stage=='pre':
                self.publish()
                if t-t0>2 and t-action>1:
                    if not off:self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,1,6)
                    elif not armed:self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,1)
                    action=t
                if armed and off:
                    stage='climb'
                    t0=t
                    self.note('armed + offboard')
                elif t-t0>22:raise RuntimeError('arming timeout')
            elif stage=='climb':
                self.publish()
                if not (off and armed):raise RuntimeError('offboard lost on climb')
                if t-t0>8 and abs(p[2]-self.home[2]-ref[0,2])<.28 and np.linalg.norm(v)<.28:
                    stage='track'
                    t0=t+.02
                    next_t=t0
                    self.note('attitude control')
                elif t-t0>23:raise RuntimeError('climb timeout')
            elif stage=='track':
                if not (armed and off) or st.failsafe:raise RuntimeError('PX4 mode lost')
                elapsed=t-t0
                k=int(round(elapsed/.02))
                if k>=len(ref):
                    self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                    self.note('landing requested')
                    stage='land';t0=t;action=t
                    continue
                k=max(k,0)
                pos=p-self.home+start
                state=np.r_[pos,v,unit(self.att.q),a]
                if not np.isfinite(state).all():raise RuntimeError('invalid estimate')
                if np.linalg.norm(pos-ref[k,:3])>2.0:raise RuntimeError('tracking error > 2m')
                u=np.zeros(3)
                tic=time.perf_counter_ns()
                lib.update(session,k,state,u)
                us=(time.perf_counter_ns()-tic)/1.e3
                if not np.isfinite(u).all():raise RuntimeError('bad command')
                throttle=self.publish(u)
                self.rows.append([t,k,*pos,*v,*ref[k,:3],*u,throttle,us,int(st.nav_state),int(st.arming_state),int(l.timestamp)])
                if len(self.rows)%250==0:self.note('track '+str(k)+' est_err '+str(round(float(np.linalg.norm(pos-ref[k,:3])),3)))
            elif stage=='land':
                if armed and off and t-action>1.:
                    self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND);action=t
                if not armed and self.land is not None and self.land.landed:
                    self.note('landed and disarmed')
                    return True
                if t-t0>30:raise RuntimeError('landing timeout')
        raise RuntimeError('wall timeout')
    def save(self,ok):
        np.savetxt(folder/'truth.csv',np.asarray(self.truth),delimiter=',',header='sim_s,east,north,up',comments='',fmt='%.10g')
        np.savetxt(folder/'commands.csv',np.asarray(self.rows),delimiter=',',
            header='sim_s,k,px,py,pz,vx,vy,vz,rx,ry,rz,fx,fy,fz,throttle,us,nav,arm,stamp',comments='',fmt='%.16g')
        (folder/'trial.json').write_text(json.dumps(dict(scene=scene,method=method,finished=ok,events=self.events),indent=2))
rclpy.init()
node=Trial()
ok=False
try:
    ok=node.loop()
except BaseException as exc:
    node.note(str(exc))
    if node.status and node.status.arming_state==2:node.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
    raise
finally:
    node.save(ok)
    node.gz.unsubscribe('/world/'+scene+'/dynamic_pose/info')
    node.destroy_node()
    rclpy.shutdown()
