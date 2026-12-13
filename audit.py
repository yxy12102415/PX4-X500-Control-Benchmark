"""Check PX4 internal control flags independently of ROS publisher logs."""
from pathlib import Path
from pyulog import ULog
import numpy as np
import sys,csv,hashlib
for group in sys.argv[1:]:
    root=Path("runs")/group
    rows=[]
    for record in csv.DictReader((root/'results.csv').open()):
        d=root/(record['scene']+'_'+record['controller'])
        logs=list((d/'rootfs/log').glob('*/*.ulg'))
        if not logs or not (d/'commands.csv').exists():continue
        raw=logs[0]
        u=ULog(str(raw),message_name_filter_list=['vehicle_control_mode','vehicle_status','vehicle_land_detected','actuator_motors','offboard_control_mode'])
        c=np.loadtxt(d/'commands.csv',delimiter=',',skiprows=1,ndmin=2)
        if len(c)<2:continue
        def mid(name):
            values=u.get_dataset(name).data
            t=values['timestamp']*1e-6
            return {k:v[(t>=c[0,0]+.5)&(t<=c[-1,0]-.5)] for k,v in values.items()}
        st=mid('vehicle_status')
        mc=mid('vehicle_control_mode')
        mot=mid('actuator_motors')
        motor=np.stack([mot[f'control[{n}]'] for n in range(4)])
        channels=mid('offboard_control_mode')
        good=len(st['timestamp'])>15 and len(mc['timestamp'])>15 and len(channels['timestamp'])>50
        control=good and all(np.all(mc['flag_control_'+s+'_enabled']==v) for s,v in
            [('offboard',1),('position',0),('velocity',0),('attitude',1),('rates',1)])
        requested=np.all(channels['attitude']==1) and np.all(channels['position']==0)
        health=np.all(st['arming_state']==2) and np.all(st['nav_state']==14) and np.all(st['failsafe']==0)
        active=np.isfinite(motor).all() and motor.min()>0 and motor.max()<=1.0001
        land=u.get_dataset('vehicle_land_detected').data['landed']
        done=land.min()==0 and land[-1]==1 and u.get_dataset('vehicle_status').data['arming_state'][-1]==1
        log=(d/'px4.log').read_text(errors='replace')
        result=dict(group=group,scene=record['scene'],controller=record['controller'],
                    verified=bool(control and requested and health and active and done),
                    mode_ok=control,request_ok=requested,health_ok=health,active_motors=active,disarmed=done,
                    motor_min=motor.min(),motor_max=motor.max(),flags_samples=len(mc['timestamp']),
                    sync_resets=log.count('time sync no longer converged'),dropouts=len(u.dropouts),
                    sha256=hashlib.sha256(raw.read_bytes()).hexdigest())
        print(group,d.name,result['verified'],result['sync_resets'],result['dropouts'])
        rows.append(result)
    if rows:
        with (root/'audit.csv').open('w') as f:
            w=csv.DictWriter(f,fieldnames=rows[0])
            w.writeheader();w.writerows(rows)
