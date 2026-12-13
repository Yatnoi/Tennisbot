#!/usr/bin/env python3
"""TennisBot V4 dual-node client. No motor I/O at import; no automatic recovery.
Call DualDrive.step() from a dedicated ~25 Hz worker, not from a vision callback.
"""
from dataclasses import dataclass
import argparse, json, math, struct, time, os, fcntl
from pathlib import Path

VERSION=4
STOP, CONFIG, CALIBRATE, KEEPALIVE = 3,4,5,7
SET_RPM, SET_VQ, SET_PI, READ_CONFIG, ARM, CLEAR_FAULT, READ_PARAM, SET_PARAM = range(0x10,0x18)
STATES={0:'UNCONFIGURED',1:'UNCALIBRATED',2:'CALIBRATING',3:'READY',4:'ARMED',5:'RUNNING',6:'FAULT'}
FAULTS={1:'DRIVER',2:'ENCODER',4:'WATCHDOG',8:'STALL',16:'OVERSPEED',32:'ALIGNMENT',64:'INIT',128:'BAD_COMMAND'}
PARAMS={name:(i,lo,hi) for i,(name,lo,hi) in enumerate([
    ('max_rpm',10,467),('rpm_ramp',10,1000),('vq_ramp_mv_s',100,20000),
    ('filter_ms',5,150),('align_mv',300,1500),('stall_ms',250,1500),
    ('stall_fraction_permille',200,900),('stall_move_cd',100,600),
    ('cal_hold_ms',300,1500),('cal_sweep_ms',700,3000),('cal_settle_ms',100,1000),
    ('cal_final_ms',300,1500),('cal_electrical_error_mrad',100,700),('cal_return_error_mrad',10,80)],1)}

class MotorError(RuntimeError): pass

def bounded(name,value,lo,hi):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not lo<=value<=hi:
        raise ValueError(f'{name}: expected finite value in [{lo}, {hi}], got {value!r}')
    return value

def load_config(path):
    c=json.loads(Path(path).read_text())
    bounded('bus',c['bus'],0,255)
    if type(c['bus']) is not int: raise ValueError('bus must be integer')
    v=bounded('bus_voltage',c['bus_voltage'],8,16.8)
    bounded('voltage_cap',c['voltage_cap'],.1,min(3,v/4))
    for k in ('bus_voltage','voltage_cap'):
        if abs(c[k]*1000-round(c[k]*1000))>1e-7: raise ValueError(f'{k}: use millivolt precision')
    bounded('frequency_hz',c['frequency_hz'],20,50)
    bounded('command_timeout_s',c['command_timeout_s'],.1,.5)
    p=c['node_parameters']
    if set(p)!=set(PARAMS): raise ValueError('node_parameters keys mismatch')
    for k,(_,lo,hi) in PARAMS.items():
        bounded(k,p[k],lo,hi)
        if type(p[k]) is not int: raise ValueError(f'{k} must be an integer')
    if p['align_mv']>round(c['voltage_cap']*1000): raise ValueError('align_mv must not exceed voltage_cap')
    bounded('operating_max_rpm',c['operating_max_rpm'],1,p['max_rpm'])
    for k in ('acceleration_rpm_s','deceleration_rpm_s'): bounded(k,c[k],1,p['rpm_ramp'])
    for side,addr in [('left',16),('right',17)]:
        n=c[side]
        if n['address']!=addr or type(n['direction']) is not int or n['direction'] not in (-1,1):
            raise ValueError(f'{side}: invalid address or direction')
        bounded('kp',n['kp'],0,1); bounded('ki',n['ki'],0,10)
        for k in ('kp','ki'):
            if abs(n[k]*1000-round(n[k]*1000))>1e-7: raise ValueError(f'{side} {k}: use .001 precision')
    return c

@dataclass(frozen=True)
class Telemetry:
    state:int; faults:int; angle:float; rpm:float; target:float; vq:float; counts:int
    @classmethod
    def decode(cls,data):
        if len(data)!=16: raise MotorError('Invalid telemetry length')
        h,v,s,f,a,r,t,q,n=struct.unpack('<BBBBHhhhi',bytes(data))
        if h!=0xA5 or v!=VERSION or s not in STATES or a>=36000:
            raise MotorError(f'Invalid V4 telemetry: {bytes(data).hex()}')
        return cls(s,f,a/100,r/10,t/10,q/1000,n)
    def check(self):
        if self.faults or self.state==6:
            raise MotorError('Latched fault: '+(', '.join(n for b,n in FAULTS.items() if self.faults&b) or 'unknown'))
        return self
    def __str__(self):
        return f'{STATES[self.state]} faults=0x{self.faults:02x} rpm={self.rpm:+.1f} target={self.target:+.1f} Vq={self.vq:+.3f} angle={self.angle:.2f} counts={self.counts}'

class Motor:
    def __init__(self,bus,address,msg_factory=None):
        if msg_factory is None:
            from smbus2 import i2c_msg
            msg_factory=i2c_msg
        self.bus,self.address,self.msg=bus,address,msg_factory
    def write(self,packet): self.bus.i2c_rdwr(self.msg.write(self.address,bytes(packet)))
    def read(self):
        msg=self.msg.read(self.address,16); self.bus.i2c_rdwr(msg); return bytes(msg)
    def status(self): return Telemetry.decode(self.read())
    def config(self):
        self.write([READ_CONFIG]); time.sleep(.002); data=self.read()
        h,v,f,d,b,c,z,pp,p,i=struct.unpack('<BBBbHHHHHH',data)
        if (h,v)!=(0xA6,VERSION): raise MotorError('Invalid configuration response')
        return dict(encoder_valid=bool(f&1),calibrated=bool(f&2),gate_on=bool(f&4),library_ok=bool(f&8),voltage_mode=bool(f&16),direction=d,bus_v=b/1000,cap_v=c/1000,electrical_zero_deg=z/100,estimated_pole_pairs=pp/100,kp=p/1000,ki=i/1000)
    def get_param(self,k):
        i=PARAMS[k][0]; self.write([READ_PARAM,i]); time.sleep(.002); b=self.read()
        if b[:3]!=bytes([0xA7,VERSION,i]): raise MotorError('Invalid parameter response')
        return struct.unpack_from('<H',b,3)[0]
    def stop(self): self.write([STOP])
    def wait_state(self,states,timeout=.5,check=True):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            t=self.status()
            if check:t.check()
            if t.state in states:return t
            time.sleep(.01)
        raise MotorError(f'{self.address:#x}: expected {states}, got {t}')
    def verify(self,fn,predicate,what):
        end=time.monotonic()+.5
        while time.monotonic()<end:
            self.status().check(); x=fn()
            if predicate(x):return x
            time.sleep(.012)
        raise MotorError(f'{self.address:#x}: readback failed: {what}: {x}')
    def configure(self,c,side):
        self.stop(); time.sleep(.012); self.wait_state((0,1,3)); self.status().check()
        self.write(struct.pack('<BHH',CONFIG,round(c['bus_voltage']*1000),round(c['voltage_cap']*1000)))
        time.sleep(.012)
        self.verify(self.config,lambda x:abs(x['bus_v']-c['bus_voltage'])<.00051 and abs(x['cap_v']-c['voltage_cap'])<.00051,'bus/cap')
        for k,value in c['node_parameters'].items():
            self.write(struct.pack('<BBH',SET_PARAM,PARAMS[k][0],value))
            time.sleep(.012) # allow mailbox consumption even for identical values
            self.verify(lambda:self.get_param(k),lambda x:x==value,k)
        n=c[side]
        self.write(struct.pack('<BHH',SET_PI,round(n['kp']*1000),round(n['ki']*1000)))
        time.sleep(.012)
        self.verify(self.config,lambda x:abs(x['kp']-n['kp'])<.00051 and abs(x['ki']-n['ki'])<.00051,'PI')
    def calibrate(self,params):
        self.wait_state((1,3)); cfg=self.config()
        if not cfg['encoder_valid']: raise MotorError('Encoder invalid')
        end=time.monotonic()+(params['cal_hold_ms']+2*params['cal_sweep_ms']+params['cal_settle_ms']+params['cal_final_ms'])/1000+2
        try:
            self.write([CALIBRATE]); self.wait_state((2,),.12)
            while time.monotonic()<end:
                self.write([KEEPALIVE]); t=self.status().check()
                if t.state==3:
                    if not self.config()['calibrated']: raise MotorError('Calibration readback failed')
                    return
                if t.state!=2: raise MotorError(f'Calibration interrupted: {t}')
                time.sleep(.04)
            raise MotorError('Calibration timeout')
        finally:self.stop()
    def clear(self):
        t=self.status()
        if t.state!=6:return
        if t.faults&64:raise MotorError('INIT requires hardware investigation and reset')
        time.sleep(.012); self.write([CLEAR_FAULT]); self.wait_state((0,1),.7,check=False)
        self.status().check()
    def arm(self): self.write([ARM]); self.wait_state((4,),.12)
    def rpm(self,value): self.write(struct.pack('<Bh',SET_RPM,round(value*10)))
    def vq(self,value): self.write(struct.pack('<Bh',SET_VQ,round(value*1000)))

class DualDrive:
    """Single owner, synchronous worker API. Caller owns periodic scheduling.
    Use set_target(left,right) on each fresh high-level command; call step at configured Hz.
    Stop is explicit; an expired high-level command disarms and requires start again.
    No concurrent calls to I2C methods. Protect set_target/step externally if needed.
    """
    def __init__(self,bus,config,msg_factory=None):
        self.c=config; self.nodes=[Motor(bus,config[s]['address'],msg_factory) for s in ('left','right')]
        self.directions=[config[s]['direction'] for s in ('left','right')]
        self.active=False; self.target=(0.,0.); self.output=[0.,0.]; self.last_command=None; self.last_step=None
    def stop(self):
        self.active=False; self.output=[0.,0.]; self.target=(0.,0.); self.last_command=None; self.last_step=None
        errors=[]
        for n in self.nodes:
            try:n.stop()
            except Exception as e:errors.append(str(e))
        if errors:raise MotorError('STOP transmission failed; use physical cutoff: '+ '; '.join(errors))
    def stop_on_error(self):
        try:self.stop()
        except Exception as e:print(e,flush=True)
    def configure(self):
        try:
            self.stop(); time.sleep(.012)
            for n,s in zip(self.nodes,('left','right')):n.configure(self.c,s)
        except BaseException:self.stop_on_error();raise
    def calibrate(self):
        try:
            self.stop()
            for n in self.nodes:n.calibrate(self.c['node_parameters'])
        except BaseException:self.stop_on_error();raise
    def clear(self):
        self.stop()
        for n in self.nodes:n.clear()
    def start(self):
        # Both nodes must be configured and calibrated. No implicit configure, clear or calibration.
        try:
            self.stop(); time.sleep(.012)
            for n,s in zip(self.nodes,('left','right')):
                n.wait_state((3,)); cfg=n.config()
                if not(cfg['calibrated'] and cfg['encoder_valid'] and cfg['library_ok']):raise MotorError('Node not calibrated/healthy')
                if abs(cfg['bus_v']-self.c['bus_voltage'])>.00051 or abs(cfg['cap_v']-self.c['voltage_cap'])>.00051 or abs(cfg['kp']-self.c[s]['kp'])>.00051 or abs(cfg['ki']-self.c[s]['ki'])>.00051:
                    raise MotorError('Configuration mismatch; configure first')
                for k,v in self.c['node_parameters'].items():
                    if n.get_param(k)!=v:raise MotorError(f'Parameter mismatch: {k}')
            for n in self.nodes:n.arm()
            self.active=True; self.last_step=self.last_command=time.monotonic()
        except BaseException:self.stop_on_error();raise
    def set_target(self,left,right):
        if not self.active:raise MotorError('Call start first')
        limit=self.c['operating_max_rpm']
        for x in (left,right):
            if isinstance(x,bool) or not isinstance(x,(float,int)) or not math.isfinite(x):
                self.stop_on_error();raise MotorError('Invalid target')
        self.target=tuple(max(-limit,min(limit,x)) for x in (left,right)); self.last_command=time.monotonic()
    def step(self):
        if not self.active:raise MotorError('Drive not active')
        now=time.monotonic()
        try:
            if now-self.last_command>=self.c['command_timeout_s'] or now-self.last_step>=.15:
                raise MotorError('Host command or worker deadline expired')
            dt=min(now-self.last_step,.1); self.last_step=now
            for n in self.nodes:
                t=n.status().check()
                if t.state not in (4,5):raise MotorError(f'Unexpected motor state: {t}')
            for i,(n,d,target) in enumerate(zip(self.nodes,self.directions,self.target)):
                self.output[i]=ramp(self.output[i],target,dt,self.c['acceleration_rpm_s'],self.c['deceleration_rpm_s'])
                n.rpm(d*self.output[i])
            ts=[n.status().check() for n in self.nodes]
            if any(t.state not in (4,5) for t in ts):raise MotorError('Unexpected state after command')
            return ts
        except BaseException:self.stop_on_error();raise

def ramp(current,target,dt,acc,dec):
    # Ramp through zero before reversal. No sign overshoot.
    if current*target<0:target=0.
    rate=dec if abs(target)<abs(current) else acc
    step=dt*rate
    return current+max(-step,min(step,target-current))

class BusLock:
    def __init__(self,bus):self.path=f'/tmp/tennisbot-i2c-{bus}.lock'
    def __enter__(self):
        # Cooperative lock: other legacy/raw I2C processes must still be stopped.
        self.fd=os.open(self.path,os.O_CREAT|os.O_RDWR,0o600)
        try:fcntl.flock(self.fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:os.close(self.fd);raise MotorError('Another V4 motor client owns the bus')
        return self
    def __exit__(self,*args):os.close(self.fd)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',default=str(Path(__file__).with_name('motor_config.json')))
    sub=p.add_subparsers(dest='action',required=True)
    for k in ('status','read-config','configure','stop'):sub.add_parser(k)
    for k in ('calibrate','clear-fault','drive','vq'):
        q=sub.add_parser(k); q.add_argument('--bench-confirm',action='store_true',required=True,help='Wheels lifted and secured, external current/temperature monitoring, physical cutoff; clear only after cause investigated')
        if k=='drive':
            q.add_argument('left',type=float);q.add_argument('right',type=float);q.add_argument('--seconds',type=float,default=2)
        if k=='vq':
            q.add_argument('side',choices=['left','right']);q.add_argument('volts',type=float);q.add_argument('--seconds',type=float,default=2)
    a=p.parse_args();c=load_config(a.config)
    if a.action in ('drive','vq'):bounded('seconds',a.seconds,.2,5)
    if a.action=='drive':
        for v in (a.left,a.right):bounded('RPM',v,-c['operating_max_rpm'],c['operating_max_rpm'])
    if a.action=='vq':
        bounded('Vq',a.volts,-c['voltage_cap'],c['voltage_cap'])
        if abs(a.volts)<.001:p.error('Use a nonzero Vq or STOP')
    from smbus2 import SMBus
    with BusLock(c['bus']), SMBus(c['bus']) as bus:
        d=DualDrive(bus,c); energized=False
        try:
            if a.action=='status':
                for s,n in zip(('left','right'),d.nodes):print(s,n.status())
            elif a.action=='read-config':
                for s,n in zip(('left','right'),d.nodes):print(s,n.config(),{k:n.get_param(k) for k in PARAMS})
            elif a.action=='stop':d.stop()
            elif a.action=='configure':d.configure();print('Configuration verified')
            elif a.action=='clear-fault':d.clear();print('Cleared; configure/check and calibrate before drive')
            elif a.action=='calibrate':energized=True;d.calibrate();print('Both nodes READY')
            elif a.action=='drive':
                energized=True; d.start(); end=time.monotonic()+a.seconds; tick=time.monotonic()
                while time.monotonic()<end:
                    d.set_target(a.left,a.right);ts=d.step();print(' | '.join(map(str,ts)),flush=True)
                    tick+=1/c['frequency_hz'];time.sleep(max(0,tick-time.monotonic()))
            elif a.action=='vq':
                energized=True;d.stop();n=d.nodes[0 if a.side=='left' else 1]
                n.wait_state((3,));cfg=n.config()
                if abs(cfg['cap_v']-c['voltage_cap'])>.00051 or abs(cfg['bus_v']-c['bus_voltage'])>.00051:raise MotorError('Configure first')
                n.arm();end=time.monotonic()+a.seconds;tick=time.monotonic()
                while time.monotonic()<end:
                    n.vq(a.volts);t=n.status().check()
                    if t.state not in (4,5):raise MotorError(f'Unexpected Vq state: {t}')
                    print(t,flush=True)
                    tick+=1/c['frequency_hz'];time.sleep(max(0,tick-time.monotonic()))
        except BaseException:
            d.stop_on_error();raise
        finally:
            if energized:d.stop()

if __name__=='__main__':main()
