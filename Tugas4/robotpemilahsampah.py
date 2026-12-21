# -*- coding: utf-8 -*-
"""Port Python dari script Lua KUKA youBot - CoppeliaSim.
Kontrol dijalankan langsung melalui ZMQ Remote API (bukan menjalankan Lua).
Pasang program ini di komputer yang menjalankan CoppeliaSim.
"""
from __future__ import annotations
import math, time, traceback
from dataclasses import dataclass
from typing import Optional

try:
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
except ImportError as exc:
    raise SystemExit("Modul belum terpasang. Jalankan: python -m pip install coppeliasim-zmqremoteapi-client") from exc

# --------------------------- KONFIGURASI ---------------------------
CFG = {
    'robotPath': '/youBot', 'trashAlias': 'Rectangle13', 'binAlias': 'Cup',
    'timeLimit': 600.0, 'capacity': 2, 'routeMode': '2opt',
    'wheelRadius': 0.0475, 'lxPlusLy': 0.386, 'maxLinVel': 0.15,
    'maxRotVel': 0.3, 'kLin': 1.0, 'kYaw': 2.5, 'posTol': 0.015,
    'halfLen': 0.30, 'halfWid': 0.21, 'margin': 0.08,
    'targetMargin': 0.03, 'cubeRadius': 0.03,
    'jointSpeed': math.radians(40), 'reachFactor': 0.80,
    'tipExtra': 0.045, 'graspZOffset': 0.005, 'preGraspH': 0.10,
    'dropClear': 0.015, 'binMass': 0.5, 'perBin': 2,
    'graspTol': 0.06, 'maxAttempts': 3,
    'detectMode': 'camera', 'camAlias': 'kameraSampah',
    'camPos': None, 'camAreaHalf': 2.0, 'camFov': 60,
    'camRes': 512, 'camAutoCalib': True, 'showCamView': True,
    'blueMinusRed': 12, 'blueMinusGreen': 3, 'camTimeout': 8,
    'colorLearn': True, 'fallbackIfMissing': True,
    'minBlobPx': 6, 'maxBlobPx': 4000, 'servoIters': 3,
    'servoTol': 0.012, 'useGripper': True, 'calibrate': True,
    'host': 'localhost', 'port': 23000,
}
PLATFORM_SLOT = [[0,54.33,32.88,35.76,0], [0,40.74,45.81,59.24,0], [0,28.47,55.09,78.32,0]]
TRAVEL = [0,16,52,73,0]
DEG = math.pi / 180.0

class YouBotTrashCollector:
    def __init__(self):
        self.client = RemoteAPIClient(host=CFG['host'], port=CFG['port'])
        self.sim = self.client.getObject('sim')
        self.client.setStepping(True)
        self.H, self.G = {}, {}
        self.sgn = {'F':1, 'L':1, 'R':1, 'Q0':1, 'P':1}
        self.trash, self.bins, self.stored = [], [], []
        self.stats = {'firstTry':0, 'picked':0}
        self.gripperOpen = True
        self.T0 = 0.0
        self.cam = None
        self.camOwned = False
        self.camView = None
        self.colorModel = None
        self.CAM = {'sx':-1, 'sy':1, 'swap':False}
        self.useCamera = False
        self.detections = []

    # --------------------------- UTILITAS ---------------------------
    def log(self, msg, *args):
        if args: msg = msg % args
        print(f"[{self.now()-self.T0:6.1f}s] {msg}", flush=True)
    def now(self): return float(self.sim.getSimulationTime())
    def step(self):
        if CFG['useGripper'] and self.H.get('g1') is not None:
            try:
                self.sim.setJointTargetVelocity(self.H['g1'], 0.04 if self.gripperOpen else -0.04)
                self.sim.setJointTargetPosition(self.H['g2'], -self.sim.getJointPosition(self.H['g1']))
            except Exception: pass
        self.sim.step()
    def wait_for(self, sec):
        end = self.now() + sec
        while self.now() < end: self.step()
    def check_time(self):
        if self.now() - self.T0 > CFG['timeLimit']: raise TimeoutError('TIMEOUT')
    @staticmethod
    def clamp(v,a,b): return max(a,min(b,v))
    @staticmethod
    def wrap(a): return math.atan2(math.sin(a),math.cos(a))
    @staticmethod
    def dist2(ax,ay,bx,by): return math.hypot(ax-bx,ay-by)
    def pos(self,h): return list(self.sim.getObjectPosition(h, self.sim.handle_world))
    def world_to_robot(self,ex,ey,yaw):
        c,s=math.cos(yaw),math.sin(yaw)
        return c*ex+s*ey, -s*ex+c*ey

    # --------------------------- HANDLE SCENE ---------------------------
    def must_get(self,path):
        try: return self.sim.getObject(path)
        except Exception as e: raise RuntimeError(f"Objek tidak ditemukan: {path}") from e
    def alias(self,h):
        try: a=self.sim.getObjectAlias(h,-1)
        except Exception: a=self.sim.getObjectAlias(h,0)
        return str(a).rsplit('[',1)[0] if str(a).endswith(']') else str(a)
    def find_in_robot(self,name):
        for h in self.sim.getObjectsInTree(self.H['robot'],self.sim.handle_all,0):
            if self.alias(h)==name: return h
        raise RuntimeError(f'Tidak ada "{name}" di dalam {CFG["robotPath"]}')
    def inside_robot(self,h):
        p=self.sim.getObjectParent(h)
        while p!=-1:
            if p==self.H['robot']: return True
            p=self.sim.getObjectParent(p)
        return False
    def scene_objects_by_alias(self,alias):
        out=[]; seen=set()
        try: allh=self.sim.getObjectsInTree(self.sim.handle_scene,self.sim.handle_all,0)
        except Exception: allh=[]
        for h in allh:
            if h not in seen and h!=self.H['robot'] and not self.inside_robot(h) and self.alias(h)==alias:
                seen.add(h); out.append(h)
        if not out:
            for i in range(21):
                try:
                    h=self.sim.getObject('/'+alias,{'index':i,'noError':True})
                    if h!=-1 and h not in seen and not self.inside_robot(h): seen.add(h); out.append(h)
                except Exception: break
        return out
    def float_param(self,h,param_name,fallback):
        p=getattr(self.sim,param_name,None)
        if p is None: return fallback
        try: return float(self.sim.getObjectFloatParam(h,p))
        except Exception: return fallback
    def init_handles(self):
        self.H['robot']=self.must_get(CFG['robotPath'])
        self.H['wheel']={k:self.find_in_robot(n) for k,n in {
            'fl':'rollingJoint_fl','rl':'rollingJoint_rl','rr':'rollingJoint_rr','fr':'rollingJoint_fr'}.items()}
        self.H['arm']=[self.find_in_robot('youBotArmJoint'+str(i)) for i in range(5)]
        try:
            self.H['g1']=self.find_in_robot('youBotGripperJoint1'); self.H['g2']=self.find_in_robot('youBotGripperJoint2')
        except Exception: CFG['useGripper']=False; self.H['g1']=self.H['g2']=None
        self.trash=[]
        for h in self.scene_objects_by_alias(CFG['trashAlias']):
            half=self.float_param(h,'objfloatparam_objbbox_max_z',0.025)
            self.trash.append({'h':h,'name':f"{CFG['trashAlias']}#{len(self.trash)}",'state':'lantai','half':half})
        self.bins=[]
        for i,h in enumerate(self.scene_objects_by_alias(CFG['binAlias'])):
            p=self.pos(h); zmax=self.float_param(h,'objfloatparam_objbbox_max_z',0.05); xmax=self.float_param(h,'objfloatparam_objbbox_max_x',0.05)
            b={'h':h,'name':f'{CFG["binAlias"]}#{i}','top':p[2]+zmax,'radius':xmax,'p0':p,'count':0}
            if CFG['binMass'] is not None:
                try: self.sim.setShapeMass(h,CFG['binMass']); self.sim.resetDynamicObject(h)
                except Exception: pass
            self.bins.append(b)
        if not self.trash: raise RuntimeError(f'Tidak ada objek "{CFG["trashAlias"]}" di luar youBot')
        if not self.bins: raise RuntimeError(f'Tidak ada objek "{CFG["binAlias"]}" di scene')
        self.log('Ditemukan %d sampah dan %d tempat sampah (ukuran balok ~%.3f m)',len(self.trash),len(self.bins),2*self.trash[0]['half'])
        for b in self.bins: self.log('%s: radius %.3f m, tinggi bibir %.3f m',b['name'],b['radius'],b['top'])

    # --------------------------- POSE & MECANUM ---------------------------
    def arm_base_pose(self):
        c=self.pos(self.H['robot']); j=self.pos(self.H['arm'][0])
        return j[0],j[1],math.atan2(j[1]-c[1],j[0]-c[0])
    def set_wheels(self,vf,vl,wz):
        vf*=self.sgn['F']; vl*=self.sgn['L']; wz*=self.sgn['R']
        k,r=CFG['lxPlusLy'],CFG['wheelRadius']; wh=self.H['wheel']
        self.sim.setJointTargetVelocity(wh['fl'],-(vf-vl-k*wz)/r)
        self.sim.setJointTargetVelocity(wh['rl'],-(vf+vl-k*wz)/r)
        self.sim.setJointTargetVelocity(wh['rr'],-(vf-vl+k*wz)/r)
        self.sim.setJointTargetVelocity(wh['fr'],-(vf+vl+k*wz)/r)
    def drive_to(self,gx,gy,timeout=40):
        t0=self.now()
        while True:
            x,y,yaw=self.arm_base_pose(); ex,ey=gx-x,gy-y; d=math.hypot(ex,ey)
            if d<CFG['posTol']: break
            if self.now()-t0>timeout: self.log('driveTo timeout, sisa galat %.3f m',d); break
            ef,el=self.world_to_robot(ex,ey,yaw); vf,vl=CFG['kLin']*ef,CFG['kLin']*el
            n=math.hypot(vf,vl); vmax=CFG['maxLinVel']
            if n>vmax: vf,vl=vf*vmax/n,vl*vmax/n
            if 0<n<0.02: vf,vl=vf*0.02/n,vl*0.02/n
            w=self.clamp(CFG['kYaw']*self.wrap(self.G['yawRef']-yaw),-CFG['maxRotVel'],CFG['maxRotVel'])
            self.set_wheels(vf,vl,w); self.check_time(); self.step()
        self.set_wheels(0,0,0); self.wait_for(0.3)

    # --------------------------- COLLISION PATH ---------------------------
    def obstacles(self,target_h=None):
        out=[]
        for b in self.bins:
            p=self.pos(b['h']); out.append({'x':p[0],'y':p[1],'r':b['radius'],'m':CFG['targetMargin'] if b['h']==target_h else CFG['margin'],'name':b['name']})
        for d in self.G.get('detections',[]):
            ist=self.G.get('targetXY') and self.dist2(d['x'],d['y'],*self.G['targetXY'])<0.06
            out.append({'x':d['x'],'y':d['y'],'r':CFG['cubeRadius'],'m':CFG['targetMargin'] if ist else CFG['margin'],'name':'balok'})
        return out
    def hit_at(self,jx,jy,obs,skip=None):
        c,s=math.cos(self.G['yawRef']),math.sin(self.G['yawRef']); cx,cy=jx-c*self.G['j0Off'],jy-s*self.G['j0Off']
        for o in obs:
            if skip and id(o) in skip: continue
            f,l=self.world_to_robot(o['x']-cx,o['y']-cy,self.G['yawRef']); m=o['r']+o['m']
            if abs(f)<CFG['halfLen']+m and abs(l)<CFG['halfWid']+m: return o
        return None
    def segment_hit(self,ax,ay,bx,by,obs):
        skip={id(o) for o in obs if self.hit_at(ax,ay,[o])}; L=self.dist2(ax,ay,bx,by); n=max(1,math.ceil(L/0.03))
        for k in range(1,n+1):
            t=k/n; o=self.hit_at(ax+(bx-ax)*t,ay+(by-ay)*t,obs,skip)
            if o: return o
        return None
    def plan_path(self,sx,sy,gx,gy,obs,depth):
        o=self.segment_hit(sx,sy,gx,gy,obs)
        if not o: return [[gx,gy]]
        if depth<=0: return None
        r0=math.hypot(CFG['halfLen'],CFG['halfWid'])+o['r']+o['m']+0.05; c,s=math.cos(self.G['yawRef']),math.sin(self.G['yawRef'])
        best=None; best_len=float('inf')
        for radius in (r0,r0+0.30):
            for k in range(12):
                a=k*math.pi/6; cx,cy=o['x']+radius*math.cos(a),o['y']+radius*math.sin(a); wx,wy=cx+c*self.G['j0Off'],cy+s*self.G['j0Off']
                if not self.hit_at(wx,wy,obs):
                    p1=self.plan_path(sx,sy,wx,wy,obs,depth-1); p2=self.plan_path(wx,wy,gx,gy,obs,depth-1) if p1 else None
                    if p1 and p2:
                        full=p1+p2; length=0; px,py=sx,sy
                        for q in full: length+=self.dist2(px,py,q[0],q[1]); px,py=q
                        if length<best_len: best,best_len=full,length
        return best
    def go_to(self,gx,gy,target_h=None):
        sx,sy,_=self.arm_base_pose(); path=self.plan_path(sx,sy,gx,gy,self.obstacles(target_h),2)
        if not path: self.log('PERINGATAN: jalur bebas tabrakan tidak ditemukan; memakai jalur langsung'); path=[[gx,gy]]
        elif len(path)>1: self.log('jalur memutar lewat %d titik belok',len(path)-1)
        for p in path: self.drive_to(p[0],p[1])

    # --------------------------- ARM / IK ---------------------------
    def apply_sign(self,q): return [q[0]*self.sgn['Q0'],q[1]*self.sgn['P'],q[2]*self.sgn['P'],q[3]*self.sgn['P'],q[4]]
    def move_arm_raw(self,target,speed=None):
        joints=self.H['arm']; q0=[self.sim.getJointPosition(h) for h in joints]; maxd=max(abs(a-b) for a,b in zip(target,q0)); duration=max(maxd/(speed or CFG['jointSpeed']),0.2); t0=self.now()
        while True:
            a=min((self.now()-t0)/duration,1.0)
            for h,q,qt in zip(joints,q0,target): self.sim.setJointTargetPosition(h,q+(qt-q)*a)
            self.check_time(); self.step()
            if a>=1: break
        t1=self.now()
        while self.now()-t1<1.5:
            if all(abs(self.sim.getJointPosition(h)-q)<=0.02 for h,q in zip(joints,target)): break
            self.step()
    def move_arm(self,q,speed=None): self.move_arm_raw(self.apply_sign(q),speed)
    def move_arm_deg(self,q,speed=None): self.move_arm([v*DEG for v in q],speed)
    def measure_geometry(self):
        j=[self.pos(h) for h in self.H['arm']]
        d3=lambda a,b: math.dist(a,b)
        self.G['a1']=self.dist2(j[0][0],j[0][1],j[1][0],j[1][1]); self.G['a2']=d3(j[1],j[2]); self.G['a3']=d3(j[2],j[3])
        if self.H.get('g1') is not None:
            p1,p2=self.pos(self.H['g1']),self.pos(self.H['g2']); m=[(a+b)/2 for a,b in zip(p1,p2)]; self.G['L3']=d3(j[3],m)+CFG['tipExtra']
        else: self.G['L3']=0.2175
        self.log('Geometri lengan: a1=%.3f a2=%.3f a3=%.3f L3=%.3f m',self.G['a1'],self.G['a2'],self.G['a3'],self.G['L3'])
    def tip_pos(self):
        j3=self.pos(self.H['arm'][3])
        if self.H.get('g1') is None: return j3
        p1,p2=self.pos(self.H['g1']),self.pos(self.H['g2']); m=[(a+b)/2 for a,b in zip(p1,p2)]; v=[m[i]-j3[i] for i in range(3)]; n=math.sqrt(sum(x*x for x in v))
        return [m[i]+v[i]/n*CFG['tipExtra'] for i in range(3)]
    def ik(self,tx,ty,tz):
        x0,y0,yaw=self.arm_base_pose(); ef,el=self.world_to_robot(tx-x0,ty-y0,yaw); q0=math.atan2(el,ef); r=math.hypot(ef,el)-self.G['a1']; zw=(tz+self.G['L3'])-self.pos(self.H['arm'][1])[2]
        c2=(r*r+zw*zw-self.G['a2']**2-self.G['a3']**2)/(2*self.G['a2']*self.G['a3'])
        if c2>1 or c2< -1: return None
        t2=math.acos(c2); t1=math.atan2(r,zw)-math.atan2(self.G['a3']*math.sin(t2),self.G['a2']+self.G['a3']*math.cos(t2)); t3=math.pi-t1-t2
        return [q0,-t1,-t2,-t3,0]
    def standoff(self,tz):
        dz=(tz+self.G['L3'])-self.pos(self.H['arm'][1])[2]; D=CFG['reachFactor']*(self.G['a2']+self.G['a3']); horiz=math.sqrt(D*D-dz*dz) if D>abs(dz) else 0.05
        return horiz+self.G['a1']

    # --------------------------- GRIPPER / ATTACH ---------------------------
    def set_gripper(self,opened): self.gripperOpen=opened; self.wait_for(0.6)
    def set_physics(self,h,dynamic):
        self.sim.setObjectInt32Param(h,self.sim.shapeintparam_static,0 if dynamic else 1)
        self.sim.setObjectInt32Param(h,self.sim.shapeintparam_respondable,1 if dynamic else 0); self.sim.resetDynamicObject(h)
    def attach_to_wrist(self,h): self.set_physics(h,False); self.sim.setObjectParent(h,self.H['arm'][4],True)
    def store_on_base(self,h): self.sim.setObjectParent(h,self.H['robot'],True)
    def release(self,h): self.sim.setObjectParent(h,-1,True); self.set_physics(h,True)

    # --------------------------- KALIBRASI ---------------------------
    def trial(self,vf,vl,w,dur):
        _,_,yaw0=self.arm_base_pose(); c0=self.pos(self.H['robot']); t=self.now()
        while self.now()-t<dur: self.set_wheels(vf,vl,w); self.step()
        self.set_wheels(0,0,0); self.wait_for(0.5); c1=self.pos(self.H['robot']); _,_,yaw1=self.arm_base_pose(); df,dl=self.world_to_robot(c1[0]-c0[0],c1[1]-c0[1],yaw0)
        return df,dl,self.wrap(yaw1-yaw0)
    def calibrate(self):
        self.log('== KALIBRASI base =='); f,l,y=self.trial(0.1,0,0,1)
        if f<0:self.sgn['F']=-1
        if abs(f)<0.02:self.log('PERINGATAN: base hampir tidak bergerak. Periksa mode motor roda.')
        self.log('Maju 0.100 m -> maju %.3f, samping %.3f, putar %.1f deg',f,l,y/DEG)
        self.trial(-0.1,0,0,1); f,l,y=self.trial(0,0.1,0,1)
        if l<0:self.sgn['L']=-1
        self.log('Kiri 0.100 m -> samping %.3f, maju %.3f, putar %.1f deg',l,f,y/DEG); self.trial(0,-0.1,0,1)
        f,l,y=self.trial(0,0,0.3,1)
        if y<0:self.sgn['R']=-1
        self.log('Putar 17.2 deg -> terukur %.1f deg',y/DEG); self.trial(0,0,-0.3,1)
        self.log('Tanda roda: F=%d L=%d R=%d',self.sgn['F'],self.sgn['L'],self.sgn['R'])
        self.log('== KALIBRASI lengan =='); self.move_arm_raw([0]*5); _,_,yaw=self.arm_base_pose(); j1a=self.pos(self.H['arm'][2])
        self.move_arm_raw([0,-0.3,0,0,0]); j1b=self.pos(self.H['arm'][2]); df,_=self.world_to_robot(j1b[0]-j1a[0],j1b[1]-j1a[1],yaw)
        if df<0:self.sgn['P']=-1
        self.move_arm_raw([0.3,0,0,0,0]); j1c=self.pos(self.H['arm'][2]); _,dl=self.world_to_robot(j1c[0]-j1a[0],j1c[1]-j1a[1],yaw)
        if dl<0:self.sgn['Q0']=-1
        self.log('Tanda sendi: Q0=%d pitch=%d',self.sgn['Q0'],self.sgn['P']); self.move_arm_raw([0]*5)

    # --------------------------- KAMERA ---------------------------
    def setup_camera(self):
        try: self.cam=self.sim.getObject('/'+CFG['camAlias']); self.camOwned=False; self.log('Kamera memakai /%s',CFG['camAlias'])
        except Exception:
            # Vision sensor dibuat melalui API remote. Parameter mengikuti struktur createVisionSensor CoppeliaSim.
            opts=1+2+4+8; res=CFG['camRes']; fov=CFG['camFov']*DEG
            self.cam=self.sim.createVisionSensor(opts,[res,res,0,0],[0.05,10,fov,1,0,0,0.3,0.3,0.3,0,0]); self.camOwned=True
            p=CFG['camPos']
            if p is None:
                points=[self.pos(self.H['robot'])]+[self.pos(b['h']) for b in self.bins]; hgt=CFG['camAreaHalf']/math.tan(fov/2)
                p=[sum(q[i] for q in points)/len(points) for i in range(2)]+[hgt]
            self.sim.setObjectPosition(self.cam,self.sim.handle_world,p); self.sim.setObjectOrientation(self.cam,self.sim.handle_world,[math.pi,0,0])
            try:self.sim.setObjectAlias(self.cam,'kameraSampah')
            except Exception:pass
            self.log('Kamera dibuat di %s, %dx%d',p,res,res)
        # Tampilkan feed kamera pada floating view CoppeliaSim.
        # Ini hanya visualisasi; deteksi tetap dilakukan dari getVisionSensorImg().
        if CFG.get('showCamView', True):
            try:
                if self.camView is None:
                    self.camView = self.sim.floatingViewAdd(0.72, 0.68, 0.26, 0.28, 0)
                self.sim.adjustView(self.camView, self.cam, 64)
                self.log('Tampilan kamera aktif (floating view).')
            except Exception as e:
                self.log('PERINGATAN tampilan kamera tidak tersedia: %s', e)
        return True
    def read_image(self):
        try:self.sim.handleVisionSensor(self.cam)
        except Exception:pass
        img,res=self.sim.getVisionSensorImg(self.cam)
        if isinstance(res,(list,tuple)): w,h=int(res[0]),int(res[1])
        else:
            rr=self.sim.getVisionSensorRes(self.cam); w,h=int(rr[0]),int(rr[1])
        if not isinstance(img,(bytes,bytearray)): img=bytes(img)
        return bytes(img),w,h
    def is_trash_color(self,r,g,b):
        if self.colorModel:
            c=self.colorModel['cube']; dc=sum((v-c[i])**2 for i,v in enumerate((r,g,b)))
            if dc>self.colorModel['maxD2']:return False
            return all(sum((v-q[i])**2 for i,v in enumerate((r,g,b)))>=dc for q in self.colorModel['bg'])
        return b-r>=CFG['blueMinusRed'] and b-g>=CFG['blueMinusGreen']
    def find_blobs(self):
        img,w,h=self.read_image(); bpp=len(img)//(w*h)
        if bpp<3: return [],w,h
        try: import numpy as np
        except ImportError as e: raise RuntimeError('Deteksi kamera membutuhkan numpy. Jalankan pip install numpy') from e
        arr=np.frombuffer(img,dtype=np.uint8).reshape((h,w,bpp))[:,:,:3]; rgb=arr.astype(np.int16)
        if self.colorModel:
            c=np.array(self.colorModel['cube']); dc=np.sum((rgb-c)**2,axis=2); mask=dc<=self.colorModel['maxD2']
            for bg in self.colorModel['bg']: mask &= np.sum((rgb-np.array(bg))**2,axis=2)>=dc
        else: mask=(rgb[:,:,2]-rgb[:,:,0]>=CFG['blueMinusRed']) & (rgb[:,:,2]-rgb[:,:,1]>=CFG['blueMinusGreen'])
        count=int(mask.sum()); self.G['camMaskPx']=count; self.G['camMaxBR']=int((rgb[:,:,2]-rgb[:,:,0]).max())
        if count>0.05*w*h:return [],w,h
        try: import cv2
        except ImportError as e: raise RuntimeError('Deteksi blob membutuhkan opencv-python. Jalankan pip install opencv-python') from e
        n,labels,stats,cent=cv2.connectedComponentsWithStats(mask.astype('uint8'),8)
        blobs=[]
        for i in range(1,n):
            area=int(stats[i,cv2.CC_STAT_AREA])
            if CFG['minBlobPx']<=area<=CFG['maxBlobPx']:blobs.append({'u':float(cent[i,0]),'v':float(cent[i,1]),'area':area})
        return blobs,w,h
    def pixel_to_world(self,u,v,w,h,zplane):
        fov=self.sim.getObjectFloatParam(self.cam,self.sim.visionfloatparam_perspective_angle); t=math.tan(fov/2)
        a,b=(t,t*h/w) if w>=h else (t*w/h,t); nx=(u+0.5)/w*2-1; ny=(v+0.5)/h*2-1
        if self.CAM['swap']:nx,ny=ny,nx
        xs=self.CAM['sx']*a*nx; ys=self.CAM['sy']*b*ny; M=self.sim.getObjectMatrix(self.cam,self.sim.handle_world)
        dx=xs*M[0]+ys*M[1]+M[2]; dy=xs*M[4]+ys*M[5]+M[6]; dz=xs*M[8]+ys*M[9]+M[10]
        if abs(dz)<1e-6:return None
        k=(zplane-M[11])/dz; return M[3]+k*dx,M[7]+k*dy
    def ignored_area(self,x,y):
        c=self.pos(self.H['robot']); _,_,yaw=self.arm_base_pose(); f,l=self.world_to_robot(x-c[0],y-c[1],yaw)
        if abs(f)<CFG['halfLen']+0.05 and abs(l)<CFG['halfWid']+0.05:return True
        return any(self.dist2(x,y,*self.pos(b['h'])[:2])<b['radius']+0.05 for b in self.bins)
    def camera_detect(self):
        blobs,w,h=self.find_blobs(); out=[]
        for bl in blobs:
            xy=self.pixel_to_world(bl['u'],bl['v'],w,h,self.G['trashHalf'])
            if xy and not self.ignored_area(*xy):out.append({'x':xy[0],'y':xy[1],'area':bl['area']})
        return out,len(blobs)
    def scene_detect(self):
        return [{'x':(p:=self.pos(c['h']))[0],'y':p[1]} for c in self.trash if c['state']=='lantai']
    def detection_error(self,det):
        truth=self.scene_detect(); errors=[]
        for d in det:
            if truth:errors.append(min(self.dist2(d['x'],d['y'],t['x'],t['y']) for t in truth))
        return (sum(errors)/len(errors) if errors else math.inf,max(errors,default=0),len(errors),len(truth))
    def calibrate_camera(self):
        blobs,w,h=self.find_blobs(); truth=self.scene_detect(); best=None
        for swap in (False,True):
            for sx in (-1,1):
                for sy in (-1,1):
                    self.CAM.update(swap=swap,sx=sx,sy=sy); det=[]
                    for bl in blobs:
                        xy=self.pixel_to_world(bl['u'],bl['v'],w,h,self.G['trashHalf'])
                        if xy:det.append({'x':xy[0],'y':xy[1]})
                    e=self.detection_error(det)[0]
                    if best is None or e<best[0]:best=(e,swap,sx,sy)
        if best:self.CAM.update(swap=best[1],sx=best[2],sy=best[3]); self.log('Kalibrasi kamera galat rata-rata %.3f m',best[0])
    def world_to_pixel(self, x, y, z, w, h):
        """Kebalikan pixel_to_world, mengikuti transformasi kamera pada Lua."""
        fov=self.sim.getObjectFloatParam(self.cam,self.sim.visionfloatparam_perspective_angle)
        t=math.tan(fov/2); a,b=(t,t*h/w) if w>=h else (t*w/h,t)
        M=self.sim.getObjectMatrix(self.cam,self.sim.handle_world)
        dx,dy,dz=x-M[3],y-M[7],z-M[11]
        zc=dx*M[2]+dy*M[6]+dz*M[10]
        if zc<=0:return None
        xs=(dx*M[0]+dy*M[4]+dz*M[8])/zc
        ys=(dx*M[1]+dy*M[5]+dz*M[9])/zc
        nx,ny=xs/(self.CAM['sx']*a),ys/(self.CAM['sy']*b)
        if self.CAM['swap']:nx,ny=ny,nx
        return (nx+1)*w/2-0.5,(ny+1)*h/2-0.5

    def learn_colors(self):
        """Port algoritma Lua: semua balok, lima piksel per balok, k-means latar K=6."""
        import numpy as np
        img,w,h=self.read_image()
        if not img or w<1 or h<1:return False
        bpp=len(img)//(w*h)
        if bpp<3:return False
        arr=np.frombuffer(img,dtype=np.uint8).reshape((h,w,bpp))[:,:,:3]
        truth=self.scene_detect()
        if not truth:return False
        mean=arr.reshape(-1,3)[::97].astype(float).mean(axis=0)
        best=None
        for swap in (False,True):
            for sx in (-1,1):
                for sy in (-1,1):
                    self.CAM.update(swap=swap,sx=sx,sy=sy)
                    samples=[];score=0.0
                    for q in truth:
                        uv=self.world_to_pixel(q['x'],q['y'],self.G['trashHalf']*2,w,h)
                        if uv is None:continue
                        u,v=uv
                        for du,dv in ((0,0),(1,0),(-1,0),(0,1),(0,-1)):
                            uu,vv=int(math.floor(u+du+0.5)),int(math.floor(v+dv+0.5))
                            if 0<=uu<w and 0<=vv<h:
                                c=arr[vv,uu,:].astype(float);samples.append(c)
                                score+=float(np.linalg.norm(c-mean))
                    if samples:
                        score/=len(samples)
                        if best is None or score>best[0]:best=(score,swap,sx,sy,samples)
        if best is None:return False
        _,swap,sx,sy,samples=best
        self.CAM.update(swap=swap,sx=sx,sy=sy)
        cube=np.mean(np.asarray(samples,dtype=float),axis=0)
        cubes_px=[]
        for q in truth:
            uv=self.world_to_pixel(q['x'],q['y'],self.G['trashHalf']*2,w,h)
            if uv is not None:cubes_px.append(uv)
        bg=[]
        for i in range(0,w*h,53):
            u,v=i%w,i//w
            if all(abs(u-q[0])>=6 or abs(v-q[1])>=6 for q in cubes_px):
                bg.append(arr[v,u,:].astype(float))
        if not bg:return False
        bg=np.asarray(bg,dtype=float);K=6
        cent=bg[np.linspace(0,len(bg)-1,K).astype(int)].copy()
        for _ in range(8):
            labels=np.argmin(((bg[:,None,:]-cent[None,:,:])**2).sum(axis=2),axis=1)
            for k in range(K):
                if np.any(labels==k):cent[k]=bg[labels==k].mean(axis=0)
        keep=[];sep=float('inf')
        for c in cent:
            d=float(np.linalg.norm(c-cube))
            if d>12:keep.append(c.tolist());sep=min(sep,d)
        self.colorModel={'cube':cube.tolist(),'bg':keep,'maxD2':(max(sep,20)*0.75)**2}
        self.log('Kalibrasi warna: RGB(%d,%d,%d), %d sampel balok, %d warna latar, jarak latar %.1f',
                 int(cube[0]),int(cube[1]),int(cube[2]),len(samples),len(keep),sep)
        self.log('Kalibrasi kamera: swap=%s sx=%d sy=%d',swap,sx,sy)
        return True

    def detect_trash(self):
        if self.useCamera:
            try:det,_=self.camera_detect()
            except Exception as e:self.log('PERINGATAN deteksi kamera gagal: %s; pakai scene',e);det=self.scene_detect()
        else:det=self.scene_detect()
        self.G['detections']=det;return det
    def report_detection(self,tag):
        det,nblob=self.camera_detect(); mean,mx,n,truth=self.detection_error(det)
        self.log('[%s] Kamera: %d piksel, %d blob, %d/%d sampah',tag,self.G.get('camMaskPx',0),nblob,len(det),truth)
        if n:self.log('Galat posisi: rata-rata %.1f mm, maks %.1f mm',mean*1000,mx*1000)
        return len(det),truth

    # --------------------------- RUTE ---------------------------
    def path_len(self,sx,sy,pts,order):
        length=0;x,y=sx,sy
        for i in order:length+=self.dist2(x,y,pts[i]['x'],pts[i]['y']);x,y=pts[i]['x'],pts[i]['y']
        return length
    def nearest_neighbor(self,sx,sy,pts):
        used=set();order=[];x,y=sx,sy
        for _ in pts:
            i=min((i for i in range(len(pts)) if i not in used),key=lambda i:self.dist2(x,y,pts[i]['x'],pts[i]['y']))
            used.add(i);order.append(i);x,y=pts[i]['x'],pts[i]['y']
        return order
    def two_opt(self,sx,sy,pts,order):
        improved=True
        while improved:
            improved=False
            for i in range(len(order)-1):
                for k in range(i+1,len(order)):
                    new=order[:i]+list(reversed(order[i:k+1]))+order[k+1:]
                    if self.path_len(sx,sy,pts,new)<self.path_len(sx,sy,pts,order)-1e-6:order=new;improved=True
        return order
    def plan_route(self):
        sx,sy,_=self.arm_base_pose();pts=self.detect_trash()
        if not pts:return []
        nn=self.nearest_neighbor(sx,sy,pts);opt=self.two_opt(sx,sy,pts,nn.copy())
        self.log('Rute NN %.2f m | 2-opt %.2f m',self.path_len(sx,sy,pts,nn),self.path_len(sx,sy,pts,opt));order=nn if CFG['routeMode']=='nn' else opt
        return [{'x':pts[i]['x'],'y':pts[i]['y']} for i in order]

    # --------------------------- PICK / DROP ---------------------------
    def reachable(self,r,tz):
        rr=r-self.G['a1'];dz=(tz+self.G['L3'])-self.pos(self.H['arm'][1])[2];d=math.hypot(rr,dz)
        return d<=0.97*(self.G['a2']+self.G['a3']) and d>=abs(self.G['a2']-self.G['a3'])+0.02
    def approach_point(self,tx,ty,tz,target_h=None,target_r=0.03,allow_turn=False):
        rmin=(CFG['halfLen']-self.G['j0Off'])+target_r+CFG['targetMargin']+0.01;r=max(self.standoff(tz),rmin)
        if not self.reachable(r,tz):self.log('PERINGATAN target mendekati batas jangkauan')
        obs=self.obstacles(target_h);yaw0=self.G['yawRef'];turns=(0,90,-90,180) if allow_turn else (0,)
        for turn in turns:
            self.G['yawRef']=self.wrap(yaw0+turn*DEG)
            for phi in (0,20,-20,40,-40,60,-60,80,-80):
                a=self.G['yawRef']+phi*DEG;jx,jy=tx-math.cos(a)*r,ty-math.sin(a)*r
                if not self.hit_at(jx,jy,obs):yaw=self.G['yawRef'];self.G['yawRef']=yaw0;return jx,jy,yaw
        self.G['yawRef']=yaw0;self.log('PERINGATAN semua posisi pendekatan terhalang');return tx-math.cos(yaw0)*r,ty-math.sin(yaw0)*r,yaw0
    def rotate_to(self,yaw):
        t0=self.now()
        while True:
            _,_,cur=self.arm_base_pose();e=self.wrap(yaw-cur)
            if abs(e)<0.01 or self.now()-t0>20:break
            self.set_wheels(0,0,self.clamp(CFG['kYaw']*e,-CFG['maxRotVel'],CFG['maxRotVel']));self.check_time();self.step()
        self.set_wheels(0,0,0);self.wait_for(0.3);self.G['yawRef']=yaw
    def locate(self,x,y,maxd=0.30):
        ds=self.detect_trash(); cand=[d for d in ds if self.dist2(d['x'],d['y'],x,y)<maxd]
        return min(cand,key=lambda d:self.dist2(d['x'],d['y'],x,y)) if cand else None
    def cube_at_tip(self):
        t=self.tip_pos();cand=[]
        for c in self.trash:
            if c['state'] in ('lantai','gagal'):
                p=self.pos(c['h']);cand.append((math.dist(t,p),c))
        if not cand: return None, math.inf
        best=min(cand,key=lambda z:z[0]); return best[1],best[0]
    def pick_and_store(self,tp):
        tstart=self.now();tz=self.G['trashHalf']+CFG['graspZOffset']
        for attempt in range(1,CFG['maxAttempts']+1):
            d0=self.locate(tp['x'],tp['y'])
            if not d0:self.log('Sampah tidak terlihat lagi');return False
            tp.update(x=d0['x'],y=d0['y']);self.G['targetXY']=[tp['x'],tp['y']];self.log('DEKATI sampah (%.2f, %.2f), percobaan %d',tp['x'],tp['y'],attempt)
            gx,gy,_=self.approach_point(tp['x'],tp['y'],tz,None,CFG['cubeRadius']);self.go_to(gx,gy)
            for k in range(CFG['servoIters']):
                d=self.locate(tp['x'],tp['y'],0.15)
                if not d:break
                tp.update(x=d['x'],y=d['y']);self.G['targetXY']=[tp['x'],tp['y']];x0,y0,_=self.arm_base_pose();gx2,gy2,_=self.approach_point(tp['x'],tp['y'],tz,None,CFG['cubeRadius']);err=self.dist2(x0,y0,gx2,gy2)
                if err<CFG['servoTol']:break
                self.drive_to(gx2,gy2,10)
            qpre,qg=self.ik(tp['x'],tp['y'],tz+CFG['preGraspH']),self.ik(tp['x'],tp['y'],tz)
            if qpre and qg:
                self.log('AMBIL');self.set_gripper(True);self.move_arm(qpre);self.move_arm(qg,CFG['jointSpeed']*0.5);self.set_gripper(False);cube,d=self.cube_at_tip()
                if cube and d<CFG['graspTol']:
                    self.attach_to_wrist(cube['h']);self.move_arm(qpre);slot=len(self.stored);self.log('SIMPAN %s ke slot %d',cube['name'],slot+1);self.move_arm_deg(TRAVEL);self.move_arm_deg(PLATFORM_SLOT[slot],CFG['jointSpeed']*0.6);self.store_on_base(cube['h']);self.set_gripper(True);self.move_arm_deg(TRAVEL);cube['state']='kompartemen';self.stored.append({'cube':cube,'slot':slot});self.stats['picked']+=1
                    if attempt==1:self.stats['firstTry']+=1
                    cube['tPick']=self.now()-tstart;self.G['targetXY']=None;return True
                self.log('Gagal genggam, jarak %.3f m',d);self.set_gripper(True);self.move_arm(qpre)
            else:self.log('Target di luar jangkauan IK')
            self.move_arm_deg(TRAVEL)
        self.G['targetXY']=None;return False
    def choose_bin(self):
        x,y,_=self.arm_base_pose();available=[b for b in self.bins if b['count']<CFG['perBin']]
        if not available:available=self.bins
        return min(available,key=lambda b:(b['count'],self.dist2(x,y,*self.pos(b['h'])[:2])))
    def approach_bin(self,b,tz):
        p=self.pos(b['h']);gx,gy,yaw=self.approach_point(p[0],p[1],tz,b['h'],b['radius'],True)
        if abs(self.wrap(yaw-self.G['yawRef']))>0.05:self.rotate_to(yaw)
        self.go_to(gx,gy,b['h'])
    def dump_all(self):
        if not self.stored:return
        b=self.choose_bin();maxhalf=max(s['cube']['half'] for s in self.stored);tz=b['top']+maxhalf+CFG['dropClear'];self.log('BUANG %d balok ke %s',len(self.stored),b['name']);self.approach_bin(b,tz)
        for s in reversed(self.stored.copy()):
            self.move_arm_deg(TRAVEL);self.set_gripper(True);self.move_arm_deg(PLATFORM_SLOT[s['slot']],CFG['jointSpeed']*0.6);self.set_gripper(False);self.attach_to_wrist(s['cube']['h']);self.move_arm_deg(TRAVEL);bp=self.pos(b['h']);q=self.ik(bp[0],bp[1],tz)
            if q is None:self.approach_bin(b,tz);bp=self.pos(b['h']);q=self.ik(bp[0],bp[1],tz)
            if q:
                above=self.ik(bp[0],bp[1],tz+0.08)
                if above:self.move_arm(above)
                self.move_arm(q,CFG['jointSpeed']*0.3);self.wait_for(0.5);self.release(s['cube']['h']);self.set_gripper(True);self.wait_for(1.0)
                if above:self.move_arm(above,CFG['jointSpeed']*0.5)
                s['cube']['state']='dilepas';b['count']+=1
            else:
                self.log('GAGAL: %s tidak terjangkau',b['name']);self.move_arm_deg(PLATFORM_SLOT[s['slot']],CFG['jointSpeed']*0.6);self.store_on_base(s['cube']['h']);s['cube']['state']='gagal buang'
            s['cube']['tDone']=self.now()-self.T0;self.log('%s: %s',s['cube']['name'],s['cube']['state']);self.stored.remove(s)
        self.move_arm_deg(TRAVEL)

    # --------------------------- LAPORAN / MAIN ---------------------------
    def in_any_bin(self,h):
        p=self.pos(h)
        for b in self.bins:
            bp=self.pos(b['h'])
            if self.dist2(p[0],p[1],bp[0],bp[1])<b['radius'] and p[2]<b['top']:return b['name']
        return None
    def report(self,reason):
        try:self.set_wheels(0,0,0);self.wait_for(1)
        except Exception:pass
        total=self.now()-self.T0;self.log('================ LAPORAN ================');inside=0
        for c in self.trash:
            b=self.in_any_bin(c['h'])
            if b:inside+=1
            self.log('%s: status=%s, di tempat sampah=%s, waktu ambil=%s',c['name'],c['state'],b or 'TIDAK',f"{c.get('tPick',0):.1f} s" if 'tPick' in c else '-')
        moved=0
        for b in self.bins:
            p=self.pos(b['h']);m=self.sim.getObjectMatrix(b['h'],self.sim.handle_world);tipped=m[10]<0.9;shift=self.dist2(p[0],p[1],b['p0'][0],b['p0'][1])
            if tipped or shift>0.02:moved+=1;self.log('TABRAKAN: %s %s (geser %.2f m)',b['name'],'TERGULING' if tipped else 'tergeser',shift)
        self.log('Selesai karena: %s',reason);self.log('Total waktu: %.1f s / %.0f s',total,CFG['timeLimit'])
        self.log('HASIL: %d dari %d balok masuk tempat sampah',inside,len(self.trash));self.log('Tempat sampah tergeser/terguling: %d',moved);self.log('Ambil sukses percobaan pertama: %d/%d',self.stats['firstTry'],len(self.trash))
    def main(self):
        self.init_handles()
        for c in self.trash:
            p=self.pos(c['h'])
            if p[2]>0.08:self.log('PERINGATAN %s tidak di lantai (z=%.2f)',c['name'],p[2])
        _,_,yaw=self.arm_base_pose();self.G['yawRef']=yaw;self.measure_geometry();c=self.pos(self.H['robot']);j=self.pos(self.H['arm'][0]);self.G['j0Off']=self.dist2(c[0],c[1],j[0],j[1]);self.log('Jarak pusat base ke sendi lengan 0: %.3f m',self.G['j0Off'])
        if CFG['calibrate']:self.calibrate()
        _,_,self.G['yawRef']=self.arm_base_pose();self.move_arm_deg(TRAVEL);self.set_gripper(True);self.G['trashHalf']=self.trash[0]['half'];self.useCamera=False
        if CFG['detectMode']=='camera':
            try:
                self.setup_camera();self.wait_for(0.2)
                self.log('Kamera overhead siap: alias=%s, resolusi=%dx%d, FOV=%d derajat',
                         CFG['camAlias'], CFG['camRes'], CFG['camRes'], CFG['camFov'])
                if CFG['camAutoCalib']:
                    if not (CFG['colorLearn'] and self.learn_colors()):self.calibrate_camera()
                found,truth=self.report_detection('awal');self.useCamera=True
                if found<truth and CFG['fallbackIfMissing']:self.log('Kamera hanya melihat %d/%d balok; gunakan posisi scene',found,truth);self.useCamera=False
            except Exception as e:self.log('PERINGATAN kamera gagal (%s), gunakan scene',e);self.useCamera=False
        self.log('Mode deteksi: %s','KAMERA' if self.useCamera else 'SCENE (cadangan)')
        cap=min(CFG['capacity'],len(PLATFORM_SLOT))
        for scan in range(1,4):
            seq=self.plan_route()
            if not seq:break
            self.log('SCAN %d: %d sampah terdeteksi',scan,len(seq))
            for tp in seq:
                if len(self.stored)>=cap:self.dump_all()
                self.pick_and_store(tp)
            if self.stored:self.dump_all()
        if self.useCamera:
            try:self.report_detection('akhir')
            except Exception:pass
        return 'semua sampah selesai diproses'
    def run(self):
        if not self.sim.getSimulationState()==self.sim.simulation_stopped:raise RuntimeError('Stop simulasi CoppeliaSim sebelum menjalankan program Python.')
        self.sim.startSimulation();self.client.setStepping(True);self.T0=self.now()
        try:
            reason=self.main();self.report(reason)
        except Exception as e:
            self.log('ERROR: %s',e);traceback.print_exc()
            if self.H.get('wheel'):
                try:self.report('error: '+str(e).splitlines()[0])
                except Exception:pass
        finally:
            try:self.set_wheels(0,0,0)
            except Exception:pass
            if self.camView is not None:
                try:self.sim.floatingViewRemove(self.camView)
                except Exception:pass
            if self.camOwned and self.cam is not None:
                try:self.sim.removeObject(self.cam)
                except Exception:pass
            try:self.sim.stopSimulation()
            except Exception:pass

if __name__=='__main__':
    print('KUKA youBot - Robot Pengambil Sampah (Python ZMQ Remote API)')
    print('Pastikan CoppeliaSim terbuka, scene youBot sudah dimuat, dan ZMQ Remote API aktif.')
    try: YouBotTrashCollector().run()
    except KeyboardInterrupt: print('Dihentikan oleh pengguna.')
    except Exception as exc: print('GAGAL:',exc); traceback.print_exc()
