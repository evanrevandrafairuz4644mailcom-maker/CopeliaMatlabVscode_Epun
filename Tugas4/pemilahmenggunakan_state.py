# -*- coding: utf-8 -*-
"""KUKA youBot - Robot Pengambil Sampah (Soal 4 PjBL Proyek 3)
Versi optimasi dari program port Lua -> Python (ZMQ Remote API).

Perubahan utama dibanding versi sebelumnya:
  1. MULTI-PICK: satu titik berhenti bisa melayani 2 balok sekaligus (lengan
     berputar lewat sendi q0, badan tidak berputar). Jumlah perjalanan base turun.
  2. RUTE: NN dan 2-opt dihitung di atas TITIK BERHENTI, termasuk biaya ke titik buang.
  3. BUANG: satu titik berhenti untuk kedua gelas bila terjangkau. Balok diambil
     dari kompartemen SETELAH robot sampai di gelas (tidak bolak-balik per balok).
  4. LENGAN: trajektori quintic (halus), settle lebih singkat, gripper menunggu lebih singkat.
  5. VISUAL SERVO: koreksi posisi base dari kamera, berhenti bila posisi sekarang sudah cukup.
  6. ATURAN TUGAS: dimensi roda, lx+ly, ukuran badan dibaca dari scene; FK lengan
     ditulis sendiri dan diuji fk(ik(p)) = p; galat gerak per meter; tabrakan dihitung;
     semua percobaan dicatat ke CSV; mode batch 10 sesi NN vs 2-opt.

Cara pakai (CoppeliaSim terbuka, simulasi STOP):
  python youbot_sampah_optimasi.py run --route 2opt
  python youbot_sampah_optimasi.py run --route 2opt --single     (tanpa multi-pick, pembanding)
  python youbot_sampah_optimasi.py batch --n 10
  python youbot_sampah_optimasi.py test_base
  python youbot_sampah_optimasi.py test_arm
Hasil CSV di folder logs/: sessions.csv, trash_results.csv, motion_trace.csv,
events.csv, collisions.csv, route_comparison.csv, session_config.csv, picks.csv,
camera.csv, calibration.csv, base_test.csv, base_timeseries.csv, arm_fkik.csv,
dan arm_fk_vs_sim.csv. Arsipkan folder logs lama sebelum memakai versi ini
karena skema CSV diperluas.
"""
from __future__ import annotations
import math, time, traceback, os, csv, argparse, random

try:
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
except ImportError as exc:
    raise SystemExit("Modul belum terpasang. Jalankan: python -m pip install coppeliasim-zmqremoteapi-client") from exc

# --------------------------- KONFIGURASI ---------------------------
CFG = {
    'robotPath': '/youBot', 'trashAlias': 'Rectangle13', 'binAlias': 'Cup',
    'timeLimit': 600.0, 'capacity': 4, 'routeMode': '2opt', 'multiPick': True,
    # nilai cadangan, akan ditimpa hasil pengukuran scene
    'wheelRadius': 0.0475, 'lxPlusLy': 0.386, 'halfLen': 0.30, 'halfWid': 0.21,
    'maxLinVel': 0.20, 'maxRotVel': 0.4, 'kLin': 1.2, 'kYaw': 2.5, 'posTol': 0.015,
    'margin': 0.08, 'targetMargin': 0.03, 'cubeRadius': 0.03,
    'jointSpeed': math.radians(60), 'reachFactor': 0.80, 'reachHi': 0.92,
    'minFwd': 0.04, 'maxSideAng': 70.0,
    'tipExtra': 0.045, 'graspZOffset': 0.005, 'preGraspH': 0.08,
    'dropClear': 0.015, 'binMass': 0.5, 'perBin': 2,
    'graspTol': 0.06, 'maxAttempts': 3, 'gripWait': 0.3,
    'settleTol': 0.02, 'settleMax': 0.6,
    'detectMode': 'camera', 'camAlias': 'kameraSampah',
    'camPos': None, 'camAreaHalf': 2.0, 'camFov': 60,
    'camRes': 512, 'camAutoCalib': True, 'showCamView': True,
    'blueMinusRed': 12, 'blueMinusGreen': 3, 'camTimeout': 8,
    'colorLearn': True, 'fallbackIfMissing': True,
    'minBlobPx': 6, 'maxBlobPx': 4000, 'servoIters': 3,
    'servoTol': 0.012, 'useGripper': True, 'calibrate': True,
    'host': 'localhost', 'port': 23000, 'logDir': 'logs',
}
PLATFORM_SLOT = [[0,54.33,32.88,35.76,0],
                 [0,40.74,45.81,59.24,0],
                 [0,28.47,55.09,78.32,0],
                 [0,34.00,50.00,68.00,0]]
TRAVEL = [0,16,52,73,0]
DEG = math.pi / 180.0


def write_csv(name, row):
    """Append satu record CSV. Setiap jenis log memakai satu skema kolom tetap."""
    os.makedirs(CFG['logDir'], exist_ok=True)
    path = os.path.join(CFG['logDir'], name + '.csv')
    fields = list(row.keys())
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    if not new:
        # Tolak perubahan skema diam-diam agar file CSV tidak rusak.
        with open(path, 'r', newline='', encoding='utf-8-sig') as f:
            header = next(csv.reader(f), [])
        if header and header != fields:
            raise ValueError(
                f"Skema kolom {name}.csv berubah. Arsipkan/hapus file lama "
                f"sebelum menjalankan versi program baru. Header lama={header}, baru={fields}"
            )
    with open(path, 'a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        if new:
            w.writeheader()
        w.writerow({k: (round(v, 5) if isinstance(v, float) and math.isfinite(v) else v)
                    for k, v in row.items()})


class YouBotTrashCollector:
    """Satu-satunya kelas yang memanggil simulator."""

    def __init__(self, session=1):
        self.client = RemoteAPIClient(host=CFG['host'], port=CFG['port'])
        try:
            self.sim = self.client.require('sim')
        except Exception:
            self.sim = self.client.getObject('sim')
        self.client.setStepping(True)
        self.session = session
        self.H, self.G = {}, {}
        self.sgn = {'F':1, 'L':1, 'R':1, 'Q0':1, 'P':1}
        self.trash, self.bins, self.stored = [], [], []
        self.stats = {'firstTry':0, 'picked':0, 'stops':0, 'servoMoves':0, 'dumpStops':0}
        self.gripperOpen = True
        self.T0 = 0.0
        self.cam = None
        self.camOwned = False
        self.camView = None
        self.colorModel = None
        self.CAM = {'sx':-1, 'sy':1, 'swap':False}
        self.useCamera = False
        self.pathLen = 0.0
        self._lastp = None
        self._n = 0
        self.coll = None
        self.collisions = 0
        self._collState = {}
        self.collIgnore = set()
        self.routeInfo = {'nn': float('nan'), 'opt': float('nan')}
        self.sessionStartWall = time.strftime('%Y-%m-%d %H:%M:%S')
        self.traceEvery = 10  # rekam gerak tiap 10 simulation steps
        self._lastTraceStep = -1
        self._activeState = 'INIT'
        self._trashAttempts = {}
        self._trashStart = {}

    # --------------------------- UTILITAS ---------------------------
    def log(self, msg, *args):
        if args: msg = msg % args
        elapsed = self.now()-self.T0
        print(f"[{elapsed:6.1f}s] {msg}", flush=True)
        # Event log memudahkan penelusuran state, error, dan kejadian penting.
        if self.T0 > 0:
            write_csv('events', dict(session=self.session, sim_time_s=elapsed,
                                     state=self._activeState, event=msg))
    def now(self): return float(self.sim.getSimulationTime())
    def step(self):
        if CFG['useGripper'] and self.H.get('g1') is not None:
            try:
                self.sim.setJointTargetVelocity(self.H['g1'], 0.04 if self.gripperOpen else -0.04)
                self.sim.setJointTargetPosition(self.H['g2'], -self.sim.getJointPosition(self.H['g1']))
            except Exception: pass
        self.sim.step()
        self._n += 1
        if self._n % 3 == 0 and 'robot' in self.H:
            p = self.pos(self.H['robot'])
            if self._lastp is not None:
                self.pathLen += self.dist2(p[0], p[1], self._lastp[0], self._lastp[1])
            self._lastp = p
            self.check_collisions()
        if ('robot' in self.H and self.T0 > 0 and
                self._n % self.traceEvery == 0 and self._lastTraceStep != self._n):
            self._lastTraceStep = self._n
            self.write_motion_trace()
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
    def set_matrix(self, h, m):
        try: self.sim.setObjectMatrix(h, m, self.sim.handle_world)
        except Exception: self.sim.setObjectMatrix(h, self.sim.handle_world, m)

    def write_motion_trace(self):
        """Jejak pose base, roda, dan lima joint lengan untuk analisis gerak."""
        try:
            x, y, yaw = self.arm_base_pose()
            rp = self.pos(self.H['robot'])
            wheel = self.H.get('wheel', {})
            wv = {}
            for key in ('fl', 'rl', 'rr', 'fr'):
                try: wv[key] = float(self.sim.getJointVelocity(wheel[key]))
                except Exception: wv[key] = float('nan')
            aq = []
            for h in self.H.get('arm', []):
                try: aq.append(float(self.sim.getJointPosition(h)))
                except Exception: aq.append(float('nan'))
            while len(aq) < 5: aq.append(float('nan'))
            write_csv('motion_trace', dict(
                session=self.session, sim_time_s=self.now()-self.T0,
                state=self._activeState, base_x=rp[0], base_y=rp[1], base_z=rp[2],
                base_yaw_deg=yaw/DEG, path_length_m=self.pathLen,
                wheel_fl_rad_s=wv.get('fl', float('nan')),
                wheel_rl_rad_s=wv.get('rl', float('nan')),
                wheel_rr_rad_s=wv.get('rr', float('nan')),
                wheel_fr_rad_s=wv.get('fr', float('nan')),
                arm_j1_rad=aq[0], arm_j2_rad=aq[1], arm_j3_rad=aq[2],
                arm_j4_rad=aq[3], arm_j5_rad=aq[4],
                collisions=self.collisions))
        except Exception as e:
            # Logging tidak boleh menghentikan simulasi utama.
            print('Peringatan motion_trace:', e, flush=True)

    # --------------------------- TABRAKAN ---------------------------
    def setup_collision(self):
        try:
            self.coll = self.sim.createCollection(0)
            self.sim.addItemToCollection(self.coll, self.sim.handle_tree, self.H['robot'], 0)
        except Exception:
            self.coll = None
    def check_collisions(self):
        if self.coll is None: return
        targets = [b['h'] for b in self.bins] + [c['h'] for c in self.trash if c['state'] in ('lantai', 'gagal')]
        for h in targets:
            if h in self.collIgnore: continue
            try:
                r = self.sim.checkCollision(self.coll, h)
                hit = (r[0] if isinstance(r, (list, tuple)) else r) > 0
            except Exception:
                self.coll = None; return
            if hit and not self._collState.get(h, False):
                self.collisions += 1
                self.log('TABRAKAN robot dengan objek %s', self.alias(h))
                write_csv('collisions', dict(session=self.session, sim_time_s=self.now()-self.T0,
                                             object=self.alias(h), collision_count=self.collisions))
            self._collState[h] = hit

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
            p0 = self.pos(h)
            idx = len(self.trash)
            item = {'h':h, 'name':f"{CFG['trashAlias']}#{idx}", 'state':'lantai',
                    'half':half, 'initial':p0, 'attempts':0}
            self.trash.append(item)
            self._trashAttempts[h] = 0
            self._trashStart[h] = self.now() if self.T0 else 0.0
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
        if CFG['capacity'] > len(PLATFORM_SLOT):
            raise RuntimeError('Capacity=%d melebihi jumlah PLATFORM_SLOT=%d.' % (CFG['capacity'], len(PLATFORM_SLOT)))
        self.log('Ditemukan %d sampah dan %d tempat sampah (ukuran balok ~%.3f m)',len(self.trash),len(self.bins),2*self.trash[0]['half'])
        for b in self.bins: self.log('%s: radius %.3f m, tinggi bibir %.3f m',b['name'],b['radius'],b['top'])

    # --------------------------- SNAPSHOT (untuk batch) ---------------------------
    def snapshot(self):
        s = self.sim; out = {}
        for h in [c['h'] for c in self.trash] + [b['h'] for b in self.bins]:
            out[h] = dict(parent=s.getObjectParent(h), M=list(s.getObjectMatrix(h, s.handle_world)),
                          st=s.getObjectInt32Param(h, s.shapeintparam_static),
                          rs=s.getObjectInt32Param(h, s.shapeintparam_respondable))
        return out
    def restore(self, snap, rand=0.0, trash_handles=()):
        s = self.sim
        for h, d in snap.items():
            s.setObjectParent(h, d['parent'], True)
            M = list(d['M'])
            if rand > 0 and h in trash_handles:
                M[3] += random.uniform(-rand, rand); M[7] += random.uniform(-rand, rand)
            self.set_matrix(h, M)
            s.setObjectInt32Param(h, s.shapeintparam_static, d['st'])
            s.setObjectInt32Param(h, s.shapeintparam_respondable, d['rs'])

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
        self.set_wheels(0,0,0); self.wait_for(0.2)

    def measure_base(self):
        """Dimensi base dibaca dari scene (aturan tugas)."""
        _,_,yaw=self.arm_base_pose(); c=self.pos(self.H['robot'])
        wp=[self.pos(h) for h in self.H['wheel'].values()]
        cx=sum(p[0] for p in wp)/4; cy=sum(p[1] for p in wp)/4
        lx=sum(abs(self.world_to_robot(p[0]-cx,p[1]-cy,yaw)[0]) for p in wp)/4
        ly=sum(abs(self.world_to_robot(p[0]-cx,p[1]-cy,yaw)[1]) for p in wp)/4
        rs=[]
        for h in self.H['wheel'].values():
            for s in self.sim.getObjectsInTree(h,self.sim.object_shape_type,1)[:1]:
                ext=[self.float_param(s,'objfloatparam_objbbox_max_'+a,0)-self.float_param(s,'objfloatparam_objbbox_min_'+a,0) for a in 'xyz']
                rs.append(max(ext)/2)
        if rs and 0.01<sorted(rs)[len(rs)//2]<0.2: CFG['wheelRadius']=sorted(rs)[len(rs)//2]
        if 0.1<lx+ly<1.0: CFG['lxPlusLy']=lx+ly
        try:
            M=self.sim.getObjectMatrix(self.H['robot'],self.sim.handle_world)
            v={a:self.float_param(self.H['robot'],'objfloatparam_modelbbox_'+a,None) for a in
               ('min_x','min_y','min_z','max_x','max_y','max_z')}
            if None not in v.values():
                hf=hl=0.0
                for x in (v['min_x'],v['max_x']):
                    for y in (v['min_y'],v['max_y']):
                        for z in (v['min_z'],v['max_z']):
                            wx=M[0]*x+M[1]*y+M[2]*z+M[3]; wy=M[4]*x+M[5]*y+M[6]*z+M[7]
                            f,l=self.world_to_robot(wx-c[0],wy-c[1],yaw); hf=max(hf,abs(f)); hl=max(hl,abs(l))
                if 0.15<hf<0.6 and 0.1<hl<0.5: CFG['halfLen'],CFG['halfWid']=hf,hl
        except Exception: pass
        self.log('Geometri base dari scene: r=%.4f m, lx+ly=%.4f m, setengah panjang=%.3f, setengah lebar=%.3f',
                 CFG['wheelRadius'],CFG['lxPlusLy'],CFG['halfLen'],CFG['halfWid'])

    # --------------------------- COLLISION PATH ---------------------------
    def obstacles(self,target_hs=(),target_xys=()):
        out=[]
        for b in self.bins:
            p=self.pos(b['h']); out.append({'x':p[0],'y':p[1],'r':b['radius'],'m':CFG['targetMargin'] if b['h'] in target_hs else CFG['margin'],'name':b['name']})
        for d in self.G.get('detections',[]):
            ist=any(self.dist2(d['x'],d['y'],tx,ty)<0.06 for tx,ty in target_xys)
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
    def go_to(self,gx,gy,target_hs=(),target_xys=()):
        sx,sy,_=self.arm_base_pose(); path=self.plan_path(sx,sy,gx,gy,self.obstacles(target_hs,target_xys),2)
        if not path: self.log('PERINGATAN: jalur bebas tabrakan tidak ditemukan; memakai jalur langsung'); path=[[gx,gy]]
        elif len(path)>1: self.log('jalur memutar lewat %d titik belok',len(path)-1)
        for p in path: self.drive_to(p[0],p[1])

    # --------------------------- ARM / FK / IK ---------------------------
    def apply_sign(self,q): return [q[0]*self.sgn['Q0'],q[1]*self.sgn['P'],q[2]*self.sgn['P'],q[3]*self.sgn['P'],q[4]]
    def move_arm_raw(self,target,speed=None):
        """Trajektori quintic ruang sendi (halus, tanpa hentakan)."""
        joints=self.H['arm']; q0=[self.sim.getJointPosition(h) for h in joints]
        maxd=max(abs(a-b) for a,b in zip(target,q0))
        T=max(1.875*maxd/(speed or CFG['jointSpeed']),0.25); t0=self.now()
        while True:
            s=min((self.now()-t0)/T,1.0); b=10*s**3-15*s**4+6*s**5
            for h,q,qt in zip(joints,q0,target): self.sim.setJointTargetPosition(h,q+(qt-q)*b)
            self.check_time(); self.step()
            if s>=1: break
        t1=self.now()
        while self.now()-t1<CFG['settleMax']:
            if all(abs(self.sim.getJointPosition(h)-q)<=CFG['settleTol'] for h,q in zip(joints,target)): break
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
        self.G['zj1']=j[1][2]
        self.log('Geometri lengan dari scene: a1=%.3f a2=%.3f a3=%.3f L3=%.3f m',self.G['a1'],self.G['a2'],self.G['a3'],self.G['L3'])
    def tip_pos(self):
        j3=self.pos(self.H['arm'][3])
        if self.H.get('g1') is None: return j3
        p1,p2=self.pos(self.H['g1']),self.pos(self.H['g2']); m=[(a+b)/2 for a,b in zip(p1,p2)]; v=[m[i]-j3[i] for i in range(3)]; n=math.sqrt(sum(x*x for x in v))
        return [m[i]+v[i]/n*CFG['tipExtra'] for i in range(3)]
    def ik_local(self,ef,el,tz):
        """IK geometrik ambil-dari-atas. Masukan relatif sendi 0 dalam frame robot."""
        q0=math.atan2(el,ef); r=math.hypot(ef,el)-self.G['a1']; zw=(tz+self.G['L3'])-self.G['zj1']
        c2=(r*r+zw*zw-self.G['a2']**2-self.G['a3']**2)/(2*self.G['a2']*self.G['a3'])
        if c2>1 or c2< -1: return None
        t2=math.acos(c2); t1=math.atan2(r,zw)-math.atan2(self.G['a3']*math.sin(t2),self.G['a2']+self.G['a3']*math.cos(t2)); t3=math.pi-t1-t2
        return [q0,-t1,-t2,-t3,0]
    def ik(self,tx,ty,tz):
        x0,y0,yaw=self.arm_base_pose(); ef,el=self.world_to_robot(tx-x0,ty-y0,yaw)
        return self.ik_local(ef,el,tz)
    def fk_local(self,q):
        """FK lengan (kebalikan ik_local). Hasil: (maju, kiri, z dunia) relatif sendi 0."""
        t1,t2,t3=-q[1],-q[2],-q[3]; a2,a3=self.G['a2'],self.G['a3']
        rr=a2*math.sin(t1)+a3*math.sin(t1+t2); zz=a2*math.cos(t1)+a3*math.cos(t1+t2); s=t1+t2+t3
        horiz=self.G['a1']+rr+self.G['L3']*math.sin(s); z=self.G['zj1']+zz+self.G['L3']*math.cos(s)
        return horiz*math.cos(q[0]),horiz*math.sin(q[0]),z
    def fk(self,q):
        x0,y0,yaw=self.arm_base_pose(); f,l,z=self.fk_local(q); c,s=math.cos(yaw),math.sin(yaw)
        return x0+c*f-s*l, y0+s*f+c*l, z
    def standoff(self,tz):
        dz=(tz+self.G['L3'])-self.G['zj1']; D=CFG['reachFactor']*(self.G['a2']+self.G['a3']); horiz=math.sqrt(D*D-dz*dz) if D>abs(dz) else 0.05
        return horiz+self.G['a1']
    def reachable(self,r,tz,hi=0.97):
        rr=r-self.G['a1'];dz=(tz+self.G['L3'])-self.G['zj1'];d=math.hypot(rr,dz)
        return d<=hi*(self.G['a2']+self.G['a3']) and d>=abs(self.G['a2']-self.G['a3'])+0.02

    # --------------------------- GRIPPER / ATTACH ---------------------------
    def set_gripper(self,opened): self.gripperOpen=opened; self.wait_for(CFG['gripWait'])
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
        self.trial(-0.1,0,0,1); f2,l2,y2=self.trial(0,0.1,0,1)
        if l2<0:self.sgn['L']=-1
        self.log('Kiri 0.100 m -> samping %.3f, maju %.3f, putar %.1f deg',l2,f2,y2/DEG); self.trial(0,-0.1,0,1)
        f3,l3,y3=self.trial(0,0,0.3,1)
        if y3<0:self.sgn['R']=-1
        self.log('Putar 17.2 deg -> terukur %.1f deg',y3/DEG); self.trial(0,0,-0.3,1)
        ratio=0.5*(abs(f)+abs(l2))/0.1
        if 0.8<ratio<1.25:
            CFG['wheelRadius']*=ratio
            self.log('Jari-jari roda efektif dari kalibrasi: %.4f m (rasio %.3f)',CFG['wheelRadius'],ratio)
        self.log('Tanda roda: F=%d L=%d R=%d',self.sgn['F'],self.sgn['L'],self.sgn['R'])
        write_csv('calibration',dict(session=self.session,fwd=f,side=l2,rot_deg=y3/DEG,ratio=ratio,
                                     wheel_r=CFG['wheelRadius'],lxly=CFG['lxPlusLy'],F=self.sgn['F'],L=self.sgn['L'],R=self.sgn['R']))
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
        if CFG.get('showCamView', True):
            try:
                if self.camView is None:
                    self.camView = self.sim.floatingViewAdd(0.72, 0.68, 0.26, 0.28, 0)
                self.sim.adjustView(self.camView, self.cam, 64)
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
    def find_blobs(self):
        img,w,h=self.read_image(); bpp=len(img)//(w*h)
        if bpp<3: return [],w,h
        import numpy as np
        arr=np.frombuffer(img,dtype=np.uint8).reshape((h,w,bpp))[:,:,:3]; rgb=arr.astype(np.int16)
        if self.colorModel:
            c=np.array(self.colorModel['cube']); dc=np.sum((rgb-c)**2,axis=2); mask=dc<=self.colorModel['maxD2']
            for bg in self.colorModel['bg']: mask &= np.sum((rgb-np.array(bg))**2,axis=2)>=dc
        else: mask=(rgb[:,:,2]-rgb[:,:,0]>=CFG['blueMinusRed']) & (rgb[:,:,2]-rgb[:,:,1]>=CFG['blueMinusGreen'])
        count=int(mask.sum()); self.G['camMaskPx']=count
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
        blobs,w,h=self.find_blobs(); best=None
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
        self.log('Kalibrasi warna: RGB(%d,%d,%d), %d sampel balok, %d warna latar',int(cube[0]),int(cube[1]),int(cube[2]),len(samples),len(keep))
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
        if n:self.log('Galat posisi kamera: rata-rata %.1f mm, maks %.1f mm',mean*1000,mx*1000)
        write_csv('camera',dict(session=self.session,tag=tag,blobs=nblob,found=len(det),truth=truth,
                                err_mean_mm=mean*1000 if n else float('nan'),err_max_mm=mx*1000 if n else float('nan')))
        return len(det),truth

    # --------------------------- TITIK BERHENTI (OPTIMASI) ---------------------------
    def stop_ok(self,jx,jy,tgts,tz,obs):
        """Titik sendi-0 (jx,jy) bisa menjangkau semua target, badan tidak menabrak."""
        yaw=self.G['yawRef']
        for tx,ty in tgts:
            ef,el=self.world_to_robot(tx-jx,ty-jy,yaw)
            if ef<CFG['minFwd'] or abs(math.atan2(el,ef))>CFG['maxSideAng']*DEG: return False
            if not self.reachable(math.hypot(ef,el),tz,CFG['reachHi']): return False
        return self.hit_at(jx,jy,obs) is None
    def find_stop(self,tgts,tz,obs,ref=None,rad=0.8,step=0.02):
        cx=sum(t[0] for t in tgts)/len(tgts); cy=sum(t[1] for t in tgts)/len(tgts)
        ideal=self.standoff(tz); n=int(rad/step); best=None; bs=float('inf')
        rmax=CFG['reachHi']*(self.G['a2']+self.G['a3'])+self.G['a1']
        for i in range(-n,n+1):
            for j in range(-n,n+1):
                jx,jy=cx+i*step,cy+j*step
                ds=[self.dist2(jx,jy,t[0],t[1]) for t in tgts]
                if max(ds)>rmax: continue
                if not self.stop_ok(jx,jy,tgts,tz,obs): continue
                sc=self.dist2(jx,jy,ref[0],ref[1]) if ref else sum((d-ideal)**2 for d in ds)
                if sc<bs: best,bs=(jx,jy),sc
        return best
    def pick_obstacles(self,pts,tgt_idx):
        obs=[{'x':b['p0'][0],'y':b['p0'][1],'r':b['radius'],'m':CFG['margin'],'name':b['name']} for b in self.bins]
        for k,p in enumerate(pts):
            obs.append({'x':p['x'],'y':p['y'],'r':CFG['cubeRadius'],
                        'm':CFG['targetMargin'] if k in tgt_idx else CFG['margin'],'name':'balok'})
        return obs
    def find_stop_any_yaw(self,tg,tz,obs):
        """Coba arah hadap sekarang dulu, lalu 90, -90, 180 derajat (diputar saat navigasi)."""
        yaw0=self.G['yawRef']
        for turn in (0,90,-90,180):
            self.G['yawRef']=self.wrap(yaw0+turn*DEG)
            s=self.find_stop(tg,tz,obs)
            if s:
                yaw=self.G['yawRef']; self.G['yawRef']=yaw0; return s,yaw
        self.G['yawRef']=yaw0; return None,yaw0
    def plan_stops(self,pts,tz):
        stops=[]; used=set()
        if CFG['multiPick'] and CFG['capacity']>=2:
            pairs=sorted((self.dist2(pts[i]['x'],pts[i]['y'],pts[j]['x'],pts[j]['y']),i,j)
                         for i in range(len(pts)) for j in range(i+1,len(pts)))
            for d,i,j in pairs:
                if i in used or j in used or d>0.6: continue
                tg=[(pts[i]['x'],pts[i]['y']),(pts[j]['x'],pts[j]['y'])]
                s,yaw=self.find_stop_any_yaw(tg,tz,self.pick_obstacles(pts,{i,j}))
                if s: stops.append({'xy':s,'yaw':yaw,'idx':[i,j]}); used|={i,j}
        for i in range(len(pts)):
            if i in used: continue
            tg=[(pts[i]['x'],pts[i]['y'])]
            s,yaw=self.find_stop_any_yaw(tg,tz,self.pick_obstacles(pts,{i}))
            if s is None:
                a=self.G['yawRef']; r=self.standoff(tz); s=(pts[i]['x']-math.cos(a)*r,pts[i]['y']-math.sin(a)*r)
                self.log('PERINGATAN: titik berhenti aman untuk balok %d tidak ditemukan',i)
            stops.append({'xy':s,'yaw':yaw,'idx':[i]})
        return stops
    def route_cost(self,start,order,stops,end,load):
        c=0.0;x,y=start;l=load
        for k in order:
            s=stops[k]; c+=self.dist2(x,y,*s['xy']); x,y=s['xy']; l+=len(s['idx'])
            if l>=CFG['capacity']: c+=self.dist2(x,y,*end); x,y=end; l=0
        if l>0: c+=self.dist2(x,y,*end)
        return c
    def order_stops(self,start,stops,end,load):
        rem=list(range(len(stops))); nn=[]; x,y=start
        while rem:
            k=min(rem,key=lambda k:self.dist2(x,y,*stops[k]['xy'])); nn.append(k); rem.remove(k); x,y=stops[k]['xy']
        opt=list(nn); best=self.route_cost(start,opt,stops,end,load); improved=True
        while improved:
            improved=False
            for i in range(len(opt)-1):
                for k in range(i+1,len(opt)):
                    cand=opt[:i]+opt[i:k+1][::-1]+opt[k+1:]; c=self.route_cost(start,cand,stops,end,load)
                    if c<best-1e-9: opt,best,improved=cand,c,True
        cnn=self.route_cost(start,nn,stops,end,load)
        self.routeInfo={'nn':cnn,'opt':best}
        self.log('Rute %d titik berhenti: NN %.2f m | 2-opt %.2f m',len(stops),cnn,best)
        return nn if CFG['routeMode']=='nn' else opt

    # --------------------------- DEKATI / AMBIL / SIMPAN ---------------------------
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
    def nearest_trash_handle(self,x,y):
        cand=[(self.dist2(x,y,*self.pos(c['h'])[:2]),c['h']) for c in self.trash if c['state'] in ('lantai','gagal')]
        return min(cand)[1] if cand else None
    def free_slot(self):
        used={s['slot'] for s in self.stored}
        return min(set(range(CFG['capacity']))-used)
    def visual_servo(self,tgts,tz):
        """Koreksi posisi base dari kamera tanpa memutar badan."""
        for k in range(CFG['servoIters']):
            live=[]
            for t in tgts:
                d=self.locate(t['x'],t['y'],0.15)
                if d: t.update(x=d['x'],y=d['y']); live.append(t)
            tgts[:]=live
            if not tgts: return
            xy=[(t['x'],t['y']) for t in tgts]
            pts=self.G.get('detections',[])
            idx={i for i,p in enumerate(pts) if any(self.dist2(p['x'],p['y'],a,b)<0.06 for a,b in xy)}
            obs=self.pick_obstacles(pts,idx)
            x0,y0,_=self.arm_base_pose()
            if self.stop_ok(x0,y0,xy,tz,obs): return
            s=self.find_stop(xy,tz,obs,ref=(x0,y0),rad=0.4)
            if s is None and len(tgts)>1:
                tgts[:]=tgts[:1]; continue
            if s is None: return
            if self.dist2(x0,y0,*s)<CFG['servoTol']: return
            self.stats['servoMoves']+=1
            self.drive_to(s[0],s[1],10)
    def pick_one(self,tp,tz,tstart):
        target_handle = self.nearest_trash_handle(tp['x'], tp['y'])
        for attempt in range(1,CFG['maxAttempts']+1):
            if target_handle is not None:
                self._trashAttempts[target_handle] = attempt
                for item in self.trash:
                    if item['h'] == target_handle: item['attempts'] = attempt
            d=self.locate(tp['x'],tp['y'],0.15)
            if not d: self.log('Sampah tidak terlihat lagi'); return False
            tp.update(x=d['x'],y=d['y'])
            qpre,qg=self.ik(tp['x'],tp['y'],tz+CFG['preGraspH']),self.ik(tp['x'],tp['y'],tz)
            if not (qpre and qg):
                self.log('Target di luar jangkauan, servo ulang'); self.visual_servo([tp],tz); continue
            hnear=self.nearest_trash_handle(tp['x'],tp['y']); self.collIgnore={hnear}
            self.log('AMBIL (%.2f, %.2f) percobaan %d',tp['x'],tp['y'],attempt)
            self.set_gripper(True); self.move_arm(qpre); self.move_arm(qg,CFG['jointSpeed']*0.5); self.set_gripper(False)
            cube,dist=self.cube_at_tip()
            ok=bool(cube and dist<CFG['graspTol'])
            write_csv('picks',dict(session=self.session,route=CFG['routeMode'],multi=int(CFG['multiPick']),
                                   x=tp['x'],y=tp['y'],attempt=attempt,success=int(ok),tip_dist_mm=dist*1000,
                                   t=self.now()-self.T0))
            if ok:
                self.attach_to_wrist(cube['h']); self.move_arm(qpre)
                slot=self.free_slot(); self.log('SIMPAN %s ke slot %d',cube['name'],slot+1)
                self.move_arm_deg(TRAVEL); self.move_arm_deg(PLATFORM_SLOT[slot],CFG['jointSpeed']*0.7)
                self.store_on_base(cube['h']); self.set_gripper(True); self.move_arm_deg(TRAVEL)
                cube['state']='kompartemen'; self.stored.append({'cube':cube,'slot':slot}); self.stats['picked']+=1
                if attempt==1: self.stats['firstTry']+=1
                cube['tPick']=self.now()-tstart; self.collIgnore=set(); return True
            self.log('Gagal genggam, jarak %.3f m',dist); self.set_gripper(True); self.move_arm(qpre)
        self.collIgnore=set(); self.move_arm_deg(TRAVEL); return False
    def service_stop(self,stop,pts,tz):
        tgts=[dict(pts[i]) for i in stop['idx']]
        xy=[(t['x'],t['y']) for t in tgts]
        self.stats['stops']+=1
        self.log('DEKATI titik berhenti (%.2f, %.2f) untuk %d balok',stop['xy'][0],stop['xy'][1],len(tgts))
        if abs(self.wrap(stop['yaw']-self.G['yawRef']))>0.05: self.rotate_to(stop['yaw'])
        self.go_to(stop['xy'][0],stop['xy'][1],target_xys=xy)
        self.visual_servo(tgts,tz)
        x0,y0,yaw=self.arm_base_pose()
        tgts.sort(key=lambda t:abs(math.atan2(*reversed(self.world_to_robot(t['x']-x0,t['y']-y0,yaw)))))
        n=0;tstart=self.now()
        for tp in tgts:
            if len(self.stored)>=CFG['capacity']: break
            if self.pick_one(tp,tz,tstart): n+=1
            tstart=self.now()
        return n

    # --------------------------- BUANG ---------------------------
    def choose_bin(self,cands):
        avail=[b for b in cands if b['count']<CFG['perBin']]
        return min(avail,key=lambda b:b['count']) if avail else None
    def plan_dump_stop(self,avail,tz):
        yaw0=self.G['yawRef']; groups=[avail] if len(avail)>1 else []
        groups+=[[b] for b in avail]
        for turn in (0,90,-90,180):
            self.G['yawRef']=self.wrap(yaw0+turn*DEG)
            for g in groups:
                hs={b['h'] for b in g}
                obs=[{'x':b['p0'][0],'y':b['p0'][1],'r':b['radius'],
                      'm':CFG['targetMargin'] if b['h'] in hs else CFG['margin'],'name':b['name']} for b in self.bins]
                obs+=[{'x':d['x'],'y':d['y'],'r':CFG['cubeRadius'],'m':CFG['margin'],'name':'balok'} for d in self.G.get('detections',[])]
                s=self.find_stop([(b['p0'][0],b['p0'][1]) for b in g],tz,obs)
                if s:
                    yaw=self.G['yawRef']; self.G['yawRef']=yaw0
                    return {'xy':s,'yaw':yaw,'bins':g}
        self.G['yawRef']=yaw0; return None
    def rotate_to(self,yaw):
        t0=self.now()
        while True:
            _,_,cur=self.arm_base_pose();e=self.wrap(yaw-cur)
            if abs(e)<0.01 or self.now()-t0>20:break
            self.set_wheels(0,0,self.clamp(CFG['kYaw']*e,-CFG['maxRotVel'],CFG['maxRotVel']));self.check_time();self.step()
        self.set_wheels(0,0,0);self.wait_for(0.3);self.G['yawRef']=yaw
    def dump_one(self,s,b,tz):
        self.move_arm_deg(TRAVEL); self.set_gripper(True)
        self.move_arm_deg(PLATFORM_SLOT[s['slot']],CFG['jointSpeed']*0.7); self.set_gripper(False)
        self.attach_to_wrist(s['cube']['h']); self.move_arm_deg(TRAVEL)
        bp=self.pos(b['h']); q=self.ik(bp[0],bp[1],tz); above=self.ik(bp[0],bp[1],tz+0.08)
        if not q:
            self.log('GAGAL: %s tidak terjangkau dari titik ini',b['name'])
            self.move_arm_deg(PLATFORM_SLOT[s['slot']],CFG['jointSpeed']*0.7); self.store_on_base(s['cube']['h'])
            self.set_gripper(True); self.move_arm_deg(TRAVEL); return False
        if above: self.move_arm(above)
        self.move_arm(q,CFG['jointSpeed']*0.4); self.wait_for(0.2)
        self.release(s['cube']['h']); self.set_gripper(True); self.wait_for(0.5)
        if above: self.move_arm(above,CFG['jointSpeed']*0.6)
        s['cube']['state']='dilepas'; b['count']+=1; s['cube']['tDone']=self.now()-self.T0
        self.log('BUANG %s ke %s',s['cube']['name'],b['name']); self.stored.remove(s); return True
    def dump_all(self):
        if not self.stored: return
        yaw_home=self.G['yaw0']; tz=max(b['top'] for b in self.bins)+max(s['cube']['half'] for s in self.stored)+CFG['dropClear']
        guard=0
        while self.stored and guard<4:
            guard+=1
            avail=[b for b in self.bins if b['count']<CFG['perBin']]
            if not avail: self.log('Semua gelas penuh'); break
            st=self.plan_dump_stop(avail,tz)
            if not st: self.log('GAGAL: tidak ada titik buang aman'); break
            self.stats['dumpStops']+=1
            self.log('BUANG di titik (%.2f, %.2f), %d gelas terjangkau',st['xy'][0],st['xy'][1],len(st['bins']))
            if abs(self.wrap(st['yaw']-self.G['yawRef']))>0.05: self.rotate_to(st['yaw'])
            self.go_to(st['xy'][0],st['xy'][1],target_hs={b['h'] for b in st['bins']})
            for s in reversed(list(self.stored)):
                b=self.choose_bin(st['bins'])
                if b is None: break
                self.dump_one(s,b,tz)
        self.move_arm_deg(TRAVEL)
        if abs(self.wrap(yaw_home-self.G['yawRef']))>0.05: self.rotate_to(yaw_home)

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
            if tipped or shift>0.02:moved+=1;self.log('GELAS %s %s (geser %.2f m)',b['name'],'TERGULING' if tipped else 'tergeser',shift)
        n=len(self.trash)
        for c in self.trash:
            p0=c.get('initial', [float('nan')]*3); pf=self.pos(c['h'])
            bname=self.in_any_bin(c['h'])
            attempts=c.get('attempts', self._trashAttempts.get(c['h'], 0))
            write_csv('trash_results', dict(
                session=self.session, trash=c['name'], final_state=c['state'],
                initial_x=p0[0], initial_y=p0[1], initial_z=p0[2],
                final_x=pf[0], final_y=pf[1], final_z=pf[2],
                picked=int(c['state'] in ('kompartemen','dilepas')),
                in_bin=int(bool(bname)), bin_name=bname or '',
                attempts=attempts,
                first_try_success=int(attempts == 1 and c['state'] in ('kompartemen','dilepas')),
                pick_time_s=c.get('tPick', float('nan')),
                finish_time_s=c.get('tDone', float('nan')),
                session_time_s=total))
        self.log('Selesai karena: %s',reason);self.log('Total waktu: %.1f s / %.0f s',total,CFG['timeLimit'])
        self.log('HASIL: %d dari %d balok masuk tempat sampah (%.0f%%)',inside,n,100*inside/n)
        self.log('Ambil sukses percobaan pertama: %d/%d',self.stats['firstTry'],max(1,self.stats['picked']))
        self.log('Titik berhenti ambil: %d, titik buang: %d, koreksi servo: %d',self.stats['stops'],self.stats['dumpStops'],self.stats['servoMoves'])
        self.log('Panjang lintasan: %.2f m, tabrakan: %d, gelas tergeser: %d',self.pathLen,self.collisions,moved)
        row=dict(session=self.session,route=CFG['routeMode'],multi=int(CFG['multiPick']),detect='camera' if self.useCamera else 'scene',
                 n_trash=n,in_bin=inside,pct_in_bin=100*inside/n,picked=self.stats['picked'],first_try=self.stats['firstTry'],
                 pct_first_try=100*self.stats['firstTry']/max(1,self.stats['picked']),time_s=total,
                 time_per_trash_s=total/max(1,inside),path_m=self.pathLen,stops=self.stats['stops'],
                 dump_stops=self.stats['dumpStops'],servo_moves=self.stats['servoMoves'],collisions=self.collisions,
                 bins_moved=moved,capacity=CFG['capacity'],multi_pick=int(CFG['multiPick']),
                 wheel_radius_m=CFG['wheelRadius'],lx_plus_ly_m=CFG['lxPlusLy'],
                 route_nn_m=self.routeInfo['nn'],route_2opt_m=self.routeInfo['opt'],reason=reason)
        write_csv('sessions',row); return row
    def setup_common(self):
        self.init_handles(); self.setup_collision()
        write_csv('session_config', dict(
            session=self.session, started_at=self.sessionStartWall,
            route=CFG['routeMode'], multi_pick=int(CFG['multiPick']),
            capacity=CFG['capacity'], time_limit_s=CFG['timeLimit'],
            detect_mode=CFG['detectMode'], wheel_radius_m=CFG['wheelRadius'],
            lx_plus_ly_m=CFG['lxPlusLy'], max_linear_velocity_m_s=CFG['maxLinVel'],
            max_angular_velocity_rad_s=CFG['maxRotVel'], position_tolerance_m=CFG['posTol'],
            trash_alias=CFG['trashAlias'], bin_alias=CFG['binAlias']))
        _,_,yaw=self.arm_base_pose();self.G['yawRef']=yaw
        self.measure_base(); self.measure_geometry()
        c=self.pos(self.H['robot']);j=self.pos(self.H['arm'][0]);self.G['j0Off']=self.dist2(c[0],c[1],j[0],j[1])
        if CFG['calibrate']:self.calibrate()
        _,_,self.G['yawRef']=self.arm_base_pose(); self.G['yaw0']=self.G['yawRef']
        self.move_arm_deg(TRAVEL);self.set_gripper(True);self.G['trashHalf']=self.trash[0]['half']
    def main(self):
        self.setup_common(); self.useCamera=False
        if CFG['detectMode']=='camera':
            try:
                self.setup_camera();self.wait_for(0.2)
                if CFG['camAutoCalib']:
                    if not (CFG['colorLearn'] and self.learn_colors()):self.calibrate_camera()
                found,truth=self.report_detection('awal');self.useCamera=True
                if found<truth and CFG['fallbackIfMissing']:self.log('Kamera hanya melihat %d/%d balok; gunakan posisi scene',found,truth);self.useCamera=False
            except Exception as e:self.log('PERINGATAN kamera gagal (%s), gunakan scene',e);self.useCamera=False
        self.log('Mode deteksi: %s','KAMERA' if self.useCamera else 'SCENE (cadangan)')
        self.log('Mode ambil: %s, rute: %s','MULTI-PICK' if CFG['multiPick'] else 'SATU-SATU',CFG['routeMode'])
        tz=self.G['trashHalf']+CFG['graspZOffset']
        state='JELAJAH'; self._activeState=state; queue=[]; pts=[]; scans=0
        while state!='SELESAI':
            self.check_time()
            self._activeState=state
            if state=='JELAJAH':
                if len(self.stored)>=CFG['capacity']: state='BUANG'; continue
                if scans>=3: state='BUANG' if self.stored else 'SELESAI'; continue
                scans+=1; self.log('[STATE] JELAJAH - pemindaian %d',scans)
                pts=self.detect_trash()
                if not pts:
                    self.log('[STATE] Tidak ada sampah baru'); state='BUANG' if self.stored else 'SELESAI'; continue
                stops=self.plan_stops(pts,tz)
                bins_c=[b for b in self.bins if b['count']<CFG['perBin']] or self.bins
                end=(sum(b['p0'][0] for b in bins_c)/len(bins_c),sum(b['p0'][1] for b in bins_c)/len(bins_c))
                x,y,_=self.arm_base_pose()
                order=self.order_stops((x,y),stops,end,len(self.stored))
                queue=[stops[k] for k in order]; state='DEKATI'
            elif state=='DEKATI':
                if not queue: state='JELAJAH'; continue
                if len(self.stored)>=CFG['capacity']: state='BUANG'; continue
                st=queue.pop(0); self.service_stop(st,pts,tz)
                self.log('[STATE] SIMPAN - kompartemen %d/%d',len(self.stored),CFG['capacity'])
                if len(self.stored)>=CFG['capacity']: state='BUANG'
            elif state=='BUANG':
                self.log('[STATE] BUANG'); self.dump_all()
                state='JELAJAH'
                if all(b['count']>=CFG['perBin'] for b in self.bins): state='SELESAI'
        if self.useCamera:
            try:self.report_detection('akhir')
            except Exception:pass
        return 'semua sampah selesai diproses'

    # --------------------------- UJI ---------------------------
    def test_base(self):
        self.setup_common()
        obs=[(b['p0'][0],b['p0'][1]) for b in self.bins]+[tuple(self.pos(c['h'])[:2]) for c in self.trash]
        best=None;bd=-1
        for i in range(-18,19):
            for j in range(-18,19):
                x,y=i*0.1,j*0.1; d=min(self.dist2(x,y,a,b) for a,b in obs)
                if d>bd: best,bd=(x,y),d
        self.G['detections']=[{'x':a,'y':b} for a,b in obs[len(self.bins):]]
        self.log('Pindah ke area bebas (%.2f, %.2f)',*best); self.go_to(*best)
        D,V,W=0.5,0.1,0.4
        for name,vf,vl,wz,dur in (('maju',V,0,0,D/V),('mundur',-V,0,0,D/V),('kiri',0,V,0,D/V),('kanan',0,-V,0,D/V),
                                  ('putar_ccw',0,0,W,(math.pi/2)/W),('putar_cw',0,0,-W,(math.pi/2)/W)):
            _,_,yaw0=self.arm_base_pose(); c0=self.pos(self.H['robot']); t0=self.now()
            while self.now()-t0<dur+1.0:
                cmd=(vf,vl,wz) if self.now()-t0<dur else (0,0,0); self.set_wheels(*cmd); self.step()
                c=self.pos(self.H['robot']); _,_,yw=self.arm_base_pose()
                wv=[]
                for h in self.H['wheel'].values():
                    try: wv.append(self.sim.getJointVelocity(h))
                    except Exception: wv.append(float('nan'))
                write_csv('base_timeseries',dict(test=name,t=self.now()-t0,cmd_vf=cmd[0],cmd_vl=cmd[1],cmd_wz=cmd[2],
                                                 x=c[0],y=c[1],yaw=yw,w_fl=wv[0],w_rl=wv[1],w_rr=wv[2],w_fr=wv[3]))
            c1=self.pos(self.H['robot']); _,_,yaw1=self.arm_base_pose()
            df,dl=self.world_to_robot(c1[0]-c0[0],c1[1]-c0[1],yaw0); dth=self.wrap(yaw1-yaw0)
            cf,cl=vf*dur,vl*dur; lin=math.hypot(cf,cl); err=math.hypot(df-cf,dl-cl)
            write_csv('base_test',dict(test=name,cmd_f=cf,cmd_l=cl,cmd_deg=wz*dur/DEG,act_f=df,act_l=dl,act_deg=dth/DEG,
                                       err_m=err,err_per_m=err/lin if lin else float('nan')))
            self.log('%-9s perintah (%.3f, %.3f, %.1f deg) aktual (%.3f, %.3f, %.1f deg) galat/m %s',name,cf,cl,wz*dur/DEG,
                     df,dl,dth/DEG,('%.3f'%(err/lin)) if lin else '-')
    def test_arm(self):
        self.setup_common(); errs=[]; tz=self.G['trashHalf']+CFG['graspZOffset']; r0=self.standoff(tz)
        for dr in (-0.06,0,0.06):
            for a in (-40,-20,0,20,40):
                for dz in (0,0.05,0.10):
                    r=r0+dr; ef,el=r*math.cos(a*DEG),r*math.sin(a*DEG); q=self.ik_local(ef,el,tz+dz)
                    if q is None: continue
                    f,l,z=self.fk_local(q); e=math.dist((f,l,z),(ef,el,tz+dz))*1000; errs.append(e)
                    write_csv('arm_fkik',dict(ef=ef,el=el,z=tz+dz,err_mm=e))
        self.log('fk(ik(p)) = p : %d titik, galat maks %.6f mm',len(errs),max(errs))
        fe=[]
        for a in (-30,0,30):
            for dz in (0.06,0.12):
                x0,y0,yaw=self.arm_base_pose(); r=r0
                tx=x0+r*math.cos(yaw+a*DEG); ty=y0+r*math.sin(yaw+a*DEG)
                q=self.ik(tx,ty,tz+dz)
                if q is None: continue
                self.move_arm(q); self.wait_for(0.5)
                p=self.fk(q); s=self.tip_pos(); e=math.dist(p,s)*1000; fe.append(e)
                write_csv('arm_fk_vs_sim',dict(target_x=tx,target_y=ty,target_z=tz+dz,fk_x=p[0],fk_y=p[1],fk_z=p[2],
                                               sim_x=s[0],sim_y=s[1],sim_z=s[2],err_mm=e))
                self.log('FK vs simulator: galat %.2f mm',e)
        if fe: self.log('FK vs simulator: rata-rata %.2f mm, maks %.2f mm',sum(fe)/len(fe),max(fe))
        self.move_arm_deg(TRAVEL)

    def wait_stopped(self):
        t=time.time()
        while self.sim.getSimulationState()!=self.sim.simulation_stopped and time.time()-t<10: time.sleep(0.05)
    def run(self,mode='run'):
        if not self.sim.getSimulationState()==self.sim.simulation_stopped:raise RuntimeError('Stop simulasi CoppeliaSim sebelum menjalankan program Python.')
        self.sim.startSimulation();self.client.setStepping(True);self.T0=self.now(); row=None
        try:
            if mode=='test_base': self.test_base()
            elif mode=='test_arm': self.test_arm()
            else: reason=self.main(); row=self.report(reason)
        except Exception as e:
            self.log('ERROR: %s',e);traceback.print_exc()
            if mode=='run' and self.H.get('wheel'):
                try:row=self.report('error: '+str(e).splitlines()[0])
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
            self.wait_stopped()
            try:self.client.setStepping(False)
            except Exception:pass
        return row


def batch(n, rand):
    base = YouBotTrashCollector(0)
    try: base.client.setStepping(False)   # klien ini hanya untuk snapshot, tidak boleh menahan simulasi
    except Exception: pass
    base.wait_stopped()
    base.init_handles()
    snap = base.snapshot(); th = {c['h'] for c in base.trash}
    rows = []
    for i in range(n):
        CFG['routeMode'] = 'nn' if i % 2 == 0 else '2opt'
        print('\n========== SESI %d / %d (rute %s) ==========' % (i + 1, n, CFG['routeMode']))
        if i > 0 or rand > 0:
            base.restore(snap, rand, th)
        r = YouBotTrashCollector(i + 1).run('run')
        if r: rows.append(r)
        base.wait_stopped()
    base.restore(snap)
    for m in ('nn', '2opt'):
        rr = [r for r in rows if r['route'] == m]
        if rr:
            k = len(rr)
            summary = dict(route=m, sessions=k,
                           mean_pct_in_bin=sum(r['pct_in_bin'] for r in rr) / k,
                           mean_pct_first_try=sum(r['pct_first_try'] for r in rr) / k,
                           mean_time_per_trash_s=sum(r['time_per_trash_s'] for r in rr) / k,
                           mean_path_m=sum(r['path_m'] for r in rr) / k,
                           total_collisions=sum(r['collisions'] for r in rr))
            write_csv('route_comparison', summary)
            print('[RINGKASAN %s] sesi=%d | masuk gelas %.0f%% | ambil pertama %.0f%% | waktu/sampah %.1f s | lintasan %.2f m | tabrakan %d'
                  % (m, k, summary['mean_pct_in_bin'], summary['mean_pct_first_try'],
                     summary['mean_time_per_trash_s'], summary['mean_path_m'],
                     summary['total_collisions']))


if __name__=='__main__':
    ap = argparse.ArgumentParser(description='KUKA youBot - Robot Pengambil Sampah')
    ap.add_argument('mode', nargs='?', default='run', choices=['run', 'batch', 'test_base', 'test_arm'])
    ap.add_argument('--route', choices=['nn', '2opt'], default=CFG['routeMode'])
    ap.add_argument('--single', action='store_true', help='matikan multi-pick (pembanding sebelum optimasi)')
    ap.add_argument('--capacity', type=int, default=CFG['capacity'])
    ap.add_argument('--n', type=int, default=10)
    ap.add_argument('--rand', type=float, default=0.0, help='acak posisi balok +/- m tiap sesi batch')
    args = ap.parse_args()
    CFG['routeMode'] = args.route; CFG['multiPick'] = not args.single; CFG['capacity'] = args.capacity
    print('KUKA youBot - Robot Pengambil Sampah (Python ZMQ Remote API)')
    try:
        if args.mode == 'batch': batch(args.n, args.rand)
        else: YouBotTrashCollector(1).run(args.mode)
    except KeyboardInterrupt: print('Dihentikan oleh pengguna.')
    except Exception as exc: print('GAGAL:',exc); traceback.print_exc()