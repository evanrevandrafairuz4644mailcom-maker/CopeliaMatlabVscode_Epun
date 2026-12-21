#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Soal 2 - Obstacle Avoidance of Mobile Robot
Robot : Pioneer P3DX (16 sonar) di CoppeliaSim, lewat ZMQ Remote API

Algoritma yang dibandingkan
  1) apf     : Artificial Potential Field murni
  2) apf_wf  : APF + wall-following (lolos dari jalan buntu berbentuk U)

Alur program
  - ukur jari-jari roda & jarak antar-roda dari scene
  - go-to-goal (kinematika diferensial) ke beberapa target berurutan
  - 16 sonar -> titik rintangan di frame robot
  - APF, lalu wall-following bila terjebak (minimum lokal)
  - 10 skenario (termasuk jebakan U), dibangun otomatis di scene
  - metrik: sukses, tabrakan, waktu, panjang lintasan, jarak aman minimum
  - hasil: results/summary.csv, results/traj_*.csv, results/trajectories.png

Cara pakai
  1. Buka CoppeliaSim, load scene robot (jangan menekan Play).
  2. python obstacle_avoidance.py            -> semua skenario, kedua algoritma
     python obstacle_avoidance.py S5 apf_wf  -> satu skenario, satu algoritma
"""
import csv
import math
import os
import sys
import time

# =====================================================================
# PARAMETER (sesuaikan dengan scene Anda)
# =====================================================================
# Nama objek di scene
ROBOT_PATH = '/PioneerP3DX'
LEFT_MOTOR = '/PioneerP3DX/leftMotor'
RIGHT_MOTOR = '/PioneerP3DX/rightMotor'

# Cadangan bila pengukuran otomatis dari scene gagal
WHEEL_RADIUS_DEFAULT = 0.0975   # m
AXLE_LENGTH_DEFAULT = 0.381     # m

# Jika robot jalan menyamping saat uji go-to-goal, ubah ke 90, -90, atau 180
HEADING_OFFSET_DEG = 0.0

ROBOT_RADIUS = 0.25      # m, perkiraan radius badan robot
SONAR_RANGE = 1.0        # m, jangkauan sonar (cek di properti sensor)

# Arena: area bebas sekitar origin (x, y dalam meter). Sesuaikan dengan scene.
# Posisi start, target, dan rintangan di bawah memakai koordinat dunia.

# Go-to-goal & APF
GOAL_TOL = 0.15          # m, target dianggap tercapai
V_MAX = 0.40             # m/s
W_MAX = 1.6              # rad/s
K_HEAD = 2.2             # gain heading
K_ATT = 1.0
K_REP = 0.02
D0 = 0.60                # m, jarak pengaruh rintangan (diukur dari badan robot)
R_MAX = 2.5              # batas besar gaya tolak total
K_TAN = 1.0              # bobot komponen tangensial (medan pusaran)

# Deteksi terjebak & wall-following
PROGRESS_EPS = 0.05      # m, kemajuan minimal yang dianggap progres
STUCK_TIME = 4.0         # s, tanpa progres -> dianggap terjebak
LEAVE_MARGIN = 0.10      # m, harus lebih dekat ke goal dibanding titik hit
WF_CLEAR = 0.30          # m, jarak aman yang dijaga ke dinding
WF_FRONT = 0.28          # m, jarak depan yang memicu belok di tempat
V_WF = 0.22              # m/s
K_WF = 2.5
SAFE_STOP = 0.12         # m, jarak bersih yang memicu berhenti & putar menjauh
LOST_TIME = 3.0         # s, tanpa rintangan di mode WALL -> kembali ke go-to-goal

# Evaluasi
T_MAX = 150.0            # s, batas waktu simulasi per skenario
COLLISION_CLEAR = 0.05   # m, jarak sonar di bawah ini dihitung tabrakan
OBSTACLE_H = 0.5         # m, tinggi rintangan buatan
OUT_DIR = 'results'


# =====================================================================
# Utilitas
# =====================================================================
def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def clearance(px, py):
    """Jarak bersih dari badan robot ke titik rintangan (frame robot)."""
    return math.hypot(px, py) - ROBOT_RADIUS


# =====================================================================
# Skenario (10 buah). Frame dunia, satuan meter.
# Boks: dict(c=(x, y), s=(panjang_x, lebar_y), yaw=rad)
# =====================================================================
def box(cx, cy, sx, sy, yaw=0.0):
    return dict(c=(cx, cy), s=(sx, sy), yaw=yaw)


def u_trap(cx, cy, w=1.2, d=1.0, t=0.1, yaw=0.0):
    """Jebakan bentuk U. Pada yaw=0 bukaan menghadap -x, dasar U di +x."""
    local = [
        ((d / 2.0, 0.0), (t, w + t)),            # dasar
        ((0.0, w / 2.0), (d, t)),                # lengan kiri
        ((0.0, -w / 2.0), (d, t)),               # lengan kanan
    ]
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for (lx, ly), size in local:
        out.append(box(cx + lx * c - ly * s, cy + lx * s + ly * c,
                       size[0], size[1], yaw))
    return out


START = (-1.8, 0.0, 0.0)  # x, y, yaw

SCENARIOS = {
    'S1': dict(name='Tanpa rintangan, 3 target', start=START,
               targets=[(1.5, 0.0), (1.5, 1.5), (-0.5, 1.5)], boxes=[]),
    'S2': dict(name='Satu kotak di tengah', start=START,
               targets=[(1.7, 0.0)], boxes=[box(0.0, 0.0, 0.4, 0.4)]),
    'S3': dict(name='Dua kotak, celah 0,7 m', start=START,
               targets=[(1.7, 0.0)],
               boxes=[box(0.0, 0.85, 0.3, 1.0), box(0.0, -0.85, 0.3, 1.0)]),
    'S4': dict(name='Slalom tiga kotak', start=START,
               targets=[(1.7, 0.0)],
               boxes=[box(-0.8, 0.3, 0.3, 0.3), box(0.0, -0.4, 0.3, 0.3),
                      box(0.8, 0.3, 0.3, 0.3)]),
    'S5': dict(name='Jalan buntu U (kecil)', start=START,
               targets=[(1.7, 0.0)], boxes=u_trap(0.2, 0.0, w=1.2, d=0.9)),
    'S6': dict(name='Jalan buntu U (lebar)', start=START,
               targets=[(1.8, 0.0)], boxes=u_trap(0.0, 0.0, w=1.6, d=1.2)),
    'S7': dict(name='Jalan buntu U, dua target', start=START,
               targets=[(1.7, 0.0), (-1.5, 1.5)],
               boxes=u_trap(0.0, 0.0, w=1.2, d=1.0)),
    'S8': dict(name='Dinding dengan celah 1 m', start=START,
               targets=[(1.7, 0.0)],
               boxes=[box(0.0, 1.2, 0.1, 1.4), box(0.0, -1.2, 0.1, 1.4)]),
    'S9': dict(name='Rintangan acak padat', start=START,
               targets=[(1.7, 0.4)],
               boxes=[box(-1.0, 0.5, 0.3, 0.3), box(-0.4, -0.4, 0.3, 0.3),
                      box(0.2, 0.6, 0.3, 0.3), box(0.6, -0.5, 0.3, 0.3),
                      box(1.1, 0.1, 0.3, 0.3), box(0.0, 0.0, 0.25, 0.25)]),
    'S10': dict(name='Jalan buntu U diputar 30 derajat', start=START,
                targets=[(1.6, -0.4)],
                boxes=u_trap(0.0, 0.2, w=1.2, d=1.0, yaw=math.radians(30))),
}


# =====================================================================
# Kontroler (murni matematika, tidak bergantung pada CoppeliaSim)
# =====================================================================
class Controller:
    """mode: 'apf' atau 'apf_wf'. Semua perhitungan di frame robot."""

    def __init__(self, mode):
        self.mode = mode
        self.new_goal()

    def new_goal(self):
        self.state = 'GOAL'
        self.best = None
        self.t_best = None
        self.hit = None
        self.t_hit = None
        self.side = 1          # +1: dinding di kiri, -1: di kanan
        self.swirl = 1.0       # arah pusaran (+1 / -1)
        self.swirl_locked = False
        self.t_lost = None
        self.t_free = None
        self._t = 0.0

    # ---------- APF ----------
    def apf(self, gx, gy, dg, pts, front_cl):
        ax, ay = K_ATT * gx / dg, K_ATT * gy / dg
        rx = ry = 0.0
        for px, py, _d in pts:
            c = max(clearance(px, py), 0.03)
            if c < D0:
                mag = K_REP * (1.0 / c - 1.0 / D0) / (c * c)
                n = math.hypot(px, py)
                rx -= mag * px / n
                ry -= mag * py / n
        rn = math.hypot(rx, ry)
        if rn > R_MAX:                       # batasi gaya tolak
            rx, ry, rn = rx * R_MAX / rn, ry * R_MAX / rn, R_MAX
        fx, fy = ax + rx, ay + ry
        if rn > 1e-6:
            # medan pusaran: komponen tangensial memecah simetri (minimum lokal).
            # Arah putar dikunci saat rintangan pertama kali terlihat agar tidak
            # berganti-ganti (chattering) selama rintangan masih dekat.
            tx, ty = -ry, rx                 # putar +90 derajat
            if not self.swirl_locked:
                dot = tx * gx + ty * gy
                self.swirl = -1.0 if dot < -0.02 * rn * dg else 1.0
                self.swirl_locked = True
            fx += K_TAN * self.swirl * tx
            fy += K_TAN * self.swirl * ty
            self.t_free = None
        else:
            self.t_free = self.t_free if self.t_free is not None else self._t
            if self._t - self.t_free > 1.0:
                self.swirl_locked = False
        err = math.atan2(fy, fx)             # frame robot -> langsung error heading
        w = clip(K_HEAD * err, -W_MAX, W_MAX)
        v = V_MAX * max(0.0, math.cos(err)) ** 2
        v *= clip((front_cl - 0.05) / 0.5, 0.25, 1.0)
        v *= clip(dg / 0.6, 0.3, 1.0)
        if front_cl > 0.25:
            v = max(v, 0.06)                 # hindari berhenti total
        return v, w

    # ---------- Wall following ----------
    def choose_side(self, bearing, pts):
        """+1: dinding di kiri robot, -1: dinding di kanan robot."""
        def lateral(sign):
            return min((p[2] for p in pts
                        if sign * math.atan2(p[1], p[0]) > math.radians(20)),
                       default=9.9)
        left, right = lateral(+1), lateral(-1)
        if abs(left - right) > 0.10:          # ikuti sisi yang jelas lebih dekat
            return 1 if left < right else -1
        if abs(bearing) > 0.15:               # simetris: dinding di sisi berlawanan target
            return -1 if bearing > 0 else 1
        return 1

    def wall_follow(self, pts):
        s = self.side
        r30, r35 = math.radians(20), math.radians(35)
        front = 9.9
        diag = 9.9
        side = 9.9
        for px, py, _d in pts:
            ang = math.atan2(py, px)
            c = clearance(px, py)
            if abs(ang) < r35:
                front = min(front, c)
            sa = s * ang
            if r30 <= sa < math.radians(60):
                diag = min(diag, c)
            elif math.radians(60) <= sa <= math.radians(125):
                side = min(side, abs(py) - ROBOT_RADIUS)
        if front < WF_FRONT:                       # buntu di depan: putar menjauhi dinding
            return 0.0, -s * 1.2
        if side < 0.8:                             # ikuti dinding
            err = side - WF_CLEAR
            w = s * clip(K_WF * err, -1.0, 1.0)
            if diag < WF_CLEAR * 0.9:
                w -= s * 0.6
            v = V_WF * (1.0 - min(0.6, abs(err)))
            return v, clip(w, -W_MAX, W_MAX)
        return 0.20, s * 0.40                      # dinding hilang: busur lebar ke arah dinding

    # ---------- Langkah utama ----------
    def step(self, t, gx, gy, pts):
        self._t = t
        dg = max(math.hypot(gx, gy), 1e-6)
        bearing = math.atan2(gy, gx)
        obs_cl = min((clearance(p[0], p[1]) for p in pts), default=9.9)
        front_cl = min((clearance(p[0], p[1]) for p in pts
                        if abs(math.atan2(p[1], p[0])) < math.radians(35)),
                       default=9.9)
        if self.t_best is None:
            self.best, self.t_best = dg, t
        if dg < self.best - PROGRESS_EPS:
            self.best, self.t_best = dg, t

        if self.state == 'GOAL':
            if (self.mode == 'apf_wf' and obs_cl < D0
                    and (t - self.t_best) > STUCK_TIME):
                self.state = 'WALL'
                self.hit, self.t_hit = dg, t
                self.side = self.choose_side(bearing, pts)
            else:
                return self.apf(gx, gy, dg, pts, front_cl)

        # state == WALL
        # lama tidak melihat rintangan -> kembali ke go-to-goal
        if obs_cl > D0 + 0.3:
            if self.t_lost is None:
                self.t_lost = t
            elif t - self.t_lost > LOST_TIME:
                self.state = 'GOAL'
                self.best, self.t_best = dg, t
                self.t_lost = None
                return self.apf(gx, gy, dg, pts, front_cl)
        else:
            self.t_lost = None
        free = not any(abs(wrap(math.atan2(p[1], p[0]) - bearing)) < math.radians(25)
                       and p[2] < min(SONAR_RANGE, dg + 0.3) for p in pts)
        if dg < self.hit - LEAVE_MARGIN and free and (t - self.t_hit) > 1.5:
            self.state = 'GOAL'
            self.best, self.t_best = dg, t
            return self.apf(gx, gy, dg, pts, front_cl)
        v, w = self.wall_follow(pts)
        # lapisan pengaman: rintangan sangat dekat di depan -> putar menjauh
        near = [(clearance(p[0], p[1]), p) for p in pts
                if abs(math.atan2(p[1], p[0])) < math.radians(75)]
        if near:
            cl, p = min(near, key=lambda a: a[0])
            if cl < SAFE_STOP:
                ang = math.atan2(p[1], p[0])
                return 0.0, (-1.0 if ang >= 0 else 1.0) * 1.2
        return v, w


# =====================================================================
# Antarmuka CoppeliaSim
# =====================================================================
class Env:
    def __init__(self):
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        self.client = RemoteAPIClient()
        try:
            self.sim = self.client.require('sim')
        except AttributeError:
            self.sim = self.client.getObject('sim')
        sim = self.sim
        self.stop()
        self.robot = sim.getObject(ROBOT_PATH)
        self.lm = sim.getObject(LEFT_MOTOR)
        self.rm = sim.getObject(RIGHT_MOTOR)
        self.z0 = sim.getObjectPosition(self.robot, sim.handle_world)[2]
        self.sonars = sim.getObjectsInTree(self.robot,
                                           sim.object_proximitysensor_type, 0)
        if len(self.sonars) != 16:
            print('PERINGATAN: ditemukan %d sensor proximity (diharapkan 16).'
                  % len(self.sonars))
        self.sonar_m = [sim.getObjectMatrix(h, self.robot) for h in self.sonars]
        self.off = math.radians(HEADING_OFFSET_DEG)
        self.measure_geometry()

    # ---- geometri ----
    def measure_geometry(self):
        sim = self.sim
        pl = sim.getObjectPosition(self.lm, sim.handle_world)
        pr = sim.getObjectPosition(self.rm, sim.handle_world)
        axle = math.dist(pl, pr)
        radius = WHEEL_RADIUS_DEFAULT
        try:
            wheel = sim.getObjectChild(self.lm, 0)
            size = sim.getShapeBB(wheel)
            r = max(size) / 2.0
            if 0.03 < r < 0.3:
                radius = r
        except Exception:
            pass
        if not (0.1 < axle < 1.0):
            axle = AXLE_LENGTH_DEFAULT
        self.r, self.L = radius, axle
        print('Geometri: jari-jari roda = %.4f m, jarak antar-roda = %.4f m'
              % (self.r, self.L))

    # ---- kontrol simulasi ----
    def stop(self):
        sim = self.sim
        if sim.getSimulationState() != sim.simulation_stopped:
            sim.stopSimulation()
            while sim.getSimulationState() != sim.simulation_stopped:
                time.sleep(0.05)

    def start(self):
        self.client.setStepping(True)
        self.sim.startSimulation()

    def step(self):
        self.client.step()

    def time(self):
        return self.sim.getSimulationTime()

    # ---- robot ----
    def place_robot(self, x, y, yaw):
        sim = self.sim
        sim.setObjectPosition(self.robot, sim.handle_world, [x, y, self.z0])
        sim.setObjectOrientation(self.robot, sim.handle_world,
                                 [0.0, 0.0, yaw - self.off])

    def get_pose(self):
        sim = self.sim
        p = sim.getObjectPosition(self.robot, sim.handle_world)
        e = sim.getObjectOrientation(self.robot, sim.handle_world)
        return p[0], p[1], wrap(e[2] + self.off)

    def set_wheels(self, v, w):
        wl = (v - w * self.L / 2.0) / self.r
        wr = (v + w * self.L / 2.0) / self.r
        self.sim.setJointTargetVelocity(self.lm, wl)
        self.sim.setJointTargetVelocity(self.rm, wr)

    def read_sonar_points(self):
        """Titik rintangan (px, py, jarak_sensor) di frame robot."""
        sim = self.sim
        c, s = math.cos(self.off), math.sin(self.off)
        pts = []
        for h, m in zip(self.sonars, self.sonar_m):
            res, dist, pt, _obj, _n = sim.readProximitySensor(h)
            if res > 0:
                x, y, z = pt
                rx = m[0] * x + m[1] * y + m[2] * z + m[3]
                ry = m[4] * x + m[5] * y + m[6] * z + m[7]
                pts.append((c * rx + s * ry, -s * rx + c * ry, dist))
        return pts

    # ---- scene ----
    def build_scene(self, boxes):
        sim = self.sim
        handles = []
        for b in boxes:
            h = sim.createPrimitiveShape(sim.primitiveshape_cuboid,
                                         [b['s'][0], b['s'][1], OBSTACLE_H], 0)
            sim.setObjectPosition(h, sim.handle_world,
                                  [b['c'][0], b['c'][1], OBSTACLE_H / 2.0])
            sim.setObjectOrientation(h, sim.handle_world, [0.0, 0.0, b['yaw']])
            try:
                sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
                sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
                sim.setObjectSpecialProperty(
                    h, sim.objectspecialproperty_detectable_all
                    | sim.objectspecialproperty_collidable
                    | sim.objectspecialproperty_measurable)
                sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse,
                                  [0.85, 0.35, 0.2])
            except Exception:
                pass
            handles.append(h)
        return handles

    def clear_scene(self, handles):
        for h in handles:
            try:
                self.sim.removeObject(h)
            except Exception:
                pass


# =====================================================================
# Satu kali percobaan
# =====================================================================
def run_scenario(env, key, mode, log_dir=OUT_DIR):
    sc = SCENARIOS[key]
    env.stop()
    handles = env.build_scene(sc['boxes'])
    sx, sy, syaw = sc['start']
    env.place_robot(sx, sy, syaw)
    env.start()
    env.step()

    ctrl = Controller(mode)
    targets = sc['targets']
    idx = 0
    traj = []
    path = 0.0
    collisions = 0
    in_coll = False
    min_clear = 9.9
    t0 = env.time()
    px_prev = None
    status = 'timeout'

    while True:
        t = env.time() - t0
        x, y, yaw = env.get_pose()
        pts = env.read_sonar_points()

        if px_prev is not None:
            path += math.hypot(x - px_prev[0], y - px_prev[1])
        px_prev = (x, y)

        if pts:
            dmin = min(p[2] for p in pts)
            min_clear = min(min_clear, dmin)
            hit_now = dmin < COLLISION_CLEAR
            if hit_now and not in_coll:
                collisions += 1
            in_coll = hit_now

        gx_w, gy_w = targets[idx]
        dx, dy = gx_w - x, gy_w - y
        if math.hypot(dx, dy) < GOAL_TOL:
            idx += 1
            if idx >= len(targets):
                status = 'selesai'
                break
            ctrl.new_goal()
            continue

        if t > T_MAX:
            break

        c, s = math.cos(yaw), math.sin(yaw)
        gx, gy = c * dx + s * dy, -s * dx + c * dy
        v, w = ctrl.step(t, gx, gy, pts)
        env.set_wheels(v, w)
        traj.append((t, x, y, yaw, v, w, ctrl.state, idx))
        env.step()

    elapsed = env.time() - t0
    env.set_wheels(0.0, 0.0)
    env.stop()
    env.clear_scene(handles)

    success = (status == 'selesai' and collisions == 0 and elapsed <= T_MAX)
    os.makedirs(log_dir, exist_ok=True)
    with open(os.path.join(log_dir, 'traj_%s_%s.csv' % (key, mode)), 'w',
              newline='') as f:
        wr = csv.writer(f)
        wr.writerow(['t', 'x', 'y', 'yaw', 'v', 'w', 'state', 'target_idx'])
        wr.writerows(traj)

    return dict(skenario=key, nama=sc['name'], algoritma=mode,
                sukses=int(success), target_tercapai=idx, total_target=len(targets),
                tabrakan=collisions, waktu_s=round(elapsed, 1),
                panjang_lintasan_m=round(path, 2),
                jarak_aman_min_m=round(min_clear, 3), status=status)


# =====================================================================
# Ringkasan & plot
# =====================================================================
def save_summary(rows):
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, 'summary.csv')
    with open(path, 'w', newline='', encoding='utf-8') as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)
    print('\n%-4s %-34s %-7s %-6s %-5s %-5s %-8s %-8s' % (
        'ID', 'Skenario', 'Algo', 'Sukses', 'Tgt', 'Tbrk', 'Waktu', 'Lintasan'))
    for r in rows:
        print('%-4s %-34s %-7s %-6s %-5s %-5s %-8s %-8s' % (
            r['skenario'], r['nama'][:34], r['algoritma'],
            'YA' if r['sukses'] else 'tidak',
            '%d/%d' % (r['target_tercapai'], r['total_target']),
            r['tabrakan'], r['waktu_s'], r['panjang_lintasan_m']))
    for mode in sorted(set(r['algoritma'] for r in rows)):
        sel = [r for r in rows if r['algoritma'] == mode]
        ok = sum(r['sukses'] for r in sel)
        print('Algoritma %-7s: %d dari %d skenario sukses (target >= 8 dari 10)'
              % (mode, ok, len(sel)))
    print('Ringkasan disimpan di', path)


def box_corners(b):
    c, s = math.cos(b['yaw']), math.sin(b['yaw'])
    hx, hy = b['s'][0] / 2.0, b['s'][1] / 2.0
    return [(b['c'][0] + lx * c - ly * s, b['c'][1] + lx * s + ly * c)
            for lx, ly in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]


def plot_all(keys, modes):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except Exception:
        print('matplotlib tidak ada, plot dilewati.')
        return
    cols = 5
    rows = (len(keys) + cols - 1) // cols
    fig, axs = plt.subplots(rows, cols, figsize=(4 * cols, 4 * rows))
    axs = axs.flatten() if hasattr(axs, 'flatten') else [axs]
    colors = {'apf': 'tab:blue', 'apf_wf': 'tab:green'}
    for ax, key in zip(axs, keys):
        sc = SCENARIOS[key]
        for b in sc['boxes']:
            ax.fill(*zip(*box_corners(b)), color='0.6')
        for mode in modes:
            f = os.path.join(OUT_DIR, 'traj_%s_%s.csv' % (key, mode))
            if os.path.exists(f):
                with open(f) as fh:
                    rd = list(csv.DictReader(fh))
                ax.plot([float(r['x']) for r in rd], [float(r['y']) for r in rd],
                        color=colors.get(mode), label=mode)
        ax.plot(sc['start'][0], sc['start'][1], 'ks')
        for tx, ty in sc['targets']:
            ax.plot(tx, ty, 'r*', markersize=12)
        ax.set_title('%s: %s' % (key, sc['name']), fontsize=8)
        ax.set_aspect('equal')
        ax.set_xlim(-2.3, 2.3)
        ax.set_ylim(-2.3, 2.3)
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=7)
    for ax in axs[len(keys):]:
        ax.axis('off')
    fig.tight_layout()
    fig.savefig(os.path.join(OUT_DIR, 'trajectories.png'), dpi=130)
    print('Plot lintasan disimpan di', os.path.join(OUT_DIR, 'trajectories.png'))


# =====================================================================
def main():
    keys = list(SCENARIOS.keys())
    modes = ['apf', 'apf_wf']
    if len(sys.argv) >= 2 and sys.argv[1] in SCENARIOS:
        keys = [sys.argv[1]]
    if len(sys.argv) >= 3 and sys.argv[2] in modes:
        modes = [sys.argv[2]]

    env = Env()
    rows = []
    for key in keys:
        for mode in modes:
            print('Menjalankan %s dengan %s ...' % (key, mode))
            r = run_scenario(env, key, mode)
            print('   -> %s | tabrakan=%d | waktu=%.1fs | lintasan=%.2fm'
                  % (r['status'], r['tabrakan'], r['waktu_s'],
                     r['panjang_lintasan_m']))
            rows.append(r)
    save_summary(rows)
    plot_all(keys, modes)


if __name__ == '__main__':
    main()