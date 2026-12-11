#!/usr/bin/env python3
"""
MUVEC27 - baseline simulasi ROV 4-DOF (surge, sway, heave, yaw).

Konvensi
  Dunia  : x ke kanan pada denah rulebook, y ke atas pada denah, psi berlawanan jarum jam dari +x (ENU).
           z = kedalaman, positif ke bawah (0 = permukaan air).
  Bodi   : u maju, v ke kiri, w ke bawah, r yaw (CCW positif).
Semua parameter fisik adalah ASUMSI desain, bukan data panitia. Kalibrasi dengan uji kolam sebelum dipakai memutuskan apa pun.
Jalankan:  python3 muvec27_sim.py   (butuh numpy dan matplotlib)
"""

# ini simulasi ukuran dan kondisi kolam, urang mecut ai buat gambarin dalam program piton -JEK
import math, json
import numpy as np

# ----------------------------------------------------------------------------------------
# 1. PARAMETER
# ----------------------------------------------------------------------------------------
P = dict(
    rho=997.0,
    m=9.0,                      # massa kering (kg), netral apung
    mu=13.5, mv=16.0, mw=18.0,  # massa + added mass (kg) surge, sway, heave
    Iz=0.37,                    # inersia yaw + added (kg m^2)
    Xu=2.0, Yv=3.0, Zw=5.0, Nr=0.8,            # redaman linear
    Xuu=49.9, Yvv=65.8, Zww=98.7, Nrr=4.0,      # redaman kuadratik
    l=0.15,                     # lengan thruster horizontal (m)
    Tmax=20.0,                  # gaya maks per thruster (N)
    tau_th=0.15,                # konstanta waktu thruster (s)
    net_buoy=1.0,               # (gaya apung - berat) N, positif = cenderung naik
    kt=0.30,                    # koefisien drag tether per meter (N s^2 / m^3)
    Lmax=30.0,                  # panjang tether (m)
    z_floor=1.8,                # kedalaman kolam (m)  ASUMSI
    rov_half_h=0.175,           # setengah tinggi ROV + skid (m)
    sigma_psi=math.radians(1.0), sigma_r=math.radians(0.5), sigma_z=0.005,
    dt=0.01,
)
c = math.sqrt(0.5)
# Matriks alokasi thruster horizontal [Fx, Fy, Mz] = B @ [T1..T4]   (T1 depan-kanan, T2 depan-kiri, T3 belakang-kanan, T4 belakang-kiri)
B = np.array([[c,  c,  c,  c],
              [c, -c, -c,  c],
              [2*P['l']*c, -2*P['l']*c, 2*P['l']*c, -2*P['l']*c]])
Bpinv = np.linalg.pinv(B)

# ----------------------------------------------------------------------------------------
# 2. KENDALI
# ----------------------------------------------------------------------------------------
class PID:
    def __init__(s, kp, ki, kd, lim, ilim):
        s.kp, s.ki, s.kd, s.lim, s.ilim, s.i = kp, ki, kd, lim, ilim, 0.0
    def __call__(s, e, rate, dt):          # D-term memakai laju terukur (gyro / dz/dt)
        s.i = float(np.clip(s.i + e*dt, -s.ilim, s.ilim))
        return float(np.clip(s.kp*e + s.ki*s.i - s.kd*rate, -s.lim, s.lim))

def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi

class Controller:
    def __init__(s):
        s.head = PID(3.33, 0.30, 1.20, 10.0, 3.0)     # N m/rad, N m/(rad s), N m s/rad
        s.depth = PID(40.5, 8.0, 29.0, 30.0, 3.0)     # N/m, N/(m s), N s/m
        s.Kv = 30.0                                    # N s/m (kecepatan surge/sway)
    def step(s, ref, meas, dt):
        """ref: u,v (m/s), psi (rad), z (m).  meas: u,v,psi,r,z,w.  return (Fx,Fy,Mz,Fz_down)"""
        u, v, psi, r, z, w = meas
        Fx = s.Kv*(ref['u']-u) + P['Xuu']*abs(ref['u'])*ref['u']
        Fy = s.Kv*(ref['v']-v) + P['Yvv']*abs(ref['v'])*ref['v']
        Mz = s.head(wrap(ref['psi']-psi), r, dt)
        # e = zref - z (>0 berarti harus lebih dalam -> gaya ke bawah); feedforward menutup net buoyancy
        Fz = s.depth(ref['z']-z, w, dt) + P['net_buoy']
        return Fx, Fy, Mz, Fz

def allocate(Fx, Fy, Mz, Fz_down):
    """Prioritas yaw: translasi diskalakan bila ada thruster jenuh."""
    Tm = P['Tmax']
    Tyaw = Bpinv @ np.array([0, 0, Mz])
    Ttr = Bpinv @ np.array([Fx, Fy, 0])
    k = 1.0
    for _ in range(20):
        T = Tyaw + k*Ttr
        if np.max(np.abs(T)) <= Tm: break
        k *= 0.9
    T = np.clip(Tyaw + k*Ttr, -Tm, Tm)
    Tv = np.clip(np.array([-Fz_down/2, -Fz_down/2]), -Tm, Tm)   # T vertikal positif = dorong ke atas
    return np.concatenate([T, Tv])

# ----------------------------------------------------------------------------------------
# 3. PLANT
# ----------------------------------------------------------------------------------------
class Rov:
    def __init__(s, x=0.0, y=0.0, z=0.8, psi=math.pi/2, seed=1):
        s.x, s.y, s.z, s.psi = x, y, z, psi
        s.u = s.v = s.w = s.r = 0.0
        s.T = np.zeros(6)
        s.path = 0.0
        s.rng = np.random.default_rng(seed)
        s.payload_bias = 0.0           # gaya tambahan ke bawah dari bola (N)
    def step(s, Tcmd, dt):
        a = dt/(P['tau_th']+dt)
        s.T += a*(Tcmd - s.T)                                  # lag thruster
        F = B @ s.T[:4]
        Fx, Fy, Mz = F
        Fz_down = -(s.T[4]+s.T[5])
        L = min(P['Lmax'], 2.0 + s.path)
        Ftu = -P['kt']*L*abs(s.u)*s.u
        Ftv = -P['kt']*L*abs(s.v)*s.v
        du = (Fx + P['mv']*s.v*s.r - P['Xu']*s.u - P['Xuu']*abs(s.u)*s.u + Ftu)/P['mu']
        dv = (Fy - P['mu']*s.u*s.r - P['Yv']*s.v - P['Yvv']*abs(s.v)*s.v + Ftv)/P['mv']
        dr = (Mz - P['Nr']*s.r - P['Nrr']*abs(s.r)*s.r)/P['Iz']
        dw = (Fz_down - P['net_buoy'] + s.payload_bias - P['Zw']*s.w - P['Zww']*abs(s.w)*s.w)/P['mw']
        s.u += du*dt; s.v += dv*dt; s.r += dr*dt; s.w += dw*dt
        cp, sp = math.cos(s.psi), math.sin(s.psi)
        dx = (s.u*cp - s.v*sp)*dt; dy = (s.u*sp + s.v*cp)*dt
        s.x += dx; s.y += dy; s.z += s.w*dt; s.psi = wrap(s.psi + s.r*dt)
        s.path += math.hypot(dx, dy)
        s.z = max(s.z, 0.05)
    def measure(s):
        n = s.rng
        return (s.u, s.v, wrap(s.psi + n.normal(0, P['sigma_psi'])), s.r + n.normal(0, P['sigma_r']),
                s.z + n.normal(0, P['sigma_z']), s.w)

def thrust_util(T): return float(np.max(np.abs(T))/P['Tmax'])

# ----------------------------------------------------------------------------------------
# 4. UJI KARAKTERISASI (angka acuan model)
# ----------------------------------------------------------------------------------------
def settle_time(sig, t, target, tol):
    idx = np.where(np.abs(sig-target) > tol)[0]
    return t[idx[-1]+1] if len(idx) and idx[-1]+1 < len(t) else (t[0] if not len(idx) else float('nan'))

def characterise():
    out = {}
    dt = P['dt']
    # a) langkah yaw 90 dan 180 derajat
    for deg in (90, 180):
        rov, ctl = Rov(psi=0.0), Controller()
        ts, ps, pk = [], [], 0.0
        for k in range(int(8/dt)):
            m = rov.measure()
            Fx, Fy, Mz, Fz = ctl.step(dict(u=0, v=0, psi=math.radians(deg), z=0.8), m, dt)
            rov.step(allocate(Fx, Fy, Mz, Fz), dt)
            ts.append(k*dt); ps.append(math.degrees(rov.psi) if deg < 180 else abs(math.degrees(rov.psi)))
            pk = max(pk, ps[-1])
        ts, ps = np.array(ts), np.array(ps)
        out[f'yaw_{deg}'] = dict(settle_3deg_s=round(float(settle_time(ps, ts, deg, 3.0)), 2),
                                 overshoot_deg=round(float(max(0, pk-deg)), 1))
    # b) kecepatan maju maksimum dan jarak berhenti dari 0,5 m/s (reaksi pilot 0,3 s)
    rov, ctl = Rov(psi=0.0), Controller()
    for k in range(int(25/dt)):
        Fx, Fy, Mz, Fz = ctl.step(dict(u=1.5, v=0, psi=0.0, z=0.8), rov.measure(), dt)
        rov.step(allocate(Fx, Fy, Mz, Fz), dt)
    out['surge_max_ms'] = round(rov.u, 2)
    rov, ctl = Rov(psi=0.0), Controller()
    for k in range(int(20/dt)):
        Fx, Fy, Mz, Fz = ctl.step(dict(u=0.5, v=0, psi=0.0, z=0.8), rov.measure(), dt)
        rov.step(allocate(Fx, Fy, Mz, Fz), dt)
        if rov.u >= 0.49: break
    x0 = rov.x
    for k in range(int(0.3/dt)):                       # reaksi pilot, perintah masih jalan
        Fx, Fy, Mz, Fz = ctl.step(dict(u=0.5, v=0, psi=0.0, z=0.8), rov.measure(), dt)
        rov.step(allocate(Fx, Fy, Mz, Fz), dt)
    for k in range(int(4/dt)):
        Fx, Fy, Mz, Fz = ctl.step(dict(u=0.0, v=0, psi=0.0, z=0.8), rov.measure(), dt)
        rov.step(allocate(Fx, Fy, Mz, Fz), dt)
    out['stop_distance_from_0p5_m'] = round(rov.x-x0, 2)
    # c) langkah kedalaman 0,8 -> 1,3 m
    rov, ctl = Rov(psi=0.0, z=0.8), Controller()
    ts, zs = [], []
    for k in range(int(10/dt)):
        Fx, Fy, Mz, Fz = ctl.step(dict(u=0, v=0, psi=0.0, z=1.3), rov.measure(), dt)
        rov.step(allocate(Fx, Fy, Mz, Fz), dt); ts.append(k*dt); zs.append(rov.z)
    out['depth_step_0p5m'] = dict(settle_2cm_s=round(float(settle_time(np.array(zs), np.array(ts), 1.3, 0.02)), 2),
                                  steady_err_cm=round(abs(zs[-1]-1.3)*100, 2))
    out['heave_max_ms_est'] = round(math.sqrt(2*P['Tmax']/P['Zww']), 2)
    return out

# ----------------------------------------------------------------------------------------
# 5. PEMANDU (model pilot) dan RUTE
# ----------------------------------------------------------------------------------------
class Pilot:
    """Visual-servo sederhana: noise estimasi posisi dari kamera (AR(1), sigma ~0,14 m), kecepatan menurun mendekati waypoint."""
    def __init__(s, seed=2):
        s.rng = np.random.default_rng(seed); s.ex = s.ey = 0.0
    def est(s, rov):
        s.ex = 0.99*s.ex + s.rng.normal(0, 0.02); s.ey = 0.99*s.ey + s.rng.normal(0, 0.02)
        return rov.x + s.ex, rov.y + s.ey

def run_route(wps, z_floor=None, dt=None, seed=1, tmax=400.0, label=''):
    """wps: list dict(x,y,z,v (cruise), tol, hold (s), name, face (rad atau None), event)"""
    dt = dt or P['dt']
    rov, ctl, pil = Rov(x=wps[0]['x'], y=wps[0]['y'], z=wps[0]['z'], psi=wps[0].get('face', math.pi/2), seed=seed), Controller(), Pilot(seed+1)
    log, marks = [], []
    i, t, hold_t = 1, 0.0, 0.0
    psi_ref = rov.psi
    ground_t, max_util = 0.0, 0.0
    while i < len(wps) and t < tmax:
        wp = wps[i]
        ex, ey = pil.est(rov)
        dx, dy = wp['x']-ex, wp['y']-ey
        dist = math.hypot(dx, dy)
        # referensi yaw: hadap arah gerak bila jauh, atau 'face' bila ditentukan
        if wp.get('face') is not None: target = wp['face']
        elif dist > 0.6: target = math.atan2(dy, dx)
        else: target = psi_ref
        step = math.radians(70)*dt
        psi_ref = wrap(psi_ref + float(np.clip(wrap(target-psi_ref), -step, step)))
        herr = abs(wrap(psi_ref-rov.psi))
        vmag = wp['v']*float(np.clip(dist/1.0, 0.25, 1.0))*float(np.clip(1-herr/math.radians(60), 0.15, 1.0))
        if dist < wp['tol']*0.8 and hold_t >= 0: vmag = 0.0
        vwx, vwy = (dx/dist*vmag, dy/dist*vmag) if dist > 1e-6 else (0, 0)
        cp, sp = math.cos(rov.psi), math.sin(rov.psi)
        uref, vref = vwx*cp + vwy*sp, -vwx*sp + vwy*cp
        ref = dict(u=float(np.clip(uref, -0.6, 0.6)), v=float(np.clip(vref, -0.45, 0.45)), psi=psi_ref, z=wp['z'])
        Fx, Fy, Mz, Fz = ctl.step(ref, rov.measure(), dt)
        T = allocate(Fx, Fy, Mz, Fz)
        rov.step(T, dt)
        max_util = max(max_util, thrust_util(rov.T))
        if z_floor and rov.z + P['rov_half_h'] >= z_floor: ground_t += dt
        log.append((t, rov.x, rov.y, rov.z, rov.psi, rov.u, rov.v))
        t += dt
        arrived = math.hypot(wp['x']-rov.x, wp['y']-rov.y) < wp['tol'] and abs(rov.z-wp['z']) < 0.1
        if arrived and math.hypot(rov.u, rov.v) < (0.08 if wp.get('hold', 0) > 0 else 9.9):
            hold_t += dt
            if hold_t >= wp.get('hold', 0):
                marks.append(dict(name=wp['name'], t=round(t, 1), x=round(rov.x, 2), y=round(rov.y, 2), z=round(rov.z, 2),
                                  path_m=round(rov.path, 1)))
                if wp.get('on_done'): wp['on_done'](rov)
                i += 1; hold_t = 0.0
    log = np.array(log)
    return dict(label=label, done=(i >= len(wps)), total_s=round(t, 1), path_m=round(rov.path, 1), marks=marks,
                max_thruster_util=round(max_util, 2), ground_contact_s=round(ground_t, 1)), log

# --- ROUND 1 (koordinat diperkirakan dari denah rulebook; semua bisa diganti) ---------------
G1 = dict(y=5.2, x0=-1.1, x1=1.4)           # Gerbang 1: bidang y=5,2, lebar dari x0..x1
G2 = dict(x=10.7, y0=1.6, y1=4.0)           # Gerbang 2: bidang x=10,7, lebar dari y0..y1
def round1_waypoints(vc=0.5):
    w = lambda n, x, y, v=vc, tol=0.35, **k: dict(name=n, x=x, y=y, z=0.8, v=v, tol=tol, hold=0, **k)
    return [dict(name='start', x=0.0, y=0.0, z=0.8, v=vc, tol=0.3, hold=0, face=math.pi/2),
            w('G1 utara', 0.0, 6.0, v=0.40),
            w('belok kanan atas', 0.7, 6.0, v=0.30, tol=0.30),
            w('G1 selatan', 0.7, 3.5, v=0.40),
            w('G2 timur (lintas)', 11.8, 3.5, v=0.45),
            w('flare (kontak)', 16.0, 3.5, v=0.30, tol=0.30),
            w('belok bawah', 16.0, 2.1, v=0.30, tol=0.30),
            w('G2 barat (lintas)', 9.7, 2.1, v=0.45),
            w('belok ke start', 4.6, 2.1),
            w('END', 4.6, 0.4),
            w('kotak start', 0.0, 0.0, v=0.35, tol=0.30)]

def crossings(log):
    ev = []
    for a, b in zip(log[:-1], log[1:]):
        if a[2] < G1['y'] <= b[2] and G1['x0'] <= b[1] <= G1['x1']: ev.append(('G1 utara', round(b[0], 1)))
        if a[2] > G1['y'] >= b[2] and G1['x0'] <= b[1] <= G1['x1']: ev.append(('G1 selatan', round(b[0], 1)))
        if a[1] < G2['x'] <= b[1] and G2['y0'] <= b[2] <= G2['y1']: ev.append(('G2 timur', round(b[0], 1)))
        if a[1] > G2['x'] >= b[1] and G2['y0'] <= b[2] <= G2['y1']: ev.append(('G2 barat', round(b[0], 1)))
    return ev

def min_post_clearance(log, posts):
    return round(float(min(np.min(np.hypot(log[:, 1]-px, log[:, 2]-py)) for px, py in posts)), 2)

# --- FINAL ROUND (posisi dari label denah; skala gambar tidak akurat) -----------------------
def final_waypoints(vc=0.45):
    def w(n, x, y, z, v=vc, tol=0.30, hold=0.0, face=None, on_done=None):
        return dict(name=n, x=x, y=y, z=z, v=v, tol=tol, hold=hold, face=face, on_done=on_done)
    def grab(rov): rov.payload_bias = 0.8          # bola + gripper menambah beban kecil (N)
    def drop(rov): rov.payload_bias = 0.0
    return [dict(name='start', x=0.7, y=1.0, z=0.8, v=vc, tol=0.3, hold=0, face=0.0),
            w('foto nomor seri', 9.4, 4.0, 0.9, hold=3.0, face=0.0, tol=0.15),
            w('foto objek', 12.0, 3.8, 1.0, hold=4.0, face=0.0, tol=0.20),
            w('dekat bola (sejajar)', 17.2, 1.75, 1.3, v=0.30, face=0.0, tol=0.20),
            w('turun ke bola', 17.6, 1.75, 1.55, v=0.15, hold=2.5, face=0.0, tol=0.10, on_done=grab),
            w('naik', 17.6, 1.75, 1.1, v=0.15, face=0.0, tol=0.15),
            w('di atas bucket', 18.9, 1.75, 1.1, v=0.20, hold=2.0, face=0.0, tol=0.12, on_done=drop),
            w('menuju QR', 8.2, 1.6, 0.9, v=0.5, face=-math.pi, tol=0.30),
            w('monitor QR', 7.6, 1.2, 0.9, v=0.2, hold=3.0, face=-math.pi/2, tol=0.12)]

# ----------------------------------------------------------------------------------------
# 6. OPTIK (model kualitas gambar)
# ----------------------------------------------------------------------------------------
def optics(hfov_air_deg=110.0, w_px=1920):
    t = math.tan(math.radians(hfov_air_deg/2))/1.333        # port datar: FOV air menyempit
    hfov_w = 2*math.degrees(math.atan(t))
    f_px = (w_px/2)/math.tan(math.radians(hfov_w/2))
    return hfov_w, f_px

def image_quality(r_m, f_px, size_m, v_ms=0.0, rate_rads=0.0, exposure_s=1/250, a_red=0.35, a_grn=0.06, c_scatter=0.2):
    """Kembalikan piksel objek, blur (piksel), transmisi merah/hijau (jalur 2r karena lampu di ROV) dan kontras hamburan."""
    px = f_px*size_m/r_m
    blur = (v_ms*f_px/r_m + rate_rads*f_px)*exposure_s
    return dict(object_px=round(px, 0), blur_px=round(blur, 2),
                red_T=round(math.exp(-a_red*2*r_m), 2), green_T=round(math.exp(-a_grn*2*r_m), 2),
                contrast=round(math.exp(-c_scatter*2*r_m), 2))

# ----------------------------------------------------------------------------------------
if __name__ == '__main__':
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    res = {}
    res['karakterisasi'] = characterise()
    r1, log1 = run_route(round1_waypoints(), z_floor=P['z_floor'], label='Round 1')
    r1['gate_events'] = crossings(log1)
    r1['min_clearance_posts_m'] = min_post_clearance(log1, [(G1['x0'], G1['y']), (G1['x1'], G1['y']), (G2['x'], G2['y0']), (G2['x'], G2['y1'])])
    res['round1'] = r1
    # sensitivitas kecepatan jelajah
    sens = []
    for vc in (0.3, 0.4, 0.5, 0.6):
        r, _ = run_route(round1_waypoints(vc), z_floor=P['z_floor'], label=f'vc={vc}')
        sens.append(dict(cruise=vc, total_s=r['total_s'], done=r['done']))
    res['round1_sensitivitas_kecepatan'] = sens
    r2, log2 = run_route(final_waypoints(), z_floor=P['z_floor'], label='Final')
    res['final'] = r2
    hf, fp = optics()
    res['optik'] = dict(hfov_air_deg=110.0, hfov_water_deg=round(hf, 1), f_px=round(fp, 0),
                        objek_foto_1p2m=image_quality(1.2, fp, 0.35, 0.05, 0.02),
                        serial_0p6m=image_quality(0.6, fp, 0.02, 0.02, 0.01),
                        qr_0p6m=image_quality(0.6, fp, 0.15, 0.02, 0.01))
    print(json.dumps(res, indent=1, ensure_ascii=False))
    json.dump(res, open('muvec27_sim_results.json', 'w'), indent=1, ensure_ascii=False)
    # plot
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
    ax[0].plot(log1[:, 1], log1[:, 2], 'k-', lw=1)
    ax[0].plot([G1['x0'], G1['x1']], [G1['y'], G1['y']], 'k-', lw=4); ax[0].plot([G2['x']]*2, [G2['y0'], G2['y1']], 'k-', lw=4)
    ax[0].plot([G2['x'], G2['x']+5], [2.9, 2.9], 'k:', lw=2); ax[0].plot([0], [0], 'ks', ms=10, mfc='w')
    ax[0].set_aspect('equal'); ax[0].set_title('Round 1: lintasan simulasi (m)'); ax[0].grid(alpha=.3)
    ax[1].plot(log2[:, 1], log2[:, 2], 'k-', lw=1)
    for n, (x, y) in dict(serial=(10, 4.0), objek=(14, 3.8), bola=(18.2, 1.75), bucket=(19, 1.75), QR=(7.5, 0.4), start=(0.7, 1.0)).items():
        ax[1].plot(x, y, 'ko', ms=5); ax[1].annotate(n, (x, y), textcoords='offset points', xytext=(4, 5), fontsize=8)
    ax[1].set_aspect('equal'); ax[1].set_title('Final: lintasan simulasi (m)'); ax[1].grid(alpha=.3)
    plt.tight_layout(); plt.savefig('muvec27_sim_paths.png', dpi=140)
