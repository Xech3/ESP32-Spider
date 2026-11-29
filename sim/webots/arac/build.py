"""Build canonical-frame STL meshes + preview for the spider robot.

Frames (all mm here, written to STL in meters):
  BODY : x forward, y left, z up. z=0 = top face of bottom tray floor (coxa foot rests here)
  COXA : origin on yaw axis at coxa foot bottom; x' outward along leg, z up
  FEMUR: origin on femur pitch axis (coxa end); x' along link toward tibia, y' = pitch axis
  TIBIA: origin on tibia pitch axis; at neutral tip points -z', bulge toward +x' (outward)
"""
import sys, os, struct, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mesh_info import load

SRC = r"C:/Users/amdku/Downloads/Esp32 Spider 3d Modeller"
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')
MESH_DIR = os.path.join(OUT, 'worlds', 'meshes')
os.makedirs(MESH_DIR, exist_ok=True)

def mesh(name):
    o = load(os.path.join(SRC, name + '.3mf'))[0][0]
    return np.array(o[1]), np.array(o[2])

def xf(V, R, t):
    """p_new = R @ p + t  (R rows are new-axis directions in old coords)"""
    return V @ np.asarray(R, float).T + np.asarray(t, float)

def frame(V, origin, ux, uy, uz):
    R = np.array([ux, uy, uz], float)
    assert abs(np.linalg.det(R) - 1) < 1e-6, np.linalg.det(R)
    return (V - origin) @ R.T

def write_stl(path, V, T):
    V = V / 1000.0
    with open(path, 'wb') as f:
        f.write(b'spider'.ljust(80, b' '))
        f.write(struct.pack('<I', len(T)))
        for a, b, c in T:
            p0, p1, p2 = V[a], V[b], V[c]
            n = np.cross(p1 - p0, p2 - p0); l = np.linalg.norm(n)
            n = n / l if l > 0 else n
            f.write(struct.pack('<12fH', *n, *p0, *p1, *p2, 0))

def merge(parts):
    Vs, Ts, off = [], [], 0
    for V, T in parts:
        Vs.append(V); Ts.append(T + off); off += len(V)
    return np.vstack(Vs), np.vstack(Ts)

# ---------------------------------------------------------------- body
Vb, Tb = mesh('bottom plate')
# bottom tray: floor down (Z -5..0), walls up to 5.5. tray(x,y,z) -> body(X=z-47.375, Y=x-132.56, Z=y+72.25)
ROT = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]
Vb = xf(Vb - [132.56, -72.25, 47.375], ROT, [0, 0, 0])
Vt, Tt = mesh('top plate')
# top tray as a lid on the bottom tray: walls down from Z=21, floor Z 18..21 on top
Vt = xf(Vt - [129.53, -77.06, 172.61], [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], [0, 0, 21.0])

# ---------------------------------------------------------------- servo (SG90)
Vs, Ts = mesh('sg90 servo')     # shaft along +y through (x=0, z=5.25); tab underside y~15.9
# Bacak adlari kullanicinin bakisiyla: robota ONDEN bakan kisinin solu = "sol".
# Simulasyon eksenleri: x ileri, y robotun kendi solu. Bu yuzden "On Sol" y<0 tarafinda.
PIVOTS = {0: (38.075, -39.4), 1: (38.075, 39.4), 2: (-38.075, -39.4), 3: (-38.075, 39.4)}

def servo_body(X, Y):
    """coxa servo fixed in the body: shaft points UP (horn under the coxa top arm),
    tabs under the lid floor (Z=18), servo body extends toward the body centre along X."""
    s = 1 if X > 0 else -1
    M = np.array([[0, 0, s], [s, 0, 0], [0, 1, 0]], float)     # new = M @ old
    return xf(Vs - [0, 18.25, 5.25], M, [X, Y, 14.0])

body_V, body_T = merge([(Vb, Tb), (Vt, Tt)])
body_servo_V, body_servo_T = merge([(servo_body(*PIVOTS[i]), Ts) for i in range(4)])

def servo_femur():
    # coxa mesh coords: femur servo hangs in the coxa pocket, shaft +z at (65.28,-48.95),
    # body toward -y, tabs on the frame top z=14.39
    R = [[-1, 0, 0], [0, 0, 1], [0, 1, 0]]
    return xf(Vs - [0, 15.9, 5.25], R, [65.28, -48.95, 14.39])

def servo_tibia():
    # in tibia mesh coords: shaft along -z at (247.7,118.9); body toward -y; bottom near bracket z=16
    R = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
    return xf(Vs - [0, 0, 5.25], R, [247.7, 118.9, 16.0])

# ---------------------------------------------------------------- coxa
# coxa1 is a C bracket printed on its side: yaw axis = local y through (x=93.18, z=9.39).
# Spline arm (y=-39.68) sits on the coxa servo horn ON TOP -> world up = +y_local.
# Leg goes outward toward the femur axis at x=65.28 -> outward = -x_local.
Vc, Tc = mesh('coxa1')
COXA_O = np.array([93.18, -67.18, 9.39])         # yaw axis at world Z=0; lower arm bottom flush with body bottom (Z=-5)
CX = ([-1, 0, 0], [0, 0, 1], [0, 1, 0])
coxa_V = frame(Vc, COXA_O, *CX)
coxa_servo_V, coxa_servo_T = frame(servo_femur(), COXA_O, *CX), Ts
FEMUR_ANCHOR = frame(np.array([[65.28, -48.95, 10.25]]), COXA_O, *CX)[0]
# femur servo shaft points +z_local = +y' here; mirrored coxa (legs 0 and 3) points it to -y'
MIR = np.array([1, -1, 1])
coxa_Vm, coxa_servo_Vm = coxa_V * MIR, coxa_servo_V * MIR
FEMUR_ANCHOR_M = FEMUR_ANCHOR * MIR

# ---------------------------------------------------------------- femur
Vf, Tf = mesh('femur1')
FEM_O = np.array([67.25, 82.5, 6.5])
fem_ux, fem_uy, fem_uz = [0, -1, 0], [1, 0, 0], [0, 0, 1]
femur_V = frame(Vf, FEM_O, fem_ux, fem_uy, fem_uz)
TIBIA_ANCHOR = frame(np.array([[67.25, 32.5, 6.5]]), FEM_O, fem_ux, fem_uy, fem_uz)[0]

# ---------------------------------------------------------------- tibia (two mirrored variants)
def tibia_frame(name, A, tip, with_servo):
    V, T = mesh(name)
    A3 = np.array([A[0], A[1], 0.0])
    d = np.array([tip[0] - A[0], tip[1] - A[1], 0.0]); L = np.linalg.norm(d); d /= L
    n = np.cross([0, 0, 1], d)
    s = (V - A3) @ d
    mid = (s > 0.3 * L) & (s < 0.8 * L)
    bow = np.sign(np.mean((V[mid] - A3) @ n))
    ux = n * bow; uz = -d; uy = np.cross(uz, ux)
    Vt_ = frame(V, A3, ux, uy, uz)
    tipp = frame(np.array([[tip[0], tip[1], 2.25]]), A3, ux, uy, uz)[0]
    sv = frame(with_servo, A3, ux, uy, uz)
    shaft_side = np.sign(-uy[2])           # y' side of the tibia servo shaft (local -z)
    return Vt_, T, tipp, sv, L, shaft_side

tibL_V, tibL_T, tipL, svL, LL, sideL = tibia_frame('tibia1', (247.7, 118.9), (248.5, 38.16), servo_tibia())
# tibia3 is the mirror image of tibia1 (y flipped); its servo is the mirrored placement
servo_t3 = servo_tibia() * [1, -1, 1] + [332.68 - 247.7, 61.12 + 118.9, 0]
tibR_V, tibR_T, tipR, svR, LR, sideR = tibia_frame('tibia3', (332.68, 61.12), (333.5, 141.84), servo_t3)

# ---------------------------------------------------------------- write
write_stl(os.path.join(MESH_DIR, 'body.stl'), body_V, body_T)
write_stl(os.path.join(MESH_DIR, 'body_servos.stl'), body_servo_V, body_servo_T)
write_stl(os.path.join(MESH_DIR, 'coxa.stl'), coxa_V, Tc)
write_stl(os.path.join(MESH_DIR, 'coxa_servos.stl'), coxa_servo_V, coxa_servo_T)
write_stl(os.path.join(MESH_DIR, 'coxa_m.stl'), coxa_Vm, Tc[:, ::-1])
write_stl(os.path.join(MESH_DIR, 'coxa_servos_m.stl'), coxa_servo_Vm, coxa_servo_T[:, ::-1])
write_stl(os.path.join(MESH_DIR, 'femur.stl'), femur_V, Tf)
write_stl(os.path.join(MESH_DIR, 'tibia_L.stl'), tibL_V, tibL_T)
write_stl(os.path.join(MESH_DIR, 'tibia_R.stl'), tibR_V, tibR_T)
# mirrored servo mesh has flipped winding; fix by swapping triangle order
write_stl(os.path.join(MESH_DIR, 'tibia_servo_L.stl'), svL, Ts)
write_stl(os.path.join(MESH_DIR, 'tibia_servo_R.stl'), svR, Ts[:, ::-1])

MIRRORED = {0: False, 1: True, 2: True, 3: False}     # femur servo heads toward the body centre line
def tibia_side(leg):
    want = -1 if MIRRORED[leg] else 1                     # femur servo shaft side (y')
    return 'L' if sideL == want else 'R'
LEGS = {i: dict(mirrored=MIRRORED[i], tibia=tibia_side(i),
                femur_anchor=(FEMUR_ANCHOR_M if MIRRORED[i] else FEMUR_ANCHOR).tolist()) for i in range(4)}
print('tibia shaft sides L/R:', sideL, sideR, {i: LEGS[i]['tibia'] for i in LEGS})
geo = dict(pivots=PIVOTS, legs=LEGS, tibia_anchor=TIBIA_ANCHOR.tolist(),
           tip_L=tipL.tolist(), tip_R=tipR.tolist(), tibia_len=[LL, LR],
           body_bbox=[body_V.min(0).tolist(), body_V.max(0).tolist()])
json.dump(geo, open(os.path.join(OUT, 'geometry.json'), 'w'), indent=1)
print(json.dumps(geo, indent=1))

# ---------------------------------------------------------------- preview (FK)
def Rz(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def Ry(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

YAW = {0: -45, 1: 45, 2: -135, 3: 135}
LEFT = {0: False, 1: True, 2: False, 3: True}   # simulasyonun +y tarafi

def leg_angles(leg, coxa, femur, tibia):
    """logical degrees (90 = neutral) -> joint radians, same rules as the controller"""
    sc = -1 if LEFT[leg] else 1
    return (np.radians(sc * (coxa - 90)), np.radians(-(femur - 90)), np.radians(-(tibia - 90)))

def assemble(pose):
    parts = [(body_V, body_T, (0.15, 0.15, 0.15)), (body_servo_V, body_servo_T, (0.15, 0.25, 0.8))]
    tips = []
    for leg in range(4):
        q1, q2, q3 = leg_angles(leg, *pose[leg])
        P = np.array([*PIVOTS[leg], 0.0])
        R1 = Rz(np.radians(YAW[leg])) @ Rz(q1)
        m = MIRRORED[leg]
        cV, cT = (coxa_Vm, Tc[:, ::-1]) if m else (coxa_V, Tc)
        sV = coxa_servo_Vm if m else coxa_servo_V
        parts.append((cV @ R1.T + P, cT, (0.85, 0.15, 0.15)))
        parts.append((sV @ R1.T + P, coxa_servo_T, (0.15, 0.25, 0.8)))
        P2 = P + R1 @ np.array(LEGS[leg]['femur_anchor']); R2 = R1 @ Ry(q2)
        parts.append((femur_V @ R2.T + P2, Tf, (0.1, 0.1, 0.1)))
        P3 = P2 + R2 @ TIBIA_ANCHOR; R3 = R2 @ Ry(q3)
        tv, tt, tp, sv = (tibL_V, tibL_T, tipL, svL) if LEGS[leg]['tibia'] == 'L' else (tibR_V, tibR_T, tipR, svR)
        parts.append((tv @ R3.T + P3, tt, (0.85, 0.15, 0.15)))
        parts.append((sv @ R3.T + P3, Ts, (0.15, 0.25, 0.8)))
        tips.append(P3 + R3 @ tp)
    return parts, np.array(tips)

if '--preview' in sys.argv:
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    poses = {'standby': [(90, 90, 90)] * 4,
             'test': [(110, 90, 90), (90, 120, 90), (90, 90, 120), (70, 70, 70)]}
    for pname, pose in poses.items():
        parts, tips = assemble(pose)
        print(pname, 'feet (mm):', np.round(tips, 1).tolist())
        fig = plt.figure(figsize=(16, 8))
        for k, (el, az) in enumerate(((25, -60), (90, -90), (0, -90), (0, 0))):
            ax = fig.add_subplot(1, 4, k + 1, projection='3d')
            allV = []
            light = np.array([0.3, -0.4, 0.85]); light /= np.linalg.norm(light)
            for V, T, col in parts:
                tri = V[T]
                n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                n /= (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)
                sh = 0.35 + 0.65 * np.abs(n @ light)
                ax.add_collection3d(Poly3DCollection(tri, facecolors=np.outer(sh, col), edgecolor='none'))
                allV.append(V)
            A = np.vstack(allV); c = (A.min(0) + A.max(0)) / 2; r = (A.max(0) - A.min(0)).max() / 2
            ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
            ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az)
            ax.set_xlabel('x (ileri)'); ax.set_ylabel('y (sol)'); ax.set_zlabel('z')
            ax.set_title(f'{pname} el={el} az={az}')
        fig.tight_layout()
        p = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'img', f'preview_{pname}.png')
        fig.savefig(p, dpi=60); print(p)
