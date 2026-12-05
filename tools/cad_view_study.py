#!/usr/bin/env python3
"""cad_view_study.py -- what the AI Vision camera really sees of the arm, from the robot CAD (Arm.stl).
Ray-casts the STL with the arm turned to each angle, so parts that HIDE a marker (belt, plates, FlapJack, a
carried plate) are found -- view_study.py cannot do that. Re-run after the camera is re-aimed or the arm changes.

  pip install trimesh rtree embreex matplotlib     (embreex makes it fast; without it, it is slow)
  python cad_view_study.py Arm.stl                  -> table: blocks visible vs camera yaw and arm angle
  python cad_view_study.py Arm.stl --render 0 20    -> camera_view_RIGHT_arm+0_yaw20in.png (what the camera sees)
  add --left for the camera on the LEFT front corner (yaw is always given as degrees INWARD)

Numbers below mirror config.hpp. The CAD's PVC bumper / risers are WRONG (Nov 28) and are ignored.
CAD frame: mm, -Y = forward, +X = robot left, Z up, drive axle at (0, 0), floor at Z 0."""
import sys, numpy as np, trimesh

# ---- camera (config.hpp) ----
LENS = np.array([9.0 - 10.8 / 2.54, -19.0 / 2.54, 49.4 / 2.54])   # X fwd, Y left, Z up [in] (RIGHT corner)
PITCH, ROLL = 48.9, 90.0
FX, FY, CX, CY = 212.3, 195.8, 160.0, 120.0
# ---- markers (config.hpp ARM MARKERS): s, t, y, colour, panel, size along, size across ----
BR_S, BR_DS, BR_DY = 6.725, 1.1125, 0.7125
MARKERS = [(BR_S - BR_DS, .25, +BR_DY, 'C', 0, 2.075, 1.275), (BR_S + BR_DS, .25, +BR_DY, 'M', 0, 2.075, 1.275),
           (BR_S - BR_DS, .25, -BR_DY, 'O', 0, 2.075, 1.275), (BR_S + BR_DS, .25, -BR_DY, 'V', 0, 2.075, 1.275)] + \
          [(s, .63, 2.875, c, 1, 1.2, 0.6) for s, c in zip((5.6, 7.2, 8.8, 10.4), 'MOVC')] + \
          [(9.0 + ds, dt, -3.375, c, 2, 0.85, 0.85) for ds, dt, c in            # old RIGHT-FACE decal (outer face)
           ((-.475, .475, 'V'), (.475, .475, 'O'), (-.475, -.475, 'M'), (.475, -.475, 'C'))]
RGB = {'C': '#00E5FF', 'M': '#FF00A0', 'O': '#FF6600', 'V': '#7F00FF'}


def to_robot(v):
    v = np.asarray(v, float); return np.c_[-v[..., 1], v[..., 0], v[..., 2]] / 25.4


def load(path):
    m = trimesh.load(path)
    bodies = [b for b in m.split(only_watertight=False) if len(b.faces)]
    axles = [to_robot(b.bounds.mean(0)[None])[0] for b in bodies
             if b.extents.max() > 200 and np.allclose(sorted(b.extents)[:2], 26.65, atol=0.3)]
    a2 = [a for a in axles if abs(a[2] - 12.39) < 0.3][0]; a3 = [a for a in axles if abs(a[2] - 1.0) < 0.3][0]
    a0 = np.degrees(np.arctan2(a3[2] - a2[2], a3[0] - a2[0]))       # arm angle as drawn

    def kind(b):
        c = to_robot(b.bounds.mean(0)[None])[0]; nf = len(b.faces)
        if nf in (464, 468, 1732, 2892): return 'pvc'          # bumper / risers / tees / elbows (wrong in the CAD)
        if nf in (6604, 20, 480): return 'arm'                 # arm plates, brace, FlapJack belt
        if nf in (1, 2) and 7.5 < c[0] < 11 and 2.8 < abs(c[1]) < 3.4: return 'arm'   # brace tabs
        if nf in (6778, 244) or (nf == 232 and abs(c[2] - 1.0) < 0.1): return 'fork'
        return 'static'
    return bodies, [kind(b) for b in bodies], a2, a3, a0


def scene(model, arm, plate=True):
    bodies, kinds, a2, a3, a0 = model
    d = np.radians(arm - a0); R = np.array([[np.cos(d), 0, -np.sin(d)], [0, 1, 0], [np.sin(d), 0, np.cos(d)]])
    piv = np.array([a2[0], 0, a2[2]]); a3n = piv + R @ (a3 - piv)
    out, tags = [], []
    for b, k in zip(bodies, kinds):
        if k == 'pvc': continue
        V = to_robot(b.vertices)
        if k == 'arm': V = (V - piv) @ R.T + piv
        elif k == 'fork': V = V + (a3n - a3)                     # FlapJack kept level
        out.append(trimesh.Trimesh(V, b.faces, process=False))
        tags += [{20: 1, 6604: 2, 480: 3}.get(len(b.faces), 4 if k == 'arm' else (5 if k == 'fork' else 0))] * len(b.faces)
    if plate:   # the plate HANGS from its PVC stem: hook 4.04 in ahead of / 0.95 in below axle 3, bottom 5.39 in lower
        hook = a3n + np.array([24.27 - (a2[0] + 11.75), 0, -0.95]); bot = hook - [0, 0, 13.7 / 2.54]
        p = trimesh.creation.cylinder(radius=5.25, height=0.75, sections=48); p.apply_translation(bot + [0, 0, 0.375])
        st = trimesh.creation.cylinder(radius=0.42, height=13.7 / 2.54 + 1.0, sections=16); st.apply_translation(bot + [0, 0, (13.7 / 2.54 + 1.0) / 2])
        for q in (p, st): out.append(q); tags += [6] * len(q.faces)
    return trimesh.util.concatenate(out), np.array(tags)


def axes(p, y, r):
    p, y, r = np.radians([p, y, r])
    f = np.array([np.cos(p) * np.cos(y), np.cos(p) * np.sin(y), -np.sin(p)]); r0 = np.array([np.sin(y), -np.cos(y), 0]); d0 = np.cross(f, r0)
    return f, np.cos(r) * r0 + np.sin(r) * d0, -np.sin(r) * r0 + np.cos(r) * d0


def proj(P, L, A):
    f, R, D = A; d = np.atleast_2d(P) - L; zc = d @ f
    return np.c_[CX + FX * (d @ R) / zc, CY + FY * (d @ D) / zc], zc


def arm_pt(model, arm, s, t, y):
    a2 = model[2]; a = np.radians(arm)
    return np.array([a2[0] + s * np.cos(a) - t * np.sin(a), y, a2[2] + s * np.sin(a) + t * np.cos(a)])


def corners(model, arm, m):
    s, t, y, _, panel, ls, lw = m
    if panel == 0: return [arm_pt(model, arm, s + i * ls / 2, t + 1e-4, y + j * lw / 2) for i in (-1, 1) for j in (-1, 1)]
    return [arm_pt(model, arm, s + i * ls / 2, t + j * lw / 2, y - np.sign(y) * 1e-4) for i in (-1, 1) for j in (-1, 1)]


def intersector(mesh):
    try: return trimesh.ray.ray_pyembree.RayMeshIntersector(mesh)
    except Exception: return trimesh.ray.ray_triangle.RayMeshIntersector(mesh)


def visible(model, arm, yaw, lens=None):
    lens = LENS if lens is None else lens
    S, _ = scene(model, arm); I = intersector(S); A = axes(PITCH, yaw, ROLL); res = []
    for m in MARKERS:
        c4 = np.array(corners(model, arm, m))                      # corners + a 5x5 grid over the block (a belt can
        P = np.array([c4[0] + i * (c4[2] - c4[0]) + j * (c4[1] - c4[0])   # hide the middle and leave the corners)
                      for i in np.linspace(0, 1, 5) for j in np.linspace(0, 1, 5)])
        D = P - lens; dist = np.linalg.norm(D, axis=1)
        loc, ri, _ = I.intersects_location(np.repeat(lens[None], len(P), 0), D / dist[:, None], multiple_hits=False)
        first = np.full(len(P), 1e9); first[ri] = np.linalg.norm(loc - lens, axis=1)
        px, zc = proj(P, lens, A)
        ok = (first > dist - 0.03) & (px[:, 0] > 2) & (px[:, 0] < 318) & (px[:, 1] > 2) & (px[:, 1] < 238) & (zc > 0)
        res.append((bool(ok.all()), px.max(0) - px.min(0)))   # all 25 points seen = block fully visible
    return res


def render(model, arm, yaw, fn):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    S, tags = scene(model, arm); I = intersector(S); f, R, D = axes(PITCH, yaw, ROLL)
    U, V = np.meshgrid(np.arange(320) + .5, np.arange(240) + .5)
    dirs = (f[None, None] + ((U - CX) / FX)[..., None] * R + ((V - CY) / FY)[..., None] * D).reshape(-1, 3)
    dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    img = np.ones((len(dirs), 3)) * 0.92
    img[(0 - LENS[2]) / dirs[:, 2] > 0] = [0.72, 0.72, 0.68]                       # floor
    for k0 in range(0, len(dirs), 4000):
        dd = dirs[k0:k0 + 4000]; tri, rr = I.intersects_id(np.repeat(LENS[None], len(dd), 0), dd, multiple_hits=False)
        pal = np.array([[.6, .6, .6], [.85, .7, .5], [.55, .6, .8], [.1, .1, .1], [.8, .7, .5], [.4, .75, .4], [1, 1, 1]])
        shade = 0.35 + 0.65 * np.abs((S.face_normals[tri] * dd[rr]).sum(1))
        img[k0 + rr] = shade[:, None] * pal[tags[tri]]
    plt.figure(figsize=(6.4, 5.2)); plt.imshow(img.reshape(240, 320, 3), extent=[0, 320, 240, 0])
    vis = visible(model, arm, yaw)
    for m, (ok, _) in zip(MARKERS, vis):
        P = np.array(corners(model, arm, m))[[0, 1, 3, 2, 0]]; px, _ = proj(P, LENS, (f, R, D))
        plt.fill(px[:, 0], px[:, 1], color=RGB[m[3]], alpha=0.9 if ok else 0.25, ec='k', lw=0.6)
    plt.title(f'AI Vision view (sensor pixels): arm {arm:+.0f} deg, pitch {PITCH} down, yaw {yaw:+.0f}, roll {ROLL:.0f}\n'
              f'{sum(o for o, _ in vis)}/{len(vis)} marker blocks fully visible (faded = hidden or cut off)', fontsize=8)
    plt.xlabel('u [px]'); plt.ylabel('v [px]'); plt.tight_layout(); plt.savefig(fn, dpi=110); plt.close()
    print('wrote', fn)


def use_left_corner():
    """Camera on the LEFT front corner: mirrored lens, brace panel + old LEFT-FACE decal (no strip: the belt)."""
    global LENS, MARKERS
    LENS = LENS * np.array([1, -1, 1])
    MARKERS = [m for m in MARKERS if m[4] == 0] + [(9.0 + ds, dt, 3.375, c, 2, 0.85, 0.85) for ds, dt, c in
                                                   ((-.475, .475, 'C'), (.475, .475, 'M'), (-.475, -.475, 'O'), (.475, -.475, 'V'))]


if __name__ == '__main__':
    model = load(sys.argv[1] if len(sys.argv) > 1 else 'Arm.stl')
    side = -1
    if '--left' in sys.argv: use_left_corner(); side = 1
    if '--render' in sys.argv:
        i = sys.argv.index('--render'); arm, yaw = float(sys.argv[i + 1]), float(sys.argv[i + 2])
        render(model, arm, -side * yaw, f'camera_view_{"LEFT" if side > 0 else "RIGHT"}_arm{arm:+.0f}_yaw{yaw:.0f}in.png')
    else:
        print(f'lens X {LENS[0]:.2f} Y {LENS[1]:+.2f} Z {LENS[2]:.2f} in, pitch {PITCH} down, roll {ROLL}')
        print('blocks fully visible (brace / strip / old decal) -- rows = yaw inward, cols = arm angle')
        arms = (-20, -10, 0, 10, 20)
        print('          ' + ''.join(f'   arm{a:+4d}   ' for a in arms))
        for yaw in (10, 15, 20, 25, 30, 40):
            row = f'  yaw {yaw:2d} in: '
            for a in arms:
                v = visible(model, a, -side * yaw)
                cnt = [f'{sum(o for (o, _), m in zip(v, MARKERS) if m[4] == g)}/{sum(m[4] == g for m in MARKERS)}' if any(m[4] == g for m in MARKERS) else '-'
                       for g in (0, 1, 2)]
                row += ' ' + ' '.join(cnt) + ' '
            print(row)
        v = visible(model, 0, -side * 20)
        print('arm 0, yaw 20 -- box size in the picture:')
        for m, (ok, sz) in zip(MARKERS, v):
            print(f'   {("brace", "strip", "old  ")[m[4]]} {m[3]} s {m[0]:5.2f}: {"seen  " if ok else "HIDDEN"} {sz[0]:3.0f} x {sz[1]:3.0f} px')
