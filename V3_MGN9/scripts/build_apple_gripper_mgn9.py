"""RM65-6FB V3-A. Flange coordinates in millimetres."""
from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import tempfile
import manifold3d as md
import numpy as np
import open3d as o3d
from PIL import Image, ImageDraw, ImageFont

OUT_DIR = Path(__file__).resolve().parents[1]
STL_DIR = OUT_DIR / "STL"
RM65_ASSETS = Path(r"E:\机械臂\单果实遮挡判定\assets\rm65")
FLANGE_PCD = 49.0         # RM65-6FB official 6x M4 bolt circle
FLANGE_M4_D = 4.4
FLANGE_CBORE_D = 8.0
FLANGE_CENTER_D = 16.0
FLANGE_THICK = 8.0

MOUNT_X = 23.0
MOUNT_Y = 28.0
MOD = 1.5
Z_TEETH = 16
ALPHA_DEG = 20.0
PITCH_R = MOD * Z_TEETH / 2.0        # 12.0 mm

GEARBOX_X, GEARBOX_Y = 56.,154.
Y_MOUNT_MID = 41.5
TCP_Z, R_CUP = 128.,42.5
RACK_X_BACK = 24.2
M = Y_MOUNT_MID
SIGNS = (-1,1)
PITCH = math.pi*MOD

def _area2(poly: np.ndarray) -> float:
    x, y = poly[:, 0], poly[:, 1]
    return float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def _ensure_ccw(poly: np.ndarray) -> np.ndarray:
    p = np.asarray(poly, dtype=float)
    return p if _area2(p) > 0 else p[::-1].copy()


def circle_poly(cx: float, cy: float, r: float, segs: int = 20) -> np.ndarray:
    t = np.linspace(0.0, 2.0 * math.pi, segs, endpoint=False)
    return np.column_stack((cx + r * np.cos(t), cy + r * np.sin(t)))


def rounded_rect_poly(x0: float, y0: float, x1: float, y1: float, r: float, segs: int = 5) -> np.ndarray:
    r = min(r, (x1 - x0) * 0.49, (y1 - y0) * 0.49)
    if r <= 1e-6:
        return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=float)
    corners = [
        (x1 - r, y0 + r, -math.pi / 2, 0.0),
        (x1 - r, y1 - r, 0.0, math.pi / 2),
        (x0 + r, y1 - r, math.pi / 2, math.pi),
        (x0 + r, y0 + r, math.pi, 1.5 * math.pi),
    ]
    pts = []
    for cx, cy, a0, a1 in corners:
        for a in np.linspace(a0, a1, segs, endpoint=True):
            pts.append([cx + r * math.cos(a), cy + r * math.sin(a)])
    clean = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-5:
            clean.append(p)
    if math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) <= 1e-5:
        clean.pop()
    return np.asarray(clean, dtype=float)


def d_shaft_hole_poly(cx: float, cy: float, d: float = 5.2, flat_from_center: float = 2.05, segs: int = 24) -> np.ndarray:
    r = d / 2.0
    ang_cut = math.acos(min(0.999, flat_from_center / r))
    angles = np.linspace(ang_cut, 2.0 * math.pi - ang_cut, segs)
    return np.asarray([[cx + r * math.cos(a), cy + r * math.sin(a)] for a in angles], dtype=float)


def involute_gear_poly(m: float = MOD, z: int = Z_TEETH, alpha_deg: float = ALPHA_DEG, backlash: float = 0.14) -> np.ndarray:
    alpha = math.radians(alpha_deg)
    rp = m * z / 2.0
    rb = rp * math.cos(alpha)
    ra = rp + m - 0.12
    rf = max(rb - 1.25 * m, rp - 1.25 * m)
    inv_alpha = math.tan(alpha) - alpha
    half_tooth = (math.pi / (2.0 * z)) - (backlash / (2.0 * rp))
    theta_b = half_tooth + inv_alpha

    pts = []
    for k in range(z):
        base_ang = k * (2.0 * math.pi / z)
        t_max = math.sqrt(max(0.0, (ra / rb) ** 2 - 1.0))
        t_vals = np.linspace(0.0, t_max, 5)
        root_ang = base_ang - theta_b - 0.03
        pts.append([rf * math.cos(root_ang), rf * math.sin(root_ang)])
        for t in t_vals:
            r = rb * math.sqrt(1.0 + t * t)
            ang = base_ang - theta_b + (t - math.atan(t))
            pts.append([r * math.cos(ang), r * math.sin(ang)])
        for t in t_vals[::-1]:
            r = rb * math.sqrt(1.0 + t * t)
            ang = base_ang + theta_b - (t - math.atan(t))
            pts.append([r * math.cos(ang), r * math.sin(ang)])
        root_ang2 = base_ang + theta_b + 0.03
        pts.append([rf * math.cos(root_ang2), rf * math.sin(root_ang2)])
    return np.asarray(pts, dtype=float)


C = circle_poly
R = rounded_rect_poly
Z_RAIL_0 = 75.
Y_MOUNT_CLOSED, Y_MOUNT_OPEN = 21., 54.5
Y_DELTA_CLOSED, Y_DELTA_OPEN = Y_MOUNT_CLOSED-M, Y_MOUNT_OPEN-M

def corners(x,y):
    return [(s*x,t*y) for s in SIGNS for t in SIGNS]

MOUNTS=corners(MOUNT_X,MOUNT_Y)
RAIL=[(0,s*y) for s in SIGNS for y in (20,40,60)]
BLOCK=[(x,M+y) for x,y in corners(7.5,8)]
SLOT=R(15.2,14,24,61.5,2,25)
POST=R(16.2,M-5.5,23,M+5.5,1,12)

def prism(poly,a,b,axis='z'):
    solid=md.CrossSection(_ensure_ccw(poly)).extrude(b-a).translate((0,0,a))
    if axis=='x':  # YZ profile
        return solid.rotate((90,0,90))
    if axis=='y':  # ZX profile
        return solid.rotate((-90,-90,0))
    return solid

def mesh(solid):
    assert solid.status()==md.Error.NoError and solid.volume()>0
    data=solid.to_mesh64()
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(data.vert_properties[:,:3].copy()),
                                    o3d.utility.Vector3iVector(data.tri_verts.astype(np.int32)))

def box(x,y,X,Y,a,b):
    return prism(R(x,y,X,Y,0),a,b)

def drill(part,points,d,a,b):
    for x,y in points:
        part-=prism(C(x,y,d/2,64),a,b)
    return part

def bevel(x,y,c):
    edge=np.array([[x,-y+c],[x,y-c],[x-c,y],[-x+c,y]])
    return np.vstack((edge,-edge))

def loft(layers):
    """Connect corresponding vertices of CCW sections, with planar end caps."""
    rings=[np.c_[p,np.full(len(p),z)] for z,p in layers]
    n=len(rings[0])
    faces=[]
    for i in range(len(rings)-1):
        a=np.arange(n)+i*n
        b=np.roll(a,-1)
        faces.extend([np.c_[a,b,b+n],np.c_[a,b+n,a+n]])
    for i in (0,len(rings)-1):
        cap=md.triangulate([rings[i][:,:2].copy()],allow_convex=False).astype(int)
        faces.append(cap+i*n if i else cap[:,::-1])
    return md.Manifold(md.Mesh64(np.vstack(rings),np.vstack(faces).astype(np.uint64)))

def top_round(section,bottom,top,r):
    levels=[(bottom,section(0))]
    for t in np.linspace(0,math.pi/2,17):
        levels.append((top-r+r*math.sin(t),section(r*(1-math.cos(t)))))
    return loft(levels)

def fillet_poly(points,radii,inset=0):
    # Offset the tangent arcs about fixed centres for the wing's top round.
    p=np.array(points,float)
    out=[]
    for i,(v,r) in enumerate(zip(p,radii)):
        if not r:
            out.append(v)
            continue
        a,b=p[i-1]-v,p[(i+1)%len(p)]-v
        a,b=a/np.linalg.norm(a),b/np.linalg.norm(b)
        center=v+(a+b)*r/math.sqrt(1-(a@b)**2)
        start=math.atan2(a[0],-a[1])
        sweep=math.acos(-a@b)*np.sign(a[1]*b[0]-a[0]*b[1])
        if sweep<0:
            start+=math.pi
        for t in np.linspace(start,start+sweep,17):
            out.append(center+(r-inset)*np.array([math.cos(t),math.sin(t)]))
    return np.array(out)

def flange_section(d):
    # At X=?24.5 the counterbores already use all but 1 mm of rim.
    p=R(-29.5+d,-34+d,29.5-d,34-d,9.5-d,25)
    y=np.linspace(-9,9,37)
    t=np.clip((abs(y)-1)/8,0,1)
    side=np.c_[29.5-d*t*t*(3-2*t),y]
    return np.vstack((p[:25],side,p[25:75],-side,p[75:]))

def flange():
    p=top_round(flange_section,0,FLANGE_THICK,1.2)
    pts=[(FLANGE_PCD/2*math.cos(a),FLANGE_PCD/2*math.sin(a)) for a in np.arange(6)*math.pi/3]
    p=drill(p,[(0,0)],FLANGE_CENTER_D,-1,9)
    p=drill(p,pts+MOUNTS,FLANGE_M4_D,-1,9)
    return mesh(drill(drill(p,pts,FLANGE_CBORE_D,3.8,9),MOUNTS,8,-1,3.8))

def deck(d):
    x,y=GEARBOX_X/2-d,GEARBOX_Y/2-d
    return R(-x,-y,x,y,11-d,33)

def floor_levels():
    # Tangent 45-degree lead followed by a circular blend to vertical.
    yield 50,1.8*(2-math.sqrt(2))
    for t in np.linspace(math.pi/4,0,13):
        yield 51.8-1.8*math.sin(t),1.8*(1-math.cos(t))
    yield 68,0

# Diagonal inner wall x+y=93.1 clears the open rack corner at 92.7.
CAVITY=bevel(24.6,71,2.5)
SEAT=bevel(26.5,73.5,5.8)

def body():
    p=loft((z,deck(d)) for z,d in floor_levels())-prism(CAVITY,56,69)-prism(SEAT,66,69)
    for s in SIGNS:
        p+=box(-9.5,15.5,9.5,71,56,68).rotate((0,0,90-90*s))
    p=drill(p,RAIL,2.6,56,69)
    p=drill(p,[(0,0)],22.6,49,57)
    p=drill(drill(p,corners(15.5,15.5),3.4,49,57),corners(15.5,15.5),6,52.8,57)
    # R5.5 inside bends tangent to the upright, diagonal and floor.
    r=5.5
    run=r*(math.sqrt(2)-1)
    levels=[(8,33)]
    for t in np.linspace(0,math.pi/4,15):
        levels.append((34-run+r*math.sin(t),33+r*(1-math.cos(t))))
    for t in np.linspace(math.pi/4,0,15):
        levels.append((50-r+r*math.cos(t),49+run-r*math.sin(t)))
    levels.append((52,49+run))
    flank=loft((z,R(22.5,-y,28,y,1.5,13)) for z,y in levels)
    flank-=prism(R(-22,11,22,46,10,20),22,29,'x')
    for s in SIGNS:
        flank+=prism(R(18,s*28-5,28,s*28+5,3,12),8,50)
    p+=flank+flank.rotate((0,0,180))
    return mesh(drill(p,MOUNTS,3.5,7,24))

def cover():
    p=top_round(deck,68,75.8,1.8)
    lip=md.CrossSection(SEAT).offset(-.2,md.JoinType.Miter)-md.CrossSection(CAVITY)
    # The skirt terminates at the rib ends, Y = ±71.
    skirt=lip.extrude(1.8).translate((0,0,66.2))
    p+=skirt
    p-=box(-4.6,-78,4.6,78,Z_RAIL_0,77)
    p=drill(drill(p,[(0,0)],11.15,67,73),[(0,0)],6.2,72,74.6)
    for s in SIGNS:
        p-=prism(s*SLOT,67,77)
    return mesh(drill(p,RAIL,3.4,67,77))

def pinion():
    p=prism(involute_gear_poly(),56.4,67.6)+prism(C(0,0,5,64),56.1,56.4)
    return mesh(p-prism(d_shaft_hole_poly(0,0,5.15,2.08,96),55,68))

def rack_outline():
    root=PITCH_R+1.25*MOD
    tip=PITCH_R-MOD+.15
    def half(x):
        return PITCH/4-.11+(x-PITCH_R)*math.tan(math.radians(ALPHA_DEG))
    p=[[RACK_X_BACK,-22.5],[RACK_X_BACK,55.5],[root,55.5]]
    for k in reversed(range(16)):
        y=(-4.5+k+.5)*PITCH
        p.extend([[root,y+half(root)],[tip,y+half(tip)],[tip,y-half(tip)],[root,y-half(root)]])
    return np.array(p+[[root,-22.5]])

def rack():
    return mesh(prism(rack_outline(),56.3,67.7)+loft([(67.7,POST),(88.8,POST),
                (89.3,R(16.7,M-5,22.5,M+5,.5,12))]))

def cross(d,a,b):
    return prism(C(M,97.5,d/2,64),a,b,'x')

def bridge():
    def outer(d):
        return R(-14.8+d,M-14.5+d,14.8-d,M+14.5-d,3-d,17)
    def wing(d):
        return fillet_poly([(7,-14.5),(14.8,-14.5),(24.4,-8),
                            (24.4,8),(14.8,14.5),(7,14.5)],[3]*6,d)+[0,M]
    p=top_round(outer,85,104,1.5)+top_round(wing,85,91,1.5)
    p-=prism(R(16.05,M-5.65,23.15,M+5.65,1.15,12),84,89.5)
    p-=prism(R(-11.2,M-11.5,11.2,M+11.5,.55),91,105)
    p=drill(drill(p,BLOCK,3.4,84,92),BLOCK,6,87.8,92)
    # Ø80 fruit would enter the inward rim by 3.88 mm at the nominal TCP.
    p-=prism(C(0,TCP_Z,40.2,480),-16,16,'x')
    p-=cross(4.3,-16,16)+cross(7.4,13.6,16)
    return mesh(p-prism(C(M,97.5,7.2/math.sqrt(3),6),-16,-12.6,'x'))

ROOT=[(M-11.3,91.2),(M+11.3,91.2),(M+11.3,104)]

def cup(z):
    return M-1.5-R_CUP+math.sqrt(R_CUP**2-(z-TCP_Z)**2)

def finger_profile():
    def blend(y,offset):
        # Cubic Hermite transition, vertical at the root and tangent at the cup.
        t=np.linspace(0,1,17)[1:-1]
        slope=22/math.sqrt(R_CUP**2-22**2)
        return list(zip(y+(cup(106)+offset-y)*t*t*(3-2*t)+2*slope*t*t*(t-1),104+2*t))
    p=ROOT+blend(M+11.3,8.5)
    p.extend((cup(z)+8.5-2.5*(z-106)/44,z) for z in np.linspace(106,150,89))
    # Rounded end with the outer tangent carried into the cap.
    for t in np.linspace(0,math.pi,41)[1:-1]:
        p.append((cup(150)+3+3*math.cos(t)-1.21*math.sin(t),150+2*math.sin(t)))
    for z in np.linspace(150,106,177):
        d=abs(z-TCP_Z)
        rib=sum(.03*(1+math.cos(math.pi*(d-k)/.75)) for k in (10,14,18) if abs(d-k)<.75)
        p.append((cup(z)-rib,z))
    # Ease the inward root corner around the same fruit envelope.
    start=np.array([M-11.3,100.5])
    end=np.array([cup(106),106])
    for t in np.linspace(1,0,41)[1:]:
        u=1-t
        p.append(u**3*start+3*u*u*t*(start+[0,.7])+
                 3*u*t*t*(end-[22/math.sqrt(R_CUP**2-22**2),1])+t**3*end)
    return np.array(p)

def straight_profile():
    # The 9.5 mm offset over 8 mm gives 40.1 degrees to horizontal.
    y=M-20.8
    # Start the root tangent above the socket. Leave every tooth and V face intact.
    back=fillet_poly([(M+11.3,104),(M+11.3,105.3),(M+9,106.8),
                      (y+10,114),(y+7.5,120),(y+7.5,148),(y+6,154),(y,154)],
                     [0,2,2,2.5,2.5,2.5,2.5,0])
    p=ROOT[:2]+list(back)
    for z in range(153,112,-2):
        if z==135:
            p.extend([(y,135),(y+3,132),(y,129)])
        elif abs(z-132)>3:
            p.extend([(y,z+.5),(y+.5,z),(y,z-.5)])
    neck=fillet_poly([(y,112),(M-11.3,105.2),(M-11.3,102)],[0,2,0])
    return np.vstack((p,neck))

def finger(profile,r):
    # Matched YZ sections preserve the root and the full central tooth strip.
    y,z=profile.T
    t=np.clip((z-104.5)/1.5,0,1)
    weight=t*t*(3-2*t)
    if r==1.8:
        # Follow both sides of the cup and wrap around the elliptical tip.
        back=np.arange(len(y))<=np.argmax(z)
        side=np.where(back,-1.,1.)
        cap=z>=150
        side[cap]=np.clip((cup(150)+3-y[cap]-
                           .605*(z[cap]-150))/3,-1,1)
        lift=np.maximum(z-150,0)/2
    else:
        side=np.where(np.arange(len(y))<=np.argmax(z),-1.,1.)
        lift=np.zeros_like(z)
    def section(d):
        return np.c_[y+d*weight*side,z-d*lift]
    # Print on -X: a 45-degree chamfer below, quarter round on the top face.
    layers=[(-11,section(r)),(-11+r,profile)]
    for a in np.linspace(0,math.pi/2,17):
        layers.append((11-r+r*math.sin(a),section(r*(1-math.cos(a)))))
    # Eliminate near-collinear root facets before STL float32 conversion.
    solid=loft(layers).rotate((90,0,90))-cross(4.3,-12,12)
    return mesh(solid.simplify(.00005))

NAMES=['01_rm65_flange_base','02_motor_gearbox_body','03_gearbox_mgn9_cover',
       '04_pinion_gear_m15_z16','05_drive_rack_x2','06_mgn9h_bridge_x2',
       '07a_apple_finger_curved_x2','07b_general_finger_straight_x2']

def prints():
    return [flange(),body(),cover(),pinion(),rack(),bridge(),
            finger(finger_profile(),1.8),finger(straight_profile(),1.2)]

def make_mat(rgb, metallic=0.1, roughness=0.45, alpha=1.0):
    return dict(rgb=np.asarray(rgb, dtype=float), metallic=metallic, roughness=roughness, alpha=alpha)


def render_view(geoms, eye, target, up, width=900, height=720, bg=(0.94, 0.96, 0.98, 1.0)) -> Image.Image:
    eye = np.asarray(eye, dtype=float)
    target = np.asarray(target, dtype=float)
    up = np.asarray(up, dtype=float)
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, fwd)

    scene = o3d.t.geometry.RaycastingScene()
    mats = []
    for _, mesh, mat in geoms:
        tmesh = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
        gid = scene.add_triangles(tmesh)
        while len(mats) <= gid:
            mats.append(None)
        mats[gid] = mat

    fov = math.radians(34.0)
    aspect = width / height
    hh = math.tan(fov / 2.0)
    hw = hh * aspect

    u = np.linspace(-hw, hw, width, dtype=np.float32)
    v = np.linspace(hh, -hh, height, dtype=np.float32)
    uu, vv = np.meshgrid(u, v)
    dirs = (fwd[None, None, :] + uu[:, :, None] * right[None, None, :] + vv[:, :, None] * cam_up[None, None, :])
    dirs /= np.linalg.norm(dirs, axis=2, keepdims=True)
    orig = np.broadcast_to(eye.astype(np.float32), dirs.shape)
    rays = np.concatenate((orig, dirs.astype(np.float32)), axis=2)

    ans = scene.cast_rays(o3d.core.Tensor(rays))
    t_hit = ans["t_hit"].numpy()
    gids = ans["geometry_ids"].numpy()
    normals = ans["primitive_normals"].numpy()

    hit = np.isfinite(t_hit)
    img = np.empty((height, width, 3), dtype=np.float32)
    img[:] = bg[:3]

    if np.any(hit):
        h_pts = orig[hit] + t_hit[hit, None] * dirs[hit]
        h_n = normals[hit]
        h_v = -dirs[hit]
        flip = np.sum(h_n * h_v, axis=1) < 0
        h_n[flip] *= -1.0
        h_n /= np.maximum(np.linalg.norm(h_n, axis=1, keepdims=True), 1e-8)

        l_key = (0.55 * right + 0.65 * cam_up - 0.52 * fwd)
        l_key /= np.linalg.norm(l_key)
        l_fill = (-0.70 * right + 0.30 * cam_up - 0.65 * fwd)
        l_fill /= np.linalg.norm(l_fill)
        l_rim = (0.15 * right - 0.50 * cam_up + 0.85 * fwd)
        l_rim /= np.linalg.norm(l_rim)

        sh_orig = (h_pts + 0.15 * h_n).astype(np.float32)
        sh_dir = np.broadcast_to(l_key.astype(np.float32), sh_orig.shape)
        sh_rays = np.concatenate((sh_orig, sh_dir), axis=1)
        sh_hit = np.isfinite(scene.cast_rays(o3d.core.Tensor(sh_rays))["t_hit"].numpy())
        vis = np.where(sh_hit, 0.42, 1.0)

        h_gid = gids[hit]
        base = np.zeros((len(h_gid), 3), dtype=np.float32)
        spec_w = np.zeros(len(h_gid), dtype=np.float32)
        shin = np.zeros(len(h_gid), dtype=np.float32)
        for gid, mat in enumerate(mats):
            if mat is None:
                continue
            m = h_gid == gid
            if np.any(m):
                base[m] = mat["rgb"]
                spec_w[m] = 0.18 + 0.50 * mat["metallic"]
                shin[m] = 12.0 + 48.0 * (1.0 - mat["roughness"])

        nd_key = np.clip(h_n @ l_key, 0.0, 1.0) * vis
        nd_fill = np.clip(h_n @ l_fill, 0.0, 1.0)
        nd_rim = np.clip(h_n @ l_rim, 0.0, 1.0)
        h_half = l_key[None, :] + h_v
        h_half /= np.maximum(np.linalg.norm(h_half, axis=1, keepdims=True), 1e-8)
        spec = (np.clip(np.sum(h_n * h_half, axis=1), 0.0, 1.0) ** shin) * spec_w * vis

        color = base * (0.28 + 0.62 * nd_key[:, None] + 0.24 * nd_fill[:, None] + 0.10 * nd_rim[:, None]) + spec[:, None]
        img[hit] = np.clip(color, 0.0, 1.0)

    return Image.fromarray(np.rint(img * 255.0).astype(np.uint8))


def load_font(size: int, bold: bool = False):
    for p in (
        r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        r"C:\Windows\Fonts\arial.ttf",
    ):
        if Path(p).exists():
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def shift_mesh(m: o3d.geometry.TriangleMesh, dxyz) -> o3d.geometry.TriangleMesh:
    c = o3d.geometry.TriangleMesh(m)
    c.translate(np.asarray(dxyz, dtype=float))
    return c


def load_rm65_wrist_and_d435_mm():
    model = json.loads((RM65_ASSETS / "model.json").read_text(encoding="utf-8"))
    spec = model["wrist_assembly"]
    with tempfile.TemporaryDirectory() as tmp:
        ascii_glb = Path(tmp) / "wrist.glb"
        shutil.copy2(RM65_ASSETS / spec["file"], ascii_glb)
        asm = o3d.io.read_triangle_model(str(ascii_glb))
    flange_from_asset = np.asarray(spec["flange_from_asset"])
    color_from_asset = np.asarray(spec["color_from_asset"])
    flange_from_color = np.asarray(model["T_flange_from_color"])
    out = []
    for idx, part in enumerate(asm.meshes):
        m = o3d.geometry.TriangleMesh(part.mesh)
        if part.mesh_name in set(spec["flange_parts"]):
            T = flange_from_asset
            mat = make_mat((0.72, 0.76, 0.80), metallic=0.35, roughness=0.40)
        else:
            T = flange_from_color @ color_from_asset
            mat = make_mat((0.20, 0.24, 0.30), metallic=0.25, roughness=0.50)
        m.transform(T)
        m.scale(1000.0, center=(0.0, 0.0, 0.0))
        m.compute_vertex_normals()
        out.append((f"rm65_wrist_{idx}" if part.mesh_name in spec["flange_parts"] else f"d435_{idx}", m, mat))
    return out


def make_apple_mesh(radius=40.0, center=(0.0, 0.0, TCP_Z)) -> o3d.geometry.TriangleMesh:
    s = o3d.geometry.TriangleMesh.create_sphere(radius=radius, resolution=64)
    s.translate(np.asarray(center, dtype=float))
    s.compute_vertex_normals()
    return s


def rail():
    p=box(-4.5,-75,4.5,75,Z_RAIL_0,81.5)
    pts=RAIL+[(0,0)]
    return mesh(drill(drill(p,pts,3.4,74,82),pts,6,78,82))

def carriage(y):
    a,b=y-14.95,y+14.95
    profile=[[77,-10],[77,-4.65],[81.65,-4.65],[81.65,4.65],
             [77,4.65],[77,10],[84.5,10],[85,9.5],[85,-9.5],[84.5,-10]]
    block=drill(prism(profile,a,b,'y'),[(x,y+d) for x,d in corners(7.5,8)],2.5,79,86)
    return mesh(block),[mesh(prism(profile,l,r,'y')) for l,r in [(a-5,a),(b,b+5)]]

def rotate(m,angle):
    return o3d.geometry.TriangleMesh(m).rotate(
        o3d.geometry.get_rotation_matrix_from_xyz((0,0,angle)),center=(0,0,0))

def references():
    return load_rm65_wrist_and_d435_mm()+[('apple_80mm',make_apple_mesh(),make_mat((.84,.105,.085),.02,.34))]

STEEL=(.66,.73,.79)
DARK=(.14,.19,.25)
TEAL=(.04,.62,.56)
COLORS=[DARK,(.87,.9,.93),(.55,.66,.76),TEAL,(.13,.43,.73),(.16,.46,.72),(1,.45,.09),(1,.76,.06)]

def assembly(parts,delta=0,general=False):
    result=[]
    def add(n,m,c,metal=.08):
        result.append((n,m,make_mat(c,metal,.32 if metal>.4 else .46)))
    angle=math.pi/Z_TEETH+delta/PITCH_R
    for i,(n,p,c) in enumerate(zip(NAMES,parts,COLORS)):
        if i>=6 and i!=6+general: continue
        if i<4:
            add(n,rotate(p,angle) if i==3 else p,c)
        else:
            for s in SIGNS:
                add(n+('_L' if s>0 else '_R'),shift_mesh(p if s>0 else rotate(p,math.pi),(0,s*delta,0)),c)
    add('MGN9_150',rail(),STEEL,.85)
    for s in SIGNS:
        block,wipers=carriage(s*(M+delta))
        add(f'MGN9H_{s}',block,(.47,.55,.63),.78)
        for i,m in enumerate(wipers):
            add(f'wiper_{s}_{i}',m,(.035,.37,.29))
    add('685ZZ',mesh(drill(prism(C(0,0,5.5,64),68,73),[(0,0)],5,67,74)),STEEL,.8)
    motor=prism(R(-21.15,-21.15,21.15,21.15,3),22,50)
    add('NEMA17_42_28',mesh(drill(motor,corners(15.5,15.5),2.5,42,51)),DARK,.5)
    add('Emm42_V5.0',mesh(prism(R(-20.5,-20.5,20.5,20.5,2),10,22)),(.06,.4,.28))
    add('pilot',mesh(drill(prism(C(0,0,11,64),50,52),[(0,0)],5.2,49,53)),STEEL,.7)
    add('D_shaft',rotate(mesh(prism(d_shaft_hole_poly(0,0,5,2,96),50,73)),angle),STEEL,.8)
    return result

def verify(parts,installed,refs):
    camera=max(m.get_max_bound()[0] for n,m,_ in refs if n.startswith('d435'))
    def span(m):
        return abs(np.asarray(m.vertices)[:,0]).max()
    flange_x=span(parts[0])
    upper=max([span(parts[7])]+[span(m) for n,m,_ in installed if not n.startswith('01')])
    print(f'X +/-{upper:.2f}, flange +/-{flange_x:.2f}, D435 clearance {-flange_x-camera:.4f}')
    assert upper<=28.00001 and flange_x<=29.50001 and -flange_x-camera>=12.4-1e-5
    # The smallest perimeter is at the top. Check segments, not just bounds.
    rim=flange_section(1.2)
    edge=np.roll(rim,-1,axis=0)-rim
    for center in C(0,0,FLANGE_PCD/2,6):
        t=np.clip(((center-rim)*edge).sum(1)/(edge*edge).sum(1),0,1)
        assert np.linalg.norm(rim+t[:,None]*edge-center,axis=1).min()>=FLANGE_CBORE_D/2+1-1e-7
    assert np.allclose(refs[-1][1].get_axis_aligned_bounding_box().get_extent(),80)
    rack_mesh,bridge_mesh,apple,straight=parts[4:]
    blocks=[m for n,m,_ in installed if n.startswith(('MGN9H_1','wiper_1'))]
    lo=min(m.get_min_bound()[1] for m in blocks)
    hi=max(m.get_max_bound()[1] for m in blocks)
    assert np.isclose(hi-lo,39.9)
    v=np.asarray(rack_mesh.vertices)
    post=v[v[:,2]>85,:2]
    assert np.count_nonzero(np.isclose(rack_outline()[:,0],10.65))==32
    assert not rack_mesh.is_intersecting(bridge_mesh)
    assert all(not f.is_intersecting(bridge_mesh) for f in (apple,straight))
    # Conservative sphere clearance along X-extruded profiles.
    for model in (bridge_mesh,apple):
        yz=np.asarray(model.vertices)[:,1:]
        assert np.linalg.norm(yz-[0,TCP_Z],axis=1).min()>=40-1e-6
    assert not bridge_mesh.is_intersecting(refs[-1][1])
    assert not shift_mesh(apple,(0,.001,0)).is_intersecting(refs[-1][1])
    # Translation constraints are affine. Endpoint bounds cover the continuous
    # sweep, including the diagonal corner cuts. Opposite side is Z-rotated.
    for d,a,g in [(Y_DELTA_CLOSED,39,.4),(0,80,41.4),(Y_DELTA_OPEN,106,67.4)]:
        gap=2*(lo+d)
        end=75-hi-d
        bridge_gap=2*(bridge_mesh.get_min_bound()[1]+d)
        assert gap>=2 and end>=.5 and bridge_gap>=12
        moved=post+[0,d]
        margin=np.minimum(moved.min(0)-SLOT.min(0),SLOT.max(0)-moved.max(0))
        assert np.all(margin>=[1-1e-6,1.5-1e-6])
        # Include the swept post arcs in the slot clearance check.
        normals=np.roll(SLOT,-1,axis=0)-SLOT
        normals=np.c_[-normals[:,1],normals[:,0]]
        normals/=np.linalg.norm(normals,axis=1)[:,None]
        assert ((moved[:,None]-SLOT)*normals).sum(2).min()>=1-1e-6
        assert abs(v[:,1]+d).max()<71 and v[:,0].max()<24.6
        assert (v[:,0]+abs(v[:,1]+d)).max()<93.1 and v[:,0].min()>9.5
        assert np.isclose(2*(cup(TCP_Z)+d),a)
        assert np.isclose(2*(straight.get_min_bound()[1]+d),g) and g>0
        print(f'Y {M+d:g}: apple {a}, straight {g}, carriage gap {gap:.2f}, rail end {end:.2f}, bridge gap {bridge_gap:.2f}, slot {margin}')
        moving=shift_mesh(rack_mesh,(0,d,0))
        assert not any(moving.is_intersecting(fixed) for fixed in parts[1:3])
    # Both tooth profiles are constant across the entire engagement height.
    gear=md.CrossSection(_ensure_ccw(involute_gear_poly()))
    teeth=md.CrossSection(_ensure_ccw(rack_outline()))
    for d in np.linspace(Y_DELTA_CLOSED,Y_DELTA_OPEN,336):
        phase=math.degrees(math.pi/Z_TEETH+d/PITCH_R)
        assert (gear.rotate(phase)^teeth.translate((0,d))).is_empty(),d

    # Check the vertical tool paths, blind pilots and cross-bolt clearance.
    def check_bores(mesh,points,r,start,end,axis=2):
        scene=o3d.t.geometry.RaycastingScene()
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
        xy=np.vstack([C(*p,r,16) for p in points])
        rays=np.zeros((len(xy),6),np.float32)
        rays[:,:3]=np.roll(np.c_[xy,np.full(len(xy),start)],axis-2,axis=1)
        rays[:,axis+3]=np.sign(end-start)
        assert np.all(scene.cast_rays(o3d.core.Tensor(rays))['t_hit'].numpy()>abs(end-start))
    check_bores(bridge_mesh,BLOCK,1.52,105,83)
    check_bores(bridge_mesh,BLOCK,2.8,105,87.81)
    check_bores(parts[2],[(0,0)],3,67,74.59)
    check_bores(parts[2],RAIL,1.55,76,67)
    check_bores(parts[1],RAIL,1.2,69,56.1)
    for m in (apple,straight,bridge_mesh):
        check_bores(m,[(M,97.5)],2.03,-16,16,0)

def write_stls(parts):
    STL_DIR.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/'part.stl'
        for name,m in zip(NAMES,parts):
            m.compute_triangle_normals()
            assert o3d.io.write_triangle_mesh(str(path),m)
            check=o3d.io.read_triangle_mesh(str(path))
            check.remove_duplicated_vertices()
            assert check.is_watertight() and check.is_edge_manifold(False) and check.is_vertex_manifold(),name
            assert len(check.cluster_connected_triangles()[1])==1
            shutil.copyfile(path,STL_DIR/(name+'.stl'))
            print(name,'watertight, manifold',len(check.triangles))



def exploded(items):
    out=[]
    for n,m,c in items:
        x=y=z=0
        if n.startswith('01'): z=-25
        elif n.startswith(('04','05')): z=31
        elif n.startswith('03'): z=70
        elif n=='685ZZ': z=54
        elif n.startswith('MGN9_'): z=90
        elif n.startswith(('MGN9H','wiper')): z=110
        elif n.startswith('06'): z=138
        elif n.startswith('07'): z=164
        if n.startswith('05'): x=26 if n.endswith('L') else -26
        if n.startswith(('06','07','wiper','MGN9H')): y=16*np.sign(m.get_center()[1])
        out.append((n,shift_mesh(m,(x,y,z)),c))
    return out

def sheet(filename,title,views,h):
    w=1020
    rows=len(views)//2
    paper=Image.new('RGB',(2*w+72,126+rows*(h+120)), '#d7e1ea')
    draw=ImageDraw.Draw(paper)
    draw.rectangle((0,0,paper.width,102),fill='#132d43')
    draw.text((36,23),title,font=load_font(40,True),fill='white')
    draw.text((paper.width-36,51),'V3-A    /    RM65-6FB    +    MGN9',anchor='rm',font=load_font(26,True),fill='#6ddbc9')
    for i,(label,caption,items,eye,target,up) in enumerate(views):
        x=24+(i%2)*(w+24)
        y=126+(i//2)*(h+120)
        draw.rectangle((x,y,x+w-1,y+95),fill='white')
        draw.rectangle((x,y,x+9,y+95),fill='#079783')
        draw.text((x+28,y+8),label,font=load_font(31,True),fill='#17364d')
        draw.text((x+28,y+52),caption,font=load_font(22),fill='#436079')
        paper.paste(render_view(items,eye,target,up,w,h),(x,y+96))
    paper.save(OUT_DIR/filename)

def previews(parts,items,refs):
    up=(0,0,1)
    swap=[(n,shift_mesh(m,(0,74*np.sign(m.get_center()[1]),164)),c)
          for n,m,c in assembly(parts,general=True) if n.startswith('07b')]
    sheet('rm65_stepper_gripper_mgn9_assembly.png','双指快换夹爪   /   总成与分解',[
        ('01    苹果模式   ·   Ø80 mm','RM65 腕部与 D435   /   TCP 距法兰 128 mm   /   总行程 67 mm',
         items+refs,(-413,245,205),(-20,0,36),up),
        ('02    轴向分解   ·   30 颗螺钉','07a 橙色弧指   /   07b 金色直指   /   四面插座与无螺钉驱动榫',
         exploded(items)+swap,(525,-268,329),(0,0,149),up)],1170)
    top=[p for p in items if p[0].startswith(('02','04','05'))]
    close=[]
    for n,m,c in items:
        if n.startswith('06') and n.endswith('_L'):
            close.append((n,shift_mesh(m,(0,0,11)),c))
            flipped=o3d.geometry.TriangleMesh(m).rotate(
                o3d.geometry.get_rotation_matrix_from_xyz((math.pi,0,0)),center=(0,M,94.5))
            close.append(('underside',shift_mesh(flipped,(0,44,11)),c))
        if n.startswith('05') and n.endswith('_L'):
            close.append((n,shift_mesh(m,(-34,-4,0)),c))
    views=[]
    for label,caption,d,general in [
        ('01    弧指全开   /   106 mm','07a    R42.5 曲面   ·   轨端余量 0.55 mm',13,False),
        ('02    弧指全闭   /   39 mm','07a    在 Z = 128 测量   ·   滑块间隙 2.10 mm',-20.5,False),
        ('03    直指全闭   /   0.4 mm','07b    平行齿面   ·   90° 横向 V 槽',-20.5,True),
        ('04    直指全开   /   67.4 mm','07b    夹持面高 42 mm   ·   单侧移动 33.5 mm',13,True)]:
        views.append((label,caption,assembly(parts,d,general),(294,-8,110),(0,0,79),up))
    views.extend([
        ('05    桥板正反面   /   单栓快换','M4 六角止转槽   ·   封顶榫窝   ·   齿条一体榫',
         close,(-153,103,192),(0,45,88),up),
        ('06    传动俯视   /   双齿条','模数 1.5   ·   压力角 20°   ·   小齿轮与两根齿条各 16 齿',
         top,(0,0,275),(0,0,56),(1,0,0))])
    sheet('rm65_stepper_gripper_mgn9_details.png','极限位置   /   快换与传动',views,720)

def main():
    parts=prints()
    items=assembly(parts)
    refs=references()
    verify(parts,items,refs)
    write_stls(parts)
    (STL_DIR/"07_apple_finger_curved_x2.stl").unlink(missing_ok=True)

    previews(parts,items,refs)

if __name__=='__main__':
    main()

