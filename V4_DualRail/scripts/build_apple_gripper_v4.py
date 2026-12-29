"""RM65-6FB V4. Flange coordinates in millimetres."""
from __future__ import annotations

import hashlib
import itertools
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

BASE_X, BASE_Y = 28.5, 31.5
MOUNT_X, MOUNT_Y = 23.0, 26.0

MOD = 1.25
Z_TEETH = 14
ALPHA_DEG = 20.0
PITCH_R = MOD * Z_TEETH / 2.0        # 8.75 mm

GEARBOX_X, GEARBOX_Y = 2*BASE_X,132.
M_BLOCK = 32.
Z_BAY_TOP = 60.
TCP_Z, R_CUP = 138.5, 42.5
RACK_X_BACK = 20.5
M = M_BLOCK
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
    r = min(r, (x1 - x0) * 0.5, (y1 - y0) * 0.5)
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
Z_RAIL_0 = 78.5
Y_DELTA_CLOSED, Y_DELTA_OPEN = -20.6, 12.6

def corners(x,y):
    return [(s*x,t*y) for s in SIGNS for t in SIGNS]

MOUNTS=corners(MOUNT_X,MOUNT_Y)
ROWS=(-50,-30,-10,10,30,50)
RAIL_MOUNT_ROWS=(-50,50)
RAIL_X=16.0
RAIL=[(s*RAIL_X,y) for s in SIGNS for y in RAIL_MOUNT_ROWS]
CLAMPS=corners(23.0,61.3)
BLOCK=[(x,M+y) for x in (RAIL_X-7.5,RAIL_X+7.5) for y in (-5,5)]
SLOT=R(-4.9,10,4.9,55.2,1.8,33)
TENON=R(-4.1,31.6,4.1,41.6,1.2,33)
POCKET=R(-4.3,31.4,4.3,41.8,1.4,33)
CROSS=[(M,99.)]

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

def top_round(section,bottom,top,r,segments=16):
    levels=[(bottom,section(0))]
    for t in np.linspace(0,math.pi/2,segments+1):
        levels.append((top-r+r*math.sin(t),section(r*(1-math.cos(t)))))
    return loft(levels)

def fillet_poly(points,radii,inset=0):
    # Offset the tangent arcs about fixed centres for the profile.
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

def flange_section(d=0):
    x,y=BASE_X,BASE_Y
    return R(-x+d,-y+d,x-d,y-d,5.5-d,25)


def scallop():
    # R3 centre lies one radius inside the side and R4+R3 from the bolt.
    x,r,f=FLANGE_PCD/2,FLANGE_CBORE_D/2,3.
    dx=BASE_X-f-x
    a=math.acos(dx/(r+f))
    cy=(r+f)*math.sin(a)
    t=np.linspace(a-math.pi,0,49)
    flare=[BASE_X-f,cy]+f*np.c_[np.cos(t),np.sin(t)]
    # Circumscribe R4 with tangent facets to retain 0.50 clearance between vertices.
    step=(math.pi-a)/64
    t=a+(np.arange(64)+.5)*step
    arc=[x,0]+r/math.cos(step/2)*np.c_[np.cos(t),np.sin(t)]
    half=np.vstack((arc[::-1],flare,[BASE_X+1,cy]))
    return np.vstack((half[::-1]*[1,-1],half))


def flange():
    levels=[(1-math.cos(t),flange_section(1-math.sin(t))) for t in np.linspace(0,math.pi/2,17)]
    p=loft(levels+[(FLANGE_THICK,flange_section())])
    pts=[(FLANGE_PCD/2*math.cos(a),FLANGE_PCD/2*math.sin(a)) for a in np.arange(6)*math.pi/3]
    p=drill(p,[(0,0)],FLANGE_CENTER_D,-1,9)
    for x,y in MOUNTS:
        ring=C(x,y,3.8,96)
        p+=loft([(7.9,ring),(9.7,ring),(10,C(x,y,3.5,96))])
    p=drill(p,pts+MOUNTS,FLANGE_M4_D,-1,11)
    for sign in SIGNS:
        p-=prism(sign*scallop(),3.8,9)
    p=drill(p,[pts[i] for i in (1,2,4,5)],FLANGE_CBORE_D,3.8,9)
    return mesh(drill(p,MOUNTS,7.6,-1,4.2))

def deck(d):
    x,y=GEARBOX_X/2-d,GEARBOX_Y/2-d
    return R(-x,-y,x,y,5-d,33)

def chamfered(r,cut=4.5):
    a=r-cut
    return np.array([(r,a),(a,r),(-a,r),(-r,a),(-r,-a),(-a,-r),(a,-r),(r,-a)])

def housing():
    # R6 tangent arcs joined by their common tangent. Keep the plan corners
    # circular through the flare instead of collapsing them at the roof.
    flare_end=55.0
    angle=math.atan2(flare_end-BASE_Y-6,10)
    levels=[(8,BASE_Y)]
    for z,y,start,end in [(44,BASE_Y+6,0,angle),(54,flare_end,angle,math.pi/2)]:
        levels.extend((z+6*math.sin(t),y-6*math.cos(t)) for t in np.linspace(start,end,33))
    shell=loft((z,R(-BASE_X,-y,BASE_X,y,5.5,25)) for z,y in levels)
    # Keep |X| + |Y| = 39.5 at the four 45-degree motor corners.
    bay=np.array([[22,17.5],[16.5,23],[-16.5,23],[-22,17.5],
                  [-22,-17.5],[-16.5,-23],[16.5,-23],[22,-17.5]])
    shell-=prism(bay,7,61)
    shell-=prism(R(-15,-11,15,40,9,33),-32,32,'x')
    shell-=prism(R(-10,-12,60,12,0),-65,65,'y')
    return shell

CAVITY_X,CAVITY_Y=RACK_X_BACK+.35,56.
CAVITY=R(-CAVITY_X,-CAVITY_Y,CAVITY_X,CAVITY_Y,6.5,33)
PINS=corners(14,61.3)

TOP_R, BOTTOM_R = 1.4, 1.5

def gearbox_deck():
    # At the housing roof the R5.5 plan corners start at |Y| = 55 - 5.5.
    # Ease the side inset to zero there, keeping the motor walls flush.
    def section(d):
        a,b,c,e=np.split(deck(d),4)
        y=np.linspace(49.5,56.5,29)
        t=(y-49.5)/7
        side=np.c_[BASE_X-d*t*t*(3-2*t),y]
        right=np.vstack((side[::-1]*[1,-1],side))
        return np.vstack((a,right,b,c,-right,e))
    r=BOTTOM_R
    levels=[(60+r*(1-math.sin(t)),section(r*(1-math.cos(t))))
            for t in np.linspace(math.pi/2,0,17)]
    return loft(levels+[(65,section(0))])

def countersink(p,points,z,r):
    for x,y in points:
        p-=loft([(z-r+1.7,C(x,y,1.7,64)),(z,C(x,y,r,64))])
    return p

def body():
    p=drill(gearbox_deck(),PINS,5.50,63.6,66)
    p=drill(drill(p,CLAMPS,6,59,63),CLAMPS,3.4,63,66)
    p=drill(p,[(0,0)],22.6,59,66)
    motor=corners(15.5,15.5)
    p=drill(drill(p,motor,3.4,59,66),motor,6.4,62.2,66)
    p=countersink(p,motor,62.2,2.9)
    p+=housing()
    p=drill(drill(p,MOUNTS,8.05,7,10.2),MOUNTS,4.4,7,62)
    for x,y in MOUNTS:
        p-=prism(C(0,0,7.35/math.sqrt(3),6)[:,::-1]+[x,y],55.8,74)
    return mesh(p)

def cover():
    p=top_round(deck,65,Z_RAIL_0,TOP_R)-prism(CAVITY,64,73)
    for x,y in PINS:
        p+=prism(C(x,y,2.5,64),63.8,65)
    p=drill(p,CLAMPS,3.4,64,80)
    for x,y in CLAMPS:
        p-=prism(C(x,y,5.85/math.sqrt(3),6),68,80)
    for x,y in RAIL:
        hexagon=C(0,0,5.85/math.sqrt(3),6)[:,::-1]+[x,y]
        p-=prism(hexagon,64,75.7)
        p-=prism(R(x-1.7,y-1.9,x+1.7,y+1.9,1.7,33),72,80)
    p+=loft([(Z_RAIL_0,C(0,0,7.5,96)),(79.4,C(0,0,7.5,96)),(79.7,C(0,0,7.2,96))])
    p=drill(p,[(0,0)],11.15,72,78)
    p-=loft([(77,C(0,0,3.1,96)),(79.4,C(0,0,3.1,96)),(79.7,C(0,0,3.4,96))])
    for s in SIGNS:
        p-=prism(s*SLOT,72,80)
    return mesh(p)

def pinion(diameter=5.25,flat=2.15):
    p=prism(involute_gear_poly(),65.3,72.7)+prism(C(0,0,5,64),65.1,65.3)
    return mesh(p-prism(d_shaft_hole_poly(0,0,diameter,flat,96),65,73))

def rack_outline():
    root=PITCH_R+1.25*MOD
    tip=PITCH_R-MOD+.15
    def half(x):
        return PITCH/4-.11+(x-PITCH_R)*math.tan(math.radians(ALPHA_DEG))
    # Follow the R6.5 cavity corner at full opening.
    p=list(fillet_poly([[RACK_X_BACK,-25.5],[RACK_X_BACK,41.6],[10,41.6]],[0,6.15,0])[:-1])
    arm=R(-4.1,31.6,10,41.6,1.2,33)
    p.extend(arm[len(arm)//2:])
    p.append([root,31.6])
    for k in reversed(range(-6,8)):
        y=k*PITCH
        p.extend([[root,y+half(root)],[tip,y+half(tip)],
                  [tip,y-half(tip)],[root,y-half(root)]])
    return np.array(p+[[root,-25.5]])

def rack():
    return mesh(prism(rack_outline(),65.3,72.7)+prism(TENON,72.7,93.5))

def cross(y,d,a,b):
    return prism(C(y,99,d/2,64),a,b,'x')

def bridge():
    def rim(d):
        return R(-14.7+d,21.8+d,14.7-d,43.8-d,3-d,24)
    # Keep the hex pocket and countersink intersections manifold at STL precision.
    p=top_round(rim,88.5,103.5,1.5,18)
    t=np.linspace(0,math.pi/2,19)
    edge=np.c_[91.2+.6*np.sin(t),25.4+.6*np.cos(t)]
    profile=np.vstack(([[88.5,11],[88.5,26]],edge,[91.8,11]))
    p+=prism(profile,21.8,43.8,'y')
    p-=box(-11.7,24,11.7,40,95,104)
    p-=prism(POCKET,88,93.9)
    p=drill(p,BLOCK,3.4,88,95)
    p=countersink(p,BLOCK,91.8,2.9)
    p=drill(p,[(x,y) for x,y in BLOCK if x<RAIL_X],6.2,91.8,95)
    p-=cross(M,4.3,-16,16)
    p-=cross(M,7.4,13.7,16)
    # Keep a seam at the R1.5 tangent so float32 triangles cannot span the curved lip.
    nut=prism(C(M,99,7.35/math.sqrt(3),6),-16.5,-13.1,'x')
    upper,lower=nut.split_by_plane((0,0,1),102)
    p-=upper.as_original()
    p-=lower.as_original()
    return mesh(p)

ROOT=[(24.2,95.2),(39.8,95.2),(39.8,103.5)]

def cup(z):
    return 40-R_CUP+math.sqrt(R_CUP**2-(z-TCP_Z)**2)

def neck(y0,y1,end,d,slope=0.,bow=0.):
    # Hermite transition from the vertical root to the contact profile.
    z=np.linspace(103.5,end,int((end-103.5)*4)+1)[1:-1]
    t=(z-103.5)/(end-103.5)
    w=np.clip((z-103.5)/7.5,0,1)
    # The apple neck needs radial relief with zero endpoint slopes.
    relief=16*bow*t*t*(1-t)**2
    return np.c_[y0+relief+d*w*w*(3-2*w)+(y1-y0)*t*t*(3-2*t)+(end-103.5)*slope*t*t*(t-1),z]

def finger_profile(top,d):
    join=top-4
    taper=2.5/(158.5-116.5)
    def wall(z):
        return 8.5-taper*(z-116.5)
    slope=22/math.sqrt(R_CUP**2-22**2)
    z=np.linspace(116.5,join,141)
    back=np.c_[40-R_CUP+np.sqrt(R_CUP**2-(z-TCP_Z)**2)+wall(z)-d,z]
    # Shear a half ellipse by the two wall tangents. At each endpoint
    # d(cos a)/da vanishes, so dy/dz equals the respective wall slope.
    inner_slope=(TCP_Z-join)/math.sqrt(R_CUP**2-(join-TCP_Z)**2)
    a=np.linspace(0,math.pi,97)[1:-1]
    u=(1+np.cos(a))/2
    h=4*np.sin(a)
    cap=np.c_[cup(join)+u*wall(join)-d*np.cos(a)+h*(inner_slope-u*taper),join+h]
    # Tangent intersections circumscribe the cup, with a tangent at TCP.
    angles=np.r_[np.linspace(math.asin((join-TCP_Z)/R_CUP),0,91),
                 np.linspace(0,-math.asin(22/R_CUP),101)[1:]]
    mid=(angles[:-1]+angles[1:])/2
    radius=R_CUP/np.cos(np.diff(angles)/2)
    front=np.c_[40-R_CUP+radius*np.cos(mid),TCP_Z+radius*np.sin(mid)]
    return np.vstack((ROOT,neck(39.8,cup(116.5)+8.5,116.5,-d,slope-taper),back,
                      cap,
                      (cup(join)+d,join),front+[d,0],(cup(116.5)+d,116.5),
                      neck(24.2,cup(116.5),116.5,d,slope,bow=1.3)[::-1],(24.2,103.5)))

def straight_profile(top,d):
    # Carry the XZ arc through the full thickness. Only the spine recedes in Y.
    y=20.8
    a=np.linspace(0,math.pi/2,49)
    spine=np.c_[y+4-d+4*np.cos(a),top-4+4*np.sin(a)]
    return np.vstack((ROOT,neck(39.8,y+8,121.5,-d),(y+8-d,121.5),spine,
                      (y,top),(y,113.5),neck(24.2,y,113.5,0)[::-1],(24.2,103.5)))

def finger(profile,height,r):
    # Sample both circular corners by angle, including the side tangency.
    a=np.arcsin((5.5-r)/5.5)
    xs=np.r_[6.0+5.5*np.sin(np.linspace(0,a,33)[:-1]),
             11.5-r+r*np.sin(np.linspace(0,math.pi/2,41))]
    layers=[]
    for x in xs:
        drop=5.5-math.sqrt(max(0,5.5**2-(x-6.0)**2))
        d=r-math.sqrt(max(0,r*r-max(0,x-(11.5-r))**2))
        top=height-drop
        if profile is straight_profile:
            # Keep the full slice inside the arc after STL rounds X and Z to float32.
            limit=height-5.5+math.sqrt(max(0,5.5**2-(float(np.float32(x))-6.0)**2))
            if float(np.float32(top))>limit:
                top=float(np.nextafter(np.float32(top),np.float32(-np.inf)))
        section=profile(top,d)
        layers.append((x,section))
    layers.insert(0,(0.,layers[0][1]))
    shape=loft(layers).rotate((90,0,90))
    shape-=cross(M,4.3,-1,14)

    # Simplify before mirroring so both sides retain the same facets.
    half=mesh(shape.simplify(1e-8))
    x=np.asarray(half.vertices)[:,0]
    half.remove_triangles_by_mask((x[np.asarray(half.triangles)]==0).all(axis=1))
    half.remove_unreferenced_vertices()
    other=o3d.geometry.TriangleMesh(half)
    np.asarray(other.vertices)[:,0]*=-1
    np.asarray(other.triangles)[:]=np.asarray(half.triangles)[:,::-1]
    return (half+other).remove_duplicated_vertices()

NAMES=['1_rm65_flange_base',
       '2_motor_gearbox_body',
       '3_pinion_gear_m125_z14',
       '4_drive_rack_x2',
       '5_gearbox_dualrail_cover',
       '6_mgn9c_bridge_x2',
       '7_apple_finger_curved_x2',
       '8_general_finger_straight_x2']

def prints():
    return [flange(),body(),pinion(),rack(),cover(),bridge(),
            finger(finger_profile,162.5,1.6),finger(straight_profile,143.5,1.3)]

def make_mat(rgb, metallic=0.1, roughness=0.45, alpha=1.0):
    return dict(rgb=np.asarray(rgb, dtype=float), metallic=metallic, roughness=roughness, alpha=alpha)


def camera_axes(eye, target, up):
    eye = np.asarray(eye, dtype=float)
    target = np.asarray(target, dtype=float)
    up = np.asarray(up, dtype=float)
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, fwd)

    return fwd, right, cam_up


FOV = 34.0


def project_3d_to_2d(pt3, eye, target, up, fov, w, h):
    fwd, right, cam_up = camera_axes(eye, target, up)
    delta = np.subtract(pt3, eye)
    half_height = (delta @ fwd) * math.tan(math.radians(fov) / 2)
    # Match the inclusive linspace endpoints of the ray grid.
    return ((1 + (delta @ right) / (half_height * w / h)) * (w-1) / 2,
            (1 - (delta @ cam_up) / half_height) * (h-1) / 2)


def render_view(geoms, eye, target, up, width=900, height=720, bg=(0.94, 0.96, 0.98, 1.0), numbered=False, ortho_height=None):
    fwd, right, cam_up = camera_axes(eye, target, up)
    eye = np.asarray(eye, dtype=float)
    scene = o3d.t.geometry.RaycastingScene()
    mats = []
    for _, mesh, mat in geoms:
        tmesh = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
        gid = scene.add_triangles(tmesh)
        while len(mats) <= gid:
            mats.append(None)
        mats[gid] = mat

    fov = math.radians(FOV)
    aspect = width / height
    hh = math.tan(fov / 2.0)
    hw = hh * aspect

    u = np.linspace(-hw, hw, width, dtype=np.float32)
    v = np.linspace(hh, -hh, height, dtype=np.float32)
    uu, vv = np.meshgrid(u, v)
    dirs = (fwd[None, None, :] + uu[:, :, None] * right[None, None, :] + vv[:, :, None] * cam_up[None, None, :])
    dirs /= np.linalg.norm(dirs, axis=2, keepdims=True)
    orig = np.broadcast_to(eye.astype(np.float32), dirs.shape)
    if ortho_height is not None:
        orig=(eye+(uu[...,None]*right+vv[...,None]*cam_up)*(ortho_height/(2*hh))).astype(np.float32)
        dirs=np.broadcast_to(fwd,orig.shape)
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

    image = Image.fromarray(np.rint(img * 255.0).astype(np.uint8))
    if numbered:
        draw_callouts(image, geoms, gids, t_hit, dirs, eye, target, up)
    return image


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


def rail(x):
    p=box(x-4.5,-60,x+4.5,60,Z_RAIL_0,85)
    pts=[(x,y) for y in ROWS]
    return mesh(drill(drill(p,pts,3.4,78,86),pts,6,81.5,86))

def carriage(x,y):
    a,b=y-10.45,y+10.45
    profile=np.array([[80.5,-10],[80.5,-4.65],[85.15,-4.65],[85.15,4.65],
             [80.5,4.65],[80.5,10],[88,10],[88.5,9.5],[88.5,-9.5],[88,-10]])+[0,x]
    block=drill(prism(profile,a,b,'y'),[(x+i,y+j) for i,j in corners(7.5,5)],2.5,85.5,89)
    return mesh(block),[mesh(prism(profile,l,r,'y')) for l,r in [(a-4,a),(b,b+4)]]

def rotate(m,angle):
    return o3d.geometry.TriangleMesh(m).rotate(
        o3d.geometry.get_rotation_matrix_from_xyz((0,0,angle)),center=(0,0,0))

def references():
    return load_rm65_wrist_and_d435_mm()+[('apple_80mm',make_apple_mesh(),make_mat((.84,.105,.085),.02,.34))]

STEEL=(.66,.73,.79)
DARK=(.14,.19,.25)
TEAL=(.04,.62,.56)
COLORS=[DARK,(.87,.9,.93),TEAL,(.13,.43,.73),(.55,.66,.76),(.16,.46,.72),(1,.45,.09),(1,.76,.06)]

def assembly(parts,delta=0,general=False):
    result=[]
    def add(n,m,c,metal=.08):
        result.append((n,m,make_mat(c,metal,.32 if metal>.4 else .46)))
    angle=math.pi/Z_TEETH+delta/PITCH_R
    for i,(n,p,c) in enumerate(zip(NAMES,parts,COLORS)):
        if i>=6 and i!=6+general: continue
        if i in (0,1,2,4):
            add(n,rotate(p,angle) if i==2 else p,c)
        else:
            for s in SIGNS:
                add(n+('_L' if s>0 else '_R'),shift_mesh(p if s>0 else rotate(p,math.pi),(0,s*delta,0)),c)
    for s in SIGNS:
        add(f'MGN9_120_{s}',rail(s*RAIL_X),STEEL,.85)
        block,wipers=carriage(s*RAIL_X,s*(M+delta))
        add(f'MGN9C_{s}',block,(.47,.55,.63),.78)
        for i,m in enumerate(wipers):
            add(f'wiper_{s}_{i}',m,(.035,.37,.29))
    for name,part in check_fasteners(delta):
        add(name,part,STEEL,.8)
    # Tangent facets keep a true Ø5 bore clear at every D-shaft angle.
    bearing=prism(C(0,0,5.5,64),73,78)-prism(C(0,0,2.5/math.cos(math.pi/128),128),72,79)
    add('S685-2RS',mesh(bearing),STEEL,.8)
    z=Z_BAY_TOP
    rear=z-40
    motor=prism(chamfered(21.15),rear,z)
    add('NEMA17_42_40',mesh(drill(motor,corners(15.5,15.5),2.5,z-8,z+1)),DARK,.5)
    add('X42S_V2.0B',mesh(prism(chamfered(19.5),rear-10.5,rear)),(.06,.4,.28))
    add('X42S_X',mesh(box(19.5,-11.25,23.5,11.25,rear-9.5,rear-.5)),(.87,.055,.045))
    add('X42S_Y',mesh(box(-6.25,19.5,6.25,24,rear-9.5,rear-.5)),(.87,.055,.045))
    add('pilot',mesh(drill(prism(C(0,0,11,64),z,z+2),[(0,0)],5.2,z-1,z+3)),STEEL,.7)
    tip=z+22.5
    shaft=prism(C(0,0,2.5,128),z,tip)-box(2,-3,3,3,tip-18,tip+1)
    add('D_shaft',rotate(mesh(shaft),angle),STEEL,.8)
    for i,(x,y) in enumerate(MOUNTS):
        rod=prism(C(x,y,2,64),4.2,59.2)+prism(C(x,y,3.5,64),.2,4.2)
        rod-=prism(C(x,y,3/math.sqrt(3),6),0,2.2)
        nut=prism(C(0,0,7/math.sqrt(3),6)[:,::-1]+[x,y],55.8,59.0)
        add(f'M4x55_{i}',mesh(rod),STEEL,.8)
        add(f'M4_nut_{i}',mesh(drill(nut,[(x,y)],4.1,55,60)),STEEL,.8)
    for i,(x,y) in enumerate(CLAMPS):
        bolt=prism(C(x,y,1.5,64),63,71)+prism(C(x,y,2.75,64),60,63)
        bolt-=prism(C(x,y,2.5/math.sqrt(3),6),59,61.5)
        nut=prism(C(x,y,5.5/math.sqrt(3),6),68,70.4)
        add(f'lid_bolt_{i}',mesh(bolt),STEEL,.8)
        add(f'lid_nut_{i}',mesh(drill(nut,[(x,y)],3.1,67,71)),STEEL,.8)
    return result

def solid(m):
    p=md.Manifold(md.Mesh64(np.asarray(m.vertices).copy(),np.asarray(m.triangles,dtype=np.uint64)))
    assert p.status()==md.Error.NoError
    return p

def overlaps(a,b):
    result=solid(a)^solid(b)
    assert result.status()==md.Error.NoError
    return result.volume()>1e-8

def check_fasteners(delta):
    # Model tapped engagement at the
    # pilot diameter, with full shank diameter through clearance holes.
    def flat(x,y,z,tap):
        p=loft([(z-1.3,C(x,y,1.5,64)),(z,C(x,y,2.8,64))])
        p+=prism(C(x,y,1.5,64),tap,z-1.3)
        p+=prism(C(x,y,1.25,64),z-6,tap)
        # Simplified PH1 recess, two perpendicular slots.
        p-=box(x-1.6,y-.35,x+1.6,y+.35,z-1.2,z+1)
        return p-box(x-.35,y-1.6,x+.35,y+1.6,z-1.2,z+1)
    for i,(x,y) in enumerate(corners(15.5,15.5)):
        yield f'motor_bolt_{i}',mesh(flat(x,y,62.2,60))
    for label,points,z,length,d in [
            ('flange',C(0,0,FLANGE_PCD/2,6),3.8,10,4),
            ('rail',RAIL,81.5,8,3)]:
        r,h=(2.75,3) if d==3 else (3.5,4)
        for i,(x,y) in enumerate(points):
            p=prism(C(x,y,r,64),z,z+h)+prism(C(x,y,d/2,64),z-length,z)
            p-=prism(C(x,y,(2.5 if d==3 else 3)/math.sqrt(3),6),z+h/2,z+h+1)
            yield f'{label}_bolt_{i}',mesh(p)
    for i,(x,y) in enumerate(RAIL):
        nut=prism(C(0,0,5.5/math.sqrt(3),6)[:,::-1]+[x,y],73.3,75.7)
        yield f'rail_nut_{i}',mesh(drill(nut,[(x,y)],3.1,73,76))
    moving=[]
    for i,(x,y) in enumerate(BLOCK):
        moving.append((f'bridge_bolt_{i}',flat(x,y,91.8,88.5)))
    bolt=cross(M,4,-16.3,13.7)+cross(M,7,13.7,17.7)
    bolt-=prism(C(M,99,3/math.sqrt(3),6),15.7,18,'x')
    nut=prism(C(M,99,7/math.sqrt(3),6),-16.3,-13.1,'x')-cross(M,4.1,-17,-13)
    moving.extend([('cross_bolt',bolt),('cross_nut',nut)])
    for sign in SIGNS:
        for label,part in moving:
            p=part.translate((0,delta,0))
            yield f'{label}_{sign}',mesh(p if sign>0 else p.rotate((0,0,180)))

def verify(parts,installed,refs):
    camera=max(m.get_max_bound()[0] for n,m,_ in refs if n.startswith('d435'))
    def span(m):
        return abs(np.asarray(m.vertices)[:,0]).max()
    flange_x=span(parts[0])
    upper=max([span(parts[7])]+[span(m) for n,m,_ in installed if not n.startswith('1_')])
    print(f'X +/-{upper:.2f}, flange +/-{flange_x:.2f}, D435 clearance flange {-flange_x-camera:.4f}, deck {-upper-camera:.4f}')
    assert (GEARBOX_X,GEARBOX_Y,RAIL_X,TCP_Z)==(57,132,16.,138.5)
    for i in (1,4):
        assert np.allclose([parts[i].get_min_bound()[0],parts[i].get_max_bound()[0]],[-28.5,28.5])
    assert upper==28.5 and -upper-camera>=13.4-1e-5
    assert flange_x==28.5 and np.isclose(-flange_x-camera,13.4,atol=1e-5,rtol=0)
    assert np.array_equal(parts[0].get_min_bound()[:2],[-28.5,-31.5])
    assert np.array_equal(parts[0].get_max_bound()[:2],[28.5,31.5])
    assert MOUNTS==corners(23,26) and BASE_X-MOUNT_X==BASE_Y-MOUNT_Y==5.5
    rim=flange_section()
    edge=np.roll(rim,-1,axis=0)-rim
    for center in C(0,0,FLANGE_PCD/2,6)[[1,2,4,5]]:
        t=np.clip(((center-rim)*edge).sum(1)/(edge*edge).sum(1),0,1)
        assert np.linalg.norm(rim+t[:,None]*edge-center,axis=1).min()>=FLANGE_CBORE_D/2+1-1e-7
    seat=md.CrossSection(rim)
    base=np.asarray(parts[1].vertices)
    foot=base[base[:,2]==8,:2]
    assert np.allclose(np.ptp(foot,axis=0),[57,63])
    assert (md.CrossSection.hull_points(foot)-seat).is_empty()
    assert not overlaps(parts[1],mesh(prism(chamfered(21.65,4.5+.5*(2-math.sqrt(2))),8,Z_BAY_TOP)))
    for portal in (box(-32,-15,32,15,8,31),box(-12,-65,12,65,8,60)):
        assert not overlaps(parts[1],mesh(portal))
    hardware={n:m for n,m,_ in installed}
    drive=['NEMA17_42_40','X42S_V2.0B','X42S_X','X42S_Y','pilot','D_shaft']
    for n in drive:
        for i in (0,1):
            assert not overlaps(parts[i],hardware[n]),(n,NAMES[i])
    gap=min(hardware[n].get_min_bound()[2] for n in drive)-FLANGE_THICK
    tip=hardware['D_shaft'].get_max_bound()[2]
    bearing=hardware['S685-2RS']
    engagement=min(tip,bearing.get_max_bound()[2])-bearing.get_min_bound()[2]
    cap=parts[4].get_max_bound()[2]
    rail_gap=hardware['MGN9_120_1'].get_max_bound()[2]-tip
    assert np.allclose([bearing.get_min_bound()[2],bearing.get_max_bound()[2]],[73,78])
    assert np.isclose(bearing.get_min_bound()[2]-parts[2].get_max_bound()[2],.3)
    assert np.allclose([gap,engagement,tip,tip-cap,tip-Z_RAIL_0,rail_gap,
                        min(z for x,y,z in np.asarray(parts[5].vertices) if x>6)-tip],[1.5,5,82.5,2.8,4,2.5,6])
    assert not overlaps(parts[0],parts[1])
    print(f'Motor + plugs clear: bottom {gap:g}, bearing {engagement:g}, rail above shaft {rail_gap:g}, TCP {TCP_Z:g}')
    assert np.allclose(refs[-1][1].get_axis_aligned_bounding_box().get_extent(),80)
    rack_mesh,cover_mesh,bridge_mesh,apple,straight=parts[3:]
    blocks=[m for n,m,_ in installed if n.startswith(('MGN9C_1','wiper_1'))]
    lo=min(m.get_min_bound()[1] for m in blocks)
    hi=max(m.get_max_bound()[1] for m in blocks)
    assert np.isclose(hi-lo,28.9)
    v=np.asarray(rack_mesh.vertices)
    assert np.allclose([lo,hi],[17.55,46.45])
    assert np.allclose(parts[1].get_axis_aligned_bounding_box().get_extent()[:2],[57,132])
    assert ROWS==(-50,-30,-10,10,30,50)
    for sign in SIGNS:
        track=hardware[f'MGN9_120_{sign}']
        assert np.allclose([track.get_min_bound()[1],track.get_max_bound()[1]],[-60,60])
    for part,bounds in zip(parts,[(0,10),(8,65),(65.1,72.7),(65.3,93.5),
                                  (63.8,79.7),(88.5,103.5),(95.2,162.5),(95.2,143.5)]):
        assert np.allclose([part.get_min_bound()[2],part.get_max_bound()[2]],bounds)
    assert np.allclose(cover_mesh.get_max_bound(),[28.5,66,79.7])
    assert np.allclose(cover_mesh.get_min_bound(),[-28.5,-66,63.8])
    for f in (apple,straight):
        assert np.allclose([f.get_min_bound()[0],f.get_max_bound()[0]],[-11.5,11.5])
    vertices=np.asarray(straight.vertices)
    # The XZ envelope is convex, so bounding the vertices bounds every triangle.
    for points in (vertices,vertices.astype(np.float32).astype(float)):
        dx=np.maximum(abs(points[:,0])-6.0,0)
        top=138+np.sqrt(np.maximum(0,5.5**2-dx**2))
        assert np.all(points[:,2]<=top+1e-12)
    triangles=vertices[np.asarray(straight.triangles)]
    face=triangles[np.all(abs(triangles[:,:,1]-20.8)<1e-6,axis=1)]
    assert np.allclose([face.min((0,1)),face.max((0,1))],[[-11.5,20.8,113.5],[11.5,20.8,143.5]])
    area=np.cross(face[:,1]-face[:,0],face[:,2]-face[:,0])[:,1].sum()/2
    expected=23.0*30-2*5.5**2*(1-math.pi/4)
    # The mesh approximates the two quarter circles with inscribed chords.
    assert np.isclose(area,-expected,atol=.005,rtol=0)
    print(f'Flat jaw 23.0 x 30, R5.5 at Y=20.8: {-area:.4f} mm^2, base and waist 57 x 63')
    assert CLAMPS==corners(23.0,61.3)
    assert all(abs(x)==MOUNT_X for x,y in CLAMPS)
    assert np.isclose(GEARBOX_Y/2-max(y for x,y in CLAMPS)-3,1.7)
    for x,y in CLAMPS:
        assert (md.CrossSection(C(x,y,2.6,96))^md.CrossSection(CAVITY)).is_empty()
        assert (md.CrossSection(C(x,y,4.7,96))-md.CrossSection(deck(0))).is_empty()
    assert np.allclose([SLOT.min(0),SLOT.max(0)],[[-4.9,10],[4.9,55.2]])
    assert PINS==corners(14,61.3) and len(RAIL)==4
    assert np.count_nonzero(np.isclose(rack_outline()[:,0],7.65))==28
    # Screen vertices before checking the full triangle surfaces.
    for model in (bridge_mesh,apple):
        yz=np.asarray(model.vertices)[:,1:]
        assert np.linalg.norm(yz-[0,TCP_Z],axis=1).min()>=40-1e-6
    assert not overlaps(bridge_mesh,refs[-1][1])
    assert not overlaps(apple,refs[-1][1])
    bv=np.asarray(bridge_mesh.vertices)
    block_x=min(m.get_min_bound()[0] for m in blocks)
    assert np.isclose(2*block_x,12) and block_x-SLOT[:,0].max()>=1-1e-7
    assert np.allclose([bv.min(0),bv.max(0)],[[-14.7,21.8,88.5],[26,43.8,103.5]])
    assert np.isclose(2*(bv[:,1].min()+Y_DELTA_CLOSED),2.4)
    # Convex half planes include rounded corners. Linear translations attain
    # their worst clearance at a travel endpoint.
    def margin(poly,points):
        edges=np.roll(poly,-1,axis=0)-poly
        normals=np.c_[-edges[:,1],edges[:,0]]
        normals/=np.linalg.norm(normals,axis=1)[:,None]
        return ((points[:,None]-poly)*normals).sum(2).min()
    assert margin(POCKET,TENON)>.199
    assert np.isclose(md.CrossSection(TENON).area(),80.76,atol=.01)
    # Clip before the right fillets. The three faces and both left arcs
    # must form a single constant section across the Z=72.7 joint.
    clip=box(-10,25,2,50,60,100)
    left=solid(rack_mesh)^clip
    expected=R(-4.1,31.6,4.1,41.6,1.2,33)
    target=prism(expected,65.3,93.5)^clip
    assert (left-target).volume()+(target-left).volume()<1e-7
    vertices=np.asarray(rack_mesh.vertices)
    arc=expected[expected[:,0]<0][::-1]
    for z in (65.3,93.5):
        pts=vertices[np.isclose(vertices[:,2],z)&(vertices[:,0]<0),:2]
        assert np.allclose(pts[pts[:,1].argsort()],arc,rtol=0,atol=1e-8)
    assert (prism(TENON,72.7,93.5)-solid(rack_mesh)).volume()<1e-7
    assert np.isclose(Y_DELTA_OPEN-Y_DELTA_CLOSED,33.2)
    assert TOP_R>=1.3 and BOTTOM_R>=1.4
    # Minimum flat land over every hex edge and the full circular bore.
    top_land=min(margin(deck(TOP_R),C(x,y,5.85/math.sqrt(3),6)) for x,y in CLAMPS)
    bottom_land=margin(deck(BOTTOM_R),np.array(CLAMPS))-3
    assert top_land>.15 and bottom_land>0
    print(f'Tenon 8.2 x 10, R{TOP_R}/{BOTTOM_R} flat lands {top_land:.3f}/{bottom_land:.3f}')
    gap=CAVITY[:,0].max()-v[:,0].max()
    assert np.isclose(gap,.35) and np.isclose(BASE_X-CAVITY_X,7.65)
    assert np.isclose(RACK_X_BACK-(PITCH_R+1.25*MOD),10.1875)
    rim=bv[:,0].max()-max(x for x,y in BLOCK)-1.7
    wing=solid(bridge_mesh)^box(16,20,30,50,88,105)
    assert np.allclose(wing.bounding_box(),[16,21.8,88.5,26,43.8,91.8])
    edge=bv[(bv[:,0]>25.4-1e-6) & (bv[:,2]>=91.2-1e-6)]
    assert np.allclose(np.linalg.norm(edge[:,[0,2]]-[25.4,91.2],axis=1),.6,atol=.00058)
    assert np.isclose(rim,.8)
    print(f'Rack gap {gap:.3f}, bridge rim {rim:.3f}, R0.6 outer edge')
    for d,a,g in [(Y_DELTA_CLOSED,38.8,.4),(0,80,41.6),(Y_DELTA_OPEN,105.2,66.8)]:
        end=60-hi-d
        bridge_gap=2*(bv[:,1].min()+d)
        assert bv[:,1].max()+d<=60 and end>=.95-1e-7 and bridge_gap>=2.4-1e-6
        slot=margin(SLOT,TENON+[0,d])
        assert slot>=.799 and margin(CAVITY,rack_outline()+[0,d])>0
        assert np.isclose(2*(cup(TCP_Z)+d),a)
        assert np.isclose(2*(straight.get_min_bound()[1]+d),g) and g>0
        print(f'Y {M+d:g}: apple {a}, straight {g}, carriage X gap {2*block_x:.2f}, rail end {end:.2f}, deck gap {bridge_gap:.2f}, slot {slot:.3f}, cavity {margin(CAVITY,rack_outline()+[0,d]):.3f}')
        # Check every pair with overlapping bounding boxes, including
        # purchased hardware. The two finger sets are mutually exclusive.
        items=assembly(parts,d)
        for prefix,count,limits in [('motor_bolt_',4,[56.2,62.2]),('bridge_bolt_',8,[85.8,91.8]),
                                    ('rail_bolt_',4,[73.5,84.5]),('cross_bolt_',2,[95.5,102.5])]:
            group=[m for n,m,_ in items if n.startswith(prefix)]
            assert len(group)==count
            assert all(np.allclose([m.get_min_bound()[2],m.get_max_bound()[2]],limits) for m in group)
        assert sum('_bolt_' in n or n.startswith('M4x55_') for n,_,_ in items)==32
        assert sum('_nut_' in n for n,_,_ in items)==14
        items.extend(p for p in assembly(parts,d,True) if p[0].startswith('8_'))
        for (n,m,_),(other,f,_) in itertools.combinations(items,2):
            if n.startswith('7_') and other.startswith('8_'):
                continue
            if (m.get_min_bound()>=f.get_max_bound()-1e-7).any() or (f.get_min_bound()>=m.get_max_bound()-1e-7).any():
                continue
            assert not overlaps(m,f),(d,n,other)
    # Spherical fruit applies at nominal grip and larger openings only.
    scene=o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(bridge_mesh))
    clear=scene.compute_distance(o3d.core.Tensor([[0.,0.,TCP_Z]],dtype=o3d.core.Dtype.Float32)).item()-40
    assert clear>=1.2,clear
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(apple))
    distance=scene.compute_distance(o3d.core.Tensor([[0.,0.,TCP_Z]],dtype=o3d.core.Dtype.Float32)).item()
    assert abs(distance-40)<.00001,distance
    # Flat of the captured nut faces the drive slot. Use the circumscribed
    # circle for the conservative central bearing separation.
    slot_wall=RAIL_X-SLOT[:,0].max()-5.85/2
    bearing_wall=min(math.hypot(x,y) for x,y in RAIL)-5.85/math.sqrt(3)-11.15/2
    assert min(abs(x) for x,y in CLAMPS)-3-SLOT[:,0].max()>=1.5
    assert np.isclose(slot_wall,8.175) and bearing_wall>=2
    print(f'Fruit to bridge {clear:.6f}, nut walls {slot_wall:.2f} / {bearing_wall:.2f}')
    # Sweep the complete rack and tenon vertically into the inverted cover.
    lid=solid(cover_mesh)
    for d in (Y_DELTA_CLOSED,0,Y_DELTA_OPEN):
        for sign in SIGNS:
            offset=[0,sign*d]
            feed=prism(sign*rack_outline()+offset,35,72.7)+prism(sign*TENON+offset,35,93.5)
            assert (lid^feed).volume()<1e-8
    print('Inverted lid: solid rack and tenon insertion clear')
    # Both tooth profiles are constant across the entire engagement height.
    gear=md.CrossSection(_ensure_ccw(involute_gear_poly()))
    teeth=md.CrossSection(_ensure_ccw(rack_outline()))
    for d in np.linspace(Y_DELTA_CLOSED,Y_DELTA_OPEN,336):
        # Count distinct rack tips inside the addendum circle, not load sharing.
        tips=np.arange(-6,8)*PITCH+d
        assert np.count_nonzero(np.hypot(7.65,tips)<9.88)>=2
        phase=math.degrees(math.pi/Z_TEETH+d/PITCH_R)
        pin=gear.rotate(phase)
        bar=teeth.translate((0,d))
        assert (bar^bar.rotate(180)).is_empty(),d
        for side in (bar,bar.rotate(180)):
            assert (pin^side).is_empty(),d
            assert not (pin^side.offset(.25)).is_empty(),d
    outline=rack_outline()
    arm_gap=outline[outline[:,0]<7,1].min()+Y_DELTA_CLOSED-np.linalg.norm(involute_gear_poly(),axis=1).max()
    assert arm_gap>=.7
    print(f'Closed arm to pinion {arm_gap:.3f}')
    print('336 positions: both racks engaged without tooth overlap')

    # Check the vertical tool paths, blind pilots and cross-bolt clearance.
    def check_bores(mesh,points,r,start,end,axis=2):
        scene=o3d.t.geometry.RaycastingScene()
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
        xy=np.vstack([points]+[C(*p,r,32) for p in points])
        rays=np.zeros((len(xy),6),np.float32)
        rays[:,:3]=np.roll(np.c_[xy,np.full(len(xy),start)],axis-2,axis=1)
        rays[:,axis+3]=np.sign(end-start)
        assert np.all(scene.cast_rays(o3d.core.Tensor(rays))['t_hit'].numpy()>abs(end-start))
    pcd=C(0,0,FLANGE_PCD/2,6).tolist()
    # After fastening the flange, feed the tie rods past the installed wrist.
    # Circumscribe the head, including the space between the radial test rays.
    feeds=[mesh(prism(C(x,y,3.5/math.cos(math.pi/96),96),-60,0)) for x,y in MOUNTS]
    assert all(any(n.startswith(prefix) for n,_,_ in refs) for prefix in ('rm65_wrist_', 'd435_'))
    for name,ref,_ in refs:
        if name.startswith(('rm65_wrist_', 'd435_')):
            check_bores(ref,MOUNTS,3.5,0,-60)
            assert not any(ref.is_intersecting(feed) for feed in feeds),name
    check_bores(parts[0],pcd+MOUNTS,2.19,-1,11)
    check_bores(parts[0],pcd,3.99,9,3.81)
    check_bores(parts[0],MOUNTS,3.79,-1,4.19)
    check_bores(parts[1],MOUNTS,4.015,7,10.19)
    check_bores(parts[1],MOUNTS,2.19,7,65)
    def hit(part,rays):
        scene=o3d.t.geometry.RaycastingScene()
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part))
        return scene.cast_rays(o3d.core.Tensor(np.float32(rays)))['t_hit'].numpy()

    ceiling,deck_bottom=70+hit(cover_mesh,[[x,0,70,0,0,1] for x in (4,6)])
    top,chamfer,bevel=81-hit(cover_mesh,[[x,0,81,0,0,-1] for x in (4,3.1,7.35)])
    assert np.allclose([ceiling,deck_bottom,top,chamfer,bevel],[78,73,79.7,79.4,79.55])
    assert np.allclose([top-ceiling,chamfer-ceiling],[1.7,1.4])
    seat,bore,entry=hit(cover_mesh,[[0,0,z,1,0,0] for z in (76,79,79.55)])
    assert np.allclose([seat,bore,entry],[5.575,3.1,3.25])
    radius=9-hit(cover_mesh,[[9,0,79,-1,0,0]])[0]
    assert np.allclose([radius,hardware['MGN9_120_1'].get_min_bound()[0]-radius,
                        SLOT[:,1].min()-radius,hardware['MGN9C_1'].get_min_bound()[2]-cap],[7.5,4,2.5,.8])

    # Start just inside each face to avoid counting the source triangle.
    cover_mesh.compute_triangle_normals()
    centers=np.asarray(cover_mesh.vertices)[np.asarray(cover_mesh.triangles)].mean(axis=1)
    inward=-np.asarray(cover_mesh.triangle_normals)
    eps=1e-4
    walls=eps+hit(cover_mesh,np.c_[centers+eps*inward,inward])
    thin=np.count_nonzero(walls<1.1)
    print(f'Cover: {len(walls)} face rays, minimum {walls.min():.4f} mm, {thin} below 1.1 mm')
    assert np.isfinite(walls).all() and thin==0 and walls.min()>=1.4-1e-5

    # Probe both ends and both long edges of the finished meshes.
    for part,r,z,direction in [(cover_mesh,TOP_R,78.5,1),(parts[1],BOTTOM_R,60,-1)]:
        rays=[]
        for t in np.linspace(0,math.pi/2,17)[1:-1]:
            inset=r*(1-math.cos(t))
            h=z-direction*r*(1-math.sin(t))
            for sign in SIGNS:
                rays.append([0,sign*(67-inset),h,0,-sign,0])
                for y in (-58,58):
                    rays.append([sign*(29.5-inset),y,h,-sign,0,0])
        assert np.allclose(hit(part,rays),1,atol=.0001)
    for sign in SIGNS:
        # Check the entire flat lintel.
        rays=[[x,sign*y,8,0,0,1] for x in (-11.99,-5,0,6.25,11.99) for y in (24,34,59)]
        assert np.allclose(hit(parts[1],rays),52)
        for x,y,w,top in [(28*sign,0,11.25,40),(0,30*sign,6.25,60)]:
            heights=8+hit(parts[1],[[x+(u if y else 0),y+(u if x else 0),8,0,0,1] for u in (-w,0,w)])
            assert np.isclose(heights[1],top) and min(heights)-19.5>=15,heights
            print(f'Portal ({x},{y}) ceiling {top}, plug margin {min(heights)-19.5:.3f}')
    plate=solid(parts[0])
    for sign in SIGNS:
        x=sign*24.5
        # Full bearing annulus, excluding only the through hole.
        support=prism(C(x,0,3.5/math.cos(math.pi/128),128),1,3.8)
        support=drill(support,[(x,0)],4.4,0,4)
        assert (support-plate).volume()<1e-7
        assert np.allclose(hit(parts[0],[[x,0,z,sign,0,0] for z in (1.1,3.79)]),2.2)
        assert np.allclose(hit(parts[0],[[32*sign,0,z,-sign,0,0] for z in (.5,1,3.79,3.81,7.99)]),
                           [4.5-math.sqrt(.75),3.5,3.5,11.5,11.5],atol=.002)
        assert BASE_X-abs(x)-3.5==.5 and np.isclose(BASE_X-abs(x)-2.2,1.8)
        # Minimum distance to every edge of the extruded pocket, including chords.
        for poly in plate.slice(6).to_polygons():
            e=np.roll(poly,-1,axis=0)-poly
            t=np.clip(((np.array([x,0])-poly)*e).sum(1)/(e*e).sum(1),0,1)
            assert np.linalg.norm(poly+t[:,None]*e-[x,0],axis=1).min()>=4-1e-6
    print('Side pockets: 1.80 wall, Z3.80 seat, D7 head clearance >=0.50')
    assert np.isinf(hit(cover_mesh,[[0,0,72,0,0,1]])[0])
    assert np.isinf(hit(parts[1],[[x,y,7,0,0,1] for x,y in MOUNTS])).all()
    assert np.allclose(hit(parts[0],[[x+3,y,-1,0,0,1] for x,y in MOUNTS]),5.2)
    for i,(x,y) in enumerate(MOUNTS):
        web=min(math.hypot(x-a,y-b) for a,b in pcd)-4-3.8
        assert web>=3.96 and np.isclose(BASE_Y-abs(y)-3.8,1.7)
        for n in drive:
            m=hardware[n]
            dist=np.maximum(0,np.maximum(m.get_min_bound()[:2]-[x,y],[x,y]-m.get_max_bound()[:2]))
            assert np.linalg.norm(dist)-4.025>=1
        pocket=C(0,0,7.35/math.sqrt(3),6)[:,::-1]+[x,y]
        nut_outer_wall=BASE_X-abs(pocket[:,0]).max()
        assert nut_outer_wall>=1.8 and (abs(pocket).sum(1).min()-39.5)/math.sqrt(2)>2.5
        # The straight cavity leaves the inner edge open, clear of the rack.
        lip=prism(pocket,65,65.15)-prism(CAVITY,64,66)
        assert (lip-solid(cover_mesh)).volume()<1e-7
        strip=box(26.675,y-4.25,BASE_X,y+4.25,55.8,65)
        if x<0:
            strip=strip.mirror((1,0,0))
        assert (strip-solid(parts[1])).volume()<1e-7
        # Check the full 1 mm wall, including corners next to the chamfered bay.
        bore=md.CrossSection(_ensure_ccw(pocket))
        wall=(bore.offset(1.001,md.JoinType.Round,2,96)-bore).extrude(9.2).translate((0,0,55.8))
        assert (wall-solid(parts[1])).volume()<1e-7
        assert not overlaps(parts[1],mesh(prism(pocket,55.8,74)))
        assert np.isclose(hit(parts[1],[[x+3,y,74,0,0,-1]])[0],18.2)
        rod,nut=hardware[f'M4x55_{i}'],hardware[f'M4_nut_{i}']
        end=rod.get_max_bound()[2]
        assert np.allclose([rod.get_min_bound()[2],end,nut.get_min_bound()[2],nut.get_max_bound()[2]],[.2,59.2,55.8,59.0])
        assert np.allclose([65-end,rack_mesh.get_min_bound()[2]-end],[5.8,6.1])
    print(f'4 M4x55 paths clear, PCD web {web:.3f}, outer wall {nut_outer_wall:.2f}, tip Z {end}')
    check_bores(parts[1],corners(15.5,15.5),1.69,59,74)
    check_bores(parts[1],corners(15.5,15.5),3.19,74,62.21)
    for part,points,z,r in [(parts[1],corners(15.5,15.5),62.2,2.9),(bridge_mesh,BLOCK,91.8,2.9)]:
        for radius in (1.8,2.5,2.85):
            seats=110-hit(part,[[x-radius,y,110,0,0,-1] for x,y in points])
            assert np.allclose(seats,z-r+radius)
    assert np.allclose(85-hit(cover_mesh,[[x+2,y,85,0,0,-1] for x,y in CLAMPS]),68)
    assert np.allclose(hit(parts[1],[[x+2,y,0,0,0,1] for x,y in CLAMPS]),63)
    for i,(x,y) in enumerate(CLAMPS):
        bolt,nut=hardware[f'lid_bolt_{i}'],hardware[f'lid_nut_{i}']
        assert np.allclose([bolt.get_min_bound()[2],bolt.get_max_bound()[2],
                            nut.get_min_bound()[2],nut.get_max_bound()[2]],[60,71,68,70.4])
        assert nut.get_max_bound()[2]<=bolt.get_max_bound()[2]<=Z_RAIL_0-.5
        feed=mesh(prism(C(x,y,4,96),-20,60))
        assert not overlaps(parts[1],feed)
        assert not any(ref.is_intersecting(feed) for n,ref,_ in refs if n.startswith(('rm65_', 'd435_')))
    check_bores(bridge_mesh,BLOCK,1.69,150,88)
    check_bores(bridge_mesh,BLOCK,2.95,150,91.81)
    bottoms=90-hit(hardware['MGN9C_1'],[[x,y,90,0,0,-1] for x,y in BLOCK])
    assert np.allclose(85.8-bottoms,.3,atol=1e-5)
    assert np.allclose(hit(bridge_mesh,[[0,M,125,0,0,-1],[0,M,80,0,0,1]]),[30,13.9])
    assert np.allclose(hit(cover_mesh,[[x,y,80,0,0,-1] for x in (-16,16) for y in ROWS[1:-1]]),1.5)
    for x in (-16,16):
        assert not overlaps(cover_mesh,mesh(box(x-4.6,-60,x+4.6,60,78.5,80)))
    print('M3x6: motor engagement 3.8, bridge engagement 2.7, bottom gap 0.3')
    check_bores(cover_mesh,[(0,0)],3,72,83.59)
    check_bores(parts[1],PINS,2.74,66,63.61)
    for dy in (-.2,0,.2):
        check_bores(cover_mesh,[(x,y+dy) for x,y in RAIL],1.699,80,72)
    check_bores(parts[1],CLAMPS,1.69,-20,74)
    check_bores(parts[1],CLAMPS,2.99,-20,62.99)
    check_bores(cover_mesh,CLAMPS,1.55,105,71)
    check_bores(cover_mesh,CLAMPS,2.92,105,68.01)
    for sign in SIGNS:
        track=rail(sign*RAIL_X)
        holes=[(sign*RAIL_X,y) for y in ROWS]
        check_bores(track,holes,1.55,105,78)
        check_bores(track,holes,2.85,105,81.51)
        ends=105-hit(track,[[x+2,y,105,0,0,-1] for x,y in holes])-8
        assert np.allclose(ends,73.5) and min(ends)>73
    print('Vertical access: rail x4 before blocks, lid x4 from below, bridge x4 per side before fingers')
    for m in (apple,straight,bridge_mesh):
        check_bores(m,CROSS,2.14,-40,40,0)
    check_bores(bridge_mesh,CROSS,3.65,50,13.71,0)
    check_bores(bridge_mesh,CROSS,3.67,-50,-13.11,0)
    print('All print / hardware pairs clear in both modes, 32 screws + 14 nuts')

TIGHT_PINION=NAMES[2]+"_tight_d515"
LOCKED={NAMES[0]:'05992e4020ca586f368f204f2b16c11cc7bf3b0a2283bb14a8ec34025ab11824',
        NAMES[6]:'e97810e38bb1261ca31dd0405af2b9e7d29114f847715fd2b3990b4801db10bd',
        NAMES[7]:'260d381f69096e0db80e3b27846f9abc94285951d6ea9ee0bc9f21de5e746108',
        TIGHT_PINION:'e34f612ba7f20e7df2e7934cccf20f3416e2e6efb26a43729639861c84f3c2b8'}

def write_stls(parts):
    total=0.
    STL_DIR.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/'part.stl'
        for name,m in [*zip(NAMES,parts),(TIGHT_PINION,pinion(5.15,2.08))]:
            m.compute_triangle_normals()
            assert o3d.io.write_triangle_mesh(str(path),m)
            check=o3d.io.read_triangle_mesh(str(path))
            check.remove_duplicated_vertices()
            assert check.is_watertight() and check.is_edge_manifold(False) and check.is_vertex_manifold(),name
            assert len(check.cluster_connected_triangles()[1])==1
            if name.startswith(('7_', '8_')):
                xyz=np.asarray(check.vertices)[np.asarray(check.triangles)]
                facets={tuple(sorted(map(tuple,t))) for t in xyz}
                assert all(tuple(sorted(map(tuple,t))) in facets for t in xyz*[-1,1,1])
            dest=STL_DIR/(name+'.stl')
            data=path.read_bytes()
            if name in LOCKED:
                assert hashlib.sha256(data).hexdigest()==LOCKED[name],name
            if not dest.exists() or dest.read_bytes()!=data:
                shutil.copyfile(path,dest)
            print(name,'watertight, manifold',len(check.triangles))
            if name!=TIGHT_PINION:
                total+=solid(check).volume()*(2 if name.endswith('_x2') else 1)
    print(f'12 prints: {total/1000:.2f} cm^3')




def exploded(items):
    out=[]
    for n,m,c in items:
        x=y=z=0
        side=np.sign(m.get_center()[1])
        if n.startswith('1_'): z=-46
        elif n.startswith('M4x55'): z=-58
        elif n.startswith('M4_nut_'): z=19
        elif n.startswith('flange_bolt_'): z=-22
        elif n.startswith('motor_bolt_'): z=14
        elif n.startswith('rail_bolt_'): z=124
        elif n.startswith('rail_nut_'): z=84
        elif n.startswith('bridge_bolt_'): y,z=side*16,183
        elif n.startswith('cross_bolt_'): x,y,z=-31+side*36,-60,190
        elif n.startswith('cross_nut_'): x,y,z=-31-side*19,-60,190
        elif n.startswith('3_'): z=37
        elif n.startswith('4_'): x,y,z=side*23,side*35,54
        elif n=='S685-2RS': z=66
        elif n.startswith('lid_bolt_'): z=-31
        elif n.startswith('lid_nut_'): z=104
        elif n.startswith('5_'): z=93
        elif n.startswith('MGN9_'): z=114
        elif n.startswith(('MGN9C','wiper')): y,z=side*16,134
        elif n.startswith('6_'): y,z=side*16,160
        elif n.startswith('7_'): x,y,z=-31,-60,190
        elif n.startswith('8_'): x,y,z=31,60,190
        out.append((n,shift_mesh(m,(x,y,z)),c))
    return out


NAVY='#103951'
GREEN='#007e78'


def badge(draw,x,y,r,num):
    draw.ellipse((x-r,y-r,x+r,y+r),fill=GREEN)
    draw.text((x,y-r*.06),str(num),font=load_font(round(1.32*r),True),anchor='mm',fill='white')


def draw_callouts(image,geoms,gids,depth,dirs,eye,target,up):
    w,h=image.size
    draw=ImageDraw.Draw(image)
    radius=round(h*.022)
    occupied=[]
    for num in range(1,9):
        left=num in (1,3,5,7)
        bx=round(w*(.105 if left else .895))
        # Choose the outward instance of a pair and a visible surface near its centre.
        ids=[i for i,(name,_,_) in enumerate(geoms) if name.startswith(f'{num}_')]
        def project(pt):
            return project_3d_to_2d(pt,eye,target,up,FOV,w,h)
        gid=min(ids,key=lambda i:abs(project(geoms[i][1].get_center())[0]-bx))
        yy,xx=np.where(gids==gid)
        cx,cy=project(geoms[gid][1].get_center())
        cx=.45*cx+.55*(xx.min() if left else xx.max())
        inset=round(h*.005)
        inside=np.ones(len(xx),bool)
        for dx,dy in ((-1,0),(1,0),(0,-1),(0,1)):
            inside &= gids[yy+dy*inset,xx+dx*inset]==gid
        assert inside.any(),num
        k=np.argmin(np.where(inside,(xx-cx)**2+(yy-cy)**2,np.inf))
        u,v=xx[k],yy[k]
        x,y=map(round,project(eye+depth[v,u]*dirs[v,u]))
        assert (x,y)==(u,v) and gids[y,x]==gid
        by=y
        assert all(math.hypot(bx-a,by-b)>2*radius for a,b in occupied)
        assert np.all(gids[by-radius:by+radius+1,bx-radius:bx+radius+1]>=len(geoms))
        occupied.append((bx,by))
        for color,width,r in [('white',.005,.007),(NAVY,.0022,.0045)]:
            draw.line((bx,by,x,y),fill=color,width=round(h*width))
            t=round(r*h)
            draw.ellipse((x-t,y-t,x+t,y+t),fill=color)
        badge(draw,bx,by,radius,num)


def exploded_panel(items):
    return render_view(items,(644,-322,377),(0,0,170),(0,0,1),1530,1755,numbered=True)


def numbered_sheet(panel):
    paper=Image.new('RGB',(2280,1755),'#f0f5fa')
    paper.paste(panel,(0,0))
    d=ImageDraw.Draw(paper)
    d.rounded_rectangle((1530,36,2244,1719),radius=32,fill='white')
    d.text((1580,82),'RM65-6FB    /    V4 DUALRAIL',font=load_font(29,True),fill=GREEN)
    d.text((1578,140),'STL 清单图例（1–8）',font=load_font(48,True),fill=NAVY)
    d.text((1580,228),'自下而上编号    ·    8 款打印件    /    共 12 件',font=load_font(26),fill='#49647a')
    labels=['RM65-6FB 灰色法兰底座','42-40 电机舱与齿轮箱主体','中心小齿轮（m1.25 / 14 齿）',
            '一体实心榫齿条','双轨齿轮箱顶盖','深榫孔与快换杯座桥板','橙色苹果弧指（R42.5）','黄色通用直指']
    for i,(name,label) in enumerate(zip(NAMES,labels),1):
        y=300+(i-1)*160
        d.line((1580,y,2194,y),fill='#d5e2ea',width=2)
        badge(d,1614,y+79,32,i)
        d.text((1670,y+30),label,font=load_font(30,True),fill=NAVY)
        d.text((2194,y+30),'×2' if name.endswith('_x2') else '×1',anchor='ra',font=load_font(30,True),fill=GREEN)
        d.text((1670,y+88),name+'.stl',font=load_font(26),fill='#415e74')
    d.rounded_rectangle((1576,1580,2198,1670),radius=15,fill='#e2f5f1')
    d.text((1887,1624),'7 号弧指   ·   TCP 距法兰 138.5 mm',anchor='mm',font=load_font(28,True),fill=GREEN)
    paper.save(OUT_DIR/'rm65_v4_exploded_numbered.png')


def sheet(filename,title,views,h):
    w=1020
    rows=len(views)//2
    paper=Image.new('RGB',(2*w+72,126+rows*(h+120)), '#d7e1ea')
    draw=ImageDraw.Draw(paper)
    draw.rectangle((0,0,paper.width,102),fill='#132d43')
    draw.text((36,23),title,font=load_font(40,True),fill='white')
    draw.text((paper.width-36,51),'V4    /    RM65-6FB    +    2 × MGN9C',anchor='rm',font=load_font(26,True),fill='#6ddbc9')
    for i,(label,caption,items,eye,target,up) in enumerate(views):
        x=24+(i%2)*(w+24)
        y=126+(i//2)*(h+120)
        draw.rectangle((x,y,x+w-1,y+95),fill='white')
        draw.rectangle((x,y,x+9,y+95),fill='#079783')
        draw.text((x+28,y+8),label,font=load_font(31,True),fill='#17364d')
        draw.text((x+28,y+52),caption,font=load_font(22),fill='#436079')
        view=items.resize((w,h),Image.Resampling.LANCZOS) if isinstance(items,Image.Image) else render_view(items,eye,target,up,w,h)
        paper.paste(view,(x,y+96))
    paper.save(OUT_DIR/filename)

def previews(parts,items,refs):
    up=(0,0,1)
    swap=[p for p in assembly(parts,general=True) if p[0].startswith('8_')]
    panel=exploded_panel(exploded(items+swap))
    numbered_sheet(panel)
    sheet('rm65_v4_dualrail_assembly.png','双指快换夹爪   /   总成与分解',[
        ('A    苹果模式   ·   Ø80 mm','RM65 腕部与 D435   /   42-40 + X42S_V2.0B   /   TCP 距法兰 138.5 mm   /   总行程 66.4 mm',
         items+refs,(-450,268,226),(-20,0,44),up),
        ('B    轴向分解   ·   32 颗螺钉 + 14 个螺母','7 号 橙色弧指   /   8 号 黄色直指   /   57 × 132 mm 箱体   /   2 × 120 mm MGN9',
         panel,None,None,None)],1170)
    top=[p for p in items if p[0].startswith(('2_','3_','4_','M4_nut_','M4x55_'))]
    def drive_view(delta):
        return [p for p in assembly(parts,delta)
                if p[0].startswith(('2_','3_','4_','5_','MGN9','wiper','lid_'))]
    close=[]
    for n,m,c in items:
        if not n.endswith('_L'):
            continue
        if n.startswith('6_'):
            close.append((n,m,c))
        elif n.startswith('7_'):
            flipped=o3d.geometry.TriangleMesh(m).rotate(
                o3d.geometry.get_rotation_matrix_from_xyz((math.pi,0,0)),center=(0,M,110))
            close.append((n,shift_mesh(flipped,(0,46,-12)),c))
        elif n.startswith('4_'):
            close.append((n,shift_mesh(m,(0,-39,12)),c))
    views=[]
    for label,caption,d,general in [
        ('A    弧指全开   /   105.2 mm','7 号弧指    R42.5 曲面   ·   42-40 + X42S_V2.0B   ·   轨端余量 0.95 mm',Y_DELTA_OPEN,False),
        ('B    弧指全闭   /   38.8 mm','7 号    TCP 距法兰 138.5 mm   ·   滑块横向间隙 12.00 mm',Y_DELTA_CLOSED,False),
        ('C    直指全闭   /   0.4 mm','8 号    23.0 × 30 mm 平面   ·   顶角 R5.5',Y_DELTA_CLOSED,True),
        ('D    直指全开   /   66.8 mm','8 号    夹持面高 30 mm   ·   单侧移动 33.2 mm',Y_DELTA_OPEN,True)]:
        views.append((label,caption,assembly(parts,d,general),(344,-8,110),(0,0,79),up))
    views.extend([
        ('E    实心榫与杯座快换   /   4、6、7 号','齿条实心榫   ·   桥板插深 5.0 mm   ·   倒置弧指   ·   每指一颗 M4×30',
         close,(190,-58,188),(0,22,80),up),
        ('F    传动俯视   /   双齿条','模数 1.25   ·   压力角 20°   ·   3 号齿轮 14 齿 / 4 号齿条 14 齿   ·   移除 5 号顶盖和导轨',
         top,(0,0,261),(0,0,67),(1,0,0)),
        ('G    中心驱动   /   全闭','X = 0   ·   双槽宽 9.8 mm   ·   实心榫靠近轴承座',
         drive_view(Y_DELTA_CLOSED),(0,0,271),(0,0,81),(1,0,0)),
        ('H    中心驱动   /   全开','轨距 32 mm   ·   实心榫至外槽端 1.0 mm   ·   移去桥板与手指观察榫头',
         drive_view(Y_DELTA_OPEN),(0,0,271),(0,0,81),(1,0,0))])
    sheet('rm65_v4_dualrail_details.png','极限位置   /   快换与传动',views,720)

def main():
    parts=prints()
    items=assembly(parts)
    refs=references()
    verify(parts,items,refs)
    write_stls(parts)
    previews(parts,items,refs)

if __name__=='__main__':
    main()

