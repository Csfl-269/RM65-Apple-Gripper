"""RM65-6FB V4. Flange coordinates in millimetres."""
from __future__ import annotations

import hashlib
import itertools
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

GEARBOX_X, GEARBOX_Y = 2*BASE_X,126.
M_BLOCK = 32.8
Z_BAY_TOP = 60.
TCP_Z, R_CUP = 134.0, 42.5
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
Z_RAIL_0 = 74.5
Y_DELTA_CLOSED, Y_DELTA_OPEN = -17.8, 11.8

def corners(x,y):
    return [(s*x,t*y) for s in SIGNS for t in SIGNS]

MOUNTS=corners(MOUNT_X,MOUNT_Y)

ROWS=range(-50,51,20)
RAIL_X=0.
RAIL=[(0,-50),(0,50)]
SILL=[(0,-28.0),(0,28.0)]
CLAMPS=corners(21.5,56.8)
BLOCK=[(x,M+y) for x,y in corners(7.5,5)]
RACK_TEETH=range(-5,7)
CAVITY_X,CAVITY_Y=RACK_X_BACK+.60,50.6
SLOT=R(11.0,9.0,CAVITY_X,50.6,1.5,33)
TENON=R(11.8,27.8,RACK_X_BACK,37.8,1.2,33)
POCKET=R(11.6,27.6,RACK_X_BACK+.20,38.0,1.4,33)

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
    for x,y in SILL:
        pin=C(x,y,1.75,64)
        p+=loft([(8,pin),(9.7,pin),(10,C(x,y,1.45,64))])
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
    flare_end=51.0
    angle=math.atan2(flare_end-BASE_Y-6,10)
    levels=[(8,BASE_Y)]
    for z,y,start,end in [(44,BASE_Y+6,0,angle),(54,flare_end,angle,math.pi/2)]:
        levels.extend((z+6*math.sin(t),y-6*math.cos(t)) for t in np.linspace(start,end,33))
    shell=loft((z,R(-BASE_X,-y,BASE_X,y,5.5,25)) for z,y in levels)
    # Keep |X| + |Y| = 39.5 at the four 45-degree motor corners.
    bay=np.array([[22,17.5],[16.5,23],[-16.5,23],[-22,17.5],
                  [-22,-17.5],[-16.5,-23],[16.5,-23],[22,-17.5]])
    shell-=prism(bay,7,61)
    # Clear the 4P connector through both sills below the side windows.
    shell-=box(-7.2,-24.5,7.2,24.5,7,10.5)
    shell-=prism(R(-15,-11,15,40,9,33),-32,32,'x')
    shell-=prism(R(10.5,-12,60,12,0),-65,65,'y')
    return shell

CAVITY=R(-CAVITY_X,-CAVITY_Y,CAVITY_X,CAVITY_Y,1.5,33)
PINS=corners(12,56.8)

TOP_R, BOTTOM_R = 1.4, 1.5

def gearbox_deck():
    # At the housing roof the R5.5 plan corners start at |Y| = 51 - 5.5.
    # Ease the side inset to zero there, keeping the motor walls flush.
    def section(d):
        a,b,c,e=np.split(deck(d),4)
        y=np.linspace(45.5,52.5,29)
        t=(y-45.5)/7
        side=np.c_[BASE_X-d*t*t*(3-2*t),y]
        right=np.vstack((side[::-1]*[1,-1],side))
        return np.vstack((a,right,b,c,-right,e))
    r=BOTTOM_R
    levels=[(60+r*(1-math.sin(t)),section(r*(1-math.cos(t))))
            for t in np.linspace(math.pi/2,0,17)]
    return loft(levels+[(64.5,section(0))])

def countersink(p,points,z,r):
    for x,y in points:
        p-=loft([(z-r+1.7,C(x,y,1.7,64)),(z,C(x,y,r,64))])
    return p

def body():
    p=drill(gearbox_deck(),PINS,4.50,63.1,66)
    p=drill(drill(p,CLAMPS,6,59,63),CLAMPS,3.4,63,66)
    p=drill(p,[(0,0)],22.6,59,66)
    motor=corners(15.5,15.5)
    p=drill(drill(p,motor,3.4,59,66),motor,6.4,62.2,66)
    p=countersink(p,motor,62.2,2.9)
    p+=housing()
    p=drill(p,SILL,4.0,7,11)
    return mesh(drill(p,MOUNTS,4.6,7,18))

def cover():
    cavity=prism(CAVITY,64,70.6)
    arc=R(-5.5,44.5,5.5,52,2,33)
    island=np.vstack((arc[:33],[5.5,52],[-5.5,52],arc[-33:]))
    for sign in SIGNS:
        cavity-=prism(sign*island,63,71)
    p=top_round(deck,64.5,Z_RAIL_0,TOP_R)-cavity
    for x,y in PINS:
        p+=prism(C(x,y,2,64),63.3,64.5)
    p=drill(p,CLAMPS,3.6,64,71.5)
    p=drill(p,RAIL,3.6,67.5,75)
    for s in SIGNS:
        p-=prism(s*SLOT,70.5,76)
    return mesh(p)

def pinion(diameter=5.25,flat=2.15):
    hub_r,relief_r=5.0,2.7
    assert math.isclose(hub_r-relief_r,2.30) and hub_r-relief_r>1.40
    p=prism(involute_gear_poly(),64.8,70.2)+prism(C(0,0,hub_r,64),62.3,64.8)
    # Clear the round shoulder and the transition into the shaft flat.
    p-=prism(C(0,0,relief_r,96),62,63)
    return mesh(p-prism(d_shaft_hole_poly(0,0,diameter,flat,96),63,71))

def rack_outline():
    root=PITCH_R+1.25*MOD
    tip=PITCH_R-MOD+.15
    def half(x):
        return PITCH/4-.11+(x-PITCH_R)*math.tan(math.radians(ALPHA_DEG))
    # Share both +Y corner arcs with the tenon, then bevel back to the tooth root.
    x,y=TENON.min(0)
    p=[[RACK_X_BACK,-21.5],*TENON[33:99],[x,y],[root,y-(x-root)]]
    for k in reversed(RACK_TEETH):
        y=k*PITCH
        p.extend([[root,y+half(root)],[tip,y+half(tip)],
                  [tip,y-half(tip)],[root,y-half(root)]])
    return np.array(p+[[root,-21.5]])

def rack():
    return mesh(prism(rack_outline(),64.8,70.2)+prism(TENON,70.2,89.5))

def cross(y,d,a,b):
    return prism(C(y,95.2,d/2,64),a,b,'x')

def bridge():
    def rim(d):
        return R(-16.7,22.8+d,13.7-d,42.8-d,2-d,24)
    def ear(d):
        return np.vstack(([10.5,M-10+d],R(10.5,M-10+d,22.9-d,M+10-d,3-d,24)[:48],[10.5,M+10-d]))
    p=top_round(rim,84.5,100.7,1.5,18)+top_round(ear,84.5,91.5,1)
    p-=box(-10.7,24.8,10.7,40.8,89.5,101)
    p-=prism(POCKET,84,89.9)
    p=drill(p,BLOCK,3.4,84,90)
    p=countersink(p,BLOCK,87.8,2.9)
    p=drill(p,BLOCK,6.2,87.8,90)
    return mesh(p-cross(M,4.6,-17,-10.7)-cross(M,4.4,10.7,14))

ROOT=[(25.0,89.7),(40.6,89.7),(40.6,100.7)]

def cup(z):
    return 40-R_CUP+math.sqrt(R_CUP**2-(z-TCP_Z)**2)

def neck(y0,y1,end,d,slope=0.,bow=0.):
    # Hermite transition from the vertical root to the contact profile.
    z=np.linspace(100.7,end,int((end-100.7)*4)+1)[1:-1]
    t=(z-100.7)/(end-100.7)
    w=np.clip((z-100.7)/7.5,0,1)
    # The apple neck needs radial relief with zero endpoint slopes.
    relief=16*bow*t*t*(1-t)**2
    return np.c_[y0+relief+d*w*w*(3-2*w)+(y1-y0)*t*t*(3-2*t)+(end-100.7)*slope*t*t*(t-1),z]

def finger_profile(top,d):
    join=top-4
    taper=2.5/(154.0-112.0)
    def wall(z):
        return 8.5-taper*(z-112.0)
    slope=22/math.sqrt(R_CUP**2-22**2)
    z=np.linspace(112.0,join,141)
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
    return np.vstack((ROOT,neck(40.6,cup(112.0)+8.5,112.0,-d,slope-taper),back,
                      cap,
                      (cup(join)+d,join),front+[d,0],(cup(112.0)+d,112.0),
                      neck(25.0,cup(112.0),112.0,d,slope,bow=1.3)[::-1],(25.0,100.7)))

def straight_profile(top,d):
    # Carry the XZ arc through the full thickness. Only the spine recedes in Y.
    y=18.0
    a=np.linspace(0,math.pi/2,49)
    spine=np.c_[y+4-d+4*np.cos(a),top-4+4*np.sin(a)]
    return np.vstack((ROOT,neck(40.6,y+8,117.0,-d),(y+8-d,117.0),spine,
                      (y,top),(y,109.0),neck(25.0,y,109.0,0)[::-1],(25.0,100.7)))

def finger(profile,height,r):
    # Sample both circular corners by angle, including the side tangency.
    a=np.arcsin((5.5-r)/5.5)
    xs=np.r_[5.0+5.5*np.sin(np.linspace(0,a,33)[:-1]),
             10.5-r+r*np.sin(np.linspace(0,math.pi/2,41))]
    layers=[]
    for x in xs:
        drop=5.5-math.sqrt(max(0,5.5**2-(x-5.0)**2))
        d=r-math.sqrt(max(0,r*r-max(0,x-(10.5-r))**2))
        top=height-drop
        if profile is straight_profile:
            # Keep the full slice inside the arc after STL rounds X and Z to float32.
            limit=height-5.5+math.sqrt(max(0,5.5**2-(float(np.float32(x))-5.0)**2))
            if float(np.float32(top))>limit:
                top=float(np.nextafter(np.float32(top),np.float32(-np.inf)))
        section=profile(top,d)
        layers.append((x,section))
    layers.insert(0,(0.,layers[0][1]))
    shape=loft(layers).rotate((90,0,90))
    shape-=cross(M,4.4,-1,14)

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
       '5_gearbox_singlerail_cover',
       '6_mgn9c_bridge_x2',
       '7_apple_finger_curved_x2',
       '8_general_finger_straight_x2']

def prints():
    return [flange(),body(),pinion(),rack(),cover(),bridge(),
            finger(finger_profile,158.0,1.6),finger(straight_profile,139.0,1.3)]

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


def make_apple_mesh(radius=40.0, center=(0.0, 0.0, TCP_Z)) -> o3d.geometry.TriangleMesh:
    s = o3d.geometry.TriangleMesh.create_sphere(radius=radius, resolution=64)
    s.translate(np.asarray(center, dtype=float))
    s.compute_vertex_normals()
    return s


def rail(x):
    p=box(x-4.5,-60,x+4.5,60,Z_RAIL_0,81)
    pts=[(x,y) for y in ROWS]
    return mesh(drill(drill(p,pts,3.4,74,82),pts,6,77.5,82))

def carriage(x,y):
    a,b=y-10.45,y+10.45
    profile=np.array([[76.5,-10],[76.5,-4.65],[81.15,-4.65],[81.15,4.65],
             [76.5,4.65],[76.5,10],[84,10],[84.5,9.5],[84.5,-9.5],[84,-10]])+[0,x]
    block=drill(prism(profile,a,b,'y'),[(x+i,y+j) for i,j in corners(7.5,5)],2.5,81.5,85)
    return mesh(block),[mesh(prism(profile,l,r,'y')) for l,r in [(a-4,a),(b,b+4)]]

def rotate(m,angle):
    return o3d.geometry.TriangleMesh(m).rotate(
        o3d.geometry.get_rotation_matrix_from_xyz((0,0,angle)),center=(0,0,0))

BRASS=(.82,.65,.24)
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
    add('MGN9_120',rail(0),STEEL,.85)
    for s in SIGNS:
        block,wipers=carriage(s*RAIL_X,s*(M+delta))
        add(f'MGN9C_{s}',block,(.47,.55,.63),.78)
        for i,m in enumerate(wipers):
            add(f'wiper_{s}_{i}',m,(.035,.37,.29))
    for name,part in check_fasteners(delta):
        add(name,part,BRASS if "_insert_" in name else STEEL,.8)
    z=Z_BAY_TOP
    rear=z-40
    motor=prism(chamfered(21.15),rear,z)
    add('NEMA17_42_40',mesh(drill(motor,corners(15.5,15.5),2.5,z-8,z+1)),DARK,.5)
    add('X42S_V2.0B',mesh(prism(chamfered(19.5),rear-10.5,rear)),(.06,.4,.28))
    add('X42S_X',mesh(box(19.5,-11.25,23.5,11.25,rear-9.5,rear-.5)),(.87,.055,.045))
    add('X42S_Y',mesh(box(-6.25,19.5,6.25,24,rear-9.5,rear-.5)),(.87,.055,.045))
    add('pilot',mesh(drill(prism(C(0,0,11,64),z,z+2),[(0,0)],5.2,z-1,z+3)),STEEL,.7)
    tip=z+10
    shaft=prism(C(0,0,2.5,128),z,tip)-box(2,-3,3,3,tip-7.5,tip+1)
    add('D_shaft',rotate(mesh(shaft),angle),STEEL,.8)
    for i,(x,y) in enumerate(MOUNTS):
        rod=prism(C(x,y,2,64),4.2,14.2)+prism(C(x,y,3.5,64),.2,4.2)
        rod-=prism(C(x,y,3/math.sqrt(3),6),0,2.2)
        add(f'mount_bolt_{i}',mesh(rod),STEEL,.8)
    for i,(x,y) in enumerate(CLAMPS):
        bolt=prism(C(x,y,1.5,64),63,71)+prism(C(x,y,2.75,64),60,63)
        bolt-=prism(C(x,y,2.5/math.sqrt(3),6),59,61.5)
        add(f'lid_bolt_{i}',mesh(bolt),STEEL,.8)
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
    # Model tapped engagement at the pilot diameter, with full shank diameter through clearance holes.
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
            ('rail',RAIL,77.5,8,3)]:
        r,h=(2.75,3) if d==3 else (3.5,4)
        for i,(x,y) in enumerate(points):
            p=prism(C(x,y,r,64),z,z+h)+prism(C(x,y,d/2,64),z-length,z)
            p-=prism(C(x,y,(2.5 if d==3 else 3)/math.sqrt(3),6),z+h/2,z+h+1)
            yield f'{label}_bolt_{i}',mesh(p)
    # Installed envelope at the pilot diameter, excluding displaced knurls.
    for label,points,d,a,b in [('mount',MOUNTS,4,8,16),('lid',CLAMPS,3,64.5,69.5),
                               ('rail',RAIL,3,69.5,74.5)]:
        for i,(x,y) in enumerate(points):
            sleeve=prism(C(x,y,d/2+.3,64),a,b)-prism(C(x,y,d/2,64),a-1,b+1)
            yield f'{label}_insert_{i}',mesh(sleeve)
    moving=[]
    for i,(x,y) in enumerate(BLOCK):
        moving.append((f'bridge_bolt_{i}',flat(x,y,87.8,84.5)))
    bolt=cross(M,4,-16.3,13.7)+cross(M,7,13.7,17.7)
    bolt-=prism(C(M,95.2,3/math.sqrt(3),6),15.7,18,'x')
    sleeve=cross(M,4.6,-16.7,-12.7)-cross(M,4,-17,-12)
    moving.extend([('cross_bolt',bolt),('cross_insert',sleeve)])
    for sign in SIGNS:
        for label,part in moving:
            p=part.translate((0,delta,0))
            yield f'{label}_{sign}',mesh(p if sign>0 else p.rotate((0,0,180)))

def verify_axial_play(items):
    models={n:m for n,m,_ in items}
    stops={n:solid(m) for n,m in models.items()
           if n in (NAMES[1],NAMES[4],'pilot','D_shaft') or n.startswith('4_')}
    boss=models['pilot'].get_max_bound()[2]
    for gear in (models[NAMES[2]],rotate(pinion(5.15,2.08),math.pi/Z_TEETH)):
        bottom,top=gear.get_min_bound()[2],gear.get_max_bound()[2]
        v=np.asarray(gear.vertices)
        teeth=v[np.linalg.norm(v[:,:2],axis=1)>5.01]
        low=teeth[:,2].min()
        assert np.allclose([bottom,low,top,boss],[62.3,64.8,70.2,62],rtol=0,atol=1e-7)
        down,up=bottom-boss,70.6-top
        face=top-low
        for travel,limit,minimum,fraction in [(down,.30,5.10,.94),(up,.40,5.00,.92)]:
            assert 0<=travel<=limit+1e-7
            assert face-travel>=max(minimum,fraction*face)-1e-7
        for dz in (-down,0,up):
            shifted=solid(gear).translate((0,0,dz))
            for name,part in stops.items():
                contact=shifted^part
                assert contact.status()==md.Error.NoError and contact.volume()<1e-8,(name,dz)
    print(f'Both pinions: float -{down:.2f}/+{up:.2f}, tooth overlap {face-down:.2f}/{face-up:.2f} mm')

def verify_inserts(parts):
    # Compare full volumes, including the annulus at every depth and the
    # complete blind end. Use the same 64 facets as the printed bore.
    body_part,lid,ear=map(solid,(parts[1],parts[4],parts[5]))
    for part,points,entry,end,r,axis in [
            (body_part,MOUNTS,8,18,2.3,'z'),
            (lid,CLAMPS,64.5,71.5,1.8,'z'),
            (lid,RAIL,74.5,67.5,1.8,'z'),
            (ear,[(32.8,95.2)],-16.7,-10.7,2.3,'x')]:
        direction=np.sign(end-entry)
        for u,v in points:
            def cylinder(radius,a,b):
                return prism(C(u,v,radius,64),min(a,b),max(a,b),axis)
            # Circumscribe the required outer radius between facets.
            outer=(r+3)/math.cos(math.pi/64)
            bore=cylinder(r,entry,end)
            wall=cylinder(outer,entry,end)-bore
            approach=cylinder(outer,entry-10*direction,entry)
            assert (part^bore).volume()<1e-7,(u,v,'bore')
            assert (wall-part).volume()<1e-7,(u,v,'wall')
            assert (approach^part).volume()<1e-7,(u,v,'entry')
            if axis=='z':
                cap=cylinder(r,end,end+3*direction)
                assert (cap-part).volume()<1e-7,(u,v,'blind end')
            else:
                assert (part^cylinder(r,end,end+1)).volume()<1e-7
    assert (prism(POCKET,89.9,91.5)-ear).volume()<1e-7
    assert (box(10.7,27.6,11.6,38,89.5,89.9)-ear).volume()<1e-7
    print('12 insert seats (two identical bridges): bores, 3 mm walls, flat entries, 10 caps and 1.6 mm ear roof OK')

def verify_motor_insertion(items,body_mesh):
    housing_solid=solid(body_mesh)
    models={name:m for name,m,_ in items}
    for name in ('NEMA17_42_40','X42S_V2.0B','X42S_X','X42S_Y','pilot','D_shaft'):
        m=models[name]
        # Continuous dz = 0..-60. Extend the four bay prisms to at least Z=-20.
        # Full projection conservatively fills the motor taps and shaft flat.
        bottom=m.get_min_bound()[2]-60
        if name not in ('pilot','D_shaft'):
            bottom=min(bottom,-20)
        sweep=solid(m).project().extrude(m.get_max_bound()[2]-bottom).translate((0,0,bottom))
        assert sweep.status()==md.Error.NoError and sweep.volume()>0,name
        collision=housing_solid^sweep
        assert collision.status()==md.Error.NoError and abs(collision.volume())<1e-8,(name,collision.volume())
        print(f'{name} axial sweep: {collision.volume():g} mm^3 overlap')

def verify(parts):
    verify_inserts(parts)
    assert np.allclose(parts[0].get_min_bound(),[-28.5,-31.5,0])
    assert np.allclose(parts[0].get_max_bound(),[28.5,31.5,10])
    assert np.allclose(parts[1].get_min_bound(),[-28.5,-63,8])
    for part,z,profile in [(parts[0],5,flange_section()),(parts[1],30,flange_section()),
                           (parts[1],63,deck(0)),(parts[4],64.6,deck(0)),(parts[4],73,deck(0))]:
        section=solid(part).slice(z).hull()
        boundary=md.CrossSection(profile)
        assert (section-boundary).area()+(boundary-section).area()<1e-5
    rack_mesh,cover_mesh,bridge_mesh,apple,straight=parts[3:]
    assert np.allclose(parts[1].get_max_bound(),[28.5,63,64.5])
    assert np.allclose(cover_mesh.get_min_bound(),[-28.5,-63,63.3])
    assert np.allclose(cover_mesh.get_max_bound(),[28.5,63,74.5])
    assert np.allclose(rack_mesh.get_min_bound(),[7.65,-21.5,64.8])
    assert np.allclose(rack_mesh.get_max_bound(),[20.5,37.8,89.5])
    assert (prism(TENON,64.8,89.5)-solid(rack_mesh)).volume()<1e-7
    for poly,limits in [(SLOT,[11,9,21.1,50.6]),(TENON,[11.8,27.8,20.5,37.8]),
                        (POCKET,[11.6,27.6,20.7,38.0])]:
        assert np.allclose(np.r_[poly.min(0),poly.max(0)],limits)
    assert np.isclose(bridge_mesh.get_max_bound()[0],22.9)
    # Start beyond the rail insert islands (|X| <= 5.5) at both ends.
    walls=hit(cover_mesh,[[6*s,y,67.5,s,0,0] for s in SIGNS for y in np.linspace(-48,48,961)])
    assert np.allclose(walls,21.1-6,rtol=0,atol=1e-5)
    # Probe the flat spans from outside so a projecting shelf fails the test.
    for z in (67.5,75.0):
        sides=hit(rack_mesh,[[x,y,z,dx,0,0] for x,dx in ((10.8,1),(21.5,-1))
                             for y in np.linspace(29,36.6,77)])
        end=hit(rack_mesh,[[x,38.8,z,0,-1,0] for x in np.linspace(13,19.3,64)])
        assert np.allclose(np.r_[sides,end],1,rtol=0,atol=1e-5)
    print('Straight cover walls and three flush rack/tenon faces verified')
    for jaw,top in [(apple,158),(straight,139)]:
        assert np.allclose([jaw.get_min_bound()[0],*jaw.get_max_bound()[::2]],[-10.5,10.5,top])
    vertices=np.asarray(straight.vertices)
    face=vertices[np.isclose(vertices[:,1],18.0)]
    assert np.allclose(face.min(0),[-10.5,18.0,109])
    assert np.allclose(face.max(0),[10.5,18.0,139])
    assert np.hypot(np.maximum(abs(face[:,0])-5,0),np.maximum(face[:,2]-133.5,0)).max()<5.5001
    for d,a,g in [(Y_DELTA_CLOSED,44.4,.4),(0,80,36.0),(Y_DELTA_OPEN,103.6,59.6)]:
        assert np.isclose(2*(cup(TCP_Z)+d),a)
        assert np.isclose(2*(straight.get_min_bound()[1]+d),g)
        gap=2*(M+d-14.45)
        end=60-(M+d+14.45)
        assert gap>=1.1-1e-6 and end>=0.95-1e-6
        assert min(27.8+d-9,50.6-37.8-d,50.6-21.5+d)>=1-1e-6
        print(f'M={M+d:g}, apple {a}, flat {g}, wiper gap {gap:.2f}, end {end:.2f}')
        # Check every pair with overlapping bounding boxes, including
        # purchased hardware. The two finger sets are mutually exclusive.
        items=assembly(parts,d)
        if d==0:
            verify_motor_insertion(items,parts[1])
            verify_axial_play(items)
        for prefix,count,limits in [('D_shaft',1,[60,70]),('3_pinion',1,[62.3,70.2]),
                                    ('mount_bolt_',4,[.2,14.2]),('lid_bolt_',4,[60,71]),
                                    ('flange_bolt_',6,[-6.2,7.8]),('motor_bolt_',4,[56.2,62.2]),('bridge_bolt_',8,[81.8,87.8]),
                                    ('rail_bolt_',2,[69.5,80.5]),('cross_bolt_',2,[91.7,98.7])]:
            group=[m for n,m,_ in items if n.startswith(prefix)]
            assert len(group)==count
            assert all(np.allclose([m.get_min_bound()[2],m.get_max_bound()[2]],limits) for m in group)
        assert sum('_bolt_' in n for n,_,_ in items)==30
        assert sum('_insert_' in n for n,_,_ in items)==12
        extent=max(abs(np.asarray(m.vertices)[:,0]).max() for _,m,_ in items)
        assert np.isclose(extent,28.5) and np.isclose(41.9-extent,13.4)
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
    expected=math.hypot(M-10+1.5,TCP_Z-100.7+1.5)-1.5-40
    assert expected>.5 and abs(clear-expected)<.002,clear
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(apple))
    distance=scene.compute_distance(o3d.core.Tensor([[0.,0.,TCP_Z]],dtype=o3d.core.Dtype.Float32)).item()
    assert abs(distance-40)<.00001,distance
    print('3 poses: 30 screws, 12 inserts, both jaws clear. D435 gap 13.40 mm')
    print(f'Apple to bridge {clear:.4f} mm')
    lid=solid(cover_mesh)
    for d in (Y_DELTA_CLOSED,0,Y_DELTA_OPEN):
        for sign in SIGNS:
            offset=[0,sign*d]
            feed=prism(sign*rack_outline()+offset,35,70.2)+prism(sign*TENON+offset,35,89.5)
            assert (lid^feed).volume()<1e-8
    print('Inverted lid: solid rack and tenon insertion clear')
    # Both tooth profiles are constant across the entire engagement height.
    gear=md.CrossSection(_ensure_ccw(involute_gear_poly()))
    teeth=md.CrossSection(_ensure_ccw(rack_outline()))
    for d in np.linspace(Y_DELTA_CLOSED,Y_DELTA_OPEN,336):
        # Count distinct rack tips inside the addendum circle, not load sharing.
        tips=np.array(RACK_TEETH)*PITCH+d
        assert np.count_nonzero(np.hypot(7.65,tips)<9.88)>=2
        phase=math.degrees(math.pi/Z_TEETH+d/PITCH_R)
        pin=gear.rotate(phase)
        bar=teeth.translate((0,d))
        assert (bar^bar.rotate(180)).is_empty(),d
        for side in (bar,bar.rotate(180)):
            assert (pin^side).is_empty(),d
            assert not (pin^side.offset(.25)).is_empty(),d
    print('336 positions: both racks engaged without tooth overlap')
    assert np.allclose(hit(cover_mesh,[[0,y,65,0,0,1] for y in (0,-30,-10,10,30)]),5.6)
    # The entire strip above the drive cavity under the rail must be solid.
    assert (box(-4.5,-44.5,4.5,44.5,70.6,74.5)-lid).volume()<1e-7
    # Probe both faces across the cup/ear seam below the R1 top round.
    assert np.allclose(hit(bridge_mesh,[[x,M+sign*12,87,0,-sign,0]
                         for sign in SIGNS for x in np.linspace(10.5,19.9,95)]),2)
    assert np.allclose(hit(bridge_mesh,[[x,y,111,0,0,-1] for x,y in BLOCK]),np.inf)

    # PH1 access with the finger removed. The head sits below the socket floor.
    access=np.vstack([C(x,y,2.95,64) for x,y in BLOCK])
    assert np.all(hit(bridge_mesh,[[x,y,111,0,0,-1] for x,y in access])>111-87.81)
    assert np.allclose(hit(bridge_mesh,[[0,M,111,0,0,-1],[15,M,84,0,0,1]]),[21.5,5.9])

def hit(part,rays):
    scene=o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(part))
    return scene.cast_rays(o3d.core.Tensor(np.float32(rays)))['t_hit'].numpy()

def verify_wall(cover_mesh):
    # Start just inside each face to avoid counting the source triangle.
    cover_mesh.compute_triangle_normals()
    triangles=np.asarray(cover_mesh.vertices)[np.asarray(cover_mesh.triangles)]
    weights=np.vstack(([1/3]*3,.05+.85*np.eye(3),.25+.25*np.eye(3)))
    centers=(weights@triangles).reshape(-1,3)
    inward=-np.repeat(np.asarray(cover_mesh.triangle_normals),len(weights),axis=0)
    eps=.001
    walls=eps+hit(cover_mesh,np.c_[centers+eps*inward,inward])
    thin=np.count_nonzero(walls<1.4-1e-5)
    print(f'Cover: {len(walls)} face rays, minimum {walls.min():.4f} mm, {thin} below 1.40 mm')
    assert np.isfinite(walls).all() and thin==0 and walls.min()>=1.4-1e-5

TIGHT_PINION=NAMES[2]+"_tight_d515"
# Pinion STL hashes at 9c77c9c.
LOCKED={NAMES[2]:'c9b7c4ec62c3cf4456f7ab89943e75d258f1915b475e46fee01d0ada31349944',
        TIGHT_PINION:'508de05a9a4e390d6545f2507d6faffbd15992b04edaa4a6765231cac033e26c'}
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
            if name==NAMES[4]:
                verify_wall(check)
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
        elif n.startswith('mount_bolt_'): z=-58
        elif n.startswith('mount_insert_'): z=-14
        elif n.startswith('flange_bolt_'): z=-22
        elif n.startswith('motor_bolt_'): z=14
        elif n.startswith('rail_bolt_'): z=124
        elif n.startswith('rail_insert_'): z=104
        elif n.startswith('bridge_bolt_'): y,z=side*16,183
        elif n.startswith('cross_bolt_'): x,y,z=side*36,side*16,160
        elif n.startswith('cross_insert_'): x,y,z=-side*19,side*16,160
        elif n.startswith('3_'): z=37
        elif n.startswith('4_'): x,y,z=side*23,side*35,54
        elif n.startswith('lid_bolt_'): z=-31
        elif n.startswith('lid_insert_'): z=80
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
    d.text((1580,82),'RM65-6FB    /    V4 SINGLERAIL',font=load_font(29,True),fill=GREEN)
    d.text((1578,140),'STL 清单图例（1–8）',font=load_font(48,True),fill=NAVY)
    d.text((1580,228),'自下而上编号    ·    8 款打印件    /    共 12 件',font=load_font(26),fill='#49647a')
    labels=['RM65-6FB 灰色法兰底座','42-40 电机舱与齿轮箱主体','中心小齿轮（m1.25 / 14 齿）',
            '一体实心榫齿条','单轨齿轮箱顶盖','深榫孔与快换杯座桥板','橙色苹果弧指（R42.5）','黄色通用直指']
    for i,(name,label) in enumerate(zip(NAMES,labels),1):
        y=300+(i-1)*160
        d.line((1580,y,2194,y),fill='#d5e2ea',width=2)
        badge(d,1614,y+79,32,i)
        d.text((1670,y+30),label,font=load_font(30,True),fill=NAVY)
        d.text((2194,y+30),'×2' if name.endswith('_x2') else '×1',anchor='ra',font=load_font(30,True),fill=GREEN)
        d.text((1670,y+88),name+'.stl',font=load_font(26),fill='#415e74')
    d.rounded_rectangle((1576,1580,2198,1670),radius=15,fill='#e2f5f1')
    d.text((1887,1624),'7 号弧指   ·   TCP 距法兰 134.0 mm',anchor='mm',font=load_font(28,True),fill=GREEN)
    paper.save(OUT_DIR/'rm65_v4_single_exploded_numbered.png')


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
    sheet('rm65_v4_singlerail_assembly.png','双指快换夹爪   /   总成与分解',[
        ('A    苹果模式   ·   Ø80 mm','中央单轨 120 mm   /   42-40 + X42S_V2.0B   /   TCP 距法兰 134.0 mm   /   总行程 59.2 mm',
         items+refs,(-308,171,190),(0,0,84),up),
        ('B    轴向分解   ·   30 颗螺钉 + 12 个黄铜嵌件','7 号 橙色弧指   /   8 号 黄色直指   /   57 × 126 mm 箱体   /   1 × 120 mm MGN9',
         panel,None,None,None)],1170)
    top=[p for p in items if p[0].startswith(('2_','3_','4_'))]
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
                o3d.geometry.get_rotation_matrix_from_xyz((math.pi,0,0)),center=(0,M,101))
            close.append((n,shift_mesh(flipped,(0,46,-12)),c))
        elif n.startswith('4_'):
            close.append((n,shift_mesh(m,(0,-39,12)),c))
    views=[]
    for label,caption,d,general in [
        ('A    弧指全开   /   103.6 mm','7 号弧指    R42.5 曲面   ·   42-40 + X42S_V2.0B   ·   轨端余量 0.95 mm',Y_DELTA_OPEN,False),
        ('B    弧指全闭   /   44.4 mm','7 号    TCP 距法兰 134.0 mm   ·   防尘片间隙 1.10 mm',Y_DELTA_CLOSED,False),
        ('C    直指全闭   /   0.4 mm','8 号    21.0 × 30 mm 平面   ·   顶角 R5.5',Y_DELTA_CLOSED,True),
        ('D    直指全开   /   59.6 mm','8 号    夹持面高 30 mm   ·   单侧移动 29.6 mm',Y_DELTA_OPEN,True)]:
        views.append((label,caption,assembly(parts,d,general),(344,-8,110),(0,0,79),up))
    views.extend([
        ('E    实心榫与杯座快换   /   4、6、7 号','齿条实心榫   ·   桥板插深 5.0 mm   ·   倒置弧指   ·   每指一颗 M4×30',
         close,(190,-58,188),(0,22,80),up),
        ('F    传动俯视   /   双齿条','模数 1.25   ·   压力角 20°   ·   3 号齿轮 14 齿 / 4 号齿条 12 齿   ·   移除 5 号顶盖和导轨',
         top,(0,0,261),(0,0,67),(1,0,0)),
        ('G    中心驱动   /   全闭','X = 0   ·   双槽各宽 10.1 mm   ·   短轴上方实心顶壁 3.90 mm',
         drive_view(Y_DELTA_CLOSED),(0,0,271),(0,0,81),(1,0,0)),
        ('H    中心驱动   /   全开','单轨 120 mm   ·   实心榫至外槽端 1.0 mm   ·   移去桥板与手指观察榫头',
         drive_view(Y_DELTA_OPEN),(0,0,271),(0,0,81),(1,0,0))])
    # Orthographic order views show the actual entry faces without screws.
    for title,caption,names,eye,target,vertical,height in [
        ('I    2 号机身底面   /   型号 7 × 4','M4×5×8    ·    Ø4.60 深 10    ·    (±23, ±26)    ·    从 Z = 8 向上',
         ('2_','mount_insert_'),(0,0,-150),(0,0,8),(1,0,0),96),
        ('J    5 号顶盖底面   /   型号 5 × 4','M3×4×5    ·    Ø3.60 深 7    ·    (±21.5, ±56.8)    ·    从 Z = 64.5 向上',
         ('5_','lid_insert_'),(0,0,-100),(0,0,65),(1,0,0),96),
        ('K    5 号顶盖顶面   /   型号 5 × 2','M3×4×5    ·    Ø3.60 深 7    ·    (0, ±50)    ·    从 Z = 74.5 向下',
         ('5_','rail_insert_'),(0,0,200),(0,0,74),(1,0,0),96),
        ('L    6 号桥板无耳侧   /   型号 6 × 2','M4×5×4    ·    Ø4.60 深 6    ·    每件 1 孔    ·    局部 −X 面，Y = 32.8，Z = 95.2',
         ('6_mgn9c_bridge_x2_L','cross_insert_1'),(-100,M,92.6),(0,M,92.6),up,21)]:
        group=[p for p in items if p[0].startswith(names)]
        view=render_view(group,eye,target,vertical,1020,720,ortho_height=height)
        # Outline the small flush brass rims without covering the bore.
        draw=ImageDraw.Draw(view)
        _,right,above=camera_axes(eye,target,vertical)
        for name,part,_ in group:
            if '_insert_' not in name:
                continue
            center=part.get_axis_aligned_bounding_box().get_center()-target
            x=round(509.5+(center@right)*720/height)
            y=round(359.5-(center@above)*719/height)
            radius=round(3.4*720/height)
            for r,color,width in [(radius+2,'white',8),(radius,'#d18c09',4)]:
                draw.ellipse((x-r,y-r,x+r,y+r),outline=color,width=width)
        views.append((title,caption,view,None,None,None))
    sheet('rm65_v4_singlerail_details.png','极限位置   /   快换与传动',views,720)

def main():
    parts=prints()
    write_stls(parts)
    verify(parts)
    previews(parts,assembly(parts),[('apple',make_apple_mesh(),make_mat((.84,.105,.085)))])

if __name__=='__main__':
    main()
