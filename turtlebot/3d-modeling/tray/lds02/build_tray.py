"""Regenerate in mm with Python 3, numpy and manifold3d 4.0.0. See mounting.pdf."""
from pathlib import Path
import json
import numpy as np
from manifold3d import Manifold as Solid, CrossSection as Section

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "print"
OUT.mkdir(exist_ok=True)
HOLES = [(x,y) for x in (-64,64) for y in (-73,73)]
D = 3.7
reports = {}
dtype = np.dtype([("normal","<f4",3),("v","<f4",(3,3)),("attr","<u2")])

def box(side,h,z=0):
    return Solid.cube((side,side,h),True).translate((0,0,z+h/2))

def cyl(d,h,z=0):
    return Solid.cylinder(h,d/2,d/2,64).translate((0,0,z))

def bore(s):
    for x,y in HOLES:
        s -= cyl(D,10,-1).translate((x,y,0))
    return s

def save(name, solid, count, size, check_holes=False):
    assert len(solid.decompose())==count and solid.volume()>0
    mesh=solid.to_mesh()
    t=np.asarray(mesh.vert_properties[:,:3][mesh.tri_verts],dtype='<f4')
    n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
    mag=np.linalg.norm(n,axis=1)
    assert min(mag)>0
    data=np.zeros(len(t),dtype=dtype)
    data["normal"]=n/mag[:,None]
    data["v"]=t
    folder=ROOT/'alternative' if name.startswith('extension') else OUT
    f=folder/(name+'.stl')
    f.parent.mkdir(exist_ok=True)
    f.write_bytes(b'Waffle Pi - mm'.ljust(80,b' ')+len(t).to_bytes(4,'little')+data.tobytes())
    t=np.fromfile(f,dtype=dtype,offset=84)['v'].astype(float)
    extent=np.ptp(t.reshape(-1,3),axis=0)
    assert np.allclose(extent,size) and max(extent)<180 and abs(t[:,:,2].min())<1e-5
    _,ids=np.unique(t.reshape(-1,3),return_inverse=True,axis=0)
    ids=ids.reshape(-1,3)
    edges=np.stack((ids, np.roll(ids,-1,axis=1)),2).reshape(-1,2)
    assert np.all(np.unique(np.sort(edges,axis=1),axis=0,return_counts=True)[1]==2)
    assert set(map(tuple,edges))==set(map(tuple,edges[:,::-1]))
    if check_holes:
        for xy in HOLES:
            pts=t.reshape(-1,3)
            r=np.linalg.norm(pts[:,:2]-xy,axis=1)
            ring=pts[r<2]
            assert np.allclose(r[r<2],D/2,atol=.0001) and len(ring)
            assert np.allclose((ring.min(0)+ring.max(0))[:2]/2,xy)
            assert np.isclose(np.ptp(ring[:,2]),size[2])
    reports[name]=dict(size_mm=extent.round(3).tolist(),closed_solids=count,
                       volume_cm3=round(solid.volume()/1000,2),triangles=len(t))
    print(name,reports[name])

# 4 mm plate with a shallow adhesive seat. Fit supports before attaching the hopper.
plate=bore(box(164,4)-box(46.8,2,2.8))
save("02_plate_M3",plate,1,[164,164,4],True)
# Inverted for printing. Inside 164 -> 40, outside 168 -> 46, slope >= 45 degrees.
def taper(a,b):
    return Section.square((a,a),True).extrude(63,scale_top=(b/a,b/a))
hopper=(taper(168,46)+box(46,20,63))-(taper(164,40)+box(40,21,63))
save("03_funnel_rim_down",hopper,1,[168,168,83])
def posts(h):
    # 12 mm feet, 8 mm shaft. Top taper grows at 45 degrees.
    foot=cyl(12,2)+Solid.cylinder(2,6,4,64).translate((0,0,2))
    post=foot+cyl(8,h-8,4)+foot.rotate((180,0,0)).translate((0,0,h))
    post-=cyl(D,h+2,-1)
    assert len(post.decompose())==1 and post.slice(h/2).num_contour()==2
    return sum((post.translate((x,y,0)) for x in (-12,12) for y in (-12,12)),Solid())

save("01_posts_65mm_x4",posts(65),4,[36,36,65])
save("extension_45mm_x4",posts(45),4,[36,36,45])
# Open center clears the mounted lidar. Only for checking pitch with the deck powered off.
def ring_box(w,h):
    return Solid.cube((w,h,1.2),True).translate((0,0,.6))
gauge=bore(ring_box(140,158)-ring_box(116,134))
save("00_fit_gauge_128x146",gauge,1,[140,158,1.2],True)
(OUT.parent/'check.json').write_text(json.dumps(dict(holes_mm=HOLES,diameter_mm=D,parts=reports),indent=2)+'\n')

