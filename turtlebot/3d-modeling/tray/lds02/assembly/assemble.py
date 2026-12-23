"""python assemble.py <references> with numpy + manifold3d 4.
References: ROBOTIS-GIT/turtlebot3 humble turtlebot3_description/meshes/{bases/waffle_pi_base,wheels/{left,right}_tire}.stl
Three r128: three.min.js, OrbitControls.js and LICENSE. All geometry is in mm.
"""
import base64, json, sys, zipfile
from pathlib import Path
import numpy as np
import manifold3d as md
M=md.Manifold
HERE=Path(__file__).resolve().parent
REF=Path(sys.argv[1])
SRC=HERE.parent/'print'
DT=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('attr','<u2')])
def read(path):
    triangles=np.fromfile(path,dtype=DT,offset=84)['v']
    v,i=np.unique(triangles.reshape(-1,3),axis=0,return_inverse=True)
    mesh=md.Mesh(v,i.reshape(-1,3).astype('uint32'))
    mesh.merge()
    obj=M(mesh)
    assert not obj.is_empty(),path
    return obj

def tube(r,h,z,n=48):
    return M.cylinder(h,r,r,n).translate((0,0,z))
def ring(r,h,z,n=48):
    return tube(r,h,z,n)-tube(1.65,h+2,z-1)
def at(obj,x,y,z=0):
    return obj.translate((x,y,z))
def box(x,y,z,h):
    return at(M.cube((x,y,h),True),0,0,z+h/2)

# Working frame is centered on the square deck. Export in base_footprint.
base=at(read(REF/'waffle_pi_base.stl'),0,0,10)
posts=read(SRC/'01_posts_65mm_x4.stl').decompose()
plate=at(read(SRC/'02_plate_M3.stl'),0,0,166.5)
funnel=at(read(SRC/'03_funnel_rim_down.stl').rotate((180,0,0)),0,0,252.3)
assert len(posts)==4
parts={}
locations=[]
for i,post in enumerate(posts):
    bb=np.array(post.bounding_box()).reshape(2,3)
    a,b,_=bb.mean(0)
    x,y=int(np.sign(a)*64),int(np.sign(b)*73)
    locations.append((x,y))
    parts[f'post{i}']=at(post,x-a,y-b,101.5)
    base-=at(tube(2,11,91.5),x,y)
assert len(set(locations))==4 and not base.is_empty()
# Simplified 70 x 90 x 42 envelope with an assumed 10 mm mounting stack.
sensor=at(box(90,70,111.5,16),12,0)+tube(33,26,127.5)
sensor+=tube(18,10,101.5)
shaft=tube(1.5,85,86)
head=tube(2.85,2.7,171)-tube(1.44,2,172.3,6)
bolt=shaft+head
upper=ring(3.5,.5,170.5)
hardware=ring(3.5,.5,92)+ring(3.175,2.4,89.6,6)
parts.update(plate=plate,funnel=funnel,sensor=sensor,base=base)
for side,y in [('left',144),('right',-144)]:
    parts[side]=at(read(REF/(side+'_tire.stl')),64,y,33)
for i,(x,y) in enumerate(locations):
    parts['bolt'+str(i)]=at(bolt,x,y)
    parts['fittings'+str(i)]=at(hardware,x,y)
    parts['fittingsTop'+str(i)]=at(upper,x,y)
# Check the interfaces including the recessed floor and the four through bolts.
def check(a,b):
    ov=parts[a]^parts[b]
    assert ov.status()==md.Error.NoError and abs(ov.volume())<1e-4,(a,b,ov.volume())
for i in range(4):
    for name in ['base','plate','post'+str(i),'fittings'+str(i),'funnel']:
        check('bolt'+str(i),name)
    for name in ['plate','sensor','base','fittings'+str(i)]:
        check('post'+str(i),name)
    check('fittings'+str(i),'base')
    check('fittings'+str(i),'plate')
    for name in ('bolt'+str(i),'plate','funnel'):
        check('fittingsTop'+str(i),name)
check('plate','funnel')
check('sensor','plate')
check('sensor','base')
print('Interface checks passed',locations,flush=True)
palette={'base':'#364956','left':'#1b2831','right':'#1b2831','sensor':'#1e777b','plate':'#e1e9ed','post':'#e26a40','funnel':'#ecab32','bolt':'#627994','fittings':'#9caeba'}
data={}
records={}
for key,part in parts.items():
    assert not part.is_empty()
    mesh=at(part,-64,0).to_mesh()
    v=mesh.vert_properties[:,:3].copy()
    t=mesh.tri_verts
    data[key]=dict(color=palette[key.rstrip('0123').replace('fittingsTop','fittings')],v=base64.b64encode(v.tobytes()).decode(),t=base64.b64encode(t.tobytes()).decode())
    q=v[t]
    normals=np.cross(q[:,1]-q[:,0],q[:,2]-q[:,0])
    lengths=np.linalg.norm(normals,axis=1)
    out=np.zeros(len(t),dtype=DT)
    out['n']=normals/np.maximum(lengths[:,None],1e-15)
    out['v']=q
    records[key]=out

def write(name,keys):
    r=np.concatenate([records[k] for k in keys])
    (HERE/name).write_bytes(b'ASSEMBLY PREVIEW - mm - DO NOT PRINT'.ljust(80,b' ')+len(r).to_bytes(4,'little')+r.tobytes())
    print(name,len(r),np.ptp(r['v'].reshape(-1,3),axis=0))
write('tray_assembled.stl',[k for k in parts if k.startswith(('plate','funnel','post'))])
write('waffle_pi_assembled.stl',list(parts))
template=(HERE/'viewer.template').read_text(encoding='utf8')
libs='/*\n'+(REF/'LICENSE').read_text(encoding='utf8')+'\n*/\n'+'\n'.join((REF/n).read_text(encoding='utf8') for n in ['three.min.js','OrbitControls.js'])
(HERE/'assembly.html').write_text(template.replace('/*LIBS*/',libs).replace('/*DATA*/',json.dumps(data)),encoding='utf8')

