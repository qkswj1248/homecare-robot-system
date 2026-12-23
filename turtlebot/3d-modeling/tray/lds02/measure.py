"""Optional independent check against the ROBOTIS manual (VER2544) and Humble STL.
Usage: python measure.py path/to/waffle_pi_base.stl path/to/waffle.pdf
Dependencies: numpy, pymupdf. Output axes are +X front, +Y left.
"""
from pathlib import Path
import hashlib, sys, json
import numpy as np
import pymupdf as pdf

files = [Path(x) for x in sys.argv[1:]]
assert len(files) == 2, __doc__
stl, manual = files
for f,expected in zip(files, ['706230121a287ff953c4c84d344014a147fc27615b0e95221aaf04cb0dca7e42',
                              '31f22805c449ca10725621819bebf10d3131422f084cdb7fca0b3bde45641b55']):
    assert hashlib.sha256(f.read_bytes()).hexdigest()==expected, 'Recheck revision: '+str(f)
v=np.fromfile(stl,dtype='3f4,(3,3)f4,u2',offset=84)['f1'].astype(float)
a,b,c=v.transpose(1,0,2)
def deck(x,y):
    def edge(p,q):
        return (p[:,0]-x)*(q[:,1]-y)-(q[:,0]-x)*(p[:,1]-y)
    u,w,h=edge(b,c),edge(c,a),edge(a,b)
    k=(((u>=0)&(w>=0)&(h>=0))|((u<=0)&(w<=0)&(h<=0)))&(abs(u+w+h)>1e-6)
    return ((u*a[:,2]+w*b[:,2]+h*c[:,2])[k]/(u+w+h)[k]).max()+10
# The visual mesh omits perforations. Measure actual ring centers in the drawing.
doc=pdf.open(manual)
page=doc[40]
def ring(x,y):
    pix=page.get_pixmap(matrix=pdf.Matrix(20,20),clip=pdf.Rect(x-3,y-3,x+3,y+3),colorspace=pdf.csGRAY)
    grey=np.frombuffer(pix.samples,dtype='u1').reshape(pix.height,pix.width)
    yy,xx=np.where(grey<45)
    points=np.stack([xx+pix.x+.5,yy+pix.y+.5],1)/20
    center=np.array([x,y])
    for _ in range(4):
        w=points[abs(np.linalg.norm(points-center,axis=1)-2.083)<.205]
        assert len(w)>400
        fit=np.linalg.lstsq(np.c_[2*w,np.ones(len(w))],np.sum(w*w,1),rcond=None)[0]
        center=fit[:2]
    return center
# The four 64 mm modules across the plate span 256 mm, excluding edge ears.
# The straight plate edges are measured independently in PDF points from the plan.
# Fit scale from parallel long exterior lines at x=+/-128.
edges=[]
for path in page.get_drawings():
    for t in path['items']:
        if t[0]!='l': continue
        p,q=t[1],t[2]
        if abs(p.x-q.x)<.002 and 517<p.y<783 and 517<q.y<783 and abs(p.y-q.y)>2:
            if abs(abs(p.x-307)-133.25)<.3: edges.append(p.x)
assert edges
scale=(np.median([x for x in edges if x>307])-np.median([x for x in edges if x<307]))/256
positions=np.array([(x,y) for x in (-64,64) for y in (-73,73)])
centers=np.array([ring(307+x*scale,649.5-y*scale) for x,y in positions])
observed=(centers-centers.mean(0))*[1,-1]/scale
assert np.allclose(positions,observed,atol=.10)
result=dict(scale_pt_per_mm=round(scale,6),drawing_centers_pt=centers.round(4).tolist(),
            drawing_pitch_mm=np.ptp(observed,axis=0).round(3).tolist(),
            nominal_mm=positions.tolist(),deck_z_mm=[round(float(deck(x,y)),2) for x,y in positions])
print(result)
Path(__file__).with_name('measurement.json').write_text(json.dumps(result,indent=2))
