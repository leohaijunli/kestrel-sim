"""Convert PX4-gazebo-models x500_base DAE to a reduced FLU mesh (metres).
Dependencies: pycollada, numpy, fast-simplification. See THIRD_PARTY_LICENSES.md.
"""
import sys
from pathlib import Path
import collada
import fast_simplification
import numpy as np

def convert(src,dst):
    dae=collada.Collada(str(src))
    tris=[]
    for geo in dae.scene.objects('geometry'):
        for p in geo.primitives():
            if hasattr(p,'triangleset'):
                p=p.triangleset()
            if hasattr(p,'vertex_index') and p.vertex_index.ndim==2 and p.vertex_index.shape[1]==3:
                tris.append(p.vertex[p.vertex_index])
    points,indices=np.unique(np.concatenate(tris).reshape(-1,3),axis=0,return_inverse=True)
    points=points.astype(float)*[-1,-1,1]+[0,0,.025]
    print(len(points),points.min(axis=0),points.max(axis=0),flush=True)
    pts,faces=fast_simplification.simplify(points,indices.reshape(-1,3).astype(np.int32),target_count=18000)
    xyz=pts[faces]
    a,b,c=xyz.transpose(1,0,2)
    n=np.cross(b-a,c-a)
    length=np.linalg.norm(n,axis=1)
    valid=length>1e-12
    data=np.zeros(valid.sum(),dtype=[('normal','<3f'),('points','<9f'),('attr','<H')])
    data['normal']=n[valid]/length[valid,None]
    data['points']=xyz[valid].reshape(-1,9)
    dst.write_bytes(b'PX4 X500 base, Rudis Laboratories BSD-3-Clause, simplified'.ljust(80)+len(data).to_bytes(4,'little')+data.tobytes())

if __name__=='__main__':
    convert(Path(sys.argv[1]),Path(sys.argv[2]))
