"""Build the joint path by integrating the translational unit twist at 0.25 mm resolution."""
import numpy as np, xml.etree.ElementTree as et, sys
from scipy.spatial.transform import Rotation as Rot
from pathlib import Path
D=Path(__file__).resolve().parent
urdf=et.parse('yumi.urdf')
q0={k:np.deg2rad(float(x)) for k,x,_ in map(str.split,(D/'reference.txt').read_text().splitlines())}
def pose(q):
    p=np.zeros(3); A=np.eye(3);J=np.zeros((6,7)); ps=np.zeros((3,7))
    for i,t,B in frames:
        p+=A@t;A=A@B
        if i>=0:
            ps[:,i]=p; J[3:,i]=A[:,2]
            A=A@Rot.from_rotvec([0,0,q[i]]).as_matrix()
    J[:3]=np.cross(J[3:].T,p-ps.T).T
    return p,A,J
def tangent(q):
    _,_,J=pose(q)
    assert np.linalg.svd(J,compute_uv=False)[-1]>.10
    return J.T@np.linalg.solve(J@J.T+1e-9*np.eye(6),np.r_[direction*.001,[0]*3])
def step(q,h):
    v=tangent(q)
    return q+h*tangent(q+h*.5*v)
def cpp(xs):
    return '{'+','.join(f'{x:.17g}' for x in xs)+'}'
def table(B):
    return '{'+','.join(cpp(row) for row in B)+'}'
with open('path.hpp','w') as out:
    out.write('#pragma once\nnamespace grid {\n')
    paths=[];geom=[]
    for a,side in enumerate('lr'):
        direction=np.array([0,.8*(-1)**a,.6])
        frames=[]
        for n in (1,2,7,3,4,5,6,0):
            name=f'yumi_joint_{n}_{side}' if n else f'yumi_link_7_{side}_joint'
            j=urdf.find(f'joint[@name="{name}"]')
            if n:assert j.find('axis').get('xyz')=='0 0 1'
            x=j.find('origin')
            frames.append((n-1,np.fromstring(x.get('xyz'),sep=' '),Rot.from_euler('xyz',np.fromstring(x.get('rpy'),sep=' ')).as_matrix()))
        geom.append(np.array([np.r_[t,B.reshape(-1)] for i,t,B in frames]))
        Q=np.array([q0[f'yumi_joint_{i}_{side}'] for i in range(1,8)])
        p0,R0,_=pose(Q)
        qs=[Q]
        for i in range(448):qs.append(step(qs[-1],.25))
        for i in range(24):qs.insert(0,step(qs[0],-.25))
        qs=np.array(qs)
        for i,q in enumerate(qs):
            p,A,J=pose(q)
            assert np.linalg.norm(p-p0-direction*(i-24)*.00025)<1e-6
            assert np.linalg.norm(A-R0)<1e-5
        paths.append(qs-Q)
        peak=np.max(np.abs(np.rad2deg(np.diff(qs,axis=0))/.25*15))
        print(side,'100 mm dq (deg)',np.round(np.rad2deg(qs[424]-Q),3),'peak deg/s',round(peak,4))
        assert peak<3.2
    out.write('constexpr double geometry[2][8][12]={'+','.join(map(table,geom))+'};\n')
    out.write('constexpr double path[2][473][7]={'+','.join(map(table,paths))+'};\n')
    out.write('}\n')
np.savetxt('path.tsv',np.column_stack([np.arange(-6,112.01,.25),*map(np.rad2deg,paths)]),fmt='%.10f')
# Use the high tier only in the middle section. Check the adjacent grid
# segments too so rounding a boundary cannot omit a peak.
for side,qs in zip('lr',paths):
    dv=np.rad2deg(np.diff(qs,axis=0))/.25
    for high in (False,True):
        v,limit,part=(30.,5.1,dv[211:433]) if high else (15.,3.2,dv)
        peak=np.max(np.abs(part)*v,axis=0)
        accel=np.max(np.abs(part)*35.,axis=0)+np.max(np.abs(np.diff(part,axis=0))/.25*v*v,axis=0)
        assert max(peak)<limit and max(accel)<10.
        for j in range(1,8):
            b=urdf.find(f'joint[@name="yumi_joint_{j}_{side}"]/limit')
            assert np.deg2rad(limit)<float(b.get('velocity'))
        print(side,'tier',v,'joint peak',peak.round(4),'conservative acceleration',round(max(accel),4))
