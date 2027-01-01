"""Records the flights of the website, from the folder of the repository:

    python website/record/flights.py

It flies published policies as training/evaluate.py does, with the same seed, and writes the
places and attitudes of the vehicles. It needs NumPy and the package `rustaerial`.
"""
import sys,json; sys.path.insert(0,'training')
import numpy as np, rustaerial
from pathlib import Path
from evaluate import Policy
def quat(R):  # rows: body axes in the world -> w x y z
    M=R.T; w=np.sqrt(max(0,1+M[0,0]+M[1,1]+M[2,2]))/2; x=np.sqrt(max(0,1+M[0,0]-M[1,1]-M[2,2]))/2; y=np.sqrt(max(0,1-M[0,0]+M[1,1]-M[2,2]))/2; z=np.sqrt(max(0,1-M[0,0]-M[1,1]+M[2,2]))/2
    q=np.array([w,np.copysign(x,M[2,1]-M[1,2]),np.copysign(y,M[0,2]-M[2,0]),np.copysign(z,M[1,0]-M[0,1])]); return q/np.linalg.norm(q)
def fly(task,envs,hertz,place,extra=None,seed=1_000_000):
    b=rustaerial.Batch(task,envs,seed=seed,autoreset='disabled'); p=Policy.load(Path(f'training/results/{task}/1/policy.npz'))
    names=[f.name for f in b.observation_fields]; sc=np.array([f.scale for f in b.observation_fields]); every=round(1/hertz/b.action_time)
    c=[f.name for f in b.command_fields]; P=[];Q=[];X=[];ok=np.ones(envs,bool); n=0
    col=lambda o,k:o[:,:,names.index(k)]
    while True:
        if n%every==0:
            o=b.observations/sc; R=np.stack([np.stack([col(o,f'attitude/{a}_{k}') for k in 'xyz'],-1) for a in 'xyz'],-2)
            P.append(place(o,names,R,b.commands,c)); Q.append([[quat(r) for r in e] for e in R])
            if extra: X.append(extra(o,names,b.commands,c,b))
        b.step(p(b.observations)); n+=1; ok&=~b.ended
        if b.timed_out.any() and (b.timed_out|~ok).all(): break
        if n*b.action_time>20: break
    return np.array(P),np.array(Q),X,ok,b
vec=lambda o,names,pre:np.stack([o[:,:,names.index(f'{pre}/{k}')] for k in 'xyz'],-1)
cv=lambda m,c,pre:np.stack([m[:,:,c.index(f'{pre}{k}')] for k in 'xyz'],-1)
def save(name,hertz,P,Q,**more):
    # q and -q are one attitude: keep neighbours near each other.
    for i in range(1,len(Q)):
        s=np.sign((Q[i]*Q[i-1]).sum(-1,keepdims=True)); s[s==0]=1; Q[i]*=s
    d=dict(hertz=hertz,steps=len(P),vehicles=P.shape[1],position_mm=np.round(P*1000).astype(int).ravel().tolist(),attitude_1e4=np.round(Q*1e4).astype(int).ravel().tolist(),**more)
    Path(f'website/public/data/{name}.json').write_text(json.dumps(d,separators=(',',':'))); print(name,P.shape,'size',Path(f'website/public/data/{name}.json').stat().st_size)
def race():
    # the gate in body axes, with the convention checked by the second gate
    def place(o,n,R,m,c):
        g=np.stack([o[:,:,n.index(f'gates/{k}1')] for k in 'xyz'],-1); return cv(m,c,'gates/')-np.einsum('eaij,eai->eaj',R,g)
    def check(o,n,m,c,b):
        R=np.stack([np.stack([o[:,:,n.index(f'attitude/{a}_{k}')] for k in 'xyz'],-1) for a in 'xyz'],-2)
        g2=np.stack([o[:,:,n.index(f'gates/{k}2')] for k in 'xyz'],-1); w2=np.stack([m[:,:,c.index(f'gates/{k}1')] for k in 'xyz'],-1)
        alt=w2-np.einsum('eaij,eai->eaj',R,g2); d=np.abs(alt-place(o,n,R,m,c)).max(axis=(1,2)); return d,m[:,0,c.index('gates/passes')].copy()
    P,Q,X,ok,b=fly('race',12,25,place,check)
    print('two gates agree within',max(x[0].max() for x in X),'m'); pick=[i for i in range(12) if ok[i]][:5]
    gates=[int(X[-1][1][i]) for i in pick]; print('gates passed',gates,'steps',len(P))
    save('race',25,P[:,pick,0],Q[:,pick,0],gates=gates)
def formation():
    P,Q,X,ok,b=fly('formation',3,10,lambda o,n,R,m,c:cv(m,c,'formation/')-vec(o,n,'target_offset'),lambda o,n,m,c,b:np.abs(vec(o,n,'target_offset')).max())
    print('ok',ok,'start',P[0,0,0],'offset at the end',X[-1]); e=int(np.argmax(ok)); save('formation',10,P[:,e],Q[:,e])
def slung():
    L=lambda o,n,m,c:cv(m,c,'load/')
    P,Q,X,ok,b=fly('slung_load',6,25,lambda o,n,R,m,c:cv(m,c,'load/')-vec(o,n,'load'),lambda o,n,m,c,b:(L(o,n,m,c).copy(),cv(m,c,'goal/').copy()))
    l=np.array([x[0] for x in X])[:,:,0]; r=np.linalg.norm(l-P[:,:,0],axis=-1); print('rope',r.min(),r.max(),ok)
    l=l[:,:3]; save('slung_load',25,P[:,:3,0],Q[:,:3,0],load_mm=np.round(l*1000).astype(int).ravel().tolist(),goal_mm=np.round(X[-1][1][:3,0]*1000).astype(int).ravel().tolist())
def motor():
    task=rustaerial.load_task('motor_failure')
    P,Q,X,ok,b=fly('motor_failure',6,25,lambda o,n,R,m,c:cv(m,c,'position/')-vec(o,n,'target_offset'))
    print(ok,P[-1,:,0]); save('motor_failure',25,P[:,:3,0],Q[:,:3,0])
for f in (race,formation,slung,motor): f()
