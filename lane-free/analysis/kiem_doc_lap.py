"""Kiem tra DOC LAP luat 'ai toi truoc di truoc' tu CSV goc; khong dung ma do cua bai."""
import sys, glob, numpy as np, pandas as pd
goc=sys.argv[1]
nhom={'gio1':['12h30_12h50','12h50_13h10','13h10_13h30'],'gio2':['13h30_13h50','13h50_14h00','14h00_14h20','14h20_14h30']}
V0={'T':8.0,'L':5.5}; A=1.8
def doc(clip):
    import os
    d=f'{goc}/output_trajectories_{clip}'
    f=max(glob.glob(d+'/*.csv'),key=lambda p: os.path.getsize(p))
    D=pd.read_csv(f,usecols=['cid','veh_type','time_sec','x_m','y_m','entry_arm','exit_arm'])
    return D.sort_values(['cid','time_sec'])
def ve(D,vao,ra):
    out=[]
    for cid,g in D[(D.entry_arm==vao)&(D.exit_arm==ra)].groupby('cid'):
        t=g.time_sec.to_numpy(); 
        if len(t)<20: continue
        k=np.ones(11)/11; pad=lambda a: np.convolve(np.r_[[a[0]]*5,a,[a[-1]]*5],k,'valid')
        x,y=pad(g.x_m.to_numpy()),pad(g.y_m.to_numpy())
        s=np.r_[0,np.cumsum(np.hypot(np.diff(x),np.diff(y)))]
        out.append((cid,t,x,y,s))
    return out
def thoi_gian(d,v,v0):
    if d<=0: return 0.0
    v=min(v,v0); da=(v0*v0-v*v)/(2*A)
    if d>=da: return (v0-v)/A+(d-da)/v0
    return (-v+np.sqrt(v*v+2*A*d))/A
def cap(D):
    R=[]
    for (li,lo),(ti,to) in ((('NE','SE'),('SW','NE')),(('SW','NW'),('NE','SW'))):
        L=ve(D,li,lo); T=ve(D,ti,to)
        for cL,tL,xL,yL,sL in L:
            for cT,tT,xT,yT,sT in T:
                if tT[-1]<tL[0]-6 or tT[0]>tL[-1]+6: continue
                # diem hai duong gan nhau nhat (thua 2 diem mot de nhanh, roi tinh ky)
                dx=xL[::2,None]-xT[None,::2]; dy=yL[::2,None]-yT[None,::2]; q=dx*dx+dy*dy
                i,j=np.unravel_index(q.argmin(),q.shape)
                if q[i,j]>1.5**2: continue
                i0,i1=max(0,2*i-3),2*i+4; j0,j1=max(0,2*j-3),2*j+4
                q=(xL[i0:i1,None]-xT[None,j0:j1])**2+(yL[i0:i1,None]-yT[None,j0:j1])**2
                a,b=np.unravel_index(q.argmin(),q.shape)
                if q[a,b]>0.9**2: continue
                i,j=i0+a,j0+b; a_,b_=tL[i],tT[j]
                if abs(a_-b_)>=6: continue
                t0=min(a_,b_)-3.5
                if t0<tL[0]+.3 or t0<tT[0]+.3: continue
                def con(t,s,t0,k):
                    s0=np.interp(t0,t,s); v=(np.interp(t0+.0,t,s)-np.interp(t0-.5,t,s))/.5
                    return s[k]-s0, v
                dL,vL=con(tL,sL,t0,i); dT,vT=con(tT,sT,t0,j)
                R.append((a_<b_, thoi_gian(dT,vT,V0['T'])-thoi_gian(dL,vL,V0['L']), dT-dL))
    return R
def logit(x,y):
    X=np.c_[np.ones_like(x),x]; b=np.zeros(2)
    for _ in range(50):
        p=1/(1+np.exp(-X@b)); W=p*(1-p)+1e-9; d=np.linalg.solve((X.T*W)@X,X.T@(y-p)); b+=d
        if abs(d).max()<1e-8: break
    return b
kq={}
for h,cl in nhom.items():
    R=[]
    for c in cl: R+=cap(doc(c)); print(h,c,len(R),flush=True)
    kq[h]=np.array(R,float)
b=logit(kq['gio1'][:,1],kq['gio1'][:,0])
for h,R in kq.items():
    y=R[:,0]==1; p=(b[0]+b[1]*R[:,1])>0
    print(h,'so lan gap',len(y),'| re trai truoc %.1f%%'%(100*y.mean()),'| lead doan dung %.1f%%'%(100*(p==y).mean()),'| luat doan dung %.1f%%'%(100*(~y).mean()),'| can bang o lead %.2f s'%(-b[0]/b[1]))
    g=abs(R[:,1]+b[0]/b[1])<1; print('   gan can bang (<1 s): %.0f%% so lan, lead %.1f%%, luat %.1f%%'%(100*g.mean(),100*(p==y)[g].mean(),100*(~y)[g].mean()))
