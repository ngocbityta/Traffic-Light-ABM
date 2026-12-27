"""python run/kiem_tra.py cham <trajectories.npz>... : do two bodies touch in any recorded frame?
python run/kiem_tra.py tai out.json [n] : hour 1 with 25 % more vehicles, two seeds per clip: does the junction lock?"""
import sys, json, time, ctypes, multiprocessing as mp
from pathlib import Path
H=Path(__file__).resolve().parent; sys.path[:0]=[str(H.parent/'simulator')]
import numpy as np, mo_phong as MP
def cham(f):
    K=ctypes.CDLL(str(H.parent/'kiem_cham.so')); K.kiem.restype=None; z=np.load(f); o=z['out'].astype(float); c=z['cls'][o[:,1].astype(int)].astype(np.int32); t=np.round(o[:,0]*10).astype(int); assert (np.diff(t)>=0).all(); off=np.r_[0,np.flatnonzero(np.diff(t))+1,len(t)].astype(np.int64)
    P=lambda a,ty: np.ascontiguousarray(a).ctypes.data_as(ctypes.POINTER(ty)); ra=np.zeros(4); x,y,h=(np.ascontiguousarray(o[:,k]) for k in (2,3,4)); K.kiem(ctypes.c_long(len(off)-1),P(off,ctypes.c_long),P(x,ctypes.c_double),P(y,ctypes.c_double),P(h,ctypes.c_double),P(c,ctypes.c_int),P(ra,ctypes.c_double)); return dict(tep=Path(f).name,khung=len(off)-1,ho_nho_nhat_mm=round(ra[0]*1000,2),cap=int(ra[1]),gan=int(ra[2]),cham=int(ra[3]))
TV=LIB=TS=None
def tai(a):
    v,s,tl=a; kb=MP.kich_ban(v,s); r=np.random.default_rng([s,99]); xe=list(kb['xe'])
    if tl>1: th=[x for x in xe if r.random()<tl-1]; xe=sorted(xe+[(x[0]+float(r.uniform(-8,8)),)+tuple(x[1:]) for x in th],key=lambda x:x[0]); xe=[(max(0.0,x[0]),)+tuple(x[1:]) for x in xe]; xe.sort(key=lambda x:x[0]); kb['xe']=xe
    t=time.time(); out,bx,st,rc=MP.chay(kb,TV,TS,s,LIB); return dict(v=v,s=s,tl=tl,rc=rc,go=float(st[3]),nut=float(st[6]),n=len(xe),may=round(time.time()-t))
if __name__=='__main__':
    if sys.argv[1]=='cham':
        for f in sys.argv[2:]: print(json.dumps(cham(f)),flush=True)
    else:
        LIB=ctypes.CDLL(str(H.parent/'luon.so')); LIB.ten_tham_so.restype=ctypes.c_char_p; LIB.chay.restype=ctypes.c_int; LIB.ten=LIB.ten_tham_so().decode().split(); TV=MP.duong_mau(); TS=json.load(open(H/'khoa_Z4.json'))['tham_so']; R=[]
        with mp.get_context('fork').Pool(int(sys.argv[3]) if len(sys.argv)>3 else 2,maxtasksperchild=1) as p:
            for r in p.imap(tai,[(v,s,1.25) for s in (101,102) for v in MP.DOAN[:3]],chunksize=1): R.append(r); json.dump(R,open(sys.argv[2],'w')); print(json.dumps(r),flush=True)
    print('XONG')
