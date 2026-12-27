"""python run/chay_lo.py batch.json : run the simulator and measure every run with the code that is also applied to the video.
batch.json: {so: path of the compiled library, n: parallel processes, thu: output folder, viec: [[name, parameters, clip, seed, folder for trajectories or null, demand factor]],
trai: true if the demand factor multiplies the left turners from LVL only}"""
import sys, json, time, os, random, ctypes, multiprocessing as mp
from pathlib import Path
H=Path(__file__).resolve().parent; sys.path[:0]=[str(H.parent/'simulator'),str(H.parent/'analysis')]
import numpy as np, pandas as pd, mo_phong as MP, do_chi_so_tu_quy_dao as Q, danh_gia as DG, chi_so_nhin as CS
LX=np.array(['MC','CAR','HV']); NHx=np.array(MP.NH); MX=np.array(list(MP.HU)); TO=MP.RA_NHANH; TV=None; LIB=None; THU=None; KB={}; TRAI=False
def X_chuan(out,bx,kb):
    c=out[:,1].astype(int); d=pd.DataFrame(dict(cid=c,cls=LX[bx['cls'][c]],t=np.round(out[:,0]-kb['t0'],2).astype(float),x=out[:,2].astype(float),y=out[:,3].astype(float))); D=Q.lam_tron(d.sort_values(['cid','t']))
    ids=np.unique(c); arm=NHx[bx['arm'][ids]]; mv=MX[bx['mv'][ids]]; M=pd.DataFrame(dict(cls=LX[bx['cls'][ids]],arm=arm,to=[TO.get((a,m),a) for a,m in zip(arm,mv)],move=mv),index=pd.Index(ids,name='cid')); M=M[M.index.isin(D.cid.unique())]
    dn=kb['den']; ON={k:np.array([a for a,_ in dn[i]])-kb['t0'] for k,i in (('LVL',0),('NW',1),('SE',3))}
    return dict(D=D,V=Q.bang_xe(D,M,Q.VACH),ON=ON,L=float(kb['dai']),K=Q.KV,N=Q.VACH)
def them_trai(v,s,nhan):
    """every added left turner arrives within 10 s of an observed one and is of the same class"""
    kb=MP.kich_ban(v,s,1.0); them=[]
    for nh in ('NE','SW'):
        r=random.Random(f'xe-re-trai-them:{s}:{nh}')
        for x in [x for x in kb['xe'] if x[1]==nh and x[3]=='L']:
            n=int(nhan-1)+(r.random()<(nhan-1)-int(nhan-1)); them+=[(min(max(.1,x[0]+r.uniform(-10,10)),kb['tend']-1),*x[1:]) for _ in range(n)]
    kb['xe']=sorted(kb['xe']+them,key=lambda x:(x[0],x[1])); return kb
def mot(a):
    ten,ts,v,s,luu,nhan=a; t=time.time(); kb=KB.get((v,s,nhan)) or (them_trai if TRAI else MP.kich_ban)(v,s,nhan); out,bx,st,rc=MP.chay(kb,TV,ts,s,LIB); st=[float(z) for z in st]; may=time.time()-t; goc=THU/f'{ten}_{v}_{s}.npz'
    if luu: np.savez_compressed(Path(luu)/f'{ten}_{v}_{s}.npz',out=out[:,:7].astype(np.float32),**{k:np.asarray(z) for k,z in bx.items()},t0=kb['t0'],dai=kb['dai'])
    if rc!=3:
        X=X_chuan(out,bx,kb); del out; den=[[(p-kb['t0'],q-kb['t0']) for p,q in x] for x in kb['den']]; r=DG.tho(X,True); r['them']=CS.tho_them(X,den)
        r['phu']=dict(mang=[float(st[0])*.1/float(kb['tend'])*float(kb['dai']),0.0,0.0],L=float(kb['dai']),t_ket=None,audit=dict(contacts=0,removed=float(st[3]),vehicle_steps=float(st[0]),steps=float(st[0]),cham=float(st[1]),manh=float(st[2]),lau=float(st[6]),dungtb=float(st[5])/max(1.0,float(kb['tend']))),vong=float(st[13]),phut=float(kb['tend'])/60)
        json.dump(r,open(str(goc)+'.tho.json','w'))
    else: json.dump(dict(ket=st[10]-kb['t0'],phu=dict(L=float(kb['dai']),t_ket=st[10]-kb['t0'],audit=dict(contacts=0,removed=st[3]))),open(THU/f'{ten}_{v}_{s}.ket.json','w'))
    return ten,v,s,rc,round(st[6],1),st[3],round(may),round(time.time()-t)
if __name__=='__main__':
    c=json.load(open(sys.argv[1])); R=H.parent; TRAI=bool(c.get('trai')); THU=R/c['thu']; THU.mkdir(parents=True,exist_ok=True); LIB=ctypes.CDLL(str(R/c['so'])); LIB.ten_tham_so.restype=ctypes.c_char_p; LIB.chay.restype=ctypes.c_int; LIB.ten=LIB.ten_tham_so().decode().split(); TV=MP.duong_mau(); t=time.time()
    viec=[tuple(x) for x in c['viec'] if not (THU/f'{x[0]}_{x[2]}_{x[3]}.npz.tho.json').exists() and not (THU/f'{x[0]}_{x[2]}_{x[3]}.ket.json').exists()]; print(len(viec),'runs to do',flush=True)
    with mp.get_context('fork').Pool(c.get('n',2),maxtasksperchild=1) as p:
        for i,r in enumerate(p.imap(mot,viec,chunksize=1)): print(i+1,'/',len(viec),*r,round(time.time()-t),flush=True)
    print('DONE',round(time.time()-t),'s',flush=True)
