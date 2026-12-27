"""Do them nhung dieu nguoi xem nhin thay: xe re trai tien ra xa the nao, dung may lan, nhan khe bao nhieu, chay co muot khong."""
import numpy as np, pandas as pd
import do_chi_so_tu_quy_dao as Q
C0=np.array([52.44,32.19]); TAU=np.array([1,2,3,4,6,8,10,12,15,20.])
def luoi(X,b=.2):
    """dua ve cung nhip 0,2 s"""
    D=X['D']; dt=X.get('dt',.1)
    if dt<.15: D=D[(np.round(D.t*10).astype(int)%2)==0]
    return D
def tien(X,arms=('NE','SW'),mv='L',cls=None):
    V=X['V'];L=X['L']; T=V[(V.vao>=0)&(V.vao<L-25)&V.arm.isin(arms)&(V.move==mv)&V.tt.notna()]
    if cls: T=T[T.cls==cls]
    D=luoi(X); D=D[D.cid.isin(T.index)]; r=[]; vao=T.vao; ra=T.tout
    for c,g in D.groupby('cid'):
        t=g.t.values; s=g.s.values; i=np.argmin(np.abs(t-vao[c])); s0=np.interp(vao[c],t,s); r.append(np.interp(np.minimum(vao[c]+TAU,ra[c]),t,s)-s0)
    return np.array(r) if r else np.zeros((0,len(TAU)))
def lan_dung(X,arms=('NE','SW'),mv='L',nguong=.5,it=.6):
    """so lan dung (v<0,5 m/s it nhat 0,6 s) cua moi xe trong nut"""
    V=X['V'];L=X['L']; T=V[(V.vao>=0)&(V.vao<L)&V.arm.isin(arms)&(V.move==mv)&V.tt.notna()]; D=luoi(X); D=D[D.cid.isin(T.index)]; n=[]
    for c,g in D.groupby('cid'):
        h=(g.t.values>=T.vao[c])&(g.t.values<=T.tout[c]); d=(np.abs(g.v.values[h])<nguong).astype(int); k=np.diff(np.r_[0,d,0]); a=np.where(k==1)[0];b=np.where(k==-1)[0]; n.append(int(((b-a)*.2>=it).sum()))
    return np.array(n)
def khe_nhan(X):
    """khe thoi gian cua dong di thang ma xe re trai chui qua (xe truoc - xe sau tai cho cat)"""
    out=[]
    for a in ('NE','SW'):
        try: z=Q.xung_dot(X,a)
        except Exception: continue
        if not len(z): continue
        d=(z.tj-z.ti).values; i=z.i.values; o=pd.DataFrame(dict(i=i,d=d)); s=o[o.d>0].groupby('i').d.min(); t=-o[o.d<0].groupby('i').d.max(); out+=list((s+t).dropna().values)
    return np.array(out)
def muot(X,b=.2,w=5):
    """gia toc doc, gia toc ngang, do giat (jerk) trong nut, tinh tu vi tri da lam tron 1 s nhu nhau cho ca hai ben"""
    D=luoi(X); D=D[(np.abs(D.x-C0[0])<24)&(np.abs(D.y-C0[1])<24)]; V=X['V']; ker=np.ones(w)/w; A=[];B=[];J=[];Y=[]
    for c,g in D.groupby('cid'):
        if len(g)<20 or np.abs(np.diff(g.t.values)-b).max()>.05: continue
        x=np.convolve(g.x.values,ker,'valid');y=np.convolve(g.y.values,ker,'valid'); vx=np.gradient(x,b);vy=np.gradient(y,b); v=np.hypot(vx,vy); ax=np.gradient(vx,b);ay=np.gradient(vy,b); m=v>1
        if m.sum()<8: continue
        al=(ax*vx+ay*vy)/np.maximum(v,.5); an=(ay*vx-ax*vy)/np.maximum(v,.5); jx=np.gradient(ax,b);jy=np.gradient(ay,b); m[:2]=False;m[-2:]=False; A+=list(np.abs(al[m]));B+=list(np.abs(an[m]));J+=list(np.hypot(jx,jy)[m])
    q=lambda z:[float(np.quantile(z,p)) for p in (.5,.85,.95)] if len(z) else [np.nan]*3
    return dict(doc=q(A),ngang=q(B),giat=q(J))
def tat_ca(X):
    r=dict(tien=tien(X),dung=lan_dung(X),khe=khe_nhan(X),muot=muot(X)); return r
def gop(R):
    t=np.vstack([r['tien'] for r in R]); d=np.concatenate([r['dung'] for r in R]); k=np.concatenate([r['khe'] for r in R]); m={}
    m['tien']=t.mean(0); m['tien_med']=np.median(t,0); m['dung0']=100*(d==0).mean(); m['dung1']=100*(d==1).mean(); m['dung2']=100*(d>=2).mean(); m['khe']=np.quantile(k,[.15,.5,.85]) if len(k) else np.full(3,np.nan)
    for n in ('doc','ngang','giat'): m[n]=np.mean([r['muot'][n] for r in R],0)
    return m

BAND=dict(NE=14.0,SW=14.0,NW=6.0,SE=10.0); PHA_={'NE':0,'SW':0,'NW':1,'SE':3}; NH_=('NE','SW','NW','SE')
VM2=dict(NE=(67.18,51.32),SW=(38.57,13.84),NW=(75.4,18.9),SE=(28.33,47.93)); VU2=dict(NE=(-.4415,-.8973),SW=(.4097,.9122),NW=(-.8758,.4826),SE=(.8313,-.5558))
def con_lai(X,den,L,taus=(0,10,30,60),xa=None):
    """so xe con truoc vach (trong dai camera nhin thay) luc vua het xanh + vang va sau do 10, 30, 60 s; den: (bat, tat) theo gio cua X"""
    D=X['D'];V=X['V']; r={}
    for a in NH_:
        b=xa or BAND[a]; d=D[D.cid.isin(V.index[(V.arm==a)])]; al=(d.x.values-VM2[a][0])*VU2[a][0]+(d.y.values-VM2[a][1])*VU2[a][1]; m=(al>-b)&(al<=0); t=d.t.values[m]; g=den[PHA_[a]]; R=[]
        for k,(on,off) in enumerate(g):
            te=off+4; nx=g[k+1][0] if k+1<len(g) else 1e9
            if te<0 or te+taus[-1]>L or te+taus[-1]>nx+4: continue
            q=[]
            for ta in taus: h=np.abs(t-te-ta)<.26; q.append(h.sum()/max(1,len(np.unique(np.round(t[h],1)))))
            R.append(q)
        r[a]=np.array(R).reshape(-1,len(taus))
    return r
