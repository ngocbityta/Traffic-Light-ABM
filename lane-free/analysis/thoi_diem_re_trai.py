"""Xe re trai tu LVL cat dong nguoc chieu luc nao trong pha xanh, so voi HCM (muc 3.3 va 7.4).
Can: NEN (du lieu quy dao), MP (mo_phong), PCU, d_ (bang den), Bx (bang xe), T2 (thoi diem qua moc 31 m)."""
import math
import numpy as np, pandas as pd


def thoi_diem(X, kb, moc=(16,20,25)):
    D=X['D'].sort_values(['cid','t']); V=NEN['LT'].bang(X); L=V[V.arm.isin(['NE','SW'])&(V.move=='L')&V.tin.notna()&(V.tin>=0)&(V.tin<X['L'])]; g=[(a-kb['t0'],b-kb['t0']) for a,b in kb['den'][0]]; o=[]
    G=dict(list(D[D.cid.isin(L.index)].groupby('cid')))
    for cid,r in L.iterrows():
        q=G.get(cid); 
        if q is None: continue
        t=q.t.values; s=q.s.values; s0=np.interp(r.tin,t,s); d=dict(cid=cid,cls=r.cls,arm=r.arm,tin=r.tin)
        for m in moc: k=np.searchsorted(s,s0+m); d[f't{m}']=t[k] if k<len(t) else np.nan
        j=[i for i,(a,b) in enumerate(g) if a-6<=r.tin]; 
        if not j: continue
        a,b=g[j[-1]]; d.update(g0=a,g1=b,ck=j[-1]); o.append(d)
    return pd.DataFrame(o)


def hcm_phan(TT, X_, moc='t31'):
    """PCU/gio cua tung nhanh theo ba giai doan cua pha xanh: hang nguoc chieu dang thoat, phan con lai, sau khi het xanh; va phan tuong ung cua HCM (cung cach tinh nhu bai_so_lieu.nhu_cau)."""
    o=[]
    for k,v in enumerate(NEN['G1'],1):
        X=X_[k]; V=Bx[v]; V=V[V.tin.notna()]; h=X['L']/3600; dd=d_[(d_.video==v)&(d_.den=='LVL')]; G=pd.to_numeric(dd.xanh_tron5_s,errors='coerce').dropna().mean(); x=dd[dd.bat_xanh_s.notna()].bat_xanh_s.astype(float).diff().dropna().mean()
        for a,op in (('NE','SW'),('SW','NE')):
            vv=V[(V.arm==op)&(V.move=='T')].cls.map(PCU).sum()/h; q=vv*(x-G+2)/(3*1900-vv)+2; s=vv*math.exp(-vv*4.5/3600)/(1-math.exp(-vv*2.5/3600)); z=TT[(TT.doan==v)&(TT.arm==a)]; r=z[moc]-z.g0; e=z[moc]-z.g1
            o.append(dict(doan=v,arm=a,xanh=G,ck=x,doi=vv,q=q,s=s,hcm_giua=s*max(0,G-q)/x,hcm_cuoi=2*3600/x,hang=z.pcu[r<q].sum()/h,giua=z.pcu[(r>=q)&(e<=0)].sum()/h,cuoi=z.pcu[e>0].sum()/h, xe_hang=(r<q).sum()/h, xe_giua=((r>=q)&(e<=0)).sum()/h, xe_cuoi=(e>0).sum()/h, tong=z.pcu.sum()/h))
    return pd.DataFrame(o)
