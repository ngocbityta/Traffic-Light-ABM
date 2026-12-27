"""Gia tri cho muc 7.4 va 7.6, tinh tu tung luot chay (bang_v5.nang_luc_luot, gia_tri_v5b.do_ben, so_buoc)."""
import numpy as np
f = lambda x, d=0: f"{x:,.{d}f}".replace(",", "{,}")
dau = lambda x, d=1: ("$-$" if round(x, d) < 0 else "") + f"{abs(x):.{d}f}"
CHU = ("none", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine", "ten", "eleven", "twelve")


def nang_luc_so(nl, hcm, xe, so):
    q = nl[nl.he > 1]; A, B = q[q.quy == 'full'], q[q.quy == 'strict']; assert len(A) == len(B), (len(A), len(B))
    g = A[A.khoa == 0].merge(B[B.khoa == 0], on=['he', 'v', 's'], suffixes=('_a', '_b')); so.dat(CapHcm=f(round(hcm, -1)), CapVid=f(round(xe, -1)), CapRuns=len(A), CapLockA=int(A.khoa.sum()), CapLockS=int(B.khoa.sum()), CapMaxA=f(round(A.trai.max(), -1)), CapMaxS=f(round(B.trai.max(), -1)),
           CapLess=f(100 * (1 - g.trai_b.sum() / g.trai_a.sum())), CapPairs=CHU[len(g)]); return g


def do_ben_so(d, sb, so):
    r = lambda k, i: (d[k].min(), d[k].max())[i]; so.dat(NbSets=len(d), RbStandLo=dau(r('dD', 0)), RbStandHi=dau(r('dD', 1)), RbThrLo=dau(r('dT', 0)), RbThrHi=dau(r('dT', 1)), RbLeftLo=dau(r('dL', 0)), RbLeftHi=dau(r('dL', 1)), RbDatLo=int(d.dat.min()), RbDatHi=int(d.dat.max()), RbKet=int(d.ket_strict.sum()), RbKetF=int(d.ket_full.sum()))
    z = lambda k: np.abs(sb[k + '_moi'] - sb[k + '_goc']).max(); tran = lambda x: f(np.ceil(x * 10 - 1e-6) / 10, 1); so.dat(NumStand=tran(z('trai_dung_s')), NumMed=tran(max(z('med_LVL_L'), z('med_LVL_T'))))
