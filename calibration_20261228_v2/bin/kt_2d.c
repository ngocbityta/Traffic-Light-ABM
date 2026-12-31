/* Mo hinh doi chung 2D: Kanagaraj & Treiber (2018), Physica A 509, 1-11 (MTM), dua vao nut giao.

   Giu nguyen theo bai goc (so phuong trinh cua ban arXiv:1805.05076):
     - doc:   dv/dt = a_free(v) + alpha(dy)*a_int voi xe tuong tac manh nhat, pt (2), (6)-(8); mo hinh bam xe la ACC (IDM cai tien)
     - ngang: dw/dt = (w0 - w)/tau, pt (12); w0 = tong w0_ij, pt (13), (15), (16); xe phia sau co trong so p; |w| <= v*tan(theta)
     - mep duong: pt (9), (11); den do, vach dung: xe ao dung yen chan het be rong
   Phai them, vi bai goc chi xet cac xe chay cung chieu:
     - truc duong cua moi xe = duong mau (cung thu vien duong mau gio 1 voi mo hinh cua bai); dx, dy do doc va ngang truc nay
     - luc ngang keo ve duong mau (KQ), ung voi thanh phan chien thuat g_self ma bai goc de trong
     - hai duong cat nhau: LUAT = 0 khong co quy tac, ca hai cung tranh (xe ao o cho cat, nhan SHR);
                           LUAT = 1 xe re/quay dau nhuong xe di thang nguoc chieu; LUAT = 2 ai toi truoc di truoc, logit (1) cua bai
       xe phai nhuong coi cho cat la mot vach dung, tru khi qua kip truoc (TG) hay da khong dung kip
     - CHAM = 1: than xe khong duoc cham nhau (cung cach kiem tra voi luon.c: thu 1; 0,4; 0,16 buoc di)
     - xe ket trong nut: khe toi thieu nho dan (KEN), danh lai rong hon khi chay cham (THL), xe may nhich ngang (VNH), cung y voi luon.c
   Dau vao, den, cho xuat hien, xoa xe dung lau (XOA), bao khoa nut (KHOA) va dau ra: giong luon.c. */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VM 1000
#define RS 0.5
#define PL(X) X(LUAT) X(CHAM) X(V0) X(V1) X(V2) X(VSD) X(ASD) X(FHDT) X(LAGM) X(LAGS) X(SOM) X(SOS) X(SOC) X(SOCS) X(PUR) \
  X(VAP) X(VFL0) X(VFL1) X(VFH0) X(VFH1) X(VFU) X(VRA) X(AL0) X(AL1) X(AL2) X(BY) X(KVAO) X(XOA) X(KHOA) \
  X(AM0) X(AM1) X(AM2) X(B0) X(B1) X(T0) X(T1) X(S00) X(S01) X(COOL) X(BMAX) \
  X(SY) X(SYT) X(LAM) X(LDW) X(TAU) X(TH0) X(TH1) X(POL) X(BB) X(SYB) X(KQ) \
  X(TG) X(SHR) X(MGC) X(HYS) X(DB0) X(TKX) X(KEN) X(THL) X(VNH) X(TGK) X(VLUI) X(SOT) X(DONG) X(NOB) X(NOZ)
#define X(n) double n;
typedef struct { PL(X) } Par;
#undef X
#define X(n) #n " "
static const char *TEN = PL(X);
#undef X
const char *ten_tham_so(void) { return TEN; }

enum { MC, CAR, HV };
enum { MVL, MVT, MVR, MVU };
static const double LEN[3] = {1.9, 4.5, 6.5}, WID[3] = {0.70, 1.70, 2.45};
/* he so logit cua quy tac (1), uoc luong tren gio 1 (logit_new.json): re trai; quay dau */
static const double LGT[2][8] = {{-2.40, 3.36, 2.69, -1.96, -1.02, 2.76, 1.58, -0.87}, {0.28, 2.84, 1.72, -2.30, -1.46, 0.00, 0.28, -0.44}};

typedef struct {
  int id, lib, cls, arm, mv, sig, act, in, why;
  double hL, rb, x, y, c, s, v, w, a, q, ip, v0, am, lag, soff, tstop, tvao, tneo, nxo, nyo, vm;
  double tgr, tnhg, gv; int nhg, gvo, ngk;   /* go vong ket: nhuong ai, toi luc nao */
  double tdg[16];                            /* lan cuoi minh nam trong vet cua dong (nhanh, huong) nao */
  double an, wn;   /* gia toc doc va van toc ngang cua buoc nay */
} Veh;
typedef struct { const float *X, *Y; float *C, *S, *K; int n, iin, iout; } Lib;
typedef struct { short a0, a1; float t; } Cat;   /* doan cua duong minh nam trong cho cat voi duong xe kia; a0 < 0: khong cat */

static Par P; static Veh *E; static Lib *LB; static Cat *CT; static int8_t *ORD, *CHG; static double T, ST[32]; static uint64_t SEED;
static const double *GS; static const int *GN; static int GMAX; static const float *MASK; static int MX, MY; static double MX0, MY0, MD;
static int *LST, NL, *IDX; static const float *QLO, *QHI;

static inline double cl(double a, double lo, double hi) { return a < lo ? lo : (a > hi ? hi : a); }
static uint64_t mix(uint64_t z) { z += 0x9E3779B97F4A7C15ULL; z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL; z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL; return z ^ (z >> 31); }
static double u01(uint64_t a, uint64_t b) { uint64_t z = mix(mix(SEED * 1000003ULL + a) * 31ULL + b); return ((z >> 11) + 0.5) / 9007199254740992.0; }
static double toi(double d, double v, double a, double vm) {   /* giay de di d met tu toc do v, tang toc a toi vm */
  if (d <= 0) return 0; if (vm < v) vm = v; if (vm < .1) vm = .1;
  double da = (vm * vm - v * v) / (2 * a); if (d <= da) return (sqrt(v * v + 2 * a * d) - v) / a; return (vm - v) / a + (d - da) / vm; }
static int den(int h, double t, double *tr) {   /* 0 xanh, 1 vang, 2 do; tr: so giay da qua cua pha do */
  *tr = 99; if (h < 0) return 0; const double *g = GS + h * GMAX * 2;
  for (int i = GN[h] - 1; i >= 0; i--) if (g[2 * i] <= t) {
    if (t < g[2 * i + 1]) { *tr = t - g[2 * i]; return 0; } if (t < g[2 * i + 1] + 4.0) { *tr = t - g[2 * i + 1]; return 1; }
    *tr = t - g[2 * i + 1] - 4.0; return 2; }
  *tr = 0; return 2; }
static double batxanh(int h) { if (h < 0) return -1; const double *g = GS + h * GMAX * 2; double r = -1; for (int i = 0; i < GN[h]; i++) if (g[2 * i] <= T) r = g[2 * i]; return r; }
static double kexanh(int h) { const double *g = GS + h * GMAX * 2; for (int i = 0; i < GN[h]; i++) if (g[2 * i] > T) return g[2 * i]; return 1e9; }

/* ---- hinh hoc than xe: vien thuoc */
static inline double pd2(double px, double py, double ax, double ay, double ux, double uy, double iv) { double x = px - ax, y = py - ay, t = cl((x * ux + y * uy) * iv, 0, 1); x -= t * ux; y -= t * uy; return x * x + y * y; }
static double dd2(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
  double ux = bx - ax, uy = by - ay, wx = dx - cx, wy = dy - cy, iu = 1 / (ux * ux + uy * uy + 1e-9), iw = 1 / (wx * wx + wy * wy + 1e-9);
  double r1 = ux * (cy - ay) - uy * (cx - ax), r2 = ux * (dy - ay) - uy * (dx - ax), r3 = wx * (ay - cy) - wy * (ax - cx), r4 = wx * (by - cy) - wy * (bx - cx);
  if (r1 * r2 < 0 && r3 * r4 < 0) return 0;
  double m = pd2(ax, ay, cx, cy, wx, wy, iw), z = pd2(bx, by, cx, cy, wx, wy, iw); if (z < m) m = z;
  z = pd2(cx, cy, ax, ay, ux, uy, iu); if (z < m) m = z; z = pd2(dx, dy, ax, ay, ux, uy, iu); if (z < m) m = z; return m; }
static int cham(const Veh *e, double x, double y, double c, double s, const Veh *o) {
  double R = e->rb + o->rb, dx = x - o->x, dy = y - o->y, r = e->hL + o->hL; if (dx * dx + dy * dy > r * r) return 0;
  double l = e->hL - e->rb, m = o->hL - o->rb;
  return dd2(x - l * c, y - l * s, x + l * c, y + l * s, o->x - m * o->c, o->y - m * o->s, o->x + m * o->c, o->y + m * o->s) < R * R; }

/* vi tri tren duong mau */
static inline void tren(const Lib *L, double ip, double q, double *x, double *y, double *c, double *s) {
  int j = (int)ip; if (j < 0) j = 0; if (j > L->n - 2) j = L->n - 2; double u = ip - j;
  double cc = L->C[j] + u * (L->C[j + 1] - L->C[j]), ss = L->S[j] + u * (L->S[j + 1] - L->S[j]), r = 1 / sqrt(cc * cc + ss * ss + 1e-12); cc *= r; ss *= r;
  *x = L->X[j] + u * (L->X[j + 1] - L->X[j]) - q * ss; *y = L->Y[j] + u * (L->Y[j + 1] - L->Y[j]) + q * cc; *c = cc; *s = ss; }
static inline double matna(double x, double y) { int i = (int)((x - MX0) / MD), j = (int)((y - MY0) / MD); return (i < 0 || j < 0 || i >= MX || j >= MY) ? 9 : MASK[j * MX + i]; }

/* ---- mo hinh bam xe ACC (Kesting, Treiber & Helbing 2010): tu do va tuong tac */
static inline double B_(int c) { return c == MC ? P.B0 : P.B1; }
static inline double T_(int c) { return c == MC ? P.T0 : P.T1; }
static double HS = 1;   /* xe ket trong nut: khe toi thieu va thang do ngang nho dan (KEN) */
static inline double S_(int c) { return HS * (c == MC ? P.S00 : P.S01); }
static inline double tudo(double v, double v0, double a, double b) { if (v <= v0) { double z = v / v0; return a * (1 - z * z * z * z); } return -b * (1 - pow(v0 / v, 4 * a / b)); }
static double tuongtac(int cls, double s, double v, double vl, double al, double v0, double a) {   /* a_CF,int = a_CF - a_free <= 0 */
  double b = B_(cls), af = tudo(v, v0, a, b); if (s <= 0.01) return -P.BMAX - af < 0 ? -P.BMAX - af : 0;
  double sx = S_(cls) + fmax(0, v * T_(cls) + v * (v - vl) / (2 * sqrt(a * b))), z = sx / s, ai;
  if (v <= v0) ai = z >= 1 ? a * (1 - z * z) : (af < 1e-6 ? 0 : af * (1 - pow(z, 2 * a / af))); else ai = z >= 1 ? af + a * (1 - z * z) : af;
  if (P.COOL > 0) { double at = fmin(al, a), dv = v - vl, ah = (vl * dv < -2 * s * at - 1e-9) ? v * v * at / (vl * vl - 2 * s * at + 1e-9) : at - (dv > 0 ? dv * dv / (2 * s) : 0); if (ai < ah) ai = (1 - P.COOL) * ai + P.COOL * (ah + b * tanh((ai - ah) / b)); }
  if (ai < -P.BMAX) ai = -P.BMAX; double r = ai - af; return r < 0 ? r : 0; }

static double v0m(const Veh *e) {   /* toc do mong muon theo cho dung va do cong */
  const Lib *L = LB + e->lib; double vao = (L->iin - e->ip) * RS, con = (L->iout - e->ip) * RS, f = 1;
  if (e->mv != MVR) { if (vao > 10) f = P.VAP; else { double g = e->mv == MVT ? 1 : e->mv == MVU ? P.VFU : e->arm < 2 ? (e->cls == MC ? P.VFL0 : P.VFL1) : (e->cls == MC ? P.VFH0 : P.VFH1); if (con > P.VRA) f = g; if (vao > 0 && g > P.VAP) f = P.VAP; } }
  double v = e->v0 * f, al = e->cls == MC ? P.AL0 : e->cls == CAR ? P.AL1 : P.AL2; int j0 = (int)e->ip, j1 = j0 + 2 + (int)(e->v * 1.5 / RS); if (j1 > L->n - 1) j1 = L->n - 1;
  for (int j = j0; j <= j1; j++) if (L->K[j] > 1e-3) { double z = sqrt(al / L->K[j] + 2 * 1.0 * fmax(0, (j - e->ip) * RS)); if (z < v) v = z; }
  return fmax(v, .8); }

/* ---- cho cat cua hai duong mau (da lech ngang q) */
static void timcat(int ie, int io) {
  Veh *e = E + ie, *o = E + io; Cat *u = CT + (long)ie * VM + io, *w = CT + (long)io * VM + ie; u->t = w->t = (float)T; u->a0 = w->a0 = -1;
  const Lib *L = LB + e->lib, *M = LB + o->lib; double R = e->rb + o->rb + P.MGC, R2 = R * R;
  int i0 = (int)(e->ip - e->hL / RS), i1 = (int)e->ip + 90, k0 = (int)(o->ip - o->hL / RS), k1 = (int)o->ip + 90; if (i0 < 0) i0 = 0; if (k0 < 0) k0 = 0; if (i1 > L->iout + 20) i1 = L->iout + 20; if (k1 > M->iout + 20) k1 = M->iout + 20; if (i1 > L->n - 1) i1 = L->n - 1; if (k1 > M->n - 1) k1 = M->n - 1;
  static float bx[256], by[256]; int nk = 0; for (int k = k0; k <= k1 && nk < 256; k += 2) { bx[nk] = M->X[k] - o->q * M->S[k]; by[nk++] = M->Y[k] + o->q * M->C[k]; }
  if (!nk) return; int a0 = -1, a1 = -1, b0 = 1 << 20, b1 = -1;
  for (int i = i0; i <= i1; i += 2) { float x = L->X[i] - e->q * L->S[i], y = L->Y[i] + e->q * L->C[i]; int hit = 0;
    for (int k = 0; k < nk; k++) { float dx = x - bx[k], dy = y - by[k], d = dx * dx + dy * dy; if (d < R2) { int kk = k0 + 2 * k; if (a0 < 0 && !hit && L->C[i] * M->C[kk] + L->S[i] * M->S[kk] > .7) return; hit = 1; if (kk < b0) b0 = kk; if (kk > b1) b1 = kk; } else if (d > 400) k += (int)(sqrtf(d) - R) - 2 > 0 ? (int)(sqrtf(d) - R) - 2 : 0; }
    if (hit) { if (a0 < 0) a0 = i; a1 = i; } else if (a0 >= 0) break; }
  if (a0 < 0) return;
  /* mau cach nhau 1 m: noi hai mep ra dung cho bat dau cham, keo xe nhuong dung lan vao vet xe kia */
#define GAN(PP, qq, ii, QQ, qo, lo, hi) ({ int g_ = 0; double xx = PP->X[ii] - (qq) * PP->S[ii], yy = PP->Y[ii] + (qq) * PP->C[ii]; for (int k_ = (lo); k_ <= (hi) && !g_; k_++) { double u_ = xx - QQ->X[k_] + (qo) * QQ->S[k_], v_ = yy - QQ->Y[k_] - (qo) * QQ->C[k_]; g_ = u_ * u_ + v_ * v_ < R2; } g_; })
  { int lo = b0 - 3 < 0 ? 0 : b0 - 3, hi = b1 + 3 > M->n - 1 ? M->n - 1 : b1 + 3; for (int z = 0; z < 2 && a0 > i0 && GAN(L, e->q, a0 - 1, M, o->q, lo, hi); z++) a0--; for (int z = 0; z < 2 && a1 < L->n - 1 && GAN(L, e->q, a1 + 1, M, o->q, lo, hi); z++) a1++;
    lo = a0 - 1 < 0 ? 0 : a0 - 1; hi = a1 + 1 > L->n - 1 ? L->n - 1 : a1 + 1; for (int z = 0; z < 2 && b0 > k0 && GAN(M, o->q, b0 - 1, L, e->q, lo, hi); z++) b0--; for (int z = 0; z < 2 && b1 < M->n - 1 && GAN(M, o->q, b1 + 1, L, e->q, lo, hi); z++) b1++; }
#undef GAN
  u->a0 = a0; u->a1 = a1; w->a0 = b0; w->a1 = b1; }

static inline int trongcuoc(const Veh *e) { if (e->in) return 1; const Lib *L = LB + e->lib; if ((L->iin - e->ip) * RS > 25) return 0; double tr; return e->sig < 0 || den(e->sig, T, &tr) == 0 || (den(e->sig, T, &tr) == 1 && e->v > 3); }
/* xe cung dong ngay phia truoc e (cho so hang nhom cua logit) */
static int nhomtruoc(const Veh *e, int j) { double tam = 1.5 * fmax(e->v, 2.0) + 2.5; for (int z = 0; z < NL; z++) { const Veh *o = E + LST[z]; if (o == e || o->arm != e->arm || o->mv != e->mv) continue; double dx = o->x - e->x, dy = o->y - e->y, f = dx * e->c + dy * e->s, l = fabs(-dx * e->s + dy * e->c); if (f > .5 && f < tam && l < 3.0 && ORD[(long)LST[z] * VM + j] > 0) return 1; } return 0; }

/* gia toc them cua e vi cho cat voi o (0 neu khong phai nhuong) */
static double cat(int ie, int io, int *thua) {
  Veh *e = E + ie, *o = E + io; long A = (long)ie * VM + io, B = (long)io * VM + ie; *thua = 0; if (T - CT[A].t > 1.0 || CT[A].t < 0) timcat(ie, io); if (CT[A].a0 < 0) return 0;
  double de = (CT[A].a0 - e->ip) * RS - e->hL, ce = (CT[A].a1 - e->ip) * RS + e->hL, dO = (CT[B].a0 - o->ip) * RS - o->hL, co = (CT[B].a1 - o->ip) * RS + o->hL;
  if (ce <= 0 || co <= 0) { ORD[A] = ORD[B] = 0; return 0; }
  const double MEP = -.4;                                                      /* mep cho cat tinh lai moi giay, lech toi 1 m: lan qua mep it hon the thi van la dang o ngoai */
  const int De = e->arm * 4 + e->mv, Do = o->arm * 4 + o->mv;
  if (de <= MEP) { e->tdg[Do] = T; return 0; }                                                     /* da o trong cho cat: di tiep */
  double eo = toi(dO, o->v, o->am, o->vm), ee = toi(de, e->v, e->am, e->vm), xo = toi(co, o->v, o->am, o->vm), xe = toi(ce, e->v, e->am, e->vm);
  int nhuong, cu = ORD[A]; const Veh *tr = cu > 0 ? e : o; double dt_ = cu > 0 ? de : dO; int chot = cu != 0 && dt_ < tr->v * tr->v / (2 * B_(tr->cls)) + 1;   /* xe di truoc da toi quang phanh cua no: chot, khong lat lai nua */
#define DAT(m) do { ORD[A] = (m); ORD[B] = -(m); nhuong = (m) < 0; } while (0)
  if (e->nhg == o->id + 1 && T < e->tnhg) nhuong = 1;                          /* vua chon nhuong nhau de go vong ket */
  else if (o->nhg == e->id + 1 && T < o->tnhg) nhuong = 0;
  else if (dO <= MEP) DAT(-1);                                                    /* xe kia dang o trong do */
  else if (chot && P.LUAT > .5) nhuong = cu < 0;
  else if (P.DONG > .5 && (T - e->tdg[Do] < .25) != (T - o->tdg[De] < .25)) DAT(T - o->tdg[De] < .25 ? -1 : 1);   /* xe da o giua dong kia thi ca dong cho qua: khong thi A cho B cho C cho A */
  else if (P.LUAT < .5) nhuong = 2;
  else if (P.SOT > .5 && e->sig >= 0 && o->sig >= 0 && e->sig != o->sig && (e->in && e->tvao < o->tgr) != (o->in && o->tvao < e->tgr)) DAT(o->in && o->tvao < e->tgr ? -1 : 1);   /* da trong nut truoc khi den kia bat xanh: di truoc */
  else { double lead = eo - ee, th = 0; int la = e->mv == MVL || e->mv == MVU, lb = o->mv == MVL || o->mv == MVU, doi = o->arm == (e->arm ^ 1) && la != lb && (la ? o->mv : e->mv) == MVT;
    if (doi) { if (P.LUAT < 1.5) th = la ? -50 : 50;
      else { Veh *r = la ? e : o, *f = la ? o : e; int ir = la ? ie : io, jf = la ? io : ie; const double *G = LGT[r->mv == MVU]; double u = u01(((uint64_t)r->id << 20) | (uint64_t)f->id, 77), z = log(u / (1 - u));
        double w = G[0] + P.DB0 + (r->cls != MC ? G[2] : 0) + (f->cls != MC ? G[3] : 0) + (r->v < 1 ? G[4] : 0) + (f->v < 1 ? G[5] : 0); if (nhomtruoc(r, jf)) w += G[6]; if (nhomtruoc(f, ir)) w += G[7]; th = (w + z) / G[1]; if (!la) th = -th; } }
    double val = lead + th; if (cu > 0) val += P.HYS; else if (cu < 0) val -= P.HYS; if (val == 0) val = ie < io ? 1 : -1; int m = val > 0 ? 1 : -1; DAT(m); }
  if (!nhuong) return 0;
  if (ee > xo + P.TG) return 0;                                                /* xe kia qua xong truoc khi minh toi */
  if (nhuong == 1 && dO > MEP && xe + P.TG < eo) { if (de < e->v * e->v / (2 * B_(e->cls)) + 1) { ORD[A] = 1; ORD[B] = -1; } return 0; }                       /* du khe: minh qua xong truoc khi xe kia toi */
  if (nhuong == 2 && xe + P.TG < eo) return 0;
  if (dO > 1 && o->v < .3 && o->tstop > P.TKX) return 0;                       /* xe duoc di truoc dang ket o xa cho cat */
  if (e->v * e->v / (2 * (fmax(de, 0) + .4)) > P.BMAX) return 0;                    /* khong dung kip nua */
  *thua = 1; double r = tuongtac(e->cls, fmax(0, de - .2) + S_(e->cls), e->v, 0, 0, e->vm, e->am); return nhuong == 2 ? P.SHR * r : r; }

/* than xe o nam xien: quet dia dau xe e doc vet di, *s = quang toi cho cham dau tien; tra ve khe ngang nho nhat (am: chan loi).
   Hop bao cua than xien rong hon than that toi 0,4 m (xe may) hay 1 m (o to), lam xe duoc di truoc dung lai vi vat can khong co that */
static double quet(const Veh *e, const Veh *o, double xa, double *s) {
  double R = e->rb + o->rb, m = o->hL - o->rb, l = e->hL - e->rb, best = 1e9; const Lib *L = LB + e->lib; double ax = o->x - m * o->c, ay = o->y - m * o->s, ux = 2 * m * o->c, uy = 2 * m * o->s, iv = 1 / (ux * ux + uy * uy + 1e-9);
  for (double d = 0; d < xa; d += .3) { double x, y, c, sn; tren(L, e->ip + (l + d) / RS, e->q, &x, &y, &c, &sn); double z = pd2(x, y, ax, ay, ux, uy, iv); if (z < best) { best = z; *s = d; } if (z < R * R) { *s = d; return -.01; } }
  return sqrt(best) - R; }

/* ---- luc len mot xe */
static void luc(int k) {
  int ie = LST[k]; Veh *e = E + ie; const Lib *L = LB + e->lib; int cls = e->cls; double af = tudo(e->v, e->vm, e->am, B_(cls)), fm = 0, w0 = 0, fb = 0; e->why = 0;
  HS = e->in ? 1 - P.KEN * cl((T - e->tneo - 1) / 3, 0, 1) : 1;
  double dl = (L->iin - e->ip) * RS - e->hL + e->soff;
  if (e->sig >= 0 && !e->in) { double tr; int z = den(e->sig, T, &tr), dung = 0;   /* cung quy tac dung truoc vach voi luon.c */
    if (z == 2) { dung = 1; if (e->lag < 0 && kexanh(e->sig) - T < -e->lag) dung = 0; if (dl < -1.2) dung = dl > -2.5; } else if (z == 1) { if (e->v * e->v / (2 * fmax(dl, .05)) < P.BY && !(e->v > 2 && dl < e->v * .6)) dung = 1; } else if (tr < e->lag) dung = e->v < 2.0;
    if (dung) { double r = tuongtac(cls, fmax(dl, 0) + S_(cls), e->v, 0, 0, e->vm, e->am); if (r < fm) { fm = r; e->why = -1; } } }
  int cuoc = trongcuoc(e); double tam = 8 + e->v * 5; if (tam > 45) tam = 45;
  for (int z = 0; z < NL; z++) { if (z == k) continue; int io = LST[z]; Veh *o = E + io; double dx = o->x - e->x, dy = o->y - e->y, d2 = dx * dx + dy * dy, r = tam + o->hL + (o->in || o->arm != e->arm ? 15 : 0); if (d2 > r * r) continue;
    double cs = e->c * o->c + e->s * o->s;
    if (P.NOZ < .5) if (cuoc && o->arm != e->arm || (o->mv != e->mv && cuoc && o->in)) if (trongcuoc(o)) { int th; double u = cat(ie, io, &th); if (th && u < fm) { fm = u; e->why = o->id + 1; } }
    if (d2 > (tam + o->hL) * (tam + o->hL)) continue;
    /* chieu xe kia len truc duong cua minh */
    double f = dx * e->c + dy * e->s; int j0 = (int)(e->ip + f / RS), jb = -1; float bd = 1e9; int lo = (int)e->ip - (int)((o->hL + e->hL + 6) / RS), hi = (int)(e->ip + (sqrt(d2) + 3) / RS); if (lo < 0) lo = 0; if (hi > L->n - 1) hi = L->n - 1; (void)j0;
    for (int j = lo; j <= hi; j += 4) { float ax = o->x - L->X[j], ay = o->y - L->Y[j], d = ax * ax + ay * ay; if (d < bd) { bd = d; jb = j; } } if (jb < 0) continue;
    { int l2 = jb - 3 < 0 ? 0 : jb - 3, h2 = jb + 3 > L->n - 1 ? L->n - 1 : jb + 3; for (int j = l2; j <= h2; j++) { float ax = o->x - L->X[j], ay = o->y - L->Y[j], d = ax * ax + ay * ay; if (d < bd) { bd = d; jb = j; } } }
    double tc = L->C[jb], ts = L->S[jb], ax = o->x - L->X[jb], ay = o->y - L->Y[jb], ds = (jb - e->ip) * RS + ax * tc + ay * ts, Dy = -ax * ts + ay * tc - e->q, co = tc * o->c + ts * o->s, si = fabs(-ts * o->c + tc * o->s);
    double hx = (o->hL - o->rb) * fabs(co) + o->rb, hy = (o->hL - o->rb) * si + o->rb, W = hy + e->rb, sy = fabs(Dy) - W, sg = Dy > 0 ? 1 : (Dy < 0 ? -1 : (e->id < o->id ? 1 : -1));
    if (P.NOB > .5 && co < .5) continue;
    if (sy > 4) continue; double vl = fmax(0, o->v * co), wo = o->v * (-ts * o->c + tc * o->s); int cung = co > .5;
    /* cung chieu: trong mot cap chi mot xe o truoc, xet theo huong chung cua hai xe (bai goc: x_j > x_i). Xet rieng theo truc tung xe thi
       hai xe canh nhau, dau hoi toe ra, deu thay xe kia o truoc va cung dung mai */
    double tr_ = dx * (e->c + o->c) + dy * (e->s + o->s); int truoc = cs > .5 ? (tr_ > 0 || (tr_ == 0 && e->id > o->id)) : 1;
    if ((ds + hx > e->hL && truoc) || (ds > 0 && !cung)) {                                /* xe kia o phia truoc (mui xe xa hon mui minh) */
      double s = ds - hx - e->hL; if (si > .2 && sy < 0 && s < 12) { double s1 = 0, k1 = quet(e, o, ds + hx + .3, &s1); if (k1 >= 0) sy = k1; else if (s1 > s) s = s1; }
      if (!cung && o->v > 1.5 && s > e->v * 1.0 + 1.0) continue;   /* xe cat ngang con xa va dang chay: do lop cho cat lo */
      double ai = tuongtac(cls, s, e->v, vl, cung ? cl(o->a, -P.BMAX, 2) : 0, e->vm, e->am), al = sy < 0 ? 1 : exp(-sy / (P.SY * HS)) * (cung ? 1 : fmin(1, e->v / e->vm)), u = al * ai;   /* xe dung ngang ma khong chan loi: len qua cham duoc, he so v/v0 nhu pt (9) */ if (u < fm) { fm = u; e->why = o->id + 1; }
      double at = sy < 0 ? 1 + sy / W : exp(-sy / P.SYT); w0 += P.LAM * sg * at * ai * fmax(0, 1 - P.LDW * (wo - e->w) * sg); }
    else if (cung && P.POL > 0) {                                              /* xe phia sau: doi vai, trong so p */
      double s = -ds - hx - e->hL, hs = HS, ai; HS = 1; ai = tuongtac(o->cls, s, o->v, e->v, cl(e->a, -P.BMAX, 2), o->vm, o->am); HS = hs; if (ai > -.1) continue; double at = sy < 0 ? 1 + sy / W : exp(-sy / P.SYT); w0 += P.POL * P.LAM * sg * at * ai * fmax(0, 1 - P.LDW * (wo - e->w) * sg); } }
  if (MASK && (e->in || e->sig < 0)) { double z = e->rb + 1.0, gl = matna(e->x - z * e->s, e->y + z * e->c) + z - e->rb, gr = matna(e->x + z * e->s, e->y - z * e->c) + z - e->rb, vr = fmin(1, e->v / e->vm);   /* mep duong: pt (9), (11) */
    fb -= vr * P.BB * (exp(-fmax(0, gl - 1) / P.SYB) + exp(-fmax(0, gr - 1) / P.SYB)); w0 += P.TAU * vr * P.BB * (exp(-fmax(0, gr - 1) / P.SYB) - exp(-fmax(0, gl - 1) / P.SYB)); }
  w0 -= P.KQ * e->q; e->an = cl(af + fm + fb, -P.BMAX, e->am); e->wn = w0; HS = 1; }

static int vuong(int k, double x, double y, double c, double s) { for (int j = 0; j < NL; j++) if (j != k && cham(E + LST[k], x, y, c, s, E + LST[j])) return LST[j] + 1; return 0; }

/* ---- go vong ket, chuyen tu luon.c (nhich, daylui, chanthan, gokhoa): A cho B cho ... cho A thi chon xe de nhat nhuong cho */
static void doi(Veh *e, double dx, double dy) { e->x += dx; e->y += dy; e->q += -dx * e->s + dy * e->c; e->ip += (dx * e->c + dy * e->s) / RS; if (e->ip < 1) e->ip = 1; }
static int nhich(int k, const Veh *p, double st, int lam) { Veh *e = E + LST[k];
  if (e->cls == MC) { double la = -(e->x - p->x) * p->s + (e->y - p->y) * p->c, sg = la >= 0 ? 1 : -1, U[4][2] = {{-p->s * sg, p->c * sg}, {-e->c, -e->s}, {.7 * (-p->s * sg) - .7 * e->c, .7 * p->c * sg - .7 * e->s}, {.7 * (-p->s * sg) + .7 * e->c, .7 * p->c * sg + .7 * e->s}};
    for (int z = 0; z < 4; z++) if (!vuong(k, e->x + (st + .03) * U[z][0], e->y + (st + .03) * U[z][1], e->c, e->s)) { if (lam) doi(e, st * U[z][0], st * U[z][1]); return 1; }
    return 0; }
  if (vuong(k, e->x - (st + .1) * e->c, e->y - (st + .1) * e->s, e->c, e->s)) return 0;
  if (lam) doi(e, -st * e->c, -st * e->s);
  return 1; }
static int daylui(int k, const Veh *p, double st, int sau) { if (nhich(k, p, st, 1)) return 1; if (sau <= 0) return 0; Veh *e = E + LST[k]; double la = -(e->x - p->x) * p->s + (e->y - p->y) * p->c, sg = la >= 0 ? 1 : -1; int nz = e->cls == MC ? 2 : 1;
  for (int z = 0; z < nz; z++) { double ux = (e->cls == MC && z == 0) ? -p->s * sg : -e->c, uy = (e->cls == MC && z == 0) ? p->c * sg : -e->s; int h = vuong(k, e->x + (st + .12) * ux, e->y + (st + .12) * uy, e->c, e->s); if (!h) continue; Veh *o = E + h - 1; if (o == p || o->v > .3 || (o->cls != MC && e->cls == MC)) continue;
    int kh = -1; for (int q = 0; q < NL; q++) if (LST[q] == h - 1) { kh = q; break; }
    if (kh < 0 || !daylui(kh, e, st + .02, sau - 1)) continue; if (nhich(k, p, st, 1)) return 1; }
  return 0; }
static int chanthan(const Veh *p, const Veh *e) { double R = p->rb + e->rb + .12, l = e->hL - e->rb; const Lib *L = LB + p->lib; for (double d = p->hL - p->rb; d < p->hL + 7; d += .4) { double x, y, c, s; tren(L, p->ip + d / RS, p->q, &x, &y, &c, &s); for (int z = -1; z <= 1; z++) { double dx = x - e->x - z * l * e->c, dy = y - e->y - z * l * e->s; if (dx * dx + dy * dy < R * R) return 1; } } return 0; }
static int duocdi(const Veh *e) { double tr; return e->in || e->sig < 0 || (LB[e->lib].iin - e->ip < 60 && den(e->sig, T, &tr) == 0); }
static void gokhoa(void) { static int nx[VM], mau[VM], vt[VM];
  for (int k = 0; k < NL; k++) { int i = LST[k]; Veh *e = E + i; vt[i] = k; mau[i] = 0; nx[i] = -1; if (e->v < .5 && T - e->tneo > P.TGK && e->why > 0 && duocdi(e) && (e->in || T - batxanh(e->sig) > P.TGK + 4)) { int j = IDX[e->why - 1]; if (j >= 0 && E[j].act && E[j].v < .5 && T - E[j].tneo > P.TGK && duocdi(E + j)) nx[i] = j; } }
  for (int k = 0; k < NL; k++) { int i = LST[k]; if (mau[i]) continue; int j = i; while (j >= 0 && mau[j] == 0) { mau[j] = k + 1; j = nx[j]; } if (j < 0 || mau[j] != k + 1) continue;
    int b = -1, bp = -1, bt = 0, u = j; double bc = 1e9;
    do { int v = nx[u]; Veh *p = E + u, *e = E + v; int than = chanthan(p, e); double c = (than ? (e->cls == MC ? 1 : e->cls == CAR ? 3 : 9) - .05 * fmin(20, e->tstop) : .5) + 2.5 * e->ngk; if (T < e->gv) c += 50; if (!than || nhich(vt[v], p, .1, 0)) if (c < bc) { bc = c; b = v; bp = u; bt = than; } u = v; } while (u != j);
    if (b < 0) { u = j; do { int v = nx[u]; Veh *p = E + u, *e = E + v; if (chanthan(p, e)) { double c = (e->cls == MC ? 1 : e->cls == CAR ? 2 : 9) - .05 * fmin(20, p->tstop) + 2.5 * e->ngk; if (T < e->gv) c += 50; if (c < bc) { bc = c; b = v; bp = u; bt = 1; } } u = v; } while (u != j); }
    if (b >= 0) { Veh *e = E + b; e->nhg = e->gvo = E[bp].id + 1; e->tnhg = T + (e->cls == MC ? 8 : 14); e->ngk++; if (bt) e->gv = T + (e->cls == MC ? 3 : 8); ST[13] += 1; } else ST[14] += 1; } }

static void buoc(double dt) {
  for (int k = 0; k < NL; k++) { Veh *e = E + LST[k]; const Lib *L = LB + e->lib; double v0 = e->v, v1 = fmax(0, e->v + e->an * dt); if (v1 < .05 && e->an <= .02) v1 = 0;
    double w = e->w + (e->wn - e->w) * fmin(1, dt / P.TAU), th = e->cls == MC ? P.TH0 : P.TH1, wm; th += fmax(0, P.THL * (e->cls == MC ? 1 : .5) - th) * cl(1 - v0 / 2.5, 0, 1); wm = .5 * (v0 + v1) * tan(th);   /* chay cham thi danh lai duoc rong hon */ w = cl(w, -wm, wm); double d = .5 * (v0 + v1) * dt;
    double q1 = e->q + w * dt; if (!e->in && QLO) { double lo = fmin(e->q, QLO[e->lib]), hi = fmax(e->q, QHI[e->lib]); q1 = cl(q1, lo, hi); } double x, y, c, s; int hit = 0; double f = 1, gd = 0;
    if (d > 1e-6) {
      for (int z = 0; z < 6; z++) { double g = z < 3 ? 1 : 0; if (z == 3) f = 1; double q = e->q + g * f * (q1 - e->q), ip = e->ip + f * d / RS; tren(L, ip, q, &x, &y, &c, &s); double t = g * f * (q1 - e->q) / (f * d), r = 1 / sqrt(1 + t * t), c2 = (c - t * s) * r, s2 = (s + t * c) * r;
        double b = fmin(1, f * d / (e->hL * .6)); c2 = e->c + b * (c2 - e->c); s2 = e->s + b * (s2 - e->s); r = 1 / sqrt(c2 * c2 + s2 * s2 + 1e-12); c = c2 * r; s = s2 * r; gd = q;   /* huong than xe xoay dan theo quang duong */
        hit = P.CHAM > .5 ? vuong(k, x, y, c, s) : 0; if (!hit) { e->ip = ip; break; } f *= .4; }
      if (hit) { Veh *o = E + hit - 1; v1 = fmin(v1, fmax(0, o->v * (o->c * e->c + o->s * e->s))); if (v1 < .3) v1 = 0; w = 0; e->why = o->id + 1; ST[2] += 1; }
      else { v1 *= f < 1 ? f : 1; w = (gd - e->q) / dt; e->q = gd; e->x = x; e->y = y; e->c = c; e->s = s; } }
    else w = 0;
    if (P.VNH > 0 && e->cls == MC && e->in && v1 < .1 && T - e->tneo > 2 && fabs(e->wn) > .05) {   /* xe may ket: nhich ngang ra khoi than xe dang chan, nhu luon.c */
      double st = P.VNH * dt * (e->wn > 0 ? 1 : -1), x2 = e->x - st * e->s, y2 = e->y + st * e->c; if (matna(x2 - e->rb * e->s * (st > 0 ? 1 : -1), y2 + e->rb * e->c * (st > 0 ? 1 : -1)) > .1 && !vuong(k, x2, y2, e->c, e->s)) { e->x = x2; e->y = y2; e->q += st; ST[11] += 1; } }
    if (P.VLUI > 0 && T < e->gv && v1 < .1 && e->gvo > 0) { int j = IDX[e->gvo - 1]; if (j >= 0 && E[j].act && chanthan(E + j, e)) daylui(k, E + j, P.VLUI * dt, 4); else e->gv = 0; }
    if (v1 > 1.5) e->ngk = 0;
    e->a = cl((v1 - v0) / dt, -9, 9); e->v = v1; e->w = w;
    double mui = (e->ip - L->iin) * RS + e->hL; if (!e->in && mui > fmax(1.0, e->soff + .6)) { double tr; int z = den(e->sig, T, &tr); if (z != 2 || mui > fmax(2.6, e->soff + 1.8)) { e->in = 1; e->tvao = T; } }
    if (e->v < .3) e->tstop += dt; else e->tstop = 0; double ex = e->x - e->nxo, ey = e->y - e->nyo; if (ex * ex + ey * ey > .64) { e->nxo = e->x; e->nyo = e->y; e->tneo = T; } } }

static double hangtruoc(int i, int arm, int cls) { const Lib *L = LB + i; double h = 0; for (int q = 0; q < NL; q++) { const Veh *o = E + LST[q]; if (o->arm != arm || o->in || o->mv == MVR) continue; double b = LB[o->lib].iin - o->ip; if (b < 0) b = 0; int j = (int)(L->iin - b + .5); if (j < 0) continue; double la = fabs(-(o->x - L->X[j]) * L->S[j] + (o->y - L->Y[j]) * L->C[j]); if (la < .5 * (WID[cls] + WID[o->cls]) + .3) h += (2 * o->hL + 1) * (o->v > 4 ? .4 : 1); } return h; }

int chay(const double *par, int npar, int nlib, const int *dlk, int kk, const int *loff, const int *lnn, const int *liin, const int *liout, const float *LX, const float *LY,
         int nd, const double *dt_, const int *dl, const int *dc, const int *da, const int *dm, const int *ds_, const double *dv, const double *dam, const double *dso, const double *dlag,
         int nsig, const int *gn, int gmax, const double *gs, const int *nho, const int *nhn, const int *nhi, const float *qlo, const float *qhi, const float *mask, int mx, int my, double mx0, double my0, double md,
         double tend, double trec, double seed, float *out, long maxout, long *nout, double *stats) {
  if (npar * sizeof(double) != sizeof(Par)) return -1; memcpy(&P, par, sizeof P); SEED = (uint64_t)seed; QLO = qlo; QHI = qhi; GN = gn; GMAX = gmax; GS = gs; MASK = mask; MX = mx; MY = my; MX0 = mx0; MY0 = my0; MD = md; (void)nsig; memset(ST, 0, sizeof ST);
  E = calloc(VM, sizeof(Veh)); LST = calloc(VM, sizeof(int)); LB = calloc(nlib, sizeof(Lib)); IDX = malloc((nd + 1) * sizeof(int)); for (int i = 0; i <= nd; i++) IDX[i] = -1; CT = calloc((size_t)VM * VM, sizeof(Cat)); ORD = calloc((size_t)VM * VM, 1); CHG = calloc((size_t)VM * VM, 1);
  long tot = 0, p = 0; for (int i = 0; i < nlib; i++) tot += lnn[i]; float *buf = calloc(3 * tot, sizeof(float));
  for (int i = 0; i < nlib; i++) { Lib *L = LB + i; L->X = LX + loff[i]; L->Y = LY + loff[i]; L->n = lnn[i]; L->iin = liin[i]; L->iout = liout[i]; L->C = buf + p; p += L->n; L->S = buf + p; p += L->n; L->K = buf + p; p += L->n;
    for (int j = 0; j < L->n; j++) { int a = j > 1 ? j - 2 : 0, b = j < L->n - 2 ? j + 2 : L->n - 1; double dx = L->X[b] - L->X[a], dy = L->Y[b] - L->Y[a], r = sqrt(dx * dx + dy * dy) + 1e-9; L->C[j] = dx / r; L->S[j] = dy / r; }
    for (int j = 0; j < L->n; j++) { int a = j > 3 ? j - 4 : 0, b = j < L->n - 4 ? j + 4 : L->n - 1; L->K[j] = b > a ? (float)(fabs(atan2(L->C[a] * L->S[b] - L->S[a] * L->C[b], L->C[a] * L->C[b] + L->S[a] * L->S[b])) / ((b - a) * RS)) : 0; } }
  NL = 0; int nx = 0, rc = 0, ncho = 0, *cho = malloc((nd + 1) * sizeof(int)); long no = 0; double dt = 0.1; int nst = (int)(tend / dt + .5);
  for (int st = 0; st < nst; st++) { T = st * dt; while (nx < nd && dt_[nx] <= T) cho[ncho++] = nx++;
    int w = 0; for (int i = 0; i < ncho; i++) { int k = cho[i], cc = dc[k], li = dl[k];
      if (P.KVAO > 1.5 && dm[k] != MVR) { int g = da[k] * 12 + dm[k] * 3 + cc, nn = nhn[g]; const int *dd = nhi + nho[g]; double bc = 1e9; for (int z = 0; z < (int)P.KVAO && nn > 0; z++) { int c_ = z < kk ? dlk[k * kk + z] : dd[(int)(u01((uint64_t)k + 7919, 1000 + z) * nn) % nn]; double h = hangtruoc(c_, da[k], cc) + .01 * z; if (qhi && qhi[c_] <= 0.f) h += 6; if (h < bc) { bc = h; li = c_; } } }
      Lib *L = LB + li; double back = dv[k] * 10.0; if (back > 94) back = 94; int ip = L->iin - (int)(back / RS); if (ip < 1) ip = 1; int sl = -1; for (int j = 0; j < VM; j++) if (!E[j].act) { sl = j; break; } int ok = sl >= 0; double x = L->X[ip], y = L->Y[ip], c = L->C[ip], s = L->S[ip], hL = LEN[cc] / 2, v = dv[k] * .95;
      for (int j = 0; j < NL && ok; j++) { Veh *o = E + LST[j]; double dx = o->x - x, dy = o->y - y, u = dx * c + dy * s, vv = fabs(-dx * s + dy * c), bg = (WID[cc] + WID[o->cls]) / 2 + .25; if (vv < bg && u > -(hL + o->hL + 1) && u < hL + o->hL + 1.0) ok = 0; else if (vv < bg && u > 0 && u < hL + o->hL + 20) { double vm = sqrt(o->v * o->v + 4.0 * fmax(0, u - hL - o->hL - 1)); if (v > vm) v = vm; } }
      if (!ok) { cho[w++] = k; continue; }
      Veh *e = E + sl; memset(e, 0, sizeof(Veh)); e->act = 1; e->id = k; e->lib = li; e->cls = cc; e->arm = da[k]; e->mv = dm[k]; e->sig = ds_[k]; e->hL = hL; e->rb = WID[cc] / 2; e->x = x; e->y = y; e->c = c; e->s = s; e->v = v; e->v0 = e->vm = dv[k]; e->am = dam[k] * (cc == MC ? P.AM0 : cc == CAR ? P.AM1 : P.AM2); e->ip = ip; e->soff = dso[k]; e->lag = dlag[k]; e->nxo = x; e->nyo = y; e->tneo = T; for (int z = 0; z < 16; z++) e->tdg[z] = -9; IDX[k] = sl;
      for (int j = 0; j < VM; j++) { ORD[(long)sl * VM + j] = ORD[(long)j * VM + sl] = CHG[(long)sl * VM + j] = CHG[(long)j * VM + sl] = 0; CT[(long)sl * VM + j].t = CT[(long)j * VM + sl].t = -9; } LST[NL++] = sl; }
    ncho = w; for (int k = 0; k < NL; k++) { Veh *e = E + LST[k]; e->vm = v0m(e); if (!e->in) e->tgr = e->sig < 0 ? 0 : (batxanh(e->sig) >= 0 && den(e->sig, T, &(double){0}) < 2 ? batxanh(e->sig) : kexanh(e->sig)); }
    if (P.TGK > 0 && st % 10 == 0) gokhoa();
    for (int k = 0; k < NL; k++) luc(k); buoc(dt);
    int m = 0; for (int k = 0; k < NL; k++) { Veh *e = E + LST[k]; Lib *L = LB + e->lib; int xo = e->ip >= L->iout + (int)(45 / RS) || e->ip >= L->n - 12; if (P.XOA > 0 && e->in && fmin(e->tstop, T - e->tvao) > P.XOA && e->ip < L->iout + 10) { xo = 1; ST[3] += 1; } if (xo) { e->act = 0; IDX[e->id] = -1; } else LST[m++] = LST[k]; } NL = m;
    if (st % 2 == 1 && T >= trec) { for (int k = 0; k < NL; k++) { Veh *e = E + LST[k]; Lib *L = LB + e->lib; if (e->ip < L->iin - 45 / RS || e->ip > L->iout + 40 / RS) continue;
        for (int j = k + 1; j < NL; j++) { long A = (long)LST[k] * VM + LST[j]; if (CHG[A]) continue; Veh *o = E + LST[j]; if (cham(e, e->x, e->y, e->c, e->s, o)) { CHG[A] = CHG[(long)LST[j] * VM + LST[k]] = 1; ST[1] += 1; } }   /* so cap xe chong len nhau, moi cap mot lan */
        if (no >= maxout) { rc = 2; break; } float *u = out + 10 * no++; u[0] = T + dt; u[1] = e->id; u[2] = e->x; u[3] = e->y; u[4] = atan2(e->s, e->c); u[5] = e->v; u[6] = e->why; u[7] = e->q; u[8] = e->lib; u[9] = (e->ip - L->iin) * RS; } }
    if (rc) break; ST[0] += NL;
    if (st % 10 == 0) { int dg = 0; for (int k = 0; k < NL; k++) { Veh *e = E + LST[k]; Lib *L = LB + e->lib; if (e->in && e->ip < L->iout) { if (e->v < .3) dg++; double td = fmin(e->tstop, T - e->tvao); if (td > ST[6]) ST[6] = td; } } if (dg > ST[4]) ST[4] = dg; ST[5] += dg; if (P.KHOA > 0) { if (dg > 60) ST[9] += 1; else ST[9] = 0; if (ST[9] >= P.KHOA) { rc = 3; ST[10] = T; break; } } } }
  *nout = no; ST[7] = ncho; ST[8] = NL; memcpy(stats, ST, sizeof ST); free(E); free(IDX); free(LST); free(LB); free(CT); free(ORD); free(CHG); free(buf); free(cho); return rc; }
