/* sfm_2d.c - Textbook Helbing-style 2D Social Force Model for lane-free mixed
 * intersection traffic (Helbing & Molnar 1995; Anvari et al. 2015; Rinke et al. 2017).
 *
 * Uses the EXACT same ctypes interface, vehicle spawns, reference path library,
 * cycle-by-cycle signal plan, and output format as luon_v2.c so every metric
 * (including the 31 benchmark criteria) is measured by identical code.
 *
 * NO arrival-order logit, NO multi-step look-ahead QP, NO deadlock loop-breaker.
 * Optional PRIO_W > 1 applies asymmetric legal-priority force scaling (left-turners
 * repelled harder by opposing through vehicles; through vehicles repelled less).
 *
 * Build: gcc -O3 -shared -fPIC -o sfm_2d.dylib sfm_2d.c -lm
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#define VM 1000
#define RS 0.5
enum {MC=0, CAR=1, HV=2};
enum {MVL=0, MVT=1, MVR=2, MVU=3};

#define PL(X) \
 X(V0) X(V1) X(V2) X(VSD) X(ASD) X(FHDT) X(VFL0) X(VFL1) X(VFU) X(VRA) \
 X(AL0) X(AL1) X(AL2) X(LAGM) X(LAGS) X(SOM) X(SOS) X(SOC) X(SOCS) X(PUR) \
 X(TAU0) X(TAU1) X(A_PAR) X(B_PAR) X(A_CRS) X(B_CRS) X(LAM_DIR) X(K_BODY) \
 X(LA_DIST) X(A_MAX) X(B_MAX) X(PRIO_W) X(STOP_BUF) X(FR_LAT) X(XOA) X(KHOA)

typedef struct {
#define X(n) double n;
PL(X)
#undef X
} Par;

static const char *TEN =
#define X(n) #n " "
PL(X)
#undef X
;

const char* ten_tham_so(void) { return TEN; }

static const double LEN[3] = {1.9, 4.5, 6.5};
static const double WID[3] = {0.70, 1.70, 2.45};
static const double OFC[3] = {0.55, 1.25, 1.65};

typedef struct {
  int id, lib, cls, arm, mv, sig, act, in;
  double hL, rb, of, fd, rr;
  double x, y, vx, vy, c, s, v, v0, vm, am, lag, soff, tsp, tvao, tstop, tneo;
  double ip, cur_lat;
} Veh;

typedef struct { const float *X, *Y; float *C, *S; int n, iin, iout; } Lib;

static Par P;
static Veh *E;
static Lib *LB;
static const double *GS;
static const int *GN;
static int GMAX;
static int *LST, NL, *IDX;
static double ST[32];

static inline double cl(double a, double lo, double hi) {
  return a < lo ? lo : (a > hi ? hi : a);
}

/* Signal state: 1=green, 2=red/yellow-stop, 0=none */
static int den_state(int sig, double t) {
  if (sig < 0) return 1;
  int n = GN[sig];
  const double *g = GS + (size_t)sig * GMAX * 2;
  for (int i = 0; i < n; i++) {
    double a = g[2 * i], b = g[2 * i + 1];
    if (t >= a && t < b) return 1;
    if (t < a) return 2;
  }
  return 2;
}

static double next_green_time(int sig, double t) {
  if (sig < 0) return t;
  int n = GN[sig];
  const double *g = GS + (size_t)sig * GMAX * 2;
  for (int i = 0; i < n; i++) {
    if (t < g[2 * i]) return g[2 * i];
  }
  return 1e9;
}

/* Distance from point p to segment ab */
static double pt_seg_d2(double px, double py, double ax, double ay, double bx, double by, double *qx, double *qy) {
  double vx = bx - ax, vy = by - ay;
  double l2 = vx * vx + vy * vy;
  double u = l2 > 1e-9 ? cl(((px - ax) * vx + (py - ay) * vy) / l2, 0.0, 1.0) : 0.0;
  *qx = ax + u * vx;
  *qy = ay + u * vy;
  double dx = px - *qx, dy = py - *qy;
  return dx * dx + dy * dy;
}

/* Minimum surface clearance between two vehicle capsules (<=0 means body overlap) */
static double cap_gap(const Veh *a, const Veh *b, double *nx_out, double *ny_out) {
  /* Capsule centerlines: rear disc (x+rr*c, y+rr*s) to front disc (x+fd*c, y+fd*s) */
  double a0x = a->x + a->rr * a->c, a0y = a->y + a->rr * a->s;
  double a1x = a->x + a->fd * a->c, a1y = a->y + a->fd * a->s;
  double b0x = b->x + b->rr * b->c, b0y = b->y + b->rr * b->s;
  double b1x = b->x + b->fd * b->c, b1y = b->y + b->fd * b->s;

  double best = 1e18, bx_ = 0, by_ = 0, ax_ = 0, ay_ = 0;
  double qx, qy, d2;
  d2 = pt_seg_d2(a0x, a0y, b0x, b0y, b1x, b1y, &qx, &qy);
  if (d2 < best) { best = d2; ax_ = a0x; ay_ = a0y; bx_ = qx; by_ = qy; }
  d2 = pt_seg_d2(a1x, a1y, b0x, b0y, b1x, b1y, &qx, &qy);
  if (d2 < best) { best = d2; ax_ = a1x; ay_ = a1y; bx_ = qx; by_ = qy; }
  d2 = pt_seg_d2(b0x, b0y, a0x, a0y, a1x, a1y, &qx, &qy);
  if (d2 < best) { best = d2; ax_ = qx; ay_ = qy; bx_ = b0x; by_ = b0y; }
  d2 = pt_seg_d2(b1x, b1y, a0x, a0y, a1x, a1y, &qx, &qy);
  if (d2 < best) { best = d2; ax_ = qx; ay_ = qy; bx_ = b1x; by_ = b1y; }

  double d = sqrt(best);
  if (d > 1e-6) {
    *nx_out = (ax_ - bx_) / d;
    *ny_out = (ay_ - by_) / d;
  } else {
    double dx = a->x - b->x, dy = a->y - b->y;
    double dr = sqrt(dx * dx + dy * dy);
    if (dr > 1e-6) { *nx_out = dx / dr; *ny_out = dy / dr; }
    else { *nx_out = -a->s; *ny_out = a->c; }
  }
  return d - (a->rb + b->rb);
}

static double base_speed(const Veh *e) {
  double v = e->v0;
  if (e->mv == MVL) v *= (e->cls == MC ? P.VFL0 : P.VFL1);
  else if (e->mv == MVU) v *= P.VFU;
  else if (e->mv == MVR) v *= (e->cls == MC ? 0.90 : 0.85);
  return v;
}

static int is_opposing_left_through(const Veh *e, const Veh *o) {
  /* Returns 1 if e is left/U-turn and o is opposing through (e must yield under legal priority) */
  if (e->arm != (o->arm ^ 1)) return 0;
  if ((e->mv == MVL || e->mv == MVU) && o->mv == MVT) return 1;
  return 0;
}

static void step_sfm(double T, double dt) {
  static double FX[VM], FY[VM];
  for (int ii = 0; ii < NL; ii++) {
    int si = LST[ii];
    Veh *e = E + si;
    Lib *L = LB + e->lib;

    /* Update nearest arc-length index along reference path locally */
    int i0 = (int)e->ip - 8; if (i0 < 0) i0 = 0;
    int i1 = (int)e->ip + 18; if (i1 >= L->n) i1 = L->n - 1;
    int best_i = (int)e->ip; double bd2 = 1e18;
    for (int j = i0; j <= i1; j++) {
      double dx = L->X[j] - e->x, dy = L->Y[j] - e->y;
      double d2 = dx * dx + dy * dy;
      if (d2 < bd2) { bd2 = d2; best_i = j; }
    }
    e->ip = best_i;
    if (!e->in && e->ip >= L->iin) { e->in = 1; e->tvao = T; }

    /* Look-ahead target along reference path */
    int it = best_i + (int)(P.LA_DIST / RS);
    if (it >= L->n) it = L->n - 1;
    double tx = L->X[it], ty = L->Y[it];
    double dtx = tx - e->x, dty = ty - e->y;
    double dtr = sqrt(dtx * dtx + dty * dty) + 1e-9;
    double ex = dtx / dtr, ey = dty / dtr;

    /* Desired speed with curvature limit & signal check */
    double vd = base_speed(e);
    /* Approximate local curvature ahead over ~6 m */
    int ik0 = best_i, ik1 = best_i + 12;
    if (ik1 >= L->n) ik1 = L->n - 1;
    if (ik1 > ik0 + 2) {
      double dotc = cl(L->C[ik0] * L->C[ik1] + L->S[ik0] * L->S[ik1], -1.0, 1.0);
      double dth = acos(dotc);
      double ds_ = (ik1 - ik0) * RS;
      double kap = dth / (ds_ + 1e-6);
      double alat = (e->cls == MC ? P.AL0 : (e->cls == CAR ? P.AL1 : P.AL2));
      if (kap > 0.01) {
        double vc = sqrt(alat / kap);
        if (vc < vd) vd = vc;
      }
    }

    /* Check red stop line if vehicle has not entered the box */
    double f_red = 0.0;
    int must_stop = 0;
    if (!e->in && e->sig >= 0) {
      double dist_line = (L->iin - e->ip) * RS - (e->fd + P.STOP_BUF);
      int st_sig = den_state(e->sig, T);
      double ng = next_green_time(e->sig, T);
      if (st_sig == 2 || (e->lag > 0 && ng - T < e->lag && e->v < 0.3)) {
        if (dist_line < 35.0) {
          if (dist_line <= 0.3) {
            vd = 0.0;
            must_stop = 1;
          } else {
            double vlim = sqrt(fmax(0.0, 2.0 * P.B_MAX * 0.72 * dist_line));
            if (vlim < vd) vd = vlim;
          }
        }
      }
    }

    double tau = (e->cls == MC ? P.TAU0 : P.TAU1);
    if (tau < 0.15) tau = 0.15;
    double fx = (vd * ex - e->vx) / tau;
    double fy = (vd * ey - e->vy) / tau;

    /* Lateral boundary restoring force to prevent escaping approach width */
    double px = L->X[best_i], py = L->Y[best_i];
    double nx_p = -L->S[best_i], ny_p = L->C[best_i];
    double lat = (e->x - px) * nx_p + (e->y - py) * ny_p;
    e->cur_lat = lat;
    if (!e->in && fabs(lat) > 3.2) {
      double push = (fabs(lat) - 3.2) * 3.0;
      fx -= (lat > 0 ? push : -push) * nx_p;
      fy -= (lat > 0 ? push : -push) * ny_p;
    }

    /* Social repulsive forces from all nearby vehicles */
    for (int jj = 0; jj < NL; jj++) {
      if (jj == ii) continue;
      int sj = LST[jj];
      Veh *o = E + sj;
      double dx = o->x - e->x, dy = o->y - e->y;
      if (dx * dx + dy * dy > 16.0 * 16.0) continue;

      double nx, ny;
      double gap = cap_gap(e, o, &nx, &ny);
      if (gap > 9.0) continue;

      double dot_dir = e->c * o->c + e->s * o->s;
      int crossing = (dot_dir < 0.5);
      double A = crossing ? P.A_CRS : P.A_PAR;
      double B = crossing ? P.B_CRS : P.B_PAR;
      if (B < 0.10) B = 0.10;

      /* Directional perception anisotropy (weight forward conflicts higher) */
      double dist_c = sqrt(dx * dx + dy * dy) + 1e-6;
      double cos_phi = (dx * e->c + dy * e->s) / dist_c;
      double w_ang = P.LAM_DIR + (1.0 - P.LAM_DIR) * 0.5 * (1.0 + cos_phi);

      /* Optional legal-priority asymmetry (PRIO_W > 1) */
      double w_prio = 1.0;
      if (P.PRIO_W > 1.01) {
        if (is_opposing_left_through(e, o)) w_prio = P.PRIO_W;
        else if (is_opposing_left_through(o, e)) w_prio = 1.0 / P.PRIO_W;
      }

      /* Exponential social repulsion (capped to avoid Euler blow-up) */
      double mag = w_ang * w_prio * A * exp(-gap / B);
      if (mag > 12.0 * w_prio) mag = 12.0 * w_prio;

      /* Physical body-overlap elastic pushback */
      if (gap < 0.0) {
        mag += P.K_BODY * (-gap);
      }

      /* Stronger longitudinal car-following damping when behind a slower vehicle */
      double rel_v = (e->vx - o->vx) * (-nx) + (e->vy - o->vy) * (-ny);
      if (gap < 4.5 && rel_v > 0.0 && cos_phi > 0.4) {
        double dv_mag = 1.4 * rel_v * exp(-fmax(gap, 0.0) / (B + 0.3));
        mag += dv_mag;
      }

      fx += mag * nx;
      fy += mag * ny;

      /* Under strict priority asymmetry, if opposing through is crossing close ahead, brake hard */
      if (P.PRIO_W > 1.01 && is_opposing_left_through(e, o) && e->in && gap < 5.5) {
        double u_ahead = dx * e->c + dy * e->s;
        if (u_ahead > 0.0 && u_ahead < 9.0) {
          fx -= P.B_MAX * 0.65 * e->c;
          fy -= P.B_MAX * 0.65 * e->s;
        }
      }
    }

    if (must_stop && e->v < 0.4) {
      fx = -e->vx / dt * 0.7;
      fy = -e->vy / dt * 0.7;
    }

    /* Saturate acceleration magnitude (separate accel vs braking caps) */
    double f_lon = fx * e->c + fy * e->s;
    double f_lat = -fx * e->s + fy * e->c;
    double amax = e->am > 0.5 ? e->am : P.A_MAX;
    if (f_lon > amax) f_lon = amax;
    if (f_lon < -P.B_MAX) f_lon = -P.B_MAX;
    double lat_cap = P.FR_LAT * P.B_MAX;
    f_lat = cl(f_lat, -lat_cap, lat_cap);

    FX[si] = f_lon * e->c - f_lat * e->s;
    FY[si] = f_lon * e->s + f_lat * e->c;
    (void)f_red;
  }

  /* Integrate velocities and positions */
  for (int ii = 0; ii < NL; ii++) {
    int si = LST[ii];
    Veh *e = E + si;
    double nvx = e->vx + FX[si] * dt;
    double nvy = e->vy + FY[si] * dt;
    double spd = sqrt(nvx * nvx + nvy * nvy);
    double vmax = e->v0 * 1.15;
    if (spd > vmax && spd > 1e-6) {
      nvx *= vmax / spd;
      nvy *= vmax / spd;
      spd = vmax;
    }
    /* Prevent backing up beyond stop line */
    if (nvx * e->c + nvy * e->s < 0.0) {
      double bl = nvx * e->c + nvy * e->s;
      nvx -= bl * e->c;
      nvy -= bl * e->s;
      spd = sqrt(nvx * nvx + nvy * nvy);
    }
    e->vx = nvx;
    e->vy = nvy;
    e->v = spd;
    e->x += nvx * dt;
    e->y += nvy * dt;

    if (spd > 0.35) {
      /* Smooth heading update toward velocity direction */
      double tc = nvx / spd, ts = nvy / spd;
      double blend = cl(dt * 5.0, 0.0, 1.0);
      double nc = e->c + blend * (tc - e->c);
      double ns = e->s + blend * (ts - e->s);
      double nr = sqrt(nc * nc + ns * ns) + 1e-9;
      e->c = nc / nr;
      e->s = ns / nr;
    }

    if (e->v < 0.5) e->tstop += dt;
    else if (e->in) e->tstop = 0.0;
    if (e->v < 0.3) e->tneo += 0.0;
    else e->tneo = T;
  }
}

int chay(const double *par, int npar, int nlib, const int *dlk, int kk,
         const int *loff, const int *lnn, const int *liin, const int *liout,
         const float *LX, const float *LY,
         int nd, const double *dt_, const int *dl, const int *dc, const int *da,
         const int *dm, const int *ds_, const double *dv, const double *dam,
         const double *dso, const double *dlag,
         int nsig, const int *gn, int gmax, const double *gs,
         const int *nho, const int *nhn, const int *nhi, const float *qlo, const float *qhi,
         const float *mask, int mx, int my, double mx0, double my0, double md,
         double tend, double trec, double seed,
         float *out, long maxout, long *nout, double *stats) {
  (void)dlk; (void)kk; (void)dso; (void)nsig;
  (void)nho; (void)nhn; (void)nhi; (void)qlo; (void)qhi;
  (void)mask; (void)mx; (void)my; (void)mx0; (void)my0; (void)md; (void)seed;

  if ((size_t)npar * sizeof(double) != sizeof(Par)) return -1;
  memcpy(&P, par, sizeof(Par));
  GN = gn; GMAX = gmax; GS = gs;
  memset(ST, 0, sizeof(ST));

  IDX = (int *)malloc((size_t)(nd + 1) * sizeof(int));
  for (int i = 0; i <= nd; i++) IDX[i] = -1;
  E = (Veh *)calloc(VM, sizeof(Veh));
  LST = (int *)calloc(VM, sizeof(int));
  LB = (Lib *)calloc((size_t)nlib, sizeof(Lib));
  long tot = 0, p = 0;
  for (int i = 0; i < nlib; i++) tot += lnn[i];
  float *buf = (float *)malloc((size_t)(2 * tot) * sizeof(float));
  for (int i = 0; i < nlib; i++) {
    Lib *L = LB + i;
    L->X = LX + loff[i]; L->Y = LY + loff[i];
    L->n = lnn[i]; L->iin = liin[i]; L->iout = liout[i];
    L->C = buf + p; p += L->n;
    L->S = buf + p; p += L->n;
    for (int j = 0; j < L->n; j++) {
      int j0 = j > 0 ? j - 1 : 0, j1 = j < L->n - 1 ? j + 1 : L->n - 1;
      double dx = L->X[j1] - L->X[j0], dy = L->Y[j1] - L->Y[j0];
      double r = sqrt(dx * dx + dy * dy) + 1e-9;
      L->C[j] = (float)(dx / r); L->S[j] = (float)(dy / r);
    }
  }

  NL = 0;
  int nx = 0, rc = 0, ncho = 0;
  int *cho = (int *)malloc((size_t)nd * sizeof(int));
  /* Track unique overlapping pairs inside box (t >= trec) */
  uint8_t *OV = (uint8_t *)calloc((size_t)nd * 0 + (size_t)VM * VM, 1);
  double n_ov_events = 0.0;
  long no = 0;
  double dt = 0.1;
  int nst = (int)(tend / dt + 0.5);

  for (int st = 0; st < nst; st++) {
    double T = st * dt;
    while (nx < nd && dt_[nx] <= T) cho[ncho++] = nx++;

    /* Spawn waiting vehicles along their reference path upstream */
    int w = 0;
    for (int i = 0; i < ncho; i++) {
      int k = cho[i], cc = dc[k], li_ = dl[k];
      Lib *L = LB + li_;
      double back = dv[k] * 10.0; if (back > 94.0) back = 94.0;
      int ip = L->iin - (int)(back / RS); if (ip < 1) ip = 1;
      int sl = -1;
      for (int j = 0; j < VM; j++) if (!E[j].act) { sl = j; break; }
      int ok = (sl >= 0);
      double x = L->X[ip], y = L->Y[ip], c = L->C[ip], s = L->S[ip];
      double hL = LEN[cc] / 2.0, v = dv[k] * 0.95;
      for (int j = 0; j < NL && ok; j++) {
        Veh *o = E + LST[j];
        double dx = o->x + o->of * o->c - x - OFC[cc] * c;
        double dy = o->y + o->of * o->s - y - OFC[cc] * s;
        double u = dx * c + dy * s, vv = fabs(-dx * s + dy * c);
        double bg = (WID[cc] + WID[o->cls]) / 2.0 + 0.25;
        if (vv < bg && u > -(hL + o->hL + 1.0) && u < hL + o->hL + 1.0) ok = 0;
      }
      if (!ok) { cho[w++] = k; continue; }
      Veh *e = E + sl;
      memset(e, 0, sizeof(Veh));
      e->act = 1; e->id = k; e->lib = li_; e->cls = cc;
      e->arm = da[k]; e->mv = dm[k]; e->sig = ds_[k];
      e->hL = hL; e->rb = WID[cc] / 2.0; e->of = OFC[cc];
      e->fd = e->of + hL - e->rb; e->rr = e->of - (hL - e->rb);
      e->x = x; e->y = y; e->c = c; e->s = s;
      e->vx = v * c; e->vy = v * s; e->v = v;
      e->v0 = dv[k]; e->vm = dv[k]; e->am = dam[k] * P.A_MAX;
      e->ip = ip; e->lag = dlag[k]; e->tsp = T; e->tneo = T;
      for (int j = 0; j < VM; j++) { OV[(size_t)sl * VM + j] = 0; OV[(size_t)j * VM + sl] = 0; }
      LST[NL++] = sl; IDX[k] = sl;
    }
    ncho = w;

    step_sfm(T, dt);

    /* Remove exited vehicles or 120s motionless failsafe */
    int m = 0;
    for (int k = 0; k < NL; k++) {
      Veh *e = E + LST[k];
      Lib *L = LB + e->lib;
      int xo = (e->ip >= L->iout + (int)(45.0 / RS) || e->ip >= L->n - 12);
      if (P.XOA > 0 && e->in && e->tstop > P.XOA && e->ip < L->iout + 10) {
        xo = 1; ST[3] += 1.0;
      }
      if (xo) {
        e->act = 0; IDX[e->id] = -1;
        for (int j = 0; j < VM; j++) { OV[(size_t)LST[k] * VM + j] = 0; OV[(size_t)j * VM + LST[k]] = 0; }
      } else {
        LST[m++] = LST[k];
      }
    }
    NL = m;

    /* Emit 5 Hz output matching luon_v2.c + count unique overlapping capsule pairs */
    if (st % 2 == 1 && T >= trec) {
      for (int k = 0; k < NL; k++) {
        Veh *e = E + LST[k];
        Lib *L = LB + e->lib;
        if (e->ip < L->iin - 45.0 / RS || e->ip > L->iout + 40.0 / RS) continue;
        if (no >= maxout) { rc = 2; break; }
        float *o = out + 10 * no++;
        o[0] = (float)(T + dt);
        o[1] = (float)e->id;
        o[2] = (float)(e->x + e->of * e->c);
        o[3] = (float)(e->y + e->of * e->s);
        o[4] = (float)atan2(e->s, e->c);
        o[5] = (float)e->v;
        o[6] = 0.0f; o[7] = (float)e->cur_lat; o[8] = (float)e->lib;
        o[9] = (float)((e->ip - L->iin) * RS);
      }
      /* Unique overlapping body pairs in box (scaled to /h after run) */
      for (int a = 0; a < NL; a++) {
        Veh *ea = E + LST[a];
        Lib *La = LB + ea->lib;
        if (!ea->in || ea->ip > La->iout + 4) continue;
        for (int b = a + 1; b < NL; b++) {
          Veh *eb = E + LST[b];
          Lib *Lb = LB + eb->lib;
          if (!eb->in || eb->ip > Lb->iout + 4) continue;
          double dx = ea->x - eb->x, dy = ea->y - eb->y;
          if (dx * dx + dy * dy > 8.0 * 8.0) continue;
          double nx_, ny_;
          if (cap_gap(ea, eb, &nx_, &ny_) < -0.02) {
            int i_ = LST[a] < LST[b] ? LST[a] : LST[b];
            int j_ = LST[a] < LST[b] ? LST[b] : LST[a];
            if (!OV[(size_t)i_ * VM + j_]) {
              OV[(size_t)i_ * VM + j_] = 1;
              n_ov_events += 1.0;
            }
          }
        }
      }
    }
    if (rc) break;
    ST[0] += NL;

    if (st % 10 == 0) {
      int dg = 0;
      for (int k = 0; k < NL; k++) {
        Veh *e = E + LST[k];
        Lib *L = LB + e->lib;
        if (e->in && e->ip < L->iout) {
          if (e->v < 0.3) dg++;
          if (e->tstop > ST[6]) ST[6] = e->tstop;
        }
      }
      if (dg > ST[4]) ST[4] = dg;
      ST[5] += dg;
      if (P.KHOA > 0) {
        if (dg > 60) ST[9] += 1; else ST[9] = 0;
        if (ST[9] >= P.KHOA) { rc = 3; ST[10] = T; break; }
      }
    }
  }

  ST[1] = n_ov_events; /* unique overlapping pairs during measurement window */
  ST[7] = ncho; ST[8] = NL;
  *nout = no;
  memcpy(stats, ST, sizeof(ST));
  free(OV); free(cho); free(buf); free(LB); free(LST); free(E); free(IDX);
  return rc;
}
