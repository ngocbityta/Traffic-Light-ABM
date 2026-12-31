
/* luon.c - chuyen dong hai chieu tu do trong nut co den, xe may lan o to.
   Moi 0,2 s moi xe thu vai duong lach ngang va mot day gia toc; mot cach di la duoc neu trong 4 s toi than xe
   khong cham vung an toan quanh cho ma cac xe duoc di truoc se o tai dung luc do. Xe chon cach di duoc xa nhat.
   Ai du kien qua cho cat truoc thi di truoc (thutu). Buoc cuoi luon kiem tra than xe that: khong bao gio cham.
   gcc -O3 -march=native -ffast-math -shared -fPIC -o luon.so luon.c -lm */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdio.h>
static int DB_id=-1; static double DB_0=0,DB_1=0; static FILE*DF=0;
void dat_soi(int id,double t0,double t1,const char*f){ DB_id=id;DB_0=t0;DB_1=t1; if(DF){fclose(DF);DF=0;} if(id>=0) DF=fopen(f,"w"); }
#define SOI(...) {if(DF&&e->id==DB_id&&T>=DB_0&&T<=DB_1){fprintf(DF,__VA_ARGS__);fflush(DF);}}
#define NP 26                 /* so diem cua mot duong thu */
#define KT 17                 /* so moc thoi gian du bao: 0..16, cach DTP giay */
#define VM 1000               /* so xe toi da cung luc */
#define RS 0.5                /* buoc cua duong mau, m */
enum {MC=0,CAR=1,HV=2};
enum {MVL=0,MVT=1,MVR=2,MVU=3};
#define PL(X) \
 X(DTP) X(BC) X(BMAX) X(JUP) X(JDN) X(AM0) X(AM1) X(AM2) \
 X(S00) X(S01) X(S02) X(TF0) X(TF1) X(TF2) X(SX0) X(SX1) X(SX2) X(TX) \
 X(CMIN) X(CS0) X(CS1) X(CS2) X(CV) X(CP0) X(CP1) X(CP2) X(CPV) X(CLOW) X(CLG) \
 X(AL0) X(AL1) X(AL2) X(RM0) X(RM1) X(RM2) X(RMX) X(LA0) X(LA1) X(LAC) X(LAV) X(KR0) X(KR1) X(KR2) \
 X(HYS) X(DB0) X(KGR) X(UCAR) X(DONV) X(DOI0) X(ORNG) X(TDUNG) \
 X(CD) X(CDC) X(CR) X(GAIN) X(LAMB) X(PHAI) X(QM0) X(QM1) X(QM2) X(QE0) X(QE1) X(PWM) X(CUA) X(TKET) \
 X(BY) X(CHON) X(XICH) X(VXICH) X(TLUI0) X(TLUI1) X(VLUI) \
 X(GIU) X(LG2) X(LGM) X(GIUX) X(TGX) X(TGN) X(TLS) X(NHAY) X(SMX) X(CNH) X(CHAN) X(TCH) X(TNEP) X(VNEP) X(TRQ0) X(TRQ1) X(TRQ2) X(TRB) X(TGK) X(LXV) X(LGIU) X(TGIU) X(CXA) X(LXA) X(KDOI) X(CDOI) X(TDOI) X(PHA2) X(CHEO) X(CHE2) X(TLUI2) X(NEP) X(DS0) X(DS1) X(SOFTT) \
 X(KV) X(HAI) X(VFL0) X(VFL1) X(VFH0) X(VFH1) X(VFU) X(VRA) X(VAP) X(CDV) X(THAY) X(KDS) X(DEN) X(NRO) X(QMV) X(CW) X(PTL) X(CRL) X(LXV2) X(TKX) X(NHT) X(NQ) X(KXT) X(KXL) X(TXC) X(KXC) X(PHF) X(NZ) X(RHD) X(RHW) X(TAW) X(RHI) X(RHJ) X(TXT) X(TXL) X(PVT) X(NHUC) X(LGT) X(LGTM) X(VGT) X(KVAO) X(PTT) X(PTP) X(NEVAO) X(GIUL) X(LGTX) X(LGTR) X(LGA) X(DBC) X(MEP) X(MEPS) X(MEPX) X(VAOD) X(DGC) X(MEPQ) X(TXLC) X(STRICT) X(NOSIDE) X(LATE) X(XOA) X(KHOA) X(SONG) X(SONW) X(SONT) X(ALU0) X(ALU1)
typedef struct {
#define X(n) double n;
PL(X)
#undef X
} Par;
static const char *TEN=
#define X(n) #n " "
PL(X)
#undef X
;
const char* ten_tham_so(void){return TEN;}
static const double LEN[3]={1.9,4.5,6.5}, WID[3]={0.70,1.70,2.45}, OFC[3]={0.55,1.25,1.65};   /* OFC: truc sau -> tam xe */
typedef struct {
  int id,lib,cls,arm,mv,sig,act; double hL,rb,of,fd,rr;                 /* fd, rr: truc sau -> tam dia dau / duoi than xe */
  double x,y,c,s,v,a,kap,v0,am,ip,q,qt,lag,soff,tsp;
  double ds,trav; float X[NP],Y[NP],C[NP],S[NP],FX[NP],FY[NP];           /* duong da chon (truc sau) va vet dau xe */
  double acmd,ades,dm,dmd,vc,arcstop;                                    /* gia toc lam, gia toc y dinh, quang duong toi da */
  float pax[KT],pay[KT],pbx[KT],pby[KT],bax[KT],bay[KT],bbx[KT],bby[KT]; /* duoi va dau xe luc tau_k: theo y dinh / neu phanh em */
  float bb[4],bp[4]; float fax[KT],fay[KT],fbx[KT],fby[KT],bf[4]; int cof; float gx[4],gy[4],bg[4]; int ng;
  double tstop,tvao,tgr,lui,Sb,arcE,tdoi,nep,tkd,gv,tnhg,vm,tbd,nxo,nyo,tneo; int muon,nhg,gvo,ngk; int khoa,why,in,dc_;
} Veh;
typedef struct { const float*X,*Y; float*C,*S; int n,iin,iout; } Lib;
typedef struct { float X[NP],Y[NP],C[NP],S[NP]; double a,ad,dm,dmd,vc,as,dx,tb,tbd; int why; } Kq;
static Par P; static Veh *E; static int8_t *ORD; static Lib *LB; static double T,VP; static uint64_t SEED;
static const double *GS; static const int *GN; static int GMAX; static const float *MASK; static int MX,MY; static double MX0,MY0,MD;
static int *LST,NL,*IDX; static const float *QLO,*QHI; static double ST[32]; static const int *NHO,*NHN,*NHI;
static inline double cl(double a,double lo,double hi){return a<lo?lo:(a>hi?hi:a);}
static uint64_t mix(uint64_t z){z+=0x9E3779B97F4A7C15ULL;z=(z^(z>>30))*0xBF58476D1CE4E5B9ULL;z=(z^(z>>27))*0x94D049BB133111EBULL;return z^(z>>31);}
static double u01(uint64_t a,uint64_t b){uint64_t z=mix(mix(SEED*1000003ULL+a)*31ULL+b);return ((z>>11)+0.5)/9007199254740992.0;}
#define C3(n) static inline double n##_(int c){return c==0?P.n##0:c==1?P.n##1:P.n##2;}
C3(TRQ) C3(AM) C3(S0) C3(TF) C3(SX) C3(CS) C3(CP) C3(AL) C3(RM) C3(KR) C3(QM)
/* quang duong di sau t giay voi gia toc khong doi (dung lai thi thoi, khong vuot vc) */
static inline double di(double v,double a,double t,double vc){
  if(a>=0){ if(v>=vc) return v*t; double t1=(vc-v)/(a+1e-9); if(t<=t1) return v*t+.5*a*t*t; return v*t1+.5*a*t1*t1+vc*(t-t1);}
  double ts=-v/a; if(t>=ts) return .5*v*ts; return v*t+.5*a*t*t; }
static inline double vh(double v,double a,double t,double vc){ if(a>=0){ if(v>=vc) return v; double z=v+a*t; return z<vc?z:vc; } double z=v+a*t; return z>0?z:0; }
/* hai pha: a1 trong tb giay dau roi a2 (tb rat lon: gia toc khong doi) */
static inline double di2(double v,double a1,double tb,double a2,double t,double vc){ if(t<=tb) return di(v,a1,t,vc); double v1=vh(v,a1,tb,vc); return di(v,a1,tb,vc)+di(v1,a2,t-tb,vc); }
static inline double vh2(double v,double a1,double tb,double a2,double t,double vc){ if(t<=tb) return vh(v,a1,t,vc); return vh(vh(v,a1,tb,vc),a2,t-tb,vc); }
static double toi(double d,double v,double a,double vm){ if(d<=0) return 0; if(vm<v) vm=v; double da=(vm*vm-v*v)/(2*a); if(d<=da) return (sqrt(v*v+2*a*d)-v)/a; return (vm-v)/a+(d-da)/vm; }
static inline double pd2(double px,double py,double ax,double ay,double ux,double uy,double iv){ double x=px-ax,y=py-ay,t=(x*ux+y*uy)*iv; t=t<0?0:(t>1?1:t); x-=t*ux;y-=t*uy; return x*x+y*y; }
static double dd2(double ax,double ay,double bx,double by,double cx,double cy,double dx,double dy){ double ux=bx-ax,uy=by-ay,wx=dx-cx,wy=dy-cy; double iu=1/(ux*ux+uy*uy+1e-9),iw=1/(wx*wx+wy*wy+1e-9);
  double r1=ux*(cy-ay)-uy*(cx-ax),r2=ux*(dy-ay)-uy*(dx-ax),r3=wx*(ay-cy)-wy*(ax-cx),r4=wx*(by-cy)-wy*(bx-cx); if(r1*r2<0&&r3*r4<0) return 0;
  double m=pd2(ax,ay,cx,cy,wx,wy,iw),z=pd2(bx,by,cx,cy,wx,wy,iw); if(z<m)m=z; z=pd2(cx,cy,ax,ay,ux,uy,iu); if(z<m)m=z; z=pd2(dx,dy,ax,ay,ux,uy,iu); if(z<m)m=z; return m; }
/* den: 0 xanh, 1 vang, 2 do; tr: so giay da qua cua pha do */
static int den(int h,double t,double*tr){ *tr=99; if(h<0) return 0; const double*g=GS+h*GMAX*2;
  for(int i=GN[h]-1;i>=0;i--) if(g[2*i]<=t){ if(t<g[2*i+1]){*tr=t-g[2*i];return 0;} if(t<g[2*i+1]+4.0){*tr=t-g[2*i+1];return 1;} *tr=t-g[2*i+1]-4.0; return 2;} *tr=0; return 2; }
static double kexanh(int h){ if(h<0) return 1e9; const double*g=GS+h*GMAX*2; for(int i=0;i<GN[h];i++) if(g[2*i]>T) return g[2*i]; return 1e9; }     /* lan xanh ke tiep */
static double batxanh(int h){ if(h<0) return -1; const double*g=GS+h*GMAX*2; double r=-1; for(int i=0;i<GN[h];i++) if(g[2*i]<=T) r=g[2*i]; return r; }
#define BB(B,u,v) {if(u<B[0])B[0]=u; if(u>B[1])B[1]=u; if(v<B[2])B[2]=v; if(v>B[3])B[3]=v;}

/* ---- duong lach: bam duong mau, lech ngang qk (duong = ben phai), be lai co gioi han */
static double NH_=1;   /* 1: be lai thuong; <1: be gap khi bo cham */
static void vet(const Veh*e,int lib,double ip,double qk,double ds,float*X,float*Y,float*C,float*S,double*vcap){
  const Lib*L=LB+lib; double x=e->x,y=e->y,c=e->c,s=e->s,k=e->kap; int n1=L->n-1;
  double la=e->cls==MC?fmax(P.LA0,P.LA1*e->v):fmax(P.LAC,P.LAV*e->v),kr=KR_(e->cls); if(NH_<1) la*=NH_; double km=1.0/((e->cls==MC&&e->v<.6)?P.RMX:RM_(e->cls)); if(e->v>1){double z=1.6*AL_(e->cls)/(e->v*e->v); if(z<km) km=z;}
  X[0]=x;Y[0]=y;C[0]=c;S[0]=s; double al=AL_(e->cls)*(e->mv==MVU?(e->cls==MC?P.ALU0:P.ALU1):1),vmin=99,sig=0,smax=e->cls==MC?(NH_<1?P.SMX:.77):.5; int j=(int)(ip+.5); if(j>n1) j=n1;
  for(int m=1;m<NP;m++){
    double lt=-(x-L->X[j])*L->S[j]+(y-L->Y[j])*L->C[j]; double lam=la+.8*fabs(qk-lt); int it=(int)(ip+lam/RS); if(it>n1) it=n1; double tx=L->X[it]-qk*L->S[it],ty=L->Y[it]+qk*L->C[it];
    double dx=tx-x,dy=ty-y,d2=dx*dx+dy*dy+1e-6,cr=c*dy-s*dx,dt_=c*dx+s*dy; double kc=2*cr/d2; if(dt_<0) kc=cr>0?km:-km; kc=cl(kc,-km,km);
    double rel=L->C[j]*s-L->S[j]*c,rd=c*L->C[j]+s*L->S[j]; if((rel>smax||(rd<0&&rel>=0))&&kc>-.5*km) kc=-.5*km; else if((rel<-smax||(rd<0&&rel<0))&&kc<.5*km) kc=.5*km;
    double dk=kr*ds/fmax(e->v,.3); k+=cl(kc-k,-dk,dk); double th=k*ds,c2=c-s*th-.5*c*th*th,s2=s+c*th-.5*s*th*th,r=1/sqrt(c2*c2+s2*s2); c2*=r;s2*=r;
    x+=ds*.5*(c+c2); y+=ds*.5*(s+s2); c=c2;s=s2; X[m]=x;Y[m]=y;C[m]=c;S[m]=s;
    j=(int)(ip+.5); if(j>n1) j=n1; double al_=(x-L->X[j])*L->C[j]+(y-L->Y[j])*L->S[j]; double ni=j+al_/RS; if(ni<ip) ni=ip; if(ni>ip+4*ds/RS) ni=ip+4*ds/RS; ip=ni; if(ip>n1) ip=n1; j=(int)(ip+.5); if(j>n1) j=n1;
    sig+=ds; double kk=fabs(k); if(kk>1e-3){ double w=sqrt(al/kk+2*fmax(0,sig-1.0)); if(w<vmin) vmin=w; } }
  *vcap=vmin; }
static inline void tren(const float*X,const float*Y,const float*C,const float*S,double ds,double d,double*x,double*y,double*c,double*s){ double u=d/ds; int m=(int)u; if(m>NP-2)m=NP-2; if(m<0)m=0; double w=u-m;
  if(w<=1){ *x=X[m]+w*(X[m+1]-X[m]); *y=Y[m]+w*(Y[m+1]-Y[m]); double cc=C[m]+w*(C[m+1]-C[m]),ss=S[m]+w*(S[m+1]-S[m]),r=1/sqrt(cc*cc+ss*ss); *c=cc*r;*s=ss*r; }
  else { double z=(w-1)*ds; *c=C[NP-1];*s=S[NP-1]; *x=X[NP-1]+z**c; *y=Y[NP-1]+z**s; } }
static inline void tai(const Veh*e,double d,double*x,double*y,double*c,double*s){ tren(e->X,e->Y,e->C,e->S,e->ds,d,x,y,c,s); }

static int gan(const Veh*e,int*nb){ int n=0; double H=(KT-1)*P.DTP; for(int k=0;k<NL;k++){ Veh*o=E+LST[k]; if(o==e) continue; double dx=o->x-e->x,dy=o->y-e->y,r=(e->v+o->v)*H+8+o->hL+e->hL; if(r>50) r=50; if(dx*dx+dy*dy<r*r) nb[n++]=LST[k]; } return n; }

/* toc do mong muon theo cho dung: tren duong vao cham hon chut; xe phai cat dong doi dien chay cham toi khi qua khoi cho cat (do tu video) */
static double RHO[8];      /* do day cua dong di thang phia doi dien, 0..1 */
static double v0m(const Veh*e){ const Lib*L=LB+e->lib; double vao=(L->iin-e->ip)*RS,con=(L->iout-e->ip)*RS,f=1; if(e->mv==MVR||e->arm<0) return e->v0;
  if(vao>10) f=P.VAP; else { double g=e->mv==MVT?1:e->mv==MVU?P.VFU:e->arm<2?(e->cls==MC?P.VFL0:P.VFL1):(e->cls==MC?P.VFH0:P.VFH1); if(con>P.VRA) f=g*((e->mv==MVL&&e->arm<2)?1-P.DEN*RHO[e->arm]:1); if(vao>0&&g>P.VAP) f=P.VAP; } return e->v0*f; }
#define GT(v,a) (di(v,a,H,vd)+P.KV*vh(v,a,H,vd))
/* xe lon ket trong nut lau hon TKX giay; xe con truoc vach ma loi di bi no chan thi doi o vach, khong chen them vao */
static int KET[64],NKET=0;
static int chan_xa(const Veh*e){ const Lib*L=LB+e->lib; int j1=(int)e->ip+(int)(P.LXV2/RS); if(j1>L->iout) j1=L->iout; for(int q=0;q<NKET;q++){ const Veh*o=E+KET[q]; if(!o->act||o->arm==e->arm) continue; double R=e->rb+o->rb+.4,ax=o->x+o->rr*o->c,ay=o->y+o->rr*o->s,ux=(o->fd-o->rr)*o->c,uy=(o->fd-o->rr)*o->s,uu=ux*ux+uy*uy+1e-6; for(int j=(int)e->ip;j<=j1;j+=2){ double dx=L->X[j]-ax,dy=L->Y[j]-ay,t=(dx*ux+dy*uy)/uu; t=t<0?0:(t>1?1:t); dx-=t*ux;dy-=t*uy; if(dx*dx+dy*dy<R*R) return o->id+1; } } return 0; }
/* ---- mep dong: tren moi duong re trai cua o to va xe nang, doan nam trong dong o to di thang nguoc chieu (it nhat MEPS phan duong mau cua dong do di sat trong 1,2 m) */
static float *BD0,*BD1;
static void mepdong(int nlib){ BD0=calloc(nlib,sizeof(float));BD1=calloc(nlib,sizeof(float)); if(P.MEP<=0&&P.VAOD<=0) return; for(int a=0;a<4;a++){ int g2=(a^1)*12+MVT*3+CAR,n2=NHN[g2]; const int*d2=NHI+NHO[g2]; if(n2<5) continue; int nk=n2<80?n2:80;
  for(int c=CAR;c<=HV;c++){ int g=a*12+MVL*3+c; for(int q=0;q<NHN[g];q++){ int i=NHI[NHO[g]+q]; if(BD1[i]>0) continue; const Lib*L=LB+i; int j0=-1,j1=-1,jm=L->iout<L->n-1?L->iout:L->n-1; for(int j=L->iin;j<=jm;j++){ int h=0; for(int k=0;k<nk;k++){ const Lib*M=LB+d2[(long)k*n2/nk]; int u1=M->iout<M->n-1?M->iout:M->n-1; for(int u=M->iin;u<=u1;u+=2){ float dx=L->X[j]-M->X[u],dy=L->Y[j]-M->Y[u]; if(dx*dx+dy*dy<1.44f){h++;break;} } } if(h>=P.MEPS*nk){ if(j0<0) j0=j; j1=j; } } if(j0>0){ BD0[i]=j0; BD1[i]=j1; } } } } }
/* ---- thu mot duong lach: gia toc lon nhat khong cham ai; tra ve quang duong di duoc trong 4 s (tru diem lan mep) */
typedef struct { const float*ax,*ay,*bx,*by; double g; float R0,R1,Rg; double de; float d0[8]; int id,nh,kmax,nq; double rs; Veh*o; int od; double cung; float tg2,iv,ofs[8],th2[8][KT]; int nhd; } Ng;
static double thu(Veh*e,int lib,double ip0,double qk,double ds,const int*nb,int n,double best,Kq*r){
  double H=(KT-1)*P.DTP,Lx=e->in?fmin(P.LXA,(NP-1)*ds):0; vet(e,lib,ip0,qk,ds,r->X,r->Y,r->C,r->S,&r->vc); double vd=fmin(e->vm,r->vc),v=e->v; int cls=e->cls; const float*X=r->X,*Y=r->Y,*C=r->C,*S=r->S;
  double q_=v/vd,au=q_<1?e->am*(1-q_*q_*q_*q_):-fmin(2.0,1.5*(v-vd)); r->why=0; r->as=1e9; const Lib*L=LB+lib;
  double dl=(L->iin-ip0)*RS-(e->of+e->hL)+e->soff;                                   /* mui xe toi cho dung truoc vach */
  if(e->sig>=0&&!e->in){ double tr; int z=den(e->sig,T,&tr),dung=0; if(z==2){ dung=1; if(e->lag<0&&kexanh(e->sig)-T<-e->lag) dung=0; } else if(z==1){ if(v*v/(2*fmax(dl,.05))<P.BY&&!(v>2&&dl<v*0.6)) dung=1; } else if(tr<e->lag) dung=(v<2.0); if(z==2&&dung&&dl<-1.2) dung=(dl>-2.5);
    if(dung){ double D=fmax(dl,0); r->as=D; double an=D<0.02?-v/0.2:(2*D/H<v?-v*v/(2*D):2*(D-v*H)/(H*H)); if(D>0.02&&v<0.5&&D<0.6) an=fmin(an,0.0); if(an<au){au=an;r->why=-1;} } }
  VP=0; if(MASK&&(e->in||e->sig<0)){ double pg=e->rb+P.CUA; for(int m=1;m<NP;m++){ int ix=(int)((X[m]+e->fd*C[m]-MX0)/MD),iy=(int)((Y[m]+e->fd*S[m]-MY0)/MD); double g=(ix<0||iy<0||ix>=MX||iy>=MY)?9:MASK[iy*MX+ix]; if(g<pg){ int jj=(int)(ip0+(m*ds+e->fd)/RS); if(jj>L->n-1) jj=L->n-1; int kx=(int)((L->X[jj]-MX0)/MD),ky=(int)((L->Y[jj]-MY0)/MD); double g0=(kx<0||ky<0||kx>=MX||ky>=MY)?9:MASK[ky*MX+kx]; double vp=fmin(pg,g0)-g; if(vp>VP) VP=vp; } } best+=P.PWM*VP; }
  if(au<-P.BMAX) au=-P.BMAX; if(GT(v,au)+P.CXA*Lx<=best) return -1e9;
  /* cac dia than xe */
  int nd=cls==HV?5:3; double of_[8]; for(int i=0;i<nd;i++) of_[i]=e->fd-(e->fd-e->rr)*i/(nd-1);
  float x0=1e9,x1=-1e9,y0=1e9,y1=-1e9; double smx=di(v,au,H,vd)+e->fd+3; for(int m=0;m<NP&&(m-1)*ds<smx;m++){ float a=X[m]+e->fd*C[m],b=Y[m]+e->fd*S[m]; if(a<x0)x0=a; if(a>x1)x1=a; if(b<y0)y0=b; if(b>y1)y1=b; a=X[m]+e->rr*C[m];b=Y[m]+e->rr*S[m]; if(a<x0)x0=a; if(a>x1)x1=a; if(b<y0)y0=b; if(b>y1)y1=b; }
  static Ng G[VM]; static int cu1=-1,cu2=-1; int ng=0,l1=-1,l2=-1; double cx=e->x+e->of*e->c,cy=e->y+e->of*e->s; double thap=fmin(1,P.CLOW+v/2.5);
  for(int q=0;q<n;q++){ Veh*o=E+nb[q]; int od=ORD[(e-E)*VM+nb[q]]; double cung=e->c*o->c+e->s*o->s,ox=o->x+o->of*o->c-cx,oy=o->y+o->of*o->s-cy,fw=ox*e->c+oy*e->s; int sau=cung>.5&&fw<-.2*e->hL;      /* xe cung chieu o phia sau: viec cua no */
    if(sau&&od>=0&&fw+o->hL*cung<-e->hL-.1) continue; int ben=sau&&od>=0; int truoc=od>0,nhd=od<0&&o->v<.15&&o->tstop>.4&&o->why==e->id+1,nh2=P.NHT>0&&od<0&&!nhd&&cung<.7&&o->v<.15&&o->tstop>P.NHT&&o->why>0;       /* truoc: e di truoc o -> chi tinh cho o phanh em toi dau; nhd: o duoc di truoc nhung dang bi chinh than e chan -> e cu di cho thoat */
    int tn=P.PHF>0&&od<0&&!nhd&&!nh2&&cung<.7&&o->cof&&o->arm!=e->arm; const float*b=(truoc||nhd||nh2)?o->bp:(tn?o->bf:o->bb); double rs=e->rb+o->rb,mg; if(cung>.7) mg=.5*(CP_(cls)+CP_(o->cls))+P.CPV*v; else mg=.5*(CS_(cls)+CS_(o->cls))+P.CV*v; mg=P.CMIN+fmax(0,mg-P.CMIN)*thap+(cung>.7?0:P.CW*fmax(0,o->v-1.5)); double g; { int cm=cls>o->cls?cls:o->cls; g=cung>.5?fmax(S0_(cls),S0_(o->cls))+TF_(cls)*v:SX_(cm)*(P.CLG+(1-P.CLG)*fmin(1,v/2.5))+(P.TX+(od<0&&e->arm!=o->arm?(e->mv==MVT&&o->mv!=MVT&&o->mv!=MVR?(cls==MC||P.TXC<0?P.TXT:P.TXC):(e->mv==MVL&&o->mv==MVT?(cls==MC?P.TXL:P.TXLC):0)):0))*v; }
    double rx=rs+mg+(ben?0:g)+(P.NZ>0&&o->cls!=MC?P.NZ:0); if(b[0]>x1+rx||b[1]<x0-rx||b[2]>y1+rx||b[3]<y0-rx) continue;
    Ng*w=G+ng++; w->id=o->id; w->o=o; w->od=od; w->cung=cung; w->ax=(truoc||nhd||nh2)?o->bax:o->pax; w->ay=(truoc||nhd||nh2)?o->bay:o->pay; w->bx=(truoc||nhd||nh2)?o->bbx:o->pbx; w->by=(truoc||nhd||nh2)?o->bby:o->pby; if(tn){ w->ax=o->fax;w->ay=o->fay;w->bx=o->fbx;w->by=o->fby; } if(P.NZ>0&&od<0&&!nhd&&!nh2&&cung<.7&&o->cls!=MC&&o->arm!=e->arm){ static float XB[VM][KT],YB[VM][KT]; float z_=(float)P.NZ; for(int k=0;k<KT;k++){ float ux=w->bx[k]-w->ax[k],uy=w->by[k]-w->ay[k],l_=sqrtf(ux*ux+uy*uy)+1e-6f; XB[ng-1][k]=w->bx[k]+z_*ux/l_; YB[ng-1][k]=w->by[k]+z_*uy/l_; } w->bx=XB[ng-1]; w->by=YB[ng-1]; } w->nhd=nhd; w->nh=(truoc&&o->v>.5)?2:1; w->kmax=ben?4:KT; if(!ben&&od<0&&cung<.7&&e->arm!=o->arm&&o->v>.3){ int kx=(int)(e->mv==MVT?(cls==MC?P.KXT:P.KXC):P.KXL); if(kx<w->kmax) w->kmax=kx; } w->g=ben?0:g; w->nq=nd+(ben?0:(g>.9?2:1)); w->R0=rs+(ben?.03:fmin(P.CMIN,mg)); w->R1=rs+(ben?.05:mg); w->Rg=rs+.02;
    if(o->id==cu1) l1=ng-1; else if(o->id==cu2) l2=ng-1; w->de=sqrt(dd2(e->x+e->rr*e->c,e->y+e->rr*e->s,e->x+e->fd*e->c,e->y+e->fd*e->s,w->ax[0],w->ay[0],w->bx[0],w->by[0])); w->rs=rs; { double th=w->de>w->rs+.05?w->rs+.05:fmin(w->de-.003,w->rs+.5*fmax(0,w->de-w->rs)); w->tg2=(float)(th*th); double ll=o->fd-o->rr; w->iv=(float)(1/(ll*ll+1e-6)); }
    double ux=w->bx[0]-w->ax[0],uy=w->by[0]-w->ay[0],iv=1/(ux*ux+uy*uy+1e-6); for(int i=0;i<w->nq;i++){ double z=i<nd?of_[i]:(i==nd?e->fd+w->g:e->fd+.5*w->g); w->d0[i]=sqrt(pd2(e->x+z*e->c,e->y+z*e->s,w->ax[0],w->ay[0],ux,uy,iv)); w->ofs[i]=(float)z; float d0=i<nd?(float)fmin(w->d0[i]-.003,w->rs+fmax(.02,P.NEP*(fmin(w->d0[i],w->de+.05)-w->rs))):w->d0[i]-.02f; for(int k=0;k<KT;k++){ float R=i<nd?w->R0+(w->R1-w->R0)*fminf(1.f,k*(float)(P.DTP/P.SOFTT)):w->Rg; if(R>d0)R=d0; if(R<0)R=0; w->th2[i][k]=R*R; } } }
  /* nhin xa: doan duong con trong neu nhung xe dang dung (sau 4 s van o do) khong nhuc nhich */
  double Dx=Lx; if(Lx>0){ for(int q=0;q<ng;q++){ Ng*w=G+q; Veh*o=w->o; const float*ax=w->ax,*ay=w->ay,*bx=w->bx,*by=w->by; int K=KT-1; double mv_=fabs(bx[K]-bx[K-3])+fabs(by[K]-by[K-3]); if(mv_>.6*P.DTP*3||w->kmax<5) continue; (void)o; float R=(float)(w->rs+P.CMIN),R2=R*R,ux=bx[K]-ax[K],uy=by[K]-ay[K],iv=1/(ux*ux+uy*uy+1e-6f);
      for(int m=1;m<NP&&m*ds<Dx;m++){ float mx=X[m]+e->fd*C[m]-ax[K],my=Y[m]+e->fd*S[m]-ay[K],t=(mx*ux+my*uy)*iv; t=t<0?0:(t>1?1:t); mx-=t*ux;my-=t*uy; if(mx*mx+my*my<R2){ Dx=(m-1)*ds; break; } } } }
  double pch=0; if(P.CHE2>0&&e->in&&(e->mv==MVL||e->mv==MVU)) for(int q=0;q<ng;q++){ Veh*o=G[q].o; if(o->arm!=(e->arm^1)||(o->mv!=MVL&&o->mv!=MVU)||G[q].cung>.3) continue; int k0=(int)(o->trav/o->ds); float R=(float)(G[q].rs+.25),R2=R*R; int c=0; for(int m=1;m<NP;m++){ float mx=X[m]+e->fd*C[m],my=Y[m]+e->fd*S[m]; for(int k=k0;k<NP;k++){ float dx=mx-o->FX[k],dy=my-o->FY[k]; if(dx*dx+dy*dy<R2){c++;break;} } } if(c){ double z=fmin(1,c*ds/4.0)*(e->cls==MC&&o->cls==MC?.5:1); if(z>pch) pch=z; } }
  r->dx=Dx; double bon=P.CXA*Dx-P.CHE2*pch; best-=bon; if(GT(v,au)<=best) return -1e9;
  /* moi bat xanh ma xe sot cua pha truoc con ket ngay loi vao: dung cho o vach, khong chen vao */
  if(P.LXV>0&&!e->in&&e->sig>=0&&dl>-1.5&&dl<12){ double Lv=dl+P.LXV+2*e->hL; int gk=0; if(P.LXV2>0&&NKET>0) gk=chan_xa(e); for(int q=0;q<ng&&!gk;q++){ Ng*w=G+q; Veh*o=w->o; if(!o->in||o->sig==e->sig||w->cung>.7||o->v>1.5) continue; const float*ax=w->ax,*ay=w->ay,*bx=w->bx,*by=w->by; int K=KT-1; double mv_=fabs(bx[K]-bx[K-4])+fabs(by[K]-by[K-4]); if(mv_>1.2) continue; float R=(float)(w->rs+.25),R2=R*R,ux=bx[K]-ax[K],uy=by[K]-ay[K],iv=1/(ux*ux+uy*uy+1e-6f);
      for(int m=1;m<NP&&m*ds<Lv;m++){ float mx=X[m]+e->fd*C[m]-ax[K],my=Y[m]+e->fd*S[m]-ay[K],t=(mx*ux+my*uy)*iv; t=t<0?0:(t>1?1:t); mx-=t*ux;my-=t*uy; if(mx*mx+my*my<R2){ gk=o->id+1; break; } } }
    if(gk){ double D=fmax(dl,0); r->as=fmin(r->as,D); double an=D<0.02?-v/0.2:(2*D/H<v?-v*v/(2*D):2*(D-v*H)/(H*H)); if(D>0.02&&v<0.5&&D<0.6) an=fmin(an,0.0); if(an<-P.BMAX) an=-P.BMAX; if(an<au){au=an;r->why=gk; ST[15]+=1; if(GT(v,au)<=best) return -1e9;} } }
  /* cho khong duoc dung lai: phan duong 4 s nua cua xe di truoc */
  double gi[24],go[24]; int nk_=0,gid[24]; if(P.GIU>.5&&e->in) for(int q=0;q<ng&&nk_<24;q++){ Ng*w=G+q; Veh*o=w->o; if(w->nhd) continue; if((w->od>=0&&!(P.GIUX>.5&&e->tstop<P.TGX&&o->cls!=MC&&(o->cls>cls||P.GIUX>1.5))&&!(P.GIUL>0&&e->tstop<P.GIUL&&cls!=MC&&o->cls!=MC&&e->mv==MVL&&o->mv==MVT&&o->arm==(e->arm^1)))||w->cung>.7||!o->in||(e->tstop>P.TGN&&!(w->od<0&&o->sig>=0&&e->sig>=0&&o->sig!=e->sig&&o->tvao<e->tgr))) continue; int m0=(int)(o->arcE/o->ds),m1=(int)((o->arcE+P.LGIU+P.LG2*(2*o->hL-1.9))/o->ds+.99); if(m1>NP-1) m1=NP-1; if(m0>=m1) continue; float R=(float)(w->rs+P.LGM),R2=R*R; double a_=1e9,b_=-1;
      for(int m=0;m<NP;m++){ int h=0; for(int i=0;i<3&&!h;i++){ double zf=i==0?e->fd:i==1?e->rr:.5*(e->fd+e->rr); float mx=X[m]+zf*C[m],my=Y[m]+zf*S[m]; for(int k=m0;k<=m1;k++){ float dx=mx-o->FX[k],dy=my-o->FY[k]; if(dx*dx+dy*dy<R2){h=1;break;} } } if(h){ if(a_>1e8) a_=m*ds; b_=m*ds; } }
      if(b_>=0){ gi[nk_]=a_;go[nk_]=b_+.5*ds;gid[nk_++]=o->id; } }
  /* xe re trai, quay dau: khong dung lai giua loi cua xe di thang nguoc chieu duoc di truoc, trong LGT met phia truoc no: cho o mep dong xe */
  if((P.LGT>0||P.LGTM>0||P.LGTX>0||P.LGTR>0)&&e->in&&(e->mv==MVL||e->mv==MVU)) for(int q=0;q<ng&&nk_<24;q++){ Ng*w=G+q; Veh*o=w->o; if((w->od>=0&&!(P.LGA>.5&&cls!=MC&&o->cls!=MC))||w->nhd||o->mv!=MVT||o->arm!=(e->arm^1)||o->v<P.VGT) continue; double lgt=e->cls==MC?(o->cls==MC?P.LGTM:P.LGTX):(o->cls==MC?P.LGTR:P.LGT); if(lgt<=0) continue; const Lib*M=LB+o->lib; int j0=(int)o->ip,j1=j0+(int)(lgt/RS); if(j1>M->n-1) j1=M->n-1; float R=(float)(w->rs+P.LGM),oq=(float)o->q; double a_=1e9,b_=-1;
      for(int m=0;m<NP;m++){ int h=0; for(int i=0;i<3&&!h;i++){ double zf=i==0?e->fd:i==1?e->rr:.5*(e->fd+e->rr),mx=X[m]+zf*C[m],my=Y[m]+zf*S[m]; int j=j0+(int)(((mx-o->x)*o->c+(my-o->y)*o->s)/RS); if(j<j0-3) continue; if(j<j0) j=j0; if(j>j1) j=j1; for(int z=0;z<2;z++){ double u=(mx-M->X[j])*M->C[j]+(my-M->Y[j])*M->S[j]; j+=(int)(u/RS); if(j<j0) j=j0; if(j>j1) j=j1; }
          double u=(mx-M->X[j])*M->C[j]+(my-M->Y[j])*M->S[j],l=-(mx-M->X[j])*M->S[j]+(my-M->Y[j])*M->C[j]-oq; if(fabs(l)<R&&u<R&&u>-R) h=1; } if(h){ if(a_>1e8) a_=m*ds; b_=m*ds; } }
      if(b_>=0){ gi[nk_]=a_;go[nk_]=b_+.5*ds;gid[nk_++]=o->id; } }
  /* o to re trai khong dung lai giua dong di thang nguoc chieu: hoac cho o mep dong, hoac di mot mach qua het dong */
  if(P.MEP>0&&e->in&&cls!=MC&&e->mv==MVL&&BD1[lib]>0&&nk_<24&&(P.MEPQ>=1||u01(e->id,94)<P.MEPQ)){ double a_=(BD0[lib]-ip0)*RS-(e->of+e->hL)-P.MEP,b_=(BD1[lib]-ip0)*RS-(e->of+e->hL); if(a_>0&&b_>a_){ int go_=-1; double bd=1e9; for(int k=0;k<NL;k++){ const Veh*o=E+LST[k]; if(o->arm!=(e->arm^1)||o->mv!=MVT) continue; double z=(o->ip-LB[o->lib].iin)*RS; if(z<-P.MEPX||z>30||(!o->in&&o->v<1)||(o->v<.3&&o->tstop>1.5)) continue; double dx=o->x-e->x,dy=o->y-e->y,d=dx*dx+dy*dy; if(d<bd){bd=d;go_=o->id;} } if(go_>=0){ gi[nk_]=a_;go[nk_]=b_;gid[nk_++]=go_; } } }
  /* cac cach di: gia toc khong doi; tien tung doan ngan; phanh som roi tang toc lai (di cham toi thay vi dung cho). Xep theo quang duong + KV x van toc sau 4 s */
  static const double LU[]={2.0,1.4,1.0,.7,.4,.2,0,-.25,-.5,-.8,-1.2,-1.7,-2.3,-3.0,-4.0,-6.0}, LB_[3]={1.0,2.0,3.2}, LT_[8]={.4,.8,1.2,1.6,2.0,2.4,2.8,3.3}; const double a2=e->am; double A[64],Dm[64],TB[64],Uu[64]; int na=1,day=0; A[0]=au;Dm[0]=1e9;TB[0]=1e9;Uu[0]=GT(v,au);
  #define THEM(a_,d_,t_,u_) { double u__=u_; if(u__>best||a_<=-P.BMAX+.01){ int p_=na++; while(p_>1&&Uu[p_-1]<u__){ A[p_]=A[p_-1];Dm[p_]=Dm[p_-1];TB[p_]=TB[p_-1];Uu[p_]=Uu[p_-1];p_--; } A[p_]=a_;Dm[p_]=d_;TB[p_]=t_;Uu[p_]=u__; } }
  double ad=-99,dmd=1e9,adt=1e9; int kq=-1,kt=-1; int wy=r->why; float px[KT],py[KT],pc[KT],ps[KT]; int vic1=0;
  for(int i=0;;i++){
    if(i==1&&!day){ day=1; for(int q=0;q<16;q++) if(LU[q]<au-.08&&LU[q]>=-P.BMAX&&!(v<.05&&LU[q]<0)){ if(LU[q]<0&&LU[q]>-.3&&v<1.5) continue; THEM(LU[q],1e9,1e9,GT(v,LU[q])) if(LU[q]==.2&&v<1.2){ static const double DD[3]={1.6,.8,.35}; for(int z=0;z<3;z++) THEM(.8,DD[z],1e9,fmin(DD[z],di(v,.8,H,vd))) } }
      if(P.HAI>.5&&e->in&&v>P.HAI&&r->why!=-1&&au>.05) for(int b=0;b<3;b++) for(int t=0;t<8;t++){ if(LT_[t]>H-.6||(v>1&&v-LB_[b]*LT_[t]<-.3)) continue; THEM(-LB_[b],1e9,LT_[t],di2(v,-LB_[b],LT_[t],a2,H,vd)+P.KV*vh2(v,-LB_[b],LT_[t],a2,H,vd)) } }
    if(i>=na) break; double a=A[i],dm=Dm[i],tb=TB[i]; if(i>0&&Uu[i]<=best) return -1e9;
    for(int k=0;k<KT;k++){ double d=di2(v,a,tb,a2,k*P.DTP,vd); if(d>dm)d=dm; double x_,y_,c_,s_; tren(X,Y,C,S,ds,d,&x_,&y_,&c_,&s_); px[k]=x_;py[k]=y_;pc[k]=c_;ps[k]=s_; }
    int h1=0,h2=0; float iv0;
#define THU_CHAM(w,hit) { hit=0; if((w)->de<(w)->rs+2.2){ for(int k=1;k<=3;k++) if(dd2(px[k]+e->rr*pc[k],py[k]+e->rr*ps[k],px[k]+e->fd*pc[k],py[k]+e->fd*ps[k],(w)->ax[k],(w)->ay[k],(w)->bx[k],(w)->by[k])<(w)->tg2){hit=1;break;} } \
      const float*ax=(w)->ax,*ay=(w)->ay,*bx=(w)->bx,*by=(w)->by; int km=(w)->kmax; iv0=(w)->iv; for(int z=0;z<(w)->nq&&!hit;z++){ float of=(w)->ofs[z]; const float*th=(w)->th2[z]; int c=0; \
        for(int k=1;k<km;k++){ float mx=px[k]+of*pc[k],my=py[k]+of*ps[k],ux=bx[k]-ax[k],uy=by[k]-ay[k],vx=mx-ax[k],vy=my-ay[k],t=(vx*ux+vy*uy)*iv0; t=t<0?0:(t>1?1:t); vx-=t*ux;vy-=t*uy; c+=(vx*vx+vy*vy<th[k]); } if(c) hit=1; } }
    int hit; if(l1>=0){ THU_CHAM(G+l1,hit) if(hit){ h1=1; if(kq<0) wy=G[l1].id+1; } } if(!h1&&l2>=0){ THU_CHAM(G+l2,hit) if(hit){ h2=1; if(kq<0) wy=G[l2].id+1; } }
    for(int q=0;q<ng&&!h1;q++){ if(q==l1||q==l2) continue; Ng*w=G+q; if(w->nh==2&&h2) continue; THU_CHAM(w,hit) if(hit){ if(w->nh==1){h1=1;l1=q;} else {h2=1;l2=q;} if(kq<0) wy=w->id+1; } }
    if(!h1&&nk_>0){ double S_=di2(v,a,tb,a2,H,vd),Sd=fmin(dm,S_),ve=dm<S_?0:vh2(v,a,tb,a2,H,vd),S2=fmin(Sd+P.TGIU*ve,fmax(Dx,Sd)); int tc=0; for(int z=0;z<nk_;z++) if(Sd>gi[z]-.05&&Sd<go[z]&&S2<go[z]&&!(gi[z]<=0&&Sd<=.05)){ tc=gid[z]+1; break; } if(tc){ if(!h2&&kt<0) kt=i; if(kq<0) wy=tc; continue; } }
    if(!h1&&ad<-98){ ad=a;dmd=dm;adt=tb; } if(!h1&&!h2){ kq=i; break; } vic1=h1; }
  (void)vic1; cu1=l1>=0?G[l1].id:-1; cu2=l2>=0?G[l2].id:-1;
  if(kq<0&&kt>=0){ kq=kt; if(ad<-98){ad=A[kt];dmd=Dm[kt];adt=TB[kt];} }
  if(kq<0){ r->a=v>.05?-P.BMAX:0; r->dm=1e9; r->tb=1e9; r->ad=ad>-98?ad:r->a; r->dmd=dmd; r->tbd=ad>-98?adt:1e9; r->why=wy; return GT(v,r->a)-P.PWM*VP+bon; }
  if(kq>0) r->why=wy; r->a=A[kq]; r->dm=Dm[kq]; r->tb=TB[kq]; r->ad=ad;r->dmd=dmd; r->tbd=adt;
  return Uu[kq]-P.PWM*VP+bon; }

/* ---- chon lai duong mau theo vi tri ngang thuc khi toi gan vach */
static double chen(const Veh*e,int i,int j){ const Lib*L=LB+i; double p=0; int j1=L->iout; if(j1>L->n-1)j1=L->n-1; if(j<L->iin-4) j=L->iin-4; if(j<0)j=0;
  for(int k=0;k<NL;k++){ const Veh*o=E+LST[k]; if(o==e||o->arm!=(e->arm^1)||(o->mv!=MVL&&o->mv!=MVU)) continue; const Lib*M=LB+o->lib; int k0=(int)o->ip,k1=M->iout; if(k0<M->iin-24||k0>=k1) continue; if(k0<M->iin-4) k0=M->iin-4; if(k1>M->n-1)k1=M->n-1; double R=e->rb+o->rb+.25,q=o->qt; int c=0;
    for(int m=j;m<=j1;m+=2){ int h=0; for(int u=k0;u<=k1;u+=2){ double dx=L->X[m]-(M->X[u]-q*M->S[u]),dy=L->Y[m]-(M->Y[u]+q*M->C[u]); if(dx*dx+dy*dy<R*R){h=1;break;} } c+=h; }
    if(c){ double z=fmin(1,c/5.0)*(o->cls==MC&&e->cls==MC?.5:1); p+=z; } }
  return p; }
/* cac duong mau di qua gan cho xe dang dung, xep theo do lech */
static int ungvien(Veh*e,int K,int*li,int*ij,double*wi,double lam,double dhm,double nh,int muoi){ int g=e->arm*12+e->mv*3+e->cls,n=NHN[g]; const int*ds=NHI+NHO[g]; if(n<2) return 0; double back=LB[e->lib].iin-e->ip,fx=e->x,fy=e->y; int th=n>160?160:n,m=0; uint64_t r0=mix(SEED*7919ULL+e->id*31ULL+5+muoi*977ULL);
  for(int k=0;k<th;k++){ int i=ds[(r0+k*(uint64_t)(n/th>0?n/th:1))%n]; const Lib*L=LB+i; int j=(int)(L->iin-back+.5); if(j<0) j=0; if(j>L->n-1) j=L->n-1; for(int z=0;z<3;z++){ double al=(fx-L->X[j])*L->C[j]+(fy-L->Y[j])*L->S[j]; j+=(int)(al/RS); if(j<0) j=0; if(j>L->n-1) j=L->n-1; }
    double al=(fx-L->X[j])*L->C[j]+(fy-L->Y[j])*L->S[j],la=-(fx-L->X[j])*L->S[j]+(fy-L->Y[j])*L->C[j],dh=fabs(e->c*L->S[j]-e->s*L->C[j]); if(fabs(al)>1.5||fabs(la)>lam||dh>dhm||e->c*L->C[j]+e->s*L->S[j]<.3) continue; double w=fabs(la)+dh+nh*u01(e->id*4096ULL+i,9+muoi);
    int p=m<K?m++:K; if(p==K){ if(w>=wi[K-1]) continue; p=K-1; } while(p>0&&wi[p-1]>w){ wi[p]=wi[p-1];li[p]=li[p-1];ij[p]=ij[p-1];p--; } wi[p]=w;li[p]=i;ij[p]=j; }
  return m; }
static void chonlai(Veh*e){ int li[12],ij[12]; double wi[12]; int trai=(e->mv==MVL||e->mv==MVU)&&P.CHEO>0,m=ungvien(e,trai?12:1,li,ij,wi,9,2,.35,0); if(!m) return; int b=0; double bw=1e9; for(int k=0;k<m;k++){ double w=wi[k]+(trai?P.CHEO*(e->cls==MC?1:.35)*chen(e,li[k],ij[k]):0); if(w<bw){bw=w;b=k;} }
  const Lib*L=LB+li[b]; int j=ij[b]; e->lib=li[b]; e->ip=j; e->q=-(e->x-L->X[j])*L->S[j]+(e->y-L->Y[j])*L->C[j]; e->qt=e->q; }

static const double SH0[9]={0,.5,-.5,1.0,-1.0,1.7,-1.7,2.6,-2.6}, SH1[7]={0,.4,-.4,.9,-.9,1.6,-1.6}, SH2[7]={0,.5,-.5,1.0,-1.0,1.8,-1.8};
/* gia cua viec o lech duong mau q met; xe re trai khong dat ra phia phai (di sau them vao nut) chi de khoi phai cho */
static inline double GIAQ(const Veh*e,double q){ return (P.CR+((e->mv==MVL&&e->in&&q>0)?P.CRL:0))*fabs(q); }
static void quyet(Veh*e){ if(!e->in){ e->tgr=batxanh(e->sig); if(e->lag<0&&e->sig>=0){ double kx=kexanh(e->sig); if(kx-T<-e->lag) e->tgr=kx; } } if(P.CHON>0&&!e->dc_){ double b=(LB[e->lib].iin-e->ip)*RS; if(b<P.CHON&&(e->v>.3||b<4.5)){ chonlai(e); e->dc_=1; } }
  int nb[VM],n=gan(e,nb); double H=(KT-1)*P.DTP,ds=cl((e->v*H+3.0)/(NP-3),P.DS0,1.5); if(e->cls==CAR) ds=cl((e->v*H+6)/(NP-3),P.DS1,1.6); if(e->cls==HV) ds=cl((e->v*H+10)/(NP-3),P.DS1,1.7);
  Kq r,b; double q0=e->qt,bq=q0; double S0=thu(e,e->lib,e->ip,q0,ds,nb,n,-1e8,&r); b=r; SOI("T %.1f x %.2f %.2f h %.0f v %.2f q0 %.2f td %.1f lib %d ip-iin %.1f | goc S %.2f a %.2f dm %.2f ad %.2f dx %.1f why %d\n",T,e->x,e->y,atan2(e->s,e->c)*57.3,e->v,q0,e->tstop,e->lib,e->ip-LB[e->lib].iin,S0,r.a,r.dm>99?99:r.dm,r.ad,r.dx,r.why-1) double vd=fmin(e->vm,r.vc),Sf=di(e->v,e->am*(1-pow(fmin(1,e->v/vd),4)),H,vd)+P.KV*vh(e->v,e->am*(1-pow(fmin(1,e->v/vd),4)),H,vd)+(e->in?P.CXA*fmin(P.LXA,(NP-1)*ds):0),U0=S0-GIAQ(e,q0),Ub=U0+P.GAIN;
  double qa=-99,qb=99; if(!e->in&&QLO){ qa=QLO[e->lib];qb=QHI[e->lib]; }       /* tren duong vao: khong leo dai phan cach, khong leo via */
  /* o duong vao, den xanh ma xe dung im vi mot xe cung chieu nam ngang hay phia sau minh (hai than sat nhau, khong ai nhuc nhich duoc): xe o phia truoc duoc danh lai ne ra nhu khi o trong nut */
  int kb=0; if(P.NEVAO>.5&&!e->in&&e->cls!=MC&&e->v<.1&&e->tstop>3&&r.why>0&&e->sig>=0){ double tr; if(den(e->sig,T,&tr)==0) for(int q=0;q<n;q++){ Veh*o=E+nb[q]; if(o->id+1==r.why){ double fo=(o->x+o->fd*o->c-e->x)*e->c+(o->y+o->fd*o->s-e->y)*e->s; if(e->c*o->c+e->s*o->s>.7&&fo<e->fd){ kb=1; ST[17]+=1; } break; } } }
  double cd=e->cls==MC?P.CD:P.CDC*((e->in||kb)?1:P.CDV); int nguoc=0; if(r.why>0) for(int q=0;q<n;q++){ Veh*o=E+nb[q]; if(o->id+1==r.why){ if(P.PTT>0&&e->in&&e->mv==MVT&&o->arm==(e->arm^1)&&(o->mv==MVL||o->mv==MVU)) nguoc=3; else if(P.PTL>0&&e->in&&e->mv==MVL&&o->mv==MVT&&o->arm==(e->arm^1)) nguoc=4; else if(e->c*o->c+e->s*o->s<-.3) nguoc=(e->mv==MVL||e->mv==MVU)&&(o->mv==MVL||o->mv==MVU)&&o->arm==(e->arm^1)?2:1; break; } }
  double noi=e->in?cl((fmax(e->tstop,e->ngk>0?T-e->tneo:0)-P.TKET)/6.0,0,1):0; cd*=1-.7*noi; if(noi>0) Ub=U0+P.GAIN*(1-.7*noi);
  if(S0<Sf-0.6&&P.NOSIDE<.5&&r.why!=-1){ const double*sh=e->cls==MC?SH0:e->cls==CAR?SH1:SH2; int nk=e->cls==MC?9:7; double qm=(!e->in&&e->cls!=MC&&!kb)?P.QMV:QM_(e->cls)*(1+noi),rem=(LB[e->lib].iout-e->ip)*RS,ql=P.QE0+P.QE1*fmax(0,rem);
    const double gm=kb?.5:(e->cls!=MC&&e->ngk>0)?1+noi:1; for(int k=1;k<nk;k++){ double qk=q0+sh[k]*gm,giu=(!e->in&&!kb&&sh[k]<0&&e->mv==MVT)?1+P.PVT:1; if((fabs(qk)>qm||fabs(qk)>ql)&&fabs(qk)>fabs(q0)) continue; if((qk<qa&&qk<q0)||(qk>qb&&qk>q0)) continue; double cost=cd*fabs(sh[k])*(nguoc==1&&sh[k]<0?1+P.PHAI:nguoc==2?(sh[k]>0?1+P.PHA2:.6):nguoc==3?(sh[k]<0?1+P.PTT:1/(1+P.PTP)):nguoc==4?(sh[k]>0?1+P.PTL:1):giu)+GIAQ(e,qk),need=Ub+cost; if(need>=Sf) continue;
      double Sk=thu(e,e->lib,e->ip,qk,ds,nb,n,need,&r); SOI("   lach %.1f q %.2f can %.2f S %.2f a %.2f dx %.1f why %d vp %.2f\n",sh[k],qk,need,Sk<-1e8?-99:Sk,r.a,r.dx,r.why-1,VP) if(Sk<-1e8) continue; double U=Sk-cost; if(U>Ub){Ub=U;bq=qk;b=r;} } }
  if(P.NHAY<1&&e->in&&e->v<2.0&&e->cls!=HV&&Ub-P.GAIN<.5*Sf&&P.NOSIDE<.5&&r.why!=-1){ double qm=QM_(e->cls)+.5; NH_=P.NHAY; for(int k=0;k<(e->cls==MC?9:7);k++){ double shk=e->cls==MC?SH0[k]:SH1[k],qk=q0+shk; if(fabs(qk)>qm&&fabs(qk)>fabs(q0)) continue; double cost=.5*cd*fabs(shk)*(nguoc==2?(shk>0?1+P.PHA2:.6):1)+P.CNH+GIAQ(e,qk),need=Ub+cost; if(need>=Sf) continue; double Sk=thu(e,e->lib,e->ip,qk,ds,nb,n,need,&r); if(Sk<-1e8) continue; double U=Sk-cost; if(U>Ub){Ub=U;bq=qk;b=r;} } NH_=1; }
  if(P.KDOI>.5&&e->in&&T>=e->tdoi&&S0<P.KDS*Sf){ int li[4],ij[4]; double wi[4]; int K=(int)P.KDOI; if(K>4)K=4; e->tdoi=T+P.TDOI; int m=ungvien(e,K,li,ij,wi,1.3,.5,1.0,1+(int)(T*5)%97),bl=-1,bi=0; for(int k=0;k<m;k++){ const Lib*L=LB+li[k]; int j=ij[k]; double qk=(-(e->x-L->X[j])*L->S[j]+(e->y-L->Y[j])*L->C[j]),cost=P.CDOI+GIAQ(e,qk),need=Ub+cost; if(need>=Sf) continue; double Sk=thu(e,li[k],j,qk,ds,nb,n,need,&r); SOI("   doi %d q %.2f can %.2f S %.2f dx %.1f why %d\n",li[k],qk,need,Sk<-1e8?-99:Sk,r.dx,r.why-1) if(Sk<-1e8) continue; double U=Sk-cost; if(U>Ub){Ub=U;bq=qk;b=r;bl=li[k];bi=j;} } if(bl>=0){ e->lib=bl;e->ip=bi; ST[11]+=1; } }
  e->qt=bq; e->ds=ds; e->trav=0; memcpy(e->X,b.X,sizeof b.X);memcpy(e->Y,b.Y,sizeof b.X);memcpy(e->C,b.C,sizeof b.X);memcpy(e->S,b.S,sizeof b.X); e->acmd=b.a;e->ades=b.ad>-98?b.ad:b.a;e->tbd=T+(b.ad>-98?b.tbd:b.tb);e->dm=b.dm;e->dmd=b.dmd;e->vc=b.vc;e->arcstop=b.as;e->why=b.why;
  /* phan xa khi khoi dong: xe dang dung thay trong roi moi nhich sau TRQ giay (song khoi dong chay nguoc hang cho) */
  { double tq=TRQ_(e->cls)*(e->in?P.TRB:1);
    /* nguoi ngay truoc duoc di ma chua lan banh: chua tinh phan xa (song khoi dong chay nguoc hang cho theo tung nguoi, khong theo y dinh da bao) */
    int cho=0; if(P.SONG>0&&!e->in&&e->v<.1&&e->sig>=0){ double tb0=batxanh(e->sig),tr0; if(tb0>=0&&T-tb0<P.SONT&&den(e->sig,T,&tr0)==0) for(int q=0;q<n&&!cho;q++){ const Veh*o=E+nb[q]; if(o->arm!=e->arm||o->in||o->v>=.15) continue; double cg=o->c*e->c+o->s*e->s; if(cg<.7) continue; if(o->sig>=0&&den(o->sig,T,&tr0)!=0) continue; double dx=o->x-e->x,dy=o->y-e->y,kh=dx*e->c+dy*e->s+o->rr-e->fd,la=-dx*e->s+dy*e->c; if(kh>-.3&&kh<P.SONG&&fabs(la)<e->rb+o->rb+P.SONW) cho=1; } }
    if(e->v<.1){ if(cho){ e->tkd=0;e->muon=0;e->acmd=0;e->ades=-1;e->tbd=T+tq+.3;e->dm=e->dmd=1e9; } else if(e->why==-1){e->tkd=tq;e->muon=0;} else if(e->acmd<=.05&&e->dm>1e8){e->tkd=0;e->muon=0;} else { e->muon=1; if(e->tkd<tq-1e-6){ e->acmd=0;e->ades=-1;e->tbd=T+tq-e->tkd;e->dm=e->dmd=1e9; } } } else {e->muon=0; e->tkd=tq;} }
  if(T<e->gv){ e->acmd=e->v>.05?-2:0; e->ades=0; e->tbd=1e9; e->dm=e->dmd=1e9; }
  e->Sb=fmin(b.dm,di2(e->v,b.a,b.tb,e->am,H,fmin(e->vm,b.vc)));
  for(int m=0;m<NP;m++){ e->FX[m]=b.X[m]+e->fd*b.C[m]; e->FY[m]=b.Y[m]+e->fd*b.S[m]; } }

/* ---- cong bo: cho o cua than xe trong 4 s toi, theo y dinh va neu phanh em */
static inline double tpha(const Veh*e){ return e->tbd>1e8?1e9:fmax(0,e->tbd-T); }
static void congbo(Veh*e){ double tb_=tpha(e),vd=fmin(e->vm,e->vc),st=e->arcstop-e->trav,dm=e->dmd-e->trav,x,y,c,s; if(st<0)st=0; if(dm<0)dm=0; float*bb=e->bb,*bp=e->bp; bb[0]=bp[0]=bb[2]=bp[2]=1e9; bb[1]=bp[1]=bb[3]=bp[3]=-1e9; float*bf=e->bf; e->cof=P.PHF>0&&e->v>.5&&e->why!=-1; double af=e->ades; if(e->cof){ double a0=e->am*(1-pow(fmin(1,e->v/vd),4)); af=fmax(af,P.PHF*a0+(1-P.PHF)*e->ades); bf[0]=bf[2]=1e9; bf[1]=bf[3]=-1e9; }
  for(int k=0;k<KT;k++){ double t=k*P.DTP,d=di2(e->v,e->ades,tb_,e->am,t,vd); if(d>dm)d=dm; if(d>st)d=st; if(k==KT-1) e->arcE=e->trav+d; tai(e,e->trav+d,&x,&y,&c,&s); e->pax[k]=x+e->rr*c;e->pay[k]=y+e->rr*s;e->pbx[k]=x+e->fd*c;e->pby[k]=y+e->fd*s; BB(bb,e->pax[k],e->pay[k]) BB(bb,e->pbx[k],e->pby[k])
    d=di(e->v,-P.BC,t,vd); if(d>st)d=st; tai(e,e->trav+d,&x,&y,&c,&s); e->bax[k]=x+e->rr*c;e->bay[k]=y+e->rr*s;e->bbx[k]=x+e->fd*c;e->bby[k]=y+e->fd*s; BB(bp,e->bax[k],e->bay[k]) BB(bp,e->bbx[k],e->bby[k]) if(e->cof){ d=di(e->v,af,t,vd); if(d>st)d=st; tai(e,e->trav+d,&x,&y,&c,&s); e->fax[k]=x+e->rr*c;e->fay[k]=y+e->rr*s;e->fbx[k]=x+e->fd*c;e->fby[k]=y+e->fd*s; BB(bf,e->fax[k],e->fay[k]) BB(bf,e->fbx[k],e->fby[k]) } } }

/* gio di het d theo y dinh da cong bo (co tinh viec dang phai cho xe khac) */
static double toikh(const Veh*e,double d){ double tb=tpha(e),vd=fmin(e->vm,e->vc),H=(KT-1)*P.DTP,dm=e->dmd-e->trav; if(dm<0)dm=0; if(d<dm){ for(int k=1;k<KT;k++) if(di2(e->v,e->ades,tb,e->am,k*P.DTP,vd)>=d){ double a=di2(e->v,e->ades,tb,e->am,(k-1)*P.DTP,vd),b=di2(e->v,e->ades,tb,e->am,k*P.DTP,vd); return (k-1+(d-a)/(b-a+1e-9))*P.DTP; } } double p=fmin(dm,di2(e->v,e->ades,tb,e->am,H,vd)); return H+(d-p)/cl(vh2(e->v,e->ades,tb,e->am,H,vd),1.0,fmax(1.0,vd)); }

/* He so logit uoc luong tu quy dao gio 1 (bang tab:logit cua bai bao); khong chinh tay. Cot: hang so, lead (1/s), xe re la oto, xe thang la oto,
   xe re cham hon 1 m/s, xe thang cham hon 1 m/s, co xe re khac vua qua truoc, co xe thang khac vua qua truoc. Hang 0: re trai; hang 1: quay dau. */
/* toc do va gia toc dien hinh dung khi uoc luong (luat_thu_tu.py): hang L, T, U; cot xe may, o to, xe lon */
static const double VTB[3][3]={{6.0,5.0,4.5},{8.3,7.0,6.0},{3.5,2.8,2.5}}, ATB[3]={1.3,.95,.8};
static const double LGT[2][8]={{-2.40,3.36,2.69,-1.96,-1.02,2.76,1.58,-0.87},{0.28,2.84,1.72,-2.30,-1.46,0.00,0.28,-0.44}};
/* ---- ai di truoc: moi cap co duong gap nhau */
/* dot nhuong: phan ngau nhien cua quy tac ai di truoc duoc chia chung cho nhung cap cat nhau cung cho, cung luc (tuong quan exp(-(d/TAW)^2)),
   cho tung nguoi va cho tung cap; xac suat cua moi cap van dung bang logit */
static double nghich(double q){ static const double a[]={-3.969683028665376e+01,2.209460984245205e+02,-2.759285104469687e+02,1.383577518672690e+02,-3.066479806614716e+01,2.506628277459239e+00},b[]={-5.447609879822406e+01,1.615858368580409e+02,-1.556989798598866e+02,6.680131188771972e+01,-1.328068155288572e+01},c[]={-7.784894002430293e-03,-3.223964580411365e-01,-2.400758277161838e+00,-2.549732539343734e+00,4.374664141464968e+00,2.938163982698783e+00},d[]={7.784695709041462e-03,3.224671290700398e-01,2.445134137142996e+00,3.754408661907416e+00};
  if(q<.02425){ double r=sqrt(-2*log(q)); return (((((c[0]*r+c[1])*r+c[2])*r+c[3])*r+c[4])*r+c[5])/((((d[0]*r+d[1])*r+d[2])*r+d[3])*r+1); } if(q>1-.02425) return -nghich(1-q); double r=q-.5,z=r*r; return (((((a[0]*z+a[1])*z+a[2])*z+a[3])*z+a[4])*z+a[5])*r/(((((b[0]*z+b[1])*z+b[2])*z+b[3])*z+b[4])*z+1); }
static double songw(int k,double t){ double s=P.TAW/2,g=.5,a=0,b=0; int m0=(int)floor((t-3*s)/g),m1=(int)ceil((t+3*s)/g); for(int m=m0;m<=m1;m++){ double w=(t-m*g)/s; w=exp(-.5*w*w); a+=w*nghich(u01(((uint64_t)(k+1)<<40)|(uint64_t)(m+100000),91)); b+=w*w; } return a/sqrt(b); }
/* o to re trai da vao trong dong di thang nguoc chieu */
static inline int trongdong(const Veh*e){ if(!e->in||e->cls==MC||e->mv!=MVL||!(BD1[e->lib]>0)) return 0; double m=e->ip*RS+e->of+e->hL,d=e->ip*RS+e->of-e->hL; return m>BD0[e->lib]*RS&&d<BD1[e->lib]*RS; }
static float *SNG,*WT[4]; static int NWT;
static double songt(int k,double t){ int m=(int)(t*10+.5); return WT[k][m<0?0:(m>=NWT?NWT-1:m)]; }
static void thutu(void){
  static float bx[VM][4],RX[VM][3],RY[VM][3]; static int16_t TR[VM][5]; static uint8_t NTR[VM];
  for(int k=0;k<NL;k++){ int ie=LST[k]; Veh*e=E+ie; float*b=bx[ie]; b[0]=b[2]=1e9;b[1]=b[3]=-1e9; double st=e->arcstop; e->khoa=0; for(int m=0;m<NP;m++){ if(m*e->ds>st+.5*e->ds) break; e->khoa=m+1; BB(b,e->FX[m],e->FY[m]) } for(int z=0;z<3;z++){ double w=e->rr+(e->fd-e->rr)*z/2.0; RX[ie][z]=e->x+w*e->c; RY[ie][z]=e->y+w*e->s; BB(b,RX[ie][z],RY[ie][z]) }
    NTR[ie]=0; if(e->ip<LB[e->lib].iin-20) continue; double tam=1.5*fmax(e->v,2.0)+2.5; for(int z=0;z<NL&&NTR[ie]<5;z++){ int io=LST[z]; if(io==ie) continue; Veh*o=E+io; if(o->arm!=e->arm||o->mv!=e->mv) continue; double dx=o->x-e->x,dy=o->y-e->y,f=dx*e->c+dy*e->s,l=fabs(-dx*e->s+dy*e->c); if(f>.5&&f<tam&&l<3.0) TR[ie][NTR[ie]++]=io; } }
  for(int a=0;a<NL;a++){ int ia=LST[a]; Veh*e=E+ia; for(int b=a+1;b<NL;b++){ int ib=LST[b]; Veh*o=E+ib; float*A=bx[ia],*B=bx[ib]; int8_t*w1=ORD+ia*VM+ib,*w2=ORD+ib*VM+ia; double R=e->rb+o->rb+P.ORNG;
      if(A[0]>B[1]+R||B[0]>A[1]+R||A[2]>B[3]+R||B[2]>A[3]+R){ if(*w1){*w1=*w2=0;} continue; }
      float r2=R*R; int mi=99,ni=99,ml=-1,nl=-1,m_a=(int)(e->trav/e->ds),m_b=(int)(o->trav/o->ds),e_o=0,o_e=0; float md[NP],e_at=1e9,o_at=1e9; for(int n=0;n<NP;n++) md[n]=1e9;
      for(int m=m_a;m<e->khoa;m++){ float bd=1e9,X=e->FX[m],Y=e->FY[m]; for(int n=m_b;n<o->khoa;n++){ float dx=X-o->FX[n],dy=Y-o->FY[n],d=dx*dx+dy*dy; if(d<bd)bd=d; if(d<md[n])md[n]=d; } if(bd<r2){ if(mi==99) mi=m; if(ml<0||m-ml<=2) ml=m; } if(!e_o) for(int z=0;z<3;z++){ float dx=X-RX[ib][z],dy=Y-RY[ib][z]; if(dx*dx+dy*dy<r2){e_o=1;e_at=m;break;} } }
      for(int n=m_b;n<o->khoa&&!o_e;n++) for(int z=0;z<3;z++){ float dx=RX[ia][z]-o->FX[n],dy=RY[ia][z]-o->FY[n]; if(dx*dx+dy*dy<r2){o_e=1;o_at=n;break;} }
      if(mi<99) for(int n=m_b;n<o->khoa;n++) if(md[n]<r2){ if(ni==99) ni=n; if(nl<0||n-nl<=2) nl=n; else break; }
      double da,db; int ma,mb_;
      if(e_o||o_e){ if(e_o&&o_e){ da=fmax(0,e_at*e->ds-e->trav); db=fmax(0,o_at*o->ds-o->trav); ma=(int)e_at; mb_=(int)o_at; } else if(e_o){ da=fmax(.5,e_at*e->ds-e->trav); db=0; ma=(int)e_at; mb_=m_b; } else { da=0; db=fmax(.5,o_at*o->ds-o->trav); ma=m_a; mb_=(int)o_at; } }
      else if(mi<99&&ni<99){ da=fmax(0,mi*e->ds-e->trav); db=fmax(0,ni*o->ds-o->trav); ma=mi; mb_=ni; } else { if(*w1){*w1=*w2=0;} continue; }
      double dot=e->C[ma]*o->C[mb_]+e->S[ma]*o->S[mb_],th=0,ea,eb,lead; { double va_=fmin(e->vm,e->vc),vb_=fmin(o->vm,o->vc),aa=e->am,ab=o->am; int ke=e->why>0&&e->why!=o->id+1,ko=o->why>0&&o->why!=e->id+1;
        if(P.THAY>.5&&dot<.7&&e->arm!=o->arm){ int la_=e->mv==MVL||e->mv==MVU,lb_=o->mv==MVL||o->mv==MVU;     /* cap re - thang: tinh gio toi dung nhu khi uoc luong: toc do hien tai, tang toc dien hinh; xe dang chay khong tru viec bam xe truoc */
          if(la_!=lb_){ if(P.THAY>2.5){ aa=ATB[e->cls]; ab=ATB[o->cls]; va_=VTB[e->mv==MVL?0:e->mv==MVU?2:1][e->cls]; vb_=VTB[o->mv==MVL?0:o->mv==MVU?2:1][o->cls]; }
            if(la_){ if(o->v>1) ko=0; if(P.THAY>1.5&&e->v>1) ke=0; } else { if(e->v>1) ke=0; if(P.THAY>1.5&&o->v>1) ko=0; } if(P.THAY>3.5) ke=ko=0; } }
        ea=toi(da,e->v,aa,va_);eb=toi(db,o->v,ab,vb_);
        if(P.LATE<.5){ if(ke&&da>0) ea=fmax(ea,toikh(e,da)); if(ko&&db>0) eb=fmax(eb,toikh(o,db)); } lead=eb-ea;
        if(P.DONV>0&&dot<.7){ double ca=da+fmin(P.DOI0,ml>=0&&mi<99?(ml-mi)*e->ds:0)+2*e->hL,cb=db+fmin(P.DOI0,nl>=0&&ni<99?(nl-ni)*o->ds:0)+2*o->hL; double xa=toi(ca,e->v,aa,va_),xb=toi(cb,o->v,ab,vb_); if(ke) xa=fmax(xa,toikh(e,ca)); if(ko) xb=fmax(xb,toikh(o,cb)); lead=(1-P.DONV)*lead+P.DONV*.5*((eb+xb)-(ea+xa)); } }
      if((e->nhg==o->id+1&&T<e->tnhg)||(o->nhg==e->id+1&&T<o->tnhg)){ int m_=(e->nhg==o->id+1&&T<e->tnhg)?-1:1; *w1=m_;*w2=-m_; continue; }     /* vua nhuong nhau de go vong ket */
      /* than xe kia dang dung chan duong minh ma minh khong chan duong no: no phai di truoc moi go duoc */
      int sot=0; if(P.TDUNG>.5&&e->sig>=0&&o->sig>=0&&e->sig!=o->sig){ int p1=e->in&&e->tvao<o->tgr,p2=o->in&&o->tvao<e->tgr; if(p1!=p2) sot=p1?1:-1; }
      if(P.CHAN>0&&!sot&&(e_o||o_e)&&e->in&&o->in&&e->v<.5&&o->v<.5&&e->tstop>P.TCH&&o->tstop>P.TCH&&dot<.7){ int m_=0; if(e_o&&!o_e){ if(da<P.CHAN) m_=-1; } else if(o_e&&!e_o){ if(db<P.CHAN) m_=1; } else if(e->cls!=o->cls&&da<P.CHAN&&db<P.CHAN) m_=e->cls>o->cls?1:-1; if(m_){ *w1=m_;*w2=-m_; continue; } }
      if(P.TDUNG>.5&&e->sig>=0&&o->sig>=0&&e->sig!=o->sig){ int p1=e->in&&e->tvao<o->tgr,p2=o->in&&o->tvao<e->tgr; if(p1!=p2){ int m_=p1?1:-1; *w1=m_;*w2=-m_; continue; } }     /* da o trong nut truoc khi den cua xe kia bat xanh: di truoc */
      if(P.VAOD>0&&dot<.7&&e->arm==(o->arm^1)){ int k1=o->mv==MVT&&trongdong(e),k2=e->mv==MVT&&trongdong(o); if(k1!=k2){ double vv=k1?o->v:e->v,dd=k1?db:da; if(vv*vv/(2*fmax(dd-.5,.1))<P.VAOD){ int m_=k1?1:-1; *w1=m_;*w2=-m_; continue; } } }     /* o to re da vao trong dong thi di truoc, neu xe di thang con phanh kip */
      if(dot<.7&&e->arm!=o->arm){ int la=e->mv==MVL||e->mv==MVU,lb=o->mv==MVL||o->mv==MVU; if(la!=lb){ Veh*r_=la?e:o,*f_=la?o:e; int ir=la?ia:ib,iF=la?ib:ia; const double*G=LGT[r_->mv==MVU]; double bt=G[1];
          double u=u01(((uint64_t)(e->id<o->id?e->id:o->id)<<20)|(uint64_t)(e->id<o->id?o->id:e->id),77),z=log(u/(1-u))/bt; if(e->id>o->id) z=-z;
          double w=G[0]+P.DB0; if(P.DBC!=0&&r_->cls!=MC&&f_->cls==MC) w+=P.DBC; if(r_->cls!=MC) w+=G[2]; if(f_->cls!=MC) w+=G[3]+P.DGC; if(r_->v<1) w+=G[4]; if(f_->v<1) w+=G[5];
          if(P.KGR>.5){ for(int k=0;k<NTR[ir];k++) if(ORD[(int)TR[ir][k]*VM+iF]>0){ w+=G[6]; break; } for(int k=0;k<NTR[iF];k++) if(ORD[(int)TR[iF][k]*VM+ir]>0){ w+=G[7]; break; } }
          w/=bt; if(P.RHW>0){ float*sg=SNG+(ia<ib?(size_t)ia*VM+ib:(size_t)ib*VM+ia); if(*w1==0||P.RHD>.5){ double n=sqrt(P.RHW)*songt(r_->arm,T+fmin(6.0,fmin(ea,eb)))+sqrt(P.RHI)*nghich(u01(r_->id,92))+sqrt(P.RHJ)*nghich(u01(f_->id,93)),con=1-P.RHW-P.RHI-P.RHJ; if(con>1e-9) n+=sqrt(con)*nghich(u); double q=.5*erfc(-n/1.4142135623730951); q=cl(q,1e-9,1-1e-9); *sg=(float)(log(q/(1-q))/bt); } z=la?*sg:-*sg; }
          th=(la?w:-w)+z; if(P.STRICT>.5) th=la?-50:50; } }
      else if(dot<.7&&e->arm==o->arm){ if(e->mv==MVU&&e->cls==CAR&&o->mv!=MVU) th=P.UCAR; else if(o->mv==MVU&&o->cls==CAR&&e->mv!=MVU) th=-P.UCAR; }
      double val=lead+th; int cu=*w1,moi=cu==0?(val>0?1:-1):cu>0?(val<-P.HYS?-1:1):(val>P.HYS?1:-1); *w1=moi;*w2=-moi; } }
  /* nhat quan: ai di truoc xe dau thi cung di truoc nhung xe dang bi chinh xe do chan ngay phia sau, vi chung khong the toi truoc */
  if(P.NQ>.5){ static int KHE[1<<20]; const int MK=(1<<20)-1; for(int k=0;k<NL;k++) KHE[E[LST[k]].id&MK]=LST[k];
    for(int lap=0;lap<3;lap++){ int doi_=0; for(int k=0;k<NL;k++){ int ie=LST[k]; Veh*e=E+ie; if(e->why<=0) continue; int io=KHE[(e->why-1)&MK]; Veh*o=E+io; if(!o->act||o->id!=e->why-1||o->arm!=e->arm||e->c*o->c+e->s*o->s<.5) continue; double f=(o->x-e->x)*e->c+(o->y-e->y)*e->s; if(f<.3||f>14) continue;
      for(int z=0;z<NL;z++){ int ii=LST[z]; if(ii==ie||ii==io||E[ii].arm==e->arm) continue; if(ORD[ii*VM+io]>0&&ORD[ii*VM+ie]<0){ ORD[ii*VM+ie]=1; ORD[ie*VM+ii]=-1; doi_++; } } } if(!doi_) break; } } }

static int cham(const Veh*e,double x,double y,double c,double s,const Veh*o){ double R=e->rb+o->rb,dx=x+e->of*c-o->x-o->of*o->c,dy=y+e->of*s-o->y-o->of*o->s,r=e->hL+o->hL+.5; if(dx*dx+dy*dy>r*r) return 0;
  return dd2(x+e->rr*c,y+e->rr*s,x+e->fd*c,y+e->fd*s,o->x+o->rr*o->c,o->y+o->rr*o->s,o->x+o->fd*o->c,o->y+o->fd*o->s)<R*R; }
static int camvao(int k,double x,double y,double c,double s){ Veh*e=E+LST[k]; for(int j=0;j<NL;j++) if(j!=k&&cham(e,x,y,c,s,E+LST[j])) return LST[j]+1; return 0; }
static void doi(Veh*e,double dx,double dy){ e->x+=dx;e->y+=dy; for(int m=0;m<NP;m++){e->X[m]+=dx;e->Y[m]+=dy;e->FX[m]+=dx;e->FY[m]+=dy;} }

/* ---- vong xe cho nhau (A cho B, B cho C, ..., Z cho A) thi khong ai di duoc: chon mot xe de nhat nhuong cho xe dang bi no chan */
static int nhich(int k,const Veh*p,double st,int lam){ Veh*e=E+LST[k]; if(e->cls==MC){ double cx=e->x+e->of*e->c-p->x,cy=e->y+e->of*e->s-p->y,la=-cx*p->s+cy*p->c,sg=la>=0?1:-1; double U[4][2]={{-p->s*sg,p->c*sg},{-e->c,-e->s},{.7*(-p->s*sg)-.7*e->c,.7*p->c*sg-.7*e->s},{.7*(-p->s*sg)+.7*e->c,.7*p->c*sg+.7*e->s}};
    for(int z=0;z<4;z++) if(!camvao(k,e->x+(st+.03)*U[z][0],e->y+(st+.03)*U[z][1],e->c,e->s)){ if(lam) doi(e,st*U[z][0],st*U[z][1]); return 1; } return 0; }
  if(camvao(k,e->x-(st+.1)*e->c,e->y-(st+.1)*e->s,e->c,e->s)) return 0; if(lam){ doi(e,-st*e->c,-st*e->s); e->ip-=st/RS; } return 1; }
/* nhuc nhich de lay cho: xe k tranh xe p; vuong xe nao dang dung phia sau hay ben canh thi xe do cung nhich theo (toi da sau xe) */
static int daylui(int k,const Veh*p,double st,int sau){ if(nhich(k,p,st,1)) return 1; if(sau<=0) return 0; Veh*e=E+LST[k]; double cx=e->x+e->of*e->c-p->x,cy=e->y+e->of*e->s-p->y,la=-cx*p->s+cy*p->c,sg=la>=0?1:-1; int nz=e->cls==MC?2:1;
  for(int z=0;z<nz;z++){ double ux=(e->cls==MC&&z==0)?-p->s*sg:-e->c,uy=(e->cls==MC&&z==0)?p->c*sg:-e->s; int h=camvao(k,e->x+(st+.12)*ux,e->y+(st+.12)*uy,e->c,e->s); if(!h) continue; Veh*o=E+h-1; if(o==p||o->v>.3||(o->cls!=MC&&e->cls==MC)) continue; int kh=-1; for(int q=0;q<NL;q++) if(LST[q]==h-1){kh=q;break;} if(kh<0||!daylui(kh,e,st+.02,sau-1)) continue; ST[16]+=1; if(nhich(k,p,st,1)) return 1; }
  return 0; }
static int chanthan(const Veh*p,const Veh*e){ double R=p->rb+e->rb+.12,R2=R*R; int m0=(int)(p->trav/p->ds); for(int m=m0;m<NP&&(m-m0)*p->ds<7;m++) for(int z=0;z<3;z++){ double w=e->rr+(e->fd-e->rr)*z/2.0,dx=p->FX[m]-e->x-w*e->c,dy=p->FY[m]-e->y-w*e->s; if(dx*dx+dy*dy<R2) return 1; } return 0; }
/* xe duoc phep di: trong nut, hay dang o truoc vach ma den nhanh minh xanh */
static inline int duocdi(const Veh*e){ double tr; return e->in||e->sig<0||(LB[e->lib].iin-e->ip<60&&den(e->sig,T,&tr)==0); }
static void gokhoa(void){ static int nx[VM],mau[VM]; for(int k=0;k<NL;k++){ int i=LST[k]; Veh*e=E+i; mau[i]=0; nx[i]=-1; if(e->v<.5&&T-e->tneo>P.TGK&&e->why>0&&duocdi(e)&&(e->in||T-batxanh(e->sig)>P.TGK+4)){ int j=IDX[e->why-1]; if(j>=0&&E[j].act&&E[j].v<.5&&T-E[j].tneo>P.TGK&&duocdi(E+j)) nx[i]=j; } }
  static int vt[VM]; for(int k=0;k<NL;k++) vt[LST[k]]=k;
  for(int k=0;k<NL;k++){ int i=LST[k]; if(mau[i]) continue; int j=i; while(j>=0&&mau[j]==0){ mau[j]=k+1; j=nx[j]; } if(j<0||mau[j]!=k+1) continue;
    int b=-1,bp=-1,bt=0; double bc=1e9; int u=j; do{ int v=nx[u]; Veh*p=E+u,*e=E+v; int than=chanthan(p,e); double c=(than?(e->cls==MC?1:e->cls==CAR?3:9)-.05*fmin(20,e->tstop-T*0):.5)+2.5*e->ngk; if(T<e->gv) c+=50; if(!than||nhich(vt[v],p,.1,0)) if(c<bc){bc=c;b=v;bp=u;bt=than;} u=v; }while(u!=j);
    if(b<0&&P.NHUC>.5){ bc=1e9; u=j; do{ int v=nx[u]; Veh*p=E+u,*e=E+v; if(chanthan(p,e)){ double c=(e->cls==MC?1:e->cls==CAR?2:9)-.05*fmin(20,p->tstop)+2.5*e->ngk; if(T<e->gv) c+=50; if(c<bc){bc=c;b=v;bp=u;bt=1;} } u=v; }while(u!=j); }
    if(b>=0){ Veh*e=E+b; e->nhg=E[bp].id+1; e->gvo=E[bp].id+1; e->tnhg=T+(e->cls==MC?8:14); e->ngk++; if(bt) e->gv=T+(e->cls==MC?3:8); ST[13]+=1; } else ST[14]+=1; } }

/* ---- mot buoc 0,1 s: di theo duong da chon; than xe that khong bao gio duoc cham nhau */
static void buoc(double dt){
  for(int k=0;k<NL;k++){ Veh*e=E+LST[k]; const Lib*L=LB+e->lib; double ac=e->acmd,a=e->a; a=ac>a?fmin(ac,a+P.JUP*dt):fmax(ac,a-(ac<-3?4:1)*P.JDN*dt); if(e->v<=0&&a<0) a=0; double v1=e->v+a*dt; if(v1<0) v1=0; if(v1<.12&&ac<=.05) v1=0; double d=.5*(e->v+v1)*dt,con=e->dm-e->trav; if(d>con){ d=fmax(0,con); v1=fmin(v1,fmax(0,sqrt(2*2.0*fmax(0,con)))); }
    double x,y,c,s,f=1; int hit=0;
    if(d>1e-6){ for(int z=0;z<3;z++){ tai(e,e->trav+d*f,&x,&y,&c,&s); hit=camvao(k,x,y,c,s); if(!hit) break; f*=.4; }
      if(hit){ Veh*o=E+hit-1; double vo=fmax(0,o->v*(o->c*e->c+o->s*e->s)); ST[1]+=1; if(e->v>vo+1.5) ST[2]+=1; e->v=fmin(e->v,vo); e->a=0; d=0; e->why=o->id+1; }
      else { if(f<1){ ST[1]+=1; v1*=f; } d*=f; double th=e->c*s-e->s*c,kx=e->cls==MC?1/P.RMX:1/RM_(e->cls)+.3; if(d>1e-4) e->kap=cl(th/d,-kx,kx); e->trav+=d; e->x=x;e->y=y;e->c=c;e->s=s; e->a=cl((v1-e->v)/dt,-8,8); e->v=v1; } }
    else { e->v=v1; e->a=v1>0?a:0; }
    /* xe may dung sat than xe khac: xich ngang ra */
    if(P.XICH>0&&e->cls==MC&&e->v<.6){ double gx=0; int co=0; for(int j=0;j<NL;j++){ if(j==k) continue; Veh*o=E+LST[j]; double dx=e->x-o->x,dy=e->y-o->y,rr=e->hL+o->hL+2.5; if(dx*dx+dy*dy>rr*rr) continue; double oax=o->x+o->rr*o->c,oay=o->y+o->rr*o->s,obx=o->x+o->fd*o->c,oby=o->y+o->fd*o->s; double dd=sqrt(dd2(e->x+e->rr*e->c,e->y+e->rr*e->s,e->x+e->fd*e->c,e->y+e->fd*e->s,oax,oay,obx,oby))-e->rb-o->rb;
          if(dd<P.XICH){ double cx=e->x+e->of*e->c,cy=e->y+e->of*e->s,ux=obx-oax,uy=oby-oay,t=cl(((cx-oax)*ux+(cy-oay)*uy)/(ux*ux+uy*uy),0,1),nx=cx-(oax+t*ux),ny=cy-(oay+t*uy),la=-nx*e->s+ny*e->c,r=sqrt(nx*nx+ny*ny)+1e-6; gx+=(P.XICH-dd)/P.XICH*la/r; co++; } }
      if(co&&fabs(gx)>.05){ double st=cl(gx,-1,1)*P.VXICH*dt; if(!camvao(k,e->x-st*e->s,e->y+st*e->c,e->c,e->s)) doi(e,-st*e->s,st*e->c); } }
    if(T<e->gv&&e->v<.1&&e->gvo>0){ int j=IDX[e->gvo-1]; if(j>=0&&E[j].act&&chanthan(E+j,e)){ if(P.NHUC>.5) daylui(k,E+j,P.VLUI*dt,4); else nhich(k,E+j,P.VLUI*dt,1); } else e->gv=0; }
    /* xe may dang chan dau xe duoc di truoc (hay xe lon hon): dat xe nep ra khoi loi di cua no */
    if(P.TNEP>0&&e->cls==MC&&e->in&&e->v<.1&&e->tstop>P.TNEP&&e->nep<2.0){ Veh*bo=0; double bd=1e9; for(int j=0;j<NL;j++){ Veh*o=E+LST[j]; if(o->why!=e->id+1||!o->in||o->v>.5||o->tstop<1) continue; if(o->cls==MC&&ORD[LST[j]*VM+LST[k]]<=0) continue; double dx=e->x+e->of*e->c-o->x-o->of*o->c,dy=e->y+e->of*e->s-o->y-o->of*o->s,d=dx*dx+dy*dy; if(d<bd){bd=d;bo=o;} }
      if(bo){ Veh*o=bo; double cx=e->x+e->of*e->c-o->x,cy=e->y+e->of*e->s-o->y,la=-cx*o->s+cy*o->c,fw=cx*o->c+cy*o->s,rel=fabs(-e->c*o->s+e->s*o->c),can=o->rb+(e->hL-e->rb)*rel+e->rb+.2; if(fw>0&&fabs(la)<can){ double st=P.VNEP*dt,sg=la>=0?1:-1; int ok=0; for(int z=0;z<4&&!ok;z++){ double ux,uy; if(z==0){ux=-o->s*sg;uy=o->c*sg;} else if(z==1){ux=.7*(-o->s*sg)+.7*o->c;uy=.7*o->c*sg+.7*o->s;} else if(z==2){ double b=(-e->c*o->s+e->s*o->c)*sg; double q=b>0?1:-1; ux=q*e->c;uy=q*e->s; if(fabs(b)<.25) continue; } else {ux=o->s*sg;uy=-o->c*sg;} if(!camvao(k,e->x+st*ux,e->y+st*uy,e->c,e->s)){ doi(e,st*ux,st*uy); e->nep+=st; ok=1; ST[12]+=1; } } } } }
    if(e->v>1) e->nep=0;
    /* ket mui: lui nhe */
    { double tl=e->cls==MC?P.TLUI0:e->cls==CAR?P.TLUI1:P.TLUI2; if(tl>0&&e->why>0&&e->tstop>tl) for(int j=0;j<NL;j++) if(E[LST[j]].id==e->why-1){ if(ORD[LST[k]*VM+LST[j]]>0) tl+=P.TLS; break; } if(tl>0&&e->in&&e->v<.05&&e->tstop>tl&&e->Sb<.3&&e->why>0&&e->lui<(e->cls==MC?1.2:e->cls==CAR?2.5:3.5)){ double st=P.VLUI*dt; if(!camvao(k,e->x-(st+.12)*e->c,e->y-(st+.12)*e->s,e->c,e->s)){ doi(e,-st*e->c,-st*e->s); e->lui+=st; e->ip-=st/RS; } } if(e->v>.8) e->lui=0; }
    for(int z=0;z<3;z++){ int j=(int)(e->ip+.5); if(j>L->n-1) j=L->n-1; double al=(e->x-L->X[j])*L->C[j]+(e->y-L->Y[j])*L->S[j],ni=j+al/RS; if(ni>e->ip) e->ip=fmin(ni,e->ip+3); }
    int j=(int)(e->ip+.5); if(j>L->n-1)j=L->n-1; e->q=-(e->x-L->X[j])*L->S[j]+(e->y-L->Y[j])*L->C[j]; e->qt*=exp(-d/P.LAMB); { double rem=(L->iout-e->ip)*RS,ql=P.QE0+P.QE1*fmax(0,rem); e->qt=cl(e->qt,-ql,ql); }
    { double mui=(e->ip-L->iin)*RS+e->of+e->hL; if(!e->in&&mui>fmax(1.0,e->soff+.6)){ double tr; int z=den(e->sig,T,&tr); if(z!=2||mui>fmax(2.6,e->soff+1.8)){e->in=1;e->tvao=T;} } }
    if(e->v<.3) e->tstop+=dt; else e->tstop=0; if(e->v>1.5) e->ngk=0; { double ex=e->x-e->nxo,ey=e->y-e->nyo; if(ex*ex+ey*ey>.64){ e->nxo=e->x;e->nyo=e->y;e->tneo=T; } } if(e->muon) e->tkd+=dt; } }

/* do dai hang xe dang cho phia truoc tren mot duong mau (m): nguoi moi toi chon loi co hang ngan nhat trong KVAO duong */
static double hangtruoc(int i,int arm,int cls){ const Lib*L=LB+i; double h=0; for(int q=0;q<NL;q++){ const Veh*o=E+LST[q]; if(o->arm!=arm||o->in||o->mv==MVR) continue; double b=LB[o->lib].iin-o->ip; if(b<0)b=0; int j=(int)(L->iin-b+.5); if(j<0) continue; double la=fabs(-(o->x-L->X[j])*L->S[j]+(o->y-L->Y[j])*L->C[j]); if(la<.5*(WID[cls]+WID[o->cls])+.3) h+=(2*o->hL+1)*(o->v>4?.4:1); } return h; }

int chay(const double*par,int npar,int nlib,const int*dlk,int kk,const int*loff,const int*lnn,const int*liin,const int*liout,const float*LX,const float*LY,
         int nd,const double*dt_,const int*dl,const int*dc,const int*da,const int*dm,const int*ds_,const double*dv,const double*dam,const double*dso,const double*dlag,
         int nsig,const int*gn,int gmax,const double*gs,const int*nho,const int*nhn,const int*nhi,const float*qlo,const float*qhi,const float*mask,int mx,int my,double mx0,double my0,double md,
         double tend,double trec,double seed,float*out,long maxout,long*nout,double*stats){
  if(npar*sizeof(double)!=sizeof(Par)) return -1; memcpy(&P,par,sizeof P); SEED=(uint64_t)seed; NHO=nho;NHN=nhn;NHI=nhi;QLO=qlo;QHI=qhi;GN=gn;GMAX=gmax;GS=gs;MASK=mask;MX=mx;MY=my;MX0=mx0;MY0=my0;MD=md;(void)nsig; memset(ST,0,sizeof ST);
  IDX=malloc((nd+1)*sizeof(int)); for(int i=0;i<=nd;i++) IDX[i]=-1; E=calloc(VM,sizeof(Veh)); ORD=calloc(VM*VM,1); SNG=calloc((size_t)VM*VM,sizeof(float)); NWT=(int)((tend+30)*10); for(int k=0;k<4;k++){ WT[k]=calloc(NWT,sizeof(float)); if(P.RHW>0) for(int m=0;m<NWT;m++) WT[k][m]=(float)songw(k,m*.1); } LST=calloc(VM,sizeof(int)); LB=calloc(nlib,sizeof(Lib)); long tot=0,p=0; for(int i=0;i<nlib;i++) tot+=lnn[i]; float*buf=malloc(2*tot*sizeof(float));
  for(int i=0;i<nlib;i++){ Lib*L=LB+i; L->X=LX+loff[i];L->Y=LY+loff[i];L->n=lnn[i];L->iin=liin[i];L->iout=liout[i];L->C=buf+p;p+=L->n;L->S=buf+p;p+=L->n; for(int j=0;j<L->n;j++){ int j0=j>0?j-1:0,j1=j<L->n-1?j+1:L->n-1; double dx=L->X[j1]-L->X[j0],dy=L->Y[j1]-L->Y[j0],r=sqrt(dx*dx+dy*dy)+1e-9; L->C[j]=dx/r;L->S[j]=dy/r; } }
  mepdong(nlib);
  NL=0; NKET=0; int nx=0,rc=0,ncho=0,*cho=malloc(nd*sizeof(int)); long no=0; double dt=0.1; int nst=(int)(tend/dt+.5);
  for(int st=0;st<nst;st++){ T=st*dt; while(nx<nd&&dt_[nx]<=T) cho[ncho++]=nx++;
    int w=0; for(int i=0;i<ncho;i++){ int k=cho[i],cc=dc[k],li_=dl[k]; if(P.KVAO>1.5&&dm[k]!=MVR){ int g_=da[k]*12+dm[k]*3+cc,nn=nhn[g_]; const int*dd_=nhi+nho[g_]; double bc=1e9; for(int z=0;z<(int)P.KVAO&&nn>0;z++){ int c_=z<kk?dlk[k*kk+z]:dd_[(int)(u01((uint64_t)k+7919,1000+z)*nn)%nn]; double h_=hangtruoc(c_,da[k],cc)+.01*z; if(qhi&&qhi[c_]<=0.f) h_+=6; if(h_<bc){bc=h_;li_=c_;} } } Lib*L=LB+li_; double back=dv[k]*10.0; if(back>94)back=94; int ip=L->iin-(int)(back/RS); if(ip<1)ip=1; int sl=-1; for(int j=0;j<VM;j++) if(!E[j].act){sl=j;break;} int ok=sl>=0; double x=L->X[ip],y=L->Y[ip],c=L->C[ip],s=L->S[ip],hL=LEN[cc]/2,v=dv[k]*.95;
      for(int j=0;j<NL&&ok;j++){ Veh*o=E+LST[j]; double dx=o->x+o->of*o->c-x-OFC[cc]*c,dy=o->y+o->of*o->s-y-OFC[cc]*s,u=dx*c+dy*s,vv=fabs(-dx*s+dy*c),bg=(WID[cc]+WID[o->cls])/2+.25; if(vv<bg&&u>-(hL+o->hL+1)&&u<hL+o->hL+1.0) ok=0; else if(vv<bg&&u>0&&u<hL+o->hL+20){ double vm=sqrt(o->v*o->v+4.0*fmax(0,u-hL-o->hL-1)); if(v>vm) v=vm; } }
      if(!ok){cho[w++]=k; continue;}
      Veh*e=E+sl; memset(e,0,sizeof(Veh)); e->act=1;e->id=k;e->lib=li_;e->cls=cc;e->arm=da[k];e->mv=dm[k];e->sig=ds_[k];e->hL=hL;e->rb=WID[cc]/2;e->of=OFC[cc];e->fd=e->of+hL-e->rb;e->rr=e->of-(hL-e->rb);e->x=x;e->y=y;e->c=c;e->s=s;e->v=v;e->v0=dv[k];e->vm=dv[k];e->tbd=1e9;e->am=dam[k]*AM_(cc);e->ip=ip;e->soff=dso[k];e->lag=dlag[k];e->tsp=T;e->arcstop=1e9;e->vc=e->v0;e->dm=e->dmd=1e9; for(int j=0;j<VM;j++) ORD[sl*VM+j]=ORD[j*VM+sl]=0; LST[NL++]=sl; IDX[k]=sl; quyet(e); congbo(e); }
    ncho=w; if(st%2==0){ int cn[4]={0,0,0,0}; for(int k=0;k<NL;k++){ Veh*o=E+LST[k]; if(o->mv!=MVT) continue; double z=(o->ip-LB[o->lib].iin)*RS; if(z>-20&&z<24) cn[o->arm]++; } for(int a=0;a<4;a++) RHO[a]=fmin(1,cn[a^1]/P.NRO); }
    for(int k=0;k<NL;k++) E[LST[k]].vm=v0m(E+LST[k]); for(int k=0;k<NL;k++) congbo(E+LST[k]); if(st%2==0) thutu(); if(P.TGK>0&&st%10==0){ gokhoa(); NKET=0; for(int k=0;k<NL&&NKET<64;k++){ Veh*e=E+LST[k]; if(e->in&&e->cls!=MC&&e->v<.5&&T-e->tneo>P.TKX&&e->ip<LB[e->lib].iout) KET[NKET++]=LST[k]; } }
    for(int k=0;k<NL;k++){ Veh*e=E+LST[k]; int per=2; if(!e->in&&e->v<.05&&e->why!=0&&e->sig>=0){ double tr; if(den(e->sig,T,&tr)==2&&!(e->lag<0&&kexanh(e->sig)-T<3)) per=6; } if((st+LST[k])%per==0||e->trav>(NP-6)*e->ds) quyet(e); }
    buoc(dt/2); buoc(dt/2);
    int m=0; for(int k=0;k<NL;k++){ Veh*e=E+LST[k]; Lib*L=LB+e->lib; int xo=e->ip>=L->iout+(int)(45/RS)||e->ip>=L->n-12; if(P.XOA>0&&e->in&&fmin(e->tstop,T-e->tvao)>P.XOA&&e->ip<L->iout+10){xo=1;ST[3]+=1;} if(xo){e->act=0; IDX[e->id]=-1; for(int j=0;j<VM;j++) ORD[LST[k]*VM+j]=ORD[j*VM+LST[k]]=0;} else LST[m++]=LST[k]; } NL=m;
    if(st%2==1&&T>=trec){ for(int k=0;k<NL;k++){ Veh*e=E+LST[k]; Lib*L=LB+e->lib; if(e->ip<L->iin-45/RS||e->ip>L->iout+40/RS) continue; if(no>=maxout){rc=2;break;} float*o=out+10*no++; o[0]=T+dt;o[1]=e->id;o[2]=e->x+e->of*e->c;o[3]=e->y+e->of*e->s;o[4]=atan2(e->s,e->c);o[5]=e->v;o[6]=e->why;o[7]=e->q;o[8]=e->lib;o[9]=(e->ip-L->iin)*RS; } }
    if(rc) break; ST[0]+=NL;
    if(st%10==0){ int dg=0; for(int k=0;k<NL;k++){ Veh*e=E+LST[k]; Lib*L=LB+e->lib; if(e->in&&e->ip<L->iout){ if(e->v<.3)dg++; { double td=fmin(e->tstop,T-e->tvao); if(td>ST[6])ST[6]=td; } } else if(!e->in){ if(T-e->tneo>ST[18]) ST[18]=T-e->tneo; } else if(e->tstop>ST[19]) ST[19]=e->tstop; } if(dg>ST[4])ST[4]=dg; ST[5]+=dg; if(P.KHOA>0){ if(dg>60) ST[9]+=1; else ST[9]=0; if(ST[9]>=P.KHOA){ rc=3; ST[10]=T; break; } } } }
  *nout=no; ST[7]=ncho; ST[8]=NL; memcpy(stats,ST,sizeof ST); free(IDX);free(E);free(SNG);for(int k=0;k<4;k++)free(WT[k]);free(ORD);free(LST);free(BD0);free(BD1);free(LB);free(buf);free(cho); return rc; }

/* de kiem tra: mep dong cua tung duong mau (m qua vach) */
