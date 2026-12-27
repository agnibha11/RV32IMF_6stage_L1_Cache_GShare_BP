//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// First Updated: 21-11-2026
//
// Description
// - C reference model for FPU.v, built on the host's IEEE 754 float
//   arithmetic (gcc, x86-64 SSE, subnormals on). The host has no RMM mode,
//   see rmm() below.
// - "fpu_ref N"   : print N random vectors  "op rm A B C expected flags"  (hex),
//                   "fpu_ref N SEED" uses another random sequence, with more
//                   ties, cancellations and results near the exponent limits
// - "fpu_ref ref" : read "op rm A B C" lines (hex) from stdin, print
//                   "expected flags"
// - flags = {NV, DZ, OF, UF, NX}, the host also detects tininess after rounding
// - C is only used by the fused multiply-adds, which use the host fmaf()
// - NaN results are canonicalised to 0x7FC00000 as RISC-V requires.
//
// build: gcc -O0 -frounding-math -o fpu_ref fpu_ref.c -lm
//====================================================
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <fenv.h>
#pragma STDC FENV_ACCESS ON
static uint32_t f2u(float f){uint32_t u;memcpy(&u,&f,4);return u;}
static float u2f(uint32_t u){float f;memcpy(&f,&u,4);return f;}
static uint64_t s=0x9E3779B97F4A7C15ULL;
static uint32_t rnd(){s^=s<<13;s^=s>>7;s^=s<<17;return (uint32_t)s;}
static uint32_t pick(){uint32_t sg=rnd()&0x80000000u,m=rnd()&0x7fffff,e; int c=rnd()%16;
 switch(c){case 0:return sg; case 1:return sg|0x7f800000u; case 2:return 0x7fc00000u|(rnd()&0x3fffff)|sg;
 case 3:return sg|0x7f800000u|((rnd()&0x3fffff)|1); /* sNaN */
 case 4:e=0;if(!m)m=1;break; case 5: e=127+rnd()%32; break; /* int range */
 case 6: e=150+rnd()%8; break; case 7: return sg|((126+rnd()%3)<<23)|(rnd()&1?0:m); /* ~0.5..2 */
 case 8: return sg|(uint32_t)(((rnd()%40)<<23) + 0x3f000000u); /* half-integers region */
 default:e=1+rnd()%254;}
 return sg|(e<<23)|m;}
static int isnanu(uint32_t u){return ((u>>23)&255)==255 && (u&0x7fffff);}
static uint32_t canon(float r){return isnan(r)?0x7fc00000u:f2u(r);}
static int lt_tot(uint32_t a,uint32_t b){int sa=a>>31,sb=b>>31; if(sa!=sb) return sa; return sa? (a&0x7fffffff)>(b&0x7fffffff):(a&0x7fffffff)<(b&0x7fffffff);}
static uint32_t fclass(uint32_t a){int s=a>>31,e=(a>>23)&255; uint32_t m=a&0x7fffff;
 if(e==255){ if(!m) return s?1:1<<7; return (m>>22)?1<<9:1<<8;}
 if(e==0){ if(!m) return s?1<<3:1<<4; return s?1<<2:1<<5;}
 return s?1<<1:1<<6;}
static double rnd_rm(double x,int rm){switch(rm){case 1:return trunc(x);case 2:return floor(x);case 3:return ceil(x);case 4:return round(x);default:{fesetround(FE_TONEAREST);return nearbyint(x);}}}
static uint32_t cvtw(uint32_t a,int rm,int uns){float f=u2f(a); if(isnan(f)) return uns?0xffffffffu:0x7fffffffu;
 double r=rnd_rm((double)f,rm);
 if(uns){ if(r<0) return 0; if(r>4294967295.0) return 0xffffffffu; return (uint32_t)r;}
 if(r>2147483647.0) return 0x7fffffffu; if(r< -2147483648.0) return 0x80000000u; return (uint32_t)(int32_t)r;}
static uint32_t cvts(uint32_t x,int rm,int uns){double d= uns?(double)x:(double)(int32_t)x; float r;
 if(rm==4){ fesetround(FE_TOWARDZERO); float t=(float)d; fesetround(FE_TONEAREST);
   if((double)t==d) r=t; else { float u=nextafterf(t, d>0?INFINITY:-INFINITY); double dt=fabs(d-t), du=fabs((double)u-d); r = (du<=dt)?u:t; } }
 else { int m[]={FE_TONEAREST,FE_TOWARDZERO,FE_DOWNWARD,FE_UPWARD}; fesetround(m[(rm<=3)?rm:0]); volatile double vd=d; r=(float)vd; fesetround(FE_TONEAREST);}
 return f2u(r);}
static int issnan(uint32_t u){return isnanu(u) && !(u&0x400000);}
static int hostflags(void){int x=fetestexcept(FE_ALL_EXCEPT); return (x&FE_INVALID?16:0)|(x&FE_DIVBYZERO?8:0)|(x&FE_OVERFLOW?4:0)|(x&FE_UNDERFLOW?2:0)|(x&FE_INEXACT?1:0);}
/* float -> int flags: NV if out of range after rounding, else NX if not exact */
static int cvtwf(uint32_t a,int rm,int uns){float f=u2f(a); if(isnan(f)||isinf(f)) return 16;
 double r=rnd_rm((double)f,rm);
 if(uns? (r<0||r>4294967295.0) : (r>2147483647.0||r< -2147483648.0)) return 16;
 return r!=(double)f;}
static float hostop(int op,uint32_t a,uint32_t b,uint32_t c){volatile float fa=u2f(a),fb=u2f(b),fc=u2f(c); return op==21?fmaf(fa,fb,fc) : op==1?fa+fb : op==2?fa-fb : op==3?fa*fb : op==4?fa/fb : sqrtf(fa);}
/* round to nearest, ties away (RMM), only called for inexact results. The double result d is truncated, so
   |d| >= midpoint holds exactly when the true result is >= the midpoint (which is representable in double) */
static uint32_t rmm(int op,uint32_t a,uint32_t b,uint32_t c,int*fl){volatile double da=u2f(a),db=u2f(b),dc=u2f(c),p=da*db,d; /* p is exact */ volatile float t; int e;
 fesetround(FE_TOWARDZERO); d= op==21?p+dc : op==1?da+db : op==2?da-db : op==3?da*db : op==4?da/db : sqrt(da); t=(float)d; fesetround(FE_TONEAREST);
 double mag=fabs(d),r=fabs((double)t); e=(f2u(t)>>23)&255; double ulp=ldexp(1.0,(e?e:1)-150);
 if(mag>=r+ulp/2) r+=ulp;
 *fl=1; if(r>=ldexp(1.0,128)) *fl|=4;
 if(mag<ldexp(1.0,-126)-ldexp(1.0,-151)) *fl|=2; /* tiny even if rounded to 24 bits with no exponent limit */
 return f2u((float)r)|(signbit(d)?0x80000000u:0);}
static uint32_t arith(int op,int rm,uint32_t a,uint32_t b,uint32_t c,int*fl){int m[]={FE_TONEAREST,FE_TOWARDZERO,FE_DOWNWARD,FE_UPWARD}; float r;
 fesetround(m[rm<=3?rm:0]); feclearexcept(FE_ALL_EXCEPT); r=hostop(op,a,b,c); *fl=hostflags(); fesetround(FE_TONEAREST);
 return (rm==4 && (*fl&1)) ? rmm(op,a,b,c,fl) : canon(r);}
static int isinfu(uint32_t u){return (u&0x7fffffff)==0x7f800000u;} static int iszu(uint32_t u){return !(u&0x7fffffff);}
static uint32_t ref(int op,int rm,uint32_t a,uint32_t b,uint32_t c,int*fl){volatile float fa=u2f(a),fb=u2f(b); uint32_t e; int erm=(rm==5||rm==6||rm==7)?0:rm;
  int sn=issnan(a)||issnan(b), qn=isnanu(a)||isnanu(b); *fl=0;
  switch(op){
   case 1: case 2: case 3: case 4: case 5:
     e=arith(op,erm,a,b,0,fl); break;
   case 21: case 22: case 23: case 24: /* FMADD, FMSUB, FNMSUB, FNMADD: only the signs of product and addend differ */
     if(op>=23) a^=0x80000000u; if(op==22||op==24) c^=0x80000000u;
     e=arith(21,erm,a,b,c,fl); if((isinfu(a)&&iszu(b))||(iszu(a)&&isinfu(b))) *fl|=16; break; /* inf*0 is invalid even if C is a quiet NaN */
   case 6:e=(a&0x7fffffff)|(b&0x80000000u);break; case 7:e=(a&0x7fffffff)|(~b&0x80000000u);break; case 8:e=a^(b&0x80000000u);break;
   case 9: case 10: *fl=sn?16:0; if(isnanu(a)&&isnanu(b)) e=0x7fc00000u; else if(isnanu(a)) e=b; else if(isnanu(b)) e=a; else { int l=lt_tot(a,b); e = (op==9)?(l?a:b):(l?b:a);} break;
   case 11:e=fa==fb;*fl=sn?16:0;break; case 12:e=fa<fb;*fl=qn?16:0;break; case 13:e=fa<=fb;*fl=qn?16:0;break; case 14:e=fclass(a);break;
   case 15:e=cvtw(a,erm,0);*fl=cvtwf(a,erm,0);break; case 16:e=cvtw(a,erm,1);*fl=cvtwf(a,erm,1);break;
   case 17:e=cvts(a,erm,0);*fl=(double)u2f(e)!=(double)(int32_t)a;break; case 18:e=cvts(a,erm,1);*fl=(double)u2f(e)!=(double)a;break;
   default:e=a;}
  return e;}
/* operand pairs that random numbers rarely give */
static void hard(int op,uint32_t*a,uint32_t*b){uint32_t pat[]={0x7fffff,0x7ffffe,0,1,0x400000,0x3fffff}; int k=rnd()%4;
 if(k==0) *a=(*a&0xff800000u)|pat[rnd()%6]; if(k<=1) *b=(*b&0xff800000u)|pat[rnd()%6];
 if(k==2){ *a&=~0u<<(rnd()%20); *b&=~0u<<(rnd()%20); } /* few significant bits, so ties are common */
 if(op<=2 && rnd()%4){ int ea=1+rnd()%254, eb=ea+(int)(rnd()%56)-28; if(eb>=0&&eb<255){ *a=(*a&0x807fffffu)|(ea<<23); *b=(*b&0x807fffffu)|(eb<<23);} if(rnd()%8==0) *b=(*a^0x80000000u)+(rnd()%5)-2; }
 if((op==3||op==4) && rnd()%4==0){ /* result within a few ulps of 2^-126 or 2^128 */
   double lim=ldexp(1.0,rnd()%2?-126:128), x=fabs((double)u2f((*a&0x807fffffu)|((1+rnd()%254)<<23))); float q=(float)(op==3?lim/x:x/lim);
   if(isfinite(q)&&q>0){ *a=f2u((float)x)|(rnd()&0x80000000u); *b=(f2u(q)+(rnd()%7)-3)|(rnd()&0x80000000u);} } }
/* fused multiply-add: addend close to the product, at every alignment, or nearly cancelling it */
static void hard3(uint32_t*a,uint32_t*b,uint32_t*c){ int k=rnd()%8;
 if(rnd()%3==0) hard(3,a,b);
 if(rnd()%6==0) *a=(*a&0x80000000u)|(1+rnd()%((1u<<(1+rnd()%23)))); /* subnormal multiplicand */
 if(rnd()%12==0) *b=(*b&0x80000000u)|(1+rnd()%((1u<<(1+rnd()%23))));
 double p=(double)u2f(*a)*(double)u2f(*b); if(isnan(p)||isinf(p)||p==0) return; float f=(float)-p;
 if(k<3){ int ep; frexp(p,&ep); int ec=ep+126+(int)(rnd()%110)-55; if(ec>0&&ec<255) *c=(*c&0x807fffffu)|(ec<<23); if(rnd()%3==0) *c&=~0u<<(rnd()%23); }
 else if(k<6 && isfinite(f)) *c=f2u(f)+((rnd()%3)?0:(rnd()%5)-2);
 else if(k==6) *c=(*c&0x80000000u)|(rnd()%3?rnd()%4:0x7fffff+rnd()%3); }
#ifndef NO_MAIN
int main(int c,char**v){ int fl; if(c>1 && !strcmp(v[1],"ref")){unsigned op,rm,a,b,c3; while(scanf("%x %x %x %x %x",&op,&rm,&a,&b,&c3)==5){unsigned e=ref(op,rm,a,b,c3,&fl); printf("%08x %02x\n",e,fl);} return 0;}
 int n=atoi(v[1]); if(c>2) s^=strtoull(v[2],0,0)*0xD1342543DE82EF95ULL;
 for(int i=0;i<n;i++){int op=1+rnd()%24; int rm=rnd()%8; uint32_t a=pick(),b=pick(),c3=pick(),e;
  if(op==17||op==18||op==20){ uint32_t k=rnd()%4; a= k==0?rnd(): k==1?(rnd()>>(rnd()%32)): k==2?(uint32_t)-(int32_t)(rnd()>>(rnd()%32)) : (rnd()%3==0?0x80000000u:(rnd()%2?0:0xffffffffu)); }
  if(c>2 && (op==3||op==4) && rnd()%2){ /* results around the subnormal range and the overflow limit */
    int t=(rnd()%4)?(int)(rnd()%30)-25:253+rnd()%4, ea=1+rnd()%254, eb=op==3?t+127-ea:ea+127-t; if(eb>0&&eb<255){a=(a&0x807fffffu)|(ea<<23); b=(b&0x807fffffu)|(eb<<23);} }
  if(c>2 && op<=5 && rnd()%2) hard(op,&a,&b);
  if(op>20 && (c>2 || rnd()%2)) hard3(&a,&b,&c3);
  e=ref(op,rm,a,b,c3,&fl);
  printf("%02x %x %08x %08x %08x %08x %02x\n",op,rm,a,b,c3,e,fl);}
}
#endif
