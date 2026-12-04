/* Teste no PC do filtro anti-vibração e da IK (mesmo cenário do simulador).
 *   gcc -O2 -I../src test_attitude.c ../src/attitude.c -lm -o test_attitude && ./test_attitude */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "attitude.h"

#define D2R 0.017453293
typedef double M3[3][3];
static void Rx(double a, M3 R){ double c=cos(a),s=sin(a); M3 T={{1,0,0},{0,c,-s},{0,s,c}}; memcpy(R,T,sizeof T); }
static void Ry(double a, M3 R){ double c=cos(a),s=sin(a); M3 T={{c,0,s},{0,1,0},{-s,0,c}}; memcpy(R,T,sizeof T); }
static void Rz(double a, M3 R){ double c=cos(a),s=sin(a); M3 T={{c,-s,0},{s,c,0},{0,0,1}}; memcpy(R,T,sizeof T); }
static void mm(M3 A, M3 B, M3 O){ M3 T; for(int i=0;i<3;i++)for(int j=0;j<3;j++)T[i][j]=A[i][0]*B[0][j]+A[i][1]*B[1][j]+A[i][2]*B[2][j]; memcpy(O,T,sizeof T); }
static void mv(M3 A, const double v[3], double o[3]){ for(int i=0;i<3;i++) o[i]=A[i][0]*v[0]+A[i][1]*v[1]+A[i][2]*v[2]; }
static void mtv(M3 A, const double v[3], double o[3]){ for(int i=0;i<3;i++) o[i]=A[0][i]*v[0]+A[1][i]*v[1]+A[2][i]*v[2]; }

static int scenario;
static double F = 5.0, A = 4.0;
static double trem(double t, double f, double a, double ph){ return a*(1+0.25*sin(2*M_PI*0.37*t+ph))*sin(2*M_PI*f*t+ph) + 0.18*a*sin(2*M_PI*2*f*t+2.1*ph); }
static void angles(double t, double *p, double *r, double *y){
    if(scenario==0){ *p=trem(t,F,A,0); *r=trem(t,F*1.03,A*0.8,1.3); *y=0; }
    else { *p=18*sin(2*M_PI*0.17*t)+3+trem(t,F,A,0); *r=16*sin(2*M_PI*0.23*t+0.7)+trem(t,F*1.03,A*0.8,1.3); *y=20*sin(2*M_PI*0.09*t); }
}
static void handleR(double t, M3 R){ double p,r,y; angles(t,&p,&r,&y); M3 A1,B,C; Ry(y*D2R,A1); Rz(p*D2R,B); Rx(r*D2R,C); mm(A1,B,R); mm(R,C,R); }
static const double WR[3]={-190,-15,0}, IMU[3]={-70,5,-15};
static void ptw(double t, double o[3]){ M3 R; handleR(t,R); double d[3]={IMU[0]-WR[0],IMU[1]-WR[1],IMU[2]-WR[2]}, q[3]; mv(R,d,q); for(int i=0;i<3;i++) o[i]=WR[i]+q[i]; }

static void run(const char *name){
    att_filter_t f = {0};
    const double dt = 0.005; int n = 0; double se_p=0, se_r=0, m_p=0, m_r=0, sh=0, sres=0;
    for(int k=0; k<8000; k++){                // 40 s
        double t = k*dt;
        M3 R, Rp, Rm, Rt, W; handleR(t,R); handleR(t+1e-5,Rp); handleR(t-1e-5,Rm);
        for(int i=0;i<3;i++)for(int j=0;j<3;j++) W[i][j]=(Rp[i][j]-Rm[i][j])/2e-5;
        for(int i=0;i<3;i++)for(int j=0;j<3;j++) Rt[i][j]=R[j][i];
        mm(Rt,W,W);
        float w[3] = {(float)((W[2][1]-W[1][2])/2), (float)((W[0][2]-W[2][0])/2), (float)((W[1][0]-W[0][1])/2)};
        double p0[3],p1[3],pm[3], h=2e-3; ptw(t,p0); ptw(t+h,p1); ptw(t-h,pm);
        double sp[3] = {(p1[0]-2*p0[0]+pm[0])/(h*h)/1000/9.81, 1+(p1[1]-2*p0[1]+pm[1])/(h*h)/1000/9.81, (p1[2]-2*p0[2]+pm[2])/(h*h)/1000/9.81}, ab[3];
        mtv(R,sp,ab);
        float a[3] = {(float)ab[0],(float)ab[1],(float)ab[2]};
        if(!f.init) att_init(&f,a); else att_update(&f,w,a,(float)dt,0.5f,2.0f);
        if(t < 8) continue;
        float u[3]; att_up(&f,u);
        double yv[3]={0,1,0}, ut[3]; mtv(R,yv,ut);
        float qp,qr,qpt,qrt, utf[3]={(float)ut[0],(float)ut[1],(float)ut[2]};
        ik_level(u,&qp,&qr); ik_level(utf,&qpt,&qrt);
        double ep=qp-qpt, er=qr-qrt; se_p+=ep*ep; se_r+=er*er; m_p+=ep; m_r+=er; n++;
        /* resíduo de inclinação da colher se as juntas seguissem a IK exatamente */
        M3 J1,J2,Rs; Rx(qr*D2R,J1); Rz(qp*D2R,J2); mm(R,J1,Rs); mm(Rs,J2,Rs);
        double ys[3]; mv(Rs,yv,ys); sres += pow(acos(fmin(1,ys[1]))/D2R,2);
        float hp,hr; att_handle_tilt(utf,&hp,&hr); sh += hp*hp+hr*hr;
    }
    printf("%-26s erro estimador RMS: pitch %.3f° roll %.3f° | viés: pitch %+.3f° roll %+.3f° | cabo %.2f° → colher %.3f° (IK ideal)\n",
           name, sqrt(se_p/n), sqrt(se_r/n), m_p/n, m_r/n, sqrt(sh/n), sqrt(sres/n));
}

int main(void){
    scenario=0; F=5; run("tremor 5 Hz, 4°");
    scenario=0; F=8; run("tremor 8 Hz, 4°");
    scenario=1; F=5; run("punho + tremor + giro");
    /* IK pura: pontos aleatórios */
    double worst=0;
    for(int i=0;i<20000;i++){
        double y=(i*0.6180339)*6.28, p=sin(i*1.3)*1.1, r=cos(i*0.7)*1.1; M3 A1,B,C,R; Ry(y,A1); Rz(p,B); Rx(r,C); mm(A1,B,R); mm(R,C,R);
        double yv[3]={0,1,0}, ut[3]; mtv(R,yv,ut); float u[3]={(float)ut[0],(float)ut[1],(float)ut[2]}, qp,qr; ik_level(u,&qp,&qr);
        M3 J1,J2,Rs; Rx(qr*D2R,J1); Rz(qp*D2R,J2); mm(R,J1,Rs); mm(Rs,J2,Rs); double ys[3]; mv(Rs,yv,ys);
        double e=acos(fmin(1,ys[1]))/D2R; if(e>worst) worst=e;
    }
    printf("IK (20000 poses até ±63°): pior inclinação residual da colher = %.4f°\n", worst);
    return 0;
}
