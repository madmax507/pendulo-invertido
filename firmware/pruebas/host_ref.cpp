// Prueba en el PC del modo REF (algoritmo del proyecto de referencia adaptado al lazo de 200 Hz):
// péndulo no lineal, cuantización del encoder, límite de aceleración, centrado del brazo y empujón.
//   g++ -O2 -std=c++17 -Iinclude pruebas/host_ref.cpp src/controlador.cpp -o host_ref
//   ./host_ref 0.09 2 0 1      # kp ki kd centrado(0/1) [U del empujón]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include "controlador.h"
#include "config.h"
constexpr double L=0.30,r=0.10,m=0.05,g=9.81,b=0.001,l=L/2,J0=m*L*L/3,CU=2*M_PI/4000;
int main(int c,char**v){ ctrl::PIDRef pr; pr.kp=atof(v[1]);pr.ki=atof(v[2]);pr.kd=atof(v[3]); int cen=atoi(v[4]); float U=c>5?atof(v[5]):60;
 double th=0,thd=0,a=0.03,ad=0; float vv=0,ith=0,ad_f=0,aprev=0; std::mt19937 rng(2); std::normal_distribution<double> n(0,1);
 double pico=0,asent=0,thmax=0;
 for(int k=0;k<200*60;k++){ double t=k*sim::TS; float am=std::round(a/CU)*CU;
  ad_f+= (N_EST*sim::TS/(1+N_EST*sim::TS))*((am-aprev)/sim::TS-ad_f); aprev=am;
  ctrl::Estado x{(float)th,vv,am,ad_f};
  if(fabs(am)>sim::ALFA_SEGURIDAD){printf("CAIDA t=%.2f\n",t);return 1;}
  if(fabs(th)>sim::THETA_LIMITE){printf("LIMITE BRAZO t=%.1f\n",t);return 1;}
  float vobj=pr.calcular(x)*(M_PI/180)*sim::FS;   // move_deg por ciclo → rad/s
  if(cen){ ith+=x.theta*sim::TS; vobj+=REF_KTH*x.theta+REF_KTHI*ith; }
  int ke=k-2000; if(ke>=0&&ke<8)vobj+=U*EMPUJON_T;
  float u=(vobj-vv)/sim::TS;
  u=ctrl::limitarU(u,vv); vv+=u*sim::TS; if(vv>sim::W_MAX)vv=sim::W_MAX; if(vv<-sim::W_MAX)vv=-sim::W_MAX;
  double pert=2e-4*n(rng);
  for(int s=0;s<10;s++){double dt=sim::TS/10,S=sin(a),C=cos(a);double add=(m*g*l*S+J0*S*C*thd*thd-m*l*r*C*u-b*ad+pert)/J0;th+=thd*dt;thd+=u*dt;a+=ad*dt;ad+=add*dt;}
  thmax=fmax(thmax,fabs(th)); if(ke>=0&&ke<600){pico=fmax(pico,fabs(a)); if(fabs(a)>0.5*M_PI/180)asent=ke*sim::TS;}}
 printf("kp=%g ki=%g kd=%g centrado=%d: 60 s OK, empujon pico=%.1f deg asent=%.2f s, max|theta|=%.0f deg\n",pr.kp,pr.ki,pr.kd,cen,pico*180/M_PI,asent,thmax*180/M_PI);}
