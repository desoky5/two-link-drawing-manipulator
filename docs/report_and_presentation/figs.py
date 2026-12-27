import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp
from scipy.signal import place_poles, TransferFunction, step, lti
plt.rcParams.update({'font.size':9,'axes.grid':True,'grid.alpha':.3,'figure.dpi':150,'savefig.bbox':'tight',
                     'axes.spines.top':False,'axes.spines.right':False,'lines.linewidth':1.4})
C1,C2,C3,C4='#1f5fa5','#d1495b','#2a9d8f','#e9a03b'
out={}
# ---------------- KINEMATICS ----------------
l1,l2=10,7.5; qmin=np.radians([0,15]); qmax=np.radians([180,150]); T=8; dt=0.01
t=np.arange(0,T+dt/2,dt); u=t/T; s=3*u**2-2*u**3; sd=(6*u-6*u**2)/T
def path(shape):
    if shape=='line':
        p1=np.array([-7,10]);p2=np.array([7,13]); X=p1[0]+s*(p2[0]-p1[0]);Y=p1[1]+s*(p2[1]-p1[1]); VX=sd*(p2[0]-p1[0]);VY=sd*(p2[1]-p1[1])
    elif shape=='circle':
        ph=2*np.pi*s;phd=2*np.pi*sd; X=3*np.cos(ph);Y=12+3*np.sin(ph);VX=-3*np.sin(ph)*phd;VY=3*np.cos(ph)*phd
    else:
        a=6;ph=2*np.pi*s;phd=2*np.pi*sd;D=1+np.sin(ph)**2
        X=a*np.cos(ph)/D;Y=12+a*np.sin(ph)*np.cos(ph)/D
        VX=-a*np.sin(ph)*(2+np.cos(ph)**2)/D**2*phd; VY=a*(1-3*np.sin(ph)**2)/D**2*phd
    return X,Y,VX,VY
def ikpm(x,y):
    c=(x*x+y*y-l1*l1-l2*l2)/(2*l1*l2)
    for e in (1,-1):
        q2=np.arctan2(e*np.sqrt(1-c*c),c); q1=np.arctan2(y,x)-np.arctan2(l2*np.sin(q2),l1+l2*np.cos(q2)); q1=np.arctan2(np.sin(q1),np.cos(q1))
        if qmin[0]<=q1<=qmax[0] and qmin[1]<=q2<=qmax[1]: return np.array([q1,q2])
    raise ValueError
def dk(q1,q2): return l1*np.cos(q1)+l2*np.cos(q1+q2), l1*np.sin(q1)+l2*np.sin(q1+q2)
def jac(q):
    x,y=dk(*q); xe,ye=l1*np.cos(q[0]),l1*np.sin(q[0]); return np.array([[-y,-(y-ye)],[x,x-xe]])
traj={}
for sh in ['line','circle','infinity']:
    X,Y,VX,VY=path(sh); th=np.array([ikpm(a,b) for a,b in zip(X,Y)]).T
    w=np.array([np.linalg.solve(jac(th[:,i]),[VX[i],VY[i]]) for i in range(len(t))]).T
    ti=np.zeros_like(th);ti[:,0]=th[:,0]
    for i in range(len(t)-1): ti[:,i+1]=ti[:,i]+w[:,i]*dt
    xi,yi=dk(*ti); drift=10*np.hypot(xi-X,yi-Y)
    traj[sh]=dict(X=X,Y=Y,th=th,w=w,xi=xi,yi=yi,drift=drift)
    out[sh]=dict(start=np.degrees(th[:,0]).round(1).tolist(),wmax=np.abs(w).max(1).round(2).tolist(),drift=round(drift.max(),2),
                 th_range=[np.degrees(th.min(1)).round(1).tolist(),np.degrees(th.max(1)).round(1).tolist()],detmin=round(l1*l2*np.sin(th[1]).min(),1))
# working area boundary
q1=np.linspace(0,np.pi,181)
B=[dk(a,qmin[1]) for a in q1]+[dk(np.pi,b) for b in np.linspace(qmin[1],qmax[1],60)]+[dk(a,qmax[1]) for a in q1[::-1]]+[dk(0,b) for b in np.linspace(qmax[1],qmin[1],60)]
B=np.array(B); area=0.5*np.sum(B[:-1,0]*B[1:,1]-B[1:,0]*B[:-1,1])+0.5*(B[-1,0]*B[0,1]-B[0,0]*B[-1,1])
out['area_green']=round(abs(area),1); out['area_exact']=round(l1*l2*np.pi*(np.cos(qmin[1])-np.cos(qmax[1])),1)
fig,ax=plt.subplots(figsize=(5.2,3.4))
ax.fill(B[:,0],B[:,1],color=C1,alpha=.12,label='working area');ax.plot(B[:,0],B[:,1],color=C1,lw=1)
for sh,c in zip(['line','circle','infinity'],[C2,C3,C4]): ax.plot(traj[sh]['X'],traj[sh]['Y'],color=c,lw=1.8,label=sh)
q=traj['circle']['th'][:,0]; ax.plot([0,l1*np.cos(q[0]),dk(*q)[0]],[0,l1*np.sin(q[0]),dk(*q)[1]],'k-o',ms=3,lw=2,label='arm at circle start')
ax.set_aspect('equal');ax.set_xlabel('x [cm]');ax.set_ylabel('y [cm]');ax.legend(fontsize=7,loc='lower left',ncol=2)
fig.savefig('figs/workspace.pdf');plt.close()
for sh in ['line','circle','infinity']:
    d=traj[sh];fig,axs=plt.subplots(2,2,figsize=(6.6,4.6))
    a=axs[0,0];a.fill(B[:,0],B[:,1],color=C1,alpha=.08);a.plot(d['X'],d['Y'],color=C1,label='desired');a.plot(d['xi'],d['yi'],'--',color=C2,label='DKPM of integrated angles')
    a.set_aspect('equal');a.set_xlabel('x [cm]');a.set_ylabel('y [cm]');a.set_title('Pen path');a.legend(fontsize=6)
    a=axs[0,1];a.plot(t,np.degrees(d['th'][0]),color=C1,label=r'$\theta_1$');a.plot(t,np.degrees(d['th'][1]),color=C2,label=r'$\theta_2$')
    for v in [0,180,15,150]: a.axhline(v,color='gray',ls=':',lw=.8)
    a.set_xlabel('t [s]');a.set_ylabel('deg');a.set_title('Joint angles vs. joint ranges');a.legend(fontsize=6)
    a=axs[1,0];a.plot(t,d['w'][0],color=C1,label=r'$\dot\theta_1$');a.plot(t,d['w'][1],color=C2,label=r'$\dot\theta_2$')
    a.set_xlabel('t [s]');a.set_ylabel('rad/s');a.set_title('Joint velocities (IKVM)');a.legend(fontsize=6)
    a=axs[1,1];a.plot(t,d['drift'],color=C3);a.set_xlabel('t [s]');a.set_ylabel('mm');a.set_title('Integration drift')
    fig.tight_layout();fig.savefig(f'figs/traj_{sh}.pdf');plt.close()
# drift vs dt for infinity
dr=[]
for n in [50,101,201,401,801]:
    tt=np.linspace(0,T,n);h=tt[1]-tt[0];uu=tt/T;ss=3*uu**2-2*uu**3;ssd=(6*uu-6*uu**2)/T
    a=6;ph=2*np.pi*ss;phd=2*np.pi*ssd;D=1+np.sin(ph)**2;X=a*np.cos(ph)/D;Y=12+a*np.sin(ph)*np.cos(ph)/D
    VX=-a*np.sin(ph)*(2+np.cos(ph)**2)/D**2*phd;VY=a*(1-3*np.sin(ph)**2)/D**2*phd
    q=ikpm(X[0],Y[0]);mx=0
    for i in range(n-1):
        q=q+np.linalg.solve(jac(q),[VX[i],VY[i]])*h; x,y=dk(*q); mx=max(mx,10*np.hypot(x-X[i+1],y-Y[i+1]))
    dr.append((n,round(h*1000,1),round(mx,2)))
out['drift_vs_dt']=dr
# ---------------- MOTOR MODEL ----------------
R,L,J,b,Kt,Kb=10,0.001,0.05,0.05,3.27,3.27
A=np.array([[0,1,0],[0,-b/J,Kt/J],[0,-Kb/L,-R/L]]);Bm=np.array([0,0,1/L]);Cm=np.array([[1,0,0]])
out['poles_ol']=np.sort(np.linalg.eigvals(A)).round(2).tolist()
def motor(x,u,tc):
    th,w,i=x; return np.array([w,(Kt*i-b*w-tc*np.tanh(w/1e-3))/J,(u-R*i-Kb*w)/L])
fig,axs=plt.subplots(1,3,figsize=(7,2.3))
for a,U in zip(axs,[0.3,1,20]):
    for nl,c,lab in [(False,C1,'linear'),(True,C2,'nonlinear')]:
        f=lambda tt,x: motor(x,np.clip(U,-12,12) if nl else U,0.1 if nl else 0)
        so=solve_ivp(f,[0,1],[0,0,0],method='Radau',max_step=1e-3,rtol=1e-8,atol=1e-11)
        a.plot(so.t,so.y[0],color=c,ls='-' if not nl else '--',label=lab)
    a.set_title(f'u = {U} V');a.set_xlabel('t [s]')
axs[0].set_ylabel(r'$\theta$ [rad]');axs[0].legend(fontsize=6);fig.tight_layout();fig.savefig('figs/openloop.pdf');plt.close()
# ---------------- CLASSICAL ----------------
num=[65400];den=[1,10001,223858,0]
def cl_step(Cnum,Cden,T=1.5,n=30001):
    Ln=np.polymul(Cnum,num);Ld=np.polymul(Cden,den);sys=TransferFunction(Ln,np.polyadd(Ld,np.pad(Ln,(len(Ld)-len(Ln),0))))
    tt=np.linspace(0,T,n);tt,y=step(sys,T=tt);return tt,y
def metrics(tt,y,tol=0.02):
    k=y.argmax();i=np.where(abs(y-1)>tol)[0];return dict(Mp=round((y.max()-1)*100,2),tp=round(tt[k],3),ts=round(tt[i[-1]],3) if len(i) else 0)
fig,axs=plt.subplots(1,2,figsize=(7,2.6))
for k,c in [(20,C1),(55,C3),(120,C2)]:
    tt,y=cl_step([k],[1]);axs[0].plot(tt,y,color=c,label=f'P, K = {k}');out[f'P{k}']=metrics(tt,y)
axs[0].set_xlim(0,1.2);axs[0].set_xlabel('t [s]');axs[0].set_ylabel(r'$\theta$ [rad]');axs[0].set_title('Proportional control');axs[0].legend(fontsize=6)
Kp,Ti,Td=20539.5,0.00665,0.0016625; tt,y=cl_step([Kp*Td*Ti,Kp*Ti,Kp],[Ti,0],T=0.2,n=40001);out['ZN']=metrics(tt,y)
axs[1].plot(tt,y,color=C2,label='Ziegler–Nichols PID')
Kp,Ti,Td=200,0.245,0.0365; tt,y=cl_step([Kp*Td*Ti,Kp*Ti,Kp],[Ti,0],T=1.2);out['PID']=metrics(tt,y);out['PID1']=metrics(tt,y,0.01)
axs[1].plot(tt,y,color=C1,label='root-locus PID')
axs[1].set_xlim(0,1.2);axs[1].set_xlabel('t [s]');axs[1].set_title('PID control');axs[1].legend(fontsize=6)
fig.tight_layout();fig.savefig('figs/classical_steps.pdf');plt.close()
# root locus P (dominant region) and PID locus
fig,axs=plt.subplots(1,2,figsize=(7,2.8))
ks=np.concatenate([np.linspace(0,60,600),np.linspace(60,4e4,4000)])
P=np.array([np.sort_complex(np.roots(np.polyadd(den,[0,0,0,k*65400]))) for k in ks])
for j in range(3): axs[0].plot(P[:,j].real,P[:,j].imag,'.',ms=1,color=C1)
axs[0].plot([0,-22.43],[0,0],'x',color=C2,ms=7);axs[0].set_xlim(-60,10);axs[0].set_ylim(-500,500)
axs[0].set_xlabel('Re');axs[0].set_ylabel('Im');axs[0].set_title('P control: dominant branches')
axs[0].annotate('breakaway −11.2\n(K = 19.2)',(-11.2,0),(-55,150),fontsize=7,arrowprops=dict(arrowstyle='->',lw=.6))
axs[0].annotate('jω crossing ±473j\n(K = 34 232)',(0,473),(-55,330),fontsize=7,arrowprops=dict(arrowstyle='->',lw=.6))
Kps=np.linspace(0,600,3000)
Pp=[]
for Kp in Kps:
    Cn=np.array([Kp*Td*Ti,Kp*Ti,Kp]);Cd=np.array([Ti,0]);ch=np.polyadd(np.polymul(Cd,den),np.pad(np.polymul(Cn,num),(1,0)))
    Pp.append(np.sort_complex(np.roots(ch)))
Pp=np.array(Pp)
for j in range(Pp.shape[1]): axs[1].plot(Pp[:,j].real,Pp[:,j].imag,'.',ms=1,color=C1)
axs[1].plot([0,0,-22.43],[0,0,0],'x',color=C2,ms=7);axs[1].plot([-22.4,-5],[0,0],'o',mfc='none',color=C3,ms=7)
k200=np.sort_complex(np.roots(np.polyadd(np.polymul([Ti,0],den),np.pad(np.polymul([200*Td*Ti,200*Ti,200],num),(1,0)))))
axs[1].plot(k200.real,k200.imag,'s',color=C4,ms=5,label='Kp = 200');axs[1].legend(fontsize=6)
axs[1].set_xlim(-60,5);axs[1].set_ylim(-20,20);axs[1].set_xlabel('Re');axs[1].set_title('Root-locus PID (zeros −22.4, −5)')
out['PID_cl_poles']=[complex(round(p.real,2),round(p.imag,2)) for p in k200 if abs(p)<1000]
fig.tight_layout();fig.savefig('figs/rootlocus.pdf');plt.close()
# ---------------- STATE SPACE ----------------
Ah=np.zeros((4,4));Ah[:3,:3]=A;Ah[3,0]=-1;Bh=np.r_[Bm,0][:,None]
Kh=place_poles(Ah,Bh,[-10+7.5j,-10-7.5j,-50,-9979]).gain_matrix.ravel();K=Kh[:3];kI=-Kh[3]
Ke=place_poles(A.T,Cm.T,[-100,-120,-9979]).gain_matrix.T.ravel()
out['K']=K.round(4).tolist();out['kI']=round(kI,2);out['Ke']=Ke.round(2).tolist()
Acl=Ah-Bh@Kh[None,:];tt=np.linspace(0,1.2,120001)
tt,yss=step(lti(Acl,[[0],[0],[0],[1]],[[1,0,0,0]],[[0]]),T=tt);out['SS']=metrics(tt,yss);out['SS1']=metrics(tt,yss,0.01)
tp,yp=cl_step([200*Td*Ti,200*Ti,200],[Ti,0],T=1.2)
fig,ax=plt.subplots(figsize=(4.2,2.5));ax.plot(tp,yp,color=C2,label='root-locus PID');ax.plot(tt,yss,color=C1,label='state feedback + integral')
ax.axhspan(0.98,1.02,color='gray',alpha=.15);ax.set_xlabel('t [s]');ax.set_ylabel(r'$\theta$ [rad]');ax.legend(fontsize=7);ax.set_xlim(0,1.2)
fig.savefig('figs/ss_vs_pid.pdf');plt.close()
def ss_sim(r_fun,rd_fun=None,x0=(0,0,0),nl=False,Ka=0.0,T=1.5,ff=False,obs=True):
    def f(tt,z):
        x=z[:3];xh=z[3:6];xi=z[6];r=r_fun(tt);v=rd_fun(tt) if rd_fun else 0
        xr=np.array([r,v,0]) if ff else np.zeros(3);uff=(R*b/Kt+Kb)*v if ff else 0
        xs=xh if obs else x
        uc=-K@(xs-xr)+kI*xi+uff;u=np.clip(uc,-12,12) if nl else uc
        dx=motor(x,u,0.1 if nl else 0);dxh=A@xh+Bm*u+Ke*(x[0]-xh[0])
        return np.r_[dx,dxh,(r-x[0])+Ka*(u-uc)]
    so=solve_ivp(f,[0,T],np.r_[x0,0,0,0,0],method='Radau',max_step=1e-3,rtol=1e-8,atol=1e-10,dense_output=True)
    return so
so=ss_sim(lambda tt:1.0,x0=(0.2,0,0),T=0.6)
tt=np.linspace(0,0.1,2001);Z=so.sol(tt)
fig,axs=plt.subplots(1,2,figsize=(7,2.4))
axs[0].plot(tt,Z[0],color=C1,label=r'$\theta$');axs[0].plot(tt,Z[3],'--',color=C2,label=r'$\hat\theta$');axs[0].set_title('Angle');axs[0].legend(fontsize=7)
axs[1].plot(tt,Z[1],color=C1,label=r'$\omega$');axs[1].plot(tt,Z[4],'--',color=C2,label=r'$\hat\omega$');axs[1].set_title('Speed');axs[1].legend(fontsize=7)
for a in axs: a.set_xlabel('t [s]')
fig.tight_layout();fig.savefig('figs/observer.pdf');plt.close()
e=np.abs(Z[1]-Z[4]);out['obs_w_err_max']=round(e.max(),2);out['obs_conv']=round(tt[np.where(np.abs(Z[0]-Z[3])>0.002)[0][-1]],3)
# windup comparison
def pid_sim(Ka,T=1.5,r_fun=lambda tt:1.0):
    Kp,Ki=200,200/0.245;tf=0.0365/10
    def f(tt,z):
        x=z[:3];I,xf=z[3],z[4];e=r_fun(tt)-x[0];D=7.3*(e-xf)/tf;uc=Kp*e+I+D;u=np.clip(uc,-12,12)
        return np.r_[motor(x,u,0.1),Ki*e+Ka*(u-uc),(e-xf)/tf]
    return solve_ivp(f,[0,T],[0,0,0,0,0],method='Radau',max_step=1e-3,rtol=1e-8,atol=1e-10,dense_output=True)
tt=np.linspace(0,1.5,15001);fig,axs=plt.subplots(1,2,figsize=(7,2.5),sharey=True)
cases={}
for lab,so,ax,c,ls in [('SS, no anti-windup',ss_sim(lambda t:1.0,nl=True,Ka=0),0,C1,'--'),('SS + anti-windup',ss_sim(lambda t:1.0,nl=True,Ka=0.03),0,C1,'-'),
                       ('PID, no anti-windup',pid_sim(0),1,C2,'--'),('PID + anti-windup',pid_sim(5),1,C2,'-')]:
    y=so.sol(tt)[0];axs[ax].plot(tt,y,color=c,ls=ls,label=lab);cases[lab]=metrics(tt,y)
for a,ti in zip(axs,['State feedback + observer','PID']): a.set_title(ti);a.set_xlabel('t [s]');a.legend(fontsize=7);a.axhspan(.98,1.02,color='gray',alpha=.15)
axs[0].set_ylabel(r'$\theta$ [rad]');fig.tight_layout();fig.savefig('figs/windup.pdf');plt.close();out['windup']=cases
# tracking circle theta1
th1=traj['circle']['th'][0];ref=th1-th1[0];wref=traj['circle']['w'][0]
rf=lambda tt: np.interp(tt,t,ref);vf=lambda tt: np.interp(tt,t,wref)
tt=np.linspace(0,9,9001);fig,ax=plt.subplots(figsize=(6.4,2.6));trk={}
for lab,so,c,ls in [('state feedback (reference only through integral)',ss_sim(rf,vf,nl=True,Ka=0.03,T=9),C4,'-'),
                    ('state feedback + reference state + feedforward',ss_sim(rf,vf,nl=True,Ka=0.03,T=9,ff=True),C1,'-'),
                    ('PID',pid_sim(5,T=9,r_fun=rf),C2,'--')]:
    e=rf(tt)-so.sol(tt)[0];ax.plot(tt,e,color=c,ls=ls,label=lab);trk[lab]=dict(max=round(abs(e).max(),4),rms=round(np.sqrt(np.mean(e**2)),5))
ax.set_ylim(-0.012,0.012);ax.set_xlabel('t [s]');ax.set_ylabel(r'$e = \theta_{ref}-\theta$ [rad]');ax.legend(fontsize=6,loc='lower left')
ax.annotate('lag reaches −0.055 rad',(5.2,-0.012),(6.2,-0.009),fontsize=6.5,arrowprops=dict(arrowstyle='->',lw=.5))
fig.savefig('figs/tracking.pdf');plt.close();out['tracking']=trk
import json;json.dump(out,open('numbers.json','w'),indent=1,default=str);print(json.dumps(out,indent=1,default=str))
