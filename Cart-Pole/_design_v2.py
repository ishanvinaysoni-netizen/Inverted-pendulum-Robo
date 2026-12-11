import numpy as np, math

# ========= System (rod 1.0 m) + AIR RESISTANCE + WHEEL-TRACK FRICTION =========
M=0.5; L=1.0; G=9.81; DT=0.002
CD_BOB=0.47; CD_CART=1.0; A_CART=0.012   # drag geometry
MU=0.2; VREF=0.02                        # Coulomb friction coeff + regularisation width

# theta: 0=upright(unstable), pi=down(stable). Air drag = state-dependent
# generalized force added to the RHS; mass matrix is unchanged, so we solve the
# same 2x2 each step:  [[M+m, mL c],[c, L]] [xdd, thdd]^T = [b1, b2].

def bob_radius_m(m):   # sphere, cube-root scaling with mass
    return 0.02*(m/0.1)**(1/3)

def drag_coeffs(m, rho):
    Ab = math.pi*bob_radius_m(m)**2
    Cbob  = 0.5*rho*CD_BOB*Ab
    Ccart = 0.5*rho*CD_CART*A_CART
    return Cbob, Ccart

def genforces(s,m,rho):
    """Air-drag + wheel-friction generalised forces (Qx on cart coord, Qth about pivot)."""
    x,xd,th,thd=s; si,co=math.sin(th),math.cos(th)
    Cbob,Ccart=drag_coeffs(m,rho)
    vbx=xd+L*thd*co; vby=-L*thd*si; vb=math.hypot(vbx,vby)
    Fbx=-Cbob*vb*vbx; Fby=-Cbob*vb*vby            # quadratic aero drag on bob
    Fcx=-Ccart*abs(xd)*xd                          # drag on cart
    N=max(0.0,(M+m)*G - m*L*thd*thd*co)            # normal force on wheels (incl. pole reaction)
    Ffric=-MU*N*math.tanh(xd/VREF)                 # regularised Coulomb wheel friction
    Qx=Fbx+Fcx+Ffric
    Qth=Fbx*(L*co)+Fby*(-L*si)
    return Qx,Qth

def deriv(s,F,m,rho):
    x,xd,th,thd=s; si,co=math.sin(th),math.cos(th)
    Qx,Qth=genforces(s,m,rho)
    b1=F+m*L*thd*thd*si+Qx
    b2=G*si+Qth/(m*L)
    D=L*(M+m*si*si)
    xdd=(b1*L - m*L*co*b2)/D
    thdd=((M+m)*b2 - co*b1)/D
    return (xd,xdd,thd,thdd)

def rk4(s,F,m,rho,dt):
    k1=deriv(s,F,m,rho); s2=tuple(s[i]+.5*dt*k1[i] for i in range(4))
    k2=deriv(s2,F,m,rho); s3=tuple(s[i]+.5*dt*k2[i] for i in range(4))
    k3=deriv(s3,F,m,rho); s4=tuple(s[i]+dt*k3[i] for i in range(4))
    k4=deriv(s4,F,m,rho)
    return tuple(s[i]+(dt/6.)*(k1[i]+2*k2[i]+2*k3[i]+k4[i]) for i in range(4))

def npi(a):
    while a>math.pi:a-=2*math.pi
    while a<-math.pi:a+=2*math.pi
    return a
clamp=lambda v,a,b:a if v<a else (b if v>b else v)

# ---------------- Balance gains via Ackermann (L=1.0) ----------------
A=np.array([[0,1,0,0],[0,0,0,0],[0,0,0,1],[0,0,G/L,0]],float)
B=np.array([[0],[1],[0],[-1.0/L]],float)
def ackermann(poles):
    p=np.poly(poles); phiA=np.linalg.matrix_power(A,4)
    for i in range(1,5): phiA=phiA+p[i]*np.linalg.matrix_power(A,4-i)
    C=np.hstack([B,A@B,A@A@B,A@A@A@B])
    return (np.array([[0,0,0,1.0]])@np.linalg.inv(C)@phiA).flatten()

POLES=[-5.0,-6.0,-2.4,-3.0]
K=ackermann(POLES); k1,k2,k3,k4=K
print("L=1.0  K =",np.round(K,4))
print("closed-loop eig =",np.round(np.linalg.eigvals(A-B@K.reshape(1,4)),3))

# swing-up + balance params (retuned for L=1.0) -- FINAL
KE=30.0; U_SWING_MAX=7.0; KCX=2.6; KCXD=3.2
BAL_THRESH=0.45; FMAX=30.0; KI=4.0; INTEG_CLAMP=0.2

def make_ctrl():
    st={'i':0.0}
    def c(s,m,rho):
        x,xd,th,thd=s; e=npi(th); si,co=math.sin(th),math.cos(th)
        if abs(e)<BAL_THRESH:
            st['i']=clamp(st['i']+e*DT,-INTEG_CLAMP,INTEG_CLAMP)
            u=-(k1*x+k2*xd+k3*e+k4*thd)+KI*st['i']
        else:
            st['i']=0.0
            E=0.5*m*L*L*thd*thd+m*G*L*co; Etop=m*G*L
            sgn=1.0 if (thd*co)>=0 else -1.0
            u=clamp(KE*(E-Etop)*sgn,-U_SWING_MAX,U_SWING_MAX)
            u+=-KCX*x-KCXD*xd
        # feedback linearisation + drag/friction FEEDFORWARD compensation (co*Qth/L - Qx)
        Qx,Qth=genforces(s,m,rho)
        F=u*(M+m*si*si)+m*si*(G*co-L*thd*thd) + (co*Qth/L - Qx)
        return clamp(F,-FMAX,FMAX)
    return c

def sim(m,ab_deg,rho,T=14.0):
    th0=math.pi-math.radians(ab_deg); s=(0.,0.,th0,0.)
    c=make_ctrl(); n=int(T/DT); settle=None; hold=0; maxF=0.; maxX=0.
    for i in range(n):
        F=c(s,m,rho); maxF=max(maxF,abs(F)); s=rk4(s,F,m,rho,DT); maxX=max(maxX,abs(s[0]))
        e=abs(npi(s[2]))
        if e<0.03 and abs(s[3])<0.4 and abs(s[0])<0.1:
            hold+=1
            if hold*DT>0.6 and settle is None: settle=i*DT
        else: hold=0
    return settle,math.degrees(abs(npi(s[2]))),s[0],maxF,maxX

gmaxX=0.0
for rho in [0.0, 1.225, 10.0]:
    print(f"\n=== FINAL CONFIG @ rho = {rho} kg/m^3 ===")
    print(f"{'m(g)':>5}{'start':>7}{'settled':>9}{'errDeg':>8}{'finX':>8}{'maxF':>7}{'maxX':>7}")
    ok=0;tot=0
    for m in [0.04,0.08,0.12,0.15]:
        for a in [0,45,90,135,170]:
            st,fe,fx,mf,mx=sim(m,a,rho); tot+=1
            if rho<=1.3: gmaxX=max(gmaxX,mx)
            good=st is not None and fe<3 and abs(fx)<0.12
            if good: ok+=1
            print(f"{int(m*1000):>5}{a:>6}°{(f'{st:.2f}s' if st else '  --  '):>9}{fe:>7.2f}{fx:>7.3f}{mf:>6.1f}N{mx:>6.2f}m  {'OK' if good else ''}")
    print(f"PASS {ok}/{tot}")
print(f"\nGlobal max |cart travel| over operational range (rho<=1.3): {gmaxX:.2f} m  -> track must exceed this")
