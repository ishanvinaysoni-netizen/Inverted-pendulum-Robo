import numpy as np, math

# ===== Double inverted pendulum on a cart (absolute angles from vertical) =====
# q = [x, th1, th2];  th=0 => straight up.  Two point masses on massless rods.
M=0.5; m1=0.2; m2=0.15; L1=0.5; L2=0.5; G=9.81; DT=0.002

def Amat(th1,th2):
    c1,c2=math.cos(th1),math.cos(th2); cd=math.cos(th1-th2)
    return np.array([
        [M+m1+m2,      (m1+m2)*L1*c1, m2*L2*c2],
        [(m1+m2)*c1,   (m1+m2)*L1,    m2*L2*cd],
        [c2,           L1*cd,         L2      ]], float)

def rhs(s,F):
    x,xd,th1,th1d,th2,th2d=s
    s1,s2=math.sin(th1),math.sin(th2); sd=math.sin(th1-th2)
    return np.array([
        F + (m1+m2)*L1*s1*th1d*th1d + m2*L2*s2*th2d*th2d,
        (m1+m2)*G*s1 - m2*L2*sd*th2d*th2d,
        G*s2 + L1*sd*th1d*th1d ], float)

def deriv(s,F):
    x,xd,th1,th1d,th2,th2d=s
    qdd=np.linalg.solve(Amat(th1,th2), rhs(s,F))
    return np.array([xd,qdd[0],th1d,qdd[1],th2d,qdd[2]])

def rk4(s,F,dt):
    k1=deriv(s,F); k2=deriv(s+.5*dt*k1,F); k3=deriv(s+.5*dt*k2,F); k4=deriv(s+dt*k3,F)
    return s+dt/6*(k1+2*k2+2*k3+k4)

# ---------- linearise about upright (th1=th2=0) ----------
A0=Amat(0,0); Bf=np.array([1.,0,0])
Glin=np.array([[0,0,0],[0,(m1+m2)*G,0],[0,0,G]],float)   # rhs angle-stiffness
Ainv=np.linalg.inv(A0)
# state z=[x,th1,th2,xd,th1d,th2d]
A=np.zeros((6,6)); A[0:3,3:6]=np.eye(3); A[3:6,0:3]=Ainv@Glin
b=np.zeros(6); b[3:6]=Ainv@Bf

def care_lqr(A,b,Q,R):
    n=A.shape[0]; B=b.reshape(-1,1); Ri=np.linalg.inv(np.atleast_2d(R))
    H=np.block([[A,-B@Ri@B.T],[-Q,-A.T]])
    w,v=np.linalg.eig(H)
    idx=np.argsort(w.real)[:n]                 # n stable eigenvectors
    V=v[:,idx]; X1=V[:n,:]; X2=V[n:,:]
    P=(X2@np.linalg.inv(X1)).real
    return (Ri@B.T@P).real.flatten()

def wrap(a):
    while a>math.pi:a-=2*math.pi
    while a<-math.pi:a+=2*math.pi
    return a

def controllable(A,b):
    n=A.shape[0]; C=np.zeros((n,n)); v=b.copy()
    for i in range(n): C[:,i]=v; v=A@v
    return np.linalg.matrix_rank(C)

print("controllability rank:", controllable(A,b), "/6")
print("open-loop eig:", np.round(np.linalg.eigvals(A),2))

Q=np.diag([8.,60,60,1,6,6]); R=[[0.02]]
K=care_lqr(A,b,Q,R)
Acl=A-np.outer(b,K)
print("LQR K =",np.round(K,3))
print("closed-loop eig:",np.round(np.linalg.eigvals(Acl),2))

FMAX=45.0
def ctrl(s):
    z=np.array([s[0],wrap(s[2]),wrap(s[4]),s[1],s[3],s[5]])
    F=-K@z
    return max(-FMAX,min(FMAX,F))

def sim(a1,a2,T=8.0):
    s=np.array([0,0,math.radians(a1),0,math.radians(a2),0],float)
    n=int(T/DT); settle=None; maxF=0; maxX=0
    for i in range(n):
        F=ctrl(s); maxF=max(maxF,abs(F)); s=rk4(s,F,DT); maxX=max(maxX,abs(s[0]))
        e1,e2=abs(wrap(s[2])),abs(wrap(s[4]))
        if e1<0.009 and e2<0.009 and abs(s[0])<0.05 and abs(s[1])<0.1 and settle is None and i*DT>0.3:
            settle=i*DT
        if e1>1.4 or e2>1.4: return ('FELL',math.degrees(e1),math.degrees(e2),maxF,maxX)
    return (f'{settle:.2f}s' if settle else 'slow', math.degrees(abs(wrap(s[2]))),
            math.degrees(abs(wrap(s[4]))), maxF, maxX)

print(f"\n{'init(deg)':>12}{'settle':>9}{'e1':>7}{'e2':>7}{'maxF':>7}{'maxX':>7}")
for (a1,a2) in [(5,5),(8,8),(10,10),(12,12),(15,15),(8,-8),(10,-10),(-12,12),(15,-10)]:
    r=sim(a1,a2)
    print(f"{f'{a1},{a2}':>12}{r[0]:>9}{r[1]:>6.2f}{r[2]:>6.2f}{r[3]:>6.1f}N{r[4]:>6.2f}m")
