import numpy as np

def quintic(t,duration):
    u=np.clip(t/duration,0.,1.)
    return (
        u**3*(10+u*(-15+6*u)),
        30*u**2*(1.-u)**2/duration,
        60*u*(1.-u)*(1.-2*u)/duration**2,
    )

class Shuffle:
    HEIGHT=.655
    SHIFT=.922
    MOVE=.813
    REST=.14

    def __init__(self,feet,target_x,target_y):
        self.feet=feet.copy()
        self.feet[:,2]=.0045
        self.target_x=target_x
        self.target_y=target_y
        middle=feet[:,:2].mean(axis=0)
        self.pose_from=middle+np.array([.044,0.])
        self.phase_start=0.
        self.index=0
        self.phase='shift'
        self.done=False
        self.sliding=None
        self.set_step()

    def balance(self,leg):
        return .87*self.feet[1-leg,:2]+.13*self.feet[leg,:2]+np.array([.046,0.])

    def set_step(self):
        self.leg=(self.index+1)%2
        k=self.leg
        after_narrowing=self.index>=2
        x=self.feet[k,0]
        if after_narrowing:
            x=min(self.target_x,self.feet[1-k,0]+.166,x+.281)
        width=.087 if x<self.target_x-.1 else .172
        self.goal=np.array([x,self.target_y+(1-2*k)*width,.0045])
        self.pose_to=self.balance(k)

    def update(self,t,d,com_rel,com_pos,com_vel):
        dt=t-self.phase_start
        phase_len=self.SHIFT+self.MOVE+self.REST
        if self.phase!='center' and dt>phase_len:
            self.feet[:,:2]=d.site_xpos[:2,:2]
            self.pose_from=self.pose_to.copy()
            self.phase_start=t
            self.index+=1
            if np.min(self.feet[:,0])>=self.target_x-.062 or self.index>=15:
                self.phase='center'
                self.pose_to=self.feet[:,:2].mean(axis=0)+np.array([.043,0.])
            else:
                self.phase='shift'
                self.set_step()
            dt=0.
        feet=self.feet.copy()
        fv=np.zeros((2,3))
        fa=np.zeros((2,3))
        self.sliding=None
        if self.phase!='center':
            k=self.leg
            if dt>self.SHIFT:
                self.phase='slide'
                f,v,a=quintic(dt-self.SHIFT,self.MOVE)
                delta=self.goal-feet[k]
                feet[k]+=f*delta
                fv[k]=v*delta
                fa[k]=a*delta
                progress=quintic(dt-self.SHIFT,.16)[0]*(1.-quintic(dt-self.SHIFT-self.MOVE+.20,.22)[0])
                feet[k,2]+=.034*progress
                dr=np.r_[self.goal[:2]-d.site_xpos[k,:2],0.]
                remaining=np.linalg.norm(dr)
                if remaining>.005:
                    self.sliding=(k,dr/remaining,progress*min(1.,remaining/.025))
        self.done=self.phase=='center' and dt>.93
        f,v,a=quintic(dt,self.SHIFT)
        delta=self.pose_to-self.pose_from
        p=np.r_[self.pose_from+f*delta-com_rel,self.HEIGHT]
        return p,np.r_[v*delta,0.],np.r_[a*delta,0.],feet,fv,fa,[True,True]
