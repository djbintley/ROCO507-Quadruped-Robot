"""R4 joint targets. Angles in radians internally, distances in metres."""
import math
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
R2=HERE/"support"
sys.path.append(str(R2))
import bootstrap
from controller import foot_trajectory

LEGS=("FL","FR","RL","RR")
MOUNT=np.deg2rad([45,-45,135,-135])
RADIAL=np.column_stack([np.cos(MOUNT),np.sin(MOUNT)])
HIPS=.102256356*RADIAL
L=.130
OFFSET=.065
DROP=.042
SOLE=.0183
RISE,GOING,EDGE=.170,.280,.80


def same(p,k):
    return np.tile(np.deg2rad([0,p,k]),(4,1))


STAND=same(-27,45)
PARK=same(-74,-78)


def rise_frames(start):
    return [(.30,start),(.75,same(-68,85)),(1.10,same(-44,84)),(1.05,STAND)]


def smooth(x):
    x=float(np.clip(x,0,1))
    return x*x*(3-2*x)


def interpolate(t,start,frames):
    previous=start
    for duration,pose in frames:
        if t<duration:return previous+(pose-previous)*smooth(t/duration)
        t-=duration;previous=pose
    return previous.copy()


def local_feet(q):
    yaw,p,k=q.T
    radius=OFFSET-L*(np.sin(p)+np.sin(p+k))
    return np.column_stack([HIPS[:,0]+radius*np.cos(MOUNT+yaw),HIPS[:,1]+radius*np.sin(MOUNT+yaw),
                            -DROP-L*(np.cos(p)+np.cos(p+k))])


def ik(feet,branch=1):
    xy=feet[:,:2]-HIPS
    yaw=(np.arctan2(xy[:,1],xy[:,0])-MOUNT+np.pi)%(2*np.pi)-np.pi
    reach=np.linalg.norm(xy,axis=1)-OFFSET
    down=-feet[:,2]-DROP
    knee=branch*np.minimum(np.pi/2,np.arccos(np.clip((reach**2+down**2)/(2*L*L)-1,-1,1)))
    pitch=np.arctan2(-reach,down)-knee/2
    return np.column_stack([yaw,pitch,knee])


def gait(phase,command,kind):
    crawl=kind=="crawl"
    offsets=(0,.5,.75,.25) if crawl else (0,.5,.5,0)
    feet=local_feet(STAND);mag=min(1.,np.linalg.norm(command))
    shift=np.zeros(2)
    for i,off in enumerate(offsets):
        f=(phase+off)%1
        stride,lift=foot_trajectory(f,.78 if crawl else .60)
        xy=feet[i,:2];rotation=np.array([-xy[1],xy[0]])/.16
        feet[i,:2]+=(.053 if crawl else .066)*(command[:2]+.66*command[2]*rotation)*stride
        feet[i,2]+=(.028 if crawl else .035)*mag*lift
        if crawl:shift+=.014*RADIAL[i]*math.exp(-.5*(((f-.88+.5)%1-.5)/.118)**2)*mag
    feet[:,:2]+=shift
    return ik(feet)


def knee_frames(start,corner):
    # Straighten the grounded knee before transferring the load. Passing the
    # two branches through zero avoids sweeping a bent shin under the tray.
    sign=1 if start[corner,2]>=0 else -1
    if sign>0:
        # Unload the inward-folded shin before rising. A direct push on
        # that shin wedges the foot beneath the near edge of the tray.
        brace=same(-78,-78)
        brace[corner,1:]=0
        transfer=same(-40,-50)
        transfer[corner,1:]=np.deg2rad([-45,40])
        push=same(-78,-78)
        push[corner,1:]=np.deg2rad([-74,82])
        push[3-corner,1:]=np.deg2rad([32,-75])
        return [(.22,brace),(.32,brace),(.22,transfer),(.32,transfer),
                (.22,push),(.32,push),(.70,STAND),(1.3,STAND)]
    tuck=same(-30,52);tuck[corner]=[0,*np.deg2rad([sign*58,sign*78])]
    push=same(-22,43);push[corner]=[0,*np.deg2rad([sign*36,sign*22])]
    straight=STAND.copy();straight[corner]=[0,*np.deg2rad([sign*12,0])]
    return [(.36,tuck),(.55,push),(.55,straight),(.95,STAND)]


def roll_frames():
    # Move front and rear yaws in opposite directions to aim each side pair.
    # The right pair initiates the roll. The left pair catches and pushes.
    def pair(yaw,right,left):
        pose=same(*right)
        pose[[0,2],1:]=np.deg2rad(left)
        pose[:,0]=np.deg2rad([yaw,-yaw,-yaw,yaw])
        return pose
    return [(.32,pair(25,(-85,75),(62,-83))),
            (.34,pair(-48,(62,-83),(-84,-30))),
            (.56,pair(-48,(-84,-30),(0,0))),
            (.34,pair(-25,(-86,-86),(-85,75))),
            (1.8,STAND)]


def wave_frames():
    feet=local_feet(STAND);feet[:,:2]+=[.024,.024]
    brace=ik(feet);lift=brace.copy();lift[0]=np.deg2rad([0,-72,85])
    a=lift.copy();a[0,0]=np.deg2rad(-22)
    b=lift.copy();b[0,0]=np.deg2rad(23)
    return [(.55,brace),(.48,lift),(.36,a),(.42,b),(.42,a),(.42,b),(.40,lift),(.55,brace),(.55,STAND)]


class AscendingCrawl:
    """Plan successive uphill footholds and check touchdown before taking weight."""
    order=(0,3,1,2)

    def __init__(self,feet,initial):
        self.feet=feet.copy()
        self.initial=initial.copy()
        self.last=-1;self.origin=None;self.goal=None
        self.started=None
        self.message=""

    @staticmethod
    def height(x):
        if x<EDGE:return 0.
        return RISE*min(3,1+int((x-EDGE)/GOING))

    def targets(self,t,actual,rotation,soles,contacts):
        duration=2.30
        if t<1.8:
            low=local_feet(STAND)
            low[:,2]+=.034*smooth((t-.85)/.75)
            return self.initial+(ik(low,-1)-self.initial)*smooth(t/.85)
        if self.started is None:
            self.feet=soles.copy()
            self.started=t
        elapsed=t-self.started
        idx=int(elapsed/duration);u=(elapsed/duration)%1
        leg=self.order[idx%4]
        if idx!=self.last:
            if self.last>=0:
                prev=self.previous
                support="floor" if self.goal[2]<RISE else "tread"+str(round((self.goal[2]-SOLE)/RISE))
                on_top=(support,LEGS[prev]+"_foot") in contacts and abs(soles[prev,2]-self.goal[2])<.025
                if not on_top or np.linalg.norm(soles[prev,:2]-self.goal[:2])>.065:
                    self.message=f"{LEGS[prev]} missed foothold on {support}"
                    return ik((soles-actual)@rotation,-1)
                self.feet[prev]=soles[prev]
            self.last=idx;self.previous=leg;self.origin=self.feet[leg].copy()
            self.goal=self.origin.copy()
            self.goal[0]+=.115
            for edge in [EDGE+i*GOING for i in range(3)]:
                ahead=edge-self.origin[0]
                if 0<ahead<.173:self.goal[0]=edge+.065
            self.goal[2]=self.height(self.goal[0])+SOLE
        feet=self.feet.copy()
        # Lift before crossing a nosing and lower after clearing its edge.
        high=max(self.origin[2],self.goal[2])+.025
        feet[leg,:2]=self.origin[:2]+smooth((u-.29)/.47)*(self.goal[:2]-self.origin[:2])
        swing=smooth((u-.22)/.25)*(1-smooth((u-.67)/.23))
        feet[leg,1]+=.105*np.sign(RADIAL[leg,1])*swing
        feet[leg,2]=(self.origin[2]+(high-self.origin[2])*smooth((u-.25)/.31) if u<.56 else
                     high+(self.goal[2]-.022-high)*smooth((u-.64)/.25))
        rest=local_feet(STAND)
        center=self.feet.mean(0)+.24*(self.goal-self.origin)*smooth((u-.65)/.35)-rest.mean(0)
        center[:2]-=.050*RADIAL[leg]*smooth(u/.19)*(1-smooth((u-.88)/.12))
        center[2]-=.035
        center[:2]+=np.clip(.35*(center[:2]-actual[:2]),-.026,.026)
        front=self.feet[[0,1]].mean(0);rear=self.feet[[2,3]].mean(0)
        a=np.clip(math.atan2(front[2]-rear[2],max(.18,front[0]-rear[0])),-.58,.58)
        c,s=math.cos(a),math.sin(a)
        R=np.array([[c,0,-s],[0,1,0],[s,0,c]])
        local=(feet-center)@R
        local[leg]=(feet[leg]-actual)@rotation
        return ik(local,-1)


class DescendingCrawl:
    """Back down with a low, wide stance, correcting heading across the treads."""
    def __init__(self):
        self.stance=local_feet(same(-53,-45))
        self.message=""

    def targets(self,t,actual,rotation,soles,contacts):
        phase=t/.95
        feet=self.stance.copy()
        heading=math.atan2(rotation[1,0],rotation[0,0])
        direction=rotation[:2,:2].T@[-1,np.clip(-3*actual[1],-.65,.65)]
        steering=np.clip(-1.6*heading,-.75,.75)
        for i,offset in enumerate((0,.5,.75,.25)):
            stride,lift=foot_trajectory((phase+offset)%1,.78)
            turn=np.array([-feet[i,1],feet[i,0]])/.25
            feet[i,:2]+=.073*(direction+steering*turn)*stride
            feet[i,2]+=.050*lift
        return ik(feet,-1)


class StairTransfer:
    """Drive the measured uphill sequence at the servo update frequency."""
    def __init__(self):
        with np.load(HERE/"ascent_targets.npz") as recording:
            self.targets_rad=recording["targets"]
        self.finished=False
        self.duration=len(self.targets_rad)*.02

    def targets(self,t,actual,rotation,soles,contacts):
        index=round(t/.02)
        self.finished=index>=len(self.targets_rad)
        return self.targets_rad[min(index,len(self.targets_rad)-1)]
