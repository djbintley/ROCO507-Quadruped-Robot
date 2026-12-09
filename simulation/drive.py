"""Free-base MuJoCo runtime shared by the interactive viewer and trials."""
import json
import math
import numpy as np
import mujoco
from routines import (HERE,R2,LEGS,RADIAL,STAND,PARK,SOLE,RISE,EDGE,GOING,
                      gait,interpolate,knee_frames,roll_frames,wave_frames,StairTransfer,DescendingCrawl,smooth,rise_frames)
from hardware import MG996R


class Robot:
    def __init__(self):
        self.m=mujoco.MjModel.from_xml_path(str(HERE/"scene.xml"))
        self.standard_model=self.m
        self.ascent_model=None
        self.d=mujoco.MjData(self.m);self.dt=self.m.opt.timestep
        self.cfg=json.loads((R2/"settings.json").read_text())
        names=[leg+"_"+part for leg in LEGS for part in ("Hip","Upper","Lower")]
        self.q=np.array([self.m.joint(n).qposadr[0] for n in names])
        self.v=np.array([self.m.joint(n).dofadr[0] for n in names])
        self.act=np.array([self.m.actuator(n+"_drive").id for n in names])
        self.limits=np.array([self.m.joint(n).range for n in names])
        self.feet=np.array([self.m.site(n+"_sole").id for n in LEGS])
        self.tray=self.m.body("tray").id
        self.reset()

    @property
    def angles(self):return self.d.qpos[self.q].reshape(4,3).copy()

    @property
    def tilt(self):return math.degrees(math.acos(np.clip(self.d.xmat[self.tray,8],-1,1)))

    def contacts(self):
        result=[]
        for c in self.d.contact:
            if c.dist>.0005:continue
            a,b=(self.m.geom(int(g)).name for g in c.geom)
            if a=="floor" or a.startswith("tread"):result.append((a,b))
            if b=="floor" or b.startswith("tread"):result.append((b,a))
            # The raised bumps on the integral toe can carry the load before
            # the spherical proxy touches. Count only bottom contacts on a tread.
            if a.startswith("tread") or b.startswith("tread"):
                terrain,part=(a,b) if a.startswith("tread") else (b,a)
                if part.endswith("_Lower_visual") and abs(c.frame[2])>.95:
                    leg=part.split("_",1)[0]
                    offset=c.pos-self.d.site_xpos[self.feet[LEGS.index(leg)]]
                    if offset[2]<-.012 and np.linalg.norm(offset[:2])<.012:
                        result.append((terrain,leg+"_foot"))
        return result

    def reset(self,fixture="stand",corner=0,sign=-1):
        if fixture=="ascent" and self.ascent_model is None:
            spec=mujoco.MjSpec.from_file(str(HERE/"scene.xml"))
            # Separate contact bit for the CAD hulls against the three treads.
            for name in ("tread1","tread2","tread3"):
                tread=spec.geom(name)
                tread.contype|=32
                tread.priority=1
                tread.solref=[.006,1.0]
                tread.solimp=[.95,.995,.001,.5,2.]
            for geom in spec.geoms:
                if geom.name.endswith("_visual"):
                    geom.conaffinity|=32
            self.ascent_model=spec.compile()
        model=self.ascent_model if fixture=="ascent" else self.standard_model
        if model is not self.m:
            self.m=model
            self.d=mujoco.MjData(model)
        mujoco.mj_resetData(self.m,self.d)
        self.motor=MG996R(self.cfg);self.gait="crawl";self.phase=0.;self.filtered=np.zeros(3)
        self.powered=True;self.mode="stand";self.frames=[];self.script=None
        self.counter=0;self.request=np.zeros(3);self.clipped=0
        self.selected=corner;self.sign=sign
        self.held=STAND.copy();self.d.qpos[:3]=[0,0,.31]
        if fixture in ("stand","park"):
            self.d.qpos[0]=-1.15
        if fixture=="park":self.held=PARK.copy();self.mode="off";self.powered=False
        if fixture=="inverted":
            self.d.qpos[3:7]=[0,1,0,0];self.held=STAND.copy()
        if fixture=="knee":
            self.held=np.tile(np.deg2rad([0,-58,88]),(4,1))
            self.held[corner]=np.deg2rad([0,25 if sign>0 else -73,sign*85])
            tangent=[-RADIAL[corner,1],RADIAL[corner,0],0]
            angle=np.deg2rad(34)/2
            self.d.qpos[3:7]=[np.cos(angle),*(np.array(tangent)*np.sin(angle))]
        if fixture=="ascent":self.d.qpos[0]=EDGE-.27
        if fixture=="descent":self.d.qpos[0]=EDGE+2*GOING+.26
        self.d.qpos[self.q]=self.held.ravel()
        mujoco.mj_forward(self.m,self.d)
        # Lower each fixture until its lowest collision proxy is 1 mm above the
        # support plane. qpos is written only during explicit scene resets.
        minimum=1e6
        for g in range(self.m.ngeom):
            if self.m.geom_group[g]!=3 or self.m.geom_contype[g]!=1:continue
            R=self.d.geom_xmat[g].reshape(3,3);z=self.d.geom_xpos[g,2]
            size=self.m.geom_size[g];kind=self.m.geom_type[g]
            if kind==mujoco.mjtGeom.mjGEOM_BOX:ext=abs(R[2])@size
            elif kind==mujoco.mjtGeom.mjGEOM_CAPSULE:ext=size[0]+abs(R[2,2])*size[1]
            elif kind==mujoco.mjtGeom.mjGEOM_CYLINDER:ext=np.linalg.norm(R[2,:2])*size[0]+abs(R[2,2])*size[1]
            else:ext=size[0]
            minimum=min(minimum,z-ext)
        self.d.qpos[2]+=(3*RISE if fixture=="descent" else 0)+.001-minimum
        mujoco.mj_forward(self.m,self.d)
        self.target=self.held.copy();self.initial=self.held.copy()
        self.mode="fixture" if fixture in ("knee","inverted") else self.mode
        self.elapsed=0.;self.result="";self.frames=[]
        self.advance(1.5)

    def start(self,mode):
        if not self.powered and mode!="on":return
        if mode in ("ascent","descent"):
            start_x=EDGE-.27 if mode=="ascent" else EDGE+2*GOING+.26
            facing=self.d.xmat[self.tray].reshape(3,3)[0,0]
            required_model=self.ascent_model if mode=="ascent" else self.standard_model
            if self.m is not required_model or abs(self.d.qpos[0]-start_x)>.08 or abs(self.d.qpos[1])>.10 or facing<.96:
                self.result="Use "+("F5" if mode=="ascent" else "F6")+" to set up the stair approach"
                return
        self.initial=self.angles;self.elapsed=0.;self.mode=mode;self.result=""
        self.filtered[:]=0;self.frames=[];self.script=None
        if mode=="off":self.frames=[(1.6,PARK),(.5,PARK)]
        if mode=="on":
            self.powered=True
            self.frames=rise_frames(self.initial)
        if mode=="hello":self.frames=wave_frames()
        if mode=="knee":self.frames=knee_frames(self.initial,self.selected)
        if mode=="roll":
            self.frames=roll_frames()
            self.roll_stage=-1
        if mode=="ascent":
            self.script=StairTransfer()
        if mode=="descent":
            self.script=DescendingCrawl()
        if mode=="stand":self.frames=[(.45,STAND)]

    def tick(self):
        d=self.d
        if self.counter%10==0:
            if self.frames:
                if self.mode=="roll":
                    ends=np.cumsum([duration for duration,_ in self.frames])
                    stage=min(len(ends)-1,int(np.searchsorted(ends,self.elapsed+1e-8,side="right")))
                    if stage!=self.roll_stage:
                        self.initial=self.angles
                        self.roll_stage=stage
                    within=self.elapsed-(ends[stage-1] if stage else 0)
                    raw=self.initial+smooth(within/.12)*(self.frames[stage][1]-self.initial)
                else:
                    raw=interpolate(self.elapsed,self.initial,self.frames)
                if self.elapsed>=sum(t for t,_ in self.frames):
                    finished=self.mode;self.frames=[]
                    self.powered=finished!="off";self.mode="stand" if self.powered else "off"
                    self.held=STAND.copy() if self.powered else PARK.copy()
                    self.result=finished+" sequence ended"
                    if finished in ("roll","knee") and self.tilt>12:
                        self.mode="hold";self.held=self.angles;raw=self.held
                        self.result=finished+" ended tilted"
            elif self.script:
                soles=d.site_xpos[self.feet]
                pairs=set(self.contacts())
                raw=self.script.targets(self.elapsed,d.qpos[:3],d.xmat[self.tray].reshape(3,3),soles,pairs)
                destination="tread3" if self.mode=="ascent" else "floor"
                landed=all((destination,leg+"_foot") in pairs for leg in LEGS)
                stop=""
                if self.mode=="descent":
                    landed=d.qpos[0]<EDGE-.37 and np.max(soles[:,0])<EDGE
                    if self.elapsed>75:stop="time limit"
                else:
                    landed=(landed and self.script.finished and np.min(soles[:,0])>=EDGE+2*GOING
                            and np.max(np.abs(soles[:,2]-3*RISE-SOLE))<.007)
                    if self.script.finished and not landed:
                        stop="sequence ended without four feet on the top landing"
                if self.tilt>78:stop="excessive body tilt"
                if np.max(np.abs(soles[:,1]))>.59:stop="outside stair lane"
                if landed and not stop:
                    self.initial=self.angles;self.frames=rise_frames(self.initial)
                    self.script=None;self.mode+=" landing";self.elapsed=0
                    raw=self.initial
                elif stop:
                    self.result=self.mode+" held: "+stop
                    self.script=None;self.mode="hold"
                    self.held=self.angles
                    raw=self.held
            elif self.mode=="stand":
                self.filtered+=.14*(self.request-self.filtered)
                self.phase+=.02/(1.65 if self.gait=="crawl" else .82)
                raw=gait(self.phase,self.filtered,self.gait)
            else:raw=self.held
            self.target=np.clip(raw.ravel(),self.limits[:,0],self.limits[:,1]).reshape(4,3)
            self.clipped+=int(np.count_nonzero(abs(self.target-raw)>1e-5))
        d.ctrl[self.act]=(self.motor.update(self.target.ravel(),d.qpos[self.q],d.qvel[self.v],self.dt)
                          if self.powered else 0)
        mujoco.mj_step(self.m,d)
        self.counter+=1;self.elapsed+=self.dt

    def advance(self,seconds):
        for _ in range(round(seconds/self.dt)):self.tick()
