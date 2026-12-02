"""Independent SciPy numerical design probe; does NOT execute MATLAB source."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial import Delaunay
from scipy.interpolate import PchipInterpolator


def curve(q, closed=True, sharpness=.25):
    parts=[]; n=len(q); tension=max(.08,.5*(1-sharpness))
    for i in range(n if closed else n-1):
        j=(i+1)%n
        pre=q[(i-1)%n] if closed else q[max(0,i-1)]
        post=q[(i+2)%n] if closed else q[min(n-1,j+1)]
        m1=tension*(q[j]-pre); m2=tension*(post-q[i])
        u=np.arange(0,.999,.035)[:,None]
        parts.append((2*u**3-3*u**2+1)*q[i]+(u**3-2*u**2+u)*m1+(-2*u**3+3*u**2)*q[j]+(u**3-u**2)*m2)
    return np.vstack(parts+[q[[0 if closed else -1]]])


def make_track(kind='Oval', seed=2685,scale=1):
    a=np.arange(18)*2*np.pi/18
    if kind=='Oval': q=np.c_[26*np.cos(a),17*np.sin(a)]
    elif kind=='Figure eight':
        a=np.arange(32)*2*np.pi/32; q=np.c_[30*np.sin(a),18*np.sin(2*a)]
    elif kind=='Technical': q=np.array([[0,0],[14,0],[27,0],[32,6],[31,14],[24,16],[18,11],[12,12],[11,21],[20,26],[29,28],[28,37],[15,39],[2,34],[-6,25],[-7,13],[-5,4]])
    elif kind=='High speed': q=np.array([[-35,-14],[-15,-15],[15,-15],[35,-14],[43,-7],[43,7],[35,14],[15,15],[-15,15],[-35,14],[-43,7],[-43,-7]])
    elif kind=='Hairpin': q=np.array([[0,0],[15,0],[30,0],[39,3],[40,9],[35,12],[20,12],[8,12],[3,18],[10,24],[27,25],[38,30],[35,39],[16,40],[0,33],[-7,20],[-7,8]])
    else:
        r=24+5*np.random.default_rng(seed).random(18); q=np.c_[r*np.cos(a),.8*r*np.sin(a)]
    if kind in ['Technical','Hairpin']: q=1.6*q
    q=q*scale
    dense=curve(q); arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(dense,axis=0),axis=1))]
    s=np.unique(np.r_[np.arange(0,arc[-1],.22),arc[-1]])
    ref=np.column_stack([np.interp(s,arc,dense[:,i]) for i in range(2)])
    tangent=np.column_stack([np.gradient(ref[:,i]) for i in range(2)]); tangent/=np.linalg.norm(tangent,axis=1)[:,None]
    seam=(ref[1]-ref[0])/np.linalg.norm(ref[1]-ref[0])+(ref[-1]-ref[-2])/np.linalg.norm(ref[-1]-ref[-2]); seam/=np.linalg.norm(seam); tangent[0]=tangent[-1]=seam
    normal=np.c_[-tangent[:,1],tangent[:,0]]
    z=np.zeros(len(s))
    if kind=='Figure eight':
        phase=2*np.pi*s/s[-1]; z=4*(.5+.5*np.cos(phase))*np.exp(-(np.sin(phase)/.4)**2)
    stations=np.arange(0,s[-1]-.3,3)
    left=ref+2*normal; right=ref-2*normal
    cones=np.vstack([np.c_[np.interp(stations,s,p[:,0]),np.interp(stations,s,p[:,1])] for p in [left,right]])
    colours=np.r_[np.ones(len(stations)),2*np.ones(len(stations))].astype(int)
    return dict(ref=ref,s=s,left=left,right=right,z=z,cones=cones,colours=colours,start=np.r_[ref[0],np.arctan2(tangent[0,1],tangent[0,0])])


def cross(a,b,c,d):
    u=b-a; v=d-c; den=u[0]*v[1]-u[1]*v[0]
    if abs(den)<1e-10: return False
    w=c-a; t=(w[0]*v[1]-w[1]*v[0])/den; r=(w[0]*u[1]-w[1]*u[0])/den
    return 1e-7<t<1-1e-7 and 1e-7<r<1-1e-7


def validate(t):
    errors=[]
    for side in ['left','right']:
        ids=np.unique(np.r_[np.arange(0,len(t[side]),4),len(t[side])-1]); p=t[side][ids]; z=t['z'][ids]
        for i in range(len(p)-1):
            for j in range(i+2,len(p)-1):
                if i==0 and j==len(p)-2: continue
                if abs(z[i]-z[j])<1 and cross(p[i],p[i+1],p[j],p[j+1]): errors.append([side,i,j])
    ids=np.unique(np.r_[np.arange(0,len(t['ref']),5),len(t['ref'])-1]); z=t['z'][ids]
    for i in range(len(ids)-1):
        for j in range(len(ids)-1):
            if abs(z[i]-z[j])<1 and cross(t['left'][ids[i]],t['left'][ids[i+1]],t['right'][ids[j]],t['right'][ids[j+1]]): errors.append(['opposite',i,j])
    return errors


def local(points,pose):
    a=pose[2]; R=np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
    return (points-pose[:2])@R


def world(points,pose):
    a=pose[2]; R=np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
    return points@R.T+pose[:2]


def project(points,line):
    points=np.atleast_2d(points); a=line[:-1]; v=np.diff(line,axis=0); vv=np.sum(v*v,axis=1); arc=np.r_[0,np.cumsum(np.sqrt(vv))]
    diff=points[:,None,:]-a
    ts=np.clip(np.sum(diff*v,axis=2)/np.maximum(vv,1e-20),0,1)
    projected=a+ts[:,:,None]*v
    dd=np.sum((projected-points[:,None,:])**2,axis=2); j=np.argmin(dd,axis=1); row=np.arange(len(points))
    return np.sqrt(dd[row,j]),arc[j]+ts[row,j]*np.sqrt(vv[j])


def planner(points,colours,previous):
    if len(points)<3: return None,'few'
    dt=Delaunay(points); triangles=dt.simplices
    edges=np.unique(np.sort(np.vstack([triangles[:,[0,1]],triangles[:,[1,2]],triangles[:,[0,2]]]),axis=1),axis=0)
    diff=points[edges[:,0]]-points[edges[:,1]]; lengths=np.linalg.norm(diff,axis=1); mid=np.mean(points[edges],axis=1)
    diff*=np.where(colours[edges[:,0]]==1,1,-1)[:,None]
    directions=np.c_[diff[:,1],-diff[:,0]]/lengths[:,None]
    valid=(colours[edges[:,0]]!=colours[edges[:,1]])&(lengths>=1.8)&(lengths<=6.2)&(lengths>=2.2)&(lengths<=6.2)&(directions[:,0]>=np.cos(np.deg2rad(72)))&(mid[:,0]>=-2)
    ids=np.flatnonzero(valid); p=mid[ids]; n=len(p)
    if n<2: return None,'gates'
    adj=np.zeros((n,n),bool)
    for vertices in triangles:
        inside=np.flatnonzero(np.all(np.isin(edges[ids],vertices),axis=1))
        if len(inside)==2: adj[inside[0],inside[1]]=adj[inside[1],inside[0]]=True
    dist=np.linalg.norm(p,axis=1); costs=dist+2*np.abs(p[:,1])+2*np.maximum(0,-p[:,0]); costs[(p[:,0]<-1.5)|(dist>5.5)]=np.inf
    seeds=np.argsort(costs); seeds=seeds[np.isfinite(costs[seeds])][:3]
    beam=[([int(i)],-.5*costs[i]) for i in seeds]; all_routes=[]
    for depth in range(18):
        expanded=[]
        for seq,score in beam:
            last=seq[-1]
            for j in np.flatnonzero(adj[last]):
                if j in seq: continue
                step=p[j]-p[last]; gap=np.linalg.norm(step)
                if not .15<gap<=5.5: continue
                direction=step/gap
                if direction@directions[ids[last]]<.15 or direction@directions[ids[j]]<.15: continue
                before=p[last]-p[seq[-2]] if len(seq)>1 else np.array([1.,0.]); before/=np.linalg.norm(before)
                turn=np.arccos(np.clip(before@direction,-1,1))
                if turn>np.deg2rad(65): continue
                continuity=min(1,project(p[j],previous)[0][0]) if previous is not None and len(previous)>1 else 0
                value=score+gap-1.5*turn**2-.25*abs(lengths[ids[j]]-4)-.5*continuity
                expanded.append((seq+[int(j)],value))
        all_routes.extend(beam)
        if not expanded: break
        beam=sorted(expanded,key=lambda x:-x[1])[:40]
    if not all_routes: return None,'no seed'
    best=sorted(all_routes,key=lambda x:-x[1])[0][0]; raw=p[best]
    if len(raw)<2 or np.sum(np.linalg.norm(np.diff(raw,axis=0),axis=1))<3: return None,'short'
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(raw,axis=0),axis=1))]
    if len(raw)>=3:
        candidate=PchipInterpolator(arc,raw)(np.unique(np.r_[np.arange(0,arc[-1],.18),arc[-1]]))
        if np.max(project(candidate,raw)[0])<=.3: return candidate,'valid'
    return raw,'valid'


def lap_probe(perfect=False):
    t=make_track(); pose=t['start'].copy(); estimate=pose.copy(); speed=steer=0.; rng=np.random.default_rng(2686)
    landmarks=[]; votes=[]; variances=[]; hits=[]; lasts=[]
    plan=None; planpose=pose.copy(); previous=None; valid=0; attempts=0; dist=0; ctes=[]; progress=0.; failure_reasons={}
    for tick in range(7500):
        now=tick*.02
        if tick%5==0:
            pts=local(t['cones'],pose); rr=np.linalg.norm(pts,axis=1); aa=np.arctan2(pts[:,1],pts[:,0]); ids=np.flatnonzero((rr<=15)&(np.abs(aa)<=np.pi/3))
            if not perfect: ids=ids[rng.random(len(ids))>=.03]
            sig=np.zeros(len(ids)) if perfect else .06+.006*rr[ids]
            measured=pts[ids]+rng.normal(size=(len(ids),2))*sig[:,None]; classes=t['colours'][ids].copy()
            if not perfect:
                flip=rng.random(len(ids))>.99; classes[flip]=3-classes[flip]
            measured=world(measured,estimate); used=set()
            for xy,colour,unc in zip(measured,classes,sig):
                dd=np.linalg.norm(np.array(landmarks)-xy,axis=1) if landmarks else np.array([])
                for j in used: dd[j]=np.inf
                j=int(np.argmin(dd)) if len(dd) else -1; variance=max(.0025,unc**2)
                if len(dd) and dd[j]<.9:
                    gain=variances[j]/(variances[j]+variance); landmarks[j]+=gain*(xy-landmarks[j]); variances[j]=max(.0004,(1-gain)*variances[j]+.0001)
                    votes[j]=np.clip(votes[j]+3-2*colour,-10,10); hits[j]+=1; lasts[j]=now; used.add(j)
                else:
                    landmarks.append(xy.copy()); votes.append(3-2*colour); variances.append(variance); hits.append(1); lasts.append(now); used.add(len(landmarks)-1)
            keep=[i for i in range(len(landmarks)) if now-lasts[i]<=15 and np.linalg.norm(landmarks[i]-estimate[:2])<35]
            landmarks=[landmarks[i] for i in keep]; votes=[votes[i] for i in keep]; variances=[variances[i] for i in keep]; hits=[hits[i] for i in keep]; lasts=[lasts[i] for i in keep]
            pts=local(np.array(landmarks),estimate) if landmarks else np.empty((0,2)); col=np.where(np.array(votes)<0,2,1)
            keep=(pts[:,0]>-3)&(np.linalg.norm(pts,axis=1)<32)
            prev=local(previous,estimate) if previous is not None else None
            new,status=planner(pts[keep],col[keep],prev); attempts+=1
            failure_reasons[status]=failure_reasons.get(status,0)+1
            if new is not None:
                plan=world(new,estimate); previous=plan; valid+=1
            else: plan=None
        accel=-5; requested=0
        if plan is not None:
            distance,station=project(estimate[:2],plan); station=station[0]; distance=distance[0]
            arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(plan,axis=0),axis=1))]; remaining=arc[-1]-station
            if remaining>=.7 and distance<=3:
                look=3.8+.2*speed; targetS=min(arc[-1],station+look); target=np.array([np.interp(targetS,arc,plan[:,i]) for i in range(2)])
                target=local(target,estimate); kappa=2*target[1]/max(target@target,.1)
                if target[0]>.1:
                    requested=np.clip(np.arctan(1.6*kappa),-np.deg2rad(32),np.deg2rad(32)); curvature=abs(kappa)
                    d=np.diff(plan,axis=0); angles=np.unwrap(np.arctan2(d[:,1],d[:,0])); ds=(np.linalg.norm(d[:-1],axis=1)+np.linalg.norm(d[1:],axis=1))/2
                    ahead=(arc[1:-1]>station)&(arc[1:-1]<station+2*look); kk=np.abs(np.diff(angles))/np.maximum(ds,.1)
                    if np.any(ahead): curvature=max(curvature,np.max(kk[ahead]))
                    desired=min(4,np.sqrt(2.5/max(curvature,.001)),np.sqrt(10*max(0,remaining-1))); accel=np.clip(2*(desired-speed),-5,2)
        steer+=np.clip(requested-steer,-np.deg2rad(100)*.02,np.deg2rad(100)*.02)
        next_speed=max(0,speed+accel*.02); mean=.5*(speed+next_speed); rate=mean/1.6*np.tan(steer)
        pose[:2]+=mean*np.array([np.cos(pose[2]+.01*rate),np.sin(pose[2]+.01*rate)])*.02; pose[2]=(pose[2]+rate*.02+np.pi)%(2*np.pi)-np.pi
        speed=next_speed; estimate=pose.copy(); dist+=mean*.02
        dd,station=project(pose[:2],t['ref']); station=station[0]; progress+=(station-progress%t['s'][-1]+t['s'][-1]/2)%t['s'][-1]-t['s'][-1]/2; ctes.append(float(dd[0]))
        if progress>=t['s'][-1]: break
    return dict(perfect=perfect,completed=progress>=t['s'][-1],elapsed=(tick+1)*.02,progress=progress,track_length=float(t['s'][-1]),distance=dist,mean_cte=float(np.mean(ctes)),max_cte=float(np.max(ctes)),valid_fraction=valid/attempts,status_counts=failure_reasons)


if __name__=='__main__':
    tracks={}
    for kind in ['Oval','Figure eight','Technical','High speed','Random','Hairpin']:
        tr=make_track(kind); tracks[kind]=dict(length=float(tr['s'][-1]),boundary_errors=validate(tr))
        print(kind,tracks[kind],flush=True)
    results={'notice':'Independent Python design probe, NOT MATLAB execution. RNG and some guard implementation differ.','tracks':tracks,'laps':[lap_probe(True),lap_probe(False)]}
    output=Path(__file__).resolve().parent/'independent_probe_results.json'; output.write_text(json.dumps(results,indent=2,default=lambda x:x.item()))
    print(json.dumps(results,indent=2,default=lambda x:x.item()))
