"""Geometric target association and measured-frame Kalman smoothing. No motion."""
import threading,time
from collections import deque
import cv2
import numpy as np
from visual_reference import depth_at


def appearance(color,polygon):
    mask=np.zeros(color.shape[:2],np.uint8)
    cv2.fillConvexPoly(mask,np.asarray(polygon,np.int32),255)
    mask=cv2.erode(mask,np.ones((7,7),np.uint8))
    return np.asarray(cv2.mean(cv2.cvtColor(color,cv2.COLOR_BGR2LAB),mask)[:3])


def target_depth(depth,polygon,units):
    filled=np.zeros(depth.shape[:2],np.uint8)
    cv2.fillConvexPoly(filled,np.asarray(polygon,np.int32),255)
    interior=cv2.erode(filled,np.ones((5,5),np.uint8))
    values=depth[(interior>0)&(depth>0)].astype(float)
    values=values[np.isfinite(values)]
    count=int(values.size);total=int(np.count_nonzero(interior))
    quality=dict(valid_pixels=count,interior_pixels=total,valid_fraction=count/max(total,1),method='polygon_interior_median')
    if count>=8 and count/max(total,1)>=.08:
        return float(np.median(values))*units,quality
    # Silver or very close buttons lose depth inside; fall back to the surrounding wall ring.
    k=max(3,int(round(np.sqrt(max(int(np.count_nonzero(filled)),1)/np.pi)*.9)))
    outer=cv2.dilate(filled,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*k+1,2*k+1)))
    ring=(outer>0)&(interior==0)
    rv=depth[ring&(depth>0)].astype(float);rv=rv[np.isfinite(rv)]
    rtotal=int(np.count_nonzero(ring))
    quality.update(ring_pixels=rtotal,ring_valid=int(rv.size),ring_fraction=float(rv.size)/max(rtotal,1))
    if rv.size>=10 and rv.size/max(rtotal,1)>=.05:
        quality['method']='polygon_ring_fallback'
        return float(np.median(rv))*units,quality
    return None,quality


class CenterFilter:
    def __init__(self):self.x=None;self.P=np.eye(4)*10
    def update(self,point,dt):
        z=np.asarray(point,float)
        if self.x is None:self.x=np.r_[z,0.,0.];return z.copy()
        dt=float(np.clip(dt,.01,.5));F=np.eye(4);F[0,2]=F[1,3]=dt
        G=np.array([[dt*dt/2,0],[0,dt*dt/2],[dt,0],[0,dt]])
        self.x=F@self.x;self.P=F@self.P@F.T+G@G.T*900
        H=np.eye(2,4);R=np.eye(2)*1.5
        K=np.linalg.solve(H@self.P@H.T+R,H@self.P).T
        innovation=z-H@self.x
        # Follow real movement without preserving a long smoothing lag.
        if np.linalg.norm(innovation)>12:self.x=np.r_[z,0.,0.];self.P=np.eye(4)*10;return z.copy()
        self.x+=K@innovation;I=np.eye(4)-K@H
        self.P=I@self.P@I.T+K@R@K.T
        return self.x[:2].copy()


class StabilityWindow:
    """Raw observations determine visual steadiness, never filtered predictions."""
    def __init__(self):self.samples=deque();self.locked=False
    def reset(self):self.samples.clear();self.locked=False
    def update(self,now,point,depth):
        has=depth is not None and np.isfinite(depth)
        # A single specular depth hole must not erase the steadiness history; keep the sample
        # without depth and let the 0.65s ageing below drop it if the outage persists.
        self.samples.append((now,np.asarray(point,float),float(depth) if has else None))
        while self.samples and now-self.samples[0][0]>.65:self.samples.popleft()
        times=np.asarray([v[0] for v in self.samples]);points=np.asarray([v[1] for v in self.samples])
        valid=np.asarray([v[2] for v in self.samples if v[2] is not None],float)
        span=float(times[-1]-times[0]);t=times-times.mean();den=float(t@t)
        speed=float(np.linalg.norm(t@(points-points.mean(axis=0))/den)) if den>1e-9 else 0.
        jitter=float(np.max(np.linalg.norm(points-np.median(points,axis=0),axis=1)))
        # 10-90 percentile range resists single-frame depth outliers on metallic buttons.
        depth_span=float((np.percentile(valid,90)-np.percentile(valid,10))*1000) if valid.size>=3 else None
        enough=len(times)>=5 and span>=.4
        # A slightly wider hold threshold avoids rapid lock/unlock at the boundary.
        limit=(3.5,8.,12.) if self.locked else (2.5,5.,8.)
        reason='warming_up' if not enough else 'center_jitter' if jitter>limit[0] else 'target_moving' if speed>limit[1] else 'depth_unavailable' if depth_span is None else 'depth_changing' if depth_span>limit[2] else 'visually_stationary'
        self.locked=reason=='visually_stationary'
        return dict(stable=self.locked,lock_reason=reason,jitter_px=round(jitter,2),speed_px_s=round(speed,2),depth_span_mm=None if depth_span is None else round(depth_span,2),window_s=round(span,3))


class WallTracker:
    def __init__(self):
        self.lock=threading.Lock();self.seq=None;self.reference_key=None
        self.filter=CenterFilter();self.last=None;self.last_time=0;self.hits=0;self.cache=None
        self.misses=0;self.steadiness=StabilityWindow();self.last_detection_time=None

    @staticmethod
    def reference_id(reference):
        return None if reference is None else (reference.get('image_sha256'),tuple(reference['target']['center']))

    def search_region(self,shape,reference=None):
        anchor=self.last if self.reference_id(reference)==self.reference_key and self.last_detection_time is not None and 0<=self.last_time-self.last_detection_time<2.0 else None
        if anchor is None and reference is not None:anchor=reference['target']
        if anchor is None or self.misses>=6:return None
        h,w=shape[:2];cx,cy=anchor['center'];margin=max(40.,np.sqrt(anchor['area_px'])*(1.1+.65*(self.misses//2)))
        x0=max(0,int(cx-margin));y0=max(0,int(cy-margin));x1=min(w,int(cx+margin)+1);y1=min(h,int(cy+margin)+1)
        return [x0,y0,x1-x0,y1-y0]

    def select_candidate(self,candidates,reference=None,reference_color=None,color=None):
        recent=self.last is not None and self.last_detection_time is not None and 0<=self.last_time-self.last_detection_time<2.0
        anchor=self.last if recent and self.reference_id(reference)==self.reference_key else None
        motion=getattr(self,'motion_anchor',None)
        if motion is not None:anchor=motion;recent=True
        if anchor is None and reference is not None:anchor=reference['target']
        scored=[];diagnostics=[]
        for c in candidates:
            score=0.;detail=dict(center=c['center'],area_px=c['area_px'],rejected_by=[])
            diagnostics.append(detail)
            if anchor is not None:
                delta=float(np.linalg.norm(np.asarray(c['center'])-anchor['center']))
                radius=max(30.,np.sqrt(anchor['area_px'])*((1.5 if self.last is None else .8)+min(self.misses,6)*.35))
                ratio=c['area_px']/anchor['area_px']
                pos_scale=1.0;gate_scale=True
                # Reacquisition against a saved reference must account for perspective scale.
                # Recent-frame association keeps the original strict scale gate.
                if not recent and reference is not None and getattr(self,'current_depth',None) is not None:
                    z,quality=target_depth(self.current_depth,c['polygon'],self.current_depth_units)
                    rz=reference.get('depth_m')
                    detail['depth_quality']=quality
                    if z is not None and rz:
                        z=float(z);rz=float(rz)
                        if not .08<z<1.8:
                            detail['rejected_by'].append('reacquire_depth_invalid');continue
                        ratio*=z*z/(rz*rz)
                        detail['depth_normalized_area_ratio']=float(ratio)
                        # Ego-motion moves the button away from its saved pixel during reacquisition,
                        # so widen vs. the stale reference; depth-normalized scale still guards identity.
                        pos_scale=max(2.2,float(np.clip(rz/z,1.0,3.0)))
                        detail['reacquire_position_scale']=pos_scale
                    else:
                        # Depth missing on a metallic button must not drop the target.
                        detail['depth_unavailable']=True
                        gate_scale=False;pos_scale=2.2
                # The base radius already grows with misses; cap the total reacquire gate so a
                # distant candidate cannot be accepted just because tracking has been lost a while.
                gate=min(radius*pos_scale,6.0*np.sqrt(max(1.0,float(anchor['area_px']))))
                detail.update(delta_px=delta,radius_px=float(radius),gate_px=float(gate),area_ratio=float(ratio),position_gate_scale=pos_scale)
                if delta>gate:detail['rejected_by'].append('position_gate')
                if gate_scale and not .55<ratio<1.8:detail['rejected_by'].append('scale_gate')
                if detail['rejected_by']:continue
                score+=delta/gate+abs(np.log(max(1e-3,ratio)))
            if reference is not None and reference_color is not None:
                difference=np.linalg.norm(appearance(color,c['polygon'])-appearance(reference_color,reference['target']['polygon']))
                detail['appearance_distance']=float(difference)
                if difference>45:detail['rejected_by'].append('appearance_gate');continue
                score+=difference/45
            scored.append((score,c))
        scored.sort(key=lambda v:v[0]);chosen=None
        if len(scored)==1 or (len(scored)>1 and scored[1][0]-scored[0][0]>.35):chosen=scored[0][1]
        self.association_diagnostics=diagnostics
        return chosen

    def process(self,color,depth,camera,sequence,candidates,reference=None,reference_color=None,now=None,search_roi=None,search_mode=None):
        with self.lock:
            key=self.reference_id(reference)
            if key!=self.reference_key:
                self.reference_key=key;self.last=None;self.filter=CenterFilter();self.hits=0;self.seq=None
                self.misses=0;self.steadiness.reset();self.last_detection_time=None
            if self.seq is not None and sequence<=self.seq and self.cache is not None:return self.cache
            now=time.monotonic() if now is None else float(now);gap=now-self.last_time
            self.last_time=now
            if gap>1:self.hits=0;self.filter=CenterFilter();self.steadiness.reset()
            self.current_depth=depth;self.current_depth_units=camera['depth_units_m']
            chosen=self.select_candidate(candidates,reference,reference_color,color)
            out=color.copy();distance=None;filtered=None;depth_quality=None
            metrics=dict(stable=False,lock_reason='target_lost',jitter_px=None,speed_px_s=None,depth_span_mm=None,window_s=0.)
            if chosen is None:
                self.hits=0;self.misses+=1;self.steadiness.locked=False
                if self.last_detection_time is None or now-self.last_detection_time>.22 or self.misses>=2:
                    self.filter=CenterFilter();self.steadiness.reset()
            else:
                if self.last_detection_time is not None and now-self.last_detection_time>.22:self.steadiness.reset();self.filter=CenterFilter()
                filtered=self.filter.update(chosen['center'],gap);self.hits+=1;self.last=chosen;self.misses=0
                distance,depth_quality=target_depth(depth,chosen['polygon'],camera['depth_units_m'])
                self.last_detection_time=now
                metrics=self.steadiness.update(now,chosen['center'],distance)
                if metrics['stable'] and self.hits<2:
                    metrics['stable']=False;metrics['lock_reason']='reconfirming';self.steadiness.locked=False
                cv2.polylines(out,[np.asarray(chosen['polygon'],np.int32)],True,(0,255,0) if metrics['stable'] else (0,200,255),2)
                cv2.drawMarker(out,tuple(np.rint(filtered).astype(int)),(0,0,255),cv2.MARKER_CROSS,18,2)
            stable=metrics['stable']
            text=('VISUAL LOCK' if stable else 'TRACKING / SETTLING' if chosen else 'TARGET LOST')+'  frame '+str(sequence)
            if search_roi is not None:
                x,y,w,h=search_roi;cv2.rectangle(out,(x,y),(x+w-1,y+h-1),(180,120,60),1)
            cv2.putText(out,'WALL V02  '+text,(12,28),cv2.FONT_HERSHEY_SIMPLEX,.48,(0,255,0) if stable else (0,180,255),1)
            self.seq=sequence;self.last_time=now
            ok,jpg=cv2.imencode('.jpg',out,[cv2.IMWRITE_JPEG_QUALITY,65])
            if not ok:raise ValueError('图像编码失败')
            self.cache=dict(detected=chosen is not None,sequence=sequence,depth_m=distance,depth_quality=depth_quality,
                center_filtered=None if filtered is None else filtered.tolist(),target=chosen,
                reference_saved=reference is not None,robot_control=False,contact_verified=False,jpeg=jpg.tobytes(),
                status='stable' if stable else 'settling' if chosen else 'lost',candidates=len(candidates),updated_at=now,
                version='wall_vision_continuous_01',association_diagnostics=getattr(self,'association_diagnostics',[]),search_roi=search_roi,search_mode=search_mode or ('full' if search_roi is None else 'local'),**metrics)
            return self.cache
