import json, math
from pathlib import Path
import cv2,numpy as np
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'models'/'camera_v4'))
from lane_control_r5 import LaneController

cfg=json.loads(Path(__file__).with_name('reference_ground.json').read_text(encoding='utf-8-sig'))
cfg.pop('camera_intrinsics', None)

def trial(mirror, variant):
    controller=LaneController(cfg,.12,variant=variant)
    view=controller.view
    segments=[(.57,0),(.43*math.pi/2,mirror/.43),(.22,0),(.43*math.pi/2,mirror/.43),(.72,0)]
    center=[]; headings=[]; dist=[]
    x=y=heading=travel=0.
    for length, k in segments:
        n=math.ceil(length/.008); ds=length/n
        for i in range(n):
            x+=ds*math.sin(heading+k*ds/2); y+=ds*math.cos(heading+k*ds/2)
            heading+=k*ds;travel+=ds
            center.append([x,y]);headings.append(heading);dist.append(travel)
    center=np.asarray(center); headings=np.asarray(headings)
    normals=np.stack((np.cos(headings),-np.sin(headings)),axis=1)
    rails=[center+side*normals for side in [-.30,.30]]
    x=y=angle=0
    failures=0; worst=0.; turn_count=0
    uv_from_grid=np.diag([640.,480.,1.]) @ np.linalg.inv(view.warp)
    for i in range(175):
        grid=np.zeros(view.SIZE[::-1],np.uint8)
        for rail in rails:
            delta=rail-[x,y]
            local_x=delta[:,0]*math.cos(angle)-delta[:,1]*math.sin(angle)
            local_y=delta[:,0]*math.sin(angle)+delta[:,1]*math.cos(angle)
            points=np.stack((view.ORIGIN[0]+local_x*view.SCALE,view.ORIGIN[1]-local_y*view.SCALE),axis=1)
            cv2.polylines(grid,[np.rint(points).astype('int32')],False,1,2)
        mask=cv2.warpPerspective(grid,uv_from_grid,(640,480),flags=cv2.INTER_NEAREST)
        frame=np.zeros((480,640,3),np.uint8);frame[mask!=0]=(20,55,230)
        result=controller.step(frame,mask,mask,[] if i%2==0 else None,.2*i)
        if result.speed == 0.:
            failures+=1
            if failures>=4:
                break
        ds=.2*result.speed
        da=ds*math.tan(result.steering)/view.wheelbase
        x+=ds*math.sin(angle+da/2); y+=ds*math.cos(angle+da/2); angle+=da
        errors=np.linalg.norm(center-[x,y],axis=1); nearest=int(np.argmin(errors))
        worst=max(worst,float(errors[nearest]))
        turn_count+=abs(result.steering)>.15
        if dist[nearest] >= 2.45:
            print(variant,'U',mirror,'finished',i+1,'worst offset',round(worst,3),'turn steps',turn_count,'stops',failures)
            return failures == 0 and worst < .20
    print(variant,'U',mirror,'stopped after',round(dist[nearest],3),'of 2.45 m; reason',result.status,'worst center error',round(worst,3),'turn steps',turn_count)
    return False


if __name__ == '__main__':
    results = [trial(mirror, variant) for variant in ("r5",) for mirror in (-1, 1)]
    if not all(results):
        raise SystemExit('U trial failed')
