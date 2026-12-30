"""Independent still frames with saved B/G masks. Not a closed-loop validation."""
import json, sys, csv, argparse
from pathlib import Path
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'models'/'camera_v4'))
from lane_control_r5 import LaneController

def compare(dirname,tee="stop"):
    data=Path(dirname)
    config=json.loads((data/'camera_ground.json').read_text(encoding='utf-8-sig'))
    for record in (data/'decisions.jsonl').read_text(encoding='utf-8-sig').splitlines():
        r=json.loads(record)
        number=r['frame']
        base=next((p for p in data.glob('*_%06d_*.png'%number) if not p.name.endswith('_mask.png')),None)
        if not base or not base.with_name(base.stem+'_mask.png').exists():
            continue
        img=cv2.imread(str(base))
        m=cv2.imread(str(base.with_name(base.stem+'_mask.png')))
        raw=(m[:,:,0]>127).astype(np.uint8)
        ref=(m[:,:,1]>127).astype(np.uint8)
        row=[number,r['rule'][0] if r['rule'] else '-',r['status'],r['speed']]
        for version in ('clean','r5'):
            ctl=LaneController(config,.12,variant=version,tee=tee)
            if r['rule']:
                for t in (.1,.4):
                    ctl.junction.observe(t,tuple(r['rule']))
            dec=ctl.step(img,raw,ref,None,.41)
            if dec.status=='tee_confirm':
                # Repeat only to test the geometric decision after confirmation.
                dec=ctl.step(img,raw,ref,None,.61)
            row.extend([dec.status,dec.speed,round(dec.steering,4),dec.clearance])
        info=ctl.diagnostics['turn']
        row += [info['far_y_m'],str(info['open_sides']),ctl.diagnostics.get('stop_reason','')]
        yield row

if __name__=='__main__':
    pa=argparse.ArgumentParser(description=__doc__)
    pa.add_argument('folder',type=Path)
    writer=csv.writer(sys.stdout,lineterminator=chr(10))
    writer.writerow('frame rule recorded_status recorded_speed v4 speed4 angle4 clear4 v5 speed5 angle5 clear5 edge_y openings stop5'.split())
    pa.add_argument("--tee",choices=("stop","left","right"),default="stop")
    args=pa.parse_args()
    writer.writerows(compare(args.folder,args.tee))
