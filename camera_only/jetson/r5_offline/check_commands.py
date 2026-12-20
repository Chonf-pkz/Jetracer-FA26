"""Counts and command-only estimate from the 092128 CSV. No odometry."""
import math
import argparse
import csv
from collections import Counter

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv')
    p.add_argument('--start',type=int,default=2642)
    p.add_argument('--end',type=int,default=2669)
    p.add_argument('--wheelbase',type=float,default=.18)
    args=p.parse_args()
    with open(args.csv,encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    right=[a for a in rows if a['rule']=='turn_right_only']
    moving=[a for a in right if float(a['speed_cmd'])>0]
    print('rows',len(rows),'right rule',len(right),'moving',len(moving))
    print('right stop reasons',dict(Counter(a['stop_reason'] for a in right if not float(a['speed_cmd']))))
    if moving:
        angles=[float(a['steering_internal_rad']) for a in moving]
        print('max right under rule',max(angles),'rad, +0.15 count',angles.count(.15))
    group=[a for a in rows if args.start<=int(a['frame'])<=args.end]
    if (not group or int(group[0]['frame'])!=args.start or int(group[-1]['frame'])!=args.end
            or args.start>=args.end or args.wheelbase<=0):
        p.error('Check start, end and wheelbase')
    yaw=dist=duration=0.
    for row,nxt in zip(group,group[1:]):
        dt=float(nxt['elapsed_s'])-float(row['elapsed_s'])
        if not 0.<dt<=.55 or int(row['frame'])+1!=int(nxt['frame']) or float(row['age_ms'])>550:
            p.error('Gap or stale frame prevents using the requested interval')
        ds=dt*float(row['speed_cmd'])
        yaw+=ds*math.tan(float(row['steering_internal_rad']))/args.wheelbase
        dist+=ds
        duration+=dt
    print('%d..%d  %s -> %s  %.3fs  %.3fm  %.2fdeg (command estimate only)'%(
          args.start,args.end,group[0]['status'],group[-1]['status'],duration,dist,math.degrees(yaw)))
