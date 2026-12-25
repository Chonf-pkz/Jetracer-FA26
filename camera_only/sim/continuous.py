"""Map-assisted junction navigation with RGB arrows and fitted feedback gains."""
import math
import cv2
import numpy as np

from runtime.jet5_policy import Driver, arrow


def episode(world, odom, trial, weights, gains, full=False, writer=None):
    world.spawn(trial)
    driver = Driver(odom,weights,trial.track,len(world.centers))
    while world.reason=='running':
        rgb = world.image() if full or writer is not None else None
        gray = (cv2.cvtColor(rgb[110::2,2::2],cv2.COLOR_RGB2GRAY) if rgb is not None
                else odom.floor(world.xy,world.yaw))
        odom.correct(gray,gains[2])
        if driver.needs_image():
            if rgb is None:
                rgb = world.image()
            view = rgb
        else:
            view = None
        steer,gas,stage = driver.control(view,gains)
        if writer is not None:
            writer(world,rgb,steer,gas,stage,driver)
        if driver.stalled:
            world.reason = 'unreadable'
            break
        world.step(steer,gas)
        odom.advance(steer,gas)
        if world.rear_blocked:
            world.reason = 'blocked'
    read = [entry['label'] for entry in driver.readings]
    wrong = int(sum(k!=v for k,v in zip(read,world.labels)))
    success = world.reason=='completed' and read==world.labels
    clean = success and world.contacts==0 and not world.collisions
    score = (10*world.crossed+8*success+6*clean-6*min(world.contacts,3)
             -12*world.collisions-10*wrong-16*world.peak
             -180*world.err/max(1,world.steps)-.03*world.t-2*world.reverse_m)
    return dict(seed=trial.seed,track=trial.track,effect=trial.effect,clean=bool(clean),
                completed=bool(success),reason=world.reason,expected=world.labels,read=read,
                wrong=wrong,crossed=world.crossed,contacts=world.contacts,collisions=world.collisions,
                peak_m=round(world.peak,4),seconds=round(world.t,2),reverse_m=round(float(world.reverse_m),3),
                score=round(score,4),readings=driver.readings,steps=world.steps,
                skew_deg=math.degrees(world.bias),loss=world.grip_loss,slide_deg=math.degrees(world.slide),
                glare=world.strength)
