"""Camera-based pose corrections against a known printed road map."""
import math

import cv2
import numpy as np


class Registration:
    def __init__(self, world, paint=None):
        self.sc = world.sc
        self.camera_only = paint is not None
        self.matched = False
        # Signed distance to the white paint, in meters.
        white = ((world.layout.texture[:,:,0]>224) if paint is None else (paint>0)).astype(np.uint8)
        d = (cv2.distanceTransform(white,cv2.DIST_L2,3)-
             cv2.distanceTransform(1-white,cv2.DIST_L2,3))/self.sc
        self.field = cv2.merge([d,cv2.Sobel(d,-1,1,0,scale=self.sc/8),
                                  cv2.Sobel(d,-1,0,1,scale=self.sc/8)])
        # Fixed, calibrated pinhole camera. Pixel centers in the lower crop.
        cfg = world.cam
        u,v = np.meshgrid(np.arange(2,320,2),np.arange(110,180,2))
        pitch = math.radians(cfg['pitch_down_deg'])
        focal = 160/math.tan(math.radians(cfg['horizontal_fov_deg']/2))
        roll = math.radians(cfg.get('roll_deg', 0))
        yaw = math.radians(cfg.get('yaw_right_deg', 0))
        a,b = (u-159.5)/focal,(v-89.5)/focal
        lateral = math.cos(roll)*a-math.sin(roll)*b
        z = math.sin(roll)*a+math.cos(roll)*b
        down = math.sin(pitch)+z*math.cos(pitch)
        length = cfg['height_m']/np.maximum(down, .01)
        f = length*(math.cos(pitch)-z*math.sin(pitch))
        r = length*lateral
        self.forward = (cfg['forward_m']+math.cos(yaw)*f-math.sin(yaw)*r).astype(np.float32)
        self.right = (cfg.get('right_m',0)+math.sin(yaw)*f+math.cos(yaw)*r).astype(np.float32)
        self.usable = (down>.04) & (self.forward<2.3)
        self.gray = None
        # Local search in longitudinal/lateral/heading error. Use packed
        # 2D edge coordinates to avoid rendering a new image per pose.
        self.candidates = np.array([(i,j,k) for i in (0,-1,1)
                                    for j in (0,-1,1) for k in (0,-1,1)],np.float32)
        self.cost = np.minimum(np.abs(d),.045).astype(np.float32)
        self.world = world

    def start(self):
        self.xy = self.world.start.copy()
        self.yaw = self.world.start_yaw
        self.speed = self.angle = self.delayed = 0.
        self.matched = False
        if self.camera_only:
            return
        if self.gray is None:
            self.gray = cv2.cvtColor(self.world.texture,cv2.COLOR_RGB2GRAY)
        sun = self.world.sun
        y,x = np.ogrid[110:180:2,2:320:2]
        alpha = self.world.strength*np.exp(-((x/320-sun[0])/.205)**2-((y/180-sun[1])/.175)**2)
        self.factor = ((1-alpha)*self.world.gain).astype(np.float32)
        self.add = (alpha*255).astype(np.float32)

    def floor(self, xy, yaw):
        # Fast training renderer: same ground rays, no overhead meshes.
        c,s = math.cos(yaw),math.sin(yaw)
        x = (float(xy[0])+c*self.forward-s*self.right)*self.sc-.5
        y = (float(xy[1])+s*self.forward+c*self.right)*self.sc-.5
        image = cv2.remap(self.gray,x,y,cv2.INTER_LINEAR,borderValue=147)
        return image*self.factor+self.add

    def correct(self, gray, gain):
        self.matched = False
        # Match local intensity edges to the nearest paint contours. Outliers
        # from sign housings and glare are discarded by a robust residual gate.
        white = (gray>207).astype(np.uint8)
        edges = cv2.morphologyEx(white,cv2.MORPH_GRADIENT,np.ones((3,3),np.uint8))
        contrast = cv2.morphologyEx(gray,cv2.MORPH_GRADIENT,np.ones((3,3),np.uint8))
        a,b = np.nonzero(edges & (contrast>36) & self.usable)
        if len(a)<18:
            return
        stride = max(1,len(a)//152)
        a,b = a[::stride],b[::stride]
        f,r = self.forward[a,b],self.right[a,b]
        c,s = math.cos(self.yaw),math.sin(self.yaw)
        dx,dy = c*f-s*r,s*f+c*r
        # A change to yaw shifts distant edges more strongly than nearby
        # edges. Include rotations around the center of the visible patch.
        p,q,t = self.candidates.T
        x0 = (dx+float(self.xy[0]))*self.sc-.5
        y0 = (dy+float(self.xy[1]))*self.sc-.5
        a1,b1,c1 = .014*p,.013*q,.027*t
        tx = (a1*c-b1*s)[:,None]-c1[:,None]*dy
        ty = (a1*s+b1*c)[:,None]+c1[:,None]*dx
        residual = cv2.remap(self.cost,x0+tx*self.sc,y0+ty*self.sc,
                             cv2.INTER_LINEAR,borderValue=.045)
        loss = np.mean(residual,axis=1)+.00042*(p*p+q*q+t*t)
        best = np.argmin(loss)
        if best:
            self.xy += gain*np.array([a1[best]*c-b1[best]*s,a1[best]*s+b1[best]*c])
            self.yaw += gain*float(c1[best])
            c,s = math.cos(self.yaw),math.sin(self.yaw)
            dx,dy = c*f-s*r,s*f+c*r
        x = np.rint((dx+float(self.xy[0]))*self.sc-.5).astype(int)
        y = np.rint((dy+float(self.xy[1]))*self.sc-.5).astype(int)
        good = (x>=0)&(y>=0)&(x<self.field.shape[1])&(y<self.field.shape[0])
        d,gx,gy = self.field[y[good],x[good]].T
        valid = (abs(d)<.023) & (gx*gx+gy*gy>.4)
        if valid.sum()<14:
            return
        self.matched = True
        J = np.stack((gx,gy,gy*dx[good]-gx*dy[good]),1)[valid]
        H = J.T@J
        H.flat[::4] += (4.,4.,1.8)
        correction = np.linalg.solve(H,J.T@d[valid])
        self.xy -= gain*np.clip(correction[:2],-.015,.015)
        self.yaw -= gain*max(-.04,min(.04,float(correction[2])))

    def advance(self,steer,gas):
        # Integrate commanded motion only, without access to the injected errors.
        for _ in range(4):
            self.angle += (self.delayed*.4048918-self.angle)*.221199
            self.speed += (.45*gas-self.speed)*.153518
            ds = self.speed*.025
            angle = ds*math.tan(self.angle)/.18
            self.xy[0] += ds*math.cos(self.yaw+angle/2)
            self.xy[1] += ds*math.sin(self.yaw+angle/2)
            self.yaw += angle
        self.delayed = steer
