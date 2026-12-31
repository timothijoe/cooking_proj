"""Offline event model of a single C+ exchange. Coordinates are mm along wrist back."""
import numpy as np

from cooking.real.wuji_cycle import ease

HALF = 2.5
DT = .005
LIFT = 56  # 280 ms
QUICK_LIFT = 47  # 235 ms, shared by lift and lower
# Per stroke at 200 Hz. Taller strokes keep the existing joint slew cap.
LIFT_TICKS = {3: QUICK_LIFT, 4: QUICK_LIFT, 5: 57}
MOVE = 128  # 640 ms, peak reference speed 7.33 mm/s
REST = 30


def fast_strokes(table):
    """Re-time the original 4 mm path by joint travel, with 25 ms cosine ramps."""
    strokes = []
    for tab, ticks in zip(table, (36, 38), strict=True):
        duration = ticks*DT
        ramp = .025
        t = np.arange(ticks+1)*DT
        u = np.minimum(t, duration-t)
        s = np.where(u < ramp, (u-ramp*np.sin(np.pi*u/ramp)/np.pi)/2, u-ramp/2)
        s /= duration-ramp
        s = np.where(t<=duration/2, s, 1-s)
        pair = []
        for start in (0, 80):
            steps = np.max(abs(np.diff(tab[start:start+21],axis=0)),axis=1)
            # IK may return identical joint targets at a stroke boundary.
            arc = np.r_[0.,np.cumsum(np.maximum(steps,1e-12))]
            if not 0 < steps.sum() or not arc[-1] <= np.deg2rad(27.)*(duration-ramp):
                raise ValueError('4 mm 快档抬落速度校验失败')
            pair.append(start+np.interp(s*arc[-1],arc,np.arange(21)))
        strokes.append(pair)
    return strokes


def ramp_speed(previous, dt, left, confirmed):
    """500 ms nominal trapezoid, braking from remaining receiver travel."""
    vmax = HALF/(.500-.150)
    accel = vmax/.150
    # Reserve half a command interval when discretising the braking curve.
    dv = accel*.005
    return min(vmax if confirmed else 1., previous+accel*min(dt,.01),
               np.sqrt(2*accel*left+dv*dv)-dv)


class Exchange:
    """At C+ with RB held, accept only a fresh rising X edge. No event queue."""
    def __init__(self, table, *, quick=False, lift_mm=3, strokes=None):
        if lift_mm not in LIFT_TICKS or (lift_mm != 3 and not quick):
            raise ValueError('抬指高度与倒手档位不匹配')
        self.lift = LIFT_TICKS[lift_mm] if quick else LIFT
        self.strokes = strokes
        if strokes is not None:
            if lift_mm != 4:
                raise ValueError('提速档仅用于 4 mm')
            self.lift = len(strokes[0][0])-1
            self.lower_start = None
            self.samples = 0
        self.table = table
        self.ready = self.busy = self.cancelled = False
        self.cycles = self.stage = self.tick = self.still = 0
        self.reference = self.phase = 0.
        self.hand = table[0, 0].copy()

    def _fast_step(self, travel, settled, fresh):
        if self.tick <= self.lift:
            self.phase = self.strokes[self.stage][0][self.tick]
            return
        if self.lower_start is None:
            self.phase = max(self.phase, 20+60*np.clip(travel/HALF,0.,1.))
            if self.tick > self.lift+MOVE+200:
                raise RuntimeError('半步未到位，取消落指')
        else:
            j = self.tick-self.lower_start
            self.phase = self.strokes[self.stage][1][min(j,self.lift)]
            if j <= self.lift:
                return
            if j > self.lift+70:
                raise RuntimeError('落指复核未通过')
        # Two planner ticks can share a single 100 Hz observation.
        if not settled or abs(travel-HALF) >= .045:
            self.still = self.samples = 0
            return
        self.still += 1
        self.samples += int(fresh)
        if self.still < 10 or self.samples < 5:
            return
        self.still = self.samples = 0
        if self.lower_start is None:
            self.lower_start = self.tick
            self.phase = 80.
        elif self.stage == 0:
            self.stage, self.tick, self.phase = 1, 0, 0.
            self.lift = len(self.strokes[1][0])-1
            self.lower_start = None
        else:
            self.cycles += 1
            self.busy = False

    def update(self, rb, x, actual, hand_error=0., *, fresh=True):
        if self.cancelled:
            return
        if self.busy and not rb:
            self.cancelled = True
            self.busy = False
            return
        if not self.busy:
            if not (rb and x and self.ready):
                self.ready = rb and not x
                return
            self.busy, self.ready = True, False
            self.stage = self.tick = self.still = 0
            self.phase = 0.
            if self.strokes is not None:
                self.lift = len(self.strokes[0][0])-1
                self.samples, self.lower_start = 0, None
        base = (2*self.cycles+self.stage)*HALF
        self.tick += 1
        i = self.tick
        if self.strokes is not None:
            self._fast_step(actual-base, hand_error<.5, fresh)
        elif i <= self.lift:
            self.phase = 20*i/self.lift
        elif i <= self.lift+MOVE or self.still < 10:
            self.reference = base+HALF*ease((i-self.lift)/MOVE)
            # Follow the observed travel. Keep the airborne group up until settled.
            u = np.clip((actual-base)/HALF, 0., 1.)
            self.phase = max(self.phase, 20+60*u)
            if i >= self.lift+MOVE:
                self.still = self.still+1 if abs(actual-base-HALF)<.045 and hand_error<.5 else 0
                if i > self.lift+MOVE+200:
                    raise RuntimeError('半步未到位，取消落指')
                self.lower_start = i
                self.at_wait = self.phase
        else:
            j = i-self.lower_start
            self.phase = self.at_wait+(80-self.at_wait)*ease(j/12)+20*min(1.,max(0.,(j-12)/self.lift))
            if j >= 12+self.lift+REST:
                if hand_error >= .5 or abs(actual-base-HALF) >= .06:
                    raise RuntimeError('落指复核未通过')
                if self.stage == 1:
                    self.busy = False
                    self.cycles += 1
                else:
                    self.stage = 1
                    self.tick = self.still = 0
                    self.phase = 0.
        k = min(99,int(self.phase))
        a,b = self.table[self.stage,k:k+2]
        self.hand = a+(b-a)*(self.phase-k)
