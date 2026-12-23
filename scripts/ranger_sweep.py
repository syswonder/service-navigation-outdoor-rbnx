"""Deterministic planar sensitivity study, not Nav2 or a braking certification."""
import itertools
from outdoor_nav.core.guidance import RouteGuidance
import numpy as np


def evaluate(cases, seeds):
    # Same noise per seed for every candidate. 10 Hz, delayed first-order yaw.
    params = np.repeat(cases, seeds, axis=0)
    band, horizon, spacing, margin, speed = params.T
    rng = np.random.default_rng(1218)
    def noise(sigma):
        return np.tile(rng.normal(0, sigma, seeds), len(cases))
    x = np.zeros(len(speed))
    y = noise(.05)
    yaw = noise(.04)
    rate = prev = older = tv = rms = count = 0.
    gap = np.inf
    # A circular obstacle (radius .35) covers the station at 12 m.
    # Model a smooth bypass starting once a whole leg reaches that station.
    seen = np.zeros_like(x, dtype=bool)
    start = x.copy()
    bias = noise(.055)
    v = 0.
    for i in range(810):
        if i % 15 == 0:
            bias = noise(.055)
        visible = np.floor((x+horizon)/spacing)*spacing
        detect = (visible >= 12) & (12-x <= np.minimum(horizon,8))
        start = np.where(~seen & detect, x, start)
        seen |= detect
        u = x + 1.5
        phase = np.clip((u-12)/np.minimum(6,12-start), -1, 1)
        target = seen*(.6+.35+margin)*.5*(1+np.cos(np.pi*phase))
        w = np.clip(1.3*(np.arctan2(target-y-bias,1.5)-yaw-noise(.007)), -.4,.4)
        w = np.where((np.abs(w)<band)&(x<5.65)&(v>=.8*speed),0.,w)
        w = prev + np.clip(w-prev,-.06,.06)
        rate += .1/.2*(.954*(.6*prev+.4*older)-rate)
        v = np.minimum(speed,v+.03)
        yaw += rate*.1
        x += v*np.cos(yaw)*.1
        y += v*np.sin(yaw)*.1
        gap = np.minimum(gap, np.hypot(12-x,y)-.95)
        rms += (x<6)*y**2
        count += x<6
        tv += (x<6)*np.abs(w-prev)
        older, prev = prev, w
    for p,g,r,j in zip(cases,*[z.reshape(-1,seeds) for z in (gap,np.sqrt(rms/count),tv)]):
        print(*p, *np.round([g.min(),r.mean(),j.mean(),p[-1]**2/.6],4))


def window_sweep():
    # Exercise actual waypoint selection across every 10 cm phase of a straight.
    for h, step in itertools.product([4,6,8],[2,3,4]):
        g = RouteGuidance([], dict(x=0.,y=0.), dict(x=48.,y=0.),
                          segmented=True, horizon=h, spacing=step)
        far = []
        for x in np.arange(0,24,.1):
            window = g.window(dict(x=x, y=0.), sparse=True)
            far.append(g.points[window[-1]]["x"]-x)
        print("window", h, step, round(min(far),2), round(np.mean(far),2))


if __name__ == '__main__':
    window_sweep()
    print('band horizon spacing margin speed min_gap straight_rms turn_variation brake')
    evaluate(list(itertools.product([0,.02,.04,.06,.08,.10,.12,.15,.18],[8],[2],[.45],[.4])),32)
    evaluate(list(itertools.product([.06],[4,6,8],[2,3,4],[.1,.25,.35,.45],[.4])),32)
    evaluate(list(itertools.product([.06],[8],[2],[.45],[.3,.35,.4,.45,.5,.6])),64)
