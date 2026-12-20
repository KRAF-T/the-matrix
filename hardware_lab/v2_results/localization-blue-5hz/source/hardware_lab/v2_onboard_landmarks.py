"""Conservative experimental camera-to-map position fix; no simulator truth."""
from collections import deque
import math
import statistics
from autonomy.field import QUARRIES


class OnboardQuarryFix:
    """Use only one unambiguous nominal quarry; evidence must span three frames.

    Quarry locations are static priors, not identities: exclusion and innovation
    gates reduce but cannot eliminate a false association after stones move.
    """
    def __init__(self, gate_m=.05, spread_m=.02, sigma_m=.06, period_s=.8):
        self.gate_m=gate_m;self.spread_m=spread_m;self.sigma_m=sigma_m;self.period_s=period_s
        self.samples=deque(maxlen=3);self.last_fix=-1e9

    def observe(self,t,pose,observations,excluded=frozenset()):
        candidates={}
        for obs in observations:
            if not all(math.isfinite(float(v)) for v in obs.center[:2]): continue
            sx,sy=float(obs.center[0]),float(obs.center[1]); wx,wy=pose.compose(sx,sy)
            matches=[q for q in QUARRIES if q.name not in excluded and math.hypot(wx-q.center[0],wy-q.center[1])<=self.gate_m]
            if len(matches)!=1:continue
            q=matches[0];c,s=math.cos(pose.yaw),math.sin(pose.yaw)
            rx=q.center[0]-(c*sx-s*sy);ry=q.center[1]-(s*sx+c*sy)
            candidates.setdefault(q.name,[]).append((rx,ry))
        if len(candidates)!=1:
            self.samples.clear();return None
        name,values=next(iter(candidates.items()))
        sample=(name,t,statistics.median(v[0] for v in values),statistics.median(v[1] for v in values))
        if self.samples and (self.samples[-1][0]!=name or t<=self.samples[-1][1] or t-self.samples[0][1]>.5):
            self.samples.clear()
        self.samples.append(sample)
        if len(self.samples)<3 or t-self.last_fix<self.period_s:return None
        xs=[v[2] for v in self.samples];ys=[v[3] for v in self.samples]
        if math.hypot(max(xs)-min(xs),max(ys)-min(ys))>self.spread_m:
            self.samples.clear();return None
        self.last_fix=t;self.samples.clear()
        return {'x':statistics.median(xs),'y':statistics.median(ys),'yaw':pose.yaw,
                'sigma_xy':self.sigma_m,'sigma_yaw':1000.,'quarry':name}
