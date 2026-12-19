"""Périmètre de l enveloppe convexe du robot simulé (constantes de gripper.gd et sensor_config.json).
Ne représente ni la rentrée des mors de l étude V3, ni les fils et fixations.
Usage : python3 perimeter.py
"""
import math
def hull(pts):
    pts=sorted(set(pts))
    def cross(o,a,b): return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lo=[];up=[]
    for p in pts:
        while len(lo)>=2 and cross(lo[-2],lo[-1],p)<=0: lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up)>=2 and cross(up[-2],up[-1],p)<=0: up.pop()
        up.append(p)
    return lo[:-1]+up[:-1]
def per(h): return sum(math.dist(h[i],h[(i+1)%len(h)]) for i in range(len(h)))
def box(cx,cz,w,l): return [(cx+sx*w/2,cz+sz*l/2) for sx in(-1,1) for sz in(-1,1)]
chassis=box(0,0,0.28,0.30)
def robot(opening, stone=False, jaw_len=0.14, jaw_w=0.012):
    pts=list(chassis)
    for s in (-1,1): pts+=box(s*(opening+0.009),-0.22,jaw_w,jaw_len)
    pts+=box(0,-0.16,0.30,0.018)
    if stone: pts+=box(0,-0.25,0.32,0.11)
    return per(hull(pts))
print('chassis seul', round(per(hull(chassis)),3))
print('pince ouverte 163', round(robot(0.163),3))
print('pince fermee 160 + pierre', round(robot(0.160,True),3))
for o in (0.17,0.18,0.20): print('ouverture demi',o, round(robot(o),3))
# compact: jaws retracted (hypothetical): chassis + jaws flush at z -0.15..-0.29 ?
