# clearance.py <runs...>, e.g. off1 off2 on1 on2 (names of bench.sh; compared without their numbers): distance between the rover's outline and the nearest thing over whole drives (true poses, one entry per cm driven)
import json,glob,math,os,sys,numpy as np
B=os.environ.get('ROBO_BENCH') or os.environ['LOCALAPPDATA']+'/RoboBrainBuild/bench'; L,W=.22,.23   # ROBOT in simulator/src/physics.js
def gap(o,x,y,t):
    # points on the rover's outline to the thing
    c,s=math.cos(t),math.sin(t); m=9
    for a,b in [(u*L/2,v*W/2) for u in np.linspace(-1,1,7) for v in(-1,1)]+[(u*L/2,v*W/2) for u in(-1,1) for v in np.linspace(-1,1,5)]:
        px,py=x+a*c-b*s,y+a*s+b*c
        d=math.hypot(px-o['x'],py-o['y'])-o['r'] if o['kind']=='cylinder' else math.hypot(max(abs(px-o['x'])-o['w']/2,0),max(abs(py-o['y'])-o['d']/2,0)); m=min(m,d)
    return max(m,0)
out={}; names=list(dict.fromkeys(r.rstrip('0123456789') for r in sys.argv[1:]))
for run in sys.argv[1:]:
    for f in sorted(glob.glob(f'{B}/rec_{run}/*.world.json')):
        w=json.load(open(f)); T=[]; g=open(f[:-11],'rb')
        while (l:=g.readline()):
            e=json.loads(l)
            if e.get('len'): g.seek(e['len'],1)
            if e['type']=='tick': T.append(e['tick'])
        last=None; G=[]; way=0
        for k in T:
            if last and math.hypot(k['x']-last[0],k['y']-last[1])<.01: continue
            if last: way+=math.hypot(k['x']-last[0],k['y']-last[1])
            last=(k['x'],k['y']); G.append(min(gap(o,k['x'],k['y'],math.radians(k['yawDeg'])) for o in w['obstacles']))
        out.setdefault((w['room'],run.rstrip('0123456789')),[]).append((min(G),np.quantile(G,.1),np.median(G),np.mean(np.array(G)<.1),way))
rooms=sorted({r for r,_ in out})
for r in rooms:
    for k in names:
        a=np.array(out.get((r,k),[[np.nan]*5])).mean(0); print(f'{r:9s} {k:5s} least {a[0]:.2f}  tenth {a[1]:.2f}  median {a[2]:.2f} m  nearer than 10 cm {100*a[3]:3.0f} %  way {a[4]:.1f} m')
for k in names:
    a=np.array([v for (r,kk),l in out.items() if kk==k for v in l]); print('ALL',k,len(a),'least mean %.3f'%a[:,0].mean(),'tenth %.3f'%a[:,1].mean(),'median %.3f'%a[:,2].mean(),'under 10 cm %.1f %%'%(100*a[:,3].mean()),'way %.2f'%a[:,4].mean())
