# depth_accuracy.py <folder> <size> <every> <recordings...>: how far off is the depth model <folder>/zip/zip_<size>.onnx (ZipDepth),
# against the true boxes of recorded drives (bench.sh). Camera 0.2 m high, level, 68 degrees wide, as in the simulator.
import sys,json,math,numpy as np,cv2,onnxruntime as ort
S,size,step,*files=sys.argv[1:]; step=int(step)
so=ort.SessionOptions(); so.intra_op_num_threads=4
ss=ort.InferenceSession(f'{S}/zip/zip_{size}.onnx',so,providers=['CPUExecutionProvider']); H,W=map(int,size.split('x'))
h,F=0.2,320/math.tan(math.radians(34)); gw,gh=80,60
U,V=np.meshgrid((np.arange(gw)+.5)*8,(np.arange(gh)+.5)*8); rx=(U-320)/F; ry=(V-240)/F   # per metre of depth: right, down
def truth(px,py,th,obs):
    c,s=math.cos(th),math.sin(th); ox,oy=px+.02*c,py+.02*s
    dx=c+rx*s; dy=s-rx*c; Z=np.where(ry>1e-4,h/np.maximum(ry,1e-4),1e3)   # floor
    for o in obs:
        if o['kind']=='cylinder':
            a=dx*dx+dy*dy; ex,ey=ox-o['x'],oy-o['y']; b=ex*dx+ey*dy; q=b*b-a*(ex*ex+ey*ey-o['r']**2); t=np.where(q>0,(-b-np.sqrt(np.maximum(q,0)))/a,-1)
        else:
            t1,t2=(o['x']-o['w']/2-ox)/dx,(o['x']+o['w']/2-ox)/dx; t3,t4=(o['y']-o['d']/2-oy)/dy,(o['y']+o['d']/2-oy)/dy
            a=np.maximum(np.minimum(t1,t2),np.minimum(t3,t4)); b=np.minimum(np.maximum(t1,t2),np.maximum(t3,t4)); t=np.where(b>=a,a,-1)
        up=h-ry*t; t=np.where((t>0.02)&(up>=0)&(up<=o['h']),t,1e3); Z=np.minimum(Z,t)
    return Z
def near(Z):  # nearest thing standing 4 to 35 cm over the floor, per column
    up=h-ry*Z; z=np.where((up>.04)&(up<.35)&(Z>0),Z,1e3); return np.sort(z,axis=0)[1]
R=[];scale=[];last=None
for p in files:
    w=json.load(open(p+'.world.json')); f=open(p,'rb'); prev=None; hold=[]; n=0; last=None
    while True:
        l=f.readline()
        if not l: break
        e=json.loads(l); b=f.read(e['len']) if e.get('len') else None
        if e['type']=='tick':
            k=e['tick']
            if prev:
                dy=(k['yawDeg']-prev['yawDeg']+180)%360-180
                if abs(dy)<.4:
                    for i,j in enumerate(hold):
                        g=(i+1)/(len(hold)+1); im=cv2.imdecode(np.frombuffer(j,'u1'),1)
                        x=cv2.cvtColor(cv2.resize(im,(W,H),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2RGB).astype('f4').transpose(2,0,1)[None]/255
                        d=cv2.resize(ss.run(None,{'image':x})[0][0,0],(gw,gh),interpolation=cv2.INTER_AREA)
                        Z=truth(prev['x']+g*(k['x']-prev['x']),prev['y']+g*(k['y']-prev['y']),math.radians(prev['yawDeg']+g*dy),w['obstacles'])
                        m=V>330; A=np.stack([d[m],np.ones(m.sum())],1); y=ry[m]/h; o=np.ones(len(y),bool)   # scale: the nearest strip is taken for floor
                        for _ in range(4):
                            q=np.linalg.lstsq(A[o],y[o],rcond=None)[0]; r=np.abs(A@q-y); o=r<max(.05,1.5*np.median(r))
                        fit=o.mean()>.6 and q[0]>0 and np.median(r)<.12
                        if fit: last=q if last is None else .7*last+.3*q; scale.append(q)
                        if last is None: continue
                        P=1/np.maximum(d*last[0]+last[1],1e-3); R.append((near(Z),near(P),fit)); 
            prev=k; hold=[]
        elif b:
            n+=1
            if n%step==0: hold.append(b)
T=np.array([r[0] for r in R]); P=np.array([r[1] for r in R]); print(size,'pictures',len(R),'floor strip fitted',round(np.mean([r[2] for r in R]),2),'scale spread',np.round(np.std(scale,0)/np.abs(np.mean(scale,0)),2))
for a,b in ((.1,.4),(.4,.7),(.7,1.),(1.,1.5),(1.5,2.5)):
    m=(T>=a)&(T<b); 
    if m.sum()<50: continue
    e=P[m]/T[m]; print(f'true {a}-{b} m: {m.sum():6d} columns, ratio median {np.median(e):.2f}, 10-90 %: {np.quantile(e,.1):.2f}-{np.quantile(e,.9):.2f}, more than 30 % too far {np.mean(e>1.3)*100:.0f} %, more than 30 % too near {np.mean(e<.7)*100:.0f} %')
c=slice(24,56)  # straight ahead
t,q=np.sort(T[:,c],1)[:,3],np.sort(P[:,c],1)[:,3]
for lim in (.5,.7):
    n=t<lim; y=q<lim; print(f'something nearer than {lim} m ahead: really {n.sum()}, of these seen {np.mean(y[n])*100 if n.any() else -1:.0f} %; nothing within {lim*1.3:.2f} m: {(t>lim*1.3).sum()}, false alarm {np.mean(y[t>lim*1.3])*100:.0f} %')
