# depth_agree.py: do several pictures of ZipDepth that agree tell of things the app's own map does not know?
#   depth_agree.py maps <folder with zip/zip_<size>.onnx> <size> <every> <out> <recordings...>   runs the model once and keeps its depth maps
#   ANDROPI_KNOWN=<list of recordings> ANDROPI_KNOWN_OUT=<out>, test class flight.KnownThingsTool   writes down what the app's map knew
#   depth_agree.py judge <out> <recordings...>                                                    votes, against the true boxes
# The model only says where the floor ends in the picture. How far that is comes from the height of the camera: plain walls bulge in its depth.
# Camera 0.2 m high, level, 68 degrees wide, as in the simulator.
import sys,json,math,os,numpy as np
CELL=.1; F=320/math.tan(math.radians(34)); gw,gh=80,60; h=.2; LOW=.04   # lower things are taken for floor
U,V=np.meshgrid((np.arange(gw)+.5)*8,(np.arange(gh)+.5)*8); RX=(U-320)/F; RY=(V-240)/F; rx=RX[0]
M=V>330; yM=RY[M]/h; rng=np.random.default_rng(1)
def truth(px,py,th,obs):
    c,s=math.cos(th),math.sin(th); ox,oy=px+.02*c,py+.02*s
    dx=c+RX*s; dy=s-RX*c; Z=np.where(RY>1e-4,h/np.maximum(RY,1e-4),1e3)   # floor
    for o in obs:
        if o['kind']=='cylinder':
            a=dx*dx+dy*dy; ex,ey=ox-o['x'],oy-o['y']; b=ex*dx+ey*dy; q=b*b-a*(ex*ex+ey*ey-o['r']**2); t=np.where(q>0,(-b-np.sqrt(np.maximum(q,0)))/a,-1)
        else:
            t1,t2=(o['x']-o['w']/2-ox)/dx,(o['x']+o['w']/2-ox)/dx; t3,t4=(o['y']-o['d']/2-oy)/dy,(o['y']+o['d']/2-oy)/dy
            a=np.maximum(np.minimum(t1,t2),np.minimum(t3,t4)); b=np.minimum(np.maximum(t1,t2),np.maximum(t3,t4)); t=np.where(b>=a,a,-1)
        up=h-RY*t; t=np.where((t>0.02)&(up>=0)&(up<=o['h']),t,1e3); Z=np.minimum(Z,t)
    return Z
def column(Z):  # nearest thing standing 4 to 35 cm over the floor, per column
    up=h-RY*Z; z=np.where((up>LOW)&(up<.35)&(Z>0),Z,1e3); return np.sort(z,axis=0)[1]
def dist(o,x,y):
    if o['kind']=='cylinder': return max(0,math.hypot(x-o['x'],y-o['y'])-o['r'])
    return math.hypot(max(0,abs(x-o['x'])-o['w']/2),max(0,abs(y-o['y'])-o['d']/2))
def floor_scale(d):
    v=d[M]; i=rng.integers(0,len(v),(200,2)); dv=v[i[:,0]]-v[i[:,1]]; ok=np.abs(dv)>1e-3; i=i[ok]; a=(yM[i[:,0]]-yM[i[:,1]])/dv[ok]; b=yM[i[:,0]]-a*v[i[:,0]]
    r=np.abs(a[:,None]*v+b[:,None]-yM)<.06; r[a<=0]=False; k=r.sum(1).argmax(); o=r[k]
    A=np.stack([v,np.ones(len(v))],1)
    for _ in range(3):
        if o.sum()<20: return np.array([0,1.]),0,False
        q=np.linalg.lstsq(A[o],yM[o],rcond=None)[0]; o=np.abs(A@q-yM)<.08
    return q,o.mean(),(o.mean()>.4 and q[0]>0)
def foot(Z):
    up=h-RY*Z; thing=(up>LOW)|(Z<=0); out=np.full(80,1e3)
    for u in range(80):
        for v in range(59,31,-1):                    # from the bottom up: the first two rows that are no floor
            if thing[v,u] and thing[v-1,u]:
                if v<59: out[u]=(h-LOW)/((v+1)*8-240)*F
                else: out[u]=.1                      # it begins below the picture: nearer than can be told
                break
    return out
def maps(folder,size,step,out,files):
    import cv2,onnxruntime as ort
    so=ort.SessionOptions(); so.intra_op_num_threads=2; H,W=map(int,size.split('x'))
    ss=ort.InferenceSession(f'{folder}/zip/zip_{size}.onnx',so,providers=['CPUExecutionProvider'])
    for p in files:
        w=json.load(open(p+'.world.json')); f=open(p,'rb'); prev=None; hold=[]; n=0; C=[]
        while (l:=f.readline()):
            e=json.loads(l); b=f.read(e['len']) if e.get('len') else None
            if e['type']=='tick':
                k=e['tick']; dy=(k['yawDeg']-prev['yawDeg']+180)%360-180 if prev else 9
                if abs(dy)<.4:   # in a turn the true place of a picture is not known
                    for i,(j,E) in enumerate(hold):
                        g=(i+1)/(len(hold)+1); im=cv2.imdecode(np.frombuffer(j,'u1'),1)
                        x=cv2.cvtColor(cv2.resize(im,(W,H),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2RGB).astype('f4').transpose(2,0,1)[None]/255
                        d=cv2.resize(ss.run(None,{'image':x})[0][0,0],(gw,gh),interpolation=cv2.INTER_AREA)
                        X,Y,T=prev['x']+g*(k['x']-prev['x']),prev['y']+g*(k['y']-prev['y']),prev['yawDeg']+g*dy
                        C.append(np.concatenate([[1,g,X,Y,T],E,column(truth(X,Y,math.radians(T),w['obstacles'])),d.ravel()]).astype('f4'))
                prev=k; hold=[]
            elif b:
                n+=1
                if n%step==0: r=e['frame']['result']; hold.append((b,[r['x'],r['y'],r['yawDeg'],e['frame']['tNs']/1e9]))
        np.save(f'{out}/{os.path.basename(p)}.maps.npy',np.array(C)); print(os.path.basename(p),w.get('room'),len(C),flush=True)
def load(out,files):
    D=[]
    for p in files:
        n=f'{out}/{os.path.basename(p)}'; K=[]
        for l in open(n+'.known.txt'):
            t,_,ob,hi=l.rstrip('\n').split('|'); K.append((int(t)/1e9,np.array([tuple(map(float,q.split(','))) for q in (ob+' '+hi).split()]).reshape(-1,2),0))
        a=np.load(n+'.maps.npy'); last=None; R=[]
        for r in a:
            d=r[89:].reshape(gh,gw); q,share,ok=floor_scale(d)
            if ok: last=q if last is None else .7*last+.3*q
            R.append((ok,foot(1/np.maximum(d*last[0]+last[1],1e-3)) if ok else None,share))
        D.append((n,json.load(open(p+'.world.json')),a,K,R))
    return D
def run(P,lo,hi,step,need,share):
    good=bad=seen=got=app=both=new=0; wr={}; off=[]
    for n,w,a,K,R in P:
        s=w['start']; c0,s0=math.cos(s['theta']),math.sin(s['theta']); yes={};no={};last={};ok={};real={};rt={}; ks=0
        def room(x,y): return s['x']+x*c0-y*s0, s['y']+x*s0+y*c0
        for r,(fine,Pn,_) in zip(a,R):
            ex,ey,eyaw,t=r[5:9]; tx,ty,tyaw=r[2:5]; T=r[9:89]; q=math.radians(tyaw); C,SS=math.cos(q),math.sin(q)
            for u in np.nonzero((T>=.4)&(T<hi))[0]:
                k=(round((tx+T[u]*(C+rx[u]*SS))/CELL),round((ty+T[u]*(SS-rx[u]*C))/CELL)); real[k]=real.get(k,0)+1; rt.setdefault(k,t)
            if not fine: continue
            X,Y=room(ex,ey); th=s['theta']+math.radians(eyaw); c,ss=math.cos(th),math.sin(th); cx,cy=X+.02*c,Y+.02*ss; hit=set();thru=set()
            for u in range(4,76):
                z=Pn[u]
                for d in np.arange(lo,min(hi,z-.2),CELL): thru.add((round((cx+d*(c+rx[u]*ss))/CELL),round((cy+d*(ss-rx[u]*c))/CELL)))
                if lo<=z<hi and min(abs(Pn[u-1]-z),abs(Pn[u+1]-z))<.15: hit.add((round((cx+z*(c+rx[u]*ss))/CELL),round((cy+z*(ss-rx[u]*c))/CELL)))
            for k in hit|thru:
                l=last.get(k)
                if l and math.hypot(X-l[0],Y-l[1])<step: continue
                last[k]=(X,Y)
                if k in hit: yes[k]=yes.get(k,0)+1
                else: no[k]=no.get(k,0)+1
                if k not in ok and yes.get(k,0)>=need and yes[k]>=share*(yes[k]+no.get(k,0)): ok[k]=t
        def known(t,x,y):
            j=[p for tt,p,_ in K if tt<=t+.001]
            if not j or not len(j[-1]): return False
            p=j[-1]; px=s['x']+p[:,0]*c0-p[:,1]*s0; py=s['y']+p[:,0]*s0+p[:,1]*c0; return np.hypot(px-x,py-y).min()<.17
        for k,t in ok.items():
            x,y=k[0]*CELL,k[1]*CELL; e=min(dist(o,x,y) for o in w['obstacles'])
            if e<=.15:
                good+=1
                if not known(t,x,y): new+=1
            else: bad+=1; off.append(e); wr[w['room']]=wr.get(w['room'],0)+1
        end=a[-1][8]
        for k,m in real.items():
            if m<3: continue
            seen+=1; D=any((k[0]+i,k[1]+j) in ok for i in(-1,0,1) for j in(-1,0,1)); A=known(end,k[0]*CELL,k[1]*CELL); got+=D; app+=A; both+=D or A
    print(f'to {hi} need {need} step {step} share {share}: right {good} wrong {bad} ({100*bad/max(1,good+bad):.0f}%) in {wr} | right and not yet in the app: {new} | true places {seen}: depth {100*got/seen:.0f}% app {100*app/seen:.0f}% either {100*both/seen:.0f}%','| wrong ones off by, m: median %.2f, most %.2f'%(np.median(off),max(off)) if off else '')
if __name__=='__main__':
    if sys.argv[1]=='maps': maps(sys.argv[2],sys.argv[3],int(sys.argv[4]),sys.argv[5],sys.argv[6:])
    else:
        P=load(sys.argv[2],sys.argv[3:]); T=np.concatenate([x[2][:,9:89][[r[0] for r in x[4]]] for x in P]); Q=np.array([r[1] for x in P for r in x[4] if r[0]])
        print(len(P),'drives',sum(len(x[2]) for x in P),'pictures')
        for a,b in((.4,.7),(.7,1),(1,1.5)):
            m=(T>=a)&(T<b); e=Q[m]/T[m]; print(f'true {a}-{b} m: ratio median {np.median(e):.2f}, more than 30 % too far {100*np.mean(e>1.3):.0f} %, too near {100*np.mean(e<.7):.0f} %')
        c=slice(24,56); t,q=np.sort(T[:,c],1)[:,3],np.sort(Q[:,c],1)[:,3]; n=t>.91; print(f'ahead within 0.7 m: false alarm {100*np.mean(q[n]<.7):.1f} % of {n.sum()}, seen {100*np.mean(q[t<.7]<.7):.0f} % of {(t<.7).sum()}')
        for hi in(1.,1.5):
            for need in(1,2,3,4): run(P,.4,hi,0 if need==1 else .03,need,0 if need==1 else .7)
