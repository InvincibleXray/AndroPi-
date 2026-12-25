"""How far the rover turned in its curves against what it was told. curve.py "<folder>/*.flight" """
import json,sys,glob,collections,math
def frames(p):
    f=open(p,'rb')
    while True:
        l=f.readline()
        if not l: return
        try: e=json.loads(l)
        except Exception: return
        if e.get('len'): f.seek(e['len'],1)
        yield e
med=lambda a:sorted(a)[len(a)//2]
R=collections.defaultdict(lambda:collections.defaultdict(list)); D=collections.Counter()
for p in sorted(glob.glob(sys.argv[1])):
    es=frames(p); s=next(es); ph=s.get('phone','')
    want='bo' if 'boMotors' in ph else 'normal'; pm=[x for x in ph.split('/')[0].split('+') if x[:1]=='p']
    want+=' '+(pm[0] if pm else ''); D[want]+=1; last=None; same=0; q=[]
    for e in es:
        fr=e.get('frame')
        if not fr or not fr.get('command'): continue
        c=fr['command']; t=fr['tNs']/1e9; y=math.radians(fr['result']['yawDeg'])
        if last and (abs(c['w']-last[0])>.1 or c['v']<=.05 or abs(c['w'])<.05): q=[]
        elif c['v']>.05 and abs(c['w'])>=.05: q.append((t,y))
        last=(c['w'],)
        if len(q)>=6 and q[-1][0]-q[0][0]>.5:
            a=[z for z in q if z[0]-q[0][0]>=.25][0]
            dy=math.remainder(q[-1][1]-a[1],2*math.pi)/(q[-1][0]-a[0]); R[want][min(int(abs(c['w'])/.2),6)].append((abs(c['w']),math.copysign(1,c['w'])*dy)); q=[]
for w in R:
    print(w,D[w],'drives')
    for k in sorted(R[w]):
        r=R[w][k]; print('  asked %.2f turned %.2f mean %.2f ratio %.2f n=%d'%(med([x[0] for x in r]),med([x[1] for x in r]),sum(x[1] for x in r)/len(r),med([x[1] for x in r])/med([x[0] for x in r]),len(r)))
