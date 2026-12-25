"""Share of straight, curve, spot turn and standing in recorded drives. shares.py <drive.flight> ..."""
import sys,json,collections,re
for p in sys.argv[1:]:
    f=open(p,'rb'); n=collections.Counter(); r=0; last=None; seg=[]
    while True:
        l=f.readline()
        if not l: break
        e=json.loads(l)
        if e.get('len'): f.seek(e['len'],1)
        fr=e.get('frame')
        if not fr or not fr.get('command'): continue
        c=fr['command']; k='stand' if c['v']==0==c['w'] else 'spot' if c['v']==0 else 'back' if c['v']<0 else 'straight' if abs(c['w'])<=.1 else 'curve'
        n[k]+=1; n['corr '+str(fr['result']['corridor'])]+=1
        n['m '+fr['result']['motion']]+=1
    t=sum(v for k,v in n.items() if ' ' not in k); print(p[-30:-7],{k:round(v/t,2) for k,v in n.most_common(14)})
