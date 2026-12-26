# hx.py src dst Isolid Ismstr [cst|nocst] : tet10 deck -> hex deck
import sys,os,numpy as np
s,d,iso,ism,cst=sys.argv[1:6]; os.makedirs(d,exist_ok=True)
L=open(s+'/part_0000.rad').read().split('\n'); X={}; out=[]; i=0
nn=0; eid=0; faces={}; new={}
j=L.index('/NODE')+1
while not L[j].startswith('/'):
    X[int(L[j][:10])]=np.array([float(L[j][10+20*k:30+20*k]) for k in range(3)]); j+=1
nn=max(X); part=0; newnodes={}; body=[]
def add(p,pid):
    global nn; nn+=1; X[nn]=p; newnodes.setdefault(pid,[]).append(nn); return nn
M={(0,1):4,(1,2):5,(0,2):6,(0,3):7,(1,3):8,(2,3):9}
hexes={}
i=0; blocks=[]
while i<len(L):
    if L[i].startswith('/TETRA10/'):
        pid=int(L[i].split('/')[2]); i+=1; H=[]
        while not L[i].startswith('/'):
            t=[int(L[i+1][10*k:10+10*k]) for k in range(10)]; i+=2
            m=lambda a,b:t[M[tuple(sorted((a,b)))]]
            def f(a,b,c):
                k=tuple(sorted((t[a],t[b],t[c])))
                if k not in faces: faces[k]=add((4*(X[m(a,b)]+X[m(b,c)]+X[m(a,c)])-X[t[a]]-X[t[b]]-X[t[c]])/9,pid)
                return faces[k]
            c=add((sum(X[n] for n in t[4:])*4-sum(X[n] for n in t[:4])*1)/20,pid)
            for a,b,e,g in ((0,1,2,3),(1,2,0,3),(2,0,1,3),(3,1,0,2)):
                h=[t[a],m(a,b),f(a,b,e),m(a,e),m(a,g),f(a,b,g),c,f(a,e,g)]
                p=[X[n] for n in h]
                if np.dot(np.cross(p[1]-p[0],p[3]-p[0]),p[4]-p[0])<0: h=[h[0],h[3],h[2],h[1],h[4],h[7],h[6],h[5]]
                H.append(h)
        blocks.append('/BRICK/%d'%pid)
        for h in H: eid+=1; blocks.append(''.join('%10d'%v for v in [eid]+h))
    elif L[i].startswith('/PROP/TYPE14/'):
        blocks+=L[i:i+3]+['%10s%10s%10d%10d%10d%10d%10d%10d%20d'%(iso,ism,0,0,0,222 if iso in('14','17','18') else 0,0,1 if iso=='24' else 0,0)]; i+=4
    elif L[i].startswith('/GRNOD/NODE/40'):
        pid=int(L[i].split('/')[3])-400; blocks+=L[i:i+2]; i+=2; ids=''.join(L[i:i+1])
        v=[]
        while not L[i].startswith('/'): v+=L[i].split(); i+=1
        v+=[str(n) for n in newnodes[pid]]
        for k in range(0,len(v),10): blocks.append(''.join('%10s'%z for z in v[k:k+10]))
    else: blocks.append(L[i]); i+=1
a=blocks.index('/NODE')+1
while not blocks[a].startswith('/'): a+=1
blocks[a:a]=['%10d%20.10g%20.10g%20.10g'%(n,*X[n]) for v in newnodes.values() for n in v]
open(d+'/part_0000.rad','w').write('\n'.join(blocks))
r=open(s+'/part_0001.rad').read()
if cst=='nocst':
    q=r.split('\n'); k=next((k for k,z in enumerate(q) if z=='/DT/BRICK/CST'),None)
    if k is not None: del q[k:k+2]; r='\n'.join(q)
open(d+'/part_0001.rad','w').write(r); print(d,eid,nn)
