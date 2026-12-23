# STEP 브래킷 (examples/step/bracket.step)의 CalculiX 기준을 만들고 푼다. Gmsh와 ccx가 필요하다. 저장소 밖의 폴더에서 돌린다.
# 실행: python3 run_bracket.py bracket.step 둥글기의_요소_mm 나머지_요소_mm 이름 둥글기_상자_x_mm 둥글기_상자_y_mm "[(구멍 x, 구멍 z, 반지름), ...]"
#   x = 0 면을 고정하고, 적은 구멍 벽에 y 방향 −500 N을 고르게 준다. 최대 변위와 가장 큰 von Mises 응력 (절점 평균)을 적는다.
import sys,subprocess,math
step,hf,hc,out=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),sys.argv[4]
xf,yf=map(float,sys.argv[5:7])  # fillet region box upper limits, mm
open(out+'.geo','w').write(f'''SetFactory("OpenCASCADE");
Merge "{step}";
Field[1]=Box; Field[1].VIn={hf}; Field[1].VOut={hc}; Field[1].XMin=-1; Field[1].XMax={xf}; Field[1].YMin=-1; Field[1].YMax={yf}; Field[1].ZMin=-1; Field[1].ZMax=100; Field[1].Thickness=15;
Background Field=1; Mesh.MeshSizeExtendFromBoundary=0; Mesh.MeshSizeFromPoints=0; Mesh.ElementOrder=2; Mesh.HighOrderOptimize=1; Mesh.Algorithm3D=10; General.NumThreads=4;
Physical Volume(1)={{1}};
''')
print(subprocess.run(['gmsh',out+'.geo','-3','-format','inp','-o',out+'_m.inp'],capture_output=True,text=True).stdout[-300:])
nodes={};els=[];mode=None
for l in open(out+'_m.inp'):
    if l[0]=='*':
        u=l.upper(); mode='n' if u.startswith('*NODE') else 'e' if u.startswith('*ELEMENT') and 'C3D10' in u else None
    elif mode=='n':
        p=l.split(','); nodes[int(p[0])]=tuple(float(x)*1e-3 for x in p[1:4])
    elif mode=='e': els.append([int(x) for x in l.split(',') if x.strip()])
xs=[max(n[i] for n in nodes.values()) for i in range(3)]; print('box',xs,len(nodes),len(els))
cor=((0,1,2),(0,3,1),(1,3,2),(2,3,0)); mid={(0,1):4,(1,2):5,(0,2):6,(0,3):7,(1,3):8,(2,3):9}
holes=eval(sys.argv[7]) # [(x,z,r)] mm
def onhole(n):
    x,y,z=nodes[n]; return any(abs(math.hypot(x*1e3-a,z*1e3-b)-r)<1e-3 for a,b,r in holes)
area={}
from collections import Counter
cnt=Counter(tuple(sorted(e[1+i] for i in ids)) for e in els for ids in cor)
for e in els:
    for ids in cor:
        if cnt[tuple(sorted(e[1+i] for i in ids))]==1 and all(onhole(e[1+i]) for i in ids):
            a,b,c=(nodes[e[1+i]] for i in ids)
            u=[b[k]-a[k] for k in range(3)];v=[c[k]-a[k] for k in range(3)]
            A=.5*math.sqrt((u[1]*v[2]-u[2]*v[1])**2+(u[2]*v[0]-u[0]*v[2])**2+(u[0]*v[1]-u[1]*v[0])**2)
            for i in range(3):
                for j in range(i+1,3):
                    m=e[1+mid[tuple(sorted((ids[i],ids[j])))]]; area[m]=area.get(m,0)+A/3
T=sum(area.values()); print('load area mm2',T*1e6)
with open(out+'.inp','w') as f:
    f.write('*NODE,NSET=NALL\n'); [f.write('%d,%.12g,%.12g,%.12g\n'%(n,*x)) for n,x in nodes.items()]
    f.write('*ELEMENT,TYPE=C3D10,ELSET=EALL\n'); [f.write(','.join(map(str,e))+'\n') for e in els]
    f.write('*MATERIAL,NAME=S\n*ELASTIC\n200e9,0.3\n*SOLID SECTION,ELSET=EALL,MATERIAL=S\n*BOUNDARY\n')
    [f.write('%d,1,3,0.\n'%n) for n,x in nodes.items() if abs(x[0])<1e-8]
    f.write('*STEP\n*STATIC\n*CLOAD\n'); [f.write('%d,2,%.12g\n'%(n,-500*A/T)) for n,A in area.items()]
    f.write('*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n')
import os
subprocess.run(['ccx',out],env={**os.environ,'OMP_NUM_THREADS':'4'},stdout=open(out+'.log','w'))
sec=None;S=[];umax=0
for l in open(out+'.frd'):
    if l.startswith(' -4'): sec=l.split()[1]
    elif l.startswith(' -3'): sec=None
    elif l.startswith(' -1') and sec in('STRESS','DISP'):
        n=int(l[3:13]); v=[float(l[13+12*k:25+12*k]) for k in range((len(l.rstrip())-13)//12)]
        if sec=='DISP': umax=max(umax,math.sqrt(sum(q*q for q in v[:3])))
        else:
            a,b,c,d,e,g=v; S.append((math.sqrt(.5*((a-b)**2+(b-c)**2+(c-a)**2)+3*(d*d+e*e+g*g)),n))
S.sort(reverse=True); print('umax',umax)
away=[(s/1e6,tuple(round(1e3*q,3) for q in nodes[n])) for s,n in S if nodes[n][0]>0.004]
print(away[:3]); print('all',S[0][0]/1e6,nodes[S[0][1]])
