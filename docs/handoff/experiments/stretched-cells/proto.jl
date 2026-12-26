# 늘인 칸의 시제품 (notes.md). 제품 코드가 아니다. 쓰는 법: julia --project=. 이 파일 strip (또는 ibeam)
# 아래에서 LinearElastic의 강성 함수를 덮어쓴다. 다른 풀이에 섞이지 않게 따로 켠 Julia에서만 돈다.
abspath(PROGRAM_FILE) == (@__FILE__) || error("proto.jl은 include하지 않는다. julia로 따로 켠다.")
using NuriGeometry, NuriSolid3D, Printf, LinearAlgebra
const S3=NuriSolid3D
const R=Ref(1.0)          # x 방향으로 늘인 배수. x' = x/r, u_x' = r u_x. 1이면 원래 강성과 같다
function S3.voigt_elasticity(m::LinearElastic)
    l=m.lame_lambda_pa; g=m.shear_modulus_pa; r=R[]; s=(r,1.0,1.0); D=zeros(6,6)
    for i in 1:3, j in 1:3; D[i,j]=r*(l+(i==j)*2g)/(s[i]^2*s[j]^2); end
    D[4,4]=r*g; D[5,5]=g/r; D[6,6]=g/r
    return D
end
function run(args...;probes)
    try run_stretched(args...;probes) finally R[]=1.0 end
end
function run_stretched(name,boxes,h,force,r; probes)
    R[]=r
    parts=[Box((c[1]/r,c[2],c[3]),(d[1]/r,d[2],d[3])) for (c,d) in boxes]
    shape=length(parts)==1 ? parts[1] : reduce(union_shape,parts)
    L=maximum(c[1]+d[1]/2 for (c,d) in boxes)/r
    m=LinearElastic(210e9,0.3)
    best=(Inf,Inf); local sol,mesh
    for k in 1:2
        t0=time()
        mesh=MESH(shape,h)
        fix=FixedSupport(face_quadrature(mesh,FaceSelector(1,0.0)),[1,2,3],(0.0,0.0,0.0))
        load=surface_load_from_force(face_quadrature(mesh,FaceSelector(1,L)),force)
        prob=SolidProblem(mesh,m;supports=[fix],loads=[load],penalty_factor=1e4*r)
        t1=time(); sol,_=solve_linear(prob); t2=time()
        best=min(best,(t2-t0,t2-t1))
    end
    vals=map(probes) do (p,kind)
        q=(p[1]/r,p[2],p[3])
        kind===:u && return displacement_at(sol,q)[3]
        H=GRAD(sol,q)           # ∂u'/∂x'
        s=(r,1.0,1.0); e=[(H[i,j]+H[j,i])/2/(s[i]*s[j]) for i in 1:3,j in 1:3]
        (m.lame_lambda_pa*tr(e)+2m.shear_modulus_pa*e[1,1])/1e6
    end
    @printf("%-8s r=%-4g 요소 %6d 자유도 %7d 전체 %7.2f s (풀이 %7.2f)  %s\n",name,r,length(mesh.active_elements),3mesh.node_count,best...,join([@sprintf("%.6g",v) for v in vals],"  ")); flush(stdout)
end
union_shape(a,b)=ShapeUnion(a,b)
MESH(shape,h)=solid_mesh(shape,h)
function GRAD(sol,q)
    d=1e-4*sol.problem.mesh.element_size_m; H=zeros(3,3)
    for j in 1:3
        e=ntuple(a->a==j ? d : 0.0,3)
        up=displacement_at(sol,q.+e); lo=displacement_at(sol,q.-e)
        for i in 1:3; H[i,j]=(up[i]-lo[i])/2d; end
    end
    H
end
BLAS.set_num_threads(1)
strip=[((.1,.01,.001),(.2,.02,.002))]
ibeam=[((5,.075,0),(10,.15,.0107)),((5,.075,.2786),(10,.15,.0107)),((5,.075,.1393),(10,.0071,.2786))]
ps=[((.2,.01,.001),:u),((.1013,.0101,.00199),:s),((.0117,.0101,.00199),:s)]
pi_=[((10.0,.075,.28),:u),((5.013,.0751,.2815),:s),((.511,.0751,.2815),:s)]
which=ARGS[1]
if which=="strip"
  for r in (1.0,2.0,4.0,8.0,16.0); run("strip",strip,.001,(0.0,0.0,10.0),r;probes=ps); end
else
  for r in (1.0,2.0,4.0,8.0,16.0); run("ibeam",ibeam,.0268,(0.0,0.0,1000.0),r;probes=pi_); end
end
