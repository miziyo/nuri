using Test,TOML,LinearAlgebra
include(joinpath(pwd(),"run.jl"))
const F=NuriIntegrated.F
const out=mktempdir(pwd();prefix="controls-",cleanup=false)
const casefile="examples/shear3d/corner.toml"
const input=TOML.parsefile(casefile)
const g=F.profile_geometry("examples/profile3d/corner.stl",input["cad"])
const f=F.profile_conditions(input["fluid"])
const h=F.graetz_input(input["thermal"],f)
const corners=F.reflex_vertices(g)
# 재진입점의 양쪽 각 1 mm를 고정한다. 항상 변의 끝과 일치하는지 별도로 확인한다.
function compare(io,label,i,s)
    p=s.mesh.points
    row=s.row
    center=p[only(corners)]
    near=near_length=total=0.
    firstedge=Inf
    peak=0.
    for (k,(a,b)) in pairs(s.mesh.wall)
        len=norm(p[a].-p[b])
        total+=s.shear[k]*len*g.L
        distances=map(j->norm(p[j].-center),(a,b))
        if maximum(distances)<=.001+1e-10
            near+=s.shear[k]*len*g.L
            near_length+=len
        end
        if minimum(distances)<1e-12
            firstedge=min(firstedge,len)
            peak=max(peak,abs(s.shear[k]))
        end
    end
    @test isapprox(near_length,.002;atol=1e-10)
    force=row["pressure_drop_Pa"]*g.area
    raw=label=="P1" ? row["gradient_wall_force_N"] : row["direct_N"]
    weak=label=="P1" ? row["wall_force_N"] : row["reaction_N"]
    @test isapprox(total,raw;rtol=1e-12)
    @test abs(weak/force+1)<1e-8
    @test row["wall_slip_m_s"]==0
    @test abs(row["flow_m3_s"]/1e-7-1)<1e-10
    # 직선 벽에 인접한 높이 h 삼각형의 선형 차분에서 누락되는 Δp·h/(2L)의 합
    edges=Set(s.mesh.wall)
    geomloss=0.
    for t in s.mesh.cells
        for edge in F.profile_edges(t)
            if edge in edges
                geomloss+=first(F.profile_gradient(p,t))/g.area
            end
        end
    end
    println(io,join((label,i,length(s.mesh.cells),firstedge,peak,row["pressure_drop_Pa"],force,
        total,weak,1+total/force,1+weak/force,-near/force,(near-total)/force,geomloss),","))
    return (;error=abs(1+total/force),peak,firstedge,share=-near/force)
end

function shear_test()
    mesh=F.profile_initial(g)
    refined=mesh
    first_errors=[.19392729646936924,.10184708698162566,.05269204276370344]
    last_peak=0.
    last_error=Inf
    open(joinpath(out,"comparison.csv"),"w") do io
        println(io,"model,level,triangles,first_edge_m,first_peak_Pa,dp_Pa,pressure_N,direct_N,reaction_N,direct_signed_rel,reaction_signed_rel,near_fraction,rest_fraction,P1_height_estimate")
        for i in 1:3
            if i>1
                mesh=F.profile_refine(mesh)
                refined=F.profile_refine(refined)
            end
            refined=F.graded_section(refined,corners,2)
            old=F.profile_level(mesh,g,f)
            uniform=F.shear_level(mesh,g,f,corners)
            graded=F.shear_level(refined,g,f,corners)
            a=compare(io,"P1",i,old)
            b=compare(io,"P2",i,uniform)
            c=compare(io,"graded",i,graded)
            @test abs(a.error-first_errors[i])<1e-10
            @test c.error<b.error<a.error
            @test c.error<last_error
            @test c.peak>last_peak
            @test graded.row["energy_relative"]<1e-8
            if i>1
                println("corner exponent ",log(c.peak/last_peak)/log(8.))
                @test abs(log(c.peak/last_peak)/log(8.)-1/3)<.03
            end
            last_error=c.error
            last_peak=c.peak
            flush(io)
            if i==3
                @test c.error<.01
                # x²+2xy+3y²의 미분을 정규화나 반력 없이 모든 경계에서 비교
                u=[x*x+2x*y+3y*y for (x,y) in graded.sys.points]
                stress,_=F.direct_traction(refined,graded.sys.elements,u,1.)
                worst=0.
                for (m,(j,k)) in pairs(refined.wall)
                    x,y=(refined.points[j].+refined.points[k])./2
                    dx,dy=refined.points[k].-refined.points[j]
                    actual=((2x+2y)*dy-(2x+6y)*dx)/hypot(dx,dy)
                    worst=max(worst,abs(actual-stress[m]))
                end
                println("polynomial max abs ",worst)
                @test worst<1e-11
                vals=Float64[]
                for steps in (24,48,96,192)
                    ht=F.graetz(graded,g,f,h,steps)
                    push!(vals,ht.row["Nu_out"])
                    @test ht.row["max_balance_relative"]<=1e-8
                    @test abs(ht.row["bulk_out_K"]-(300+.384/.42))<1e-8
                end
                println("fixed L axial Nu ",vals)
                @test all(diff(abs.(diff(vals))).<0)
                @test abs(vals[3]/vals[4]-1)<.01
                # 냉각과 역류. 입구 기준 같은 위치에서 부호와 에너지 수지를 대조한다.
                back=merge(f,(value=-f.value,))
                rev=F.shear_level(refined,g,back,corners)
                ht=F.graetz(rev,g,back,merge(h,(flux=-50.,)),96)
                @test maximum(abs.(rev.shear.+graded.shear))<1e-12
                @test ht.row["heat_input_W"]<0
                @test abs(ht.row["Nu_out"]/vals[3]-1)<1e-9
                @test abs(ht.row["bulk_out_K"]-(300-.384/.42))<1e-8
            end
        end
    end
end

# 독립 축대칭 기준. 매 환형 제어체적에서 포물선 유속을 정확 적분하고
# 반경 열확산은 중앙차분, 축 방향은 첫 걸음 후진 오일러와 이후 BDF2를 쓴다.
function radial(n,steps)
    radius=.005
    dr=radius/n
    dz=.16/steps
    umax=radius^2/(4f.mu)
    Q(r)=pi*umax*(r^2-r^4/(2radius^2))
    capacity=[f.rho*h.cp*(Q(i*dr)-Q((i-1)*dr)) for i in 1:n]
    conduction=[2pi*i*h.k for i in 1:n-1]
    diag=[0.;conduction]+[conduction;0.]
    source=zeros(n)
    source[end]=2pi*radius*h.flux
    m=capacity/dz
    previous=zeros(n)
    now=SymTridiagonal(diag+m,-conduction)\source
    system=ldlt(SymTridiagonal(diag+1.5m,-conduction))
    for _ in 2:steps
        previous,now=now,system\(source.+m.*(2now.-.5previous))
    end
    bulk=dot(now,capacity)/sum(capacity)
    @test abs(bulk-sum(source)*.16/sum(capacity))<1e-8
    wall=last(now)+h.flux*dr/(2h.k)
    return h.flux*2radius/(h.k*(wall-bulk))
end
function heat_test()
    p="examples/shear3d/circle.toml"
    s=F.solve_shear3d(p,TOML.parsefile(p))
    @test s.ok
    r=s.thermal.row
    independent=[radial(n,4n) for n in (64,128,256)]
    println("FV circle ",independent," FEM ",r["Nu_out"]," fully developed ",r["Nu_developed"])
    @test abs(independent[3]/independent[2]-1)<.001
    @test abs(r["Nu_out"]/last(independent)-1)<.01
    @test abs(r["Nu_developed"]/(48/11)-1)<.005
    @test abs(s.final.row["flow_m3_s"]/(pi*.005^4/(8f.mu))-1)<.006
    @test_throws ArgumentError F.graetz_input(Dict("capacity_J_kgK"=>0.),f)
    @test_throws ArgumentError F.graetz(s.final,s.g,f,merge(h,(k=100.,)),24)
    @test_throws ArgumentError F.graetz(s.final,s.g,f,merge(h,(flux=-1e6,)),24)
    @test_throws ArgumentError F.graded_section(s.final.mesh,collect(1:9),2)
    @test_throws ArgumentError F.solve_shear3d(casefile,merge(input,Dict("unsupported"=>true)))
    noheat=deepcopy(input)
    delete!(noheat,"thermal")
    dry=F.solve_shear3d(casefile,noheat)
    @test dry.ok && isnothing(dry.thermal)
end
@testset "shear3d" begin
    @testset "벽 전단과 국소 격자" shear_test()
    @testset "독립 열 검산" heat_test()
end
