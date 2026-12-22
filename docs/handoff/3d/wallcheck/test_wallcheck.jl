using LinearAlgebra, Test, TOML
include(joinpath(pwd(),"run.jl"))
const Fields = NuriIntegrated.F
include("control.jl")

# 온도 T=log(|x-z|/R). z가 유로 안에 있으면 모든 벽 폐곡선의 k∇T 적분은 2πk이다.
# 수치해나 열유속 경계값을 읽지 않는다. 중심과 편심 두 위치를 시험한다.
function manufactured(io,tag,mesh,strip,k,source,label)
    values = zeros(length(strip.points))
    for i in union(strip.ring,strip.nf+1:length(values))
        values[i] = log(norm(strip.points[i].-source)/0.005)
    end
    exact = 2pi*k
    prior = projected_total(mesh,strip,values,k,strip.wallcells,0)
    middle = Fields.wall_midline_power(strip,values,k)
    @test isapprox(Fields.wall_midline_power(strip,values.+300,k),middle;rtol=1e-10)
    @test isapprox(Fields.wall_midline_power(strip,-values,k),-middle;rtol=1e-12)
    @test isapprox(Fields.wall_midline_power(strip,values,2k),2middle;rtol=1e-12)
    println(io,join((tag,label,strip.layers,exact,prior,middle,100*(prior/exact-1),100*(middle/exact-1)),","))
    return abs(middle/exact-1)
end

function orders(label,errors)
    observed = log2.(errors[1:2]./errors[2:3])
    println(label," errors=",errors," orders=",observed)
    @test all(isfinite,observed)
    @test all(observed.>0)
end

function inspect(tag,io,manufacture,grid)
    path = joinpath("examples","wallcht3d",tag*".toml")
    data = TOML.parsefile(path)
    result = Fields.solve_wallcht3d(path,data)
    @test result.ok
    @test !result.checks["local_certified"]
    geom = result.g
    cfg = Fields.wall_settings(data)
    k = cfg.body.conductivity
    offset = Fields.wall_offset(geom,cfg.body)
    # 외주를 독립 계산한다. 정64각형 변을 1 mm 평행 이동하거나 직사각형 외변을 합산한다.
    perimeter = tag=="circle" ? 128*(0.005sinpi(1/64)+0.001tanpi(1/64)) : 2*(0.014+0.010)
    exact = 50perimeter
    @test abs(offset.perimeter/perimeter-1)<1e-12
    @test cfg.body.flux==50
    @test isempty(Fields.reflex_vertices(geom))
    mesh = Fields.profile_initial(geom)
    joint = Float64[]
    fixed = Float64[]
    old = Float64[]
    centered = Float64[]
    shifted = Float64[]
    for level in 1:3
        if level>1
            mesh = Fields.profile_refine(mesh)
        end
        flow = Fields.shear_level(mesh,geom,result.f,Int[])
        layers = 2^level
        base = result.checks["levels"][level]["thermal"]
        push!(joint,base["midwall_W_m"])
        push!(old,base["projected_solid_W_m"])
        for steps in (48,96,192)
            thermal = Fields.wall_temperature(flow,geom,result.f,cfg,offset,layers,steps)
            row = thermal.row
            @test row["max_balance_relative"]<=1e-8
            @test row["max_contact_relative"]<=1e-8
            @test row["max_linear_relative"]<=1e-10
            @test abs(row["heat_input_W"]/(0.16exact)-1)<1e-10
            @test abs(row["enthalpy_change_W"]/(0.16exact)-1)<1e-8
            @test abs(row["outlet_interface_W_m"]/exact-1)<1e-8
            mid = row["midwall_W_m"]
            previous = row["projected_solid_W_m"]
            println(grid,join((tag,length(mesh.cells),layers,steps,exact,previous,mid,100*(previous/exact-1),
                100*(mid/exact-1),row["Nu_out"],row["wall_drop_out_K"],row["max_balance_relative"],
                row["max_contact_relative"],row["max_linear_relative"],row["heat_input_W"],row["enthalpy_change_W"]),","))
            if steps==96
                push!(fixed,mid)
                strip = thermal.sys.strip
                temp = thermal.temperature
                if level==3
                    @test row==base
                end
                # ① 같은 온도장에서 대각선만 뒤집거나 ② 같은 투영법의 적분 위치만 옮긴다.
                reversed = diagonals(strip)
                before = projected_total(mesh,strip,temp,k,strip.wallcells,0)
                after = projected_total(mesh,strip,temp,k,reversed,0)
                inside = projected_total(mesh,strip,temp,k,strip.wallcells,div(layers,2))
                @test isapprox(before,previous;rtol=1e-9)
                @test isapprox(Fields.wall_midline_power(merge(strip,(wallcells=reversed,)),temp,k),mid;rtol=1e-9)
                println(io,join((tag,layers,exact,previous,after,inside,mid,
                    100*(previous/exact-1),100*(after/exact-1),100*(inside/exact-1),100*(mid/exact-1)),","))
                push!(centered,manufactured(manufacture,tag,mesh,strip,k,(0.,0.),"center"))
                push!(shifted,manufactured(manufacture,tag,mesh,strip,k,(0.001,0.0005),"shift"))
                # 선형장과 상수장에서는 닫힌 선 적분이 0이다.
                plane = [2x-3y for (x,y) in strip.points]
                @test abs(Fields.wall_midline_power(strip,plane,k))<1e-12
                @test Fields.wall_midline_power(strip,fill(300.,length(temp)),k)==0.
                if level==3
                    # 중간층 안쪽의 한 층만 바꾼다. 경계 온도, 외부 열량, 반력은 그대로다.
                    altered = copy(temp)
                    count = length(strip.ring)
                    altered[strip.nf+2count+1:strip.nf+3count] .+= 0.001
                    @test abs(Fields.wall_midline_power(strip,altered,k)-mid)>1e-6
                end
            end
        end
    end
    prior = result.checks["gradient_extrapolation"]["solid"]
    println(tag," previous=",old," prior_limit=",prior["estimate_W_m"]," flag=",prior["monotone_contracting"])
    println(tag," joint=",joint," fixed96=",fixed," reference=",exact)
    orders(tag*" joint",abs.(joint./exact.-1))
    orders(tag*" fixed96",abs.(fixed./exact.-1))
    orders(tag*" log center",centered)
    orders(tag*" log shift",shifted)
    @test abs(joint[3]-joint[2])<abs(joint[2]-joint[1])
    @test abs(last(joint)-exact)<abs(last(old)-exact)
    @test abs(last(joint)-exact)<abs(prior["estimate_W_m"]-exact)
    flush(stdout)
end

function verify(dir)
    open(joinpath(dir,"controls.csv"),"w") do io
        println(io,"case,layers,exact_W_m,interface_W_m,flip_W_m,interior_projection_W_m,midwall_W_m,interface_pct,flip_pct,interior_projection_pct,midwall_pct")
        open(joinpath(dir,"manufactured.csv"),"w") do manufacture
            println(manufacture,"case,source,layers,exact_W_m,interface_W_m,midwall_W_m,interface_pct,midwall_pct")
            open(joinpath(dir,"grid.csv"),"w") do grid
                println(grid,"case,cells,layers,steps,reference_W_m,interface_W_m,midwall_W_m,interface_pct,midwall_pct,Nu_out,drop_K,balance_relative,contact_relative,linear_relative,heat_W,enthalpy_W")
                for tag in ("rectangle","circle")
                    inspect(tag,io,manufacture,grid)
                end
            end
        end
    end
end
@testset "벽 중심선과 단면·축 격자 분리" verify(only(ARGS))
