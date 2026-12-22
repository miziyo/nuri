using Test, LinearAlgebra, TOML
include(joinpath(pwd(),"run.jl"))
const Fields = NuriIntegrated.F

function check_sequence()
    sequence = Fields.wall_gradient_sequence
    @test sequence(4.,3.,2.5)["estimate_W_m"]==2.
    @test sequence(-4.,-3.,-2.5)["estimate_W_m"]==-2.
    @test sequence(4.,3.,2.5)["monotone_contracting"]
    @test !sequence(4.,3.,3.5)["monotone_contracting"]
    @test !sequence(1.,2.,4.)["monotone_contracting"]
    @test !sequence(4.,2.,0.8)["monotone_contracting"]
end

# 포물선 속도에 대응하는 완전 열발달 제조 온도 T=ρ²−ρ⁴/4, ρ=r/R.
# STL의 다각형 자체에서 삼차 법선 미분을 Simpson 적분해 형상 근사와 분리한다.
function radial(mesh,radius)
    square(point) = dot(point,point)/radius^2
    temp = [square(point)-square(point)^2/4 for point in mesh.points]
    projected = Fields.wall_projected_gradient(mesh.points,mesh.cells,temp,mesh.wall,1.)
    exact = 0.
    power = 0.
    for (id,(start,stop)) in pairs(mesh.wall)
        left = mesh.points[start]
        right = mesh.points[stop]
        middle = (left.+right)./2
        dx,dy = right.-left
        normal_integral(point) = dot(point,(dy,-dx))*(2-square(point))/radius^2
        exact += (normal_integral(left)+4normal_integral(middle)+normal_integral(right))/6
        power += projected.flux[id]*hypot(dx,dy)
    end
    @test projected.residual<1e-10
    return (;exact,power)
end

# 직사각형에서 꼭짓점 1 mm 이내와 나머지 변이 투영 전후 차이에 기여하는 양.
# 약형 반력은 변별 참값이 아니다. 여기서 비교하는 것은 두 기울기 진단의 차이다.
function split_correction(flow,thermal,geom)
    near = 0.
    rest = 0.
    for (edge,(start,stop)) in pairs(flow.mesh.wall)
        middle = (flow.mesh.points[start].+flow.mesh.points[stop])./2
        distance = minimum(norm(middle.-vertex) for vertex in geom.poly)
        difference = thermal.projection.fromsolid[edge]-thermal.trace.fromsolid[edge]
        if distance<0.001
            near += flow.lengths[edge]*difference
        else
            rest += flow.lengths[edge]*difference
        end
    end
    row = thermal.row
    @test isapprox(near+rest,row["projected_solid_W_m"]-row["gradient_solid_W_m"];atol=1e-10)
    return near,rest
end

function record(io,tag,mode,flow,thermal,geom)
    row = thermal.row
    near,rest = split_correction(flow,thermal,geom)
    @test row["max_balance_relative"]<=1e-8
    @test row["max_contact_relative"]<=1e-8
    @test row["max_linear_relative"]<=1e-10
    @test row["projection_relative"]<=1e-10
    @test abs(row["outlet_interface_W_m"]/row["outlet_external_W_m"]-1)<1e-8
    @test abs(row["enthalpy_change_W"]/row["heat_input_W"]-1)<1e-8
    println(io,join((tag,mode,length(flow.mesh.cells),row["layers"],row["steps"],
        row["outlet_external_W_m"],row["outlet_interface_W_m"],row["gradient_fluid_W_m"],
        row["projected_fluid_W_m"],row["gradient_solid_W_m"],row["projected_solid_W_m"],
        near,rest,row["heat_input_W"],row["max_balance_relative"],row["max_contact_relative"]),","))
    flush(io)
end

function run_case(io,tag,folder)
    name = tag=="conductive" ? "ambient" : tag
    path = joinpath("examples","wallcht3d",name*".toml")
    data = TOML.parsefile(path)
    if tag=="conductive"
        data["wall"]["conductivity_W_mK"] = 1.2
    end
    result = Fields.solve_wallcht3d(path,data)
    @test result.ok
    @test !result.checks["local_certified"]
    NuriIntegrated.save_table(joinpath(folder,tag*".toml"),result.checks)
    geom = result.g
    cfg = Fields.wall_settings(data)
    offset = Fields.wall_offset(geom,cfg.body)
    mesh = Fields.profile_initial(geom)
    @test isempty(Fields.reflex_vertices(geom))
    joint = [level["thermal"] for level in result.checks["levels"]]
    fixed = Dict{String,Any}[]
    manufactured = Float64[]
    exact = 0.
    for level in 1:3
        if level>1
            mesh = Fields.profile_refine(mesh)
        end
        flow = Fields.shear_level(mesh,geom,result.f,Int[])
        layers = 2^level
        thermal = Fields.wall_temperature(flow,geom,result.f,cfg,offset,layers,96)
        push!(fixed,thermal.row)
        record(io,tag,"fixed96",flow,thermal,geom)
        if level==3
            @test thermal.row==joint[3]
        end
        if tag=="circle"
            radial_test = radial(mesh,0.005)
            exact = radial_test.exact
            push!(manufactured,radial_test.power)
        end
    end
    for steps in (48,192)
        thermal = Fields.wall_temperature(result.final,geom,result.f,cfg,offset,8,steps)
        record(io,tag,"axial",result.final,thermal,geom)
    end
    if tag!="circle"
        for layers in (4,16)
            thermal = Fields.wall_temperature(result.final,geom,result.f,cfg,offset,layers,96)
            record(io,tag,"layers",result.final,thermal,geom)
        end
    end
    for side in ("fluid","solid")
        key = "projected_"*side*"_W_m"
        estimate = result.checks["gradient_extrapolation"][side]
        @test estimate["monotone_contracting"]
        @test estimate["estimate_W_m"] ≈ 2joint[3][key]-joint[2][key]
        same_steps = 2fixed[3][key]-fixed[2][key]
        println(tag," ",side," joint=",estimate["estimate_W_m"]," fixed96=",same_steps)
    end
    if tag=="circle"
        errors = abs.(manufactured./exact.-1)
        corrected = 2manufactured[3]-manufactured[2]
        println("manufactured polygon=",exact," circle=",2pi," values=",manufactured,
            " relative=",errors," p=",log2.(errors[1:2]./errors[2:3])," extrapolated=",corrected)
        @test abs(exact/(2pi)-1)<1e-4
        @test all(diff(errors).<0)
        @test abs(corrected/exact-1)<last(errors)
        # 64각형의 변을 바깥으로 이동시킨 경우의 정확한 외주 길이
        count = length(geom.poly)
        @test count==64
        reference = 50*2count*(0.005sinpi(1/count)+0.001tanpi(1/count))
        println("physical polygon=",reference," ideal=",50*2pi*0.006)
        @test abs(joint[3]["outlet_external_W_m"]/reference-1)<1e-12
        for side in ("fluid","solid")
            values = [row["projected_"*side*"_W_m"] for row in joint]
            estimate = result.checks["gradient_extrapolation"][side]["estimate_W_m"]
            @test abs(estimate-reference)<abs(last(values)-reference)
        end
    end
    flush(stdout)
end

function investigate(folder)
    open(joinpath(folder,"sensitivity.csv"),"w") do io
        println(io,"case,mode,cells,layers,steps,external_W_m,weak_W_m,raw_fluid_W_m,projected_fluid_W_m,raw_solid_W_m,projected_solid_W_m,wall_delta_near_vertices_W_m,wall_delta_rest_W_m,heat_W,balance_relative,contact_relative")
        for tag in ("circle","conductive","ambient")
            run_case(io,tag,folder)
        end
    end
end
@testset "출구 기울기 외삽과 원인 분리" begin
    check_sequence()
    investigate(only(ARGS))
end
