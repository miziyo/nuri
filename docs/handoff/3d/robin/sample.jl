# 기존 직사각형 예제와 test_wall.jl의 역방향 냉각 및 두꺼운 벽 변형.
using Test, TOML, LinearAlgebra
include(joinpath(pwd(),"run.jl"))
const Fields = NuriIntegrated.F

function sample(io,tag)
    path = "examples/wallcht3d/ambient.toml"
    data = TOML.parsefile(path)
    if tag=="cooling"
        data["external"]["ambient_K"] = 290.
        data["fluid"]["pressure_drop_Pa"] = -0.16
        data["fluid"]["allow_reverse"] = true
    elseif tag=="thick"
        data["wall"]["thickness_m"] = 0.0015
    end
    geom = Fields.profile_geometry(joinpath(dirname(path),data["cad"]["stl"]),data["cad"])
    fluid = Fields.profile_conditions(data["fluid"])
    settings = Fields.wall_settings(data)
    offset = Fields.wall_offset(geom,settings.body)
    mesh = Fields.profile_initial(geom)
    for level in 1:3
        if level>1
            mesh = Fields.profile_refine(mesh)
        end
        flow = Fields.shear_level(mesh,geom,fluid,Int[])
        @test sign(flow.row["flow_m3_s"])==(tag=="cooling" ? -1 : 1)
        # 기존 동시 세분, 축 96 고정, 최세 단면에서 축만 세분하는 세 묶음의 합집합.
        for steps in (level==3 ? (48,96,192) : (24*2^(level-1),96))
            thermal = Fields.wall_temperature(flow,geom,fluid,settings,offset,2^level,steps)
            row = thermal.row
            @test row["max_balance_relative"]<=1e-8
            @test row["max_contact_relative"]<=1e-8
            @test row["max_linear_relative"]<=1e-10
            @test row["projection_relative"]<1e-10
            @test abs(row["enthalpy_change_W"]/row["heat_input_W"]-1)<1e-8
            @test abs(row["outlet_interface_W_m"]/row["outlet_external_W_m"]-1)<1e-8
            println(io,join((tag,level,length(mesh.cells),2^level,steps,geom.L/steps,
                flow.row["flow_m3_s"],row["outlet_external_W_m"],row["projected_solid_W_m"],
                row["midwall_W_m"],row["heat_input_W"],row["max_balance_relative"],
                row["max_contact_relative"],row["max_linear_relative"]),","))
            flush(io)
        end
    end
end
@testset "기존 WallCHT3D 대류와 냉각" begin
    open(only(ARGS),"w") do io
        println(io,"case,level,cells,layers,steps,ds_m,flow_m3_s,external_W_m,projection_W_m,midwall_W_m,heat_W,balance_relative,contact_relative,linear_relative")
        for tag in ("ambient","cooling","thick")
            sample(io,tag)
        end
    end
end
