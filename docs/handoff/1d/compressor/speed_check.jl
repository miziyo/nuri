# 513a 5번 회로의 속도비 별 MATLAB 초기 상태 재생.
using NuriNetwork
using Test
cycle = SystemLevelRefrigerationCycle2P(; cooling_W=90, cooling_cop=3.5, condenser_Pa=180000,
    evaporator_Pa=105000, mechanical_efficiency=.97, subcooling_K=4, superheat_K=8)
@testset "513a 5번 속도비 대조" begin
    for index in (0, 50, 100, 125)
        filename = "speed_$(lpad(index, 3, '0')).csv"
        row = parse.(Float64, split(strip(read(joinpath(@__DIR__, filename), String)), ','))
        speed, low, high, inlet, outlet, flow, efficiency, power = row
        stage = NuriNetwork.cycle_compressor_point(cycle, low, high, inlet, speed)
        @test speed == index / 100
        @test abs(stage.outlet_J_kg / outlet - 1) < 1e-7
        @test abs(stage.volumetric_efficiency / efficiency - 1) < 1e-7
        if speed == 0
            @test abs(stage.mass_flow_kg_s - flow) < 1e-10
            @test abs(stage.shaft_W - power) < 1e-10
        else
            @test abs(stage.mass_flow_kg_s / flow - 1) < 1e-7
            @test abs(stage.shaft_W / power - 1) < 1e-7
        end
        println("S=$speed power_W=$(stage.shaft_W) measured_W=$power")
    end
end
