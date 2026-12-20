# 502f 병진 기준점을 이동해도 두 챔버의 길이와 행정 합이 유지되어야 한다.
@testset "502f 위치 기반 직선 작동기" begin
    for model in (SingleActingActuatorILPB, DoubleActingActuatorILPB)
        @test_throws ArgumentError model(; rod_length_m=0.05)
        @test_throws ArgumentError model(; stroke_m=0)
        @test_throws ArgumentError model(; initial_length_m=0.099)
        @test_throws ArgumentError model(; initial_length_m=0.201)
        @test_throws ArgumentError model(; position_output=1)
        @test_throws ArgumentError model(; stiffness_N_m=-1)
        @test_throws ArgumentError model(; friction=true, viscous_N_s_m=-1)
        @test_throws ArgumentError model(; transition_m=0)
        @test_throws ArgumentError model(; environment_pressure_Pa=-1)
        @test_throws ArgumentError model(; dynamic_compressibility="true")
        @test all(name != "position" for (name, _, _) in model().parts)
    end
    @test_throws ArgumentError SingleActingActuatorILPB(; orientation=:unknown)
    @test_throws ArgumentError SingleActingActuatorILPB(; cushion=true, plunger_length_m=0)
    @test_throws ArgumentError DoubleActingActuatorILPB(; cushion_b=true, b_plunger_length_m=0)
    @test_throws ArgumentError DoubleActingActuatorILPB(; piston_area_b_m2=-1)
    @test_throws ArgumentError DoubleActingActuatorILPB(; dead_volume_a_m3=0)
    @test_throws ArgumentError DoubleActingActuatorILPB(; initial_pressure_b_Pa=0)
    for offset in (0.0, 1.75, -1.0), travel in (0.0, 0.025, 0.0625)
        rod = 0.125
        stroke = 0.0625
        span = rod + travel
        # 외부 초기 길이와 내부 초기 길이의 두 경로를 각각 사용한다.
        network = PhysicalNetwork()
        add_component!(network, "base", InitialLengthPB(; length_m=offset), "ground", "b")
        add_component!(network, "span", InitialLengthPB(; length_m=span), "b", "f")
        pair = DoubleActingActuatorILPB(; rod_length_m=rod, stroke_m=stroke, initial_length_m=nothing,
            cushion_a=true, cushion_b=true, position_output=true, friction=true,
            initial_pressure_a_Pa=3e6, initial_pressure_b_Pa=1.2e6)
        add_component!(network, "pair", pair, "af", "bf", "b", "f")
        single = SingleActingActuatorILPB(; orientation=:retraction, rod_length_m=rod, stroke_m=stroke,
            initial_length_m=span, cushion=true, position_output=true)
        add_component!(network, "single", single, "af", "b", "f")
        positions = NuriNetwork.initial_node_displacements(network)
        values = Dict{String,Vector{Float64}}()
        for i in eachindex(network.components)
            component = network.components[i]
            if component isa Union{TranslationalMechanicalConverterILPB,TranslationalMotionSensorPB,
                    CylinderCushionILPB,TranslationalHardStopPB}
                nodes = network.connections[i]
                values[network.names[i]] = initial_states(component, positions[nodes .+ 1])
            end
        end
        @test values["pair/lower_stop"][1] ≈ travel atol=1e-15
        @test values["pair/upper_stop"][1] ≈ stroke - travel atol=1e-15
        @test values["pair/lower_stop"][1] + values["pair/upper_stop"][1] ≈ stroke
        @test values["pair/position"][1] ≈ travel atol=1e-15
        @test values["single/position"][1] ≈ stroke - travel atol=1e-15
        @test values["pair/chamber_a"][1] == 3e6
        @test values["pair/chamber_b"][1] == 1.2e6
        @test -values["pair/chamber_a"][2] ≈ travel atol=1e-15
        @test -values["pair/chamber_b"][2] ≈ stroke - travel atol=1e-15
        @test values["pair/cushion_a"][1] == -values["pair/chamber_a"][2]
        @test values["pair/cushion_b"][1] == -values["pair/chamber_b"][2]
        @test values["single/cushion_a"][1] == -values["single/chamber_a"][2]
        @test values["single/chamber_a"][2] == values["pair/chamber_b"][2]
        add_component!(network, "conflict", InitialLengthPB(; length_m=span + 0.01), "b", "f")
        @test_throws ArgumentError NuriNetwork.initial_node_displacements(network)
    end
end
