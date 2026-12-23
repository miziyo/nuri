# 작업 502: 작동기 (IL) 4종의 매개변수, 펼친 회로, 독립 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "il_actuators_fixtures.jl"))
using .ILActuatorsFixtures

@testset "502. 작동기 (IL)" begin
    @testset "1. 매개변수와 행정 끝" begin
        single = SingleActingActuatorIL(; piston_area_m2=2e-3, stroke_m=0.2, initial_displacement_m=0.05)
        @test single.chambers[1].displacement_factor == 2e-3
        @test single.chambers[1].initial_displacement == 0.05
        @test (single.hard_stop.lower_bound, single.hard_stop.upper_bound) == (0.0, 0.2)
        @test single.hard_stop.upper_stiffness == 1e10
        @test single.hard_stop.upper_damping == 150
        @test single.hard_stop.initial_position == 0.05
        # 음의 방향은 행정 [−L_s, 0].
        negative = SingleActingActuatorIL(; orientation=:negative, initial_displacement_m=-0.03)
        @test (negative.hard_stop.lower_bound, negative.hard_stop.upper_bound) == (-0.1, 0.0)
        @test negative.chambers[1].orientation == -1
        # 복동 방 B: 방향 −s, 변환기 변위 x − s L_s (V_B = V_dB + S_B (L_s − s x)).
        double = DoubleActingActuatorIL(; piston_area_B_m2=5e-3, initial_displacement_m=0.03)
        @test double.chambers[2].orientation == -1
        @test double.chambers[2].initial_displacement ≈ 0.03 - 0.1
        @test double.chambers[2].displacement_factor == 5e-3
        double_negative = DoubleActingActuatorIL(; orientation=:negative, initial_displacement_m=-0.03)
        @test double_negative.chambers[2].orientation == 1
        @test double_negative.chambers[2].initial_displacement ≈ -0.03 + 0.1
        rotary = SingleActingRotaryActuatorIL()
        @test rotary.hard_stop isa RotationalHardStop
        @test rotary.hard_stop.upper_bound == 5
        @test rotary.hard_stop.upper_stiffness == 1e6
        @test rotary.hard_stop.transition == 1e-3
        double_rotary = DoubleActingRotaryActuatorIL(; volume_displacement_B_m3_rad=2e-4, initial_angle_rad=1)
        @test double_rotary.chambers[2].initial_displacement ≈ 1 - 5
        @test double_rotary.chambers[2].displacement_factor == 2e-4
        @test_throws ArgumentError SingleActingActuatorIL(; initial_displacement_m=0.2)
        @test_throws ArgumentError SingleActingActuatorIL(; initial_displacement_m=-0.01)
        @test_throws ArgumentError SingleActingActuatorIL(; orientation=:up)
        @test_throws ArgumentError DoubleActingRotaryActuatorIL(; stroke_rad=0)
    end

    @testset "2. 펼친 회로" begin
        network = PhysicalNetwork()
        indices = add_component!(network, "act", DoubleActingActuatorIL(), "a", "b", "r", "c")
        @test length(indices) == 3
        @test network.names[indices] == ["act/A", "act/B", "act/stop"]
        @test network.components[indices[3]] isa TranslationalHardStop
        @test_throws ArgumentError add_component!(PhysicalNetwork(), "act", DoubleActingActuatorIL(), "a", "r", "c")
        rotary = PhysicalNetwork()
        indices = add_component!(rotary, "act", SingleActingRotaryActuatorIL(), "a", "r", "c")
        @test rotary.names[indices[1]] == "act/A"
        @test rotary.components[indices[2]] isa RotationalHardStop
    end

    @testset "3. 시험 모델과 기준해" begin
        for name in IL_ACTUATORS_MODELS
            reference = il_actuators_reference(name)
            result = simulate(build_il_actuators_system(name), BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11);
                t_end=IL_ACTUATORS_END_S, n_steps=IL_ACTUATORS_STEPS)
            @test il_actuators_relative_error(result.outputs["net"], reference.outputs) < 1e-5
        end
    end
end

# 작업 502b: TL, G, MA 단동·복동 작동기.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "fluid_actuators_fixtures.jl"))
using .FluidActuatorsFixtures

@testset "502b. 작동기 (TL, G, MA)" begin
    @testset "1. 매개변수" begin
        tl = DoubleActingActuatorTL(; piston_area_B_m2=5e-3, initial_displacement_m=0.03, initial_temperature_B_K=320)
        @test tl.chambers[1] isa NuriNetwork.MechanicalConverterTL
        @test tl.chambers[2].initial_displacement ≈ 0.03 - 0.1
        @test tl.chambers[2].initial_temperature_K == 320
        @test (tl.hard_stop.lower_bound, tl.hard_stop.upper_bound) == (0.0, 0.1)
        gas = SingleActingActuatorG(; orientation=:negative, initial_displacement_m=-0.02, stroke_m=0.3)
        @test gas.chambers[1] isa NuriNetwork.MechanicalConverterG
        @test (gas.hard_stop.lower_bound, gas.hard_stop.upper_bound) == (-0.3, 0.0)
        gas_double = DoubleActingActuatorG(; orientation=:negative, initial_displacement_m=-0.02)
        @test gas_double.chambers[2].initial_displacement ≈ -0.02 + 0.1
        moist = SingleActingActuatorMA(; moist_air=(initial_humidity=0.3,))
        @test moist.chambers[1] isa NuriNetwork.MechanicalConverterMA
        @test_throws ArgumentError SingleActingActuatorTL(; initial_displacement_m=0.2)
        @test_throws ArgumentError DoubleActingActuatorMA(; orientation=:sideways)
    end

    @testset "2. 펼친 회로" begin
        network = PhysicalNetwork()
        indices = add_component!(network, "act", DoubleActingActuatorTL(), "a", "b", "r", "c", "ha", "hb")
        @test network.names[indices] == ["act/A", "act/B", "act/stop"]
        @test_throws ArgumentError add_component!(PhysicalNetwork(), "act", SingleActingActuatorG(), "a", "r", "c")
        single = PhysicalNetwork()
        indices = add_component!(single, "act", SingleActingActuatorMA(), "a", "r", "c", "h")
        @test single.names[indices] == ["act/A", "act/stop"]
    end

    @testset "3. Foundation 부품 직접 연결과 같다" begin
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        for name in ("T1", "G2", "M1")
            outputs(foundation) = fluid_actuators_outputs(name, simulate(build_fluid_actuators_system(name; foundation),
                method; t_end=FLUID_ACTUATORS_END_S, n_steps=FLUID_ACTUATORS_STEPS).outputs["net"])
            actuator_outputs = outputs(false)
            @test actuator_outputs == outputs(true)
            # 피스톤이 위 행정 끝 (0.1 m)에 닿는다.
            @test maximum(actuator_outputs[2, :]) > 0.0995
        end
    end
end

# 작업 502c: 방마다 매질이 다른 복동 작동기 (G-IL, TL-G).
@testset "502c. 작동기 (G-IL, TL-G)" begin
    @testset "1. 매개변수" begin
        gil = DoubleActingActuatorGIL(; initial_displacement_m=0.04, initial_temperature_B_K=310)
        @test gil.chambers[1] isa NuriNetwork.MechanicalConverterIL
        @test gil.chambers[2] isa NuriNetwork.MechanicalConverterG
        @test gil.chambers[2].initial_displacement ≈ 0.04 - 0.1
        @test gil.chambers[2].initial_temperature_K == 310
        tlg = DoubleActingActuatorTLG(; orientation=:negative, initial_displacement_m=-0.05)
        @test tlg.chambers[1] isa NuriNetwork.MechanicalConverterTL
        @test tlg.chambers[2] isa NuriNetwork.MechanicalConverterG
        # 대화 상자 기본값: 행정 0.1 m, S_B 0.01 m².
        @test (tlg.hard_stop.lower_bound, tlg.hard_stop.upper_bound) == (-0.1, 0.0)
        @test abs(tlg.chambers[2].gain) == 0.01
        @test_throws ArgumentError DoubleActingActuatorGIL(; initial_displacement_m=0.5)
    end

    @testset "2. 펼친 회로" begin
        network = PhysicalNetwork()
        indices = add_component!(network, "act", DoubleActingActuatorGIL(), "a", "b", "r", "c", "h")
        @test network.names[indices] == ["act/A", "act/B", "act/stop"]
        @test_throws ArgumentError add_component!(PhysicalNetwork(), "act", DoubleActingActuatorGIL(), "a", "b", "r", "c")
        mixed = PhysicalNetwork()
        indices = add_component!(mixed, "act", DoubleActingActuatorTLG(), "a", "b", "r", "c", "ha", "hb")
        @test mixed.names[indices] == ["act/A", "act/B", "act/stop"]
    end

    @testset "3. Foundation 부품 직접 연결과 같다" begin
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        for name in ("X1", "X2")
            outputs(foundation) = fluid_actuators_outputs(name, simulate(build_fluid_actuators_system(name; foundation),
                method; t_end=FLUID_ACTUATORS_END_S, n_steps=FLUID_ACTUATORS_STEPS).outputs["net"])
            actuator_outputs = outputs(false)
            @test actuator_outputs == outputs(true)
            @test maximum(actuator_outputs[2, :]) > 0.05
        end
    end
end
