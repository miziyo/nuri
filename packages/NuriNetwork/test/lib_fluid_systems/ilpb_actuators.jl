# 작업 502f: 위치 기반 작동기 (IL-PB)의 매개변수, 펼친 부품, 배치 (피스톤 쪽, 방향), 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "ilpb_actuators_fixtures.jl"))
using .ILPBActuatorsFixtures

# 모델 name의 회로에 작동기 actuator를 넣어 푼 출력 (v_F, L, p_A, (p_B)).
function ilpb_outputs(name, actuator)
    system = build_ilpb_actuators_system(name; actuator)
    result = simulate(system, DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11);
        t_end=ILPB_ACTUATORS_END_S, n_steps=ILPB_ACTUATORS_STEPS)
    return result.outputs["net"]
end

@testset "502f. 위치 기반 작동기 (IL-PB)" begin
    @testset "1. 매개변수와 펼친 부품" begin
        @test_throws ArgumentError SingleActingActuatorILPB(; piston_side=:C)
        @test_throws ArgumentError SingleActingActuatorILPB(; orientation=:up)
        @test_throws ArgumentError DoubleActingActuatorILPB(; stroke_m=0)
        @test_throws ArgumentError DoubleActingActuatorILPB(; hard_stop_model=:impact)
        single = SingleActingActuatorILPB()
        @test length(single.chambers) == 1
        @test single.chambers[1][2] == ("B", "piston")
        # 단동은 피스톤 쪽을 B로 줘도 Simscape처럼 배치를 뒤집지 않는다.
        @test SingleActingActuatorILPB(; piston_side=:B).chambers[1][2] == ("B", "piston")
        retraction = SingleActingActuatorILPB(; orientation=:retraction)
        @test retraction.chambers[1][2] == ("piston", "casing_end")
        double = DoubleActingActuatorILPB(; piston_side=:B)
        @test [chamber[2] for chamber in double.chambers] == [("piston", "F"), ("casing_end", "piston")]
        network = PhysicalNetwork()
        @test_throws ArgumentError add_component!(network, "actuator", double, "a", "ground", "f")
        indices = add_component!(network, "actuator", DoubleActingActuatorILPB(; initial_length_m=0.15), "a", "b", "ground", "f")
        # 방 2, 막대·casing 2, 멈춤 2, 시작 길이 1.
        @test length(indices) == 7
    end
    @testset "2. 기준해 대조 (502 L1, L2와 같은 식)" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for name in ILPB_ACTUATORS_MODELS
            result = simulate(build_ilpb_actuators_system(name), method; t_end=ILPB_ACTUATORS_END_S,
                n_steps=ILPB_ACTUATORS_STEPS)
            reference = ilpb_actuators_reference(name)
            @test ilpb_actuators_relative_error(result.outputs["net"], reference.outputs) < 1e-8
        end
    end
    @testset "3. 피스톤 쪽과 방향" begin
        base = ilpb_outputs("P1", ilpb_actuator("P1"))
        double_base = ilpb_outputs("P2", ilpb_actuator("P2"))
        # 복동은 피스톤이 B 쪽이면 배치가 뒤집히지만 L = x + L_rod라 결과가 같다 (풀이기 허용 오차 안에서).
        flipped = ilpb_outputs("P2", DoubleActingActuatorILPB(; piston_side=:B, piston_area_A_m2=1e-3,
            piston_area_B_m2=6e-4, dead_volume_A_m3=1e-5, dead_volume_B_m3=2e-5, stroke_m=0.1, rod_length_m=0.1,
            stiffness_N_m=1e7, damping_N_s_m=1e3, transition_m=1e-4, initial_pressure_A_Pa=101325 + 2e3 * 0.02 / 1e-3))
        @test ilpb_actuators_relative_error(flipped, double_base) < 1e-6
        # 수축 방향이면 방 압력이 L을 줄여 수축 멈춤 (L = L_rod) 쪽으로 간다.
        retraction = ilpb_outputs("P1", SingleActingActuatorILPB(; orientation=:retraction, piston_area_m2=1e-3,
            dead_volume_m3=1e-5, stroke_m=0.1, rod_length_m=0.1, stiffness_N_m=1e7, damping_N_s_m=1e3,
            transition_m=1e-4))
        @test minimum(retraction[2, :]) < 0.1 + 1e-3
        @test maximum(base[2, :]) > 0.12
    end
end
