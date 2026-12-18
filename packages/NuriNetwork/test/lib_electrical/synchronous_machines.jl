# 작업 310b·310e: PMSM, Synchronous Reluctance Machine, BLDC의 매개변수 변환, 포트, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "synchronous_machines_fixtures.jl"))

@testset "310b·310e Electrical PMSM·Synchronous Reluctance Machine·BLDC" begin
    @testset "1. 매개변수와 포트" begin
        # L_d = L_s + M_s + 1.5 L_m, L_q = L_s + M_s − 1.5 L_m, L_0 = L_s − 2 M_s.
        @test all(synchronous_machine_dq_inductances(:self_mutual, 0, 0, 0, 2.5e-3, -3e-4, 1e-3) .≈
            (3.05e-3, 3.95e-3, 5e-4))
        @test PMSM(; flux_spec=:torque_constant, torque_constant_N_m_A=0.18).flux_linkage_Wb ≈ 0.03
        @test PMSM(; flux_spec=:back_emf, back_emf_constant_V_s_rad=0.24, pole_pairs=4).flux_linkage_Wb ≈ 0.06
        @test PMSM(; rotor_angle=:q_axis).angle_offset_rad ≈ -pi / 2
        @test SynchronousReluctanceMachine().flux_linkage_Wb == 0
        @test length(port_domains(PMSM())) == 6
        @test length(port_domains(PMSM(; zero_sequence=:exclude))) == 5
        delta = PMSM(; winding=:delta)
        @test length(port_domains(delta)) == 5
        @test component_states(delta) == 5
        @test component_states(PMSM(; zero_sequence=:exclude)) == 4
        @test initial_states(PMSM(; initial_speed_rad_s=10, initial_angle_rad=0.2)) == [0, 0, 0, 10, 0.2]
        @test_throws ArgumentError PMSM(; winding=:zigzag)
        @test_throws ArgumentError PMSM(; pole_pairs=0)
        @test_throws ArgumentError PMSM(; stator_spec=:self_mutual, inductance_fluctuation_H=-2e-4)
        @test_throws ArgumentError PMSM(; rotor_angle=:x_axis)
        # 기본 BLDC 사다리꼴은 문서 기본 표 (θ 0, 7.5, 22.5, 37.5, 52.5, 60°, h 0.1528)와 같다.
        bldc = BLDC()
        @test rad2deg.(bldc.pm_angles_rad) ≈ [0, 7.5, 22.5, 37.5, 52.5, 60]
        @test bldc.pm_slopes_Wb_rad[2] ≈ -0.1528 atol = 1e-4
        @test bldc.flux_linkage_Wb == 0
        @test BLDC(; emf_profile=:max_emf).pm_slopes_Wb_rad[4] ≈ 9.6 / (600pi / 30)
        @test_throws ArgumentError BLDC(; flat_angle_rad=pi / 6)
        @test_throws ArgumentError BLDC(; emf_profile=:slope_table, table_angles_deg=[0, 10, 50])
        @test_throws ArgumentError BLDC(; emf_profile=:sine)
    end

    @testset "2. 케이스 파일 등록" begin
        pmsm = Dict{String, Any}("name" => "m", "type" => "pmsm", "nodes" => ["a", "b", "c", "r", "g"],
            "winding" => "delta", "N" => 4, "PM" => 0.05)
        component = NuriNetwork.network_component_from_params(pmsm)
        @test component.winding == :delta
        @test component.pole_pairs == 4
        synrm = Dict{String, Any}("name" => "s", "type" => "synchronous_reluctance_machine",
            "nodes" => ["a", "b", "c", "r", "g"], "zero_sequence" => "exclude", "Rs" => 0.2)
        @test NuriNetwork.network_component_from_params(synrm).resistance_Ohm == 0.2
        bldc = Dict{String, Any}("name" => "b", "type" => "bldc", "nodes" => ["a", "b", "c", "r", "g", "n"],
            "emf_profile" => "max_emf", "E_max" => 12)
        @test NuriNetwork.network_component_from_params(bldc).pm_slopes_Wb_rad[4] ≈ 12 / (600pi / 30)
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalSynchronousMachinesFixtures.MACHINE_CASE_NAMES
            case = ElectricalSynchronousMachinesFixtures.MACHINE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSynchronousMachinesFixtures.machine_reference_outputs(name, times_s)
            system = ElectricalSynchronousMachinesFixtures.machine_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            # BLDC는 사다리꼴 꺾인 점 때문에 DOPRI5 오차가 크다 (벤치 주석).
            limit = startswith(name, "B") ? 1.2e-7 : 1e-8
            @test ElectricalSynchronousMachinesFixtures.machine_relative_error(outputs, reference) <= limit
        end
    end
end
