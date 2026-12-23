# 작업 310m: Switched Reluctance Machine (3상, 다상)의 식, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "switched_reluctance_fixtures.jl"))

@testset "310m Electrical Switched Reluctance Machine" begin
    @testset "1. 자속 식과 토크" begin
        machine = SwitchedReluctanceMachine()
        @test machine.rotor_poles == 4
        @test machine.stroke_rad ≈ 2pi / 12
        @test SwitchedReluctanceMachine(; phases=4).rotor_poles == 6
        @test machine.inertia_kg_m2 == 0.1
        # 정렬 (θ = 0)에서 f λ_sat = L_max, 비정렬 (N_r θ = π)에서 L_min.
        aligned, aligned_slope = srm_shape(machine, 0.0)
        @test aligned * 0.43 ≈ 0.0046
        @test aligned_slope == 0
        unaligned, _ = srm_shape(machine, pi / 4)
        @test unaligned * 0.43 ≈ 6.7e-4
        # 전류 역함수: λ = λ_sat (1 − exp(−i f)).
        flux_Wb = 0.43 * (1 - exp(-20 * aligned))
        @test srm_current(machine, flux_Wb, aligned) ≈ 20
        @test_throws DomainError srm_current(machine, 0.43, aligned)
        # 음 전류: 기본 (Simscape)은 같은 식을 이어 쓰고 (포화 안 함), :mirror는 홀함수 확장이다.
        @test srm_current(machine, 0.43 * (1 - exp(20 * aligned)), aligned) ≈ -20
        mirror = SwitchedReluctanceMachine(; negative_current=:mirror)
        @test srm_current(mirror, -flux_Wb, aligned) ≈ -20
        @test_throws ArgumentError SwitchedReluctanceMachine(; negative_current=:odd)
        # 토크 = ∂W'/∂θ: 차분과 비교.
        angle = 0.3
        current = 15.0
        coenergy(theta) = begin
            shape, _ = srm_shape(machine, theta)
            0.43 * current - 0.43 / shape * (1 - exp(-current * shape))
        end
        shape, slope = srm_shape(machine, angle)
        step = 1e-6
        @test srm_phase_torque(machine, current, shape, slope) ≈
            (coenergy(angle + step) - coenergy(angle - step)) / (2step) rtol = 1e-7
        @test srm_phase_torque(mirror, -current, shape, slope) ≈ srm_phase_torque(mirror, current, shape, slope)
        negative_coenergy(theta) = begin
            shape_theta, _ = srm_shape(machine, theta)
            -0.43 * current - 0.43 / shape_theta * (1 - exp(current * shape_theta))
        end
        @test srm_phase_torque(machine, -current, shape, slope) ≈
            (negative_coenergy(angle + step) - negative_coenergy(angle - step)) / (2step) rtol = 1e-6
        @test length(port_domains(SwitchedReluctanceMachine(; phases=6))) == 14
        @test_throws ArgumentError SwitchedReluctanceMachine(; phases=2)
        @test_throws ArgumentError SwitchedReluctanceMachine(; aligned_inductance_H=1e-4)
        @test_throws ArgumentError SwitchedReluctanceMachine(; rotor_poles=0)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "m", "type" => "switched_reluctance_machine",
            "nodes" => ["a1", "b1", "c1", "d1", "e1", "a2", "b2", "c2", "d2", "e2", "r", "ground"], "phases" => 5,
            "Nr" => 6, "J" => 0.02, "negative_current" => "mirror")
        component = NuriNetwork.network_component_from_params(params)
        @test component.phases == 5
        @test component.rotor_poles == 6
        @test component.inertia_kg_m2 == 0.02
        @test component.mirror_negative
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalSwitchedReluctanceFixtures.SRM_CASE_NAMES
            case = ElectricalSwitchedReluctanceFixtures.SRM_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSwitchedReluctanceFixtures.srm_reference_outputs(name, times_s)
            system = ElectricalSwitchedReluctanceFixtures.srm_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            output_count = size(result.outputs["net"], 1)
            outputs = result.outputs["net"][ElectricalSwitchedReluctanceFixtures.srm_output_rows(output_count), :]
            @test ElectricalSwitchedReluctanceFixtures.srm_relative_error(outputs, reference) <= 5e-8
        end
    end
end
