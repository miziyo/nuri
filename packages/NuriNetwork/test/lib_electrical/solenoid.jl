# 작업 311b: Solenoid의 인덕턴스 맞춤, 힘 식, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "solenoid_fixtures.jl"))

@testset "311b Electrical Solenoid" begin
    @testset "1. 인덕턴스 맞춤" begin
        alpha, beta = solenoid_inductance_constants([7.5, 0.75], [1e-3, 5e-3], 0.05)
        # 두 측정점을 지난다: F = ½ i₀² β/(α + β X)².
        @test 0.5 * 0.05^2 * beta / (alpha + beta * 1e-3)^2 ≈ 7.5
        @test 0.5 * 0.05^2 * beta / (alpha + beta * 5e-3)^2 ≈ 0.75
        @test alpha > 0
        @test_throws ArgumentError solenoid_inductance_constants([7.5, 0.75], [1e-3, 2e-3], 0.05)
        @test_throws ArgumentError Solenoid(; direction=:sideways)
    end

    @testset "2. 힘 식" begin
        # 기본 (Simscape): 첫 상태가 전류다. 정격 전류, 행정 1 mm에서 전자기 힘 −7.5 N, 스프링 +0.8 N.
        solenoid = Solenoid()
        @test solenoid_plunger_force_N(solenoid, 0.05, 1e-3, 0.0)[1] ≈ -7.5 + 0.8
        # 멈춤 안 (x < 0)에서 L'는 x = 0 값이다.
        @test NuriNetwork.solenoid_inductance_slope_H_m(solenoid, -1e-4) == NuriNetwork.solenoid_inductance_slope_H_m(solenoid, 0.0)
        # 예전 방식: 첫 상태가 자속이다.
        solenoid = Solenoid(; frozen_stop_inductance=false)
        flux = 0.05 / (solenoid.alpha + solenoid.beta * 1e-3)
        force, rate = solenoid_plunger_force_N(solenoid, flux, 1e-3, 0.0)
        @test force ≈ -7.5 + 0.8
        @test rate == -1
        @test solenoid.resistance_Ohm ≈ 1000
        # 멈춤 x < 0: −k_c x − λ_c u.
        contact, contact_rate = solenoid_plunger_force_N(solenoid, 0.0, -1e-5, 0.0)
        @test contact ≈ 10 + 200 * 5.01e-3
        @test contact_rate == -501
        @test NuriNetwork.component_states(Solenoid(; plunger_mass_kg=0)) == 2
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "s", "type" => "solenoid", "nodes" => ["p", "n", "c", "r"],
            "direction" => "away", "spring_constant_N_m" => 0)
        solenoid = NuriNetwork.network_component_from_params(params)
        @test solenoid.direction_sign == -1
        @test solenoid.spring_constant_N_m == 0
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalSolenoidFixtures.SOLENOID_CASE_NAMES
            case = ElectricalSolenoidFixtures.SOLENOID_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSolenoidFixtures.solenoid_reference_outputs(name, times_s)
            system = ElectricalSolenoidFixtures.solenoid_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalSolenoidFixtures.solenoid_relative_error(result.outputs["net"], reference) <= 1.1e-10
        end
    end
end
