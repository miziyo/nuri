# 작업 311a: Piezo Bender의 재료 값, 정적 처짐·막힘 힘, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "piezo_bender_fixtures.jl"))

# 외팔보 (C 끝 고정)에 일정 전압 V₀을 걸고 R 끝을 자유 또는 고정으로 둔 정적 시험 회로.
function piezo_bender_static_system(bender, tip_fixed)
    network = PhysicalNetwork()
    add_component!(network, "source", DCVoltageSource(; voltage_V=180), "p", "ground")
    add_component!(network, "bender", bender, "p", "ground", "ground", "ground", "tf", "rr")
    if tip_fixed
        add_component!(network, "force", ForceSensor(), "tf", "ground")
    else
        add_component!(network, "motion", TranslationalMotionSensor(), "tf", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return simulate(system, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-12); t_end=0.01, n_steps=5)
end

@testset "311a Electrical Piezo Bender" begin
    @testset "1. 재료 값" begin
        material = piezo_bender_material()
        # 데이터시트 기본값의 역산은 문서 재료 기본값과 맞는다.
        @test material.stress_coefficient_C_m2 ≈ 7.5459 rtol = 1e-4
        @test material.young_modulus_Pa ≈ 1.36628e11 rtol = 1e-4
        @test material.permittivity_F_m ≈ 1.38965e-8 rtol = 1e-4
        @test_throws ArgumentError piezo_bender_material(; blocking_force_N=0.414)
        @test_throws ArgumentError piezo_bender_material(; parameterization=:material, permittivity_F_m=1e-12)
        @test_throws ArgumentError PiezoBender(; elements=0)
    end

    @testset "2. 행렬과 고유 진동수" begin
        bender = PiezoBender(; elements=6)
        @test size(bender.stiffness) == (14, 14)
        @test sum(bender.coupling_N_V) ≈ 0 atol = 1e-12
        # 외팔보 첫 고유 진동수 (요소 6개, 고정 자유도 1, 2를 뺌). 질량은 외팔보 상수 1.875 (Simscape 기본)로 구하고,
        # 실제 외팔보 첫 고유값은 β₁L = 1.8751이라 고유 진동수는 391 (1.8751/1.875)² Hz다.
        free = 3:14
        mass = inv(bender.inverse_mass)
        frequencies = sqrt.(sort(real(eigvals(bender.stiffness[free, free], mass[free, free])))) / (2pi)
        @test frequencies[1] ≈ 391 * (1.8751 / 1.875)^2 rtol = 1e-3
    end

    @testset "3. 정적 자유 처짐과 막힘 힘" begin
        free = piezo_bender_static_system(PiezoBender(; elements=2, initial_voltage_V=180, mass_damping_1_s=5000),
            false)
        @test free.outputs["net"][2, end] ≈ 0.233e-3 rtol = 1e-6
        blocked = piezo_bender_static_system(PiezoBender(; elements=2, initial_voltage_V=180,
            mass_damping_1_s=5000), true)
        # 끝을 막는 힘의 크기는 |F_b| = 0.414 N.
        @test abs(blocked.outputs["net"][1, end]) ≈ 0.414 rtol = 1e-6
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "b", "type" => "piezo_bender",
            "nodes" => ["p", "n", "ct", "cr", "rt", "rr"], "elements" => 4, "parameterization" => "material")
        @test NuriNetwork.network_component_from_params(params).dofs == 10
    end

    @testset "5. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalPiezoBenderFixtures.BENDER_CASE_NAMES
            case = ElectricalPiezoBenderFixtures.BENDER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalPiezoBenderFixtures.bender_reference_outputs(name, times_s)
            system = ElectricalPiezoBenderFixtures.bender_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalPiezoBenderFixtures.bender_relative_error(result.outputs["net"], reference) <= 4e-10
        end
    end
end
