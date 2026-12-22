# 작업 310s: Machine Mechanical Power의 매개변수, 토크 식, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "machine_mechanical_power_fixtures.jl"))

@testset "310s Electrical Machine Mechanical Power" begin
    @testset "1. 매개변수" begin
        # 기본값: 555 MVA, 60 Hz, 극쌍 1, H 3.525 s → J = 2 H S/ω_base² = 27531 kg m². 문서 기본 실제 J 27548과는
        # 6e-4 다르다 (문서 H가 반올림된 값, 27548이면 H = 3.5272 s).
        machine = MachineMechanicalPower()
        @test machine.inertia_kg_m2 ≈ 27548 rtol = 1e-3
        # D = D_pu T_base/ω_base ≈ 39.0509 (문서 기본 SI 감쇠와 같다).
        @test machine.damping_N_m_s_rad ≈ 39.0509 rtol = 1e-5
        @test machine.initial_speed_rad_s ≈ 120pi
        @test MachineMechanicalPower(; pole_pairs=2, initialization=:mechanical,
            initial_mechanical_frequency_Hz=10).initial_speed_rad_s ≈ 20pi
        @test MachineMechanicalPower(; input_unit=:per_unit).input_scale_W == 555e6
        @test MachineMechanicalPower(; inertia=:actual, inertia_kg_m2=7).inertia_kg_m2 == 7
        @test_throws ArgumentError MachineMechanicalPower(; convention=:pump)
        @test_throws ArgumentError MachineMechanicalPower(; input_unit=:kW)
        @test_throws ArgumentError MachineMechanicalPower(; inertia=:none)
        @test_throws ArgumentError MachineMechanicalPower(; damping=:none)
        @test_throws ArgumentError MachineMechanicalPower(; initialization=:none)
        @test_throws ArgumentError MachineMechanicalPower(; rated_power_VA=0)
    end

    @testset "2. 토크 식" begin
        machine = MachineMechanicalPower(; rated_power_VA=1e5, rated_frequency_Hz=50, pole_pairs=2)
        peak = 2 * 1e5 / (50pi)
        @test machine_mechanical_torque_N_m(machine, 5e4, 100.0) ≈ 500
        @test machine_mechanical_torque_N_m(machine, 5e4, 10.0) ≈ peak
        @test machine_mechanical_torque_N_m(machine, 5e4, -10.0) ≈ -peak
        @test machine_mechanical_torque_N_m(machine, 5e4, 0.0) ≈ peak
        motor = MachineMechanicalPower(; convention=:motor, rated_power_VA=1e5, rated_frequency_Hz=50, pole_pairs=2)
        @test machine_mechanical_torque_N_m(motor, 5e4, 100.0) ≈ -500
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "m", "type" => "machine_mechanical_power", "nodes" => ["r", "c"],
            "convention" => "motor", "input_unit" => "per_unit", "rated_power_VA" => 1e6)
        machine = NuriNetwork.network_component_from_params(params)
        @test machine.convention_sign == -1
        @test machine.input_scale_W == 1e6
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalMachineMechanicalPowerFixtures.MACHINE_POWER_CASE_NAMES
            case = ElectricalMachineMechanicalPowerFixtures.MACHINE_POWER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalMachineMechanicalPowerFixtures.machine_power_reference_outputs(name, times_s)
            system = ElectricalMachineMechanicalPowerFixtures.machine_power_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalMachineMechanicalPowerFixtures.machine_power_relative_error(result.outputs["net"],
                reference)
            @test error <= 7e-9
        end
    end
end
