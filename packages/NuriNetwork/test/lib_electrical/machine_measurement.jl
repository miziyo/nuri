# 작업 312k: Synchronous Machine Field Circuit과 기계 측정 블록의 기준, 등록, 회로망 연결을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "synchronous_machine_field_circuit_fixtures.jl"))

@testset "312k Electrical 계자 회로·기계 측정" begin
    @testset "1. 계자 회로 pu 기준" begin
        si = SynchronousMachineFieldCircuit()
        @test si.voltage_base_V == 1
        @test si.current_base_A == 1
        by_current = SynchronousMachineFieldCircuit(; unit=:pu)
        @test by_current.current_base_A == 1300
        @test by_current.voltage_base_V ≈ 92.9576 rtol = 1e-6
        by_voltage = SynchronousMachineFieldCircuit(; unit=:pu, base_source=:voltage)
        @test by_voltage.voltage_base_V == 92.95
        @test by_voltage.current_base_A ≈ 1300.11 rtol = 1e-5
        @test_throws ArgumentError SynchronousMachineFieldCircuit(; unit=:volt)
        @test_throws ArgumentError SynchronousMachineFieldCircuit(; unit=:pu, base_source=:power)
    end

    @testset "2. 계자 회로 기준해 비교 F2 (DOPRI5)" begin
        fixtures = ElectricalFieldCircuitFixtures
        times_s = collect(range(0.0, 0.1; length=1001))
        reference = fixtures.field_reference_outputs("F2", times_s)
        result = simulate(fixtures.field_case_system("F2"),
            DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=0.1, n_steps=1000)
        @test fixtures.field_relative_error(result.outputs["net"], reference) <= 1e-8
    end

    @testset "3. 측정 블록 식" begin
        meter = MachineMeasurement(; machine=:induction, output=13, rated_power_VA=15e3, rated_voltage_V=220)
        @test NuriNetwork.component_inputs(meter) == 9
        # 평형 3상 전압 (최대 v_base, θ = 0에서 a상 최대) → v_d = 1, v_q = 0, V_t = 1.
        base_V = 220 * sqrt(2 / 3)
        voltages = [base_V, base_V * cos(-2pi / 3), base_V * cos(2pi / 3)]
        values = NuriNetwork.ee_machine_measurements(meter, vcat(voltages, 0.0, zeros(3), 2pi * 60 * 0.9, 0.0), 0.0)
        @test values[3] ≈ 1 atol = 1e-12
        @test values[4] ≈ 0 atol = 1e-12
        @test values[13] ≈ 1 atol = 1e-12
        # 미끄럼 = 1 − 속도.
        @test values[9] ≈ 0.1 atol = 1e-12
        @test_throws ArgumentError MachineMeasurement(; machine=:induction, output=17)
        @test_throws ArgumentError MachineMeasurement(; machine=:dc)
    end

    @testset "4. 회로망 안의 측정 블록과 등록" begin
        params = Dict{String, Any}("name" => "m", "type" => "machine_measurement", "nodes" => String[],
            "machine" => "induction", "output" => 13, "rated_power_VA" => 15e3, "rated_voltage_V" => 220)
        meter = NuriNetwork.network_component_from_params(params)
        @test meter.machine == :induction
        network = PhysicalNetwork()
        add_component!(network, "meter", meter)
        system = BlockSystem()
        base_V = 220 * sqrt(2 / 3)
        inputs = [base_V, base_V * cos(-2pi / 3), base_V * cos(2pi / 3), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        for k in 1:9
            add_block!(system, "u$k", Constant(inputs[k]))
        end
        add_block!(system, "net", NetworkBlock(network))
        for k in 1:9
            connect!(system, ("u$k", 1), ("net", k))
        end
        result = simulate(system, DormandPrince(); t_end=1e-3, n_steps=1)
        # t = 0의 V_t = 1. (t > 0에서는 변환 각이 돌므로 값이 다르다.)
        @test result.outputs["net"][1, 1] ≈ 1 atol = 1e-12
    end
end
