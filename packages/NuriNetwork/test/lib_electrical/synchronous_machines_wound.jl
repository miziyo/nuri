# 작업 311y: Synchronous Machine Round Rotor, Salient Pole, Model 1.0의 기준값, 정상 상태, 입력 검사, 등록,
# 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "synchronous_machines_wound_fixtures.jl"))
include(joinpath(REPO, "benchmarks", "lib_electrical", "synchronous_machine_model1_fixtures.jl"))

@testset "311y Electrical 계자 권선 동기 기계" begin
    @testset "1. 기준값" begin
        machine = SynchronousMachineRoundRotor()
        # 계자 기준 i_fd,b = L_adu I_fd0, 문서 기본 계자 전압 R_fd I_fd0 = 92.95 V.
        @test machine.field_base_current_A ≈ 1.66 * 1300
        @test machine.field_resistance * machine.field_base_voltage_V / machine.field_base_current_A * 1300 ≈ 92.95 rtol = 1e-3
        @test machine.base_voltage_V ≈ sqrt(2 / 3) * 24e3
        @test machine.base_torque_N_m ≈ 555e6 / (2pi * 60)
        @test NuriNetwork.component_states(machine) == 8
        @test NuriNetwork.component_states(SynchronousMachineSalientPole()) == 7
        @test length(NuriNetwork.port_domains(SynchronousMachineRoundRotor(; zero_sequence=:exclude))) == 7
    end

    @testset "2. 무부하 정상 상태" begin
        # 계자 전류 1/L_adu (pu)의 정상 자속에서 단자 전압 최댓값은 V_b다.
        ladu, lfd = 1.66, 0.165
        fluxes = [1.0, 0.0, (ladu + lfd) / ladu, 1.0, 0.0, 0.0, 0.0]
        machine = SynchronousMachineRoundRotor(; rated_power_VA=1e4, rated_voltage_V=400, frequency_Hz=50,
            pole_pairs=2, initial_fluxes_pu=fluxes)
        network = PhysicalNetwork()
        add_component!(network, "speed", ControlledAngularVelocitySource(), "w", "ground")
        field_V = 0.0006 * machine.field_base_voltage_V / ladu
        add_component!(network, "field", DCVoltageSource(; voltage_V=field_V), "fp", "ground")
        add_component!(network, "machine", machine, "a", "b", "c", "ground", "fp", "ground", "w", "ground")
        for phase in ("a", "b", "c")
            add_component!(network, "load_$phase", Resistor(; resistance_Ohm=1e9), phase, "ground")
        end
        add_component!(network, "voltage_a", VoltageSensor(), "a", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "speed_value", Constant(2pi * 50 / 2))
        connect!(system, ("speed_value", 1), ("net", 1))
        result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=0.04, n_steps=400)
        @test maximum(abs, result.outputs["net"][1, :]) ≈ sqrt(2 / 3) * 400 rtol = 1e-5
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError SynchronousMachineRoundRotor(; zero_sequence=:none)
        @test_throws ArgumentError SynchronousMachineRoundRotor(; Ladu=0)
        @test_throws ArgumentError SynchronousMachineSalientPole(; pole_pairs=0)
        @test_throws ArgumentError SynchronousMachineRoundRotor(; initial_fluxes_pu=[1.0])
        @test_throws ArgumentError SynchronousMachineModel1(; field_mutual_inductance_H=1.0)
        @test_throws ArgumentError SynchronousMachineModel1(; rotor_angle=:x)
    end

    @testset "4. 케이스 파일 등록" begin
        machine = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "m",
            "type" => "synchronous_machine_salient_pole", "nodes" => ["a", "b", "c", "n", "f", "g", "r", "s"],
            "pole_pairs" => 4, "zero_sequence" => "exclude"))
        @test machine.pole_pairs == 4
        @test !machine.zero_sequence
        model1 = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "m",
            "type" => "synchronous_machine_model_1", "nodes" => ["a", "b", "c", "r", "s", "n", "f", "g"],
            "field_resistance_Ohm" => 2))
        @test model1.field_resistance_Ohm == 2
    end

    @testset "5. 기준해 비교" begin
        for name in ("G2", "P2")
            case = ElectricalSynchronousWoundFixtures.SYNCHRONOUS_WOUND_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalSynchronousWoundFixtures.synchronous_wound_reference(name, times_s)
            result = simulate(ElectricalSynchronousWoundFixtures.synchronous_wound_case_system(name),
                BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalSynchronousWoundFixtures.synchronous_wound_relative_error(result.outputs["net"],
                reference) <= 1e-8
        end
        case = ElectricalSynchronousModel1Fixtures.MODEL1_CASES["S2"]
        times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
        reference = ElectricalSynchronousModel1Fixtures.model1_reference("S2", times_s)
        result = simulate(ElectricalSynchronousModel1Fixtures.model1_case_system("S2"),
            DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=case.stop_s, n_steps=case.steps)
        @test ElectricalSynchronousModel1Fixtures.model1_relative_error(result.outputs["net"], reference) <= 1e-8
    end
end

include(joinpath(REPO, "benchmarks", "lib_electrical", "simplified_synchronous_machine_fixtures.jl"))

@testset "312c Electrical Simplified Synchronous Machine" begin
    @testset "1. 매개변수" begin
        machine = SimplifiedSynchronousMachine(; rated_power_VA=1e4, rated_voltage_V=400, frequency_Hz=50,
            parameterization=:pu, resistance_pu=0.05, inductance_pu=0.3)
        # Z_b = 400²/1e4 = 16 Ω.
        @test machine.resistance_Ohm ≈ 0.8
        @test machine.inductance_H ≈ 0.3 * 16 / (2pi * 50)
        @test machine.emf_scale ≈ sqrt(2 / 3) * 400
        @test_throws ArgumentError SimplifiedSynchronousMachine(; parameterization=:x)
        @test_throws ArgumentError SimplifiedSynchronousMachine(; initial_currents_A=[0.0])
        registered = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "m",
            "type" => "simplified_synchronous_machine", "nodes" => ["a", "b", "c", "n", "r", "s"],
            "inductance_H" => 1e-3))
        @test registered.inductance_H == 1e-3
    end

    @testset "2. Simscape·기준해 비교" begin
        for name in ElectricalSimplifiedSynchronousFixtures.SIMPLIFIED_SM_CASE_NAMES
            path = joinpath(REPO, "benchmarks", "data",
                "simscape_lib_electrical_311y_$(ElectricalSimplifiedSynchronousFixtures.SIMPLIFIED_SM_CSV_NAMES[name]).csv")
            data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]])
            result = simulate(ElectricalSimplifiedSynchronousFixtures.simplified_sm_case_system(name),
                DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=0.1, n_steps=1000)
            @test ElectricalSimplifiedSynchronousFixtures.simplified_sm_relative_error(result.outputs["net"],
                data[[2, 5, 8], :]) <= 2e-6
        end
    end
end
