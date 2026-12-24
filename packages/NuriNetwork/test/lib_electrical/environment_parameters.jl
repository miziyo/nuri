# 작업 313e: Environment Parameters를 PC 측정 식과 Simscape 기록 (docs/problems/313c-pc-probe.md 7절)에 비교한다.
# 전체 6사례는 benchmarks/lib_electrical/bench_environment_parameters.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "environment_fixtures.jl"))

@testset "313e Environment Parameters" begin
    hot = (temperature_K=350.0, minimum_conductance_S=1e-6)

    @testset "1. 매개변수" begin
        environment = EnvironmentParameters()
        @test environment.temperature_K == 300.15
        @test environment.minimum_conductance_S == 1e-12
        @test port_domains(environment) == (Electrical,)
        @test NuriNetwork.domain_parameter_source(EnvironmentParameters(; temperature_K=350)) ==
              (temperature_K=350.0, minimum_conductance_S=1e-12)
        @test_throws ArgumentError EnvironmentParameters(; temperature_K=0)
        @test_throws ArgumentError EnvironmentParameters(; minimum_conductance_S=-1e-12)
    end

    @testset "2. 부품 다시 만들기" begin
        diode = SpiceDiode(; IS=1e-12, RS=0.5, N=1.2)
        @test NuriNetwork.with_domain_parameters(diode, (nothing, nothing)) === diode
        rebuilt = NuriNetwork.with_domain_parameters(diode, (hot, hot))
        expected = SpiceDiode(; IS=1e-12, RS=0.5, N=1.2, circuit_temperature_K=350, GMIN=1e-6)
        @test rebuilt.saturation_current_A == expected.saturation_current_A
        @test rebuilt.thermal_voltage_V == expected.thermal_voltage_V
        @test rebuilt.minimum_conductance_S == 1e-6
        # 고정 온도 다이오드는 GMIN만 받는다.
        fixed = NuriNetwork.with_domain_parameters(SpiceDiode(; temperature=:fixed, TFIXED=320), (hot, hot))
        @test fixed.thermal_voltage_V == SpiceDiode(; temperature=:fixed, TFIXED=320).thermal_voltage_V
        @test fixed.minimum_conductance_S == 1e-6
        # 다이오드 IS(T) = IS (T/T_m)^(XTI/N) exp((T/T_m − 1) EG/(N V_t)), V_t는 옛 상수.
        thermal_V = 1.3806226e-23 * 350 / 1.6021918e-19
        ratio = 350 / 300.15
        @test rebuilt.saturation_current_A ≈ 1e-12 * ratio^(3 / 1.2) * exp((ratio - 1) * 1.11 / (1.2 * thermal_V))

        resistor = SpiceResistor(; resistance_Ohm=100, first_coefficient_1_K=0.004, second_coefficient_1_K2=1e-5)
        @test resistor.resistance_Ohm == 100
        delta_K = 350 - 300.15
        @test NuriNetwork.with_domain_parameters(resistor, (hot, hot)).resistance_Ohm ≈
              100 * (1 + 0.004 * delta_K + 1e-5 * delta_K^2)

        @test SpiceDCCurrentSource(; current_A=1e-3) isa WaveformCurrentSource
        source = SpiceDCCurrentSource(; current_A=1e-3, minimum_conductance=true)
        @test source isa SpiceDCCurrentSourceGMIN
        @test source.minimum_conductance_S == 1e-12
        @test NuriNetwork.with_domain_parameters(source, (hot, hot)).minimum_conductance_S == 1e-6
    end

    @testset "3. NMOS 온도 보정 (SPICE3 식)" begin
        cold = SpiceNMOS(; VTO=1, KP=2e-3, GAMMA=0.4, PHI=0.6, IS=1e-13).core
        # T = T_m이면 보정하지 않는다 (예전 값 그대로).
        @test cold.phi_V == 0.6
        @test cold.builtin_V == 1 - 0.4 * sqrt(0.6)
        @test cold.beta_A_V2 == 2e-3
        core = NuriNetwork.with_domain_parameters(SpiceNMOS(; VTO=1, KP=2e-3, GAMMA=0.4, PHI=0.6, IS=1e-13).core,
            (hot, hot, hot, hot))
        thermal(T) = 1.3806226e-23 * T / 1.6021918e-19
        gap(T) = 1.16 - 7.02e-4 * T^2 / (T + 1108)
        pb(T) = -2 * thermal(T) * (1.5 * log(T / 300.15) - gap(T) / (2 * thermal(T)) + 1.1150877 / (2 * thermal(300.15)))
        phi = (350 / 300.15) * (0.6 - pb(300.15)) + pb(350)
        @test core.beta_A_V2 ≈ 2e-3 * (350 / 300.15)^-1.5
        @test core.phi_V ≈ phi
        @test core.builtin_V ≈ 1 - 0.4 * sqrt(0.6) + (gap(300.15) - gap(350)) / 2 + (phi - 0.6) / 2
        @test core.bulk_drain_A ≈ 1e-13 * exp(-gap(350) / thermal(350) + gap(300.15) / thermal(300.15))
        @test core.minimum_conductance_S == 1e-6
        # 이중수 미분과 중심 차분 (350 K 코어).
        h = 1e-6
        for point in ((2.5, 3.0, -0.5), (2.5, 0.3, 0.0), (1.4, 1.0, -0.2))
            derivative = spice_mos_channel_A(core, NuriNetwork.seed_duals(point)...)
            for k in 1:3
                plus = collect(point)
                minus = collect(point)
                plus[k] += h
                minus[k] -= h
                difference = (spice_mos_channel_A(core, plus...) - spice_mos_channel_A(core, minus...)) / (2h)
                @test derivative.partials[k] ≈ difference rtol = 1e-5 atol = 1e-12
            end
        end
    end

    @testset "4. 회로 묶음" begin
        function source_network(environment; current_source=SpiceDCCurrentSource(; current_A=1e-3,
                minimum_conductance=true))
            network = PhysicalNetwork()
            add_component!(network, "source", current_source, "a", "ground")
            add_component!(network, "load", SpiceResistor(; resistance_Ohm=1e3), "a", "ground")
            add_component!(network, "v", VoltageSensor(), "a", "ground")
            for (k, component) in enumerate(environment)
                add_component!(network, "environment$k", component, "a")
            end
            return network
        end
        function source_voltage(network)
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network))
            return simulate(system, BDF(); t_end=1e-3, n_steps=1).outputs["net"][1, end]
        end
        # v = I/(1/R + GMIN) (GMIN 1e-3 S면 0.5 V). 블록이 없으면 기본 GMIN 1e-12 S.
        @test source_voltage(source_network([EnvironmentParameters(; minimum_conductance_S=1e-3)])) ≈ 0.5
        @test source_voltage(source_network([])) ≈ 1e-3 / (1e-3 + 1e-12)
        # 한 묶음에 블록이 둘이면 오류다.
        @test_throws ArgumentError NetworkBlock(source_network([EnvironmentParameters(), EnvironmentParameters()]))
        # 블록이 있는 묶음에서 같은 값을 키워드로 직접 주면 오류다.
        conflict = source_network([EnvironmentParameters()];
            current_source=SpiceDCCurrentSource(; current_A=1e-3, minimum_conductance=true, GMIN=1e-9))
        @test_throws ArgumentError NetworkBlock(conflict)
    end

    @testset "5. Simscape 기록: $name" for name in ("en_diode_hot", "en_nmos_hot", "en_resistor_hot")
        solver = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-14)
        errors = ElectricalEnvironmentFixtures.environment_errors(name, solver)[1]
        @test errors.voltage_V <= 1e-12
        @test errors.current <= 1e-9
    end
end

@testset "313e Environment Parameters case file keys" begin
    environment = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "env",
        "type" => "environment_parameters", "nodes" => ["a"], "Temperature" => 350, "GMIN" => 1e-6),
        "environment_parameters")
    @test environment isa EnvironmentParameters
    @test environment.temperature_K == 350
    @test environment.minimum_conductance_S == 1e-6
end
