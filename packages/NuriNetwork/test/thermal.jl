# 열 부품의 인터페이스와 정적·동적 해, 명령행, 희소 격자를 검증한다.

include(joinpath(REPO, "benchmarks", "thermal_fixtures.jl"))
using .ThermalFixtures
include(joinpath(REPO, "benchmarks", "system_speed_models.jl"))

function static_thermal_outputs(network, u=Float64[]; linear_solver=:auto)
    block = NetworkBlock(network; linear_solver)
    y = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(y, block, Float64[], u, 0.0)
    return y
end

function thermal_element_network(component)
    network = PhysicalNetwork()
    add_component!(network, "hot", TemperatureSource(; temperature_K=400), "a")
    add_component!(network, "flow", HeatFlowRateSensor(), "a", "b")
    add_component!(network, "element", component, "b", "c")
    add_component!(network, "cold", TemperatureSource(; temperature_K=300), "c")
    return network
end

function thermal_source_outputs(component, source_nodes, resistance_K_W, u=Float64[])
    network = PhysicalNetwork()
    add_component!(network, "source", component, source_nodes...)
    add_component!(network, "temperature", TemperatureSensor(), "b", "ground")
    add_component!(network, "flow", HeatFlowRateSensor(), "b", "load")
    add_component!(network, "resistance", ThermalResistance(; resistance_K_W), "load", "c")
    add_component!(network, "ambient", TemperatureSource(; temperature_K=300), "c")
    return static_thermal_outputs(network, u)
end

function thermal_component_grid(n)
    spacing = 1 / (n + 1)
    resistance = ThermalResistance(; resistance_K_W=spacing^2)
    network = PhysicalNetwork()
    add_component!(network, "ambient", TemperatureSource(; temperature_K=300), "amb")
    for row in 1:n, column in 1:n
        initial_temperature_K = grid_initial_temperature_K(column, row, spacing)
        mass = ThermalMass(; mass_kg=1, specific_heat_J_kg_K=1, initial_temperature_K)
        add_component!(network, "mass_$(column)_$(row)", mass, grid_node_name(column, row))
    end

    # 각 격자점은 네 방향 이웃이나 300 K 경계에 연결한다.
    for row in 1:n, column in 1:n
        node = grid_node_name(column, row)
        if column < n
            add_component!(network, "east_$(column)_$(row)", resistance, node, grid_node_name(column + 1, row))
        end
        if row < n
            add_component!(network, "north_$(column)_$(row)", resistance, node, grid_node_name(column, row + 1))
        end
        if column == 1
            add_component!(network, "west_boundary_$row", resistance, node, "amb")
        end
        if column == n
            add_component!(network, "east_boundary_$row", resistance, node, "amb")
        end
        if row == 1
            add_component!(network, "south_boundary_$column", resistance, node, "amb")
        end
        if row == n
            add_component!(network, "north_boundary_$column", resistance, node, "amb")
        end
    end
    for row in 1:n, column in 1:n
        add_component!(network, "sensor_$(column)_$(row)", TemperatureSensor(),
            grid_node_name(column, row), "ground")
    end
    system = BlockSystem()
    add_block!(system, "grid", NetworkBlock(network; linear_solver=:auto))
    return system
end

@testset "열 부품" begin
    @testset "1. 부품 인터페이스" begin
        one_port = (Thermal,)
        two_ports = (Thermal, Thermal)
        # 열은 포트, 내부 미지수, 상태, 입력, 출력, 선형 여부 순이다.
        fixtures = (
            (ThermalMass(), one_port, 1, 1, 0, 0, true),
            (ThermalResistance(), two_ports, 0, 0, 0, 0, true),
            (ThermalResistance(; resistance_K_W=0), two_ports, 1, 0, 0, 0, true),
            (ThermalResistance(; resistance_K_W=Inf), two_ports, 0, 0, 0, 0, true),
            (ConductiveHeatTransfer(), two_ports, 0, 0, 0, 0, true),
            (ConductiveHeatTransfer(; conductivity_type=:variable), two_ports, 0, 0, 1, 0, false),
            (ConductiveHeatTransfer(; conductivity_type=:tabulated), two_ports, 0, 0, 0, 0, false),
            (ConvectiveHeatTransfer(), two_ports, 0, 0, 0, 0, true),
            (ConvectiveHeatTransfer(; coefficient_type=:variable), two_ports, 0, 0, 1, 0, false),
            (RadiativeHeatTransfer(), two_ports, 0, 0, 0, 0, false),
            (VariableThermalResistance(), two_ports, 1, 0, 1, 0, false),
            (PerfectInsulator(), one_port, 0, 0, 0, 0, true),
            (InfiniteThermalResistance(), two_ports, 0, 0, 0, 0, true),
            (HeatFlowRateSensor(), two_ports, 1, 0, 0, 1, true),
            (TemperatureSensor(), two_ports, 0, 0, 0, 1, true),
            (HeatFlowRateSource(), two_ports, 0, 0, 0, 0, true),
            (ControlledHeatFlowRateSource(), two_ports, 0, 0, 1, 0, true),
            (TemperatureSource(), one_port, 1, 0, 0, 0, true),
            (ControlledTemperatureSource(), two_ports, 1, 0, 1, 0, true),
        )
        for (component, domains, internals, states, inputs, outputs, linear) in fixtures
            @testset "$(typeof(component))" begin
                @test port_domains(component) == domains
                @test component_internals(component) == internals
                @test component_states(component) == states
                @test component_inputs(component) == inputs
                @test component_outputs(component) == outputs
                @test is_linear(component) === linear
                @test component_guards(component) == 0
            end
        end
        @test initial_states(ThermalMass()) == [300.0]
    end

    @testset "2. 생성자와 CLI 매개변수 검사" begin
        @test_throws ArgumentError ThermalMass(; mass_kg=0)
        @test_throws ArgumentError ThermalMass(; initial_temperature_K=-1)
        @test_throws ArgumentError ThermalResistance(; resistance_K_W=-1)
        @test_throws ArgumentError ThermalResistance(; resistance_K_W=NaN)
        @test_throws ArgumentError ConductiveHeatTransfer(; geometry=:cylindrical,
            inner_diameter_m=0.1, outer_diameter_m=0.1)
        @test_throws ArgumentError ConductiveHeatTransfer(; conductivity_type=:tabulated,
            table_temperatures_K=[300.0, 300.0], table_conductivities_W_m_K=[1.0, 2.0])
        @test_throws ArgumentError ConductiveHeatTransfer(; conductivity_type=:fixed)
        @test_throws ArgumentError ConvectiveHeatTransfer(; coefficient_W_m2_K=0)
        @test_throws ArgumentError RadiativeHeatTransfer(; area_m2=Inf)
        @test_throws ArgumentError VariableThermalResistance(; minimum_resistance_K_W=-1)
        @test_throws ArgumentError TemperatureSource(; temperature_K=NaN)
        @test_throws ArgumentError NuriNetwork.network_component_from_params(Dict(
            "type" => "conductive_heat_transfer", "thermal_type" => "tabulated", "temp_TLU" => [300.0]))
        @test_throws ArgumentError NuriNetwork.network_component_from_params(Dict(
            "type" => "conductive_heat_transfer", "th_cond_TLU" => ["1", "2"]))
        @test NuriNetwork.network_component_from_params(Dict(
            "type" => "thermal_resistance", "resistance" => Inf)).resistance_K_W == Inf
    end

    @testset "3. 정적 열유량" begin
        variable_convection = ConvectiveHeatTransfer(; coefficient_type=:variable, area_m2=0.5)
        fixtures = (
            (ConvectiveHeatTransfer(; area_m2=0.5, coefficient_W_m2_K=20), Float64[], 1000.0),
            (variable_convection, [20.0], 1000.0),
            (variable_convection, [0.0], 0.05),
            (ConductiveHeatTransfer(; conductivity_W_m_K=200, area_m2=1e-3, thickness_m=0.02),
                Float64[], 1000.0),
            (ConductiveHeatTransfer(; geometry=:cylindrical, conductivity_W_m_K=0.5),
                Float64[], 453.23601418271943),
            (ConductiveHeatTransfer(; conductivity_type=:variable, area_m2=1e-3, thickness_m=0.02),
                [1.0], 50.0),
            (ConductiveHeatTransfer(; conductivity_type=:tabulated, area_m2=0.01, thickness_m=0.05),
                Float64[], 7910.866141732284),
            (ConductiveHeatTransfer(; conductivity_type=:tabulated, geometry=:cylindrical),
                Float64[], 358180.8272806358),
            (RadiativeHeatTransfer(; area_m2=0.1, coefficient_W_m2_K4=4.536e-8), Float64[], 79.38),
            (ThermalResistance(; resistance_K_W=0.2), Float64[], 500.0),
            (ThermalResistance(; resistance_K_W=Inf), Float64[], 0.0),
            (InfiniteThermalResistance(), Float64[], 0.0),
            (VariableThermalResistance(), [0.25], 400.0),
            (VariableThermalResistance(; minimum_resistance_K_W=0.5), [-1.0], 200.0),
        )
        for (component, u, expected_W) in fixtures
            @testset "$(typeof(component)) $expected_W W" begin
                actual_W = only(static_thermal_outputs(thermal_element_network(component), u))
                @test isapprox(actual_W, expected_W; rtol=1e-12)
            end
        end
    end

    @testset "4. 원천과 센서의 부호" begin
        source = HeatFlowRateSource(; heat_flow_W=50)
        @test isapprox(thermal_source_outputs(source, ("ground", "b"), 2.0)[1], 400.0; rtol=1e-12)
        @test isapprox(thermal_source_outputs(source, ("b", "ground"), 2.0)[1], 200.0; rtol=1e-12)
        controlled_flow = ControlledHeatFlowRateSource()
        @test isapprox(thermal_source_outputs(controlled_flow, ("ground", "b"), 2.0, [50.0])[1],
            400.0; rtol=1e-12)
        controlled_temperature = ControlledTemperatureSource()
        outputs = thermal_source_outputs(controlled_temperature, ("ground", "b"), 1.0, [350.0])
        @test isapprox(outputs[1], 350.0; rtol=1e-12)
        @test isapprox(outputs[2], 50.0; rtol=1e-12)
        @test isapprox(thermal_source_outputs(controlled_temperature, ("b", "ground"), 1.0, [50.0])[1],
            -50.0; rtol=1e-12)

        network = PhysicalNetwork()
        add_component!(network, "hot", TemperatureSource(; temperature_K=400), "a")
        add_component!(network, "flow", HeatFlowRateSensor(), "a", "probe")
        add_component!(network, "join", ThermalResistance(; resistance_K_W=0), "probe", "b")
        add_component!(network, "resistance", ThermalResistance(; resistance_K_W=1), "b", "c")
        add_component!(network, "cold", TemperatureSource(; temperature_K=300), "c")
        add_component!(network, "absolute", TemperatureSensor(), "b", "ground")
        add_component!(network, "difference", TemperatureSensor(), "a", "c")
        expected = [100.0, 400.0, 100.0]
        outputs = static_thermal_outputs(network)
        for i in eachindex(expected)
            @test isapprox(outputs[i], expected[i]; rtol=1e-12)
        end
        add_component!(network, "insulator", PerfectInsulator(), "b")
        @test static_thermal_outputs(network) == outputs
    end

    @testset "5. H1·H6과 복사 차폐" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(build_thermal_system("H1"), method; t_end=thermal_stop_s("H1"), n_steps=100)
        reference = thermal_reference("H1")
        @test thermal_relative_error(result.outputs["net"][:, end:end], reference.outputs[:, end:end]) <= 1e-9

        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        result = simulate(build_thermal_system("H6"), method; t_end=thermal_stop_s("H6"), n_steps=100)
        # 023 B1에서 H6 BDF rtol 1e-8의 닫힌 해 대비 오차 한계는 5e-8이다.
        @test thermal_relative_error(result.outputs["net"], thermal_reference("H6").outputs) <= 5e-8

        network = PhysicalNetwork()
        radiation = RadiativeHeatTransfer(; area_m2=1, coefficient_W_m2_K4=1e-8)
        add_component!(network, "hot", TemperatureSource(; temperature_K=400), "a")
        add_component!(network, "radiation_hot", radiation, "a", "shield")
        add_component!(network, "radiation_cold", radiation, "shield", "c")
        add_component!(network, "cold", TemperatureSource(; temperature_K=300), "c")
        add_component!(network, "sensor", TemperatureSensor(), "shield", "ground")
        expected_K = ((400.0^4 + 300.0^4) / 2)^(1 / 4)
        for linear_solver in (:dense, :sparse)
            actual_K = only(static_thermal_outputs(network; linear_solver))
            @test isapprox(actual_K, expected_K; rtol=1e-12)
        end
    end

    @testset "6. H1 케이스 파일과 API의 결과 일치" begin
        system = build_thermal_system("H1")
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
        api_result = simulate(system, method; t_end=300.0, n_steps=100)
        case_path = joinpath(REPO, "examples", "system", "thermal_mass_convection.toml")
        case = load_case(case_path)
        case_result = run_case(case)
        @test case_result.t == api_result.t
        @test case_result.names == api_result.names
        @test case_result.outputs == api_result.outputs
        @test case_result.events == api_result.events

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $case_path`
        expected = "Case: thermal_mass_convection (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end

    @testset "7. 열 격자 희소 경로와 정확도" begin
        n = 30
        system = thermal_component_grid(n)
        @test only(system.blocks).linear_solver isa SparseNetworkSolver
        method = BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-6)
        result = simulate(system, method; t_end=0.1, n_steps=1)
        reference_result = simulate(heat_grid_system(n), method; t_end=0.1, n_steps=1)
        @test size(result.outputs["grid"], 1) == n^2
        @test abs(heat_grid_scd(result, n) - heat_grid_scd(reference_result, n)) <= 0.02
    end
end
