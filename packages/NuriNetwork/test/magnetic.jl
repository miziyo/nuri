# 자기 부품의 포트, 부호, 닫힌 해, 케이스 파일과 종속 상태를 검증한다.

using NuriODE: BDF

include(joinpath(REPO, "benchmarks", "magnetic_fixtures.jl"))
using .MagneticFixtures

function static_magnetic_flux_Wb(component, u=Float64[]; series_reluctance=nothing)
    network = PhysicalNetwork()
    add_component!(network, "drive", MMFSource(; mmf_A=100), "a", "ground")
    add_component!(network, "sensor", FluxSensor(), "a", "b")
    if series_reluctance === nothing
        add_component!(network, "element", component, "b", "ground")
    else
        add_component!(network, "element", component, "b", "c")
        add_component!(network, "series", series_reluctance, "c", "ground")
    end
    y = zeros(1)
    NuriSystem.outputs!(y, NetworkBlock(network), Float64[], u, 0.0)
    return only(y)
end

function static_magnetic_source_mmf_A(source, u)
    network = PhysicalNetwork()
    add_component!(network, "load", FundamentalReluctance(; reluctance_1_H=1e5), "b", "ground")
    add_component!(network, "sensor", MMFSensor(), "b", "ground")
    add_component!(network, "drive", source, "b", "ground")
    y = zeros(1)
    NuriSystem.outputs!(y, NetworkBlock(network), Float64[], u, 0.0)
    return only(y)
end

function magnetic_transformer_network()
    network = PhysicalNetwork()
    add_component!(network, "source", DCVoltageSource(1.0), "e1", "ground")
    add_component!(network, "primary_resistor", Resistor(10.0), "e1", "e2")
    add_component!(network, "primary", ElectromagneticConverter(; turns=100), "e2", "ground", "m1", "ground")
    add_component!(network, "core", FundamentalReluctance(; reluctance_1_H=1e6), "m1", "m2")
    add_component!(network, "secondary", ElectromagneticConverter(; turns=50), "s1", "ground", "m2", "ground")
    add_component!(network, "sensor", CurrentSensor(), "s1", "s2")
    add_component!(network, "load", Resistor(5.0), "s2", "ground")
    return network
end

@testset "024. 자기 블록" begin
    @testset "1. 부품 인터페이스" begin
        magnetic_ports = (Magnetic, Magnetic)
        converter_ports = (Electrical, Electrical, Magnetic, Magnetic)
        # 각 행은 부품, 포트, 내부 미지수, 상태, 입력, 출력, 선형 여부 순이다.
        cases = (
            (FundamentalReluctance(), magnetic_ports, 0, 0, 0, 0, true),
            (FundamentalReluctance(; reluctance_1_H=0), magnetic_ports, 1, 0, 0, 0, true),
            (Reluctance(), magnetic_ports, 0, 0, 0, 0, true),
            (PermanentMagnet(), magnetic_ports, 0, 0, 0, 0, true),
            (VariableReluctance(), magnetic_ports, 1, 0, 1, 0, false),
            (ElectromagneticConverter(), converter_ports, 1, 1, 0, 0, true),
            (MMFSource(), magnetic_ports, 1, 0, 0, 0, true),
            (ControlledMMFSource(), magnetic_ports, 1, 0, 1, 0, true),
            (FluxSource(), magnetic_ports, 0, 0, 0, 0, true),
            (ControlledFluxSource(), magnetic_ports, 0, 0, 1, 0, true),
            (FluxSensor(), magnetic_ports, 1, 0, 0, 1, true),
            (MMFSensor(), magnetic_ports, 0, 0, 0, 1, true),
        )
        for (component, ports, internals, states, inputs, outputs, linear) in cases
            @testset "$(typeof(component)) 내부 미지수 $internals" begin
                @test port_domains(component) == ports
                @test component_internals(component) == internals
                @test component_states(component) == states
                @test component_inputs(component) == inputs
                @test component_outputs(component) == outputs
                @test is_linear(component) == linear
            end
        end
        @test initial_states(ElectromagneticConverter(; initial_flux_Wb=2e-5)) == [2e-5]
        @test NuriNetwork.nominal_across(Magnetic) == 0
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError FundamentalReluctance(; reluctance_1_H=-1)
        @test_throws ArgumentError FundamentalReluctance(; reluctance_1_H=Inf)
        @test_throws ArgumentError Reluctance(; gap_length_m=0)
        @test_throws ArgumentError PermanentMagnet(; parameterization=:br_only)
        @test_throws ArgumentError PermanentMagnet(; coercivity_A_m=-1)
        @test_throws ArgumentError VariableReluctance(; minimum_length_m=-1)
        @test_throws ArgumentError ElectromagneticConverter(; turns=0)
        @test_throws ArgumentError FluxSource(; flux_Wb=NaN)
        params = Dict("type" => "permanent_magnet", "remanent_field_parameters" => "bad")
        @test_throws ArgumentError NuriNetwork.network_component_from_params(params)
        params["remanent_field_parameters"] = "brAndMu"
        @test NuriNetwork.network_component_from_params(params) == PermanentMagnet()
        params["remanent_field_parameters"] = "brAndHc"
        @test NuriNetwork.network_component_from_params(params) == PermanentMagnet(; parameterization=:br_and_hc)
        params["remanent_field_parameters"] = "muAndHc"
        @test NuriNetwork.network_component_from_params(params) == PermanentMagnet(; parameterization=:mu_and_hc)
    end

    @testset "3. 정적 회로의 자속" begin
        gap = Reluctance(; gap_length_m=1e-3, area_m2=1e-4, relative_permeability=2)
        magnet_br_hc = PermanentMagnet(; parameterization=:br_and_hc, coercivity_A_m=9e5)
        magnet_mu_hc = PermanentMagnet(; parameterization=:mu_and_hc, relative_permeability=1.1, coercivity_A_m=8e5)
        variable_gap = VariableReluctance(; area_m2=1e-4)
        clamped_gap = VariableReluctance(; minimum_length_m=1e-3, area_m2=1e-4)
        series_reluctance = FundamentalReluctance(; reluctance_1_H=1e5)
        short = FundamentalReluctance(; reluctance_1_H=0)

        @test isapprox(static_magnetic_flux_Wb(series_reluctance), 1e-3; rtol=1e-12)
        @test isapprox(static_magnetic_flux_Wb(gap), 2.513274122871835e-5; rtol=1e-12)
        @test isapprox(static_magnetic_flux_Wb(PermanentMagnet()), 3.0164933614313464e-5; rtol=1e-12)
        @test isapprox(static_magnetic_flux_Wb(magnet_br_hc), 3.0166666666666667e-5; rtol=1e-12)
        @test isapprox(static_magnetic_flux_Wb(magnet_mu_hc), 2.7818802947537622e-5; rtol=1e-12)
        @test isapprox(static_magnetic_flux_Wb(variable_gap, [2e-3]), 6.2831853071795875e-6; rtol=1e-12)
        @test isapprox(static_magnetic_flux_Wb(clamped_gap, [-1.0]; series_reluctance), 1.2410416718397156e-5; rtol=1e-12)
        @test isapprox(static_magnetic_flux_Wb(variable_gap, [0.0]; series_reluctance), 1e-3; rtol=1e-12)
        @test isapprox(static_magnetic_flux_Wb(short; series_reluctance), 1e-3; rtol=1e-12)
    end

    @testset "4. 원천 부호" begin
        @test isapprox(static_magnetic_source_mmf_A(FluxSource(; flux_Wb=1e-3), Float64[]), 100; rtol=1e-12)
        @test isapprox(static_magnetic_source_mmf_A(ControlledFluxSource(), [1e-3]), 100; rtol=1e-12)
        @test isapprox(static_magnetic_source_mmf_A(ControlledMMFSource(), [50.0]), 50; rtol=1e-12)
        @test isapprox(static_magnetic_source_mmf_A(MMFSource(; mmf_A=50), Float64[]), 50; rtol=1e-12)
    end

    @testset "5. 변환기 상태 미분과 전류" begin
        network = PhysicalNetwork()
        add_component!(network, "voltage", DCVoltageSource(2.0), "e1", "ground")
        add_component!(network, "sensor", CurrentSensor(), "e1", "e2")
        add_component!(network, "coil", ElectromagneticConverter(; turns=100), "e2", "ground", "m1", "ground")
        add_component!(network, "core", FundamentalReluctance(; reluctance_1_H=1e5), "m1", "ground")
        block = NetworkBlock(network)
        x = [1e-4]
        u = Float64[]
        dx = zeros(1)
        y = zeros(1)
        NuriSystem.derivatives!(dx, block, x, u, 0.0)
        NuriSystem.outputs!(y, block, x, u, 0.0)
        @test isapprox(only(dx), -0.02; rtol=1e-12)
        @test isapprox(only(y), -0.1; rtol=1e-12)
    end

    @testset "6. K1 코일의 닫힌 해" begin
        system = build_magnetic_system("K1")
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(system, method; t_end=magnetic_stop_s("K1"), n_steps=100)
        reference = magnetic_reference("K1")
        @test magnetic_relative_error(result.outputs["net"], reference.outputs) <= 5e-8
    end

    @testset "7. 케이스 파일과 API의 결과 일치" begin
        system = build_magnetic_system("K1")
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        api_result = simulate(system, method; t_end=magnetic_stop_s("K1"), n_steps=100)
        case_path = joinpath(REPO, "examples", "system", "magnetic_coil.toml")
        case = load_case(case_path)
        case_result = run_case(case)
        @test case_result.t == api_result.t
        @test case_result.names == api_result.names
        @test case_result.outputs == api_result.outputs
        @test case_result.events == api_result.events

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $case_path`
        expected = "Case: magnetic_coil (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end

    @testset "8. 변압기의 종속 자속" begin
        network = magnetic_transformer_network()
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-16)
        t_end = 7.5e-3
        system, trace = traced_network(network)
        result = simulate(system, method; t_end, n_steps=100)
        @test dependent_count(trace) == 1

        # 코어를 지나는 한 자속에 대해 두 변환기의 포트 부호가 서로 반대다.
        flux_Wb = view(result.outputs["circuit"], 1, :)
        secondary_flux_Wb = view(result.outputs["circuit"], 2, :)
        steady_flux_Wb = 1e-5
        time_constant_s = 1.5e-3
        reference_Wb = steady_flux_Wb .* (1 .- exp.(-result.t ./ time_constant_s))
        @test maximum(abs, flux_Wb + secondary_flux_Wb) <= 1e-12 * steady_flux_Wb
        @test maximum(abs, abs.(flux_Wb) - reference_Wb) <= 1e-9 * steady_flux_Wb

        plain_system = BlockSystem()
        add_block!(plain_system, "circuit", NetworkBlock(network))
        _, _, work = compare_network_paths(plain_system, method, t_end, 100; record_state=true)
        @test work.using_dense
        @test work.dense.reduction !== nothing
    end
end
