# 작업 501 굽은 관 (Pipe Bend (TL), (G), (MA))의 매개변수, 야코비안, 압축성 두 방식의 정상 상태를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "pipe_bends_fixtures.jl"))
using .PipeBendsFixtures

# 굽은 관 하나의 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다.
# 국소 미지수 z = (포트 절점 값 node_count개, 내부 미지수 6개), 상태 x = (p, T_I) 또는 (p, T_I, x_w,I)다.
function pipe_bend_jacobian_mismatches(component, properties, z, x; node_count=4)
    component = NuriNetwork.with_domain_parameters(component, ntuple(_ -> properties, node_count))
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:node_count), (node_count + 1):N, 1:length(x), 1:0, 1:0, 1:0)
    evaluate_at(values, residual, jacobian) = NuriNetwork.evaluate!(residual, jacobian, component, view,
        NuriNetwork.NetworkPoint(values, x, Float64[], 0.0), nothing)
    residual = zeros(N)
    jacobian = zeros(N, N)
    evaluate_at(z, residual, jacobian)
    difference_jacobian = zeros(N, N)
    scratch = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus = zeros(N)
        residual_minus = zeros(N)
        evaluate_at(setindex!(copy(z), z[k] + h, k), residual_plus, scratch)
        evaluate_at(setindex!(copy(z), z[k] - h, k), residual_minus, scratch)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    # 행 크기의 1e-6을 차분 반올림 잡음 바닥으로 더한다. 출구 온도 행의 잔차는 약 300 K라서
    # 반올림 잡음이 300 ε / h ≈ 3e-7 (h = 1e-7)이고, 기체 대류 문턱 근처 ṁ 기울기 (약 5e-4)와 겹친다.
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-6 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 두 저장조 사이 굽은 관 하나를 오래 돌린 뒤 (ṁ, n2의 T)를 반환한다.
function pipe_bend_steady(bend, domain)
    network = PhysicalNetwork()
    if domain == :tl
        area = π * bend.geometry.diameter_m^2 / 4
        add_component!(network, "in", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5,
            reservoir_temperature_K=330, area_m2=area), "n0")
        add_component!(network, "sensor", FlowRateSensorTL(; energy_flow=false), "n0", "n1")
        add_component!(network, "bend", bend, "n1", "n2")
        add_component!(network, "out", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=2e5,
            reservoir_temperature_K=300, area_m2=area), "n2")
        add_component!(network, "pt", PressureTemperatureSensorTL(; pressure=false, temperature=true), "n2")
    else
        area = bend.geometry.area_m2
        add_component!(network, "in", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=1.3e5,
            reservoir_temperature_K=330, area_m2=area), "n0")
        add_component!(network, "sensor", FlowRateSensorG(; energy_flow=false), "n0", "n1")
        add_component!(network, "bend", bend, "n1", "n2")
        add_component!(network, "out", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=1.2e5,
            reservoir_temperature_K=300, area_m2=area), "n2")
        add_component!(network, "pt", PressureTemperatureSensorG(; pressure=false, temperature=true), "n2")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=50.0, n_steps=5)
    return result.outputs["net"][:, end]
end

@testset "501. 굽은 관 (TL, G, MA)" begin
    fixtures = PipeBendsFixtures
    liquid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    gas = NuriNetwork.DEFAULT_GAS

    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError PipeBendTL(; diameter_m=0)
        @test_throws ArgumentError PipeBendTL(; angle_deg=200)
        @test_throws ArgumentError PipeBendTL(; nominal_temperature_K=0)
        @test_throws ArgumentError PipeBendTL(; dynamic_compressibility=2)
        @test_throws ArgumentError PipeBendG(; bend_radius_m=-1)
        @test_throws ArgumentError PipeBendG(; initial_pressure_Pa=0)
        bend = PipeBendTL(; fixtures.B1_BEND1...)
        @test NuriNetwork.component_states(bend) == 2
        @test NuriNetwork.initial_states(bend) == [266658.2142218343, 300.0]
        @test NuriNetwork.initial_states(PipeBendG(; fixtures.B2_BEND1...)) == [1.2e5, 300.0]
        @test_throws ArgumentError PipeBendMA(; angle_deg=0)
        @test_throws ArgumentError PipeBendMA(; condensation_time_constant_s=0)
        @test_throws ArgumentError PipeBendMA(; humidity_spec=:unknown)
        @test NuriNetwork.initial_states(PipeBendMA(; fixtures.B3_BEND1...)) == [1.2e5, 300.0, 0.005]
    end

    @testset "2. 해석 야코비안 = 중심 차분" begin
        x = [2.4e5, 318.0]
        for compressible in (true, false), flow in (0.31, -0.17, 1e-4)
            bend = PipeBendTL(; fixtures.B1_BEND1..., dynamic_compressibility=compressible)
            z = [3.1e5, 331.3, 1.9e5, 302.7, flow, 4.1e4, 321.7, -flow * 0.98, -4.0e4, 306.1]
            @test isempty(pipe_bend_jacobian_mismatches(bend, liquid, z, x))
        end
        x = [1.25e5, 318.0]
        for compressible in (true, false), flow in (0.006, -0.004, 1e-6)
            bend = PipeBendG(; fixtures.B2_BEND1..., dynamic_compressibility=compressible)
            z = [1.3e5, 331.3, 1.2e5, 302.7, flow, 2.1e3, 321.7, -flow * 0.98, -2.0e3, 306.1]
            @test isempty(pipe_bend_jacobian_mismatches(bend, gas, z, x))
        end
        air = NuriNetwork.DEFAULT_MOIST_AIR
        bend = PipeBendMA(; fixtures.B3_BEND1...)
        x = [1.25e5, 318.0, 0.007]
        # 작은 유량은 3e-5다. 열전도 컨덕턴스 (약 7e-8 kg/s)가 차분 걸음 1e-7보다 작아서 1e-6에서는 차분이 부정확하다.
        for flow in (0.006, -0.004, 3e-5)
            z = [1.3e5, 331.3, 0.01, 1.2e5, 302.7, 0.006, flow, 2.1e3, 0.01 * flow, -flow * 0.98, -2.0e3, -0.007 * flow]
            @test isempty(pipe_bend_jacobian_mismatches(bend, air, z, x; node_count=6))
        end
    end

    @testset "3. 정상 상태: 압축성 있음 = 없음" begin
        for (bend, domain) in ((PipeBendTL(; fixtures.B1_BEND1...), :tl), (PipeBendG(; fixtures.B2_BEND1...), :gas))
            parameters = domain == :tl ? fixtures.B1_BEND1 : fixtures.B2_BEND1
            compressible = domain == :tl ? PipeBendTL(; parameters..., dynamic_compressibility=true,
                initial_pressure_Pa=2.5e5) : PipeBendG(; parameters..., dynamic_compressibility=true)
            incompressible = domain == :tl ? PipeBendTL(; parameters..., dynamic_compressibility=false) :
                PipeBendG(; parameters..., dynamic_compressibility=false, nominal_pressure_Pa=1.25e5,
                    nominal_temperature_K=300)
            steady_a = pipe_bend_steady(compressible, domain)
            steady_b = pipe_bend_steady(incompressible, domain)
            @test steady_a[1] > 0
            @test isapprox(steady_a, steady_b; rtol=1e-9)
        end
    end

    @testset "4. 시험 모델 B1, B2 = 독립 기준해" begin
        for name in PIPE_BENDS_MODELS
            reference = pipe_bends_reference(name)
            result = simulate(build_pipe_bends_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
                t_end=PIPE_BENDS_END_S, n_steps=PIPE_BENDS_STEPS)
            @test pipe_bends_relative_error(result.outputs["net"], reference.outputs) < 2e-8
        end
    end
end
