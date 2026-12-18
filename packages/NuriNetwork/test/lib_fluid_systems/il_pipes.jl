# 작업 501c Fluids Pipe (IL)의 매개변수, 단면, 야코비안, 정상 유량 (분할, 관성, 압축성 방식)을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "il_pipes_fixtures.jl"))
using .ILPipesFixtures

# 관 하나의 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다. z = (p_A, p_B, 내부 미지수), x는 상태다.
function il_pipe_jacobian_mismatches(component, z, x)
    fluid = NuriNetwork.IsothermalLiquidFluid(; ILPipesFixtures.IL_PIPES_FLUID...)
    component = NuriNetwork.with_domain_parameters(component, (fluid, fluid))
    N = length(z)
    view = NuriNetwork.LocalView([1, 2], 3:N, 1:length(x), 1:0, 1:0, 1:0)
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
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 3 bar에서 2 bar로 흐르는 관 하나의 마지막 시각 유량.
function il_pipe_steady_flow(pipe; t_end=20.0)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; ILPipesFixtures.IL_PIPES_FLUID...), "n0")
    add_component!(network, "inlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5), "n0")
    add_component!(network, "sensor", FlowRateSensorIL(), "n0", "n1")
    add_component!(network, "pipe", pipe, "n1", "n2")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=2e5), "n2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end, n_steps=4)
    return result.outputs["net"][1, end]
end

@testset "501c. Fluids 관 (IL)" begin
    @testset "1. 매개변수 검사와 단면" begin
        @test_throws ArgumentError FluidsPipeIL(; segments=0)
        @test_throws ArgumentError FluidsPipeIL(; segments=1.5)
        @test_throws ArgumentError FluidsPipeIL(; geometry=:hexagon)
        @test_throws ArgumentError FluidsPipeIL(; geometry=:annular, inner_diameter_m=0.1, outer_diameter_m=0.05)
        @test_throws ArgumentError FluidsPipeIL(; geometry=:triangular, vertex_angle_deg=180)
        @test_throws ArgumentError FluidsPipeIL(; friction=:darcy)
        @test_throws ArgumentError FluidsPipeIL(; fluid_inertia=true, dynamic_compressibility=false)
        @test_throws ArgumentError FluidsPipeIL(; segments=3, initial_pressure_Pa=[2e5, 2e5])
        @test_throws ArgumentError FluidsPipeIL(; reynolds_table=[1e3, 500], friction_factor_table=[0.1, 0.1])
        @test_throws ArgumentError FluidsPipeIL(; nominal_mass_flow_kg_s=[0.1], nominal_pressure_drop_Pa=[1e3, 2e3])
        section(geometry; kw...) = NuriNetwork.fluids_pipe_cross_section(geometry; kw...)
        @test all(section(:circular; diameter_m=0.02) .≈ (π * 1e-4, 0.02))
        @test all(section(:annular; inner_diameter_m=0.01, outer_diameter_m=0.03) .≈ (π * 8e-4 / 4, 0.02))
        @test all(section(:rectangular; width_m=0.02, height_m=0.01) .≈ (2e-4, 0.04 / 3))
        # 원과 같은 타원은 원과 같다. 정삼각형 (60°)은 D_h = l/√3.
        @test all(section(:elliptical; major_axis_m=0.02, minor_axis_m=0.02) .≈ (π * 1e-4, 0.02))
        @test all(section(:triangular; side_length_m=0.03, vertex_angle_deg=60) .≈ (0.03^2 * sqrt(3) / 4, 0.03 / sqrt(3)))
        pipe = FluidsPipeIL(; segments=3, fluid_inertia=true, initial_pressure_Pa=[3e5, 2e5, 1e5], initial_mass_flow_kg_s=0.2)
        @test NuriNetwork.initial_states(pipe) == [3e5, 2e5, 1e5, 0.2, 0.2, 0.2, 0.2]
        @test NuriNetwork.component_internals(pipe) == 0
        # 공칭 계수는 최소 제곱: Δp = K ṁ²에 두 점 (0.1, 1e3), (1, 1e4)을 맞춘다.
        nominal = FluidsPipeIL(; friction=:nominal)
        @test nominal.half_nominal_coefficient ≈ (1e3 * 0.01 + 1e4) / (1e-4 + 1) / 2
    end

    @testset "2. 해석 야코비안 = 중심 차분" begin
        for kw in ((; friction=:haaland), (; friction=:tabulated, local_resistance=:loss_coefficient),
                (; friction=:nominal)), flow in (0.4, -0.25, 1e-3)
            compressible = FluidsPipeIL(; P1_PIPE1..., kw...)
            z = [3.4e5, 1.9e5, flow, 0.9 * flow, 0.8 * flow, 0.7 * flow]
            @test isempty(il_pipe_jacobian_mismatches(compressible, z, [3e5, 2.6e5, 2.1e5]))
            rigid = FluidsPipeIL(; P1_PIPE1..., kw..., segments=1, initial_pressure_Pa=2e5, dynamic_compressibility=false)
            @test isempty(il_pipe_jacobian_mismatches(rigid, [3.4e5, 1.9e5, flow], Float64[]))
        end
    end

    @testset "3. 정상 유량: 분할, 관성, 압축성 방식이 같다" begin
        base = (; length_m=10, diameter_m=0.02, elevation_gain_m=2.0, initial_pressure_Pa=2.5e5)
        rigid = il_pipe_steady_flow(FluidsPipeIL(; base..., dynamic_compressibility=false))
        @test rigid > 0
        @test il_pipe_steady_flow(FluidsPipeIL(; base...)) ≈ rigid rtol = 1e-9
        @test il_pipe_steady_flow(FluidsPipeIL(; base..., fluid_inertia=true)) ≈ rigid rtol = 1e-9
        three = il_pipe_steady_flow(FluidsPipeIL(; base..., segments=3))
        # 분할마다 밀도가 달라 1e-5 정도 다르다.
        @test three ≈ rigid rtol = 1e-4
        # 관성이 있으면 분할 사이 진동이 천천히 줄어 20 s에 1e-9 정도 남는다.
        @test il_pipe_steady_flow(FluidsPipeIL(; base..., segments=3, fluid_inertia=true)) ≈ three rtol = 1e-8
    end

    @testset "4. 시험 모델 P1 = 독립 기준해" begin
        reference = il_pipes_reference()
        result = simulate(build_il_pipes_system(), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
            t_end=IL_PIPES_END_S, n_steps=IL_PIPES_STEPS)
        @test il_pipes_relative_error(result.outputs["net"], reference.outputs) < 3e-9
    end
end
