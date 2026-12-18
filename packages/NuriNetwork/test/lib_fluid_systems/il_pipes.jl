# 작업 501c, 501d Fluids Pipe (IL)의 매개변수, 단면, 벽 법칙, 야코비안, 정상 유량 (분할, 관성, 압축성, 벽, EL·G 입력)을 검증한다.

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

# 입구 inlet_Pa에서 출구 outlet_Pa로 (기본 3 bar → 2 bar) 흐르는 관 하나의 마지막 시각 유량. inputs는 관의 신호 입력 상수 (EL, G 순서)다.
function il_pipe_steady_flow(pipe; t_end=20.0, inputs=(), inlet_Pa=3e5, outlet_Pa=2e5)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; ILPipesFixtures.IL_PIPES_FLUID...), "n0")
    add_component!(network, "inlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_Pa), "n0")
    add_component!(network, "sensor", FlowRateSensorIL(), "n0", "n1")
    add_component!(network, "pipe", pipe, "n1", "n2")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_Pa), "n2")
    system = BlockSystem()
    for (k, value) in enumerate(inputs)
        add_block!(system, "c$k", NuriSystem.Constant(value))
    end
    add_block!(system, "net", NetworkBlock(network))
    for k in eachindex(inputs)
        connect!(system, ("c$k", 1), ("net", k))
    end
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
        # a = 3, b = 1 (x = 1/2): D_h = 2·3·(64 − 4)/(4·(64 − 3/16)).
        @test all(section(:elliptical; major_axis_m=3, minor_axis_m=1) .≈ (3π / 4, 360 / (4 * (64 - 3 / 16))))
        @test all(section(:triangular; side_length_m=0.03, vertex_angle_deg=60) .≈ (0.03^2 * sqrt(3) / 4, 0.03 / sqrt(3)))
        pipe = FluidsPipeIL(; segments=3, fluid_inertia=true, initial_pressure_Pa=[3e5, 2e5, 1e5], initial_mass_flow_kg_s=0.2)
        @test NuriNetwork.initial_states(pipe) == [3e5, 2e5, 1e5, 0.2, 0.2, 0.2, 0.2]
        @test NuriNetwork.component_internals(pipe) == 0
        # 공칭 계수는 최소 제곱: Δp = K ṁ²에 두 점 (0.1, 1e3), (1, 1e4)을 맞춘다.
        nominal = FluidsPipeIL(; friction=:nominal)
        @test nominal.half_nominal_coefficient ≈ (1e3 * 0.01 + 1e4) / (1e-4 + 1) / 2
        @test_throws ArgumentError FluidsPipeIL(; wall=:rubber)
        @test_throws ArgumentError FluidsPipeIL(; wall=:area, dynamic_compressibility=false)
        @test_throws ArgumentError FluidsPipeIL(; poisson_ratio=0.5)
        @test_throws ArgumentError FluidsPipeIL(; stress_table_Pa=[3e8, 2e8], strain_table=[0.004, 0.02])
        @test_throws ArgumentError FluidsPipeIL(; gauge_pressure_table_Pa=[1e5], area_gain_table_m2=[1e-5])
        flexible = FluidsPipeIL(; segments=2, wall=:diameter, fluid_inertia=true, initial_pressure_Pa=2e5)
        # 벽 지름은 시작 압력의 정적값에서 시작한다: D = D_N + K_D (p₀ − p_atm).
        initial_diameter = 0.1 + 1e-12 * (2e5 - 101325)
        @test NuriNetwork.initial_states(flexible) ≈ [2e5, 2e5, initial_diameter, initial_diameter, 0.0, 0.0, 0.0]
        @test NuriNetwork.component_inputs(FluidsPipeIL(; elevation_input=true, gravity_input=true)) == 2
    end

    @testset "1b. 벽 정적 법칙" begin
        static(wall, gauge; kw...) = NuriNetwork.fluids_pipe_static_wall(FluidsPipeIL(; diameter_m=0.02, wall, kw...), gauge)
        @test static(:area, 2e5; area_gain_m2_Pa=1e-11) ≈ π * 1e-4 + 2e-6
        @test static(:area_table, 5.5e5) ≈ π * 1e-4 + 1e-5 + 1e-6 * 4.5e5 / 9e5
        @test static(:diameter, 3e5; diameter_gain_m_Pa=1e-9) ≈ 0.02 + 3e-4
        # 선형 탄성: ε = σ_h (1 − ν/2)/E, σ_h = p D/(2t).
        hoop = 4e5 * 0.02 / (2 * 1e-3)
        @test static(:linear_elastic, 4e5; wall_thickness_m=1e-3, youngs_modulus_Pa=2e9, poisson_ratio=0.3) ≈
            0.02 * (1 + hoop * 0.85 / 2e9)
        # 다선형: 첫 점 아래 (σ_v < σ₁)는 선형 탄성과 같다.
        @test static(:multilinear_elastic, 4e5; wall_thickness_m=1e-3, youngs_modulus_Pa=2e9, poisson_ratio=0.3) ≈
            static(:linear_elastic, 4e5; wall_thickness_m=1e-3, youngs_modulus_Pa=2e9, poisson_ratio=0.3)
        # 소성 구간: ε_tot(σ_v) = 0.02 + (0.03 − 0.02)(σ_v − 5e6)/(1e7 − 5e6).
        plastic = static(:multilinear_elastic, 4e5; wall_thickness_m=1e-4, youngs_modulus_Pa=1e9, poisson_ratio=0.3,
            stress_table_Pa=[1e6, 5e6, 1e7], strain_table=[1e-3, 0.02, 0.03])
        hoop = 4e5 * 0.02 / 2e-4
        von_mises = sqrt(3 / 4) * hoop
        total = 0.02 + 0.01 * (von_mises - 5e6) / 5e6
        @test plastic ≈ 0.02 * (1 + hoop * 0.85 / 1e9 + 1.5 * (total / von_mises - 1 / 1e9) * hoop / 2)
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
        # 유연 벽은 게이지 압력이 양수이면 단면을 넓힌다. 마찰은 변형된 단면을 쓰므로 정상 유량이 조금 늘어난다.
        two = il_pipe_steady_flow(FluidsPipeIL(; base..., segments=2))
        for wall in (:area, :area_table, :diameter, :linear_elastic, :multilinear_elastic)
            pipe = FluidsPipeIL(; base..., segments=2, wall, wall_thickness_m=5e-4, youngs_modulus_Pa=1e9,
                area_gain_m2_Pa=1e-11, diameter_gain_m_Pa=1e-9)
            flexible_flow = il_pipe_steady_flow(pipe)
            @test flexible_flow > two
            @test flexible_flow < 1.05 * two
        end
        # EL, G 입력이 상수이면 상수 높이와 같다.
        inputs_pipe = FluidsPipeIL(; base..., elevation_gain_m=0, elevation_input=true, gravity_input=true)
        @test il_pipe_steady_flow(inputs_pipe; inputs=(2.0, 9.81)) ≈ rigid rtol = 1e-12
    end

    @testset "3b. 국부 손실: Simscape 정상 유량 42개" begin
        # benchmarks/matlab/simscape_lib_fluid_systems_il_pipe_loss_probe.m의 기록. 관 하나 (압축성 없음)를 압력 차 dp로 민다.
        # 단면 1: 직사각형 12 × 8 mm 표 마찰, 2: 원 d 10 mm Haaland, 3: 원 d 10 mm 표 마찰. 표 마찰은 손실 계수를 쓰지 않는다.
        path = joinpath(REPO, "benchmarks", "data", "simscape_lib_fluid_systems_il_pipe_loss_probe.csv")
        for line in readlines(path)[2:end]
            fields = parse.(Float64, split(line, ','))
            geometry, coefficient, pressure_drop, simscape_flow = fields
            common = (; segments=1, length_m=3, elevation_gain_m=0.0, dynamic_compressibility=false,
                local_resistance=:loss_coefficient, loss_coefficient=coefficient, initial_pressure_Pa=2e5)
            if geometry == 1
                pipe = FluidsPipeIL(; common..., geometry=:rectangular, width_m=0.012, height_m=0.008, friction=:tabulated)
            elseif geometry == 2
                pipe = FluidsPipeIL(; common..., geometry=:circular, diameter_m=0.01, friction=:haaland, roughness_m=2e-5)
            else
                pipe = FluidsPipeIL(; common..., geometry=:circular, diameter_m=0.01, friction=:tabulated)
            end
            flow = il_pipe_steady_flow(pipe; t_end=0.1, inlet_Pa=2e5 + pressure_drop, outlet_Pa=2e5)
            @test flow ≈ simscape_flow rtol = 1e-11
        end
    end

    @testset "4. 시험 모델 P1, P2 = 독립 기준해" begin
        for name in IL_PIPES_MODELS
            reference = il_pipes_reference(name)
            result = simulate(build_il_pipes_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
                t_end=IL_PIPES_END_S, n_steps=IL_PIPES_STEPS)
            @test il_pipes_relative_error(result.outputs["net"], reference.outputs) < 4e-9
        end
    end
end
