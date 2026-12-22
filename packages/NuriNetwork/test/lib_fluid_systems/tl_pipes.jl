# 작업 501i Fluids Pipe (TL)의 매개변수, 분할 (길이, 추가 길이, 안쪽 마디, 열 포트 공유), 단면을 검증한다.

@testset "501i. Fluids 관 (TL)" begin
    @testset "1. 매개변수와 분할" begin
        @test_throws ArgumentError FluidsPipeTL(; segments=0)
        @test_throws ArgumentError FluidsPipeTL(; segments=1.5)
        @test_throws ArgumentError FluidsPipeTL(; geometry=:hexagon)
        @test_throws ArgumentError FluidsPipeTL(; diameter_m=-1)
        pipe = FluidsPipeTL(; segments=4, length_m=8, added_length_m=2, diameter_m=0.02)
        # 분할 하나는 길이 L/N, 추가 길이 L_add/N, 원 단면 S = π d²/4, D_h = d다.
        @test pipe.segments == 4
        @test pipe.segment.length_m == 2
        @test pipe.segment.added_length_m == 0.5
        @test pipe.segment.area_m2 ≈ π * 0.02^2 / 4
        @test pipe.segment.hydraulic_diameter_m == 0.02
        @test pipe.segment.shape_factor == 64
        # 직사각형 층류 계수는 Simscape 측정값 (α = 0.5 → 62.2)이다.
        rectangular = FluidsPipeTL(; geometry=:rectangular, width_m=0.02, height_m=0.01)
        @test rectangular.segment.shape_factor ≈ 62.2
        @test rectangular.segment.area_m2 ≈ 2e-4
        custom = FluidsPipeTL(; geometry=:custom, area_m2=1e-4, hydraulic_diameter_m=0.0113, shape_factor=70)
        @test custom.segment.area_m2 == 1e-4
        @test custom.segment.shape_factor == 70
    end

    @testset "2. 회로망에 분할 부품과 안쪽 마디를 더한다" begin
        network = PhysicalNetwork()
        indices = add_component!(network, "pipe", FluidsPipeTL(; segments=3), "a", "b", "h")
        @test length(indices) == 3
        @test all(name -> name in network.name_set, ("pipe/1", "pipe/2", "pipe/3"))
        @test haskey(network.nodes, "pipe/s1")
        @test haskey(network.nodes, "pipe/s2")
        @test !haskey(network.nodes, "pipe/s3")
        # 같은 이름을 다시 쓰면 분할 이름 "pipe/1"이 겹친다.
        @test_throws ArgumentError add_component!(network, "pipe", FluidsPipeTL(), "c", "d", "h")
    end
end

# 작업 501j: 선택지가 있는 분할 `FluidsPipeSegmentTL`의 매개변수, 손실 식, 높이 항, 야코비안.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "tl_pipe_options_fixtures.jl"))
using .TLPipeOptionsFixtures

function tl_segment_view(component, z, x)
    fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    component = NuriNetwork.with_domain_parameters(component, (fluid, fluid, fluid, fluid, nothing))
    view = NuriNetwork.LocalView(collect(1:5), 6:length(z), 1:length(x), 1:0, 1:0, 1:0)
    return component, view
end

function tl_segment_residual(component, z, x)
    component, view = tl_segment_view(component, z, x)
    N = length(z)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), nothing)
    return residual, jacobian
end

function tl_segment_derivatives(component, z, x)
    component, view = tl_segment_view(component, z, x)
    dx = zeros(length(x))
    NuriNetwork.state_derivatives!(dx, component, view, NuriNetwork.NetworkPoint(z, x, Float64[], 0.0), nothing)
    return dx
end

function tl_segment_jacobian_mismatches(component, z, x)
    N = length(z)
    _, jacobian = tl_segment_residual(component, z, x)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(1.0, abs(z[k]))
        residual_plus, _ = tl_segment_residual(component, setindex!(copy(z), z[k] + h, k), x)
        residual_minus, _ = tl_segment_residual(component, setindex!(copy(z), z[k] - h, k), x)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

@testset "501j. Fluids 관 (TL) 선택지" begin
    fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    section = (geometry=:custom, length_m=10.0, area_m2=1e-4, hydraulic_diameter_m=0.0113, roughness_m=5e-5,
        added_length_m=1.0)
    # 시험점: 포트 (p_A, T_A, p_B, T_B, T_H), 내부 (ṁ_A, Φ_A, T_cA, ṁ_B, Φ_B, T_cB, Q_H), 상태 (p_I, T_I).
    point_z(flow) = [2.6e5, 321.0, 2.4e5, 319.0, 330.0, flow, flow * 2e5, 320.5, -flow, -flow * 2e5, 319.5, 15.0]
    x = [2.5e5, 320.0]

    @testset "1. 매개변수" begin
        @test FluidsPipeTL(; section...).segment isa PipeTL
        nominal = FluidsPipeTL(; section..., segments=2, friction=:nominal, nominal_mass_flow_kg_s=[0.05, 0.2],
            nominal_pressure_drop_Pa=[5e3, 6e4])
        @test nominal.segment isa FluidsPipeSegmentTL
        K = (5e3 * 0.05^2 + 6e4 * 0.2^2) / (0.05^4 + 0.2^4)
        @test nominal.segment.half_nominal_coefficient ≈ K / 4
        coefficient = FluidsPipeTL(; section..., segments=3, local_resistance=:loss_coefficient, loss_coefficient=1.5)
        @test coefficient.segment.half_loss_coefficient ≈ 0.25
        @test coefficient.segment.half_length_m ≈ 10 / 6
        tabulated = FluidsPipeTL(; section..., segments=2, friction=:tabulated, local_resistance=:loss_coefficient)
        @test tabulated.segment.half_loss_coefficient == 0
        @test tabulated.segment.half_length_m ≈ 2.5
        elevated = FluidsPipeTL(; section..., segments=2, elevation_gain_m=3)
        @test elevated.segment.half_elevation_m ≈ 0.75
        @test elevated.segment.half_length_m ≈ (5 + 0.5) / 2
        @test_throws ArgumentError FluidsPipeTL(; section..., elevation_gain_m=1, gravity_m_s2=-1)
        @test_throws ArgumentError FluidsPipeTL(; section..., friction=:nominal, nominal_mass_flow_kg_s=[0.1],
            nominal_pressure_drop_Pa=[1e3, 2e3])
        @test_throws ArgumentError FluidsPipeTL(; section..., friction=:tabulated, reynolds_table=[1e3, 1e3],
            friction_factor_table=[0.1, 0.1])
        @test_throws ArgumentError FluidsPipeTL(; section..., friction=:darcy)
    end

    @testset "2. 기본 선택지는 PipeTL과 같다" begin
        for inertia in (false, true)
            pipe = PipeTL(; length_m=5, area_m2=1e-4, hydraulic_diameter_m=0.0113, added_length_m=0.5,
                roughness_m=5e-5, fluid_inertia=inertia)
            segment = FluidsPipeSegmentTL(pipe; segments=2)
            states = inertia ? [x..., 0.3, -0.3] : x
            z = inertia ? point_z(0.3)[[1:5; 7:8; 10:12]] : point_z(0.3)
            residual, jacobian = tl_segment_residual(pipe, z, states)
            same_residual, same_jacobian = tl_segment_residual(segment, z, states)
            @test same_residual ≈ residual rtol = 1e-12
            @test same_jacobian ≈ jacobian rtol = 1e-12
            @test tl_segment_derivatives(segment, z, states) ≈ tl_segment_derivatives(pipe, z, states) rtol = 1e-12
        end
    end

    @testset "3. 손실 식과 높이 항" begin
        T = 320.0
        p = 2.5e5
        ρ = NuriNetwork.tl_density(fluid, T, p).value
        μ = NuriNetwork.tl_dynamic_viscosity(fluid, T, p).value
        flow = 0.3
        # 공칭: δ = K/(2N) ṁ √(ṁ² + ṁ_th²), 포트 A 식 p_A − p_I − δ − ρ g δz.
        nominal = FluidsPipeTL(; section..., segments=2, elevation_gain_m=3, friction=:nominal,
            nominal_mass_flow_kg_s=[0.1], nominal_pressure_drop_Pa=[1e4]).segment
        residual, _ = tl_segment_residual(nominal, point_z(flow), x)
        loss = 1e6 / 4 * flow * sqrt(flow^2 + 1e-12)
        @test residual[6] ≈ 2.6e5 - p - loss - ρ * 9.81 * 0.75 rtol = 1e-12
        # 포트 B (ṁ_B = −ṁ): p_B − p_I − δ(−ṁ) + ρ g δz.
        @test residual[9] ≈ 2.4e5 - p + loss + ρ * 9.81 * 0.75 rtol = 1e-12
        # 손실 계수 (난류): (f L_h/D + C_h) ṁ|ṁ|/(2ρS²), L_h = L/(2N), C_h = C/(2N).
        coefficient = FluidsPipeTL(; section..., segments=1, local_resistance=:loss_coefficient,
            loss_coefficient=2.0).segment
        Re = flow * 0.0113 / (1e-4 * μ)
        f = 1 / (-1.8 * log10(6.9 / Re + (5e-5 / 0.0113 / 3.7)^1.11))^2
        expected = (f * 5 / 0.0113 + 1.0) * flow^2 / (2 * ρ * 1e-8)
        residual, _ = tl_segment_residual(coefficient, point_z(flow), x)
        @test residual[6] ≈ 2.6e5 - p - expected rtol = 1e-12
        # 표 (난류): 기본 표의 선형 보간, 국부 저항 없음.
        tabulated = FluidsPipeTL(; section..., segments=1, friction=:tabulated).segment
        k = findlast(value -> value <= Re, tabulated.reynolds_table)
        table = tabulated.friction_factor_table
        f_table = table[k] + (table[k + 1] - table[k]) * (Re - tabulated.reynolds_table[k]) /
            (tabulated.reynolds_table[k + 1] - tabulated.reynolds_table[k])
        residual, _ = tl_segment_residual(tabulated, point_z(flow), x)
        @test residual[6] ≈ 2.6e5 - p - f_table * 5 / 0.0113 * flow^2 / (2 * ρ * 1e-8) rtol = 1e-12
        # 에너지의 높이 항: Δz가 있으면 에너지 유입이 ṁ_avg g Δz_분할만큼 준다.
        flat = FluidsPipeTL(; section..., segments=2, friction=:nominal, nominal_mass_flow_kg_s=[0.1],
            nominal_pressure_drop_Pa=[1e4]).segment
        z = point_z(flow)
        rates = tl_segment_derivatives(nominal, z, x)
        energy_inflow = z[7] + z[10] + z[12] - flow * 9.81 * 1.5
        expected_rates = NuriNetwork.chamber_rates(fluid, 5e-4, x[1], x[2], 0.0, energy_inflow)
        @test collect(rates) ≈ collect(expected_rates) rtol = 1e-12
        @test tl_segment_derivatives(flat, z, x)[2] > rates[2]
    end

    @testset "4. 야코비안" begin
        variants = (
            (friction=:nominal, nominal_mass_flow_kg_s=[0.1], nominal_pressure_drop_Pa=[1e4], elevation_gain_m=2),
            (local_resistance=:loss_coefficient, loss_coefficient=1.5, elevation_gain_m=-1),
            (friction=:tabulated, elevation_gain_m=1),
        )
        for variant in variants
            segment = FluidsPipeTL(; section..., segments=2, variant...).segment
            for flow in (0.3, -0.2, 0.005)
                @test isempty(tl_segment_jacobian_mismatches(segment, point_z(flow), x))
            end
        end
    end

    @testset "5. 시험 모델과 준정상 기준해" begin
        for name in TL_PIPE_OPTIONS_MODELS
            reference = tl_pipe_options_reference(name)
            result = simulate(build_tl_pipe_options_system(name), BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11);
                t_end=TL_PIPE_OPTIONS_END_S, n_steps=TL_PIPE_OPTIONS_STEPS)
            @test tl_pipe_options_relative_error(result.outputs["net"], reference.outputs; first_column=2) < 2e-3
        end
    end
end
