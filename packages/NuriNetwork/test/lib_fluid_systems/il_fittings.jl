# 작업 500 등온 액체 이음 (Local Resistance, Elbow, Area Change, Pipe Bend (IL))의 매개변수, 손실 계수, 야코비안,
# 정상 유량과 독립 기준해를 검증한다.

using NuriODE: BDF, NDF
import NuriNetwork: LocalView, NetworkPoint, evaluate!

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "il_fittings_fixtures.jl"))
using .ILFittingsFixtures

const FITTINGS_TEST_FLUID = IsothermalLiquidFluid(; IL_FITTINGS_FLUID...)

# 부품 하나의 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다.
# 국소 미지수 z = (포트 압력, 내부 미지수)이고 포트 절점 행은 그 부품이 더하는 질량 유량이다.
function fittings_jacobian_mismatches(component, port_values, internal_values; states=Float64[])
    component = NuriNetwork.with_domain_parameters(component, (FITTINGS_TEST_FLUID, FITTINGS_TEST_FLUID))
    port_count = length(port_values)
    N = port_count + length(internal_values)
    view = LocalView(collect(1:port_count), (port_count + 1):N, 1:length(states), 1:0, 1:0, 1:0)
    z = Float64[port_values; internal_values]
    residual = zeros(N)
    jacobian = zeros(N, N)
    evaluate!(residual, jacobian, component, view, NetworkPoint(z, states, Float64[], 0.0), nothing)
    difference_jacobian = zeros(N, N)
    scratch = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        z_plus = copy(z)
        z_plus[k] += h
        z_minus = copy(z)
        z_minus[k] -= h
        residual_plus = zeros(N)
        residual_minus = zeros(N)
        evaluate!(residual_plus, scratch, component, view, NetworkPoint(z_plus, states, Float64[], 0.0), nothing)
        evaluate!(residual_minus, scratch, component, view, NetworkPoint(z_minus, states, Float64[], 0.0), nothing)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale)
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 지정 압력 저장조 두 개 사이에 이음 하나와 유량 센서를 두고 마지막 시각의 ṁ을 반환한다.
function fitting_steady_flow(fitting; inlet_Pa=3e5, outlet_Pa=2e5)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(; IL_FITTINGS_FLUID...), "n0")
    add_component!(network, "inlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_Pa), "n0")
    add_component!(network, "sensor", FlowRateSensorIL(), "n0", "n1")
    add_component!(network, "fitting", fitting, "n1", "n2")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_Pa), "n2")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.01, n_steps=2)
    return result.outputs["net"][1, end]
end

@testset "500. 등온 액체 이음" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError LocalResistanceIL(; loss_spec=:table)
        @test_throws ArgumentError LocalResistanceIL(; area_m2=0)
        @test_throws ArgumentError LocalResistanceIL(; forward_loss_coefficient=0)
        @test_throws ArgumentError LocalResistanceIL(; reynolds_table=(1, 2), loss_table=(1, 2, 3))
        @test_throws ArgumentError LocalResistanceIL(; reynolds_table=(2, 1), loss_table=(1, 2))
        @test_throws ArgumentError LocalResistanceIL(; reynolds_table=(1, 2), loss_table=(1, 0))
        @test_throws ArgumentError ElbowIL(; elbow_type=:sharp)
        @test_throws ArgumentError ElbowIL(; diameter_m=0)
        @test_throws ArgumentError ElbowIL(; angle_deg=120)
        @test_throws ArgumentError AreaChangeIL(; area_a_m2=1e-3, area_b_m2=1e-3)
        @test_throws ArgumentError AreaChangeIL(; cone_angle_deg=0)
        @test_throws ArgumentError AreaChangeIL(; expansion_correction=-1)
        @test_throws ArgumentError AreaChangeIL(; expansion_loss_table=(1, 1))
        @test_throws ArgumentError PipeBendIL(; bend_radius_m=0)
        @test_throws ArgumentError PipeBendIL(; angle_deg=200)
        @test_throws ArgumentError PipeBendIL(; gravity_m_s2=-1)
        @test_throws ArgumentError PipeBendIL(; dynamic_compressibility=1)
        @test_throws ArgumentError PipeBendIL(; initial_pressure_Pa=0)
    end

    @testset "2. 손실 계수의 닫힌 식" begin
        # d = 10 mm에서 f_T = 0.029, 90°에서 C_angle = 0.0148·90 − 3.9716e-5·90².
        correction = 0.0148 * 90 - 3.9716e-5 * 90^2
        @test ElbowIL().loss_coefficient ≈ 30 * 0.029 * correction rtol = 1e-14
        # d = 12.5 mm는 10 mm (0.029)와 15 mm (0.027)의 가운데다. 꺾임 52.5°는 45° (15)와 60° (25)의 가운데다.
        @test ElbowIL(; elbow_type=:miter, diameter_m=0.0125, angle_deg=52.5).loss_coefficient ≈ 0.028 * 20 rtol = 1e-14
        # 표 밖 (d = 1 m)은 끝값 0.012다.
        @test ElbowIL(; diameter_m=1.0).loss_coefficient ≈ 30 * 0.012 * correction rtol = 1e-14
        # 굽은 관: r/d = 2.5는 2 (12)와 3 (12) 사이라서 12 f_T, 길이 L = r θ.
        bend = PipeBendIL(; diameter_m=0.02, bend_radius_m=0.05, angle_deg=45)
        @test bend.loss_coefficient ≈ (0.0148 * 45 - 3.9716e-5 * 45^2) * 0.025 * 12 rtol = 1e-14
        @test bend.length_m ≈ 0.05 * π / 4 rtol = 1e-15
        # 단면 변화: R = 0.5. 급격: K_c = 0.5 (1 − R)/… , 점진 (θ = 30°, 90°)은 sin(θ/2) 식.
        sudden = AreaChangeIL(; area_a_m2=2e-4, area_b_m2=1e-4, contraction_correction=0.8, expansion_correction=1.2)
        @test sudden.contraction_loss ≈ 0.8 / 2 * 0.5 rtol = 1e-15
        @test sudden.expansion_loss ≈ 1.2 * 0.25 rtol = 1e-15
        @test sudden.contraction_from_a
        gradual = AreaChangeIL(; loss_spec=:gradual, area_a_m2=1e-4, area_b_m2=2e-4, cone_angle_deg=30)
        @test gradual.contraction_loss ≈ 0.8 * sin(π / 12) * 0.5 rtol = 1e-14
        @test gradual.expansion_loss ≈ 2.6 * sin(π / 12) * 0.25 rtol = 1e-14
        @test !gradual.contraction_from_a
        wide = AreaChangeIL(; loss_spec=:gradual, area_a_m2=1e-4, area_b_m2=2e-4, cone_angle_deg=90)
        @test wide.contraction_loss ≈ 0.5 * sqrt(sin(π / 4)) * 0.5 rtol = 1e-14
        @test wide.expansion_loss ≈ 0.25 rtol = 1e-14
        # 양의 Re만 있는 국부 저항 표는 K(−Re) = K(Re)로 잇고, 0은 한 번만 쓴다. K_cr = K(Re_cr)이다.
        mirrored = LocalResistanceIL(; loss_spec=:tabulated, reynolds_table=(10, 200), loss_table=(3, 1),
            critical_reynolds=105)
        @test mirrored.reynolds_table == [-200, -10, 10, 200]
        @test mirrored.loss_table == [1, 3, 3, 1]
        @test mirrored.critical_loss_coefficient ≈ 2 rtol = 1e-15
        from_zero = LocalResistanceIL(; loss_spec=:tabulated, reynolds_table=(0, 10, 200), loss_table=(4, 3, 1))
        @test from_zero.reynolds_table == [-200, -10, 0, 10, 200]
        @test from_zero.loss_table == [1, 3, 4, 3, 1]
        # 단면 변화 표: |Re| < Re₁에서 두 방향의 첫 값을 직선으로 잇는다 (Re = Re₁/2이면 3:1 가중 평균).
        # S_R = π/4 · 10⁻⁴ (D_h = 1 cm), μ = 0.01이면 ṁ = Re μ S_R/D_h.
        small = π / 4 * 1e-4
        flow(reynolds) = reynolds * 0.01 * small / 0.01
        tables = (reynolds_table=(10, 100), contraction_loss_table=(5, 2), expansion_loss_table=(3, 1))
        contraction = AreaChangeIL(; loss_spec=:tabulated, area_a_m2=2small, area_b_m2=small, tables...)
        expansion = AreaChangeIL(; loss_spec=:tabulated, area_a_m2=small, area_b_m2=2small, tables...)
        for (reynolds, contraction_value, expansion_value) in ((200, 2, 1), (10, 5, 3), (5, 4.5, 3.5), (0, 4, 4),
                (-5, 3.5, 4.5), (-10, 3, 5), (-55, 2, 3.5))
            @test NuriNetwork.area_change_loss(contraction, flow(reynolds), 0.01, 1.0) ≈ contraction_value rtol = 1e-13
            @test NuriNetwork.area_change_loss(expansion, flow(reynolds), 0.01, 1.0) ≈ expansion_value rtol = 1e-13
        end
        @test_throws ArgumentError AreaChangeIL(; reynolds_table=(0, 10), contraction_loss_table=(1, 1),
            expansion_loss_table=(1, 1))
    end

    @testset "3. 해석 야코비안" begin
        cases = (
            (LocalResistanceIL(; forward_loss_coefficient=2.5, reverse_loss_coefficient=1.2, area_m2=2e-4), Float64[]),
            (ElbowIL(; elbow_type=:miter, diameter_m=0.014, angle_deg=40), Float64[]),
        )
        for (component, internals) in cases
            for (pressure_a, pressure_b) in ((3e5, 2e5), (2e5, 2.0001e5), (1.5e5, 4e5))
                @test isempty(fittings_jacobian_mismatches(component, [pressure_a, pressure_b], internals))
            end
        end
        implicit = (
            LocalResistanceIL(; loss_spec=:tabulated, area_m2=1.5e-4),
            AreaChangeIL(; area_a_m2=2e-4, area_b_m2=5e-4),
            AreaChangeIL(; loss_spec=:tabulated, area_a_m2=1.5e-4, area_b_m2=1e-4),
            PipeBendIL(; diameter_m=0.006, bend_radius_m=0.5, angle_deg=180, elevation_gain_m=0.3),
        )
        # 유량은 층류, 전이, 난류와 역류를 지난다.
        for component in implicit
            for mass_flow in (-1.3, -0.04, 0.003, 0.2, 0.31, 2.5)
                @test isempty(fittings_jacobian_mismatches(component, [3e5, 2e5], [mass_flow]))
            end
        end
        compressible = PipeBendIL(; diameter_m=0.006, bend_radius_m=0.5, angle_deg=180, elevation_gain_m=-0.5,
            dynamic_compressibility=true, initial_pressure_Pa=2e5)
        for flows in ([0.2, -0.19], [-0.05, 0.31], [1.5, -2.0])
            @test isempty(fittings_jacobian_mismatches(compressible, [3e5, 2e5], flows; states=[2.4e5]))
        end
    end

    @testset "4. 정상 유량의 닫힌 식" begin
        density_a = reference_liquid_density(3e5)
        density_b = reference_liquid_density(2e5)
        mean_density = (density_a + density_b) / 2
        viscosity = IL_FITTINGS_FLUID.kinematic_viscosity_m2_s
        # 엘보: ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_cr²)^(1/4).
        elbow = ElbowIL(; diameter_m=0.01)
        loss = elbow.loss_coefficient
        critical = mean_density / 2 * loss * (viscosity * 150 / 0.01)^2
        expected = π * 0.01^2 / 4 * sqrt(2 * mean_density / loss) * 1e5 / (1e10 + critical^2)^0.25
        @test fitting_steady_flow(elbow) ≈ expected rtol = 1e-12
        # 일정 손실 계수 국부 저항: Δp ≫ Δp_cr에서 K = K_AB.
        resistance = LocalResistanceIL(; forward_loss_coefficient=2, reverse_loss_coefficient=0.5, area_m2=1e-4)
        diameter = sqrt(4e-4 / π)
        critical = mean_density / 2 * 1.25 * (viscosity * 150 / diameter)^2
        tanh_factor = (tanh(3e5 / critical) + 1) / 2
        loss = 0.5 + 1.5 * tanh_factor
        expected = 1e-4 * sqrt(2 * mean_density / loss) * 1e5 / (1e10 + critical^2)^0.25
        @test fitting_steady_flow(resistance) ≈ expected rtol = 1e-12
        # 역류 (p_A < p_B)는 K_BA를 쓴다.
        reverse_flow = fitting_steady_flow(resistance; inlet_Pa=2e5, outlet_Pa=3e5)
        @test reverse_flow < 0
        @test abs(reverse_flow) > abs(fitting_steady_flow(resistance))
        # 단면 변화와 굽은 관은 잔차 식을 만족한다 (기준해의 독립 식).
        bend = PipeBendIL(; diameter_m=0.006, bend_radius_m=0.5, angle_deg=180, elevation_gain_m=0.3)
        bend_flow = fitting_steady_flow(bend)
        density = reference_liquid_density(2.5e5)
        half_loss = NuriNetwork.pipe_bend_half_loss(NuriNetwork.with_domain_parameters(bend, (FITTINGS_TEST_FLUID,)),
            bend_flow, density)
        @test 2 * half_loss + density * 9.81 * 0.3 ≈ 1e5 rtol = 1e-12
    end

    @testset "5. 독립 기준해" begin
        for name in IL_FITTINGS_MODELS
            system = build_il_fittings_system(name)
            reference = il_fittings_reference(name)
            limits = getproperty(IL_FITTINGS_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=IL_FITTINGS_END_S, n_steps=IL_FITTINGS_STEPS)
                @test il_fittings_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end
end
