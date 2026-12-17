# 작업 500c 기체·습공기 이음 (Elbow (G), Elbow (MA), Local Resistance (MA))의 매개변수, 야코비안, 정상 유량을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "gas_moist_air_fittings_fixtures.jl"))
using .GasMoistAirFittingsFixtures

# 부품 하나의 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다.
# 국소 미지수 z = (포트 절점 값 node_count개, 내부 미지수)다.
function gas_moist_air_jacobian_mismatches(component, properties, node_count, z)
    component = NuriNetwork.with_domain_parameters(component, ntuple(_ -> properties, node_count))
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:node_count), (node_count + 1):N, 1:0, 1:0, 1:0, 1:0)
    evaluate_at(values, residual, jacobian) = NuriNetwork.evaluate!(residual, jacobian, component, view,
        NuriNetwork.NetworkPoint(values, Float64[], Float64[], 0.0), nothing)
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
    # 행 크기의 1e-7을 차분 반올림 잡음 바닥으로 더한다 (작은 대류 문턱 기울기).
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 일정 입구 압력에서 마지막 시각의 출력을 반환한다.
function gas_moist_air_steady_outputs(name, inlet_Pa)
    system = BlockSystem()
    add_block!(system, "u", NuriSystem.Constant(inlet_Pa))
    add_block!(system, "net", NetworkBlock(GasMoistAirFittingsFixtures.build_gas_moist_air_fittings_network(name)))
    connect!(system, ("u", 1), ("net", 1))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.01, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "500c. 기체·습공기 이음" begin
    fixtures = GasMoistAirFittingsFixtures

    @testset "1. 매개변수 검사와 손실 계수" begin
        @test_throws ArgumentError ElbowG(; laminar_pressure_ratio=1)
        @test_throws ArgumentError ElbowG(; diameter_m=0)
        @test_throws ArgumentError ElbowMA(; angle_deg=120)
        @test_throws ArgumentError LocalResistanceMA(; area_m2=-1)
        @test_throws ArgumentError LocalResistanceMA(; loss_spec=:table)
        # 기체·습공기 엘보의 K는 액체 엘보와 같다.
        @test ElbowG(; diameter_m=0.02, angle_deg=60).loss_coefficient ≈
            ElbowIL(; diameter_m=0.02, angle_deg=60).loss_coefficient
        @test ElbowMA(; elbow_type=:miter, diameter_m=0.02, angle_deg=45).loss_coefficient ≈
            15 * NuriNetwork.crane_friction_factor(0.02)
    end

    @testset "2. 해석 야코비안 = 중심 차분" begin
        gas = NuriNetwork.DEFAULT_GAS
        air = NuriNetwork.DEFAULT_MOIST_AIR
        for flow in (0.03, -0.02, 1e-5)
            z = [1.23e5, 318.2, 1.205e5, 311.7, flow, 9.1e3, -9.0e3, 3.2e5, 316.4, 314.9]
            @test isempty(gas_moist_air_jacobian_mismatches(ElbowG(; fixtures.G1_SMOOTH...), gas, 4, z))
            @test isempty(gas_moist_air_jacobian_mismatches(ElbowG(; fixtures.G1_MITER...), gas, 4, z))
            z = [1.23e5, 318.2, 0.011, 1.205e5, 311.7, 0.009, flow, 1.2e3, 2e-4, 3.4e4, 0.0105]
            for component in (ElbowMA(; fixtures.M1_ELBOW...), LocalResistanceMA(; fixtures.M1_RESISTANCE...),
                    LocalResistanceMA(; fixtures.M1_TABULATED...))
                @test isempty(gas_moist_air_jacobian_mismatches(component, air, 6, z))
            end
        end
    end

    @testset "3. 정상 유량 = 독립 기준해 (정방향, 역방향)" begin
        for name in GAS_MOIST_AIR_FITTINGS_MODELS, inlet_Pa in (1.25e5, 1.17e5)
            outputs = gas_moist_air_steady_outputs(name, inlet_Pa)
            reference = fixtures.reference_outputs(name, inlet_Pa)
            @test isapprox(outputs[1:2], reference[1:2]; rtol=1e-10)
            @test isapprox(outputs[3:end], reference[3:end]; rtol=1e-12)
        end
    end
end
