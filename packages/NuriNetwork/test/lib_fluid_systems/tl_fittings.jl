# 작업 500b 열액체 이음 (Local Resistance, Elbow, Area Change (TL))의 야코비안, 에너지 보존, 정상 유량을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "tl_fittings_fixtures.jl"))
using .TLFittingsFixtures

# 부품 하나의 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다.
# 국소 미지수 z = (p_A, T_A, p_B, T_B, ṁ, Φ_A, Φ_B, u_I, T_cA, T_cB)다.
function tl_fittings_jacobian_mismatches(component, z)
    fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    component = NuriNetwork.with_domain_parameters(component, (fluid, fluid))
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:4), 5:N, 1:0, 1:0, 1:0, 1:0)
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
    # 포트 대류 행 (×2G)의 ṁ 기울기는 1e-10 정도라 차분의 반올림 잡음 (u ≈ 2e5 J/kg에서 약 5e-10)보다 작다.
    # 그래서 행 크기의 1e-7을 잡음 바닥으로 더한다.
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# T1 회로망에 일정 입구 압력을 주고 마지막 시각의 출력 (ṁ, Φ, p, T at n2, n4, n6)을 반환한다.
function tl_fittings_steady_outputs(inlet_Pa)
    system = BlockSystem()
    add_block!(system, "u", NuriSystem.Constant(inlet_Pa))
    add_block!(system, "net", NetworkBlock(TLFittingsFixtures.build_tl_fittings_network()))
    connect!(system, ("u", 1), ("net", 1))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.01, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "500b. 열액체 이음" begin
    fixtures = TLFittingsFixtures
    components = (("일정 국부 저항", LocalResistanceTL(; fixtures.T1_RESISTANCE...)),
        ("표 국부 저항", LocalResistanceTL(; fixtures.T1_TABULATED...)),
        ("부드러운 엘보", ElbowTL(; fixtures.T1_SMOOTH_ELBOW...)),
        ("꺾인 엘보", ElbowTL(; fixtures.T1_MITER_ELBOW...)),
        ("급격 확대", AreaChangeTL(; fixtures.T1_EXPANSION...)),
        ("점진 축소", AreaChangeTL(; fixtures.T1_CONTRACTION...)))

    @testset "1. 해석 야코비안 = 중심 차분" begin
        for (name, component) in components, flow in (0.37, -0.21, 1e-4)
            z = [3.1e5, 331.3, 2.7e5, 302.7, flow, 4.1e4, -4.0e4, 2.2e5, 321.7, 306.1]
            @test isempty(tl_fittings_jacobian_mismatches(component, z))
        end
    end

    @testset "2. 에너지 보존 Φ_A + Φ_B = 0" begin
        fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
        for (name, component) in components
            component = NuriNetwork.with_domain_parameters(component, (fluid, fluid))
            view = NuriNetwork.LocalView(collect(1:4), 5:10, 1:0, 1:0, 1:0, 1:0)
            z = [3.1e5, 331.3, 2.7e5, 302.7, 0.37, 4.1e4, -4.1e4, 2.2e5, 321.7, 306.1]
            residual = zeros(10)
            NuriNetwork.evaluate!(residual, zeros(10, 10), component, view,
                NuriNetwork.NetworkPoint(z, Float64[], Float64[], 0.0), nothing)
            # 포트 A, B 절점 행의 에너지 유량 기여 합이 0이다 (단열, 일 없음).
            @test residual[2] + residual[4] ≈ 0 atol = 1e-9
        end
    end

    @testset "3. 정상 유량 = 독립 기준해 (정방향, 역방향)" begin
        for inlet_Pa in (4.5e5, 2.6e5, 1.2e5)
            outputs = tl_fittings_steady_outputs(inlet_Pa)
            reference = fixtures.reference_outputs(inlet_Pa)
            @test isapprox(outputs[1], reference[1]; rtol=1e-12)
            @test isapprox(outputs[2], reference[2]; rtol=1e-12)
            @test isapprox(outputs[3:2:7], reference[3:2:7]; rtol=1e-12)
            @test isapprox(outputs[4:2:8], reference[4:2:8]; rtol=1e-12)
        end
    end
end
