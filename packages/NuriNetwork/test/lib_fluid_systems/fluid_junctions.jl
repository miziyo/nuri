# 작업 509 T-Junction (IL)의 매개변수, 모드 판정, 야코비안, 정상 압력차를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "fluid_junctions_fixtures.jl"))
using .FluidJunctionsFixtures

# 해석 야코비안과 중심 차분 야코비안의 어긋난 항목. z = (p_A, p_B, p_C, ṁ_A, ṁ_B, ṁ_C, p_I), x = (K_A, K_B, K_C).
function junction_jacobian_mismatches(component, z, x)
    view = NuriNetwork.LocalView([1, 2, 3], 4:7, 1:length(x), 1:0, 1:0, 1:0)
    evaluate_at(values, residual, jacobian) = NuriNetwork.evaluate!(residual, jacobian, component, view,
        NuriNetwork.NetworkPoint(values, x, Float64[], 0.0), 0)
    N = length(z)
    residual = zeros(N)
    jacobian = zeros(N, N)
    evaluate_at(z, residual, jacobian)
    difference_jacobian = zeros(N, N)
    scratch = zeros(N, N)
    for k in 1:N
        h = 1e-6 * max(1.0, abs(z[k]))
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

function junction_steady_drops(junction, flow_a, flow_b)
    system = build_junction_system(junction, flow_a, flow_b)
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.05, n_steps=2)
    return result.outputs["net"][:, end]
end

@testset "509. T-Junction (IL)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError TJunctionIL(; area_main_m2=0)
        @test_throws ArgumentError TJunctionIL(; area_branch_m2=-1)
        @test_throws ArgumentError TJunctionIL(; loss_model=:idelchik)
        @test_throws ArgumentError TJunctionIL(; loss_model=:custom, main_converging_loss=-0.1)
        @test_throws ArgumentError TJunctionIL(; loss_model=:constant, loss_coefficient_c=0)
        @test_throws ArgumentError TJunctionIL(; time_constant_s=0)
        @test_throws ArgumentError TJunctionIL(; initial_configuration=:colliding)
        junction = TJunctionIL()
        @test NuriNetwork.port_domains(junction) == (NuriNetwork.IsothermalLiquid, NuriNetwork.IsothermalLiquid,
            NuriNetwork.IsothermalLiquid)
        @test NuriNetwork.component_states(junction) == 3
        @test NuriNetwork.component_states(TJunctionIL(; loss_model=:constant)) == 0
        # Crane: 20 f_T(d_main), 60 f_T(d_side) (Simscape 탐침 0.3299, 1.083).
        crane = junction_probe_component(:crane)
        @test crane.main_diverging_loss ≈ 0.32972966663235903 rtol = 1e-12
        @test crane.branch_converging_loss ≈ 1.0830267609437043 rtol = 1e-12
        # 처음 모드를 주면 그 모드의 K에서 시작한다.
        custom = TJunctionIL(; loss_model=:custom, JUNCTION_CUSTOM_LOSSES..., initial_configuration=:converging_to_c)
        @test NuriNetwork.initial_mode(custom) == 5
        @test NuriNetwork.initial_states(custom) ≈ [0.9, 0.9, 0.0]
        @test NuriNetwork.initial_states(junction_probe_component(:custom)) == [1.0, 1.0, 1.0]
    end

    @testset "2. 모드 판정" begin
        threshold = 1e-3
        @test NuriNetwork.junction_flow_mode((1.0, -0.4, -0.6), threshold, 0) == 1
        @test NuriNetwork.junction_flow_mode((-1.0, 0.4, 0.6), threshold, 0) == 3
        @test NuriNetwork.junction_flow_mode((0.5, 0.5, -1.0), threshold, 0) == 5
        @test NuriNetwork.junction_flow_mode((-0.5, -0.5, 1.0), threshold, 0) == 6
        # 문턱 안 유량이 있으면 앞 모드를 유지한다.
        @test NuriNetwork.junction_flow_mode((1.0, -1.0, 1e-4), threshold, 4) == 4
        @test NuriNetwork.junction_flow_mode((0.0, 0.0, 0.0), threshold, 0) == 0
    end

    @testset "3. 야코비안" begin
        z = [1.2e5, 1.1e5, 1.0e5, 0.6, -0.25, -0.35, 1.15e5]
        for model in (:custom, :constant)
            junction = junction_probe_component(model)
            x = model === :custom ? [0.3, 0.7, 1.9] : Float64[]
            @test isempty(junction_jacobian_mismatches(junction, z, x))
        end
        # 문턱 근처 작은 유량.
        z_small = [101325.01, 101325.0, 101325.0, 2e-3, -5e-4, -1.5e-3, 101325.005]
        @test isempty(junction_jacobian_mismatches(junction_probe_component(:custom), z_small, [0.5, 0.7, 1.3]))
    end

    @testset "4. 정상 압력차와 독립 기준해" begin
        cases = (("DivergingFromA", 0.8, -0.5), ("ConvergingToB", 0.3, -0.9), ("ConvergingToC", 0.4, 0.2),
            ("DivergingFromC", -0.005, -0.003))
        for model in (:custom, :crane)
            junction = junction_probe_component(model)
            for (mode, flow_a, flow_b) in cases
                drops = junction_steady_drops(junction, flow_a, flow_b)
                reference = junction_reference_drops(model, mode, (flow_a, flow_b, -flow_a - flow_b))
                @test maximum(abs.(drops .- reference)) <= 2e-8 * maximum(abs.(reference))
            end
        end
    end
end
