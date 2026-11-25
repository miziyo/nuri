# 열회로망의 Dormand–Prince API와 케이스 설정을 검증한다.

using NuriODE: DormandPrince

@testset "DOPRI5 블록 시스템과 케이스 설정" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    case = load_case(joinpath(root, "examples", "system", "thermal_rc_dopri5.toml"))
    system = test_thermal_system(test_rc_network())
    method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    result = simulate(system, method; t_end=1.0, n_steps=100)
    @test run_case(case) == result
    @test result.t == collect(range(0.0, 1.0; length=101))
    # 1 J/K 열용량과 0.5 K/W 열저항을 가진 냉각 회로의 해석해 [K]다.
    reference_K = 300 .+ 100 .* exp.(-2 .* result.t)
    @test maximum(abs, signal(result, "room") - reference_K) < 1e-4

    for key in ("order", "variable_order")
        params = deepcopy(case.params)
        params["simulation"][key] = 1
        @test_throws ArgumentError("simulation key $key is only for methods bdf and ndf") run_case(
            Case("invalid", "system", params))
    end
end

@testset "DOPRI5 연동 해석의 매크로 구간" begin
    system = build_test_cosimulation_accumulator()
    add_block!(system, "integral", Integrator(0.0))
    connect!(system, ("field", 1), ("integral", 1))
    result = simulate(system, DormandPrince(); t_end=1.0, n_steps=10)
    # 각 구간에서 고정된 연동 출력을 적분한 값은 구간별 직사각형의 합이다.
    held_outputs = signal(result, "field")[1:end-1]
    reference = [0.0; cumsum(diff(result.t) .* held_outputs)]
    @test maximum(abs, signal(result, "integral") - reference) < 1e-12
end
