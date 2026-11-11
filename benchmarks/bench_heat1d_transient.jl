# 사인 고유모드로 시간 적분의 차수와 시공간 수렴을 검증한다.
# 장시간 적분 결과를 정상 열전도 해와 비교한다.

function zero_transient_field(x)
    return 0.
end

function sine_transient_initial(x)
    return sin(pi*x)
end

function uniform_transient_source(x)
    return 1000.
end

function uniform_transient_initial(x)
    return 300.
end

using NuriHeat

function check_temporal_convergence(integrator, low, high, steady, exact, steps, first_errors)
    errors = [linf_error(solve(TransientHeat1D(steady, 1., sine_transient_initial, 0.1, n), integrator), exact) for n in steps]
    orders = observed_order(0.1 ./ steps, errors)
    @test all(low .<= orders .<= high)
    name = string(typeof(integrator))
    first_errors[name] = errors[1]
    println(name, " steps: ", steps)
    println(name, " Linf errors [K]: ", errors)
    println(name, " observed orders: ", orders)
end

@testset "비정상 열전도 시간·공간 수렴" begin
    # 작업 003 합격 기준 6~9: 지정 격자, 시간 단계, 기준 해와 허용 범위를 유지한다.
    # 셀 중심 FVM의 사인 고유벡터에서 λ_h = 4/dx^2*sin(pi*dx/2)^2이다.
    steps = [40, 80, 160, 320]
    grid = UniformGrid1D(1., 10)
    steady = SteadyHeat1D(grid, 1., zero_transient_field, 0., 0.)
    exact = sin.(pi .* cell_centers(grid)) .* exp(-4/grid.dx^2 * sin(pi*grid.dx/2)^2 * 0.1)
    first_errors = Dict{String, Float64}()
    check_temporal_convergence(ExplicitEuler(), 0.9, 1.1, steady, exact, steps, first_errors)
    check_temporal_convergence(ImplicitEuler(), 0.9, 1.1, steady, exact, steps, first_errors)
    check_temporal_convergence(CrankNicolson(), 1.9, 2.1, steady, exact, steps, first_errors)
    # 작업 003 기준 7: CN 오차는 IE 오차의 1/50보다 작아야 한다.
    @test first_errors["CrankNicolson"] < first_errors["ImplicitEuler"] / 50
    grids = [20, 40, 80, 160]
    errors = Float64[]
    for N in grids
        grid = UniformGrid1D(1., N)
        steady = SteadyHeat1D(grid, 1., zero_transient_field, 0., 0.)
        numerical = solve(TransientHeat1D(steady, 1., sine_transient_initial, 0.1, N), CrankNicolson())
        exact = sin.(pi .* cell_centers(grid)) .* exp(-pi^2 * 0.1)
        push!(errors, l2_error(numerical, exact, fill(grid.dx, N)))
    end
    orders = observed_order(1. ./ grids, errors)
    @test all(1.9 .<= orders .<= 2.1)
    println("Space-time grids / steps: ", grids)
    println("Space-time L2 errors [K]: ", errors)
    println("Space-time observed orders: ", orders)
    # 작업 003 기준 9: 정상 해와 최대 온도 차이는 1e-8 K 미만이다.
    steady = SteadyHeat1D(UniformGrid1D(1., 20), 2., uniform_transient_source, 300., 300.)
    numerical = solve(TransientHeat1D(steady, 2., uniform_transient_initial, 5., 50), ImplicitEuler())
    difference_K = linf_error(numerical, solve(steady))
    println("Steady-state maximum difference [K]: ", difference_K)
    @test difference_K < 1e-8
end
