# 정상 열전도의 선형 해, 체적 열원, 제조 해를 검증한다.
# 세 개 이상의 격자로 공간 수렴 차수와 에너지 보존을 확인한다.

function zero_steady_source(x)
    return 0.
end

function uniform_steady_source(x)
    return 1000.
end

function uniform_steady_exact(x)
    return 300 + 1000x * (1-x) / 4
end

function mms_steady_source(x)
    return pi^2 * sin(pi*x)
end

function mms_steady_exact(x)
    return sin(pi*x)
end

using NuriHeat

function check_steady_convergence(name, k, source_W_m3, boundary_K, exact)
    grids = [20, 40, 80, 160]
    errors = Float64[]
    spacings_m = Float64[]
    for N in grids
        grid = UniformGrid1D(1., N)
        numerical = solve(SteadyHeat1D(grid, k, source_W_m3, boundary_K, boundary_K))
        push!(errors, l2_error(numerical, exact.(cell_centers(grid)), fill(grid.dx, N)))
        push!(spacings_m, grid.dx)
        if name == "Uniform source" && N == 40
            flux_left_W_m2 = -k * (numerical[1] - boundary_K) / (grid.dx/2)
            flux_right_W_m2 = -k * (boundary_K - numerical[end]) / (grid.dx/2)
            relative_balance = abs(flux_right_W_m2 - flux_left_W_m2 - 1000.) / 1000.
            @test relative_balance < 1e-10
            println("Energy relative difference: ", relative_balance)
        end
    end
    orders = observed_order(spacings_m, errors)
    @test all(orders .>= 1.9)
    if name == "MMS"
        @test all(orders .<= 2.1)
    end
    println(name, " grids: ", grids)
    println(name, " L2 errors [K]: ", errors)
    println(name, " observed orders: ", orders)
end

@testset "정상 열전도 공간 수렴" begin
    # 출처: 작업 002의 [0,1] 구간 -k*T'' = q 해석 해.
    # 아래 격자와 허용 오차는 작업 002 합격 기준 4~7의 지정값이다.
    grid = UniformGrid1D(1., 10)
    numerical = solve(SteadyHeat1D(grid, 1., zero_steady_source, 300., 400.))
    linear_error = linf_error(numerical, 300 .+ 100 .* cell_centers(grid))
    @test linear_error < 1e-10
    println("Linear maximum error [K]: ", linear_error)

    check_steady_convergence("Uniform source", 2., uniform_steady_source, 300., uniform_steady_exact)
    check_steady_convergence("MMS", 1., mms_steady_source, 0., mms_steady_exact)

end
