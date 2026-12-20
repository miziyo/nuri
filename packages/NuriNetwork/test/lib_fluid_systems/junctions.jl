# 500l 이음의 회전 대칭, 중앙 수지, 정지점과 포트별 도함수 검사.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, initial_internals, component_internals, port_domains

function junction_test_equations(part, z)
    n = length(z)
    count = length(port_domains(part))
    view = LocalView(collect(1:count), (count+1):n, 1:0, 1:0, 1:0, 1:0)
    point = NetworkPoint(z, Float64[], Float64[], 0.0)
    residual = zeros(n)
    jacobian = zeros(n, n)
    evaluate!(residual, jacobian, part, view, point, nothing)
    return residual, jacobian
end

function check_junction_derivatives(part)
    n = length(part.areas_m2)
    stride = length(port_domains(part)) ÷ n
    start = initial_internals(part)
    @test length(start) == component_internals(part)
    z = Float64[]
    for j in 1:n
        append!(z, (3.2e5 + 6e3j, 305.37 + j, 0.0045 + j * 0.0001)[1:stride])
    end
    if isnothing(part.resistances)
        start[1:n] .= n == 3 ? (0.005, -0.003, -0.002) : (0.007, -0.003, -0.002, -0.002)
        if stride == 2
            start[2n+1:3n] .= 308.23
        end
    end
    append!(z, start)
    residual, jacobian = junction_test_equations(part, z)
    @test all(isfinite, residual)
    @test all(isfinite, jacobian)
    if isnothing(part.resistances)
        @test abs(residual[stride*n+part.reference]) < 1e-17
        @test residual[1:stride:stride*n] == start[1:n]
        if stride > 1
            @test iszero(residual[stride*n+3n+1])
        end
        if stride == 3
            @test iszero(residual[stride*n+3n+2])
        end
    end
    for i in eachindex(z)
        step = 2e-6 * max(abs(z[i]), 1e-4)
        if iszero(z[i])
            step = 1e-9
        end
        plus = copy(z)
        minus = copy(z)
        plus[i] += step
        minus[i] -= step
        if stride == 3 && z[i] in part.fluid.temperatures_K
            # 보간표의 절점에서는 오른쪽 구간을 선택한다. 절점과 구간 내부의 기울기를 따로 검사한다.
            upper = first(junction_test_equations(part, plus))
            numerical = (upper - residual) / step
            shifted = copy(z)
            shifted[i] += 0.02
            plus[i] = shifted[i] + step
            minus[i] = shifted[i] - step
            middle = (first(junction_test_equations(part, plus)) -
                first(junction_test_equations(part, minus))) / (2 * step)
            @test last(junction_test_equations(part, shifted))[:, i] ≈ middle rtol=2e-5 atol=1e-8
        else
            numerical = (first(junction_test_equations(part, plus)) -
                first(junction_test_equations(part, minus))) / (2 * step)
        end
        row_scale = vec(maximum(abs, jacobian; dims=2))
        tolerance = 2e-5 .* abs.(numerical) .+ 2e-7 .* row_scale
        @test all(abs.(jacobian[:, i] - numerical) .<= tolerance)
    end
end

@testset "500l T·Y·십자 이음" begin
    for model in (TJunctionIL, TJunctionTL, TJunctionMA, YJunctionIL, YJunctionTL, YJunctionMA,
            CrossJunctionIL, CrossJunctionTL, CrossJunctionMA)
        @test_throws ArgumentError model(; area_main_m2=0)
        @test_throws ArgumentError model(; area_side_m2=Inf)
        @test_throws ArgumentError model(; configuration=:other)
        @test_throws ArgumentError model(; loss_spec=:unknown)
        @test_throws ArgumentError model(; laminar_pressure_ratio=1)
        @test_throws ArgumentError model(; critical_reynolds=-1)
        @testset "$model" begin
            check_junction_derivatives(model(; area_main_m2=3.3e-4, area_side_m2=1.6e-4))
        end
    end
    for model in (TJunctionIL, TJunctionTL, TJunctionMA)
        @test_throws ArgumentError model(; loss_spec=:constant, loss_a=0)
        @test_throws ArgumentError model(; configuration=:diverging_from_d)
        t = model(; loss_spec=:custom, configuration=:converging_to_c, main_converge=1, branch_converge=3)
        @test t.loss == (2.0, 2.0, 0.0)
        @test model().loss[2] ≈ 0.329729666632359
        @testset "$model 포트 저항" begin
            check_junction_derivatives(model(; loss_spec=:constant, loss_a=0.8, loss_b=2.3, loss_c=1.75))
        end
    end
    for model in (YJunctionIL, YJunctionTL, YJunctionMA)
        @test_throws ArgumentError model(; configuration=:diverging_from_a)
        @test model(; main_converge=0.65, branch_converge=1.2).loss == (0.65, 0.0, 1.2)
    end
    for model in (CrossJunctionIL, CrossJunctionTL, CrossJunctionMA)
        @test_throws ArgumentError model(; diverging_straight=[0.1])
        @test_throws ArgumentError model(; diverging_straight=[0.1, NaN])
        @test_throws ArgumentError model(; coefficient_index=:other)
        kwargs = (configuration=:diverging_from_b, diverging_straight=(0.65, 0.84), diverging_turning=(1.7, 1.4))
        @test model(; kwargs...).loss == (1.7, 0.0, 1.7, 0.65)
        @test model(; kwargs..., coefficient_index=:by_axis).loss == (1.4, 0.0, 1.4, 0.84)
    end
    for dp in (0.0, 1e-16, 1e-5, 1.0, 1e5), density in (1.25, 870.0), threshold in (1e-5, 0.2)
        flow = NuriNetwork.junction_flow(dp, density, threshold^2, 0.003, 1.7)
        @test 1.7 * flow * hypot(flow, threshold) / (2 * density * 0.003^2) ≈ dp
        @test flow == -NuriNetwork.junction_flow(-dp, density, threshold^2, 0.003, 1.7)
    end
end
