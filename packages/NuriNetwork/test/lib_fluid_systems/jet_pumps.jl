# 503e 제트 펌프의 마찰, 압력 제한과 3포트 보존식의 야코비안을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

function jet_equations(pump, z)
    n = length(z)
    k = pump isa JetPumpIL ? 3 : 6
    view = LocalView(collect(1:k), (k+1):n, 1:0, 1:0, 1:0, 1:0)
    residual = zeros(n)
    jacobian = zeros(n, n)
    evaluate!(residual, jacobian, pump, view, NetworkPoint(z, Float64[], Float64[], 0.0), nothing)
    return residual, jacobian
end

function jet_derivative(pump, z, i)
    plus = copy(z)
    minus = copy(z)
    step = 1e-6 * max(1.0, abs(z[i]))
    plus[i] += step
    minus[i] -= step
    return (first(jet_equations(pump, plus)) - first(jet_equations(pump, minus))) / (2 * step)
end

@testset "503e 제트 펌프" begin
    for model in (JetPumpIL, JetPumpTL)
        @test_throws ArgumentError model(; nozzle_area_m2=0)
        @test_throws ArgumentError model(; nozzle_area_m2=Inf)
        @test_throws ArgumentError model(; nozzle_throat_ratio=0)
        @test_throws ArgumentError model(; nozzle_throat_ratio=1)
        @test_throws ArgumentError model(; diffuser_ratio=1.1)
        @test_throws ArgumentError model(; nozzle_loss=-1)
        @test_throws ArgumentError model(; suction_loss=NaN)
        @test_throws ArgumentError model(; throat_loss=Inf)
        @test_throws ArgumentError model(; diffuser_loss=-1)
        @test_throws ArgumentError model(; minimum_nozzle_pressure_Pa=0)
        tl = model === JetPumpTL
        for minimum in (1.0, 3.5e6)
            pump = model(; minimum_nozzle_pressure_Pa=minimum)
            start = NuriNetwork.initial_internals(pump)
            @test length(start) == NuriNetwork.component_internals(pump) == (tl ? 12 : 4)
            @test length(NuriNetwork.port_domains(pump)) == (tl ? 6 : 3)
            @test all(isfinite, start)
            @test start[4] >= minimum
            for (primary, suction) in ((1.0, 0.5), (-0.2, 1.2), (0.5, -0.85), (-0.8, -0.25))
                outlet = -primary - suction
                z = tl ? [3.05e6, 313.2, 2.97e6, 340.5, 3.0e6, 316.2, primary, suction, outlet,
                    2.95e6, 314.2, 1.3e5, 0.5e5, -1.8e5, 310.8, 335.1, 319.5, 171000.0] :
                    [3.05e6, 2.97e6, 3.0e6, primary, suction, outlet, 2.95e6]
                residual, jacobian = jet_equations(pump, z)
                first_row = tl ? 7 : 4
                @test residual[1] == primary
                @test residual[tl ? 3 : 2] == suction
                @test residual[tl ? 5 : 3] == outlet
                @test iszero(residual[first_row+2])
                @test all(isfinite, jacobian)
                if minimum > 3e6
                    @test residual[first_row+3] == 2.95e6 - minimum
                    @test iszero(jacobian[first_row+3, tl ? 5 : 3])
                else
                    @test jacobian[first_row+3, tl ? 5 : 3] == -1
                end
                if tl
                    @test residual[2:2:6] == z[12:14]
                    @test iszero(residual[end])
                end
                for i in eachindex(z)
                    numerical = jet_derivative(pump, z, i)
                    tolerance = 1e-5 .* abs.(numerical) .+ 1e-7 .* vec(maximum(abs, jacobian; dims=2))
                    @test all(abs.(jacobian[:, i] - numerical) .<= tolerance)
                end
            end
        end
    end
    # 역류와 순방향의 압력 강하를 합산하면 면적 변화에 해당하는 동압만 남는다.
    drop = NuriNetwork.jet_inlet_drop
    for area in (1e-4, 3e-4), flow in (0.0, 0.01, 1.7)
        forward = drop(flow, area, 0.05, 998.0, 0.001)
        reverse = drop(-flow, area, 0.05, 998.0, 0.001)
        @test forward >= 0 >= reverse
        @test forward + reverse ≈ flow^2 / (2 * 998 * area^2)
    end
end
