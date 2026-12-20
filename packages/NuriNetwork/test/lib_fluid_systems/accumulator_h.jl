# 504e 압력 기준·체적 한계와 접촉 감쇠, 잔차와 유량 방향을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, initial_states, evaluate!, state_derivatives!, component_outputs!

@testset "504e 구형 유압 축압기" begin
    @test_throws ArgumentError GasChargedAccumulatorH(; precharge_pressure_Pa=-1)
    @test_throws ArgumentError GasChargedAccumulatorH(; dead_volume_m3=8e-3)
    @test_throws ArgumentError GasChargedAccumulatorH(; polytropic_index=0)
    @test_throws ArgumentError SpringLoadedAccumulatorH(; full_pressure_Pa=1e6)
    @test_throws ArgumentError SpringLoadedAccumulatorH(; capacity_m3=0)
    view = LocalView([1], 2:2, 1:1, 1:0, 1:0, 1:0)
    for make in (GasChargedAccumulatorH, SpringLoadedAccumulatorH)
        @test_throws ArgumentError make(; damping_Pa_s_m6=-1)
        @test_throws ArgumentError make(; damping_Pa_s_m6=NaN)
        @test_throws ArgumentError make(; stiffness_Pa_m3=0)
        @test_throws ArgumentError make(; initial_volume_m3=-1e-5)
        @test_throws ArgumentError make(; initial_volume_m3=0.01)
        store = make(; damping_Pa_s_m6=3e11)
        @test initial_states(store) == [0.005]
        gas = make === GasChargedAccumulatorH
        limit = gas ? 0.008 - 4e-5 : 0.008
        @test store.capacity_m3 == limit
        for v in (-1e-5, 0.0, 0.004, limit, limit + 1e-5), q in (-1e-3, 0.0, 1e-3)
            base = gas ? 1101325 * (0.008 / (0.008 - v))^1.4 - 101325 : 1e6 + 2.5e8 * v
            depth = v < 0 ? v : max(0.0, v - limit)
            loading = (v < 0 && q < 0) || (v > limit && q > 0)
            r = loading ? 3e11 * abs(depth) : 0.0
            pressure = base + 1e10 * depth + r * q
            point = NetworkPoint([pressure, q], [v], Float64[], 0.0)
            residual = zeros(2)
            jacobian = zeros(2, 2)
            dx = zeros(1)
            evaluate!(residual, jacobian, store, view, point, nothing)
            state_derivatives!(dx, store, view, point, nothing)
            @test residual[1] == q
            @test abs(residual[2]) <= 4 * eps(pressure)
            @test jacobian ≈ [0.0 1.0; 1.0 -r]
            @test dx == [q]
        end
        for p in (-101325.0, -2e5, NaN, Inf)
            point = NetworkPoint([p, 0.0], [0.0], Float64[], 0.0)
            @test_throws DomainError component_outputs!(Float64[], store, view, point, nothing)
        end
        point = NetworkPoint([-1e4, 0.0], [0.0], Float64[], 0.0)
        @test isnothing(component_outputs!(Float64[], store, view, point, nothing))
    end
    for v in (0.008, 0.009)
        point = NetworkPoint([0.0, 1e-3], [v], Float64[], 0.0)
        @test_throws DomainError evaluate!(zeros(2), zeros(2, 2), GasChargedAccumulatorH(), view, point, nothing)
    end
end
