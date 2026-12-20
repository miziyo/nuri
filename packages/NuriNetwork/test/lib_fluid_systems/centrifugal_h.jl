# 503n 원심 펌프 다항식, 양정 경계, 역회전과 에너지 수지를 검증한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, with_domain_parameters, centrifugal_performance_h

@testset "503n 구형 유압 원심 펌프" begin
    @test_throws ArgumentError CentrifugalPumpH(; reference_density_kg_m3=0)
    @test_throws ArgumentError CentrifugalPumpH(; first_coefficient=0.1)
    @test_throws ArgumentError CentrifugalPumpH(; second_coefficient=10)
    @test_throws ArgumentError CentrifugalPumpH(; leakage_resistance_Pa_s_m3=0)
    @test_throws ArgumentError CentrifugalPumpH(; reference_speed_rad_s=0)
    @test_throws ArgumentError CentrifugalPumpH(; no_load_torque_N_m=-1)
    @test_throws ArgumentError CentrifugalPumpH(; energy_model=:unknown)
    view = LocalView([1, 2, 3], 1:0, 1:0, 1:0, 1:0, 1:0)
    fluid = HydraulicFluid(; density_kg_m3=920, air_fraction=0)
    pump = with_domain_parameters(CentrifugalPumpH(), [fluid, fluid])
    ref = 1770π / 30
    cutoff = 920 * (0.8 * 326.8 - 2.136e5 * (130 / 60000)^2)
    for scale in (0.25, 1.0, 2.0)
        for delivery in (1e-4, 130 / 60000, 0.0035)
            euler = 920 * 0.8 * (326.8 - 3.104e4 * delivery)
            losses = 920 * (1.097e7 * delivery^2 + 2.136e5 * (130 / 60000 - delivery)^2)
            pressure = (euler - losses) * scale^2
            flow, torque = centrifugal_performance_h(pump, pressure, ref * scale)
            @test flow ≈ -delivery * scale
            @test torque ≈ 0.1 + 1e-6 * pressure + euler * delivery * scale^2 / ref
        end
        @test abs(first(centrifugal_performance_h(pump, cutoff * scale^2, ref * scale))) < 1e-15
    end
    for pressure in (-5e5, -1e5, 0.0, 1.0, 1e5, cutoff, 7e5), speed in (-300.0, -0.001, 0.0, 1e-14, 0.001, 60.0, ref, 300.0)
        z = [pressure + 6e5, 6e5, speed]
        point = NetworkPoint(z, Float64[], Float64[], 0.0)
        residual = zeros(3)
        jacobian = zeros(3, 3)
        evaluate!(residual, jacobian, pump, view, point, nothing)
        @test all(isfinite, residual)
        @test all(isfinite, jacobian)
        @test residual[1] == -residual[2]
        @test pressure * residual[1] + speed * residual[3] >= -1e-10
        if speed == 0
            @test residual[3] == 0
            @test residual[1] ≈ pressure / 1e8
        end
        if abs(speed) < 0.0001 || pressure == 0 || (speed == ref && pressure == cutoff)
            continue
        end
        for j in 1:3
            h = j == 3 ? min(abs(speed) * 1e-4, 1e-4) : 0.01
            plus = zeros(3)
            minus = zeros(3)
            original = z[j]
            z[j] = original + h
            evaluate!(plus, zeros(3, 3), pump, view, point, nothing)
            z[j] = original - h
            evaluate!(minus, zeros(3, 3), pump, view, point, nothing)
            z[j] = original
            for i in 1:3
                @test jacobian[i, j] ≈ (plus[i] - minus[i]) / (2h) rtol=3e-6 atol=1e-11
            end
        end
    end
end
