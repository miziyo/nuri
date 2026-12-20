# 503l 압력 조절과 기계 효율, Newton 보정의 경계 통과를 검증한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, with_domain_parameters, newton_step_scale

@testset "503l 구형 유압 압력 보상 펌프" begin
    @test_throws ArgumentError PressureCompensatedPumpH(; regulation_range_Pa=0)
    @test_throws ArgumentError PressureCompensatedPumpH(; regulation_range_Pa=eps())
    @test_throws ArgumentError PressureCompensatedPumpH(; setting_pressure_Pa=-1)
    @test_throws ArgumentError PressureCompensatedPumpH(; total_efficiency=0)
    @test_throws ArgumentError PressureCompensatedPumpH(; total_efficiency=0.9)
    @test_throws ArgumentError PressureCompensatedPumpH(; energy_model=:bad)
    view = LocalView([1, 2, 3], 1:0, 1:0, 1:0, 1:0, 1:0)
    fluid = HydraulicFluid(; density_kg_m3=950, kinematic_viscosity_m2_s=18e-6)
    passive = with_domain_parameters(PressureCompensatedPumpH(), [fluid, fluid])
    for (dp, trial) in ((8e6, 12e6), (12e6, 8e6), (1e7, 10600000.0), (10600000.0, 1e7))
        point = NetworkPoint([dp + 1e5, 1e5, 188.0], Float64[], Float64[], 0.0)
        scale = newton_step_scale(passive, view, point, [dp - trial + 5e4, 5e4, 0.0])
        @test 0 < scale < 1
        @test dp - scale * (dp - trial) ≈ 10300000
        @test newton_step_scale(passive, view, point, [0.0, 0.0, 0.0]) == 1.0
    end
    for model in (:passive, :simscape_r2026a)
        pump = with_domain_parameters(PressureCompensatedPumpH(; energy_model=model), [fluid, fluid])
        for p in (-5e6, 0.0, 5e6, 1e7, 10300000.0, 10600000.0, 12e6), w in (-188.0, -0.001, 0.0, 0.001, 188.0)
            z = [p + 6e6, 6e6, w]
            point = NetworkPoint(z, Float64[], Float64[], 0.0)
            residual = zeros(3)
            jacobian = zeros(3, 3)
            evaluate!(residual, jacobian, pump, view, point, nothing)
            d = p <= 1e7 ? 5e-6 : p >= 10600000 ? 0.0 : 2.5e-6
            @test residual[1] ≈ 1.41e-11 * p - d * w atol=1e-15
            @test residual[1] == -residual[2]
            if model === :passive
                @test p * residual[1] + w * residual[3] >= -1e-10
            else
                @test residual[3] ≈ d * p * 0.85 / 0.75 atol=1e-12
            end
            if p in (0, 1e7, 10600000)
                continue
            end
            for j in 1:3
                h = j < 3 ? 1.0 : abs(w) < 1 ? 1e-7 : 1e-3
                plus = zeros(3)
                minus = zeros(3)
                original = z[j]
                z[j] = original + h
                evaluate!(plus, zeros(3, 3), pump, view, point, nothing)
                z[j] = original - h
                evaluate!(minus, zeros(3, 3), pump, view, point, nothing)
                z[j] = original
                for i in 1:3
                    @test jacobian[i, j] ≈ (plus[i] - minus[i]) / (2h) rtol=2e-6 atol=2e-13
                end
            end
        end
    end
end
