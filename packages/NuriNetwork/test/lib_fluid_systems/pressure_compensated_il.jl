# 503o 조절 압력의 대칭, 기울기 전이, 지연 상태와 여섯 포트의 결합을 검사한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!, with_domain_parameters, state_derivatives!,
    compensated_displacement_il, initial_states

@testset "503o 등온 액체 압력 보상 펌프" begin
    @test_throws ArgumentError PressureCompensatedPumpIL(; smoothing_factor=1.01)
    @test_throws ArgumentError PressureCompensatedPumpIL(; smoothing_factor=-0.01)
    @test_throws ArgumentError PressureCompensatedPumpIL(; displacement_dynamics=1)
    @test_throws ArgumentError PressureCompensatedPumpIL(; minimum_displacement_m3_rad=0)
    @test_throws ArgumentError PressureCompensatedPumpIL(; minimum_displacement_m3_rad=-1e-6)
    @test_throws ArgumentError PressureCompensatedPumpIL(; maximum_displacement_m3_rad=1e-10)
    @test_throws ArgumentError PressureCompensatedPumpIL(; regulation_range_Pa=eps())
    @test_throws ArgumentError PressureCompensatedPumpIL(; time_constant_s=0)
    @test_throws ArgumentError PressureCompensatedPumpIL(; initial_control_pressure_Pa=Inf)
    for smoothing in (0.0, 0.01, 0.2, 1.0)
        pump = PressureCompensatedPumpIL(; smoothing_factor=smoothing)
        @test isempty(initial_states(pump))
        values = [compensated_displacement_il(pump, p) for p in 9900000:1000:10700000]
        @test first(values) ≈ 30e-6 / (2π)
        @test last(values) ≈ 0.1e-6 / (2π)
        @test all(diff(values) .<= 0)
        @test maximum(abs, values + reverse(values) .- (30.1e-6 / (2π))) < 1e-19
    end
    liquid = IsothermalLiquidFluid(; density_kg_m3=870, bulk_modulus_Pa=1.5e9)
    for dynamic in (false, true)
        machine = PressureCompensatedPumpIL(; displacement_dynamics=dynamic, initial_control_pressure_Pa=10300000)
        pump = with_domain_parameters(machine, [liquid])
        view = LocalView(collect(1:6), 1:0, 1:Int(dynamic), 1:0, 1:0, 1:0)
        for control in (9e6, 10001000.0, 10300000.0, 10599000.0, 11e6), speed in (-120.0, 120.0)
            z = [3e6, 7e6, speed + 10, 10.0, 3e6 + control, 3e6]
            point = NetworkPoint(z, initial_states(pump), Float64[], 0.0)
            residual = zeros(6)
            jacobian = zeros(6, 6)
            evaluate!(residual, jacobian, pump, view, point, nothing)
            @test residual[1] == -residual[2]
            @test residual[3] == -residual[4]
            @test iszero(residual[5:6])
            @test iszero(jacobian[5:6, :])
            @test jacobian[:, 5] == -jacobian[:, 6]
            if dynamic
                dx = zeros(1)
                state_derivatives!(dx, pump, view, point, nothing)
                @test dx[1] ≈ (control - 10300000) / 0.1
                @test iszero(jacobian[:, 5:6])
            elseif 1e7 < control < 10600000
                @test !iszero(jacobian[1, 5])
            end
            for j in 1:6
                h = j in (3, 4) ? 1e-4 : 0.1
                plus = zeros(6)
                minus = zeros(6)
                original = z[j]
                z[j] = original + h
                evaluate!(plus, zeros(6, 6), pump, view, point, nothing)
                z[j] = original - h
                evaluate!(minus, zeros(6, 6), pump, view, point, nothing)
                z[j] = original
                for i in 1:4
                    @test jacobian[i, j] ≈ (plus[i] - minus[i]) / (2h) rtol=3e-6 atol=1e-12
                end
            end
        end
    end
end
