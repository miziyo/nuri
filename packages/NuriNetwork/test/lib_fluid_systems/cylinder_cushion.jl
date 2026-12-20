# 위치 상태, 두 개의 평활 구간, 유량 미분과 보존식을 검사한다.
function cushion_residual(component, position, values)
    count = length(port_domains(component))
    internals = (count + 1):length(values)
    view = LocalView(collect(1:count), internals, 1:1, 1:0, 1:0, 1:0)
    point = NetworkPoint(values, [position], Float64[], 0.0)
    residual = zeros(length(values))
    jacobian = zeros(length(values), length(values))
    derivative = zeros(1)
    evaluate!(residual, jacobian, component, view, point, nothing)
    state_derivatives!(derivative, component, view, point, nothing)
    return residual, jacobian, only(derivative)
end

@testset "502c 실린더 쿠션" begin
    for model in (CylinderCushionIL, CylinderCushionILPB, CylinderCushionTL)
        @test_throws ArgumentError model(; plunger_area_m2=0)
        @test_throws ArgumentError model(; plunger_length_m=NaN)
        @test_throws ArgumentError model(; plunger_leak_m2=1e-4)
        @test_throws ArgumentError model(; bypass_area_m2=-1)
        @test_throws ArgumentError model(; cracking_pressure_Pa=1e5)
        @test_throws ArgumentError model(; check_leak_m2=2e-4)
        @test_throws ArgumentError model(; smoothing_factor=-1)
        @test_throws ArgumentError model(; smoothing_factor=1.01)
    end
    @test_throws ArgumentError CylinderCushionTL(; piston_area_m2=1e-4)
    @test_throws ArgumentError CylinderCushionIL(; orientation=:invalid)
    @test initial_states(CylinderCushionIL(; initial_position_m=0.005)) == [0.005]
    @test initial_states(CylinderCushionILPB(), [0.0, 0.0, 0.003, 0.005]) ≈ [0.002]
    for smoothing in (0.0, 0.01, 0.1, 1.0)
        @test NuriNetwork.cushion_fraction(-1.0, smoothing) == (0.0, 0.0)
        @test NuriNetwork.cushion_fraction(2.0, smoothing) == (1.0, 0.0)
        for fraction in (0.0025, 0.05, 0.35, 0.5, 0.95, 0.9975)
            opening, slope = NuriNetwork.cushion_fraction(fraction, smoothing)
            opposite = first(NuriNetwork.cushion_fraction(1 - fraction, smoothing))
            @test opening + opposite ≈ 1
            positive = first(NuriNetwork.cushion_fraction(fraction + 1e-7, smoothing))
            negative = first(NuriNetwork.cushion_fraction(fraction - 1e-7, smoothing))
            @test isapprox(slope, (positive - negative) / 2e-7; rtol=2e-6)
        end
    end
    standard = CylinderCushionIL()
    negative = CylinderCushionIL(; orientation=:negative)
    for position in (0.0, 0.001, 0.002, 0.005)
        @test NuriNetwork.cushion_areas(standard, position, 2e4) ==
            NuriNetwork.cushion_areas(negative, -position, 2e4)
    end
    @test first(cushion_residual(standard, 0.002, [3e6, 3e6, 0.0, 0.0])) == zeros(4)
    for component in (standard, CylinderCushionILPB(), CylinderCushionTL())
        thermal = component isa CylinderCushionTL
        pb = component isa CylinderCushionILPB
        for difference in (-2e5, -200.0, 10.0, 10225.0, 35000.0, 99775.0, 2e5)
            pressure_b = 3e6 - difference
            if thermal
                values = [3e6; 330.0; pressure_b; 310.0; 0.03; 0.01; initial_internals(component)]
                # 세 독립 조임의 질량 유량 방정식에서 면적 미분을 검사한다.
                rows = [7, 13, 19]
                columns = [1, 3, 11, 12, 17, 18, 23, 24]
            else
                values = [3e6, pressure_b, 0.03, 0.01]
                rows = [1, 2]
                columns = [1, 2]
            end
            position = abs(difference) < 1e3 ? 0.0 : 0.002
            residual, jacobian, derivative = cushion_residual(component, position, values)
            @test derivative ≈ (pb ? -0.02 : 0.02)
            @test all(isfinite, jacobian)
            @test all(isfinite, residual)
            if thermal
                @test iszero(residual[5:6])
                @test residual[1] == -residual[3]
                @test sum(residual[rows]) * difference < 0
            else
                @test iszero(residual[3:4])
                @test residual[1] == -residual[2]
                @test residual[1] * difference > 0
            end
            for k in columns
                delta = zeros(length(values))
                delta[k] = k <= 3 ? 0.01 : 1e-4
                plus = first(cushion_residual(component, position, values + delta))
                minus = first(cushion_residual(component, position, values - delta))
                slopes = (plus[rows] - minus[rows]) / (2 * delta[k])
                @test isapprox(jacobian[rows, k], slopes; rtol=1e-5, atol=1e-10)
            end
        end
    end
end
