# 실린더 마찰의 압력, 상대 속도, 온도 미분과 반작용을 검사한다.
function cylinder_friction_residual(component, values)
    count = length(values)
    view = LocalView(collect(1:count), 1:0, 1:0, 1:0, 1:0, 1:0)
    residual = zeros(count)
    jacobian = zeros(count, count)
    point = NetworkPoint(values, Float64[], Float64[], 0.0)
    evaluate!(residual, jacobian, component, view, point, nothing)
    return residual, jacobian
end

@testset "502b 실린더 마찰" begin
    for model in (CylinderFrictionIL, CylinderFrictionILPB, CylinderFrictionTL)
        @test_throws ArgumentError model(; breakaway_ratio=0.9)
        @test_throws ArgumentError model(; breakaway_velocity_m_s=0)
        @test_throws ArgumentError model(; preload_force_N=-1)
        @test_throws ArgumentError model(; coulomb_coefficient_N_Pa=-1)
        @test_throws ArgumentError model(; viscous_N_s_m=NaN)
        @test_throws ArgumentError model(; environment_spec=:unknown)
        @test_throws ArgumentError model(; environment_pressure_Pa=-1)
        parameters = ((atmospheric_pressure_Pa=90000.0,),)
        component = with_domain_parameters(model(), parameters)
        @test component.environment_pressure_Pa == 90000
        specified = model(; environment_spec=:specified, environment_pressure_Pa=200000)
        @test with_domain_parameters(specified, parameters) === specified
        liquid = model === CylinderFrictionTL ? [3e6, 310.0, 2e6, 290.0] : [3e6, 2e6]
        @test length(port_domains(component)) == length(liquid) + 2
        for speed in (-0.15, 0.0, 0.003, 0.15)
            values = [liquid; speed; 0.0]
            residual, jacobian = cylinder_friction_residual(component, values)
            @test iszero(residual[1:end-2])
            @test residual[end-1] == -residual[end]
            @test residual[end-1] * speed >= 0
            @test first(cylinder_friction_residual(component, [liquid; 0.0; speed])) == -residual
            @test first(cylinder_friction_residual(component, [liquid; speed + 1; 1.0])) ≈ residual
            if speed == 0
                @test iszero(residual)
            end
            for k in eachindex(values)
                delta = zeros(length(values))
                delta[k] = k <= length(liquid) ? 1.0 : 1e-7
                plus = first(cylinder_friction_residual(component, values + delta))
                minus = first(cylinder_friction_residual(component, values - delta))
                slope = (plus - minus) / (2 * delta[k])
                @test isapprox(jacobian[:, k], slope; rtol=1e-6, atol=1e-12)
            end
        end
        # 스트리벡 봉우리와 점성을 없애면 고속 힘은 쿨롱 힘에 수렴한다.
        steady = model(; breakaway_ratio=1, viscous_N_s_m=0, environment_spec=:specified,
            environment_pressure_Pa=200000)
        @test first(cylinder_friction_residual(steady, [liquid; 1.0; 0.0]))[end-1] ≈ 24.6
        second = model === CylinderFrictionTL ? 3 : 2
        for (pressure_a, pressure_b) in ((4e4, 7e5), (7e5, 4e4), (4e4, 4e4), (2e5, 2e5))
            values = [liquid; 1.0; 0.0]
            values[1] = pressure_a
            values[second] = pressure_b
            residual, jacobian = cylinder_friction_residual(steady, values)
            @test residual[end-1] ≈ (max(pressure_a, pressure_b) == 7e5 ? 20.5 : 20.0)
            @test jacobian[end-1, 1] ≈ (pressure_a > 2e5 ? 1e-6 : 0.0)
            @test jacobian[end-1, second] ≈ (pressure_b > 2e5 ? 1e-6 : 0.0)
        end
    end
end
