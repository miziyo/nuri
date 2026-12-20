# 501g 배수, 역류, 상부 탱크 노출과 천이 양끝의 마찰을 독립식으로 확인한다.
using NuriNetwork: LocalView, NetworkPoint, initial_states, evaluate!, state_derivatives!, component_outputs!,
    with_domain_parameters, partial_friction_flow_lp

@testset "501g 저압 부분 충전 수직관" begin
    @test_throws ArgumentError PartiallyFilledVerticalPipeLP(; height_b_m=50)
    @test_throws ArgumentError PartiallyFilledVerticalPipeLP(; height_a_m=101)
    @test_throws ArgumentError PartiallyFilledVerticalPipeLP(; minimum_volume_m3=0)
    @test_throws ArgumentError PartiallyFilledVerticalPipeLP(; minimum_volume_m3=0.8)
    @test_throws ArgumentError PartiallyFilledVerticalPipeLP(; gravity_m_s2=0)
    @test_throws ArgumentError PartiallyFilledVerticalPipeLP(; height_a_m=NaN)
    @test_throws ArgumentError PartiallyFilledVerticalPipeLP(; shape_factor=500)
    fluid = HydraulicFluid(; density_kg_m3=870, kinematic_viscosity_m2_s=2e-5, bulk_modulus_Pa=1.5e9, air_fraction=0)
    model = PartiallyFilledVerticalPipeLP(; length_m=10, diameter_m=0.03, height_a_m=4, height_b_m=1,
        added_length_m=3, minimum_volume_m3=1e-4)
    pipe = with_domain_parameters(model, [fluid, fluid])
    area = π * 0.03^2 / 4
    capacity = 10 * area
    @test initial_states(pipe) == [capacity]
    # Darcy 식의 마찰 계수로 압력을 먼저 만든 뒤, 압력으로 복원한 유량을 비교한다.
    factor_end = inv((1.8 * log10(6.9 / 4000 + (5e-5 / (3.7 * 0.03))^1.11))^2)
    for reynolds in (1.0, 1500, 2000, 2010, 2500, 3000, 3990, 4000, 5000, 12000)
        if reynolds <= 2000
            factor = 64 / reynolds
        elseif reynolds < 4000
            factor = 0.032 + (factor_end - 0.032) * (reynolds - 2000) / 2000
        else
            factor = inv((1.8 * log10(6.9 / reynolds + (5e-5 / (3.7 * 0.03))^1.11))^2)
        end
        velocity = reynolds * 2e-5 / 0.03
        pressure = 870 * velocity^2 / 2 * factor * 13 / 0.03
        for direction in (-1.0, 1.0)
            q, slope = partial_friction_flow_lp(pipe.tube, direction * pressure)
            @test q ≈ area * velocity * direction rtol=2e-14
            @test slope > 0
        end
    end
    view = LocalView([1, 2], 1:0, 1:1, 1:1, 1:1, 1:0)
    for volume in (capacity, nextfloat(capacity), capacity / 2, 1e-4), upstream in (0, 1e-4, nextfloat(1e-4)), dp in (-5e4, 0.0, 1e4)
        z = [1e5 + dp, 1e5]
        point = NetworkPoint(z, [volume], [upstream], 0.0)
        residual = zeros(2)
        jacobian = zeros(2, 2)
        evaluate!(residual, jacobian, pipe, view, point, nothing)
        dx = zeros(1)
        state_derivatives!(dx, pipe, view, point, nothing)
        y = zeros(1)
        component_outputs!(y, pipe, view, point, nothing)
        @test y[1] ≈ 3 * min(volume, capacity) / capacity
        @test sum(residual) == dx[1]
        @test residual[1] * (dp + 870 * 9.80665 * y[1]) >= 0
        @test residual[2] * (dp + 870 * 9.80665 * y[1]) <= 0
        if dp < 0
            @test iszero(residual[1]) == (volume <= capacity)
            @test residual[2] > 0
        else
            @test iszero(residual[1]) == (upstream <= 1e-4)
            @test iszero(residual[2]) == (volume <= 1e-4)
        end
        for j in 1:2
            plus = zeros(2)
            minus = zeros(2)
            original = z[j]
            z[j] = original + 0.01
            evaluate!(plus, zeros(2, 2), pipe, view, point, nothing)
            z[j] = original - 0.01
            evaluate!(minus, zeros(2, 2), pipe, view, point, nothing)
            z[j] = original
            @test jacobian[:, j] ≈ (plus - minus) / 0.02 rtol=1e-7
        end
    end
    invalid = NetworkPoint([1e5, 1e5], [capacity], [NaN], 0.0)
    @test_throws DomainError evaluate!(zeros(2), zeros(2, 2), pipe, view, invalid, nothing)
end
