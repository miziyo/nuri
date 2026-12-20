# 501f 정수압 평형, 체적 수지, 관성 에너지와 유량 미분을 직접 확인한다.
using NuriNetwork: LocalView, NetworkPoint, initial_states, component_states, evaluate!, state_derivatives!,
    with_domain_parameters, hydraulic_bulk_modulus, pipe_flow_offset_h, hydraulic_pipe_pressure, component_outputs!

@testset "501f 유압 관과 분할 관" begin
    @test_throws ArgumentError SegmentedPipeline(; segments=0)
    @test_throws ArgumentError SegmentedPipeline(; segments=true)
    @test_throws ArgumentError SegmentedPipeline(; segments=1.5)
    @test_throws ArgumentError SegmentedPipeLP(; segments=3, initial_pressure_Pa=[1e5, 1e5])
    @test_throws ArgumentError SegmentedPipeLP(; cross_section=:noncircular)
    @test_throws ArgumentError HydraulicPipeline(; cross_section=:noncircular, wall_type=:compliant)
    @test_throws ArgumentError HydraulicPipeline(; initial_pressure_Pa=-101325)
    @test_throws ArgumentError HydraulicPipeLP(; initial_flow_rate_m3_s=1e-5)
    @test_throws ArgumentError VariableElevationHydraulicPipeLP(; height_b_m=1)
    @test_throws ArgumentError HydraulicPipeLP(; segments=2)
    @test_throws ArgumentError HydraulicPipeLP(; time_constant_s=0)
    fluid = HydraulicFluid(; density_kg_m3=870, kinematic_viscosity_m2_s=2e-5, bulk_modulus_Pa=1.5e9, air_fraction=0)
    wall = (; wall_type=:compliant, initial_pressure_Pa=1e5, pressure_diameter_coefficient_m_Pa=2e-10)
    @test initial_states(HydraulicPipeline(; wall...)) ≈ [1e5, 2e-5]
    @test initial_states(HydraulicPipeLP(; wall...)) == [1e5, 0.0]
    for base in (HydraulicPipeline(), HydraulicPipeLP(; height_b_m=1.0), VariableElevationHydraulicPipeLP())
        pipe = with_domain_parameters(base, [fluid, fluid])
        view = LocalView([1, 2], 1:0, 1:1, 1:2, 1:0, 1:0)
        for difference in (0.0, 0.1, 1e4, -9e4, 2e5)
            head = base isa HydraulicPipeline ? 0.0 : 870 * 9.80665
            z = [4e5 + head / 2 + difference, 4e5 - head / 2 - difference]
            point = NetworkPoint(z, [4e5], [0.0, 1.0], 0.0)
            residual = zeros(2)
            jacobian = zeros(2, 2)
            evaluate!(residual, jacobian, pipe, view, point, nothing)
            @test abs(sum(residual)) < 1e-15
            @test residual[1] * difference >= 0
            if difference == 0
                @test maximum(abs, residual) < 1e-16
            end
            dx = zeros(1)
            state_derivatives!(dx, pipe, view, point, nothing)
            @test abs(dx[1]) < 1e-6
            for j in 1:2
                plus = zeros(2)
                minus = zeros(2)
                original = z[j]
                z[j] = original + 0.1
                evaluate!(plus, zeros(2, 2), pipe, view, point, nothing)
                z[j] = original - 0.1
                evaluate!(minus, zeros(2, 2), pipe, view, point, nothing)
                z[j] = original
                @test jacobian[:, j] ≈ (plus - minus) / 0.2 rtol=2e-6
            end
        end
        point = NetworkPoint([0.0, 0.0], [-101325.0], [0.0, 1.0], 0.0)
        @test_throws DomainError component_outputs!(Float64[], pipe, view, point, nothing)
    end
    for n in (1, 2, 3, 6), wall_type in (:rigid, :compliant)
        pressures = [1e5 + i * 1000 for i in 1:n]
        model = SegmentedPipeLP(; segments=n, initial_pressure_Pa=pressures, height_a_m=0.3, height_b_m=-0.2,
            wall_type, initial_flow_rate_m3_s=-3e-5)
        pipe = with_domain_parameters(model, [fluid, fluid])
        x = initial_states(pipe)
        offset = pipe_flow_offset_h(pipe)
        @test length(x) == component_states(pipe)
        @test x[1:n] == pressures
        @test all(x[(offset+1):end] .== -3e-5)
        x[(offset+1):end] .= range(-3e-5, 8e-5; length=n+1)
        view = LocalView([1, 2], 1:0, 1:length(x), 1:0, 1:0, 1:0)
        point = NetworkPoint([1.2e5, 9e4], x, Float64[], 0.0)
        residual = zeros(2)
        evaluate!(residual, zeros(2, 2), pipe, view, point, nothing)
        @test residual ≈ [-3e-5, -8e-5]
        dx = zero(x)
        state_derivatives!(dx, pipe, view, point, nothing)
        storage = 0.0
        for i in 1:n
            beta = hydraulic_bulk_modulus(fluid, x[i], 1.4)
            storage += π * 0.01^2 / 4 * 5 / n * dx[i] / beta
            if wall_type === :compliant
                storage += π * 0.01 / 2 * 5 / n * (1 + x[i] / beta) * dx[n + i]
            end
        end
        @test storage ≈ sum(residual) rtol=1e-12
        nodes = [1.2e5; pressures; 9e4]
        inertia = 870 * 5 / (n + 1) / (π * 0.01^2 / 4)
        for i in 1:(n + 1)
            q = x[offset + i]
            loss, _ = hydraulic_pipe_pressure(pipe.tube, q)
            available = nodes[i] - nodes[i+1] + 870 * 9.80665 * 0.5 / (n + 1)
            @test q * available ≈ q * loss + inertia * q * dx[offset + i] atol=1e-13
            @test q * loss >= 0
        end
    end
end
