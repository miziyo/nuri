# 501h 수위, 열팽창 압력 및 저장 에너지의 미분식과 대수식의 압력·유량 편미분을 독립적으로 검사한다.
using NuriNetwork: LocalView, NetworkPoint, initial_states, initial_internals, evaluate!, state_derivatives!,
    component_outputs!, with_domain_parameters, tl_density, tl_internal_energy, tl_bulk_modulus, tl_expansion,
    tl_specific_heat, liquid_density, partial_loss, DEFAULT_THERMAL_LIQUID

@testset "501h 등온·열액체 부분 충전 관" begin
    for kind in (PartiallyFilledPipeIL, PartiallyFilledPipeTL)
        @test_throws ArgumentError kind(; initial_level_m=-0.1)
        @test_throws ArgumentError kind(; initial_level_m=5.1)
        @test_throws ArgumentError kind(; length_m=4)
        @test_throws ArgumentError kind(; drop_m=0)
        @test_throws ArgumentError kind(; gravity_m_s2=Inf)
        @test_throws ArgumentError kind(; laminar_reynolds=4000)
        @test_throws ArgumentError kind(; reference_pressure_Pa=0)
        @test_throws ArgumentError kind(; level_check=:unknown)
        model = kind(; length_m=10, drop_m=3, initial_level_m=1.5, area_m2=0.00023,
            hydraulic_diameter_m=0.014, added_length_m=3, reference_pressure_Pa=3e5)
        geometry = model.geometry
        # 마찰 길이의 하한을 지나면 길이는 수위에 비례한다.
        for flow in (0.0, 0.001, 0.06, 0.3)
            loss(level) = partial_loss(geometry, flow, 980.0, 0.0012, level)
            @test loss(0.0) == loss(0.03)
            @test loss(0.03) ≈ 0.01 * loss(3.0) atol=1e-12
            @test loss(1.5) ≈ loss(3.0) / 2
            @test loss(1.5) == -partial_loss(geometry, -flow, 980.0, 0.0012, 1.5)
            @test flow * loss(1.5) >= 0
        end
        tl = model isa PartiallyFilledPipeTL
        nodes = tl ? [3.8e5, 316.0, 3.2e5, 318.0] : [3.8e5, 3.2e5]
        positions = collect(eachindex(nodes))
        offset = length(nodes)
        indices = (offset + 1):(offset + (tl ? 7 : 2))
        x = initial_states(model)
        if tl
            @test x == [1.5, 293.15, 0.0]
            x[2] = 308.0
            x[3] = 4e4
        end
        view = LocalView(positions, indices, 1:length(x), 1:1, 1:1, 1:0)
        for (level, upstream, ma, mb) in ((1.5, 0.0, 0.0, -0.08), (1.5, -0.8, 0.0, 0.1), (3.0, 1.0, 0.1, -0.1))
            x[1] = level
            z = [nodes; ma; mb]
            if tl
                append!(z, [9500.0, -2000.0, 312.0, 307.0, 1.5e5])
            end
            point = NetworkPoint(z, x, [upstream], 0.5)
            dx = zero(x)
            state_derivatives!(dx, model, view, point, nothing)
            y = zeros(1)
            component_outputs!(y, model, view, point, nothing)
            @test y[1] == level
            fluid = model.fluid
            if tl
                density = tl_density(fluid, 308.0, 3.4e5).value
                beta = tl_bulk_modulus(fluid, 308.0, 3.4e5).value
                alpha = tl_expansion(fluid, 308.0, 3.4e5).value
                cv = tl_specific_heat(fluid, 308.0, 3.4e5).value - 308 * beta * alpha^2 / density
                mass = density * 0.0023 * (level / 3 + 0.0001)
                stored = mass * cv * dx[2]
                h = tl_internal_energy(fluid, 308.0, 3.4e5).value + nodes[1] / density
                @test stored + (ma + mb) * h + mb * 9.81 * level ≈ (upstream > 0 ? 7500.0 : -2000.0)
                @test dx[3] ≈ alpha * beta * dx[2]
            else
                density = liquid_density(fluid, 3e5)
            end
            @test dx[1] * density * 0.0023 / 3 ≈ ma + mb
            residual = zero(z)
            jacobian = zeros(length(z), length(z))
            evaluate!(residual, jacobian, model, view, point, nothing)
            @test residual[1] == ma
            @test residual[tl ? 3 : 2] == mb
            @test iszero(residual[indices[1]])
            for j in eachindex(z)
                if tl && j == indices[1] && iszero(ma)
                    # 무유량에서 풍상 전환 폭보다 작은 유량으로 검사한다.
                    step = 1e-11
                else
                    step = max(abs(z[j]), 0.01) * 1e-6
                end
                plus = zero(z)
                minus = zero(z)
                original = z[j]
                z[j] = original + step
                evaluate!(plus, zero(jacobian), model, view, point, nothing)
                z[j] = original - step
                evaluate!(minus, zero(jacobian), model, view, point, nothing)
                z[j] = original
                @test jacobian[:, j] ≈ (plus - minus) / (2 * step) rtol=3e-6 atol=2e-7
            end
            invalid = NetworkPoint(z, x, [1.0], 0.0)
            @test_throws DomainError evaluate!(zero(z), zero(jacobian), model, view, invalid, nothing)
            z[1] = -1.0
            @test_throws DomainError component_outputs!(y, model, view, point, nothing)
        end
    end
    @test_throws ArgumentError with_domain_parameters(PartiallyFilledPipeTL(; initial_temperature_K=10),
        [DEFAULT_THERMAL_LIQUID])
end
