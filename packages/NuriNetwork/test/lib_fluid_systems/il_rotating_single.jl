# 502g 유량·압력차의 역관계와 조립 후의 잔차·야코비안을 독립적으로 확인한다.
@testset "502g 회전 단동 실린더" begin
    limit = sqrt((0.05^2 + 0.1^2) / 2)
    for radius in (limit, nextfloat(limit), 0.09, 0.049)
        @test_throws ArgumentError RotatingCylinderForceIL(; entry_radius_m=radius)
        @test_throws ArgumentError RotatingSingleActingActuatorIL(; entry_radius_m=radius)
    end
    for radius in (0.05, prevfloat(limit))
        @test RotatingCylinderForceIL(; entry_radius_m=radius).signed_factor_m4 > 0
        @test RotatingSingleActingActuatorIL(; entry_radius_m=radius).supply.channel.radius_m == radius
    end
    @test_throws ArgumentError RotatingSingleActingActuatorIL(; critical_reynolds=0)
    @test_throws ArgumentError RotatingSingleActingActuatorIL(; discharge_coefficient=0)
    @test_throws ArgumentError RotatingSingleActingActuatorIL(; channel_area_m2=0)
    @test_throws ArgumentError RotatingSingleActingActuatorIL(; initial_position_m=-0.05)
    @test_throws ArgumentError RotatingSingleActingActuatorIL(; initial_position_m=0.15)
    @test_throws ArgumentError RotatingSingleActingActuatorIL(; orientation=:invalid)
    fluid = NuriNetwork.IsothermalLiquidFluid(; density_kg_m3=870, bulk_modulus_Pa=1.5e9,
        kinematic_viscosity_m2_s=2e-5, air_fraction=0)
    for area in (1.5e-5, 1e-3)
        actuator = RotatingSingleActingActuatorIL(; dynamic_compressibility=false, channel_area_m2=area)
        @test actuator.chamber.interface.gain ≈ π * (0.1^2 - 0.05^2)
        @test component_inputs(actuator.supply) == 1
        @test component_internals(actuator.supply) == 1
        @test component_internals(RotatingSingleActingActuatorIL().supply) == 0
        supply = with_domain_parameters(actuator.supply, (fluid, fluid, nothing, nothing))
        channel = supply.channel
        view = LocalView([1, 2, 3, 4], 5:5, 1:0, 1:1, 1:0, 1:0)
        for speed in (0.0, 150.0, -400.0), delta in (-2e5, -1.0, 0.0, 1.0, 2e5)
            pressure = 3e6
            head = (speed * channel.radius_m)^2 / 2
            inlet = pressure + NuriNetwork.liquid_density(fluid, pressure) * head
            outlet = inlet - delta
            density = (NuriNetwork.liquid_density(fluid, inlet) + NuriNetwork.liquid_density(fluid, outlet)) / 2
            flow = first(NuriNetwork.liquid_orifice_mass_flow(fluid, area, Inf, 0.64, 150, false, inlet, outlet))
            drop, slope, density_slope = NuriNetwork.rotating_pressure_drop(channel, flow, density)
            @test drop ≈ delta atol=1e-9
            @test slope > 0
            @test isfinite(density_slope)
            values = [pressure, outlet, 0.0, 0.0, flow]
            residual = zeros(5)
            jacobian = zeros(5, 5)
            point = NetworkPoint(values, Float64[], [speed], 0.0)
            evaluate!(residual, jacobian, supply, view, point, nothing)
            @test residual[1] == -residual[2] == flow
            @test residual[3] == -residual[4]
            @test abs(residual[5]) < 1e-9
            for i in (1, 2, 5)
                step = i == 5 ? 1e-7 : 0.5
                plus = copy(values)
                minus = copy(values)
                plus[i] += step
                minus[i] -= step
                high = zeros(5)
                low = zeros(5)
                evaluate!(high, zeros(5, 5), supply, view, NetworkPoint(plus, Float64[], [speed], 0.0), nothing)
                evaluate!(low, zeros(5, 5), supply, view, NetworkPoint(minus, Float64[], [speed], 0.0), nothing)
                estimate = (high - low) / (2 * step)
                @test jacobian[:, i] ≈ estimate rtol=2e-7 atol=1e-8
            end
        end
    end
end
