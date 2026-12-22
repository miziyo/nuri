# 507b 단일 유로의 수지, 압력 강하, 대류, 영유량 및 물리 신호.
using NuriNetwork: LocalView, NetworkPoint, component_outputs!, port_domains, component_states,
    component_internals, initial_states, initial_internals, evaluate!, state_derivatives!,
    channel_drop, channel_film, channel_weight, channel_volume_heat, channel_density, gas_enthalpy,
    tl_density, tl_internal_energy, tl_expansion, tl_specific_heat, tl_bulk_modulus

function channel_equations(c, nodes, states)
    view = LocalView(collect(1:5), 6:length(nodes), 1:length(states), 1:0, 1:2, 1:0)
    point = NetworkPoint(nodes, states, Float64[], 0.0)
    jacobian = zeros(length(nodes), length(nodes))
    residual = zeros(length(nodes))
    evaluate!(residual, jacobian, c, view, point, nothing)
    return residual, jacobian, view, point
end

function check_channel(c, liquid, mass, dissipation)
    pressure, temperature = 201025.0, 298.7
    states = initial_states(c)
    variables = initial_internals(c)
    @test component_internals(c) == length(variables)
    @test component_states(c) == length(states)
    @test length(port_domains(c)) == 5
    variables[1:7] .= (mass, -mass, 8800, -8350, 308, 301, 250)
    z = vcat([202050.0,312.4,200000.0,300.2,302.0], variables)
    residual, jacobian, view, point = channel_equations(c, z, states)
    @test residual[1:5] == [mass,8800,-mass,-8350,250]
    @test all(isfinite, residual)
    @test all(isfinite, jacobian)
    for i in eachindex(z)
        # 질량 유량은 작은 운동 에너지 차를 400 kJ/kg 안팎의 전엔탈피에서 빼므로 4차 중앙차분을 쓴다.
        step = i in (6,7) ? 1e-3 * abs(z[i]) : 2e-6 * max(abs(z[i]), 1e-3)
        plus, minus = copy(z), copy(z)
        plus[i] += step
        minus[i] -= step
        numerical = (first(channel_equations(c, plus, states)) - first(channel_equations(c, minus, states))) / (2*step)
        if i in (6,7)
            plus[i] += step
            minus[i] -= step
            wide = (first(channel_equations(c, plus, states)) - first(channel_equations(c, minus, states))) / (4*step)
            numerical = (4 * numerical - wide) / 3
        end
        scale = vec(maximum(abs, jacobian; dims=2))
        tolerance = 3e-5 .* abs.(numerical) .+ 1e-8 .* scale .+ 1e-10
        @test all(abs.(jacobian[:,i] - numerical) .<= tolerance)
    end
    derivative = zeros(length(states))
    state_derivatives!(derivative, c, view, point, nothing)
    output = zeros(2)
    component_outputs!(output, c, view, point, nothing)
    @test all(isfinite, output)
    if dissipation
        @test output[2] == mass
        @test output[1] > 0
    else
        @test sign(output[1]) == sign(mass)
        @test output[2] > 0
    end
    expected_heat = sum(residual[[2,4,5]])
    density = channel_density(c.fluid, temperature, pressure)
    if c.dynamic && liquid
        expansion = tl_expansion(c.fluid, temperature, pressure).value
        modulus = tl_bulk_modulus(c.fluid, temperature, pressure).value
        @test derivative[1] ≈ expansion * modulus * derivative[2]
    elseif c.dynamic
        @test derivative[1] / pressure ≈ derivative[2] / temperature
    else
        density = channel_density(c.fluid, c.nominal_temperature_K, c.nominal_pressure_Pa)
        if liquid
            expansion = tl_expansion(c.fluid, temperature, pressure).value
            modulus = tl_bulk_modulus(c.fluid, temperature, pressure).value
            @test derivative[1] ≈ expansion * modulus * derivative[2]
        end
    end
    cv = channel_volume_heat(c.fluid, temperature, pressure)
    @test density * c.volume_m3 * cv * last(derivative) ≈ expected_heat
    states[end] = -5.0
    @test_throws DomainError component_outputs!(output, c, view, point, nothing)
end

@testset "507b 기체·열액체 열교환기 유로" begin
    for (constructor, liquid, specific) in ((HeatExchangerInterfaceG, false, false),
            (HeatExchangerInterfaceTL, true, false), (SpecificDissipationHeatExchangerInterfaceG, false, true),
            (SpecificDissipationHeatExchangerInterfaceTL, true, true))
        for dynamic in (true, false)
            component = constructor(dynamic_compressibility=dynamic, initial_pressure_Pa=201025,
                initial_temperature_K=298.7, threshold_kg_s=0.08)
            @test channel_weight(component, 0.0) == 0.5
            @test channel_weight(component, 10) == 1.0
            @test channel_weight(component, -10) == 0.0
            for mass in (0.021, -0.047, 0.63)
                check_channel(component, liquid, mass, specific)
            end
        end
        for invalid in ((area_m2=0,), (volume_m3=-1,), (dynamic_compressibility=1,),
                (nominal_pressure_Pa=NaN,), (threshold_kg_s=0,), (initial_temperature_K=0,))
            @test_throws ArgumentError constructor(; invalid...)
        end
    end
    for mode in (:loss_coefficient,:haaland,:tabulated_darcy,:tabulated_euler)
        channel = HeatExchangerInterfaceG(pressure_loss=mode, initial_pressure_Pa=201025,
            initial_temperature_K=298.7, heat_transfer=:gnielinski)
        check_channel(channel, false, 0.32, false)
        law = channel.law
        drop(mass) = channel_drop(law, mass, 0.01, 2.4, 18e-6)
        @test iszero(drop(0.0))
        @test drop(2e-4) ≈ 2 * drop(1e-4)
        @test drop(-0.4) ≈ -drop(0.4)
        @test drop(0.4) > 0
        for re in (2000,4000)
            flow = re * 18e-6 * 0.01 / 0.1
            @test drop(flow * (1 - 1e-10)) ≈ drop(flow * (1 + 1e-10)) rtol=1e-8
        end
        @test channel_film(law, 0, 18e-6, 0.026, 0.7) ≈ 3.66 * 0.026 / 0.1
    end
    channel = HeatExchangerInterfaceG()
    @test channel_drop(channel.law, 0.7, 0.01, 2.4, 18e-6) ≈ 0.1 * 0.7^2 / (4*2.4*0.01^2)
    @test channel_film(channel.law, 0.7, 18e-6, 0.026, 0.7) == 100
    empirical = SpecificDissipationHeatExchangerInterfaceTL(flow_kg_s=[0.3,0.7,1.2], drop_Pa=[1000,2000,4000])
    @test channel_drop(empirical.law, 0.0, 2.0) == 0
    @test channel_drop(empirical.law, 0.15, 2.0) ≈ 500
    @test channel_drop(empirical.law, -0.5, 1.0) ≈ -750
    @test channel_drop(empirical.law, 1.2, 0.5) ≈ 1000
    @test channel_drop(empirical.law, 3.0, 1.0) ≈ 2000
    @test_throws ArgumentError HeatExchangerInterfaceTL(pressure_loss=:unknown)
    @test_throws ArgumentError HeatExchangerInterfaceG(laminar_reynolds=4400)
    @test_throws ArgumentError HeatExchangerInterfaceG(roughness_m=0.11)
    @test_throws ArgumentError HeatExchangerInterfaceG(heat_transfer=:tabulated_colburn, colburn_reynolds=[10,10,40])
    @test_throws ArgumentError HeatExchangerInterfaceTL(pressure_loss=:tabulated_darcy, friction_factors=[1,2])
    @test_throws ArgumentError HeatExchangerInterfaceTL(heat_transfer=:tabulated_nusselt, nusselt_numbers=[1 2; 3 4])
    @test_throws ArgumentError SpecificDissipationHeatExchangerInterfaceG(drop_Pa=[100,400,700])
    @test_throws ArgumentError SpecificDissipationHeatExchangerInterfaceG(flow_kg_s=[0,1], drop_Pa=[1,2])
    @test_throws ArgumentError SpecificDissipationHeatExchangerInterfaceTL(flow_kg_s=[0,1], drop_Pa=[1500,1250])
end
