# 508b 판형 열교환기의 마찰, 에너지 축적, 열전달 및 야코비안을 따로 확인한다.
module PlateExchangerChecks
using Test, NuriNetwork
using NuriNetwork: component_states, component_internals, component_inputs, component_outputs,
    port_domains, initial_states, initial_internals, LocalView, NetworkPoint, evaluate!, state_derivatives!,
    component_outputs!, exchanger_view, port_node, plate_rates, plate_storage, plate_pressure_drop,
    plate_friction, channel_port_conductance, port_conductance, plate_transition, plate_initial_wall

function residuals(exchanger, view, unknowns, states)
    point = NetworkPoint(unknowns, states, Float64[], 0.0)
    residual = zeros(length(unknowns))
    jacobian = zeros(length(unknowns),length(unknowns))
    evaluate!(residual, jacobian, exchanger, view, point, nothing)
    return residual, jacobian, point
end

function pressure_checks(side)
    law = side.law
    geometry = law.geometry
    density = 985.0
    viscosity = 8e-4
    unit = viscosity * geometry.flow_area_m2 / geometry.diameter_m
    drop(mass) = plate_pressure_drop(law, mass, density, viscosity)
    @test drop(0.0) == 0
    previous = 0.0
    for reynolds in (0.01,1.0,50.0,100.0,125.0,175.0,200.0,500.0,1000.0,1100.0,
            1500.0,1900.0,2000.0,2500.0,5000.0,10000.0)
        mass = reynolds*unit
        @test drop(mass) > previous
        @test drop(mass) ≈ -drop(-mass)
        @test drop(mass) * mass > 0
        previous = drop(mass)
    end
    for reynolds in (100,200,1000,2000)
        mass = reynolds*unit
        step = mass*1e-7
        left = (drop(mass) - drop(mass-step))/step
        right = (drop(mass+step) - drop(mass))/step
        @test left ≈ right rtol=1e-5
    end
end

function storage_checks(side, view, point, dx)
    pressure, inlet, outlet = point.x[view.states]
    dp, din, dout = dx[view.states]
    incoming = plate_storage(side.fluid, pressure, inlet, side.volume_m3)
    outgoing = plate_storage(side.fluid, pressure, outlet, side.volume_m3)
    unknowns = point.z[view.internals]
    mass_flow = sum(unknowns[1:2])
    energy = sum(unknowns[3:4]) + unknowns[7]
    mass = side.volume_m3 * (incoming.rho + outgoing.rho) / 2
    # 질량 및 출구 에너지 미분식을 역으로 대입한다.
    first_rate = incoming.mass_p * dp + incoming.mass_t * din
    second_rate = outgoing.mass_p * dp + outgoing.mass_t * dout
    @test (first_rate + second_rate) / 2 ≈ mass_flow atol=1e-11
    rate = mass * outgoing.cp * dout + pressure * second_rate / outgoing.rho
    rate -= outlet * side.volume_m3 * dp * (-outgoing.mass_t / (side.volume_m3 * outgoing.rho))
    @test rate + mass_flow * outgoing.u ≈ energy atol=1e-8
end

function dynamics(exchanger, m1, m2)
    states = initial_states(exchanger)
    @test length(port_domains(exchanger)) == 8
    @test component_inputs(exchanger) == 0
    @test component_outputs(exchanger) == 2
    @test length(states) == component_states(exchanger)
    @test length(initial_internals(exchanger)) == component_internals(exchanger) == 18
    view = LocalView(collect(1:8), 9:26, 1:length(states), 1:0, 1:2, 1:0)
    left = exchanger_view(exchanger, view, 1)
    right = exchanger_view(exchanger, view, 2)
    unknowns = vcat([201000.0,341.0,200000.0,330.0,150000.0,291.0,150600.0,303.0],
        initial_internals(exchanger))
    states[2:3] .= (326.03,319.12)
    states[5:6] .= (293.25,294.33)
    rows = [port_node(left,5),port_node(right,5)]
    unknowns[rows] = states[[2,5]]
    unknowns[left.internals[1:4]] = [m1,-0.99*m1,102400.0,-62100.0]
    unknowns[right.internals[1:4]] = [m2,-1.02*m2,-14600.0,10980.0]
    residual, jacobian, point = residuals(exchanger, view, unknowns, states)
    @test all(isfinite, residual)
    @test all(isfinite, jacobian)
    # 입구와 출구를 구분한 상태에서 마찰과 열전달의 네 유량 편미분을 함께 확인한다.
    masses = [left.internals[1:2]...,right.internals[1:2]...]
    target = [rows...,masses...]
    for index in masses
        step = max(1e-6, abs(unknowns[index])*1e-5)
        plus, minus = copy(unknowns), copy(unknowns)
        plus[index] += step
        minus[index] -= step
        forward = first(residuals(exchanger, view, plus, states))
        backward = first(residuals(exchanger, view, minus, states))
        numerical = (forward[target]-backward[target]) / (2*step)
        @test numerical ≈ jacobian[target,index] atol=1e-5 rtol=2e-5
    end
    unknowns[left.internals[7]] = -residual[rows[1]]
    unknowns[right.internals[7]] = -residual[rows[2]]
    outputs = zeros(2)
    component_outputs!(outputs, exchanger, view, point, nothing)
    @test outputs == -residual[rows]
    closed = first(residuals(exchanger, view, unknowns, states))
    @test maximum(abs,closed[rows]) < 1e-10
    dx = zeros(length(states))
    state_derivatives!(dx, exchanger, view, point, nothing)
    @test all(isfinite, dx)
    storage_checks(exchanger.first, left, point, dx)
    storage_checks(exchanger.second, right, point, dx)
    if length(states) == 8
        @test exchanger.transfer.half_capacity_J_K * sum(dx[7:8]) + sum(outputs) ≈ 0.0 atol=1e-8
    else
        @test sum(outputs) ≈ 0.0 atol=1e-8
    end
end

@testset "508b 판형 열교환기" begin
    basic = PlateHeatExchangerTLTL()
    model = :simscape_r2026a
    matched = PlateHeatExchangerTLTL(; model)
    geometry = basic.first.law.geometry
    @test geometry.flow_area_m2 ≈ 0.0325
    @test geometry.heat_area_m2 ≈ 14.625
    @test geometry.diameter_m ≈ 0.01*26/(1.17*25)
    @test matched.first.law.geometry.diameter_m ≈ 0.01/1.17
    @test basic.first.volume_m3 + basic.second.volume_m3 ≈ 0.065
    @test channel_port_conductance(basic.first, 1) ≈ port_conductance(basic.first.fluid,0.01)/3
    @test plate_transition(500.0,1000,2000) == 0
    @test plate_transition(1500.0,1000,2000) == 0.5
    @test plate_transition(2500.0,1000,2000) == 1
    @test plate_friction(π/3, 500.0) > plate_friction(π/3, 5000.0)
    fixed = (pressure_loss=:constant, friction_factor=1.4, heat_transfer=:colburn)
    parallel = PlateHeatExchangerTLTL(; arrangement=:parallel, side_1=fixed, side_2=fixed, model)
    angled = PlateHeatExchangerTLTL(; chevron_degrees=45.0, depth_pitch_ratio=0.28, model)
    hot = (initial_temperature_K=313.0, initial_pressure_Pa=200500.0)
    cold = (initial_temperature_K=301.0, initial_pressure_Pa=150300.0)
    transient = PlateHeatExchangerTLTL(; side_1=hot, side_2=cold, thermal_resistance=true,
        thermal_mass=true, initial_wall_K=[310.0,307.0], model)
    @test transient.transfer.resistance_K_W ≈ 0.0005 / (25*0.5*15)
    @test 2 * transient.transfer.half_capacity_J_K ≈ 0.0005*25*0.5*7800*490
    @test all(t -> 301 < t < 313, plate_initial_wall(transient, 0, 0))
    for exchanger in (basic,matched,parallel,angled,transient)
        pressure_checks(exchanger.first)
        still = plate_rates(exchanger, 200500.0, (313.0,313.0), 0.0, 150300.0, (301.0,301.0), 0.0)
        @test still.convection == 0
        @test still.conduction > 0
        @test sum(still.films) == 0
        for (m1,m2) in ((2.9,-2.1),(-0.05,0.41),(-5.32,-10.0),(3.2,7.4),(0.0,0.0))
            dynamics(exchanger, m1, m2)
        end
    end
    for options in ((plates=0,), (plates=1.5,), (length_m=0,), (width_m=-1,), (spacing_m=0,),
            (arrangement=:cross,), (depth_pitch_ratio=-1,), (chevron_degrees=90,), (enlargement=0.5,),
            (thermal_mass=true,), (initial_wall_K=[301,302],), (thermal_resistance=1,),
            (side_1=(area_a_m2=-1,),), (side_2=(dynamic_compressibility=false,),),
            (side_2=(martin_coefficients=[1,2],),), (side_2=(manifold_loss=-1,),))
        @test_throws ArgumentError PlateHeatExchangerTLTL(; options...)
    end
end

end
