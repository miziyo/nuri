# 509c 입출구 온도와 습도가 다른 상태에서 젖은 면, 습공기, 열액체 및 벽의 수지를 확인한다.
module WetExchangerChecks
using Test, NuriNetwork
using NuriNetwork: component_states, component_internals, component_inputs, component_outputs,
    port_domains, initial_states, initial_internals, LocalView, NetworkPoint, evaluate!, state_derivatives!,
    component_outputs!, exchanger_view, port_node, plate_storage, plate_pressure_drop, wet_initial_wall,
    wet_point, wet_exchange, wet_saturation, wet_condensation, humid_state, condensed_water_enthalpy,
    saturation_specific_humidity, moist_air_humidity_ratio, moist_air_dry_basis_enthalpy, wet_effectiveness

function residuals(exchanger, view, unknowns, states)
    point = NetworkPoint(unknowns, states, Float64[], 0.0)
    residual = zeros(length(unknowns))
    jacobian = zeros(length(unknowns),length(unknowns))
    evaluate!(residual, jacobian, exchanger, view, point, nothing)
    return residual, jacobian, point
end

function storage_checks(side, view, point, dx)
    pressure, inlet, outlet = point.x[view.states]
    pressure += side.initial_pressure_Pa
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

function gas_budget(side, view, point, dx, fields, heat, outputs)
    a, b = fields
    mass = side.volume_m3*(a.rho+b.rho)/2
    ma,mb,qa,qb,wa,wb = point.z[view.internals[1:6]]
    dp,di,dout,xi,xo = dx[view.states]
    rate = (a.mass_p+b.mass_p)*dp + a.mass_t*di + b.mass_t*dout + a.mass_x*xi + b.mass_x*xo
    dm = side.volume_m3*rate/2
    vapor = mass*xo + dm*b.x
    bulk = wet_condensation(side,fields)
    drain = heat.drain + bulk*condensed_water_enthalpy(side.fluid,b.temp)
    power = dm*b.energy + mass*((b.cp-b.gas_constant)*dout + b.vapor_delta*xo)
    @test outputs[3] ≈ heat.water + bulk
    @test outputs[3] >= 0
    @test dm ≈ ma + mb - outputs[3] atol=1e-10
    @test vapor ≈ wa + wb - outputs[3] atol=1e-11
    @test dm - vapor ≈ ma + mb - wa - wb atol=1e-10
    @test power + drain ≈ qa + qb + outputs[2] atol=1e-7
end

function dynamics(c, ma, mb, mc, md, supersaturated)
    states = initial_states(c)
    @test component_inputs(c) == 0
    @test component_outputs(c) == 3
    @test length(port_domains(c)) == 10
    @test length(states) == component_states(c)
    @test length(initial_internals(c)) == component_internals(c) == 17
    @test states[[1,4]] == [0,0]
    view = LocalView(collect(1:10), 11:27, 1:length(states), 1:0, 1:3, 1:0)
    left, right = exchanger_view(c,view,1), exchanger_view(c,view,2)
    unknowns = vcat([201000.0,341.0,200000.0,330.0,150000.0,291.0,0.003,150600.0,303.0,0.009],
        initial_internals(c))
    rows = [last(left.nodes), last(right.nodes)]
    unknowns[left.internals[1:4]] = [ma,mb,42100.0,-22400.0]
    unknowns[right.internals[1:6]] = [mc,md,-15600.0,14010.0,-0.001,0.0012]
    states[1] += 120.0
    states[3] += 1.0
    states[4] -= 80.0
    states[6] -= 0.7
    states[8] *= 0.95
    if supersaturated
        states[8] = 1.01*saturation_specific_humidity(c.second.fluid,c.second.initial_pressure_Pa-80,states[6])
    end
    if c.transfer.half_capacity_J_K > 0
        states[end] += 0.8
    end
    residual, jacobian, point = residuals(c, view, unknowns, states)
    @test all(isfinite, residual)
    @test all(isfinite, jacobian)
    masses = [left.internals[1:2]...,right.internals[1:2]...]
    targets = [rows...,masses...]
    probe = NetworkPoint(unknowns,states .+ 1.37,Float64[],0.67)
    pattern = NuriNetwork.JacobianPatternRecorder(Int[],Int[])
    evaluate!(zeros(length(unknowns)),pattern,c,view,probe,nothing)
    for row in rows, column in masses
        if !iszero(jacobian[row,column])
            @test (row,column) in zip(pattern.rows,pattern.columns)
        end
    end
    for index in masses
        step = max(1e-9, abs(unknowns[index])*2e-6)
        plus, minus = copy(unknowns), copy(unknowns)
        plus[index] += step
        minus[index] -= step
        forward = first(residuals(c, view, plus, states))
        backward = first(residuals(c, view, minus, states))
        numerical = (forward[targets]-backward[targets]) / (2*step)
        @test numerical ≈ jacobian[targets,index] rtol=3e-4 atol=0.02
    end
    unknowns[left.internals[7]] = -residual[rows[1]]
    unknowns[right.internals[7]] = -residual[rows[2]]
    outputs = zeros(component_outputs(c))
    component_outputs!(outputs, c, view, point, nothing)
    @test outputs[1:2] == -residual[rows]
    closed = first(residuals(c, view, unknowns, states))
    @test maximum(abs, closed[rows]) < 1e-9
    dx = zeros(length(states))
    state_derivatives!(dx, c, view, point, nothing)
    @test all(isfinite, dx)
    _,_,fields,heat = wet_point(c,view,point)
    storage_checks(c.first,left,point,dx)
    gas_budget(c.second,right,point,dx,fields,heat,outputs)
    @test (wet_condensation(c.second,fields) > 0) == supersaturated
    stored = c.transfer.half_capacity_J_K * sum(dx[9:end])
    @test stored + sum(outputs[1:2]) ≈ 0.0 atol=1e-8
end

function rated(c,m1,m2)
    a,b = c.first,c.second
    t,p = a.initial_temperature_K,a.initial_pressure_Pa
    air = humid_state((air=b.fluid,), b.initial_temperature_K,b.initial_pressure_Pa,b.initial_fraction)
    return wet_exchange(c,p,(t,t),(air,air),(m1,-m1,m2,-m2),c.transfer.initial_wall_K)
end

@testset "509c 열액체와 습공기 일반 열교환기" begin
    cold = (initial_temperature_K=282,initial_pressure_Pa=200500,fouling_K_m2_W=0)
    hot = (initial_temperature_K=310,initial_pressure_Pa=150300,initial_specific_humidity=0.013,fouling_K_m2_W=0)
    basic = HeatExchangerTLMA()
    @test rated(basic,1.0,0.3).total == 0
    @test rated(basic,1.0,0.3).water == 0
    @test wet_effectiveness(HeatExchangerTLMA(arrangement=:counter).transfer,2.0,1.0,true) ≈ 2/3
    for model in (:standard,:simscape_r2026a)
        options = (;side_1=cold,side_2=hot,model)
        c = HeatExchangerTLMA(;options...)
        wall = wet_initial_wall(c,4.2,0.14)
        dynamic = HeatExchangerTLMA(;options...,wall_mass_kg=0.4,wall_specific_heat_J_kgK=600,initial_wall_K=wall)
        wet = rated(c,4.2,0.14)
        @test wet.total < 0
        @test 0 < wet.water < 0.14*hot.initial_specific_humidity
        @test wet.drain < 0
        @test wet.total ≈ rated(c,-4.2,-0.14).total
        @test wet.water ≈ rated(c,-4.2,-0.14).water
        @test rated(c,0.0,0.0).water == 0
        @test rated(c,0.0,0.0).total < 0
        @test rated(dynamic,4.2,0.14).q1 ≈ -wet.total
        @test rated(dynamic,4.2,0.14).q2 ≈ wet.total
        b = c.second
        for x in (0.004,0.011,0.015,0.018,0.028)
            p,t = 150300.0,310.0
            sat,cp = wet_saturation(b,(pressure=p,temp=t,x=x))
            xs = saturation_specific_humidity(b.fluid,p,sat)
            h(temp,fraction) = moist_air_dry_basis_enthalpy(b.fluid,temp,moist_air_humidity_ratio(fraction))
            @test cp > 0
            @test h(sat,xs) ≈ h(t,x) atol=1e-6
            @test (sat > t) == (x > saturation_specific_humidity(b.fluid,p,t))
        end
        for pattern in (:mixed_mixed,:unmixed_mixed,:mixed_unmixed,:unmixed_unmixed)
            cross = HeatExchangerTLMA(;options...,cross_flow=pattern)
            for flow in (0.01,0.1,1.0,10.0)
                @test rated(cross,flow,0.14).total < 0
            end
        end
        warm = HeatExchangerTLMA(side_1=(initial_temperature_K=338,),side_2=hot,model=model)
        for unit in (c,warm,dynamic)
            for (ma,mb,mc,md) in ((3.8,-4.1,0.14,-0.15),(-4.0,3.9,-0.20,0.19),
                    (0.7,-0.8,-0.17,-0.15),(0.02,-0.017,0.05,0.06))
                dynamics(unit,ma,mb,mc,md,false)
            end
            dynamics(unit,-1.2,1.1,0.15,-0.14,true)
        end
        for law in (c.first.law,c.second.law), m in (1e-8,1e-4,0.5,2.0)
            drop = plate_pressure_drop(law,m,1.5,1.7e-5)
            @test drop > 0
            @test -drop ≈ plate_pressure_drop(law,-m,1.5,1.7e-5)
        end
    end
    for options in ((model=:unknown,), (arrangement=:mixed,), (cross_flow=:mixed,), (wall_mass_kg=-1,),
            (wall_mass_kg=1,), (initial_wall_K=[300,300],), (wall_resistance_K_W=-1,),
            (side_1=(area_m2=0,),), (side_1=(initial_specific_humidity=0.001,),),
            (side_2=(loss_coefficient=0,),), (side_2=(colburn_coefficients=[1,2],),),
            (side_2=(fin_efficiency=1.1,),), (side_2=(volume_m3=0,),),
            (side_2=(initial_specific_humidity=0.5,),), (side_2=(saturation_humidity=1.1,),),
            (side_2=(condensation_time_s=-1,),), (side_2=(fouling_K_m2_W=-1,),))
        @test_throws ArgumentError HeatExchangerTLMA(; options...)
    end
end

end
