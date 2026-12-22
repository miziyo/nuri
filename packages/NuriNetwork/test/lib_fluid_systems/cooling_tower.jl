# 509d 냉각탑의 공기·물 수지, 충전재 유용도와 수조 운동량을 확인한다.
module CoolingTowerChecks
using Test, NuriNetwork
using NuriNetwork: component_states, component_internals, component_inputs, component_outputs,
    port_domains, initial_states, initial_internals, LocalView, NetworkPoint, evaluate!, state_derivatives!,
    component_outputs!, tower_basin, tower_transfer, tower_inlet, tower_liquid_h, tower_units,
    tower_effectiveness, tl_density, tl_specific_heat, tl_internal_energy, JacobianPatternRecorder

function probe(c,water,outflow,airflow,humidity)
    automatic = c.automatic_makeup
    inputs = [airflow,101325.0,307.43,humidity]
    if !automatic
        append!(inputs,[0.00041,291.35])
    end
    nout = automatic ? 2 : 3
    view = LocalView(collect(1:4),5:10,1:2,1:length(inputs),1:nout,1:0)
    states = initial_states(c)
    fluid = c.tank.chamber.fluid
    @test component_states(c) == 2
    @test component_internals(c) == 6
    @test component_inputs(c) == length(inputs)
    @test component_outputs(c) == nout
    @test port_domains(c) == NuriNetwork.TL_TWO_PORTS
    @test port_domains(c) == port_domains(c.tank)[1:4]
    @test states[1] ≈ 1.6*tl_density(fluid,302.59,101325.0).value
    @test states[2] == 302.59
    states[1] -= 1.5
    states[2] += 0.37
    pressure = inputs[2]
    temp = states[2]
    density = tl_density(fluid,temp,pressure).value
    level = states[1]/(8*density)
    port_pressure = pressure + density*9.81*level - outflow^2/(2*density*0.01^2)
    unknowns = vcat([pressure,310.0,port_pressure,temp],initial_internals(c))
    qa = water*tower_liquid_h(fluid,pressure,310.0)
    qb = -outflow*tower_liquid_h(fluid,pressure,temp)
    unknowns[5:10] .= (water,qa,310.0,-outflow,qb,temp)
    point = NetworkPoint(unknowns,states,inputs,0.1)
    tank = tower_basin(c,view,point)
    @test tank.density ≈ density
    @test tank.level ≈ level
    @test tank.enthalpy ≈ tl_internal_energy(fluid,temp,pressure).value+pressure/density
    residual = zeros(10)
    jacobian = zeros(10,10)
    evaluate!(residual,jacobian,c,view,point,nothing)
    @test all(isfinite,residual)
    @test all(isfinite,jacobian)
    @test residual[1:4] ≈ [water,qa,-outflow,qb]
    @test abs(residual[5]) < 1e-8
    @test abs(residual[8]) < 1e-8
    @test jacobian[8,8] ≈ -outflow/(density*0.01^2)
    pattern = JacobianPatternRecorder(Int[],Int[])
    trial = NetworkPoint(unknowns,states .+ 1.37,fill(1.37,length(inputs)),0.67)
    evaluate!(zeros(10),pattern,c,view,trial,nothing)
    @test (8,8) in zip(pattern.rows,pattern.columns)
    @test_throws DomainError tower_basin(c,view,trial)
    dx = zeros(2)
    outputs = zeros(nout)
    state_derivatives!(dx,c,view,point,nothing)
    component_outputs!(outputs,c,view,point,nothing)
    @test all(isfinite,dx)
    @test all(isfinite,outputs)
    z = tower_transfer(c,water,310.0,temp,inputs[1:4]...)
    @test outputs[1] == z.heat
    @test outputs[2] == z.evaporation
    @test 0 <= z.effectiveness <= 1
    @test 0 <= z.ratio <= 1
    @test z.combined ≈ outputs[1]+outputs[2]*tower_liquid_h(fluid,pressure,z.film) atol=1e-9
    loss = water*c.drift + outputs[2]
    if automatic
        makeup = loss
        supply = c.makeup_K
        @test dx[1] ≈ water-outflow atol=1e-12
    else
        supply = inputs[6]
        makeup = inputs[5]*tl_density(fluid,supply,pressure).value
        @test outputs[3] ≈ level
        @test dx[1] ≈ water-outflow+makeup-loss atol=1e-12
    end
    # 독립적으로 수조의 물질 축적, 열용량, 출구의 중력 위치 에너지를 합한다.
    capacity = (states[1]+c.tank.dead_mass_kg)*tl_specific_heat(fluid,temp,pressure).value
    latent = outputs[2]*tower_liquid_h(fluid,pressure,z.film)
    thermal = dx[2]*capacity+dx[1]*tank.enthalpy+outputs[1]+latent
    source = qa*(1-c.drift)+qb+makeup*tower_liquid_h(fluid,pressure,supply)+outflow*9.81*level
    @test thermal ≈ source atol=1e-8
    if iszero(airflow) || iszero(water)
        @test iszero(outputs[1])
        @test iszero(outputs[2])
    end
    if !automatic
        inputs[5] = -1e-4
        @test_throws DomainError state_derivatives!(dx,c,view,point,nothing)
        inputs[5] = 1e-4
        inputs[6] = 2.0
        @test_throws DomainError state_derivatives!(dx,c,view,point,nothing)
    end
    states[1] = 0
    @test_throws DomainError tower_basin(c,view,point)
end

@testset "509d 냉각탑" begin
    for arrangement in (:counter,:cross)
        for ratio in (0.01,0.5,0.9999999,1.0), liquid_smaller in (true,false), ntu in (0.01,0.1,1.0,3.0)
            e = tower_effectiveness(arrangement,ntu,ratio,liquid_smaller)
            @test 0 < e < 1
            @test tower_units(arrangement,e,ratio,liquid_smaller) ≈ ntu rtol=2e-12
        end
        for rated in (36.0,27.0,49.0)
            c = CoolingTowerTLMA(;arrangement,nominal_air_rate=rated,nominal_water_out_K=303.8)
            z = tower_transfer(c,42.7,308.15,303.8,rated,101325.0,307.43,0.0167)
            @test z.combined ≈ c.fill.nominal_capacity_W rtol=1e-12
            @test z.heat > 0
            @test z.evaporation > 0
            @test 303.8 < z.film < 308.15
        end
        for automatic in (false,true)
            c = CoolingTowerTLMA(;arrangement,automatic_makeup=automatic,drift=0.003)
            for (water,outflow,air,humidity) in ((42.7,41.0,36.0,0.0167),(35.0,37.0,0.0,0.01),
                    (25.0,21.0,22.0,0.012),(35.0,41.0,1.0,0.015),(0.0,0.0,30.0,0.015))
                probe(c,water,outflow,air,humidity)
            end
        end
    end
    c = CoolingTowerTLMA()
    v = CoolingTowerTLMA(air_flow=:volume)
    f = CoolingTowerTLMA(air_flow=:fan_power)
    for humidity in (0.01,0.0167), p in (95000.0,101325.0), temp in (303.15,307.43,310.0)
        in0 = tower_inlet(f,7500.0,p,temp,humidity)
        in1 = tower_inlet(f,937.5,p,temp,humidity)
        @test in1.mass ≈ in0.mass/2
        nominal = tower_inlet(v,v.fill.nominal_volume_m3_s,p,temp,humidity)
        @test in0.mass^3 ≈ 36*nominal.mass^2
        @test in1.x == humidity
    end
    @test tower_inlet(f,7500.0,101325.0,307.43,0.0167).mass ≈ 36.0
    @test tower_inlet(v,v.fill.nominal_volume_m3_s,101325.0,307.43,0.0167).mass ≈ 36.0
    equal = tower_transfer(c,30.0,305.0,305.0,36.0,101325.0,307.43,0.0167)
    @test isfinite(equal.heat)
    @test_throws ArgumentError CoolingTowerTLMA(air_flow=:wrong)
    @test_throws ArgumentError CoolingTowerTLMA(arrangement=:parallel)
    @test_throws ArgumentError CoolingTowerTLMA(humidity=:unknown)
    @test_throws ArgumentError CoolingTowerTLMA(nominal_water_in_K=300)
    @test_throws ArgumentError CoolingTowerTLMA(nominal_specific_humidity=0.9)
    @test_throws ArgumentError CoolingTowerTLMA(nominal_air_rate=0.1)
    @test_throws ArgumentError CoolingTowerTLMA(automatic_makeup=0)
    @test_throws ArgumentError CoolingTowerTLMA(drift=1)
    @test_throws ArgumentError CoolingTowerTLMA(low_flow_length_m=0)
    @test_throws DomainError tower_inlet(c,-1.0,101325.0,300.0,0.01)
    @test_throws DomainError tower_inlet(c,1.0,101325.0,300.0,1.0)
    @test_throws DomainError tower_inlet(c,1.0,101325.0,300.0,-0.01)
    wet = CoolingTowerTLMA(humidity=:wet_bulb_temperature)
    @test_throws DomainError tower_inlet(wet,1.0,101325.0,300.0,310.0)
    @test_throws DomainError tower_transfer(c,-1.0,310.0,305.0,36.0,101325.0,307.43,0.0167)
end

end
