# 509b 습공기 정격, 포트와 수증기, 벽과 배수까지 포함한 에너지 보존 및 야코비안.
module HumidExchangerChecks
using Test, NuriNetwork
using NuriNetwork: component_states, component_internals, component_inputs, component_outputs,
    port_domains, initial_states, initial_internals, LocalView, NetworkPoint, evaluate!, state_derivatives!,
    component_outputs!, exchanger_view, port_node, humid_exchange, rated_field, rated_indices,
    rated_capacity, rated_downstream, rated_flow, rated_threshold, rated_loss_density,
    rated_correlation, with_domain_parameters, HumidChannel, MoistAirProperties,
    humid_loss_density, humid_terms, humid_bulk, condensed_water_enthalpy

function residuals(exchanger, view, unknowns, states)
    point = NetworkPoint(unknowns, states, Float64[], 0.0)
    residual = zeros(length(unknowns))
    jacobian = zeros(length(unknowns),length(unknowns))
    evaluate!(residual, jacobian, exchanger, view, point, nothing)
    return residual, jacobian, point
end

function liquid_budget(channel, local_view, point, dx, heat)
    data = rated_field(channel, local_view, point)
    count = length(data)
    volume = channel.spec.volume_m3 / count
    density = sum(row -> row.rho, data) / count
    flow = sum(point.z[local_view.internals[1:2]])
    power = sum(point.z[local_view.internals[3:4]])
    dp = dx[local_view.states[1]]
    stored_mass = 0.0
    stored_energy = 0.0
    for i in eachindex(data)
        row = data[i]
        dt = dx[local_view.states[i+1]]
        stored_mass += volume*(row.mass_p*dp + row.mass_t*dt)
        capacity = density*row.cp-row.work
        @test rated_capacity(channel,row,density) ≈ capacity
        stored_energy += volume*(capacity*dt + row.energy_p*dp) + flow*row.energy/count
    end
    @test stored_mass ≈ flow atol=1e-11
    @test stored_energy ≈ power + heat atol=2e-8
end

# 벽 배수와 체적 안의 응축을 구분하고, 건공기와 수증기를 따로 합해 포트와 대조한다.
function budgets(c, side, local_view, point, dx, heat, reported)
    channel = side == 1 ? c.first : c.second
    data = rated_field(channel, local_view, point)
    count = length(data)
    paths = count ÷ 4
    volume = channel.spec.volume_m3 / count
    density = sum(row -> row.rho, data) / count
    ma, mb, qa, qb, wa, wb = point.z[local_view.internals[1:6]]
    dp = dx[local_view.states[1]]
    drain = sum(row -> row[side+4],heat)
    removal = zeros(count)
    for (k,pair) in enumerate(heat)
        index,col = rated_indices(k,side==2,paths)
        flow = ((4-col)*ma-col*mb)/4
        limit = rated_correlation(channel.spec,data[index],data[index+1]).threshold
        share = rated_downstream(flow,limit)
        removal[index] += (1-share)*pair[side+2]
        removal[index+1] += share*pair[side+2]
    end
    stored_mass = 0.0
    stored_energy = 0.0
    stored_water = 0.0
    for i in eachindex(data)
        row = data[i]
        dt = dx[local_view.states[i+1]]
        dw = dx[local_view.states[i+count+1]]
        condensed = humid_bulk(channel,row,volume)
        removal[i] += condensed
        drain += condensed * condensed_water_enthalpy(channel.fluid,row.temp)
        net = (ma+mb)/count - removal[i]
        stored_mass += volume*(row.mass_p*dp + row.mass_t*dt + row.mass_x*dw)
        stored_water += volume*density*dw + row.x*net
        stored_energy += volume*density*((row.cp-row.gas_constant)*dt + row.vapor_delta*dw) + row.energy*net
    end
    @test minimum(removal) >= 0.0
    @test sum(removal) ≈ reported atol=1e-13
    @test stored_mass ≈ ma+mb-reported atol=1e-11
    @test stored_water ≈ wa+wb-reported atol=1e-11
    @test stored_mass - stored_water ≈ ma+mb-wa-wb atol=1e-11
    @test stored_energy ≈ qa+qb+sum(row -> row[side],heat)-drain atol=2e-8
end

function layout(c, states)
    ports = length(port_domains(c))
    outputs = component_outputs(c)
    return LocalView(collect(1:ports), (ports+1):(ports+16), 1:length(states), 1:0, 1:outputs, 1:0)
end

function dynamics(c, ma, mb, mc, md)
    states = initial_states(c)
    @test length(states) == component_states(c)
    @test component_inputs(c) == 0
    two = c.first isa HumidChannel
    @test component_outputs(c) == (two ? 4 : 3)
    @test length(port_domains(c)) == (two ? 12 : 10)
    @test length(initial_internals(c)) == component_internals(c) == 16
    view = layout(c,states)
    left, right = exchanger_view(c, view, 1), exchanger_view(c, view, 2)
    ports = two ? [201000.0,341.0,0.007,200000.0,330.0,0.008] : [201000.0,341.0,200000.0,330.0]
    unknowns = vcat(ports, [150000.0,291.0,0.003,150600.0,303.0,0.009], initial_internals(c))
    rows = [last(left.nodes), last(right.nodes)]
    if two
        unknowns[left.internals[5:6]] = [0.002,-0.003]
    end
    unknowns[right.internals[5:6]] = [-0.001,0.0012]
    unknowns[left.internals[1:4]] = [ma,mb,42100.0,-22400.0]
    unknowns[right.internals[1:4]] = [mc,md,-15600.0,14010.0]
    states[first(left.states)] = 2300.0
    states[first(right.states)] = -1200.0
    if c.transfer.capacity_J_K > 0
        states[end] += 5.0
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
    heat = last(humid_terms(c,view,point))
    if two
        budgets(c,1,left,point,dx,heat,outputs[3])
    else
        liquid_budget(c.first,left,point,dx,outputs[1])
    end
    budgets(c,2,right,point,dx,heat,outputs[end])
    count = component_states(c.transfer)
    if count > 0
        stored = sum(dx[end-count+1:end]) * c.transfer.capacity_J_K/count
        @test stored + sum(outputs[1:2]) ≈ 0.0 atol=1e-8
    else
        @test sum(outputs[1:2]) ≈ 0.0 atol=1e-8
    end
end

function nominal(c)
    states = initial_states(c)
    view = layout(c,states)
    point = NetworkPoint(zeros(last(view.internals)), states, Float64[], 0.0)
    fields = ntuple(2) do i
        channel = i == 1 ? c.first : c.second
        field = rated_field(channel, exchanger_view(c, view, i), point)
        mass = channel.spec.mass_kg_s
        density = channel isa HumidChannel ? humid_loss_density(field) : rated_loss_density(field)
        drop = channel.loss * mass * hypot(mass, rated_threshold(channel.spec)) / (2*density)
        @test drop ≈ channel.spec.drop_Pa
        @test channel.geometry_m > 0
        field
    end
    first_mass = c.first.spec.mass_kg_s
    second_mass = c.second.spec.mass_kg_s
    if c.transfer.arrangement === :counter
        second_mass = -second_mass
    end
    rates = (first_mass,-first_mass,second_mass,-second_mass)
    cells = humid_exchange(c, view, point, fields, rates)
    @test length(cells) == (c.transfer.arrangement === :cross ? 9 : 3)
    @test sum(first,cells) ≈ -c.transfer.power_W rtol=1e-10
    @test sum(row -> row[2],cells) ≈ c.transfer.power_W rtol=1e-10
    @test all(cell -> abs(cell[1]+cell[2]) <= 1e-9, cells)
    @test all(cell -> first(cell)*c.transfer.power_W < 0, cells)
end

@testset "509b 습공기 정격 열교환기" begin
    for constructor in (SystemLevelHeatExchangerMAMA,SystemLevelHeatExchangerTLMA)
        for arrangement in (:counter,:parallel,:cross)
            for wall_mass_kg in (0.0,0.3)
                machine = constructor(; arrangement, wall_mass_kg)
                nominal(machine)
                for flows in ((0.12,-0.10,-0.07,0.091),(-0.13,0.17,0.035,-0.036),
                        (0.4,0.38,0.27,0.29),(0.0,0.0,0.0,0.0))
                    dynamics(machine, flows...)
                end
                heated = constructor(; arrangement, wall_mass_kg, power_W=-870,
                    side_1=(nominal_inlet_K=292,), side_2=(nominal_inlet_K=327,))
                nominal(heated)
            end
        end
        nominal(constructor(; outlet_1_K=329.15))
        for options in ((arrangement=:shell,), (power_W=0,), (power_W=Inf,), (power_W=-1200,),
                (power_W=10, outlet_1_K=330,), (wall_mass_kg=-0.1,), (initial_wall_K=302,),
                (wall_specific_heat_J_kgK=NaN,), (model=:unknown,), (side_1=(nominal_drop_Pa=110000,),),
                (side_2=(area_b_m2=0,),), (side_1=(volume_m3=0,),), (side_2=(nominal_mass_kg_s=0,),),
                (side_1=(coefficients=(0.02,0.8),),), (side_2=(coefficients=(0.02,-0.8,0.3),),))
            @test_throws ArgumentError constructor(; options...)
        end
    end
    for constructor in (SystemLevelHeatExchangerMAMA,SystemLevelHeatExchangerTLMA)
        for arrangement in (:counter,:parallel,:cross)
            for wall_mass_kg in (0.0,0.16)
                side_2 = (initial_temperature_K=305.0,initial_specific_humidity=0.012,initial_pressure_Pa=150300.0)
                wet = constructor(; arrangement, wall_mass_kg, side_2, side_1=(initial_temperature_K=276.0,),
                    initial_wall_K=wall_mass_kg > 0 ? 287.0 : nothing)
                dynamics(wet,0.12,-0.11,-0.09,0.10)
                dynamics(wet,-0.036,0.034,0.07,-0.072)
            end
        end
        for side_2 in ((nominal_specific_humidity=-0.01,), (initial_specific_humidity=1.0,),
                (nominal_specific_humidity=0.05,), (saturation_humidity=1.1,), (condensation_time_s=0.0,),
                (initial_temperature_K=288.0,initial_pressure_Pa=150300.0,initial_specific_humidity=0.012))
            @test_throws ArgumentError constructor(; side_2)
        end
    end
    @test_throws ArgumentError SystemLevelHeatExchangerMAMA(model=:simscape_r2026a,outlet_1_K=329.15)
    gas = SystemLevelHeatExchangerMAMA()
    other = MoistAirProperties(dry_air_gas_constant_J_kgK=291.0)
    params = (other,nothing,nothing,other,nothing,nothing,gas.second.fluid,nothing,nothing,
        gas.second.fluid,nothing,nothing)
    rebuilt = with_domain_parameters(gas,params)
    @test rebuilt.first.fluid === other
    @test rebuilt.first.loss < gas.first.loss
    @test rebuilt.second.fluid === gas.second.fluid
    @test with_domain_parameters(rebuilt,params) === rebuilt
end

end
