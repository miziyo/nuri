# 508c 유체별 정격 성능, 구간별 에너지와 질량, 교차류의 인덱스 및 유량 편미분.
module RatedExchangerChecks
using Test, NuriNetwork
using NuriNetwork: component_states, component_internals, component_inputs, component_outputs,
    port_domains, initial_states, initial_internals, LocalView, NetworkPoint, evaluate!, state_derivatives!,
    component_outputs!, exchanger_view, port_node, rated_exchange, rated_field, rated_indices,
    rated_capacity, rated_downstream, rated_flow, rated_threshold, rated_loss_density,
    rated_end, with_domain_parameters, GasProperties

function residuals(exchanger, view, unknowns, states)
    point = NetworkPoint(unknowns, states, Float64[], 0.0)
    residual = zeros(length(unknowns))
    jacobian = zeros(length(unknowns),length(unknowns))
    evaluate!(residual, jacobian, exchanger, view, point, nothing)
    return residual, jacobian, point
end

function conservation(channel, local_view, point, dx, heat)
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
        capacity = channel.fluid isa GasProperties ? density*(row.cp-287) : density*row.cp-row.work
        @test rated_capacity(channel,row,density) ≈ capacity
        stored_energy += volume*(capacity*dt + row.energy_p*dp) + flow*row.energy/count
    end
    @test stored_mass ≈ flow atol=1e-11
    @test stored_energy ≈ power + heat atol=2e-8
end

function dynamics(c, ma, mb, mc, md)
    states = initial_states(c)
    @test length(states) == component_states(c)
    @test component_inputs(c) == 0
    @test component_outputs(c) == 2
    @test length(port_domains(c)) == 8
    @test length(initial_internals(c)) == component_internals(c) == 16
    view = LocalView(collect(1:8), 9:24, 1:length(states), 1:0, 1:2, 1:0)
    left, right = exchanger_view(c, view, 1), exchanger_view(c, view, 2)
    unknowns = vcat([201000.0,341.0,200000.0,330.0,150000.0,291.0,150600.0,303.0], initial_internals(c))
    rows = [port_node(left,5),port_node(right,5)]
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
    outputs = zeros(2)
    component_outputs!(outputs, c, view, point, nothing)
    @test outputs == -residual[rows]
    closed = first(residuals(c, view, unknowns, states))
    @test maximum(abs, closed[rows]) < 1e-9
    dx = zeros(length(states))
    state_derivatives!(dx, c, view, point, nothing)
    @test all(isfinite, dx)
    conservation(c.first,left,point,dx,outputs[1])
    conservation(c.second,right,point,dx,outputs[2])
    count = component_states(c.transfer)
    if count > 0
        stored = sum(dx[end-count+1:end]) * c.transfer.capacity_J_K/count
        @test stored + sum(outputs) ≈ 0.0 atol=1e-8
    else
        @test sum(outputs) ≈ 0.0 atol=1e-8
    end
end

function nominal(c)
    states = initial_states(c)
    view = LocalView(collect(1:8), 9:24, 1:length(states), 1:0, 1:2, 1:0)
    point = NetworkPoint(zeros(24), states, Float64[], 0.0)
    fields = ntuple(2) do i
        channel = i == 1 ? c.first : c.second
        field = rated_field(channel, exchanger_view(c, view, i), point)
        mass = channel.spec.mass_kg_s
        drop = channel.loss * mass * hypot(mass, rated_threshold(channel.spec)) / (2*rated_loss_density(field))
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
    cells = rated_exchange(c, view, point, fields, rates)
    @test length(cells) == (c.transfer.arrangement === :cross ? 9 : 3)
    @test sum(first,cells) ≈ -c.transfer.power_W rtol=1e-10
    @test sum(last,cells) ≈ c.transfer.power_W rtol=1e-10
    @test all(cell -> abs(sum(cell)) <= 1e-9, cells)
    @test all(cell -> first(cell)*c.transfer.power_W < 0, cells)
end

@testset "508c 정격 성능 열교환기" begin
    for constructor in (SystemLevelHeatExchangerGG,SystemLevelHeatExchangerTLTL,SystemLevelHeatExchangerTLG)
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
    gas = SystemLevelHeatExchangerGG()
    @test gas.first.profile_K ≈ [333.15,329.81666666667,326.48333333333,323.15]
    @test gas.second.profile_K ≈ [303.15,299.81666666667,296.48333333333,293.15]
    @test gas.transfer.profile_K ≈ [316.48333333333,313.15,309.81666666667]
    @test rated_threshold(gas.first.spec) ≈ 1e-5
    @test rated_threshold(SystemLevelHeatExchangerGG(model=:simscape_r2026a).first.spec) ≈ 1e-4
    @test SystemLevelHeatExchangerGG(outlet_1_K=329.15).transfer.power_W ≈ 400
    @test_throws ArgumentError SystemLevelHeatExchangerGG(power_W=2500, arrangement=:parallel)
    @test_throws ArgumentError SystemLevelHeatExchangerGG(power_W=4100)
    other = GasProperties(specific_heat_J_kgK=1100)
    rebuilt = with_domain_parameters(gas, (other,nothing,other,nothing,gas.second.fluid,nothing,gas.second.fluid,nothing))
    @test rebuilt.first.profile_K[4] ≈ 333.15 - 10000/1100
    @test rebuilt.first.geometry_m != gas.first.geometry_m
    @test rated_indices(7, true, 3) == (3,3)
    @test rated_indices(7, false, 3) == (9,1)
    @test rated_flow(1.0,1.0,2) == 0
    @test rated_downstream(0.0,0.012) == 0.5
    for flow in (-1.0,-0.012,-0.003,0.0,0.003,0.012,1.0)
        @test 0 <= rated_downstream(flow,0.012) <= 1
        @test rated_downstream(flow,0.012)+rated_downstream(-flow,0.012) ≈ 1
    end
end

end
