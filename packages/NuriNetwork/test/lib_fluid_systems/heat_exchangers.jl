# 508a 두 유로의 열수지와 전달열의 입구 조건·유량 편미분을 독립적으로 검사한다.
using NuriNetwork: LocalView, NetworkPoint, component_states, component_inputs, component_outputs,
    component_internals, port_domains, initial_states, initial_internals, evaluate!, state_derivatives!,
    component_outputs!, exchanger_view, exchanger_operating_point, port_node, heat_transfer_point,
    specific_dissipation, exchanger_channels

function exchanger_equations(c, view, z, states, inputs)
    point = NetworkPoint(z, states, inputs, 0.0)
    jacobian = zeros(length(z), length(z))
    residual = zeros(length(z))
    evaluate!(residual, jacobian, c, view, point, nothing)
    return residual, jacobian, point
end

function check_exchanger(c, signals)
    n = length(port_domains(c))
    @test n == (isempty(signals) ? 8 : 5)
    @test component_inputs(c) == length(signals)
    states = initial_states(c)
    internal = initial_internals(c)
    @test length(states) == component_states(c)
    @test length(internal) == component_internals(c)
    view = LocalView(collect(1:n), n+1:n+length(internal), 1:length(states), 1:length(signals),
        1:component_outputs(c), 1:0)
    ports = [202050.0,336.23,200000.0,307.31]
    append!(ports, isempty(signals) ? [150600.0,301.73,150000.0,289.44] : [289.76])
    z = vcat(ports, internal)
    left = exchanger_view(c, view, 1)
    right = isempty(signals) ? exchanger_view(c, view, 2) : view
    heat = [port_node(left, 5), port_node(right, 5)]
    z[heat] = [336.23,289.76]
    z[left.internals[1:2]] = [0.72,-0.72]
    if isempty(signals)
        z[right.internals[1:2]] = [-0.47,0.47]
    end
    residual, jacobian, point = exchanger_equations(c, view, z, states, signals)
    @test all(isfinite, residual)
    @test all(isfinite, jacobian)
    operating = exchanger_operating_point(c, view, point)
    @test operating[1:2] == (336.23,289.76)
    if isempty(signals)
        @test length(exchanger_channels(c)) == 2
    else
        @test collect(operating[5:6]) == signals
    end
    # 벽이 없을 때 각 유로로 전달되는 열량은 한 번에 직접 구한 식과 같아야 한다.
    if component_states(c.transfer) == 0
        if c.transfer isa EffectivenessNTUHeatTransfer
            rate = heat_transfer_point(c.transfer, operating[3:6]...).transfer
        else
            rate = specific_dissipation(c.transfer, operating[3:6]...)
        end
        @test residual[heat[1]] ≈ rate * (336.23-289.76)
        @test residual[heat[2]] ≈ -residual[heat[1]]
    end
    # 열교환기의 야코비안에서 두 열 포트 행을 검사한다. 유로 자체의 잔차는 507b에서 검사한다.
    for i in eachindex(z)
        step = max(1e-5 * abs(z[i]), 1e-5)
        plus, minus = copy(z), copy(z)
        plus[i] += step
        minus[i] -= step
        fplus = first(exchanger_equations(c, view, plus, states, signals))
        fminus = first(exchanger_equations(c, view, minus, states, signals))
        numerical = (fplus[heat] - fminus[heat]) / (2*step)
        @test jacobian[heat,i] ≈ numerical rtol=5e-6 atol=1e-6
    end
    z[left.internals[7]] = -residual[heat[1]]
    if isempty(signals)
        z[right.internals[7]] = -residual[heat[2]]
    end
    output = zeros(component_outputs(c))
    component_outputs!(output, c, view, point, nothing)
    @test output == -residual[heat[1:length(output)]]
    closed = first(exchanger_equations(c, view, z, states, signals))
    @test abs(closed[heat[1]]) < 1e-10
    if isempty(signals)
        @test abs(closed[heat[2]]) < 1e-10
    end
    derivative = zeros(length(states))
    state_derivatives!(derivative, c, view, point, nothing)
    @test all(isfinite, derivative)
    if component_states(c.transfer) > 0
        heat_storage = c.transfer.half_capacity_J_K * sum(derivative[end-1:end])
        @test heat_storage ≈ sum(residual[heat]) atol=1e-9
    end
end

@testset "508a 기체·열액체 열교환기" begin
    inlet = (heat_area_m2=1.4, coefficient_W_m2K=520, dynamic_compressibility=false)
    exit_side = (heat_area_m2=0.7, heat_transfer=:gnielinski, initial_pressure_Pa=150300.0)
    wall = (wall_thermal_mass=true, wall_mass_kg=0.2, wall_specific_heat_J_kgK=410,
        initial_wall_K=[310.0,306.0])
    surface = (flow_1_kg_s=[0.1,0.5,1.0], flow_2_kg_s=[0.1,0.8],
        dissipation_W_K=[[10,15],[22,27],[38,50]])
    for constructor in (HeatExchangerG, HeatExchangerTL)
        check_exchanger(constructor(side_1=inlet), [480.0,600.0])
        check_exchanger(constructor(side_1=inlet, transfer=wall), [-480.0,600.0])
    end
    for constructor in (HeatExchangerGG, HeatExchangerGTL, HeatExchangerTLTL)
        check_exchanger(constructor(side_1=inlet, side_2=exit_side), Float64[])
        check_exchanger(constructor(side_1=inlet, side_2=exit_side, transfer=wall), Float64[])
    end
    for constructor in (SpecificDissipationHeatExchangerG, SpecificDissipationHeatExchangerTL)
        check_exchanger(constructor(transfer=surface), [2000.0,0.37])
    end
    for constructor in (SpecificDissipationHeatExchangerGG, SpecificDissipationHeatExchangerGTL,
            SpecificDissipationHeatExchangerTLTL)
        check_exchanger(constructor(transfer=surface), Float64[])
    end
    for options in ((arrangement=:shell_tube,shell_passes=3),
            (arrangement=:cross,cross_flow=:unmixed_unmixed), (arrangement=:cross,cross_flow=:mixed_unmixed),
            (arrangement=:table, transfer_units=[0.0,2.0], capacity_ratios=[0.0,1.0],
                effectiveness=[[0.0,0.0],[0.91,0.76]]))
        check_exchanger(HeatExchangerGTL(side_1=inlet, side_2=exit_side, transfer=options,
            model=:simscape_r2026a), Float64[])
    end
    coupled = SpecificDissipationHeatExchangerGTL
    compatible = (transfer=surface, model=:simscape_r2026a)
    @test coupled(transfer=surface).transfer.threshold_kg_s == 0
    @test coupled(; compatible...).transfer.threshold_kg_s == 1e-6
    @test SpecificDissipationHeatExchangerTL(; compatible...).transfer.threshold_kg_s == 1e-3
    for (a,b) in ((3e-4,7e-4), (9e-4,2e-4))
        c = coupled(; side_1=(threshold_kg_s=a,), side_2=(threshold_kg_s=b,), compatible...)
        @test c.transfer.threshold_kg_s == min(a,b)
        @test specific_dissipation(c.transfer, 1000.0, 0.0, 4200.0, 1.0) ≈ 1000 * min(a,b)
        @test specific_dissipation(c.transfer, 1000.0, 1.0, 4200.0, 0.0) ≈ 4200 * min(a,b)
    end
    strict = coupled(transfer=(; surface..., capacity_check=:error)).transfer
    @test_throws DomainError specific_dissipation(strict, 1000, 0, 4200, 1)
    @test_throws DomainError NuriNetwork.exchanger_rate(strict, (1000, 1, 0, 1))
    @test_throws DomainError NuriNetwork.exchanger_rate(strict, (1000, NaN, 4200, 1))
    @test HeatExchangerGG().transfer.area_m2 == (0.4,0.4)
    @test HeatExchangerG(side_1=inlet).transfer.area_m2 == (1.4,0.4)
    @test HeatExchangerGTL(transfer=(area_1_m2=1.0,)).first.law.heat_diameter_m ≈ 0.04
    @test_throws ArgumentError HeatExchangerTL(side_2=exit_side)
    @test_throws ArgumentError HeatExchangerGG(side_1=inlet, transfer=(area_1_m2=0.4,))
    @test_throws ArgumentError HeatExchangerGTL(transfer=(model=:standard,))
    @test_throws ArgumentError HeatExchangerGG(side_1=[1,2,3])
    @test_throws ArgumentError HeatExchangerGG(side_2=(pressure_loss=:invalid,))
    @test_throws ArgumentError HeatExchangerTLTL(side_1=(heat_area_m2=-1,))
end
