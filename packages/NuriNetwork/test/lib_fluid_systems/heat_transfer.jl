# 507a 유용도 극한식, 독립적인 에너지 수지와 두 열 포트의 잔차 미분.
using NuriNetwork: LocalView, NetworkPoint, port_domains, component_states, component_inputs,
    initial_states, heat_transfer_point, exchanger_effectiveness, specific_dissipation,
    evaluate!, state_derivatives!

function transfer_residual(part, temperatures, walls, inputs)
    view = LocalView([1,2], 1:0, 1:length(walls), 1:4, 1:0, 1:0)
    point = NetworkPoint(temperatures, walls, inputs, 0.0)
    flow = zeros(2)
    jacobian = zeros(2,2)
    derivative = zeros(length(walls))
    evaluate!(flow, jacobian, part, view, point, nothing)
    if !isempty(walls)
        state_derivatives!(derivative, part, view, point, nothing)
    end
    return flow, jacobian, derivative
end

function check_transfer(part, inputs, walls=Float64[])
    temperatures = [355.0, 290.0]
    @test component_inputs(part) == 4
    @test component_states(part) == length(walls)
    @test length(port_domains(part)) == 2
    flow, jacobian, derivative = transfer_residual(part, temperatures, walls, inputs)
    @test all(isfinite, flow)
    @test all(isfinite, derivative)
    if isempty(walls)
        @test sum(flow) == 0
        @test flow[1] >= 0
        @test flow[1] ≈ jacobian[1,1] * 65
        @test all(iszero, first(transfer_residual(part, [291.0,291.0], walls, inputs)))
    else
        @test sum(flow) ≈ part.half_capacity_J_K * sum(derivative) atol=1e-10
    end
    for i in 1:2
        perturbation = zeros(2)
        perturbation[i] = 1e-3
        plus = first(transfer_residual(part, temperatures + perturbation, walls, inputs))
        minus = first(transfer_residual(part, temperatures - perturbation, walls, inputs))
        @test (plus - minus) ./ 2e-3 ≈ jacobian[:,i] rtol=1e-9
    end
    return flow, derivative
end

@testset "507a 유용도·비방열량 열전달" begin
    options = (area_1_m2=1, area_2_m2=1, fouling_1_K_m2_W=0, fouling_2_K_m2_W=0)
    coflow = EffectivenessNTUHeatTransfer(; options...)
    heat = [200.0,400.0,400.0,400.0]
    result = heat_transfer_point(coflow, heat...)
    @test result.ratio == 0.5
    @test result.ntu == 1
    @test result.effectiveness ≈ (1-exp(-1.5)) / 1.5
    @test heat_transfer_point(coflow, 200,400,-400,400).effectiveness ≈ (1-exp(-0.5)) / (1-0.5*exp(-0.5))
    @test heat_transfer_point(coflow, 200,400,-200,400).effectiveness ≈ 0.5
    @test heat_transfer_point(coflow, 0,400,0,400).transfer == 0
    @test heat_transfer_point(coflow, 0,400,500,400).transfer == 0
    @test heat_transfer_point(coflow, 1,0,-500,400).transfer == heat_transfer_point(coflow, 1,1,-500,400).transfer
    @test heat_transfer_point(coflow, 10,1e10,-10,1e10).effectiveness < 1
    @test heat_transfer_point(coflow, 1,400,-1-1e-15,400).effectiveness ≈ 200/201
    @test isempty(initial_states(coflow))
    @test exchanger_effectiveness(coflow, Inf, 1.0, -1, true) == 1.0
    for arrangement in (:parallel_counter, :shell_tube, :cross)
        for mixing in (:mixed_mixed, :mixed_unmixed, :unmixed_mixed, :unmixed_unmixed)
            part = EffectivenessNTUHeatTransfer(; options..., arrangement, cross_flow=mixing, shell_passes=3)
            for inputs in (heat, [-200.0,400,200,400], [700.0,200,100,500], [0.0,400,0,400])
                check_transfer(part, inputs)
                @test 0 <= heat_transfer_point(part, inputs...).effectiveness <= 1
            end
            @test exchanger_effectiveness(part, 0.4, 0, -1, true) ≈ 1-exp(-0.4)
            @test exchanger_effectiveness(part, 1e-18, 0.6, -1, true) ≈ 1e-18
        end
    end
    many = EffectivenessNTUHeatTransfer(; options..., arrangement=:shell_tube, shell_passes=1000000)
    @test 0.999 < heat_transfer_point(many, heat...).effectiveness <= 1
    @test 0.999 < heat_transfer_point(many, 200,400,200,400).effectiveness <= 1
    table = (transfer_units=[0.5,1.5], capacity_ratios=[0.0,1.0], effectiveness=[[0.4,0.3],[0.8,0.6]])
    tabulated = EffectivenessNTUHeatTransfer(; options..., arrangement=:table, table...)
    @test heat_transfer_point(tabulated, heat...).effectiveness ≈ 0.525
    @test exchanger_effectiveness(tabulated, 3, 0.0, 1, true) == 0.8
    check_transfer(tabulated, heat)
    dynamic = (wall_thermal_mass=true, wall_mass_kg=2, wall_specific_heat_J_kgK=490)
    wall = EffectivenessNTUHeatTransfer(; options..., dynamic..., initial_operating_point=[355.0,290,heat...])
    @test wall.half_capacity_J_K == 490
    @test all(290 .< initial_states(wall) .< 355)
    flow, derivative = check_transfer(wall, heat, initial_states(wall))
    @test maximum(abs, derivative) < 1e-12
    @test flow[1] ≈ 65 * result.transfer
    @test flow[1] ≈ -flow[2]
    check_transfer(wall, heat, [320.0,295.0])
    flow, derivative = check_transfer(wall, [200.0,400,0,400], [300.0,310.0])
    @test derivative[2] == 0
    @test derivative[1] ≈ 200 * (1-exp(-2)) * 55 / 490
    @test iszero(flow[2])
    @test initial_states(EffectivenessNTUHeatTransfer(;dynamic..., initial_wall_K=(325,315))) == [325,315]
    compatible = EffectivenessNTUHeatTransfer(; options..., model=:simscape_r2026a)
    @test compatible.capacity_offset_W_K ≈ 0.05
    @test heat_transfer_point(compatible, 0.005,400,500,400).rates[1] ≈ 0.005*tanh(0.3)
    @test heat_transfer_point(compatible, 0,400,500,400).transfer == 0
    @test_throws ArgumentError EffectivenessNTUHeatTransfer(; table...)
    @test_throws ArgumentError EffectivenessNTUHeatTransfer(; arrangement=:table, table..., effectiveness=[[0,1],[1,1.1]])
    @test_throws ArgumentError EffectivenessNTUHeatTransfer(initial_wall_K=(300,300))
    @test_throws ArgumentError EffectivenessNTUHeatTransfer(; dynamic..., initial_wall_K=(300,300), initial_operating_point=ones(6))
    @test_throws DomainError EffectivenessNTUHeatTransfer(; dynamic..., initial_operating_point=[-1,290,heat...])
    @test_throws ArgumentError EffectivenessNTUHeatTransfer(; dynamic..., wall_mass_kg=floatmax(Float64))
    @test_throws ArgumentError EffectivenessNTUHeatTransfer(wall_thermal_mass=1)
    @test_throws ArgumentError EffectivenessNTUHeatTransfer(shell_passes=1.5)
    @test_throws ArgumentError EffectivenessNTUHeatTransfer(wall_resistance_K_W=-1)
    @test_throws DomainError heat_transfer_point(coflow, NaN,2,3,4)

    grid = (flow_1_kg_s=[0.1,0.5], flow_2_kg_s=[0.2,0.4], dissipation_W_K=[[10,30],[40,60]])
    measured = SpecificDissipationHeatTransfer(; grid...)
    smooth = SpecificDissipationHeatTransfer(; grid..., model=:simscape_r2026a)
    strict = SpecificDissipationHeatTransfer(; grid..., capacity_check=:error)
    @test specific_dissipation(measured, 1000,0.3,2000,0.3) ≈ 35
    @test specific_dissipation(measured, 1000,-0.3,2000,-0.3) ≈ 35
    @test specific_dissipation(measured, 1000,0.8,2000,0.7) == 60
    @test specific_dissipation(measured, 1000,0,2000,0.3) == 0
    @test specific_dissipation(smooth, 1000,0,2000,0.3) == 1
    @test specific_dissipation(measured, 1,0.3,2000,0.4) == 0.3
    @test_throws DomainError specific_dissipation(strict, 1,0.3,2000,0.4)
    @test_throws DomainError specific_dissipation(measured, 0,0.3,2000,0.4)
    @test_throws DomainError specific_dissipation(measured, 1,NaN,2000,0.4)
    @test_throws ArgumentError SpecificDissipationHeatTransfer(; grid..., flow_1_kg_s=[0.1,0.1])
    @test_throws ArgumentError SpecificDissipationHeatTransfer(; grid..., dissipation_W_K=[[-1,3],[4,5]])
    @test_throws ArgumentError SpecificDissipationHeatTransfer(; grid..., capacity_check=:ignore)
    for part in (measured, smooth)
        for inputs in ([1000.0,0.3,2000,0.4], [1000.0,0,2000,-0.3], [1.0,0.3,2000,0.4])
            check_transfer(part, inputs)
        end
    end
end
