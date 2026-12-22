# 513a 과도 모드. 열교환기 기체와 냉매의 저장에너지 및 망으로 전달하는 열량.
using NuriNetwork: ThermalRefrigerationCycle2P, LocalView, NetworkPoint, component_states,
    component_inputs, component_outputs, evaluate!, initial_states, state_derivatives!, component_outputs!

@testset "513a 독립 과도 열수지" begin
    nominal = (cooling_W=100, cooling_cop=3, condenser_Pa=2e5, evaporator_Pa=1e5)
    cycle = ThermalRefrigerationCycle2P(; nominal...)
    @test component_states(cycle) == 14
    @test component_inputs(cycle) == 1
    @test component_outputs(cycle) == 6
    condenser = cycle.condenser
    evaporator = cycle.evaporator
    @test all(>(0), condenser.mass_kg)
    @test all(>(0), evaporator.mass_kg)
    @test all(>(0), condenser.capacity_J_K)
    @test all(>(0), evaporator.capacity_J_K)
    @test issorted(collect(condenser.initial_J_kg); rev=true)
    @test issorted(collect(evaporator.initial_J_kg))
    @test condenser.gas_capacity_rate_W_K * (condenser.initial_K[1] - 293.15) ≈ 100 + 0.95 * 100 / 3
    @test evaporator.gas_capacity_rate_W_K * (420 - evaporator.initial_K[1]) ≈ 100

    # 비어 있지 않은 앞쪽 절점과 상태가 있는 망에서도 국부 인덱스가 맞아야 한다.
    view = LocalView([2, 3], 1:0, 2:15, 2:2, 2:7, 1:0)
    for speed in (0.0, 0.5, 1.0, 1.25), perturbation in (0.0, 0.05)
        states = [0.0; initial_states(cycle)]
        states[3] += 1000 * perturbation
        states[10] -= 1500 * perturbation
        states[6] += perturbation
        states[14] -= perturbation
        temperatures = [0.0, 293.15 + 2 * perturbation, 420.0 - perturbation]
        point = NetworkPoint(temperatures, states, [0.0, speed], 0.0)
        residual = zeros(3)
        jacobian = zeros(3, 3)
        rates = zeros(15)
        outputs = zeros(7)
        evaluate!(residual, jacobian, cycle, view, point, nothing)
        state_derivatives!(rates, cycle, view, point, nothing)
        component_outputs!(outputs, cycle, view, point, nothing)
        @test all(isfinite, rates)
        @test iszero(rates[1])
        @test outputs[2] > 0
        @test outputs[3] > 0
        @test outputs[6] ≈ -residual[2]
        @test outputs[7] ≈ residual[3]
        @test jacobian[2, 2] ≈ 100
        @test jacobian[3, 3] ≈ 100
        if speed == 0
            @test outputs[4] == 0
            @test outputs[5] == 0
        end

        stored_cond = sum(condenser.mass_kg .* rates[2:5])
        stored_evap = sum(evaporator.mass_kg .* rates[9:12])
        gas_cond = sum(condenser.capacity_J_K .* rates[6:8])
        gas_evap = sum(evaporator.capacity_J_K .* rates[13:15])
        fluid_power = outputs[4] * cycle.rating.mechanical_efficiency
        @test abs(gas_cond - outputs[2] - residual[2]) < 1e-10
        @test abs(gas_evap + outputs[3] - residual[3]) < 1e-10
        @test abs(stored_cond + stored_evap - fluid_power + outputs[2] - outputs[3]) < 1e-10
        total = stored_cond + stored_evap + gas_cond + gas_evap
        @test abs(total - fluid_power - sum(residual)) < 1e-10
    end
    @test_throws ArgumentError ThermalRefrigerationCycle2P(; nominal..., gas_volume_m3=0)
    @test_throws ArgumentError ThermalRefrigerationCycle2P(; nominal..., refrigerant_volume_m3=0)
    @test_throws ArgumentError ThermalRefrigerationCycle2P(; nominal..., condenser_gas_kg_s=0)
    @test_throws ArgumentError ThermalRefrigerationCycle2P(; nominal..., evaporator_gas_kg_s=-1)
    @test_throws ArgumentError ThermalRefrigerationCycle2P(; nominal..., evaporator_in_K=100)
end
