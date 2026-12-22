# 513a 냉매측 에너지 수지와 열 포트의 부호를 각각 확인한다.
using NuriNetwork: LocalView, NetworkPoint, port_domains, component_inputs, component_outputs,
    evaluate!, two_phase_initial_energy, TwoPhaseFluid

@testset "513a 냉동사이클 정격점" begin
    nominal = (cooling_W=100, cooling_cop=3, condenser_Pa=2e5, evaporator_Pa=1e5)
    fluid = TwoPhaseFluid()
    for power in (60.0, 100.0, 150.0), cop in (3.0, 5.0), eta in (0.9, 1.0)
        cycle = SystemLevelRefrigerationCycle2P(; nominal..., cooling_W=power,
            cooling_cop=cop, mechanical_efficiency=eta, fluid)
        @test port_domains(cycle) == (NuriNetwork.Thermal, NuriNetwork.Thermal)
        @test component_inputs(cycle) == 0
        @test component_outputs(cycle) == 4
        @test 0 < cycle.isentropic_efficiency < 1
        suction, discharge, condensed, expanded = cycle.enthalpies_J_kg
        @test discharge > suction > condensed
        @test condensed == expanded
        flow = cycle.mass_flow_kg_s
        @test flow * (suction - expanded) ≈ power
        @test flow * (discharge - suction) ≈ eta * power / cop
        @test flow * (discharge - condensed) ≈ cycle.condenser_W
        @test cycle.condenser_W ≈ power + eta * cycle.shaft_W
        @test cycle.evaporator_W / cycle.shaft_W ≈ cop

        view = LocalView([1, 2], 1:0, 1:0, 1:0, 1:4, 1:0)
        point = NetworkPoint([293.15, 420.0], Float64[], Float64[], 0.0)
        residual = zeros(2)
        jacobian = zeros(2, 2)
        evaluate!(residual, jacobian, cycle, view, point, nothing)
        @test residual ≈ [-power * (1 + eta / cop), power]
        @test iszero(jacobian)
    end
    cycle = SystemLevelRefrigerationCycle2P(; nominal..., fluid)
    for (index, pressure, expected) in ((1, 1e5, 10.0), (3, 2e5, -5.0))
        energy = two_phase_initial_energy(fluid, pressure, :enthalpy, cycle.enthalpies_J_kg[index])
        unorm = first(NuriNetwork.two_phase_normalized_energy(fluid, energy, pressure))
        temperature = NuriNetwork.two_phase_temperature(fluid, unorm, pressure)
        saturation = NuriNetwork.two_phase_temperature(fluid, index == 1 ? 1.0 : 0.0, pressure)
        @test temperature - saturation ≈ expected
    end
    for options in ((cooling_W=0,), (cooling_cop=-1,), (cooling_cop=500,), (mechanical_efficiency=1.1,),
            (evaporator_Pa=2e5,), (condenser_Pa=1e9,), (subcooling_K=1e6,), (superheat_K=Inf,),
            (condenser_Pa=NaN,), (mechanical_efficiency=0,), (superheat_K=0,), (subcooling_K=-1,))
        @test_throws ArgumentError SystemLevelRefrigerationCycle2P(; nominal..., options..., fluid)
    end
end
