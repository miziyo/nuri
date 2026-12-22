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

@testset "513a 신호로 구한 순간 압축기 상태" begin
    nominal = (cooling_W=100, cooling_cop=3, condenser_Pa=2e5, evaporator_Pa=1e5)
    cycle = SystemLevelRefrigerationCycle2P(; nominal..., compressor_signals=true)
    @test component_inputs(cycle) == 4
    @test component_outputs(cycle) == 8
    suction = cycle.enthalpies_J_kg[1]
    stage = NuriNetwork.cycle_compressor_point(cycle, 1e5, 2e5, suction)
    @test stage.outlet_J_kg > suction
    @test 0 < stage.volumetric_efficiency < 1
    for speed in (0.0, 0.5, 1.0, 1.25)
        result = NuriNetwork.cycle_compressor_point(cycle, 1e5, 2e5, suction, speed)
        @test result.mass_flow_kg_s ≈ stage.mass_flow_kg_s * speed
        @test result.shaft_W ≈ stage.shaft_W * speed
        @test result.shaft_W * cycle.mechanical_efficiency ≈ result.mass_flow_kg_s * (result.outlet_J_kg - suction)
        signals = [1e5, 2e5, suction, speed]
        view = LocalView([1, 2], 1:0, 1:0, 1:4, 1:8, 1:0)
        point = NetworkPoint([293.15, 420.0], Float64[], signals, 0.0)
        outputs = zeros(8)
        NuriNetwork.component_outputs!(outputs, cycle, view, point, nothing)
        @test outputs[1:4] ≈ [cycle.condenser_W, cycle.evaporator_W, cycle.shaft_W, cycle.mass_flow_kg_s]
        @test outputs[5:8] ≈ [result.shaft_W, result.mass_flow_kg_s, result.outlet_J_kg, result.volumetric_efficiency]
    end
    @test_throws ArgumentError NuriNetwork.cycle_compressor_point(cycle, 1e5, 2e5, suction, -1)
    @test_throws ArgumentError NuriNetwork.cycle_compressor_point(cycle, 2e5, 1e5, suction)
    @test_throws DomainError NuriNetwork.cycle_compressor_point(cycle, 1e5, 2e5, 500000)
    @test_throws DomainError NuriNetwork.cycle_compressor_point(cycle, 1e5, 2e5, 5000000)
    @test_throws ArgumentError SystemLevelRefrigerationCycle2P(; nominal..., compressor_signals=1)
    @test_throws ArgumentError SystemLevelRefrigerationCycle2P(; nominal..., volumetric_efficiency=1.01)
end

include("refrigeration_cycle_thermal.jl")
