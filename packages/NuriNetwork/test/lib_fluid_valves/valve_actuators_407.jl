# 작업 407: Spool Orifice Flow Force (IL)와 Proportional Valve Actuator.

@testset "407. Spool Orifice Flow Force (IL)" begin
    force = SpoolOrificeFlowForceIL(; hole_count=2, smoothing_factor=0)
    # 압력은 같고 (흐름 센서), 출력 F = −ṁ²/(ρ S) cos α.
    view = valve_local_view(force)
    mass_flow = 0.3
    position = 2e-3
    point = NetworkPoint([2e6, 2e6, mass_flow], Float64[], [position], 0.0)
    y = zeros(1)
    view = LocalView(view.nodes, view.internals, view.states, view.inputs, 1:1, view.guards)
    NuriNetwork.component_outputs!(y, force, view, point, initial_mode(force))
    angle = 2 * acos(1 - 2 * position / 5e-3)
    area = 2 * (5e-3)^2 / 8 * (angle - sin(angle)) + 1e-10
    density = NuriNetwork.liquid_density(NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID, 2e6)
    jet = 0.3663 + 0.8373 * (1 - exp(-position / (1.848e-5)))
    @test y[1] ≈ -mass_flow^2 / (density * area) * cos(jet) rtol = 1e-12
    residual, jacobian = valve_residual(force, [2e6, 1.9e6]; internals=[mass_flow], inputs=[position])
    @test residual[1] ≈ mass_flow
    @test residual[2] ≈ -mass_flow
    @test residual[3] ≈ 1e5
    @test component_outputs(force) == 1
    # 음의 방향: 같은 크기, 반대 부호.
    negative = SpoolOrificeFlowForceIL(; hole_count=2, smoothing_factor=0, opening_orientation=:negative)
    NuriNetwork.component_outputs!(y, negative, view, NetworkPoint([2e6, 2e6, mass_flow], Float64[], [-position], 0.0),
        initial_mode(negative))
    @test y[1] ≈ mass_flow^2 / (density * area) * cos(jet) rtol = 1e-12
end

@testset "407. Proportional Valve Actuator: 1차 지연과 행정 제한" begin
    actuator = ProportionalValveActuator(; actuator_gain_m=1e-3, time_constant_s=0.02, valve_stroke_m=4e-3)
    @test port_domains(actuator) == ()
    # 망 안에서 작동기 출력과 해석해 d(t) = d_∞ (1 − exp(−t/τ))를 비교한다.
    network = PhysicalNetwork()
    add_component!(network, "actuator", actuator)
    system = BlockSystem()
    add_block!(system, "command", SineWave(; amplitude=0.0, bias=3.0, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("command", 1), ("net", 1))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-14); t_end=0.1, n_steps=10)
    times = range(0.0, 0.1; length=11)
    expected = 3e-3 .* (1 .- exp.(-times ./ 0.02))
    @test maximum(abs, vec(result.outputs["net"]) .- expected) <= 1e-9
    # 명령이 행정보다 크면 행정에서 멈춘다.
    view = LocalView(Int[], 1:0, 1:1, 1:1, 1:1, 1:0)
    dx = zeros(1)
    NuriNetwork.state_derivatives!(dx, actuator, view, NetworkPoint(Float64[], [1e-3], [10.0], 0.0), 0)
    @test dx[1] ≈ (4e-3 - 1e-3) / 0.02
    @test_throws ArgumentError ProportionalValveActuator(; time_constant_s=0)
    @test_throws ArgumentError ProportionalValveActuator(; initial_position_m=1)
end

# 작동기 출력을 국소로 계산한다.
function actuator_output(actuator, pressures; states=Float64[])
    port_count = length(port_domains(actuator))
    view = LocalView(collect(1:port_count), 1:0, 1:component_states(actuator), 1:0, 1:1, 1:0)
    y = zeros(1)
    NuriNetwork.component_outputs!(y, actuator, view, NetworkPoint(Float64.(pressures), states, Float64[], 0.0), 0)
    return y[1]
end

@testset "407. 압력 작동기 (파일럿, 카트리지)" begin
    # 단동 파일럿: x = s clamp(((p_X − p_atm) A_X − F_pre)/(K s), 0, 1).
    pilot = PilotValveActuatorIL(; smoothing_factor=0)
    pressure = 101325 + 6e5
    expected = 5e-3 * min(max((6e5 * 1e-4 - 20) / (15e3 * 5e-3), 0.0), 1.0)
    @test actuator_output(pilot, [pressure]) ≈ expected rtol = 1e-12
    @test actuator_output(pilot, [101325 + 2e6]) ≈ 5e-3
    @test actuator_output(pilot, [101325.0]) == 0
    # 복동: Y 쪽이 더 세면 음의 위치.
    double = PilotValveActuatorIL(; actuator_type=:double_acting, smoothing_factor=0)
    output = actuator_output(double, [101325 + 1e5, 101325 + 8e5])
    @test output ≈ -5e-3 * ((7e5 * 1e-4 - 20) / 75) rtol = 1e-12
    @test port_domains(double) == (IsothermalLiquid, IsothermalLiquid)
    negative = PilotValveActuatorIL(; smoothing_factor=0, mechanical_orientation=:negative)
    @test actuator_output(negative, [pressure]) ≈ -expected rtol = 1e-12
    # 카트리지 (3포트): A_X = 2e-4, A_B = 1e-4, F = p_A A_A + p_B A_B − p_X A_X.
    cartridge = CartridgeValveActuatorIL(; smoothing_factor=0)
    force = 1e6 * 1e-4 + 4e5 * 1e-4 - 3e5 * 2e-4
    @test actuator_output(cartridge, [1e6, 4e5, 3e5]) ≈ 5e-3 * (force - 25) / 75 rtol = 1e-12
    four = HydraulicFourPortCartridgeValveActuator(; smoothing_factor=0)
    # 4포트도 A_B = A_X − A_A다 (PC Simscape 비교, 작업 175).
    force = 1e6 * 1e-4 + 4e5 * 1e-4 - 3e5 * 2e-4 - 2e5 * 1.5e-4
    @test actuator_output(four, [1e6, 4e5, 3e5, 2e5]) ≈ 5e-3 * min((force - 25) / 75, 1.0) rtol = 1e-12
    @test port_domains(four) == (Hydraulic, Hydraulic, Hydraulic, Hydraulic)
    # 유압 단동: 계기압.
    single = HydraulicSingleActingValveActuator(; smoothing_factor=0)
    @test actuator_output(single, [6e5]) ≈ expected rtol = 1e-12
    # 동역학: 출력은 상태, 미분은 (x_steady − x)/τ.
    dynamic = PilotValveActuatorIL(; smoothing_factor=0, actuator_dynamics=true, time_constant_s=0.05)
    @test actuator_output(dynamic, [pressure]; states=[1e-3]) == 1e-3
    view = LocalView([1], 1:0, 1:1, 1:0, 1:1, 1:0)
    dx = zeros(1)
    NuriNetwork.state_derivatives!(dx, dynamic, view, NetworkPoint([pressure], [1e-3], Float64[], 0.0), 0)
    @test dx[1] ≈ (expected - 1e-3) / 0.05 rtol = 1e-12
    @test_throws ArgumentError CartridgeValveActuatorIL(; port_count=5)
    @test_throws ArgumentError CartridgeValveActuatorIL(; area_ratio=1.5)
    @test_throws ArgumentError PilotValveActuatorIL(; actuator_type=:triple)
end

@testset "407. 파일럿 작동기가 망에서 밸브를 연다" begin
    # 압력 원천 → 체적실의 압력을 파일럿 작동기가 재고, 출력 위치를 망 출력으로 낸다.
    network = PhysicalNetwork()
    add_component!(network, "reservoir", ReservoirIL(), "n0")
    add_component!(network, "source", PressureSourceIL(), "n0", "x")
    add_component!(network, "actuator", PilotValveActuatorIL(; actuator_dynamics=true, time_constant_s=0.02), "x")
    system = BlockSystem()
    add_block!(system, "pilot", SineWave(; amplitude=0.0, bias=6e5, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("pilot", 1), ("net", 1))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-14); t_end=0.1, n_steps=10)
    steady = actuator_output(PilotValveActuatorIL(), [101325 + 6e5])
    times = range(0.0, 0.1; length=11)
    @test maximum(abs, vec(result.outputs["net"]) .- steady .* (1 .- exp.(-times ./ 0.02))) <= 1e-9
end
