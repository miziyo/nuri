# CD1의 기어 운동학 제약과 현재 회로망 모드의 제약 행을 확인한다.

using NuriODE: BDF, NDF

@testset "CD1 종속 상태의 출력 어긋남" begin
    for (method_type, rtol) in ((BDF, 1e-4), (NDF, 1e-4), (BDF, 1e-6))
        method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        _, result = gear_records("CD1", method)
        outputs = result.outputs["net"]
        first_velocity_rad_s = view(outputs, 1, :)
        third_velocity_rad_s = view(outputs, 3, :)
        violation = maximum(abs, 0.2 .* first_velocity_rad_s .+ third_velocity_rad_s)
        @test violation / maximum(abs, first_velocity_rad_s) <= 1e-14
    end
end

@testset "현재 회로망 작업 공간의 상태 제약 행" begin
    system = build_gear_system("CD1")
    rhs, x = NuriSystem.prepare_simulation(system)
    i = findfirst(==("net"), system.names)
    block = system.blocks[i]
    workspace = rhs.internal_states[i]
    derivative = rhs(x, 0.0)
    constraint_rows = state_constraint_rows(block, workspace)
    @test constraint_rows === workspace.reduction.constraint_states
    @test size(constraint_rows) == (size(workspace.reduction.left_null, 2), n_states(block))
    @test size(constraint_rows, 1) > 0
    network_derivative = view(derivative, rhs.ranges[i])
    @test norm(constraint_rows * network_derivative) <= 1e-12 * norm(constraint_rows) * norm(network_derivative)

    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(; voltage_V=1), "source", "ground")
    add_component!(network, "R", Resistor(), "source", "capacitor")
    add_component!(network, "C", Capacitor(; series_resistance_Ohm=0), "capacitor", "ground")
    rc_rhs, rc_x = NuriSystem.prepare_simulation(circuit_system(network))
    rc_rhs(rc_x, 0.0)
    @test state_constraint_rows(only(rc_rhs.system.blocks), only(rc_rhs.internal_states)) === nothing
end
