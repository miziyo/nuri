# 축 각속도를 외부에서 정할 때 회전자 토크 평형, 전류, 각도와 손실 기울기를 검사한다.
@testset "관성이 0인 FEM 모터" begin
    network_api = NuriNetwork
    motor = FEMParameterizedPMSM(; inertia_kg_m2=0, initial_angle_rad=0.3, initial_currents_A=[1.0, 2.0, -3.0])
    @test network_api.component_states(motor) == 4
    @test network_api.initial_states(motor) == [1.0, 2.0, -3.0, 0.3]
    @test network_api.component_internals(motor) == 0
    @test isempty(network_api.momentum_states(motor))
    @test network_api.is_linear(motor)
    @test_throws ArgumentError FEMParameterizedPMSM(; inertia_kg_m2=-0.1)
    @test_throws ArgumentError FEMParameterizedPMSM(; inertia_kg_m2=0, initial_speed_rad_s=1)
    @test_throws ArgumentError ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_dq_loss_speed"; inertia_kg_m2=0)
    finite_motor = FEMParameterizedPMSM(; inertia_kg_m2=0.4, initial_speed_rad_s=2.5, initial_angle_rad=-1)
    @test network_api.component_states(finite_motor) == 5
    @test network_api.initial_states(finite_motor) == [0.0, 0.0, 0.0, 2.5, -1.0]
    @test network_api.component_internals(finite_motor) == 1
    @test network_api.momentum_states(finite_motor) == (4,)
    @test network_api.is_linear(finite_motor)

    @testset "철손 토크의 속도 기울기" begin
        _, loss_base = ElectricalFEMPMSMFixtures.fem_loss_tables(false)
        zero_W = zero(loss_base)
        tabulated = ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_dq_loss_speed"; inertia_kg_m2=0,
            loss_speeds_rad_s=[0.0, 100.0], rotor_loss_table_W=cat(zero_W, loss_base; dims=3),
            stator_loss_table_W=cat(zero_W, 2loss_base; dims=3))
        coefficients = ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_dq_loss"; inertia_kg_m2=0)
        empirical = FEMParameterizedPMSM(; inertia_kg_m2=0, iron_loss=:empirical,
            open_circuit_losses_W=[1, 2, 3], short_circuit_losses_W=[4, 3, 5])
        for machine in (motor, tabulated, coefficients, empirical)
            @test network_api.is_linear(machine) == (machine.iron_loss == :none)
            function torque_loss(speed)
                loss_W = sum(network_api.fem_pmsm_iron_losses(machine, -0.25, 0.7, speed))
                return network_api.fem_loss_torque_N_m(loss_W, speed)
            end
            for speed in (-122.0, -10.0, 0.0, 15.0, 151.0)
                derivative = network_api.fem_loss_speed_slope(machine, -0.25, 0.7, abs(speed))
                predicted = (derivative - abs(torque_loss(speed))) / (abs(speed) + 1)
                step = speed == 0 ? 1e-12 : 1e-5
                measured = (torque_loss(speed + step) - torque_loss(speed - step)) / (2step)
                @test isapprox(predicted, measured; rtol=5e-6, atol=1e-9)
            end
        end
    end

    @testset "구동축 속도에 따른 각도와 반력" begin
        for speed in (-2.5, 0.0, 4.0)
            net = PhysicalNetwork()
            machine = FEMParameterizedPMSM(; inertia_kg_m2=0, initial_angle_rad=0.23,
                parameterization=:sine_2d, damping_N_m_s_rad=0.07, iron_loss=:empirical,
                open_circuit_losses_W=[1, 2, 0.25], instrumented=true)
            for node in ("a", "b", "c")
                add_component!(net, "load_" * node, Resistor(; resistance_Ohm=0.2), node, "ground")
            end
            add_component!(net, "motor", machine, "a", "b", "c", "ground", "shaft", "ground")
            add_component!(net, "reaction", TorqueSensor(), "drive", "shaft")
            add_component!(net, "source", ControlledAngularVelocitySource(), "drive", "ground")
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(net))
            add_block!(system, "speed", Constant(speed))
            connect!(system, ("speed", 1), ("net", 1))
            solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
            result = simulate(system, solver; t_end=0.003, n_steps=12)
            signals = result.outputs["net"]
            @test size(signals) == (9, 13)
            @test all(isfinite, signals)
            @test maximum(abs, signals[8, :] .- speed) < 1e-10
            @test maximum(abs, signals[7, :] .- (0.23 .+ speed .* result.t)) < 1e-9
            # τ_R + T_e − Bω = 0. 토크 센서는 원천에서 모터를 향한다.
            @test maximum(abs, signals[9, :] .+ signals[4, :] .- 0.07 * speed) < 1e-8
            if speed == 0
                @test maximum(abs, signals[1:6, :]) < 1e-12
            else
                @test maximum(abs, signals[1:3, :]) > 0
                @test minimum(signals[5, :]) > 0
            end
        end
    end
end
