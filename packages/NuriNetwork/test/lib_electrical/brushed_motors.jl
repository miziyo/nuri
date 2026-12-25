# 작업 308a: 직류 브러시 전동기와 Machine Inertia의 매개변수 유도, 정상 상태, 등록을 검증한다.

using NuriODE: BDF

# 직류 전압 V를 + 단자에 걸고, 회전자에 부하 감쇠기를 단 회로망을 t_end까지 푼다. 출력은 [ω, i]다.
function brushed_motor_run(motor, voltage_V, load_N_m_s_rad, t_end)
    network = PhysicalNetwork()
    add_component!(network, "supply", DCVoltageSource(; voltage_V=voltage_V), "p", "ground")
    add_component!(network, "current", CurrentSensor(), "p", "m")
    add_component!(network, "motor", motor, "m", "ground", "ground", "r")
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=load_N_m_s_rad), "r", "ground")
    add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
    result = simulate(system, method; t_end=t_end, n_steps=10)
    outputs = result.outputs["net"]
    return outputs[2, end], outputs[1, end]
end

@testset "308a Electrical 직류 브러시 전동기·Machine Inertia" begin
    @testset "1. 매개변수 유도" begin
        # Universal Motor 기본값 (최대 토크)에서 문서 등가 회로 값 132.8 Ω, 0.1722가 나온다.
        universal = UniversalMotor()
        @test universal.resistance_Ohm ≈ 132.8 rtol = 2e-3
        @test universal.back_emf_constant_H ≈ 0.1722 rtol = 2e-3
        electrical = UniversalMotor(; parameterization=:electrical_power)
        @test electrical.resistance_Ohm ≈ 132.8 rtol = 2e-3
        @test electrical.back_emf_constant_H ≈ 0.1722 rtol = 2e-3
        # Shunt Motor 정격값에서 문서 등가 회로 값 (110 Ω, 2500 Ω, 5.11)에 가깝다.
        shunt = ShuntMotor(; parameterization=:rated)
        @test shunt.armature_resistance_Ohm ≈ 110 rtol = 1e-2
        @test shunt.field_resistance_Ohm ≈ 2500 rtol = 3e-2
        @test shunt.back_emf_constant_H ≈ 5.11 rtol = 5e-2
        # DC Motor: 유도한 값이 정지 토크와 무부하 속도를 다시 만든다.
        stall = EEDCMotor(; parameterization=:stall_torque, damping_N_m_s_rad=1e-8)
        k = stall.constant_V_s_rad
        R = stall.armature_resistance_Ohm
        @test k * 1.5 / R ≈ 0.24e-3
        @test k * (1.5 - k * 19100 * pi / 30) / R ≈ 1e-8 * 19100 * pi / 30
        rated = EEDCMotor(; parameterization=:rated_load, damping_N_m_s_rad=1e-8)
        k = rated.constant_V_s_rad
        R = rated.armature_resistance_Ohm
        rated_speed = 15000 * pi / 30
        @test k / R * (1.5 - k * rated_speed) - 1e-8 * rated_speed ≈ 0.08 / rated_speed
        noload = EEDCMotor(; damping_spec=:no_load_current, no_load_current_A=0.01)
        speed = (1.5 - 3.9 * 0.01) / noload.constant_V_s_rad
        @test noload.damping_N_m_s_rad ≈ noload.constant_V_s_rad * 0.01 / speed
        # 정격 부하와 무부하 전류: 무부하 전압 식과 정격 토크를 함께 다시 만든다.
        loaded = EEDCMotor(; parameterization=:rated_load, damping_spec=:no_load_current, no_load_current_A=0.01)
        k, R, B = loaded.constant_V_s_rad, loaded.armature_resistance_Ohm, loaded.damping_N_m_s_rad
        no_load_speed = 19100 * pi / 30
        @test R * 0.01 + k * no_load_speed ≈ 1.5
        @test B * no_load_speed ≈ k * 0.01
        @test k / R * (1.5 - k * rated_speed) - B * rated_speed ≈ 0.08 / rated_speed
        @test_throws ArgumentError EEDCMotor(; parameterization=:rated_load, damping_spec=:no_load_current)
        machine = MachineInertia()
        @test machine.inertia_kg_m2 ≈ 2 * 3.525 * 555e6 / (120pi)^2
        @test machine.damping_N_m_s_rad ≈ 39.0509 rtol = 1e-5
        @test initial_states(MachineInertia(; pole_pairs=2)) ≈ [60pi]
        @test_throws ArgumentError EEDCMotor(; field_type=:wound, parameterization=:stall_torque)
        @test_throws ArgumentError CompoundMotor(; coupling=1)
        @test_throws ArgumentError UniversalMotor(; parameterization=:ac)
    end

    @testset "2. 정상 상태" begin
        load = 1e-6
        # 영구 자석: ω = k V/(k² + R B), i = B ω/k.
        motor = EEDCMotor(; damping_N_m_s_rad=1e-9)
        k = motor.constant_V_s_rad
        speed, current = brushed_motor_run(motor, 1.5, load, 0.5)
        total = load + 1e-9
        @test speed ≈ k * 1.5 / (k^2 + 3.9 * total) rtol = 1e-7
        @test current ≈ total * speed / k rtol = 1e-7
        # Universal: i (R + L_af ω) = V, L_af i² = B ω.
        universal = UniversalMotor(; parameterization=:equivalent_circuit, damping_N_m_s_rad=0)
        speed, current = brushed_motor_run(universal, 200.0, 1e-4, 60.0)
        @test current * (132.8 + 0.1722 * speed) ≈ 200 rtol = 1e-7
        @test 0.1722 * current^2 ≈ 1e-4 * speed rtol = 1e-7
        # Shunt: i_f = V/R_f, i_a = (V − L_af i_f ω)/R_a, L_af i_f i_a = B ω.
        shunt = ShuntMotor(; damping_N_m_s_rad=0)
        speed, current = brushed_motor_run(shunt, 220.0, 1e-4, 60.0)
        field = 220 / 2500
        armature = (220 - 5.11 * field * speed) / 110
        @test current ≈ field + armature rtol = 1e-7
        @test 5.11 * field * armature ≈ 1e-4 * speed rtol = 1e-7
        # Compound long-shunt: i_p = V/R_p, V = k_v ω + (R_a + R_s) i_s, k_v i_s = B ω.
        compound = CompoundMotor(; damping_N_m_s_rad=0)
        speed, current = brushed_motor_run(compound, 100.0, 1e-3, 60.0)
        shunt_A = 100 / 303
        series_A = current - shunt_A
        constant = 0.69 * series_A + 0.64 * shunt_A
        @test constant * speed + 3.36 * series_A ≈ 100 rtol = 1e-7
        @test constant * series_A ≈ 1e-3 * speed rtol = 1e-7
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "m", "type" => "dc_motor", "nodes" => ["p", "ground", "ground", "r"],
            "Ra" => 2, "kv" => 0.01)
        @test NuriNetwork.network_component_from_params(params).constant_V_s_rad == 0.01
        compound = Dict{String, Any}("name" => "c", "type" => "compound_motor",
            "nodes" => ["p", "ground", "ground", "r"], "topology" => "short_shunt", "polarity" => "differential")
        @test NuriNetwork.network_component_from_params(compound).shunt_constant_H == -0.64
        machine = Dict{String, Any}("name" => "j", "type" => "machine_inertia", "nodes" => ["r"],
            "inertia_spec" => "inertia", "J" => 3)
        @test NuriNetwork.network_component_from_params(machine).inertia_kg_m2 == 3
    end
end
