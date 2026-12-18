# 작업 409: Double-Acting Servo Cylinder (H), Double-Acting Servo Valve Actuator (IL).
# 기준값은 Simscape R2026a (ode15s, RelTol 1e-8, 기본값, p_B = 0 게이지)에서 잰 값이다.

const SERVO_TIMES = [0.0, 1e-3, 5e-3, 0.01, 0.05, 0.1]
const SERVO_PICKS = [1, 2, 6, 11, 51, 101]

# 공급 압력 차 Δp [Pa]로 서보 실린더를 돌려 (유량 센서 값, 위치)를 시각 SERVO_TIMES에서 반환한다.
function run_servo_cylinder(cylinder, drop_Pa; liquid=false)
    network = PhysicalNetwork()
    if liquid
        add_component!(network, "reservoir", ReservoirIL(), "n0")
        add_component!(network, "source", PressureSourceIL(; source_type=:constant, pressure_differential_Pa=drop_Pa),
            "n0", "n1")
        add_component!(network, "sensor", FlowRateSensorIL(), "n1", "n2")
        add_component!(network, "cylinder", cylinder, "n2", "n0")
    else
        add_component!(network, "source", HydraulicPressureSource(; source_type=:constant, pressure_Pa=drop_Pa),
            "ground", "n1")
        add_component!(network, "sensor", HydraulicFlowRateSensor(), "n1", "n2")
        add_component!(network, "cylinder", cylinder, "n2", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-14); t_end=0.1, n_steps=100)
    outputs = result.outputs["net"]
    return outputs[1, SERVO_PICKS], outputs[end, SERVO_PICKS]
end

@testset "409. Double-Acting Servo Cylinder (H): 관성 없는 1차계" begin
    for (drop_Pa, positions, flows) in (
            (0.05e5, [0, 3.322233e-6, 1.639194e-5, 3.224649e-5, 1.417343e-4, 2.432914e-4],
                [3.333333e-7, 3.311185e-7, 3.224054e-7, 3.118357e-7, 2.388438e-7, 1.71139e-7]),
            (0.2e5, [0, 1.328891e-5, 6.556773e-5, 1.28986e-4, 5.669373e-4, 9.731657e-4],
                [1.333333e-6, 1.324474e-6, 1.289622e-6, 1.247343e-6, 9.553751e-7, 6.845562e-7]))
        flow, position = run_servo_cylinder(DoubleActingServoCylinderH(), drop_Pa)
        @test position ≈ positions rtol = 2e-6 atol = 1e-12
        @test flow ≈ flows rtol = 2e-6
    end
    # 정지 안: 10 bar에서 평형 0.1 m가 행정 반 2.5 mm보다 크므로 정지에 붙어 천천히 들어간다.
    cylinder = DoubleActingServoCylinderH()
    view = valve_local_view(cylinder)
    dx = zeros(1)
    position = 2.5e-3 + 1e-5
    state_derivatives!(dx, cylinder, view, NetworkPoint([10e5, 0.0], [position], Float64[], 0.0), 0)
    driving = 1e-4 * 10e5 - 1e3 * position
    @test dx[1] ≈ driving / (150 + 1e12 * 1e-5) rtol = 1e-12
    # 정지에서 빠져나오는 쪽은 정지 감쇠가 없다.
    state_derivatives!(dx, cylinder, view, NetworkPoint([0.0, 10e5], [position], Float64[], 0.0), 0)
    @test dx[1] ≈ (-1e-4 * 10e5 - 1e3 * position) / 150 rtol = 1e-12
    check_valve_jacobian(cylinder, [3e5, 1e5]; states=[1e-3])
    check_valve_jacobian(cylinder, [3e5, 1e5]; states=[3e-3])
    @test_throws ArgumentError DoubleActingServoCylinderH(; damping_N_s_m=0)
end

@testset "409. Double-Acting Servo Valve Actuator (IL): 공칭 밀도 질량 유량" begin
    for (drop_Pa, positions, flows) in (
            (0.05e5, [0, 3.3222e-6, 1.63919e-5, 3.224646e-5, 1.417343e-4, 2.432914e-4],
                [3.31075e-4, 3.288752e-4, 3.202211e-4, 3.09723e-4, 2.372256e-4, 1.699796e-4]),
            (0.2e5, [0, 1.328891e-5, 6.556773e-5, 1.28986e-4, 5.669373e-4, 9.731657e-4],
                [1.3243e-3, 1.315501e-3, 1.280884e-3, 1.238892e-3, 9.489025e-4, 6.799184e-4]))
        flow, position = run_servo_cylinder(DoubleActingServoValveActuatorIL(), drop_Pa; liquid=true)
        @test position ≈ positions rtol = 2e-5 atol = 1e-12
        @test flow ≈ flows rtol = 2e-5
    end
    actuator = DoubleActingServoValveActuatorIL()
    check_valve_jacobian(actuator, [3e5, 1e5]; states=[1e-3])
    # 정지 안: 용수철·감쇠 정지 힘 k_s δ + b_s v.
    view = valve_local_view(actuator)
    dx = zeros(1)
    position = 2.5e-3 + 1e-6
    state_derivatives!(dx, actuator, view, NetworkPoint([10e5, 0.0], [position], Float64[], 0.0), 0)
    @test dx[1] ≈ (1e-4 * 10e5 - 1e3 * position - 1e10 * 1e-6) / 300 rtol = 1e-12
end
