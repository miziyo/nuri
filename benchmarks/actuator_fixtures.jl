# A1과 A2의 솔레노이드 회로 및 기준 기록을 벤치마크와 단위 테스트에서 공유한다.
module ActuatorFixtures

using NuriNetwork
using NuriSystem: BlockSystem, add_block!

export build_actuator_system, actuator_stop_s, actuator_reference, actuator_relative_error

const SOLENOID_MODELS = (
    A1=(stiffness_N_m=5e4, damping_N_s_m=50.0, stop_s=5e-3),
    A2=(stiffness_N_m=2e3, damping_N_s_m=5.0, stop_s=1e-2),
)

"""
    actuator_stop_s(name)

솔레노이드 모델 A1 또는 A2의 적분 구간 0 ≤ t ≤ t_end에서 끝 시각 t_end [s]를 반환한다.
"""
actuator_stop_s(name) = getproperty(SOLENOID_MODELS, Symbol(name)).stop_s

"""
    build_actuator_system(name)

전압 12 V와 200회 권선으로 구동하는 솔레노이드 시스템 A1 또는 A2를 만든다.
변환기의 dφ/dt = −Δv/Nw와 구동기의 dx/dt = v_R − v_C를 질량·스프링·감쇠기와 함께 적분한다.
센서 출력 순서는 전류 [A], 자속 [Wb], 속도 [m/s], 위치 [m]다.
"""
function build_actuator_system(name)
    model = getproperty(SOLENOID_MODELS, Symbol(name))
    network = PhysicalNetwork()
    # 시제품 build()의 센서 및 부품 추가 순서를 유지한다.
    add_component!(network, "I", CurrentSensor(), "e2", "e3")
    add_component!(network, "Flux", FluxSensor(), "m1", "m2")
    add_component!(network, "Motion", TranslationalMotionSensor(), "a", "ground")
    add_component!(network, "V", DCVoltageSource(12.0), "e1", "ground")
    add_component!(network, "R", Resistor(5.0), "e1", "e2")
    add_component!(network, "Coil", ElectromagneticConverter(; turns=200), "e3", "ground", "m1", "ground")
    add_component!(network, "Act", ReluctanceForceActuator(; area_m2=1e-4), "m2", "m3", "a", "ground")
    add_component!(network, "Core", FundamentalReluctance(; reluctance_1_H=1e5), "m3", "ground")
    add_component!(network, "Mass", Mass(; mass_kg=0.01), "a")
    add_component!(network, "Spring", TranslationalSpring(; stiffness_N_m=model.stiffness_N_m), "a", "ground")
    add_component!(network, "Damper", TranslationalDamper(; damping_N_s_m=model.damping_N_s_m), "a", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver=:sparse))
    return system
end

"""
    actuator_reference(name; simscape=false)

기준 CSV에서 시각 t [s]와 출력 y(t) = (전류 [A], 자속 [Wb], 위치 [m])를 읽는다.
출력 행렬의 행은 센서, 열은 기록 시각 순이다. simscape=true이면 Simscape 기록을 읽는다.
"""
function actuator_reference(name; simscape=false)
    prefix = simscape ? "simscape_actuator" : "actuator_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    rows = readlines(path)[2:end]
    records = Matrix{Float64}(undef, 4, length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:4, :])
end

"""
    actuator_relative_error(outputs, reference)

전류, 자속, 위치의 최대 상대 오차 maxⱼ(maxᵢ |yⱼᵢ − y_ref,ⱼᵢ| / maxᵢ |y_ref,ⱼᵢ|)를
반환한다. 속도는 기준 CSV에 없으므로 회로 출력의 1, 2, 4번 행을 비교한다.
"""
function actuator_relative_error(outputs, reference)
    worst = 0.0
    for (reference_index, output_index) in enumerate((1, 2, 4))
        reference_row = view(reference, reference_index, :)
        output_row = view(outputs, output_index, :)
        scale = maximum(abs, reference_row)
        error = maximum(abs, output_row .- reference_row)
        worst = max(worst, error / scale)
    end
    return worst
end

end
