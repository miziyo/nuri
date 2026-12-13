# 057a 시제품: AB 시험 모델 A1~A3을 기존 속도 기반 회전 블록으로 만들고 독립 기준해와 비교한다.
# 강체로 묶인 절점 (관성 B-F, 간격 블록, 토크 센서 양쪽)은 같은 ω를 가진다.
# AB 블록의 시작 각도는 손으로 계산해 기존 블록의 시작 상태로 넣는다.
# 실행: julia --project=. prototypes/057-ab-pb/ab_prototype.jl

using NuriNetwork
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: BlockSystem, add_block!, connect!, simulate, SineWave

const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")

function read_reference(name)
    rows = readlines(joinpath(DATA, "ab_rotational_reference_$name.csv"))[2:end]
    return reduce(vcat, [permutedims(parse.(Float64, split(row, ','))) for row in rows])
end

function sine(amplitude, bias, frequency_Hz, phase_rad)
    return SineWave(; amplitude, bias, frequency_Hz, phase_rad)
end

# 강체 연결 (관성의 B-F, 간격 블록, Interface)은 기존 `TorqueSensor` (ω가 같고 토크를 구함)로 대신 둔다.
# 명세처럼 절점을 따로 두고, 아무것에도 잇지 않은 F 절점 (A1의 n6, A3의 n2)도 남긴다.
function build_A1()
    network = PhysicalNetwork()
    # 스프링 1 (B = World, F = 1): φ0 = θB − θF + θu = 0 − 0.25 + 0.1.
    add_component!(network, "S1", RotationalSpring(; stiffness_N_m_rad=50, initial_deformation_rad=-0.15), "ground", "n1")
    add_component!(network, "J1", Inertia(; inertia_kg_m2=0.2, initial_velocity_rad_s=0), "n1")
    add_component!(network, "J1link", TorqueSensor(), "n1", "n2")
    add_component!(network, "SP", TorqueSensor(), "n2", "n3")
    add_component!(network, "TS", TorqueSensor(), "n3", "n4")
    add_component!(network, "D1", RotationalDamper(; damping_N_m_s_rad=0.4), "n4", "ground")
    add_component!(network, "EXT", ControlledTorqueSource(), "n3", "ground")
    # 스프링 2 (B = 4, F = 5): φ0 = 0.55 − 0.65 − 0.05.
    add_component!(network, "S2", RotationalSpring(; stiffness_N_m_rad=20, initial_deformation_rad=-0.15), "n4", "n5")
    add_component!(network, "J3", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=1.0), "n5")
    add_component!(network, "J3link", TorqueSensor(), "n5", "n6")
    add_component!(network, "D2", RotationalDamper(; damping_N_m_s_rad=0.3), "n5", "ground")
    # 토크 구동기 (B = 1, F = 5): F가 +S를 받는다.
    add_component!(network, "TA", ControlledTorqueSource(), "n5", "n1")
    add_component!(network, "MS1", RotationalMotionSensor(; initial_angle_rad=0.65), "n5", "ground")
    add_component!(network, "MS2", RotationalMotionSensor(; initial_angle_rad=0.4), "n5", "n1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver=:sparse))
    add_block!(system, "u1", sine(0.5, 0.0, 0.5, 0.0))
    add_block!(system, "u2", sine(0.2, 0.05, 0.3, 0.5))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    # 망 출력: J1link, SP, TS, J3link 토크, MS1 (ω, θ), MS2 (ω, θ).
    columns(y) = [y[5], y[6], y[3], y[8]]
    return system, columns
end

function build_A2(; interface_port=:B)
    network = PhysicalNetwork()
    add_component!(network, "VA", ControlledAngularVelocitySource(), "n1", "ground")
    add_component!(network, "D3", RotationalDamper(; damping_N_m_s_rad=0.1), "ground", "n1")
    add_component!(network, "S3", RotationalSpring(; stiffness_N_m_rad=30, initial_deformation_rad=-0.2), "n1", "n2")
    add_component!(network, "IN", RotationalInerter(; inertance_kg_m2=0.05, initial_velocity_rad_s=0), "n2", "ground")
    if interface_port == :B
        add_component!(network, "IF", TorqueSensor(), "n2", "m1")
    else
        add_component!(network, "IF", TorqueSensor(), "m1", "n2")
    end
    add_component!(network, "Jold", Inertia(; inertia_kg_m2=0.1, initial_velocity_rad_s=0), "m1")
    add_component!(network, "Dold", RotationalDamper(; damping_N_m_s_rad=0.2), "m1", "ground")
    add_component!(network, "S4", RotationalSpring(; stiffness_N_m_rad=15, initial_deformation_rad=-0.1), "n2", "n3")
    add_component!(network, "TS", TorqueSensor(), "n3", "n4")
    add_component!(network, "D4", RotationalDamper(; damping_N_m_s_rad=0.05), "ground", "n4")
    add_component!(network, "EV", ControlledAngularVelocitySource(), "n4", "ground")
    add_component!(network, "MS1", RotationalMotionSensor(; initial_angle_rad=0.3), "n4", "n1")
    add_component!(network, "MS2", RotationalMotionSensor(; initial_angle_rad=0.2), "n2", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver=:sparse))
    add_block!(system, "u1", sine(2.0, 0.0, 0.25, 0.0))
    add_block!(system, "u2", sine(0.5, 0.0, 0.4, pi / 2))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    # 망 출력: IF, TS 토크, MS1 (ω, θ), MS2 (ω, θ).
    columns(y) = [y[3], y[4], y[2], y[6]]
    return system, columns
end

function build_A3()
    network = PhysicalNetwork()
    add_component!(network, "J", Inertia(; inertia_kg_m2=0.5, initial_velocity_rad_s=3.0), "n1")
    add_component!(network, "Jlink", TorqueSensor(), "n1", "n2")
    add_component!(network, "TA", ControlledTorqueSource(), "n1", "ground")
    add_component!(network, "D", RotationalDamper(; damping_N_m_s_rad=0.05), "n1", "ground")
    add_component!(network, "MS", RotationalMotionSensor(; initial_angle_rad=0.0), "n1", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver=:sparse))
    add_block!(system, "u1", sine(0.3, 0.4, 0.2, 0.0))
    connect!(system, ("u1", 1), ("net", 1))
    # θ를 [−π, π)로 감싼다. 망 출력: Jlink 토크, MS (ω, θ).
    wrap(theta) = mod(theta + pi, 2pi) - pi
    columns(y) = [y[2], wrap(y[3])]
    return system, columns
end

function read_csv(path)
    rows = readlines(path)[2:end]
    return reduce(vcat, [permutedims(parse.(Float64, split(row, ','))) for row in rows])
end

function relative_error(values, reference)
    worst = 0.0
    for j in 2:size(reference, 2)
        scale = maximum(abs, reference[:, j])
        worst = max(worst, maximum(abs, values[:, j - 1] .- reference[:, j]) / scale)
    end
    return worst
end

for (name, builder) in (("A1", build_A1), ("A2", build_A2), ("A3", build_A3))
    reference = read_reference(name)
    simscape = read_csv(joinpath(DATA, "simscape_ab_rotational_$name.csv"))
    for method_type in (DormandPrince, BDF, NDF)
        errors = Float64[]
        simscape_error = NaN
        for rtol in (1e-6, 1e-8, 1e-10)
            system, columns = builder()
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=5.0, n_steps=200)
            outputs = result.outputs["net"]
            values = reduce(vcat, [permutedims(columns(outputs[:, i])) for i in 1:size(outputs, 2)])
            push!(errors, relative_error(values, reference))
            if rtol == 1e-10
                simscape_error = relative_error(values, simscape)
            end
        end
        println(name, " ", nameof(method_type), " reference = ", round.(errors; sigdigits=2), " simscape = ", round(simscape_error; sigdigits=2))
    end
end

# Interface 방향: A2의 강체 연결을 (n2, m1)과 (m1, n2)로 바꿔 비교한다.
for method_type in (DormandPrince, BDF, NDF)
    outputs = Dict{Symbol, Matrix{Float64}}()
    for port in (:B, :F)
        system, columns = build_A2(; interface_port=port)
        method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(system, method; t_end=5.0, n_steps=200)
        y = result.outputs["net"]
        outputs[port] = reduce(vcat, [permutedims(columns(y[:, i])) for i in 1:size(y, 2)])
    end
    difference = maximum(abs, outputs[:B] .- outputs[:F]) / maximum(abs, outputs[:B])
    println("A2 interface B vs F ", nameof(method_type), " relative difference = ", difference)
end
