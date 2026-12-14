# 057b 시제품: PB 시험 모델 P1~P3을 기존 속도 기반 병진 블록으로 만들고 독립 기준해와 비교한다.
# 강체 연결 (Mass With Length의 B-F, 힘 센서, Interface)은 기존 `ForceSensor` (v가 같고 힘을 구함)로 대신 둔다.
# PB 블록의 시작 위치는 손으로 계산해 기존 블록의 시작 상태로 넣는다.
# 경사 중력 −m g sin β는 상수 입력을 받는 `ControlledForceSource`로 대신 넣는다.
# 실행: julia --project=. prototypes/057-ab-pb/pb_prototype.jl

using NuriNetwork
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: BlockSystem, add_block!, connect!, simulate, SineWave, Constant

const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")

function sine(amplitude, bias, frequency_Hz, phase_rad)
    return SineWave(; amplitude, bias, frequency_Hz, phase_rad)
end

# 스프링 (B, F)의 기존 블록 시작 변형: φ0 = x_B − x_F + 정지 길이 (기존 블록은 R = B, C = F).
function build_P1()
    gravity_m_s2 = 9.81 * sind(30)
    network = PhysicalNetwork()
    add_component!(network, "S1", TranslationalSpring(; stiffness_N_m=200, initial_deformation_m=0 - 0.12 + 0.05), "ground", "n1")
    add_component!(network, "M1", Mass(; mass_kg=0.5, initial_velocity_m_s=0), "n1")
    add_component!(network, "M1link", ForceSensor(), "n1", "n2")
    add_component!(network, "FS", ForceSensor(), "n2", "n3")
    add_component!(network, "D1", TranslationalDamper(; damping_N_s_m=2), "n3", "ground")
    add_component!(network, "EXT", ControlledForceSource(), "n2", "ground")
    add_component!(network, "S2", TranslationalSpring(; stiffness_N_m=100, initial_deformation_m=0.32 - 0.40 + 0.1), "n3", "n4")
    add_component!(network, "M3", Mass(; mass_kg=0.3, initial_velocity_m_s=0.5), "n4")
    add_component!(network, "D2", TranslationalDamper(; damping_N_s_m=1.5), "n4", "ground")
    # 힘 구동기 (B = 1, F = 4): F가 +S를 받는다.
    add_component!(network, "FA", ControlledForceSource(), "n4", "n1")
    add_component!(network, "G1", ControlledForceSource(), "n1", "ground")
    add_component!(network, "G3", ControlledForceSource(), "n4", "ground")
    add_component!(network, "MS1", TranslationalMotionSensor(; initial_position_m=0.40), "n4", "ground")
    add_component!(network, "MS2", TranslationalMotionSensor(; initial_position_m=0.28), "n4", "n1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver=:sparse))
    add_block!(system, "u1", sine(2.0, 0.0, 0.5, 0.0))
    add_block!(system, "u2", sine(1.0, 0.5, 0.3, 0.5))
    add_block!(system, "g1", Constant(-0.5 * gravity_m_s2))
    add_block!(system, "g3", Constant(-0.3 * gravity_m_s2))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    connect!(system, ("g1", 1), ("net", 3))
    connect!(system, ("g3", 1), ("net", 4))
    # 망 출력: M1link, FS 힘, MS1 (v, x), MS2 (v, x).
    columns(y) = [y[3], y[4], y[2], y[6]]
    return system, columns
end

function build_P2(; interface_port=:B)
    network = PhysicalNetwork()
    add_component!(network, "VA", ControlledVelocitySource(), "n1", "ground")
    add_component!(network, "D3", TranslationalDamper(; damping_N_s_m=0.1), "ground", "n1")
    add_component!(network, "S3", TranslationalSpring(; stiffness_N_m=300, initial_deformation_m=0 - 0.15 + 0), "n1", "n2")
    add_component!(network, "M2", Mass(; mass_kg=0.2, initial_velocity_m_s=0), "n2")
    if interface_port == :B
        add_component!(network, "IF", ForceSensor(), "n2", "m1")
    else
        add_component!(network, "IF", ForceSensor(), "m1", "n2")
    end
    add_component!(network, "Mold", Mass(; mass_kg=0.1, initial_velocity_m_s=0), "m1")
    add_component!(network, "Dold", TranslationalDamper(; damping_N_s_m=2), "m1", "ground")
    add_component!(network, "S4", TranslationalSpring(; stiffness_N_m=150, initial_deformation_m=0.15 - 0.25 + 0.05), "n2", "n3")
    add_component!(network, "FS", ForceSensor(), "n3", "n4")
    add_component!(network, "D4", TranslationalDamper(; damping_N_s_m=0.5), "ground", "n4")
    add_component!(network, "EV", ControlledVelocitySource(), "n4", "ground")
    add_component!(network, "MS1", TranslationalMotionSensor(; initial_position_m=0.25), "n4", "n1")
    add_component!(network, "MS2", TranslationalMotionSensor(; initial_position_m=0.15), "n2", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver=:sparse))
    add_block!(system, "u1", sine(0.4, 0.0, 0.25, 0.0))
    add_block!(system, "u2", sine(0.1, 0.0, 0.4, pi / 2))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("u2", 1), ("net", 2))
    # 망 출력: IF, FS 힘, MS1 (v, x), MS2 (v, x).
    columns(y) = [y[3], y[4], y[2], y[6]]
    return system, columns
end

function build_P3()
    gravity_m_s2 = 3.7 * sind(20)
    network = PhysicalNetwork()
    add_component!(network, "SA", TranslationalSpring(; stiffness_N_m=100, initial_deformation_m=-0.1), "ground", "n1")
    add_component!(network, "MA", Mass(; mass_kg=1, initial_velocity_m_s=0), "n1")
    add_component!(network, "SC", TranslationalSpring(; stiffness_N_m=50, initial_deformation_m=-0.2), "ground", "n3")
    add_component!(network, "MC", Mass(; mass_kg=0.5, initial_velocity_m_s=0), "n3")
    add_component!(network, "MB", Mass(; mass_kg=0.4, initial_velocity_m_s=0), "n2")
    add_component!(network, "IF1", ForceSensor(), "n1", "m1")
    add_component!(network, "Sold", TranslationalSpring(; stiffness_N_m=80, initial_deformation_m=0), "m1", "m2")
    add_component!(network, "Dold", TranslationalDamper(; damping_N_s_m=0.5), "m1", "m2")
    add_component!(network, "IF2", ForceSensor(), "n2", "m2")
    add_component!(network, "EXT", ControlledForceSource(), "n2", "ground")
    add_component!(network, "GA", ControlledForceSource(), "n1", "ground")
    add_component!(network, "GC", ControlledForceSource(), "n3", "ground")
    add_component!(network, "MS1", TranslationalMotionSensor(; initial_position_m=0.1), "n1", "ground")
    add_component!(network, "MS3", TranslationalMotionSensor(; initial_position_m=0.2), "n3", "ground")
    add_component!(network, "MS2", TranslationalMotionSensor(; initial_position_m=0.0), "n2", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver=:sparse))
    add_block!(system, "u1", sine(0.5, 0.0, 0.5, 0.0))
    add_block!(system, "ga", Constant(-1.0 * gravity_m_s2))
    add_block!(system, "gc", Constant(-0.5 * gravity_m_s2))
    connect!(system, ("u1", 1), ("net", 1))
    connect!(system, ("ga", 1), ("net", 2))
    connect!(system, ("gc", 1), ("net", 3))
    # 망 출력: IF1, IF2 힘, MS1 (v, x), MS3 (v, x), MS2 (v, x).
    columns(y) = [y[4], y[6], y[7]]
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

function output_matrix(result, columns)
    outputs = result.outputs["net"]
    return reduce(vcat, [permutedims(columns(outputs[:, i])) for i in 1:size(outputs, 2)])
end

for (name, builder) in (("P1", build_P1), ("P2", build_P2), ("P3", build_P3))
    reference = read_csv(joinpath(DATA, "pb_translational_reference_$name.csv"))
    simscape = read_csv(joinpath(DATA, "simscape_pb_translational_$name.csv"))
    system, columns = builder()
    first_row = output_matrix(simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=5.0, n_steps=200), columns)[1, :]
    println(name, " t0 = ", first_row, " reference t0 = ", reference[1, 2:end])
    for method_type in (DormandPrince, BDF, NDF)
        errors = Float64[]
        simscape_error = NaN
        for rtol in (1e-6, 1e-8, 1e-10)
            system, columns = builder()
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=5.0, n_steps=200)
            values = output_matrix(result, columns)
            push!(errors, relative_error(values, reference))
            if rtol == 1e-10
                simscape_error = relative_error(values, simscape)
            end
        end
        println(name, " ", nameof(method_type), " reference = ", round.(errors; sigdigits=2), " simscape = ", round(simscape_error; sigdigits=2))
    end
end

# Interface 방향: P2의 강체 연결을 (n2, m1)과 (m1, n2)로 바꿔 비교한다.
for method_type in (DormandPrince, BDF, NDF)
    outputs = Dict{Symbol, Matrix{Float64}}()
    for port in (:B, :F)
        system, columns = build_P2(; interface_port=port)
        method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        outputs[port] = output_matrix(simulate(system, method; t_end=5.0, n_steps=200), columns)
    end
    difference = maximum(abs, outputs[:B] .- outputs[:F]) / maximum(abs, outputs[:B])
    println("P2 interface B vs F ", nameof(method_type), " relative difference = ", difference)
end

# 자유 낙하: 강체로 묶인 두 질량 (종속 상태)에 상수 중력 힘. ground로 가는 흐름 경로가 없다.
# x1(t) = −½ g sin β t², v1(t) = −g sin β t (g = 9.81, β = 0.4 rad).
function build_free_fall()
    gravity_m_s2 = 9.81 * sin(0.4)
    network = PhysicalNetwork()
    add_component!(network, "M1", Mass(; mass_kg=0.3, initial_velocity_m_s=0), "n1")
    add_component!(network, "SP", ForceSensor(), "n1", "n2")
    add_component!(network, "M2", Mass(; mass_kg=0.2, initial_velocity_m_s=0), "n2")
    add_component!(network, "M2link", ForceSensor(), "n2", "n3")
    add_component!(network, "G1", ControlledForceSource(), "n1", "ground")
    add_component!(network, "G2", ControlledForceSource(), "n2", "ground")
    add_component!(network, "MS", TranslationalMotionSensor(; initial_position_m=0.0), "n1", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver=:sparse))
    add_block!(system, "g1", Constant(-0.3 * gravity_m_s2))
    add_block!(system, "g2", Constant(-0.2 * gravity_m_s2))
    connect!(system, ("g1", 1), ("net", 1))
    connect!(system, ("g2", 1), ("net", 2))
    return system, gravity_m_s2
end

for method_type in (DormandPrince, BDF, NDF)
    system, gravity_m_s2 = build_free_fall()
    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    result = simulate(system, method; t_end=2.0, n_steps=20)
    y = result.outputs["net"]
    times = result.t
    velocity_error = maximum(abs, y[3, :] .+ gravity_m_s2 .* times)
    position_error = maximum(abs, y[4, :] .+ 0.5 * gravity_m_s2 .* times .^ 2)
    println("free fall ", nameof(method_type), " velocity error = ", velocity_error, " position error = ", position_error)
end
