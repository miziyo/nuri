# 작업 205: Driveline 변속기의 정상 상태 기어비를 Willis 식 기준해와 비교한다 (T1~T7).
# 기준해: 유성 기어 Willis 식 ω_S − ω_C = −r (ω_R − ω_C)와 잠긴 클러치의 ω_B = ω_F를
# 마디 연결표 (PC MATLAB에서 뽑은 Simscape 변속기 연결망)로 따로 세워 푼다. 입력 ω = 1일 때
# 출력 각속도의 역수가 기어비다. 모의는 입력 토크 1 N·m, 입력 관성 0.1, 출력 관성 1 kg·m²,
# 두 축 감쇠 0.05 N·m·s/rad로 20 s를 돌리고 끝 시각의 ω_B/ω_F를 쓴다 (모든 클러치가 잠긴 뒤).
# 작업 174: 같은 회로의 처음 5 s (0.05 s마다 두 축의 속도와 각)를 Simscape 기록과도 비교한다. 기록이 없는 사례는 건너뛴다.
# T3 4단, T4 6단 기록 (docs/problems/174, 8번): T4 6단은 막 맞물리는 클러치의 잠김 판정을 반올림 토크로 고친 뒤 맞는다 (작업 219).
module DrivelineTransmissionsBenchmark

using LinearAlgebra
using NuriNetwork
using NuriODE: DormandPrince, BDF
using NuriSystem
using Printf
using Test

# 잠긴 클러치는 정확한 구속식이라 기어비 오차는 반올림 수준이다 (관측 최대 7.5e-13, T2 DOPRI5).
const RATIO_LIMIT = 1e-10
const STOP_S = 20.0
const SIMSCAPE_LIMIT = 1e-5
const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))

# 연결표: 마디 이름, 유성 기어 (운반대, 링, 해, 링–해 비), 클러치 (기준, 반대, "case"는 케이스),
# 클러치 표 (행 = 최고단 … 1단, 후진, 중립). Ravigneaux 기어는 (SL, C, SS, R, r_sl, r_ss)로 적는다.
const TEN_SPEED = (
    planetary=(("pg1c", "pg1r", "s12", 92 / 44), ("in", "pg2r", "s12", 89 / 51), ("pg3c", "pg3r", "pg2r", 101 / 63),
        ("out", "pg1c", "pg3r", 85 / 23)),
    ravigneaux=(),
    clutches=(("case", "pg1r"), ("case", "s12"), ("pg2r", "shaft"), ("pg3c", "shaft"), ("in", "pg3r"),
        ("pg1c", "shaft")),
    table=([0, 1, 1, 1, 0, 1], [0, 1, 1, 0, 1, 1], [0, 1, 0, 1, 1, 1], [0, 0, 1, 1, 1, 1], [1, 0, 0, 1, 1, 1],
        [1, 0, 1, 0, 1, 1], [1, 0, 1, 1, 0, 1], [1, 0, 1, 1, 1, 0], [1, 1, 1, 1, 0, 0], [1, 1, 0, 1, 1, 0],
        [1, 1, 0, 1, 0, 1], [1, 1, 0, 1, 0, 0]),
    top=10)
const CRCR = (
    planetary=(("inc", "out", "ins", 2.0), ("out", "inc", "outs", 2.0)),
    ravigneaux=(),
    clutches=(("in", "outs"), ("in", "inc"), ("case", "ins"), ("case", "inc"), ("in", "ins")),
    table=([0, 1, 1, 0, 0], [1, 1, 0, 0, 0], [1, 0, 1, 0, 0], [1, 0, 0, 1, 0], [0, 0, 0, 1, 1], [0, 0, 0, 1, 0]),
    top=4)
const RAVIGNEAUX_FOUR = (
    planetary=(),
    ravigneaux=(("sl", "c", "ss", "out", 2.0, 3.0),),
    clutches=(("in", "c"), ("in", "ss"), ("in", "sl"), ("case", "c"), ("case", "sl")),
    table=([1, 0, 0, 0, 1], [1, 1, 0, 0, 0], [0, 1, 0, 0, 1], [0, 1, 0, 1, 0], [0, 0, 1, 1, 0], [0, 0, 0, 1, 0]),
    top=4)
const LEPELLETIER_SIX = (
    planetary=(("pc", "in", "case", 1.991),),
    ravigneaux=(("sl", "c", "ss", "out", 2.236, 2.742),),
    clutches=(("pc", "sl"), ("in", "c"), ("pc", "ss"), ("case", "c"), ("case", "sl")),
    table=([0, 1, 0, 0, 1], [1, 1, 0, 0, 0], [0, 1, 1, 0, 0], [1, 0, 1, 0, 0], [0, 0, 1, 0, 1], [0, 0, 1, 1, 0],
        [1, 0, 0, 1, 0], [0, 0, 0, 1, 0]),
    top=6)
const LEPELLETIER_SEVEN = (
    planetary=(("pc", "in", "ps", 1.6),),
    ravigneaux=(("sl", "c", "ss", "out", 2.35, 2.65),),
    clutches=(("pc", "sl"), ("in", "c"), ("pc", "ss"), ("case", "c"), ("case", "sl"), ("case", "ps")),
    table=([0, 1, 0, 0, 1, 1], [1, 1, 0, 0, 0, 1], [1, 1, 1, 0, 0, 0], [0, 1, 1, 0, 0, 1], [1, 0, 1, 0, 0, 1],
        [0, 0, 1, 0, 1, 1], [0, 0, 1, 1, 0, 1], [1, 0, 0, 1, 0, 1], [0, 0, 0, 1, 0, 1]),
    top=7)
const EIGHT_SPEED = (
    planetary=(("out", "r1", "s1r2", 77 / 39), ("in", "s1r2", "s23", 78 / 42), ("c3", "r3", "s23", 77 / 39),
        ("out", "c3", "s4", 103 / 29)),
    ravigneaux=(),
    clutches=(("case", "s23"), ("case", "r3"), ("s4", "in"), ("s4", "r1"), ("s4", "s1r2")),
    table=([1, 0, 0, 1, 1], [1, 0, 1, 1, 0], [0, 0, 1, 1, 1], [0, 1, 1, 1, 0], [0, 1, 0, 1, 1], [0, 1, 1, 0, 1],
        [1, 1, 0, 0, 1], [1, 1, 1, 0, 0], [1, 1, 0, 1, 0], [1, 1, 0, 0, 0]),
    top=8)

const NINE_SPEED = (
    planetary=(("n18", "n13", "n3", 86 / 42), ("n18", "n6", "n13", 133 / 91), ("n10", "n18", "n17", 110 / 42),
        ("out", "n10", "n17", 110 / 42)),
    ravigneaux=(),
    clutches=(("in", "n13"), ("in", "n3"), ("case", "n3"), ("case", "n6"), ("in", "n10"), ("case", "n17")),
    table=([0, 1, 0, 1, 1, 0], [0, 0, 1, 1, 1, 0], [1, 0, 0, 1, 1, 0], [1, 0, 1, 0, 1, 0], [1, 1, 0, 0, 1, 0],
        [1, 0, 0, 0, 1, 1], [1, 1, 0, 0, 0, 1], [1, 0, 1, 0, 0, 1], [1, 0, 0, 1, 0, 1], [0, 1, 0, 1, 0, 1],
        [0, 0, 0, 1, 0, 1]),
    top=9)

# (이름, 생성 함수, 연결표, 시험 기어). CR-CR은 중립에서 바로 넣으면 브레이크 D가 풀리는 동안
# 클러치 셋이 함께 잠기는 2~4단도 시험한다 (docs/reports/206c-network-tieup.md).
const CASES = (
    ("T1 10-Speed", TenSpeedTransmission, TEN_SPEED, (1, 6, 10, -1)),
    ("T2 4-Speed CR-CR", FourSpeedCRCRTransmission, CRCR, (1, 2, 3, 4, -1)),
    ("T3 4-Speed Ravigneaux", FourSpeedRavigneauxTransmission, RAVIGNEAUX_FOUR, (1, 4, -1)),
    ("T4 6-Speed Lepelletier", SixSpeedLepelletierTransmission, LEPELLETIER_SIX, (1, 6, -1)),
    ("T5 7-Speed Lepelletier", SevenSpeedLepelletierTransmission, LEPELLETIER_SEVEN, (1, 7, -1)),
    ("T6 8-Speed", EightSpeedTransmission, EIGHT_SPEED, (1, 8, -1)),
    ("T7 9-Speed", NineSpeedTransmission, NINE_SPEED, (1, 2, 5, 9, -1)),
)

# Willis 식과 잠김 구속식으로 입력 ω = 1일 때의 출력 ω를 풀어 기어비 ω_in/ω_out을 돌려준다.
function willis_ratio(layout, gear)
    names = String["in", "out"]
    function node_index(name)
        index = findfirst(==(name), names)
        if index === nothing
            push!(names, name)
            index = length(names)
        end
        return index
    end
    rows = Vector{Pair{Int, Float64}}[]
    for (carrier, ring, sun, ratio) in layout.planetary
        # ω_S − ω_C + r (ω_R − ω_C) = 0. 케이스에 묶인 마디는 0이라 식에서 뺀다.
        terms = Pair{Int, Float64}[]
        for (name, coefficient) in ((sun, 1.0), (carrier, -1.0 - ratio), (ring, ratio))
            if name != "case"
                push!(terms, node_index(name) => coefficient)
            end
        end
        push!(rows, terms)
    end
    for (large_sun, carrier, small_sun, ring, large_ratio, small_ratio) in layout.ravigneaux
        # 큰 해 (단일 유성): ω_SL − ω_C = −r_sl (ω_R − ω_C). 작은 해 (이중 유성): ω_SS − ω_C = r_ss (ω_R − ω_C).
        push!(rows, [node_index(large_sun) => 1.0, node_index(carrier) => -1.0 - large_ratio,
            node_index(ring) => large_ratio])
        push!(rows, [node_index(small_sun) => 1.0, node_index(carrier) => -1.0 + small_ratio,
            node_index(ring) => -small_ratio])
    end
    row = layout.table[transmission_schedule_row(gear, layout.top)]
    for (k, (base, follower)) in enumerate(layout.clutches)
        if row[k] == 1
            terms = Pair{Int, Float64}[]
            if base != "case"
                push!(terms, node_index(base) => 1.0)
            end
            push!(terms, node_index(follower) => -1.0)
            push!(rows, terms)
        end
    end
    matrix = zeros(length(rows) + 1, length(names))
    for (i, terms) in enumerate(rows)
        for (column, value) in terms
            matrix[i, column] += value
        end
    end
    matrix[end, 1] = 1.0
    right_side = zeros(length(rows) + 1)
    right_side[end] = 1.0
    speeds = matrix \ right_side
    return 1 / speeds[2]
end

function transmission_system(transmission, gear)
    network = PhysicalNetwork()
    add_component!(network, "source", ControlledTorqueSource(), "b", "ground")
    add_component!(network, "input_inertia", Inertia(; inertia_kg_m2=0.1), "b")
    add_component!(network, "input_loss", RotationalDamper(; damping_N_m_s_rad=0.05), "b", "ground")
    add_component!(network, "transmission", transmission, "b", "f")
    add_component!(network, "output_inertia", Inertia(; inertia_kg_m2=1.0), "f")
    add_component!(network, "output_loss", RotationalDamper(; damping_N_m_s_rad=0.05), "f", "ground")
    add_component!(network, "output_sensor", RotationalMotionSensor(), "f", "ground")
    add_component!(network, "input_sensor", RotationalMotionSensor(), "b", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    add_block!(system, "torque", Constant(1.0))
    connect!(system, ("torque", 1), ("net", 1))
    add_block!(system, "gear", Step(0.1, 0.0, gear; zero_crossing=true))
    for k in 1:transmission_clutch_count(transmission)
        connect!(system, ("gear", 1), ("net", 1 + k))
    end
    return system
end

# simscape_lib_driveline_transmissions.m이 PC에서 쓴 기록 (열: t, ω_F, θ_F, ω_B, θ_B). 없으면 nothing.
function simscape_outputs(name, gear)
    gear_name = gear == -1 ? "R" : string(gear)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_driveline_transmissions_$(first(name, 2))_g$(gear_name).csv")
    isfile(path) || return nothing
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    return reduce(hcat, rows)
end

# 열마다 최대 차이를 그 열의 최댓값으로 나눈 값 가운데 가장 큰 것.
function largest_relative_error(outputs, records)
    return maximum(axes(records, 1)) do row
        maximum(abs.(outputs[row, :] .- records[row, :])) / max(maximum(abs, records[row, :]), 1e-12)
    end
end

@testset "205 Driveline 변속기 기어비 T1~T7" begin
    for (name, constructor, layout, gears) in CASES
        @testset "$name" begin
            for gear in gears
                expected = willis_ratio(layout, gear)
                system = transmission_system(constructor(), gear)
                simscape = simscape_outputs(name, gear)
                for (label, method_type) in METHODS
                    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                    result = simulate(system, method; t_end=STOP_S, n_steps=20)
                    outputs = result.outputs["net"]
                    # 센서 출력 행: 1 = 출력 축 ω, 3 = 입력 축 ω [rad/s].
                    ratio = outputs[3, end] / outputs[1, end]
                    ratio_error = abs(ratio - expected) / abs(expected)
                    @printf("DRIVELINE_TRANSMISSIONS %s gear %d %s ratio=%.6f expected=%.6f error=%.3e\n",
                        name, gear, label, ratio, expected, ratio_error)
                    @test ratio_error <= RATIO_LIMIT
                    if simscape !== nothing
                        transient = simulate(system, method; t_end=simscape[1, end], n_steps=size(simscape, 2) - 1)
                        @test transient.t ≈ simscape[1, :]
                        simscape_error = largest_relative_error(transient.outputs["net"], simscape[2:end, :])
                        @printf("DRIVELINE_TRANSMISSIONS %s gear %d %s simscape=%.3e\n", name, gear, label, simscape_error)
                        @test simscape_error <= SIMSCAPE_LIMIT
                    end
                end
            end
        end
    end
end

end
