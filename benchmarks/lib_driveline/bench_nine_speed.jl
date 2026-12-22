# 작업 217: 9-Speed 변속기의 기어 0 → 1 → 2 전환을 Simscape 기록 (RelTol 1e-8)과 비교한다.
#
# 시험 모델 (PC MATLAB과 같다): B 각속도 원천 1000 rpm, F 관성 1 kg·m² + 감쇠 0.1 N·m·s/rad, 블록 매개변수는
# 모두 기본값. 기어 신호 G = 0 (t < 0.5 s), 1 (0.5 ≤ t < 1.5 s), 2 (t ≥ 1.5 s).
# 2단 진입 1.532~1.563 s에 브레이크 C, D와 도그 F가 함께 고착되어 출력이 0으로 묶인다 (Simscape도 같다).
# 기록: benchmarks/data/simscape_lib_driveline_nine_speed_g012.csv (t, ω_F, 0.01 s 간격, 풀이기 출력 시각).
module DrivelineNineSpeedBenchmark

using NuriNetwork
using NuriODE: DormandPrince, BDF
using NuriSystem
using Printf
using Test

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const STOP_S = 2.5
const RECORD_STEPS = 250
# Simscape 한계: 두 풀이기 오차 (둘 다 rtol 1e-8 꼴)만 남는다. 최대 |ω_F| (36.85 rad/s)로 나눈 값.
const SIMSCAPE_LIMIT = 1e-5
# Simscape 모드 바뀜 시각 [s] (PC 기록): A 고착, A 미끄럼, F 미끄럼, C 고착, F 고착, D 미끄럼, A 고착.
const SIMSCAPE_SWITCH_S = (0.581425, 1.511092, 1.517098, 1.521930, 1.531744, 1.563517, 1.615917)
const SWITCH_LIMIT_S = 1e-4

function nine_speed_system()
    network = PhysicalNetwork()
    add_component!(network, "sensor_f", RotationalMotionSensor(), "f", "ground")
    add_component!(network, "source", SinusoidalRotationalVelocitySource(; amplitude_rad_s=0.0,
        bias_rad_s=1000 * pi / 30), "b", "ground")
    add_component!(network, "transmission", NineSpeedTransmission(), "b", "f")
    add_component!(network, "inertia_f", Inertia(; inertia_kg_m2=1.0), "f")
    add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=0.1), "f", "ground")
    system = BlockSystem()
    add_block!(system, "gear1", Step(0.5, 0.0, 1.0; zero_crossing=true))
    add_block!(system, "gear2", Step(1.5, 0.0, 1.0; zero_crossing=true))
    add_block!(system, "gear", Sum([1, 1]))
    connect!(system, ("gear1", 1), ("gear", 1))
    connect!(system, ("gear2", 1), ("gear", 2))
    add_block!(system, "net", NetworkBlock(network))
    for k in 1:transmission_clutch_count(NineSpeedTransmission())
        connect!(system, ("gear", 1), ("net", k))
    end
    return system
end

function simscape_record()
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_driveline_nine_speed_g012.csv")
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    return reduce(hcat, rows)
end

@testset "217 Driveline 9-Speed 기어 0 → 1 → 2 (Simscape)" begin
    record = simscape_record()
    times_s = collect(range(0.0, STOP_S; length=RECORD_STEPS + 1))
    @test record[1, :] ≈ times_s
    scale = maximum(abs, record[2, :])
    system = nine_speed_system()
    for (label, method_type) in METHODS
        method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(system, method; t_end=STOP_S, n_steps=RECORD_STEPS)
        speed = result.outputs["net"][1, :]
        simscape_error = maximum(abs, speed .- record[2, :]) / scale
        @printf("DRIVELINE_NINE_SPEED %s simscape=%.3e\n", label, simscape_error)
        @test simscape_error <= SIMSCAPE_LIMIT
        # 모드 바뀜 시각: Simscape의 각 시각 가까이에 Nuri 사건이 있어야 한다.
        event_times = [event.time_s for event in result.events if event.block == "net"]
        worst_s = maximum(switch_s -> minimum(abs.(event_times .- switch_s)), SIMSCAPE_SWITCH_S)
        @printf("DRIVELINE_NINE_SPEED %s switch=%.3e s\n", label, worst_s)
        @test worst_s <= SWITCH_LIMIT_S
    end
end

end
