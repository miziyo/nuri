# 작업 213: Spark Ignition Engine (SI 실린더 1기통, 조립 블록 기본값)을 Simscape 기록과 손으로 세운 사이클 식에 비교한다.
# 시험 E1: F에 속도 원천 2000 rpm, 입력 Thr 0.3, IgSw 1, SA 20°, AfrCmd 14.6, InVT 0, ExVT 0, 1 s.
# Simscape 기록: PC MATLAB (daessc, 최대 간격 1e-5 s)의 정상 사이클 0.94~1.0 s를 0.5 ms 간격으로 보간한 값
# (`benchmarks/data/simscape_lib_driveline_si_engine_E1.csv`, 열: t, 크랭크각, P [kPa], T [K], 모드, CylPwr [W]).
# 손 기준해: 정상 사이클의 압력·온도를 크랭크각 구간별 식으로 따로 세운다. 흡기 압력 Pim만 모델 출력에서 읽는다.
module DrivelineSIEngineBenchmark

using NuriNetwork
using NuriODE: DormandPrince, BDF
using NuriSystem
using Printf
using Test

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const STOP_S = 1.0
const RECORD_STEPS = 2000
const SPEED_RAD_S = 2000 * pi / 30
const FIRST_ROW = 1881
# 손 기준해 한계: 같은 식이라 사건 시각 오차만 남는다.
const REFERENCE_LIMIT = 1e-6
# Simscape 한계: Simscape 기록은 1e-5 s 간격 점을 0.5 ms 격자로 선형 보간한 값이고 (표에 6자리),
# 흡기 압력 상태의 두 풀이기 차이가 있다. 관측 최대 (열 최댓값 대비) 6.1e-6 (DOPRI5, BDF).
const SIMSCAPE_LIMIT = 2e-5
# Simscape의 사이클 평균 토크 (0.94~1.0 s 적분)는 28.0337 N·m다. 0.5 ms 격자 사다리꼴 평균은 사건의 꺾임 때문에
# 이 값과 약 0.5 % 다르므로, 같은 격자의 Simscape 표 CylPwr / ω 평균과 비교한다.
const MEAN_TORQUE_LIMIT = 1e-5

function engine_network(engine=SparkIgnitionEngine())
    network = PhysicalNetwork()
    add_spark_ignition_engine!(network, "engine", engine, "f")
    add_component!(network, "torque_sensor", TorqueSensor(), "f", "s")
    add_component!(network, "source", SinusoidalRotationalVelocitySource(; amplitude_rad_s=0.0,
        bias_rad_s=SPEED_RAD_S), "s", "ground")
    return network
end

function engine_system()
    engine = SparkIgnitionEngine()
    network = engine_network(engine)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    connect_spark_ignition_engine!(system, "engine", engine, network, "net")
    inputs = (("Thr", 0.3), ("IgSw", 1.0), ("SA", 20.0), ("AfrCmd", 14.6), ("InVT", 0.0), ("ExVT", 0.0))
    for (label, value) in inputs
        add_block!(system, "input_" * label, Constant(value))
        connect!(system, ("input_" * label, 1), ("engine_" * label, 1))
    end
    return system
end

function simscape_records()
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_driveline_si_engine_E1.csv")
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    return reduce(hcat, rows)
end

# 손 기준해 상수 (조립 블록 기본값).
const BORE_M = 0.0725
const STROKE_M = 0.0805
const ROD_M = 0.141
const CLEARANCE_M3 = pi * (BORE_M / 2)^2 * STROKE_M / 10
const AMBIENT_PA = 101325.0
const AMBIENT_K = 298.15
const GAS_CONSTANT = 288.1965
const EXHAUST_PA = AMBIENT_PA + 50e3 * SPEED_RAD_S / (6000 * pi / 30)
const DEGREES_PER_S = SPEED_RAD_S * 180 / pi

function hand_volume(angle_deg)
    radius = STROKE_M / 2
    angle = deg2rad(angle_deg)
    root = sqrt(ROD_M^2 - radius^2 * sin(angle)^2)
    volume = CLEARANCE_M3 + pi * BORE_M^2 / 4 * (radius + ROD_M - radius * cos(angle) - root)
    slope = pi * BORE_M^2 / 4 * (radius * sin(angle) + radius^2 * cos(angle) * sin(angle) / root)
    return volume, slope
end

"""
    hand_cycle(angle_deg, t, manifold_ivc_Pa, manifold_ivo_Pa, manifold_now_Pa)

정상 사이클 (2000 rpm, 점화 340°)의 (P [Pa], T [K], CylPwr [W])를 크랭크각 구간별로 계산한다.
"""
function hand_cycle(angle_deg, t, manifold_ivc_Pa, manifold_ivo_Pa, manifold_now_Pa)
    volume, slope = hand_volume(angle_deg)
    if angle_deg >= 705 || angle_deg < 10
        pressure = EXHAUST_PA
        temperature = AMBIENT_K
    elseif angle_deg < 230
        pressure = manifold_now_Pa
        temperature = AMBIENT_K
    elseif angle_deg < 485
        pressure, temperature = hand_combustion(angle_deg, manifold_ivc_Pa, manifold_ivo_Pa)
    else
        # EVO 485°의 온도에서 5 ms로 식는다. EVO 시각은 이 크랭크각에서 거꾸로 센다.
        _, evo_temperature = hand_combustion(485.0, manifold_ivc_Pa, manifold_ivo_Pa)
        evo_time = t - (angle_deg - 485) / DEGREES_PER_S
        pressure = EXHAUST_PA
        temperature = max(AMBIENT_K, evo_temperature * exp(-(t - evo_time) / 0.005))
    end
    return pressure, temperature, (pressure - AMBIENT_PA) * slope * SPEED_RAD_S
end

function hand_combustion(angle_deg, manifold_ivc_Pa, manifold_ivo_Pa)
    ivc_volume = hand_volume(230.0)[1]
    ratio = ivc_volume / hand_volume(angle_deg)[1]
    compression_pressure = manifold_ivc_Pa * ratio^1.25
    compression_temperature = AMBIENT_K * ratio^0.25
    if angle_deg < 340
        return compression_pressure, compression_temperature
    end
    # 내부 EGR: 겹침 IVO 705° → EVC 10° (25°).
    overlap_s = 25 / DEGREES_PER_S
    norm_s = ((500 / 2)^(1 / 1.4) - 1) * 0.03
    egr = min(2 / norm_s * overlap_s * ((EXHAUST_PA / manifold_ivo_Pa)^(1 / 1.4) - 1), 0.3)
    burn_volume = hand_volume(340.0)[1]
    burn_ratio = ivc_volume / burn_volume
    rise_K = 44.3e6 * (1 - egr) / (15.6 * 1152.8)
    temperature_2 = AMBIENT_K * burn_ratio^0.25
    pressure_2 = manifold_ivc_Pa * burn_ratio^1.25
    temperature_3 = temperature_2 + rise_K
    pressure_3 = pressure_2 * temperature_3 / temperature_2
    expansion = burn_volume / hand_volume(angle_deg)[1]
    expansion_pressure = pressure_3 * expansion^1.3 * (1 - 0.3 / 90 * 20)
    expansion_temperature = temperature_3 * expansion^0.3 * (0.9 - 0.002 * 20)
    fraction = 1 - exp(-2.3 * ((angle_deg - 340) / (50 * (1 + egr)))^4)
    pressure = (1 - fraction) * compression_pressure + fraction * expansion_pressure
    temperature = (1 - fraction) * compression_temperature + fraction * expansion_temperature
    return pressure, temperature
end

# 열마다 최대 절대 오차를 열 최댓값으로 나눈 값의 최댓값.
function column_error(model, reference)
    worst = 0.0
    for row in axes(model, 1)
        scale = maximum(abs, reference[row, :])
        worst = max(worst, maximum(abs, model[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

@testset "213 Spark Ignition Engine E1" begin
    records = simscape_records()
    for (label, method_type) in METHODS
        method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(engine_system(), method; t_end=STOP_S, n_steps=RECORD_STEPS)
        rows = FIRST_ROW:(RECORD_STEPS + 1)
        times_s = result.t[rows]
        @test times_s ≈ records[1, :]
        cylinder = result.outputs["engine_cyl1"]
        network = result.outputs["net"]
        # 회로망 출력: 크랭크 (crkpos, ω), 점화 fire, 흡기 Pim, 배기 T, 토크 센서.
        _, intake_output = network_signal_offsets(engine_network(), "engine_intake")
        manifold = network[intake_output + 1, :]
        model = vcat(cylinder[4:4, rows] ./ 1e3, cylinder[5:5, rows], cylinder[1:1, rows])
        simscape = records[[3, 4, 6], :]
        simscape_error = column_error(model, simscape)
        @printf("DRIVELINE_SI_ENGINE E1 %s simscape=%.3e\n", label, simscape_error)
        @test simscape_error <= SIMSCAPE_LIMIT
        # 손 기준해: IVC (0.9792 s, 230°)와 IVO (0.9588 s, 705°)의 Pim은 기록 점 사이라 선형 보간한다.
        manifold_at(t) = begin
            k = searchsortedlast(result.t, t)
            fraction = (t - result.t[k]) / (result.t[k + 1] - result.t[k])
            (1 - fraction) * manifold[k] + fraction * manifold[k + 1]
        end
        reference = zeros(3, length(rows))
        for (column, row) in enumerate(rows)
            t = result.t[row]
            angle = mod(t * DEGREES_PER_S, 720.0)
            # 0.94~0.979 s의 압축·팽창 구간은 앞 사이클 (IVC 0.91917 s)을 쓴다.
            cycle_start = angle >= 230 && t < 0.98 ? 0.91916666666667 : 0.97916666666667
            ivo_time = cycle_start - (230 + 15) / DEGREES_PER_S
            pressure, temperature, power = hand_cycle(angle, t, manifold_at(cycle_start), manifold_at(ivo_time),
                manifold[row])
            reference[:, column] = [pressure / 1e3, temperature, power]
        end
        reference_error = column_error(model, reference)
        @printf("DRIVELINE_SI_ENGINE E1 %s reference=%.3e\n", label, reference_error)
        @test reference_error <= REFERENCE_LIMIT
        # 사이클 평균 토크: 토크 센서 (회로망 출력 마지막)와 Simscape 표 CylPwr / ω의 같은 격자 사다리꼴 평균.
        trapezoid_mean(values) = sum((values[1:(end - 1)] .+ values[2:end]) ./ 2) / (length(values) - 1)
        mean_torque = abs(trapezoid_mean(network[end, rows]))
        simscape_torque = trapezoid_mean(records[6, :]) / SPEED_RAD_S
        torque_error = abs(mean_torque - simscape_torque) / simscape_torque
        @printf("DRIVELINE_SI_ENGINE E1 %s mean_torque=%.5f simscape=%.5f error=%.3e\n", label, mean_torque,
            simscape_torque, torque_error)
        @test torque_error <= MEAN_TORQUE_LIMIT
        # IVC 사건 값: 공기 흐름 40.0189 g/s, AFR 14.6.
        @test cylinder[7, end] ≈ 40.0189e-3 rtol = 1e-4
        @test cylinder[6, end] == 14.6
    end
end

end
