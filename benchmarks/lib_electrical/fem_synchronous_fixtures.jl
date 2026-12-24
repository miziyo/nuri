# 작업 313c: FEM-Parameterized Synchronous Machine 시험 표와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_313c_probe.m의 synchronous_cases와 같다
# (docs/problems/313c-pc-probe.md 4절). 펼친 포트, 중성점과 f−는 접지, Park 규칙 q 앞섬·A상이 d축, 극쌍 4, R_s 0.5 Ohm,
# R_f 2 Ohm, L_0 4 mH, 관성 1e-6 kg·m², 처음 각 0. 상 전류와 계자 전류는 전류원으로 1 s 동안 곧게 바꾸고 축은 일정 속도다.
# 이상 전류원을 유도 상태에 바로 이을 수 없으므로 (fem_pmsm_fixtures.jl 머리글), 기록 전류와 기울기를 부품 식
# (`fem_synchronous_voltages`, `fem_synchronous_torque_N_m`)에 넣어 비교한다.
#
# 계자 전압은 측정 문서 8절 권장안 (∂λ_f/∂θ를 1/3 주기로 접음) 때문에 Simscape와 다른 각 영역이 있다: 한 주기 (90도)로 접은
# 기계각이 1/3 주기 + 격자 두 칸 (30 + 2·7.5 = 45도)을 넘는 점. 이 점은 계자 전압 비교에서 뺀다 (`fem_field_compared`).
module ElectricalFEMSynchronousFixtures

using NuriNetwork

include(joinpath(@__DIR__, "fem_pmsm_fixtures.jl"))
using .ElectricalFEMPMSMFixtures: record_fem, fem_relative

export FEM_SYNCHRONOUS_CASES, fem_synchronous_machine, fem_synchronous_replay_errors, fem_field_compared

const FS_CURRENTS_A = [0.0, 2, 6]
const FS_ADVANCES_DEG = [-180.0, -90, 0, 90, 180]
const FS_FIELDS_A = [0.0, 2, 5]
const FS_ANGLES_DEG = collect(0.0:7.5:90)

fs_fd(d, q, k, th) = 0.03d - 0.0012d * abs(d) + (0.05k - 0.003k^2) * (1 - 0.02d) +
    (0.004 + 0.001k^1.5) * cosd(th + 15) * (1 + 0.1d)
fs_fq(d, q, k, th) = 0.04q - 0.001q * abs(q) - 0.001k * q + 0.003sind(th + 20)
fs_tq(d, q, k, th) = 0.6q + 0.05d * q + 0.2k * q + 0.1sind(th + 10)

function fs_tables()
    grid = [(-i * sind(b), i * cosd(b), k, 4x) for i in FS_CURRENTS_A, b in FS_ADVANCES_DEG, k in FS_FIELDS_A,
            x in FS_ANGLES_DEG]
    flux_a = [fs_fd(d, q, k, th) * cosd(th) - fs_fq(d, q, k, th) * sind(th) for (d, q, k, th) in grid]
    torque = [fs_tq(d, q, k, th) for (d, q, k, th) in grid]
    return round.(flux_a; sigdigits=10), round.(torque; sigdigits=10)
end

function fs_loss_tables()
    base = [0.01 * (1 + i + 0.5k + 0.001b) for i in FS_CURRENTS_A, b in FS_ADVANCES_DEG, k in FS_FIELDS_A]
    weights = (rotor_hysteresis=1.0, rotor_eddy=0.1, rotor_excess=0.3, stator_hysteresis=2.0, stator_eddy=0.2,
        stator_excess=0.6)
    return Dict(name => round.(weight .* base; sigdigits=10) for (name, weight) in pairs(weights))
end

"""
    fem_synchronous_machine(name; keywords...)

사례 `name`의 FEMParameterizedSynchronousMachine (instrumented)을 만든다.
"""
function fem_synchronous_machine(name; keywords...)
    flux_a, torque = fs_tables()
    extra = name == "fs_loss" ? (; iron_loss=:coefficients, loss_coefficient_tables=fs_loss_tables()) : (;)
    return FEMParameterizedSynchronousMachine(; pole_pairs=4, park_rule=:q_lead_a_d, resistance_Ohm=0.5,
        field_resistance_Ohm=2.0, zero_inductance_H=0.004, inertia_kg_m2=1e-6, current_magnitudes_A=FS_CURRENTS_A,
        current_advances_deg=FS_ADVANCES_DEG, field_currents_A=FS_FIELDS_A, angles_deg=FS_ANGLES_DEG,
        a_flux_table_Wb=flux_a, torque_table_N_m=torque, extra..., instrumented=true, keywords...)
end

# 사례 => (상 전류 처음·끝 [A], 계자 전류 처음·끝 [A], 축 속도 [rad/s])
const FEM_SYNCHRONOUS_CASES = Dict{String, NamedTuple}(
    "fs_stator" => (; first=(-9.0, 5, 4.3), last=(9.0, -5, -3.7), field=(3.0, 3.0), speed=2pi),
    "fs_field" => (; first=(2.1, -1.2, -0.4), last=(2.1, -1.2, -0.4), field=(-1.0, 7.0), speed=2pi),
    "fs_loss" => (; first=(2.1, -1.2, -0.4), last=(9.0, -6, -3), field=(3.0, 3.0), speed=-40.0))

"""
    fem_field_compared(angle_rad, pole_pairs, angle_step_rad)

계자 전압을 Simscape와 비교하는 각인지 본다: 한 주기 P = 2π/N로 접은 각이 P/3 + 2Δθ 이하여야 한다. 0이 아닌 주기 경계
(θ = kP, 1e-9 rad 안)는 뺀다 (측정 문서 9절: θ = 360도 점은 0과 한 주기 중 어느 쪽으로 접는지에 따라 3.8e-2 V 다르다).
"""
function fem_field_compared(angle_rad, pole_pairs, angle_step_rad)
    period = 2pi / pole_pairs
    folded = mod(angle_rad, period)
    if period - folded < 1e-9 || folded < 1e-9 && abs(angle_rad) > 1e-9
        return false
    end
    return folded <= period / 3 + 2angle_step_rad + 1e-9
end

"""
    fem_synchronous_replay_errors(name; keywords...)

기록 시각마다 기록 전류와 기울기, 각 ωt를 부품 식에 넣은 상 전압, 계자 전압, 토크, 철손을 기록과 비교한다.
계자 전압은 `fem_field_compared` 각만 비교한다. (열 => 상대 최대 차이, 계산값, 기록, 계자 전압을 비교한 점 수)를 낸다.
"""
function fem_synchronous_replay_errors(name; keywords...)
    case = FEM_SYNCHRONOUS_CASES[name]
    machine = fem_synchronous_machine(name; keywords...)
    record = record_fem(name)
    times_s = record["t_s"]
    rates = case.last .- case.first
    field_rate = case.field[2] - case.field[1]
    points = length(times_s)
    columns = ("va_V", "vb_V", "vc_V", "vf_V", "electric_torque_Nm", "rotor_iron_loss_W", "stator_iron_loss_W")
    values = Dict(column => zeros(points) for column in columns)
    compared = falses(points)
    for n in 1:points
        currents = (record["ia_A"][n], record["ib_A"][n], record["ic_A"][n])
        field_A = record["if_A"][n]
        angle_rad = case.speed * times_s[n]
        phase_V, field_V = NuriNetwork.fem_synchronous_voltages(machine, currents, field_A, rates, field_rate, angle_rad,
            case.speed)
        torque, rotor_W, stator_W = NuriNetwork.fem_synchronous_torque_N_m(machine, currents, field_A, angle_rad,
            case.speed)
        values["va_V"][n] = phase_V[1]
        values["vb_V"][n] = phase_V[2]
        values["vc_V"][n] = phase_V[3]
        values["vf_V"][n] = field_V
        values["electric_torque_Nm"][n] = torque
        values["rotor_iron_loss_W"][n] = rotor_W
        values["stator_iron_loss_W"][n] = stator_W
        compared[n] = fem_field_compared(angle_rad, 4, deg2rad(7.5))
    end
    errors = Dict{String, Float64}()
    for column in columns
        if column == "vf_V"
            errors[column] = fem_relative(values[column][compared], record[column][compared])
        else
            errors[column] = fem_relative(values[column], record[column])
        end
    end
    return errors, values, record, count(compared)
end

end
