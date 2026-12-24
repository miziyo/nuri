# 작업 313c: FEM-Parameterized PMSM 시험 표와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_313c_probe.m의 pmsm_cases와 같다 (docs/problems/313c-pc-probe.md
# 3절). 모든 사례는 R_s 0.5 Ohm, 관성 1e-6 kg·m², 처음 각 0이고 축을 일정 속도로 돌린다. 중성점은 접지한다.
# - 전류원 사례 (fp_2d_sine 밖 전부): 상 전류가 1 s 동안 처음 값에서 끝 값으로 곧게 바뀐다. Nuri 회로망에서 이상 전류원을
#   유도 상태 (상 전류)에 바로 이으면 상태가 입력에 묶여 풀 수 없으므로, 기록의 전류와 그 기울기를 부품 식
#   (`fem_pmsm_phase_voltages`, `fem_pmsm_torque_N_m`, 같은 식을 state_derivatives!가 쓴다)에 넣어 상 전압과 토크를 비교한다.
# - fp_2d_sine: 상마다 사인 전압원 (진폭, 위상, 주파수 [Hz]) − 0.1 Ohm 선로 저항 − 단자. 회로망을 풀어 비교한다.
module ElectricalFEMPMSMFixtures

using NuriNetwork
using NuriSystem

export FEM_PMSM_CASES, fem_pmsm_machine, record_fem, fem_relative, fem_pmsm_replay_errors, fem_pmsm_sine_errors

# 측정 스크립트의 machine_tables: 극쌍 4, 기계각 0:15:90 도, th = 4 x (전기각 [deg]).
fem_fd(d, q, th) = 0.1 + 0.03d - 0.0012d^2 - 0.0005q^2 + 0.004cosd(th) * (1 + 0.1d)
fem_fq(d, q, th) = 0.04q - 0.001q^2 + 0.0006d * q + 0.003sind(th + 20)
fem_tq(d, q, th) = 0.6q + 0.05d * q + 0.1sind(th + 10)

const FEM_D_A = [-6.0, -2, 0, 2, 6]
const FEM_Q_A = [-6.0, -3, 0, 3, 6]
const FEM_ANGLES_DEG = collect(0.0:15:90)
const FEM_MAGNITUDES_A = [0.0, 2, 6]
const FEM_ADVANCES_DEG = [-180.0, -90, 0, 90, 180]

# 측정 스크립트의 표를 10자리 유효 숫자로 적는다 (table_text의 mat2str(…, 10)).
fem_round(values) = round.(values; sigdigits=10)

function fem_cartesian_tables()
    grid = [(d, q, x) for d in FEM_D_A, q in FEM_Q_A, x in FEM_ANGLES_DEG]
    d_flux = [fem_fd(d, q, 4x) for (d, q, x) in grid]
    q_flux = [fem_fq(d, q, 4x) for (d, q, x) in grid]
    torque = [fem_tq(d, q, 4x) for (d, q, x) in grid]
    a_flux = [fem_fd(d, q, 4x) * cosd(4x) - fem_fq(d, q, 4x) * sind(4x) for (d, q, x) in grid]
    return fem_round(d_flux), fem_round(q_flux), fem_round(torque), fem_round(a_flux)
end

function fem_polar_tables()
    grid = [(-i * sind(b), i * cosd(b), x) for i in FEM_MAGNITUDES_A, b in FEM_ADVANCES_DEG, x in FEM_ANGLES_DEG]
    d_flux = [fem_fd(d, q, 4x) for (d, q, x) in grid]
    q_flux = [fem_fq(d, q, 4x) for (d, q, x) in grid]
    torque = [fem_tq(d, q, 4x) for (d, q, x) in grid]
    a_flux = [fem_fd(d, q, 4x) * cosd(4x) - fem_fq(d, q, 4x) * sind(4x) for (d, q, x) in grid]
    return fem_round(d_flux), fem_round(q_flux), fem_round(torque), fem_round(a_flux)
end

# 마지막 각의 값을 처음 각의 값과 같게 한다 (측정 스크립트의 wrap).
function fem_wrap(values)
    result = copy(values)
    selectdim(result, ndims(result), size(result, ndims(result))) .= selectdim(result, ndims(result), 1)
    return result
end

# 3·4차원 표: 바탕값 + 폭·((번호·배수) mod 17), MATLAB 열 우선 순서.
fem_code(base, scale, factor, dims) = fem_wrap(base .+ scale .* reshape(mod.((1:prod(dims)) .* factor, 17), dims))

const FEM_COMMON = (; resistance_Ohm=0.5, inertia_kg_m2=1e-6)
const FEM_FLAT = (; FEM_COMMON..., pole_pairs=4, currents_A=[-2.0, 0, 1, 3], angles_deg=[0.0, 20, 50, 90],
    flux_current_slope_table_H=[0.02 0.03 0.025 0.02; 0.03 0.04 0.035 0.03; 0.025 0.03 0.03 0.025;
        0.015 0.02 0.018 0.015],
    flux_angle_slope_table_Wb_rad=[0.1 -0.3 0.2 0.1; 0.12 -0.35 0.25 0.12; 0.11 -0.33 0.22 0.11; 0.08 -0.25 0.18 0.08],
    mutual_inductance_H=0.002, zero_inductance_H=0.004)

function fem_loss_tables(polar)
    weights = (rotor_hysteresis=1.0, rotor_eddy=0.1, rotor_excess=0.3, stator_hysteresis=2.0, stator_eddy=0.2,
        stator_excess=0.6)
    if polar
        base = [0.01 * (1 + i + 0.001b) for i in FEM_MAGNITUDES_A, b in FEM_ADVANCES_DEG]
    else
        base = [0.01 * (3 + 0.1d + 0.2q + 0.05d * q / 6) for d in FEM_D_A, q in FEM_Q_A]
    end
    return Dict(name => fem_round(weight .* base) for (name, weight) in pairs(weights)), fem_round(base)
end

"""
    fem_pmsm_machine(name; keywords...)

사례 `name`의 FEMParameterizedPMSM (instrumented)을 만든다.
"""
function fem_pmsm_machine(name; keywords...)
    if name in ("fp_2d", "fp_2d_table", "fp_2d_loss", "fp_2d_sine")
        extra = (;)
        if name == "fp_2d_table"
            extra = (; calculate_torque=false,
                torque_table_N_m=[1.0 2 3 1; 0 0.1 0.2 0; 2 1 4 2; 5 3 2 5])
        elseif name == "fp_2d_loss"
            extra = (; iron_loss=:empirical, open_circuit_losses_W=[1.0, 2, 3], short_circuit_losses_W=[4.0, 5, 6],
                short_circuit_current_A=3)
        elseif name == "fp_2d_sine"
            extra = (; parameterization=:sine_2d, d_currents_A=[-3.0, 0, 4], q_currents_A=[-2.0, 0, 1, 5],
                d_inductance_table_H=[0.010 0.011 0.012 0.013; 0.014 0.015 0.016 0.017; 0.012 0.013 0.015 0.011],
                q_inductance_table_H=[0.020 0.021 0.022 0.023; 0.024 0.025 0.026 0.027; 0.022 0.023 0.025 0.021],
                pm_flux_table_Wb=[0.1 0.11 0.12 0.13; 0.14 0.15 0.16 0.17; 0.12 0.13 0.15 0.11])
        end
        return FEMParameterizedPMSM(; FEM_FLAT..., extra..., instrumented=true, keywords...)
    elseif name == "fp_3d"
        dims = (3, 4, 4)
        return FEMParameterizedPMSM(; FEM_COMMON..., parameterization=:derivative_3d, pole_pairs=4,
            d_currents_A=[-3.0, 0, 4], q_currents_A=[-2.0, 0, 1, 5], angles_deg=[0.0, 20, 50, 90],
            a_slope_table_H=fem_code(0.03, 0.001, 5, dims), b_slope_table_H=fem_code(-0.004, -0.0002, 7, dims),
            c_slope_table_H=fem_code(-0.003, -0.0002, 3, dims), angle_slope_table_Wb_rad=fem_code(-0.1, 0.02, 11, dims),
            torque_table_N_m=fem_code(-1, 0.2, 13, dims), instrumented=true, keywords...)
    elseif name == "fp_4d"
        dims = (3, 3, 3, 4)
        return FEMParameterizedPMSM(; FEM_COMMON..., parameterization=:derivative_4d, pole_pairs=4,
            a_currents_A=[-2.0, 0, 3], b_currents_A=[-1.0, 0, 2], c_currents_A=[-3.0, 0, 1], angles_deg=[0.0, 20, 50, 90],
            a_slope_table_H=fem_code(0.03, 0.001, 5, dims), b_slope_table_H=fem_code(-0.004, -0.0002, 7, dims),
            c_slope_table_H=fem_code(-0.003, -0.0002, 3, dims), angle_slope_table_Wb_rad=fem_code(-0.1, 0.02, 11, dims),
            torque_table_N_m=fem_code(-1, 0.2, 13, dims), instrumented=true, keywords...)
    end
    forms = Dict("fp_dq" => :flux_dq, "fp_dq_polar" => :flux_dq_polar, "fp_a" => :flux_a, "fp_a_polar" => :flux_a_polar,
        "fp_dq_park" => :flux_dq, "fp_dq_smooth" => :flux_dq, "fp_dq_loss" => :flux_dq, "fp_dq_loss_speed" => :flux_dq)
    form = forms[name]
    polar = form in (:flux_dq_polar, :flux_a_polar)
    d_flux, q_flux, torque, a_flux = polar ? fem_polar_tables() : fem_cartesian_tables()
    extra = (;)
    if name == "fp_dq_park"
        extra = (; park_rule=:d_lead_a_q)
    elseif name == "fp_dq_smooth"
        extra = (; interpolation=:smooth)
    elseif name == "fp_dq_loss"
        coefficients, _ = fem_loss_tables(false)
        extra = (; iron_loss=:coefficients, loss_coefficient_tables=coefficients)
    elseif name == "fp_dq_loss_speed"
        _, base = fem_loss_tables(false)
        extra = (; iron_loss=:speed_table, loss_speeds_rad_s=[50.0, 200], rotor_loss_table_W=cat(base, 3base; dims=3),
            stator_loss_table_W=cat(2base, 5base; dims=3))
    end
    return FEMParameterizedPMSM(; FEM_COMMON..., parameterization=form, pole_pairs=4, zero_inductance_H=0.004,
        d_currents_A=FEM_D_A, q_currents_A=FEM_Q_A, current_magnitudes_A=FEM_MAGNITUDES_A,
        current_advances_deg=FEM_ADVANCES_DEG, angles_deg=FEM_ANGLES_DEG, d_flux_table_Wb=d_flux, q_flux_table_Wb=q_flux,
        a_flux_table_Wb=a_flux, torque_table_N_m=torque, extra..., instrumented=true, keywords...)
end

# 사례 => (상 전류 처음 값, 끝 값 [A], 축 속도 [rad/s], 기록의 철손 열 이름)
const FEM_PMSM_CASES = Dict{String, NamedTuple}(
    "fp_2d" => (; first=(-3.0, 1.4, 0.5), last=(5.0, -0.6, 1.5), speed=2pi, losses=()),
    "fp_2d_table" => (; first=(-3.0, 1.4, 0.5), last=(5.0, -0.6, 1.5), speed=2pi, losses=()),
    "fp_2d_loss" => (; first=(-1.9, 1.4, 0.5), last=(2.1, -0.6, 1.5), speed=20.0,
        losses=("main_flux_loss_W", "cross_tooth_loss_W")),
    "fp_3d" => (; first=(-5.0, 1.4, 0.5), last=(6.0, -0.6, 1.5), speed=2pi, losses=()),
    "fp_4d" => (; first=(-3.0, 1.4, 0.5), last=(5.0, -2.0, 1.5), speed=2pi, losses=()),
    "fp_dq" => (; first=(-9.0, 5, 4.3), last=(9.0, -5, -3.7), speed=2pi, losses=()),
    "fp_dq_polar" => (; first=(-9.0, 5, 4.3), last=(9.0, -5, -3.7), speed=2pi, losses=()),
    "fp_a" => (; first=(-9.0, 5, 4.3), last=(9.0, -5, -3.7), speed=2pi, losses=()),
    "fp_a_polar" => (; first=(-9.0, 5, 4.3), last=(9.0, -5, -3.7), speed=2pi, losses=()),
    "fp_dq_park" => (; first=(-1.9, 1.4, 0.5), last=(2.1, -0.6, 1.5), speed=2pi, losses=()),
    "fp_dq_smooth" => (; first=(-1.9, 1.4, 0.5), last=(2.1, -0.6, 1.5), speed=2pi, losses=()),
    "fp_dq_loss" => (; first=(-1.9, 1.4, 0.5), last=(2.1, -0.6, 1.5), speed=30.0,
        losses=("rotor_iron_loss_W", "stator_iron_loss_W")),
    "fp_dq_loss_speed" => (; first=(-1.9, 1.4, 0.5), last=(2.1, -0.6, 1.5), speed=100.0,
        losses=("rotor_iron_loss_W", "stator_iron_loss_W")))

"""
    record_fem(name)

PC Simscape 기록 `simscape_lib_electrical_313c_<name>.csv`를 열 이름 => 값 사전으로 읽는다.
"""
function record_fem(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_313c_$(name).csv"))
    header = split(lines[1], ',')
    data = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => data[k, :] for k in eachindex(header))
end

# 열마다 (최대 차이)/(기록 최대 크기, 1 이상).
fem_relative(values, reference) = maximum(abs, values .- reference) / max(maximum(abs, reference), 1.0)

"""
    fem_pmsm_replay_errors(name; keywords...)

전류원 사례: 기록 시각마다 기록 전류와 전류 기울기 (끝 − 처음)/1 s, 각 ωt를 부품 식에 넣은 상 전압, 토크, 철손을 기록과
비교한다. (열 => 상대 최대 차이, 계산값 사전, 기록)을 낸다.
"""
function fem_pmsm_replay_errors(name; keywords...)
    case = FEM_PMSM_CASES[name]
    machine = fem_pmsm_machine(name; keywords...)
    record = record_fem(name)
    times_s = record["t_s"]
    rates = case.last .- case.first
    count = length(times_s)
    values = Dict(column => zeros(count) for column in ("va_V", "vb_V", "vc_V", "electric_torque_Nm", case.losses...))
    for n in 1:count
        currents = (record["ia_A"][n], record["ib_A"][n], record["ic_A"][n])
        angle_rad = case.speed * times_s[n]
        voltages = NuriNetwork.fem_pmsm_phase_voltages(machine, currents, rates, angle_rad, case.speed)
        torque, first_W, second_W = NuriNetwork.fem_pmsm_torque_N_m(machine, currents, angle_rad, case.speed)
        values["va_V"][n] = voltages[1]
        values["vb_V"][n] = voltages[2]
        values["vc_V"][n] = voltages[3]
        values["electric_torque_Nm"][n] = torque
        if !isempty(case.losses)
            values[case.losses[1]][n] = first_W
            values[case.losses[2]][n] = second_W
        end
    end
    errors = Dict(column => fem_relative(values[column], record[column]) for column in keys(values))
    return errors, values, record
end

"""
    fem_pmsm_sine_system()

fp_2d_sine 회로: 상마다 사인 전압원 − 0.1 Ohm − 단자, 중성점 접지, 축 5 rad/s (단단한 감쇠기로 이음).
"""
function fem_pmsm_sine_system(; keywords...)
    network = PhysicalNetwork()
    waves = ((2.0, 0.4, 3.0), (1.5, 1.0, 2.0), (1.0, 2.0, 1.0))
    for (k, phase) in enumerate(("a", "b", "c"))
        add_component!(network, "source_$phase", ControlledVoltageSource(), "e$phase", "ground")
        add_component!(network, "line_$phase", Resistor(; resistance_Ohm=0.1), "e$phase", phase)
        add_component!(network, "voltage_$phase", VoltageSensor(), phase, "ground")
    end
    add_component!(network, "machine", fem_pmsm_machine("fp_2d_sine"; initial_speed_rad_s=5.0, keywords...), "a", "b",
        "c", "ground", "shaft", "ground")
    # 이상 각속도 원천을 축에 바로 달면 축 속도 상태가 입력에 묶인다. 아주 단단한 감쇠기 (1e8 N·m·s/rad)로 잇는다.
    add_component!(network, "drive", ControlledAngularVelocitySource(), "drive", "ground")
    add_component!(network, "coupling", RotationalDamper(; damping_N_m_s_rad=1e8), "drive", "shaft")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (k, wave) in enumerate(waves)
        add_block!(system, "wave_$k", SineWave(; amplitude=wave[1], frequency_Hz=wave[3], phase_rad=wave[2]))
        connect!(system, ("wave_$k", 1), ("net", k))
    end
    add_block!(system, "speed", Constant(5.0))
    connect!(system, ("speed", 1), ("net", 4))
    return system
end

"""
    fem_pmsm_sine_errors(solver; keywords...)

fp_2d_sine 회로를 풀어 상 전류, 단자 전압, 토크를 기록과 비교한다.
"""
function fem_pmsm_sine_errors(solver; keywords...)
    record = record_fem("fp_2d_sine")
    times_s = record["t_s"]
    result = simulate(fem_pmsm_sine_system(; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    outputs = result.outputs["net"]
    columns = Dict("va_V" => 1, "vb_V" => 2, "vc_V" => 3, "ia_A" => 4, "ib_A" => 5, "ic_A" => 6,
        "electric_torque_Nm" => 7)
    values = Dict(column => outputs[row, :] for (column, row) in columns)
    errors = Dict(column => fem_relative(values[column], record[column]) for column in keys(columns))
    return errors, values, record
end

end
