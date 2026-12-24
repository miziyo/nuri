# 작업 313c: FEM-Parameterized Induction Machine 시험 회로와 PC Simscape 기록 읽기.
#
# 사례는 PC 측정 스크립트 benchmarks/matlab/lib_electrical_313c_probe.m의 induction_cases와 같다
# (docs/problems/313c-pc-probe.md 5절). 표 (i_d: 0, 2, 6 A; i_qs: 0, 3, 8 A), R_s 1 Ohm, R_r 1.5 Ohm, 극쌍 2, 관성
# 0.02 kg·m², 감쇠 0.01 N·m·s/rad. 고정자 앞쪽에 Voltage Source (Three-Phase) 110 V (선간 실효), 50 Hz, 뒤쪽은 접지한 중성점.
# - 원천의 기본 임피던스 (단락 용량 1 MVA, X/R 15)는 상마다 직렬 R = 110²/(1e6 √226) Ohm, L = 15 R/(2π 50) H다. 기록의
#   단자 전압과 전류로 맞춰 본 값과 4e-10 V 안에서 같다. Nuri에서는 Inductor (직렬 저항, 기본 병렬 전도도 1e-9 S)로 둔다.
# - 축: 130 rad/s (단단한 감쇠기 1e8 N·m·s/rad로 잇는다), fi_free는 자유.
# - fi_wound: 회전자 앞쪽 상마다 2 Ohm으로 접지, 뒤쪽 접지.
# - Simscape는 처음 i_d = i_ds + i_dr을 1 A로 정하고 시작 풀이가 나머지를 정했다. 기록 t = 0의 (i_ds, i_qs, i_dr)과 상 전류를
#   시작값 키워드 (기계, 원천 인덕터)로 준다.
# - 기록은 후진 오일러 로컬 풀이기, 간격 10 us다 (측정 문서 9절: 간격을 20 us로 바꾸면 파형이 0.6–0.9 % 바뀐다).
#   그래서 두 가지로 비교한다. (1) `fem_induction_errors`: 회로를 BDF로 정확히 풀어 파형을 비교 (기록의 수치 오차 1 % 정도가
#   남는다). (2) `fem_induction_replay_errors`: 기록 점마다 기록 상태와 단자 전압을 부품 식에 넣어 자속, 토크, 미끄럼, 동손과
#   상태 미분을 비교한다. 후진 오일러는 x_n = x_{n−1} + h f(x_n)이므로 f(x_n)은 기록의 후진 차분 (x_n − x_{n−1})/h와 같다.
module ElectricalFEMInductionFixtures

using NuriNetwork
using NuriSystem

include(joinpath(@__DIR__, "fem_pmsm_fixtures.jl"))
using .ElectricalFEMPMSMFixtures: record_fem, fem_relative

export FEM_INDUCTION_CASES, fem_induction_machine, fem_induction_system, fem_induction_errors, fem_induction_replay_errors

const FI_SPEED_RAD_S = 130.0
const FI_LINE_V = 110.0
const FI_FREQUENCY_HZ = 50.0

# 사례 => (회전자, 축 구동, 추가 키워드)
const FEM_INDUCTION_CASES = Dict{String, NamedTuple}(
    "fi_squirrel" => (; rotor=:squirrel_cage, drive=:speed, extra=(;)),
    "fi_frequency" => (; rotor=:squirrel_cage, drive=:speed,
        extra=(; rotor_resistance_frequencies_Hz=[0.0, 5, 20, 50], rotor_resistance_table_Ohm=[1.5, 1.8, 2.5, 3.5])),
    "fi_smooth" => (; rotor=:squirrel_cage, drive=:speed, extra=(; interpolation=:smooth)),
    "fi_free" => (; rotor=:squirrel_cage, drive=:free, extra=(;)),
    "fi_wound" => (; rotor=:wound, drive=:speed, extra=(;)))

"""
    fem_induction_machine(name; keywords...)

사례 `name`의 FEMParameterizedInductionMachine (instrumented, 시작값은 기록 t = 0)을 만든다.
"""
function fem_induction_machine(name; keywords...)
    case = FEM_INDUCTION_CASES[name]
    record = record_fem(name)
    return FEMParameterizedInductionMachine(; rotor=case.rotor, pole_pairs=2, stator_resistance_Ohm=1.0,
        rotor_resistance_Ohm=1.5, d_currents_A=[0.0, 2, 6], q_currents_A=[0.0, 3, 8],
        d_flux_table_Wb=[0.0 0 0; 0.4 0.38 0.34; 0.8 0.77 0.7], q_flux_table_Wb=[0.0 0.03 0.07; 0 0.028 0.066; 0 0.025 0.06],
        inertia_kg_m2=0.02, damping_N_m_s_rad=0.01,
        initial_currents_A=[record["ids_A"][1], record["iqs_A"][1], record["idr_A"][1]],
        initial_flux_angle_rad=deg2rad(record["flux_angle_deg"][1]), initial_speed_rad_s=record["speed_rad_per_s"][1],
        case.extra..., instrumented=true, keywords...)
end

"""
    fem_induction_system(name; keywords...)

사례 `name`의 회로 (원천 임피던스 포함)를 BlockSystem으로 만든다. 회로망 출력은 (단자 전압 a, b, c [V], 기계 출력 12개,
권선형은 회전자 단자 전압 a, b, c [V])다.
"""
function fem_induction_system(name; keywords...)
    case = FEM_INDUCTION_CASES[name]
    record = record_fem(name)
    resistance_Ohm = FI_LINE_V^2 / (1e6 * sqrt(1 + 15^2))
    inductance_H = 15 * resistance_Ohm / (2pi * FI_FREQUENCY_HZ)
    peak_V = sqrt(2) * FI_LINE_V / sqrt(3)
    network = PhysicalNetwork()
    for (k, phase) in enumerate(("a", "b", "c"))
        wave = SineWaveform(; amplitude=peak_V, frequency_Hz=FI_FREQUENCY_HZ, phase_rad=-(k - 1) * 2pi / 3)
        add_component!(network, "source_$phase", WaveformVoltageSource(wave), "e$phase", "ground")
        add_component!(network, "impedance_$phase", Inductor(; inductance_H=inductance_H,
            series_resistance_Ohm=resistance_Ohm, parallel_conductance_S=0, initial_current_A=record["i_$(phase)_A"][1]), "e$phase", "s$phase")
        add_component!(network, "voltage_$phase", VoltageSensor(), "s$phase", "ground")
    end
    machine = fem_induction_machine(name; keywords...)
    rotor_nodes = case.rotor == :wound ? ("ra", "rb", "rc", "ground", "ground", "ground") : ()
    add_component!(network, "machine", machine, "sa", "sb", "sc", "ground", "ground", "ground", "shaft", "ground",
        rotor_nodes...)
    if case.rotor == :wound
        for phase in ("a", "b", "c")
            add_component!(network, "load_$phase", Resistor(; resistance_Ohm=2.0), "r$phase", "ground")
            add_component!(network, "rotor_voltage_$phase", VoltageSensor(), "r$phase", "ground")
        end
    end
    system = BlockSystem()
    if case.drive == :speed
        # 이상 각속도 원천을 축에 바로 달면 축 속도 상태가 입력에 묶인다. 아주 단단한 감쇠기 (1e8 N·m·s/rad)로 잇는다.
        add_component!(network, "drive", ControlledAngularVelocitySource(), "drive", "ground")
        add_component!(network, "coupling", RotationalDamper(; damping_N_m_s_rad=1e8), "drive", "shaft")
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "speed", Constant(FI_SPEED_RAD_S))
        connect!(system, ("speed", 1), ("net", 1))
    else
        add_block!(system, "net", NetworkBlock(network))
    end
    return system
end

# (기록 열, 회로망 출력 행).
const FI_COLUMNS = [("v_a_V", 1), ("v_b_V", 2), ("v_c_V", 3), ("ids_A", 4), ("iqs_A", 5), ("idr_A", 6),
    ("flux_ds_Wb", 7), ("flux_qs_Wb", 8), ("flux_dr_Wb", 9), ("slip_rad_per_s", 10), ("electric_torque_Nm", 11),
    ("copper_loss_W", 12), ("speed_rad_per_s", 14)]

"""
    fem_induction_errors(name, solver; keywords...)

사례 `name`을 풀어 기록과 비교한다. 상 전류는 (i_ds, i_qs, θ_e)의 역 Park, 권선형의 (v_dr, v_qr)는 회전자 단자 전압의
θ_e − Nθ Park다. t = 0 점은 빼고 비교한다. (열 => 상대 최대 차이, 계산값, 기록)을 낸다.
"""
function fem_induction_errors(name, solver; keywords...)
    case = FEM_INDUCTION_CASES[name]
    record = record_fem(name)
    times_s = record["t_s"]
    result = simulate(fem_induction_system(name; keywords...), solver; t_end=times_s[end], n_steps=length(times_s) - 1)
    outputs = result.outputs["net"]
    values = Dict(column => outputs[row, :] for (column, row) in FI_COLUMNS)
    points = length(times_s)
    for (k, phase) in enumerate(("a", "b", "c"))
        values["i_$(phase)_A"] = [NuriNetwork.fem_inverse_park(outputs[13, n], outputs[4, n], outputs[5, n], 0.0)[k]
                                  for n in 1:points]
    end
    if case.rotor == :wound
        rotor_angles = outputs[13, :] .- 2 .* outputs[15, :]
        rotor = [NuriNetwork.fem_park(rotor_angles[n], outputs[16, n], outputs[17, n], outputs[18, n]) for n in 1:points]
        values["vdr_V"] = [voltage[1] for voltage in rotor]
        values["vqr_V"] = [voltage[2] for voltage in rotor]
    end
    # t = 0의 단자 전압은 시작 풀이의 di/dt (원천 인덕턴스)에 달려 있어 Simscape (후진 오일러 시작)와 다르다. 시작점은 빼고
    # 비교한다.
    compared = 2:points
    errors = Dict(column => fem_relative(values[column][compared], record[column][compared]) for column in keys(values))
    return errors, values, record
end

"""
    fem_induction_replay_errors(name; keywords...)

기록 점마다 기록 상태 (i_ds, i_qs, i_dr, θ_e, 축 각 130 t)와 단자 전압 (권선형은 기록 v_dr, v_qr)을 부품 식에 넣는다.
자속, 토크, 미끄럼, 동손은 기록과, 상태 미분 (di_d/dt = d(i_ds + i_dr)/dt, di_qs/dt, ω_e)은 기록의 후진 차분과 비교한다
(2번째 점부터). 회전자 식은 v_dr = R_r i_dr + (λ_dr,n − λ_dr,n−1)/h의 잔차 (λ_dr은 부품 식으로 다시 계산)를 R_r i_dr의 최대
크기로 나눈다. Simscape의 미분 변수가 (i_d, i_qs, λ_dr) 쪽이라 i_ds, i_dr 각각의 후진 차분은 부품의 di/dt와 h 크기만큼
다르므로 따로 비교하지 않는다. (열 => 상대 최대 차이)를 낸다. 미분의 상대 차이는 후진 차분의 최대 크기로 나눈다.
"""
function fem_induction_replay_errors(name; keywords...)
    case = FEM_INDUCTION_CASES[name]
    machine = fem_induction_machine(name; keywords...)
    record = record_fem(name)
    times_s = record["t_s"]
    points = length(times_s)
    flux_angles = unwrap_degrees(record["flux_angle_deg"])
    names = ("flux_ds_Wb", "flux_qs_Wb", "flux_dr_Wb", "electric_torque_Nm", "slip_rad_per_s", "copper_loss_W",
        "did", "diqs", "omega_e", "rotor_equation")
    values = Dict(column => zeros(points) for column in names)
    reference = Dict(column => zeros(points) for column in names)
    for n in 2:points
        currents = (record["ids_A"][n], record["iqs_A"][n], record["idr_A"][n])
        flux_angle_rad = flux_angles[n]
        angle_rad = case.drive == :speed ? FI_SPEED_RAD_S * times_s[n] : 0.0
        speed_rad_s = record["speed_rad_per_s"][n]
        stator_V = (record["v_a_V"][n], record["v_b_V"][n], record["v_c_V"][n])
        rotor_V = (0.0, 0.0, 0.0)
        if case.rotor == :wound
            rotor_V = NuriNetwork.fem_inverse_park(flux_angle_rad - 2angle_rad, record["vdr_V"][n], record["vqr_V"][n], 0.0)
        end
        rates, electrical_speed, slip_rad_s, rotor_Ohm = NuriNetwork.fem_induction_rates(machine, currents, stator_V,
            rotor_V, flux_angle_rad, angle_rad, speed_rad_s)
        d_flux, q_flux, rotor_flux, _ = NuriNetwork.fem_induction_fluxes(machine, currents...)
        phase_A = (record["i_a_A"][n], record["i_b_A"][n], record["i_c_A"][n])
        values["flux_ds_Wb"][n] = d_flux
        values["flux_qs_Wb"][n] = q_flux
        values["flux_dr_Wb"][n] = rotor_flux
        values["electric_torque_Nm"][n] = NuriNetwork.fem_induction_torque_N_m(machine, currents...)
        values["slip_rad_per_s"][n] = slip_rad_s
        values["copper_loss_W"][n] = machine.stator_resistance_Ohm * sum(abs2, phase_A) +
            1.5 * rotor_Ohm * (currents[3]^2 + currents[2]^2)
        values["did"][n] = rates[1] + rates[3]
        values["diqs"][n] = rates[2]
        values["omega_e"][n] = electrical_speed
        previous = (record["ids_A"][n - 1], record["iqs_A"][n - 1], record["idr_A"][n - 1])
        previous_rotor_flux = NuriNetwork.fem_induction_fluxes(machine, previous...)[3]
        step_s = times_s[n] - times_s[n - 1]
        for (column, source) in (("flux_ds_Wb", "flux_ds_Wb"), ("flux_qs_Wb", "flux_qs_Wb"), ("flux_dr_Wb", "flux_dr_Wb"),
                ("electric_torque_Nm", "electric_torque_Nm"), ("slip_rad_per_s", "slip_rad_per_s"),
                ("copper_loss_W", "copper_loss_W"))
            reference[column][n] = record[source][n]
        end
        magnetizing = record["ids_A"][n] + record["idr_A"][n]
        previous_magnetizing = record["ids_A"][n - 1] + record["idr_A"][n - 1]
        reference["did"][n] = (magnetizing - previous_magnetizing) / step_s
        reference["diqs"][n] = (record["iqs_A"][n] - record["iqs_A"][n - 1]) / step_s
        reference["omega_e"][n] = (flux_angles[n] - flux_angles[n - 1]) / step_s
        rotor_d_V = NuriNetwork.fem_park(flux_angle_rad - 2angle_rad, rotor_V...)[1]
        values["rotor_equation"][n] = rotor_d_V - rotor_Ohm * currents[3] - (rotor_flux - previous_rotor_flux) / step_s
        reference["rotor_equation"][n] = rotor_Ohm * currents[3]
    end
    compared = 2:points
    errors = Dict(column => fem_relative(values[column][compared], reference[column][compared]) for column in names)
    # 회전자 식은 잔차 자체 (기준 0)를 R_r i_dr의 크기로 나눈다.
    errors["rotor_equation"] = maximum(abs, values["rotor_equation"][compared]) /
        max(maximum(abs, reference["rotor_equation"][compared]), 1.0)
    return errors
end

# 기록의 각 [deg]를 이어진 각 [rad]로 바꾼다 (360도 건너뜀을 없앤다).
function unwrap_degrees(angles_deg)
    result = deg2rad.(angles_deg)
    for n in 2:length(result)
        jump = result[n] - result[n - 1]
        result[n] -= 2pi * round(jump / (2pi))
    end
    return result
end

end
