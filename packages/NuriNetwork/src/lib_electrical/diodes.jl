# Electrical Diode (구간 선형·지수)와 SPICE Diode를 조립한다.

"""
    EEDiode(; model=:piecewise_linear, forward_voltage_V=0.6, on_resistance_Ohm=0.3, off_conductance_S=1e-8,
            zener=false, breakdown_voltage_V=Inf, zener_resistance_Ohm=0.3, parameterization=:iv_points,
            currents_A=(0.0137, 0.545), voltages_V=(0.6, 0.7), saturation_current_A=1e-12, emission_coefficient=1,
            measurement_temperature_K=298.15, simulation_temperature_K=298.15, energy_gap_eV=1.11,
            saturation_exponent=3, breakdown_temperature_coefficient_V_K=0, series_count=1, parallel_count=1)

Electrical Diode다. 포트 (+, −). 직렬 N_s개, 병렬 N_p개면 i = N_p i₁(v/N_s)다 (i₁은 다이오드 하나).

- `:piecewise_linear` (Ideal): v₁ < V_f이면 i₁ = G_off v₁ (모드 0), v₁ ≥ V_f이면 i₁ = G_off V_f + (v₁ − V_f)/R_on
  (모드 1). `zener`이면 v₁ ≤ −BV에서 i₁ = −G_off BV + (v₁ + BV)/R_z (모드 2). 감시 함수 둘 (방향 +1).
- `:exponential`: x = v₁/(N U_T), U_T = k T_s/q. v₁ > −BV이면 i₁ = I_S (eˣ − 1),
  v₁ ≤ −BV이면 i₁ = −I_S (exp(−(v₁ + BV)/U_T) − eˣ). x > 80, x < −79에서는 접선으로 잇는다.
  온도: I_S(T_s) = I_S (T_s/T_m)^(XTI/N) exp(−(EG/(N k T_s)) (1 − T_s/T_m)), BV(T_s) = BV − TCV (T_s − T_m).
  `:iv_points`이면 두 점에서 N, I_S를 구한다 (`LightEmittingDiode`와 같은 식, T_m 기준).

전하 동특성 (Detailed with charge dynamics)과 표 I-V, 열 포트는 아직 없다.
"""
struct EEDiode <: Component
    exponential::Bool
    forward_voltage_V::Float64
    on_resistance_Ohm::Float64
    off_conductance_S::Float64
    zener::Bool
    breakdown_voltage_V::Float64
    zener_resistance_Ohm::Float64
    saturation_current_A::Float64
    emission_voltage_V::Float64
    thermal_voltage_V::Float64
    series_count::Float64
    parallel_count::Float64
end

function EEDiode(; model=:piecewise_linear, forward_voltage_V=0.6, on_resistance_Ohm=0.3, off_conductance_S=1e-8,
                 zener=false, breakdown_voltage_V=Inf, zener_resistance_Ohm=0.3, parameterization=:iv_points,
                 currents_A=(0.0137, 0.545), voltages_V=(0.6, 0.7), saturation_current_A=1e-12, emission_coefficient=1,
                 measurement_temperature_K=298.15, simulation_temperature_K=298.15, energy_gap_eV=1.11,
                 saturation_exponent=3, breakdown_temperature_coefficient_V_K=0, series_count=1, parallel_count=1)
    if model ∉ (:piecewise_linear, :exponential)
        throw(ArgumentError("model must be :piecewise_linear or :exponential"))
    end
    series_count = positive_electrical_parameter(series_count, :series_count)
    parallel_count = positive_electrical_parameter(parallel_count, :parallel_count)
    breakdown_voltage_V = Float64(breakdown_voltage_V)
    if isnan(breakdown_voltage_V) || breakdown_voltage_V <= 0
        throw(ArgumentError("breakdown_voltage_V must be positive"))
    end
    if model === :piecewise_linear
        forward_voltage_V = ee_nonnegative_parameter(forward_voltage_V, :forward_voltage_V)
        on_resistance_Ohm = positive_electrical_parameter(on_resistance_Ohm, :on_resistance_Ohm)
        off_conductance_S = ee_nonnegative_parameter(off_conductance_S, :off_conductance_S)
        zener_resistance_Ohm = positive_electrical_parameter(zener_resistance_Ohm, :zener_resistance_Ohm)
        if zener && !isfinite(breakdown_voltage_V)
            throw(ArgumentError("a Zener diode needs a finite breakdown_voltage_V"))
        end
        return EEDiode(false, forward_voltage_V, on_resistance_Ohm, off_conductance_S, Bool(zener),
            breakdown_voltage_V, zener_resistance_Ohm, 0.0, 1.0, 1.0, series_count, parallel_count)
    end
    measurement_temperature_K = positive_electrical_parameter(measurement_temperature_K, :measurement_temperature_K)
    simulation_temperature_K = positive_electrical_parameter(simulation_temperature_K, :simulation_temperature_K)
    measured_thermal_voltage_V = ee_thermal_voltage_V(measurement_temperature_K)
    if parameterization === :iv_points
        first_current_A, second_current_A = currents_A
        first_voltage_V, second_voltage_V = voltages_V
        if first_current_A <= 0 || second_current_A <= first_current_A || second_voltage_V <= first_voltage_V
            throw(ArgumentError("currents_A and voltages_V must be positive and increasing"))
        end
        emission_coefficient = ((first_voltage_V - second_voltage_V) / measured_thermal_voltage_V) /
            (log(first_current_A) - log(second_current_A))
        emission_voltage_V = emission_coefficient * measured_thermal_voltage_V
        saturation_current_A = (first_current_A / (exp(first_voltage_V / emission_voltage_V) - 1) +
            second_current_A / (exp(second_voltage_V / emission_voltage_V) - 1)) / 2
    elseif parameterization === :is_n
        saturation_current_A = positive_electrical_parameter(saturation_current_A, :saturation_current_A)
        emission_coefficient = positive_electrical_parameter(emission_coefficient, :emission_coefficient)
    else
        throw(ArgumentError("parameterization must be :iv_points or :is_n"))
    end
    # 온도 보정: E_G [eV]를 k T [J]와 맞추려고 q를 곱한다.
    temperature_ratio = simulation_temperature_K / measurement_temperature_K
    energy_gap_J = positive_electrical_parameter(energy_gap_eV, :energy_gap_eV) * EE_ELEMENTARY_CHARGE_C
    saturation_current_A *= temperature_ratio^(saturation_exponent / emission_coefficient) *
        exp(-(energy_gap_J / (emission_coefficient * EE_BOLTZMANN_J_K * simulation_temperature_K)) *
            (1 - temperature_ratio))
    breakdown_voltage_V -= breakdown_temperature_coefficient_V_K * (simulation_temperature_K - measurement_temperature_K)
    thermal_voltage_V = ee_thermal_voltage_V(simulation_temperature_K)
    return EEDiode(true, 0.0, 1.0, 0.0, false, breakdown_voltage_V, 1.0, saturation_current_A,
        emission_coefficient * thermal_voltage_V, thermal_voltage_V, series_count, parallel_count)
end

port_domains(::EEDiode) = (Electrical, Electrical)
component_guards(component::EEDiode) = component.exponential ? 0 : 2
guard_directions(component::EEDiode) = component.exponential ? () : (1, 1)
is_linear(component::EEDiode) = !component.exponential

"""
    ee_diode_current_A(component::EEDiode, voltage_V, mode)

포트 전압 v [V]에서 전류 i [A]와 ∂i/∂v [S]를 돌려준다 (직렬·병렬 수 포함).
"""
@inline function ee_diode_current_A(component::EEDiode, voltage_V, mode)
    single_V = voltage_V / component.series_count
    if component.exponential
        exponential, slope = ee_junction_exponential(single_V / component.emission_voltage_V)
        saturation_A = component.saturation_current_A
        if single_V > -component.breakdown_voltage_V
            single_A = saturation_A * (exponential - 1)
            single_S = saturation_A * slope / component.emission_voltage_V
        else
            breakdown = exp(-(single_V + component.breakdown_voltage_V) / component.thermal_voltage_V)
            single_A = -saturation_A * (breakdown - exponential)
            single_S = saturation_A * (breakdown / component.thermal_voltage_V + slope / component.emission_voltage_V)
        end
    else
        conductance_S, offset_A = ee_diode_segment(component, mode)
        single_A = offset_A + conductance_S * single_V
        single_S = conductance_S
    end
    return component.parallel_count * single_A, component.parallel_count * single_S / component.series_count
end

# 구간 선형 모드의 (기울기 [S], 절편 [A]). 구간 경계에서 전류가 이어진다.
@inline function ee_diode_segment(component::EEDiode, mode)
    if mode == 1
        on_S = 1 / component.on_resistance_Ohm
        return on_S, (component.off_conductance_S - on_S) * component.forward_voltage_V
    elseif mode == 2
        zener_S = 1 / component.zener_resistance_Ohm
        return zener_S, (zener_S - component.off_conductance_S) * component.breakdown_voltage_V
    end
    return component.off_conductance_S, 0.0
end

function next_mode(component::EEDiode, mode, guard)
    if mode == 0
        return guard == 1 ? 1 : 2
    end
    return 0
end

@inline function guards!(values, component::EEDiode, view, point, mode)
    if component.exponential
        return nothing
    end
    single_V = across_difference(point, view) / component.series_count
    breakdown_margin_V = component.zener ? -component.breakdown_voltage_V - single_V : -1.0
    if mode == 0
        values[view.guards[1]] = single_V - component.forward_voltage_V
        values[view.guards[2]] = breakdown_margin_V
    elseif mode == 1
        values[view.guards[1]] = component.forward_voltage_V - single_V
        values[view.guards[2]] = -1.0
    else
        values[view.guards[1]] = -1.0
        values[view.guards[2]] = single_V + component.breakdown_voltage_V
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::EEDiode, view, point, mode)
    current_A, conductance_S = ee_diode_current_A(component, across_difference(point, view), mode)
    evaluate_through_source!(residual, view, current_A)
    stamp_conductance!(jacobian, view, 1, 2, conductance_S)
    return nothing
end

# 지수 모델은 포트 전압에 SPICE pnjlim을 건다.
@inline function newton_step_scale(component::EEDiode, view, point, step)
    if !component.exponential
        return 1.0
    end
    emission_voltage_V = component.emission_voltage_V * component.series_count
    old_voltage_V = across_difference(point, view)
    change_V = -(node_value(step, view, 1) - node_value(step, view, 2))
    return ee_pnjlim_scale(old_voltage_V, change_V, emission_voltage_V,
        emission_voltage_V * log(emission_voltage_V / (sqrt(2) * component.saturation_current_A)))
end

"""
    ee_pnjlim_scale(old_V, change_V, emission_voltage_V, critical_voltage_V)

Newton 보정 change_V가 임계 전압 위에서 2 N U_T보다 크면 로그로 줄인 비율을 돌려준다 (SPICE pnjlim).
"""
@inline function ee_pnjlim_scale(old_V, change_V, emission_voltage_V, critical_voltage_V)
    new_V = old_V + change_V
    if new_V <= critical_voltage_V || abs(change_V) <= 2 * emission_voltage_V
        return 1.0
    end
    if old_V > 0
        argument = 1 + change_V / emission_voltage_V
        limited_V = argument > 0 ? old_V + emission_voltage_V * log(argument) : critical_voltage_V
    else
        limited_V = emission_voltage_V * log(new_V / emission_voltage_V)
    end
    scale = (limited_V - old_V) / change_V
    if isfinite(scale) && 0 < scale <= 1
        return scale
    end
    return 1.0
end

"""
    SpiceDiode(; area=1, scale=1, IS=1e-14, IKF=Inf, ISR=0, N=1, NR=2, M=0.5, VJ=1, RS=0.01, junction_capacitance=false,
               CJO=0, FC=0.5, TT=0, initial_voltage_V=0, breakdown=false, BV=Inf, IBV=1e-10, IBVL=0, NBV=1, NBVL=1,
               temperature=:device, XTI=3, EG=1.11, TIKF=0, TRS1=0, TRS2=0, TBV1=0, TBV2=0, TFIXED=300.15,
               TMEAS=300.15, TOFFSET=0, circuit_temperature_K=300.15, GMIN=1e-12, capacitance_at_terminals=true)

SPICE Diode다. 포트 (+, −), 전류 I_d는 +에서 −로 흐른다. U_T = k T/q (옛 SPICE 상수 k = 1.3806226e-23,
q = 1.6021918e-19), T = T_C + TOFFSET (또는 TFIXED). I_d = I_fwd − I_rev + GMIN SCALE v_d, I_fwd = I_nrm K_inj + I_rec K_gen, I_rev = I_revh + I_revl,
I_nrm = IS_d (exp(v_d/(N U_T)) − 1), I_rec = ISR (exp(v_d/(NR U_T)) − 1), K_inj = (IKF/(IKF + I_nrm))^½,
K_gen = ((1 − v_d/VJ)² + 0.005)^(M/2), I_revh = IBV exp(−(v_d + BV)/(NBV U_T)), I_revl = IBVL exp(−(v_d + BV)/(NBVL U_T)).
IS_d = IS AREA SCALE (온도 보정 포함, ISR, IKF, IBV, IBVL도 AREA SCALE을 곱함, GMIN은 SCALE만), RS_d = RS(T)/(AREA SCALE),
CJO_d = CJO AREA SCALE (온도 보정 포함). 면적은 한 번만 곱한다 (Simscape, PC 측정 docs/problems/171 6번, 10번).
접합 전하 Q_d = TT I_fwd + 공핍 전하 (F1, F2, F3 식).

접합 용량이 없으면 내부 미지수는 접합 전압 v_d이고 e₊ − e₋ = v_d + RS_d I_d다.
접합 용량이 있으면 상태 v_d와 내부 미지수 i (전체 전류)를 둔다. `capacitance_at_terminals = true` (기본, Simscape)면
용량은 두 단자 사이에 있다 (PC 측정 docs/problems/171 7번): 전하 Q = Q_dep(v) + TT I_fwd(v_d), v = e₊ − e₋ = v_d + RS_d I_d.
그래서 e₊ − e₋ = v_d + RS_d I_d(v_d), dv_d/dt = (i − I_d)/C_eff, C_eff = C_dep(v) (1 + RS_d ∂I_d/∂v_d) + TT ∂I_fwd/∂v_d다.
`false`면 예전 Nuri처럼 용량이 RS 안쪽에 있다: e₊ − e₋ = v_d + RS_d i, dv_d/dt = (i − I_d)/C(v_d),
C = dQ_d/dv_d. GMIN 항은 SPICE의 관례를 따른 가정이다.
"""
struct SpiceDiode <: Component
    area::Float64
    saturation_current_A::Float64
    knee_current_A::Float64
    recombination_current_A::Float64
    emission::Float64
    recombination_emission::Float64
    grading::Float64
    junction_potential_V::Float64
    series_resistance_Ohm::Float64
    capacitance::Bool
    zero_bias_capacitance_F::Float64
    capacitance_coefficient::Float64
    transit_time_s::Float64
    initial_voltage_V::Float64
    breakdown::Bool
    breakdown_voltage_V::Float64
    breakdown_current_A::Float64
    low_breakdown_current_A::Float64
    breakdown_emission::Float64
    low_breakdown_emission::Float64
    thermal_voltage_V::Float64
    minimum_conductance_S::Float64
    capacitance_at_terminals::Bool
    # 사용자가 준 키워드 (회로 환경 `EnvironmentParameters`를 받을 때 다시 만드는 데 쓴다).
    keywords::Dict{Symbol, Any}
end

SpiceDiode(; keywords...) = spice_diode(values(keywords); keywords...)

# `SpiceDiode`의 본체다. `given`은 사용자가 준 키워드 모음이다.
function spice_diode(::NamedTuple; area=1, scale=1, IS=1e-14, IKF=Inf, ISR=0, N=1, NR=2, M=0.5, VJ=1, RS=0.01,
                    junction_capacitance=false, CJO=0, FC=0.5, TT=0, initial_voltage_V=0, breakdown=false, BV=Inf,
                    IBV=1e-10, IBVL=0, NBV=1, NBVL=1, temperature=:device, XTI=3, EG=1.11, TIKF=0, TRS1=0, TRS2=0,
                    TBV1=0, TBV2=0, TFIXED=300.15, TMEAS=300.15, TOFFSET=0, circuit_temperature_K=300.15, GMIN=1e-12,
                    capacitance_at_terminals=true)
    given = ee_resolved_keywords((; area, scale, IS, IKF, ISR, N, NR, M, VJ, RS, junction_capacitance, CJO, FC, TT,
        initial_voltage_V, breakdown, BV, IBV, IBVL, NBV, NBVL, temperature, XTI, EG, TIKF, TRS1, TRS2, TBV1, TBV2,
        TFIXED, TMEAS, TOFFSET, circuit_temperature_K, GMIN, capacitance_at_terminals))
    area = positive_electrical_parameter(area, :area)
    scale = positive_electrical_parameter(scale, :scale)
    N = positive_electrical_parameter(N, :N)
    NR = positive_electrical_parameter(NR, :NR)
    M = finite_electrical_parameter(M, :M)
    if M <= 0 || M >= 0.9
        throw(ArgumentError("M must be between 0 and 0.9"))
    end
    VJ = finite_electrical_parameter(VJ, :VJ)
    if VJ <= 0.01
        throw(ArgumentError("VJ must be above 0.01 V"))
    end
    FC = finite_electrical_parameter(FC, :FC)
    if FC < 0 || FC >= 0.95
        throw(ArgumentError("FC must be in [0, 0.95)"))
    end
    if temperature === :device
        device_temperature_K = positive_electrical_parameter(circuit_temperature_K, :circuit_temperature_K) +
            finite_electrical_parameter(TOFFSET, :TOFFSET)
    elseif temperature === :fixed
        device_temperature_K = positive_electrical_parameter(TFIXED, :TFIXED)
    else
        throw(ArgumentError("temperature must be :device or :fixed"))
    end
    TMEAS = positive_electrical_parameter(TMEAS, :TMEAS)
    thermal_voltage_V = ee_spice_thermal_voltage_V(device_temperature_K)
    measured_thermal_voltage_V = ee_spice_thermal_voltage_V(TMEAS)
    ratio = device_temperature_K / TMEAS
    delta_K = device_temperature_K - TMEAS
    energy_gap_V = positive_electrical_parameter(EG, :EG)
    # 포화 전류의 온도 보정: (T/T_m)^(XTI/N) exp((T/T_m − 1) EG/(N U_T)).
    saturation_A = ee_nonnegative_parameter(IS, :IS) * area * scale * ratio^(XTI / N) *
        exp((ratio - 1) * energy_gap_V / (N * thermal_voltage_V))
    recombination_A = ee_nonnegative_parameter(ISR, :ISR) * area * scale * ratio^(XTI / NR) *
        exp((ratio - 1) * energy_gap_V / (NR * thermal_voltage_V))
    # IKF = Inf는 고준위 주입이 없다는 뜻이다.
    knee_A = Float64(IKF)
    if isnan(knee_A) || knee_A < 0
        throw(ArgumentError("IKF must be nonnegative"))
    end
    knee_A *= (1 + TIKF * delta_K) * area * scale
    series_Ohm = ee_nonnegative_parameter(RS, :RS) * (1 + TRS1 * delta_K + TRS2 * delta_K^2) / (area * scale)
    breakdown_V = Float64(BV) * (1 + TBV1 * delta_K + TBV2 * delta_K^2)
    if breakdown && (isnan(breakdown_V) || breakdown_V < 0)
        throw(ArgumentError("BV must be nonnegative"))
    end
    # 접합 전위와 영 바이어스 용량의 온도 보정 (EG(T) = 1.16 − 7.02e-4 T²/(T + 1108) [eV]).
    measured_gap_V = 1.16 - 7.02e-4 * TMEAS^2 / (TMEAS + 1108)
    device_gap_V = 1.16 - 7.02e-4 * device_temperature_K^2 / (device_temperature_K + 1108)
    potential_V = VJ * ratio - 3 * thermal_voltage_V * log(ratio) - ratio * measured_gap_V + device_gap_V
    capacitance_F = ee_nonnegative_parameter(CJO, :CJO) * area * scale *
        (1 + M * (400e-6 * delta_K - (potential_V - VJ) / VJ))
    return SpiceDiode(area, saturation_A, knee_A, recombination_A, N, NR, M, potential_V, series_Ohm,
        Bool(junction_capacitance), capacitance_F, FC, ee_nonnegative_parameter(TT, :TT),
        finite_electrical_parameter(initial_voltage_V, :initial_voltage_V), Bool(breakdown), breakdown_V,
        positive_electrical_parameter(IBV, :IBV) * area * scale, ee_nonnegative_parameter(IBVL, :IBVL) * area * scale,
        positive_electrical_parameter(NBV, :NBV), positive_electrical_parameter(NBVL, :NBVL), thermal_voltage_V,
        ee_nonnegative_parameter(GMIN, :GMIN) * scale, Bool(capacitance_at_terminals), given)
end

port_domains(::SpiceDiode) = (Electrical, Electrical)
component_internals(::SpiceDiode) = 1
component_states(component::SpiceDiode) = component.capacitance ? 1 : 0
has_state_dependent_coefficients(component::SpiceDiode) = component.capacitance
initial_states(component::SpiceDiode) = component.capacitance ? [component.initial_voltage_V] : Float64[]
is_linear(::SpiceDiode) = false

"""
    spice_diode_forward_A(component::SpiceDiode, voltage_V)

I_fwd = I_nrm K_inj + I_rec K_gen [A] (면적 곱 전)과 ∂I_fwd/∂v_d를 돌려준다.
"""
@inline function spice_diode_forward_A(component::SpiceDiode, voltage_V)
    emission_V = component.emission * component.thermal_voltage_V
    normal_exp = exp(voltage_V / emission_V)
    normal_A = component.saturation_current_A * (normal_exp - 1)
    normal_S = component.saturation_current_A * normal_exp / emission_V
    if isfinite(component.knee_current_A)
        knee_A = component.knee_current_A
        injection = sqrt(knee_A / (knee_A + normal_A))
        injection_slope = -0.5 * injection / (knee_A + normal_A) * normal_S
    else
        injection = 1.0
        injection_slope = 0.0
    end
    forward_A = normal_A * injection
    forward_S = normal_S * injection + normal_A * injection_slope
    if component.recombination_current_A > 0
        recombination_V = component.recombination_emission * component.thermal_voltage_V
        recombination_exp = exp(voltage_V / recombination_V)
        recombination_A = component.recombination_current_A * (recombination_exp - 1)
        recombination_S = component.recombination_current_A * recombination_exp / recombination_V
        base = (1 - voltage_V / component.junction_potential_V)^2 + 0.005
        generation = base^(component.grading / 2)
        generation_slope = component.grading / 2 * base^(component.grading / 2 - 1) *
            2 * (1 - voltage_V / component.junction_potential_V) * (-1 / component.junction_potential_V)
        forward_A += recombination_A * generation
        forward_S += recombination_S * generation + recombination_A * generation_slope
    end
    return forward_A, forward_S
end

"""
    spice_diode_current_A(component::SpiceDiode, voltage_V)

I_d = AREA (I_fwd − I_rev) + GMIN v_d [A]와 ∂I_d/∂v_d [S]를 돌려준다.
"""
@inline function spice_diode_current_A(component::SpiceDiode, voltage_V)
    forward_A, forward_S = spice_diode_forward_A(component, voltage_V)
    reverse_A = 0.0
    reverse_S = 0.0
    if component.breakdown && isfinite(component.breakdown_voltage_V)
        high_V = component.breakdown_emission * component.thermal_voltage_V
        high_A = component.breakdown_current_A * exp(-(voltage_V + component.breakdown_voltage_V) / high_V)
        reverse_A += high_A
        reverse_S -= high_A / high_V
        if component.low_breakdown_current_A > 0
            low_V = component.low_breakdown_emission * component.thermal_voltage_V
            low_A = component.low_breakdown_current_A * exp(-(voltage_V + component.breakdown_voltage_V) / low_V)
            reverse_A += low_A
            reverse_S -= low_A / low_V
        end
    end
    current_A = forward_A - reverse_A + component.minimum_conductance_S * voltage_V
    conductance_S = forward_S - reverse_S + component.minimum_conductance_S
    return current_A, conductance_S
end

"""
    spice_diode_capacitance_F(component::SpiceDiode, voltage_V)

C = dQ_d/dv_d = TT AREA ∂I_fwd/∂v_d + 공핍 용량 [F]이다. 공핍 용량은 v_d < FC VJ에서 CJO_d (1 − v_d/VJ)^(−M),
그 위에서 (CJO_d/F2) (F3 + M v_d/VJ)다.
"""
@inline function spice_diode_capacitance_F(component::SpiceDiode, voltage_V)
    _, forward_S = spice_diode_forward_A(component, voltage_V)
    return component.transit_time_s * forward_S + spice_diode_depletion_F(component, voltage_V)
end

# 공핍 용량 [F] (F1, F2, F3 식).
@inline function spice_diode_depletion_F(component::SpiceDiode, voltage_V)
    potential_V = component.junction_potential_V
    grading = component.grading
    coefficient = component.capacitance_coefficient
    if voltage_V < coefficient * potential_V
        depletion_F = component.zero_bias_capacitance_F * (1 - voltage_V / potential_V)^(-grading)
    else
        factor2 = (1 - coefficient)^(1 + grading)
        factor3 = 1 - coefficient * (1 + grading)
        depletion_F = component.zero_bias_capacitance_F / factor2 * (factor3 + grading * voltage_V / potential_V)
    end
    return depletion_F
end

@inline function evaluate!(residual, jacobian, component::SpiceDiode, view, point, mode)
    series_Ohm = component.series_resistance_Ohm
    unknown_index = view.internals[1]
    if component.capacitance
        # 내부 미지수 = 전체 전류 i, 상태 = 접합 전압.
        current_A = internal(point, view, 1)
        evaluate_through_source!(residual, view, current_A)
        stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
        if component.capacitance_at_terminals
            # 용량이 단자 사이에 있으면 RS에는 접합 전류만 흐른다.
            junction_V = state(point, view, 1)
            diode_A, _ = spice_diode_current_A(component, junction_V)
            add_equation!(residual, view, 1, across_difference(point, view) - junction_V - series_Ohm * diode_A)
            stamp_across_difference!(jacobian, view, 1, 1, 2)
            return nothing
        end
        add_equation!(residual, view, 1, across_difference(point, view) - state(point, view, 1) - series_Ohm * current_A)
        stamp_across_difference!(jacobian, view, 1, 1, 2)
        add_jacobian!(jacobian, unknown_index, unknown_index, -series_Ohm)
        return nothing
    end
    junction_V = internal(point, view, 1)
    current_A, conductance_S = spice_diode_current_A(component, junction_V)
    evaluate_through_source!(residual, view, current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, conductance_S)
    add_equation!(residual, view, 1, across_difference(point, view) - junction_V - series_Ohm * current_A)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, unknown_index, unknown_index, -1 - series_Ohm * conductance_S)
    return nothing
end

@inline function state_derivatives!(dx, component::SpiceDiode, view, point, mode)
    if component.capacitance
        junction_V = state(point, view, 1)
        diode_A, conductance_S = spice_diode_current_A(component, junction_V)
        if component.capacitance_at_terminals
            terminal_V = junction_V + component.series_resistance_Ohm * diode_A
            _, forward_S = spice_diode_forward_A(component, junction_V)
            capacitance_F = spice_diode_depletion_F(component, terminal_V) *
                (1 + component.series_resistance_Ohm * conductance_S) + component.transit_time_s * forward_S
        else
            capacitance_F = spice_diode_capacitance_F(component, junction_V)
        end
        dx[view.states[1]] = (internal(point, view, 1) - diode_A) / capacitance_F
    end
    return nothing
end

@inline function newton_step_scale(component::SpiceDiode, view, point, step)
    if component.capacitance
        return 1.0
    end
    emission_V = component.emission * component.thermal_voltage_V
    critical_V = emission_V * log(emission_V / (sqrt(2) * max(component.saturation_current_A, 1e-300)))
    return ee_pnjlim_scale(internal(point, view, 1), -step[view.internals[1]], emission_V, critical_V)
end
