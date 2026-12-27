# 작업 312v: Simscape Electrical N-Channel IGBT, 식 방식. 식은 PC 측정 docs/problems/312s-pc-probe.md 1절
# (문서에는 상수를 정하는 규칙이 없다).

# 지수를 x > 40 (접합 순방향 약 1 V, I_S e⁴⁰ ≈ 10¹² A)에서 접선으로 잇는다. 물리 범위의 값은 바뀌지 않는다.
# 80에서 이으면 BDF 예측값이 순방향으로 넘친 걸음에서 야코비안이 10³¹이 되어 LU가 특이해진다.
const EE_IGBT_EXPONENT_LIMIT = 40.0

@inline function ee_igbt_exponential(x)
    if x > EE_IGBT_EXPONENT_LIMIT
        return (x - EE_IGBT_EXPONENT_LIMIT + 1) * exp(EE_IGBT_EXPONENT_LIMIT)
    end
    return exp(x)
end

# 기존 Nuri 정밀 맞춤에 쓰던 열전압 kT/q를 유지한다.
ee_igbt_thermal_V(temperature_K) = 1.3806503e-23 * temperature_K / 1.602176e-19

"""
    EEIGBTCore(; saturation_current_A, gain_A_V2, threshold_V, forward_beta=50, early_voltage_V=200, emission=1,
               transit_time_s=0, temperature_K=298.15)

IGBT 안쪽 회로다. 포트 (안쪽 컬렉터 c', PNP 베이스 b, 안쪽 이미터 e', 안쪽 게이트 g'). PNP의 이미터가 c', 컬렉터가 e'이고
MOSFET (드레인 b, 소스 e')이 PNP의 베이스 전류를 흘린다. V_EB = v_c' − v_b, V_BC = v_b − v_e' (역방향 양수), φ = N kT/q.

- MOSFET: V_ov = V_GS − V_th. V_ov ≤ 0이면 I_D = 0, V_DS < V_ov이면 I_D = K (V_ov V_DS − V_DS²/2), 아니면 K V_ov²/2.
  여기에 GMIN 1e-12 S × V_DS를 더한다 (V_DS = V_BC).
- PNP: I_cc = I_S (exp(V_EB/φ) − 1), I_ec = I_S (exp(−V_BC/φ) − 1).
  베이스에서 나가는 전류 I_cc/BF + I_ec, 이미터로 들어가는 전류 (I_cc − I_ec)(1 + V_BC/VAF) + I_cc/BF.
- `transit_time_s` TF > 0이면 베이스 전하 q = TF I_cc를 둔다. 상태는 V_EB이고 내부 미지수는 전하 전류 dq/dt (c' → b)다.
"""
struct EEIGBTCore <: Component
    saturation_current_A::Float64
    gain_A_V2::Float64
    threshold_V::Float64
    forward_beta::Float64
    early_voltage_V::Float64
    thermal_V::Float64
    transit_time_s::Float64
end

port_domains(::EEIGBTCore) = (Electrical, Electrical, Electrical, Electrical)
component_states(component::EEIGBTCore) = component.transit_time_s > 0 ? 1 : 0
component_internals(component::EEIGBTCore) = component.transit_time_s > 0 ? 1 : 0
initial_states(component::EEIGBTCore) = component.transit_time_s > 0 ? [0.0] : Float64[]
is_linear(::EEIGBTCore) = false

const EE_IGBT_GMIN_S = 1e-12

# MOSFET 드레인 전류 (GMIN 포함). 실수와 LocalDual 모두 받는다.
function ee_igbt_channel_A(gain_A_V2, threshold_V, gate_V, drain_V; gmin=EE_IGBT_GMIN_S)
    overdrive_V = gate_V - threshold_V
    current_A = gmin * drain_V
    if overdrive_V <= 0
        return current_A
    end
    if drain_V < overdrive_V
        return current_A + gain_A_V2 * (overdrive_V * drain_V - drain_V^2 / 2)
    end
    return current_A + gain_A_V2 * overdrive_V^2 / 2
end

# PNP 전류 (I_cc, 베이스에서 나가는 전류, 이미터로 들어가는 전류).
function ee_igbt_pnp_A(component::EEIGBTCore, emitter_base_V, base_collector_V)
    forward_A = component.saturation_current_A * (ee_igbt_exponential(emitter_base_V / component.thermal_V) - 1)
    reverse_A = component.saturation_current_A * (ee_igbt_exponential(-base_collector_V / component.thermal_V) - 1)
    base_A = forward_A / component.forward_beta + reverse_A
    emitter_A = (forward_A - reverse_A) * (1 + base_collector_V / component.early_voltage_V) +
        forward_A / component.forward_beta
    return forward_A, base_A, emitter_A
end

@inline function evaluate!(residual, jacobian, component::EEIGBTCore, view, point, mode)
    transit = component.transit_time_s > 0
    charge_A_value = transit ? internal(point, view, 1) : 0.0
    collector, base, emitter, gate, charge_A = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4), charge_A_value))
    base_collector_V = base - emitter
    # 전하가 있으면 V_EB는 상태다 (접합 전압 상태 + 전하 전류, SPICE BJT와 같은 꼴).
    emitter_base_V = transit ? state(point, view, 1) + 0.0 * collector : collector - base
    _, base_A, emitter_A = ee_igbt_pnp_A(component, emitter_base_V, base_collector_V)
    drain_A = ee_igbt_channel_A(component.gain_A_V2, component.threshold_V, gate - emitter, base_collector_V)
    # 포트로 들어가는 전류: c' = I_E + dq/dt, b = I_D − I_B − dq/dt, e' = −(c'와 b의 합).
    flows = (emitter_A + charge_A, drain_A - base_A - charge_A, base_A - emitter_A - drain_A, 0.0 * gate)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4),
        transit ? view.internals[1] : 0)
    for k in 1:3
        row = columns[k]
        add_flow!(residual, view, k, dual_value(flows[k]))
        if row != 0
            for j in 1:5
                add_jacobian!(jacobian, row, columns[j], flows[k].partials[j])
            end
        end
    end
    if transit
        # 접합 전압 상태가 단자 전압과 같다.
        equation = collector - base - emitter_base_V
        add_equation!(residual, view, 1, dual_value(equation))
        for j in 1:4
            add_jacobian!(jacobian, view.internals[1], columns[j], equation.partials[j])
        end
    end
    return nothing
end

# Newton 보정 z ← z − s Δz에서 순방향 접합 전압 (V_EB, −V_BC)이 1 V를 넘어 0.2 V보다 크게 오르면 s를 줄인다
# (지수가 넘쳐 야코비안이 무한이 되지 않게).
ee_igbt_step_entry(view, step, port) = port_node(view, port) == 0 ? 0.0 : step[port_node(view, port)]

function ee_igbt_junction_scale(old_V, change_V)
    new_V = old_V + change_V
    limit_V = max(old_V, 1.0) + 0.2
    if change_V <= 0 || new_V <= limit_V
        return 1.0
    end
    return max(limit_V - old_V, 0.0) / change_V
end

function newton_step_scale(component::EEIGBTCore, view, point, step)
    collector_change = -ee_igbt_step_entry(view, step, 1)
    base_change = -ee_igbt_step_entry(view, step, 2)
    emitter_change = -ee_igbt_step_entry(view, step, 3)
    scale = ee_igbt_junction_scale(across(point, view, 3) - across(point, view, 2), emitter_change - base_change)
    if component.transit_time_s <= 0
        scale = min(scale, ee_igbt_junction_scale(across(point, view, 1) - across(point, view, 2),
            collector_change - base_change))
    end
    # 큰 시험 보정에 1e-3의 하한을 두면 제한을 지나쳐 다른 해로 넘어갈 수 있다.
    return scale
end

@inline function state_derivatives!(dx, component::EEIGBTCore, view, point, mode)
    if component.transit_time_s > 0
        # dq/dt = TF dI_cc/dV_EB · dV_EB/dt = 전하 전류.
        emitter_base_V = state(point, view, 1)
        slope = component.saturation_current_A * ee_igbt_exponential(emitter_base_V / component.thermal_V) /
            component.thermal_V
        dx[view.states[1]] = internal(point, view, 1) / (component.transit_time_s * slope)
    end
    return nothing
end

# 정적 상태의 컬렉터 전류 (게이트 전류 0, 리드 저항 R_C, R_E 포함: V_GS = V_GE − R_E i). V_CE ≤ 0은 0을
# 돌려준다 (맞춤에만 쓴다). series = (R_C, R_E).
function ee_igbt_static_collector_A(component::EEIGBTCore, gate_emitter_V, collector_emitter_V, series;
        gmin=EE_IGBT_GMIN_S)
    if collector_emitter_V <= 0
        return 0.0
    end
    collector_Ohm, emitter_Ohm = series
    series_Ohm = collector_Ohm + emitter_Ohm
    function inner_collector_A(inner_V, gate_V)
        if inner_V <= 0
            return 0.0
        end
        # 베이스 KCL: I_cc/BF + I_ec = I_D(V_DS = inner − V_EB)를 V_EB에 대해 이분법으로 푼다.
        function base_balance(emitter_base_V)
            _, base_A, _ = ee_igbt_pnp_A(component, emitter_base_V, inner_V - emitter_base_V)
            return base_A - ee_igbt_channel_A(component.gain_A_V2, component.threshold_V, gate_V,
                inner_V - emitter_base_V; gmin)
        end
        emitter_base_V = ee_igbt_increasing_root(base_balance, -1.0, min(inner_V, 3.0))
        _, _, emitter_A = ee_igbt_pnp_A(component, emitter_base_V, inner_V - emitter_base_V)
        return emitter_A
    end
    # i = f(V_CE − (R_C + R_E) i)를 i에 대해 이분법으로 푼다.
    balance(current_A) = current_A - inner_collector_A(collector_emitter_V - series_Ohm * current_A,
        gate_emitter_V - emitter_Ohm * current_A)
    return ee_igbt_increasing_root(balance, 0.0, collector_emitter_V / series_Ohm)
end

# 증가 함수 f의 근을 [low, high]에서 찾는다 (Illinois 할선법, 구간은 늘 근을 감싼다). 끝에서 이미 부호가 같으면
# 가까운 끝을 돌려준다. 맞춤이 이 풀이를 네 겹으로 부르므로 이분법 (60번)보다 훨씬 적게 (약 10번) 부른다.
function ee_igbt_increasing_root(f, low, high)
    f_low = f(low)
    if f_low >= 0
        return low
    end
    f_high = f(high)
    if f_high <= 0
        return high
    end
    return ee_igbt_illinois(f, low, high, f_low, f_high)
end

function ee_igbt_illinois(f, low, high, f_low, f_high)
    side = 0
    for _ in 1:200
        middle = (low * f_high - high * f_low) / (f_high - f_low)
        if middle <= low || middle >= high || isnan(middle)
            middle = (low + high) / 2
            if middle <= low || middle >= high
                return middle
            end
        end
        f_middle = f(middle)
        if f_middle == 0
            return middle
        elseif (f_middle > 0) == (f_high > 0)
            high, f_high = middle, f_middle
            if side == -1
                f_low /= 2
            end
            side = -1
        else
            low, f_low = middle, f_middle
            if side == 1
                f_high /= 2
            end
            side = 1
        end
        if high - low <= 4 * eps(max(abs(low), abs(high)))
            break
        end
    end
    return (low + high) / 2
end

function ee_igbt_bisect(f, low, high)
    f_low = f(low)
    f_high = f(high)
    if f_low * f_high > 0
        throw(ArgumentError("IGBT parameter fit has no solution in [$low, $high]"))
    elseif f_low == 0
        return low
    elseif f_high == 0
        return high
    end
    # Inf 끝 값 (전류가 모자람)은 할선이 아니라 이분법으로 줄인다.
    if !isfinite(f_low) || !isfinite(f_high)
        for _ in 1:200
            middle = (low + high) / 2
            f_middle = f(middle)
            if isfinite(f_middle)
                return ee_igbt_bisect(f, (f_middle > 0) == (f_low > 0) ? middle : low,
                    (f_middle > 0) == (f_low > 0) ? high : middle)
            elseif (f_middle > 0) == (f_low > 0)
                low, f_low = middle, f_middle
            else
                high, f_high = middle, f_middle
            end
        end
    end
    return ee_igbt_illinois(f, low, high, f_low, f_high)
end

ee_igbt_core(saturation_A, gain, threshold_V, beta, early_V, thermal_V) =
    EEIGBTCore(saturation_A, gain, threshold_V, beta, early_V, thermal_V, 0.0)

# I_S: 게이트 0 V, V_CE = V_ces에서 i_C = I_ces (MOSFET GMIN을 빼고 푼다, Simscape와 같음).
function ee_igbt_fit_saturation_A(Ices_A, Vces_V, threshold_V, beta, early_V, thermal_V, series_Ohm)
    guess_A = Ices_A / ((beta + 1) * (1 + Vces_V / early_V) + 1)
    return ee_igbt_bisect(guess_A / 10, guess_A * 10) do saturation_A
        core = ee_igbt_core(saturation_A, 1.0, threshold_V, beta, early_V, thermal_V)
        log(ee_igbt_static_collector_A(core, 0.0, Vces_V, series_Ohm; gmin=0.0) / Ices_A)
    end
end

# 게이트 V_ge, 전류 I에서 V_CE를 푼다. 1 kV에서도 전류가 모자라면 Inf다 (K 맞춤의 이분법 끝 값).
function ee_igbt_saturation_V(core::EEIGBTCore, gate_V, current_A, series_Ohm)
    if ee_igbt_static_collector_A(core, gate_V, 1e3, series_Ohm; gmin=0.0) < current_A
        return Inf
    end
    return ee_igbt_bisect(1e-3, 1e3) do collector_V
        ee_igbt_static_collector_A(core, gate_V, collector_V, series_Ohm; gmin=0.0) - current_A
    end
end

# K: V_GE = V_ge,sat, i_C = I_ce,sat에서 V_CE = V_ce,sat (R_C, R_E 강하 포함).
function ee_igbt_fit_gain(saturation_A, threshold_V, beta, early_V, thermal_V, series_Ohm, Vce_sat_V, Ice_sat_A,
        Vge_sat_V)
    return exp(ee_igbt_bisect(log(1e-4), log(1e4)) do log_gain
        core = ee_igbt_core(saturation_A, exp(log_gain), threshold_V, beta, early_V, thermal_V)
        Vce_sat_V - ee_igbt_saturation_V(core, Vge_sat_V, Ice_sat_A, series_Ohm)
    end)
end

# 정격점의 PNP 이미터–베이스 전압을 [0, V_CE − (R_C + R_E) I_C]에서 찾는다.
# 합성 저항 부하의 N-채널 IGBT 81가지에서 관찰한 호환 방법이다.
# 원래의 정밀 맞춤이나 시간 적분 오차 설정은 바꾸지 않는다.
function ee_igbt_rating_gain(saturation_A, threshold_V, beta, early_V, thermal_V, series_Ohm,
        Vce_sat_V, Ice_sat_A, Vge_sat_V)
    collector_Ohm, emitter_Ohm = series_Ohm
    inner_V = Vce_sat_V - (collector_Ohm + emitter_Ohm) * Ice_sat_A
    overdrive_V = Vge_sat_V - emitter_Ohm * Ice_sat_A - threshold_V
    if inner_V <= 0 || overdrive_V <= 0
        throw(ArgumentError("리드 저항의 전압을 뺀 정격 전압과 게이트 초과 전압이 양수여야 합니다."))
    end
    core = ee_igbt_core(saturation_A, 1.0, threshold_V, beta, early_V, thermal_V)
    low_V = 0.0
    high_V = inner_V
    for i in 1:64
        emitter_base_V = low_V + (high_V - low_V) / 2
        drain_V = inner_V - emitter_base_V
        _, base_A, collector_A = ee_igbt_pnp_A(core, emitter_base_V, drain_V)
        deviation_A = collector_A - Ice_sat_A
        if abs(deviation_A) <= 2e-4 * Ice_sat_A
            # MOSFET과 PNP의 베이스 전류가 같다. i_D = K V (V_ov − V/2)에서 K를 푼다.
            channel_V = min(overdrive_V, drain_V)
            if base_A <= 0 || channel_V <= 0
                break
            end
            return base_A / (channel_V * (overdrive_V - channel_V / 2))
        end
        if deviation_A > 0
            high_V = emitter_base_V
        else
            low_V = emitter_base_V
        end
    end
    throw(ArgumentError("지정한 정격점에서 IGBT의 양의 이득을 구할 수 없습니다."))
end

"""
    EEIGBTTable(gate_V, collector_V, current_A, transit_time_s)

N-Channel IGBT 표 방식의 안쪽 부품이다. 포트 (G, C, E). i_C = 표(V_GE, V_CE)의 2차원 직선 보간 (PC 측정 2절):
- V_GE가 표의 가장 낮은 값 아래이면 끝 값 (0 A), 위이면 직선 연장.
- V_CE는 양쪽 모두 끝 구간 직선 연장. Simscape 2차원 표는 V_CE 끝 너머에서 다른 규칙을 쓴다 (찾지 못함, 보고서).
  3차원 표 (온도)는 끝 구간 직선 연장과 맞다.
- `transit_time_s` TT > 0이면 TT di/dt = 표(V_GE, V_CE) − i (상태 i).
"""
struct EEIGBTTable <: Component
    gate_V::Vector{Float64}
    collector_V::Vector{Float64}
    current_A::Matrix{Float64}
    transit_time_s::Float64
end

port_domains(::EEIGBTTable) = (Electrical, Electrical, Electrical)
component_states(component::EEIGBTTable) = component.transit_time_s > 0 ? 1 : 0
initial_states(component::EEIGBTTable) = component.transit_time_s > 0 ? [0.0] : Float64[]
is_linear(::EEIGBTTable) = false

# 구간 번호와 비율 (끝 구간 직선 연장). clamp_low가 참이면 첫 점 아래는 첫 점 값이다.
function ee_igbt_table_segment(axis, value, clamp_low)
    if clamp_low && value <= axis[1]
        return 1, 0.0, true
    end
    k = clamp(searchsortedlast(axis, value), 1, length(axis) - 1)
    return k, (value - axis[k]) / (axis[k + 1] - axis[k]), false
end

# 표 값과 (∂i/∂V_GE, ∂i/∂V_CE).
function ee_igbt_table_current(component::EEIGBTTable, gate_emitter_V, collector_emitter_V)
    i, a, clamped = ee_igbt_table_segment(component.gate_V, gate_emitter_V, true)
    j, b, _ = ee_igbt_table_segment(component.collector_V, collector_emitter_V, false)
    table = component.current_A
    low = (1 - b) * table[i, j] + b * table[i, j + 1]
    high = (1 - b) * table[i + 1, j] + b * table[i + 1, j + 1]
    gate_width_V = component.gate_V[i + 1] - component.gate_V[i]
    collector_width_V = component.collector_V[j + 1] - component.collector_V[j]
    value = (1 - a) * low + a * high
    d_gate = clamped ? 0.0 : (high - low) / gate_width_V
    d_collector = ((1 - a) * (table[i, j + 1] - table[i, j]) + a * (table[i + 1, j + 1] - table[i + 1, j])) /
        collector_width_V
    return value, d_gate, d_collector
end

@inline function evaluate!(residual, jacobian, component::EEIGBTTable, view, point, mode)
    if component.transit_time_s > 0
        current_A = state(point, view, 1)
        add_flow!(residual, view, 2, current_A)
        add_flow!(residual, view, 3, -current_A)
        return nothing
    end
    gate_emitter_V = across(point, view, 1) - across(point, view, 3)
    collector_emitter_V = across(point, view, 2) - across(point, view, 3)
    current_A, d_gate, d_collector = ee_igbt_table_current(component, gate_emitter_V, collector_emitter_V)
    add_flow!(residual, view, 2, current_A)
    add_flow!(residual, view, 3, -current_A)
    gate = port_node(view, 1)
    collector = port_node(view, 2)
    emitter = port_node(view, 3)
    for (row, sign) in ((collector, 1.0), (emitter, -1.0))
        add_jacobian!(jacobian, row, gate, sign * d_gate)
        add_jacobian!(jacobian, row, collector, sign * d_collector)
        add_jacobian!(jacobian, row, emitter, -sign * (d_gate + d_collector))
    end
    return nothing
end

@inline function state_derivatives!(dx, component::EEIGBTTable, view, point, mode)
    if component.transit_time_s > 0
        gate_emitter_V = across(point, view, 1) - across(point, view, 3)
        collector_emitter_V = across(point, view, 2) - across(point, view, 3)
        target_A = ee_igbt_table_current(component, gate_emitter_V, collector_emitter_V)[1]
        dx[view.states[1]] = (target_A - state(point, view, 1)) / component.transit_time_s
    end
    return nothing
end

# 3차원 표 (V_GE × V_CE × T)를 소자 온도에서 직선 보간해 2차원 표로 만든다 (끝 구간 직선 연장).
function ee_igbt_table_at_temperature(current_A, temperatures_K, temperature_K)
    if ndims(current_A) == 2
        return Matrix{Float64}(current_A)
    end
    k, fraction, _ = ee_igbt_table_segment(temperatures_K, temperature_K, false)
    return (1 - fraction) .* current_A[:, :, k] .+ fraction .* current_A[:, :, k + 1]
end

# 케이스 파일의 중첩 목록 (행마다 V_GE, 그 안 V_CE, 그 안 온도)을 배열로 바꾼다.
function ee_igbt_table_array(values)
    if eltype(values) <: Real
        return Array{Float64}(values)
    elseif all(value -> value isa Real, values)
        return Float64[value for value in values]
    end
    rows = [ee_igbt_table_array(row) for row in values]
    if isempty(rows) || any(size(row) != size(first(rows)) for row in rows)
        throw(ArgumentError("table_current_A rows must have equal sizes"))
    end
    return permutedims(stack(rows), (ndims(first(rows)) + 1, 1:ndims(first(rows))...))
end

function ee_igbt_axis(values, name)
    axis = Float64.(collect(values))
    if length(axis) < 2 || !all(isfinite, axis) || any(diff(axis) .<= 0)
        throw(ArgumentError("$name must have at least two strictly increasing finite values"))
    end
    return axis
end

"""
    NChannelIGBT(; rating_fit=:precise, Ices_A=2e-3, Vces_V=600, threshold_V=6, Vce_sat_V=2.6, Ice_sat_A=400, Vge_sat_V=10, emission=1,
                 early_voltage_V=200, forward_beta=50, collector_resistance_Ohm=1e-3, emitter_resistance_Ohm=1e-3,
                 gate_resistance_Ohm=1e-3, measurement_temperature_K=298.15, temperature_K=298.15,
                 temperature_dependence=:none, Ices2_A=0.1, Vce_sat2_V=3, second_temperature_K=398.15,
                 bandgap_eV=1.11, saturation_exponent=3, mobility_exponent=-1.5, capacitance_spec=:input,
                 capacitance_series_Ohm=0,
                 Cies_F=26.4e-9, Cres_F=2.7e-9, Coes_F=0, Cge_F=23.7e-9, Cgc_F=2.7e-9, Cce_F=0, transit_time_s=0)

Simscape Electrical N-Channel IGBT의 식 방식이다. 포트 (G, C, E). 회로는 G–R_G–g', C–R_C–c', e'–R_E–E와 `EEIGBTCore`
(MOSFET + PNP), 용량 C_GE (g'–E), C_GC (g'–C), C_CE (C–E, 0이면 없음)다. 용량은 리드 저항 바깥 단자에 붙는다
(Simscape 기록: 게이트가 떠 있을 때 V_GE/V_CE = C_GC/(C_GE + C_GC)가 단자 전압에서 맞는다).

상수 (PC 측정):
- I_S: 게이트 0 V, V_CE = V_ces에서 i_C = I_ces (MOSFET GMIN을 뺀 정적 풀이).
- K: V_GE = V_ge,sat에서 i_C = I_ce,sat일 때 V_CE = V_ce,sat (R_C, R_E 강하 포함).
- `rating_fit=:precise`는 정격 전류와 전압을 정밀하게 만족시키는 기본 방식이다.
  온도 의존성이 없는 식 방식에서 `:simscape`를 지정하면 정격 전류의 상대 차이 2e-4 안에 처음 드는
  이분점으로 K를 정한다. 이 값은 PC의 직류점에서 관찰한 호환 설정이며 시간 적분 허용 오차와 무관하다.
- 온도 (`temperature_dependence`): `:none`은 측정 온도 값. `:ices_vcesat`은 두 번째 온도 T₂에서 I_ces2와 V_ce,sat2를
  지나게 I_S(T₂)와 V_th(T₂)를 맞추고, I_S는 ln I_S가 1/T에 직선, V_th는 T에 직선이다. `:vcesat_eg`는
  I_S(T) = I_S (T/T_m)^XTI exp((E_g/k)(1/T_m − 1/T)), V_th는 T₂에서 V_ce,sat2를 지나는 값 (아래 "다른 점").
  K(T) = K (T/T_m)^BEX는 두 방식 모두 같다.
- 용량: `:input` (C_ies, C_res, C_oes) → C_GE = C_ies − C_res, C_GC = C_res, C_CE = C_oes − C_res (C_oes = 0이면 없음).
  `:terminal`은 C_GE, C_GC, C_CE를 그대로 쓴다.
- `:input_table`에서 `capacitance_series_Ohm` [Ω]을 양수로 지정하면 각 용량에 직렬 저항을 둔다.
  단자 전압 V = v + R i와 용량 전압 v를 구별한다. 기본값 0은 기존 두 상태 방식이다.
- `transit_time_s` TF: PNP 베이스 전하 q = TF I_cc (꼬리 전류).
"""
struct NChannelIGBT <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}
    core::Component
end

composite_port_domains(::NChannelIGBT) = (Electrical, Electrical, Electrical)
composite_parts(component::NChannelIGBT) = component.parts

function NChannelIGBT(; rating_fit=:precise, Ices_A=2e-3, Vces_V=600, threshold_V=6, Vce_sat_V=2.6, Ice_sat_A=400, Vge_sat_V=10,
        emission=1, early_voltage_V=200, forward_beta=50, collector_resistance_Ohm=1e-3, emitter_resistance_Ohm=1e-3,
        gate_resistance_Ohm=1e-3, measurement_temperature_K=298.15, temperature_K=298.15, temperature_dependence=:none,
        Ices2_A=0.1, Vce_sat2_V=3, second_temperature_K=398.15, bandgap_eV=1.11, saturation_exponent=3,
        mobility_exponent=-1.5, capacitance_spec=:input, capacitance_series_Ohm=0, Cies_F=26.4e-9, Cres_F=2.7e-9, Coes_F=0, Cge_F=23.7e-9,
        Cgc_F=2.7e-9, Cce_F=0, cap_collector_V=[0, 600], cap_gate_V=[0], Cies_table_F=[26.4e-9, 26.4e-9],
        Cres_table_F=[2.7e-9, 2.7e-9], Coes_table_F=[0, 0], Cge_table_F=[23.7e-9 23.7e-9], Cgc_table_F=[2.7e-9 2.7e-9],
        Cce_table_F=[0, 0], gate_collector_charge=:linear, oxide_capacitance_F=20e-9, oxide_voltage_V=-5,
        transit_time_s=0, parameterization=:equation, table_gate_V=[0, 5, 10, 15],
        table_collector_V=[0, 1, 2, 4, 8],
        table_current_A=[0 0 0 0 0; 0 5 12 18 20; 0 40 110 160 180; 0 60 190 330 400], table_temperatures_K=Float64[],
        table_transit_time_s=0)
    if rating_fit ∉ (:precise, :simscape)
        throw(ArgumentError("rating_fit에는 :precise 또는 :simscape를 지정하세요."))
    end
    if rating_fit == :simscape && (parameterization != :equation || temperature_dependence != :none)
        throw(ArgumentError("정격점 호환 맞춤은 온도 의존성이 없는 식 방식에서만 지원합니다."))
    end
    capacitance = ee_igbt_capacitance(; capacitance_spec, Cies_F, Cres_F, Coes_F, Cge_F, Cgc_F, Cce_F, cap_collector_V,
        cap_gate_V, Cies_table_F, Cres_table_F, Coes_table_F, Cge_table_F, Cgc_table_F, Cce_table_F,
        gate_collector_charge, oxide_capacitance_F, oxide_voltage_V)
    resistance = ee_nonnegative_parameter(capacitance_series_Ohm, :capacitance_series_Ohm)
    if resistance > 0
        if capacitance_spec != :input_table
            throw(ArgumentError("분기 직렬 저항은 역전달 용량표에서만 지정할 수 있습니다."))
        end
        capacitance = EEIGBTSeriesCapacitors(capacitance, resistance)
    end
    if parameterization == :table
        return ee_igbt_table_device(; table_gate_V, table_collector_V, table_current_A, table_temperatures_K,
            temperature_K, table_transit_time_s, gate_resistance_Ohm, capacitance)
    elseif parameterization != :equation
        throw(ArgumentError("parameterization must be :equation or :table"))
    end
    beta = ee_positive_parameter(forward_beta, :forward_beta)
    early_V = ee_positive_parameter(early_voltage_V, :early_voltage_V)
    emission = ee_positive_parameter(emission, :emission)
    collector_Ohm = ee_positive_parameter(collector_resistance_Ohm, :collector_resistance_Ohm)
    emitter_Ohm = ee_positive_parameter(emitter_resistance_Ohm, :emitter_resistance_Ohm)
    gate_Ohm = ee_positive_parameter(gate_resistance_Ohm, :gate_resistance_Ohm)
    series_Ohm = (collector_Ohm, emitter_Ohm)
    measurement_K = ee_positive_parameter(measurement_temperature_K, :measurement_temperature_K)
    device_K = ee_positive_parameter(temperature_K, :temperature_K)
    threshold_V = finite_electrical_parameter(threshold_V, :threshold_V)
    # 호환 모드의 k/q [V/K]는 합성 회로에서 I_cc와 V_EB로 확인한 값이다.
    thermal_ratio = 1.3806504e-23 / 1.602176487e-19
    measured_thermal_V = emission * ee_igbt_thermal_V(measurement_K)
    if rating_fit == :simscape
        measured_thermal_V = emission * thermal_ratio * measurement_K
    end
    saturation_A = ee_igbt_fit_saturation_A(ee_positive_parameter(Ices_A, :Ices_A), ee_positive_parameter(Vces_V, :Vces_V),
        threshold_V, beta, early_V, measured_thermal_V, series_Ohm)
    fit_gain = rating_fit == :simscape ? ee_igbt_rating_gain : ee_igbt_fit_gain
    gain = fit_gain(saturation_A, threshold_V, beta, early_V, measured_thermal_V, series_Ohm,
        ee_positive_parameter(Vce_sat_V, :Vce_sat_V), ee_positive_parameter(Ice_sat_A, :Ice_sat_A),
        finite_electrical_parameter(Vge_sat_V, :Vge_sat_V))
    device_thermal_V = emission * ee_igbt_thermal_V(device_K)
    if rating_fit == :simscape
        device_thermal_V = emission * thermal_ratio * device_K
    end
    if temperature_dependence == :none
        device_saturation_A = saturation_A
        device_gain = gain
        device_threshold_V = threshold_V
    elseif temperature_dependence == :ices_vcesat || temperature_dependence == :vcesat_eg
        second_K = ee_positive_parameter(second_temperature_K, :second_temperature_K)
        if second_K == measurement_K
            throw(ArgumentError("second_temperature_K must differ from measurement_temperature_K"))
        end
        second_thermal_V = emission * ee_igbt_thermal_V(second_K)
        mobility = finite_electrical_parameter(mobility_exponent, :mobility_exponent)
        device_gain = gain * (device_K / measurement_K)^mobility
        second_gain = gain * (second_K / measurement_K)^mobility
        exponent = finite_electrical_parameter(saturation_exponent, :saturation_exponent)
        if temperature_dependence == :ices_vcesat
            second_saturation_A = ee_igbt_fit_saturation_A(ee_positive_parameter(Ices2_A, :Ices2_A), Vces_V, threshold_V,
                beta, early_V, second_thermal_V, series_Ohm)
            # ln I_S가 1/T에 직선이다.
            fraction = (1 / measurement_K - 1 / device_K) / (1 / measurement_K - 1 / second_K)
            device_saturation_A = saturation_A * (second_saturation_A / saturation_A)^fraction
        else
            boltzmann_eV_K = 1.3806503e-23 / 1.602176e-19
            arrhenius(T) = saturation_A * (T / measurement_K)^exponent *
                exp(bandgap_eV / boltzmann_eV_K * (1 / measurement_K - 1 / T))
            second_saturation_A = arrhenius(second_K)
            device_saturation_A = arrhenius(device_K)
        end
        second_threshold_V = ee_igbt_bisect(threshold_V - 5, threshold_V + 5) do candidate_V
            core = ee_igbt_core(second_saturation_A, second_gain, candidate_V, beta, early_V, second_thermal_V)
            ee_igbt_saturation_V(core, Vge_sat_V, Ice_sat_A, series_Ohm) - ee_positive_parameter(Vce_sat2_V, :Vce_sat2_V)
        end
        device_threshold_V = threshold_V + (second_threshold_V - threshold_V) * (device_K - measurement_K) /
            (second_K - measurement_K)
    else
        throw(ArgumentError("temperature_dependence must be :none, :ices_vcesat or :vcesat_eg"))
    end
    transit = ee_nonnegative_parameter(transit_time_s, :transit_time_s)
    core = EEIGBTCore(device_saturation_A, device_gain, device_threshold_V, beta, early_V, device_thermal_V, transit)
    parts = ee_igbt_parts(core, ("collector", "base", "emitter", "gate"), gate_Ohm, collector_Ohm, emitter_Ohm,
        capacitance)
    return NChannelIGBT(parts, core)
end

"""
    EEIGBTCapacitors(collector_V, gate_V, gate_emitter_F, gate_collector_F, collector_emitter_F, oxide, oxide_F, oxide_V)

N-Channel IGBT의 세 용량 (G-E, G-C, C-E)이다. 포트 (G, C, E). 용량은 전압에 따라 변하고 i = C(v) dv/dt다 (PC 측정 1절).
- `gate_emitter_F`, `gate_collector_F`: 행 V_GE (`gate_V`), 열 V_CE (`collector_V`) 표. 단자 용량을 직접 주는 모드에서 이 두 전압을 쓴다.
- 입력·역전달·출력 용량표 모드에서는 C_GE와 C_CE를 V_CE에서, C_GC를 V_CG = V_CE − V_GE에서 보간한다.
- `collector_emitter_F`: V_CE 표. 표는 직선 보간이고 밖에서는 끝 값이다. 축 길이 1은 상수다.
- `oxide`가 참이면 V_CG = e_C − e_G < `oxide_V`일 때 C_GC = `oxide_F` (계단, 비선형 산화막 전하).

상태 x₁ = v_GE, x₂ = v_CE, 내부 변수는 w = ẋ / 10⁶ (V/μs)이다. G, C로 들어가는 전류는
i_G = 10⁶[(C_GE + C_GC) w₁ − C_GC w₂], i_C = 10⁶[−C_GC w₁ + (C_GC + C_CE) w₂] (행렬식 C_GE C_GC + C_GE C_CE + C_GC C_CE > 0).
내부 변수를 전류로 두면 ∂ẋ/∂z가 용량 (상태)에 따라 바뀐다. 공통 숨은 제약 풀이는 이 값을 모드 준비 때 한 번만 구해서,
용량이 몇 배 바뀌면 Newton이 발산한다 (V_CE 사인 사례). V/μs로 두면 ∂ẋ/∂z = 10⁶ I로 일정하다.
"""
struct EEIGBTCapacitors <: Component
    collector_V::Vector{Float64}
    gate_V::Vector{Float64}
    gate_emitter_F::Matrix{Float64}
    gate_collector_F::Matrix{Float64}
    collector_emitter_F::Vector{Float64}
    oxide::Bool
    oxide_F::Float64
    oxide_V::Float64
    reverse_transfer_table::Bool
end

# 기존 단자별 용량 표를 직접 지정하는 생성자다.
function EEIGBTCapacitors(collector_V, gate_V, gate_emitter_F, gate_collector_F, collector_emitter_F, oxide, oxide_F, oxide_V)
    return EEIGBTCapacitors(collector_V, gate_V, gate_emitter_F, gate_collector_F, collector_emitter_F, oxide, oxide_F, oxide_V, false)
end

port_domains(::EEIGBTCapacitors) = (Electrical, Electrical, Electrical)
component_states(::EEIGBTCapacitors) = 2
component_internals(::EEIGBTCapacitors) = 2
initial_states(::EEIGBTCapacitors) = [0.0, 0.0]
is_linear(::EEIGBTCapacitors) = false

# 끝 값을 쓰는 직선 보간 구간과 비율. 축 길이 1이면 (1, 0).
function ee_igbt_clamped_segment(axis, value)
    if length(axis) == 1 || value <= axis[1]
        return 1, 0.0
    elseif value >= axis[end]
        return length(axis) - 1, 1.0
    end
    k = searchsortedlast(axis, value)
    return k, (value - axis[k]) / (axis[k + 1] - axis[k])
end

function ee_igbt_clamped_lookup(table::AbstractMatrix, gate_V, collector_V, gate_emitter_V, collector_emitter_V)
    i, a = ee_igbt_clamped_segment(gate_V, gate_emitter_V)
    j, b = ee_igbt_clamped_segment(collector_V, collector_emitter_V)
    i1 = min(i + 1, size(table, 1))
    j1 = min(j + 1, size(table, 2))
    return (1 - a) * ((1 - b) * table[i, j] + b * table[i, j1]) + a * ((1 - b) * table[i1, j] + b * table[i1, j1])
end

function ee_igbt_capacitances(component::EEIGBTCapacitors, gate_emitter_V, collector_emitter_V)
    gate_emitter_F = ee_igbt_clamped_lookup(component.gate_emitter_F, component.gate_V, component.collector_V,
        gate_emitter_V, collector_emitter_V)
    # 역전달 용량은 컬렉터와 게이트 사이의 전압을 따라간다.
    reverse_V = collector_emitter_V
    if component.reverse_transfer_table
        reverse_V -= gate_emitter_V
    end
    gate_collector_F = ee_igbt_clamped_lookup(component.gate_collector_F, component.gate_V, component.collector_V,
        gate_emitter_V, reverse_V)
    if component.oxide && collector_emitter_V - gate_emitter_V < component.oxide_V
        gate_collector_F = component.oxide_F
    end
    collector_emitter_F = ee_igbt_clamped_lookup(reshape(component.collector_emitter_F, 1, :), [0.0],
        component.collector_V, 0.0, collector_emitter_V)
    return gate_emitter_F, gate_collector_F, collector_emitter_F
end

# 전압 변화율을 V/μs 단위로 저장하면 작은 전류의 반올림이 큰 전압 보정처럼 보이지 않는다.
const EE_IGBT_RATE_SCALE = 1.0e6

@inline function evaluate!(residual, jacobian, component::EEIGBTCapacitors, view, point, mode)
    gate_emitter_F, gate_collector_F, collector_emitter_F =
        ee_igbt_capacitances(component, state(point, view, 1), state(point, view, 2))
    gate_rate = EE_IGBT_RATE_SCALE * internal(point, view, 1)
    collector_rate = EE_IGBT_RATE_SCALE * internal(point, view, 2)
    gate_A = (gate_emitter_F + gate_collector_F) * gate_rate - gate_collector_F * collector_rate
    collector_A = -gate_collector_F * gate_rate + (gate_collector_F + collector_emitter_F) * collector_rate
    add_flow!(residual, view, 1, gate_A)
    add_flow!(residual, view, 2, collector_A)
    add_flow!(residual, view, 3, -gate_A - collector_A)
    stamp_internal_flow!(jacobian, view, 1, 3, 1, EE_IGBT_RATE_SCALE * (gate_emitter_F + gate_collector_F))
    stamp_internal_flow!(jacobian, view, 1, 3, 2, -EE_IGBT_RATE_SCALE * gate_collector_F)
    stamp_internal_flow!(jacobian, view, 2, 3, 1, -EE_IGBT_RATE_SCALE * gate_collector_F)
    stamp_internal_flow!(jacobian, view, 2, 3, 2, EE_IGBT_RATE_SCALE * (gate_collector_F + collector_emitter_F))
    add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 3) - state(point, view, 1))
    stamp_across_difference!(jacobian, view, 1, 1, 3)
    add_equation!(residual, view, 2, across(point, view, 2) - across(point, view, 3) - state(point, view, 2))
    stamp_across_difference!(jacobian, view, 2, 2, 3)
    return nothing
end

@inline function state_derivatives!(dx, component::EEIGBTCapacitors, view, point, mode)
    dx[view.states[1]] = EE_IGBT_RATE_SCALE * internal(point, view, 1)
    dx[view.states[2]] = EE_IGBT_RATE_SCALE * internal(point, view, 2)
    return nothing
end

function ee_igbt_capacitance_table(values, rows, columns, name)
    table = ee_igbt_table_array(values)
    if ndims(table) == 1
        table = reshape(table, 1, :)
    end
    if size(table) != (rows, columns) || !all(isfinite, table) || any(table .< 0)
        throw(ArgumentError("$name must be nonnegative with size ($rows, $columns)"))
    end
    return Matrix{Float64}(table)
end

# 용량 방식: 고정 둘 (C_GE, C_GC)은 튜플, 나머지는 `EEIGBTCapacitors`.
function ee_igbt_capacitance(; capacitance_spec, Cies_F, Cres_F, Coes_F, Cge_F, Cgc_F, Cce_F, cap_collector_V,
        cap_gate_V, Cies_table_F, Cres_table_F, Coes_table_F, Cge_table_F, Cgc_table_F, Cce_table_F,
        gate_collector_charge, oxide_capacitance_F, oxide_voltage_V)
    if gate_collector_charge ∉ (:linear, :nonlinear)
        throw(ArgumentError("gate_collector_charge must be :linear or :nonlinear"))
    end
    oxide = gate_collector_charge == :nonlinear
    if capacitance_spec in (:input, :terminal)
        if capacitance_spec == :input
            gate_emitter_F = ee_positive_parameter(Cies_F, :Cies_F) - ee_positive_parameter(Cres_F, :Cres_F)
            gate_collector_F = Cres_F
            output_F = ee_nonnegative_parameter(Coes_F, :Coes_F)
            collector_emitter_F = output_F > 0 ? output_F - Cres_F : 0.0
        else
            gate_emitter_F = ee_positive_parameter(Cge_F, :Cge_F)
            gate_collector_F = ee_positive_parameter(Cgc_F, :Cgc_F)
            collector_emitter_F = ee_nonnegative_parameter(Cce_F, :Cce_F)
        end
        if gate_emitter_F <= 0 || collector_emitter_F < 0
            throw(ArgumentError("capacitances must give C_GE > 0 and C_CE ≥ 0"))
        end
        if collector_emitter_F == 0 && !oxide
            return (gate_emitter_F, gate_collector_F)
        end
        collector_V = [0.0]
        gate_V = [0.0]
        gate_emitter = fill(gate_emitter_F, 1, 1)
        gate_collector = fill(gate_collector_F, 1, 1)
        collector_emitter = [collector_emitter_F]
    elseif capacitance_spec == :input_table
        collector_V = ee_igbt_axis(cap_collector_V, :cap_collector_V)
        n = length(collector_V)
        input_F = vec(ee_igbt_capacitance_table(Cies_table_F, 1, n, :Cies_table_F))
        reverse_F = vec(ee_igbt_capacitance_table(Cres_table_F, 1, n, :Cres_table_F))
        output_F = vec(ee_igbt_capacitance_table(Coes_table_F, 1, n, :Coes_table_F))
        gate_V = [0.0]
        gate_emitter = reshape(input_F .- reverse_F, 1, n)
        gate_collector = reshape(reverse_F, 1, n)
        collector_emitter = all(iszero, output_F) ? zeros(n) : output_F .- reverse_F
    elseif capacitance_spec == :terminal_table
        collector_V = ee_igbt_axis(cap_collector_V, :cap_collector_V)
        gate_V = length(cap_gate_V) == 1 ? Float64.(collect(cap_gate_V)) : ee_igbt_axis(cap_gate_V, :cap_gate_V)
        gate_emitter = ee_igbt_capacitance_table(Cge_table_F, length(gate_V), length(collector_V), :Cge_table_F)
        gate_collector = ee_igbt_capacitance_table(Cgc_table_F, length(gate_V), length(collector_V), :Cgc_table_F)
        collector_emitter = vec(ee_igbt_capacitance_table(Cce_table_F, 1, length(collector_V), :Cce_table_F))
    else
        throw(ArgumentError("capacitance_spec must be :input, :terminal, :input_table or :terminal_table"))
    end
    if any(gate_emitter .<= 0) || any(gate_collector .<= 0) || any(collector_emitter .< 0)
        throw(ArgumentError("capacitances must give C_GE > 0, C_GC > 0 and C_CE ≥ 0"))
    end
    return EEIGBTCapacitors(collector_V, gate_V, gate_emitter, gate_collector, collector_emitter, oxide,
        oxide ? ee_positive_parameter(oxide_capacitance_F, :oxide_capacitance_F) : 0.0, Float64(oxide_voltage_V),
        capacitance_spec == :input_table)
end

# 합성 부품의 부품 목록: 리드 저항, 안쪽 부품, 용량 (용량은 바깥 단자 쪽, `NChannelIGBT`).
# 고정 용량 둘 (C_CE 없음, C_GC 선형)은 `Capacitor` 둘이다. 나머지는 상태 둘인 `EEIGBTCapacitors` 하나다
# (고정 용량 셋은 고리라서 `Capacitor` 셋으로 둘 수 없다).
function ee_igbt_parts(core, core_ports, gate_Ohm, collector_Ohm, emitter_Ohm, capacitance)
    parts = Tuple{String, Component, Tuple}[("gate_resistor", Resistor(; resistance_Ohm=gate_Ohm), (1, "gate"))]
    if collector_Ohm > 0
        push!(parts, ("collector_resistor", Resistor(; resistance_Ohm=collector_Ohm), (2, "collector")))
        push!(parts, ("emitter_resistor", Resistor(; resistance_Ohm=emitter_Ohm), ("emitter", 3)))
    end
    push!(parts, ("core", core, core_ports))
    if capacitance isa EEIGBTCapacitors || capacitance isa EEIGBTSeriesCapacitors
        push!(parts, ("capacitors", capacitance, ("gate", 2, 3)))
    else
        gate_emitter_F, gate_collector_F = capacitance
        push!(parts, ("gate_emitter", Capacitor(; capacitance_F=gate_emitter_F, series_resistance_Ohm=0), ("gate", 3)))
        push!(parts, ("gate_collector", Capacitor(; capacitance_F=gate_collector_F, series_resistance_Ohm=0),
            ("gate", 2)))
    end
    return parts
end

# 표 방식 (PC 측정 2절): 리드 저항 R_C, R_E가 없다 (기록의 단자 전압으로 표가 정확히 맞음). 용량은 식 방식과 같다.
function ee_igbt_table_device(; table_gate_V, table_collector_V, table_current_A, table_temperatures_K, temperature_K,
        table_transit_time_s, gate_resistance_Ohm, capacitance)
    gate_V = ee_igbt_axis(table_gate_V, :table_gate_V)
    collector_V = ee_igbt_axis(table_collector_V, :table_collector_V)
    values = ee_igbt_table_array(table_current_A)
    if ndims(values) == 3
        temperatures_K = ee_igbt_axis(table_temperatures_K, :table_temperatures_K)
        expected = (length(gate_V), length(collector_V), length(temperatures_K))
    else
        temperatures_K = Float64[]
        expected = (length(gate_V), length(collector_V))
    end
    if size(values) != expected || !all(isfinite, values)
        throw(ArgumentError("table_current_A must be finite with size $expected"))
    end
    table = ee_igbt_table_at_temperature(values, temperatures_K, ee_positive_parameter(temperature_K, :temperature_K))
    core = EEIGBTTable(gate_V, collector_V, table, ee_nonnegative_parameter(table_transit_time_s, :table_transit_time_s))
    parts = ee_igbt_parts(core, ("gate", 2, 3), ee_positive_parameter(gate_resistance_Ohm, :gate_resistance_Ohm), 0.0, 0.0,
        capacitance)
    return NChannelIGBT(parts, core)
end
