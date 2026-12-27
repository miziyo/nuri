# 작업 320a: Simscape Battery의 Battery Equivalent Circuit (batt_lib Cells).
#
# 식 출처: PC의 batt_lib 원본 (.ssc)을 원격 세션이 제 말로 옮긴 수학 명세 (원본 코드는 저장소에 넣지 않는다).
# 노화 (cycling, calendar), 고장, 높이 분포 열 모델은 아직 없다.

const BATTERY_THERMAL_MODELS = (:constant_temperature, :temperature_independent, :lumped)
const BATTERY_CURRENT_DEPENDENCES = (:disabled, :directional, :current)
# 온도·전류 축이 없는 표에 쓰는 가짜 축 (같은 값을 두 번 복제하면 1차원 보간과 같다).
const BATTERY_DUMMY_TEMPERATURES_K = [298.15, 358.15]
const BATTERY_DUMMY_CURRENTS_A = [-1.0, 1.0]

"""
    BatteryTable

SOC × T × I 3차원 표와 그 축이다. 축이 없는 방향은 두 점짜리 가짜 축에 같은 값을 복제한다.
"""
struct BatteryTable
    soc_points::Vector{Float64}
    temperature_points::Vector{Float64}
    current_points::Vector{Float64}
    values::Array{Float64, 3}
    floor::Float64
end

"""
    battery_axis_weight(points, x, extrapolation)

선형 보간 구간 k와 무게 w (값 = (1 − w) y_k + w y_{k+1})를 돌려준다. `:nearest`면 w를 [0, 1]로 자르고,
`:linear`면 끝 구간 직선을 잇는다.
"""
function battery_axis_weight(points, x, extrapolation)
    count = length(points)
    segment = clamp(searchsortedlast(points, x), 1, count - 1)
    weight = (x - points[segment]) / (points[segment + 1] - points[segment])
    if extrapolation == :nearest
        weight = clamp(weight, 0.0, 1.0)
    end
    return segment, weight
end

"""
    battery_lookup(table, soc, temperature_K, current_A, extrapolation)

3차원 다중 선형 보간 값을 돌려준다. 값의 바닥은 (표 최솟값 × 1e−5)다 (명세의 max(1e−5 min, 값)).
"""
function battery_lookup(table::BatteryTable, soc, temperature_K, current_A, extrapolation)
    soc_segment, soc_weight = battery_axis_weight(table.soc_points, soc, extrapolation)
    temperature_segment, temperature_weight = battery_axis_weight(table.temperature_points, temperature_K, extrapolation)
    current_segment, current_weight = battery_axis_weight(table.current_points, current_A, extrapolation)
    value = 0.0
    for a in 0:1
        soc_factor = a == 0 ? 1 - soc_weight : soc_weight
        for b in 0:1
            temperature_factor = b == 0 ? 1 - temperature_weight : temperature_weight
            for c in 0:1
                current_factor = c == 0 ? 1 - current_weight : current_weight
                corner = table.values[soc_segment + a, temperature_segment + b, current_segment + c]
                value += soc_factor * temperature_factor * current_factor * corner
            end
        end
    end
    return max(table.floor, value)
end

# 엄격히 증가하는 축을 검사해 Float64 벡터로 돌려준다.
function battery_axis(points, name)
    values = [finite_electrical_parameter(point, name) for point in points]
    if length(values) < 2
        throw(ArgumentError("$name needs at least two points"))
    end
    for k in 2:length(values)
        if values[k] <= values[k - 1]
            throw(ArgumentError("$name must be strictly increasing"))
        end
    end
    return values
end

# 숫자 벡터, 행렬 (TOML의 행 벡터 목록 포함), 3차원 배열을 Float64 배열로 바꾼다.
function battery_array(table)
    if table isa AbstractArray && all(value -> value isa Real, table)
        return Float64.(table)
    end
    if table isa AbstractVector && all(row -> row isa AbstractVector && all(value -> value isa Real, row), table)
        return permutedims(reduce(hcat, [Float64.(row) for row in table]))
    end
    if table isa AbstractVector
        # 3차원: 바깥 목록이 SOC, 안쪽이 T × I 행렬.
        slices = [battery_array(slice) for slice in table]
        result = zeros(length(slices), size(slices[1], 1), size(slices[1], 2))
        for k in eachindex(slices)
            result[k, :, :] = slices[k]
        end
        return result
    end
    throw(ArgumentError("table must be a vector, matrix or 3-D array"))
end

"""
    battery_table(values, soc_points, temperature_points, current_points, name; positive=true)

`values` 차원은 SOC (벡터), SOC × T 또는 SOC × I (행렬), SOC × T × I다. `temperature_points`나
`current_points`가 `nothing`이면 그 축이 없다.
"""
function battery_table(values, soc_points, temperature_points, current_points, name; positive=true)
    data = battery_array(values)
    temperature_axis = temperature_points === nothing ? BATTERY_DUMMY_TEMPERATURES_K : temperature_points
    current_axis = current_points === nothing ? BATTERY_DUMMY_CURRENTS_A : current_points
    soc_count = length(soc_points)
    expected = (soc_count, length(temperature_axis), length(current_axis))
    if ndims(data) == 1
        if length(data) != soc_count
            throw(ArgumentError("$name needs one value per SOC point"))
        end
        cube = repeat(reshape(data, soc_count, 1, 1), 1, expected[2], expected[3])
    elseif ndims(data) == 2
        if temperature_points !== nothing && current_points !== nothing
            throw(ArgumentError("$name must be (SOC) x (temperature) x (current) when both axes are used"))
        end
        if temperature_points !== nothing
            if size(data) != (soc_count, expected[2])
                throw(ArgumentError("$name must be (SOC points) x (temperature points)"))
            end
            cube = repeat(reshape(data, soc_count, expected[2], 1), 1, 1, expected[3])
        elseif current_points !== nothing
            if size(data) != (soc_count, expected[3])
                throw(ArgumentError("$name must be (SOC points) x (current points)"))
            end
            cube = repeat(reshape(data, soc_count, 1, expected[3]), 1, expected[2], 1)
        else
            throw(ArgumentError("$name must be a vector over SOC"))
        end
    else
        if size(data) != expected
            throw(ArgumentError("$name must be (SOC) x (temperature) x (current)"))
        end
        cube = data
    end
    for value in cube
        if !isfinite(value)
            throw(ArgumentError("$name values must be finite"))
        end
        if positive && value <= 0
            throw(ArgumentError("$name values must be positive"))
        end
    end
    floor = positive ? 1e-5 * minimum(cube) : -Inf
    return BatteryTable(soc_points, temperature_axis, current_axis, cube, floor)
end

# 기본 2차원 표 (SOC 7점 × T = 278, 293, 313 K).
const BATTERY_DEFAULT_OCV_THERMAL_V = [3.49 3.50 3.51; 3.55 3.57 3.56; 3.62 3.63 3.64; 3.71 3.71 3.72;
    3.91 3.93 3.94; 4.07 4.08 4.08; 4.19 4.19 4.19]
const BATTERY_DEFAULT_R0_THERMAL_OHM = [0.0117 0.0085 0.0090; 0.0110 0.0085 0.0090; 0.0114 0.0087 0.0092;
    0.0107 0.0082 0.0088; 0.0107 0.0083 0.0091; 0.0113 0.0085 0.0089; 0.0116 0.0085 0.0089]
const BATTERY_DEFAULT_R1_THERMAL_OHM = [0.0109 0.0029 0.0013; 0.0069 0.0024 0.0012; 0.0047 0.0026 0.0013;
    0.0034 0.0016 0.0010; 0.0033 0.0023 0.0014; 0.0033 0.0018 0.0011; 0.0028 0.0017 0.0011]
const BATTERY_DEFAULT_TAU1_THERMAL_S = [20.0 36 39; 31 45 39; 109 105 61; 36 29 26; 59 77 67; 40 33 29; 25 39 33]
const BATTERY_DEFAULT_OCV_V = [3.5057, 3.5660, 3.6337, 3.7127, 3.9259, 4.0777, 4.1928]
const BATTERY_DEFAULT_R0_OHM = [0.0085, 0.0085, 0.0087, 0.0082, 0.0083, 0.0085, 0.0085]
const BATTERY_DEFAULT_R1_OHM = [0.0029, 0.0024, 0.0026, 0.0016, 0.0023, 0.0018, 0.0017]
const BATTERY_DEFAULT_TAU1_S = [36.0, 45, 105, 29, 77, 33, 39]

"""
    BatteryEquivalentCircuit(; thermal_model=:constant_temperature, rc_pairs=0, current_dependence=:disabled,
        self_discharge=false, hysteresis=false, entropic_heat=false, extrapolation=:nearest, expose_measurements=false, ...)

Simscape Battery의 Battery Equivalent Circuit다. 포트 (p, n), `thermal_model=:lumped`면 (p, n, H).
전류 I는 p에서 블록을 지나 n으로 가는 방향이 양 (충전)이고 내부 미지수다. 상태 [q, v₁…v_m, (h), (T)]로

    V = v_p − v_n = OCV + I R₀ + Σ v_k,   OCV = OCV_T(SOC, T) + V_hyst,   SOC = q/C
    dq/dt = I − g_sd OCV,   τ_k dv_k/dt = R_k I − v_k
    V_hyst = h M(SOC, T) + sign(I) V_inst(SOC, T),   dh/dt = r(SOC, T)/C (I − |I| h)
    Q_gen = I² R₀ + Σ v_k²/R_k + g_sd OCV² + I T dU/dT(SOC),   m_th dT/dt = Q_gen + Q_H (`:lumped`)

이다. C = C(T)는 용량 [C], g_sd = 1/R_sd(T) (자가 방전, OCV에 병렬)다. 모든 표는 선형 보간이고, 보외는
`extrapolation` (`:nearest` 끝 값, `:linear`) 하나를 모든 축에 쓴다. 용량·OCV·저항·시정수 표 값의 바닥은
(표 최솟값 × 1e−5)다. 조회 온도는 `:constant_temperature`면 `simulation_temperature_K`, `:temperature_independent`면
온도 축이 없는 1차원 표, `:lumped`면 상태 T다.

`current_dependence`: `:disabled`, `:directional` (I ≥ 0이면 충전 표, 아니면 방전 표; R₀, R_k, τ_k),
`:current` (전류 축 `resistance_current_points`가 더해진 표). 표 키워드는 docs/tasks/320a-battery-equivalent-circuit.md.

`expose_measurements=true`이면 SOC, 표 조회 온도 [K], 전하 [C], 각 RC 전압 [V], 전류 [A],
단자 전압과 개방 전압 [V], 비가역·가역·전체 발열 [W]을 출력한다. 덩어리 열 모델은 이어서
들어오는 열유량 [W]과 내부 열에너지 변화율 [W]도 출력한다. 기본값은 출력 없음이다.
"""
struct BatteryEquivalentCircuit <: Component
    thermal_model::Symbol
    rc_pairs::Int
    current_dependence::Symbol
    hysteresis::Bool
    entropic_heat::Bool
    extrapolation::Symbol
    simulation_temperature_K::Float64
    thermal_mass_J_K::Float64
    capacity_temperature_points::Vector{Float64}
    capacity_C::Vector{Float64}
    capacity_floor_C::Float64
    open_circuit_voltage::BatteryTable
    series_resistance::BatteryTable
    charge_series_resistance::BatteryTable
    discharge_series_resistance::BatteryTable
    rc_resistances::Vector{BatteryTable}
    rc_time_constants::Vector{BatteryTable}
    charge_rc_resistances::Vector{BatteryTable}
    charge_rc_time_constants::Vector{BatteryTable}
    discharge_rc_resistances::Vector{BatteryTable}
    discharge_rc_time_constants::Vector{BatteryTable}
    self_discharge::Bool
    self_discharge_temperature_points::Vector{Float64}
    self_discharge_resistance_Ohm::Vector{Float64}
    hysteresis_max_V::BatteryTable
    hysteresis_instant_V::BatteryTable
    hysteresis_rate::BatteryTable
    entropic_coefficient::BatteryTable
    expose_measurements::Bool
    initial_states::Vector{Float64}
end

# 표 하나를 만든다: 열 모델에 따라 온도 축을 쓰고, current_axis가 있으면 전류 축을 쓴다.
function battery_model_table(values, soc_points, temperature_points, current_points, name; positive=true)
    return battery_table(values, soc_points, temperature_points, current_points, name; positive)
end

# RC 쌍 표 목록 (길이 rc_pairs). 값이 하나만 오면 모든 쌍에 같은 표를 쓴다.
function battery_rc_tables(values, rc_pairs, soc_points, temperature_points, current_points, name)
    tables = BatteryTable[]
    if rc_pairs == 0
        return tables
    end
    list = values isa AbstractVector && length(values) == rc_pairs && all(item -> item isa AbstractArray, values) ?
        values : fill(values, rc_pairs)
    for k in 1:rc_pairs
        push!(tables, battery_model_table(list[k], soc_points, temperature_points, current_points, Symbol(name, k)))
    end
    return tables
end

function BatteryEquivalentCircuit(; thermal_model=:constant_temperature, rc_pairs=0, current_dependence=:disabled,
        self_discharge=false, hysteresis=false, entropic_heat=false, extrapolation=:nearest,
        soc_points=[0, 0.1, 0.25, 0.5, 0.75, 0.9, 1], temperature_points_K=[278, 293, 313],
        resistance_soc_points=nothing, resistance_temperature_points_K=nothing, resistance_current_points_A=[-1, 0, 1],
        capacity_Ah=27, open_circuit_voltage_V=nothing, series_resistance_Ohm=nothing,
        charge_series_resistance_Ohm=nothing, discharge_series_resistance_Ohm=nothing,
        rc_resistances_Ohm=nothing, rc_time_constants_s=nothing, charge_rc_resistances_Ohm=nothing,
        charge_rc_time_constants_s=nothing, discharge_rc_resistances_Ohm=nothing,
        discharge_rc_time_constants_s=nothing, self_discharge_resistance_Ohm=nothing,
        hysteresis_max_V=0, hysteresis_instant_V=0, hysteresis_rate=0.1, entropic_coefficient_V_K=0,
        simulation_temperature_K=298.15, thermal_mass_J_K=100, initial_soc=1, initial_rc_voltages_V=nothing,
        initial_hysteresis=0, initial_temperature_K=298.15, expose_measurements=false)
    if !isa(expose_measurements, Bool)
        throw(ArgumentError("측정 출력 여부는 true 또는 false여야 합니다."))
    end
    if thermal_model ∉ BATTERY_THERMAL_MODELS
        throw(ArgumentError("thermal_model must be one of $(BATTERY_THERMAL_MODELS)"))
    end
    if current_dependence ∉ BATTERY_CURRENT_DEPENDENCES
        throw(ArgumentError("current_dependence must be one of $(BATTERY_CURRENT_DEPENDENCES)"))
    end
    if extrapolation ∉ (:nearest, :linear)
        throw(ArgumentError("extrapolation must be :nearest or :linear"))
    end
    if rc_pairs ∉ (0, 1, 2, 3)
        throw(ArgumentError("rc_pairs must be 0, 1, 2 or 3"))
    end
    thermal = thermal_model != :temperature_independent
    socs = battery_axis(soc_points, :soc_points)
    resistance_socs = resistance_soc_points === nothing ? socs : battery_axis(resistance_soc_points, :resistance_soc_points)
    temperatures = thermal ? battery_axis(temperature_points_K, :temperature_points_K) : nothing
    resistance_temperatures = temperatures
    if thermal && resistance_temperature_points_K !== nothing
        resistance_temperatures = battery_axis(resistance_temperature_points_K, :resistance_temperature_points_K)
    end
    currents = current_dependence == :current ? battery_axis(resistance_current_points_A, :resistance_current_points_A) :
        nothing
    # 기본 표: 온도 표 또는 1차원 표. 전류 축 표는 같은 숫자를 전류 열로 쓴다 (명세).
    default_ocv = thermal ? BATTERY_DEFAULT_OCV_THERMAL_V : BATTERY_DEFAULT_OCV_V
    default_r0 = thermal ? BATTERY_DEFAULT_R0_THERMAL_OHM : BATTERY_DEFAULT_R0_OHM
    default_r1 = thermal ? BATTERY_DEFAULT_R1_THERMAL_OHM : BATTERY_DEFAULT_R1_OHM
    default_tau = thermal ? BATTERY_DEFAULT_TAU1_THERMAL_S : BATTERY_DEFAULT_TAU1_S
    if current_dependence == :current
        default_r0 = thermal ? repeat(BATTERY_DEFAULT_R0_THERMAL_OHM, 1, 1, 3) : BATTERY_DEFAULT_R0_THERMAL_OHM
        default_r1 = thermal ? repeat(BATTERY_DEFAULT_R1_THERMAL_OHM, 1, 1, 3) : BATTERY_DEFAULT_R1_THERMAL_OHM
        default_tau = thermal ? repeat(BATTERY_DEFAULT_TAU1_THERMAL_S, 1, 1, 3) : BATTERY_DEFAULT_TAU1_THERMAL_S
    end
    ocv_values = open_circuit_voltage_V === nothing ? default_ocv : open_circuit_voltage_V
    ocv = battery_model_table(ocv_values, socs, temperatures, nothing, :open_circuit_voltage_V; positive=false)
    for value in ocv.values
        if value < 0
            throw(ArgumentError("open_circuit_voltage_V values must be nonnegative"))
        end
    end
    ocv = BatteryTable(ocv.soc_points, ocv.temperature_points, ocv.current_points, ocv.values, 1e-5 * minimum(ocv.values))
    r0_values = series_resistance_Ohm === nothing ? default_r0 : series_resistance_Ohm
    resistance_table(values, name) = battery_model_table(values, resistance_socs, resistance_temperatures, currents, name)
    series = resistance_table(r0_values, :series_resistance_Ohm)
    charge_series = resistance_table(charge_series_resistance_Ohm === nothing ? r0_values : charge_series_resistance_Ohm,
        :charge_series_resistance_Ohm)
    discharge_series = resistance_table(
        discharge_series_resistance_Ohm === nothing ? r0_values : discharge_series_resistance_Ohm,
        :discharge_series_resistance_Ohm)
    rc_r_values = rc_resistances_Ohm === nothing ? default_r1 : rc_resistances_Ohm
    rc_tau_values = rc_time_constants_s === nothing ? default_tau : rc_time_constants_s
    rc_tables(values, name) = battery_rc_tables(values, rc_pairs, resistance_socs, resistance_temperatures, currents, name)
    rc_r = rc_tables(rc_r_values, :rc_resistances_Ohm)
    rc_tau = rc_tables(rc_tau_values, :rc_time_constants_s)
    charge_rc_r = rc_tables(charge_rc_resistances_Ohm === nothing ? rc_r_values : charge_rc_resistances_Ohm,
        :charge_rc_resistances_Ohm)
    charge_rc_tau = rc_tables(charge_rc_time_constants_s === nothing ? rc_tau_values : charge_rc_time_constants_s,
        :charge_rc_time_constants_s)
    discharge_rc_r = rc_tables(discharge_rc_resistances_Ohm === nothing ? rc_r_values : discharge_rc_resistances_Ohm,
        :discharge_rc_resistances_Ohm)
    discharge_rc_tau = rc_tables(
        discharge_rc_time_constants_s === nothing ? rc_tau_values : discharge_rc_time_constants_s,
        :discharge_rc_time_constants_s)
    # 용량: 스칼라 또는 온도 축 길이 벡터.
    capacity_values = capacity_Ah isa AbstractVector ? Float64.(capacity_Ah) : [Float64(capacity_Ah)]
    for value in capacity_values
        ee_positive_parameter(value, :capacity_Ah)
    end
    capacity_points = BATTERY_DUMMY_TEMPERATURES_K
    if length(capacity_values) > 1
        if !thermal || length(capacity_values) != length(temperatures)
            throw(ArgumentError("capacity_Ah vector needs one value per temperature point"))
        end
        capacity_points = temperatures
    else
        capacity_values = [capacity_values[1], capacity_values[1]]
    end
    capacity_C = 3600 .* capacity_values
    # 자가 방전 저항: 스칼라 또는 저항 온도 축 길이 벡터. 기본 7000 Ω (온도 표 기본 [8000, 7000, 6000]).
    if self_discharge_resistance_Ohm === nothing
        self_discharge_resistance_Ohm = thermal ? [8000.0, 7000, 6000] : 7000.0
    end
    sd_values = self_discharge_resistance_Ohm isa AbstractVector ? Float64.(self_discharge_resistance_Ohm) :
        [Float64(self_discharge_resistance_Ohm)]
    for value in sd_values
        ee_positive_parameter(value, :self_discharge_resistance_Ohm)
    end
    sd_points = BATTERY_DUMMY_TEMPERATURES_K
    if length(sd_values) > 1
        if !thermal || length(sd_values) != length(resistance_temperatures)
            throw(ArgumentError("self_discharge_resistance_Ohm vector needs one value per resistance temperature point"))
        end
        sd_points = resistance_temperatures
    else
        sd_values = [sd_values[1], sd_values[1]]
    end
    # 히스테리시스와 엔트로피 표 (스칼라는 모든 점에 같은 값).
    expand(value, axis_temperatures) = value isa Real ? fill(Float64(value), length(socs),
        axis_temperatures === nothing ? 1 : length(axis_temperatures)) : value
    function soc_temperature_table(value, name; positive=false)
        data = expand(value, temperatures)
        if data isa AbstractMatrix && size(data, 2) == 1
            data = vec(data)
        end
        return battery_model_table(data, socs, temperatures, nothing, name; positive)
    end
    hysteresis_max = soc_temperature_table(hysteresis_max_V, :hysteresis_max_V)
    hysteresis_instant = soc_temperature_table(hysteresis_instant_V, :hysteresis_instant_V)
    rate = soc_temperature_table(hysteresis_rate, :hysteresis_rate; positive=true)
    entropic_values = entropic_coefficient_V_K isa Real ? fill(Float64(entropic_coefficient_V_K), length(socs)) :
        entropic_coefficient_V_K
    entropic = battery_model_table(entropic_values, socs, nothing, nothing, :entropic_coefficient_V_K; positive=false)
    # 시작 상태.
    simulation_K = ee_positive_parameter(simulation_temperature_K, :simulation_temperature_K)
    initial_T = ee_positive_parameter(initial_temperature_K, :initial_temperature_K)
    lookup_T = thermal_model == :lumped ? initial_T : simulation_K
    capacity_floor = 1e-5 * minimum(capacity_C)
    initial_capacity, _ = ee_table_value(capacity_points, capacity_C, lookup_T, extrapolation == :nearest ? :clamp : :linear)
    initial_charge = finite_electrical_parameter(initial_soc, :initial_soc) * max(capacity_floor, initial_capacity)
    if initial_rc_voltages_V === nothing
        rc_voltages = zeros(rc_pairs)
    else
        if length(initial_rc_voltages_V) != rc_pairs
            throw(ArgumentError("initial_rc_voltages_V needs one value per RC pair"))
        end
        rc_voltages = [finite_electrical_parameter(value, :initial_rc_voltages_V) for value in initial_rc_voltages_V]
    end
    states = vcat(initial_charge, rc_voltages)
    if hysteresis
        h0 = finite_electrical_parameter(initial_hysteresis, :initial_hysteresis)
        if abs(h0) > 1
            throw(ArgumentError("initial_hysteresis must be in [-1, 1]"))
        end
        push!(states, h0)
    end
    if thermal_model == :lumped
        push!(states, initial_T)
    end
    return BatteryEquivalentCircuit(thermal_model, rc_pairs, current_dependence, hysteresis, entropic_heat,
        extrapolation, simulation_K, ee_positive_parameter(thermal_mass_J_K, :thermal_mass_J_K), capacity_points,
        capacity_C, capacity_floor, ocv, series, charge_series, discharge_series, rc_r, rc_tau, charge_rc_r, charge_rc_tau,
        discharge_rc_r, discharge_rc_tau, self_discharge, sd_points, sd_values, hysteresis_max, hysteresis_instant, rate,
        entropic, expose_measurements, states)
end

function port_domains(component::BatteryEquivalentCircuit)
    if component.thermal_model == :lumped
        return (Electrical, Electrical, Thermal)
    end
    return (Electrical, Electrical)
end
component_internals(component::BatteryEquivalentCircuit) = component.thermal_model == :lumped ? 2 : 1
component_states(component::BatteryEquivalentCircuit) = length(component.initial_states)
initial_states(component::BatteryEquivalentCircuit) = copy(component.initial_states)
is_linear(::BatteryEquivalentCircuit) = false
has_state_dependent_coefficients(::BatteryEquivalentCircuit) = true
battery_hysteresis_state(component::BatteryEquivalentCircuit) = 2 + component.rc_pairs
battery_temperature_state(component::BatteryEquivalentCircuit) = component_states(component)
function momentum_states(component::BatteryEquivalentCircuit)
    if component.thermal_model == :lumped
        return (battery_temperature_state(component),)
    end
    return ()
end

# 표 조회 온도 [K].
function battery_lookup_temperature(component::BatteryEquivalentCircuit, view, point)
    if component.thermal_model == :lumped
        return state(point, view, battery_temperature_state(component))
    end
    return component.simulation_temperature_K
end

"""
    battery_capacity_C(component, temperature_K)

C(T) = max(1e−5 min C, interp1(T, C)) [C]를 돌려준다.
"""
function battery_capacity_C(component::BatteryEquivalentCircuit, temperature_K)
    extrapolation = component.extrapolation == :nearest ? :clamp : :linear
    value, _ = ee_table_value(component.capacity_temperature_points, component.capacity_C, temperature_K, extrapolation)
    return max(component.capacity_floor_C, value)
end

# 자가 방전 컨덕턴스 g_sd [S] (꺼짐이면 0).
function battery_self_discharge_conductance(component::BatteryEquivalentCircuit, temperature_K)
    if !component.self_discharge
        return 0.0
    end
    extrapolation = component.extrapolation == :nearest ? :clamp : :linear
    value, _ = ee_table_value(component.self_discharge_temperature_points, component.self_discharge_resistance_Ohm,
        temperature_K, extrapolation)
    return 1 / max(1e-5 * minimum(component.self_discharge_resistance_Ohm), value)
end

"""
    battery_resistance(component, which, soc, temperature_K, current_A)

`which`가 0이면 R₀, k ≥ 1이면 (R_k, τ_k)를 방향·전류 규칙으로 조회한다.
"""
function battery_resistance(component::BatteryEquivalentCircuit, which, soc, temperature_K, current_A)
    extrapolation = component.extrapolation
    if component.current_dependence == :directional
        charging = current_A >= 0
        if which == 0
            table = charging ? component.charge_series_resistance : component.discharge_series_resistance
            return battery_lookup(table, soc, temperature_K, current_A, extrapolation)
        end
        resistances = charging ? component.charge_rc_resistances : component.discharge_rc_resistances
        time_constants = charging ? component.charge_rc_time_constants : component.discharge_rc_time_constants
    else
        if which == 0
            return battery_lookup(component.series_resistance, soc, temperature_K, current_A, extrapolation)
        end
        resistances = component.rc_resistances
        time_constants = component.rc_time_constants
    end
    return battery_lookup(resistances[which], soc, temperature_K, current_A, extrapolation),
        battery_lookup(time_constants[which], soc, temperature_K, current_A, extrapolation)
end

"""
    battery_open_circuit_voltage(component, soc, temperature_K, hysteresis_state, current_A)

OCV = OCV_T(SOC, T) + h M(SOC, T) + sign(I) V_inst(SOC, T) [V] (히스테리시스가 꺼지면 OCV_T).
"""
function battery_open_circuit_voltage(component::BatteryEquivalentCircuit, soc, temperature_K, hysteresis_state,
                                      current_A)
    extrapolation = component.extrapolation
    voltage_V = battery_lookup(component.open_circuit_voltage, soc, temperature_K, 0.0, extrapolation)
    if component.hysteresis
        voltage_V += hysteresis_state * battery_lookup(component.hysteresis_max_V, soc, temperature_K, 0.0,
            extrapolation)
        voltage_V += sign(current_A) * battery_lookup(component.hysteresis_instant_V, soc, temperature_K, 0.0,
            extrapolation)
    end
    return voltage_V
end

# 상태에서 (SOC, T, h, C)를 읽는다.
function battery_state_values(component::BatteryEquivalentCircuit, view, point)
    temperature_K = battery_lookup_temperature(component, view, point)
    capacity_C = battery_capacity_C(component, temperature_K)
    soc = state(point, view, 1) / capacity_C
    hysteresis_state = component.hysteresis ? state(point, view, battery_hysteresis_state(component)) : 0.0
    return soc, temperature_K, hysteresis_state, capacity_C
end

@inline function evaluate!(residual, jacobian, component::BatteryEquivalentCircuit, view, point, mode)
    current_A = internal(point, view, 1)
    # I는 p로 들어가 n으로 나간다.
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    soc, temperature_K, hysteresis_state, _ = battery_state_values(component, view, point)
    polarization_V = 0.0
    for k in 1:component.rc_pairs
        polarization_V += state(point, view, 1 + k)
    end
    open_circuit_V = battery_open_circuit_voltage(component, soc, temperature_K, hysteresis_state, current_A)
    resistance_Ohm = battery_resistance(component, 0, soc, temperature_K, current_A)
    # V − OCV − I R₀ − Σ v_k = 0.
    add_equation!(residual, view, 1, across_difference(point, view) - open_circuit_V - current_A * resistance_Ohm -
        polarization_V)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    slope_Ohm = resistance_Ohm
    if component.current_dependence == :current
        # 전류 축 표: ∂(I R₀)/∂I = R₀ + I ∂R₀/∂I (차분).
        step_A = 1e-6 * max(1.0, abs(current_A))
        shifted_Ohm = battery_resistance(component, 0, soc, temperature_K, current_A + step_A)
        slope_Ohm += current_A * (shifted_Ohm - resistance_Ohm) / step_A
    end
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -slope_Ohm)
    if component.thermal_model == :lumped
        # 열 포트 H: 들어오는 열 Q_H (내부 미지수 2), T_H = T.
        heat_W = internal(point, view, 2)
        add_flow!(residual, view, 3, heat_W)
        add_jacobian!(jacobian, port_node(view, 3), view.internals[2], 1.0)
        add_equation!(residual, view, 2, across(point, view, 3) - state(point, view, battery_temperature_state(component)))
        add_jacobian!(jacobian, view.internals[2], port_node(view, 3), 1.0)
    end
    return nothing
end

# 분극 저항의 열은 v²/R이다. RC에 저장된 에너지를 다시 더하지 않는다.
function battery_heat_terms_W(component::BatteryEquivalentCircuit, current_A, soc, temperature_K, open_circuit_V,
                              rc_voltages)
    irreversible_W = current_A^2 * battery_resistance(component, 0, soc, temperature_K, current_A)
    for k in 1:component.rc_pairs
        resistance_Ohm, _ = battery_resistance(component, k, soc, temperature_K, current_A)
        irreversible_W += rc_voltages[k]^2 / resistance_Ohm
    end
    irreversible_W += battery_self_discharge_conductance(component, temperature_K) * open_circuit_V^2
    reversible_W = 0.0
    if component.entropic_heat
        coefficient = battery_lookup(component.entropic_coefficient, soc, temperature_K, 0.0, component.extrapolation)
        reversible_W = current_A * temperature_K * coefficient
    end
    return irreversible_W, reversible_W
end

"""
    battery_heat_generation_W(component, current_A, soc, temperature_K, open_circuit_V, rc_voltages)

Q_gen = I² R₀ + Σ v_k²/R_k + g_sd OCV² + I T dU/dT(SOC) [W] (마지막 항은 `entropic_heat`일 때만).
"""
function battery_heat_generation_W(component::BatteryEquivalentCircuit, current_A, soc, temperature_K, open_circuit_V,
                                   rc_voltages)
    irreversible_W, reversible_W = battery_heat_terms_W(component, current_A, soc, temperature_K, open_circuit_V,
        rc_voltages)
    return irreversible_W + reversible_W
end

# 분극 전압은 최대 세 개다. 상태식과 기록 시각에 별도의 배열을 할당하지 않는다.
@inline function battery_polarization_voltages(component::BatteryEquivalentCircuit, view, point)
    return ntuple(k -> k <= component.rc_pairs ? state(point, view, 1 + k) : 0.0, 3)
end

@inline function state_derivatives!(dx, component::BatteryEquivalentCircuit, view, point, mode)
    current_A = internal(point, view, 1)
    soc, temperature_K, hysteresis_state, capacity_C = battery_state_values(component, view, point)
    open_circuit_V = battery_open_circuit_voltage(component, soc, temperature_K, hysteresis_state, current_A)
    # dq/dt = I − g_sd OCV.
    dx[view.states[1]] = current_A - battery_self_discharge_conductance(component, temperature_K) * open_circuit_V
    rc_voltages = battery_polarization_voltages(component, view, point)
    for k in 1:component.rc_pairs
        resistance_Ohm, time_constant_s = battery_resistance(component, k, soc, temperature_K, current_A)
        dx[view.states[1 + k]] = (resistance_Ohm * current_A - rc_voltages[k]) / time_constant_s
    end
    if component.hysteresis
        rate = battery_lookup(component.hysteresis_rate, soc, temperature_K, 0.0, component.extrapolation)
        dx[view.states[battery_hysteresis_state(component)]] = rate / capacity_C *
            (current_A - abs(current_A) * hysteresis_state)
    end
    if component.thermal_model == :lumped
        heat_W = battery_heat_generation_W(component, current_A, soc, temperature_K, open_circuit_V, rc_voltages)
        dx[view.states[battery_temperature_state(component)]] = (heat_W + internal(point, view, 2)) /
            component.thermal_mass_J_K
    end
    return nothing
end

# SOC, 온도, 전하와 분극 전압만 쓰는 되먹임에는 대수 미지수가 필요 없다.
function state_output_range(component::BatteryEquivalentCircuit)
    if !component.expose_measurements
        return 1:0
    end
    return 1:(3 + component.rc_pairs)
end

function component_outputs(component::BatteryEquivalentCircuit)
    if !component.expose_measurements
        return 0
    end
    thermal_count = component.thermal_model == :lumped ? 2 : 0
    return 9 + component.rc_pairs + thermal_count
end

@inline function state_component_outputs!(y, component::BatteryEquivalentCircuit, view, point, mode)
    if !component.expose_measurements
        return nothing
    end
    soc, temperature_K, _, _ = battery_state_values(component, view, point)
    y[view.outputs[1]] = soc
    y[view.outputs[2]] = temperature_K
    y[view.outputs[3]] = state(point, view, 1)
    for k in 1:component.rc_pairs
        y[view.outputs[3 + k]] = state(point, view, 1 + k)
    end
    return nothing
end

@inline function component_outputs!(y, component::BatteryEquivalentCircuit, view, point, mode)
    if !component.expose_measurements
        return nothing
    end
    state_component_outputs!(y, component, view, point, mode)
    current_A = internal(point, view, 1)
    soc, temperature_K, hysteresis_state, _ = battery_state_values(component, view, point)
    open_circuit_V = battery_open_circuit_voltage(component, soc, temperature_K, hysteresis_state, current_A)
    rc_voltages = battery_polarization_voltages(component, view, point)
    irreversible_W, reversible_W = battery_heat_terms_W(component, current_A, soc, temperature_K, open_circuit_V,
        rc_voltages)
    offset = 3 + component.rc_pairs
    y[view.outputs[offset + 1]] = current_A
    y[view.outputs[offset + 2]] = across_difference(point, view)
    y[view.outputs[offset + 3]] = open_circuit_V
    y[view.outputs[offset + 4]] = irreversible_W
    y[view.outputs[offset + 5]] = reversible_W
    y[view.outputs[offset + 6]] = irreversible_W + reversible_W
    if component.thermal_model == :lumped
        heat_in_W = internal(point, view, 2)
        y[view.outputs[offset + 7]] = heat_in_W
        y[view.outputs[offset + 8]] = irreversible_W + reversible_W + heat_in_W
    end
    return nothing
end
