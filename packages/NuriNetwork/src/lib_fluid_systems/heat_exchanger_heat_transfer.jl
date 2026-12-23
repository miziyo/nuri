# 작업 507 열교환기 기본 부품: E-NTU Heat Transfer, Specific Dissipation Heat Transfer.
# 원본은 보호된 .sscp라 PC Simscape 블랙박스 탐침으로 식을 맞췄다 (2026-12-23, docs/tasks/507-heat-exchanger-fundamentals.md).
# 두 블록 모두 열 포트 H1, H2 사이에 Q = k (T_H1 − T_H2)를 흘린다. k [W/K]는 입력 신호만으로 정해진다.

const ENTU_FLOW_ARRANGEMENTS = (:parallel_counter, :shell_tube, :cross, :generic, :counter, :parallel)
const ENTU_CROSS_ARRANGEMENTS = (:mixed_mixed, :unmixed_unmixed, :mixed_unmixed, :unmixed_mixed)

# 일반 배열의 기본 효율 표 (행 NTU = 0.5, 1, 2, 3, 4, 5, 열 C_r = 0, 0.25, 0.5, 0.75, 1). Simscape 블록 기본값.
const ENTU_DEFAULT_EFFECTIVENESS_TABLE = [
    0.30 0.30 0.30 0.30 0.30
    0.60 0.55 0.50 0.47 0.43
    0.85 0.76 0.68 0.61 0.55
    0.94 0.83 0.72 0.65 0.58
    0.98 0.86 0.75 0.66 0.58
    0.99 0.86 0.75 0.66 0.58]

# 비소산 열전달의 기본 표 (행 ṁ₁ [kg/s], 열 ṁ₂ [kg/s], 값 SD [kW/K]). Simscape 블록 기본값.
const SPECIFIC_DISSIPATION_DEFAULT_FLOW_1 = [0.3, 0.5, 0.6, 0.7, 1, 1.4, 1.9, 2.3]
const SPECIFIC_DISSIPATION_DEFAULT_FLOW_2 = [0.3, 0.5, 1, 1.3, 1.7, 2, 2.6, 3.3]
const SPECIFIC_DISSIPATION_DEFAULT_TABLE = [
    0.324 0.3533 0.404 0.4253 0.4333 0.4373 0.4453 0.4533
    0.3813 0.424 0.496 0.5307 0.544 0.5547 0.5693 0.5787
    0.4267 0.4827 0.5813 0.6173 0.6413 0.6573 0.672 0.6827
    0.4613 0.528 0.64 0.6987 0.7267 0.7467 0.7707 0.7853
    0.5533 0.6467 0.8227 0.928 0.9853 1.0187 1.0653 1.0973
    0.58 0.688 0.8853 1.0147 1.08 1.124 1.176 1.2147
    0.624 0.7467 0.992 1.148 1.244 1.304 1.3773 1.4267
    0.656 0.7907 1.0667 1.26 1.376 1.452 1.548 1.612]

"""
    ENTUHeatTransfer(; flow_arrangement=:parallel_counter, cross_flow_arrangement=:mixed_mixed, shell_passes=1,
        area_1_m2=0.01, area_2_m2=0.01, fouling_1_m2K_W=1e-4, fouling_2_m2K_W=1e-4, wall_resistance_K_W=0,
        minimum_coefficient_1_W_m2K=1, minimum_coefficient_2_W_m2K=1, ntu_table, ratio_table,
        effectiveness_table)

두 유체 사이 열전달을 효율–NTU 방법으로 구한다. 포트 (H1, H2 열), 입력 (C1, HC1, C2, HC2):
열용량 유량 C_i [W/K]와 열전달 계수 HC_i [W/(m²·K)]. 열유량 Q = ε C̃_min (T_H1 − T_H2) [W]는 H1로 들어와 H2로 나간다.

1. h_i = max(HC_i, h_min,i), 1/UA = Σ_i (1/(h_i A_i) + F_i/A_i) + R_wall.
2. c₀ = 1 / Σ_i 1/(0.1 h_min,i A_i), s_i = tanh(3 C_i / c₀), C̃_i = C_i s_i.
3. NTU = UA / (C̃_min + c₀), C_r = (C̃_min + c₀) / (C̃_max + c₀).
4. ε는 유동 배열의 식 (평행·대향은 s₁ s₂로 섞는다, 셸·관, 직교류 4종, 표). `:counter`, `:parallel`은
   실제 흐름 방향과 상관없이 그 배열의 식을 쓴다 (판 열교환기).
"""
struct ENTUHeatTransfer <: Component
    flow_arrangement::Symbol
    cross_flow_arrangement::Symbol
    shell_passes::Int
    area_m2::NTuple{2,Float64}
    fouling_m2K_W::NTuple{2,Float64}
    wall_resistance_K_W::Float64
    minimum_coefficient_W_m2K::NTuple{2,Float64}
    ntu_table::Vector{Float64}
    ratio_table::Vector{Float64}
    effectiveness_table::Matrix{Float64}
end

function ENTUHeatTransfer(; flow_arrangement=:parallel_counter, cross_flow_arrangement=:mixed_mixed, shell_passes=1,
        area_1_m2=0.01, area_2_m2=0.01, fouling_1_m2K_W=1e-4, fouling_2_m2K_W=1e-4, wall_resistance_K_W=0,
        minimum_coefficient_1_W_m2K=1, minimum_coefficient_2_W_m2K=1,
        ntu_table=[0.5, 1, 2, 3, 4, 5], ratio_table=[0, 0.25, 0.5, 0.75, 1],
        effectiveness_table=ENTU_DEFAULT_EFFECTIVENESS_TABLE)
    if flow_arrangement ∉ ENTU_FLOW_ARRANGEMENTS
        throw(ArgumentError("flow_arrangement must be one of $(ENTU_FLOW_ARRANGEMENTS)"))
    end
    if cross_flow_arrangement ∉ ENTU_CROSS_ARRANGEMENTS
        throw(ArgumentError("cross_flow_arrangement must be one of $(ENTU_CROSS_ARRANGEMENTS)"))
    end
    if shell_passes < 1
        throw(ArgumentError("shell_passes must be at least 1"))
    end
    areas = (positive_thermal_parameter(area_1_m2, :area_1_m2), positive_thermal_parameter(area_2_m2, :area_2_m2))
    fouling = (finite_thermal_parameter(fouling_1_m2K_W, :fouling_1_m2K_W),
        finite_thermal_parameter(fouling_2_m2K_W, :fouling_2_m2K_W))
    if any(<(0), fouling) || wall_resistance_K_W < 0
        throw(ArgumentError("fouling and wall resistance must be nonnegative"))
    end
    minimum = (positive_thermal_parameter(minimum_coefficient_1_W_m2K, :minimum_coefficient_1_W_m2K),
        positive_thermal_parameter(minimum_coefficient_2_W_m2K, :minimum_coefficient_2_W_m2K))
    ntu = Float64.(collect(ntu_table))
    ratio = Float64.(collect(ratio_table))
    table = heat_exchanger_table(effectiveness_table, :effectiveness_table)
    if size(table) != (length(ntu), length(ratio)) || length(ntu) < 2 || length(ratio) < 2
        throw(ArgumentError("effectiveness_table must be length(ntu_table) × length(ratio_table), at least 2 × 2"))
    end
    if any(<=(0), diff(ntu)) || any(<=(0), diff(ratio))
        throw(ArgumentError("ntu_table and ratio_table must be strictly increasing"))
    end
    return ENTUHeatTransfer(flow_arrangement, cross_flow_arrangement, Int(shell_passes), areas, fouling,
        Float64(wall_resistance_K_W), minimum, ntu, ratio, table)
end


port_domains(::ENTUHeatTransfer) = (Thermal, Thermal)
component_inputs(::ENTUHeatTransfer) = 4
is_linear(::ENTUHeatTransfer) = false

entu_parallel_flow(ntu, ratio) = (1 - exp(-ntu * (1 + ratio))) / (1 + ratio)

function entu_counter_flow(ntu, ratio)
    decay = exp(-ntu * (1 - ratio))
    return (1 - decay) / (1 - ratio * decay)
end

function entu_shell_tube(ntu, ratio, passes)
    root = sqrt(1 + ratio^2)
    decay = exp(-ntu * root)
    single = 2 / (1 + ratio + root * (1 + decay) / (1 - decay))
    if passes == 1
        return single
    end
    shifted = 0.999 * ratio
    growth = ((1 - single * shifted) / (1 - single))^passes
    return (growth - 1) / (growth - shifted)
end

# 직교류. mixed_first: 유체 1이 섞이는가, mixed_second: 유체 2가 섞이는가. minimum_first: 유체 1이 C̃_min인가.
function entu_cross_flow(ntu, ratio, arrangement, minimum_first)
    if arrangement === :mixed_mixed
        return 1 / (1 / (1 - exp(-ntu)) + ratio / (1 - exp(-ratio * ntu)) - 1 / ntu)
    elseif arrangement === :unmixed_unmixed
        return 1 - exp((1 / ratio) * ntu^0.22 * (exp(-ratio * ntu^0.78) - 1))
    end
    mixed_is_minimum = (arrangement === :mixed_unmixed) == minimum_first
    if mixed_is_minimum
        return 1 - exp(-(1 / ratio) * (1 - exp(-ratio * ntu)))
    end
    return (1 / ratio) * (1 - exp(-ratio * (1 - exp(-ntu))))
end

# 표를 행렬로 받는다. 케이스 파일의 행 배열 (벡터의 벡터)도 받는다.
function heat_exchanger_table(value, name)
    if value isa AbstractVector && all(row -> row isa AbstractVector, value)
        return case_property_table(value, String(name))
    end
    return Float64.(value)
end

# 쌍선형 보간, 범위 밖은 가장자리 값.
function heat_exchanger_bilinear(rows, columns, table, row_value, column_value)
    row_value = clamp(row_value, first(rows), last(rows))
    column_value = clamp(column_value, first(columns), last(columns))
    i = clamp(searchsortedlast(rows, row_value), 1, length(rows) - 1)
    j = clamp(searchsortedlast(columns, column_value), 1, length(columns) - 1)
    a = (row_value - rows[i]) / (rows[i + 1] - rows[i])
    b = (column_value - columns[j]) / (columns[j + 1] - columns[j])
    return (1 - a) * (1 - b) * table[i, j] + a * (1 - b) * table[i + 1, j] + (1 - a) * b * table[i, j + 1] +
           a * b * table[i + 1, j + 1]
end

"""
    entu_conductance(component, C1, HC1, C2, HC2)

(k = ε C̃_min [W/K], ε, NTU, C_r)를 돌려준다. Q = k (T_H1 − T_H2).
"""
function entu_conductance(component::ENTUHeatTransfer, capacity_1, coefficient_1, capacity_2, coefficient_2)
    areas = component.area_m2
    minimum = component.minimum_coefficient_W_m2K
    coefficients = (max(coefficient_1, minimum[1]), max(coefficient_2, minimum[2]))
    inverse_conductance = component.wall_resistance_K_W
    for i in 1:2
        inverse_conductance += 1 / (coefficients[i] * areas[i]) + component.fouling_m2K_W[i] / areas[i]
    end
    conductance = 1 / inverse_conductance
    floor = 1 / (1 / (0.1 * minimum[1] * areas[1]) + 1 / (0.1 * minimum[2] * areas[2]))
    signs = (tanh(3 * capacity_1 / floor), tanh(3 * capacity_2 / floor))
    effective = (capacity_1 * signs[1], capacity_2 * signs[2])
    minimum_first = effective[1] < effective[2]
    smaller = minimum_first ? effective[1] : effective[2]
    larger = minimum_first ? effective[2] : effective[1]
    ntu = conductance / (smaller + floor)
    ratio = (smaller + floor) / (larger + floor)
    arrangement = component.flow_arrangement
    if arrangement === :parallel_counter
        weight = (1 + signs[1] * signs[2]) / 2
        effectiveness = weight * entu_parallel_flow(ntu, ratio) + (1 - weight) * entu_counter_flow(ntu, 0.999 * ratio)
    elseif arrangement === :counter
        effectiveness = entu_counter_flow(ntu, 0.999 * ratio)
    elseif arrangement === :parallel
        effectiveness = entu_parallel_flow(ntu, ratio)
    elseif arrangement === :shell_tube
        effectiveness = entu_shell_tube(ntu, ratio, component.shell_passes)
    elseif arrangement === :cross
        effectiveness = entu_cross_flow(ntu, ratio, component.cross_flow_arrangement, minimum_first)
    else
        effectiveness = heat_exchanger_bilinear(component.ntu_table, component.ratio_table,
            component.effectiveness_table, ntu, ratio)
    end
    return (conductance_W_K=effectiveness * smaller, effectiveness=effectiveness, ntu=ntu, ratio=ratio)
end

@inline function evaluate!(residual, jacobian, component::ENTUHeatTransfer, view, point, mode)
    result = entu_conductance(component, input(point, view, 1), input(point, view, 2), input(point, view, 3),
        input(point, view, 4))
    return evaluate_dissipator!(residual, jacobian, view, point, result.conductance_W_K)
end

"""
    SpecificDissipationHeatTransfer(; mass_flow_1_table_kg_s, mass_flow_2_table_kg_s, dissipation_table_kW_K,
        threshold_mass_flow_kg_s=1e-3)

비소산 (specific dissipation) 표로 두 유체 사이 열전달을 구한다. 포트 (H1, H2 열),
입력 (CP1 [kJ/(kg·K)], M1 [kg/s], CP2, M2). SD [kW/K]는 표를 (|M1|, |M2|)로 쌍선형 보간한다 (범위 밖은 가장자리).
C_i = CP_i √(M_i² + ṁ_th²) [kW/K], Q = 1000 min(SD, min(C₁, C₂)) (T_H1 − T_H2) [W] (H1 → H2).
"""
struct SpecificDissipationHeatTransfer <: Component
    mass_flow_1_table_kg_s::Vector{Float64}
    mass_flow_2_table_kg_s::Vector{Float64}
    dissipation_table_kW_K::Matrix{Float64}
    threshold_mass_flow_kg_s::Float64
end

function SpecificDissipationHeatTransfer(; mass_flow_1_table_kg_s=SPECIFIC_DISSIPATION_DEFAULT_FLOW_1,
        mass_flow_2_table_kg_s=SPECIFIC_DISSIPATION_DEFAULT_FLOW_2,
        dissipation_table_kW_K=SPECIFIC_DISSIPATION_DEFAULT_TABLE, threshold_mass_flow_kg_s=1e-3)
    first_flows = Float64.(collect(mass_flow_1_table_kg_s))
    second_flows = Float64.(collect(mass_flow_2_table_kg_s))
    table = heat_exchanger_table(dissipation_table_kW_K, :dissipation_table_kW_K)
    if size(table) != (length(first_flows), length(second_flows)) || length(first_flows) < 2 ||
       length(second_flows) < 2
        throw(ArgumentError("dissipation_table_kW_K must be length(mass_flow_1) × length(mass_flow_2), at least 2 × 2"))
    end
    if any(<=(0), diff(first_flows)) || any(<=(0), diff(second_flows)) || any(<(0), first_flows) ||
       any(<(0), second_flows)
        throw(ArgumentError("mass flow tables must be nonnegative and strictly increasing"))
    end
    if any(<(0), table)
        throw(ArgumentError("dissipation_table_kW_K must be nonnegative"))
    end
    threshold = positive_thermal_parameter(threshold_mass_flow_kg_s, :threshold_mass_flow_kg_s)
    return SpecificDissipationHeatTransfer(first_flows, second_flows, table, threshold)
end

port_domains(::SpecificDissipationHeatTransfer) = (Thermal, Thermal)
component_inputs(::SpecificDissipationHeatTransfer) = 4
is_linear(::SpecificDissipationHeatTransfer) = false

"""
    specific_dissipation_conductance(component, CP1, M1, CP2, M2)

(k [W/K], SD [kW/K], SD_max [kW/K])를 돌려준다. Q = k (T_H1 − T_H2).
"""
function specific_dissipation_conductance(component::SpecificDissipationHeatTransfer, specific_heat_1, mass_flow_1,
        specific_heat_2, mass_flow_2)
    dissipation = heat_exchanger_bilinear(component.mass_flow_1_table_kg_s, component.mass_flow_2_table_kg_s,
        component.dissipation_table_kW_K, abs(mass_flow_1), abs(mass_flow_2))
    threshold = component.threshold_mass_flow_kg_s
    largest = min(specific_heat_1 * sqrt(mass_flow_1^2 + threshold^2), specific_heat_2 * sqrt(mass_flow_2^2 + threshold^2))
    return (conductance_W_K=1000 * min(dissipation, largest), dissipation_kW_K=dissipation, maximum_kW_K=largest)
end

@inline function evaluate!(residual, jacobian, component::SpecificDissipationHeatTransfer, view, point, mode)
    result = specific_dissipation_conductance(component, input(point, view, 1), input(point, view, 2),
        input(point, view, 3), input(point, view, 4))
    return evaluate_dissipator!(residual, jacobian, view, point, result.conductance_W_K)
end
