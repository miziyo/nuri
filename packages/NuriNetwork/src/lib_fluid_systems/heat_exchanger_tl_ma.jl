# 작업 508d: 열교환기 (TL-MA). 원본은 보호된 .sscp라 공개 문서 식과 PC Simscape 블랙박스 탐침
# (2026-12-23, benchmarks/data/simscape_lib_fluid_systems_508d_hx_tlma.csv)으로 맞췄다 (docs/tasks/508d-heat-exchanger-tl-ma.md).
#
# 쪽 1 (열액체)은 507 열교환기 인터페이스 (TL)를 쪽 기하 유동 모델 (`HeatExchangerGeometry`)로 부른다.
# 쪽 2 (습공기)는 이 부품 안의 체적 (p, T, x_w)과 포트 두 개다.
# 열 Q (열액체 → 습공기)는 E-NTU로 구한다 (식은 `tl_ma_heat`).
# - 건조: ε C_min (T_in,1 − T_in,2). 습윤: 입구 온도 대신 h_s(T_wb) = h_in인 온도 T_wb, 비열 대신
#   c_eq = (1 − x_w) ∂h_s/∂T (T_wb)를 쓴다 (입구와 체적 값의 평균). h_s는 응결 잠열을 넣은 포화 습공기 엔탈피
#   [J/kg 건조 공기]다.
#   습공기 냉각이 큰 쪽 (Q가 작은 쪽)을 쓴다.
# - 1/UA = 1/(U_1 A_1) + F_1/A_1 + R_W + F_2/A_2 + 1/(U_2 A_2), A_i = A_W,i + η_i A_F,i.
#   습윤이면 U_2 → U_2 c_eq/c_p,2. NTU = UA/(C_min + c₀), C_r = (C_min + c₀)/(C_max + c₀),
#   c₀ = (k_1 S_1/D_1 + k_2 S_2/D_2)/2 (Simscape 기록의 C_r과 1e-5 안에서 같다, docs/reports/256-condenser-evaporator-accuracy.md).
# - 전도: Q_cond = (T_I,1 − T_I,2)/R_cond, R_cond = L_1/(k_1 A_W,1) + F_1/A_1 + R_W + F_2/A_2 + L_2/(k_2 A_W,2).
# - 벽 응결 (습윤): T_wall = T̄_1 − Q (1/(U_1 A_1) + F_1/A_1), W_wall = min(W_in, W_s(T_wall)),
#   ṁ_cond = ṁ_dry,in (W_in − W_wall)(1 − e^(−NTU_2)), NTU_2 = U_2 A_2/(|ṁ_2| c_p,2).
# 물성은 입구와 체적 값의 평균이다.

const HEAT_EXCHANGER_GEOMETRY_KINDS = (:tubes, :bank, :generic)
const HEAT_EXCHANGER_TL_MA_ARRANGEMENTS = (:parallel, :counter, :cross)

"""
    HeatExchangerGeometry

열교환기 (TL-MA) 한 쪽의 유로 기하와 압력 손실·열전달 모델이다 (`heat_exchanger_geometry`로 만든다).
`kind`는 `:tubes` (관 안 흐름), `:bank` (원형 관군을 가로지르는 흐름), `:generic`이다.
- 관: S = N S_t, D_h = 4 S_t/P_w, A_W = N P_h L, V = S L. Haaland: Δp = (1 − w) Δp_L + w Δp_T,
  Δp_L = f_s μ L_e ṁ/(2 ρ S D_h²), Δp_T = f_H(Re) L_e/D_h · ṁ|ṁ|/(2 ρ S²) (L_e = L + L_add), 국부 손실 계수
  방식은 Δp_T = (f_H L/D_h + K) ṁ|ṁ|/(2 ρ S²)다. 손실 계수 방식: Δp = ξ ṁ √(ṁ² + ṁ_0²)/(2 ρ S²), ṁ_0 = μ S/D_h.
  Gnielinski: Nu = (1 − w) Nu_lam + w Nu_T, f는 Haaland (ε/D_h). Colburn: Nu = a Re^b Pr^c.
- 관군 (Gaddis–Gnielinski, Martin): a = l_T/D, b = l_L/D, S = n l_T W (a − 1)/a (엇갈림 b < √(2a + 1)/2이면
  n l_T W 2(c − 1)/a), Re = |ṁ| D/(S μ). Hagen Hg = ξ Re²/2, ξ = ξ_lam + ξ_T (1 − e^(−(Re + r₁)/r₂)).
  관이 10줄보다 적으면 압력 손실의 ξ_T에 φ (1/N_R − 1/10)을 더한다 (φ = 1/a²).
  Δp = 2 μ² N_R Hg/(ρ D²) = ξ N_R ρ w² (Simscape 기록에 맞춘 꼴, VDI 꼴의 2배). Euler 방식: Δp = N_R Eu ṁ √(ṁ² + ṁ_0²)/(2 ρ S²).
  열전달의 Re는 √(Re² + 10²)이다 (Simscape 기록, Re = 50과 2778에서 2e-5 안).
  Martin: Nu = 0.404 Lq^(1/3) (정렬은 × ((Re + 1)/(Re + 1000))^0.1), 정렬 Lq = 1.18 Hg Pr (4a/π − 1)/b,
  엇갈림 Lq = 0.92 Hg Pr (4a/π − 1)/c (b < 1이면 (4ab/π − 1)/c). Colburn: Nu = a Re^b Pr^c.
- 일반: S, A_W, V를 준다. D_h = 4V/A_W. 손실 계수 (층류 쪽은 ξ ṁ_lam ṁ 선형과 섞음)와 Colburn 식이다.
열전달 계수 U = Nu k/D (관군은 관 지름)다. 전도 길이는 관 D_h, 관군 l_L, 일반 D_h다.
"""
struct HeatExchangerGeometry
    kind::Symbol
    area_m2::Float64
    hydraulic_diameter_m::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    length_m::Float64
    added_length_m::Float64
    loss_spec::Symbol
    loss_coefficient::Float64
    local_loss_spec::Symbol
    local_loss_coefficient::Float64
    relative_roughness::Float64
    shape_factor::Float64
    heat_spec::Symbol
    colburn_coefficients::NTuple{3,Float64}
    laminar_nusselt::Float64
    heat_laminar_reynolds::Float64
    heat_turbulent_reynolds::Float64
    heat_relative_roughness::Float64
    rows::Int
    transverse_ratio::Float64
    longitudinal_ratio::Float64
    staggered::Bool
    wall_area_m2::Float64
    fin_area_m2::Float64
    fin_efficiency::Float64
    fouling_m2K_W::Float64
    volume_m3::Float64
    conduction_length_m::Float64
    port_area_m2::Float64
end

function heat_exchanger_choice(value, choices, name)
    symbol = Symbol(value)
    if symbol in choices
        return symbol
    end
    throw(ArgumentError("$name must be one of $(join(choices, ", "))"))
end

function heat_exchanger_coefficients(values, name)
    vector = Float64.(collect(values))
    if length(vector) != 3 || vector[1] <= 0
        throw(ArgumentError("$name must have 3 values with a positive first value"))
    end
    return (vector[1], vector[2], vector[3])
end

"""
    heat_exchanger_geometry(; flow_geometry=:tubes, keywords...)

`HeatExchangerGeometry`를 만든다. 키워드와 기본값은 Simscape 열교환기 (TL-MA) 대화 상자의 기본값이다 (SI 단위).
관: `tube_count=25`, `tube_length_m=1`, `tube_cross_section=:circular` (또는 `:generic`), `tube_diameter_m=0.05`,
`tube_flow_area_m2`, `tube_wetted_perimeter_m`, `tube_heat_perimeter_m` (일반 단면), `pressure_loss_spec=:haaland`
(또는 `:loss_coefficient`), `loss_coefficient=10`, `local_loss_spec=:aggregate_length` (또는 `:loss_coefficient`),
`added_length_m=0.1`, `local_loss_coefficient=0.1`, `roughness_m=15e-6`, `laminar_reynolds=2000`,
`turbulent_reynolds=4000`, `shape_factor=64`, `heat_spec=:gnielinski` (또는 `:colburn`),
`colburn_coefficients=(0.023, 0.8, 0.33)`, `heat_roughness_m=15e-6`, `heat_laminar_reynolds=2000`,
`heat_turbulent_reynolds=4000`, `laminar_nusselt=3.66`.
관군: `bank_arrangement=:inline` (또는 `:staggered`), `bank_rows=5`, `bank_tubes_per_row=5`, `bank_width_m=1`,
`bank_tube_diameter_m=0.05`, `bank_longitudinal_pitch_m=0.15`, `bank_transverse_pitch_m=0.15`,
`bank_loss_spec=:martin` (또는 `:euler`), `euler_number=10`, `bank_heat_spec=:martin` (또는 `:colburn`),
`bank_colburn_coefficients=(0.27, 0.63, 0.36)`.
일반: `generic_flow_area_m2=0.01`, `generic_heat_area_m2=2`, `generic_volume_m3=0.05`, `generic_loss_coefficient=10`,
`generic_colburn_coefficients=(0.023, 0.8, 0.33)`.
공통: `fouling_m2K_W=1e-4`, `fin_area_m2=0`, `fin_efficiency=0.5`, `port_area_m2=0.01`.
"""
function heat_exchanger_geometry(; flow_geometry=:tubes, tube_count=25, tube_length_m=1, tube_cross_section=:circular,
        tube_diameter_m=0.05, tube_flow_area_m2=0.002, tube_wetted_perimeter_m=0.15, tube_heat_perimeter_m=0.15,
        pressure_loss_spec=:haaland, loss_coefficient=10, local_loss_spec=:aggregate_length, added_length_m=0.1,
        local_loss_coefficient=0.1, roughness_m=15e-6, laminar_reynolds=2000, turbulent_reynolds=4000,
        shape_factor=64, heat_spec=:gnielinski, colburn_coefficients=(0.023, 0.8, 0.33), heat_roughness_m=15e-6,
        heat_laminar_reynolds=2000, heat_turbulent_reynolds=4000, laminar_nusselt=3.66, bank_arrangement=:inline,
        bank_rows=5, bank_tubes_per_row=5, bank_width_m=1, bank_tube_diameter_m=0.05, bank_longitudinal_pitch_m=0.15,
        bank_transverse_pitch_m=0.15, bank_loss_spec=:martin, euler_number=10, bank_heat_spec=:martin,
        bank_colburn_coefficients=(0.27, 0.63, 0.36), generic_flow_area_m2=0.01, generic_heat_area_m2=2,
        generic_volume_m3=0.05, generic_loss_coefficient=10, generic_colburn_coefficients=(0.023, 0.8, 0.33),
        fouling_m2K_W=1e-4, fin_area_m2=0, fin_efficiency=0.5, port_area_m2=0.01)
    kind = heat_exchanger_choice(flow_geometry, HEAT_EXCHANGER_GEOMETRY_KINDS, "flow_geometry")
    fouling = Float64(fouling_m2K_W)
    fin_area = Float64(fin_area_m2)
    efficiency = Float64(fin_efficiency)
    if fouling < 0 || fin_area < 0 || efficiency <= 0 || efficiency > 1
        throw(ArgumentError("fouling_m2K_W and fin_area_m2 must be nonnegative and 0 < fin_efficiency <= 1"))
    end
    port_area = positive_liquid_parameter(port_area_m2, :port_area_m2)
    lam = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    tur = Float64(turbulent_reynolds)
    heat_lam = positive_liquid_parameter(heat_laminar_reynolds, :heat_laminar_reynolds)
    heat_tur = Float64(heat_turbulent_reynolds)
    if tur <= lam || heat_tur <= heat_lam
        throw(ArgumentError("turbulent Reynolds numbers must exceed the laminar ones"))
    end
    if kind === :tubes
        count = Int(tube_count)
        length = positive_liquid_parameter(tube_length_m, :tube_length_m)
        section = heat_exchanger_choice(tube_cross_section, (:circular, :generic), "tube_cross_section")
        if section === :circular
            diameter = positive_liquid_parameter(tube_diameter_m, :tube_diameter_m)
            single_area = π * diameter^2 / 4
            wetted = π * diameter
            heated = π * diameter
        else
            single_area = positive_liquid_parameter(tube_flow_area_m2, :tube_flow_area_m2)
            wetted = positive_liquid_parameter(tube_wetted_perimeter_m, :tube_wetted_perimeter_m)
            heated = positive_liquid_parameter(tube_heat_perimeter_m, :tube_heat_perimeter_m)
        end
        if count < 1
            throw(ArgumentError("tube_count must be at least 1"))
        end
        diameter_h = 4 * single_area / wetted
        loss = heat_exchanger_choice(pressure_loss_spec, (:haaland, :loss_coefficient), "pressure_loss_spec")
        local_loss = heat_exchanger_choice(local_loss_spec, (:aggregate_length, :loss_coefficient), "local_loss_spec")
        heat = heat_exchanger_choice(heat_spec, (:gnielinski, :colburn), "heat_spec")
        return HeatExchangerGeometry(kind, count * single_area, diameter_h, lam, tur, length, Float64(added_length_m),
            loss, positive_liquid_parameter(loss_coefficient, :loss_coefficient), local_loss,
            Float64(local_loss_coefficient), Float64(roughness_m) / diameter_h,
            positive_liquid_parameter(shape_factor, :shape_factor), heat,
            heat_exchanger_coefficients(colburn_coefficients, "colburn_coefficients"),
            positive_liquid_parameter(laminar_nusselt, :laminar_nusselt), heat_lam, heat_tur,
            Float64(heat_roughness_m) / diameter_h, 0, 0.0, 0.0, false, count * heated * length, fin_area, efficiency,
            fouling, count * single_area * length, diameter_h, port_area)
    elseif kind === :bank
        diameter = positive_liquid_parameter(bank_tube_diameter_m, :bank_tube_diameter_m)
        rows = Int(bank_rows)
        per_row = Int(bank_tubes_per_row)
        width = positive_liquid_parameter(bank_width_m, :bank_width_m)
        longitudinal = positive_liquid_parameter(bank_longitudinal_pitch_m, :bank_longitudinal_pitch_m)
        transverse = positive_liquid_parameter(bank_transverse_pitch_m, :bank_transverse_pitch_m)
        if rows < 1 || per_row < 1 || transverse <= diameter
            throw(ArgumentError("bank needs at least one row and tube, and transverse pitch above the tube diameter"))
        end
        staggered = heat_exchanger_choice(bank_arrangement, (:inline, :staggered), "bank_arrangement") === :staggered
        if !staggered && longitudinal <= diameter
            throw(ArgumentError("inline bank needs longitudinal pitch above the tube diameter"))
        end
        a = transverse / diameter
        b = longitudinal / diameter
        c = sqrt((a / 2)^2 + b^2)
        frontal = per_row * transverse * width
        narrow = frontal * (a - 1) / a
        if staggered && b < sqrt(2a + 1) / 2
            narrow = frontal * 2 * (c - 1) / a
        end
        loss = heat_exchanger_choice(bank_loss_spec, (:martin, :euler), "bank_loss_spec")
        heat = heat_exchanger_choice(bank_heat_spec, (:martin, :colburn), "bank_heat_spec")
        volume = rows * longitudinal * frontal - rows * per_row * π * diameter^2 / 4 * width
        return HeatExchangerGeometry(kind, narrow, diameter, lam, tur, width, 0.0, loss,
            positive_liquid_parameter(euler_number, :euler_number), :aggregate_length, 0.0, 0.0, 64.0, heat,
            heat_exchanger_coefficients(bank_colburn_coefficients, "bank_colburn_coefficients"), 3.66, heat_lam,
            heat_tur, 0.0, rows, a, b, staggered, rows * per_row * π * diameter * width, fin_area, efficiency, fouling,
            volume, longitudinal, port_area)
    end
    area = positive_liquid_parameter(generic_flow_area_m2, :generic_flow_area_m2)
    heat_area = positive_liquid_parameter(generic_heat_area_m2, :generic_heat_area_m2)
    volume = positive_liquid_parameter(generic_volume_m3, :generic_volume_m3)
    diameter_h = 4 * volume / heat_area
    return HeatExchangerGeometry(kind, area, diameter_h, lam, tur, volume / area, 0.0, :loss_coefficient,
        positive_liquid_parameter(generic_loss_coefficient, :generic_loss_coefficient), :aggregate_length, 0.0, 0.0,
        64.0, :colburn, heat_exchanger_coefficients(generic_colburn_coefficients, "generic_colburn_coefficients"), 3.66,
        heat_lam, heat_tur, 0.0, 0, 0.0, 0.0, false, heat_area, fin_area, efficiency, fouling, volume, diameter_h,
        port_area)
end

# 열전달 면적 A = A_W + η A_F [m²].
heat_exchanger_geometry_area(model::HeatExchangerGeometry) = model.wall_area_m2 + model.fin_efficiency * model.fin_area_m2

heat_exchanger_port_area(model::HeatExchangerGeometry) = model.port_area_m2

# 두 체적 사이 전도의 한 쪽 저항 L_c/(k A_W) [K/W].
heat_exchanger_conduction_resistance(model::HeatExchangerGeometry, conductivity) =
    model.conduction_length_m / (conductivity * model.wall_area_m2)

# 2상 혼합 영역 Nu에 곱하는 수: 관은 1, 판은 면적 확대 계수 φ.
two_phase_mixture_multiplier(model::HeatExchangerGeometry) = 1.0

heat_exchanger_reynolds(model::HeatExchangerGeometry, mass_flow, viscosity) =
    abs(mass_flow) * model.hydraulic_diameter_m / (model.area_m2 * viscosity)

# Haaland 마찰 계수 (상대 거칠기 ε/D).
heat_exchanger_haaland(reynolds, relative_roughness) =
    (-1.8 * log(6.9 / reynolds + (relative_roughness / 3.7)^1.11) / log(10))^-2

# Gaddis–Gnielinski 관군 Hagen 수 Hg = ξ Re²/2 (부호 있는 Re).
# ξ_lam = 280π((√b − 0.6)² + 0.75)/(a^1.6 (4ab − π) Re) (엇갈림 좁은 대각이면 a 대신 c),
# 정렬 ξ_T = f_t/Re^(0.1 b/a), 엇갈림 ξ_T = f_t/Re^0.25.
function heat_exchanger_bank_hagen(model::HeatExchangerGeometry, reynolds)
    a = model.transverse_ratio
    b = model.longitudinal_ratio
    c = sqrt((a / 2)^2 + b^2)
    # |Re| 대신 √(Re² + 1)을 써서 Re = 0에서도 미분이 유한하다 (Re ≥ 100에서 차이 5e-5 이하).
    size = sqrt(reynolds^2 + 1)
    narrow = heat_exchanger_bank_narrow(model)
    laminar = 280π * ((sqrt(b) - 0.6)^2 + 0.75) / ((narrow ? c : a)^1.6 * (4a * b - π))
    if model.staggered
        factor = 2.5 + 1.2 / (a - 0.85)^1.08 + 0.4 * (b / a - 1)^3 - 0.01 * (a / b - 1)^3
        exponent = 0.25
    else
        factor = (0.22 + 1.2 * (1 - 0.94 / b)^0.6 / (a - 0.85)^1.3) * 10^(0.47 * (b / a - 1.5)) +
            0.03 * (a - 1) * (b - 1)
        exponent = 0.1 * b / a
    end
    blend = heat_exchanger_bank_blend(model, size)
    return (laminar * reynolds + factor * size^(1 - exponent) * reynolds * blend) / 2
end

# 엇갈림 관군에서 가장 좁은 틈이 대각선 방향인가 (b < √(2a + 1)/2).
heat_exchanger_bank_narrow(model::HeatExchangerGeometry) =
    model.staggered && model.longitudinal_ratio < sqrt(2 * model.transverse_ratio + 1) / 2

# 난류 항의 무게 1 − e^(−(Re + r₁)/r₂).
heat_exchanger_bank_blend(model::HeatExchangerGeometry, reynolds) =
    model.staggered ? 1 - exp(-(reynolds + 200) / 1000) : 1 - exp(-(reynolds + 1000) / 2000)

# 관이 10줄보다 적을 때 압력 손실에만 더하는 Hagen 수 (Gaddis–Gnielinski의 입구·출구 손실):
# ξ_n = φ (1/N_R − 1/10), φ = 1/a² (대각선 틈이 좁으면 (2(c − 1)/(a(a − 1)))²). Simscape 기록과 1e-3 안에서 같다.
function heat_exchanger_bank_row_hagen(model::HeatExchangerGeometry, reynolds)
    a = model.transverse_ratio
    if heat_exchanger_bank_narrow(model)
        c = sqrt((a / 2)^2 + model.longitudinal_ratio^2)
        contraction = (2 * (c - 1) / (a * (a - 1)))^2
    else
        contraction = 1 / a^2
    end
    size = sqrt(reynolds^2 + 1)
    return contraction * max(1 / model.rows - 0.1, 0) * size * reynolds * heat_exchanger_bank_blend(model, size) / 2
end

"""
    heat_exchanger_pressure_loss(model::HeatExchangerGeometry, mass_flow, density, viscosity)

쪽 전체 압력 손실 Δp(ṁ) [Pa]다 (부호는 ṁ와 같다). 인터페이스는 반씩 각 포트 유량에 건다. 식은 `HeatExchangerGeometry`.
"""
function heat_exchanger_pressure_loss(model::HeatExchangerGeometry, mass_flow, density, viscosity)
    area = model.area_m2
    diameter = model.hydraulic_diameter_m
    dynamic = mass_flow * abs(mass_flow) / (2 * density * area^2)
    if model.kind === :bank
        if model.loss_spec === :martin
            reynolds = mass_flow * diameter / (area * viscosity)
            # Δp = ξ N ρ w² (= 2 Hg μ² N/(ρ D²)): Simscape 기록은 VDI의 1/2이 없는 꼴에 맞는다.
            hagen = heat_exchanger_bank_hagen(model, reynolds) + heat_exchanger_bank_row_hagen(model, reynolds)
            return 2 * viscosity^2 * model.rows * hagen / (density * diameter^2)
        end
        laminar_flow = viscosity * area / diameter
        return model.rows * model.loss_coefficient * mass_flow * sqrt(mass_flow^2 + laminar_flow^2) /
            (2 * density * area^2)
    end
    reynolds = heat_exchanger_reynolds(model, mass_flow, viscosity)
    x = clamp((reynolds - model.laminar_reynolds) / (model.turbulent_reynolds - model.laminar_reynolds), 0, 1)
    weight = x^2 * (3 - 2x)
    laminar_flow = model.laminar_reynolds * viscosity * area / diameter
    if model.kind === :tubes && model.loss_spec === :loss_coefficient
        laminar_flow = viscosity * area / diameter
        return model.loss_coefficient * mass_flow * sqrt(mass_flow^2 + laminar_flow^2) / (2 * density * area^2)
    end
    if model.kind === :generic
        laminar = model.loss_coefficient * laminar_flow * mass_flow / (2 * density * area^2)
        return (1 - weight) * laminar + weight * model.loss_coefficient * dynamic
    end
    friction = heat_exchanger_haaland(max(reynolds, 1.0), model.relative_roughness)
    if model.local_loss_spec === :aggregate_length
        length = model.length_m + model.added_length_m
        turbulent = friction * length / diameter * dynamic
    else
        length = model.length_m
        turbulent = (friction * length / diameter + model.local_loss_coefficient) * dynamic
    end
    laminar = model.shape_factor * viscosity * length * mass_flow / (2 * density * area * diameter^2)
    return (1 - weight) * laminar + weight * turbulent
end

# 열전달 계수가 유량 0 근처에서 쓰는 Reynolds 수 바닥값.
const HEAT_EXCHANGER_REYNOLDS_THRESHOLD = 10.0

"""
    heat_exchanger_heat_coefficient(model::HeatExchangerGeometry, mass_flow, viscosity, conductivity, prandtl)

열전달 계수 U = Nu k/D [W/(m²·K)] (하한 1)다. 식은 `HeatExchangerGeometry`.
"""
function heat_exchanger_heat_coefficient(model::HeatExchangerGeometry, mass_flow, viscosity, conductivity, prandtl)
    reynolds = sqrt(heat_exchanger_reynolds(model, mass_flow, viscosity)^2 + HEAT_EXCHANGER_REYNOLDS_THRESHOLD^2)
    a, b, c = model.colburn_coefficients
    if model.heat_spec === :colburn
        nusselt = a * reynolds^b * prandtl^c
    elseif model.heat_spec === :martin
        ratio_a = model.transverse_ratio
        ratio_b = model.longitudinal_ratio
        hagen = heat_exchanger_bank_hagen(model, reynolds)
        if model.staggered
            ratio_c = sqrt((ratio_a / 2)^2 + ratio_b^2)
            shape = ratio_b >= 1 ? 4ratio_a / π - 1 : 4ratio_a * ratio_b / π - 1
            nusselt = 0.404 * (0.92 * hagen * prandtl * shape / ratio_c)^(1 / 3)
        else
            leveque = 1.18 * hagen * prandtl * (4ratio_a / π - 1) / ratio_b
            nusselt = 0.404 * leveque^(1 / 3) * ((reynolds + 1) / (reynolds + 1000))^0.1
        end
    else
        x = clamp((reynolds - model.heat_laminar_reynolds) /
            (model.heat_turbulent_reynolds - model.heat_laminar_reynolds), 0, 1)
        weight = x^2 * (3 - 2x)
        turbulent_reynolds = max(reynolds, 1001.0)
        friction = heat_exchanger_haaland(turbulent_reynolds, model.heat_relative_roughness)
        turbulent = friction / 8 * (turbulent_reynolds - 1000) * prandtl /
            (1 + 12.7 * sqrt(friction / 8) * (prandtl^(2 / 3) - 1))
        nusselt = (1 - weight) * model.laminar_nusselt + weight * turbulent
    end
    return max(nusselt * conductivity / model.hydraulic_diameter_m, 1.0)
end

# 열액체 인터페이스 훅: 풍상 문턱 ṁ_th = 2 μ S/D_h, Newton 기준 유량 Re_lam μ S/D_h.
function tl_interface_threshold(component::ThermalLiquidHeatExchangerInterface{HeatExchangerGeometry}, viscosity)
    model = component.flow
    return 2 * viscosity * model.area_m2 / model.hydraulic_diameter_m
end

"""
    HeatExchangerTLMA

열교환기 (TL-MA)다 (`HeatExchangerTLMA(; ...)`로 만든다). 포트는 (A1, A1 에너지, B1, B1 에너지,
A2 셋, B2 셋), 상태는 열액체 (p, T)와 습공기 (p, T, x_w), 출력은 (Q1 [W], Q2 [W], W [kg/s])다.
Q1은 열액체로, Q2는 습공기로 들어가는 열, W는 응결 유량 (벽 + 체적)이다. 식은 파일 머리말을 본다.
"""
struct HeatExchangerTLMA <: Component
    liquid::ThermalLiquidHeatExchangerInterface{HeatExchangerGeometry}
    air_geometry::HeatExchangerGeometry
    flow_arrangement::Symbol
    cross_flow_arrangement::Symbol
    wall_resistance_K_W::Float64
    saturation_humidity::Float64
    condensation_time_constant_s::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    humidity_spec::Symbol
    initial_humidity::Float64
    air::MoistAirProperties
end

"""
    HeatExchangerTLMA(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_mixed, wall_resistance_K_W=0,
        liquid=(;), air=(;), liquid_initial_pressure_Pa=101325, liquid_initial_temperature_K=293.15,
        saturation_humidity=1, condensation_time_constant_s=1e-3, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, humidity_spec=:relative_humidity, initial_humidity=0.5)

열교환기 (TL-MA)다. `liquid`, `air`는 쪽마다 `heat_exchanger_geometry`의 키워드다. 기본값은 Simscape 블록과 같다:
열액체는 관 안 흐름 (25관, 지름 0.05 m, 길이 1 m), 습공기는 정렬 관군 (5 × 5, 피치 0.15 m).
`cross_flow_arrangement`의 첫 글자는 열액체, 둘째는 습공기다 (`:unmixed_mixed` = 열액체 섞이지 않음).
"""
function HeatExchangerTLMA(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_mixed, wall_resistance_K_W=0,
        liquid=(;), air=(;), liquid_initial_pressure_Pa=101325, liquid_initial_temperature_K=293.15,
        saturation_humidity=1, condensation_time_constant_s=1e-3, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, humidity_spec=:relative_humidity, initial_humidity=0.5)
    liquid_geometry = heat_exchanger_geometry(; liquid...)
    air_geometry = heat_exchanger_geometry(; flow_geometry=:bank, air...)
    if liquid_geometry.kind === :bank && air_geometry.kind === :bank
        throw(ArgumentError("both sides cannot be tube banks"))
    end
    interface = ThermalLiquidHeatExchangerInterface(liquid_geometry, liquid_geometry.volume_m3, 0.0,
        positive_liquid_parameter(liquid_initial_pressure_Pa, :liquid_initial_pressure_Pa),
        positive_liquid_parameter(liquid_initial_temperature_K, :liquid_initial_temperature_K), DEFAULT_THERMAL_LIQUID)
    resistance = Float64(wall_resistance_K_W)
    if resistance < 0
        throw(ArgumentError("wall_resistance_K_W must be nonnegative"))
    end
    return HeatExchangerTLMA(interface, air_geometry,
        heat_exchanger_choice(flow_arrangement, HEAT_EXCHANGER_TL_MA_ARRANGEMENTS, "flow_arrangement"),
        heat_exchanger_choice(cross_flow_arrangement, ENTU_CROSS_ARRANGEMENTS, "cross_flow_arrangement"), resistance,
        positive_liquid_parameter(saturation_humidity, :saturation_humidity),
        positive_liquid_parameter(condensation_time_constant_s, :condensation_time_constant_s),
        positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa),
        positive_liquid_parameter(initial_temperature_K, :initial_temperature_K), Symbol(humidity_spec),
        Float64(initial_humidity), DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::HeatExchangerTLMA, port_parameters)
    liquid = with_domain_parameters(component.liquid, (port_parameters[1:4]..., nothing))
    air = port_parameters[5]
    if component.initial_pressure_Pa < air.minimum_pressure_Pa
        throw(ArgumentError("HeatExchangerTLMA initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return HeatExchangerTLMA(liquid, component.air_geometry, component.flow_arrangement,
        component.cross_flow_arrangement, component.wall_resistance_K_W,
        component.saturation_humidity, component.condensation_time_constant_s, component.initial_pressure_Pa,
        component.initial_temperature_K, component.humidity_spec, component.initial_humidity, air)
end

port_domains(::HeatExchangerTLMA) = (TL_TWO_PORTS..., MOIST_AIR_TWO_PORTS...)
port_node_suffixes(::HeatExchangerTLMA) = (TL_TWO_PORT_SUFFIXES..., MOIST_AIR_TWO_PORT_SUFFIXES...)
port_parameter_group(::HeatExchangerTLMA, port) = port <= 4 ? 1 : 2
component_states(::HeatExchangerTLMA) = 5
component_internals(::HeatExchangerTLMA) = 15
component_outputs(::HeatExchangerTLMA) = 3
has_state_dependent_coefficients(::HeatExchangerTLMA) = true
is_linear(::HeatExchangerTLMA) = false

function initial_states(component::HeatExchangerTLMA)
    humidity = moist_air_specific_humidity(component.air, component.initial_pressure_Pa,
        component.initial_temperature_K, component.humidity_spec, component.initial_humidity;
        saturation_humidity=component.saturation_humidity)
    return vcat(initial_states(component.liquid),
        [component.initial_pressure_Pa, component.initial_temperature_K, humidity])
end

initial_internals(component::HeatExchangerTLMA) =
    vcat(initial_internals(component.liquid), component.liquid.initial_temperature_K, zeros(7))

# 열액체 인터페이스의 LocalView: 포트 1–4와 T_H 열 (내부 8), 내부 1–7, 상태 1–2.
function tl_ma_liquid_view(view)
    nodes = [port_node(view, k) for k in 1:4]
    push!(nodes, view.internals[8])
    return LocalView(nodes, view.internals[1:7], view.states[1:2], 1:0, 1:2, 1:0)
end

# 습공기 쪽 LocalView: 포트 절점 6개 (A2 p, T, x_w, B2 p, T, x_w), 내부 7개 (포트마다 ṁ, Φ, ṁ_w, 그리고 Q),
# 상태 3개 (p, T, x_w). 이 부품은 포트 5–10, 내부 9–15, 상태 3–5다.
function tl_ma_air_view(view)
    nodes = [port_node(view, 4 + k) for k in 1:6]
    return LocalView(nodes, view.internals[9:15], view.states[3:5], 1:0, 1:0, 1:0)
end

# 습공기 쪽 뷰에서 포트 k (1 = A, 2 = B)의 내부 열 (ṁ, Φ, ṁ_w)의 offset 번째.
ma_side_column(view, k, offset) = view.internals[3 * (k - 1) + offset]

# 습공기 쪽 뷰의 열 Q 열 (습공기로 들어가는 열).
ma_side_heat_column(view) = view.internals[7]

function limit_newton_step!(component::HeatExchangerTLMA, view, point, step)
    limit_newton_step!(component.liquid, tl_ma_liquid_view(view), point, step)
    ma_side_limit_step!(tl_ma_air_view(view), step)
    return nothing
end

# 습공기 포트 절점의 온도와 습도 걸음을 자른다.
function ma_side_limit_step!(view, step)
    for k in 1:2
        clip_newton_step!(step, port_node(view, 3k - 1), TL_NEWTON_TEMPERATURE_STEP_K)
        clip_newton_step!(step, port_node(view, 3k), MOIST_AIR_NEWTON_HUMIDITY_STEP)
    end
    return nothing
end

"""
    newton_step_scale(component::HeatExchangerTLMA, view, p, step)

열액체 인터페이스의 비율과, 습공기 포트 유량 걸음을 |ṁ − s Δṁ| ≤ max(4|ṁ|, ṁ_ref)로 줄이는 비율 중 작은 값이다.
ṁ_ref = Re_lam μ_I S/D다. 해는 바뀌지 않는다.
"""
function newton_step_scale(component::HeatExchangerTLMA, view, p, step)
    scale = newton_step_scale(component.liquid, tl_ma_liquid_view(view), p, step)
    return min(scale, ma_side_step_scale(component.air, component.air_geometry, tl_ma_air_view(view), p, step))
end

"""
    ma_side_step_scale(air, model, view, p, step)

습공기 쪽 포트 유량 걸음을 |ṁ − s Δṁ| ≤ max(4|ṁ|, ṁ_ref)로 줄이는 비율이다 (ṁ_ref = Re_lam μ_I S/D).
"""
function ma_side_step_scale(air, model, view, p, step)
    scale = 1.0
    temperature = clamp(state(p, view, 2), air.minimum_temperature_K, air.maximum_temperature_K)
    humidity = clamp(state(p, view, 3), 0.0, 1.0)
    viscosity = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s, temperature,
        humidity)
    reference = model.laminar_reynolds * viscosity * model.area_m2 / model.hydraulic_diameter_m
    for k in 1:2
        column = ma_side_column(view, k, 1)
        mass_flow = p.z[column]
        flow_step = step[column]
        limit = max(4 * abs(mass_flow), reference)
        next_flow = mass_flow - flow_step
        if abs(next_flow) > limit
            target = next_flow > 0 ? limit : -limit
            scale = min(scale, (mass_flow - target) / flow_step)
        end
    end
    return scale
end

# 습공기 물성 묶음 (c_p, μ, k, Pr).
tl_ma_air_properties(air, T, x_w) = moist_air_pipe_properties(air, T, x_w)

function tl_ma_liquid_properties(fluid, T, p)
    specific_heat = tl_specific_heat(fluid, T, p).value
    viscosity = tl_dynamic_viscosity(fluid, T, p).value
    conductivity = tl_conductivity(fluid, T, p).value
    return specific_heat, viscosity, conductivity, specific_heat * viscosity / conductivity
end

# 습공기 엔탈피 h_a(T) + W (h_w(T) + Δh_vap,ref) [J/kg 건조 공기] (응결 잠열 포함, W = x_w/(1 − x_w)).
tl_ma_dry_basis_enthalpy(air, T, x_w) = dry_air_enthalpy(air, T) +
    moist_air_humidity_ratio(x_w) * (water_vapor_enthalpy(air, T) + air.phase_change_reference_enthalpy_J_kg)

tl_ma_saturated_enthalpy(air, p, T, saturation_humidity) =
    tl_ma_dry_basis_enthalpy(air, T, saturation_specific_humidity(air, p, T, saturation_humidity))

"""
    tl_ma_wet_state(air, p, T, x_w, saturation_humidity) -> (T_wb, c_eq)

습공기 상태 (T [K], 비습도 x_w)와 엔탈피 [J/kg 건조 공기]가 같은 포화 습공기의 온도 T_wb [K]와 등가 비열
c_eq = (1 − x_w) ∂h_s/∂T [J/(kg·K)]다. Simscape 기록의 T_wb와 1e-4 K 안에서 같다. RH_ws < 1이면 T_wb가 T보다 클 수 있다.
"""
function tl_ma_wet_state(air, p, T, x_w, saturation_humidity)
    enthalpy = tl_ma_dry_basis_enthalpy(air, T, x_w)
    lower = air.minimum_temperature_K
    # 끓는점 (포화 비습도 1)에 가까운 쪽은 엔탈피가 끝없이 크므로 위 끝으로 둔다.
    too_warm(temperature) = saturation_specific_humidity(air, p, temperature, saturation_humidity) > 0.99 ||
        tl_ma_saturated_enthalpy(air, p, temperature, saturation_humidity) > enthalpy
    upper = min(T + TL_MA_WET_BULB_RISE_K, air.maximum_temperature_K)
    for _ in 1:TL_MA_WET_BULB_ITERATIONS
        middle = (lower + upper) / 2
        if too_warm(middle)
            upper = middle
        else
            lower = middle
        end
    end
    wet_bulb = (lower + upper) / 2
    step = 1e-3
    slope = (tl_ma_saturated_enthalpy(air, p, wet_bulb + step, saturation_humidity) -
             tl_ma_saturated_enthalpy(air, p, wet_bulb - step, saturation_humidity)) / (2 * step)
    return wet_bulb, dry_air_mass_fraction(x_w) * slope
end

# T_wb 이분법: 찾는 범위의 위 끝 T + 50 K (RH_ws < 1), 횟수 (폭 약 100 K에서 1e-13 K).
const TL_MA_WET_BULB_RISE_K = 50.0
const TL_MA_WET_BULB_ITERATIONS = 50

# 열용량률에 더하는 바닥값 c₀ = (k_1 S_1/D_1 + k_2 S_2/D_2)/2 [W/K]. NTU와 C_r에만 들어간다.
heat_exchanger_capacity_floor(model_1, conductivity_1, model_2, conductivity_2) =
    (conductivity_1 * model_1.area_m2 / model_1.hydraulic_diameter_m +
     conductivity_2 * model_2.area_m2 / model_2.hydraulic_diameter_m) / 2

# ε (NTU, C_r)과 C_min. side_1_minimum: 열액체가 C_min인가.
function tl_ma_effectiveness(component::HeatExchangerTLMA, conductance, capacity_1, capacity_2, floor)
    side_1_minimum = capacity_1 < capacity_2
    smaller = min(capacity_1, capacity_2)
    larger = max(capacity_1, capacity_2)
    ntu = conductance / (smaller + floor)
    ratio = (smaller + floor) / (larger + floor)
    arrangement = component.flow_arrangement
    if arrangement === :parallel
        effectiveness = entu_parallel_flow(ntu, ratio)
    elseif arrangement === :counter
        effectiveness = entu_counter_flow(ntu, 0.999 * ratio)
    else
        effectiveness = entu_cross_flow(ntu, ratio, component.cross_flow_arrangement, side_1_minimum)
    end
    return effectiveness, smaller, ntu, ratio
end

"""
    tl_ma_heat(component, liquid_flow, liquid_inlet_K, liquid_K, liquid_Pa, air_flow, air_inlet_K, air_inlet_x,
        air_K, air_x, air_Pa) -> NamedTuple

열액체에서 습공기로 가는 열 Q [W]와 벽 응결 ṁ_cond [kg/s], 벽 온도, ε, NTU, C_r, 습윤 여부를 돌려준다.
입구 (풍상)와 체적 상태로 계산한다. 식은 파일 머리말을 본다.
"""
function tl_ma_heat(component::HeatExchangerTLMA, liquid_flow, liquid_inlet_K, liquid_K, liquid_Pa, air_flow,
        air_inlet_K, air_inlet_x, air_K, air_x, air_Pa)
    fluid = component.liquid.fluid
    air = component.air
    liquid_model = component.liquid.flow
    air_model = component.air_geometry
    saturation = component.saturation_humidity
    # 물성: 입구와 체적의 평균.
    inlet_1 = tl_ma_liquid_properties(fluid, liquid_inlet_K, liquid_Pa)
    volume_1 = tl_ma_liquid_properties(fluid, liquid_K, liquid_Pa)
    cp_1, mu_1, k_1, pr_1 = map((u, v) -> (u + v) / 2, inlet_1, volume_1)
    inlet_2 = tl_ma_air_properties(air, air_inlet_K, air_inlet_x)
    volume_2 = tl_ma_air_properties(air, air_K, air_x)
    cp_2, mu_2, k_2, pr_2 = map((u, v) -> (u + v) / 2, inlet_2, volume_2)
    u_1 = heat_exchanger_heat_coefficient(liquid_model, liquid_flow, mu_1, k_1, pr_1)
    u_2 = heat_exchanger_heat_coefficient(air_model, air_flow, mu_2, k_2, pr_2)
    area_1 = heat_exchanger_geometry_area(liquid_model)
    area_2 = heat_exchanger_geometry_area(air_model)
    fouling = liquid_model.fouling_m2K_W / area_1 + component.wall_resistance_K_W + air_model.fouling_m2K_W / area_2
    liquid_resistance = 1 / (u_1 * area_1) + liquid_model.fouling_m2K_W / area_1
    floor = heat_exchanger_capacity_floor(liquid_model, k_1, air_model, k_2)
    capacity_1 = abs(liquid_flow) * cp_1
    capacity_2 = abs(air_flow) * cp_2

    # 건조 계산.
    conductance = 1 / (1 / (u_1 * area_1) + fouling + 1 / (u_2 * area_2))
    effectiveness, smaller, ntu, ratio = tl_ma_effectiveness(component, conductance, capacity_1, capacity_2, floor)
    heat = effectiveness * smaller * (liquid_inlet_K - air_inlet_K)
    wet = false
    # 습윤 계산: 입구 T_wb와 등가 비열 (입구와 체적의 평균).
    wet_bulb, inlet_equivalent = tl_ma_wet_state(air, air_Pa, air_inlet_K, air_inlet_x, saturation)
    _, volume_equivalent = tl_ma_wet_state(air, air_Pa, air_K, air_x, saturation)
    equivalent = (inlet_equivalent + volume_equivalent) / 2
    wet_u_2 = u_2 * equivalent / cp_2
    wet_conductance = 1 / (1 / (u_1 * area_1) + fouling + 1 / (wet_u_2 * area_2))
    wet_effectiveness, wet_smaller, wet_ntu, wet_ratio = tl_ma_effectiveness(component, wet_conductance, capacity_1,
        abs(air_flow) * equivalent, floor)
    wet_heat = wet_effectiveness * wet_smaller * (liquid_inlet_K - wet_bulb)
    if wet_heat < heat
        heat = wet_heat
        effectiveness = wet_effectiveness
        ntu = wet_ntu
        ratio = wet_ratio
        wet = true
    end
    # 두 체적 사이 전도.
    conduction_resistance = liquid_model.conduction_length_m / (k_1 * liquid_model.wall_area_m2) + fouling +
        air_model.conduction_length_m / (k_2 * air_model.wall_area_m2)
    total = heat + (liquid_K - air_K) / conduction_resistance

    # 벽 응결 (습윤일 때만).
    wall_K = (liquid_inlet_K + liquid_K) / 2 - heat * liquid_resistance
    condensation = 0.0
    if wet && abs(air_flow) > 0
        inlet_ratio = moist_air_humidity_ratio(air_inlet_x)
        wall_ratio = moist_air_humidity_ratio(chamber_saturation_humidity(air, air_Pa, wall_K, saturation))
        if wall_ratio < inlet_ratio
            air_ntu = u_2 * area_2 / (abs(air_flow) * cp_2)
            condensation = dry_air_mass_fraction(air_inlet_x) * abs(air_flow) * (inlet_ratio - wall_ratio) *
                (1 - exp(-air_ntu))
        end
    end
    return (heat_W=total, condensation_kg_s=condensation, wall_temperature_K=wall_K, effectiveness=effectiveness,
        ntu=ntu, ratio=ratio, wet=wet)
end

# 풍상 무게와 습공기 입구 (T, x_w).
function ma_side_inlet(air, model, air_flow, temperature_a, humidity_a, temperature_b, humidity_b, air_K, air_x)
    viscosity = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s, air_K, air_x)
    threshold = 2 * viscosity * model.area_m2 / model.hydraulic_diameter_m
    weight = heat_exchanger_upwind_weight(air_flow, threshold)
    return weight * temperature_a + (1 - weight) * temperature_b, weight * humidity_a + (1 - weight) * humidity_b
end

# 습공기 쪽 열 계산에 쓰는 z 열: ṁ_A, T_A, x_A, T_B, x_B.
ma_side_heat_columns(view) = (ma_side_column(view, 1, 1), port_node(view, 2), port_node(view, 3), port_node(view, 5),
    port_node(view, 6))

# 열 계산에 쓰는 z 열: ṁ_A1, T_H1, ṁ_A2, T_A2, x_A2, T_B2, x_B2.
tl_ma_heat_columns(view) = (view.internals[1], view.internals[8], ma_side_heat_columns(tl_ma_air_view(view))...)

function tl_ma_heat_at(component::HeatExchangerTLMA, view, point, values)
    air_inlet_K, air_inlet_x = ma_side_inlet(component.air, component.air_geometry, values[3], values[4], values[5],
        values[6], values[7], state(point, view, 4), state(point, view, 5))
    return tl_ma_heat(component, values[1], values[2], state(point, view, 2), state(point, view, 1), values[3],
        air_inlet_K, air_inlet_x, state(point, view, 4), state(point, view, 5), state(point, view, 3))
end

function tl_ma_heat_result(component::HeatExchangerTLMA, view, point)
    columns = tl_ma_heat_columns(view)
    return tl_ma_heat_at(component, view, point, map(column -> point.z[column], columns))
end

"""
    ma_side_ports!(residual, jacobian, air, model, view, point)

습공기 쪽 포트 두 개의 식이다: 운동량 p_X − p_I − Δp(ṁ_X)/2 = 0, 포트 대류 (에너지, 수증기). view는 습공기 쪽 뷰다.
"""
function ma_side_ports!(residual, jacobian, air, model, view, point)
    pressure_I = state(point, view, 1)
    temperature_I = state(point, view, 2)
    humidity_I = state(point, view, 3)
    density_I = pressure_I / (moist_air_gas_constant(air, humidity_I) * temperature_I)
    viscosity_I = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s, temperature_I,
        humidity_I)
    port_area = model.port_area_m2
    for k in 1:2
        first = 3k - 2
        rows = (ma_side_column(view, k, 1), ma_side_column(view, k, 2), ma_side_column(view, k, 3))
        columns = (port_node(view, first), port_node(view, first + 1), port_node(view, first + 2), rows...)
        values = (across(point, view, first), across(point, view, first + 1), across(point, view, first + 2),
            point.z[rows[1]], point.z[rows[2]], point.z[rows[3]])
        variables = seed_duals(values)
        mass_flow = variables[4]
        add_flow!(residual, view, first, mass_flow.value)
        add_flow!(residual, view, first + 1, variables[5].value)
        add_flow!(residual, view, first + 2, variables[6].value)
        for j in 1:3
            add_jacobian!(jacobian, port_node(view, first + j - 1), rows[j], 1.0)
        end
        momentum = variables[1] - pressure_I - heat_exchanger_pressure_loss(model, mass_flow, density_I, viscosity_I) / 2
        inner_total_enthalpy = moist_air_inner_total_enthalpy(air, pressure_I, temperature_I, humidity_I, mass_flow,
            port_area)
        energy, vapor = moist_air_port_convection(air, port_area, variables[1], variables[2], variables[3], mass_flow,
            variables[5], variables[6], inner_total_enthalpy, moist_air_fraction(humidity_I))
        stamp_dual_rows!(residual, jacobian, rows, columns, (momentum, energy, vapor))
    end
    return nothing
end

function evaluate!(residual, jacobian, component::HeatExchangerTLMA, view, point, mode)
    evaluate!(residual, jacobian, component.liquid, tl_ma_liquid_view(view), point, mode)
    ma_side_ports!(residual, jacobian, component.air, component.air_geometry, tl_ma_air_view(view), point)

    # 열: T_H1 절점 행 (열액체로 들어가는 열 + Q = 0)과 Q 행 (Q_2 − Q = 0). 기울기는 중앙 차분.
    heat_columns = tl_ma_heat_columns(view)
    values = collect(map(column -> point.z[column], heat_columns))
    heat = tl_ma_heat_at(component, view, point, values).heat_W
    node_row = view.internals[8]
    heat_row = view.internals[15]
    residual[node_row] += heat
    residual[heat_row] += point.z[heat_row] - heat
    add_jacobian!(jacobian, heat_row, heat_row, 1.0)
    for (j, column) in enumerate(heat_columns)
        value = values[j]
        delta = 1e-6 * max(abs(value), j == 1 || j == 3 ? 1e-3 : 1.0)
        values[j] = value + delta
        upper = tl_ma_heat_at(component, view, point, values).heat_W
        values[j] = value - delta
        lower = tl_ma_heat_at(component, view, point, values).heat_W
        values[j] = value
        slope = (upper - lower) / (2 * delta)
        add_jacobian!(jacobian, node_row, column, slope)
        add_jacobian!(jacobian, heat_row, column, -slope)
    end
    return nothing
end

# 체적 응결과 벽 응결 [kg/s], 그 에너지 [W]. view는 습공기 쪽 뷰, wall은 벽 응결 [kg/s]과 벽 온도 [K].
function ma_side_condensation(air, model, saturation_humidity, time_constant_s, view, point, wall_kg_s, wall_K)
    pressure_I = state(point, view, 1)
    temperature_I = state(point, view, 2)
    humidity_I = state(point, view, 3)
    volume = moist_air_condensation_rate(air, model.volume_m3, saturation_humidity, time_constant_s, pressure_I,
        temperature_I, humidity_I)
    energy = volume * condensed_water_enthalpy(air, temperature_I) + wall_kg_s * condensed_water_enthalpy(air, wall_K)
    return volume, wall_kg_s, energy
end

function tl_ma_condensation(component::HeatExchangerTLMA, view, point)
    result = tl_ma_heat_result(component, view, point)
    return ma_side_condensation(component.air, component.air_geometry, component.saturation_humidity,
        component.condensation_time_constant_s, tl_ma_air_view(view), point, result.condensation_kg_s,
        result.wall_temperature_K)
end

# 습공기 체적 (p, T, x_w)의 시간 미분. 응결 (체적 + 벽)과 그 에너지를 뺀다.
function ma_side_derivatives!(dx, air, model, view, point, condensation)
    volume_condensation, wall_condensation, removed_energy = condensation
    removed = volume_condensation + wall_condensation
    mass_inflow = point.z[ma_side_column(view, 1, 1)] + point.z[ma_side_column(view, 2, 1)]
    energy_inflow = point.z[ma_side_column(view, 1, 2)] + point.z[ma_side_column(view, 2, 2)] +
        point.z[ma_side_heat_column(view)]
    vapor_inflow = point.z[ma_side_column(view, 1, 3)] + point.z[ma_side_column(view, 2, 3)]
    pressure_rate, temperature_rate, humidity_rate = moist_air_volume_rates(air, model.volume_m3, state(point, view, 1),
        state(point, view, 2), state(point, view, 3), mass_inflow - removed, energy_inflow - removed_energy,
        vapor_inflow - removed)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    dx[view.states[3]] = humidity_rate
    return nothing
end

function state_derivatives!(dx, component::HeatExchangerTLMA, view, point, mode)
    state_derivatives!(dx, component.liquid, tl_ma_liquid_view(view), point, mode)
    ma_side_derivatives!(dx, component.air, component.air_geometry, tl_ma_air_view(view), point,
        tl_ma_condensation(component, view, point))
    return nothing
end

function component_outputs!(y, component::HeatExchangerTLMA, view, point, mode)
    heat = point.z[view.internals[15]]
    volume_condensation, wall_condensation, _ = tl_ma_condensation(component, view, point)
    y[view.outputs[1]] = -heat
    y[view.outputs[2]] = heat
    y[view.outputs[3]] = volume_condensation + wall_condensation
    return nothing
end
