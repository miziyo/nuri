# 작업 508c: 판 열교환기 (TL-TL) (Plate Heat Exchanger (TL-TL)).
# 원본은 보호된 .sscp다. 식은 MathWorks 공개 문서와 PC Simscape 블랙박스 기록 (2026-12-23)으로 맞췄다
# (docs/tasks/508c-plate-heat-exchanger.md).
#
# 구조는 508a 열교환기 (TL-TL)와 같다: 쪽마다 열교환기 인터페이스 (TL) 하나 + E-NTU 열전달 하나.
# 다른 점은 쪽 유동 모델 (`PlateFlowModel`), 고정 유동 배열, 두 노드 사이 전도다.
# - 기하: 판 N장, 길이 L, 폭 W, 판 간격 b. 쪽 부피 V = (N + 1)/2 · b L W, 유로 면적 S = (N + 1)/2 · b W,
#   전열 면적 A = φ N L W (쪽마다), 수력 지름 D = 2b/φ.
#   쉐브론 기하에서 φ = (1 + √(1 + X²) + 4 √(1 + X²/2)) / 6, X = π (깊이/피치 비).
# - 물성: ρ̄, μ̄, k̄, c̄_p, Pr̄는 열 포트 (입구) 온도와 노드 온도 물성의 평균 (노드 압력). Re = |ṁ| D / (μ̄ S).
# - 압력 손실 (포트마다 Δp/2): 아래 `heat_exchanger_pressure_loss`.
# - 열전달 계수 U = Nu k̄ / D, Re* = √(Re² + 10²). Colburn Nu = a Re*^b Pr^c, Martin Nu = c₁ (f Re*² sin 2β)^c₂ Pr^c₃.
# - 1/UA = 1/(U₁A) + F₁/A + R_w + F₂/A + 1/(U₂A), R_w = t / (N L W k_p) (켤 때). ε는 고른 배열 식
#   (흐름 방향과 상관없음). 두 노드 사이 전도 (T_I1 − T_I2)/R_c를 더한다 (`PlateHeatTransfer`).

"""
    PlateHeatTransfer

판 열교환기의 열전달이다. E-NTU 열전달 (`ENTUHeatTransfer`)에 두 쪽 노드 사이 전도를 더한다:
Q₁ = −k (T_H1 − T_H2) − (T_I1 − T_I2) / R_c, R_c = δ/(k̄₁ A) + F₁/A + R_w + F₂/A + δ/(k̄₂ A).
전도 두께 δ = D = 2b/φ, k̄_i는 열 포트 (입구) 온도와 노드 온도의 열전도율 평균이다.
문서는 전도를 무시해도 된다고 하지만 PC 기록에서 기본 조건 Q의 약 30 %다 (δ, k̄는 기록에 맞춘 값).
"""
struct PlateHeatTransfer
    entu::ENTUHeatTransfer
    conduction_length_m::Float64
    area_m2::Float64
end

heat_exchanger_transfer_conductance(transfer::PlateHeatTransfer, signals_1, signals_2) =
    entu_conductance(transfer.entu, signals_1..., signals_2...).conductance_W_K

"""
    plate_conduction_conductance(transfer, conductivities)

노드 사이 전도 컨덕턴스 1/R_c [W/K]다. `conductivities` = (k̄₁, k̄₂) [W/(m·K)].
"""
function plate_conduction_conductance(transfer::PlateHeatTransfer, conductivities)
    entu = transfer.entu
    area = transfer.area_m2
    resistance = entu.wall_resistance_K_W
    for i in 1:2
        resistance += transfer.conduction_length_m / (conductivities[i] * area) + entu.fouling_m2K_W[i] / area
    end
    return 1 / resistance
end

function add_heat_exchanger_conduction!(residual, jacobian, transfer::PlateHeatTransfer, component, side_views,
        point)
    sides = (component.side_1, component.side_2)
    temperatures = map(i -> state(point, side_views[i], 2), (1, 2))
    # k̄_i = (k(T_H,i, p_I) + k(T_I,i, p_I)) / 2. T_H,i는 내부 미지수, T_I,i는 상태다.
    port_conductivities = map((1, 2)) do i
        tl_conductivity(sides[i].fluid, point.z[side_views[i].nodes[5]], state(point, side_views[i], 1))
    end
    node_conductivities = map(i -> tl_conductivity(sides[i].fluid, temperatures[i], state(point, side_views[i], 1)),
        (1, 2))
    conductivities = map(i -> (port_conductivities[i].value + node_conductivities[i].value) / 2, (1, 2))
    conductance = plate_conduction_conductance(transfer, conductivities)
    difference = temperatures[1] - temperatures[2]
    flow = conductance * difference
    rows = (side_views[1].nodes[5], side_views[2].nodes[5])
    signs = (1.0, -1.0)
    for (row, sign) in zip(rows, signs)
        residual[row] += sign * flow
        for i in 1:2
            # ∂G/∂k̄_i = G² δ / (k̄_i² A), ∂k̄_i/∂T_H,i = (∂k/∂T)/2.
            slope = conductance^2 * transfer.conduction_length_m / (conductivities[i]^2 * transfer.area_m2) *
                    port_conductivities[i].slope_T / 2
            add_jacobian!(jacobian, row, rows[i], sign * slope * difference)
        end
    end
    return nothing
end

# E-NTU 바닥 열용량 c₀ = 1/Σ 1/(0.1 h_min A)의 h_min [W/(m²·K)]. PC 기록의 C_r에서 c₀ ≈ 2.35 W/K (기본 기하).
const PLATE_MINIMUM_COEFFICIENT_W_M2K = 3.2

# 열전달 Re 바닥: Re* = √(Re² + 10²) (507 Colburn 표와 같은 꼴).
const PLATE_REYNOLDS_FLOOR = 10.0

# 압력 손실 층류·난류 경계 Re (PC 기록에 맞춘 값). Re_l 아래는 층류 식, Re_t 위는 난류 식, 사이는 3x² − 2x³.
const PLATE_LAMINAR_REYNOLDS = 100.0
const PLATE_TURBULENT_REYNOLDS = 200.0

const PLATE_LOSS_SPECS = (:martin, :friction_factor)
const PLATE_HEAT_SPECS = (:martin, :colburn)

"""
    PlateFlowModel

판 열교환기 한 쪽의 유동 모델이다. `HeatExchangerInterfaceTL`의 유동 모델 자리에 들어간다.
압력 손실은 `heat_exchanger_pressure_loss`, 열전달 계수는 `heat_exchanger_heat_coefficient`다.
"""
struct PlateFlowModel
    area_m2::Float64
    hydraulic_diameter_m::Float64
    port_area_m2::Float64
    length_m::Float64
    loss_spec::Symbol
    friction_factor::Float64
    manifold_loss_coefficient::Float64
    heat_spec::Symbol
    colburn_coefficients::NTuple{3,Float64}
    martin_coefficients::NTuple{3,Float64}
    chevron_angle_rad::Float64
    transfer_area_m2::Float64
    enlargement_factor::Float64
    fouling_m2K_W::Float64
end

heat_exchanger_port_area(model::PlateFlowModel) = model.port_area_m2

# 쪽 전열 면적 A = φ N L W [m²] (Condenser Evaporator 영역 걷기가 쓴다).
heat_exchanger_geometry_area(model::PlateFlowModel) = model.transfer_area_m2

heat_exchanger_reynolds(model::PlateFlowModel, mass_flow, viscosity) =
    abs(mass_flow) * model.hydraulic_diameter_m / (model.area_m2 * viscosity)

two_phase_mixture_multiplier(model::PlateFlowModel) = model.enlargement_factor

# 두 체적 사이 전도의 한 쪽 저항 δ/(k A) [K/W], δ = D (508c 기록에 맞춘 값).
heat_exchanger_conduction_resistance(model::PlateFlowModel, conductivity) =
    model.hydraulic_diameter_m / (conductivity * model.transfer_area_m2)

# 열 포트 (입구) 온도 풍상 무게의 문턱 ṁ_th [kg/s]. PC 기록에서 판 블록의 입구 온도는 작은 유량 (Re ≈ 2)에서도
# 포트 온도와 1e-6 비율 안에서 같다 (문턱 ≈ 1e-5 kg/s). 열교환기 인터페이스 (Re = 2)의 1e-3배로 둔다.
tl_interface_threshold(component::ThermalLiquidHeatExchangerInterface{PlateFlowModel}, viscosity) =
    2e-3 * viscosity * component.flow.area_m2 / component.flow.hydraulic_diameter_m

# Newton 유량 걸음 한도의 기준 유량: 층류 경계 유량 Re_l μ_I S / D.
function tl_interface_reference_flow(component::ThermalLiquidHeatExchangerInterface{PlateFlowModel}, view, p)
    model = component.flow
    viscosity = tl_dynamic_viscosity(component.fluid, state(p, view, 2), state(p, view, 1)).value
    return PLATE_LAMINAR_REYNOLDS * viscosity * model.area_m2 / model.hydraulic_diameter_m
end

# Martin 마찰 계수 (Darcy). 1000~2000은 두 식을 3x² − 2x³으로 섞는다.
function plate_martin_friction(reynolds, angle)
    c = cos(angle)
    base = 0.18 * tan(angle) + 0.36 * sin(angle)
    laminar(re) = (c / sqrt(base + 64 / (re * c)) + (1 - c) / sqrt(3.8 * (597 / re + 3.85)))^(-2)
    turbulent(re) = (c / sqrt(base + 1 / ((1.8 * log(re) - 1.5)^2 * c)) + (1 - c) / sqrt(3.8 * 39 / re^0.289))^(-2)
    value = dual_value(reynolds)
    if value <= 1000
        return laminar(reynolds)
    elseif value >= 2000
        return turbulent(reynolds)
    end
    x = (reynolds - 1000) / 1000
    weight = 3 * x^2 - 2 * x^3
    return (1 - weight) * laminar(reynolds) + weight * turbulent(reynolds)
end

# Martin 식의 층류 극한 f Re (Re → 0): 1/(cos^1.5 β / 8 + (1 − cos β)/√(3.8 · 597))².
function plate_martin_laminar_constant(angle)
    c = cos(angle)
    return 1 / (c^1.5 / 8 + (1 - c) / sqrt(3.8 * 597))^2
end

"""
    heat_exchanger_pressure_loss(model::PlateFlowModel, mass_flow, density, viscosity)

판 열교환기 한 쪽 전체의 압력 손실 Δp [Pa]다 (포트마다 Δp/2). ρ̄, μ̄는 입구·노드 평균이다.
K_ch = L / (2 ρ̄ D S²), K_m = ξ / (2 ρ̄ S_port²), ṁ_l = Re_l μ̄ S / D (Re_l = 100).
- 마찰 계수 상수 f: Δp = (f K_ch + K_m) ṁ √(ṁ² + ṁ_l²).
- Martin: 층류 Δp_l = C_M μ̄ L ṁ / (2 ρ̄ D² S) + K_m ṁ ṁ_l (C_M = Martin 층류 극한 f Re),
  난류 Δp_t = (f_M(Re) K_ch + K_m) ṁ|ṁ|. Re 100~200은 3x² − 2x³으로 섞는다.
"""
function heat_exchanger_pressure_loss(model::PlateFlowModel, mass_flow, density, viscosity)
    diameter = model.hydraulic_diameter_m
    area = model.area_m2
    channel = model.length_m / (2 * density * diameter * area^2)
    manifold = model.manifold_loss_coefficient / (2 * density * model.port_area_m2^2)
    laminar_flow = PLATE_LAMINAR_REYNOLDS * viscosity * area / diameter
    if model.loss_spec === :friction_factor
        return (model.friction_factor * channel + manifold) * mass_flow * sqrt(mass_flow^2 + laminar_flow^2)
    end
    reynolds = abs(mass_flow) * diameter / (area * viscosity)
    angle = model.chevron_angle_rad
    # 층류: f ṁ = C_M μ̄ S / D (f = C_M / Re).
    laminar = (plate_martin_laminar_constant(angle) * viscosity * area / diameter * channel + manifold * laminar_flow) *
              mass_flow
    if dual_value(reynolds) <= PLATE_LAMINAR_REYNOLDS
        return laminar
    end
    turbulent = (plate_martin_friction(reynolds, angle) * channel + manifold) * mass_flow * abs(mass_flow)
    if dual_value(reynolds) >= PLATE_TURBULENT_REYNOLDS
        return turbulent
    end
    x = (reynolds - PLATE_LAMINAR_REYNOLDS) / (PLATE_TURBULENT_REYNOLDS - PLATE_LAMINAR_REYNOLDS)
    weight = 3 * x^2 - 2 * x^3
    return (1 - weight) * laminar + weight * turbulent
end

# 포트마다 Δp/2를 입구·노드 평균 물성 ρ̄, μ̄로 계산한다. 입구 온도 T_H는 열 포트 (부모 내부 미지수)라
# 야코비안에 ∂/∂T_H를 넣는다 (노드 T_I, p_I는 상태).
function add_tl_interface_momentum!(residual, jacobian, component::ThermalLiquidHeatExchangerInterface{PlateFlowModel},
        view, point, k, mass_flow, density, viscosity, weight, weight_slope)
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    inlet_temperature = across(point, view, 5)
    node_temperature = state(point, view, 2)
    density_h = tl_density(fluid, inlet_temperature, pressure_Pa)
    density_i = tl_density(fluid, node_temperature, pressure_Pa)
    viscosity_h = tl_dynamic_viscosity(fluid, inlet_temperature, pressure_Pa)
    viscosity_i = tl_dynamic_viscosity(fluid, node_temperature, pressure_Pa)
    mean_density = LocalDual{2}((density_h.value + density_i.value) / 2, (0.0, density_h.slope_T / 2))
    mean_viscosity = LocalDual{2}((viscosity_h.value + viscosity_i.value) / 2, (0.0, viscosity_h.slope_T / 2))
    loss = heat_exchanger_pressure_loss(component.flow, LocalDual{2}(mass_flow, (1.0, 0.0)), mean_density,
        mean_viscosity) / 2
    row = view.internals[3k - 2]
    residual[row] += across(point, view, 2k - 1) - pressure_Pa - loss.value
    add_jacobian!(jacobian, row, port_node(view, 2k - 1), 1.0)
    add_jacobian!(jacobian, row, row, -loss.partials[1])
    add_jacobian!(jacobian, row, port_node(view, 5), -loss.partials[2])
    return nothing
end

"""
    heat_exchanger_heat_coefficient(model::PlateFlowModel, mass_flow, viscosity, conductivity, prandtl)

판 열교환기 한 쪽의 열전달 계수 U = Nu k̄ / D [W/(m²·K)]다 (D = 2b/φ).
Re = |ṁ| D / (μ̄ S), Re* = √(Re² + 10²) (작은 유량 바닥). Colburn Nu = a Re*^b Pr^c,
Martin Nu = c₁ (f(Re*) Re*² sin 2β)^c₂ Pr^c₃. Re*는 PC 기록에 맞춘 값이다.
"""
function heat_exchanger_heat_coefficient(model::PlateFlowModel, mass_flow, viscosity, conductivity, prandtl)
    diameter = model.hydraulic_diameter_m
    reynolds = abs(mass_flow) * diameter / (model.area_m2 * viscosity)
    smoothed = sqrt(reynolds^2 + PLATE_REYNOLDS_FLOOR^2)
    if model.heat_spec === :colburn
        a, b, c = model.colburn_coefficients
        nusselt = a * smoothed^b * prandtl^c
    else
        c1, c2, c3 = model.martin_coefficients
        friction = plate_martin_friction(smoothed, model.chevron_angle_rad)
        nusselt = c1 * (friction * smoothed^2 * sin(2 * model.chevron_angle_rad))^c2 * prandtl^c3
    end
    return nusselt * conductivity / diameter
end

"""
    plate_geometry(; plate_count=25, plate_length_m=1, plate_width_m=0.5, plate_spacing_m=5e-3,
        corrugation=:enlargement_factor, enlargement_factor=1.17, depth_pitch_ratio=0.28)

판 열교환기 기하 (쪽 부피 V, 유로 면적 S, 전열 면적 A, 수력 지름 D = 2b/φ, φ)를 돌려준다.
"""
function plate_geometry(; plate_count=25, plate_length_m=1, plate_width_m=0.5, plate_spacing_m=5e-3,
        corrugation=:enlargement_factor, enlargement_factor=1.17, depth_pitch_ratio=0.28)
    count = Int(plate_count)
    if count < 2
        throw(ArgumentError("plate_count must be at least 2"))
    end
    length = positive_liquid_parameter(plate_length_m, :plate_length_m)
    width = positive_liquid_parameter(plate_width_m, :plate_width_m)
    spacing = positive_liquid_parameter(plate_spacing_m, :plate_spacing_m)
    corrugation = liquid_choice(corrugation, :corrugation, (:enlargement_factor, :chevron_geometry))
    if corrugation === :chevron_geometry
        x = π * positive_liquid_parameter(depth_pitch_ratio, :depth_pitch_ratio)
        factor = (1 + sqrt(1 + x^2) + 4 * sqrt(1 + x^2 / 2)) / 6
    else
        factor = positive_liquid_parameter(enlargement_factor, :enlargement_factor)
    end
    channels = (count + 1) / 2
    return (volume_m3=channels * spacing * length * width, area_m2=channels * spacing * width,
        transfer_area_m2=factor * count * length * width, hydraulic_diameter_m=2 * spacing / factor,
        enlargement_factor=factor, plate_count=count, length_m=length, width_m=width)
end

function plate_flow_model(geometry, chevron_angle_rad, port_area_m2; loss_spec=:martin, friction_factor=1.7,
        manifold_loss_coefficient=1.5, heat_spec=:martin, colburn_coefficients=(0.141, 0.748, 0.333),
        martin_coefficients=(0.122, 0.374, 0.333), fouling_m2K_W=1e-4)
    colburn = Tuple(Float64.(collect(colburn_coefficients)))
    martin = Tuple(Float64.(collect(martin_coefficients)))
    if length(colburn) != 3 || length(martin) != 3
        throw(ArgumentError("colburn_coefficients and martin_coefficients must have 3 values"))
    end
    return PlateFlowModel(geometry.area_m2, geometry.hydraulic_diameter_m, port_area_m2, geometry.length_m,
        liquid_choice(loss_spec, :loss_spec, PLATE_LOSS_SPECS),
        positive_liquid_parameter(friction_factor, :friction_factor),
        liquid_parameter(manifold_loss_coefficient, :manifold_loss_coefficient),
        liquid_choice(heat_spec, :heat_spec, PLATE_HEAT_SPECS), colburn, martin, chevron_angle_rad,
        geometry.transfer_area_m2, geometry.enlargement_factor, liquid_parameter(fouling_m2K_W, :fouling_m2K_W))
end

function plate_side(geometry, chevron_angle_rad, port_area_m2; initial_pressure_Pa=101325, initial_temperature_K=293.15,
        fouling_m2K_W=1e-4, flow_keywords...)
    model = plate_flow_model(geometry, chevron_angle_rad, port_area_m2; fouling_m2K_W=fouling_m2K_W, flow_keywords...)
    side = ThermalLiquidHeatExchangerInterface(model, geometry.volume_m3, 0.0,
        positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa),
        positive_liquid_parameter(initial_temperature_K, :initial_temperature_K), DEFAULT_THERMAL_LIQUID)
    return side, Float64(fouling_m2K_W)
end

"""
    PlateHeatExchangerTLTL(; flow_arrangement=:counter, plate_count=25, plate_length_m=1, plate_width_m=0.5,
        plate_spacing_m=5e-3, corrugation=:enlargement_factor, enlargement_factor=1.17, chevron_angle_deg=60,
        depth_pitch_ratio=0.28, plate_resistance=false, plate_thickness_m=5e-4, plate_conductivity_W_mK=15,
        port_area_m2=0.01, side_1=(;), side_2=(;))

판 열교환기 (TL-TL)다. 포트·상태·출력은 `HeatExchangerTLTL`과 같다 (출력 Q1, Q2 [W]).
쪽 키워드 (`side_1 = (; …)` 또는 `side_1_<키워드>`): `loss_spec` (:martin, :friction_factor), `friction_factor` (1.7),
`manifold_loss_coefficient` (1.5), `heat_spec` (:martin, :colburn), `colburn_coefficients` ((0.141, 0.748, 0.333)),
`martin_coefficients` ((0.122, 0.374, 0.333)), `fouling_m2K_W` (1e-4), `initial_pressure_Pa`, `initial_temperature_K`.
판 열용량은 아직 없다 (판이 바로 따라간다고 본다).
"""
function PlateHeatExchangerTLTL(; flow_arrangement=:counter, plate_count=25, plate_length_m=1, plate_width_m=0.5,
        plate_spacing_m=5e-3, corrugation=:enlargement_factor, enlargement_factor=1.17, chevron_angle_deg=60,
        depth_pitch_ratio=0.28, plate_resistance=false, plate_thickness_m=5e-4, plate_conductivity_W_mK=15,
        port_area_m2=0.01, keywords...)
    arrangement = liquid_choice(flow_arrangement, :flow_arrangement, (:counter, :parallel))
    geometry = plate_geometry(; plate_count=plate_count, plate_length_m=plate_length_m, plate_width_m=plate_width_m,
        plate_spacing_m=plate_spacing_m, corrugation=corrugation, enlargement_factor=enlargement_factor,
        depth_pitch_ratio=depth_pitch_ratio)
    angle = deg2rad(positive_liquid_parameter(chevron_angle_deg, :chevron_angle_deg))
    port_area = positive_liquid_parameter(port_area_m2, :port_area_m2)
    sides, rest = heat_exchanger_split_keywords(keywords, (:side_1, :side_2))
    if !isempty(rest)
        throw(ArgumentError("unknown keywords: $(join(keys(rest), ", "))"))
    end
    side_1, fouling_1 = plate_side(geometry, angle, port_area; sides[:side_1]...)
    side_2, fouling_2 = plate_side(geometry, angle, port_area; sides[:side_2]...)
    wall = 0.0
    if plate_resistance
        wall = positive_liquid_parameter(plate_thickness_m, :plate_thickness_m) /
               (geometry.plate_count * geometry.length_m * geometry.width_m *
                positive_liquid_parameter(plate_conductivity_W_mK, :plate_conductivity_W_mK))
    end
    area = geometry.transfer_area_m2
    entu = ENTUHeatTransfer(; flow_arrangement=arrangement, area_1_m2=area, area_2_m2=area,
        fouling_1_m2K_W=fouling_1, fouling_2_m2K_W=fouling_2, wall_resistance_K_W=wall,
        minimum_coefficient_1_W_m2K=PLATE_MINIMUM_COEFFICIENT_W_M2K,
        minimum_coefficient_2_W_m2K=PLATE_MINIMUM_COEFFICIENT_W_M2K)
    transfer = PlateHeatTransfer(entu, geometry.hydraulic_diameter_m, area)
    return TwoFluidHeatExchanger(side_1, side_2, transfer)
end
