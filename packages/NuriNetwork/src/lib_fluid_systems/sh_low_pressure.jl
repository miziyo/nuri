# Hydraulics (SH) 저압 블록과 관로 (Simscape Fluids sh_lib Low-Pressure Blocks, Pipelines, Hydraulic Fluid).
# 원본은 보호된 파일이라 식은 PC의 Simscape 탐침에서 찾았다 (docs/reports/505k-sh-low-pressure-probe.md).
# 압력은 계기 압력 [Pa], 유량은 부피 유량 [m³/s]다.

const SH_STANDARD_GRAVITY = 9.80665

"""
    SHPipe

SH 관 7종의 공통 부품이다. 생성 함수는 `HydraulicResistivePipeLP`, `HydraulicResistivePipeLPVariableElevation`,
`HydraulicPipeLP`, `HydraulicPipeLPVariableElevation`, `HydraulicSegmentedPipeLP`, `HydraulicPipeline`,
`HydraulicSegmentedPipeline`이다. 포트 (A, B). E가 참이면 입력 (z_A, z_B) [m]가 포트 높이다.

체적실이 N개이면 A에서 B로 저항 관 N + 1개와 체적실 N개가 번갈아 있다 (N = 0이면 저항 관 하나).
- 저항 관 j: P_{j−1} − P_j = Δp_f(q_j, L_t) − ρ g Δz_t. Δp_f는 `pipe_friction_loss` (층류, 3차 이음, Haaland)다.
  L_t = (L + L_add)/(N + 1), Δz_t = (z_A − z_B)/(N + 1). P₀ = p_A, P_{N+1} = p_B, 나머지는 체적실 압력이다.
- 관성이 있으면 (구간 관) 같은 식의 왼쪽에 ρ L/((N + 1) S) dq_j/dt를 더한다 (q_j가 상태).
  관성이 없으면 q_j는 내부 미지수다.
- 체적실 i (길이 L_c = L/N): q_i − q_{i+1} = (V/β(p)) dp/dt (단단한 벽, V = S L_c).
  유연한 벽: dΔd/dt = (K p − Δd)/τ, V = π (d + Δd)² L_c/4,
  q_i − q_{i+1} = (V/β) dp/dt + (π (d + Δd) L_c/2)(1 + p/β) dΔd/dt. β(p)는 갇힌 공기를 포함한다 (비열비 k).
"""
struct SHPipe{E} <: Component
    tube::HydraulicResistiveTube
    segments::Int
    inertia::Bool
    compliant::Bool
    tube_length_m::Float64
    inertia_length_m::Float64
    chamber_length_m::Float64
    diameter_m::Float64
    pressure_diameter_coefficient_m_Pa::Float64
    time_constant_s::Float64
    specific_heat_ratio::Float64
    elevation_A_m::Float64
    elevation_B_m::Float64
    gravity_m_s2::Float64
    initial_pressures_Pa::Vector{Float64}
    initial_flow_rate_m3_s::Float64
    initial_diameter_increases_m::Vector{Float64}
    fluid::HydraulicFluid
end

# 관 7종의 공통 생성 함수. diameter_start가 :pressure이면 Δd(0) = K p₀ (Hydraulic Pipeline), 아니면 0이다.
function sh_pipe(variable_elevation::Bool; segments, inertia, cross_section=:circular, diameter_m=0.01, area_m2=1e-4,
        hydraulic_diameter_m=1.12e-2, shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, wall_type=:rigid, pressure_diameter_coefficient_m_Pa=2e-12,
        time_constant_s=0.01, specific_heat_ratio=1.4, elevation_A_m=0, elevation_B_m=0,
        gravity_m_s2=SH_STANDARD_GRAVITY, initial_pressure_Pa=0, initial_flow_rate_m3_s=0, diameter_start=:zero)
    tube = HydraulicResistiveTube(; cross_section, diameter_m, area_m2, hydraulic_diameter_m, shape_factor, length_m,
        added_length_m, roughness_m, laminar_reynolds, turbulent_reynolds)
    wall_type = liquid_choice(wall_type, :wall_type, (:rigid, :compliant))
    if segments < 0
        throw(ArgumentError("segments must be nonnegative"))
    end
    compliant = wall_type === :compliant
    if compliant
        if segments == 0
            throw(ArgumentError("a resistive pipe has no wall compliance"))
        end
        if tube.hydraulic_diameter_m != diameter_m
            throw(ArgumentError("a compliant wall needs a circular cross section"))
        end
        pressure_diameter_coefficient_m_Pa = positive_liquid_parameter(pressure_diameter_coefficient_m_Pa,
            :pressure_diameter_coefficient_m_Pa)
        time_constant_s = positive_liquid_parameter(time_constant_s, :time_constant_s)
    end
    specific_heat_ratio = specific_heat_ratio_parameter(specific_heat_ratio, Inf)
    gravity_m_s2 = liquid_parameter(gravity_m_s2, :gravity_m_s2)
    # 시작 압력은 스칼라 (모든 체적실) 또는 체적실마다의 벡터다.
    pressures = Float64.(collect(initial_pressure_Pa))
    if length(pressures) == 1
        pressures = fill(pressures[1], segments)
    end
    if length(pressures) != segments
        throw(ArgumentError("initial_pressure_Pa needs one value or one value per segment"))
    end
    increases = zeros(segments)
    if diameter_start === :pressure
        increases = pressure_diameter_coefficient_m_Pa .* pressures
    end
    if !compliant
        increases = Float64[]
    end
    tube_count = segments + 1
    chamber_length = segments == 0 ? 0.0 : Float64(length_m) / segments
    return SHPipe{variable_elevation}(tube, segments, inertia, compliant, tube.effective_length_m / tube_count,
        Float64(length_m) / tube_count, chamber_length, Float64(diameter_m), Float64(pressure_diameter_coefficient_m_Pa),
        Float64(time_constant_s), specific_heat_ratio, Float64(elevation_A_m), Float64(elevation_B_m),
        gravity_m_s2, pressures, Float64(initial_flow_rate_m3_s), increases, DEFAULT_HYDRAULIC_FLUID)
end

"""
    HydraulicResistivePipeLP(; cross_section=:circular, diameter_m=0.01, area_m2=1e-4, hydraulic_diameter_m=1.12e-2,
        shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000, elevation_A_m=0, elevation_B_m=0, gravity_m_s2=9.80665)

SH Resistive Pipe LP다. 저항 관 하나: p_A − p_B = Δp_f(q, L + L_add) − ρ g (z_A − z_B) (식은 `SHPipe`).
"""
HydraulicResistivePipeLP(; kwargs...) = sh_pipe(false; segments=0, inertia=false, kwargs...)

"""
    HydraulicResistivePipeLPVariableElevation(; cross_section=:circular, diameter_m=0.01, area_m2=1e-4,
        hydraulic_diameter_m=1.12e-2, shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, gravity_m_s2=9.80665)

SH Resistive Pipe LP with Variable Elevation이다. `HydraulicResistivePipeLP`와 같고 포트 높이가 입력 (z_A, z_B)다.
"""
HydraulicResistivePipeLPVariableElevation(; kwargs...) = sh_pipe(true; segments=0, inertia=false, kwargs...)

"""
    HydraulicPipeLP(; cross_section=:circular, diameter_m=0.01, area_m2=1e-4, hydraulic_diameter_m=1.12e-2,
        shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000, wall_type=:rigid, pressure_diameter_coefficient_m_Pa=2e-12, time_constant_s=0.01,
        specific_heat_ratio=1.4, elevation_A_m=0, elevation_B_m=0, gravity_m_s2=9.80665, initial_pressure_Pa=0)

SH Hydraulic Pipe LP다. 저항 관 (반), 체적실 (V = S L), 저항 관 (반). 높이 차도 반씩 나눈다 (식은 `SHPipe`).
Δd는 0에서 시작한다.
"""
HydraulicPipeLP(; kwargs...) = sh_pipe(false; segments=1, inertia=false, kwargs...)

"""
    HydraulicPipeLPVariableElevation(; cross_section=:circular, diameter_m=0.01, area_m2=1e-4,
        hydraulic_diameter_m=1.12e-2, shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, wall_type=:rigid, pressure_diameter_coefficient_m_Pa=2e-12,
        time_constant_s=0.01, specific_heat_ratio=1.4, gravity_m_s2=9.80665, initial_pressure_Pa=0)

SH Hydraulic Pipe LP with Variable Elevation이다. `HydraulicPipeLP`와 같고 포트 높이가 입력 (z_A, z_B)다.
"""
HydraulicPipeLPVariableElevation(; kwargs...) = sh_pipe(true; segments=1, inertia=false, kwargs...)

"""
    HydraulicPipeline(; cross_section=:circular, diameter_m=0.01, area_m2=1e-4, hydraulic_diameter_m=1.12e-2,
        shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000, wall_type=:rigid, pressure_diameter_coefficient_m_Pa=2e-12, time_constant_s=0.01,
        specific_heat_ratio=1.4, initial_pressure_Pa=0)

SH Hydraulic Pipeline이다. `HydraulicPipeLP`와 같고 높이 차가 없다. 유연한 벽의 Δd는 K p₀에서 시작한다.
"""
HydraulicPipeline(; kwargs...) = sh_pipe(false; segments=1, inertia=false, diameter_start=:pressure, kwargs...)

"""
    HydraulicSegmentedPipeLP(; segments=1, diameter_m=0.01, length_m=5, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, wall_type=:rigid, pressure_diameter_coefficient_m_Pa=2e-10,
        time_constant_s=8e-3, specific_heat_ratio=1.4, elevation_A_m=0, elevation_B_m=0, gravity_m_s2=9.80665,
        initial_pressure_Pa=0, initial_flow_rate_m3_s=0)

SH Segmented Pipe LP다. 원형 단면만 있다. (관성, 저항 관) N + 1개와 체적실 N개 (식은 `SHPipe`).
관성은 ρ L/((N + 1) S)이고 추가 길이를 넣지 않는다. 시작 압력은 스칼라 또는 길이 N 벡터, 유량은 모두 q₀다.
"""
function HydraulicSegmentedPipeLP(; segments=1, pressure_diameter_coefficient_m_Pa=2e-10, time_constant_s=8e-3,
        kwargs...)
    if segments < 1
        throw(ArgumentError("segments must be at least 1"))
    end
    return sh_pipe(false; segments, inertia=true, pressure_diameter_coefficient_m_Pa, time_constant_s, kwargs...)
end

"""
    HydraulicSegmentedPipeline(; segments=1, diameter_m=0.01, length_m=5, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, wall_type=:rigid, pressure_diameter_coefficient_m_Pa=2e-10,
        time_constant_s=8e-3, specific_heat_ratio=1.4, initial_pressure_Pa=0, initial_flow_rate_m3_s=0)

SH Segmented Pipeline이다. `HydraulicSegmentedPipeLP`와 같고 높이 차가 없다. Δd는 0에서 시작한다.
"""
function HydraulicSegmentedPipeline(; segments=1, pressure_diameter_coefficient_m_Pa=2e-10, time_constant_s=8e-3,
        kwargs...)
    if segments < 1
        throw(ArgumentError("segments must be at least 1"))
    end
    return sh_pipe(false; segments, inertia=true, pressure_diameter_coefficient_m_Pa, time_constant_s, kwargs...)
end

function with_domain_parameters(pipe::SHPipe{E}, port_parameters) where {E}
    fluid = port_parameters[1]
    old = pipe.tube
    tube = HydraulicResistiveTube(old.area_m2, old.hydraulic_diameter_m, old.shape_factor, old.effective_length_m,
        old.roughness_term, old.laminar_reynolds, old.turbulent_reynolds, fluid)
    return SHPipe{E}(tube, pipe.segments, pipe.inertia, pipe.compliant, pipe.tube_length_m, pipe.inertia_length_m,
        pipe.chamber_length_m, pipe.diameter_m, pipe.pressure_diameter_coefficient_m_Pa, pipe.time_constant_s,
        pipe.specific_heat_ratio, pipe.elevation_A_m, pipe.elevation_B_m, pipe.gravity_m_s2,
        pipe.initial_pressures_Pa, pipe.initial_flow_rate_m3_s, pipe.initial_diameter_increases_m, fluid)
end

port_domains(::SHPipe) = (Hydraulic, Hydraulic)
component_inputs(::SHPipe{E}) where {E} = E ? 2 : 0
is_linear(::SHPipe) = false
has_state_dependent_coefficients(pipe::SHPipe) = pipe.segments > 0

sh_pipe_tube_count(pipe::SHPipe) = pipe.segments + 1

function component_states(pipe::SHPipe)
    count = pipe.segments
    if pipe.inertia
        count += sh_pipe_tube_count(pipe)
    end
    if pipe.compliant
        count += pipe.segments
    end
    return count
end

component_internals(pipe::SHPipe) = pipe.inertia ? 0 : sh_pipe_tube_count(pipe)

function initial_states(pipe::SHPipe)
    flows = pipe.inertia ? fill(pipe.initial_flow_rate_m3_s, sh_pipe_tube_count(pipe)) : Float64[]
    return vcat(flows, pipe.initial_pressures_Pa, pipe.initial_diameter_increases_m)
end

# 체적실 압력 상태의 앞 번호 (관성이 있으면 유량 상태 뒤).
sh_pipe_pressure_offset(pipe::SHPipe) = pipe.inertia ? sh_pipe_tube_count(pipe) : 0

# 저항 관 j의 유량 q_j (관성이 있으면 상태, 없으면 내부 미지수).
@inline function sh_pipe_flow(pipe::SHPipe, view, point, j)
    if pipe.inertia
        return state(point, view, j)
    end
    return internal(point, view, j)
end

# 압력 P_i: i = 0이면 p_A, i = N + 1이면 p_B, 나머지는 체적실 압력.
@inline function sh_pipe_pressure(pipe::SHPipe, view, point, i)
    if i == 0
        return across(point, view, 1)
    end
    if i == pipe.segments + 1
        return across(point, view, 2)
    end
    return state(point, view, sh_pipe_pressure_offset(pipe) + i)
end

"""
    sh_pipe_elevation_head(pipe, point, view)

저항 관 하나의 높이 압력 ρ g Δz_t [Pa]다 (Δz_t = (z_A − z_B)/(N + 1)).
"""
@inline function sh_pipe_elevation_head(pipe::SHPipe{E}, point, view) where {E}
    elevation_A = pipe.elevation_A_m
    elevation_B = pipe.elevation_B_m
    if E
        elevation_A = input(point, view, 1)
        elevation_B = input(point, view, 2)
    end
    drop = (elevation_A - elevation_B) / sh_pipe_tube_count(pipe)
    return pipe.fluid.density_kg_m3 * pipe.gravity_m_s2 * drop
end

"""
    sh_pipe_tube_drop(pipe, flow_m3_s)

저항 관 하나의 압력 차 P_{j−1} − P_j = Δp_f(q, L_t) − ρ g Δz_t [Pa]다 (상수 높이만, 입력 높이는 0으로 본다).
"""
function sh_pipe_tube_drop(pipe::SHPipe{E}, flow_m3_s) where {E}
    loss, _ = sh_pipe_friction(pipe, flow_m3_s)
    drop = E ? 0.0 : (pipe.elevation_A_m - pipe.elevation_B_m) / sh_pipe_tube_count(pipe)
    return loss - pipe.fluid.density_kg_m3 * pipe.gravity_m_s2 * drop
end

# 저항 관 j의 마찰 손실과 dΔp/dq.
@inline function sh_pipe_friction(pipe::SHPipe, flow)
    density = pipe.fluid.density_kg_m3
    loss, mass_flow_slope, _ = pipe_friction_loss(pipe.tube, density * flow, density, pipe.tube_length_m)
    return loss, density * mass_flow_slope
end

@inline function evaluate!(residual, jacobian, pipe::SHPipe, view, point, mode)
    tube_count = sh_pipe_tube_count(pipe)
    # 포트 유량: A로 q₁이 들어가고 B로 q_{N+1}이 나간다.
    add_flow!(residual, view, 1, sh_pipe_flow(pipe, view, point, 1))
    add_flow!(residual, view, 2, -sh_pipe_flow(pipe, view, point, tube_count))
    if pipe.inertia
        return nothing
    end
    add_jacobian!(jacobian, port_node(view, 1), view.internals[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 2), view.internals[tube_count], -1.0)
    head = sh_pipe_elevation_head(pipe, point, view)
    for j in 1:tube_count
        flow = internal(point, view, j)
        loss, slope = sh_pipe_friction(pipe, flow)
        upstream = sh_pipe_pressure(pipe, view, point, j - 1)
        downstream = sh_pipe_pressure(pipe, view, point, j)
        add_equation!(residual, view, j, upstream - downstream - loss + head)
        row = view.internals[j]
        add_jacobian!(jacobian, row, row, -slope)
        if j == 1
            add_jacobian!(jacobian, row, port_node(view, 1), 1.0)
        end
        if j == tube_count
            add_jacobian!(jacobian, row, port_node(view, 2), -1.0)
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, pipe::SHPipe, view, point, mode)
    fluid = pipe.fluid
    pressure_offset = sh_pipe_pressure_offset(pipe)
    increase_offset = pressure_offset + pipe.segments
    area = pipe.tube.area_m2
    for i in 1:pipe.segments
        pressure = state(point, view, pressure_offset + i)
        net_flow = sh_pipe_flow(pipe, view, point, i) - sh_pipe_flow(pipe, view, point, i + 1)
        bulk_modulus = hydraulic_bulk_modulus(fluid, pressure, pipe.specific_heat_ratio)
        if !pipe.compliant
            dx[view.states[pressure_offset + i]] = net_flow * bulk_modulus / (area * pipe.chamber_length_m)
            continue
        end
        # 유연한 벽: dΔd/dt = (K p − Δd)/τ, 벽이 받는 유량 (π (d + Δd) L_c/2)(1 + p/β) dΔd/dt.
        increase = state(point, view, increase_offset + i)
        diameter_rate = (pipe.pressure_diameter_coefficient_m_Pa * pressure - increase) / pipe.time_constant_s
        diameter = pipe.diameter_m + increase
        volume = π * diameter^2 / 4 * pipe.chamber_length_m
        expansion_flow = π * diameter / 2 * pipe.chamber_length_m * (1 + pressure / bulk_modulus) * diameter_rate
        dx[view.states[pressure_offset + i]] = (net_flow - expansion_flow) * bulk_modulus / volume
        dx[view.states[increase_offset + i]] = diameter_rate
    end
    if !pipe.inertia
        return nothing
    end
    # 관성: ρ L/((N + 1) S) dq_j/dt = P_{j−1} − P_j − Δp_f(q_j) + ρ g Δz_t.
    inertance = fluid.density_kg_m3 * pipe.inertia_length_m / area
    head = sh_pipe_elevation_head(pipe, point, view)
    for j in 1:sh_pipe_tube_count(pipe)
        loss, _ = sh_pipe_friction(pipe, state(point, view, j))
        drop = sh_pipe_pressure(pipe, view, point, j - 1) - sh_pipe_pressure(pipe, view, point, j)
        dx[view.states[j]] = (drop - loss + head) / inertance
    end
    return nothing
end

"""
    HydraulicRotatingPipe(; area_m2=1e-4, radius_m=0.03, discharge_coefficient=0.6)

SH Rotating Pipe다. 포트 (A 회전축, B 반지름 r_B), 입력 W [rad/s].
원심 압력 P = ρ (W r_B)²/2를 A 쪽에 더하고, 고정 오리피스로 A에서 B로 q = C_d S √(2/ρ) Δp/(Δp² + p_cr²)^¼가
흐른다. Δp = p_A + P − p_B, p_cr = ((p_A + P + p_B)/2 + p_atm)(1 − 0.999).
대화 상자의 임계 Reynolds 수는 결과에 영향이 없어 매개변수로 두지 않는다. 검사: S, r_B, C_d > 0.
"""
struct HydraulicRotatingPipe <: Component
    area_m2::Float64
    radius_m::Float64
    discharge_coefficient::Float64
    fluid::HydraulicFluid
end

function HydraulicRotatingPipe(; area_m2=1e-4, radius_m=0.03, discharge_coefficient=0.6)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    radius_m = positive_liquid_parameter(radius_m, :radius_m)
    discharge_coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    return HydraulicRotatingPipe(area_m2, radius_m, discharge_coefficient, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(pipe::HydraulicRotatingPipe, port_parameters) =
    HydraulicRotatingPipe(pipe.area_m2, pipe.radius_m, pipe.discharge_coefficient, port_parameters[1])

port_domains(::HydraulicRotatingPipe) = (Hydraulic, Hydraulic)
component_inputs(::HydraulicRotatingPipe) = 1
is_linear(::HydraulicRotatingPipe) = false

"""
    rotating_pipe_pressure(pipe, speed_rad_s)

회전 관의 원심 압력 P = ρ (W r_B)²/2 [Pa]다.
"""
rotating_pipe_pressure(pipe::HydraulicRotatingPipe, speed_rad_s) =
    pipe.fluid.density_kg_m3 * (speed_rad_s * pipe.radius_m)^2 / 2

"""
    rotating_pipe_flow(pipe, pressure_A, pressure_B, speed_rad_s)

회전 관에서 A에서 B로 흐르는 유량 q [m³/s]다. 압력은 이중수여도 된다.
"""
function rotating_pipe_flow(pipe::HydraulicRotatingPipe, pressure_A, pressure_B, speed_rad_s)
    boosted = pressure_A + rotating_pipe_pressure(pipe, speed_rad_s)
    return sh_cushion_orifice_flow(pipe.discharge_coefficient, pipe.area_m2, pipe.fluid.density_kg_m3, boosted,
        pressure_B)
end

@inline function evaluate!(residual, jacobian, pipe::HydraulicRotatingPipe, view, point, mode)
    pressure_A, pressure_B = seed_duals((across(point, view, 1), across(point, view, 2)))
    flow = rotating_pipe_flow(pipe, pressure_A, pressure_B, input(point, view, 1))
    nodes = (port_node(view, 1), port_node(view, 2))
    stamp_sh_flows!(residual, jacobian, nodes, (flow, -flow))
    return nothing
end

"""
    SHTank

SH 탱크 2종의 부품이다 (생성 함수 `HydraulicConstantHeadTank`, `HydraulicTank`). 포트 T, 상태와 출력 V [m³].
T로 들어가는 유량 q (내부 미지수)는 505h 국부 저항 식 (S = π d²/4, 양쪽 K 같음, p_cr = K ρ/2 (15 ν/d)²)의
p_T에서 p_press + ρ g h까지 유량이고 (`tank_port_pressure`) dV/dt = q다. 빈 탱크를 막지 않는다 (V < 0 가능).
h는 일정 (:constant), V/S_tank (:area), 또는 표 h(V) (:table)이고, :area와 :table은 h ≥ h_min으로 자른다.
"""
struct SHTank{C} <: Component
    level_spec::Symbol
    pressure_Pa::Float64
    fluid_level_m::Float64
    tank_area_m2::Float64
    level_curve::C
    minimum_level_m::Float64
    gravity_m_s2::Float64
    law::SHResistanceLaw
    initial_volume_m3::Float64
    fluid::HydraulicFluid
end

function sh_tank(level_spec, level_curve; pressure_Pa, fluid_level_m, tank_area_m2, minimum_level_m, gravity_m_s2,
        pipe_diameter_m, loss_coefficient, initial_volume_m3)
    pipe_diameter_m = positive_liquid_parameter(pipe_diameter_m, :pipe_diameter_m)
    loss_coefficient = positive_liquid_parameter(loss_coefficient, :loss_coefficient)
    gravity_m_s2 = liquid_parameter(gravity_m_s2, :gravity_m_s2)
    law = SHResistanceLaw(π * pipe_diameter_m^2 / 4, loss_coefficient, loss_coefficient, :reynolds, 0.999,
        SH_RESERVOIR_CRITICAL_REYNOLDS)
    return SHTank(level_spec, Float64(pressure_Pa), Float64(fluid_level_m), Float64(tank_area_m2), level_curve,
        Float64(minimum_level_m), gravity_m_s2, law, Float64(initial_volume_m3), DEFAULT_HYDRAULIC_FLUID)
end

"""
    HydraulicConstantHeadTank(; pressure_Pa=0, fluid_level_m=1, pipe_diameter_m=0.02, loss_coefficient=1.2,
        gravity_m_s2=9.80665, initial_volume_m3=0.2)

SH Constant Head Tank다. h = fluid_level_m로 일정하고 V는 유량을 적분만 한다 (식은 `SHTank`). 검사: d, K > 0.
"""
function HydraulicConstantHeadTank(; pressure_Pa=0, fluid_level_m=1, pipe_diameter_m=0.02, loss_coefficient=1.2,
        gravity_m_s2=SH_STANDARD_GRAVITY, initial_volume_m3=0.2)
    return sh_tank(:constant, nothing; pressure_Pa, fluid_level_m, tank_area_m2=1.0, minimum_level_m=0.0,
        gravity_m_s2, pipe_diameter_m, loss_coefficient, initial_volume_m3)
end

"""
    HydraulicTank(; pressure_Pa=0, level_spec=:area, tank_area_m2=0.8, volume_table_m3=nothing,
        level_table_m=nothing, interpolation=:linear, extrapolation=:linear, pipe_diameter_m=0.02,
        loss_coefficient=1.2, gravity_m_s2=9.80665, minimum_level_m=1e-3, initial_volume_m3=0.02)

SH Tank다. h = max(V/S_tank, h_min) (:area) 또는 max(표 h(V), h_min) (:table, 보간 :linear 또는 :smooth (수정 Akima),
외삽 :linear (끝 기울기) 또는 :nearest (끝값)) (식은 `SHTank`). 검사: S_tank > 0, 표 길이 같고 2점 이상, d, K > 0.
"""
function HydraulicTank(; pressure_Pa=0, level_spec=:area, tank_area_m2=0.8, volume_table_m3=nothing,
        level_table_m=nothing, interpolation=:linear, extrapolation=:linear, pipe_diameter_m=0.02,
        loss_coefficient=1.2, gravity_m_s2=SH_STANDARD_GRAVITY, minimum_level_m=1e-3, initial_volume_m3=0.02)
    level_spec = liquid_choice(level_spec, :level_spec, (:area, :table))
    curve = nothing
    if level_spec === :area
        tank_area_m2 = positive_liquid_parameter(tank_area_m2, :tank_area_m2)
    else
        if isnothing(volume_table_m3) || isnothing(level_table_m)
            throw(ArgumentError("a level table needs volume_table_m3 and level_table_m"))
        end
        if length(volume_table_m3) != length(level_table_m) || length(volume_table_m3) < 2
            throw(ArgumentError("volume_table_m3 and level_table_m need the same length of at least 2"))
        end
        curve = sh_loss_curve(Float64.(collect(volume_table_m3)), Float64.(collect(level_table_m)), interpolation,
            extrapolation)
    end
    return sh_tank(level_spec, curve; pressure_Pa, fluid_level_m=0.0, tank_area_m2, minimum_level_m, gravity_m_s2,
        pipe_diameter_m, loss_coefficient, initial_volume_m3)
end

with_domain_parameters(tank::SHTank, port_parameters) = SHTank(tank.level_spec, tank.pressure_Pa,
    tank.fluid_level_m, tank.tank_area_m2, tank.level_curve, tank.minimum_level_m, tank.gravity_m_s2, tank.law,
    tank.initial_volume_m3, port_parameters[1])

port_domains(::SHTank) = (Hydraulic,)
component_states(::SHTank) = 1
component_internals(::SHTank) = 1
component_outputs(::SHTank) = 1
initial_states(tank::SHTank) = [tank.initial_volume_m3]
is_linear(::SHTank) = false

"""
    tank_level(tank, volume_m3)

SH 탱크의 액체 높이 h [m]다.
"""
function tank_level(tank::SHTank, volume_m3)
    if tank.level_spec === :constant
        return tank.fluid_level_m
    end
    if tank.level_spec === :area
        return max(volume_m3 / tank.tank_area_m2, tank.minimum_level_m)
    end
    return max(curve_value(tank.level_curve, volume_m3), tank.minimum_level_m)
end

"""
    tank_port_pressure(tank, flow_m3_s, volume_m3)

탱크로 q [m³/s]가 들어갈 때 포트 압력 p_T = p_press + ρ g h + Δp(q) [Pa]다. Δp는 국부 저항 식
q = C Δp/(Δp² + p_cr²)^¼ (C = S √(2/(ρ K)))을 거꾸로 푼 Δp = q √((q² + √(q⁴ + 4 C⁴ p_cr²))/(2 C⁴))다.
유량은 이중수여도 된다.
"""
function tank_port_pressure(tank::SHTank, flow_m3_s, volume_m3)
    law = tank.law
    density = tank.fluid.density_kg_m3
    bottom = tank.pressure_Pa + density * tank.gravity_m_s2 * tank_level(tank, volume_m3)
    # 층류 경계 p_cr = K ρ/2 (Re_cr ν/d)²와 유량 계수 C.
    velocity = law.critical_reynolds * tank.fluid.kinematic_viscosity_m2_s / law.diameter_m
    transition = law.forward_loss * density / 2 * velocity^2
    coefficient = law.area_m2 * sqrt(2 / (density * law.forward_loss))
    # C⁴ x⁴ − q⁴ x² − q⁴ p_cr² = 0의 양의 근 x² (q²로 묶어 q = 0에서도 정의된다).
    root = sqrt(flow_m3_s^4 + 4 * coefficient^4 * transition^2)
    drop = flow_m3_s * sqrt((flow_m3_s^2 + root) / (2 * coefficient^4))
    return bottom + drop
end

@inline function evaluate!(residual, jacobian, tank::SHTank, view, point, mode)
    row = view.internals[1]
    pressure_T, flow = seed_duals((across(point, view, 1), internal(point, view, 1)))
    # T로 q가 들어가고, 식은 p_T − p(q, V) = 0이다.
    stamp_sh_flows!(residual, jacobian, (port_node(view, 1), row), (flow, pressure_T - tank_port_pressure(tank,
        flow, state(point, view, 1))))
    return nothing
end

function state_derivatives!(dx, tank::SHTank, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1)
    return nothing
end

function component_outputs!(y, ::SHTank, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

"""
    SHVerticalPipe

SH Partially Filled Vertical Pipe LP의 부품이다 (생성 함수와 식은 `HydraulicPartiallyFilledVerticalPipeLP`).
"""
struct SHVerticalPipe <: Component
    area_m2::Float64
    hydraulic_diameter_m::Float64
    shape_factor::Float64
    length_m::Float64
    added_length_m::Float64
    roughness_term::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    height_m::Float64
    minimum_volume_m3::Float64
    fluid::HydraulicFluid
end

"""
    HydraulicPartiallyFilledVerticalPipeLP(; cross_section=:circular, diameter_m=0.1, area_m2=0.08,
        hydraulic_diameter_m=0.1, shape_factor=64, length_m=100, added_length_m=50, minimum_volume_m3=1e-4,
        laminar_reynolds=2000, turbulent_reynolds=4000, roughness_m=5e-5, elevation_A_m=50, elevation_B_m=0)

SH Partially Filled Vertical Pipe LP다. 포트 (A 위, B 아래), 입력 V [m³] (A 위 탱크의 액체 체적), 출력 l [m] (관 수위).
A가 B보다 H = z_A − z_B 위에 있다. q는 A에서 B로 흐르면 양이고 q_B = q, ρ와 g = 9.80665 m/s²는 일정하다.
- 운동량 (관성 없음): p_A − p_B + ρ g l = f(Re) (L + L_add)(l/H)/D_h ρ q|q|/(2 S²), Re = |q| D_h/(S ν).
  f = f_s/Re (Re ≤ Re_lam), f_H(Re) (Re ≥ Re_tur, Haaland), 그 사이는 f_s/Re_lam과 f_H(Re_tur)를 잇는 직선이다.
- 관 액체 체적 S L l/H, d(S L l/H)/dt = q_A − q.
- 모드 1 잠김 (V > V_min): q_A = q, l 멈춤. 모드 2 넘침 (l = H, q < 0): q_A = q.
  모드 3 빈 관 (l = l_min = V_min H/(S L), q > 0이 될 때): q_A = q = 0. 모드 0 그 밖: q_A = 0.
시작은 가득 찬 관 (l = H)이다. 검사: d 또는 S, D_h > 0, L > 0, L_add, ε ≥ 0, V_min > 0, H > 0, 0 < Re_lam < Re_tur.
"""
function HydraulicPartiallyFilledVerticalPipeLP(; cross_section=:circular, diameter_m=0.1, area_m2=0.08,
        hydraulic_diameter_m=0.1, shape_factor=64, length_m=100, added_length_m=50, minimum_volume_m3=1e-4,
        laminar_reynolds=2000, turbulent_reynolds=4000, roughness_m=5e-5, elevation_A_m=50, elevation_B_m=0)
    tube = HydraulicResistiveTube(; cross_section, diameter_m, area_m2, hydraulic_diameter_m, shape_factor, length_m,
        added_length_m, roughness_m, laminar_reynolds, turbulent_reynolds)
    minimum_volume_m3 = positive_liquid_parameter(minimum_volume_m3, :minimum_volume_m3)
    height_m = Float64(elevation_A_m - elevation_B_m)
    if height_m <= 0
        throw(ArgumentError("elevation_A_m must exceed elevation_B_m"))
    end
    return SHVerticalPipe(tube.area_m2, tube.hydraulic_diameter_m, tube.shape_factor, Float64(length_m),
        Float64(added_length_m), tube.roughness_term, tube.laminar_reynolds, tube.turbulent_reynolds, height_m,
        minimum_volume_m3, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(pipe::SHVerticalPipe, port_parameters)
    return SHVerticalPipe(pipe.area_m2, pipe.hydraulic_diameter_m, pipe.shape_factor, pipe.length_m,
        pipe.added_length_m, pipe.roughness_term, pipe.laminar_reynolds, pipe.turbulent_reynolds, pipe.height_m,
        pipe.minimum_volume_m3, port_parameters[1])
end

port_domains(::SHVerticalPipe) = (Hydraulic, Hydraulic)
component_states(::SHVerticalPipe) = 1
component_internals(::SHVerticalPipe) = 1
component_inputs(::SHVerticalPipe) = 1
component_outputs(::SHVerticalPipe) = 1
initial_states(pipe::SHVerticalPipe) = [pipe.height_m]
is_linear(::SHVerticalPipe) = false

"""
    vertical_pipe_minimum_level(pipe)

빈 관의 수위 l_min = V_min H/(S L) [m]다.
"""
vertical_pipe_minimum_level(pipe::SHVerticalPipe) = pipe.minimum_volume_m3 * pipe.height_m / (pipe.area_m2 * pipe.length_m)

# Haaland 마찰 계수 [−1.8 log₁₀(6.9/Re + (ε/(3.7 D_h))^1.11)]⁻². log₁₀ y = ln y/ln 10 (이중수).
sh_haaland_factor(roughness_term, reynolds) = (-1.8 * log(6.9 / reynolds + roughness_term) / log(10.0))^-2

"""
    vertical_pipe_friction(pipe, flow_m3_s, level_m)

수직관의 마찰 손실 f(Re) (L + L_add)(l/H)/D_h ρ q|q|/(2 S²) [Pa]다. 유량은 이중수여도 된다.
"""
function vertical_pipe_friction(pipe::SHVerticalPipe, flow_m3_s, level_m)
    density = pipe.fluid.density_kg_m3
    viscosity = pipe.fluid.kinematic_viscosity_m2_s
    diameter = pipe.hydraulic_diameter_m
    area = pipe.area_m2
    effective_length = (pipe.length_m + pipe.added_length_m) * level_m / pipe.height_m
    reynolds = abs(flow_m3_s) * diameter / (area * viscosity)
    if dual_value(reynolds) <= pipe.laminar_reynolds
        # 층류 f_s/Re를 곱해 f_s ν L_eff ρ q/(2 D_h² S)로 쓴다 (Re = 0에서도 정의된다).
        return pipe.shape_factor * viscosity * effective_length * density * flow_m3_s / (2 * diameter^2 * area)
    end
    if dual_value(reynolds) >= pipe.turbulent_reynolds
        factor = sh_haaland_factor(pipe.roughness_term, reynolds)
    else
        laminar_end = pipe.shape_factor / pipe.laminar_reynolds
        turbulent_start = sh_haaland_factor(pipe.roughness_term, pipe.turbulent_reynolds)
        fraction = (reynolds - pipe.laminar_reynolds) / (pipe.turbulent_reynolds - pipe.laminar_reynolds)
        factor = laminar_end + (turbulent_start - laminar_end) * fraction
    end
    return factor * effective_length / diameter * density * flow_m3_s * abs(flow_m3_s) / (2 * area^2)
end

# 모드 1 (잠김)과 2 (넘침)는 A로 흐른다 (q_A = q).
vertical_pipe_flows_through_a(mode) = mode in (1, 2)

@inline function evaluate!(residual, jacobian, pipe::SHVerticalPipe, view, point, mode)
    row = view.internals[1]
    flow_value = internal(point, view, 1)
    # 절점 보존식: B로 q가 나가고, 잠김·넘침이면 A로 q가 들어온다.
    add_flow!(residual, view, 2, -flow_value)
    add_jacobian!(jacobian, port_node(view, 2), row, -1.0)
    if vertical_pipe_flows_through_a(mode)
        add_flow!(residual, view, 1, flow_value)
        add_jacobian!(jacobian, port_node(view, 1), row, 1.0)
    end
    if mode == 3
        # 빈 관: q = 0.
        residual[row] += flow_value
        add_jacobian!(jacobian, row, row, 1.0)
        return nothing
    end
    level = state(point, view, 1)
    pressure_A, pressure_B, flow = seed_duals((across(point, view, 1), across(point, view, 2), flow_value))
    weight = pipe.fluid.density_kg_m3 * SH_STANDARD_GRAVITY * level
    momentum = pressure_A - pressure_B + weight - vertical_pipe_friction(pipe, flow, level)
    columns = (port_node(view, 1), port_node(view, 2), row)
    stamp_dual_rows!(residual, jacobian, (row,), columns, (momentum,))
    return nothing
end

@inline function state_derivatives!(dx, pipe::SHVerticalPipe, view, point, mode)
    rate = 0.0
    if mode == 0
        # S L/H dl/dt = −q (q_A = 0).
        rate = -internal(point, view, 1) * pipe.height_m / (pipe.area_m2 * pipe.length_m)
    end
    dx[view.states[1]] = rate
    return nothing
end

@inline function component_outputs!(y, ::SHVerticalPipe, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

# 감시 함수 세 개 (모두 상승 교차, 양수면 전환):
# (1) 잠김이면 V_min − V, 아니면 V − V_min. (2) 모드 0이면 min(l − H, −q) (넘치기 시작), 모드 2이면 q (넘침 끝).
# (3) 모드 0이면 min(l_min − l, q) (비기 시작), 모드 3이면 −(p_A − p_B + ρ g l) (위로 흐르기 시작).
component_guards(::SHVerticalPipe) = 3
guard_directions(::SHVerticalPipe) = (1, 1, 1)

@inline function guards!(g, pipe::SHVerticalPipe, view, point, mode)
    volume = input(point, view, 1)
    level = state(point, view, 1)
    flow = internal(point, view, 1)
    if mode == 1
        g[view.guards[1]] = pipe.minimum_volume_m3 - volume
    else
        g[view.guards[1]] = volume - pipe.minimum_volume_m3
    end
    g[view.guards[2]] = -1.0
    g[view.guards[3]] = -1.0
    if mode == 0
        g[view.guards[2]] = min(level - pipe.height_m, -flow)
        g[view.guards[3]] = min(vertical_pipe_minimum_level(pipe) - level, flow)
    elseif mode == 2
        g[view.guards[2]] = flow
    elseif mode == 3
        weight = pipe.fluid.density_kg_m3 * SH_STANDARD_GRAVITY * level
        g[view.guards[3]] = -(across(point, view, 1) - across(point, view, 2) + weight)
    end
    return nothing
end

function next_mode(::SHVerticalPipe, mode, guard)
    if guard == 1
        return mode == 1 ? 0 : 1
    end
    if guard == 2
        return mode == 0 ? 2 : 0
    end
    return mode == 0 ? 3 : 0
end

"""
    HydraulicFluidSH(; fluid=1, temperature_C=60, density_kg_m3=nothing, kinematic_viscosity_m2_s=nothing,
        bulk_modulus_Pa=nothing, trapped_air_fraction=0.005, viscosity_derating_factor=1)

SH Hydraulic Fluid 블록이다. 포트 하나로 연결 묶음의 유체를 정한다 (`CustomHydraulicFluid`와 같다).
유체 `fluid` (1–24, `sh_fluid_names()`)의 온도 `temperature_C` (°C) 물성을 `sh_fluid_properties`로 읽는다.
그 표는 공개 자료로 만들어 Simscape 표 (MathWorks 자료)와 다르다. `density_kg_m3`, `kinematic_viscosity_m2_s`,
`bulk_modulus_Pa`를 주면 그 값을 표 대신 쓴다. ν에는 점성 보정 계수를 곱한다. 섞인 공기 비율은 trapped_air_fraction이다.
"""
function HydraulicFluidSH(; fluid=1, temperature_C=60, density_kg_m3=nothing, kinematic_viscosity_m2_s=nothing,
        bulk_modulus_Pa=nothing, trapped_air_fraction=0.005, viscosity_derating_factor=1)
    viscosity_derating_factor = positive_liquid_parameter(viscosity_derating_factor, :viscosity_derating_factor)
    properties = sh_fluid_properties(fluid; temperature_C)
    density_kg_m3 = something(density_kg_m3, properties.density_kg_m3)
    kinematic_viscosity_m2_s = something(kinematic_viscosity_m2_s, properties.kinematic_viscosity_m2_s)
    bulk_modulus_Pa = something(bulk_modulus_Pa, properties.bulk_modulus_Pa)
    return CustomHydraulicFluid(; density_kg_m3, kinematic_viscosity_m2_s=kinematic_viscosity_m2_s *
        viscosity_derating_factor, bulk_modulus_Pa, air_fraction=trapped_air_fraction)
end
