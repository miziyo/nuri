# 케이스 파일로 3D 비압축성 유동 해석 (솔버 이름 "flow3d")을 실행한다.
# 설정마다 "auto"를 쓸 수 있고, 툴이 고른 값과 이유를 NuriCore.DecisionLog에 남긴다.

const AXIS_NAMES = ("x", "y", "z")
const AUTO_CELLS_ACROSS_BODY = 16
const AUTO_CELLS_ACROSS_DOMAIN = 32
const AUTO_CFL = 0.5
const AUTO_CFL_MOVING = 0.125
const AUTO_STEADY_TOLERANCE = 1e-5
const AUTO_FLOW_THROUGHS = 3
const MULTIGRID_BLOCK = 8

"""
    SteadyFactor()

시간에 따라 변하지 않는 유입: g(t) = 1.
"""
struct SteadyFactor end

(factor::SteadyFactor)(t) = 1.0

"""
    SineFactor(frequency_hz)

사인 유입 (DFG 3D-3Z: f = 1/16 Hz로 0 ≤ t ≤ 8 s 동안 반주기): g(t) = sin(2π f t).
"""
struct SineFactor
    frequency_hz::Float64
end

(factor::SineFactor)(t) = sin(2 * pi * factor.frequency_hz * t)

"""
    ParabolicChannelProfile(axis, lower, upper, peak_velocity, time_factor=SteadyFactor(), profile_axes=(접선 두 축))

관로의 포물선 유입 속도 (Schäfer·Turek 1996). 포물선 방향 축 s ∈ `profile_axes`마다 곱한다:

    u_axis = U_m g(t) Π_s 4 (s − a_s)(b_s − s) / (b_s − a_s)²

3D 사각 관로는 접선 두 축 (계수 16), 2D 경우 (z 방향 칸 몇 개 + 미끄럼 벽)는 한 축 (계수 4)이다.
[a, b]는 영역 범위, U_m (m/s)은 단면 중심의 최대 속도, g(t)는 시간 계수 (`SteadyFactor` 또는 `SineFactor`)다.
"""
struct ParabolicChannelProfile{G}
    axis::Int
    lower::NTuple{3, Float64}
    upper::NTuple{3, Float64}
    peak_velocity::Float64
    time_factor::G
    profile_axes::Vector{Int}
end

function ParabolicChannelProfile(axis, lower, upper, peak_velocity, time_factor=SteadyFactor(),
                                 profile_axes=[a for a in 1:3 if a != axis])
    if axis in profile_axes
        throw(ArgumentError("the inflow axis $(axis) cannot be a parabolic profile axis"))
    end
    return ParabolicChannelProfile(axis, lower, upper, peak_velocity, time_factor, collect(Int, profile_axes))
end

function (profile::ParabolicChannelProfile)(x, t)
    value = profile.peak_velocity * profile.time_factor(t)
    for a in profile.profile_axes
        width = profile.upper[a] - profile.lower[a]
        value *= 4 * (x[a] - profile.lower[a]) * (profile.upper[a] - x[a]) / width^2
    end
    return (profile.axis == 1 ? value : 0.0, profile.axis == 2 ? value : 0.0, profile.axis == 3 ? value : 0.0)
end

# 유입의 시간 계수 표: 없으면 일정, {type = "sine", frequency_hz = f}이면 sin(2π f t).
function time_factor_from_table(entry)
    table = get(entry, "time_profile", nothing)
    if table === nothing
        return SteadyFactor()
    end
    kind = get(table, "type", nothing)
    if kind == "steady"
        return SteadyFactor()
    elseif kind == "sine"
        return SineFactor(Float64(table["frequency_hz"]))
    end
    throw(ArgumentError("unknown inflow time_profile type $(repr(kind)); available: steady, sine"))
end

"""
    FlowCaseResult

`flow3d` 솔버의 결과: 해석 상태, 판단 기록, 정상 판정, 보고값 (`report`: 이름 → 값),
비정상 힘 기록 (`history`, 정상 해석이면 `nothing`), 온도 (`heat`: `HeatSolution`, 풀지 않았으면 `nothing`).
"""
struct FlowCaseResult
    simulation::Union{FlowSimulation, OctreeFlowSimulation, FreeSurfaceSimulation, AbstractInternalFlow, CompressibleSimulation, ZoneFlow}
    decisions::NuriCore.DecisionLog
    run_status::NamedTuple
    report::Vector{Pair{String, Float64}}
    history::Any
    heat::Any
end

FlowCaseResult(simulation, decisions, run_status, report, history) = FlowCaseResult(simulation, decisions, run_status, report, history, nothing)

# 되풀이되는 경계는 상자 유동의 균일 격자에서만 푼다.
function reject_periodic(condition::BoundaryCondition, where_text)
    if condition isa PeriodicBC
        throw(ArgumentError("a periodic boundary is not available for $(where_text); it needs a box flow with grid.type = \"uniform\""))
    end
    return nothing
end

# 경계 표 하나를 조건으로 바꾼다. 유입 속도의 최댓값 (m/s)도 돌려준다.
function boundary_from_table(entry, axis::Integer, side::Symbol, lower, upper)
    kind = entry isa AbstractString ? entry : get(entry, "type", nothing)
    if kind == "wall"
        velocity = entry isa AbstractString ? (0.0, 0.0, 0.0) : Tuple(Float64.(get(entry, "velocity", [0.0, 0.0, 0.0])))
        return (VelocityBC(velocity), maximum(abs, velocity))
    elseif kind == "slip"
        return (SlipBC(), 0.0)
    elseif kind == "outflow"
        return (OutflowBC(), 0.0)
    elseif kind == "periodic"
        return (PeriodicBC(), 0.0)
    elseif kind == "inflow"
        velocity = Tuple(Float64.(entry["velocity"]))
        return (VelocityBC(velocity), maximum(abs, velocity))
    elseif kind == "inflow_parabolic"
        peak = Float64(entry["peak_velocity"])
        profile = ParabolicChannelProfile(axis, Tuple(Float64.(lower)), Tuple(Float64.(upper)), side == :lower ? peak : -peak,
                                          time_factor_from_table(entry),
                                          Int.(get(entry, "profile_axes", [a for a in 1:3 if a != axis])))
        return (VelocityBC(profile), abs(peak))
    end
    throw(ArgumentError("unknown boundary type $(repr(kind)) on $(side) $(AXIS_NAMES[axis]); available: wall, slip, inflow, inflow_parabolic, outflow, periodic"))
end

"""
    run_flow3d(params; base_directory=".", log=DecisionLog(), monitor=nothing, initial_field=nothing) -> FlowCaseResult

케이스 표 (TOML을 읽은 사전)로 해석한다. `initial_field`에 이전 해석 상태 (`FlowSimulation`, 보통 거친 격자)를 주면
그 속도를 보간해 시작한다 (격자 차례 풀기: 정상 해는 시작값과 무관하므로 정상에 빨리 닿는다).
형상 안쪽의 정상 흐름에서는 `InternalFlowSimulation`을 준다 (`start_from!`). 표:

- `[fluid]`: `viscosity` (동점성 계수 m²/s), `density` (kg/m³, 기본 1). 온도도 풀려면 `conductivity` (W/(m K)), `specific_heat` (J/(kg K)),
  부력을 넣으려면 `expansion` (부피 팽창률 1/K). 균일 격자에서만 온도를 푼다.
- `[temperature]` (선택): `initial` (처음 온도 K), `reference` (부력이 0인 온도 K), `gravity` (m/s², 기본 [0, 0, −9.81]),
  `disturbance` (K: 처음 온도에 넣는 작은 흔들림. 아래에서 데우는 층은 흔들림이 있어야 돌기 시작한다). 모두 "auto"를 쓸 수 있다.
- `[[heat]]` (선택): 상자 면의 일부에만 주는 열 조건. `side` ("x_min", …), `lower`, `upper` (네모의 두 모서리 m), `name`, `temperature` (K) 또는 `heat_flux` (W/m²).
- `[gas]` (선택): 이상 기체의 압축성 유동 (충격파)으로 푼다. 이때 쓰는 표는 `run_flow3d_compressible`에 있다.
- `[[zone]]` (선택): 물, 공기, 고체처럼 맞닿은 여러 구역의 흐름과 열전달로 푼다. 이때 쓰는 표는 `run_flow3d_zones`에 있다.
- `[free_surface]` (선택): 물과 공기의 자유 수면 유동으로 푼다. 이때 쓰는 표는 `run_flow3d_free_surface`에 있다.
- `[viscosity_model]` (선택): 변형 속도 γ에 따라 변하는 점성. `type` = "cross", "carreau" (`zero_shear`, `infinite_shear` (m²/s), `time_constant` (s), `exponent`),
  "power_law" (`consistency`, `exponent`, `minimum`, `maximum`), "herschel_bulkley" (`zero_shear`, `yield_stress` (m²/s²), `consistency`, `exponent`).
  이때 `[fluid] viscosity`는 자동 설정에만 쓰는 대표값이다 (식이 내는 가장 작은 점성을 권한다). 균일 격자에서만 푼다.
- `[polymer]` (선택): 점탄성 유체 (Oldroyd-B). `viscosity` (고분자가 더하는 동점성 계수 m²/s), `relaxation_time` (s). `[fluid] viscosity`는 용매의 몫이다. 몸, 온도와 함께 풀지 않는다.
- `[driving]` (선택): `acceleration` (m/s²), 유체 전체를 미는 힘을 밀도로 나눈 값. 되풀이되는 관로의 압력 기울기를 대신한다.
- `[[porous]]` (선택): 다공질 구역. `lower`, `upper` (m), `darcy` (1/m²), `forchheimer` (1/m) (방향마다의 값 세 개), `name`. 균일 격자에서만 푼다.
- `[[port]]`, `[[wall]]` (선택): STEP·STL 형상 안쪽의 유동으로 푼다. 이때 쓰는 표는 `run_flow3d_internal`에 있다.
- `[domain]`: `lower`, `upper` (m).
- `[boundary]`: `x_min`, `x_max`, `y_min`, … 마다 `"wall"`, `"slip"`, `"outflow"`, `"periodic"` (마주 보는 두 면에 함께 준다. 균일 격자에서만) 또는 표
  `{type = "wall", velocity = [...]}`, `{type = "inflow", velocity = [...]}`, `{type = "inflow_parabolic", peak_velocity = U_m}`.
  온도를 풀면 `"wall"`과 `"slip"` 표에 `temperature` (K)나 `heat_flux` (W/m², 유체로 들어가면 양수)를 준다 (없으면 단열). 유입 표에는 `temperature`를 꼭 준다.
  `inflow_parabolic`은 `profile_axes` (포물선 방향 축 번호, 기본: 접선 두 축)와 `time_profile = {type = "sine", frequency_hz = f}`로 U_m sin(2π f t)를 줄 수 있다.
- `[motion]` (선택): 몸의 정해진 운동 (`RigidMotion`). `center` (기본: 몸 상자 중심), `velocity`, `amplitude`,
  `frequency_hz`, `angular_velocity`.
- `[geometry]` (선택): 몸 (`NuriGeometry.shape_from_table`).
- `[fixed_geometry]` (선택): `[motion]`으로 움직이는 몸과 함께 있는 멈춘 몸 (통의 벽, 방해판). 표는 `[geometry]`와 같다.
  두 몸이 겹치면 안 된다. 균일 격자에서만 푼다.
- `[grid]`: `type` ("uniform" 기본, "octree": `run_flow3d_octree`), `cell_size` (m 또는 "auto"),
  `body_surface` (물체의 표면을 다루는 방법. "cut": 표면으로 칸을 자른다 (`cut_body_region`, 2차 정확). "smooth": 표면을 두 칸 폭으로 번지게 한다 (BDIM, 1차 정확).
  "auto": 쓸 수 있으면 "cut").
- `[time]`: `mode` ("steady": 정상까지, "transient": `end_time`까지 힘을 기록, "auto": 정상),
  `cfl`, `end_time` (s), `steady_tolerance`, `scheme` ("quick", "central", "auto"),
  `initial` ("rest", "inflow", "auto"), `statistics_start` (s, 비정상 통계를 낼 시작 시각, 기본 0).
- `[report]` (선택): `reference_area` (m²), `reference_velocity` (m/s), `force_method`
  ("control_volume" 기본: 몸을 둘러싼 상자의 운동량 수지, 2D DFG D/7.8에서 기준값과 0.7%;
  "surface": 표면 적분, 같은 경우 −3%), `force_box_margin` (칸 수, 기본 4. 옥트리에서 몸의 표면으로 칸을 자르면 2),
  `[[report.probes]]` (`name`, `point`), `[[report.pressure_differences]]` (`name`, `first`, `second`),
  `reference_length` (m, 비정상에서 Strouhal 수 St = f L / U를 낸다).
- `[output]` (선택): `vtk` (마지막 장), `history` (비정상 기록 CSV: 몸이 있으면 힘, 없으면 `[[report.probes]]`의 속도).

비정상 결과 보고값: 힘 계수 성분마다 `_max`, `_min`, `_mean` (`statistics_start` 뒤),
양력 방향 (y)의 진동수 `frequency_y_hz`와 `strouhal_y`. 상향 교차 횟수, 교차 구간의 시간 비율, 최장 공백의 주기 수,
교차 간격의 변동계수는 `frequency_y_crossings`, `frequency_y_coverage`, `frequency_y_longest_gap_periods`,
`frequency_y_period_cv`에 각각 기록한다. 이 네 값은 반올림 한계로 진동수를 표시하지 않은 경우에도 원신호의
교차 분포를 나타낸다. 몸이 움직이면 힘은 검사 체적 (몸이 지나는 영역을 감싼 상자)로 잰다.
"""
function run_flow3d(params::AbstractDict; base_directory::AbstractString=".",
                    log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing, initial_field=nothing)
    if haskey(params, "gas")
        if initial_field !== nothing
            throw(ArgumentError("initial_field is not available for compressible flow"))
        end
        return run_flow3d_compressible(params; base_directory=base_directory, log=log, monitor=monitor)
    end
    if haskey(params, "zone")
        if initial_field !== nothing
            throw(ArgumentError("initial_field is not available for flow with [[zone]]"))
        end
        return run_flow3d_zones(params; base_directory=base_directory, log=log, monitor=monitor)
    end
    if haskey(params, "free_surface")
        reject_box_materials(params, "free surface flow")
        if initial_field !== nothing
            throw(ArgumentError("initial_field is not available for free surface flow"))
        end
        return run_flow3d_free_surface(params; base_directory=base_directory, log=log, monitor=monitor)
    end
    if is_internal_flow_case(params)
        reject_box_materials(params, "internal flow"; allowed=("porous",))
        return run_flow3d_internal(params; base_directory=base_directory, log=log, monitor=monitor, initial_field=initial_field)
    end
    fluid = get(params, "fluid", Dict{String, Any}())
    if !haskey(fluid, "viscosity")
        throw(ArgumentError("flow3d needs [fluid] viscosity (kinematic, m^2/s)"))
    end
    grid_type = get(get(params, "grid", Dict{String, Any}()), "type", "uniform")
    if grid_type == "octree"
        reject_box_materials(params, "grid.type = \"octree\"")
        if solves_box_heat(params)
            throw(ArgumentError("the temperature needs grid.type = \"uniform\""))
        end
        if initial_field !== nothing
            throw(ArgumentError("initial_field is only available for grid.type = \"uniform\""))
        end
        return run_flow3d_octree(params; base_directory=base_directory, log=log, monitor=monitor)
    elseif grid_type != "uniform"
        throw(ArgumentError("unknown grid.type $(repr(grid_type)); available: uniform, octree"))
    end
    nu = Float64(fluid["viscosity"])
    viscosity_model = haskey(params, "viscosity_model") ? viscosity_model_from_table(params["viscosity_model"]) : nothing
    porous_zones, porous_names = porous_zones_from_tables(params)
    polymer_model = haskey(params, "polymer") ? polymer_model_from_table(params["polymer"]) : nothing
    acceleration = driving_acceleration(params)
    density = Float64(get(fluid, "density", 1.0))
    domain = get(params, "domain", nothing)
    if domain === nothing
        throw(ArgumentError("flow3d needs a [domain] table with lower and upper corners"))
    end
    lower = Float64.(domain["lower"])
    upper = Float64.(domain["upper"])
    extent = upper .- lower
    if any(extent .<= 0)
        throw(ArgumentError("domain upper must be larger than lower, got $(lower) .. $(upper)"))
    end
    shape = haskey(params, "geometry") ? shape_from_table(params["geometry"]; base_directory=base_directory, log=log) : nothing
    motion = haskey(params, "motion") ? motion_from_table(params["motion"], shape) : nothing
    fixed_shape = haskey(params, "fixed_geometry") ? shape_from_table(params["fixed_geometry"]; base_directory=base_directory, log=log) : nothing
    if fixed_shape !== nothing && motion === nothing
        throw(ArgumentError("[fixed_geometry] needs a moving body ([motion]); without a motion, put the shape in [geometry]"))
    end

    grid_table = get(params, "grid", Dict{String, Any}())
    h_target = NuriCore.decide_setting!(log, grid_table, "cell_size"; name="grid.cell_size") do
        automatic_cell_size(shape, extent)
    end
    boundary_table = get(params, "boundary", Dict{String, Any}())
    grid, adjusted_upper = fit_grid(lower, upper, Float64(h_target), log, boundary_table)
    warn_coarse_body!(log, shape, grid.h)

    lower_conditions = BoundaryCondition[]
    upper_conditions = BoundaryCondition[]
    reference_velocity = 0.0
    inflow = nothing
    for axis in 1:3
        for side in (:lower, :upper)
            key = AXIS_NAMES[axis] * (side == :lower ? "_min" : "_max")
            entry = get(boundary_table, key, "wall")
            condition, speed = boundary_from_table(entry, axis, side, lower, adjusted_upper)
            reference_velocity = max(reference_velocity, speed)
            push!(side == :lower ? lower_conditions : upper_conditions, condition)
            is_inflow = !(entry isa AbstractString) && startswith(String(get(entry, "type", "")), "inflow")
            if is_inflow && inflow === nothing
                inflow = (condition, axis, side == :lower ? lower[axis] : adjusted_upper[axis], key)
            end
        end
    end
    if motion !== nothing
        reference_velocity = max(reference_velocity, largest_body_speed(motion, shape))
    end
    heat_case = solves_box_heat(params) ? box_heat_from_tables(params, grid, nu, density, log) : nothing
    heat = heat_case === nothing ? nothing : heat_case.heat
    if heat !== nothing
        reference_velocity = max(reference_velocity, buoyant_speed(heat, grid))
    end
    boundaries = DomainBoundaries(Tuple(lower_conditions), Tuple(upper_conditions))
    cuts_body = choose_body_surface!(log, params, shape, boundaries, lower, adjusted_upper; solves_more=heat !== nothing || any(!=(0), acceleration))
    if any(!=(0), acceleration)
        total_nu = nu + (polymer_model === nothing ? 0.0 : polymer_model.viscosity)
        reference_velocity = max(reference_velocity, driven_speed(acceleration, extent, periodic_axes(boundaries), total_nu))
    end
    if reference_velocity == 0
        throw(ArgumentError("flow3d needs at least one moving wall, inflow, moving body, buoyancy or [driving] acceleration (all velocities are zero)"))
    end

    time_table = get(params, "time", Dict{String, Any}())
    mode = NuriCore.decide_setting!(log, time_table, "mode"; name="time.mode") do
        if motion === nothing
            ("steady", "몸이 움직이지 않음: 정상 상태까지 풀고 그 해를 보고한다")
        else
            ("transient", "몸이 움직임: end_time까지 풀며 힘을 단계마다 기록한다")
        end
    end
    if mode != "steady" && mode != "transient"
        throw(ArgumentError("unknown time.mode $(repr(mode)); available: steady, transient, auto"))
    end
    length_scale = shape === nothing ? minimum(extent) : minimum(box_extent(bounding_box(shape)))
    scheme_name = NuriCore.decide_setting!(log, time_table, "scheme"; name="time.scheme") do
        peclet = reference_velocity * grid.h / nu
        if peclet > 2
            ("quick", "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)) > 2: 중심 보간은 진동하므로 QUICK")
        else
            ("central", "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)) ≤ 2: 중심 보간이 진동 없이 2차 정확")
        end
    end
    scheme = scheme_name == "quick" ? QuickScheme() : (scheme_name == "central" ? CentralScheme() :
        throw(ArgumentError("unknown scheme $(repr(scheme_name)); available: quick, central, auto")))
    cfl = NuriCore.decide_setting!(log, time_table, "cfl"; name="time.cfl") do
        if motion === nothing
            (AUTO_CFL, "명시적 2단 전진의 대류·확산 안정 한계의 절반")
        else
            (AUTO_CFL_MOVING, "움직이는 몸: BDIM 전이층이 몸 가속을 늦게 따라가 비정상 힘 오차가 CFL에 비례한다 (진동 구 관성 힘 CFL 0.5에서 −15%, 0.125에서 −1%)")
        end
    end
    end_time = NuriCore.decide_setting!(log, time_table, "end_time"; name="time.end_time") do
        longest = maximum(extent)
        if heat !== nothing && heat.expansion != 0
            return automatic_buoyant_end_time(heat, nu, extent, reference_velocity)
        end
        viscous_time = length_scale^2 / nu
        value = max(AUTO_FLOW_THROUGHS * longest / reference_velocity, min(viscous_time, 20 * longest / reference_velocity))
        (value, "영역 통과 시간 L/U = $(round(longest / reference_velocity; sigdigits=3)) s의 $(AUTO_FLOW_THROUGHS)배와 점성 시간 중 긴 쪽 (통과 시간 20배 이하). 정상에 먼저 닿으면 멈춤")
    end
    steady_tolerance = NuriCore.decide_setting!(log, time_table, "steady_tolerance"; name="time.steady_tolerance") do
        (AUTO_STEADY_TOLERANCE, "무차원 시간 미분 max|∂u/∂t| L/U² 한계")
    end

    if initial_field !== nothing
        time_table = merge(time_table, Dict{String, Any}("initial" => "previous"))
    end
    initial_name = NuriCore.decide_setting!(log, time_table, "initial"; name="time.initial") do
        if inflow === nothing
            ("rest", "유입 면이 없음: 정지 상태에서 시작")
        else
            ("inflow", "유입 면 $(inflow[4])의 속도를 영역 전체로 늘여 시작: 정지에서 시작하는 것보다 정상에 빨리 닿음 (정상 해는 시작값과 무관)")
        end
    end
    initial_velocity = (0.0, 0.0, 0.0)
    if initial_name == "inflow"
        if inflow === nothing
            throw(ArgumentError("time.initial = \"inflow\" needs an inflow boundary"))
        end
        condition, inflow_axis, inflow_coordinate, _ = inflow
        initial_velocity = x -> condition.velocity(replace_coordinate(x, inflow_axis, inflow_coordinate), 0.0)
    elseif initial_name == "previous"
        if initial_field === nothing
            throw(ArgumentError("time.initial = \"previous\" is only available through the Julia API (initial_field)"))
        end
        initial_velocity = x -> velocity_at(initial_field, x)
    elseif initial_name != "rest"
        throw(ArgumentError("unknown time.initial $(repr(initial_name)); available: rest, inflow, auto"))
    end
    if cuts_body
        region = cut_body_region(shape, boundaries, lower, adjusted_upper)
        simulation = InternalFlowSimulation(region, grid.h; grid=cut_body_grid(region, grid.h), nu=nu, density=density, scheme=scheme, cfl=Float64(cfl),
                                            reference_velocity=reference_velocity, reference_length=length_scale)
        start_body_flow!(simulation, initial_velocity)
    else
        simulation = FlowSimulation(grid, boundaries; nu=nu, density=density, shape=shape, scheme=scheme,
                                    cfl=Float64(cfl), reference_velocity=reference_velocity,
                                    initial_velocity=initial_velocity, motion=motion, heat=heat,
                                    viscosity_model=viscosity_model, porous_zones=porous_zones, fixed_shape=fixed_shape,
                                    polymer_model=polymer_model, acceleration=acceleration)
    end
    report_table = get(params, "report", Dict{String, Any}())
    recorder, probe_rows = nothing, nothing
    if mode == "steady"
        limits = cuts_body ? (;) : (length_scale=length_scale,)
        status = run_until_steady!(simulation; end_time=Float64(end_time), steady_tolerance=Float64(steady_tolerance), monitor=monitor, limits...)
        if !status.steady
            push!(log, NuriCore.SettingDecision("result.steady", false, :auto,
                "end_time까지 정상에 닿지 않음 (잔차 $(round(status.residual; sigdigits=3))). 비정상 흐름이거나 end_time이 짧음"))
        end
    else
        if cuts_body
            recorder = BodyForceRecorder(simulation, BodyForceBox(simulation, shape, force_box_margin(report_table, simulation)))
        elseif shape !== nothing
            box_lower, box_upper = force_box(simulation, shape, motion, report_table, Float64(end_time))
            if get(report_table, "force_method", "control_volume") == "control_volume"
                check_force_box(porous_zones, box_lower, box_upper)
                check_fixed_body(simulation, box_lower, box_upper)
            end
            record_surface = get(report_table, "force_method", "control_volume") == "surface"
            recorder = TransientForceRecorder(simulation, box_lower, box_upper; record_surface=record_surface)
        end
        if shape === nothing && haskey(get(params, "output", Dict{String, Any}()), "history")
            probe_rows = Vector{Float64}[]
        end
        probes = [Tuple(Float64.(probe["point"])) for probe in get(report_table, "probes", Any[])]
        function transient_monitor(current)
            if probe_rows !== nothing
                push!(probe_rows, [current.time; [velocity_at(current, point)[d] for point in probes for d in 1:3]])
            end
            if monitor !== nothing && current.steps % 100 == 0
                monitor(current, NaN)
            end
            return nothing
        end
        progress = run_transient!(simulation; end_time=Float64(end_time), recorder=recorder, monitor=transient_monitor, monitor_every=1)
        status = (steady=false, time=progress.time, steps=progress.steps, residual=NaN)
    end
    statistics_start = Float64(get(time_table, "statistics_start", 0.0))
    report = (cuts_body ? body_flow_report : build_report)(simulation, shape, report_table; recorder=recorder, statistics_start=statistics_start)
    if heat_case !== nothing
        append!(report, box_heat_report(simulation, heat_case, report_table))
    end
    if !cuts_body
        append!(report, porous_report(simulation, porous_names))
    end
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_flow_vtk(joinpath(base_directory, output["vtk"]), simulation)
    end
    if haskey(output, "history")
        path = joinpath(base_directory, output["history"])
        if recorder !== nothing
            write_force_history(path, recorder, simulation, report_table)
        elseif probe_rows !== nothing && haskey(report_table, "probes")
            write_probe_history(path, [String(probe["name"]) for probe in report_table["probes"]], probe_rows)
        else
            throw(ArgumentError("output.history needs time.mode = \"transient\" and a body or [[report.probes]]"))
        end
    end
    return FlowCaseResult(simulation, log, status, report, recorder)
end

"""
    motion_from_table(table, shape) -> RigidMotion

`[motion]` 표를 `RigidMotion`으로 바꾼다. `center`가 없으면 몸 상자의 중심을 쓴다.
"""
function motion_from_table(table::AbstractDict, shape)
    if shape === nothing
        throw(ArgumentError("[motion] needs a [geometry] body"))
    end
    box = bounding_box(shape)
    center = haskey(table, "center") ? Float64.(table["center"]) : [(box.lo[a] + box.hi[a]) / 2 for a in 1:3]
    return RigidMotion(; center=center,
        velocity=Float64.(get(table, "velocity", [0.0, 0.0, 0.0])),
        amplitude=Float64.(get(table, "amplitude", [0.0, 0.0, 0.0])),
        frequency_hz=Float64(get(table, "frequency_hz", 0.0)),
        angular_velocity=Float64.(get(table, "angular_velocity", [0.0, 0.0, 0.0])))
end

# 몸 위 점의 가장 큰 속력 (m/s): |U₀| + 2π f |A| + |Ω| r_max. r_max는 회전축에서 몸 상자의 가장 먼 모서리까지.
function largest_body_speed(motion::RigidMotion, shape)
    translation = sqrt(sum(motion.velocity[a]^2 for a in 1:3))
    oscillation = 2 * pi * motion.frequency_hz * sqrt(sum(motion.amplitude[a]^2 for a in 1:3))
    if !is_turning(motion)
        return translation + oscillation
    end
    radius, _, _ = turning_extent(motion, bounding_box(shape))
    return translation + oscillation + sqrt(sum(abs2, motion.angular_velocity)) * radius
end

# 힘 상자: 몸 상자 (움직이면 end_time까지 지나는 영역)를 `force_box_margin` 칸만큼 넓히고 영역 경계에서 자른다.
function force_box(simulation::FlowSimulation, shape, motion, table::AbstractDict, end_time::Float64)
    grid = simulation.grid
    margin = Int(get(table, "force_box_margin", 4)) * grid.h
    body_box = motion === nothing ? bounding_box(shape) : swept_bounding_box(shape, motion, 0.0, end_time; samples=256)
    box_lower = [max(body_box.lo[a] - margin, grid.origin[a]) for a in 1:3]
    box_upper = [min(body_box.hi[a] + margin, domain_upper(grid)[a]) for a in 1:3]
    return (box_lower, box_upper)
end

# 멈춘 몸이 힘 상자에 걸치면 그 몸이 받는 힘이 섞인다.
function check_fixed_body(simulation::FlowSimulation, box_lower, box_upper)
    simulation.fixed === nothing && return nothing
    grid = simulation.grid
    for cell in interior_cells(grid)
        point = cell_center(grid, cell)
        inside = all(a -> box_lower[a] < point[a] < box_upper[a], 1:3)
        if inside && signed_distance(simulation.fixed.shape, point) < 0
            throw(ArgumentError("[fixed_geometry] reaches into the box used for the body force; reduce report.force_box_margin or use report.force_method = \"surface\""))
        end
    end
    return nothing
end

"""
    write_force_history(path, recorder, simulation, table)

비정상 힘 기록을 CSV로 쓴다: `time_s, force_x_N, force_y_N, force_z_N` (검사 체적, tⁿ⁺¹ᐟ²).
기준 면적과 속도가 있으면 계수 `c_x, c_y, c_z`도 쓴다. 몸이 돌면 회전축 둘레의 모멘트 `torque_N_m`도 쓴다 (`body_torque`).
"""
function write_force_history(path::AbstractString, recorder, simulation, table::AbstractDict)
    dynamic = dynamic_force_scale(simulation, table)
    open(path, "w") do io
        header = "time_s,force_x_N,force_y_N,force_z_N"
        if dynamic !== nothing
            header *= ",c_x,c_y,c_z"
        end
        if !isempty(recorder.torques)
            header *= ",torque_N_m"
        end
        println(io, header)
        for n in eachindex(recorder.times)
            force = recorder.forces[n]
            line = @sprintf("%.8g,%.8g,%.8g,%.8g", recorder.times[n], force[1], force[2], force[3])
            if dynamic !== nothing
                line *= @sprintf(",%.8g,%.8g,%.8g", force[1] / dynamic, force[2] / dynamic, force[3] / dynamic)
            end
            if !isempty(recorder.torques)
                line *= @sprintf(",%.8g", recorder.torques[n])
            end
            println(io, line)
        end
    end
    return path
end

# ½ ρ U² A (N). 기준값이 없으면 nothing.
function dynamic_force_scale(simulation, table::AbstractDict)
    if haskey(table, "reference_area") && haskey(table, "reference_velocity")
        return 0.5 * simulation.density * Float64(table["reference_velocity"])^2 * Float64(table["reference_area"])
    end
    return nothing
end

# 이 표가 있으면 표면으로 칸을 자르는 풀이를 쓸 수 없다.
const SMOOTH_BODY_TABLES = ("motion", "fixed_geometry", "viscosity_model", "porous", "polymer")

# 물체의 표면으로 칸을 자를 것인가 (`grid.body_surface`). 물체가 없으면 거짓이다. `solves_more`이면 온도나 미는 힘도 푼다.
function choose_body_surface!(log::NuriCore.DecisionLog, params::AbstractDict, shape, boundaries::DomainBoundaries, lower, upper; solves_more::Bool=false)
    if shape === nothing
        return false
    end
    tables = filter(name -> haskey(params, name), collect(SMOOTH_BODY_TABLES))
    force_method = get(get(params, "report", Dict{String, Any}()), "force_method", "control_volume")
    obstacle = if !isempty(tables)
        "[$(tables[1])]과 함께 풀 수 없다"
    elseif solves_more
        "온도나 미는 힘과 함께 풀 수 없다"
    elseif force_method != "control_volume"
        "힘을 표면 적분 (report.force_method = $(repr(force_method)))으로 잰다"
    else
        cut_body_obstacle(shape, boundaries, lower, upper)
    end
    choice = NuriCore.decide_setting!(log, get(params, "grid", Dict{String, Any}()), "body_surface"; name="grid.body_surface") do
        obstacle === nothing ? ("cut", "물체의 표면으로 칸을 자른다: 힘이 칸 크기의 제곱에 비례해 정확해진다") :
                               ("smooth", "표면을 두 칸 폭으로 번지게 한다 (1차 정확). 칸을 자르는 방법을 쓰지 못하는 이유: $(obstacle)")
    end
    if choice != "cut" && choice != "smooth"
        throw(ArgumentError("unknown grid.body_surface $(repr(choice)); available: cut, smooth, auto"))
    elseif choice == "cut" && obstacle !== nothing
        throw(ArgumentError("grid.body_surface = \"cut\" is not available here: $(obstacle)"))
    end
    return choice == "cut"
end

# `initial_velocity`는 정지 상태 (수 세 개)이거나 점의 함수다. 정지 상태면 이미 만든 상태 (유입만 있고 발산이 0)를 그대로 쓴다.
start_body_flow!(simulation::AbstractInternalFlow, initial_velocity::Tuple) = simulation
start_body_flow!(simulation::AbstractInternalFlow, initial_velocity) = start_from_velocity!(simulation, initial_velocity)

replace_coordinate(x, axis, value) = (axis == 1 ? value : x[1], axis == 2 ? value : x[2], axis == 3 ? value : x[3])

# 자동 칸 크기: 몸이 있으면 가장 얇은 변에 칸 16개, 없으면 가장 짧은 영역 변에 칸 32개.
function automatic_cell_size(shape, extent)
    if shape === nothing
        h = minimum(extent) / AUTO_CELLS_ACROSS_DOMAIN
        return (h, "몸이 없음: 가장 짧은 영역 변 $(round(minimum(extent); sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_DOMAIN)개")
    end
    thinnest = minimum(box_extent(bounding_box(shape)))
    h = thinnest / AUTO_CELLS_ACROSS_BODY
    return (h, "몸의 가장 얇은 변 $(round(thinnest; sigdigits=4)) m에 칸 $(AUTO_CELLS_ACROSS_BODY)개 (BDIM 전이 폭 2h가 몸 크기의 1/8)")
end

# 축 `axis`의 두 끝이 모두 미끄럼 벽인가. 온도나 열유속을 준 벽은 두께 방향으로 온도가 변하므로 세지 않는다.
function is_mirrored(boundary_table, axis::Integer)
    return all(("_min", "_max")) do side
        get(boundary_table, AXIS_NAMES[axis] * side, "wall") in ("slip", Dict("type" => "slip"))
    end
end

"""
    fit_grid(lower, upper, h_target, log, boundary_table) -> (StaggeredGrid, adjusted_upper)

다중격자가 여러 층을 쓰도록 칸 수를 8의 배수로 맞춘다. 칸 크기가 변을 짝수 개로 정확히 나누면 그 수를 그대로 쓴다.
두 끝이 미끄럼 벽인 방향은 칸 하나도 된다 (2D 문제). 두께를 칸 크기와 같게 주면 칸 하나로 푼다.
가장 짧은 변은 길이를 지키고 h를 정한다 (h = L_min / N_min). 다른 변은 칸 수를 반올림하고 위쪽 끝을 옮긴다.
옮긴 길이는 판단 기록에 남긴다.
"""
function fit_grid(lower, upper, h_target::Float64, log::NuriCore.DecisionLog, boundary_table::AbstractDict)
    extent = upper .- lower
    shortest_axis = argmin(extent)
    shortest_cells = max(MULTIGRID_BLOCK, MULTIGRID_BLOCK * round(Int, extent[shortest_axis] / h_target / MULTIGRID_BLOCK))
    # 이 칸 수를 8의 배수로 바꾸지 않고 그대로 쓰는가 (예: 2D 문제의 얇은 방향 칸 1개나 2개).
    keeps(cells, axis) = abs(cells - round(cells)) < 1e-6 && (iseven(round(Int, cells)) || (round(Int, cells) == 1 && is_mirrored(boundary_table, axis)))
    exact_cells = extent[shortest_axis] / h_target
    if keeps(exact_cells, shortest_axis)
        shortest_cells = round(Int, exact_cells)
    end
    h = extent[shortest_axis] / shortest_cells
    dims = zeros(Int, 3)
    adjusted_upper = copy(upper)
    for a in 1:3
        cells = extent[a] / h
        rounded = max(MULTIGRID_BLOCK, MULTIGRID_BLOCK * round(Int, cells / MULTIGRID_BLOCK))
        if keeps(cells, a)
            rounded = round(Int, cells)
        end
        dims[a] = rounded
        adjusted_upper[a] = lower[a] + rounded * h
        if abs(adjusted_upper[a] - upper[a]) > 1e-9 * max(1.0, abs(upper[a]))
            push!(log, NuriCore.SettingDecision("grid.domain_$(AXIS_NAMES[a])_max", adjusted_upper[a], :auto,
                "칸 수를 다중격자에 맞게 $(rounded)개로 맞추어 위쪽 끝을 $(upper[a]) → $(round(adjusted_upper[a]; sigdigits=6)) m로 옮김"))
        end
    end
    push!(log, NuriCore.SettingDecision("grid.dims", Tuple(dims), :auto,
        "h = $(round(h; sigdigits=4)) m, 칸 $(prod(dims))개"))
    return (StaggeredGrid(Tuple(lower), h, Tuple(dims)), adjusted_upper)
end

function build_report(simulation::FlowSimulation, shape, table::AbstractDict; recorder=nothing, statistics_start::Float64=0.0)
    report = Pair{String, Float64}[]
    push!(report, "max_divergence_1_per_s" => max_divergence(simulation))
    dynamic = dynamic_force_scale(simulation, table)
    method = get(table, "force_method", "control_volume")
    if method != "surface" && method != "control_volume"
        throw(ArgumentError("unknown report.force_method $(repr(method)); available: surface, control_volume"))
    end
    if shape !== nothing && recorder === nothing
        grid = simulation.grid
        margin = Int(get(table, "force_box_margin", 4)) * grid.h
        body_box = bounding_box(shape)
        # 상자가 영역 경계를 넘으면 경계 면에서 자른다. 벽 면의 응력은 상자 면 적분에 들어가므로 몸의 힘만 남는다.
        box_lower = [max(body_box.lo[a] - margin, grid.origin[a]) for a in 1:3]
        box_upper = [min(body_box.hi[a] + margin, domain_upper(grid)[a]) for a in 1:3]
        if method == "surface"
            pressure_part, viscous_part, _ = surface_force(simulation, shape)
            force = pressure_part .+ viscous_part
        else
            if simulation.porosity !== nothing
                check_force_box(simulation.porosity.zones, box_lower, box_upper)
            end
            force = control_volume_force(simulation, box_lower, box_upper)
        end
        push_force_report!(report, force, dynamic)
    end
    if recorder !== nothing && !isempty(recorder.times)
        push_transient_report!(report, recorder, table, dynamic, method, statistics_start)
        push_torque_report!(report, recorder, statistics_start)
    end
    current_shape = shape
    if shape !== nothing && simulation.motion !== nothing
        current_shape = MovingShape(shape, simulation.motion, simulation.time)
    end
    shape = current_shape
    for probe in get(table, "probes", Any[])
        point = Tuple(Float64.(probe["point"]))
        velocity = velocity_at(simulation, point)
        push!(report, "$(probe["name"])_pressure" => simulation.density * pressure_at(simulation, point))
        for d in 1:3
            push!(report, "$(probe["name"])_u$(AXIS_NAMES[d])" => velocity[d])
        end
    end
    for pair in get(table, "pressure_differences", Any[])
        first = Tuple(Float64.(pair["first"]))
        second = Tuple(Float64.(pair["second"]))
        # 몸 표면 위의 점이면 표면 압력 (유체 쪽 외삽)을 쓴다.
        first_pressure = surface_or_field_pressure(simulation, shape, first)
        second_pressure = surface_or_field_pressure(simulation, shape, second)
        difference = simulation.density * (first_pressure - second_pressure)
        push!(report, String(pair["name"]) => difference)
    end
    return report
end

# 비정상: 마지막 힘과 statistics_start 뒤의 최댓값·최솟값·평균, 양력 방향 (y) 진동수와 Strouhal 수.
function push_transient_report!(report, recorder, table::AbstractDict, dynamic, method, statistics_start::Float64)
    times = method == "surface" ? recorder.surface_times : recorder.times
    forces = method == "surface" ? recorder.surface_forces : recorder.forces
    push_force_report!(report, forces[end], dynamic)
    # 통계 시작 시각이 끝보다 늦으면 전체 기록을 쓴다.
    window_start = statistics_start < times[end] ? statistics_start : -Inf
    scale = dynamic === nothing ? 1.0 : dynamic
    for d in 1:3
        values = [force[d] / scale for force in forces]
        window = oscillation_window(times, values, window_start)
        statistics = window.statistics
        name = dynamic === nothing ? "force_$(AXIS_NAMES[d])_N" : "force_coefficient_$(AXIS_NAMES[d])"
        push!(report, "$(name)_max" => statistics.maximum)
        push!(report, "$(name)_min" => statistics.minimum)
        push!(report, "$(name)_mean" => statistics.mean)
        if d == 2
            # 같은 구간의 세 방향 힘을 기준으로 반진폭이 8 ulp 이내이면 반올림에 의한 교차와 구별할 수 없다.
            peak = maximum(maximum(abs, forces[i]) for i in eachindex(times) if times[i] >= window_start) / scale
            span = statistics.maximum - statistics.minimum
            frequency = peak == 0 || span / peak <= 16 * eps(Float64) ? NaN : statistics.frequency_hz
            push!(report, "frequency_y_hz" => frequency)
            diagnostics = crossing_diagnostics(window)
            push!(report, "frequency_y_crossings" => Float64(diagnostics.crossings))
            push!(report, "frequency_y_coverage" => diagnostics.coverage)
            push!(report, "frequency_y_longest_gap_periods" => diagnostics.longest_gap_periods)
            push!(report, "frequency_y_period_cv" => diagnostics.period_cv)
            if haskey(table, "reference_length") && haskey(table, "reference_velocity")
                strouhal = frequency * Float64(table["reference_length"]) / Float64(table["reference_velocity"])
                push!(report, "strouhal_y" => strouhal)
            end
        end
    end
    return report
end

# 도는 몸이 유체에서 받는 모멘트 (회전축 둘레): 마지막 값과 statistics_start 뒤의 평균. 몸을 돌리는 데 드는 모멘트는 부호가 반대다.
function push_torque_report!(report, recorder, statistics_start::Float64)
    isempty(recorder.torques) && return report
    window_start = statistics_start < recorder.times[end] ? statistics_start : -Inf
    push!(report, "torque_N_m" => recorder.torques[end])
    push!(report, "torque_N_m_mean" => oscillation_statistics(recorder.times, recorder.torques; start_time=window_start).mean)
    return report
end

function push_force_report!(report, force, dynamic)
    for d in 1:3
        push!(report, "force_$(AXIS_NAMES[d])_N" => force[d])
    end
    if dynamic !== nothing
        for d in 1:3
            push!(report, "force_coefficient_$(AXIS_NAMES[d])" => force[d] / dynamic)
        end
    end
    return report
end

function surface_or_field_pressure(simulation, shape, point)
    if shape !== nothing && abs(signed_distance(shape, point)) < simulation.grid.h
        return surface_pressure(simulation, shape, point)
    end
    return pressure_at(simulation, point)
end

"""
    run_flow3d_case(case) -> FlowCaseResult

등록된 CLI 솔버 `flow3d`의 실행 함수.
"""
run_flow3d_case(case::NuriCore.Case) = run_flow3d(case.params)

"""
    flow3d_summary(result) -> String

격자, 정상 판정, 보고값, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function flow3d_summary(result::FlowCaseResult)
    simulation = result.simulation
    lines = String[
        grid_summary(simulation),
        isnan(result.run_status.residual) ?
            "Transient: t = $(round(result.run_status.time; sigdigits=5)) s after $(result.run_status.steps) steps" :
            "Steady: $(result.run_status.steady) at t = $(round(result.run_status.time; sigdigits=5)) s after $(result.run_status.steps) steps (residual $(round(result.run_status.residual; sigdigits=3)))",
    ]
    for (name, value) in result.report
        push!(lines, @sprintf("%s = %.6g", name, value))
    end
    push!(lines, "Decisions:")
    push!(lines, NuriCore.decision_report(result.decisions))
    return join(lines, "\n")
end

grid_summary(simulation) = "Grid: $(simulation.grid.dims) cells, h = $(round(simulation.grid.h; sigdigits=4)) m"
grid_summary(simulation::OctreeFlowSimulation) = octree_summary(cell_count(simulation.mesh), extrema(simulation.mesh.sizes))
grid_summary(simulation::InternalOctreeSimulation) =
    octree_summary(count(simulation.grid.active_cells), extrema(level_grid(simulation.grid, cell[1]).h for cell in simulation.grid.cells))

octree_summary(cells::Integer, (smallest, largest)) =
    "Grid: octree, $(cells) cells, h = $(round(smallest; sigdigits=4)) … $(round(largest; sigdigits=4)) m"

function __init__()
    NuriCore.register_solver!("flow3d", run_flow3d_case; summary=flow3d_summary)
end
