# 케이스 파일로 내부 유동을 푼다. `[[port]]`나 `[[wall]]` 표가 있으면 `run_flow3d`가 이 풀이를 부른다.
# STEP·STL 형상의 안쪽이 유체이고, 유입과 유출은 면 번호로 고른다.

const AUTO_CELLS_ACROSS_PORT = 16
const LARGEST_AUTO_CELL_COUNT = 3_000_000
# 옥트리는 같은 칸 수에서 균일 격자보다 느리므로 한계를 더 작게 둔다.
const LARGEST_AUTO_OCTREE_CELL_COUNT = 1_000_000
const GRID_KEYS = Set(["type", "cell_size", "cells_across", "buffer_cells", "flow_refinement"])
const AUTO_INTERNAL_STEADY_TOLERANCE = 1e-4
# 둥근 관에서 난류가 생기기 시작하는 레이놀즈 수
const PIPE_TRANSITION_REYNOLDS = 2300.0
const PORT_KEYS = Set(["name", "faces", "type", "velocity", "flow_rate", "profile", "pressure", "total_pressure", "time_profile", "temperature", "swirl"])
const FORCE_KEYS = Set(["name", "faces", "center"])
const BOX_FORCE_KEYS = Set(["name", "box_lower", "box_upper"])

is_box_force(entry) = haskey(entry, "box_lower") || haskey(entry, "box_upper")
const TURBULENCE_MODEL = "realizable_k_epsilon"
const STANDARD_MODEL = "k_epsilon"
const SHEAR_STRESS_MODEL = "k_omega_sst"
const TURBULENCE_KEYS = Set(["model", "intensity", "energy", "mixing_length"])
const SYMMETRY_KEYS = Set(["faces"])
const WALL_REFINEMENT_KEYS = Set(["levels", "faces", "layer_cells", "boxes"])
# 벽 법칙에서 로그 층이 시작하는 y⁺
const LOG_LAYER_START = 30.0
# 맥동 흐름의 한 주기에 쓰는 가장 적은 시간 단계 수
const SMALLEST_STEPS_PER_PERIOD = 100
"""
    is_internal_flow_case(params) -> Bool

형상 안쪽의 흐름을 푸는 케이스인지. `[[port]]`, `[[wall]]`, `[rotating_zone]` 가운데 하나가 있거나, 계산할 상자 (`[domain]`, `[boundary]`) 없이 STEP이나 STL만 있으면 그렇다.
"""
function is_internal_flow_case(params::AbstractDict)
    if haskey(params, "port") || haskey(params, "wall") || haskey(params, "rotating_zone")
        return true
    end
    geometry = get(params, "geometry", nothing)
    has_file = geometry isa AbstractDict && any(key -> haskey(geometry, key), ("step", "stl"))
    return has_file && !any(key -> haskey(params, key), ("domain", "boundary", "free_surface"))
end

const SLIDING_WALL_KEYS = Set(["faces", "velocity", "angular_velocity", "center"])
const ROTATING_ZONE_KEYS = Set(["center", "angular_velocity", "radius", "length"])

"""
    run_flow3d_internal(params; base_directory=".", log=DecisionLog(), monitor=nothing, solve_heat=solve_fluid_heat,
                        adjustable_inflow=false, inflow_history=false, initial_field=nothing) -> FlowCaseResult

형상 안쪽을 흐르는 유동 (관, 밸브, 매니폴드). 정상 흐름과 시간에 따라 변하는 흐름을 푼다. 표:

- `[fluid]`: `viscosity` (동점성 계수 m²/s), `density` (kg/m³, 기본 1). 온도도 풀려면 `conductivity` (W/(m K))와 `specific_heat` (J/(kg K)).
- `[geometry]`: 유체가 차지하는 형상 (STEP 또는 STL). 면 번호는 `nuri.jl faces <파일>`로 본다.
- `[[port]]`: 유체가 드나드는 면. `faces` (번호나 이름 목록), `name` (기본 port1, port2, …),
  `type = "inflow"` (`velocity`: 평균 속도 m/s, 또는 `flow_rate`: m³/s; `profile`: "auto", "developed", "uniform";
  `swirl`: 유체가 면의 중심을 축으로 도는 각속도 rad/s. 들어오는 쪽을 오른손 엄지로 가리킬 때 손가락이 감기는 쪽이 양수다),
  `type = "pressure"` 또는 `"outflow"` (`pressure`: Pa, 기본 0. 큰 통에서 들어오는 자리이면 그 대신 `total_pressure`: 전압력 p + ρU²/2). 포트 면은 축에 비스듬해도 된다.
  `time_profile` (선택): 속도, 유량, 압력에 곱하는 시간의 함수 g(t).
  `{type = "sine", frequency_hz, amplitude, mean = 1}`이면 g = mean + amplitude sin(2π f t),
  `{type = "table", times, factors, repeat = false}`이면 표의 값 사이를 직선으로 잇는다.
- `[[wall]]` (선택): 미끄러지는 벽. `faces`와 `velocity` (m/s), 또는 `angular_velocity` (rad/s)와 `center` (m).
  표에 없는 면은 모두 멈춘 벽이다.
- `[rotating_zone]` (선택): 날개가 도는 원기둥 영역. `center` (축 위의 가운데 점, m), `angular_velocity` (축 방향의 벡터, rad/s), `radius` (m), `length` (축 방향 길이 m, 기본은 끝까지).
  영역 안의 벽은 모두 함께 돈다. 날개를 그 자리에 멈춰 두고 회전 좌표로 푸는 정상 흐름이다 (MRF). 그래서 날개와 방해판의 상대 위치가 답에 남는다. 난류에서만 쓸 수 있다.
- `[symmetry]` (선택): `faces`. 흐름이 거울처럼 대칭인 면이고 마찰이 없다. 축에 수직이고 형상의 상자 끝에 있어야 한다. 온도를 풀 때 대칭면으로는 열이 지나가지 않는다.
  얇은 판의 앞면과 뒷면을 모두 적으면 2D 흐름을 푼다. 두께에 칸이 하나만 있어도 되므로, 두께를 칸 크기쯤으로 만들면 빠르다.
- `[[heat]]` (선택): 벽의 열 조건. `faces`, `name` (기본 heat1, heat2, …), `kind = "temperature"` (`temperature`: K),
  `"heat_flux"` (`flux`: W/m², 유체로 들어가면 양수), `"convection"` (`h`: W/(m² K), `ambient`: K). 표에 없는 벽은 단열이다.
  `within = [[x, y, z], [x, y, z]]` (선택)이면 면에서 그 상자 안에 있는 부분에만 준다.
  이 표가 있으면 정상 흐름의 온도를 푼다. 유체가 들어오는 `[[port]]`에는 `temperature` (K)를 준다.
- `[fluid]`의 `expansion` (선택): 부피 팽창률 β (1/K). 주면 온도가 부력으로 흐름을 바꾸고, 둘을 같은 시간 단계로 함께 푼다. 균일 격자에서만 된다.
  `[temperature]`: `initial` (처음 온도 K), `reference` (부력이 0인 온도), `gravity` (m/s², 기본 [0, 0, −9.81]). 포트가 없는 닫힌 통도 풀 수 있다.
  β가 1/`reference`이면 이상 기체로 보고, 난류에서 벽의 자연 대류를 벽과 유체의 가운데 온도의 성질로 센다.
- `[radiation]` (선택, 부력과 함께): 기체와 벽의 복사 (P1 근사). `absorption` (기체의 흡수 계수 1/m), `emissivity` (벽의 방사율, 기본 1),
  `reradiates` (기본 true: 단열 벽이 받은 복사를 되돌려 준다. false이면 그 열이 사라진다. OpenFOAM의 zeroGradient 벽과 같다).
- `[grid]`: `cell_size` (m 또는 "auto"), `type` ("auto", "uniform", "octree"). "octree"에서는 `cell_size`가 가장 가는 칸이고,
  벽 사이의 폭에 칸이 `cells_across`개 (기본 16) 놓이게 칸 크기를 자리마다 정한다. `buffer_cells` (기본 4)는 크기가 다른
  칸 사이에 두는 겹 수다. `flow_refinement` ("auto", true, false)는 정상 해에서 속도가 급히 휘는 자리의 칸을 더 나눠
  다시 푼다 (넓은 곳을 지나는 제트). 정상 흐름에서 자동으로 켜진다. "auto"는 균일 격자의 칸이 너무 많을 때만 "octree"를 고른다.
- `[wall_refinement]` (선택): 벽 옆의 칸만 더 가늘게 나눈다. `levels` (절반으로 나누는 횟수, 기본 2), `faces` (나눌 벽의 번호나 이름, 기본 모든 벽),
  `layer_cells` (단계마다 벽에서 앞 단계 칸의 몇 배까지 나눌지, 기본 4), `[[wall_refinement.boxes]]` (벽과 관계없이 함께 나눌 상자, `lower`와 `upper`).
  균일 격자에서 k-ε 난류의 정상 흐름에만 쓴다. 부력이 없는 유체의 온도도 함께 풀 수 있다. 얇은 경계층이 벽에서 떨어지는 굽은 관 등에 필요하다.
- `[time]`: `mode` ("auto", "steady", "transient"), `cfl`, `scheme` ("auto", "quick", "central", "bounded_quick"), `end_time` (s), `steady_tolerance`.
  "auto"는 `time_profile`이 있으면 "transient", 없으면 "steady"다.
  "steady"의 중간 상태는 실제 시간의 흐름이 아니다. 앞의 상태들을 섞어 정상 해로 건너뛴다 (`run_until_steady!`).
- `[turbulence]` (선택): `model` ("auto", "realizable_k_epsilon", "k_epsilon" (표준 k-ε), "k_omega_sst" (k-ω SST), "none"), `intensity` (고른 속도로 들어오는 포트의 난류 세기) 또는 `energy` (그 포트의 난류 에너지 k m²/s²),
  `mixing_length` (그 포트의 섞임 길이 m, 기본은 수력 지름의 0.07배).
  "auto"는 레이놀즈 수가 $(round(Int, PIPE_TRANSITION_REYNOLDS))보다 크면 난류 모형을 켠다. 균일 격자에서만 쓸 수 있다.
- `[[porous]]` (선택): 다공질 구역. `lower`, `upper` (m), `darcy` (1/m²), `forchheimer` (1/m), `name`. 비스듬한 구역이면 `origin` (m), `direction`, `side`로
  구역의 원점과 첫째, 둘째 축을 정한다. 그러면 앞의 값은 모두 그 축을 따른다. 균일 격자에서만 푼다.
- `[report]` (선택): `[[report.probes]]` (`name`, `point`), `[[report.pressure_differences]]` (`name`, `first`, `second`),
  `[[report.forces]]` (`name`, `faces`: 벽 면 목록, 기본 모든 벽, `center`: 토크를 재는 점, 기본 원점).
  `box_lower`와 `box_upper` (상자의 두 꼭짓점, m)를 적으면 벽 대신 그 상자의 면을 지나는 운동량과 압력으로 상자 안의 벽이 받는 힘을 잰다 (`enclosed_force`). 정상 흐름에서만 된다.
  날개처럼 모서리가 칸보다 가는 몸에서는 이쪽이 훨씬 정확하다.
- `[output]` (선택): `vtk`, `history` ("transient"에서 단계마다 유량, 압력, 힘을 적는 CSV).

보고값: 포트마다 유량 (`<이름>_flow_rate_m3_s`, 들어오면 양수)과 면 평균 압력 (`<이름>_pressure_Pa`),
첫 포트에서 다른 포트까지의 압력 강하 (`pressure_drop_<첫 포트>_to_<이름>_Pa`), 벽이 받는 힘 (`<이름>_force_x_N`),
그 가운데 마찰 (`<이름>_friction_force_x_N`), 토크 (`<이름>_moment_x_N_m`). "transient"에서는 마지막 순간의 값이고,
되풀이하는 흐름이면 마지막 한 주기의 평균, 최댓값, 최솟값 (`_mean`, `_max`, `_min`)을 더한다.
온도를 풀면 포트의 온도 (`<이름>_temperature_K`, 유량으로 평균), `[[heat]]` 벽에서 유체로 들어간 열 (`<이름>_heat_W`)과
벽 온도 (`<이름>_temperature_mean_K`, `_min_K`, `_max_K`), 열의 균형 (`heat_balance_W`, 0에 가까워야 한다)을 더한다.
복사를 풀면 벽마다 내보내는 복사 − 받는 복사 (`<이름>_radiation_W`)를 더하고, `<이름>_heat_W`는 대류로 유체에 들어간 열이다.
`solve_heat(simulation, settings)`는 온도를 푸는 함수다 (`HeatSolution`을 돌려준다). 고체와 이어 풀 때 바꾼다.
`adjustable_inflow`이면 `solve_heat` 안에서 유입 포트의 유량을 `set_port!`으로 바꾸고 흐름을 다시 풀 수 있다. 1D 회로와 이어 풀 때 쓴다.
`inflow_history`는 그 유량이 시간에 따라 변하는지다. 그때는 난류 모형을 쓸 수 없다.
`initial_field`에 다른 칸 크기로 푼 답 (`InternalFlowSimulation`)을 주면 그 답에서 시작한다 (`start_from!`). 균일 격자의 정상 흐름에서만 된다.
다시 풀 때의 한계 (`end_time`, `steady_tolerance`, `cfl`, `monitor`)는 `settings.limits`에, 처음 흐름이 정상에 닿았는지는 `settings.steady`에 있다. 보고값은 마지막 흐름의 값이다.
"""
function run_flow3d_internal(params::AbstractDict; base_directory::AbstractString=".",
                             log::NuriCore.DecisionLog=NuriCore.DecisionLog(), monitor=nothing, solve_heat=solve_fluid_heat,
                             adjustable_inflow=false, inflow_history=false, initial_field=nothing)
    plan = plan_internal_flow(params; base_directory=base_directory, log=log, adjustable_inflow=adjustable_inflow, inflow_history=inflow_history)
    (; nu, density, catalog, ports, region, length_scale, extent, reference_velocity, turbulence, heat, octree, cell_size, scheme, transient, cfl, schedule, porous_zones, zone) = plan
    grid_table = get(params, "grid", Dict{String, Any}())
    time_table = get(params, "time", Dict{String, Any}())
    output = get(params, "output", Dict{String, Any}())
    # 음해 전진의 CFL은 `limits`로 준다. 음해 전진을 쓰지 않는 단계의 CFL은 1을 넘을 수 없다.
    settings = (nu=nu, density=density, scheme=scheme, cfl=turbulence.model ? min(Float64(cfl), STEADY_CFL) : Float64(cfl),
                reference_velocity=reference_velocity, reference_length=length_scale)
    if zone !== nothing && (octree !== nothing || transient || !turbulence.model)
        throw(ArgumentError("[rotating_zone] works only for a steady turbulent flow on a uniform grid: set grid.type = \"uniform\", time.mode = \"steady\" and turbulence.model = \"$(STANDARD_MODEL)\""))
    end
    refinement = wall_refinement_from_table(catalog, get(params, "wall_refinement", nothing))
    if refinement !== nothing && (octree !== nothing || transient || !isempty(porous_zones) || initial_field !== nothing || adjustable_inflow)
        throw(ArgumentError("[wall_refinement] works only for a steady turbulent flow on a uniform grid, without porous zones, an initial field or a 1D circuit"))
    end
    if refinement !== nothing && heat !== nothing && (heat.buoyancy !== nothing || solve_heat !== solve_fluid_heat)
        throw(ArgumentError("[wall_refinement] can solve the temperature of the fluid alone; it does not work with buoyancy ([fluid] expansion) or a solid"))
    end
    if octree === nothing
        simulation = InternalFlowSimulation(region, Float64(cell_size); turbulence=turbulence.model, turbulence_intensity=turbulence.intensity,
                                            turbulence_length=turbulence.mixing_length, standard_turbulence=turbulence.is_standard,
                                            shear_stress_turbulence=turbulence.is_shear_stress, rotating_zone=zone, refinement=refinement, settings...)
        if !isempty(porous_zones)
            add_porosity!(simulation, porous_zones)
        end
        if heat !== nothing && heat.buoyancy !== nothing
            add_buoyant_heat!(simulation, heat.boundaries; conductivity=heat.conductivity, specific_heat=heat.specific_heat, expansion=heat.buoyancy.expansion,
                              reference_temperature=heat.buoyancy.reference, initial_temperature=heat.buoyancy.initial,
                              port_temperatures=heat.temperatures, gravity=heat.buoyancy.gravity)
            if heat.radiation !== nothing
                add_radiation!(simulation; heat.radiation...)
            end
        end
        push!(log, NuriCore.SettingDecision("grid.dims", simulation.grid.dims, :auto,
            "형상의 상자를 두 칸 넘게 넓혀 덮음. 유체가 지나는 면 $(sum(length, simulation.cuts.faces))개"))
        if refinement !== nothing
            levels = flow_levels(simulation)
            text = join(["$(round(level.grid.h; sigdigits=4)) m 칸 $(length(cells))개" for (level, cells) in zip(levels, simulation.poisson.cells)], ", ")
            push!(log, NuriCore.SettingDecision("wall_refinement.cells", sum(length, simulation.poisson.cells), :auto, "벽 옆을 나눈 뒤 유체가 있는 칸: $(text)"))
        end
    else
        simulation = InternalOctreeSimulation(region, octree.tree; settings...)
    end
    if initial_field !== nothing
        if transient || !isa(simulation, InternalFlowSimulation) || !isa(initial_field, InternalFlowSimulation)
            throw(ArgumentError("initial_field works only for a steady internal flow on a uniform grid, and it must be an InternalFlowSimulation"))
        end
        start_from!(simulation, initial_field)
    end
    refines = octree !== nothing && octree_refines(grid_table, transient, log)
    report_table = get(params, "report", Dict{String, Any}())
    forces = [force_from_table(simulation, entry, index) for (index, entry) in enumerate(get(report_table, "forces", Any[])) if !is_box_force(entry)]
    recorder = nothing
    limits = nothing
    if transient && any(is_box_force, get(report_table, "forces", Any[]))
        throw(ArgumentError("[[report.forces]] with a box works only for a steady flow"))
    end
    if transient
        recorder, status = solve_transient!(simulation, forces, schedule; monitor=monitor)
        if !status.is_start_steady
            push!(log, NuriCore.SettingDecision("result.start", false, :auto,
                "주의: 시각 0의 흐름이 정상에 닿지 않은 채로 시작함. 그 흐름은 값이 변하지 않아도 스스로 흔들릴 수 있음"))
        end
    else
        steady_tolerance = NuriCore.decide_setting!(log, time_table, "steady_tolerance"; name="time.steady_tolerance") do
            (AUTO_INTERNAL_STEADY_TOLERANCE, "속도 변화율을 U²/L로 나눈 값의 한계")
        end
        limits = (end_time=schedule.end_time, steady_tolerance=Float64(steady_tolerance), cfl=Float64(cfl), monitor=monitor)
        if refines
            simulation, status = refined_solution(simulation, octree, limits, log)
            forces = [force_from_table(simulation, entry, index) for (index, entry) in enumerate(get(report_table, "forces", Any[])) if !is_box_force(entry)]
        else
            status = run_until_steady!(simulation; limits...)
        end
        if !status.steady
            push!(log, NuriCore.SettingDecision("result.steady", false, :auto,
                "주의: end_time까지 정상에 닿지 않음 (변화율 $(round(status.residual; sigdigits=3))). 비정상 흐름이거나 end_time이 짧음"))
        end
    end
    if turbulence.model
        push!(log, wall_layer_decision(simulation))
        warn_sudden_expansion!(log, simulation)
    end
    if octree !== nothing
        push!(log, NuriCore.SettingDecision("grid.cells", count(simulation.grid.active_cells), :auto, octree_cells_text(simulation.grid)))
    end
    # 온도를 풀면서 유량을 바꿀 수도 있으므로 보고값은 그 뒤에 읽는다.
    solution = heat === nothing ? nothing : solve_heat_case(solve_heat, simulation, merge(heat, (limits=limits, steady=!transient && status.steady)), log)
    report = internal_flow_report(simulation, forces, report_table)
    if transient && schedule.period > 0 && simulation.time >= schedule.period
        append!(report, period_statistics(recorder, schedule.period))
    end
    if haskey(output, "history")
        write_internal_history(joinpath(base_directory, output["history"]), recorder)
    end
    if solution !== nothing
        append!(report, heat_report(solution, report_table))
    end
    if haskey(output, "vtk")
        write_flow_vtk(joinpath(base_directory, output["vtk"]), solution === nothing ? simulation : solution)
    end
    return FlowCaseResult(simulation, log, status, report, recorder, solution)
end

"""
    plan_internal_flow(params; base_directory=".", log=DecisionLog(), adjustable_inflow=false, inflow_history=false) -> NamedTuple

풀기 전에 정하는 것: 포트와 벽, 격자의 종류와 칸 크기, 시간 단계와 끝 시각. 고른 값과 이유를 `log`에 적는다.
화면은 이 함수로 풀기 전에 자동 설정의 값을 보인다.
"""
function plan_internal_flow(params::AbstractDict; base_directory::AbstractString=".", log::NuriCore.DecisionLog=NuriCore.DecisionLog(),
                            adjustable_inflow=false, inflow_history=false)
    check_internal_flow_tables(params)
    fluid = params["fluid"]
    nu = Float64(fluid["viscosity"])
    density = Float64(get(fluid, "density", 1.0))
    if nu <= 0 || density <= 0
        throw(ArgumentError("fluid viscosity and density must be positive, got $(nu) and $(density)"))
    end
    shape = shape_from_table(params["geometry"]; base_directory=base_directory, log=log)
    catalog = boundary_faces(shape)
    symmetry_faces = symmetry_from_table(catalog, get(params, "symmetry", nothing), log)
    is_buoyant = solves_heat(params) && get(fluid, "expansion", 0.0) != 0
    ports = FlowPort[port_from_table(catalog, entry, index, nu, density, log; adjustable=adjustable_inflow, symmetry_faces, is_buoyant) for (index, entry) in enumerate(get(params, "port", Any[]))]
    if !allunique(port.name for port in ports)
        throw(ArgumentError("port names must be different, got $([port.name for port in ports])"))
    end
    if !isempty(ports) && all(is_inflow, ports)
        throw(ArgumentError("internal flow needs at least one port with a pressure (type = \"pressure\" or \"outflow\")"))
    end
    walls = SlidingWall[sliding_wall_from_table(catalog, entry, index, log) for (index, entry) in enumerate(get(params, "wall", Any[]))]
    zone = rotating_zone_from_table(get(params, "rotating_zone", nothing), log)
    if zone !== nothing
        moving = zone_wall(catalog, zone, union(symmetry_faces, (port.faces for port in ports)...))
        if moving !== nothing
            if any(wall -> !isdisjoint(wall.region.numbers, moving.region.numbers), walls)
                throw(ArgumentError("a [[wall]] face lies in the rotating zone; faces there already turn with the zone"))
            end
            push!(walls, moving)
        end
    end
    extent = box_extent(bounding_box(shape))
    region = FluidRegion(catalog, ports, walls, symmetry_faces)
    # 대칭면에 수직인 두께는 흐름을 정하지 않는다.
    flow_axes = setdiff(1:3, [plane.axis for plane in region.symmetry])
    # 둘레가 모두 대칭면인 포트 (멀리 떨어진 경계)에는 수력 지름이 없다. 그때는 흐름의 크기를 쓴다.
    diameters = filter(isfinite, map(hydraulic_diameter, ports))
    length_scale = isempty(diameters) ? minimum(extent[axis] for axis in (isempty(flow_axes) ? (1:3) : flow_axes)) : minimum(diameters)
    heat = solves_heat(params) ? heat_settings(params, catalog, ports, log) : nothing
    height = is_buoyant ? sum(abs.(extent .* heat.buoyancy.gravity)) / max(norm3(heat.buoyancy.gravity), floatmin()) : 0.0
    reference_velocity = max(internal_reference_velocity(catalog, ports, walls, length_scale, maximum(extent), nu), buoyant_velocity(heat, density, height))
    if reference_velocity == 0
        throw(ArgumentError("nothing drives the flow: give an inflow, a pressure difference between ports, a moving wall or a heated wall with [fluid] expansion"))
    end
    grid_table = get(params, "grid", Dict{String, Any}())
    time_table = get(params, "time", Dict{String, Any}())
    transient = internal_flow_is_transient(ports, time_table, log)
    port_cells = AUTO_CELLS_ACROSS_PORT
    # 난류에서는 벽 옆의 온도를 벽 법칙으로 정하므로 온도 때문에 칸을 늘리지 않는다. 층류로 풀게 되면 온도에 맞춘 칸 수로 격자를 고른다.
    reynolds = reference_velocity * length_scale / nu
    asked_type = get(grid_table, "type", "auto")
    likely_type = NuriCore.is_auto_value(asked_type) ? automatic_grid_type(grid_table, length_scale, extent, port_cells)[1] : asked_type
    obstacle = turbulence_obstacle(; circuit=inflow_history, octree=likely_type == "octree")
    turbulence = turbulence_from_table(get(params, "turbulence", Dict{String, Any}()), reynolds, obstacle, log; turns=zone !== nothing)
    if turbulence.energy !== nothing
        turbulence = merge(turbulence, (intensity=intensity_from_energy(turbulence.energy, ports),))
    end
    if heat !== nothing && !turbulence.model
        port_cells = thermal_cells_across(heat, reference_velocity, length_scale, maximum(extent), nu)
    end
    grid_type = internal_grid_type(grid_table, length_scale, extent, log; port_cells=port_cells)
    if turbulence.model
        ports = [turbulent_port(port, entry, nu, log) for (port, entry) in zip(ports, get(params, "port", Any[]))]
        region = FluidRegion(catalog, ports, walls, symmetry_faces)
    end
    if grid_type == "octree"
        if !isempty(symmetry_faces)
            throw(ArgumentError("[symmetry] cannot be used with grid.type = \"octree\" yet; use \"uniform\""))
        end
        if any(port -> port.is_total_pressure, ports)
            throw(ArgumentError("total_pressure cannot be used with grid.type = \"octree\" yet; use \"uniform\""))
        end
        octree = octree_from_table(region, grid_table, length_scale, extent, port_cells, log)
        cell_size = octree.cell_size
    else
        octree = nothing
        cell_size = NuriCore.decide_setting!(log, grid_table, "cell_size"; name="grid.cell_size") do
            size, reason = automatic_internal_cell_size(length_scale, extent, !isempty(ports), port_cells)
            fitted = symmetric_cell_size(region, size)
            fitted == size ? (size, reason) : (fitted, "$(reason). 대칭면 사이를 정수 개의 칸으로 나누려고 $(round(size; sigdigits=4)) m에서 줄임")
        end
    end

    scheme_name = NuriCore.decide_setting!(log, time_table, "scheme"; name="time.scheme") do
        peclet = reference_velocity * Float64(cell_size) / nu
        choice = peclet > 2 ? "quick" : "central"
        (choice, "칸 Péclet 수 U h/ν = $(round(peclet; sigdigits=3)): 2보다 크면 진동을 막는 QUICK, 아니면 중심 보간")
    end
    schemes = Dict("quick" => QuickScheme(), "central" => CentralScheme(), "bounded_quick" => BoundedQuickScheme())
    if !haskey(schemes, scheme_name)
        throw(ArgumentError("unknown scheme $(repr(scheme_name)); available: quick, central, bounded_quick, auto"))
    end
    if scheme_name == "bounded_quick" && octree !== nothing
        throw(ArgumentError("time.scheme = \"bounded_quick\" works only on a uniform grid; set grid.type = \"uniform\" or use \"quick\""))
    end
    porous_zones = tilted_porous_zones(params)
    if !isempty(porous_zones) && grid_type == "octree"
        throw(ArgumentError("[[porous]] cannot be used with grid.type = \"octree\" yet"))
    end
    if is_buoyant && (grid_type == "octree" || adjustable_inflow)
        throw(ArgumentError("[fluid] expansion cannot be used with $(grid_type == "octree" ? "grid.type = \"octree\"" : "a 1D circuit") yet"))
    end
    if transient && heat !== nothing && !is_buoyant
        throw(ArgumentError("the temperature can be solved only for steady flow, or together with the flow by [fluid] expansion"))
    end
    cfl = NuriCore.decide_setting!(log, time_table, "cfl"; name="time.cfl") do
        if transient
            return (AUTO_CFL, "명시적 2단 전진의 대류·확산 안정 한계의 절반")
        elseif turbulence.model
            return (MARCH_CFL, "난류의 정상 해는 음해법으로 찾으므로 시간 단계가 커도 답이 같음")
        end
        return (STEADY_CFL, "정상 해는 시간 단계와 관계없으므로 안정 한계의 90 %")
    end
    output = get(params, "output", Dict{String, Any}())
    if !transient && !NuriCore.is_auto_value(get(time_table, "initial", "auto"))
        throw(ArgumentError("time.initial needs time.mode = \"transient\" or a port with a time_profile"))
    end
    if haskey(output, "history") && !transient
        throw(ArgumentError("output.history needs time.mode = \"transient\" or a port with a time_profile"))
    end
    starts_steady = transient && starts_from_steady(ports, walls, time_table, log)
    period = maximum(signal_period(port.time_factor) for port in ports if signal_period(port.time_factor) !== nothing; init=0.0)
    end_time = NuriCore.decide_setting!(log, time_table, "end_time"; name="time.end_time") do
        if transient && any(is_time_dependent, ports)
            return automatic_transient_end_time(ports, period, length_scale, nu)
        end
        passing = maximum(extent) / reference_velocity
        value = automatic_settling_time(passing, length_scale, nu)
        (value, "통과 시간 L/U = $(round(passing; sigdigits=3)) s의 5배와 점성 시간 중 긴 쪽 (통과 시간 20배 이하). 정상에 먼저 닿으면 멈춤")
    end
    schedule = (end_time=Float64(end_time), period=period, starts_steady=starts_steady,
                settling_limit=automatic_settling_time(maximum(extent) / reference_velocity, length_scale, nu))
    return (; nu, density, catalog, ports, region, length_scale, extent, reference_velocity, turbulence, heat, octree, cell_size, scheme=schemes[scheme_name], transient, cfl, schedule, porous_zones, zone)
end

# 정상 흐름을 찾는 데 주는 시간 (s). `passing`은 유체가 형상을 지나는 시간이다.
automatic_settling_time(passing::Real, length_scale::Real, nu::Real) = max(5 * passing, min(length_scale^2 / nu, 20 * passing))

# 변하는 포트가 있고 시각 0에 이미 흐르면 정상 흐름에서 시작한다.
function starts_from_steady(ports, walls, time_table::AbstractDict, log::NuriCore.DecisionLog)
    initial = NuriCore.decide_setting!(log, time_table, "initial"; name="time.initial") do
        if !any(is_time_dependent, ports)
            ("rest", "변하는 포트가 없으므로, 멈춘 유체가 흐르기 시작하는 모습을 푼다")
        elseif flows_at_start(ports, walls)
            ("steady", "시각 0의 값으로 오래 흐르던 상태. 멈춘 유체에서 시작하면 유량이 갑자기 생겨 첫 압력이 실제보다 훨씬 커진다")
        else
            ("rest", "시각 0에 흐르지 않음")
        end
    end
    if initial ∉ ("rest", "steady")
        throw(ArgumentError("unknown time.initial $(repr(initial)) for internal flow; available: auto, rest, steady"))
    end
    return initial == "steady"
end

# 내부 유동에서 쓸 수 없는 표는 조용히 무시하지 않고 오류를 낸다.
function check_internal_flow_tables(params::AbstractDict)
    for name in ("domain", "boundary", "motion", "floating")
        if haskey(params, name)
            throw(ArgumentError("[$(name)] cannot be used with [[port]] or [[wall]]: the fluid region is the inside of [geometry]"))
        end
    end
    if haskey(params, "radiation") && !solves_heat(params)
        throw(ArgumentError("[radiation] needs the temperature: give [fluid] conductivity, specific_heat and expansion"))
    end
    grid_table = get(params, "grid", Dict{String, Any}())
    grid_type = get(grid_table, "type", "auto")
    if grid_type ∉ ("auto", "uniform", "octree")
        throw(ArgumentError("unknown grid.type $(repr(grid_type)) for internal flow; available: auto, uniform, octree"))
    end
    unknown = sort([key for key in keys(grid_table) if key ∉ GRID_KEYS])
    if !isempty(unknown)
        throw(ArgumentError("internal flow [grid] has unknown keys $(join(unknown, ", ")); available: $(join(sort(collect(GRID_KEYS)), ", "))"))
    end
    if grid_type != "octree" && any(key -> haskey(grid_table, key), ("cells_across", "buffer_cells", "flow_refinement"))
        throw(ArgumentError("grid.cells_across, grid.buffer_cells and grid.flow_refinement need grid.type = \"octree\""))
    end
    mode = get(get(params, "time", Dict{String, Any}()), "mode", "auto")
    if mode ∉ ("auto", "steady", "transient")
        throw(ArgumentError("unknown time.mode $(repr(mode)); available: auto, steady, transient"))
    end
    if !haskey(get(params, "fluid", Dict{String, Any}()), "viscosity")
        throw(ArgumentError("flow3d needs [fluid] viscosity (kinematic, m^2/s)"))
    end
    if !haskey(params, "geometry")
        throw(ArgumentError("[[port]] and [[wall]] need a [geometry] with a STEP or STL file"))
    end
    return nothing
end

function check_entry_keys(entry::AbstractDict, allowed, label)
    unknown = sort([key for key in keys(entry) if key ∉ allowed])
    if !isempty(unknown)
        throw(ArgumentError("$(label) has unknown keys $(join(unknown, ", ")); available: $(join(sort(collect(allowed)), ", "))"))
    end
    if !haskey(entry, "faces")
        throw(ArgumentError("$(label) needs faces = [1, 2]; run `nuri.jl faces <file>` to list the faces"))
    end
    return nothing
end

"""
    port_from_table(catalog, entry, index, nu, density, log; adjustable=false) -> FlowPort

`[[port]]` 표 하나를 포트로 바꾸고, 고른 면과 유입 모양을 판단 기록에 남긴다.
"""
function port_from_table(catalog::FaceCatalog, entry::AbstractDict, index::Integer, nu::Real, density::Real,
                         log::NuriCore.DecisionLog; adjustable::Bool=false, symmetry_faces=Int[], is_buoyant::Bool=false)
    name = String(get(entry, "name", "port$(index)"))
    label = "port $(repr(name))"
    check_entry_keys(entry, PORT_KEYS, label)
    kind = get(entry, "type", nothing)
    time_factor = haskey(entry, "time_profile") ? signal_from_table(entry["time_profile"], label) : ConstantSignal()
    if kind in ("pressure", "outflow")
        if any(key -> haskey(entry, key), ("velocity", "flow_rate", "profile", "swirl"))
            throw(ArgumentError("$(label): velocity, flow_rate, profile and swirl need type = \"inflow\""))
        end
        is_total = haskey(entry, "total_pressure")
        if is_total && haskey(entry, "pressure")
            throw(ArgumentError("$(label): give either pressure or total_pressure, not both"))
        end
        if is_buoyant && !is_total && !haskey(entry, "pressure")
            is_total = true
            push!(log, NuriCore.SettingDecision("port.$(name).total_pressure", 0.0, :auto,
                "부력이 있으면 유체가 이 포트로 되돌아 들어올 수 있다. 바깥이 멈춘 넓은 방이라고 보고 전압력을 준다. 비스듬한 면이면 pressure를 적는다"))
        end
        pressure = Float64(get(entry, is_total ? "total_pressure" : "pressure", 0.0)) / density
        port = FlowPort(name, catalog, entry["faces"]; pressure=pressure, is_total_pressure=is_total, time_factor=time_factor, symmetry_faces=symmetry_faces)
    elseif kind == "inflow"
        if haskey(entry, "pressure") || haskey(entry, "total_pressure") || haskey(entry, "velocity") == haskey(entry, "flow_rate")
            throw(ArgumentError("$(label): an inflow needs either velocity (m/s) or flow_rate (m^3/s); for a given pressure use type = \"pressure\""))
        end
        area = FlowPort(name, catalog, entry["faces"]; velocity=1.0, symmetry_faces=symmetry_faces)
        value = haskey(entry, "velocity") ? entry["velocity"] : entry["flow_rate"]
        if !isa(value, Real) || value <= 0
            throw(ArgumentError("$(label): velocity and flow_rate are one positive number (mean value, into the fluid), got $(repr(value))"))
        end
        velocity = haskey(entry, "velocity") ? Float64(value) : Float64(value) / area.area_m2
        profile = NuriCore.decide_setting!(log, entry, "profile"; name="port.$(name).profile") do
            reynolds = velocity * maximum(abs, factor_range(time_factor)) * hydraulic_diameter(area) / nu
            text = "레이놀즈 수 $(round(reynolds; sigdigits=3))"
            if reynolds < PIPE_TRANSITION_REYNOLDS
                ("developed", "$(text): 앞에 긴 관이 이어진 층류로 보고, 단면에서 완전히 발달한 속도를 준다")
            else
                ("uniform", "$(text): 난류 범위라 층류의 발달한 속도를 쓰지 않고 고른 속도를 준다")
            end
        end
        if adjustable
            for key in ("time_profile", "swirl")
                if haskey(entry, key)
                    throw(ArgumentError("$(label): $(key) cannot be used when the flow rate comes from outside"))
                end
            end
            port = adjustable_port(name, catalog, entry["faces"]; velocity=velocity, profile=Symbol(profile))
        else
            port = FlowPort(name, catalog, entry["faces"]; velocity=velocity, profile=Symbol(profile), time_factor=time_factor, symmetry_faces=symmetry_faces,
                            swirl_rad_s=get(entry, "swirl", 0.0))
        end
    else
        throw(ArgumentError("$(label): unknown type $(repr(kind)); available: inflow, pressure, outflow"))
    end
    push!(log, NuriCore.SettingDecision("port.$(name).faces", entry["faces"], :user, faces_text(catalog, port.faces)))
    return port
end

is_time_dependent(port::FlowPort) = !is_steady_signal(port.time_factor)

function internal_flow_is_transient(ports, time_table::AbstractDict, log::NuriCore.DecisionLog)
    changing = [port.name for port in ports if is_time_dependent(port)]
    mode = NuriCore.decide_setting!(log, time_table, "mode"; name="time.mode") do
        isempty(changing) ? ("steady", "시간에 따라 변하는 포트가 없음") : ("transient", "time_profile이 있는 포트: $(join(changing, ", "))")
    end
    if mode == "steady" && !isempty(changing)
        throw(ArgumentError("time.mode = \"steady\" cannot be used with a time_profile (ports $(join(changing, ", ")))"))
    end
    return mode == "transient"
end

"""
    automatic_transient_end_time(ports, period, length_scale, nu) -> (value, reason)

되풀이하는 흐름은 멈춘 상태의 영향이 사라질 때까지 풀고 한 주기를 더 푼다. 둥근 관에서 이 영향은 exp(−5.78 ν t/R²)로
줄므로 t = D²/(4 ν)이면 0.3%만 남는다. 되풀이하지 않는 표는 마지막 시각까지 푼다.
"""
function automatic_transient_end_time(ports, period::Real, length_scale::Real, nu::Real)
    table_end = maximum(port.time_factor.times[end] for port in ports if isa(port.time_factor, TableSignal) && !port.time_factor.repeat; init=0.0)
    if period == 0
        return (table_end, "time_profile 표의 마지막 시각")
    end
    settling = max(length_scale^2 / (4 * nu), table_end)
    periods = max(ceil(Int, settling / period), 1) + 1
    return (periods * period, "처음 상태의 영향이 사라지는 시간 $(round(settling; sigdigits=3)) s를 넘긴 뒤 한 주기까지 모두 $(periods)주기")
end

"""
    force_from_table(simulation, entry, index) -> Pair{String, WallForceSampler}

`[[report.forces]]` 표 하나를 힘을 재는 조각 목록으로 바꾼다.
"""
function force_from_table(simulation::AbstractInternalFlow, entry::AbstractDict, index::Integer)
    unknown = sort([key for key in keys(entry) if key ∉ FORCE_KEYS])
    if !isempty(unknown)
        throw(ArgumentError("report.forces $(index) has unknown keys $(join(unknown, ", ")); available: center, faces, name"))
    end
    center = get(entry, "center", [0.0, 0.0, 0.0])
    if !isa(center, AbstractVector) || length(center) != 3
        throw(ArgumentError("report.forces $(index): center needs three components, got $(repr(center))"))
    end
    return String(get(entry, "name", "wall$(index)")) => WallForceSampler(simulation, get(entry, "faces", nothing); center=center)
end

"""
    enclosed_force(simulation, box_lower, box_upper, name) -> NTuple{3, Float64}

상자 [`box_lower`, `box_upper`] (m) 안의 벽이 받는 힘 (N). 상자의 면은 모두 유체를 지나거나 대칭면에 닿아야 한다.
정상 흐름의 운동량 균형 (`control_volume_force`)이므로 벽 옆의 압력을 읽지 않는다.
"""
function enclosed_force(simulation::InternalFlowSimulation, box_lower, box_upper, name)
    grid, aperture = simulation.grid, simulation.cuts.aperture
    lower, upper = box_plane_indices(grid, box_lower, box_upper)
    for axis in 1:3, plane in (lower[axis], upper[axis])
        side = plane == lower[axis] ? -1 : 1
        if any(symmetry -> symmetry.axis == axis && symmetry.side == side, simulation.region.symmetry) && plane in (0, grid.dims[axis])
            continue
        end
        ranges = ntuple(a -> a == axis ? (plane + 2:plane + 2) : (lower[a] + 2:upper[a] + 1), 3)
        if any(<(1), view(aperture, ranges..., axis))
            throw(ArgumentError("report force $(repr(name)): the box side at $(("x", "y", "z")[axis]) = $(grid.origin[axis] + plane * grid.h) m cuts a wall or leaves the fluid; the box must enclose the walls in fluid"))
        end
    end
    return control_volume_force(simulation, box_lower, box_upper)
end

# 상자로 재는 힘. 도는 영역에서는 힘 −Ω × u가 상자 안에 있어 이 균형이 맞지 않는다.
function box_forces(simulation::AbstractInternalFlow, entries)
    quantities = Pair{String, Float64}[]
    for (index, entry) in enumerate(entries)
        if !is_box_force(entry)
            continue
        end
        unknown = setdiff(keys(entry), BOX_FORCE_KEYS)
        if !isempty(unknown)
            throw(ArgumentError("report.forces $(index) with a box has unknown keys $(join(sort!(collect(unknown)), ", ")); available: box_lower, box_upper, name"))
        end
        for key in ("box_lower", "box_upper")
            corner = get(entry, key, nothing)
            if !isa(corner, AbstractVector) || length(corner) != 3
                throw(ArgumentError("report.forces $(index): $(key) needs three components, got $(repr(corner))"))
            end
        end
        if !isa(simulation, InternalFlowSimulation) || simulation.rotating_frame !== nothing
            throw(ArgumentError("report.forces $(index): box works only on a uniform grid without a rotating zone"))
        end
        name = String(get(entry, "name", "wall$(index)"))
        for (label, value) in zip(AXIS_NAMES, enclosed_force(simulation, entry["box_lower"], entry["box_upper"], name))
            push!(quantities, "$(name)_force_$(label)_N" => value)
        end
    end
    return quantities
end

function sliding_wall_from_table(catalog::FaceCatalog, entry::AbstractDict, index::Integer, log::NuriCore.DecisionLog)
    check_entry_keys(entry, SLIDING_WALL_KEYS, "wall $(index)")
    if haskey(entry, "angular_velocity") && !haskey(entry, "center")
        throw(ArgumentError("wall $(index): angular_velocity needs a center (a point on the axis, m)"))
    end
    vectors = map(("velocity", "angular_velocity", "center")) do key
        value = get(entry, key, [0.0, 0.0, 0.0])
        if !isa(value, AbstractVector) || length(value) != 3
            throw(ArgumentError("wall $(index): $(key) needs three components, got $(repr(value))"))
        end
        value
    end
    wall = SlidingWall(catalog, entry["faces"]; velocity=vectors[1], angular_velocity=vectors[2], center=vectors[3])
    push!(log, NuriCore.SettingDecision("wall.$(index).faces", entry["faces"], :user, faces_text(catalog, wall.region.numbers)))
    return wall
end

function rotating_zone_from_table(table, log::NuriCore.DecisionLog)
    if table === nothing
        return nothing
    end
    unknown = setdiff(keys(table), ROTATING_ZONE_KEYS)
    if !isempty(unknown)
        throw(ArgumentError("[rotating_zone] has unknown keys $(join(unknown, ", ")); available: angular_velocity, center, length, radius"))
    end
    for key in ("center", "angular_velocity", "radius")
        if !haskey(table, key)
            throw(ArgumentError("[rotating_zone] needs $(key)"))
        end
    end
    push!(log, NuriCore.SettingDecision("rotating_zone.angular_velocity", table["angular_velocity"], :user, "영역 안의 벽이 함께 돈다"))
    return RotatingZone(; center=table["center"], angular_velocity=table["angular_velocity"], radius=table["radius"], length=get(table, "length", Inf))
end

# 대칭면의 번호 목록
function symmetry_from_table(catalog::FaceCatalog, table, log::NuriCore.DecisionLog)
    if table === nothing
        return Int[]
    end
    check_entry_keys(table, SYMMETRY_KEYS, "[symmetry]")
    numbers = NuriGeometry.face_numbers(catalog, table["faces"])
    push!(log, NuriCore.SettingDecision("symmetry.faces", table["faces"], :user, faces_text(catalog, numbers)))
    return numbers
end

# `[wall_refinement]` 표
function wall_refinement_from_table(catalog::FaceCatalog, table)
    if table === nothing
        return nothing
    end
    unknown = sort([key for key in keys(table) if key ∉ WALL_REFINEMENT_KEYS])
    if !isempty(unknown)
        throw(ArgumentError("[wall_refinement] has unknown keys $(join(unknown, ", ")); available: $(join(sort(collect(WALL_REFINEMENT_KEYS)), ", "))"))
    end
    faces = haskey(table, "faces") ? FaceRegion(catalog, table["faces"]).numbers : nothing
    corner(box, name) = ntuple(a -> Float64(box[name][a]), 3)
    boxes = [(corner(box, "lower"), corner(box, "upper")) for box in get(table, "boxes", Any[])]
    return WallRefinement(; levels=get(table, "levels", 2), faces=faces, layer_cells=get(table, "layer_cells", 4), boxes=boxes)
end

"""
    internal_reference_velocity(catalog, ports, walls, length_scale, longest, nu) -> Float64

흐름의 대표 속도 (m/s): 유입 평균 속도, 벽 속도, 포트 압력 차이가 만드는 속도 가운데 큰 값.
압력 차이 Δp (p/ρ)의 속도는 마찰 없는 값 √(2 Δp)와 긴 관의 층류 값 Δp D²/(32 ν L) 중 작은 쪽이다.
"""
function internal_reference_velocity(catalog::FaceCatalog, ports, walls, length_scale::Real, longest::Real, nu::Real)
    velocity = maximum((port.velocity * maximum(abs, factor_range(port.time_factor)) for port in ports if is_inflow(port)); init=0.0)
    for wall in walls, (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        if face in wall.region.numbers
            velocity = max(velocity, maximum(vertex -> norm3(wall_velocity(wall, catalog.vertices[vertex])), triangle))
        end
    end
    pressures = [port.pressure .* factor_range(port.time_factor) for port in ports if port.pressure !== nothing]
    if length(pressures) > 1
        difference = maximum(maximum, pressures) - minimum(minimum, pressures)
        velocity = max(velocity, min(sqrt(2 * difference), difference * length_scale^2 / (32 * nu * longest)))
    end
    return velocity
end

# 층류로 푼 뒤에 유량이 바뀌었을 때 (1D 회로와 이은 부품) 난류 범위에 들었는지 본다.
function warn_turbulence!(log::NuriCore.DecisionLog, velocity::Real, length_scale::Real, nu::Real)
    reynolds = velocity * length_scale / nu
    if reynolds > PIPE_TRANSITION_REYNOLDS
        push!(log, NuriCore.SettingDecision("flow.reynolds_number", round(reynolds; sigdigits=3), :auto,
            "주의: 관에서 난류가 생기는 $(round(Int, PIPE_TRANSITION_REYNOLDS))보다 크다. 층류로 풀었으므로 압력 강하를 믿기 어렵다"))
    end
    return log
end

# 난류 모형을 쓸 수 없는 까닭. 쓸 수 있으면 `nothing`이다.
function turbulence_obstacle(; circuit::Bool, octree::Bool)
    if circuit
        return (reason="1D 회로의 유량이 시간에 따라 변할 때는", error="a 1D circuit that changes with time (circuit_part3d with [time])")
    elseif octree
        return (reason="옥트리에서는", error="grid.type = \"octree\"")
    end
    return nothing
end

"""
    turbulence_from_table(table, reynolds, obstacle, log) -> (model, intensity, energy, mixing_length)

`[turbulence]` 표를 읽어 난류 모형을 켤지 (`model`, Bool) 정하고 까닭을 판단 기록에 남긴다.
"""
function turbulence_from_table(table::AbstractDict, reynolds::Real, obstacle, log::NuriCore.DecisionLog; turns::Bool=false)
    unknown = sort([key for key in keys(table) if key ∉ TURBULENCE_KEYS])
    if !isempty(unknown)
        throw(ArgumentError("[turbulence] has unknown keys $(join(unknown, ", ")); available: energy, intensity, mixing_length, model"))
    end
    intensity = get(table, "intensity", nothing)
    if intensity !== nothing && !(isa(intensity, Real) && 0 < intensity < 1)
        throw(ArgumentError("turbulence.intensity must be between 0 and 1, got $(repr(intensity))"))
    end
    energy = get(table, "energy", nothing)
    if energy !== nothing && (intensity !== nothing || !isa(energy, Real) || energy <= 0)
        throw(ArgumentError("turbulence.energy must be a positive number in m^2/s^2 and cannot be given together with intensity, got $(repr(energy))"))
    end
    mixing_length = get(table, "mixing_length", nothing)
    if mixing_length !== nothing && !(isa(mixing_length, Real) && mixing_length > 0)
        throw(ArgumentError("turbulence.mixing_length must be a positive length in m, got $(repr(mixing_length))"))
    end
    rounded = round(reynolds; sigdigits=3)
    limit = round(Int, PIPE_TRANSITION_REYNOLDS)
    model = NuriCore.decide_setting!(log, table, "model"; name="turbulence.model") do
        if reynolds <= PIPE_TRANSITION_REYNOLDS
            ("none", "레이놀즈 수 $(rounded): 관에서 난류가 생기는 $(limit)보다 작아 층류로 푼다")
        elseif obstacle !== nothing
            ("none", "주의: 레이놀즈 수 $(rounded)는 난류 범위 ($(limit)보다 큼)이지만, $(obstacle.reason) 아직 난류 모형을 쓸 수 없다. 압력 강하를 믿기 어렵다")
        elseif turns
            (STANDARD_MODEL, "레이놀즈 수 $(rounded): 난류이다. Realizable k-ε은 함께 도는 유체의 소용돌이까지 변형으로 세어 도는 영역의 난류 점성이 너무 작아지므로 표준 k-ε을 쓴다")
        else
            (TURBULENCE_MODEL, "레이놀즈 수 $(rounded): 관에서 난류가 생기는 $(limit)보다 크다")
        end
    end
    if model ∉ (TURBULENCE_MODEL, STANDARD_MODEL, SHEAR_STRESS_MODEL, "none")
        throw(ArgumentError("unknown turbulence.model $(repr(model)); available: auto, $(TURBULENCE_MODEL), $(STANDARD_MODEL), $(SHEAR_STRESS_MODEL), none"))
    end
    if model != "none" && obstacle !== nothing
        throw(ArgumentError("turbulence.model = \"$(model)\" cannot be used with $(obstacle.error) yet"))
    end
    if model == "none" && get(table, "model", "auto") == "none" && reynolds > PIPE_TRANSITION_REYNOLDS
        push!(log, NuriCore.SettingDecision("flow.reynolds_number", rounded, :auto,
            "주의: 관에서 난류가 생기는 $(limit)보다 크다. 난류 모형을 껐으므로 압력 강하를 믿기 어렵다"))
    end
    return (model=model != "none", is_standard=model == STANDARD_MODEL, is_shear_stress=model == SHEAR_STRESS_MODEL,
            intensity=intensity === nothing ? nothing : Float64(intensity), energy=energy === nothing ? nothing : Float64(energy),
            mixing_length=mixing_length === nothing ? nothing : Float64(mixing_length))
end

# 난류 에너지 k = 1.5 (I U)²에서 난류 세기 I. 천천히 들어오는 흐름을 팬으로 휘저으면 I가 1보다 클 수 있다.
function intensity_from_energy(energy::Real, ports)
    entering = filter(port -> is_inflow(port) && port.profile == :uniform, ports)
    if length(entering) != 1
        throw(ArgumentError("turbulence.energy needs exactly one inflow port with profile = \"uniform\", got $(length(entering)); use intensity"))
    end
    return sqrt(2 * energy / 3) / abs(entering[1].velocity)
end

# 난류 모형을 쓰면 난류의 발달한 속도를 알 수 있다. 사용자가 유입 모양을 적지 않은 포트는 고른 속도 대신 그것을 준다.
function turbulent_port(port::FlowPort, entry::AbstractDict, nu::Real, log::NuriCore.DecisionLog)
    if !is_inflow(port) || port.profile == :developed || get(entry, "profile", "auto") != "auto"
        return port
    end
    setting = "port.$(port.name).profile"
    filter!(decision -> decision.name != setting, log.decisions)
    push!(log, NuriCore.SettingDecision(setting, "developed", :auto,
        "난류 모형을 쓰므로, 앞에 긴 관이 이어진 난류의 발달한 속도 (벽 법칙)를 준다"))
    values = ntuple(index -> fieldname(FlowPort, index) == :profile ? :developed : getfield(port, index), fieldcount(FlowPort))
    return FlowPort(values...)
end

"""
    wall_layer_decision(simulation) -> SettingDecision

벽 법칙을 읽은 점의 y⁺ (벽 넓이의 가운데 값)를 판단 기록에 남긴다. 30보다 작으면 k-ε 모형이 맞지 않는 층에 칸이 있다.
"""
function wall_layer_decision(simulation::InternalFlowSimulation)
    y_plus = wall_y_plus(simulation)
    rounded = round(y_plus; sigdigits=3)
    text = y_plus < LOG_LAYER_START ? "주의: $(round(Int, LOG_LAYER_START))보다 작다. 레이놀즈 수가 낮거나 칸이 너무 가늘어 k-ε 모형의 정확도가 낮다" :
                                      "벽 법칙을 읽은 점이 로그 층에 있다 ($(round(Int, LOG_LAYER_START)) 이상)"
    return NuriCore.SettingDecision("turbulence.wall_y_plus", rounded, :auto, text)
end

# 단면이 날카롭게 바뀌면 흐름이 벽에서 떨어지는 자리가 칸 크기에 크게 달라진다. 관-통-관의 압력 강하가 칸에 따라 OpenFOAM보다 2~10 % 작다 (보고서 137c).
function warn_sudden_expansion!(log::NuriCore.DecisionLog, simulation::InternalFlowSimulation)
    if has_sudden_expansion(simulation)
        push!(log, NuriCore.SettingDecision("turbulence.sudden_expansion", true, :auto,
            "주의: 단면이 날카롭게 바뀌는 자리가 있다. 난류가 통으로 나오는 제트에서는 압력 강하가 약 10 % 작게 나올 수 있다. 곧은 관은 6 % 안에서 맞다"))
    end
    return log
end

# `port_cells`는 지름에 놓을 칸 수다. 온도를 풀면 `AUTO_CELLS_ACROSS_PORT`보다 많을 수 있다 (`thermal_cells_across`).
function automatic_internal_cell_size(length_scale::Real, extent, has_ports::Bool, port_cells::Integer)
    wanted = length_scale / port_cells
    smallest = cbrt(prod(extent) / LARGEST_AUTO_CELL_COUNT)
    subject = has_ports ? "가장 좁은 포트의 수력 지름" : "가장 짧은 변"
    if smallest > wanted
        return (smallest, "주의: 칸 수를 $(LARGEST_AUTO_CELL_COUNT)개로 제한함. $(subject) $(round(length_scale; sigdigits=4)) m에 칸 " *
                          "$(round(length_scale / smallest; sigdigits=3))개뿐이라 (권장 $(port_cells)개) 정확도가 낮다")
    end
    reason = port_cells > AUTO_CELLS_ACROSS_PORT ? "벽 근처에서 온도가 변하는 얇은 층에 맞춤" : "곧은 관 압력 기울기 오차 0.2%"
    return (wanted, "$(subject) $(round(length_scale; sigdigits=4)) m에 칸 $(port_cells)개 ($(reason))")
end

"""
    internal_grid_type(grid_table, length_scale, extent, log; port_cells) -> "uniform" 또는 "octree"

"auto"는 형상의 상자를 균일한 칸으로 덮을 때 칸이 `LARGEST_AUTO_CELL_COUNT`개를 넘으면 옥트리를 고른다.
"""
function internal_grid_type(grid_table::AbstractDict, length_scale::Real, extent, log::NuriCore.DecisionLog; port_cells::Integer=AUTO_CELLS_ACROSS_PORT)
    return NuriCore.decide_setting!(log, grid_table, "type"; name="grid.type") do
        automatic_grid_type(grid_table, length_scale, extent, port_cells)
    end
end

# (격자의 종류, 까닭)
function automatic_grid_type(grid_table::AbstractDict, length_scale::Real, extent, port_cells::Integer)
    asked = get(grid_table, "cell_size", "auto")
    size = asked == "auto" ? length_scale / port_cells : Float64(asked)
    uniform_count = round(Int, prod(extent) / size^3)
    if uniform_count <= LARGEST_AUTO_CELL_COUNT
        return ("uniform", "형상의 상자를 덮는 칸이 약 $(uniform_count)개라 균일 격자로 충분")
    end
    return ("octree", "균일 격자의 칸이 약 $(uniform_count)개로 $(LARGEST_AUTO_CELL_COUNT)개를 넘음. 넓은 곳은 큰 칸으로 풂")
end

# 가장 가는 칸의 크기와 옥트리. 크기가 자동이면 유체 안의 칸 수가 한계를 넘지 않을 때까지 칸을 키운다.
function octree_from_table(region::FluidRegion, grid_table::AbstractDict, length_scale::Real, extent, port_cells::Integer, log::NuriCore.DecisionLog)
    across = NuriCore.decide_setting!(log, grid_table, "cells_across"; name="grid.cells_across") do
        (max(AUTO_CELLS_ACROSS_PASSAGE, port_cells), "벽에서 맞은편 벽까지의 폭에 놓는 칸 수")
    end
    buffer = NuriCore.decide_setting!(log, grid_table, "buffer_cells"; name="grid.buffer_cells") do
        (LEVEL_BUFFER_CELLS, "크기가 다른 칸 사이에 두는 겹 수")
    end
    tree = nothing
    cell_size = NuriCore.decide_setting!(log, grid_table, "cell_size"; name="grid.cell_size") do
        wanted = length_scale / port_cells
        # 형상의 상자가 옥트리 한계의 100배 칸을 넘으면 나무를 만드는 데만 메모리가 많이 든다.
        size = max(wanted, cbrt(prod(extent) / (100 * LARGEST_AUTO_OCTREE_CELL_COUNT)))
        tree = internal_octree(region, size; cells_across=across, buffer_cells=buffer)
        while fluid_leaf_count(region, tree) > LARGEST_AUTO_OCTREE_CELL_COUNT
            size *= 1.25
            tree = internal_octree(region, size; cells_across=across, buffer_cells=buffer)
        end
        subject = isempty(region.ports) ? "가장 짧은 변" : "가장 좁은 포트의 수력 지름"
        text = "$(subject) $(round(length_scale; sigdigits=4)) m에 가장 가는 칸 $(round(length_scale / size; sigdigits=3))개"
        size > wanted ? (size, "주의: $(text)뿐이라 (권장 $(port_cells)개) 정확도가 낮다. 칸 수를 제한함") : (size, text)
    end
    if tree === nothing
        tree = internal_octree(region, Float64(cell_size); cells_across=across, buffer_cells=buffer)
    end
    # 크기를 자동으로 정했으면 풀이 결과로 더 나눌 때도 칸 수를 제한한다.
    cell_limit = get(grid_table, "cell_size", "auto") == "auto" ? LARGEST_AUTO_OCTREE_CELL_COUNT : typemax(Int)
    return (tree=tree, cell_size=Float64(cell_size), cells_across=Float64(across), buffer_cells=buffer, cell_limit=cell_limit)
end

function octree_refines(grid_table::AbstractDict, transient::Bool, log::NuriCore.DecisionLog)
    refines = NuriCore.decide_setting!(log, grid_table, "flow_refinement"; name="grid.flow_refinement") do
        transient ? (false, "시간에 따라 변하는 흐름에서는 쓰지 않음") : (true, "정상 해에서 속도가 급히 휘는 자리의 칸을 더 나눔")
    end
    if refines && transient
        throw(ArgumentError("grid.flow_refinement works only for steady flow"))
    end
    return refines
end

function refined_solution(simulation::InternalOctreeSimulation, octree, limits, log::NuriCore.DecisionLog)
    result = solve_refined_octree(simulation, octree.cell_size; cells_across=octree.cells_across, buffer_cells=octree.buffer_cells,
                                  cell_limit=octree.cell_limit, limits...)
    counts = join(result.cell_counts, " → ")
    push!(log, NuriCore.SettingDecision("grid.refinement_rounds", length(result.cell_counts) - 1, :auto,
        result.complete ? "유체가 있는 칸 $(counts)개. 더 나눌 칸이 없음" :
                          "주의: 유체가 있는 칸 $(counts)개. 속도가 급히 휘는 굵은 칸이 남았지만 횟수나 칸 수의 한계로 멈춤"))
    return result.simulation, result.status
end

fluid_leaf_count(region::FluidRegion, tree::Octree) =
    count(key -> signed_distance(region.shape, NuriGrid3D.cell_center(tree, key)) < 0, tree.leaves)

function octree_cells_text(grid::InternalOctreeGrid)
    parts = String[]
    for level in 0:(length(grid.grids) - 1)
        number = count(k -> grid.active_cells[k] && grid.cells[k][1] == level, eachindex(grid.cells))
        if number > 0
            push!(parts, "$(round(grid.grids[level + 1].h; sigdigits=3)) m 칸 $(number)개")
        end
    end
    return "유체가 있는 칸: $(join(parts, ", "))"
end

function internal_flow_report(simulation::AbstractInternalFlow, forces, table::AbstractDict)
    report = Pair{String, Float64}["max_divergence_1_per_s" => max_divergence(simulation)]
    append!(report, flow_quantities(simulation, forces))
    append!(report, box_forces(simulation, get(table, "forces", Any[])))
    for probe in get(table, "probes", Any[])
        point = fluid_point(simulation, probe["point"], probe["name"])
        push!(report, "$(probe["name"])_pressure" => simulation.density * pressure_at(simulation, point))
        for (axis, value) in zip(AXIS_NAMES, velocity_at(simulation, point))
            push!(report, "$(probe["name"])_u$(axis)" => value)
        end
    end
    for pair in get(table, "pressure_differences", Any[])
        first_point = fluid_point(simulation, pair["first"], pair["name"])
        second_point = fluid_point(simulation, pair["second"], pair["name"])
        push!(report, String(pair["name"]) =>
            simulation.density * (pressure_at(simulation, first_point) - pressure_at(simulation, second_point)))
    end
    return report
end

# 벽 밖의 칸에는 압력과 속도가 없으므로, 유체 밖의 점은 오류를 낸다.
function fluid_point(simulation::AbstractInternalFlow, entry, name)
    point = (Float64(entry[1]), Float64(entry[2]), Float64(entry[3]))
    if signed_distance(simulation.region.shape, point) > 0
        throw(ArgumentError("report point $(repr(name)) at $(point) is outside the fluid"))
    end
    return point
end
