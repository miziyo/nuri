# 작업 320e: Simscape Battery 냉각판 (Edge Cooling, Parallel Channels, U-shaped Channels).
#
# 식 출처: PC의 batt_lib 원본을 제 말로 옮긴 수학 명세 (원본 코드는 저장소에 넣지 않는다).
# 냉각판은 판 격자 (열 질량과 열 저항)와 Foundation 열액체 관 (`PipeTL`) 여러 개를 이은 조립 블록이다.
# `add_component!`가 망에 기본 부품으로 펼친다.

const COOLING_PLATE_KINDS = (:edge, :parallel, :flat)
const COOLING_EDGE_DIRECTIONS = (:x0, :xl, :y0, :yl)
const COOLING_CHANNEL_DIRECTIONS = (:x, :y)

"""
    BatteryCoolingPlate(; kind=:edge, kwargs...)

Simscape Battery 냉각판이다. `kind`는 `:edge` (Edge Cooling), `:parallel` (Parallel Channels),
`:flat` (U-shaped Channels)다.

판 격자 n_x × n_y. 판 범위 [0, X_max] × [0, Y_max], X_max = max(c_x + d_x/2) (면 1 셀), Δx = X_max/n_x,
Δy = Y_max/n_y. 요소 번호 j = i_x + (i_y − 1) n_x. 시트 두께 t_s = t (한 면) 또는 t/2 (두 면, 시트 두 장).

    요소 열 질량:   m = Δx Δy t_s ρ,  m c_p dT_j/dt = Σ 유입 열
    이웃 요소 전도: G = k Δx Δy / t_s  (x, y 모두. 원본 그대로)
    셀–판:          Q = w_ij (T_cell,i − T_j)/R,  R = t_s/(Δx Δy k),  w_ij = min(1, 겹침 면적/(Δx Δy))
    두 시트 (Edge만): 같은 요소 사이 G₁₂ = k Δx Δy/(t/2)

셀 면은 중심 ± 크기/2이고 음수 모서리는 0으로 옮긴다 (폭은 그대로).
채널은 `PipeTL`이고 벽 열 포트 H를 판 요소 마디에 바로 잇는다. 두 면이면 관이 붙은 요소는 두 시트가
한 마디를 쓴다. 연결:

- Edge: 관 N개 직렬 (fluid_in → … → fluid_out), 단면 `channel_area_m2`, D_h `channel_diameter_m`.
  `:x0`/`:xl`은 관 n_y개 (길이 Δy, 요소 (1 또는 n_x, i)), `:y0`/`:yl`은 관 n_x개 (길이 Δx, 요소 (i, 1 또는 n_y)).
- Parallel: 입구 분배관 IN → I₁ → … → I_c, 채널 c는 I_c → … → O_c (요소마다 관 하나),
  출구 모음관 O_c → … → O₁ → OUT. 분배관은 길이 = 채널과 수직 방향 Δ, 원 단면 D_dist, 추가 길이 1 m, 단열.
- Flat: 채널 n_c = n_p + 1개, 폭 W = (N_o Δ_o − n_p w_b)/n_c, 단면 W h_c, D_h = 2 W h_c/(W + h_c).
  홀수 채널은 요소 1 → n 순서, 짝수 채널은 원본 연결 그대로 (요소 n과, 중간 짝수 채널은 요소 1도 막힌 관).
  U자 관 길이 w_b, 단열.

채널 c가 붙는 판 줄: i₀ = clamp(round(N_o/(n_c + 1)), 1, N_o), 줄 = i₀ c (N_o는 채널에 수직인 요소 수).
관 공통: 거칠기 1.5e−5 m, 추가 길이 1e−3 m, 형상 계수 64, Re 2000/4000, Nu_lam 3.66, 처음 온도 = 판 처음 온도.
"""
struct BatteryCoolingPlate
    kind::Symbol
    nx::Int
    ny::Int
    dx_m::Float64
    dy_m::Float64
    thickness_m::Float64
    conductivity_W_mK::Float64
    density_kg_m3::Float64
    specific_heat_J_kgK::Float64
    initial_temperature_K::Float64
    double_sided::Bool
    side1_weights::Matrix{Float64}
    side2_weights::Matrix{Float64}
    direction::Symbol
    channel_area_m2::Float64
    channel_diameter_m::Float64
    channel_count::Int
    distributor_diameter_m::Float64
    channel_thickness_m::Float64
    pass_count::Int
    barrier_width_m::Float64
    roughness_m::Float64
    initial_pressure_Pa::Float64
    sensors::Bool
    mean_sheet_temperatures::Bool
end

"""
    EEMeanTemperatureSensor()

포트 (A, B) 두 열 마디의 평균 온도 (T_A + T_B)/2 [K]를 내보낸다. 열 흐름은 없다. 두 면 냉각판의 시트 평균 출력에 쓴다.
"""
struct EEMeanTemperatureSensor <: Component end

port_domains(::EEMeanTemperatureSensor) = (Thermal, Thermal)
component_outputs(::EEMeanTemperatureSensor) = 1
evaluate!(residual, jacobian, ::EEMeanTemperatureSensor, view, point, mode) = nothing

@inline function component_outputs!(y, ::EEMeanTemperatureSensor, view, point, mode)
    y[view.outputs[1]] = (across(point, view, 1) + across(point, view, 2)) / 2
    return nothing
end

"""
    cooling_plate_matlab_round(x)

MATLAB의 round (0.5는 0에서 먼 쪽)다: x ≥ 0이면 floor(x + 0.5).
"""
cooling_plate_matlab_round(x) = x >= 0 ? floor(Int, x + 0.5) : -floor(Int, -x + 0.5)

"""
    cooling_plate_cell_rectangle(center, size)

셀 면 사각형 (x₁, y₁, 폭, 높이)이다. 모서리 = 중심 − 크기/2이고 음수 모서리는 0으로 옮긴다.
"""
function cooling_plate_cell_rectangle(center, size)
    x1 = max(0.0, center[1] - size[1] / 2)
    y1 = max(0.0, center[2] - size[2] / 2)
    return (x1, y1, Float64(size[1]), Float64(size[2]))
end

"""
    cooling_plate_weights(centers, sizes, nx, ny, dx, dy)

셀 i와 판 요소 j의 겹침 무게 w_ij = min(1, 겹침 면적/(Δx Δy))의 행렬 (셀 × 요소)이다.
"""
function cooling_plate_weights(centers, sizes, nx, ny, dx, dy)
    weights = zeros(length(centers), nx * ny)
    for i in eachindex(centers)
        x1, y1, width, height = cooling_plate_cell_rectangle(centers[i], sizes[i])
        for iy in 1:ny
            for ix in 1:nx
                overlap_x = max(0.0, min(x1 + width, ix * dx) - max(x1, (ix - 1) * dx))
                overlap_y = max(0.0, min(y1 + height, iy * dy) - max(y1, (iy - 1) * dy))
                weights[i, ix + (iy - 1) * nx] = min(1.0, overlap_x * overlap_y / (dx * dy))
            end
        end
    end
    return weights
end

function cooling_plate_points(points, name)
    values = [(Float64(point[1]), Float64(point[2])) for point in points]
    if isempty(values)
        throw(ArgumentError("$name needs at least one cell"))
    end
    return values
end

function BatteryCoolingPlate(; kind=:edge, nx=2, ny=5, thickness_m=2e-3, conductivity_W_mK=20, density_kg_m3=2500,
        specific_heat_J_kgK=447, initial_temperature_K=300, double_sided=false, side1_centers_m=[(1, 1)],
        side1_sizes_m=[(1, 1)], side2_centers_m=nothing, side2_sizes_m=nothing, direction=nothing,
        channel_area_m2=2e-5, channel_diameter_m=5e-3, channel_count=4, distributor_diameter_m=5e-3,
        channel_thickness_m=5e-3, pass_count=1, barrier_width_m=5e-3, roughness_m=1.5e-5,
        initial_pressure_Pa=101325, sensors=true, sheet_temperatures=:mean)
    if sheet_temperatures ∉ (:mean, :each)
        throw(ArgumentError("sheet_temperatures must be :mean or :each"))
    end
    if kind ∉ COOLING_PLATE_KINDS
        throw(ArgumentError("kind must be one of $(COOLING_PLATE_KINDS)"))
    end
    if nx < 1 || ny < 1 || nx != round(nx) || ny != round(ny)
        throw(ArgumentError("nx and ny must be positive integers"))
    end
    if direction === nothing
        direction = kind == :edge ? :x0 : :x
    end
    if kind == :edge
        if direction ∉ COOLING_EDGE_DIRECTIONS
            throw(ArgumentError("edge cooling direction must be one of $(COOLING_EDGE_DIRECTIONS)"))
        end
    elseif direction ∉ COOLING_CHANNEL_DIRECTIONS
        throw(ArgumentError("channel direction must be one of $(COOLING_CHANNEL_DIRECTIONS)"))
    end
    if kind == :flat
        if pass_count < 1 || pass_count != round(pass_count) || iseven(Int(pass_count))
            throw(ArgumentError("pass_count must be a positive odd integer"))
        end
    end
    if channel_count < 1 || channel_count != round(channel_count)
        throw(ArgumentError("channel_count must be a positive integer"))
    end
    thickness = ee_positive_parameter(thickness_m, :thickness_m)
    centers = cooling_plate_points(side1_centers_m, :side1_centers_m)
    sizes = cooling_plate_points(side1_sizes_m, :side1_sizes_m)
    if length(centers) != length(sizes)
        throw(ArgumentError("side1 centers and sizes must have the same length"))
    end
    # 판 크기는 면 1 셀이 차지하는 최대 범위다.
    x_max = maximum(center[1] + size[1] / 2 for (center, size) in zip(centers, sizes))
    y_max = maximum(center[2] + size[2] / 2 for (center, size) in zip(centers, sizes))
    if x_max <= 0 || y_max <= 0
        throw(ArgumentError("cell footprints must extend to positive x and y"))
    end
    dx = abs(x_max) / nx
    dy = abs(y_max) / ny
    weights1 = cooling_plate_weights(centers, sizes, Int(nx), Int(ny), dx, dy)
    weights2 = zeros(0, Int(nx) * Int(ny))
    if double_sided
        centers2 = cooling_plate_points(side2_centers_m === nothing ? side1_centers_m : side2_centers_m,
            :side2_centers_m)
        sizes2 = cooling_plate_points(side2_sizes_m === nothing ? side1_sizes_m : side2_sizes_m, :side2_sizes_m)
        if length(centers2) != length(sizes2)
            throw(ArgumentError("side2 centers and sizes must have the same length"))
        end
        weights2 = cooling_plate_weights(centers2, sizes2, Int(nx), Int(ny), dx, dy)
    end
    plate = BatteryCoolingPlate(kind, Int(nx), Int(ny), dx, dy, thickness,
        ee_positive_parameter(conductivity_W_mK, :conductivity_W_mK), ee_positive_parameter(density_kg_m3, :density_kg_m3),
        ee_positive_parameter(specific_heat_J_kgK, :specific_heat_J_kgK),
        ee_positive_parameter(initial_temperature_K, :initial_temperature_K), Bool(double_sided), weights1, weights2,
        direction, ee_positive_parameter(channel_area_m2, :channel_area_m2),
        ee_positive_parameter(channel_diameter_m, :channel_diameter_m), Int(channel_count),
        ee_positive_parameter(distributor_diameter_m, :distributor_diameter_m),
        ee_positive_parameter(channel_thickness_m, :channel_thickness_m), Int(pass_count),
        ee_nonnegative_parameter(barrier_width_m, :barrier_width_m), ee_positive_parameter(roughness_m, :roughness_m),
        ee_positive_parameter(initial_pressure_Pa, :initial_pressure_Pa), Bool(sensors), sheet_temperatures === :mean)
    if kind == :flat
        if cooling_flat_channel_width_m(plate) <= 0
            throw(ArgumentError("barrier widths leave no room for the channels"))
        end
        if cooling_channel_elements(plate) < 2
            throw(ArgumentError("U-shaped channels need at least two plate elements along the channel"))
        end
    end
    if kind != :edge
        cooling_channel_rows(plate)
    end
    return plate
end

cooling_sheet_thickness_m(plate::BatteryCoolingPlate) = plate.double_sided ? plate.thickness_m / 2 : plate.thickness_m
cooling_element_index(plate::BatteryCoolingPlate, ix, iy) = ix + (iy - 1) * plate.nx

# 채널 방향 요소 수와 수직 방향 요소 수 (N_o).
cooling_channel_elements(plate::BatteryCoolingPlate) = plate.direction == :x ? plate.nx : plate.ny
cooling_cross_elements(plate::BatteryCoolingPlate) = plate.direction == :x ? plate.ny : plate.nx
cooling_channel_step_m(plate::BatteryCoolingPlate) = plate.direction == :x ? plate.dx_m : plate.dy_m
cooling_cross_step_m(plate::BatteryCoolingPlate) = plate.direction == :x ? plate.dy_m : plate.dx_m
cooling_channel_total(plate::BatteryCoolingPlate) = plate.kind == :flat ? plate.pass_count + 1 : plate.channel_count

"""
    cooling_channel_rows(plate)

채널 c가 붙는 판 줄 번호 i₀ c, i₀ = clamp(round(N_o/(n_c + 1)), 1, N_o)다.
"""
function cooling_channel_rows(plate::BatteryCoolingPlate)
    count = cooling_channel_total(plate)
    cross = cooling_cross_elements(plate)
    if count > cross
        throw(ArgumentError("more channels than plate elements across the channels"))
    end
    spacing = clamp(cooling_plate_matlab_round(cross / (count + 1)), 1, cross)
    rows = [spacing * c for c in 1:count]
    if rows[end] > cross
        throw(ArgumentError("channel rows exceed the plate grid"))
    end
    return rows
end

# 채널 c (줄 row)의 요소 k가 붙는 판 요소 번호.
function cooling_channel_element(plate::BatteryCoolingPlate, row, k)
    if plate.direction == :x
        return cooling_element_index(plate, k, row)
    end
    return cooling_element_index(plate, row, k)
end

"""
    cooling_flat_channel_width_m(plate)

U자 채널 폭 W = (N_o Δ_o − n_p w_b)/n_c다.
"""
function cooling_flat_channel_width_m(plate::BatteryCoolingPlate)
    return (cooling_cross_elements(plate) * cooling_cross_step_m(plate) - plate.pass_count * plate.barrier_width_m) /
        cooling_channel_total(plate)
end

function cooling_pipe(plate::BatteryCoolingPlate, length_m, area_m2, diameter_m; added_length_m=1e-3)
    return PipeTL(; length_m, area_m2, hydraulic_diameter_m=diameter_m, added_length_m, roughness_m=plate.roughness_m,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        initial_pressure_Pa=plate.initial_pressure_Pa, initial_temperature_K=plate.initial_temperature_K)
end

# 시트 s 요소 j의 열 마디. 두 면에서 관이 붙은 요소는 두 시트가 한 마디를 쓴다.
function cooling_element_node(name, plate::BatteryCoolingPlate, sheet, j, merged)
    if plate.double_sided && j in merged
        return "$name/e$j"
    end
    return "$name/s$sheet/e$j"
end

"""
    cooling_pipe_layout(name, plate, fluid_in, fluid_out)

냉각판의 관 목록을 돌려준다. 항목은 (부품 이름, A 마디, B 마디, 벽 H가 붙는 판 요소 j 또는 0 (단열), `PipeTL`)이다.
요소 번호는 j = i_x + (i_y − 1) n_x이고 연결은 `BatteryCoolingPlate` 문서의 표와 같다.
"""
function cooling_pipe_layout(name, plate::BatteryCoolingPlate, fluid_in, fluid_out)
    pipes = Tuple{String, String, String, Int, PipeTL}[]
    if plate.kind == :edge
        along_y = plate.direction in (:x0, :xl)
        count = along_y ? plate.ny : plate.nx
        length_m = along_y ? plate.dy_m : plate.dx_m
        segment = cooling_pipe(plate, length_m, plate.channel_area_m2, plate.channel_diameter_m)
        for i in 1:count
            left = i == 1 ? fluid_in : "$name/n$(i - 1)"
            right = i == count ? fluid_out : "$name/n$i"
            if plate.direction == :x0
                element = cooling_element_index(plate, 1, i)
            elseif plate.direction == :xl
                element = cooling_element_index(plate, plate.nx, i)
            elseif plate.direction == :y0
                element = cooling_element_index(plate, i, 1)
            else
                element = cooling_element_index(plate, i, plate.ny)
            end
            push!(pipes, ("$name/channel$i", left, right, element, segment))
        end
        return pipes
    end
    rows = cooling_channel_rows(plate)
    elements = cooling_channel_elements(plate)
    step_m = cooling_channel_step_m(plate)
    if plate.kind == :parallel
        channel = cooling_pipe(plate, step_m, pi * plate.channel_diameter_m^2 / 4, plate.channel_diameter_m)
        # 분배관 길이는 수직 방향 Δ, 추가 길이는 Foundation 관 기본값 1 m.
        distributor = cooling_pipe(plate, cooling_cross_step_m(plate), pi * plate.distributor_diameter_m^2 / 4,
            plate.distributor_diameter_m; added_length_m=1)
        count = plate.channel_count
        for c in 1:count
            left = c == 1 ? fluid_in : "$name/I$(c - 1)"
            push!(pipes, ("$name/entry$c", left, "$name/I$c", 0, distributor))
        end
        for c in 1:count
            for k in 1:elements
                left = k == 1 ? "$name/I$c" : "$name/M$(c)_$(k - 1)"
                right = k == elements ? "$name/O$c" : "$name/M$(c)_$k"
                push!(pipes, ("$name/channel$(c)_$k", left, right, cooling_channel_element(plate, rows[c], k),
                    channel))
            end
        end
        for c in count:-1:1
            right = c == 1 ? fluid_out : "$name/O$(c - 1)"
            push!(pipes, ("$name/exit$c", "$name/O$c", right, 0, distributor))
        end
        return pipes
    end
    # U자 평판 채널.
    width_m = cooling_flat_channel_width_m(plate)
    area_m2 = width_m * plate.channel_thickness_m
    diameter_m = 2 * width_m * plate.channel_thickness_m / (width_m + plate.channel_thickness_m)
    channel = cooling_pipe(plate, step_m, area_m2, diameter_m)
    bend = cooling_pipe(plate, max(plate.barrier_width_m, 1e-6), area_m2, diameter_m)
    count = cooling_channel_total(plate)
    entry = fluid_in
    for c in 1:count
        if isodd(c)
            # 홀수 채널: 요소 1 → n.
            for k in 1:elements
                left = k == 1 ? entry : "$name/F$(c)_$(k - 1)"
                right = k == elements ? "$name/U$c" : "$name/F$(c)_$k"
                push!(pipes, ("$name/channel$(c)_$k", left, right, cooling_channel_element(plate, rows[c], k),
                    channel))
            end
            push!(pipes, ("$name/bend$c", "$name/U$c", "$name/J$(c + 1)_$(elements - 1)", 0, bend))
        else
            # 짝수 채널 (원본 연결): 요소 p의 A = 요소 p+1의 B = 마디 J_p, 요소 n의 A는 막힘.
            for k in 1:elements
                left = k == elements ? "$name/dead$(c)" : "$name/J$(c)_$k"
                if k == 1
                    right = c == count ? fluid_out : "$name/deadB$(c)"
                else
                    right = "$name/J$(c)_$(k - 1)"
                end
                push!(pipes, ("$name/channel$(c)_$k", left, right, cooling_channel_element(plate, rows[c], k),
                    channel))
            end
            if c < count
                push!(pipes, ("$name/bend$c", "$name/J$(c)_1", "$name/F$(c + 1)_start", 0, bend))
                entry = "$name/F$(c + 1)_start"
            end
        end
    end
    return pipes
end

"""
    add_component!(network::PhysicalNetwork, name, plate::BatteryCoolingPlate, fluid_in, fluid_out, side1, side2=String[])

냉각판을 기본 부품으로 펼쳐 더한다. `side1`, `side2`는 셀 열 마디 이름 목록이다 (면 2는 두 면일 때만).
`sensors=true`이면 출력은 [판 요소 온도 (n_x n_y), dT = T_out − T_in, dP = p_out − p_in] 순서다.
두 면이면 요소 온도는 Simscape처럼 두 시트의 평균이다 (`sheet_temperatures=:mean`, PC 측정 docs/problems/172 3번).
`sheet_temperatures=:each`면 예전처럼 시트 1 요소 온도 다음에 시트 2 요소 온도를 둔다. 더한 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, plate::BatteryCoolingPlate,
        fluid_in::AbstractString, fluid_out::AbstractString, side1::AbstractVector, side2::AbstractVector=String[])
    if length(side1) != size(plate.side1_weights, 1)
        throw(ArgumentError("side1 needs one thermal node per side1 cell"))
    end
    if plate.double_sided && length(side2) != size(plate.side2_weights, 1)
        throw(ArgumentError("side2 needs one thermal node per side2 cell"))
    end
    name = String(name)
    indices = Int[]
    pipes = cooling_pipe_layout(name, plate, String(fluid_in), String(fluid_out))
    merged = Set(pipe[4] for pipe in pipes if pipe[4] > 0)
    sheets = plate.double_sided ? 2 : 1
    sheet_m = cooling_sheet_thickness_m(plate)
    element_area_m2 = plate.dx_m * plate.dy_m
    conductance_W_K = plate.conductivity_W_mK * element_area_m2 / sheet_m
    contact_K_W = sheet_m / (element_area_m2 * plate.conductivity_W_mK)
    mass = ThermalMass(; mass_kg=element_area_m2 * sheet_m * plate.density_kg_m3,
        specific_heat_J_kg_K=plate.specific_heat_J_kgK, initial_temperature_K=plate.initial_temperature_K)
    neighbour = ThermalResistance(; resistance_K_W=1 / conductance_W_K)
    for sheet in 1:sheets
        for j in 1:(plate.nx * plate.ny)
            node = cooling_element_node(name, plate, sheet, j, merged)
            push!(indices, add_component!(network, "$name/mass$(sheet)_$j", mass, node))
        end
        # 이웃 요소 전도 (x 방향, y 방향).
        for iy in 1:plate.ny
            for ix in 1:plate.nx
                j = cooling_element_index(plate, ix, iy)
                node = cooling_element_node(name, plate, sheet, j, merged)
                if ix < plate.nx
                    right = cooling_element_node(name, plate, sheet, j + 1, merged)
                    push!(indices, add_component!(network, "$name/gx$(sheet)_$j", neighbour, node, right))
                end
                if iy < plate.ny
                    upper = cooling_element_node(name, plate, sheet, j + plate.nx, merged)
                    push!(indices, add_component!(network, "$name/gy$(sheet)_$j", neighbour, node, upper))
                end
            end
        end
        # 셀–판 접촉.
        weights = sheet == 1 ? plate.side1_weights : plate.side2_weights
        cells = sheet == 1 ? side1 : side2
        for i in axes(weights, 1)
            for j in axes(weights, 2)
                if weights[i, j] > 0
                    contact = ThermalResistance(; resistance_K_W=contact_K_W / weights[i, j])
                    node = cooling_element_node(name, plate, sheet, j, merged)
                    push!(indices, add_component!(network, "$name/contact$(sheet)_$(i)_$j", contact, String(cells[i]),
                        node))
                end
            end
        end
    end
    # Edge Cooling 두 면: 같은 요소의 두 시트 사이 전도 G₁₂ = k Δx Δy/(t/2).
    if plate.double_sided && plate.kind == :edge
        between = ThermalResistance(; resistance_K_W=(plate.thickness_m / 2) /
            (plate.conductivity_W_mK * element_area_m2))
        for j in 1:(plate.nx * plate.ny)
            if j ∉ merged
                push!(indices, add_component!(network, "$name/g12_$j", between, "$name/s1/e$j", "$name/s2/e$j"))
            end
        end
    end
    for (pipe_name, left, right, element, pipe) in pipes
        wall = element > 0 ? cooling_element_node(name, plate, 1, element, merged) : "$pipe_name/wall"
        push!(indices, add_component!(network, pipe_name, pipe, left, right, wall))
    end
    if plate.sensors && plate.double_sided && plate.mean_sheet_temperatures
        for j in 1:(plate.nx * plate.ny)
            first = cooling_element_node(name, plate, 1, j, merged)
            second = cooling_element_node(name, plate, 2, j, merged)
            push!(indices, add_component!(network, "$name/T_$j", EEMeanTemperatureSensor(), first, second))
        end
    elseif plate.sensors
        for sheet in 1:sheets
            for j in 1:(plate.nx * plate.ny)
                node = cooling_element_node(name, plate, sheet, j, merged)
                push!(indices, add_component!(network, "$name/T$(sheet)_$j", TemperatureSensor(), node, "ground"))
            end
        end
    end
    if plate.sensors
        temperature = PressureTemperatureSensorTL(; reference=:difference, pressure=false, temperature=true)
        push!(indices, add_component!(network, "$name/dT", temperature, String(fluid_out), String(fluid_in)))
        pressure = PressureTemperatureSensorTL(; reference=:difference, pressure=true)
        push!(indices, add_component!(network, "$name/dP", pressure, String(fluid_out), String(fluid_in)))
    end
    return indices
end

"""
    add_component!(network::PhysicalNetwork, name, plate::BatteryCoolingPlate, fluid_in, fluid_out, cells...)

케이스 파일용 꼴이다. `cells`는 면 1 셀 마디 다음에 (두 면이면) 면 2 셀 마디를 차례로 둔다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, plate::BatteryCoolingPlate,
        fluid_in::AbstractString, fluid_out::AbstractString, cells::AbstractString...)
    count1 = size(plate.side1_weights, 1)
    count2 = plate.double_sided ? size(plate.side2_weights, 1) : 0
    if length(cells) != count1 + count2
        throw(ArgumentError("cooling plate needs $(count1 + count2) cell thermal nodes"))
    end
    side1 = [String(cell) for cell in cells[1:count1]]
    side2 = [String(cell) for cell in cells[(count1 + 1):end]]
    return add_component!(network, name, plate, fluid_in, fluid_out, side1, side2)
end
