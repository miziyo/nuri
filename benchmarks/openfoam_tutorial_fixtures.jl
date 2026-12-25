# OpenFOAM 튜토리얼 비교의 공통 함수: 기준 CSV 읽기, 속도 차이, 물 자리 차이, 흔들림.
# 기준 자료: benchmarks/openfoam/tutorials.sh (OpenFOAM 1912). 이름의 _x4, _x3, _x2는 방향마다 칸을 4배, 3배, 2배로 나눈 풀이다.
module OpenFOAMTutorialFixtures

using NuriFlow3D
using NuriHeat3D
using TOML

const ROOT = normpath(joinpath(@__DIR__, ".."))

"""
    read_cells(name) -> Vector{NamedTuple}

칸마다 이름 붙은 값 (`x`, `y`, `U_x`, …). 단위는 SI다.
"""
function read_cells(name)
    lines = readlines(joinpath(@__DIR__, "data", "openfoam_tutorials", name * ".csv"))
    names = Tuple(Symbol.(replace.(split(lines[1], ','), "." => "_")))
    return [NamedTuple{names}(Tuple(parse.(Float64, split(line, ',')))) for line in lines[2:end]]
end

function solve_tutorial(name; monitor=nothing, initial_field=nothing, changes...)
    params = TOML.parsefile(joinpath(ROOT, "examples", "openfoam_tutorials", name * ".toml"))
    for (table, values) in changes
        merge!(get!(params, String(table), Dict{String, Any}()), values)
    end
    return run_flow3d(params; base_directory=ROOT, monitor=monitor, initial_field=initial_field)
end

# 플랜지의 끝 시각 `time` (s)에 기준 칸의 중심에서 잰 온도 (K).
function solve_flange(time, cells)
    params = TOML.parsefile(joinpath(ROOT, "examples", "openfoam_tutorials", "flange.toml"))
    params["geometry"]["stl"] = joinpath(ROOT, params["geometry"]["stl"])
    params["time"]["end_time"], params["time"]["time_step"] = time, time / 60
    params["probe"] = [Dict{String, Any}("name" => "cell$(n)", "point" => [cell.x, cell.y, cell.z]) for (n, cell) in enumerate(cells)]
    return run_heat3d_case(params; transient=true).probe_values_K
end

"""
    velocity_difference(simulation, cells; keep=cell -> true) -> Float64

기준 칸 중심에서 잰 속도의 상대 차이 √(Σ |u − u_기준|² / Σ |u_기준|²).
"""
function velocity_difference(simulation, cells; keep=cell -> true)
    middle = simulation.grid.h
    difference, scale = 0.0, 0.0
    for cell in cells
        if !keep(cell)
            continue
        end
        velocity = velocity_at(simulation, (cell.x, cell.y, middle))
        difference += (velocity[1] - cell.U_x)^2 + (velocity[2] - cell.U_y)^2
        scale += cell.U_x^2 + cell.U_y^2
    end
    return sqrt(difference / scale)
end

"""
    gas_difference(simulation, cells) -> (density, pressure)

기준 칸 중심에서 잰 밀도와 압력의 상대 차이 Σ |q − q_기준| / Σ q_기준. 충격파의 두께가 두 풀이에서 달라도 크게 튀지 않게 절댓값으로 잰다.
기준 격자의 칸 크기가 거의 같으므로 칸 수로 센다.
"""
function gas_difference(simulation, cells)
    density, pressure = 0.0, 0.0
    for cell in cells
        state = gas_state_at(simulation, (cell.x, cell.y, cell.z))
        density += abs(state.density - cell.rho)
        pressure += abs(state.pressure - cell.p)
    end
    return (density=density / sum(cell -> cell.rho, cells), pressure=pressure / sum(cell -> cell.p, cells))
end

# 한쪽 파의 압력 식 (Toro): 가운데 압력 `p`까지 가는 동안의 속도 변화
function wave_speed_change(p, density, pressure, ratio)
    if p > pressure
        return (p - pressure) * sqrt(2 / ((ratio + 1) * density) / (p + (ratio - 1) / (ratio + 1) * pressure))
    end
    return 2 * sqrt(ratio * pressure / density) / (ratio - 1) * ((p / pressure)^((ratio - 1) / (2 * ratio)) - 1)
end

"""
    shock_tube_exact(left, right, ratio, speed) -> (density, velocity, pressure)

멈춘 두 기체의 충격파 관 (왼쪽 압력이 높다)의 정확한 해. `left`, `right`는 (밀도, 압력), `speed`는 막에서 잰 거리 / 시각 (m/s)이다.
왼쪽으로 팽창파, 오른쪽으로 접촉면과 충격파가 간다.
"""
function shock_tube_exact(left, right, ratio, speed)
    low, high = right[2], left[2]
    for _ in 1:100
        middle = (low + high) / 2
        if wave_speed_change(middle, left..., ratio) + wave_speed_change(middle, right..., ratio) > 0
            high = middle
        else
            low = middle
        end
    end
    pressure = (low + high) / 2
    velocity = wave_speed_change(pressure, right..., ratio)
    left_sound = sqrt(ratio * left[2] / left[1])
    star_sound = left_sound * (pressure / left[2])^((ratio - 1) / (2 * ratio))
    right_sound = sqrt(ratio * right[2] / right[1])
    shock = right_sound * sqrt((ratio + 1) / (2 * ratio) * pressure / right[2] + (ratio - 1) / (2 * ratio))
    if speed <= -left_sound
        return (left[1], 0.0, left[2])
    elseif speed < velocity - star_sound
        fan_velocity = 2 / (ratio + 1) * (left_sound + speed)
        sound = fan_velocity - speed
        return (left[1] * (sound / left_sound)^(2 / (ratio - 1)), fan_velocity, left[2] * (sound / left_sound)^(2 * ratio / (ratio - 1)))
    elseif speed < velocity
        return (left[1] * (pressure / left[2])^(1 / ratio), velocity, pressure)
    elseif speed < shock
        jump = (ratio - 1) / (ratio + 1)
        return (right[1] * (pressure / right[2] + jump) / (jump * pressure / right[2] + 1), velocity, pressure)
    end
    return (right[1], 0.0, right[2])
end

"""
    liquid_difference(simulation, cells) -> Float64

물이 있는 자리의 차이 Σ |f − f_기준| / Σ f_기준. 기준 격자의 칸 크기가 거의 같으므로 칸 수로 센다.
"""
function liquid_difference(simulation, cells)
    grid = simulation.grid
    difference, scale = 0.0, 0.0
    for cell in cells
        i = clamp(floor(Int, (cell.x - grid.origin[1]) / grid.h) + 2, 2, grid.dims[1] + 1)
        j = clamp(floor(Int, (cell.y - grid.origin[2]) / grid.h) + 2, 2, grid.dims[2] + 1)
        difference += abs(simulation.fraction[i, j, 2] - cell.alpha_water)
        scale += cell.alpha_water
    end
    return difference / scale
end

"""
    block_difference(simulation, blocks) -> Float64

3D에서 물이 있는 자리의 차이 Σ |f − f_기준| / Σ f_기준. 기준은 풀이의 칸과 같은 크기의 묶음마다 평균한 값이고, 적지 않은 묶음은 0이다.
"""
function block_difference(simulation, blocks)
    grid = simulation.grid
    reference = zeros(array_size(grid))
    for block in blocks
        index = ntuple(a -> floor(Int, ((block.x, block.y, block.z)[a] - grid.origin[a]) / grid.h) + 2, 3)
        reference[index...] = block.alpha_water
    end
    return sum(abs(simulation.fraction[cell] - reference[cell]) for cell in interior_cells(grid)) / sum(reference)
end

# 물의 앞끝 (m): f > 0.5인 칸 중심의 가장 큰 x.
liquid_front_x(cells::AbstractVector) = maximum(cell.x for cell in cells if cell.alpha_water > 0.5)

function liquid_front_x(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    return maximum(cell_center(grid, cell)[1] for cell in interior_cells(grid) if simulation.fraction[cell] > 0.5)
end

"""
    oscillation(times, values) -> (frequency, amplitude)

흔들리는 값의 진동수 (1/s, 0을 위로 지나는 시각의 간격)와 진폭 (가장 큰 값과 작은 값의 차이의 절반).
"""
function oscillation(times, values)
    crossings = [times[n] - values[n] * (times[n + 1] - times[n]) / (values[n + 1] - values[n])
                 for n in 1:length(values) - 1 if values[n] < 0 <= values[n + 1]]
    return ((length(crossings) - 1) / (crossings[end] - crossings[1]), (maximum(values) - minimum(values)) / 2)
end


"""
    wave_shape(times, levels, places, period, guess) -> (heights, wavelength)

마지막 두 주기에서 자리마다의 파도 높이 (마루 − 골, m)와 파장 (m). 파장은 자리마다의 위상에 곧은 선을 맞춰 구한다.
`levels[n]`은 `places[n]` (m)의 물의 높이다. 위상은 한 바퀴를 구별하지 못하므로 어림한 파장 `guess` (m)가 필요하다.
"""
function wave_shape(times, levels, places, period, guess)
    samples = range(times[end] - 2 * period, times[end]; length=401)[1:end-1]
    curves = [[interpolate(times, level, t) for t in samples] for level in levels]
    phases = [angle(sum(curve .* cis.(-2 * pi / period .* samples))) for curve in curves]
    # 어림한 파장으로 예상한 위상과의 차이만 남기고 맞춘다.
    travel = 2 * pi / guess .* (places .- places[1])
    rest = [rem2pi(phases[n] + travel[n] - phases[1], RoundNearest) for n in eachindex(places)]
    middle = sum(places) / length(places)
    slope = sum((places .- middle) .* rest) / sum(abs2, places .- middle)
    return (maximum.(curves) .- minimum.(curves), 2 * pi / (2 * pi / guess - slope))
end

"""
    waters_king(time, distance; acceleration, half_width, solvent, polymer, relaxation) -> Float64

두 판 사이의 Oldroyd-B 유체를 시각 0에 갑자기 밀었을 때의 속도 (m/s, Waters·King 1970). `distance`는 가운데에서 잰 거리 / 반너비.
"""
function waters_king(time, distance; acceleration, half_width, solvent, polymer, relaxation)
    total = solvent + polymer
    elasticity = relaxation * total / half_width^2
    speed = 1.5 * (1 - distance^2)
    for k in 1:200
        a = (2k - 1) / 2 * pi * sqrt(elasticity)
        b = (1 + solvent / total * a^2) / 2
        c = sqrt(complex(b^2 - a^2))
        rise, fall = exp((c - b) * time / relaxation), exp((-c - b) * time / relaxation)
        amplitude = real((b - a^2) / c * (rise - fall) / 2 + (rise + fall) / 2)
        speed += 48 * (-1)^k / ((2k - 1) * pi)^3 * cos((2k - 1) * pi * distance / 2) * amplitude
    end
    return acceleration * half_width^2 / (3 * total) * speed
end

function interpolate(times, values, t)
    n = clamp(searchsortedlast(times, t), 1, length(times) - 1)
    share = (t - times[n]) / (times[n + 1] - times[n])
    return (1 - share) * values[n] + share * values[n + 1]
end

end
