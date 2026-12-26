# 벽 옆만 가늘게 나눈 격자의 부력. 온도는 `BuoyantHeat` 하나가 모든 단계의 칸을 한 식으로 풀고 (`refined_heat.jl`과 같은 번호),
# 가는 단계는 부력을 셀 칸 배열만 가진다 (`PatchWarmth`).

"""
    PatchWarmth

가는 단계의 부력이 읽는 온도. `warmth`는 온도에서 기준 온도를 뺀 값 (K)의 칸 배열이고, `pull`은 온도 차이 1 K의 부력 가속도 (m/(s² K))다.
"""
struct PatchWarmth <: MarchingHeat
    warmth::Array{Float64, 3}
    pull::NTuple{3, Float64}
end

buoyancy(heat::PatchWarmth) = Buoyancy(heat.warmth, heat.pull)
marched_heat(heat::PatchWarmth) = Array{Float64}[heat.warmth]
heat_sweep(::PatchWarmth) = nothing

# 가는 단계마다 부력을 붙인다. 나누지 않은 격자에는 할 일이 없다.
function add_patch_warmth!(simulation::InternalFlowSimulation, heat::BuoyantHeat)
    for level in flow_levels(simulation)[2:end]
        level.heat = PatchWarmth(scalar_field(level.grid), buoyancy(heat).pull)
    end
    return simulation
end

# 단계 하나의 칸 배열에 넣은 온도 번호
level_numbers(numbers, level) = numbers
level_numbers(numbers::LevelNumbers, level) = numbers.levels[level]

# 단계마다 온도 번호의 순서로 놓은 칸
heated_cells(simulation::InternalFlowSimulation, numbers) = [[cell for cell in interior_cells(simulation.grid) if numbers[cell] > 0]]
heated_cells(simulation::InternalFlowSimulation, numbers::LevelNumbers) = simulation.poisson.cells

# `HeatMesh`의 면 순서로 놓은 (단계, 칸, 축)
heated_faces(simulation::InternalFlowSimulation, numbers) =
    [(1, cell, d) for d in 1:3 for cell in simulation.cuts.faces[d] if numbers[cell] > 0 && numbers[cell - unit_offset(d)] > 0]
heated_faces(simulation::InternalFlowSimulation, numbers::LevelNumbers) =
    [(number, face.cell, face.axis) for (number, faces) in enumerate(simulation.poisson.faces) for face in faces]

# 단계마다의 면 유량 / 넓이 (m/s). 단계가 만나는 면에는 가는 단계의 유량이 있다.
function heat_fluxes!(simulation::InternalFlowSimulation)
    levels = flow_levels(simulation)
    if is_refined(simulation)
        gather_outflow!(levels, [level.u for level in levels], simulation.poisson)
    else
        face_flux!(simulation.face_flux, simulation, simulation.u)
    end
    return [level.face_flux for level in levels]
end

# 벽 조각마다 온도를 읽는 단계 (`heat_patch`와 같은 단계)
sample_levels(simulation::InternalFlowSimulation, numbers, patches) = ones(Int, length(patches))
sample_levels(simulation::InternalFlowSimulation, numbers::LevelNumbers, patches) =
    [patch_level(flow_levels(simulation), numbers, sub3(patch.center, scale3(patch.normal, simulation.region.nudge_m))) for patch in patches]

function wall_samples(simulation::InternalFlowSimulation, numbers::LevelNumbers, patches)
    solved, levels = solved_faces(simulation), flow_levels(simulation)
    chosen = sample_levels(simulation, numbers, patches)
    samples = Vector{WallTemperatureSample}(undef, length(patches))
    Threads.@threads for number in eachindex(patches)
        level, patch = chosen[number], patches[number]
        samples[number] = wall_temperature_sample(levels[level], solved, numbers.levels[level], patch.center, patch.normal)
    end
    return samples
end

function open_volumes(simulation::InternalFlowSimulation, numbers::LevelNumbers)
    return [open_volume(level.cuts, cell) * level.grid.h^3 for (level, cells) in zip(flow_levels(simulation), simulation.poisson.cells) for cell in cells]
end

# 가는 단계의 둘레 칸과 굵은 단계의 나눈 칸에 온도를 채운다. 부력은 단계가 만나는 면에서도 양쪽 칸을 읽는다.
function exchange_warmth!(simulation::InternalFlowSimulation)
    if is_refined(simulation)
        levels = flow_levels(simulation)
        exchange_levels!(levels, [level.heat.warmth for level in levels], :mean_cells, :halo_cells)
    end
    return simulation
end
