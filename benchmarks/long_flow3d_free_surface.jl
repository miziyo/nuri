# 108. 자유 수면 긴 벤치마크: 댐 붕괴를 OpenFOAM 2412 interFoam과 (같은 칸 크기), 위어 유량을 이론식과, 뜬 공의 감쇠와 표면 장력 진동을 선형 이론과 비교한다.
# run.jl에 들지 않는다. 실행: julia -t 4 --project=. benchmarks/long_flow3d_free_surface.jl [column] [obstacle] [weir] [heave] [capillary] [waves]
# 기준 자료: benchmarks/openfoam/dambreak3d.sh로 풀고 extract_dambreak.jl로 줄인 CSV (benchmarks/data/flow3d/).
# 물 1000 kg/m³, 1e-6 m²/s, 공기 1.2 kg/m³, 1.5e-5 m²/s, 표면 장력 없음, 닫힌 수조.
module LongFreeSurfaceBenchmark

using DelimitedFiles
using NuriFlow3D
using NuriGeometry
using Printf
using Test

const DATA = joinpath(@__DIR__, "data", "flow3d")
const WATER_AIR = FluidPair(1000.0, 1.2, 1.0e-3, 1.8e-5)
const WALL = VelocityBC((0.0, 0.0, 0.0))

function read_reference(name)
    table, header = readdlm(joinpath(DATA, name), ','; header=true)
    return Dict(String(header[n]) => Float64.(table[:, n]) for n in eachindex(header))
end

# 기록의 시각 t 값 (선형 보간).
function value_at(times, values, t)
    index = searchsortedlast(times, t)
    if index >= length(times)
        return values[end]
    end
    share = (t - times[index]) / (times[index + 1] - times[index])
    return (1 - share) * values[index] + share * values[index + 1]
end

# [t − w/2, t + w/2]의 평균 (기준 자료의 압력과 같은 처리).
function window_mean(times, values, t, width)
    selected = findall(x -> abs(x - t) <= width / 2, times)
    return isempty(selected) ? value_at(times, values, t) : sum(values[selected]) / length(selected)
end

# 물기둥 a × 2a (a = 0.146 m)가 4a × 4a 수조에서 무너진다. y는 칸 4개와 미끄럼 벽 (2D 흐름).
function column_collapse(cells)
    a = 0.146
    h = a / cells
    grid = StaggeredGrid((0.0, 0.0, 0.0), h, (4 * cells, 4, 4 * cells))
    boundaries = DomainBoundaries((WALL, SlipBC(), WALL), (WALL, SlipBC(), WALL))
    water(center, size) = center[1] < a && center[3] < 2 * a ? 1.0 : 0.0
    simulation = FreeSurfaceSimulation(grid, boundaries, water; fluids=WATER_AIR)
    recorder = FreeSurfaceRecorder(front_axis=1, gauges=[("left", (h / 2, 1.6 * h, 0.0))])
    run_free_surface!(simulation; end_time=0.4, recorder=recorder)
    return (simulation, recorder)
end

function check_column()
    for cells in (16, 32)
        reference = read_reference("openfoam_dambreak_column_N$(cells).csv")
        simulation, recorder = column_collapse(cells)
        times = recorded_column(recorder, "time_s")
        fronts = recorded_column(recorder, "front_m")
        heights = recorded_column(recorder, "left_height_m")
        volume = recorded_column(recorder, "liquid_volume_m3")
        front_error = 0.0
        height_error = 0.0
        for (n, t) in enumerate(reference["time_s"])
            front = value_at(times, fronts, t)
            height = value_at(times, heights, t)
            if round(Int, 100 * t) % 5 == 0
                @printf("FREE_SURFACE column N=%d t=%.2f front=%.4f (OpenFOAM %.4f) left_height=%.4f (%.4f)\n",
                        cells, t, front, reference["front_m"][n], height, reference["left_height_m"][n])
            end
            if t <= 0.25
                front_error = max(front_error, abs(front - reference["front_m"][n]))
                height_error = max(height_error, abs(height - reference["left_height_m"][n]))
            end
        end
        change = volume[end] / volume[1] - 1
        @printf("FREE_SURFACE column N=%d steps=%d front_error=%.4f m height_error=%.4f m volume_change=%.2e\n",
                cells, simulation.steps, front_error, height_error, change)
        @testset "물기둥 붕괴 N = $(cells)" begin
            # 앞끝이 벽에 닿기 전 (t ≤ 0.25 s): 수조 길이 0.584 m의 3% 안
            @test front_error <= 0.03 * 0.584
            # 남은 기둥 높이: 처음 높이 0.292 m의 3% 안
            @test height_error <= 0.03 * 0.292
            @test abs(change) <= 1e-6
        end
    end
end

# MARIN 실험 수조 (Kleefsman 외 2005)를 칸 h = 3.22/128 m에 맞춘 것. dambreak3d.sh obstacle 128 <폴더> slip과 같은 문제다.
# 수조 벽과 상자는 두 코드 모두 미끄럼 벽이다. 실제 경계층은 칸 (25 mm)보다 얇다. interFoam에 점착 벽을 주면
# 바닥 첫 칸 전체의 물이 느려져 상자 앞면의 높이 방향 압력 분포가 바뀐다 (이유와 값은 보고서 108).
function obstacle_collapse(end_time)
    h = 3.22 / 128
    middle = 20 * h
    grid = StaggeredGrid((0.0, 0.0, 0.0), h, (128, 40, 40))
    slip = SlipBC()
    boundaries = DomainBoundaries((slip, slip, slip), (slip, slip, slip))
    water(center, size) = center[1] > 2.0 && center[3] < 0.55 ? 1.0 : 0.0
    box = Box((30 * h, middle, 2 * h), (6 * h, 16 * h, 8 * h))
    simulation = FreeSurfaceSimulation(grid, boundaries, water; fluids=WATER_AIR, shape=box)
    side = middle + 0.3 * h
    recorder = FreeSurfaceRecorder(gauges=[("H2", (1.0, side, 0.0)), ("H4", (2.66, side, 0.0))],
                                   probes=[("P1", (33.5 * h, side, 0.025)), ("P3", (33.5 * h, side, 0.099))], with_body=true)
    run_free_surface!(simulation; end_time=end_time, recorder=recorder)
    return (simulation, recorder)
end

function check_obstacle()
    reference = read_reference("openfoam_dambreak_obstacle_N128.csv")
    reference_times = reference["time_s"]
    simulation, recorder = obstacle_collapse(reference_times[end])
    times = recorded_column(recorder, "time_s")
    volume = recorded_column(recorder, "liquid_volume_m3")
    write_free_surface_table(recorder)
    height_error = Dict("H2" => 0.0, "H4" => 0.0)
    for (n, t) in enumerate(reference_times)
        line = @sprintf("FREE_SURFACE obstacle t=%.2f", t)
        for gauge in ("H2", "H4")
            value = value_at(times, recorded_column(recorder, "$(gauge)_height_m"), t)
            height_error[gauge] += (value - reference["$(gauge)_height_m"][n])^2 / length(reference_times)
            line *= @sprintf(" %s=%.3f (%.3f)", gauge, value, reference["$(gauge)_height_m"][n])
        end
        for probe in ("P1", "P3")
            value = window_mean(times, recorded_column(recorder, "$(probe)_pressure_Pa"), t, 0.02)
            line *= @sprintf(" %s=%.0f (%.0f)", probe, value, reference["$(probe)_pressure_Pa"][n])
        end
        println(line)
    end
    # 충격량 ∫ P1 dt: 최댓값은 한 순간의 값이라 격자에 민감하므로 적분으로 비교한다.
    spacing = reference_times[2] - reference_times[1]
    impulse = sum(window_mean(times, recorded_column(recorder, "P1_pressure_Pa"), t, 0.02) for t in reference_times) * spacing
    reference_impulse = sum(reference["P1_pressure_Pa"]) * spacing
    sticky_reference = read_reference("openfoam_dambreak_obstacle_N128_noslip.csv")
    sticky_impulse = sum(sticky_reference["P1_pressure_Pa"]) * spacing
    @printf("FREE_SURFACE obstacle P1_impulse / OpenFOAM: slip walls %.3f, no-slip walls %.3f (참고)\n",
            impulse / reference_impulse, impulse / sticky_impulse)
    change = volume[end] / volume[1] - 1
    @printf("FREE_SURFACE obstacle steps=%d rms_H2=%.4f m rms_H4=%.4f m P1_impulse=%.0f (%.0f) Pa s volume_change=%.2e\n",
            simulation.steps, sqrt(height_error["H2"]), sqrt(height_error["H4"]), impulse, reference_impulse, change)
    @testset "댐 붕괴와 상자 장애물" begin
        # 수위 제곱 평균 오차: 처음 깊이 0.55 m의 5% 안
        @test sqrt(height_error["H2"]) <= 0.05 * 0.55
        @test sqrt(height_error["H4"]) <= 0.05 * 0.55
        @test abs(impulse / reference_impulse - 1) <= 0.1
        @test abs(change) <= 1e-6
    end
end

# 앞 모서리가 둥근 넓은 마루 위어 (작업 108b). 물이 왼쪽에서 들어와 마루 끝에서 허공으로 떨어진다. 2D 흐름, 마찰 없음.
# 임계 흐름 이론: 단위 폭 유량 q = √g (2H/3)^{3/2}, H는 마루 위 전체 수두 h + (q/d)²/(2g). 마루 끝 깊이 = 0.715 h_c (Rouse 1936),
# h_c = (q²/g)^{1/3}. q를 주고 계산한 위쪽 수위로 유량 계수 C = q/(√g (2H/3)^{3/2})를 잰다.
function weir_flow(h)
    gravity = 9.81
    crest = 0.2
    head = 0.2
    nose = 0.1
    crest_start = 1.0
    crest_length = 1.0
    width = 4 * h
    discharge = sqrt(gravity) * (2 * head / 3)^1.5
    depth = crest + head
    for n in 1:50
        depth = crest + head - (discharge / depth)^2 / (2 * gravity)
    end
    slip = SlipBC()
    grid = StaggeredGrid((0.0, 0.0, 0.0), h, (round(Int, (crest_start + crest_length) / h), 4, round(Int, 0.5 / h)))
    # 바닥과 하류 쪽은 영역 밖까지 늘인다.
    block(start, top) = Box((start + 1.0, width / 2, top - 1.0), (2.0, 9.0, 2.0))
    shape = ShapeUnion([block(crest_start + nose, crest), block(crest_start, crest - nose),
                        Cylinder((crest_start + nose, 0.0, crest - nose), (0.0, 1.0, 0.0), nose, 10.0)])
    inlet = LiquidInflowBC(discharge / depth, (0.0, -9.0, 0.0), (0.0, 9.0, depth))
    boundaries = DomainBoundaries((inlet, slip, slip), (OpenBC(), slip, OpenBC()))
    water(center, size) = center[3] < (center[1] < crest_start ? depth : crest + 2 * head / 3) ? 1.0 : 0.0
    simulation = FreeSurfaceSimulation(grid, boundaries, water; fluids=WATER_AIR, shape=shape)
    recorder = FreeSurfaceRecorder(gauges=[("upstream", (0.3, width / 2, 0.0)),
                                           ("brink", (crest_start + crest_length - h / 2, width / 2, 0.0))], with_flow=true)
    run_free_surface!(simulation; end_time=12.0, recorder=recorder)
    times = recorded_column(recorder, "time_s")
    upstream = window_mean(times, recorded_column(recorder, "upstream_height_m"), 11.0, 2.0)
    brink = window_mean(times, recorded_column(recorder, "brink_height_m"), 11.0, 2.0)
    measured_head = upstream - crest + (discharge / upstream)^2 / (2 * gravity)
    volume = recorded_column(recorder, "liquid_volume_m3")
    entered = simulation.entered_volume
    balance = (volume[end] - volume[1] - entered + simulation.left_volume) / entered
    return (steps=simulation.steps, coefficient=(head / measured_head)^1.5, brink_ratio=brink / (2 * head / 3), balance=balance)
end

function check_weir()
    @testset "넓은 마루 위어" begin
        for h in (0.025, 0.0125)
            result = weir_flow(h)
            @printf("FREE_SURFACE weir h=%.4f steps=%d discharge_coefficient=%.4f (theory 1) brink/critical=%.4f (Rouse 0.715) balance=%.1e\n",
                    h, result.steps, result.coefficient, result.brink_ratio, result.balance)
            @test abs(result.coefficient - 1) <= 0.05
            @test abs(result.brink_ratio / 0.715 - 1) <= 0.05
            @test abs(result.balance) <= 1e-6
        end
    end
end

# 물에 뜬 공 (지름 0.3 m, 7.056 kg)을 0.03 m 들어 올렸다 놓는다 (Kramer 외 2021, Energies 14, 269). 대칭이라 1/4만 푼다.
# 놓은 높이로 나눈 시간 기록을 돌려준다.
function heave_decay(cells_across)
    drop = 0.03
    level = 0.9
    h = 0.3 / cells_across
    cells = round(Int, 1.2 / h)
    grid = StaggeredGrid((0.0, 0.0, 0.0), h, (cells, cells, cells))
    slip = SlipBC()
    boundaries = DomainBoundaries((slip, slip, slip), (slip, slip, slip))
    ball = FloatingBody(Sphere((0.0, 0.0, level + drop), 0.15); mass=7.056 / 4, free=("z",))
    simulation = FreeSurfaceSimulation(grid, boundaries, liquid_below_level(3, level);
                                       fluids=FluidPair(998.2, 1.2, 1.0e-3, 1.8e-5), gravity=(0.0, 0.0, -9.82), floating=ball)
    recorder = FreeSurfaceRecorder(with_floating=true)
    run_free_surface!(simulation; end_time=1.2, recorder=recorder)
    times = recorded_column(recorder, "time_s")
    heights = (recorded_column(recorder, "floating_position_z_m") .- level) ./ drop
    volume = recorded_column(recorder, "liquid_volume_m3")
    return (steps=simulation.steps, times=times, heights=heights, balance=volume[end] / volume[1] - 1)
end

# 첫 골, 첫 마루, 주기 (첫째와 셋째 영점 사이의 시간).
function decay_features(times, heights)
    turning = [heights[n] for n in 2:length(heights) - 1 if (heights[n] - heights[n - 1]) * (heights[n + 1] - heights[n]) < 0]
    crossings = Float64[]
    for n in 1:length(heights) - 1
        if heights[n] * heights[n + 1] < 0
            push!(crossings, times[n] - heights[n] * (times[n + 1] - times[n]) / (heights[n + 1] - heights[n]))
        end
    end
    return (trough=turning[1], crest=turning[2], period=crossings[3] - crossings[1])
end

function check_heave()
    reference = read_reference("heave_decay_linear.csv")
    linear = decay_features(reference["time_s"], reference["height_over_drop"])
    # 논문 표 A2의 LPF0: 한 진동수의 계수만 쓰는 간단한 식. 처음 한 주기는 정확하지 않아 참고로만 적는다.
    simple(t) = exp(-0.695 * t) * (cos(8.30 * t) + 0.0839 * sin(8.30 * t))
    moments = collect(0:0.001:1.2)
    one_mode = decay_features(moments, simple.(moments))
    @testset "뜬 공의 상하 감쇠" begin
        for cells_across in (16, 24)
            result = heave_decay(cells_across)
            ours = decay_features(result.times, result.heights)
            @printf("FREE_SURFACE heave D/%d steps=%d period=%.4f s (linear %.4f, LPF0 %.4f, measured 0.76) trough=%.4f (linear %.4f, LPF0 %.4f) crest=%.4f (linear %.4f, LPF0 %.4f) balance=%.1e\n",
                    cells_across, result.steps, ours.period, linear.period, one_mode.period, ours.trough, linear.trough,
                    one_mode.trough, ours.crest, linear.crest, one_mode.crest, result.balance)
            @test abs(ours.period / linear.period - 1) <= 0.05
            @test abs(ours.period / one_mode.period - 1) <= 0.05
            @test abs(ours.trough - linear.trough) <= 0.05
            @test abs(ours.crest - linear.crest) <= 0.05
            @test abs(result.balance) <= 1e-6
        end
    end
end

# 약간 길쭉한 물방울 r = R (1 + ε P₂(cos θ)). 부호 거리는 표면 근처에서만 맞으면 된다.
struct StretchedDrop <: NuriGeometry.Shape
    radius::Float64
    stretch::Float64
end

function NuriGeometry.signed_distance(drop::StretchedDrop, x)
    r = sqrt(x[1]^2 + x[2]^2 + x[3]^2)
    if r == 0
        return -drop.radius
    end
    cosine = x[3] / r
    slope = 3 * drop.stretch * cosine * sqrt(max(0.0, 1 - cosine^2))
    return (r - drop.radius * (1 + drop.stretch * (3 * cosine^2 - 1) / 2)) / sqrt(1 + slope^2)
end

function NuriGeometry.bounding_box(drop::StretchedDrop)
    far = drop.radius * (1 + abs(drop.stretch))
    return NuriGeometry.BoundingBox((-far, -far, -far), (far, far, far))
end

const TENSION = 0.072

# 영점 사이의 시간으로 잰 주기와, 한 주기마다의 진폭 비.
function oscillation(times, modes)
    crossings = Float64[]
    for n in 1:length(modes) - 1
        if modes[n] * modes[n + 1] < 0
            push!(crossings, times[n] - modes[n] * (times[n + 1] - times[n]) / (modes[n + 1] - modes[n]))
        end
    end
    period = 2 * (crossings[end] - crossings[1]) / (length(crossings) - 1)
    late = maximum(abs, modes[times .> times[end] - 0.6 * period])
    return (period=period, amplitude=late / abs(modes[1]))
end

# 중력 없이 떨리는 물방울 (반지름 2 mm). 대칭이라 1/8만 푼다. 모양은 ∫ f (2z² − x² − y²) dV로 잰다.
# 이론 (Lamb, Hydrodynamics §275, n = 2): ω² = n(n+1)(n−1)(n+2) σ / ([(n+1) ρ_l + n ρ_g] R³)
function drop_oscillation(cells)
    radius = 2e-3
    grid = StaggeredGrid((0.0, 0.0, 0.0), radius / cells, (2 * cells, 2 * cells, 2 * cells))
    slip = SlipBC()
    simulation = FreeSurfaceSimulation(grid, DomainBoundaries((slip, slip, slip), (slip, slip, slip)), StretchedDrop(radius, 0.05);
                                       fluids=WATER_AIR, gravity=(0.0, 0.0, 0.0), surface_tension=TENSION)
    theory = 2 * pi / sqrt(24 * TENSION / ((3 * 1000.0 + 2 * 1.2) * radius^3))
    function shape_mode()
        total = 0.0
        for cell in interior_cells(grid)
            x = cell_center(grid, cell)
            total += simulation.fraction[cell] * (2 * x[3]^2 - x[1]^2 - x[2]^2)
        end
        return total
    end
    return follow_mode(simulation, shape_mode, theory)
end

# 중력 없는 잔물결 (반 파장 L = 20 mm, 깊이 L/2). 이론: ω² = σ k³ / ((ρ_l + ρ_g) coth(k d))
function capillary_wave(cells)
    length_x = 0.02
    k = pi / length_x
    depth = length_x / 2
    grid = StaggeredGrid((0.0, 0.0, 0.0), length_x / cells, (cells, 4, cells))
    slip = SlipBC()
    function water(center, size)
        mean_cosine = (sin(k * (center[1] + size / 2)) - sin(k * (center[1] - size / 2))) / (k * size)
        return (depth + 0.01 * length_x * mean_cosine - (center[3] - size / 2)) / size
    end
    simulation = FreeSurfaceSimulation(grid, DomainBoundaries((slip, slip, slip), (slip, slip, slip)), water;
                                       fluids=WATER_AIR, gravity=(0.0, 0.0, 0.0), surface_tension=TENSION)
    theory = 2 * pi / sqrt(TENSION * k^3 * tanh(k * depth) / (1000.0 + 1.2))
    wave_mode() = sum(cos(k * cell_center(grid, cell)[1]) * simulation.fraction[cell] for cell in interior_cells(grid))
    return follow_mode(simulation, wave_mode, theory)
end

function follow_mode(simulation, measure, theory)
    volume = liquid_volume(simulation)
    times = [0.0]
    modes = [measure()]
    while simulation.time < 2.3 * theory
        step!(simulation)
        push!(times, simulation.time)
        push!(modes, measure())
    end
    result = oscillation(times, modes)
    return (steps=simulation.steps, error=result.period / theory - 1, amplitude=result.amplitude,
            volume_change=liquid_volume(simulation) / volume - 1)
end

function check_capillary()
    @testset "표면 장력 진동" begin
        for (name, run, sizes) in (("drop", drop_oscillation, (8, 12)), ("wave", capillary_wave, (16, 32)))
            for cells in sizes
                result = run(cells)
                @printf("FREE_SURFACE capillary %s cells=%d steps=%d period_error=%.4f late_amplitude=%.3f volume_change=%.1e\n",
                        name, cells, result.steps, result.error, result.amplitude, result.volume_change)
                @test abs(result.error) <= 0.05
                @test abs(result.volume_change) <= 1e-6
            end
        end
    end
end

# 파도 수조: 파도 구역 1파장, 시험 구간 2파장, 흡수 구역 1파장. 마지막 네 주기의 수면을 첫 조화 함수에 맞춰
# 자리마다 진폭과 위상을 잰다. 반사율은 진폭의 (최대 − 최소)/(최대 + 최소)다.
function wave_tank(period, cells)
    height = 0.04
    depth = 0.5
    wave = StokesWave(height=height, period=period, still_level=depth, bottom=0.0)
    zone = wave_length(wave)
    h = depth / cells
    grid = StaggeredGrid((0.0, 0.0, 0.0), h, (32 * ceil(Int, 4 * zone / h / 32), 4, 8 * ceil(Int, 1.32 * cells / 8)))
    slip = SlipBC()
    boundaries = DomainBoundaries((WaveBC(wave), slip, slip), (AbsorbingBC(depth, zone, period), slip, OpenBC()))
    simulation = FreeSurfaceSimulation(grid, boundaries, liquid_below_level(3, depth); fluids=WATER_AIR)
    start = liquid_volume(simulation)
    stations = grid.dims[1]
    products = zeros(3, 3)
    moments = zeros(stations, 3)
    while simulation.time < 14 * period
        step!(simulation; dt=min(stable_time_step(simulation), period / 40))
        if simulation.time < 10 * period
            continue
        end
        angle = 2 * pi * simulation.time / period
        basis = [1.0, cos(angle), sin(angle)]
        products .+= simulation.last_dt .* basis .* basis'
        for i in 1:stations
            level = sum(@view simulation.fraction[i + 1, 3, 2:end - 1]) * h - depth
            moments[i, :] .+= simulation.last_dt * level .* basis
        end
    end
    harmonics = moments / products
    test_section = [i for i in 1:stations if zone < (i - 0.5) * h < 3 * zone]
    amplitudes = [hypot(harmonics[i, 2], harmonics[i, 3]) for i in test_section]
    phases = [atan(harmonics[i, 3], harmonics[i, 2]) for i in test_section]
    for n in 2:length(phases)
        phases[n] -= 2 * pi * round((phases[n] - phases[n - 1]) / (2 * pi))
    end
    slope = ([ones(length(phases)) (test_section .* h)] \ phases)[2]
    balance = liquid_volume(simulation) - start - simulation.entered_volume + simulation.left_volume
    return (steps=simulation.steps, height=2 * sum(amplitudes) / length(amplitudes) / height, length=2 * pi / abs(slope) / zone,
            reflection=(maximum(amplitudes) - minimum(amplitudes)) / (maximum(amplitudes) + minimum(amplitudes)), balance=balance / start)
end

function check_waves()
    @testset "규칙파와 흡수 경계" begin
        for (period, cells) in ((1.2, 16), (1.2, 32), (2.0, 16))
            result = wave_tank(period, cells)
            @printf("FREE_SURFACE waves period=%.1f cells=%d steps=%d height=%.4f length=%.4f reflection=%.4f balance=%.1e\n",
                    period, cells, result.steps, result.height, result.length, result.reflection, result.balance)
            @test abs(result.height - 1) <= 0.05
            @test abs(result.length - 1) <= 0.05
            @test result.reflection <= 0.10
            @test abs(result.balance) <= 1e-6
        end
    end
end

function write_free_surface_table(recorder)
    path = get(ENV, "NURI_FREE_SURFACE_HISTORY", "")
    if !isempty(path)
        NuriFlow3D.write_free_surface_history(path, recorder)
    end
    return nothing
end

function main(selected)
    @testset "108. 자유 수면 댐 붕괴 (OpenFOAM 비교)" begin
        if isempty(selected) || "column" in selected
            check_column()
        end
        if isempty(selected) || "obstacle" in selected
            check_obstacle()
        end
        if isempty(selected) || "weir" in selected
            check_weir()
        end
        if isempty(selected) || "heave" in selected
            check_heave()
        end
        if isempty(selected) || "capillary" in selected
            check_capillary()
        end
        if isempty(selected) || "waves" in selected
            check_waves()
        end
    end
end

main(ARGS)

end
