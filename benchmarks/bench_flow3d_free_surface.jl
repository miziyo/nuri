# 108. 자유 수면 (빠른 검사): 닫힌 수조 안 작은 출렁임 (정상파)의 주기를 선형 파동 이론과 비교한다.
# 긴 벤치마크 (댐 붕괴, OpenFOAM 비교)는 long_flow3d_free_surface.jl에 있다.
module FreeSurfaceFastBenchmark

using NuriFlow3D
using Printf
using Test

# 두 유체 정상파 (Lamb, Hydrodynamics §231; 표면 장력 없음). 물 깊이 d, 공기 높이 d', k = π/L:
#   ω² = g k (ρ_l − ρ_g) / (ρ_l coth(k d) + ρ_g coth(k d'))
# 처음 수면 z = d + a cos(k x), 진폭 a = 0.01 m (k a = 0.03, 비선형 주기 변화 (ka)²/8 정도는 1e-4), 정지 상태.
function standing_wave(cells, depth)
    amplitude = 0.01
    height = 1.0
    h = 1.0 / cells
    k = Float64(pi)
    fluids = FluidPair(1000.0, 1.2, 1.0e-3, 1.8e-5)
    slip = SlipBC()
    boundaries = DomainBoundaries((slip, slip, slip), (slip, slip, slip))
    grid = StaggeredGrid((0.0, 0.0, 0.0), h, (cells, 4, cells))
    function water(center, size)
        # 칸 폭 안의 평균 수면 높이
        mean_cosine = (sin(k * (center[1] + size / 2)) - sin(k * (center[1] - size / 2))) / (k * size)
        return (depth + amplitude * mean_cosine - (center[3] - size / 2)) / size
    end
    simulation = FreeSurfaceSimulation(grid, boundaries, water; fluids=fluids)
    volume = liquid_volume(simulation)
    omega = sqrt(9.81 * k * (1000.0 - 1.2) / (1000.0 / tanh(k * depth) + 1.2 / tanh(k * (height - depth))))
    period = 2 * pi / omega
    times = Float64[]
    modes = Float64[]
    # 수면의 cos(k x) 성분: (2/L) ∫∫ f cos(k x) dx dz
    while simulation.time < 3.1 * period
        step!(simulation)
        mode = 0.0
        for cell in interior_cells(grid)
            mode += 2 * cos(k * cell_center(grid, cell)[1]) * simulation.fraction[cell] * h^2 / 4
        end
        push!(times, simulation.time)
        push!(modes, mode)
    end
    crossings = Float64[]
    for n in 1:length(times) - 1
        if modes[n] * modes[n + 1] < 0
            push!(crossings, times[n] + (times[n + 1] - times[n]) * modes[n] / (modes[n] - modes[n + 1]))
        end
    end
    measured = 2 * (crossings[end] - crossings[1]) / (length(crossings) - 1)
    last_amplitude = maximum(abs, modes[times .> 2.4 * period]) / amplitude
    return (period_error=measured / period - 1, amplitude=last_amplitude, volume_change=liquid_volume(simulation) / volume - 1)
end

@testset "108. 자유 수면 정상파 주기" begin
    for depth in (0.5, 0.33)
        errors = Float64[]
        for cells in (16, 32, 64)
            result = standing_wave(cells, depth)
            @printf("FREE_SURFACE wave depth=%.2f h=1/%d period_error=%.3e amplitude_ratio=%.3f volume_change=%.1e\n",
                    depth, cells, result.period_error, result.amplitude, result.volume_change)
            push!(errors, abs(result.period_error))
            @test abs(result.volume_change) <= 1e-7
            # 세 주기 뒤 진폭: 물의 점성 감쇠는 1% 이하다. 수치 감쇠·증폭 5% 안.
            @test abs(result.amplitude - 1) <= 0.05
        end
        @test errors[3] < errors[1]
        # 가장 가는 격자: 주기 오차 1% 안
        @test errors[3] <= 0.01
    end
end

end
