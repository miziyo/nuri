# 복사실의 같은 벽에 서로 다른 기준을 동시에 적용할 수 있는지 판정한다.
# 기준과 10% 허용 범위는 long_openfoam_radiation.jl의 compare에서 가져왔다.
module RadiationRoomLimits

using NuriFlow3D
using Printf
include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: read_cells, solve_tutorial

const SOURCES = ("radiation_room_same", "radiation_room_settled", "radiation_room")
const WALL_NAMES = ("box", "floor", "ceiling", "insulated")

"""
    common_interval(values_W) -> NamedTuple

같은 부호의 기준 복사량 Q [W]에 대해 |q/Q − 1| ≤ 0.10을 동시에 만족하는 |q| 구간을 구한다.
기준표의 0.01 W와 10% 경계를 정확히 나타내도록 0.001 W 단위의 정수로 비교한다.
"""
function common_interval(values_W)
    if isempty(values_W)
        throw(ArgumentError("기준 복사량이 하나 이상 필요합니다"))
    end
    reference = first(values_W)
    hundredths = Int[]
    for value_W in values_W
        if !isfinite(value_W) || value_W == 0 || sign(value_W) != sign(reference)
            throw(ArgumentError("기준 복사량이 유한하고 모두 같은 부호여야 합니다"))
        end
        centi_W = round(Int, 100 * abs(value_W))
        if centi_W / 100 != abs(value_W)
            throw(ArgumentError("이 검사는 0.01 W 단위의 복사실 기준표에만 적용할 수 있습니다"))
        end
        push!(hundredths, centi_W)
    end
    lower_mW = 9 .* hundredths
    upper_mW = 11 .* hundredths
    # 임의의 점을 포함하는 구간 수의 최댓값은 어느 구간의 왼쪽 경계에서도 얻어진다.
    best = 0
    for left in lower_mW
        active = count(i -> lower_mW[i] <= left <= upper_mW[i], eachindex(lower_mW))
        best = max(best, active)
    end
    lower_W = maximum(lower_mW) / 1000
    upper_W = minimum(upper_mW) / 1000
    gap_W = max(maximum(lower_mW) - minimum(upper_mW), 0) / 1000
    return (; lower_W, upper_W, gap_W, unavoidable=length(values_W) - best)
end

"""
    examine(io=stdout; solve_room=false)

네 벽의 기준 구간을 비교한다. `solve_room=true`이면 동일 해 하나의 벽별 복사량과
오차 |q/Q − 1|, 유체의 총 열수지 차이 [W]를 출력한다. 기존 합격 시험은 별도로 실행한다.
"""
function examine(io=stdout; solve_room=false)
    tables = [read_cells(name * "_walls") for name in SOURCES]
    for table in tables
        if length(table) != length(WALL_NAMES) || any(i -> table[i].wall != i, eachindex(table))
            throw(ArgumentError("기준표의 벽 순서가 다릅니다"))
        end
    end
    bounds = [common_interval([table[i].radiation_W for table in tables]) for i in eachindex(WALL_NAMES)]
    println(io, "벽 | 가장 높은 하한 [W] | 가장 낮은 상한 [W] | 간격 [W] | 동시 충족 불가 수")
    for (name, bound) in zip(WALL_NAMES, bounds)
        @printf(io, "%s %.3f %.3f %.3f %d\n", name, bound.lower_W, bound.upper_W, bound.gap_W, bound.unavoidable)
    end
    println(io, "합계 ", sum(bound -> bound.unavoidable, bounds))
    if solve_room
        result = solve_tutorial("hot_radiation_room")
        simulation = result.simulation
        heat = simulation.heat
        solution = NuriFlow3D.buoyant_solution(simulation)
        report = Dict(result.report)
        @printf(io, "축열 %.8f m³, 복사 %.8f m³, 열수지 %.8f W, %d단계\n",
            sum(heat.volumes), sum(heat.radiation.volumes), report["heat_balance_W"], result.run_status.steps)
        for (source, table) in zip(SOURCES, tables)
            for (i, wall) in enumerate(WALL_NAMES)
                found_W = solution.wall_radiation_W[i]
                reference_W = table[i].radiation_W
                error = abs(found_W / reference_W - 1)
                @printf(io, "%s %s %.8f W %.2f W %.6f %%\n", source, wall, found_W, reference_W, 100 * error)
            end
        end
    end
    return bounds
end

if abspath(PROGRAM_FILE) == @__FILE__
    if !isempty(ARGS) && ARGS != ["room"]
        throw(ArgumentError("방을 다시 풀 때에만 room을 지정합니다"))
    end
    examine(; solve_room=!isempty(ARGS))
end

end
