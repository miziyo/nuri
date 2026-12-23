# 충돌 해석의 시간 기록과 결과, 그리고 결과를 믿어도 되는지 보는 검사다.

"""
    CrashHistory

시간에 따른 기록이다. 에너지 합은 E(t) = E_i + E_k + E_c − W이고, 정확한 해에서는 바뀌지 않는다.

- `time_s`: 시각.
- `internal_energy_J`, `kinetic_energy_J` (회전 포함), `contact_energy_J`, `external_work_J`: E_i, E_k, E_c, W.
- `hourglass_energy_J`: 요소의 가짜 변형 모드가 쓴 에너지.
- `wall_impulse_N_s`: 벽이 받은 충격량 J(t). 벽 힘은 F = dJ/dt다.
- `mass_displacement_m`, `mass_velocity_m_s`: 뒤에 단 질량이 벽 쪽으로 간 거리와 속도 (벽 쪽이 양수).
  단 질량이 없으면 벽에서 가장 먼 절점의 거리와, 부품 전체의 평균 속도다.
- `part_energy_J`, `part_shortening_m`: 부품마다의 내부 에너지와, 충돌 방향으로 짧아진 길이 (행은 시각, 열은 부품).
- `weld_tension_N`, `weld_shear_N`: 용접점마다 두 판을 떼는 힘 (누르면 음수)과 미끄러뜨리는 힘의 크기 (열은 용접점). 떨어진 뒤에는 0이다.
- `weld_is_intact`: 용접점이 붙어 있는지.
"""
struct CrashHistory
    time_s::Vector{Float64}
    internal_energy_J::Vector{Float64}
    kinetic_energy_J::Vector{Float64}
    contact_energy_J::Vector{Float64}
    external_work_J::Vector{Float64}
    hourglass_energy_J::Vector{Float64}
    wall_impulse_N_s::Vector{Float64}
    mass_displacement_m::Vector{Float64}
    mass_velocity_m_s::Vector{Float64}
    part_energy_J::Matrix{Float64}
    part_shortening_m::Matrix{Float64}
    weld_tension_N::Matrix{Float64}
    weld_shear_N::Matrix{Float64}
    weld_is_intact::Matrix{Bool}
end

total_energy(history::CrashHistory) =
    history.internal_energy_J + history.kinetic_energy_J + history.contact_energy_J - history.external_work_J

# 이어 푼 구간들의 기록을 하나로 잇는다. 앞 구간의 마지막 시각과 겹치는 기록은 뺀다.
function join_histories(histories::Vector{CrashHistory})
    kept = [trues(length(history.time_s)) for history in histories]
    for position in 2:length(histories)
        kept[position] = histories[position].time_s .> histories[position - 1].time_s[end]
    end
    columns = [reduce(vcat, [selectdim(getfield(history, name), 1, rows) for (history, rows) in zip(histories, kept)])
               for name in fieldnames(CrashHistory)]
    return CrashHistory(columns...)
end

"""
    energy_drift(history) -> 무차원

전체 에너지의 가장 큰 상대 변화 max |E(t) − E(0)| / E(0)다.
"""
function energy_drift(history::CrashHistory)
    energy = total_energy(history)
    return maximum(abs, energy .- energy[1]) / energy[1]
end

"""
    CrashResult

한 번 푼 충돌 문제의 결과다. 평균 힘은 P_m = (E_k(0) − E_k(t_m)) / δ이고, δ는 시각 t_m의 가장 큰 찌그러짐이다.
벽이 없으면 δ는 가장 많이 짧아진 부품의 길이 변화이고, 평균 힘은 `nothing`이다.

- `problem`, `history`, `decisions`: 문제, 시간 기록, 자동 설정 기록.
- `crush_m`, `crush_time_s`, `mean_force_N`: δ, t_m, P_m.
- `solver_text`: 솔버 이름과 판.
- `added_mass_fraction`: 솔버가 시간 간격을 키우려고 더한 질량의 비율.
- `run_time_s`: 솔버 실행 시간.
- `frame_files`: 저장한 VTK 장면 (폴더를 정했을 때만).
- `warnings`: `crash_warnings`가 찾은 문제.
"""
struct CrashResult
    problem::WallImpact
    history::CrashHistory
    decisions::NuriCore.DecisionLog
    crush_m::Float64
    crush_time_s::Float64
    mean_force_N::Union{Nothing, Float64}
    solver_text::String
    added_mass_fraction::Float64
    run_time_s::Float64
    frame_files::Vector{String}
    warnings::Vector{String}
end

function CrashResult(problem::WallImpact, history::CrashHistory; decisions=NuriCore.DecisionLog(), solver_text="",
                     added_mass_fraction=0.0, run_time_s=0.0, frame_files=String[])
    if problem.has_wall
        crush_m, position = findmax(history.mass_displacement_m)
    else
        crush_m, place = findmax(history.part_shortening_m)
        position = place[1]
    end
    if crush_m <= 0
        throw(ErrorException("the parts never hit anything: no crush in the result history"))
    end
    mean_force_N = problem.has_wall ? (history.kinetic_energy_J[1] - history.kinetic_energy_J[position]) / crush_m : nothing
    warnings = crash_warnings(problem, history; added_mass_fraction=added_mass_fraction)
    return CrashResult(problem, history, decisions, crush_m, history.time_s[position], mean_force_N,
                       solver_text, added_mass_fraction, run_time_s, frame_files, warnings)
end

# 충돌 방향 속도가 처음의 이 비율보다 작으면 멈춘 것으로 본다.
const STOPPED_SPEED_FRACTION = 0.02

percent_text(fraction) = string(round(100 * fraction; sigdigits=2), "%")

"""
    crash_warnings(problem, history; added_mass_fraction=0) -> Vector{String}

결과를 믿기 어렵게 만드는 문제를 찾는다. 한계는 충돌 해석에서 흔히 쓰는 어림값이다.

- 전체 에너지 변화 |E − E₀| / E₀ > 1 %.
- 가짜 변형 모드 에너지 > 내부 에너지의 5 %, 접촉 에너지의 크기 > 내부 에너지의 5 %.
- 더한 질량 > 2 %.
벽이 있을 때만:
- 해석을 끝낼 때 질량이 아직 벽 쪽으로 간다 (속도 > 처음의 2 %).
- 찌그러짐 > 충돌 방향 길이의 70 % (더 접힐 곳이 없어 힘이 갑자기 커진다).
"""
function crash_warnings(problem::WallImpact, history::CrashHistory; added_mass_fraction::Real=0.0)
    warnings = String[]
    drift = energy_drift(history)
    if drift > 0.01
        push!(warnings, "전체 에너지가 $(percent_text(drift)) 바뀌었다 (한계 1%)")
    end
    internal_J = maximum(history.internal_energy_J)
    hourglass = maximum(abs, history.hourglass_energy_J) / internal_J
    if hourglass > 0.05
        push!(warnings, "가짜 변형 모드의 에너지가 내부 에너지의 $(percent_text(hourglass))다 (한계 5%). 요소를 줄인다")
    end
    contact = maximum(abs, history.contact_energy_J) / internal_J
    if contact > 0.05
        push!(warnings, "접촉 에너지가 내부 에너지의 $(percent_text(contact))다 (한계 5%). 판이 서로 파고들었을 수 있다")
    end
    if added_mass_fraction > 0.02
        push!(warnings, "솔버가 질량을 $(percent_text(added_mass_fraction)) 더했다 (한계 2%)")
    end
    if !problem.has_wall
        return warnings
    end
    final_speed_m_s = history.mass_velocity_m_s[end]
    if final_speed_m_s > STOPPED_SPEED_FRACTION * impact_speed(problem)
        push!(warnings, "해석이 끝날 때 아직 $(round(final_speed_m_s; sigdigits=3)) m/s로 찌그러지고 있다. end_time을 늘린다")
    end
    crush_fraction = maximum(history.mass_displacement_m) / problem.length_m
    if crush_fraction > 0.7
        push!(warnings, "부품이 충돌 방향 길이의 $(percent_text(crush_fraction))만큼 찌그러졌다 (한계 70%). 더 접힐 곳이 거의 없다")
    end
    return warnings
end
