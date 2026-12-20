function summary_lines(result::PlaneHeatResult)
    ranges = plane_temperature_range(result)
    lines = String["재료 절점 최종 온도 범위 $(ranges.material) K", "두께 방향 최대 온도 차 $(result.z_variation_K) K"]
    if ranges.excluded > 0
        push!(lines,"전체 배경 격자 계수 범위 $(ranges.background) K (재료 밖 절점 $(ranges.excluded)개 포함)")
    end
    if ranges.trace_error !== nothing
        push!(lines,"지정 온도와 경계 적분점 온도의 최대 절대 차 $(ranges.trace_error) K")
    end
    if result.solution isa Heat.TransientHeatResult
        push!(lines,"종료 시각 $(last(result.solution.times_s)) s")
    end
    for (name,temperature) in result.probes
        push!(lines,"$(name) $(temperature) K")
    end
    return lines
end

function summary_lines(result::PlaneSolidResult)
    lines = String["최대 절점 변위 $(result.max_displacement_m) m","상대 잔차 $(result.relative_residual)",
                   "면 내 외력 $(result.external_N) N","면 내 지지 반력 $(result.reaction_N) N"]
    for (name,state) in result.probes
        push!(lines,"$(name) 변위 $(state.displacement_m) m, von Mises 응력 $(state.von_mises_Pa) Pa")
    end
    return lines
end

function summary_lines(result::PlaneFlowResult)
    lines = String["격자 $(result.native.simulation.grid.dims), $(result.native.simulation.steps)단계, $(result.native.simulation.time) s",
        "층 사이 최대 속도 차 $(result.layer_difference_m_s) m/s", "면 밖 최대 속도 $(result.span_velocity_m_s) m/s"]
    if any(decision -> decision.name == "time.mode" && decision.value == "steady", result.decisions.decisions)
        status = result.native.run_status
        if isfinite(status.residual)
            push!(lines,"정상 상태 도달 $(status.steady), 잔차 $(status.residual)")
        else
            push!(lines,"정상 상태 판정 전에 해석이 끝났습니다.")
        end
    end
    for (name,value) in result.report
        if !isfinite(value) && name in ("frequency_y_hz","strouhal_y")
            push!(lines,"$(name) 진동 주기가 충분하지 않아 산출하지 못했습니다.")
        else
            push!(lines,"$(name) = $(value)")
        end
    end
    return lines
end

function planar_summary(result)
    return join(summary_lines(result),"\n") * "\n" * NuriCore.decision_report(result.decisions)
end

function __init__()
    NuriCore.register_solver!("heat2d_steady", case -> solve_heat_plane(case.params);summary=planar_summary)
    NuriCore.register_solver!("heat2d_transient", case -> solve_heat_plane(case.params;transient=true);summary=planar_summary)
    NuriCore.register_solver!("solid2d_static", case -> solve_solid_plane(case.params);summary=planar_summary)
    NuriCore.register_solver!("flow2d", case -> solve_flow_plane(case.params);summary=planar_summary)
end

# 자동 해석의 입력 형상은 TOML과 함께 이동한다. 작업 디렉터리의 동명 파일을 대신 읽지 않는다.
# 직접 만든 Case와 기존 일반 해석의 상대 경로 규칙은 유지한다.
function load_field_case(path)
    model = NuriCore.load_case(path)
    if haskey(model.params, "auto3d")
        thermal = get(model.params,"thermal",nothing)
        if thermal isa AbstractDict
            for key in ("field","plan","case_file")
                if haskey(thermal,key)
                    file = thermal[key]
                    if !(file isa String) || isempty(strip(file))
                        invalid("thermal.$key 파일 경로가 필요합니다")
                    end
                    thermal[key] = normpath(joinpath(dirname(abspath(path)),file))
                end
            end
        end
        transport = get(model.params,"transport",nothing)
        if transport isa AbstractDict
            for key in ("field","flow_case")
                if haskey(transport,key)
                    file = transport[key]
                    if !(file isa String) || isempty(strip(file))
                        invalid("transport.$key 파일 경로가 필요합니다")
                    end
                    transport[key] = normpath(joinpath(dirname(abspath(path)),file))
                end
            end
        end
        geometry = get(model.params, "geometry", nothing)
        if geometry isa AbstractDict && haskey(geometry, "stl")
            file = geometry["stl"]
            if !(file isa AbstractString) || isempty(strip(file))
                invalid("STL 파일 경로를 지정하세요")
            end
            geometry["stl"] = normpath(joinpath(dirname(abspath(path)), file))
        end
    end
    return model
end

"""
    solve_file(path)

Nuri 케이스를 읽어 등록된 평면 또는 3D 솔버에서 실행한다. 결과 객체의 SI 단위는 각 솔버와 같다.
"""
function solve_file(path)
    model = load_field_case(path)
    return haskey(model.params,"auto3d") ? solve_auto3d(model).result : NuriCore.run_case(model)
end
