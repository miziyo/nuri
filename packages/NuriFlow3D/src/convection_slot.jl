# 대류 계산식을 바꿔 끼우는 자리: [method] convection = "이름".

const CONVECTION_GUIDE = """
바람 위쪽 두 점과 아래쪽 한 점의 값으로 면의 값을 정하는 함수 하나를 정의한다. 같은 함수를 모든 격자 (같은 칸, 옥트리, 내부 유동)와 비교 문제가 쓴다.

solvers/<이름>/solver.jl:
    # 이 방법의 이름과 출처
    using NuriFlow3D
    struct MyScheme <: ConvectionScheme end
    # far_upwind, upwind, downwind: 바람 위쪽부터 같은 간격으로 놓인 세 점의 속도 성분 (m/s)
    @inline NuriFlow3D.upwind_value(::MyScheme, far_upwind, upwind, downwind) = 1.5 * upwind - 0.5 * far_upwind
    MyScheme()   # 마지막 줄은 이 자리에 끼울 값이다

속도의 부호가 바뀌어도 되게 쓴다. 0으로 나누지 않게 한다. 논문이 정한 식만 쓰고, 비교 문제에 맞춘 수를 넣지 않는다."""

"""
    flow3d_methods(params) -> MethodUse

flow3d 케이스에서 바꿔 끼울 수 있는 자리. 자유 수면 유동은 자기 이송 방법을 쓰므로 자리가 없다.
"""
function flow3d_methods(params::AbstractDict)
    if haskey(params, "free_surface")
        return NuriCore.MethodUse("flow3d.free_surface", String[])
    end
    variant = haskey(params, "port") || haskey(params, "wall") ? "flow3d.internal" : "flow3d.external"
    time_table = get(params, "time", nothing)
    scheme = time_table isa AbstractDict ? get(time_table, "scheme", "auto") : "auto"
    chosen = scheme == "auto" ? Dict{String, String}() : Dict("convection" => "time.scheme")
    return NuriCore.MethodUse(variant, ["convection"], chosen)
end

"""
    choose_scheme(automatic, log, params, time_table) -> ConvectionScheme

대류 계산식을 정한다. `[method] convection`이 있으면 그 방법, 없으면 `time.scheme`이나 자동 규칙 `automatic()`이 정한 방법이다.
"""
function choose_scheme(automatic, log::NuriCore.DecisionLog, params::AbstractDict, time_table::AbstractDict)
    wanted = get(get(params, "method", Dict{String, Any}()), "convection", "auto")
    if wanted != "auto"
        push!(log, NuriCore.SettingDecision("method.convection", wanted, :user, "사용자가 고른 대류 계산식"))
        return NuriCore.method_part("convection", wanted)
    end
    name = NuriCore.decide_setting!(automatic, log, time_table, "scheme"; name="time.scheme")
    if name == "quick"
        return QuickScheme()
    elseif name == "central"
        return CentralScheme()
    end
    throw(ArgumentError("unknown scheme $(repr(name)); available: quick, central, auto"))
end

function register_convection_slot!()
    NuriCore.register_method_slot!(NuriCore.MethodSlot("convection", ConvectionScheme,
        "유동의 대류 계산식. 흐름이 실어 나르는 운동량을 칸의 면에서 어떻게 셈할지 정한다", CONVECTION_GUIDE, "quick",
        Dict{String, Any}("quick" => QuickScheme(), "central" => CentralScheme())))
    foreach(NuriCore.register_comparison_problem!, convection_problems())
end
