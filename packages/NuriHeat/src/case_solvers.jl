# 열전도 케이스의 입력과 솔버 등록을 연결한다.
# 입출력은 각 함수에 명시한 SI 단위를 사용한다.

import NuriCore
import NuriSystem

struct ConstantField{Value}
    value::Value
end

function (field::ConstantField)(x_m)
    return field.value
end

function steady_from_case(case::NuriCore.Case)
    params = case.params
    grid = UniformGrid1D(params["grid"]["L"], params["grid"]["N"])
    q_W_m3 = params["source"]["q"]
    boundary = params["boundary"]
    return SteadyHeat1D(grid, params["material"]["k"], ConstantField(q_W_m3),
                        boundary["T_left"], boundary["T_right"])
end

function run_heat_case(case::NuriCore.Case)
    return solve(steady_from_case(case))
end

function run_transient_case(case::NuriCore.Case)
    params = case.params
    time = params["time"]
    scheme = time["scheme"]
    integrator = heat_integrator_from_scheme(scheme)
    initial_K = params["initial"]["T"]
    problem = TransientHeat1D(steady_from_case(case), params["material"]["rho_c"],
                              ConstantField(initial_K), time["t_end"], time["n_steps"])
    return solve(problem, integrator)
end

function heat_integrator_from_scheme(scheme)
    if scheme == "explicit_euler"
        return ExplicitEuler()
    elseif scheme == "implicit_euler"
        return ImplicitEuler()
    elseif scheme == "crank_nicolson"
        return CrankNicolson()
    else
        throw(ArgumentError("unknown scheme $(repr(scheme)); available schemes: explicit_euler, implicit_euler, crank_nicolson"))
    end
end

function heat_summary(result)
    return "Cells: $(length(result))\nMinimum temperature [K]: $(minimum(result))\nMaximum temperature [K]: $(maximum(result))"
end

function __init__()
    NuriCore.register_solver!("heat1d_steady", run_heat_case; summary=heat_summary)
    NuriCore.register_solver!("heat1d_transient", run_transient_case; summary=heat_summary)
    NuriSystem.register_block_type!("heat_rod", heat_rod_from_params)
end
