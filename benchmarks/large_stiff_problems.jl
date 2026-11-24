# MEDAKZO와 2D 열전도의 방정식, 구조, 기준해를 공유한다.

using NuriODE
using SparseArrays: sparse, spdiagm
using Printf: @sprintf

# Test Set for IVP Solvers release 2.4의 src/problems/medakzo.f와
# report/medakzo.pdf를 따른다. 식의 순서는 ode15s_large_problems.m과 같다.
function medakzo_rhs!(dx, x, t)
    N = length(x) ÷ 2
    k = 100.0
    geometry_constant = 4.0
    dzeta = 1 / N
    dzeta_squared = dzeta * dzeta
    coefficient = (dzeta - 1) * (dzeta - 1) / geometry_constant
    alpha = 2 * (dzeta - 1) * coefficient / geometry_constant
    beta = coefficient * coefficient
    phi = t <= 5.0 ? 2.0 : 0.0
    dx[1] = (phi - 2 * x[1] + x[3]) * beta / dzeta_squared +
        alpha * (x[3] - phi) / (2 * dzeta) - k * x[1] * x[2]
    dx[2] = -k * x[1] * x[2]
    for node in 2:(N - 1)
        i = 2 * node - 1
        zeta = node * dzeta
        coefficient = (zeta - 1) * (zeta - 1) / geometry_constant
        alpha = 2 * (zeta - 1) * coefficient / geometry_constant
        beta = coefficient * coefficient
        dx[i] = (x[i - 2] - 2 * x[i] + x[i + 2]) * beta / dzeta_squared +
            alpha * (x[i + 2] - x[i - 2]) / (2 * dzeta) - k * x[i] * x[i + 1]
        dx[i + 1] = -k * x[i + 1] * x[i]
    end
    dx[2 * N - 1] = -k * x[2 * N - 1] * x[2 * N]
    dx[2 * N] = dx[2 * N - 1]
    return nothing
end

function medakzo_benchmark()
    N = 400
    x0 = zeros(N)
    x0[2:2:end] .= 1.0
    pattern = spdiagm(-2 => trues(N - 2), -1 => trues(N - 1), 0 => trues(N),
        1 => trues(N - 1), 2 => trues(N - 2))
    # solut가 제공하는 여덟 개 성분을 문서 규약의 절대 오차로 비교한다.
    indices = [79, 80, 133, 134, 171, 172, 199, 200]
    exact = [0.2339942217046434e-003, -0.1127916494884468e-141,
        0.3576835958481664e-003, 0.5931668289615909e-108,
        0.3085949832350532e-003, 0.6193143746524996e-046,
        0.1173741304462833e-003, 0.6190822732534586e-005]
    problem = ODEProblem(medakzo_rhs!, x0, (0.0, 5.0); jacobian_pattern=pattern)
    return (name="medakzo", size=N, problem=problem, indices=indices, exact=exact,
        grid=0:40, exponent_divisor=8, relative_error=false)
end

function heat2d_pattern(n)
    N = n * n
    rows = Int[]
    columns = Int[]
    for grid_y in 1:n
        for i in 1:n
            column = i + (grid_y - 1) * n
            push!(rows, column)
            push!(columns, column)
            if i < n
                push!(rows, column, column + 1)
                push!(columns, column + 1, column)
            end
            if grid_y < n
                push!(rows, column, column + n)
                push!(columns, column + n, column)
            end
        end
    end
    return sparse(rows, columns, trues(length(rows)), N, N)
end

function heat2d_rhs!(du, u, n, inverse_spacing_squared)
    # 경계의 온도가 0이므로 영역 안의 이웃만 더해 Δ_h u를 계산한다.
    # 단위 정사각형 [m]에서 열확산율은 1 m²/s다.
    for grid_y in 1:n
        for i in 1:n
            index = i + (grid_y - 1) * n
            center = -4 * u[index]
            if i > 1
                center += u[index - 1]
            end
            if i < n
                center += u[index + 1]
            end
            if grid_y > 1
                center += u[index - n]
            end
            if grid_y < n
                center += u[index + n]
            end
            du[index] = center * inverse_spacing_squared
        end
    end
    return nothing
end

function heat2d_benchmark(n; last_grid_index=8)
    spacing_m = 1 / (n + 1)
    inverse_spacing_squared = 1 / spacing_m^2
    t_end_s = 0.1
    x0 = [sin(pi * (i * spacing_m)) * sin(pi * (grid_y * spacing_m)) for i in 1:n, grid_y in 1:n]
    # 5점 차분 라플라시안의 고유값으로 시간에 따른 해를 정확하게 구한다.
    lambda_per_s = (8 / spacing_m^2) * sin(pi * spacing_m / 2)^2
    exact = vec(x0) * exp(-lambda_per_s * t_end_s)
    rhs!(du, u, t) = heat2d_rhs!(du, u, n, inverse_spacing_squared)
    problem = ODEProblem(rhs!, vec(x0), (0.0, t_end_s); jacobian_pattern=heat2d_pattern(n))
    return (name="heat2d", size=n * n, problem=problem, indices=eachindex(exact), exact=exact,
        grid=0:last_grid_index, exponent_divisor=2, relative_error=true)
end

function large_stiff_benchmarks(; heat_last_grid_index=8)
    grids = (10, 20, 30, 50, 70, 100)
    return (medakzo_benchmark(),
        (heat2d_benchmark(n; last_grid_index=heat_last_grid_index) for n in grids)...)
end

function large_bdf_method(method_type, entry, grid_index)
    rtol = 10.0^(-(4 + grid_index / entry.exponent_divisor))
    return method_type(; relative_tolerance=rtol, absolute_tolerance=rtol)
end

function solve_large_benchmark(entry, method)
    solution = solve_ode(entry.problem, method)
    if entry.name == "medakzo"
        # phi의 불연속에서 다시 시작한다. ode15s와 같은 두 시간 구간을 쓴다.
        restart = ODEProblem(entry.problem.rhs!, view(solution.x, :, size(solution.x, 2)),
            (5.0, 20.0); jacobian_pattern=entry.problem.jacobian_pattern)
        second = solve_ode(restart, method)
        first_stats = solution.statistics
        second_stats = second.statistics
        stats = ODEStatistics(first_stats.steps + second_stats.steps,
            first_stats.failed_steps + second_stats.failed_steps,
            first_stats.rhs_evaluations + second_stats.rhs_evaluations,
            first_stats.jacobian_evaluations + second_stats.jacobian_evaluations,
            first_stats.lu_factorizations + second_stats.lu_factorizations,
            first_stats.linear_solves + second_stats.linear_solves)
        return view(second.x, :, size(second.x, 2)), stats
    end
    return view(solution.x, :, size(solution.x, 2)), solution.statistics
end

function large_benchmark_accuracy(entry, state, rtol, atol)
    error = 0.0
    mixed_error = 0.0
    for (i, index) in enumerate(entry.indices)
        exact = entry.exact[i]
        absolute_error = abs(state[index] - exact)
        scaled_error = entry.relative_error ? absolute_error / abs(exact) : absolute_error
        error = max(error, scaled_error)
        mixed_error = max(mixed_error, absolute_error / (atol / rtol + abs(exact)))
    end
    return -log10(error), -log10(mixed_error)
end

# CSV의 허용 오차는 소수점 아래 여섯 자리로 키를 만든다.
large_tolerance_key(rtol) = @sprintf("%.6e", rtol)

function read_large_matlab_reference()
    path = joinpath(@__DIR__, "data", "ode15s_large_problems.csv")
    return open(path) do file
        readline(file)
        return [(name=String(columns[1]), size=parse(Int, columns[2]),
            tolerance=String(columns[4]), scd=parse(Float64, columns[6]),
            time_s=parse(Float64, columns[14])) for columns in (split(line, ',') for line in eachline(file))
            if columns[3] == "ndf"]
    end
end
