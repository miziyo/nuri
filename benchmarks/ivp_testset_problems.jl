# 강성 초기값 문제와 기준해를 정확도 검사와 시간 측정에서 공유한다.

using NuriODE
using Printf: @sprintf

# 출처는 Mazzia와 Magherini의 Test Set for IVP Solvers release 2.4다.
# VDPOL, ROBER, HIRES의 방정식은 각각 src/problems/vdpol.f, rober.f, hires.f를 따른다.
# 기준해 solut는 RADAU로 상대·절대 허용 오차 1.1×10⁻¹⁸에서 계산한 값이다.

function vdpol_rhs!(dx, x, t)
    dx[1] = x[2]
    dx[2] = ((1 - x[1]^2) * x[2] - x[1]) / 1e-6
    return nothing
end

function rober_rhs!(dx, x, t)
    transfer = 1e4 * x[2] * x[3]
    dx[1] = -0.04 * x[1] + transfer
    dx[3] = 3e7 * x[2]^2
    dx[2] = 0.04 * x[1] - transfer - dx[3]
    return nothing
end

function hires_rhs!(dx, x, t)
    dx[1] = -1.71 * x[1] + 0.43 * x[2] + 8.32 * x[3] + 0.0007
    dx[2] = 1.71 * x[1] - 8.75 * x[2]
    dx[3] = -10.03 * x[3] + 0.43 * x[4] + 0.035 * x[5]
    dx[4] = 8.32 * x[2] + 1.71 * x[3] - 1.12 * x[4]
    dx[5] = -1.745 * x[5] + 0.43 * (x[6] + x[7])
    dx[6] = -280 * x[6] * x[8] + 0.69 * x[4] + 1.71 * x[5] - 0.43 * x[6] + 0.69 * x[7]
    dx[7] = 280 * x[6] * x[8] - 1.81 * x[7]
    dx[8] = -dx[7]
    return nothing
end

function ivp_testset_problems()
    vdpol = (name="vdpol", problem=ODEProblem(vdpol_rhs!, [2.0, 0.0], (0.0, 2.0)),
        exact=[0.1706167732170483e+01, -0.8928097010247975e+00],
        exponent_offset=4, grid=0:24, atol_factor=1.0)
    rober = (name="rober", problem=ODEProblem(rober_rhs!, [1.0, 0.0, 0.0], (0.0, 1e11)),
        exact=[0.2083340149701255e-07, 0.8333360770334713e-13, 0.9999999791665050e+00],
        exponent_offset=4, grid=0:24, atol_factor=1e-4)
    hires = (name="hires",
        problem=ODEProblem(hires_rhs!, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0057], (0.0, 321.8122)),
        exact=[0.7371312573325668e-3, 0.1442485726316185e-3, 0.5888729740967575e-4,
            0.1175651343283149e-2, 0.2386356198831331e-2, 0.6238968252742796e-2,
            0.2849998395185769e-2, 0.2850001604814231e-2],
        exponent_offset=5, grid=0:20, atol_factor=1.0)
    return (vdpol, rober, hires)
end

function ivp_tolerances(entry, grid_index)
    rtol = 10.0^(-(entry.exponent_offset + grid_index / 4))
    return rtol, entry.atol_factor * rtol
end

function ivp_accuracy(solution, exact, rtol, atol)
    # Test Set의 prologue와 같은 최종 시각의 정확도 지표다.
    relative_error = 0.0
    mixed_error = 0.0
    for i in eachindex(exact)
        absolute_error = abs(solution.x[i, end] - exact[i])
        relative_error = max(relative_error, absolute_error / abs(exact[i]))
        mixed_error = max(mixed_error, absolute_error / (atol / rtol + abs(exact[i])))
    end
    return -log10(relative_error), -log10(mixed_error)
end

# MATLAB CSV의 허용 오차 열은 소수점 아래 여섯 자리로 기록되어 있다.
ivp_tolerance_key(rtol) = @sprintf("%.6e", rtol)

function ode15s_ndf_accuracy()
    path = joinpath(@__DIR__, "data", "ode15s_ivp_testset.csv")
    references = Dict{Tuple{String, String}, Float64}()
    open(path) do file
        readline(file)
        for line in eachline(file)
            columns = split(line, ',')
            if columns[2] == "ndf"
                references[(columns[1], columns[3])] = parse(Float64, columns[5])
            end
        end
    end
    return references
end
