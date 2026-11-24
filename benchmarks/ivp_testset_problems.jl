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

# BEAM은 src/problems/beam.f의 feval과 report/beam.pdf를 따른다.
# 각도는 rad, 각속도는 rad/s다. RHS 호출 사이에 삼중 대각 계의 작업 배열을 재사용한다.
struct BeamRHS
    sine::Vector{Float64}
    cosine::Vector{Float64}
    bending::Vector{Float64}
    constraint::Vector{Float64}
    diagonal::Vector{Float64}
    off_diagonal::Vector{Float64}
end

function (rhs!::BeamRHS)(dx, x, t)
    sine = rhs!.sine
    cosine = rhs!.cosine
    bending = rhs!.bending
    constraint = rhs!.constraint
    diagonal = rhs!.diagonal
    off_diagonal = rhs!.off_diagonal
    N = length(bending)
    grid_squared = N * N
    grid_fourth = grid_squared * grid_squared

    # 이웃한 보 요소의 상대 각도로 삼중 대각 계의 계수를 구한다.
    @inbounds for i in 2:N
        angle_difference = x[i] - x[i - 1]
        sine[i] = sin(angle_difference)
        cosine[i] = cos(angle_difference)
    end

    # 끝점 조건을 반영한 각도의 2차 차분에 외력 항을 더한다.
    @inbounds begin
        bending[1] = (-3 * x[1] + x[2]) * grid_fourth
        for i in 2:(N - 1)
            bending[i] = (x[i - 1] - 2 * x[i] + x[i + 1]) * grid_fourth
        end
        bending[N] = (x[N - 1] - x[N]) * grid_fourth
        if t <= 3.14159265358979324
            sine_time = sin(t)
            force = 1.5 * sine_time * sine_time
            force_x = -force
            force_y = force
            for i in 1:N
                bending[i] += grid_squared * (force_y * cos(x[i]) - force_x * sin(x[i]))
            end
        end
    end

    # 굽힘 항과 각속도 제곱으로 구속력 방정식의 우변을 만든다.
    @inbounds begin
        constraint[1] = sine[2] * bending[2]
        for i in 2:(N - 1)
            constraint[i] = -sine[i] * bending[i - 1] + sine[i + 1] * bending[i + 1]
        end
        constraint[N] = -sine[N] * bending[N - 1]
        for i in 1:N
            constraint[i] += x[N + i] * x[N + i]
        end

        diagonal[1] = 1
        for i in 2:N
            diagonal[i] = 2
            off_diagonal[i - 1] = -cosine[i]
        end
        diagonal[N] = 3

        # feval과 같은 순서로 마지막 행에서 첫 행까지 소거하고, 첫 행부터 대입한다.
        for i in (N - 1):-1:1
            multiplier = off_diagonal[i] / diagonal[i + 1]
            constraint[i] -= constraint[i + 1] * multiplier
            diagonal[i] -= off_diagonal[i] * multiplier
        end
        constraint[1] /= diagonal[1]
        for i in 2:N
            constraint[i] = (constraint[i] - off_diagonal[i - 1] * constraint[i - 1]) / diagonal[i]
        end

        # 앞의 N개 도함수는 각속도다. 뒤의 N개는 구속력을 반영한 각가속도다.
        for i in 1:N
            dx[i] = x[N + i]
        end
        dx[N + 1] = bending[1] - cosine[2] * bending[2] + sine[2] * constraint[2]
        for i in 2:(N - 1)
            dx[N + i] = 2 * bending[i] - cosine[i] * bending[i - 1] -
                cosine[i + 1] * bending[i + 1] - sine[i] * constraint[i - 1] +
                sine[i + 1] * constraint[i + 1]
        end
        dx[2 * N] = 3 * bending[N] - cosine[N] * bending[N - 1] - sine[N] * constraint[N - 1]
    end
    return nothing
end

function beam_benchmark()
    N = 40
    rhs! = BeamRHS(zeros(N), zeros(N), zeros(N), zeros(N), zeros(N), zeros(N - 1))
    problem = ODEProblem(rhs!, zeros(2 * N), (0.0, 5.0))
    # solut의 앞 40개 각도만 비교한다. RADAU의 rtol = atol = h0 = 1.1×10⁻¹⁸이다.
    exact = [
        -0.5792366591285007e-002, -0.1695298550721735e-001, -0.2769103312973094e-001, -0.3800815655879158e-001,
        -0.4790616859743763e-001, -0.5738710435274594e-001, -0.6645327313454617e-001, -0.7510730581979037e-001,
        -0.8335219765414992e-001, -0.9119134654647947e-001, -0.9862858700132091e-001, -0.1056682200378002e+000,
        -0.1123150395409595e+000, -0.1185743552727245e+000, -0.1244520128755561e+000, -0.1299544113264161e+000,
        -0.1350885180610398e+000, -0.1398618819194422e+000, -0.1442826441015242e+000, -0.1483595472463012e+000,
        -0.1521019429001447e+000, -0.1555197978061129e+000, -0.1586236993420229e+000, -0.1614248603702127e+000,
        -0.1639351238193223e+000, -0.1661669673440852e+000, -0.1681335081778558e+000, -0.1698485080602243e+000,
        -0.1713263782440888e+000, -0.1725821847462537e+000, -0.1736316537975654e+000, -0.1744911773840049e+000,
        -0.1751778187863392e+000, -0.1757093178712902e+000, -0.1761040960228576e+000, -0.1763812607175549e+000,
        -0.1765606097564671e+000, -0.1766626352260565e+000, -0.1767085270807460e+000, -0.1767201761075488e+000,
    ]
    return (name="beam", problem=problem, exact=exact, exponent_offset=4, grid=0:16, atol_factor=1.0)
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
    return (vdpol, rober, hires, beam_benchmark())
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
    return Dict((row.name, row.tolerance) => row.scd for row in read_ivp_matlab_reference())
end

function read_ivp_matlab_reference()
    # BEAM의 CSV에는 problem과 variant 사이에 size 열이 하나 더 있다.
    original = read_ivp_matlab_rows("ode15s_ivp_testset.csv", 0)
    beam = read_ivp_matlab_rows("ode15s_beam.csv", 1)
    return vcat(original, beam)
end

function read_ivp_matlab_rows(filename, offset)
    path = joinpath(@__DIR__, "data", filename)
    return open(path) do file
        readline(file)
        return [(name=String(columns[1]), tolerance=String(columns[3 + offset]),
            scd=parse(Float64, columns[5 + offset]), time_s=parse(Float64, columns[13 + offset]))
            for columns in (split(line, ',') for line in eachline(file))
            if columns[2 + offset] == "ndf"]
    end
end
