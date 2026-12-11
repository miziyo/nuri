# 050b 진단 (임시): DOPRI5 기록 보간을 4차 연속 확장에서 5차 Hermite-Birkhoff 보간으로 바꾸면
# 기록 시각에 걸음을 맞춘 것만큼 정확해지는지 본다. 추가 기울기 f(1/3), f(2/3)는 4차 연속 확장의 상태에서 구한다.
include(joinpath(@__DIR__, "..", "reference.jl"))
include(joinpath(@__DIR__, "..", "cmp.jl"))
import NuriODE
const DATA = joinpath(@__DIR__, "..", "..", "..", "benchmarks", "data")
const CALLS = Ref(0)
# p(θ) = Σ c_j θ^j (j = 0..5): p(0) = y0, p(1) = y1, p'(θ_i) = h f_i (θ_i = 0, 1/3, 2/3, 1)
const NODES = (0.0, 1/3, 2/3, 1.0)
const BASIS = let
    A = zeros(6, 6)
    A[1, 1] = 1
    A[2, :] .= 1
    for (r, s) in enumerate(NODES)
        for j in 1:5
            A[2 + r, j + 1] = j * s^(j - 1)
        end
    end
    inv(A)
end
function hermite5(y0, y1, d, θ)
    rhsv = hcat(y0, y1, d...)'   # 6 × n
    c = BASIS * rhsv
    return vec(sum(c[j + 1, :]' .* θ^j for j in 0:5))
end
# 세 걸음 끝 (t, y, f)의 값과 기울기를 맞추는 5차 다항식. 추가 우변 호출이 없다.
function two_step(a, b, c, t)
    h = c[1] - b[1]
    nodes = ((a[1] - b[1]) / h, 0.0, 1.0)
    A = zeros(6, 6)
    for (r, s) in enumerate(nodes)
        for j in 0:5
            A[2r - 1, j + 1] = s^j
            A[2r, j + 1] = j == 0 ? 0.0 : j * s^(j - 1)
        end
    end
    data = hcat(a[2] .- b[2], zeros(length(b[2])), h .* a[3], h .* b[3], c[2] .- b[2], h .* c[3])'
    data = data[[1, 3, 2, 4, 5, 6], :]
    coef = A \ data
    s = (t - b[1]) / h
    return b[2] .+ vec(sum(coef[j + 1, :]' .* s^j for j in 0:5))
end
name = ARGS[1]
ref = load(joinpath(DATA, "planetary_reference_$name.csv"))
model = build_model(name)
for rtol in (1e-8, 1e-9, 1e-10, 1e-11, 1e-12)
    @printf("%s rtol %.0e", name, rtol)
    for mode in (:interp4, :land, :interp5, :two)
        r = Reduced(model); N = length(r.names)
        columns = [r.index[e.node] for e in model.ext]
        x = zeros(N + (model.thermal === nothing ? 0 : 1))
        model.thermal === nothing || (x[N + 1] = model.thermal.T0)
        CALLS[] = 0
        f!(dx, x, t) = (CALLS[] += 1; rhs!(dx, x, t, r))
        problem = ODEProblem(f!, x, (0.0, 4.0))
        method = DormandPrince(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        integ = NuriODE.DormandPrinceIntegrator(problem, method, 0.02)
        out = copy(ref); state = similar(integ.state)
        k = 2
        prev = nothing
        while k <= size(ref, 1)
            t0 = integ.time_s; y0 = copy(integ.state); f0 = copy(integ.k1)
            NuriODE.advance_dopri5_step!(integ, mode == :land ? ref[k, 1] : 4.0)
            t1 = integ.time_s; h = t1 - t0
            d = nothing
            while k <= size(ref, 1) && ref[k, 1] <= t1 + 1e-13
                if mode == :two && prev !== nothing && ref[k, 1] < t1 - 1e-13
                    state .= two_step(prev, (t0, y0, f0), (t1, integ.state, integ.k1), ref[k, 1])
                elseif mode == :interp5 && ref[k, 1] < t1 - 1e-13
                    if d === nothing
                        fs = Vector{Float64}[]
                        for s in (1/3, 2/3)
                            ys = similar(y0); NuriODE.interpolate_state!(ys, integ, t0 + s * h)
                            fv = similar(y0); f!(fv, ys, t0 + s * h); push!(fs, fv)
                        end
                        d = (h .* f0, h .* fs[1], h .* fs[2], h .* integ.k1)
                    end
                    state .= hermite5(y0, integ.state, d, (ref[k, 1] - t0) / h)
                else
                    NuriODE.interpolate_state!(state, integ, ref[k, 1])
                end
                out[k, 2:1 + length(columns)] .= state[columns]
                model.thermal === nothing || (out[k, end] = state[N + 1])
                k += 1
            end
            prev = (t0, y0, f0)
        end
        @printf(" | %s scd %5.2f calls %6d", mode, -log10(rel(ref, out)), CALLS[])
    end
    println()
end
