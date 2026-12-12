# 051b 시제품 확인: 해석적 Jacobian을 중앙 차분 (간격 1e-6)과 비교한다 (명세 단위 테스트 3, 시험 모드 제외).
# 실행: julia --project=<저장소> jacobian_check.jl <이 폴더의 절대 경로>
include(joinpath(ARGS[1], "nuri_proto.jl"))
using NuriNetwork: LocalView, NetworkPoint
const LOSSES = (:none, :constant, :temperature, :load, :table)
const STOPS = (:smooth, :full_undamped, :full_damped, :impact)
function make(loss, stop)
    BacklashModel(; name="J", g=2.0, s=-1.0, muB=0.01, muF=0.02, loss, eta=0.85, pth=0.5, temps=TLU, etas=ETAS,
        Ti=0.05, Tn=5.0, wthr=0.05, loads=[0.5, 2.0, 5.0], matrix=MATRIX, stop, d=0.5e-3, r=0.05, k=1e5, c=100.0,
        delta=0.05e-3, e=0.6, tau=0.2, thermal=(loss === :temperature || loss === :table) ? LINK : nothing,
        B=Ext(0.01, 0, 0, 1, 3), F=Ext(0.05, 0.2, -0.3, 0.3, 2))
end
function stop_points(c)
    ubv = ub(c); δ = c.m.delta
    if c.m.stop === :smooth
        return [(0, 0.0), (1, ubv + 0.5δ), (-1, -ubv - 0.5δ), (2, ubv + 0.5δ), (-2, -ubv - 0.5δ), (3, ubv + 2δ), (-3, -ubv - 2δ), (4, ubv + 2δ), (-4, -ubv - 2δ)]
    elseif c.m.stop === :full_undamped
        return [(0, 0.0), (1, ubv + 1e-5), (-1, -ubv - 1e-5), (2, ubv + 1e-5), (-2, -ubv - 1e-5)]
    elseif c.m.stop === :full_damped
        return [(0, 0.0), (1, ubv + 1e-5), (-1, -ubv - 1e-5)]
    end
    return [(0, 0.0), (1, ubv), (-1, -ubv)]
end
worst = 0.0
count = 0
for loss in LOSSES, stop in STOPS
    c = BacklashGearP(make(loss, stop))
    nz = 3 + (impact(c) ? 1 : 0)
    view = LocalView([1, 2, 3], impact(c) ? (4:4) : (4:3), has_reservoir(c) ? (1:2) : (1:1), 1:0, 1:0, 1:0)
    gears = quadrant(c) ? [(sw, st) for sw in (1, -1), st in (1, -1)] : [(1, 1)]
    cells = loss === :table ? [(1, 1), (2, 2), (0, 0), (4, 3)] : (loss === :temperature ? [(1, 0), (2, 0), (0, 0), (4, 0)] : [(0, 0)])
    temps_at = Dict(0 => 275.0, 1 => 290.0, 2 => 310.0, 3 => 330.0, 4 => 345.0)
    for (hs, x) in stop_points(c), (sw, st) in gears, (iT, iL) in cells, wscale in (0.5, 3.0)
        mode = compose(hs, gear_encode(c, sw, st, iT, iL))
        wF = sw * wscale * c.m.wthr / 4 * (loss in (:load, :table) ? 1 : 20)
        wB = -0.7
        T = temps_at[iT]
        # 부하 구간 안쪽의 f: t_B = r f가 구간 가운데 (0.5, 2, 5 사이)
        floads = Dict(0 => 0.2, 1 => 1.0, 2 => 3.0, 3 => 7.0)
        f = loss === :table ? floads[iL] / c.m.r : 3.0
        z = [wB, wF, T, f][1:nz]
        xs = has_reservoir(c) ? [x, 0.3] : [x]
        function residual(zz)
            Fv = zeros(nz)
            Jm = zeros(nz, nz)
            evaluate!(Fv, Jm, c, view, NetworkPoint(zz, xs, Float64[], 0.0), mode)
            return Fv, Jm
        end
        F0, J = residual(z)
        for j in 1:nz
            h = 1e-6 * max(1.0, abs(z[j]))
            zp = copy(z); zp[j] += h
            zm = copy(z); zm[j] -= h
            col = (residual(zp)[1] .- residual(zm)[1]) ./ (2h)
            for i in 1:nz
                d = abs(col[i] - J[i, j]) / max(1.0, abs(J[i, j]))
                global worst = max(worst, d)
                global count += 1
                if d > 1e-6
                    println("MISMATCH $loss $stop hs $hs sw $sw st $st cell ($iT,$iL) row $i col $j: analytic $(J[i, j]) fd $(col[i])")
                end
            end
        end
    end
end
println("entries ", count, " worst relative difference ", worst)
