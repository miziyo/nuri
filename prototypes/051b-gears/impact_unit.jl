# 051b 단위 테스트 기대값: 충돌 한 번의 해석해 (명세 "단위 테스트 4, 5").
# 두 관성 (B: J 0.01, ω 2 / F: J 0.05, ω_F0), 원천 없음, 백래시 기어 g 2, opposite, r 0.05, d 0.5 mm, x0 0.2 mm, :impact.
# v = r (ω_B − s g ω_F). 위 벽 (0.25 mm)에 5e-4 s에 닿는다. 원천이 없어 충돌 뒤 속도는 일정하므로 t = 2e-3 s 출력을 해석식과 비교한다.
# 온도: T(t) = T0 + G/C + E⁺ (1 − exp(−(t − t_c)/τ))/C, G = P r s g (1 − κ) ω_F⁻, E⁺ = P (v⁻ + v⁺)/2.
# 실행: julia --project=<저장소> impact_unit.jl <이 폴더의 절대 경로>
include(joinpath(ARGS[1], "nuri_proto.jl"))
const X0 = Ref(0.0)
NuriNetwork.initial_states(c::BacklashGearP) = has_reservoir(c) ? [X0[], 0.0] : [X0[]]
function unit_model(; loss, e, wF0, thermal_on)
    BacklashModel(; name="U", g=2.0, s=-1.0, loss, eta=0.8, pth=0.5, temps=TLU, etas=ETAS, stop=:impact, d=0.5e-3, r=0.05,
        e, vtol=1e-3, ftol=1e-3, tau=0.1, thermal=thermal_on ? ThermalSpec(2.0, 299.0, Inf, 295.0) : nothing,
        B=Ext(0.01, 0, 0, 0, 0), F=Ext(0.05, 0, 0, 0, 0))
end
function first_event(model, wB0, wF0, x0)
    X0[] = x0
    net = PhysicalNetwork()
    add_component!(net, "w_B", RotationalMotionSensor(), "B", "ground")
    add_component!(net, "w_F", RotationalMotionSensor(), "F", "ground")
    gear = BacklashGearP(model)
    nodes = model.thermal === nothing ? ("B", "F") : ("B", "F", "H")
    add_component!(net, "gear", gear, nodes...)
    if model.thermal !== nothing
        add_component!(net, "heat", ThermalMass(; mass_kg=2.0, specific_heat_J_kg_K=1.0, initial_temperature_K=299.0), "H")
    end
    add_component!(net, "j_B", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=wB0), "B")
    add_component!(net, "j_F", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=wF0), "F")
    if model.thermal !== nothing
        add_component!(net, "t_H", TemperatureSensor(), "H", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(net))
    result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=2e-3, n_steps=10)
    return result
end
for (loss, e, wF0, thermal_on) in ((:constant, 0.5, 0.0, false), (:constant, 1.0, 0.0, false), (:temperature, 0.5, 3.0, true), (:temperature, 0.0, 3.0, true))
    model = unit_model(; loss, e, wF0, thermal_on)
    result = first_event(model, 2.0, wF0, 0.2e-3)
    ev = result.events[1]
    y = result.outputs["net"][:, end]
    r, g, s, JB, JF = 0.05, 2.0, -1.0, 0.01, 0.05
    eta = loss === :constant ? 0.8 : 0.95 + (299 - 280) / 20 * (0.9 - 0.95)
    kappa = (eta + 1 / eta) / 2
    vm = r * (2.0 - s * g * wF0)
    vp = e > 0 && vm > 1e-3 ? -e * vm : 0.0
    P = (vm - vp) / (r^2 * (1 / JB + g^2 * kappa / JF))
    wB = 2.0 - r * P / JB
    wF = wF0 + s * g * kappa * r * P / JF
    @printf("%-11s e %.1f wF0 %.0f: t %.10e  wB %.16g (expect %.16g, diff %.1e)  wF %.16g (expect %.16g, diff %.1e)\n", loss, e, wF0, ev.time_s, y[1], wB, y[1] - wB, y[3], wF, y[3] - wF)
    if thermal_on
        T = 299.0 + P * r * s * g * (1 - kappa) * wF0 / 2.0 + P * (vm + vp) / 2 * (1 - exp(-(2e-3 - ev.time_s) / 0.1)) / 2.0
        @printf("    T %.16g (expect %.16g, diff %.1e), P %.10g kappa %.10g energy before %.10g after %.10g\n", y[5], T, y[5] - T, P, kappa,
            0.5 * JB * 4 + 0.5 * JF * wF0^2, 0.5 * JB * y[1]^2 + 0.5 * JF * y[3]^2)
    else
        @printf("    energy before %.16g after %.16g\n", 0.5 * JB * 4 + 0.5 * JF * wF0^2, 0.5 * JB * y[1]^2 + 0.5 * JF * y[3]^2)
    end
end
