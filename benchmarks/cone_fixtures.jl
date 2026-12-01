# 시제품 build와 같은 부품 순서와 이름으로 Cone Clutch 시험 모델 K1~K4를 만든다.
# K1, K2는 PS 연결, K3, K4는 conserving 연결이다.
module ConeFixtures

using NuriNetwork
using NuriSystem

export CONE_MODELS, CONE_STEPS, build_cone_system, cone_clutch_component, cone_end_s, cone_outputs,
       cone_reference, cone_simscape, cone_relative_error

const CONE_MODELS = ("K1", "K2", "K3", "K4")
const CONE_STEPS = 100
const CONE_END_S = (K1=6.0, K2=5.0, K3=8.0, K4=6.0)
# 센서 출력 (센서마다 각속도, 각)과 클러치 출력 X에서 비교에 쓰는 행:
# K1, K2 [ω_B, ω_F], K3, K4 [ω_B, ω_F, X] (7행은 클러치 출력 X다. 6행은 직선 센서 자신의 변위다).
const CONE_OUTPUT_ROWS = (K1=[1, 3], K2=[1, 3], K3=[1, 3, 7], K4=[1, 3, 7])
const CONE_DATA = joinpath(@__DIR__, "data")

"""
    cone_end_s(name)

기록 간격 Δt = t_end / 100을 정하는 모델 종료 시각 t_end [s]를 반환한다.
"""
cone_end_s(name) = getproperty(CONE_END_S, Symbol(name))

"""
    cone_clutch_component(name)

K1~K4 시험 모델의 Cone Clutch 부품을 만든다.

- K1: PS, 기본 원뿔.
- K2: PS, 0.2/0.12 m, 20°, μ_s 0.4, μ_k 0.3, N_min 5 N, 처음 잠김.
- K3: conserving, 기본 연결 (x₀ 0).
- K4: conserving, dir `:negative`, back_stop 없음, x₀ −0.00302 m (예압 20 N), 처음 잠김, 기본 원뿔,
  μ_s 0.4, μ_k 0.3, N_min 2 N.
"""
function cone_clutch_component(name)
    if name == "K1"
        return ConeClutch()
    elseif name == "K2"
        return ConeClutch(; outer_diameter_m=0.2, inner_diameter_m=0.12, cone_half_angle_rad=20 * pi / 180,
            static_coefficient=0.4, kinetic_coefficient=0.3, threshold_force_N=5.0, initial_state=:locked)
    elseif name == "K3"
        return ConeClutch(; shift_linkage=:conserving)
    elseif name == "K4"
        return ConeClutch(; shift_linkage=:conserving, direction=:negative, back_stop=false,
            initial_position_m=-0.00302, initial_state=:locked, static_coefficient=0.4, kinetic_coefficient=0.3,
            threshold_force_N=2.0)
    end
    throw(ArgumentError("unknown cone model $name; available: $(join(CONE_MODELS, ", "))"))
end

"""
    build_cone_system(name; linear_solver=:auto, clutch=nothing, linkage_force=nothing)

K1~K4 시험 모델을 시제품 `cone_prototype.jl`의 `build`와 같은 부품 추가 순서와 이름으로 만든다.
회로망 입력 순서는 K1, K2가 수직력 N [N], 토크 [N·m]이고 K3, K4가 힘 F_s [N] (S에서 땅 기준), 토크 [N·m]다.

- K1: 관성 0.3 (b, 10 rad/s), 관성 1 (f), Cone Clutch (PS), 감쇠 0.5와 비틀림 스프링 2 (f − 기준),
  토크 0.6 sin 2t (b), N = 17 − 17 cos 1.5t.
- K2: 관성 0.2 (b), 관성 0.5 (f), Cone Clutch (PS), 비틀림 스프링 5 (f − 기준), 토크 1 + 1.5 sin πt (b), N = 20.
- K3: K1의 회전 쪽, Cone Clutch (conserving), 질량 0.5 (s), 힘 5 + 30 sin t (s).
- K4: K2의 관성·스프링·토크, Cone Clutch (conserving), 질량 0.5 (s), 힘 −14 − 16 cos 1.3t (s).

`clutch`가 `nothing`이 아니면 클러치 부품을 그것으로 바꾸고, `linkage_force`가 `nothing`이 아니면
K3, K4의 S 힘 신호 블록을 그것으로 바꾼다 (같은 위치에 둔다).
"""
function build_cone_system(name; linear_solver=:auto, clutch=nothing, linkage_force=nothing)
    if clutch === nothing
        clutch = cone_clutch_component(name)
    end
    network = PhysicalNetwork()
    sources = Pair{String, Any}[]
    add_component!(network, "sensB", RotationalMotionSensor(), "b", "ground")
    add_component!(network, "sensF", RotationalMotionSensor(), "f", "ground")
    if name == "K1" || name == "K3"
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.3, initial_velocity_rad_s=10.0), "b")
        add_component!(network, "JF", Inertia(; inertia_kg_m2=1.0), "f")
    elseif name == "K2" || name == "K4"
        add_component!(network, "JB", Inertia(; inertia_kg_m2=0.2), "b")
        add_component!(network, "JF", Inertia(; inertia_kg_m2=0.5), "f")
    else
        throw(ArgumentError("unknown cone model $name; available: $(join(CONE_MODELS, ", "))"))
    end
    if name == "K1"
        add_component!(network, "clutch", clutch, "b", "f")
        # N = 17 − 17 cos(1.5 t) = 17 + 17 sin(1.5 t − π/2)
        push!(sources, "N" => SineWave(; amplitude=17.0, bias=17.0, angular_frequency_rad_s=1.5, phase_rad=-pi / 2))
    elseif name == "K2"
        add_component!(network, "clutch", clutch, "b", "f")
        push!(sources, "N" => Constant(20.0))
    elseif name == "K3"
        add_component!(network, "sensS", TranslationalMotionSensor(), "s", "ground")
        add_component!(network, "M", Mass(; mass_kg=0.5), "s")
        add_component!(network, "clutch", clutch, "b", "f", "s")
        add_component!(network, "push", ControlledForceSource(), "s", "ground")
        if linkage_force === nothing
            linkage_force = SineWave(; amplitude=30.0, bias=5.0, angular_frequency_rad_s=1.0)
        end
        push!(sources, "Fs" => linkage_force)
    else
        add_component!(network, "sensS", TranslationalMotionSensor(), "s", "ground")
        add_component!(network, "M", Mass(; mass_kg=0.5), "s")
        add_component!(network, "clutch", clutch, "b", "f", "s")
        add_component!(network, "push", ControlledForceSource(), "s", "ground")
        if linkage_force === nothing
            # F_s = −14 − 16 cos(1.3 t) = −14 − 16 sin(1.3 t + π/2)
            linkage_force = SineWave(; amplitude=-16.0, bias=-14.0, angular_frequency_rad_s=1.3, phase_rad=pi / 2)
        end
        push!(sources, "Fs" => linkage_force)
    end
    if name == "K1" || name == "K3"
        add_component!(network, "d", RotationalDamper(; damping_N_m_s_rad=0.5), "f", "ground")
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=2.0), "f", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "tau" => SineWave(; amplitude=0.6, angular_frequency_rad_s=2.0))
    else
        add_component!(network, "k", RotationalSpring(; stiffness_N_m_rad=5.0), "f", "ground")
        add_component!(network, "src", ControlledTorqueSource(), "b", "ground")
        push!(sources, "tau" => SineWave(; amplitude=1.5, bias=1.0, frequency_Hz=0.5))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network; linear_solver))
    for (port, (label, block)) in enumerate(sources)
        add_block!(system, label, block)
        connect!(system, (label, 1), ("net", port))
    end
    return system
end

"""
    cone_outputs(result, name)

회로망 출력에서 모델별 비교에 쓰는 행을 고른다: 각속도 ω_B, ω_F [rad/s] (K3, K4는 클러치 출력 X [m]도).
"""
function cone_outputs(result, name)
    rows = getproperty(CONE_OUTPUT_ROWS, Symbol(name))
    return result.outputs["net"][rows, :]
end

function read_cone_csv(path)
    rows = [parse.(Float64, split(line, ','))[2:end] for line in Iterators.drop(eachline(path), 1)]
    return reduce(hcat, rows)
end

"""
    cone_reference(name)

독립 BigFloat RK4 기준해의 출력을 기록 101개에 대해 읽는다.
"""
cone_reference(name) = read_cone_csv(joinpath(CONE_DATA, "cone_reference_$name.csv"))

"""
    cone_simscape(name)

Simscape ode15s 결과의 출력을 기록 101개에 대해 읽는다.
"""
cone_simscape(name) = read_cone_csv(joinpath(CONE_DATA, "simscape_cone_$name.csv"))

"""
    cone_relative_error(outputs, reference)

출력별 max|출력 − 기준| / max|기준| 중 최댓값을 반환한다.
"""
function cone_relative_error(outputs, reference)
    worst_error = 0.0
    for i in axes(reference, 1)
        expected = view(reference, i, :)
        error = maximum(abs, view(outputs, i, :) .- expected)
        worst_error = max(worst_error, error / maximum(abs, expected))
    end
    return worst_error
end

end
