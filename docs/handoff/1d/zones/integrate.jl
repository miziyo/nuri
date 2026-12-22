# 510a 판형 2상 혼합물의 보존식 분리 시험. 네트워크 해석기도 MATLAB도 실행하지 않는다.
using NuriNetwork
using Test

const N = NuriNetwork
const PLATE = N.PlateCondenserEvaporatorTL2P()
const LAW = N.phase_plate_law(PLATE)
const FLUID = PLATE.second.fluid
const WATER = PLATE.first.fluid
const VOLUME_M3 = LAW.geometry.flow_area_m2 * LAW.geometry.length_m
const PORT_M2 = LAW.ports_m2[1]
const PRESSURE_PA = 101325.0
const TEMPERATURE_K = 293.15
const SAMPLE_S = 1e-5
const SAMPLES = 101
const CASES = ("020_10", "035_01", "035_10", "035_20", "035_40", "050_10", "080_10")
const FIELDS = (:time_s, :p_Pa, :m_kg, :liq_kg, :mix_kg, :vap_kg, :z_liq, :z_mix, :z_vap,
                :u_in_J_kg, :u_out_J_kg, :mdot_A_kg_s, :mdot_B_kg_s, :Phi_A_W, :Phi_B_W,
                :Q_W, :T_out_K, :T_TL_K, :Q_TL_W)

function observations(name)
    path = joinpath(@__DIR__, "..", "mixture", "mixed_$name.csv")
    lines = readlines(path)
    @test strip(lines[1]) == join(FIELDS, ',')
    @test length(lines) == SAMPLES + 1
    rows = [NamedTuple{FIELDS}(Tuple(parse.(Float64, split(line, ',')))) for line in lines[2:end]]
    @test all(isfinite, value for row in rows for value in row)
    @test maximum(abs(row.time_s - (i-1) * SAMPLE_S) for (i,row) in pairs(rows)) < 1e-15
    return rows
end

# 512a의 로그 평균과 포화 양끝의 표를 사용한다. 세 구역의 질량과 압력식에 쓰는 밀도다.
function zone_properties(pressure, inlet, outlet, liquid, vapor)
    start = first(N.two_phase_normalized_energy(FLUID, inlet, pressure))
    finish = first(N.two_phase_normalized_energy(FLUID, outlet, pressure))
    @assert 0 < start < 1
    @assert 0 < finish < 1
    mixture = 1 - liquid - vapor
    bulk_density, bulk_liquid = N.zone_mixture(FLUID, pressure, start, finish)
    saturated_liquid = 1 / N.two_phase_specific_volume(FLUID, 0.0, pressure)
    saturated_vapor = 1 / N.two_phase_specific_volume(FLUID, 1.0, pressure)
    weighted = (liquid * saturated_liquid, mixture * bulk_density, vapor * saturated_vapor)
    density = sum(weighted)
    volume_fraction = liquid + mixture * bulk_liquid
    average(lower, upper) = volume_fraction * lower + (1 - volume_fraction) * upper
    viscosity = average(N.zone_viscosity(FLUID, 0.0, pressure), N.zone_viscosity(FLUID, 1.0, pressure))
    liquid_dp, liquid_du = N.two_phase_density_slopes(FLUID, 0.0, pressure)
    vapor_dp, vapor_du = N.two_phase_density_slopes(FLUID, 1.0, pressure)
    return (; density, shares=weighted ./ density, viscosity,
            pressure_slope=average(liquid_dp, vapor_dp), energy_slope=average(liquid_du, vapor_du))
end

# 이 항등식 시험에만 각 시점의 질량, 압력, 유량, 입출구 에너지를 사용한다.
function residuals(row)
    props = zone_properties(row.p_Pa, row.u_in_J_kg, row.u_out_J_kg, row.z_liq, row.z_vap)
    measured = (row.liq_kg, row.mix_kg, row.vap_kg)
    share_error = maximum(abs, measured ./ row.m_kg .- props.shares)
    density = row.m_kg / VOLUME_M3
    # 양 포트가 같은 외부 압력에 연결되어 있다.
    error(flow) = abs(PRESSURE_PA - row.p_Pa - N.plate_pressure_drop(LAW, flow, density, props.viscosity))
    drop_error = max(error(row.mdot_A_kg_s), error(row.mdot_B_kg_s))
    return (; share_error, drop_error, density_gap=abs(density - props.density))
end

# 대칭 포트 하나의 에너지 유량 [W]과 노드 내부 에너지 [J/kg].
# 저장조와 출구 사이에서 유량 반전을 평활화한 다음 h = u + pv + w²/2를 u에 대해 푼다.
function port_state(initial, pressure, outlet, flow)
    speed = hypot(flow, N.two_phase_reversal_flow(FLUID, PORT_M2, PRESSURE_PA))
    source = N.two_phase_total_enthalpy(FLUID, initial, PRESSURE_PA, flow, PORT_M2)
    outgoing = N.two_phase_total_enthalpy(FLUID, outlet, pressure, flow, PORT_M2)
    node = source + (speed - flow) / (2 * speed) * (outgoing - source)
    power = flow * source + (speed - flow)^2 / (4 * speed) * (source - outgoing)
    lower = N.two_phase_specific_volume(FLUID, 0.0, PRESSURE_PA)
    upper = N.two_phase_specific_volume(FLUID, 1.0, PRESSURE_PA)
    liquid, vapor = N.two_phase_saturation_energies(FLUID, PRESSURE_PA)
    slope = (upper - lower) / (vapor - liquid)
    energy = initial
    for i in 1:2
        volume = lower + slope * (energy - liquid)
        gradient = 1 + (PRESSURE_PA + volume * (flow / PORT_M2)^2) * slope
        kinetic = (volume * flow / PORT_M2)^2 / 2
        energy += (node - energy - PRESSURE_PA * volume - kinetic) / gradient
    end
    return power, energy
end

function rhs(state, initial, liquid, vapor)
    pressure, density, inlet, outlet, temperature = state
    props = zone_properties(pressure, inlet, outlet, liquid, vapor)
    # 이 회로의 저유량 선형 마찰 구간에서만 Δp를 역산한다.
    slope = N.plate_pressure_drop(LAW, 1e-7, density, props.viscosity) / 1e-7
    flow = (PRESSURE_PA - pressure) / slope
    reynolds = abs(flow) * LAW.geometry.diameter_m / (props.viscosity * LAW.geometry.flow_area_m2)
    @assert reynolds < 100
    power, node = port_state(initial, pressure, outlet, flow)

    # 두 외부 포트에서 동시에 들어오는 구간이다. 관통류가 없으므로 전도항만 쓴다.
    @assert flow >= 0
    saturation = N.two_phase_temperature(FLUID, 1.0, pressure)
    conductivity = N.two_phase_bilinear_nearest(FLUID.unorm, FLUID.pressures_Pa,
        FLUID.conductivity_W_mK, 1.0, pressure)
    thermal = N.tl_conductivity(WATER, temperature, PRESSURE_PA).value
    ratio = LAW.geometry.diameter_m / LAW.geometry.heat_area_m2
    heat = (temperature - saturation) / (PLATE.resistance_K_W + ratio * (1 / conductivity + 1 / thermal))
    # TL은 정압, 완전혼합으로 단순화한다. 측정 TL 온도는 입력하지 않는다.
    cp = N.tl_specific_heat(WATER, temperature, PRESSURE_PA).value
    water_density = N.tl_density(WATER, temperature, PRESSURE_PA).value
    temperature_rate = -heat / (cp * water_density * VOLUME_M3)

    mass = density * VOLUME_M3
    density_rate = 2 * flow / VOLUME_M3
    inlet_rate = 10 * flow * (node - inlet) / mass
    outlet_rate = (2 * (power - flow * outlet) + heat) / mass
    correction = (density - props.density) / 1.0  # 1초 완화
    pressure_rate = (density_rate + correction - props.energy_slope * outlet_rate) / props.pressure_slope
    rates = (pressure_rate, density_rate, inlet_rate, outlet_rate, temperature_rate)
    values = (; p_Pa=pressure, m_kg=mass, u_in_J_kg=inlet, u_out_J_kg=outlet, T_TL_K=temperature,
              mdot_A_kg_s=flow, Phi_A_W=power, Q_W=heat, T_out_K=saturation)
    return rates, values
end

# 입력의 선택은 이 함수에서 끝낸다. 적분기는 선택한 두 길이 벡터와 초기 에너지만 받는다.
function boundaries(rows, mode)
    if mode in (:replay, :common)
        return getproperty.(rows, :z_liq), getproperty.(rows, :z_vap)
    elseif mode === :fixed
        return fill(first(rows).z_liq, SAMPLES), fill(first(rows).z_vap, SAMPLES)
    end
    throw(ArgumentError("모드는 :replay, :common 또는 :fixed여야 한다"))
end

# 시간은 측정 간격의 배수다. :replay는 미래 샘플까지 사용하는 4점 보간이다.
function interpolate(values, time)
    base = clamp(floor(Int, time) - 1, 0, SAMPLES - 4)
    x = time - base
    return -(x-1)*(x-2)*(x-3) / 6 * values[base+1] +
           x*(x-2)*(x-3) / 2 * values[base+2] -
           x*(x-1)*(x-3) / 2 * values[base+3] +
           x*(x-1)*(x-2) / 6 * values[base+4]
end

function simulate(initial, liquid, vapor; steps=20)
    initial_props = zone_properties(PRESSURE_PA, initial, initial, liquid[1], vapor[1])
    state = (PRESSURE_PA, initial_props.density, initial, initial, TEMPERATURE_K)
    evaluate(x, time) = rhs(x, initial, interpolate(liquid, time), interpolate(vapor, time))
    values = [last(evaluate(state, 0.0))]
    dt = SAMPLE_S / steps
    for n in 0:SAMPLES-2
        for i in 0:steps-1
            time = n + i / steps
            midpoint = time + 0.5 / steps
            k1 = first(evaluate(state, time))
            k2 = first(evaluate(state .+ (dt / 2) .* k1, midpoint))
            k3 = first(evaluate(state .+ (dt / 2) .* k2, midpoint))
            k4 = first(evaluate(state .+ dt .* k3, time + 1 / steps))
            state = state .+ (dt / 6) .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
        end
        push!(values, last(evaluate(state, n + 1)))
    end
    return values
end

function compare(rows, mode, initial; history=rows)
    liquid, vapor = boundaries(history, mode)
    values = simulate(initial, liquid, vapor)
    function error(field)
        return maximum(abs(getproperty(values[i], field) - getproperty(rows[i], field)) for i in eachindex(rows))
    end
    fields = keys(first(values))
    residual = NamedTuple{fields}(map(error, fields))
    heat_scale = maximum(abs, getproperty.(rows, :Q_W))
    return (; residual..., rel_Q=residual.Q_W / heat_scale)
end


# 측정 분율의 4차 중심차분이다. 경계를 예측하기 위한 입력으로 쓰지 않는다.
function observed_motion(rows, i, field)
    sample(j) = getproperty(rows[j], field)
    return (sample(i-2) - 8 * sample(i-1) + 8 * sample(i+1) - sample(i+2)) / (12 * SAMPLE_S)
end

function save_motion(name, rows, io)
    for i in 3:length(rows)-2
        row = rows[i]
        liquid = observed_motion(rows, i, :z_liq)
        vapor = observed_motion(rows, i, :z_vap)
        @assert row.mdot_A_kg_s > 0
        println(io, join((name, row.time_s, row.mdot_A_kg_s, row.z_liq, row.z_vap,
                          liquid, vapor, liquid / row.mdot_A_kg_s, vapor / row.mdot_A_kg_s), ','))
    end
end
function check_case(name, io, motion)
    rows = observations(name)
    save_motion(name, rows, motion)
    @test maximum(abs(row.z_liq + row.z_mix + row.z_vap - 1) for row in rows) < 1e-14
    @test maximum(abs(row.m_kg - row.liq_kg - row.mix_kg - row.vap_kg) for row in rows) < 1e-14
    @test maximum(abs(row.Q_W + row.Q_TL_W) for row in rows) < 1e-9
    checks = residuals.(rows)
    share = maximum(getproperty.(checks, :share_error))
    drop = maximum(getproperty.(checks, :drop_error))
    gap = maximum(getproperty.(checks, :density_gap))
    # 아래는 분리 시험의 반올림·적분 오차 확인용이다. 원본 벤치마크의 합격 판정이 아니다.
    @test share < 1e-14
    @test drop < 1e-7
    @test first(checks).density_gap < 1e-12
    @test gap > 0
    quality = parse(Int, first(split(name, "_"))) / 100
    initial = N.two_phase_initial_energy(FLUID, PRESSURE_PA, :quality, quality)
    @test isapprox(initial, first(rows).u_in_J_kg; rtol=1e-14)
    replay = compare(rows, :replay, initial)
    fixed = compare(rows, :fixed, initial)
    @test replay.p_Pa < fixed.p_Pa
    @test replay.rel_Q < fixed.rel_Q
    # 건도별 가장 작은 적분 간격의 자료와 비교해 시간 간격에 따른 차이를 별도 표시한다.
    reference = quality == 0.35 ? observations("035_40") : rows
    stride_p = maximum(abs(rows[i].p_Pa - reference[i].p_Pa) for i in eachindex(rows))
    stride_q = maximum(abs(rows[i].Q_W - reference[i].Q_W) for i in eachindex(rows))
    stride_rel = stride_q / maximum(abs(row.Q_W) for row in rows)
    # 경계를 각 적분 간격에서 따로 읽으면 경계의 차이까지 반영된다.
    # 같은 건도에 동일 경계를 넣은 대조군으로 시간 간격만의 차이를 검증한다.
    common = compare(rows, :common, initial; history=reference)
    @test common.p_Pa <= stride_p + 1e-5
    @test common.rel_Q <= stride_rel + 2e-9
    for (mode, errors) in ((:replay, replay), (:fixed, fixed), (:common, common))
        println(io, join((name, mode, share, drop, gap, stride_p, stride_rel, values(errors)..., errors.rel_Q < 1e-7, errors.p_Pa <= stride_p + 1e-5), ','))
        println(name, " ", mode, "  |Δp| = ", errors.p_Pa, " Pa   rel Q = ", errors.rel_Q, "   Q < 1e-7  ", errors.rel_Q < 1e-7)
    end
end

@testset "510a 실측 경계 재입력과 초기 경계 고정 비교" begin
    @test VOLUME_M3 ≈ 0.0325
    @test LAW.ports_m2[1] == LAW.ports_m2[2]
    open(joinpath(@__DIR__, "errors.csv"), "w") do io
        println(io, "case,mode,share_error,drop_error_Pa,max_density_gap_kg_m3,stride_p_Pa,stride_rel_Q,p_Pa,m_kg,u_in_J_kg,u_out_J_kg,T_TL_K,mdot_A_kg_s,Phi_A_W,Q_W,T_out_K,rel_Q,Q_below_1e_7,pressure_within_stride_plus_1e_5")
        open(joinpath(@__DIR__, "motion.csv"), "w") do motion
            println(motion, "case,time_s,mdot_A_kg_s,z_liq,z_vap,dz_liq_s_1,dz_vap_s_1,dz_liq_dmA_kg_1,dz_vap_dmA_kg_1")
            for name in CASES
                @testset "$name" begin
                    check_case(name, io, motion)
                end
            end
        end
    end
end

