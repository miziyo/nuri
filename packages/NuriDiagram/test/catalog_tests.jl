# 블록 목록과 블록의 겉모양을 시험한다 (docs/tasks/170-diagram-screen.md의 합격 기준 1).

module CatalogTests

using Test
import NuriDiagram
import NuriDiagram: block_catalog, block_shape, catalog_entry
import NuriNetwork
import NuriOperations
import NuriSystem

const ENTRIES = [entry for group in block_catalog() for entry in group["blocks"]]

entry_key(entry) = (entry["type"], entry["model"], entry["kind"])
names(terminals) = [terminal["name"] for terminal in terminals]
shape_domains(shape) = [port.domain for port in shape.ports]
entry_value(entry, key) = only(filter(value -> value["key"] == key, entry["values"]))

required_table(entry) = NuriDiagram.initial_table(entry["type"], entry["model"], entry["values"])

# 기본값이 있는 키를 모두 적은 표.
function default_table(entry)
    table = required_table(entry)
    for value in entry["values"]
        if value["default"] !== nothing
            table[value["key"]] = value["default"]
        end
    end
    return table
end

build(table, entry) = NuriDiagram.build_block(table, entry["type"], entry["kind"])

"블록을 만들 때의 오류 글. 만들어지면 빈 글이다."
function build_error(table, entry)
    try
        build(table, entry)
        return ""
    catch exception
        if exception isa ArgumentError
            return exception.msg
        end
        rethrow()
    end
end

# 두 블록의 값이 같은가. 구조체와 배열은 안의 값까지 본다. 단위를 바꾸며 생기는 끝자리 오차는 같다고 본다.
function same_value(@nospecialize(left), @nospecialize(right))
    if left === right
        return true
    elseif typeof(left) != typeof(right)
        return false
    elseif left isa AbstractFloat
        return isequal(left, right) || isapprox(left, right; rtol=1e-12)
    elseif left isa AbstractDict
        return isequal(left, right)
    elseif left isa AbstractArray
        return size(left) == size(right) && all(same_value(left[i], right[i]) for i in eachindex(left))
    elseif nfields(left) == 0
        return isequal(left, right)
    end
    return all(same_field(left, right, i) for i in 1:nfields(left))
end

function same_field(@nospecialize(left), @nospecialize(right), i::Int)
    if !isdefined(left, i) || !isdefined(right, i)
        return isdefined(left, i) == isdefined(right, i)
    end
    return same_value(getfield(left, i), getfield(right, i))
end

# 만들 때마다 잡음의 값을 새로 뽑으므로 두 번 만들면 다르다.
const RANDOM_BLOCKS = ["force_noise_source", "torque_noise_source", "translational_velocity_noise_source", "rotational_velocity_noise_source"]

# 다른 값도 함께 바꿔야 하는 선택지: (종류, 키) ⇒ 기본값과 함께는 만들 수 없는 값.
const CHOICES_NEEDING_OTHER_VALUES = Dict(
    # 냉각탑: 교차류의 최대 유효도 1 − e^(−1)이 Nuri 기본 습공기 표의 명목 유효도보다 작다 (명목 온도를 바꿔 적는다).
    ("cooling_tower_tl_ma", "flow_arrangement") => ["cross"],
    # 냉각탑: 명목 습도 값 (기본은 습구 온도 298.71 K)을 고른 방식의 단위로 다시 적는다.
    ("cooling_tower_tl_ma", "nominal_humidity_spec") => ["relative_humidity", "specific_humidity", "mole_fraction",
        "humidity_ratio"],
    # 고른 연료 모델의 표나 배기량을 함께 적어야 한다.
    ("generic_engine", "fc_model") => ["speed_torque", "specific_torque", "specific_pressure"],
    # 온도 표나 온도·압력 표를 함께 적어야 한다.
    ("gas_properties_g", "gas_spec") => ["real", "semiperfect"],
    # 한계 값 xu와 xl을 적어야 한다.
    ("integrator", "saturation_spec") => ["Upper", "Lower", "Both"],
    # 점이 셋 이상인 1차원 표만 매끄럽게 보간한다.
    ("ps_lookup_table_1d", "interp_method") => ["smooth"],
    ("ps_lookup_table_2d", "interp_method") => ["smooth"],
    ("ps_lookup_table_3d", "interp_method") => ["smooth"],
    ("ps_lookup_table_4d", "interp_method") => ["smooth"],
    # 소자와 라이브러리 블록은 짝이 맞아야 하고, 받는 키도 저마다 다르다.
    ("semiconductor_switch_selector", "switching_device") => ["thyristor", "gto"],
    ("semiconductor_switch_selector", "library_block") => ["n_channel_mosfet", "p_channel_mosfet",
        "igbt_ideal_switching", "thyristor_piecewise_linear", "gto"],
    # 직렬 구조는 정격 전력 대신 R, L, C를 적는다.
    ("three_phase_load", "structure") => ["series_RL", "series_RC", "series_LC", "series_RLC"],
    # 부피와 액위의 표도 적는다.
    ("hydraulic_tank", "level_spec") => ["table"],
    # 스윙 모선이 아닌 전원에서만 임피던스를 고른다.
    ("load_flow_source", "impedance") => ["xr_ratio", "series_r", "series_l", "series_rl"],
    # 맞물려 시작하려면 고리의 처음 위치도 적는다.
    ("synchronizer", "initial_state_locked") => ["coneLocked", "locked"],
    ("double_sided_synchronizer", "initial_state_locked") => ["lockedA", "coneLockedA", "coneLockedB", "lockedB"],
    # 기본 무부하 토크가 정격 효율과 맞지 않는다.
    ("harmonic_drive", "friction_model") => ["loadDependent"],
    # 충돌 모델은 처음 위치가 두 끝 사이여야 한다.
    ("double_acting_actuator_il", "hard_stop_model") => ["impact"],
    ("double_acting_rotary_actuator_il", "hard_stop_model") => ["impact"],
    ("rotating_single_acting_actuator_il", "hard_stop_model") => ["impact"],
    ("single_acting_actuator_il", "hard_stop_model") => ["impact"],
    ("single_acting_rotary_actuator_il", "hard_stop_model") => ["impact"],
)

@testset "등록된 블록이 모두 한 번씩 있다" begin
    registered = Set{NTuple{3, String}}()
    for (type, models) in NuriOperations.network_parts()
        for part in models
            push!(registered, (type, part.model, "component"))
        end
    end
    for type in keys(NuriSystem.BLOCK_TYPES)
        if type ∉ ("physical_network", "electrical_network")
            push!(registered, (type, "", "block"))
        end
    end
    @test allunique(map(entry_key, ENTRIES))
    @test Set(map(entry_key, ENTRIES)) == registered
    listed_types = Set(entry["type"] for entry in ENTRIES if entry["kind"] == "component")
    @test Set(String.(keys(NuriNetwork.NETWORK_COMPONENT_TYPES))) ⊆ listed_types
    @test Set(String.(keys(NuriNetwork.LANE_COMPONENT_TYPES))) ⊆ listed_types
end

@testset "항목의 꼴" begin
    for entry in ENTRIES
        for side in ("ports", "inputs", "outputs")
            @test allunique(names(entry[side]))
            @test all(!isempty, names(entry[side]))
        end
        @test !isempty(entry["label"])
        @test !isempty(entry["text"])
        for value in entry["values"]
            @test haskey(value, "initial") == value["required"]
            @test isempty(value["choices"]) || value["default"] === nothing || value["default"] in value["choices"]
        end
    end
    @test allunique([group["name"] for group in block_catalog()])
    @test all(group -> !isempty(group["blocks"]) && !isempty(group["title"]), block_catalog())
end

# 부품마다 생성자를 번역하므로 이 시험이 가장 오래 걸린다. 해석해서 만들면 짧아진다.
NuriDiagram.with_interpreted_components() do
    @testset "저장한 목록이 지금 만든 목록과 같다" begin
        computed_groups = NuriDiagram.compute_block_catalog()
        @test length(computed_groups) == length(block_catalog())
        for (computed, stored) in zip(computed_groups, block_catalog())
            @test NuriOperations.json_text(computed) == NuriOperations.json_text(stored)
        end
    end

    @testset "기본값을 모두 적은 케이스가 적지 않은 케이스와 같은 블록을 만든다" begin
        for entry in ENTRIES
            plain = build(required_table(entry), entry)
            written = build(default_table(entry), entry)
            if entry["type"] in RANDOM_BLOCKS
                @test typeof(plain) == typeof(written)
            else
                @test (entry_key(entry), same_value(plain, written)) == (entry_key(entry), true)
            end
        end
    end

    @testset "고를 수 있는 값을 블록이 받는다" begin
        for entry in ENTRIES
            table = default_table(entry)
            for value in entry["values"]
                rejected = filter(choice -> !isempty(build_error(merge(table, Dict(value["key"] => choice)), entry)), value["choices"])
                expected = get(CHOICES_NEEDING_OTHER_VALUES, (entry["type"], value["key"]), String[])
                @test (entry["type"], value["key"], rejected) == (entry["type"], value["key"], expected)
            end
        end
    end
end

@testset "아는 블록의 기본값과 단위" begin
    known = [
        ("resistor", "R", 1, "Ω"),
        ("capacitor", "c", 1e-6, "F"),
        ("inductor", "l", 1e-6, "H"),
        ("switch", "G_open", 1e-8, "S"),
        ("dc_motor", "Ra", 3.9, "Ω"),
        ("pmsm", "PM", 0.03, "Wb"),
        ("mass", "mass", 1, "kg"),
        ("inertia", "inertia", 0.01, "kg·m²"),
        ("translational_spring_pb", "stiffness", 1000, "N/m"),
        ("thermal_mass", "sp_heat", 447, "J/(kg·K)"),
        ("conductive_heat_transfer", "area", 1e-4, "m²"),
        ("reservoir_2p", "reservoir_temperature", 293.15, "K"),
        ("constant_volume_chamber_g", "volume", 0.001, "m³"),
        ("hydraulic_resistive_tube", "d_in", 0.01, "m"),
    ]
    for (type, key, default, unit) in known
        value = entry_value(catalog_entry(type), key)
        @test (type, value["default"], value["unit"]) == (type, default, unit)
    end
    gain = entry_value(catalog_entry("gain"), "k")
    @test gain["required"]
    @test gain["initial"] == 1.0
    @test entry_value(catalog_entry("dc_motor"), "field_type")["choices"] ⊇ ["permanent_magnet"]
end

@testset "블록의 겉모양" begin
    resistor = block_shape(Dict("type" => "resistor", "R" => 2.0))
    @test shape_domains(resistor) == ["electrical", "electrical"]
    @test [port.name for port in resistor.ports] == ["+", "−"]
    @test isempty(resistor.inputs)

    # 값에 따라 포트의 수가 바뀐다.
    motor = block_shape(Dict("type" => "pmsm"))
    open_motor = block_shape(Dict("type" => "pmsm", "winding" => "delta"))
    @test length(motor.ports) == length(open_motor.ports) + 1

    # 같은 이름이 부품과 신호 블록에 모두 있다.
    @test length(block_shape(Dict("type" => "switch")).ports) == 2
    signal_switch = block_shape(Dict("type" => "switch", "threshold" => 0.5); kind="block")
    @test isempty(signal_switch.ports)
    @test length(signal_switch.inputs) == 3
    @test catalog_entry("switch")["kind"] == "component"
    @test catalog_entry("switch"; kind="block")["kind"] == "block"

    # 짝 절점이 있는 분야는 케이스에 적는 포트만 센다.
    chamber = block_shape(Dict("type" => "constant_volume_chamber_ma"))
    @test shape_domains(chamber) == ["moist_air", "thermal"]
    spring = block_shape(Dict("type" => "translational_spring_pb"))
    @test shape_domains(spring) == ["translational_position", "translational_position"]

    # 합성 부품과 조립품은 바깥 포트만 센다.
    @test NuriNetwork.network_component_from_params(Dict("type" => "transmission_line_three_phase")) isa NuriNetwork.CompositeComponent
    line = block_shape(Dict("type" => "transmission_line_three_phase"))
    @test all(==("electrical"), shape_domains(line))
    @test length(line.ports) == length(catalog_entry("transmission_line_three_phase")["ports"])
    plate = block_shape(Dict("type" => "battery_flat_channels"))
    @test shape_domains(plate) == ["thermal_liquid", "thermal_liquid", "thermal"]

    @test catalog_entry("diode") === catalog_entry("diode", "piecewise_linear")
    @test catalog_entry("no_such_block") === nothing
    @test_throws ArgumentError block_shape(Dict("type" => "no_such_block"))
    @test_throws ArgumentError block_shape(Dict("R" => 1.0))
    @test_throws ArgumentError block_shape(Dict("type" => "resistor", "R" => "큰 값"))
    @test_throws ArgumentError block_shape(Dict("type" => "gain"))
end

# 회로망에 실제로 이을 수 있는 수와 같은지 본다.
@testset "포트의 수가 회로망이 받는 절점의 수와 같다" begin
    for type in ("resistor", "pmsm", "transmission_line_three_phase", "constant_volume_chamber_ma", "translational_spring_pb", "battery_flat_channels")
        table = Dict("type" => type)
        component = NuriNetwork.network_component_from_params(table)
        nodes = ["node$i" for i in 1:length(block_shape(table).ports)]
        network = NuriNetwork.PhysicalNetwork()
        NuriNetwork.add_component!(network, "part", component, nodes...)
        @test all(node -> haskey(network.nodes, node), nodes)
        @test_throws Exception NuriNetwork.add_component!(NuriNetwork.PhysicalNetwork(), "part", component, nodes[2:end]...)
    end
end

@testset "오리피스의 유체 구분과 입력 단위" begin
    for domain in ("il", "g", "ma", "tl", "2p")
        entry = catalog_entry("orifice_$domain")
        @test entry["label"] == "오리피스 ($(uppercase(domain)))"
        @test only(entry["inputs"])["unit"] == "m"
        # 한 유체 포트는 압력과 온도 등 여러 내부 변수를 가질 수 있다.
        @test length(entry["ports"]) == 2
        part = NuriNetwork.network_component_from_params(Dict("type" => entry["type"]))
        network = NuriNetwork.PhysicalNetwork()
        NuriNetwork.add_component!(network, "part", part, "inlet", "outlet")
        @test all(node -> haskey(network.nodes, node), ("inlet", "outlet"))
    end
    @test isempty(catalog_entry("fixed_orifice_h")["inputs"])
    @test only(catalog_entry("variable_orifice_h")["inputs"])["name"] == "조절부 변위"
    @test only(catalog_entry("flow_coefficient_valve_tl")["inputs"])["name"] == "열림 비율 (0~1)"
end

@testset "찾기" begin
    search(input...) = NuriDiagram.block_catalog_operation(nothing, Dict{String, Any}(input...))
    found_types(result) = [entry["type"] for group in result["groups"] for entry in group["blocks"]]
    everything = search()
    @test everything["count"] == length(ENTRIES)
    @test search("search" => "  ")["count"] == length(ENTRIES)
    resistors = search("search" => "저항")
    @test 0 < resistors["count"] < 60
    @test "resistor" in found_types(resistors)
    @test all(group -> !isempty(group["blocks"]), resistors["groups"])
    @test "resistor" in found_types(search("search" => "RESISTOR"))
    @test found_types(search("search" => "three_phase 차단기")) == ["circuit_breaker_three_phase"]
    @test "spool_orifice_il" in found_types(search("search" => "스풀 오리피스"))
    @test "orifice_variable_area_slot_h" in found_types(search("search" => "슬롯 가변"))
    nothing_found = search("search" => "없는낱말")
    @test nothing_found["count"] == 0
    @test isempty(nothing_found["groups"])
end

end
