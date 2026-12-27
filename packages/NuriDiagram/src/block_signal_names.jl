# 신호 입력과 출력의 이름과 단위.
# 표의 글은 `이름 [단위]`를 `;`로 이은 것이고, 이름 끝의 `*`는 신호의 수만큼 번호를 매긴다는 뜻이다.
# 선택지에 따라 신호의 수가 다르면 목록이 여럿이다. 수가 맞는 것을 고른다.

const PRESSURE_SOURCE_INPUT = ["압력 차 [Pa]"]
const HEAT_EXCHANGER_SIDE_2 = ["열용량 흐름률 2 [W/K]; 열전달 계수 2 [W/(m²·K)]"]
const DISSIPATION_SIDE_2 = ["비열 2 [kJ/(kg·K)]; 질량 유량 2 [kg/s]"]

const COMPONENT_INPUTS = Dict{String, Vector{String}}(
    "ac_dc_converter_three_phase" => ["직류 전압 요구 [V]"],
    "air_intake" => ["스로틀; 엔진 속도 [rad/s]"],
    "angular_velocity_actuator_ab" => ["각속도 [rad/s]"],
    "arc_circuit_breaker" => ["제어"],
    "average_value_chopper" => ["듀티비"],
    "average_value_voltage_source_converter_three_phase" => ["변조 a; 변조 b; 변조 c"],
    "band_brake" => ["띠 장력 [N]"],
    "battery_active_interface" => ["충전 전압 [V]; 방전 전류 [A]", "충전 전압 [V]; 방전 전류 [A]; 충전 상태"],
    "battery_charger" => ["트리거"],
    "battery_discharger" => ["트리거"],
    "battery_passive_balancing_interface" => ["균형 전류 * [A]"],
    "battery_passive_interface" => ["방전 전류 [A]", "방전 전류 [A]; 충전 상태"],
    "bearing" => ["하중 [N]"],
    "bidirectional_dc_dc_converter" => ["게이트 * [V]"],
    "boost_converter" => ["게이트 * [V]"],
    "buck_boost_converter" => ["게이트 * [V]"],
    "buck_converter" => ["게이트 * [V]"],
    "circuit_breaker" => ["제어"],
    "circuit_breaker_three_phase" => ["제어"],
    "conductive_heat_transfer" => ["열전도도 [W/(m·K)]"],
    "cone_clutch" => ["수직력 [N]"],
    "controlled_angular_velocity_source" => ["각속도 [rad/s]"],
    "controlled_current_source" => ["전류 [A]"],
    "controlled_flux_source" => ["자속 [Wb]"],
    "controlled_force_source" => ["힘 [N]"],
    "controlled_heat_flow_rate_source" => ["열유량 [W]"],
    "controlled_mmf_source" => ["기자력 [A]"],
    "controlled_temperature_source" => ["온도 차 [K]"],
    "controlled_torque_source" => ["토크 [N·m]"],
    "controlled_velocity_source" => ["속도 [m/s]"],
    "controlled_voltage_source" => ["전압 [V]"],
    "convective_heat_transfer" => ["열전달 계수 [W/(m²·K)]"],
    "converter_three_phase" => ["게이트 a 위 [V]; 게이트 a 아래 [V]; 게이트 b 위 [V]; 게이트 b 아래 [V]; 게이트 c 위 [V]; 게이트 c 아래 [V]"],
    "crankshaft" => ["실린더 * 일률 [W]"],
    "current_limiter" => ["한계 전류 [A]"],
    "disc_brake" => ["압력 [Pa]"],
    "disc_friction_clutch" => ["압력 [Pa]"],
    "double_shoe_brake" => ["작동 힘 [N]"],
    "dpdt_switch" => ["제어"],
    "dpst_switch" => ["제어"],
    "dynamic_load_three_phase" => ["유효 전력 [W]; 무효 전력 [var]"],
    "entu_heat_transfer" => ["열용량 흐름률 1 [W/K]; 열전달 계수 1 [W/(m²·K)]; 열용량 흐름률 2 [W/K]; 열전달 계수 2 [W/(m²·K)]"],
    "exhaust_manifold_thermal" => ["배기 열 * [W]"],
    "external_angular_velocity_source_ab" => ["각속도 [rad/s]"],
    "external_force_source_pb" => ["힘 [N]"],
    "external_torque_source_ab" => ["토크 [N·m]"],
    "external_translational_velocity_source_pb" => ["속도 [m/s]"],
    "fault" => ["고장"],
    "fault_three_phase" => ["고장"],
    "force_actuator_pb" => ["힘 [N]"],
    "force_noise_source" => ["세기 밀도 [N²/Hz]"],
    "four_quadrant_chopper" => ["게이트 * [V]"],
    "fundamental_friction_clutch" => ["운동 마찰 토크 [N·m]; 정지 마찰 위 한계 [N·m]; 정지 마찰 아래 한계 [N·m]"],
    "gate_driver" => ["제어"],
    "generic_engine" => ["스로틀"],
    "tire_magic_formula" => ["수직 하중 [N]", "수직 하중 (바퀴) [N]; 수직 하중 (트레드) [N]",
        "수직 하중 [N]; 강성 계수 B; 형상 계수 C; 최대 계수 D; 곡률 계수 E"],
    "gto" => ["게이트 [V]"],
    "half_bridge_driver" => ["위 구동; 아래 구동"],
    "half_bridge_ideal_switching" => ["위 게이트 [V]; 아래 게이트 [V]"],
    "heat_exchanger_g" => HEAT_EXCHANGER_SIDE_2,
    "heat_exchanger_tl" => HEAT_EXCHANGER_SIDE_2,
    "heatsink" => ["풍속 [m/s]"],
    "hydraulic_flow_rate_source" => ["부피 유량 [m³/s]"],
    "hydraulic_mass_flow_rate_source" => ["질량 유량 [kg/s]"],
    "hydraulic_piston_chamber" => ["피스톤 변위 [m]"],
    "hydraulic_pressure_source" => ["압력 차 [Pa]"],
    "ideal_semiconductor_switch" => ["게이트 [V]"],
    "igbt_ideal_switching" => ["게이트 [V]"],
    "length_actuator_pb" => ["길이 [m]"],
    "loaded_contact_rotational_friction" => ["수직력 [N]"],
    "loaded_contact_translational_friction" => ["수직력 [N]"],
    "logic_controlled_clutch" => ["맞물림"],
    "longitudinal_vehicle" => ["제동력 [N]; 경사 [%]; 바람 [m/s]"],
    "machine_mechanical_power" => ["전력"],
    "moisture_source_ma" => ["수증기 유량 [kg/s]; 온도 [K]"],
    "mosfet_ideal_switching" => ["게이트 [V]"],
    "motor_drive" => ["토크 요구 [N·m]"],
    "one_quadrant_chopper" => ["게이트 [V]"],
    "partially_filled_pipe_il" => ["바깥 액위 [m]"],
    "partially_filled_pipe_tl" => ["바깥 액위 [m]"],
    "photodiode" => ["복사 조도 [W/m²]"],
    "piston" => ["스로틀"],
    "piston_engine" => ["스로틀"],
    "potentiometer" => ["와이퍼 위치"],
    "pressure_source_2p" => PRESSURE_SOURCE_INPUT,
    "pressure_source_g" => PRESSURE_SOURCE_INPUT,
    "pressure_source_il" => PRESSURE_SOURCE_INPUT,
    "pressure_source_ma" => PRESSURE_SOURCE_INPUT,
    "pressure_source_tl" => PRESSURE_SOURCE_INPUT,
    "proximity_sensor" => ["반지름 방향 거리 [m]; 수직 거리 [m]"],
    "ps_sensor" => ["신호"],
    "push_pull_output" => ["제어"],
    "relative_angle_actuator_ab" => ["각 [rad]"],
    "rolling_resistance" => ["수직력 [N]"],
    "rotating_channel_il" => ["각속도 [rad/s]"],
    "rotating_cylinder_force_il" => ["각속도 [rad/s]"],
    "rotating_single_acting_actuator_il" => ["각속도 [rad/s]"],
    "rotational_friction_ab" => ["법선력 [N]"],
    "rotational_multibody_interface" => ["각속도 [rad/s]"],
    "rotational_velocity_noise_source" => ["세기 밀도 [(rad/s)²/Hz]"],
    "semiconductor_switch_selector" => ["게이트 [V]"],
    "simple_gear_variable_efficiency" => ["효율"],
    "solar_cell" => ["일사량 [W/m²]"],
    "spdt_switch" => ["제어"],
    "spdt_switch_three_phase" => ["제어"],
    "specific_dissipation_heat_exchanger_g" => DISSIPATION_SIDE_2,
    "specific_dissipation_heat_exchanger_tl" => DISSIPATION_SIDE_2,
    "specific_dissipation_heat_transfer" => ["비열 1 [kJ/(kg·K)]; 질량 유량 1 [kg/s]; 비열 2 [kJ/(kg·K)]; 질량 유량 2 [kg/s]"],
    "spmt_switch" => ["던짐 번호"],
    "spst_switch_three_phase" => ["제어"],
    "strain_gauge" => ["변형률"],
    "switch" => ["제어"],
    "tank_il" => ["압력 [Pa]"],
    "tank_tl" => ["압력 [Pa]"],
    "tap_changing_transformer" => ["탭 제어"],
    "three_axle_vehicle_body" => ["바람 [m/s]; 경사각 [rad]"],
    "three_level_converter_three_phase" => ["게이트 * [V]"],
    "thyristor_piecewise_linear" => ["게이트 [V]"],
    "torque_actuator_ab" => ["토크 [N·m]"],
    "torque_noise_source" => ["세기 밀도 [(N·m)²/Hz]"],
    "trace_gas_source_ma" => ["미량 기체 유량 [kg/s]; 온도 [K]"],
    "translational_friction_pb" => ["법선력 [N]"],
    "translational_multibody_interface" => ["속도 [m/s]"],
    "translational_velocity_actuator_pb" => ["속도 [m/s]"],
    "translational_velocity_noise_source" => ["세기 밀도 [(m/s)²/Hz]"],
    "transmission" => ["기어 선택"],
    "two_quadrant_chopper" => ["게이트 * [V]"],
    "universal_joint" => ["굽힘각 [rad]"],
    "valve_plate_orifice_il" => ["회전각 [rad]"],
    "variable_area_hydraulic_orifice" => ["면적 [m²]"],
    "variable_capacitor" => ["정전 용량 [F]"],
    "variable_displacement_motor_il" => ["용량 [m³/rad]", "용량 [m³/rad]; 손실 1; 손실 2"],
    "variable_displacement_motor_tl" => ["용량 [m³/rad]", "용량 [m³/rad]; 손실 1; 손실 2"],
    "variable_displacement_pump_il" => ["용량 [m³/rad]", "용량 [m³/rad]; 손실 1; 손실 2"],
    "variable_displacement_pump_tl" => ["용량 [m³/rad]", "용량 [m³/rad]; 손실 1; 손실 2"],
    "variable_hydraulic_chamber" => ["체적 [m³]"],
    "variable_inductor" => ["인덕턴스 [H]"],
    "variable_inertia" => ["관성 [kg·m²]"],
    "variable_load_lagging_three_phase" => ["유효 전력 [W]; 무효 전력 [var]"],
    "variable_load_three_phase" => ["유효 전력 [W]"],
    "variable_mass" => ["질량 [kg]"],
    "variable_ratio_transmission" => ["기어비"],
    "variable_reluctance" => ["간격 [m]"],
    "variable_resistor" => ["저항 [Ω]"],
    "variable_rotational_damper" => ["감쇠 [N·m·s/rad]"],
    "variable_rotational_spring" => ["강성 [N·m/rad]"],
    "variable_thermal_resistance" => ["열저항 [K/W]"],
    "variable_translational_damper" => ["감쇠 [N·s/m]"],
    "variable_translational_spring" => ["강성 [N/m]"],
    "vehicle_body" => ["바람 [m/s]; 경사각 [rad]"],
    "wind_turbine" => ["풍속 [m/s]"],
    "wind_turbine_mechanical" => ["풍속 [m/s]; 날개각 [°]"],
)

const HEAT_FLOW_OUTPUT = ["열유량 [W]"]
const HEAT_CAPACITY_OUTPUTS = ["열용량 흐름률 [W/K]; 열전달 계수 [W/(m²·K)]"]
const DISSIPATION_OUTPUTS = ["비열 [kJ/(kg·K)]; 질량 유량 [kg/s]"]
const TWO_SIDE_HEAT_OUTPUTS = ["쪽 1 열유량 [W]; 쪽 2 열유량 [W]"]
const EXTERNAL_PART_OUTPUTS = "질량 유량 [kg/s]; 온도 A [K]; 온도 B [K]; 압력 A [Pa]; 압력 B [Pa]; 열유량 [W]"
const MOIST_AIR_OUTPUTS = "응축 유량 [kg/s]; 압력 [Pa]; 온도 [K]; 상대 습도; 비습; 수증기 몰분율; 습도비; 미량 기체 질량분율; 미량 기체 몰분율; 물방울 비"
const VOLUME_AND_LEVEL = "액체 부피 [m³]; 액위 [m]"

# 두 부품의 출력을 이은 것: 이름 앞에 어느 쪽인지 적는다.
prefixed_signals(signals::String, prefixes) = join([string(prefix, " ", strip(item)) for prefix in prefixes for item in split(signals, ';')], "; ")

const COMPONENT_OUTPUTS = Dict{String, Vector{String}}(
    "air_intake" => ["흡기 압력 [Pa]"],
    "battery_active_interface" => ["전압 [V]; 전류 [A]; 충전 중", "전압 [V]; 전류 [A]; 충전 중; 충전 상태",
        "전압 [V]; 전류 [A]; 충전 중; 충전 상태; 온도 [K]"],
    "battery_edge_cooling" => [prefixed_signals(EXTERNAL_PART_OUTPUTS, ("부품 1", "부품 2"))],
    "battery_electrical" => ["남은 전하 [C]"],
    "battery_flat_channels" => [prefixed_signals(EXTERNAL_PART_OUTPUTS, ("부품 1", "부품 2"))],
    "battery_parallel_channels" => [prefixed_signals(EXTERNAL_PART_OUTPUTS, ("부품 1", "부품 2"))],
    "battery_passive_balancing_interface" => ["전압 * [V]"],
    "battery_passive_interface" => ["전압 [V]", "전압 [V]; 전류 [A]"],
    "constant_volume_chamber_ma" => [MOIST_AIR_OUTPUTS],
    "crankshaft" => ["크랭크각 [°]; 각속도 [rad/s]"],
    "current_sensor" => ["전류 [A]"],
    "current_sensor_three_phase" => ["전류 a [A]; 전류 b [A]; 전류 c [A]"],
    "current_voltage_sensor_three_phase" => ["전류 a [A]; 전류 b [A]; 전류 c [A]; 전압 a [V]; 전압 b [V]; 전압 c [V]"],
    "double_acting_actuator_ma" => [prefixed_signals(MOIST_AIR_OUTPUTS, ("A실", "B실"))],
    "double_sided_synchronizer" => ["도그 A; 원뿔 A; 도그 B; 원뿔 B"],
    "exhaust_manifold_thermal" => ["배기 온도 [K]"],
    "external_part_tl" => [EXTERNAL_PART_OUTPUTS],
    "fault" => ["고장 상태"],
    "fault_three_phase" => ["고장 상태"],
    "flow_rate_sensor_il" => ["질량 유량 [kg/s]", "질량 유량 [kg/s]; 부피 유량 [m³/s]"],
    "flux_sensor" => ["자속 [Wb]"],
    "force_sensor" => ["힘 [N]"],
    "force_sensor_pb" => ["힘 [N]"],
    "fundamental_friction_clutch" => ["미끄럼 [rad/s]; 방향"],
    "tire_magic_formula" => ["미끄럼"],
    "generic_engine" => ["연료 소비율 [kg/s]; 일률 [W]"],
    "hall_effect_rotary_encoder" => ["각 [rad]"],
    "heat_exchanger_g" => HEAT_FLOW_OUTPUT,
    "heat_exchanger_g_g" => TWO_SIDE_HEAT_OUTPUTS,
    "heat_exchanger_g_tl" => TWO_SIDE_HEAT_OUTPUTS,
    "heat_exchanger_interface_g" => HEAT_CAPACITY_OUTPUTS,
    "heat_exchanger_interface_tl" => HEAT_CAPACITY_OUTPUTS,
    "heat_exchanger_tl" => HEAT_FLOW_OUTPUT,
    "heat_exchanger_tl_tl" => TWO_SIDE_HEAT_OUTPUTS,
    "heat_flow_rate_sensor" => ["열유량 [W]"],
    "hydraulic_flow_rate_sensor" => ["부피 유량 [m³/s]; 질량 유량 [kg/s]"],
    "hydraulic_pressure_sensor" => ["압력 차 [Pa]"],
    "ignition_trigger" => ["점화 *"],
    "inductive_rotor_position_sensor" => ["각 [rad]"],
    "light_emitting_diode" => ["광 출력 [W]"],
    "line_voltage_sensor_three_phase" => ["전압 ab [V]; 전압 bc [V]; 전압 ca [V]"],
    "longitudinal_vehicle" => ["차속 [m/s]", "차속 [m/s]; 가속도 [g]"],
    "mach_number_sensor_g" => ["마하수"],
    "mmf_sensor" => ["기자력 [A]"],
    "moisture_separator_ma" => ["제거한 수증기 [kg/s]; 제거한 물방울 [kg/s]"],
    "motor_drive" => ["각속도 [rad/s]"],
    "partially_filled_pipe_il" => ["관 수위 [m]"],
    "partially_filled_pipe_tl" => ["관 수위 [m]"],
    "phase_voltage_sensor_three_phase" => ["전압 a [V]; 전압 b [V]; 전압 c [V]"],
    "pipe_ma" => [MOIST_AIR_OUTPUTS],
    "power_sensor" => ["전력 [W]"],
    "power_sensor_three_phase" => ["유효 전력 [W]; 무효 전력 [var]"],
    "pressure_sensor_il" => ["압력 [Pa]"],
    "road_profile" => ["경사각 [rad]"],
    "rotational_mechanical_converter_ma" => [MOIST_AIR_OUTPUTS],
    "rotational_motion_sensor" => ["각속도 [rad/s]; 각 [rad]"],
    "rotational_multibody_interface" => ["토크 [N·m]"],
    "rotational_power_sensor" => ["일률 [W]"],
    "single_acting_actuator_ma" => [MOIST_AIR_OUTPUTS],
    "specific_dissipation_heat_exchanger_g" => HEAT_FLOW_OUTPUT,
    "specific_dissipation_heat_exchanger_g_g" => TWO_SIDE_HEAT_OUTPUTS,
    "specific_dissipation_heat_exchanger_g_tl" => TWO_SIDE_HEAT_OUTPUTS,
    "specific_dissipation_heat_exchanger_interface_g" => DISSIPATION_OUTPUTS,
    "specific_dissipation_heat_exchanger_interface_tl" => DISSIPATION_OUTPUTS,
    "specific_dissipation_heat_exchanger_tl" => HEAT_FLOW_OUTPUT,
    "specific_dissipation_heat_exchanger_tl_tl" => TWO_SIDE_HEAT_OUTPUTS,
    "synchronizer" => ["도그 상태; 원뿔 상태"],
    "system_level_heat_exchanger_g_g" => TWO_SIDE_HEAT_OUTPUTS,
    "system_level_heat_exchanger_tl_g" => TWO_SIDE_HEAT_OUTPUTS,
    "system_level_heat_exchanger_tl_tl" => TWO_SIDE_HEAT_OUTPUTS,
    "table_battery" => ["충전 상태"],
    "tank_g_il" => [VOLUME_AND_LEVEL],
    "tank_g_tl" => [VOLUME_AND_LEVEL],
    "tank_il" => [VOLUME_AND_LEVEL],
    "tank_tl" => [VOLUME_AND_LEVEL * "; 온도 [K]"],
    "temperature_sensor" => ["온도 차 [K]"],
    "three_axle_vehicle_body" => ["차속 [m/s]; 앞축 수직력 [N]; 가운데축 수직력 [N]; 뒤축 수직력 [N]"],
    "torque_sensor" => ["토크 [N·m]"],
    "torque_sensor_ab" => ["토크 [N·m]"],
    "translational_mechanical_converter_ma" => [MOIST_AIR_OUTPUTS],
    "translational_motion_sensor" => ["속도 [m/s]; 위치 [m]"],
    "translational_multibody_interface" => ["힘 [N]"],
    "translational_power_sensor" => ["일률 [W]"],
    "vapor_quality_sensor_2p" => ["증기 분율"],
    "vehicle_body" => ["차속 [m/s]; 뒤축 수직력 [N]; 앞축 수직력 [N]"],
    "voltage_sensor" => ["전압 [V]"],
)

# 켠 양만 이 차례로 내는 센서. 부품의 `measures`가 켠 것을 표시한다.
const FLOW_MEASURES = "질량 유량 [kg/s]; 부피 유량 [m³/s]; 에너지 유량 [W]"
const TRANSPORT_MEASURES = "점성 계수 [Pa·s]; 동점성 계수 [m²/s]; 열전도도 [W/(m·K)]; 프란틀 수"
const GAS_MEASURES = "비엔탈피 [J/kg]; 밀도 [kg/m³]; 비열 [J/(kg·K)]; 비엔트로피 [J/(kg·K)]"
const MEASURED_OUTPUTS = Dict{String, String}(
    "flow_rate_sensor_2p" => FLOW_MEASURES,
    "flow_rate_sensor_g" => FLOW_MEASURES,
    "flow_rate_sensor_ma" => FLOW_MEASURES * "; 수증기 유량 [kg/s]",
    "flow_rate_sensor_tl" => FLOW_MEASURES,
    "liquid_properties_sensor_il" => "밀도 [kg/m³]; 체적 탄성 계수 [Pa]; 공기 비; 점성 계수 [Pa·s]; 동점성 계수 [m²/s]",
    "pressure_internal_energy_sensor_2p" => "압력 [Pa]; 온도 [K]; 비내부 에너지 [J/kg]",
    "thermodynamic_properties_sensor_2p" => "온도 [K]; 비엔탈피 [J/kg]; 밀도 [kg/m³]; 비체적 [m³/kg]; 비엔트로피 [J/(kg·K)]",
    "thermodynamic_properties_sensor_g" => GAS_MEASURES,
    "thermodynamic_properties_sensor_ma" => GAS_MEASURES,
    "thermodynamic_properties_sensor_tl" => "비내부 에너지 [J/kg]; 밀도 [kg/m³]; 비열 [J/(kg·K)]",
    "transport_properties_sensor_2p" => TRANSPORT_MEASURES,
    "transport_properties_sensor_g" => TRANSPORT_MEASURES,
    "transport_properties_sensor_ma" => TRANSPORT_MEASURES,
    "transport_properties_sensor_tl" => TRANSPORT_MEASURES,
)

# 부품의 참·거짓 칸으로 켜는 입력과 출력. 칸이 참이면 이 차례로 신호가 하나씩 있다.
const FLAGGED_INPUTS = [:pressure_input => "압력 [Pa]", :temperature_input => "온도 [K]", :humidity_input => "습도",
    :displacement_input => "변위", :variable_area => "면적 [m²]", :elevation_input => "높이 차 [m]",
    :gravity_input => "중력 가속도 [m/s²]"]
const FLAGGED_OUTPUTS = Dict{String, Vector{Pair{Symbol, String}}}(
    "moisture_trace_gas_sensor_ma" => [:humidity => "습도", :trace_gas => "미량 기체", :water_droplets => "물방울"],
    "pressure_temperature_sensor_g" => [:pressure => "압력 [Pa]", :temperature => "온도 [K]"],
    "pressure_temperature_sensor_ma" => [:pressure => "압력 [Pa]", :temperature => "온도 [K]"],
    "pressure_temperature_sensor_tl" => [:pressure => "압력 [Pa]", :temperature => "온도 [K]"],
    "rotational_motion_sensor_ab" => [:velocity => "각속도 [rad/s]", :angle => "각 [rad]"],
    "translational_motion_sensor_pb" => [:velocity => "속도 [m/s]", :position => "위치 [m]"],
)

"표의 글 하나를 이름과 단위로 나눈다. 끝이 `*`인 이름은 `count`개로 늘린다."
function parse_signals(text::String, count::Int)
    signals = Pair{String, String}[]
    for item in split(text, ';')
        parts = match(r"^\s*(.*?)\s*(?:\[(.*)\])?\s*$", item)
        name = String(parts.captures[1])
        unit = parts.captures[2] === nothing ? "" : String(parts.captures[2])
        if occursin('*', name)
            for number in 1:count
                push!(signals, replace(name, "*" => string(number)) => unit)
            end
        else
            push!(signals, name => unit)
        end
    end
    return signals
end

# 신호의 수가 맞는 목록. 없으면 번호만 매기고, 하나뿐이면 번호도 없다.
function matching_signals(texts::Vector{String}, count::Int, plain_name::String)
    for text in filter(!isempty, texts)
        signals = parse_signals(text, count)
        if length(signals) == count
            return signals
        end
    end
    if count == 1
        return [plain_name => ""]
    end
    return [("$plain_name $number" => "") for number in 1:count]
end

function component_input_names(type::String, @nospecialize(component), count::Int)
    if count == 0
        return Pair{String, String}[]
    end
    texts = special_input_names(type, component, count)
    if isempty(texts)
        texts = haskey(COMPONENT_INPUTS, type) ? COMPONENT_INPUTS[type] : [join(flagged_signals(component, FLAGGED_INPUTS), "; ")]
    end
    return matching_signals(texts, count, "입력")
end

# 미량 기체와 물방울이 있는 습공기 부품. 이름은 바탕 습공기 부품의 것이고 저장조에만 입력이 더 있다.
function component_input_names(type::String, @nospecialize(component::NuriNetwork.MixtureComponent), count::Int)
    settings = getfield(component, :settings)
    added = [text for (key, text) in ((:trace_gas_input, "미량 기체"), (:droplet_input, "물방울 비"))
        if get(settings, key, false)]
    names = component_input_names(type, getfield(component, :base), count - length(added))
    return [names; [text => "" for text in added]]
end

# 선택지에 따라 입력의 수는 같고 뜻이 다른 부품. 해당하지 않으면 빈 목록이다.
function special_input_names(type::String, @nospecialize(component), count::Int)
    if startswith(type, "flow_rate_source_")
        return [getfield(component, :volumetric) ? "부피 유량 [m³/s]" : "질량 유량 [kg/s]"]
    elseif type == "average_value_dcdc_converter"
        controls = Dict(:duty_cycle => "듀티비", :current_reference => "전류 요구 [A]", :voltage_reference => "전압 요구 [V]")
        return [controls[getfield(component, :control)]]
    elseif type == "battery_cycler"
        configurations = Dict(:galvanostat => "전류 [A]", :potentiostat => "전압 [V]", :cycler => "전류 [A]; 전압 [V]; 동작 선택")
        return [configurations[getfield(component, :configuration)]]
    elseif type == "controlled_source_three_phase"
        unit = getfield(component, :voltage) ? "V" : "A"
        return [getfield(component, :sinusoidal) ? "크기 [$unit]; 위상 [rad]" : "상 a [$unit]; 상 b [$unit]; 상 c [$unit]"]
    elseif type == "fuel_cell_equivalent_circuit"
        moisture = count >= 2 ? "양극 수분; 음극 수분" : ""
        return [join(filter(!isempty, [moisture, isodd(count) ? "온도 [K]" : ""]), "; ")]
    elseif type == "ignition_trigger"
        return ["점화 스위치; " * join(["크랭크각 $number [°]" for number in 1:count - 2], "; ") * "; 점화 진각 [°]"]
    elseif type == "dog_clutch"
        return [uses_shift_position(component) ? "변속 위치 [m]" : "맞물림 명령"]
    elseif startswith(type, "fixed_displacement_") && count == 2
        return ["손실 1; 손실 2"]
    elseif startswith(type, "rotational_mechanical_converter_")
        return ["회전각 [rad]"]
    elseif startswith(type, "translational_mechanical_converter_")
        return ["변위 [m]"]
    end
    return String[]
end

# Two-mode 도그 클러치만 위치 대신 논리 신호 (0이나 1)를 받을 수 있다.
uses_shift_position(@nospecialize(component)) = !isa(component, NuriNetwork.DogClutch) || component.position_linkage

function flagged_signals(@nospecialize(component), flags)
    found = String[]
    for (field, text) in flags
        if hasfield(typeof(component), field) && isequal(getfield(component, field), true)
            push!(found, text)
        end
    end
    return found
end

function component_output_names(type::String, @nospecialize(component), count::Int)
    if count == 0
        return Pair{String, String}[]
    elseif type == "battery_equivalent_circuit"
        outputs = ["충전 상태" => "", "표 조회 온도" => "K", "남은 전하" => "C"]
        for k in 1:getfield(component, :rc_pairs)
            push!(outputs, "분극 전압 $k" => "V")
        end
        append!(outputs, ["충전 전류" => "A", "단자 전압" => "V", "개방 전압" => "V", "비가역 발열" => "W",
            "가역 발열" => "W", "전체 발열" => "W"])
        if getfield(component, :thermal_model) == :lumped
            append!(outputs, ["유입 열유량" => "W", "열에너지 변화율" => "W"])
        end
        return outputs
    elseif haskey(MEASURED_OUTPUTS, type)
        measures = getfield(component, :measures)
        items = split(MEASURED_OUTPUTS[type], ';')
        enabled = [String(items[position]) for position in eachindex(items) if getfield(measures, position)]
        return matching_signals([join(enabled, ";")], count, "출력")
    elseif haskey(FLAGGED_OUTPUTS, type)
        return matching_signals([join(flagged_signals(component, FLAGGED_OUTPUTS[type]), "; ")], count, "출력")
    end
    return matching_signals(special_output_names(type, component, count), count, "출력")
end

# 미량 기체와 물방울이 있는 습공기 부품. 유량 센서에만 출력이 더 있다.
function component_output_names(type::String, @nospecialize(component::NuriNetwork.MixtureComponent), count::Int)
    if type == "flow_rate_sensor_ma"
        items = split(MEASURED_OUTPUTS[type] * "; 미량 기체 유량 [kg/s]; 물방울 유량 [kg/s]", ';')
        measures = getfield(component, :settings).measures
        enabled = [String(items[position]) for position in eachindex(items) if measures[position]]
        return matching_signals([join(enabled, ";")], count, "출력")
    end
    return component_output_names(type, getfield(component, :base), count)
end

# 선택지에 따라 출력의 뜻이 다른 부품.
function special_output_names(type::String, @nospecialize(component), count::Int)
    if type == "dog_clutch"
        return [uses_shift_position(component) ? "변속 위치 [m]" : "맞물림 상태"]
    end
    if type == "saturation_properties_sensor_2p"
        return [saturation_output_names(component)]
    elseif type == "flow_rate_sensor_il" && getfield(component, :sensor_type) === :volumetric
        return ["부피 유량 [m³/s]"]
    elseif type == "fuel_cell_equivalent_circuit"
        return ["전류 [A]; 막 저항 [Ω]; " * join(["막 함수율 $number" for number in 1:count - 2], "; ")]
    elseif type == "crankshaft" && count > 2
        return [join(["크랭크각 $number [°]" for number in 1:count - 1], "; ") * "; 각속도 [rad/s]"]
    end
    return get(COMPONENT_OUTPUTS, type, String[])
end

# 켠 묶음마다 포화 액체와 포화 증기의 값이 하나씩 있다.
function saturation_output_names(@nospecialize(component))
    groups = String[]
    if getfield(component, :temperature_measure)
        push!(groups, "온도 [K]")
    end
    if getfield(component, :pressure_measure)
        push!(groups, "압력 [Pa]")
    end
    energies = Dict(:internal_energy => "비내부 에너지 [J/kg]", :enthalpy => "비엔탈피 [J/kg]")
    if haskey(energies, getfield(component, :energy_measure))
        push!(groups, energies[getfield(component, :energy_measure)])
    end
    densities = Dict(:specific_volume => "비체적 [m³/kg]", :density => "밀도 [kg/m³]")
    if haskey(densities, getfield(component, :density_measure))
        push!(groups, densities[getfield(component, :density_measure)])
    end
    return join([string(phase, " ", group) for group in groups for phase in ("포화 액체", "포화 증기")], "; ")
end

# ---- 신호 블록 ----

const SIGNAL_INPUTS = Dict{String, Vector{String}}(
    "abs" => ["신호"],
    "divide" => ["분자; 분모"],
    "hit_crossing" => ["신호"],
    "integrator" => ["신호", "신호; 재설정", "신호; 재설정; 처음값"],
    "limited_second_order_integrator" => ["가속도 [m/s²]; 되튐 속도 [m/s]"],
    "ps_switch" => ["첫째; 제어; 둘째"],
    "measurement_selector_ma" => ["압력 [Pa]; 온도 [K]; 상대 습도; 비습; 수증기 몰분율; 습도비; 미량 기체 질량분율; 미량 기체 몰분율; 물방울 비"],
    "relay" => ["신호"],
    "sample_hold" => ["신호; 트리거"],
    "switch" => ["첫째; 제어; 둘째"],
    "transfer_function" => ["신호", "신호; 재설정", "신호; 재설정; 처음값"],
    "variable_delay" => ["신호; 지연 [s]; 처음 기록"],
)

const SIGNAL_OUTPUTS = Dict{String, Vector{String}}(
    "harmonic_amplitude_phase_estimator" => ["크기; 위상 [rad]"],
    "harmonic_real_imaginary_estimator" => ["실수부; 허수부"],
    "limited_second_order_integrator" => ["위치 [m]; 속도 [m/s]"],
    "measurement_selector_ma" => ["압력 [Pa]; 온도 [K]; 습도; 미량 기체; 물방울 비"],
)

const ROPE_PENDULUM_OUTPUTS = "각 [rad]; 각속도 [rad/s]; 가로 위치 [m]; 세로 위치 [m]; 아래 기준 각 [rad]; 줄 힘 [N]; 느슨함 [m²]; 흔들림 중"

function signal_input_names(type::String, @nospecialize(block), count::Int)
    if type in ("integrator", "transfer_function") && count == 2 && getfield(block, :external)
        return ["신호" => "", "처음값" => ""]
    elseif type == "heat_rod"
        return ["왼쪽 끝 온도" => "K", "오른쪽 끝 온도" => "K"]
    elseif type == "thermal_network"
        return thermal_input_names(block, count)
    end
    return matching_signals(get(SIGNAL_INPUTS, type, String[]), count, "입력")
end

function signal_output_names(type::String, @nospecialize(block), count::Int)
    if type == "thermal_network"
        return thermal_output_names(block, count)
    elseif type == "heat_rod"
        outputs = ["왼쪽 유입 열유량" => "W", "오른쪽 유출 열유량" => "W"]
        for i in 1:(count - 2)
            push!(outputs, "셀 $(i) 온도" => "K")
        end
        return outputs
    elseif type == "rope_pendulum"
        return parse_signals(ROPE_PENDULUM_OUTPUTS, count)
    end
    return matching_signals(get(SIGNAL_OUTPUTS, type, String[]), count, "출력")
end

# 제어 열원과 제어 온도원이 놓인 차례의 입력. 이름은 이어진 절점의 이름을 쓴다.
function thermal_input_names(@nospecialize(block), count::Int)
    nodes = block.network.nodes
    signals = [string(nodes[node], is_temperature ? " 온도" : " 열유량") => (is_temperature ? "K" : "W")
               for (node, is_temperature) in zip(block.input_nodes, block.input_is_temperature)]
    return length(signals) == count ? signals : matching_signals(String[], count, "입력")
end

function thermal_output_names(@nospecialize(block), count::Int)
    network = block.network
    signals = Pair{String, String}[]
    for output in network.outputs
        if hasfield(typeof(output), :node)
            push!(signals, "$(network.nodes[output.node]) 온도" => "K")
        else
            push!(signals, "$(network.connections[output.component].name) 열유량" => "W")
        end
    end
    return length(signals) == count ? signals : matching_signals(String[], count, "출력")
end
