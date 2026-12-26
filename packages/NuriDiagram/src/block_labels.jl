# 화면에 쓰는 블록의 이름. 흔한 블록은 한국어 이름을 적고, 나머지는 종류 이름을 읽기 좋게 바꾼다.

# 유체 분야마다 있는 부품의 끝말. `pipe_il`은 "관 (IL)"이다.
const DOMAIN_SUFFIXES = ["_2p" => "2P", "_il" => "IL", "_tl" => "TL", "_ma" => "MA", "_g" => "G", "_ab" => "각도 기반", "_pb" => "위치 기반"]

const KOREAN_LABELS = Dict{String, String}(
    # 신호
    "abs" => "절댓값", "bias" => "더하기 상수", "ceil" => "올림", "concatenate" => "행렬 붙이기", "constant" => "상수",
    "constant_delay" => "시간 지연", "constant_offset_estimator" => "평균값 추정", "counter" => "계수기", "dead_zone" => "불감대",
    "divide" => "나누기", "dot_product" => "내적", "fix" => "0 쪽 자르기", "floor" => "내림", "gain" => "이득",
    "harmonic_amplitude_phase_estimator" => "고조파 크기·위상", "harmonic_real_imaginary_estimator" => "고조파 실수·허수",
    "hit_crossing" => "0 교차 기록", "integrator" => "적분기", "limited_second_order_integrator" => "한계가 있는 2차 적분기",
    "math_function" => "수학 함수", "max" => "큰 값", "measurement_selector" => "측정값 고르기", "min" => "작은 값", "product" => "곱하기",
    "ps_lookup_table_1d" => "1차원 표", "ps_lookup_table_2d" => "2차원 표", "ps_lookup_table_3d" => "3차원 표",
    "ps_lookup_table_4d" => "4차원 표", "ps_scattered_lookup_table_2d" => "흩어진 점의 표 (2차원)",
    "ps_scattered_lookup_table_3d" => "흩어진 점의 표 (3차원)", "ps_switch" => "신호 고르기 (이상)", "ramp" => "경사 신호",
    "random_number" => "정규 난수", "repeating_sequence" => "되풀이 신호", "rms_estimator" => "실효값 추정", "rope_pendulum" => "줄 진자",
    "round" => "반올림", "sample_hold" => "표본 유지", "discrete_state_space" => "이산 상태 공간", "relay" => "계전기 (신호)", "saturation" => "포화", "selector" => "신호 골라내기", "sign" => "부호",
    "signal_specification" => "그대로 지나기", "sine_wave" => "사인파", "state_space" => "상태 공간", "step" => "계단 신호", "sum" => "더하기",
    "sum_of_elements" => "원소의 합", "terminator" => "신호 끝", "thermal_network" => "열 회로망", "three_element_demux" => "벡터 나누기",
    "toggle" => "0·1 바꾸기", "transfer_function" => "전달 함수", "uniform_random_number" => "고른 난수", "variable_delay" => "가변 지연",
    "vector_norm" => "벡터 길이",
    # 전기
    "equation_component" => "식 부품",
    "resistor" => "저항", "capacitor" => "축전기", "inductor" => "인덕터", "electrical_reference" => "접지", "switch" => "스위치",
    "dc_voltage_source" => "직류 전압원", "ac_voltage_source" => "교류 전압원", "dc_current_source" => "직류 전류원",
    "ac_current_source" => "교류 전류원", "controlled_voltage_source" => "제어 전압원", "controlled_current_source" => "제어 전류원",
    "voltage_sensor" => "전압 센서", "current_sensor" => "전류 센서", "power_sensor" => "전력 센서", "diode" => "다이오드",
    "ideal_transformer" => "이상 변압기", "gyrator" => "자이레이터", "mutual_inductor" => "상호 인덕터", "op_amp" => "연산 증폭기",
    "open_circuit" => "열린 끝", "infinite_resistance" => "무한 저항", "variable_resistor" => "가변 저항", "variable_capacitor" => "가변 축전기",
    "variable_inductor" => "가변 인덕터", "potentiometer" => "가변 저항기 (분압)", "fuse" => "퓨즈", "circuit_breaker" => "차단기",
    "thermistor" => "서미스터", "ptc_thermistor" => "PTC 서미스터", "thermocouple" => "열전대", "varistor" => "배리스터", "supercapacitor" => "슈퍼커패시터",
    "memristor" => "멤리스터", "incandescent_lamp" => "백열전구", "crystal" => "수정 진동자", "strain_gauge" => "변형률 게이지",
    "current_limiter" => "전류 제한기", "spst_relay" => "계전기 (SPST)", "spdt_relay" => "계전기 (SPDT)", "spdt_switch" => "전환 스위치 (SPDT)",
    "transmission_line" => "전송선", "cable" => "케이블", "sine_voltage_source" => "사인 전압원", "pulse_voltage_source" => "펄스 전압원",
    "sine_current_source" => "사인 전류원", "pulse_current_source" => "펄스 전류원", "diode_electrical" => "다이오드 (Electrical)",
    "voltage_controlled_voltage_source" => "전압 제어 전압원", "voltage_controlled_current_source" => "전압 제어 전류원",
    "current_controlled_voltage_source" => "전류 제어 전압원", "current_controlled_current_source" => "전류 제어 전류원",
    "light_emitting_diode" => "발광 다이오드", "photodiode" => "포토다이오드", "optocoupler" => "광결합기", "solar_cell" => "태양 전지",
    "n_channel_mosfet" => "N채널 MOSFET", "p_channel_mosfet" => "P채널 MOSFET", "npn_bipolar_transistor" => "NPN 트랜지스터",
    "pnp_bipolar_transistor" => "PNP 트랜지스터", "n_channel_jfet" => "N채널 JFET", "p_channel_jfet" => "P채널 JFET", "gto" => "GTO",
    "ideal_semiconductor_switch" => "이상 반도체 스위치", "gate_driver" => "게이트 구동기", "half_bridge_driver" => "하프 브리지 구동기",
    "h_bridge" => "H 브리지", "buck_converter" => "벅 컨버터", "boost_converter" => "부스트 컨버터", "buck_boost_converter" => "벅-부스트 컨버터",
    "bidirectional_dc_dc_converter" => "양방향 DC-DC 컨버터", "converter_three_phase" => "3상 컨버터", "rectifier_three_phase" => "3상 정류기",
    "average_value_inverter" => "인버터 (평균값)", "average_value_rectifier" => "정류기 (평균값)", "average_value_chopper" => "초퍼 (평균값)",
    "average_value_dcdc_converter" => "DC-DC 컨버터 (평균값)", "one_quadrant_chopper" => "1사분면 초퍼",
    "two_quadrant_chopper" => "2사분면 초퍼", "four_quadrant_chopper" => "4사분면 초퍼",
    "three_phase_load" => "3상 부하", "rlc_three_phase" => "3상 RLC", "voltage_source_three_phase" => "3상 전압원",
    "current_source_three_phase" => "3상 전류원", "current_sensor_three_phase" => "3상 전류 센서", "power_sensor_three_phase" => "3상 전력 센서",
    "phase_voltage_sensor_three_phase" => "3상 상전압 센서", "line_voltage_sensor_three_phase" => "3상 선간 전압 센서",
    "current_voltage_sensor_three_phase" => "3상 전류·전압 센서", "circuit_breaker_three_phase" => "3상 차단기",
    "transmission_line_three_phase" => "3상 송전선", "two_winding_transformer_three_phase" => "3상 2권선 변압기",
    "battery_electrical" => "배터리", "table_battery" => "배터리 (표)", "battery_equivalent_circuit" => "배터리 (등가 회로)",
    "battery_single_particle" => "배터리 (단일 입자)", "battery_system_level" => "배터리 (시스템 수준)", "battery_charger" => "배터리 충전기",
    "battery_discharger" => "배터리 방전기", "battery_cycler" => "배터리 충방전기", "fuel_cell_equivalent_circuit" => "연료 전지",
    "battery_parallel_channels" => "배터리 냉각판 (나란한 유로)", "battery_flat_channels" => "배터리 냉각판 (넓은 유로)",
    "battery_edge_cooling" => "배터리 냉각판 (가장자리)",
    "dc_motor" => "직류 전동기", "shunt_motor" => "분권 전동기", "compound_motor" => "복권 전동기", "universal_motor" => "만능 전동기",
    "bldc" => "BLDC 전동기", "pmsm" => "영구 자석 동기기", "stepper_motor" => "스텝 모터", "synchronous_reluctance_machine" => "동기 릴럭턴스 기계",
    "switched_reluctance_machine" => "스위치드 릴럭턴스 기계", "induction_machine_squirrel_cage" => "유도기 (농형)",
    "induction_machine_wound_rotor" => "유도기 (권선형)", "motor_drive" => "전동기와 구동기", "solenoid" => "솔레노이드",
    "rotational_electromechanical_converter" => "전기-회전 변환기", "translational_electromechanical_converter" => "전기-직선 변환기",
    # 기계
    "mass" => "질량", "translational_spring" => "스프링", "translational_damper" => "댐퍼", "translational_friction" => "직선 마찰",
    "translational_hard_stop" => "직선 멈춤", "translational_free_end" => "직선 자유단", "translational_inerter" => "직선 이너터",
    "translational_motion_sensor" => "직선 운동 센서", "force_sensor" => "힘 센서", "controlled_force_source" => "제어 힘원",
    "controlled_velocity_source" => "제어 속도원", "lever" => "지렛대", "inertia" => "관성", "rotational_spring" => "비틀림 스프링",
    "rotational_damper" => "회전 댐퍼", "rotational_friction" => "회전 마찰", "rotational_hard_stop" => "회전 멈춤",
    "rotational_free_end" => "회전 자유단", "rotational_inerter" => "회전 이너터", "rotational_motion_sensor" => "회전 운동 센서",
    "torque_sensor" => "토크 센서", "controlled_torque_source" => "제어 토크원", "controlled_angular_velocity_source" => "제어 각속도원",
    "gear_box" => "기어 상자", "wheel_and_axle" => "바퀴와 축", "slider_crank" => "슬라이더 크랭크", "simple_gear" => "단순 기어",
    "planetary_gear" => "유성 기어", "differential" => "차동 기어", "worm_gear" => "웜 기어", "rack_and_pinion" => "랙과 피니언",
    "leadscrew" => "리드 스크루", "harmonic_drive" => "하모닉 드라이브", "belt_pulley" => "벨트 풀리", "belt_drive" => "벨트 전동",
    "chain_drive" => "체인 전동", "disc_friction_clutch" => "디스크 클러치", "dog_clutch" => "도그 클러치", "cone_clutch" => "원뿔 클러치",
    "unidirectional_clutch" => "일방향 클러치", "synchronizer" => "싱크로나이저", "disc_brake" => "디스크 브레이크", "band_brake" => "밴드 브레이크",
    "double_shoe_brake" => "드럼 브레이크", "torque_converter" => "토크 컨버터", "generic_engine" => "엔진", "piston_engine" => "피스톤 엔진",
    "vehicle_body" => "차체", "longitudinal_vehicle" => "종방향 차량", "tire_simple" => "타이어 (단순)",
    "tire_magic_formula" => "타이어 (매직 공식)", "flexible_shaft" => "유연한 축", "universal_joint" => "유니버설 조인트",
    "bearing" => "베어링", "transmission" => "변속기", "torsional_spring_damper" => "비틀림 스프링-댐퍼", "wind_turbine" => "풍력 터빈",
    # 열
    "thermal_mass" => "열용량", "conductive_heat_transfer" => "열전도", "convective_heat_transfer" => "열대류", "radiative_heat_transfer" => "열복사",
    "thermal_resistance" => "열저항", "variable_thermal_resistance" => "가변 열저항", "perfect_insulator" => "완전 단열",
    "temperature_source" => "온도원", "heat_flow_rate_source" => "열유량원", "controlled_temperature_source" => "제어 온도원",
    "controlled_heat_flow_rate_source" => "제어 열유량원", "temperature_sensor" => "온도 센서", "heat_flow_rate_sensor" => "열유량 센서",
    "heatsink" => "방열판", "peltier_device" => "펠티에 소자",
    # 자기
    "reluctance" => "자기 저항", "variable_reluctance" => "가변 자기 저항", "permanent_magnet" => "영구 자석", "flux_source" => "자속원",
    "mmf_source" => "기자력원", "controlled_flux_source" => "제어 자속원", "controlled_mmf_source" => "제어 기자력원", "flux_sensor" => "자속 센서",
    "mmf_sensor" => "기자력 센서", "electromagnetic_converter" => "전자기 변환기", "eddy_current" => "맴돌이 전류", "winding" => "권선",
    "reluctance_force_actuator" => "자기 저항 힘 작동기",
    # 유체 (분야 끝말을 뗀 이름)
    "pipe" => "관", "reservoir" => "저장소", "constant_volume_chamber" => "일정 체적실", "local_restriction" => "조임",
    "flow_resistance" => "유동 저항", "infinite_flow_resistance" => "막힌 연결", "cap" => "마개", "elbow" => "엘보", "pipe_bend" => "굽은 관",
    "t_junction" => "T 이음", "y_junction" => "Y 이음", "cross_junction" => "십자 이음", "area_change" => "단면적 변화",
    "orifice" => "오리피스",
    "spool_orifice" => "스풀 오리피스",
    "variable_overlapping_orifice" => "겹침 면적 가변 오리피스",
    "annular_leakage" => "환형 틈새 누설",
    "fixed_orifice_h" => "유압 고정 오리피스",
    "variable_orifice_h" => "유압 가변 오리피스",
    "fixed_orifice_empirical_h" => "유량표 기반 유압 오리피스",
    "fixed_orifice_with_fluid_inertia_h" => "유체 관성을 고려한 유압 오리피스",
    "annular_orifice_h" => "유압 환형 오리피스",
    "journal_bearing_pressure_fed_h" => "압력 공급식 저널 베어링",
    "orifice_variable_area_round_holes_h" => "원형 구멍 가변 오리피스",
    "orifice_variable_area_slot_h" => "슬롯 가변 오리피스",
    "variable_orifice_between_round_holes_h" => "두 원형 구멍 사이의 가변 오리피스",
    "flow_coefficient_valve" => "유량 계수 밸브",
    "local_resistance" => "국부 저항", "laminar_leakage" => "층류 누설", "pressure_source" => "압력원", "flow_rate_source" => "유량원",
    "pressure_sensor" => "압력 센서", "flow_rate_sensor" => "유량 센서", "pressure_temperature_sensor" => "압력·온도 센서",
    "tank" => "탱크", "fixed_displacement_pump" => "정용량 펌프", "fixed_displacement_motor" => "정용량 모터",
    "variable_displacement_pump" => "가변 용량 펌프", "variable_displacement_motor" => "가변 용량 모터", "centrifugal_pump" => "원심 펌프",
    "jet_pump" => "제트 펌프", "gas_charged_accumulator" => "축압기 (기체)", "spring_loaded_accumulator" => "축압기 (스프링)",
    "double_acting_actuator" => "복동 작동기", "single_acting_actuator" => "단동 작동기", "compressor" => "압축기", "turbine" => "터빈",
    "fan" => "팬", "ejector" => "이젝터", "rotational_mechanical_converter" => "유체-회전 변환기", "partially_filled_pipe" => "수위가 있는 관",
    "translational_mechanical_converter" => "유체-직선 변환기", "thermodynamic_properties_sensor" => "열역학 물성 센서",
    "transport_properties_sensor" => "수송 물성 센서", "thermal_liquid_settings" => "열액체 물성", "gas_properties" => "기체 물성",
    "moist_air_properties" => "습공기 물성", "two_phase_fluid_properties" => "2상 유체 물성", "isothermal_liquid_properties" => "등온 액체 물성",
    "moisture_source" => "수증기원", "trace_gas_source" => "미량 기체원", "vapor_quality_sensor" => "증기 분율 센서",
    "saturation_properties_sensor" => "포화 물성 센서", "external_part" => "외부 풀이 부품", "fluids_pipe" => "관 (Fluids)",
    "heat_exchanger" => "열교환기",
    "hydraulic_pressure_source" => "유압 압력원", "hydraulic_flow_rate_source" => "유압 유량원", "hydraulic_pressure_sensor" => "유압 압력 센서",
    "hydraulic_flow_rate_sensor" => "유압 유량 센서", "constant_area_hydraulic_orifice" => "고정 오리피스", "hydraulic_cap" => "유압 마개",
    "variable_area_hydraulic_orifice" => "가변 오리피스", "hydraulic_resistive_tube" => "유압 관", "custom_hydraulic_fluid" => "작동유 물성",
)

const MODEL_LABELS = Dict{Tuple{String, String}, String}(
    ("diode", "piecewise_linear") => "다이오드 (조각 선형)", ("diode", "ideal") => "다이오드 (이상)", ("diode", "exponential") => "다이오드 (지수)",
    ("dog_clutch", "twomode") => "도그 클러치 (두 상태)", ("dog_clutch", "backlash") => "도그 클러치 (백래시)",
    ("dog_clutch", "dynamicmodal") => "도그 클러치 (동적)", ("dog_clutch", "clutch") => "도그 클러치 (마찰 근사)",
)

# 신호 스위치와 회로 스위치는 이름이 같다.
const SIGNAL_LABELS = Dict("switch" => "신호 고르기")

# 종류 이름에서 대문자로 적는 줄임말.
const ACRONYMS = Set(["ac", "dc", "dcdc", "pmsm", "pmlsm", "bldc", "gto", "igbt", "mosfet", "jfet", "njfet", "pjfet", "nmos", "pmos", "npn", "pnp",
    "cmos", "ota", "spdt", "spst", "dpdt", "dpst", "spmt", "rlc", "pwm", "ptc", "mmf", "sffm", "pvccs", "pvcvs", "pcccs", "pccvs",
    "pvccs2", "pvcvs2", "pcccs2", "pccvs2", "dq0", "sr", "spice", "ee", "entu", "ps"])

"""
    block_label(type, model, kind) -> String

화면에 쓰는 이름. 손으로 적은 한국어 이름이 없으면 `centrifugal_pump_il`을 "Centrifugal pump (IL)"로 바꾼다.
"""
function block_label(type::String, model::String, kind::String)
    if kind == "block" && haskey(SIGNAL_LABELS, type)
        return SIGNAL_LABELS[type]
    elseif haskey(MODEL_LABELS, (type, model))
        return MODEL_LABELS[(type, model)]
    elseif haskey(KOREAN_LABELS, type)
        return KOREAN_LABELS[type]
    end
    base, domains = split_domain_suffixes(type)
    name = get(KOREAN_LABELS, base, "")
    if isempty(name)
        name = readable_name(base)
    end
    return isempty(domains) ? name : "$name ($(join(domains, "-")))"
end

# `heat_exchanger_g_tl`을 `heat_exchanger`와 `["G", "TL"]`로 나눈다.
function split_domain_suffixes(type::String)
    base = type
    domains = String[]
    while true
        position = findfirst(suffix -> endswith(base, first(suffix)), DOMAIN_SUFFIXES)
        if position === nothing
            return base, domains
        end
        suffix, domain = DOMAIN_SUFFIXES[position]
        pushfirst!(domains, domain)
        base = String(chopsuffix(base, suffix))
    end
end

function readable_name(base::AbstractString)
    words = [word in ACRONYMS ? uppercase(word) : String(word) for word in split(base, '_')]
    words[1] = uppercasefirst(words[1])
    return join(words, " ")
end
