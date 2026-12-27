# 신호 블록 (`[[block]]`)이 받는 값의 표. 읽는 코드 (NuriSystem의 case_solver, signal_case, event_case, thermal_case)는
# 키마다 표를 두지 않으므로 여기에 적는다. 시험이 읽는 코드의 키와 이 표를 견준다.

# 신호 블록의 값 하나. `initial`은 꼭 적어야 하는 키에만 있다.
struct SignalValue
    key::String
    default::Any
    unit::String
    text::String
    choices::Vector{String}
    initial::Any
end

option(key, default; unit="", text="", choices=String[]) = SignalValue(key, default, unit, text, choices, nothing)
needed(key, initial; unit="", text="", choices=String[]) = SignalValue(key, nothing, unit, text, choices, initial)

const RESET_OPTION = option("reset_method", "None"; text="재설정 입력을 두고 어느 방향에서 되돌릴지", choices=["None", "Rising", "Falling", "Either"])
const INITIAL_CONDITION_OPTION = option("initial_condition_spec", "Internal"; text="처음값을 입력으로 받으려면 External", choices=["Internal", "External"])
const ZERO_CROSSING_OPTION = option("ZeroCross", true; text="바뀌는 순간을 정확히 찾는다")
const SAMPLE_TIME_OPTION = option("sample_time", 1; unit="s", text="표본 간격. [간격, 늦춤]도 된다")
const SEED_OPTION = option("initial_seed", 0; text="난수의 씨앗")
const FREQUENCY_OPTION = option("f0", 60; unit="Hz", text="기본 주파수")
const LIMIT_OPTIONS = [option("upper_limit", 0.5), option("lower_limit", -0.5), ZERO_CROSSING_OPTION]
const LOOKUP_OPTIONS = [
    option("interp_method", "linear"; text="점 사이를 잇는 방법", choices=["linear", "smooth"]),
    option("extrap_method", "linear"; text="표 밖에서 쓰는 방법", choices=["linear", "nearest", "error"]),
]
const SCATTERED_OPTIONS = [option("extrap_method", "linear"; text="점 밖에서 쓰는 방법", choices=["linear", "nearest"])]
const MATH_FUNCTIONS = ["sin", "cos", "exp", "log", "pow10", "log10", "square", "sqrt", "reciprocal", "tanh", "pow"]

const THERMAL_NETWORK_EXAMPLE = [
    Dict{String, Any}("name" => "heat", "type" => "heat_source", "nodes" => ["body"], "Q" => 10.0),
    Dict{String, Any}("name" => "body_mass", "type" => "capacitor", "nodes" => ["body"], "C" => 100.0, "T0" => 293.15),
    Dict{String, Any}("name" => "wall", "type" => "resistor", "nodes" => ["body", "room"], "R" => 1.0),
    Dict{String, Any}("name" => "room", "type" => "fixed_temperature", "nodes" => ["room"], "T" => 293.15),
]

const SIGNAL_VALUES = Dict{String, Vector{SignalValue}}(
    "abs" => [option("zero_crossing", false; text="부호가 바뀌는 순간을 정확히 찾는다")],
    "bias" => [needed("bias", 0.0; text="더하는 값")],
    "ceil" => [],
    "concatenate" => [option("first_size", [1, 1]; text="첫 행렬의 [행, 열]"), option("second_size", [1, 1]; text="둘째 행렬의 [행, 열]"),
        option("catColumns", false; text="가로로 붙인다")],
    "constant" => [needed("value", 1.0; text="내보내는 값")],
    "constant_delay" => [option("DelayTime", 1; unit="s", text="늦추는 시간"), option("InputHistory", 0; text="시작 전의 입력 값")],
    "constant_offset_estimator" => [FREQUENCY_OPTION],
    "counter" => [SAMPLE_TIME_OPTION, option("init_val", 0; text="처음 수"), option("reset_val", 0; text="되돌아간 뒤의 수"),
        option("max_val", 2^31 - 1; text="되돌아가기 전의 가장 큰 수")],
    "dead_zone" => LIMIT_OPTIONS,
    "divide" => [],
    "dot_product" => [option("width", 3; text="벡터 하나의 길이")],
    "fix" => [],
    "floor" => [],
    "gain" => [needed("k", 1.0; text="곱하는 값")],
    "harmonic_amplitude_phase_estimator" => [FREQUENCY_OPTION, option("n", 1; text="고조파 차수"),
        option("amplMin", 0.001; text="이보다 작으면 위상을 0으로 둔다")],
    "harmonic_real_imaginary_estimator" => [FREQUENCY_OPTION, option("n", 1; text="고조파 차수")],
    "hit_crossing" => [option("direction", "either"; text="0을 지나는 방향", choices=["falling", "rising", "either"])],
    "integrator" => [needed("x0", 0.0; text="처음값"), RESET_OPTION, INITIAL_CONDITION_OPTION,
        option("saturation_spec", "None"; text="상태를 묶는 한계", choices=["None", "Upper", "Lower", "Both"]),
        option("xu", nothing; text="위 한계 (Upper나 Both일 때 꼭 적는다)"), option("xl", nothing; text="아래 한계 (Lower나 Both일 때 꼭 적는다)")],
    "limited_second_order_integrator" => [needed("x0", 1.0; unit="m", text="처음 위치"), needed("v0", 0.0; unit="m/s", text="처음 속도"),
        option("lower_limit", 0.0; unit="m", text="위치의 아래 한계"), option("rest_speed", 0.0; unit="m/s", text="이보다 느리게 튀면 멈춘다")],
    "math_function" => [needed("fcn_choice", "sin"; text="함수", choices=MATH_FUNCTIONS), option("v", 1; text="pow의 지수")],
    "max" => [ZERO_CROSSING_OPTION],
    "measurement_selector_ma" => [option("moisture_spec", "relative_humidity"; text="내보낼 습도",
            choices=["relative_humidity", "specific_humidity", "mole_fraction", "humidity_ratio"]),
        option("trace_gas_spec", "mass_fraction"; text="내보낼 미량 기체의 비", choices=["mass_fraction", "mole_fraction"])],
    "min" => [ZERO_CROSSING_OPTION],
    "product" => [needed("inputs", 2; text="입력의 수")],
    "ps_lookup_table_1d" => [needed("x", [0.0, 1.0]; text="입력의 격자"), needed("f", [0.0, 1.0]; text="격자점의 값"), LOOKUP_OPTIONS...],
    "ps_lookup_table_2d" => [needed("x1", [0.0, 1.0]; text="첫 입력의 격자"), needed("x2", [0.0, 1.0]; text="둘째 입력의 격자"),
        needed("f", [[0.0, 1.0], [1.0, 2.0]]; text="격자점의 값. 바깥 배열이 첫 입력이다"), LOOKUP_OPTIONS...],
    "ps_lookup_table_3d" => [[needed("x$axis", [0.0, 1.0]; text="입력 $(axis)의 격자") for axis in 1:3];
        needed("f", [[[0.0, 1.0], [1.0, 2.0]], [[1.0, 2.0], [2.0, 3.0]]]; text="격자점의 값. 바깥 배열이 첫 입력이다"); LOOKUP_OPTIONS],
    "ps_lookup_table_4d" => [[needed("x$axis", [0.0, 1.0]; text="입력 $(axis)의 격자") for axis in 1:4];
        needed("f", [[[[0.0, 1.0], [1.0, 2.0]], [[1.0, 2.0], [2.0, 3.0]]], [[[1.0, 2.0], [2.0, 3.0]], [[2.0, 3.0], [3.0, 4.0]]]];
            text="격자점의 값. 바깥 배열이 첫 입력이다"); LOOKUP_OPTIONS],
    "ps_scattered_lookup_table_2d" => [needed("x1", [0.0, 1.0, 0.0]; text="점마다 첫 좌표"), needed("x2", [0.0, 0.0, 1.0]; text="점마다 둘째 좌표"),
        needed("f", [0.0, 1.0, 1.0]; text="점마다 값"), SCATTERED_OPTIONS...],
    "ps_scattered_lookup_table_3d" => [needed("x1", [0.0, 1.0, 0.0, 0.0]; text="점마다 첫 좌표"),
        needed("x2", [0.0, 0.0, 1.0, 0.0]; text="점마다 둘째 좌표"), needed("x3", [0.0, 0.0, 0.0, 1.0]; text="점마다 셋째 좌표"),
        needed("f", [0.0, 1.0, 1.0, 1.0]; text="점마다 값"), SCATTERED_OPTIONS...],
    "ps_switch" => [option("Threshold", 0.5; text="제어 입력이 이 값 이상이면 첫째를 내보낸다"), ZERO_CROSSING_OPTION],
    "ramp" => [option("slope", 1; unit="1/s", text="1초에 느는 양"), option("start_time", 0; unit="s", text="시작 시각"),
        option("initial_output", 0; text="시작 전의 값"), ZERO_CROSSING_OPTION],
    "random_number" => [SAMPLE_TIME_OPTION, option("mean", 0; text="평균"), option("variance", 1; text="분산"), SEED_OPTION],
    "repeating_sequence" => [option("sig_type", "Discontinuous"; text="구간 사이를 잇는 방법", choices=["Discontinuous", "Continuous"]),
        option("y_init", 0; text="시작 전의 값"), option("offset", 0; unit="s", text="시작 시각"),
        option("durations", [1, 1]; unit="s", text="구간마다 길이"), option("y_start", [0, 2]; text="구간마다 시작값"),
        option("y_end", [1, 1]; text="구간마다 끝값")],
    "rms_estimator" => [FREQUENCY_OPTION],
    "rope_pendulum" => [option("mass", 1.5; unit="kg", text="추의 질량"), option("damping", 0.9; unit="kg/s", text="감쇠"),
        option("length", 1.0; unit="m", text="줄의 길이"), option("gravity", 9.81; unit="m/s²", text="중력 가속도"),
        option("angle0", π / 4; unit="rad", text="처음 각"), option("rate0", 15.0; unit="rad/s", text="처음 각속도"),
        option("kick_factor", 1.0; text="반동의 배율"), option("kick_amplitude", π / 10; unit="rad", text="반동을 준비하는 각")],
    "discrete_state_space" => [needed("D", [[1.0]]; text="직통 행렬. 나머지 행렬을 적지 않으면 표본을 읽어 유지한다"),
        needed("sample_time", 0.01; unit="s", text="표본을 읽는 간격"), option("A", nothing; text="상태 행렬 (행의 배열)"),
        option("B", nothing; text="입력 행렬"), option("C", nothing; text="출력 행렬"), option("x0", nothing; text="처음 상태. 적지 않으면 0")],
    "relay" => [needed("on_threshold", 0.5; text="켜지는 입력"), needed("off_threshold", -0.5; text="꺼지는 입력. 켜지는 입력보다 작다"),
        option("on_value", 1; text="켜졌을 때의 출력"), option("off_value", 0; text="꺼졌을 때의 출력"),
        option("initially_on", false; text="처음 입력이 두 값 사이일 때 켜진 것으로 본다")],
    "round" => [],
    "sample_hold" => [option("Y0", 0; text="처음값")],
    "saturation" => LIMIT_OPTIONS,
    "selector" => [option("width", 1; text="입력의 수"), option("ix", [1]; text="내보낼 입력의 번호들")],
    "sign" => [],
    "signal_specification" => [],
    "sine_wave" => [option("amplitude", 1; text="진폭"), option("bias", 0; text="더하는 값"),
        option("frequency_SI", nothing; unit="Hz", text="주파수. 적지 않으면 1 Hz"),
        option("frequency_angular", nothing; unit="rad/s", text="각주파수. 주파수와 함께 적지 않는다"), option("phase", 0; unit="rad", text="위상")],
    "state_space" => [needed("A", [[-1.0]]; text="상태 행렬 (행의 배열)"), needed("B", [[1.0]]; text="입력 행렬"),
        needed("C", [[1.0]]; text="출력 행렬"), needed("D", [[0.0]]; text="직통 행렬"),
        option("E", nothing; text="E dx/dt = A x + B u의 E. 적지 않으면 단위 행렬"), option("x0", nothing; text="처음 상태. 적지 않으면 0")],
    "step" => [needed("t_step", 1.0; unit="s", text="바뀌는 시각"), needed("before", 0.0; text="바뀌기 전의 값"),
        needed("after", 1.0; text="바뀐 뒤의 값"), option("zero_crossing", false; text="바뀌는 순간을 정확히 찾는다")],
    "sum" => [needed("signs", [1, 1]; text="입력마다 부호 (1이나 -1)")],
    "sum_of_elements" => [option("size", [3, 1]; text="입력 행렬의 [행, 열]"), option("sumAll", false; text="열마다가 아니라 모두 더한다")],
    "switch" => [needed("threshold", 0.5; text="제어 입력이 이 값보다 크면 첫째를 내보낸다")],
    "terminator" => [],
    "heat_rod" => [
        needed("L", 1.0; unit="m", text="막대 길이"),
        needed("N", 10; text="길이 방향으로 나눌 셀 수"),
        needed("k", 100.0; unit="W/(m·K)", text="열전도율"),
        needed("rho_c", 1.0e5; unit="J/(m³·K)", text="체적 열용량"),
        needed("area", 0.01; unit="m²", text="막대 단면적"),
        needed("T0", 300.0; unit="K", text="시작 온도"),
        option("q", 0.0; unit="W/m³", text="체적당 발열률"),
        needed("scheme", "crank_nicolson"; text="막대 안의 시간 적분법",
            choices=["crank_nicolson", "implicit_euler", "explicit_euler"]),
        needed("substeps", 4; text="회로 한 단계 동안 막대를 풀 횟수")],
    "thermal_network" => [needed("component", THERMAL_NETWORK_EXAMPLE; text="열 부품의 배열 (name, type, nodes와 값)"),
        option("temperature_outputs", String[]; text="온도를 내보낼 절점의 이름들"),
        option("heat_flow_outputs", String[]; text="열유량을 내보낼 부품의 이름들")],
    "three_element_demux" => [],
    "toggle" => [option("direction", "falling"; text="0을 지나는 방향", choices=["falling", "rising", "either"]),
        option("initial", 0.0; text="처음값 (0이나 1)")],
    "transfer_function" => [option("transfer_function_type", "lag"; text="지연이나 앞섬-지연", choices=["lag", "leadlag"]),
        option("T", 1; unit="s", text="지연의 시간 상수"), option("T1", 2; unit="s", text="앞섬-지연의 앞섬 시간 상수"),
        option("T2", 1; unit="s", text="앞섬-지연의 지연 시간 상수"), option("y0", 0; text="처음 출력"),
        option("u0", nothing; text="시작할 때 쓸 입력 값"), RESET_OPTION, INITIAL_CONDITION_OPTION],
    "uniform_random_number" => [SAMPLE_TIME_OPTION, option("minimum", 0; text="가장 작은 값"), option("maximum", 1; text="가장 큰 값"), SEED_OPTION],
    "variable_delay" => [option("MaxDelayTime", 10; unit="s", text="가장 긴 지연")],
    "vector_norm" => [option("width", 3; text="벡터의 길이")],
)

const SIGNAL_TEXTS = Dict{String, String}(
    "abs" => "신호의 절댓값을 내보낸다.",
    "bias" => "신호에 정한 값을 더한다.",
    "ceil" => "신호보다 작지 않은 가장 작은 정수를 내보낸다.",
    "concatenate" => "행렬 두 개를 세로나 가로로 붙인다.",
    "constant" => "늘 같은 값을 내보낸다.",
    "constant_delay" => "신호를 정한 시간만큼 늦춘다.",
    "constant_offset_estimator" => "지난 한 주기의 평균을 내보낸다.",
    "counter" => "표본 시각마다 1씩 센다.",
    "dead_zone" => "두 한계 사이에서는 0이고 벗어난 만큼만 내보낸다.",
    "divide" => "첫째 신호를 둘째 신호로 나눈다.",
    "dot_product" => "두 벡터의 내적을 내보낸다.",
    "fix" => "0 쪽으로 자른 정수를 내보낸다.",
    "floor" => "신호보다 크지 않은 가장 큰 정수를 내보낸다.",
    "gain" => "신호에 정한 값을 곱한다.",
    "harmonic_amplitude_phase_estimator" => "정한 차수의 고조파의 크기와 위상을 구한다.",
    "harmonic_real_imaginary_estimator" => "정한 차수의 고조파의 실수부와 허수부를 구한다.",
    "hit_crossing" => "신호를 그대로 내보내면서 0을 지나는 순간을 기록한다.",
    "integrator" => "신호를 시간에 대해 적분한다.",
    "limited_second_order_integrator" => "가속도를 두 번 적분하고 아래 한계에서 튀게 한다.",
    "math_function" => "신호에 고른 수학 함수를 적용한다.",
    "max" => "두 신호 가운데 큰 쪽을 내보낸다.",
    "measurement_selector_ma" => "습공기 체적실의 측정 묶음에서 쓸 값을 고른다.",
    "min" => "두 신호 가운데 작은 쪽을 내보낸다.",
    "product" => "신호들을 곱한다.",
    "ps_lookup_table_1d" => "1차원 표를 보간한다.",
    "ps_lookup_table_2d" => "2차원 표를 보간한다.",
    "ps_lookup_table_3d" => "3차원 표를 보간한다.",
    "ps_lookup_table_4d" => "4차원 표를 보간한다.",
    "ps_scattered_lookup_table_2d" => "평면에 흩어진 점들의 값을 보간한다.",
    "ps_scattered_lookup_table_3d" => "공간에 흩어진 점들의 값을 보간한다.",
    "ps_switch" => "제어 신호가 문턱 이상이면 첫째, 아니면 둘째 신호를 내보낸다.",
    "ramp" => "시작 시각부터 일정하게 커지는 신호를 내보낸다.",
    "random_number" => "표본 시각마다 정규 분포의 난수를 내보낸다.",
    "repeating_sequence" => "정한 모양을 되풀이한다.",
    "rms_estimator" => "지난 한 주기의 실효값을 내보낸다.",
    "rope_pendulum" => "줄이 느슨해질 수 있는 진자를 푼다.",
    "round" => "가장 가까운 정수를 내보낸다.",
    "discrete_state_space" => "일정한 간격으로 신호를 읽어 이산 선형 시스템을 풀고, 다음 표본까지 출력을 유지한다.",
    "relay" => "되돌림이 있는 계전기. 켜지는 값과 꺼지는 값 사이에서는 앞 상태를 지킨다.",
    "sample_hold" => "트리거가 0보다 커지는 순간의 신호를 붙잡아 둔다.",
    "saturation" => "신호를 두 한계 사이로 자른다.",
    "selector" => "여러 입력에서 정한 번호만 골라 내보낸다.",
    "sign" => "신호의 부호 (-1, 0, 1)를 내보낸다.",
    "signal_specification" => "신호를 그대로 내보낸다.",
    "sine_wave" => "사인파를 내보낸다.",
    "state_space" => "행렬 A, B, C, D로 적은 선형 시스템을 푼다.",
    "step" => "정한 시각에 값이 바뀌는 신호를 내보낸다.",
    "sum" => "신호들을 더하거나 뺀다.",
    "sum_of_elements" => "행렬의 원소를 더한다.",
    "switch" => "제어 신호가 문턱보다 크면 첫째, 작으면 둘째 신호를 내보낸다.",
    "terminator" => "쓰지 않는 신호를 받아서 버린다.",
    "heat_rod" => "양쪽 끝의 온도를 받아 막대를 따라 열이 흐르는 과정과 셀별 온도를 구한다.",
    "thermal_network" => "이름 있는 절점에 열 부품을 이은 열 회로망을 한 블록으로 푼다.",
    "three_element_demux" => "길이 3인 벡터를 신호 세 개로 나눈다.",
    "toggle" => "신호가 0을 지날 때마다 0과 1을 바꾼다.",
    "transfer_function" => "1차 지연이나 앞섬-지연을 적용한다.",
    "uniform_random_number" => "표본 시각마다 고른 분포의 난수를 내보낸다.",
    "variable_delay" => "신호를 둘째 입력만큼 늦춘다.",
    "vector_norm" => "벡터의 길이 (유클리드 노름)를 내보낸다.",
)

# 표에 없는 신호 블록 (다른 패키지가 등록한 것)은 읽는 코드에서 키와 기본값의 코드를 찾는다.
function signal_values(type::String)
    if !haskey(SIGNAL_VALUES, type)
        reading = NuriOperations.block_reading(NuriSystem.BLOCK_TYPES[type])
        return [value_record(key, literal_default(code), "", "", need == "always", String[], nothing) for (key, (need, code)) in reading.keys]
    end
    return [value_record(value.key, value.default, value.unit, value.text, value.initial !== nothing, value.choices, value.initial)
            for value in SIGNAL_VALUES[type]]
end

# 기본값의 코드가 수나 글 하나면 그 값.
function literal_default(code::String)
    value = isempty(code) ? nothing : source_value(Meta.parse(code; raise=false), NuriSystem, Dict{Symbol, Any}())
    return case_form(value)
end
