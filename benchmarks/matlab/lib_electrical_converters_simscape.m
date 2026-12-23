function model = lib_electrical_converters_simscape(output_folder, selected)
% 작업 311d~311j, 311m~311q: 전력 변환기 시험 모델을 Simscape Electrical (ee_lib)로 풀어 CSV로 쓴다.
%   K1~K5 Buck, Boost, Buck-Boost Converter            -> simscape_lib_electrical_dc_dc_converters_K1.csv ...
%   C1~C5 One-, Two-, Four-Quadrant Chopper            -> simscape_lib_electrical_choppers_C1.csv ...
%   R1, V2, V1 Rectifier, Converter (Three-Phase)      -> simscape_lib_electrical_three_phase_converters_R1.csv ...
%   T1, T2 Three-Level Converter (Three-Phase)         -> simscape_lib_electrical_three_level_converter_T1.csv, _T2.csv
%   B1~B4 Bidirectional DC-DC Converter                -> simscape_lib_electrical_bidirectional_dc_dc_B1.csv ...
%   A1, A2 AC-DC Converter (Three-Phase)               -> simscape_lib_electrical_ac_dc_converter_A1.csv, _A2.csv
%   P1~P3 Constant Power Load, Dynamic Load            -> simscape_lib_electrical_power_loads_three_phase_P1.csv ...
%   H1~H5 Average-Value Chopper (Class A~E)            -> simscape_lib_electrical_average_value_chopper_H1.csv ...
%   M1, M2 Timer (311n의 T1, T2)                       -> simscape_lib_electrical_timer_T1.csv, _T2.csv
%   S1, S2 Battery Single Particle                     -> simscape_lib_electrical_battery_single_particle_S1.csv, _S2.csv
%   X1~X4 Two-Winding Transformer (Three-Phase)        -> simscape_lib_electrical_two_winding_transformer_X1.csv ...
%   W1~W3 Three-Winding Transformer (Three-Phase)      -> simscape_lib_electrical_three_winding_transformer_W1.csv ...
% 사용: lib_electrical_converters_simscape()                     -> 모든 사례를 benchmarks/data/에 쓴다
%       lib_electrical_converters_simscape(output_folder)        -> 그 폴더에 쓴다
%       lib_electrical_converters_simscape(output_folder, names) -> 고른 사례만 (예: {'K1', 'C3'})
%       model = lib_electrical_converters_simscape([], name)     -> 출력 인수가 있으면 모델만 만들고 이름을 돌려준다
% 회로와 값은 benchmarks/lib_electrical/{dc_dc_converters,choppers,three_phase_converters,three_level_converter,
% bidirectional_dc_dc,ac_dc_converter,power_loads_three_phase,average_value_chopper,timer,
% battery_single_particle,two_winding_transformer,three_winding_transformer}_fixtures.jl과 같다.
% 열은 [t, 출력 1, 출력 2]다. 출력 순서는 Nuri 기준해의 행 순서와 같다 (*_relative_error의 reference 인수):
%   K: [출력 전압, 원천 전류], C: [부하 전류, 원천 전류], R1·V2: [a상 전류, 직류 전압], V1: [a상 부하 전류, 직류 원천 전류]
%   T: [a상 부하 전류, + 원천 전류], B: [출력 쪽 전압, 원천 전류], A: [a상 전류, V_DC, 부하 전류], P: [a상, b상 전류],
%   H: [1쪽 전류, 2쪽 전압], M: [커패시터 전압, OUT 전압],
%   S: [단자 전압, 온도 K], X: [1차 선전류 a, b, c, 2차 상 전압 a, b, c],
%   W: X와 같고 뒤에 둘째 2차 상 전압 a, b, c
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. MaxStep은 K·C 1 µs (스위칭 주기의 1/100), 3상 20 µs (전원 주기의 1/1000),
% A·P 50 µs. B3·B4만 ode23t, RelTol 1e-8, MaxStep 30 ns다.
%
% 포트 (R2026a 아이콘으로 확인):
%   변환기·초퍼: LConn = [G, 1+, 1−], RConn = [2+, 2−]. 게이트가 2개 이상이면 G는 Gate Multiplexer의 묶음 포트다.
%   Rectifier (펼친 포트): LConn = [a, b, c], RConn = [+, −]. Converter (펼친 포트): LConn = [G, a, b, c], RConn = [+, −].
%   Two-Pulse: LConn = [G1, G2]. Four-Pulse: LConn = [G1, G2, G3, G4].
%   Six-Pulse: LConn = [Ga(H), Ga(L), Gb(H), Gb(L), Gc(H), Gc(L)]. Nuri 입력 순서 (위 a, b, c, 아래 a, b, c)와 다르다.
%   Three-Level Converter (펼친 포트): LConn = [G, a, b, c], RConn = [+, 0, −].
%   Twelve-Pulse: LConn = [Ga(1)~Ga(4), Gb(1)~Gb(4), Gc(1)~Gc(4)].
%   Voltage Source (Three-Phase): LConn = [n], RConn = [~]. Phase Splitter: LConn = [~], RConn = [a, b, c].
%
% 단자 직류 측정으로 확인한 점: 비동기형 Buck, Boost와 반전 Buck-Boost도 스위치에 역병렬 다이오드 (diode_* 값)가 있다.
% One-Quadrant Chopper에는 없다. 이 다이오드의 꺼짐 누설 때문에 K2, K3에서 다이오드가 없는 Nuri 모델과 약 4e-5 차이가 난다.
% Three-Level Converter: G(1) + → u, G(2) u → 상, G(3) 상 → l, G(4) l → −. 클램프 다이오드는 0 → u, l → 0이다.
% 이 블록의 diode_param에는 "없음"이 없다. protectiondiode.none을 억지로 넣으면 클램프 다이오드가 전하 동특성 모델로
% 바뀐다. 그래서 T2 (보호 다이오드 없음)는 블록이 아니라 Foundation Switch 12개와 Diode 6개로 같은 회로를 조립한다.
% Bidirectional DC-DC Converter (이중 능동 브리지): 매개변수 L, Rl은 1쪽 변압기 권선과 직렬이다. B3은 Nuri fixture처럼
% 직렬 L이 없는 회로다 (L₁ = L₂ = 1 mH, k = 0.95). 블록의 L을 0에 가깝게 두면 풀이가 멈춘다. 그래서 L₁의 0.05 mH를 직렬
% L로 옮긴다: L = 0.05 mH, T_L1 = 0.95 mH, T_k = 0.95/sqrt(0.95). 상호 인덕턴스와 1쪽 합이 같아 같은 회로다.
% 다리는 (S1, S2), (S3, S4), (S5, S6), (S7, S8)이다. 2쪽 극성은 Nuri와 반대다: S1, S4, S5, S8을 켜면 2+에 음의 전압이
% 유도된다. 그래서 B3 기록은 극성을 뒤집은 기준해와 1e-8로 맞고 지금 Nuri 모델과는 맞지 않는다.
% AC-DC Converter의 기생 컨덕턴스는 교류 포트와 접지 사이에 있다. 직류 전류와 전력에는 들어가지 않는다.
% B4는 fixture의 변압기에 직렬 L = 0.5 mH, Rl = 0.05 Ω을 넣은 것이다 (Nuri fixture에는 아직 없다).
% Eight-Pulse: LConn = [G1~G8]. AC-DC: LConn = [Vref, a, b, c], RConn = [+, −]. Dynamic Load: LConn = [a, b, c, P, Q].
% Timer: 지연 상태 u의 목표는 0/1이 아니다. c(x) = clamp(3x − 1, 0, 1)이고, TRIG < V_CONT/2이면 A = c(RESET/V_CC),
% 아니면 A = 0이다. 목표는 지움이면 0, 아니면 min(1, c(A) + c(u))다. 이 식으로 푼 T1, T2가 기록과 3e-8 안에서 같다.

names = {'K1', 'K2', 'K3', 'K4', 'K5', 'C1', 'C2', 'C3', 'C4', 'C5', 'R1', 'V2', 'V1', 'T1', 'T2', ...
    'B1', 'B2', 'B3', 'B4', 'A1', 'A2', 'P1', 'P2', 'P3', ...
    'H1', 'H2', 'H3', 'H4', 'H5', 'M1', 'M2', 'S1', 'S2', 'X1', 'X2', 'X3', 'X4', 'W1', 'W2', 'W3'};
if nargin >= 2
    names = cellstr(selected);
end
if nargout > 0
    model = build_case(names{1});
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    name = names{k};
    case_model = build_case(name);
    cleanup = onCleanup(@() close_system(case_model, 0));
    out = sim(case_model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, csv_name(name)), 'w');
    fprintf(file_id, 't_s%s\n', sprintf(',y%d', 1:size(out.yout, 2)));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    fprintf('%s: %d점을 썼다.\n', name, size(data, 1));
    clear cleanup
end
end

function file = csv_name(name)
if name(1) == 'M'
    % 이름 T1, T2는 3준위 변환기가 쓰므로 Timer 사례는 스크립트 안에서 M1, M2로 부른다.
    file = ['simscape_lib_electrical_timer_T' name(2) '.csv'];
    return
end
if name(1) == 'K'
    group = 'dc_dc_converters';
elseif name(1) == 'C'
    group = 'choppers';
elseif name(1) == 'T'
    group = 'three_level_converter';
elseif name(1) == 'B'
    group = 'bidirectional_dc_dc';
elseif name(1) == 'A'
    group = 'ac_dc_converter';
elseif name(1) == 'P'
    group = 'power_loads_three_phase';
elseif name(1) == 'S'
    group = 'battery_single_particle';
elseif name(1) == 'X'
    group = 'two_winding_transformer';
elseif name(1) == 'W'
    group = 'three_winding_transformer';
elseif name(1) == 'H'
    group = 'average_value_chopper';
else
    group = 'three_phase_converters';
end
file = ['simscape_lib_electrical_' group '_' name '.csv'];
end

function model = build_case(name)
model = ['lib_electrical_converters_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
load_system('fl_lib');
load_system('ee_lib');
load_system('nesl_utility');
new_system(model);
if name(1) == 'K'
    blocks = dc_dc_blocks(name);
    stop_s = 3e-3;
    steps = 60;
    maximum_step_s = 1e-6;
elseif name(1) == 'C'
    blocks = chopper_blocks(name);
    stop_s = 3e-3;
    steps = 60;
    maximum_step_s = 1e-6;
elseif name(1) == 'B'
    blocks = bidirectional_blocks(name);
    stop_s = 3e-3;
    steps = 60;
    maximum_step_s = 1e-6;
elseif name(1) == 'A'
    blocks = ac_dc_blocks(name);
    stop_s = 0.1;
    steps = 400;
    maximum_step_s = 5e-5;
elseif name(1) == 'P'
    blocks = power_load_blocks(name);
    stop_s = 0.06;
    steps = 300;
    maximum_step_s = 5e-5;
elseif name(1) == 'H'
    blocks = average_chopper_blocks(name);
    stop_s = 0.1;
    steps = 200;
    maximum_step_s = 1e-4;
elseif name(1) == 'M'
    blocks = timer_blocks(name);
    stop_s = 5e-3 * str2double(name(2));
    steps = 500 * str2double(name(2));
    maximum_step_s = 5e-7;
elseif name(1) == 'S'
    load_system('batt_lib');
    blocks = battery_blocks(name);
    stop_s = 600;
    steps = 300;
    maximum_step_s = 1;
elseif name(1) == 'X'
    blocks = transformer_blocks(name);
    stop_s = 0.05;
    steps = 300;
    maximum_step_s = 2e-5;
elseif name(1) == 'W'
    blocks = three_winding_blocks(name);
    stop_s = 0.05;
    steps = 300;
    maximum_step_s = 5e-6;
else
    if name(1) == 'T'
        blocks = three_level_blocks(name);
    else
        blocks = three_phase_blocks(name);
    end
    stop_s = 0.04;
    steps = 80;
    maximum_step_s = 2e-5;
end
connect_blocks(model, blocks);
set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
    'MaxStep', num2str(maximum_step_s, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', sprintf('linspace(0, %.17g, %d)', stop_s, steps + 1), 'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
if strcmp(name, 'X3') || name(1) == 'W'
    % 기본 설정 (RelTol 1e-10)에서는 걸음이 최소값에 자주 묶여 4분이 걸린다.
    set_param(model, 'RelTol', '1e-9', 'AbsTol', '1e-11', 'MaxStep', '5e-6');
end
if strcmp(name, 'B3') || strcmp(name, 'B4')
    % 이중 능동 브리지는 ode15s와 RelTol 1e-10에서 걸음이 최소값에 묶여 멈춘다.
    set_param(model, 'Solver', 'ode23t', 'RelTol', '1e-8', 'AbsTol', '1e-10', 'MaxStep', '3e-8');
end
end

% ---------------------------------------------------------------------------------------------------------------
% 블록 표: {이름, 라이브러리 경로, 매개변수 {이름, 값, ...}, 포트 {포트, 절점, ...}}
% 포트 L1 = LConn(1), R2 = RConn(2). 절점 'y2'는 출력 2번 (PS-Simulink 변환기와 Outport를 만든다).

function blocks = dc_dc_blocks(name)
supply_V = struct('K1', '24', 'K2', '12', 'K3', '12', 'K4', '24', 'K5', '12');
load_Ohm = struct('K1', '2', 'K2', '10', 'K3', '5', 'K4', '20', 'K5', '5');
package = 'ee.semiconductors.converters.dcdc_converters.';
filter = {'Lf', '1e-3', 'Rl', '0.05', 'Cf', '1e-4', 'Rf', '0.01', 'iL_specify', 'on', 'iL_priority', 'High', ...
    'iL', '0', 'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0'};
switch name
    case 'K1'
        library = 'Buck Converter';
        component = [package 'buck.nonsynchronous'];
        gates = {'gate'};
    case 'K2'
        library = 'Boost Converter';
        component = [package 'boost.nonsynchronous'];
        gates = {'complement'};
    case 'K3'
        library = 'Buck-Boost Converter';
        component = [package 'buck_boost.inverting'];
        gates = {'gate'};
    case 'K4'
        library = 'Buck Converter';
        component = [package 'buck.synchronous'];
        gates = {'gate', 'complement'};
    case 'K5'
        library = 'Buck-Boost Converter';
        component = [package 'buck_boost.four_switch'];
        gates = {'gate', 'complement', 'gate', 'complement'};
end
device = 'ideal';
if strcmp(name, 'K2')
    device = 'igbt';
end
parameters = [{'SourceFile', component}, switch_parameters(device), diode_parameters(), filter];
E = 'fl_lib/Electrical/Electrical Elements/';
M = 'fl_lib/Electrical/Electrical Sensors/';
blocks = [gate_blocks(gates); {
    {'Supply', 'fl_lib/Electrical/Electrical Sources/DC Voltage Source', {'v0', supply_V.(name)}, ...
        {'L1', 's', 'R1', 'ground'}}
    {'InputCurrent', [M 'Current Sensor'], {}, {'L1', 's', 'R2', 'p1', 'R1', 'y2'}}
    {'Converter', converter_library(library), parameters, ...
        {'L1', 'G', 'L2', 'p1', 'L3', 'ground', 'R1', 'p2', 'R2', 'ground'}}
    {'Load', [E 'Resistor'], {'R', load_Ohm.(name)}, {'L1', 'p2', 'R1', 'ground'}}
    {'OutputVoltage', [M 'Voltage Sensor'], {}, {'L1', 'p2', 'R2', 'ground', 'R1', 'y1'}}
    }];
end

function blocks = chopper_blocks(name)
% 부하 저항 [Ω], 인덕턴스 [H], 기전력 [V].
load_R = struct('C1', '2', 'C2', '0.5', 'C3', '1', 'C4', '1', 'C5', '1');
load_L = struct('C1', '5e-3', 'C2', '5e-3', 'C3', '5e-3', 'C4', '20e-3', 'C5', '20e-3');
load_emf_V = struct('C2', '24', 'C3', '30');
package = 'ee.semiconductors.converters.choppers.';
negative = 'ground';
switch name
    case 'C1'
        library = 'One-Quadrant Chopper';
        special = {'chopper_type', 'ee.enum.converters.choppertype.firstquadrant'};
        gates = {'gate'};
    case 'C2'
        library = 'One-Quadrant Chopper';
        special = {'chopper_type', 'ee.enum.converters.choppertype.secondquadrant'};
        gates = {'gate'};
    case 'C3'
        library = 'Two-Quadrant Chopper';
        special = {'SourceFile', [package 'two_quadrant.quadrant12']};
        gates = {'gate', 'complement'};
    case 'C4'
        library = 'Two-Quadrant Chopper';
        special = {'SourceFile', [package 'two_quadrant.quadrant14']};
        gates = {'gate', 'gate'};
        negative = 'n2';
    case 'C5'
        library = ['Four-Quadrant' newline 'Chopper'];
        special = {};
        gates = {'gate', 'complement', 'complement', 'gate'};
        negative = 'n2';
end
parameters = [special, switch_parameters('ideal'), diode_parameters()];
E = 'fl_lib/Electrical/Electrical Elements/';
S = 'fl_lib/Electrical/Electrical Sources/';
M = 'fl_lib/Electrical/Electrical Sensors/';
inductor_end = negative;
if isfield(load_emf_V, name)
    inductor_end = 'e';
end
blocks = [gate_blocks(gates); {
    {'Supply', [S 'DC Voltage Source'], {'v0', '48'}, {'L1', 's', 'R1', 'ground'}}
    {'InputCurrent', [M 'Current Sensor'], {}, {'L1', 's', 'R2', 'p1', 'R1', 'y2'}}
    {'Chopper', converter_library(library), parameters, ...
        {'L1', 'G', 'L2', 'p1', 'L3', 'ground', 'R1', 'p2', 'R2', negative}}
    {'LoadCurrent', [M 'Current Sensor'], {}, {'L1', 'p2', 'R2', 'q', 'R1', 'y1'}}
    {'LoadR', [E 'Resistor'], {'R', load_R.(name)}, {'L1', 'q', 'R1', 'm'}}
    {'LoadL', [E 'Inductor'], inductor_parameters(load_L.(name)), {'L1', 'm', 'R1', inductor_end}}
    }];
if isfield(load_emf_V, name)
    blocks = [blocks; {{'Emf', [S 'DC Voltage Source'], {'v0', load_emf_V.(name)}, {'L1', 'e', 'R1', 'ground'}}}];
end
end

function blocks = three_phase_blocks(name)
E = 'fl_lib/Electrical/Electrical Elements/';
S = 'fl_lib/Electrical/Electrical Sources/';
M = 'fl_lib/Electrical/Electrical Sensors/';
P = 'fl_lib/Physical Signals/Sources/';
connectors = ['ee_lib/Connectors &' newline 'References/'];
multiplexer = converter_library(['Six-Pulse Gate' newline 'Multiplexer']);
converter = converter_library(['Converter' newline '(Three-Phase)']);
expanded = {'port_option', 'ee.enum.threePhasePort.expanded'};
converter_parameters = [expanded, switch_parameters('ideal'), diode_parameters()];
if strcmp(name, 'V1')
    offsets = {'0', '-2*pi/3', '2*pi/3'};
    phases = {'a', 'b', 'c'};
    blocks = {
        {'Supply', [S 'DC Voltage Source'], {'v0', '400'}, {'L1', 's', 'R1', 'ground'}}
        {'SupplyCurrent', [M 'Current Sensor'], {}, {'L1', 's', 'R2', 'p', 'R1', 'y2'}}
        {'Gates', multiplexer, {}, ...
            {'L1', 'upper_a', 'L2', 'lower_a', 'L3', 'upper_b', 'L4', 'lower_b', 'L5', 'upper_c', 'L6', 'lower_c', 'R1', 'G'}}
        {'Converter', converter, converter_parameters, ...
            {'L1', 'G', 'L2', 'a', 'L3', 'b', 'L4', 'c', 'R1', 'p', 'R2', 'ground'}}
        {'LoadCurrent', [M 'Current Sensor'], {}, {'L1', 'a', 'R2', 'qa', 'R1', 'y1'}}
        };
    tops = {'qa', 'b', 'c'};
    for k = 1:3
        phase = phases{k};
        blocks = [blocks; {
            {['Upper_' phase], [P 'PS Sine Wave'], sine_parameters('10', '7', '50', offsets{k}), {'R1', ['upper_' phase]}}
            {['Lower_' phase], [P 'PS Sine Wave'], sine_parameters('-10', '5', '50', offsets{k}), {'R1', ['lower_' phase]}}
            {['LoadR_' phase], [E 'Resistor'], {'R', '10'}, {'L1', tops{k}, 'R1', ['m' phase]}}
            {['LoadL_' phase], [E 'Inductor'], inductor_parameters('20e-3'), {'L1', ['m' phase], 'R1', 'ground'}}
            }]; %#ok<AGROW>
    end
    return
end
% 소스 임피던스 선택지 4 = 직렬 RL. 기생 컨덕턴스는 L 누설이다.
source = {'vline_rms', '400', 'shift', '0', 'freq', '50', 'impedance_option', '4', 'R', '0.1', 'L', '1e-3', ...
    'G_parasitic', '1e-6', 'I_specify', 'on', 'I_priority', 'High', 'I', '[0, 0, 0]'};
if strcmp(name, 'R1')
    rectifier_parameters = [expanded, {'Vf', '0.8', 'Ron', '1e-3', 'Goff', '1e-5'}];
    bridge = {{'Bridge', converter_library(['Rectifier' newline '(Three-Phase)']), rectifier_parameters, ...
        {'L1', 'a', 'L2', 'b', 'L3', 'c', 'R1', 'p', 'R2', 'n'}}};
else
    bridge = {
        {'GateZero', [P 'PS Constant'], {'constant', '0'}, {'R1', 'zero'}}
        {'Gates', multiplexer, {}, ...
            {'L1', 'zero', 'L2', 'zero', 'L3', 'zero', 'L4', 'zero', 'L5', 'zero', 'L6', 'zero', 'R1', 'G'}}
        {'Bridge', converter, converter_parameters, ...
            {'L1', 'G', 'L2', 'a', 'L3', 'b', 'L4', 'c', 'R1', 'p', 'R2', 'n'}}
        };
end
capacitor = {'c', '1e-3', 'r', '0.01', 'g', '0', 'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0'};
blocks = [{
    {'Grid', ['ee_lib/Sources/Voltage' newline 'Source' newline '(Three-Phase)'], source, {'L1', 'ground', 'R1', 'abc'}}
    {'Splitter', [connectors 'Phase Splitter'], {}, {'L1', 'abc', 'R1', 'ga', 'R2', 'b', 'R3', 'c'}}
    {'PhaseCurrent', [M 'Current Sensor'], {}, {'L1', 'ga', 'R2', 'a', 'R1', 'y1'}}
    {'Capacitor', [E 'Capacitor'], capacitor, {'L1', 'p', 'R1', 'n'}}
    {'Load', [E 'Resistor'], {'R', '50'}, {'L1', 'p', 'R1', 'n'}}
    {'DcVoltage', [M 'Voltage Sensor'], {}, {'L1', 'p', 'R2', 'n', 'R1', 'y2'}}
    }; bridge];
end

function blocks = three_level_blocks(name)
E = 'fl_lib/Electrical/Electrical Elements/';
S = 'fl_lib/Electrical/Electrical Sources/';
M = 'fl_lib/Electrical/Electrical Sensors/';
sine = 'fl_lib/Physical Signals/Sources/PS Sine Wave';
parameters = {'port_option', 'ee.enum.threePhasePort.expanded', ...
    'device_type', 'ee.enum.converters.switchingdevicethreelevel.ideal', 'Ron', '1e-3', 'Rds', '1e-3', ...
    'Goff', '1e-6', 'Vth', '6', 'diode_param', 'nodynamics', 'diode_Vf', '0.8', 'diode_Ron', '1e-3', ...
    'diode_Goff', '1e-5'};
phases = {'a', 'b', 'c'};
offsets = {'0', '-2*pi/3', '2*pi/3'};
load_tops = {'qa', 'b', 'c'};
% 게이트 (진폭, 치우침): S1, S2, S3, S4.
amplitudes = {'10', '10', '-10', '-10'};
biases = {'1.5', '10.5', '10.5', '1.5'};
gate_ports = {'R1', 'G'};
for k = 1:3
    for j = 1:4
        gate_ports = [gate_ports, {sprintf('L%d', 4 * (k - 1) + j), sprintf('gate_%s%d', phases{k}, j)}]; %#ok<AGROW>
    end
end
blocks = {
    {'UpperSupply', [S 'DC Voltage Source'], {'v0', '200'}, {'L1', 's', 'R1', 'z'}}
    {'LowerSupply', [S 'DC Voltage Source'], {'v0', '200'}, {'L1', 'z', 'R1', 'ground'}}
    {'SupplyCurrent', [M 'Current Sensor'], {}, {'L1', 's', 'R2', 'p', 'R1', 'y2'}}
    {'LoadCurrent', [M 'Current Sensor'], {}, {'L1', 'a', 'R2', 'qa', 'R1', 'y1'}}
    };
if strcmp(name, 'T1')
    blocks = [blocks; {
        {'Gates', converter_library(['Twelve-Pulse Gate' newline 'Multiplexer']), {}, gate_ports}
        {'Converter', converter_library(['Three-Level' newline 'Converter' newline '(Three-Phase)']), parameters, ...
            {'L1', 'G', 'L2', 'a', 'L3', 'b', 'L4', 'c', 'R1', 'p', 'R2', 'z', 'R3', 'ground'}}
        }];
else
    blocks = [blocks; discrete_three_level_blocks()];
end
for k = 1:3
    phase = phases{k};
    for j = 1:4
        blocks = [blocks; {{sprintf('Gate_%s%d', phase, j), sine, ...
            sine_parameters(amplitudes{j}, biases{j}, '50', offsets{k}), {'R1', sprintf('gate_%s%d', phase, j)}}}]; %#ok<AGROW>
    end
    blocks = [blocks; {
        {['LoadR_' phase], [E 'Resistor'], {'R', '10'}, {'L1', load_tops{k}, 'R1', ['m' phase]}}
        {['LoadL_' phase], [E 'Inductor'], inductor_parameters('20e-3'), {'L1', ['m' phase], 'R1', 'z'}}
        }]; %#ok<AGROW>
end
end

% 보호 다이오드 없는 3준위 브리지. 상 k의 안쪽 마디는 u_k (위)와 l_k (아래)다.
% Foundation Switch: LConn = [+], RConn = [신호, −]. Diode: LConn = [애노드], RConn = [캐소드].
function blocks = discrete_three_level_blocks()
E = 'fl_lib/Electrical/Electrical Elements/';
switch_values = {'R_closed', '1e-3', 'G_open', '1e-6', 'Threshold', '6'};
diode_values = {'Vf', '0.8', 'Ron', '1e-3', 'Goff', '1e-5'};
phases = {'a', 'b', 'c'};
blocks = {};
for k = 1:3
    phase = phases{k};
    upper = ['u_' phase];
    lower = ['l_' phase];
    chain = {'p', upper, phase, lower, 'ground'};
    for j = 1:4
        blocks = [blocks; {{sprintf('Switch_%s%d', phase, j), [E 'Switch'], switch_values, ...
            {'L1', chain{j}, 'R1', sprintf('gate_%s%d', phase, j), 'R2', chain{j + 1}}}}]; %#ok<AGROW>
    end
    blocks = [blocks; {
        {['ClampUpper_' phase], [E 'Diode'], diode_values, {'L1', 'z', 'R1', upper}}
        {['ClampLower_' phase], [E 'Diode'], diode_values, {'L1', lower, 'R1', 'z'}}
        }]; %#ok<AGROW>
end
end

function blocks = bidirectional_blocks(name)
E = 'fl_lib/Electrical/Electrical Elements/';
M = 'fl_lib/Electrical/Electrical Sensors/';
sine = 'fl_lib/Physical Signals/Sources/PS Sine Wave';
package = 'ee.semiconductors.converters.dcdc_converters.bidirectional.';
capacitors = {'C1', '1e-4', 'R1', '0.01', 'C2', '1e-4', 'R2', '0.01', 'vc1_specify', 'on', 'vc1_priority', 'High', ...
    'vc1', '0', 'vc2_specify', 'on', 'vc2_priority', 'High', 'vc2', '0'};
if name(2) <= '2'
    parameters = [{'SourceFile', [package 'nonisolated']}, switch_parameters('ideal'), diode_parameters(), capacitors, ...
        {'L', '1e-3', 'Rl', '0.05', 'iL_specify', 'on', 'iL_priority', 'High', 'iL', '0'}];
    blocks = gate_blocks({'gate', 'complement'});
else
    series = {'L', '0.05e-3', 'Rl', '0', 'T_L1', '0.95e-3', 'T_L2', '1e-3', 'T_k', '0.95/sqrt(0.95)'};
    if strcmp(name, 'B4')
        series = {'L', '0.5e-3', 'Rl', '0.05', 'T_L1', '1e-3', 'T_L2', '1e-3', 'T_k', '0.95'};
    end
    high = {'Ron_hv', '1e-3', 'Rds_hv', '1e-3', 'Goff_hv', '1e-5', 'Vth_hv', '6'};
    low = {'Ron_lv', '1e-3', 'Rds_lv', '1e-3', 'Goff_lv', '1e-5', 'Vth_lv', '6'};
    parameters = [{'SourceFile', [package 'dab']}, high, low, diode_parameters(), capacitors, series];
    % 1쪽 [G, 반대, 반대, G], 2쪽은 0.6 rad 늦춘 [G', 반대', 반대', G'].
    blocks = {
        {'Gate', sine, sine_parameters('10', '7', '1e4', '0'), {'R1', 'gate'}}
        {'Complement', sine, sine_parameters('-10', '5', '1e4', '0'), {'R1', 'complement'}}
        {'GateLate', sine, sine_parameters('10', '7', '1e4', '-0.6'), {'R1', 'late'}}
        {'ComplementLate', sine, sine_parameters('-10', '5', '1e4', '-0.6'), {'R1', 'late_complement'}}
        {'Gates', converter_library(['Eight-Pulse Gate' newline 'Multiplexer']), {}, {'R1', 'G', ...
            'L1', 'gate', 'L2', 'complement', 'L3', 'complement', 'L4', 'gate', ...
            'L5', 'late', 'L6', 'late_complement', 'L7', 'late_complement', 'L8', 'late'}}
        };
end
if strcmp(name, 'B2')
    supply_V = '12';
    load_Ohm = '20';
    source_port = 'p2';
    output_port = 'p1';
else
    supply_V = '48';
    load_Ohm = '5';
    source_port = 'p1';
    output_port = 'p2';
end
blocks = [blocks; {
    {'Supply', 'fl_lib/Electrical/Electrical Sources/DC Voltage Source', {'v0', supply_V}, {'L1', 's', 'R1', 'ground'}}
    {'SupplyR', [E 'Resistor'], {'R', '0.1'}, {'L1', 's', 'R1', 'r'}}
    {'SupplyCurrent', [M 'Current Sensor'], {}, {'L1', 'r', 'R2', source_port, 'R1', 'y2'}}
    {'Converter', converter_library('Bidirectional DC-DC Converter'), parameters, ...
        {'L1', 'G', 'L2', 'p1', 'L3', 'ground', 'R1', 'p2', 'R2', 'ground'}}
    {'Load', [E 'Resistor'], {'R', load_Ohm}, {'L1', output_port, 'R1', 'ground'}}
    {'OutputVoltage', [M 'Voltage Sensor'], {}, {'L1', output_port, 'R2', 'ground', 'R1', 'y1'}}
    }];
end

% 균형 3상 이상 전압원. a상 위상은 phase_rad, 순서는 a, b (−120°), c (+120°)다. 마디 이름은 sa, sb, sc다.
function blocks = balanced_source_blocks(line_rms_V, phase_rad)
phases = {'a', 'b', 'c'};
offsets = {'0', '-2*pi/3', '2*pi/3'};
blocks = {};
for k = 1:3
    parameters = {'amp', sprintf('%s*sqrt(2/3)', line_rms_V), 'shift_unit', 'rad', ...
        'shift', sprintf('%s + %s', phase_rad, offsets{k}), 'frequency', '60'};
    blocks = [blocks; {{['Source_' phases{k}], 'fl_lib/Electrical/Electrical Sources/AC Voltage Source', parameters, ...
        {'L1', ['s' phases{k}], 'R1', 'ground'}}}]; %#ok<AGROW>
end
end

function blocks = ac_dc_blocks(name)
E = 'fl_lib/Electrical/Electrical Elements/';
M = 'fl_lib/Electrical/Electrical Sensors/';
P = 'fl_lib/Physical Signals/Sources/';
common = {'port_option', 'ee.enum.threePhasePort.expanded', 'FRated', '60', 'Vline_rms_min', '80', 'tauVac', '0.01', ...
    'Vline_rms_ini', '100', 'Vang_ini', '0', 'gmin', '1e-6'};
if strcmp(name, 'A1')
    parameters = [common, {'droop', '1', 'Vdc_dynamics', 'ee.enum.converters.dynamics.yes', 'tauVdc', '0.02', ...
        'Vdc_ini', '100', 'power_dynamics', 'ee.enum.converters.powerDynamics.yes', 'tauP', '0.01', 'P_ini', '1e3'}];
    reference = {'Reference', [P 'PS Constant'], {'constant', '120'}, {'R1', 'vref'}};
    load_Ohm = '10';
else
    parameters = [common, {'droop', '0.5', 'Vdc_dynamics', 'ee.enum.converters.dynamics.no', ...
        'power_dynamics', 'ee.enum.converters.powerDynamics.no'}];
    reference = {'Reference', [P 'PS Sine Wave'], sine_parameters('20', '100', '5', '0'), {'R1', 'vref'}};
    load_Ohm = '20';
end
blocks = [balanced_source_blocks('110', '0.3'); {
    reference
    {'Current', [M 'Current Sensor'], {}, {'L1', 'sa', 'R2', 'a', 'R1', 'y1'}}
    {'Converter', converter_library(['AC-DC Converter' newline '(Three-Phase)']), parameters, ...
        {'L1', 'vref', 'L2', 'a', 'L3', 'sb', 'L4', 'sc', 'R1', 'p', 'R2', 'ground'}}
    {'DcVoltage', [M 'Voltage Sensor'], {}, {'L1', 'p', 'R2', 'ground', 'R1', 'y2'}}
    {'LoadCurrent', [M 'Current Sensor'], {}, {'L1', 'p', 'R2', 'l', 'R1', 'y3'}}
    {'Load', [E 'Resistor'], {'R', load_Ohm}, {'L1', 'l', 'R1', 'ground'}}
    }];
end

function blocks = power_load_blocks(name)
M = 'fl_lib/Electrical/Electrical Sensors/';
P = 'fl_lib/Physical Signals/Sources/';
common = {'port_option', 'ee.enum.threePhasePort.expanded', 'FRated', '60', 'Vline_rms_min', '100', 'tau', '0.01', ...
    'Vline_rms_ini', '200', 'Vang_ini', '0'};
line_V = '220';
if strcmp(name, 'P3')
    line_V = '80';
end
blocks = [balanced_source_blocks(line_V, '0.4'); {
    {'CurrentA', [M 'Current Sensor'], {}, {'L1', 'sa', 'R2', 'a', 'R1', 'y1'}}
    {'CurrentB', [M 'Current Sensor'], {}, {'L1', 'sb', 'R2', 'b', 'R1', 'y2'}}
    }];
if strcmp(name, 'P1')
    % 전력 단위는 블록 기본값 kW, kV·A다.
    parameters = [common, {'active_power', '2', 'reactive_power', '0.8', 'gmin', '1e-6'}];
    blocks = [blocks; {{'Load', ['ee_lib/Passive/Constant Power Load' newline '(Three-Phase)'], parameters, ...
        {'L1', 'a', 'L2', 'b', 'L3', 'sc'}}}];
    return
end
if strcmp(name, 'P2')
    active = {'Active', [P 'PS Sine Wave'], sine_parameters('500', '1500', '5', '0'), {'R1', 'active'}};
    reactive_VAr = '-300';
else
    active = {'Active', [P 'PS Constant'], {'constant', '1000'}, {'R1', 'active'}};
    reactive_VAr = '400';
end
blocks = [blocks; {
    active
    {'Reactive', [P 'PS Constant'], {'constant', reactive_VAr}, {'R1', 'reactive'}}
    {'Load', ['ee_lib/Passive/Dynamic Load' newline '(Three-Phase)'], [common, {'gmin', '0'}], ...
        {'L1', 'a', 'L2', 'b', 'L3', 'sc', 'L4', 'active', 'L5', 'reactive'}}
    }];
end

% chopper_type 1~5가 Class A~E다. LConn = [D, 1+, 1−], RConn = [2+, 2−].
% Controlled Current Source: LConn = [+], RConn = [신호, −]. 양의 신호는 +에서 회로로 나오므로 (+ = 접지, − = 2+)이면
% 2+에서 전류를 끌어간다.
function blocks = average_chopper_blocks(name)
S = 'fl_lib/Electrical/Electrical Sources/';
M = 'fl_lib/Electrical/Electrical Sensors/';
sine = 'fl_lib/Physical Signals/Sources/PS Sine Wave';
parameters = {'chopper_type', name(2)};
if strcmp(name, 'H2') || strcmp(name, 'H4')
    parameters = [parameters, {'efficiency_option', 'ee.enum.converters.efficiencyOption.tabulated', ...
        'i_vec', '[0, 2, 5]', 'efficiency_vec', '[90, 95, 98]'}];
else
    parameters = [parameters, {'efficiency_option', 'ee.enum.converters.efficiencyOption.constant', ...
        'efficiency_fixed', '90'}];
end
blocks = {
    {'Duty', sine, sine_parameters('0.3', '0.5', '7', '0'), {'R1', 'duty'}}
    {'Current', sine, sine_parameters('3', '0', '50', '0'), {'R1', 'current'}}
    {'Supply', [S 'DC Voltage Source'], {'v0', '100'}, {'L1', 's', 'R1', 'ground'}}
    {'InputCurrent', [M 'Current Sensor'], {}, {'L1', 's', 'R2', 'p1', 'R1', 'y1'}}
    {'Chopper', converter_library('Average-Value Chopper'), parameters, ...
        {'L1', 'duty', 'L2', 'p1', 'L3', 'ground', 'R1', 'p2', 'R2', 'ground'}}
    {'Load', [S 'Controlled Current Source'], {}, {'L1', 'ground', 'R1', 'current', 'R2', 'p2'}}
    {'OutputVoltage', [M 'Voltage Sensor'], {}, {'L1', 'p2', 'R2', 'ground', 'R1', 'y2'}}
    };
end

% 비안정 회로. Timer: LConn = [TRIG, OUT, RESET], RConn = [DISCH, THRES, CONT].
% Controlled Voltage Source: LConn = [+], RConn = [신호, −].
function blocks = timer_blocks(name)
E = 'fl_lib/Electrical/Electrical Elements/';
S = 'fl_lib/Electrical/Electrical Sources/';
M = 'fl_lib/Electrical/Electrical Sensors/';
common = {'V_OL', '0', 'R_OUT', '8', 'Delay', '10e-6', 'R_closed', '12', 'R_open', '500e6', 'R_DIV', '5'};
capacitor = {'c', '0.1e-6', 'r', '0', 'g', '0', 'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0'};
if strcmp(name, 'M1')
    supply_V = '15';
    timer = [common, {'V_CC', '15', 'V_OH', '14.1'}];
    ports = {'L1', 'c', 'L2', 'out', 'L3', 's', 'R1', 'x', 'R2', 'c'};
    extra = {};
else
    supply_V = '12';
    timer = [common, {'V_CC', '12', 'V_OH', '11'}];
    ports = {'L1', 'c', 'L2', 'out', 'L3', 'r', 'R1', 'x', 'R2', 'c', 'R3', 'cont'};
    extra = {
        {'Control', [S 'DC Voltage Source'], {'v0', '9'}, {'L1', 'cont', 'R1', 'ground'}}
        {'ResetSignal', 'fl_lib/Physical Signals/Sources/PS Sine Wave', sine_parameters('10', '10', '150', '0'), ...
            {'R1', 'reset_signal'}}
        {'Reset', [S 'Controlled Voltage Source'], {}, {'L1', 'r', 'R1', 'reset_signal', 'R2', 'ground'}}
        };
end
blocks = [{
    {'Supply', [S 'DC Voltage Source'], {'v0', supply_V}, {'L1', 's', 'R1', 'ground'}}
    {'RA', [E 'Resistor'], {'R', '1e3'}, {'L1', 's', 'R1', 'x'}}
    {'RB', [E 'Resistor'], {'R', '10e3'}, {'L1', 'x', 'R1', 'c'}}
    {'Capacitor', [E 'Capacitor'], capacitor, {'L1', 'c', 'R1', 'ground'}}
    {'Timer', 'ee_lib/Integrated Circuits/Timer', timer, ports}
    {'Load', [E 'Resistor'], {'R', '1e3'}, {'L1', 'out', 'R1', 'ground'}}
    {'CapacitorVoltage', [M 'Voltage Sensor'], {}, {'L1', 'c', 'R2', 'ground', 'R1', 'y1'}}
    {'OutVoltage', [M 'Voltage Sensor'], {}, {'L1', 'out', 'R2', 'ground', 'R1', 'y2'}}
    }; extra];
end

% Battery Single Particle: LConn = [+], RConn = [−, H]. 전위 표는 fixture의 Nuri 곡선 39점이다 (블록 기본 표를 쓰지 않는다).
% Temperature Sensor: LConn = [A], RConn = [B, 신호]. Convective Heat Transfer: LConn = [A], RConn = [B].
function blocks = battery_blocks(name)
S = 'fl_lib/Electrical/Electrical Sources/';
H = 'fl_lib/Thermal/';
enum = 'simscape.battery.enum.cells.electrochemical.';
z = 'linspace(0, 1, 39)';
parameters = {'NormalizedStoichiometryBreakpoints', z, ...
    'OpenCircuitPotentialAnode', ['(0.08 + 0.9*exp(-20*' z ') + 0.05*(1 - ' z '))'''], ...
    'OpenCircuitPotentialCathode', ['(4.3 - 0.6*' z ' - 0.3*' z '.^8)''']};
amplitude_A = '3';
if strcmp(name, 'S2')
    amplitude_A = '8';
    parameters = [parameters, {'InnerSEIMethod', [enum 'InnerSEIMethod.diffusionLimitedSEIGrowth'], ...
        'PlatingMethod', [enum 'PlatingMethod.fractionalReversiblePlating']}];
end
blocks = {
    {'Current', 'fl_lib/Physical Signals/Sources/PS Sine Wave', sine_parameters(amplitude_A, '0', '1/300', '0.2'), ...
        {'R1', 'current'}}
    {'Source', [S 'Controlled Current Source'], {}, {'L1', 'p', 'R1', 'current', 'R2', 'ground'}}
    {'Battery', battery_library(), parameters, {'L1', 'p', 'R1', 'ground', 'R2', 'h'}}
    {'Convection', [H 'Thermal Elements/Convective Heat Transfer'], ...
        {'area', '1', 'area_unit', 'm^2', 'heat_tr_coeff', '0.5', 'heat_tr_coeff_unit', 'W/(m^2*K)'}, {'L1', 'h', 'R1', 'ambient'}}
    {'Ambient', [H 'Thermal Sources/Temperature Source'], {'temperature', '298.15', 'temperature_unit', 'K'}, ...
        {'L1', 'ambient'}}
    {'ThermalReference', [H 'Thermal Elements/Thermal Reference'], {}, {'L1', 'hground'}}
    {'Voltage', 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor', {}, {'L1', 'p', 'R2', 'ground', 'R1', 'y1'}}
    {'Temperature', [H 'Thermal Sensors/Temperature Sensor'], {}, {'L1', 'h', 'R1', 'hground', 'R2', 'y2'}}
    };
end

function path = battery_library()
found = find_system('batt_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'SourceFile', ...
    'batt.cells.electrochemical.batterySingleParticle');
path = found{1};
end

% Two-Winding Transformer (Three-Phase): LConn = [~1], RConn = [~2] (Yn이면 중성점 포트가 하나씩 더 있다).
% X4는 X1을 5다리 철심으로 바꾼 것이다 (Nuri fixture에는 아직 없다). 블록은 5다리이고 자화 저항이 있으면 귀환 다리에도
% 다른 다리와 같은 맴돌이 고리를 둔다. X4에서 이 고리의 영향은 약 4e-4다.
% 10 kVA, 60 Hz, 400 V / 200 V. 부하 기준 임피던스는 200²/10000 = 4 Ω이다.
function blocks = transformer_blocks(name)
E = 'fl_lib/Electrical/Electrical Elements/';
M = 'fl_lib/Electrical/Electrical Sensors/';
splitter = ['ee_lib/Connectors &' newline 'References/Phase Splitter'];
winding = 'ee.enum.windingconnection.';
connections = struct('X1', {{'Yg', 'Yg'}}, 'X2', {{'delta1', 'Yg'}}, 'X3', {{'Yg', 'delta11'}}, ...
    'X4', {{'Yg', 'Yg'}});
load_Ohm = struct('X1', {{'4', '6', '8'}}, 'X2', {{'4', '4', '4'}}, 'X3', {{'4', '6', '8'}}, ...
    'X4', {{'4', '6', '8'}});
parameters = {'SRated', '10', 'SRated_unit', 'kV*A', 'FRated', '60', 'VRated1', '400', 'VRated1_unit', 'V', ...
    'VRated2', '200', 'VRated2_unit', 'V', 'Winding1Connection', [winding connections.(name){1}], ...
    'Winding2Connection', [winding connections.(name){2}], 'pu_Rw1', '0.01', 'pu_Rw2', '0.01', 'pu_X0', '0.5'};
if ~strcmp(name, 'X2')
    parameters = [parameters, {'leakage_reactance_option', 'ee.enum.transformer_leakage.include', ...
        'pu_Xl1', '0.02', 'pu_Xl2', '0.02', ...
        'magnetizing_resistance_option', 'ee.enum.transformer_magnetizingResistance.include', 'pu_Rm', '100', ...
        'magnetizing_reactance_option', 'ee.enum.transformer_magnetizingReactance.include', 'pu_Xm', '50', ...
        'i1_specify', 'on', 'i1_priority', 'High', 'i1', '[0, 0, 0]', ...
        'i2_specify', 'on', 'i2_priority', 'High', 'i2', '[0, 0, 0]', ...
        'phi_specify', 'on', 'phi_priority', 'High', 'phi', '[0, 0, 0]'}];
end
if strcmp(name, 'X3') || strcmp(name, 'X4')
    parameters = [parameters, {'CoreType', 'ee.enum.coretype.fivelimb'}];
end
blocks = [balanced_source_blocks('400', '0'); {
    {'PrimarySplitter', splitter, {}, {'L1', 'abc1', 'R1', 'pa', 'R2', 'pb', 'R3', 'pc'}}
    {'Transformer', ['ee_lib/Passive/Transformers/Two-Winding' newline 'Transformer' newline '(Three-Phase)'], ...
        parameters, {'L1', 'abc1', 'R1', 'abc2'}}
    {'SecondarySplitter', splitter, {}, {'L1', 'abc2', 'R1', 'qa', 'R2', 'qb', 'R3', 'qc'}}
    }];
phases = 'abc';
for k = 1:3
    phase = phases(k);
    blocks = [blocks; {
        {['Current_' phase], [M 'Current Sensor'], {}, {'L1', ['s' phase], 'R2', ['p' phase], 'R1', sprintf('y%d', k)}}
        {['Load_' phase], [E 'Resistor'], {'R', load_Ohm.(name){k}}, {'L1', ['q' phase], 'R1', 'ground'}}
        {['Voltage_' phase], [M 'Voltage Sensor'], {}, ...
            {'L1', ['q' phase], 'R2', 'ground', 'R1', sprintf('y%d', 3 + k)}}
        }]; %#ok<AGROW>
end
end

% Three-Winding Transformer (Three-Phase): LConn = [~1], RConn = [~2, ~3].
% 10 kVA, 60 Hz, 400 / 200 / 100 V. 부하 기준 임피던스는 첫 2차 4 Ω, 둘째 2차 1 Ω이다.
function blocks = three_winding_blocks(name)
E = 'fl_lib/Electrical/Electrical Elements/';
M = 'fl_lib/Electrical/Electrical Sensors/';
splitter = ['ee_lib/Connectors &' newline 'References/Phase Splitter'];
winding = 'ee.enum.windingconnection.';
connections = struct('W1', {{'Yg', 'Yg', 'Yg'}}, 'W2', {{'Yg', 'Yg', 'delta1'}}, 'W3', {{'Yg', 'delta11', 'Yg'}});
load_Ohm = {{'4', '6', '8'}, {'2', '1', '1.5'}};
parameters = {'SRated', '10', 'SRated_unit', 'kV*A', 'FRated', '60', 'pu_X0', '0.5', ...
    'leakage_reactance_option', 'ee.enum.transformer_leakage.include', ...
    'magnetizing_resistance_option', 'ee.enum.transformer_magnetizingResistance.include', 'pu_Rm', '100', ...
    'magnetizing_reactance_option', 'ee.enum.transformer_magnetizingReactance.include', 'pu_Xm', '50', ...
    'phi_specify', 'on', 'phi_priority', 'High', 'phi', '[0, 0, 0]'};
voltages = {'400', '200', '100'};
for j = 1:3
    side = num2str(j);
    parameters = [parameters, {['VRated' side], voltages{j}, ['VRated' side '_unit'], 'V', ...
        ['Winding' side 'Connection'], [winding connections.(name){j}], ['pu_Rw' side], '0.01', ['pu_Xl' side], '0.02', ...
        ['i' side '_specify'], 'on', ['i' side '_priority'], 'High', ['i' side], '[0, 0, 0]'}]; %#ok<AGROW>
end
if strcmp(name, 'W2')
    parameters = [parameters, {'CoreType', 'ee.enum.coretype.fivelimb'}];
end
blocks = [balanced_source_blocks('400', '0'); {
    {'PrimarySplitter', splitter, {}, {'L1', 'abc1', 'R1', 'pa', 'R2', 'pb', 'R3', 'pc'}}
    {'Transformer', ['ee_lib/Passive/Transformers/Three-Winding' newline 'Transformer' newline '(Three-Phase)'], ...
        parameters, {'L1', 'abc1', 'R1', 'abc2', 'R2', 'abc3'}}
    {'SecondarySplitter', splitter, {}, {'L1', 'abc2', 'R1', 'q2a', 'R2', 'q2b', 'R3', 'q2c'}}
    {'TertiarySplitter', splitter, {}, {'L1', 'abc3', 'R1', 'q3a', 'R2', 'q3b', 'R3', 'q3c'}}
    }];
phases = 'abc';
for k = 1:3
    phase = phases(k);
    blocks = [blocks; {
        {['Current_' phase], [M 'Current Sensor'], {}, {'L1', ['s' phase], 'R2', ['p' phase], 'R1', sprintf('y%d', k)}}
        }]; %#ok<AGROW>
    for j = 2:3
        node = sprintf('q%d%s', j, phase);
        blocks = [blocks; {
            {sprintf('Load%d_%s', j, phase), [E 'Resistor'], {'R', load_Ohm{j - 1}{k}}, {'L1', node, 'R1', 'ground'}}
            {sprintf('Voltage%d_%s', j, phase), [M 'Voltage Sensor'], {}, ...
                {'L1', node, 'R2', 'ground', 'R1', sprintf('y%d', 3 * (j - 1) + k)}}
            }]; %#ok<AGROW>
    end
end
end

% ---------------------------------------------------------------------------------------------------------------
% 공통 부품.

function path = converter_library(block)
path = ['ee_lib/Semiconductors &' newline 'Converters/Converters/' block];
end

function parameters = switch_parameters(device)
parameters = {'device_type', ['ee.enum.converters.switchingdevice.' device], 'Vf', '0.8', 'Ron', '1e-3', ...
    'Rds', '1e-3', 'Goff', '1e-5', 'Vth', '6'};
end

function parameters = diode_parameters()
% diode_param의 열거형은 블록마다 다르다 (protectiondiode 또는 diode). apply_parameters가 블록에 맞는 이름을 고른다.
parameters = {'diode_param', 'nodynamics', 'diode_Vf', '0.8', 'diode_Ron', '1e-3', 'diode_Goff', '1e-5'};
end

function parameters = inductor_parameters(inductance_H)
parameters = {'l', inductance_H, 'r', '0', 'g', '0', 'i_L_specify', 'on', 'i_L_priority', 'High', 'i_L', '0'};
end

function parameters = sine_parameters(amplitude, bias, frequency_Hz, phase_rad)
parameters = {'amplitude', amplitude, 'bias', bias, 'frequency_SI', frequency_Hz, 'frequency_SI_unit', 'Hz', ...
    'phase', phase_rad, 'phase_unit', 'rad'};
end

% 게이트 G = 10 sin(2π 10⁴ t) + 7 [V]와 반대 게이트 −10 sin(2π 10⁴ t) + 5 [V]. 게이트가 둘 이상이면 묶는다.
function blocks = gate_blocks(gates)
sine = 'fl_lib/Physical Signals/Sources/PS Sine Wave';
blocks = {};
if numel(gates) == 1
    signal_nodes = struct('gate', 'G', 'complement', 'G');
else
    signal_nodes = struct('gate', 'gate', 'complement', 'complement');
end
if any(strcmp(gates, 'gate'))
    blocks = [blocks; {{'Gate', sine, sine_parameters('10', '7', '1e4', '0'), {'R1', signal_nodes.gate}}}];
end
if any(strcmp(gates, 'complement'))
    blocks = [blocks; {{'Complement', sine, sine_parameters('-10', '5', '1e4', '0'), {'R1', signal_nodes.complement}}}];
end
if numel(gates) == 1
    return
end
ports = {'R1', 'G'};
for k = 1:numel(gates)
    ports = [ports, {sprintf('L%d', k), gates{k}}]; %#ok<AGROW>
end
if numel(gates) == 2
    multiplexer = ['Two-Pulse Gate' newline 'Multiplexer'];
else
    multiplexer = ['Four-Pulse Gate' newline 'Multiplexer'];
end
blocks = [blocks; {{'Gates', converter_library(multiplexer), {}, ports}}];
end

function apply_parameters(path, parameters)
for p = 1:2:numel(parameters)
    value = parameters{p + 1};
    if strcmp(parameters{p}, 'diode_param')
        current = get_param(path, 'diode_param');
        value = [current(1:find(current == '.', 1, 'last')) value]; %#ok<AGROW>
    end
    set_param(path, parameters{p}, value);
end
end

function connect_blocks(model, blocks)
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
nodes = containers.Map();
for b = 1:numel(blocks)
    spec = blocks{b};
    path = [model '/' spec{1}];
    add_block(spec{2}, path, 'Position', [100 + 160 * b, 100, 180 + 160 * b, 220]);
    apply_parameters(path, spec{3});
    handles = get_param(path, 'PortHandles');
    ports = spec{4};
    for p = 1:2:numel(ports)
        port = ports{p};
        index = str2double(port(2:end));
        if port(1) == 'L'
            handle = handles.LConn(index);
        else
            handle = handles.RConn(index);
        end
        node = ports{p + 1};
        if node(1) == 'y'
            add_output(model, handle, str2double(node(2:end)));
        elseif isKey(nodes, node)
            add_line(model, nodes(node), handle, 'autorouting', 'on');
        else
            nodes(node) = handle;
        end
    end
end
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/Ground']);
ground = get_param([model '/Ground'], 'PortHandles');
add_line(model, ground.LConn(1), nodes('ground'), 'autorouting', 'on');
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes('ground'), 'autorouting', 'on');
end

function add_output(model, handle, index)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter);
add_block('simulink/Sinks/Out1', outport, 'Port', num2str(index));
converter_ports = get_param(converter, 'PortHandles');
outport_ports = get_param(outport, 'PortHandles');
add_line(model, handle, converter_ports.LConn(1), 'autorouting', 'on');
add_line(model, converter_ports.Outport(1), outport_ports.Inport(1), 'autorouting', 'on');
end
