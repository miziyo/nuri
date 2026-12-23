function result = simscape_lib_electrical_semiconductors(output_folder, selected, tolerance_factor)
% 작업 171 (정확도 감사 2차): 반도체 시험 모델을 Simscape Electrical (ee_lib, R2026a)로 풀어 CSV로 쓴다.
%   transistors_Q1~Q6, switching_devices_D1~D4, diodes_E1~E4, mos_capacitors_M1·M2, spice_bjt_N1~N3·P1·P2,
%   spice_jfet_J1~J3·P1·P2, spice_mos_M1~M4·P1·P2, optoelectronics_O1~O3
% 사례 이름은 '묶음_fixture 이름'이고 파일은 simscape_lib_electrical_<사례 이름>.csv다.
% 사용: simscape_lib_electrical_semiconductors()                   -> 모든 사례를 benchmarks/data/에 쓴다
%       simscape_lib_electrical_semiconductors(folder, names)      -> 고른 사례만 그 폴더에 쓴다 (예: {'diodes_E1'})
%       simscape_lib_electrical_semiconductors(folder, names, 0.1) -> 허용 오차를 10배 줄여 쓴다 (기록 자체의 오차 확인용)
%       model = simscape_lib_electrical_semiconductors([], name)   -> 출력 인수가 있으면 모델만 만들고 이름을 돌려준다
% 회로, 매개변수, 처음 값, 출력 순서, 시각은 benchmarks/lib_electrical/*_fixtures.jl과 같다. 열은 [t, 출력...]이다.
% 풀이기: 가변 걸음, 대부분 ode15s, RelTol 1e-10, AbsTol 1e-12 (예외는 build_case). Simscape 지역 풀이기는 쓰지 않는다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn):
%   NPN: L = [B], R = [C, E]. PNP: L = [B], R = [E, C]. JFET (N, P)과 N-MOSFET: L = [G], R = [D, S]. P-MOSFET: L = [G], R = [S, D].
%   이상 소자 (Thyristor, GTO, IGBT, MOSFET, Ideal Switch): L = [게이트 신호], R = [위 단자, 아래 단자].
%   Half-Bridge: L = [G (신호 2개 묶음), H (열), +], R = [가운데, −].
%   SPICE NPN·PNP: L = [B], R = [C, 기판, E]. SPICE JFET: L = [G], R = [D, S]. SPICE MOS: L = [G], R = [D, B, S].
%   LED, Photodiode: L = [W (신호), 애노드], R = [캐소드]. Pressure Transducer: L = [A], R = [+, −].

names = {'transistors_Q1', 'transistors_Q2', 'transistors_Q3', 'transistors_Q4', 'transistors_Q5', 'transistors_Q6', ...
    'switching_devices_D1', 'switching_devices_D2', 'switching_devices_D3', 'switching_devices_D4', ...
    'diodes_E1', 'diodes_E2', 'diodes_E3', 'diodes_E4', 'mos_capacitors_M1', 'mos_capacitors_M2', ...
    'spice_bjt_N1', 'spice_bjt_N2', 'spice_bjt_N3', 'spice_bjt_P1', 'spice_bjt_P2', ...
    'spice_jfet_J1', 'spice_jfet_J2', 'spice_jfet_J3', 'spice_jfet_P1', 'spice_jfet_P2', ...
    'spice_mos_M1', 'spice_mos_M2', 'spice_mos_M3', 'spice_mos_M4', 'spice_mos_P1', 'spice_mos_P2', ...
    'optoelectronics_O1', 'optoelectronics_O2', 'optoelectronics_O3'};
if nargin >= 2 && ~isempty(selected)
    names = cellstr(selected);
end
if nargin < 3
    tolerance_factor = 1;
end
if nargout > 0
    result = build_case(names{1}, tolerance_factor);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
time_limit_s = 60;
for k = 1:numel(names)
    model = build_case(names{k}, tolerance_factor);
    cleanup = onCleanup(@() close_system(model, 0));
    timer = tic;
    out = sim(model, 'TimeOut', time_limit_s);
    if numel(out.tout) ~= output_count(model)
        error('%s: 제한 시간 %d s 안에 끝나지 않았다 (%d점).', names{k}, time_limit_s, numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_lib_electrical_' names{k} '.csv']), 'w');
    fprintf(file_id, 't_s%s\n', sprintf(',y%d', 1:size(out.yout, 2)));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    fprintf('%s: %d점, %.1f s. t = 0 행:%s\n', names{k}, size(data, 1), toc(timer), sprintf(' %.6g', data(1, 2:end)));
    clear cleanup
end
end

function count = output_count(model)
count = numel(eval(get_param(model, 'OutputTimes')));
end

function model = build_case(key, tolerance_factor)
separator = find(key == '_', 1, 'last');
group = key(1:separator - 1);
name = key(separator + 1:end);
model = ['nuri_' key];
if bdIsLoaded(model)
    close_system(model, 0);
end
load_system('fl_lib');
load_system('ee_lib');
load_system('nesl_utility');
new_system(model);
switch group
    case 'transistors'
        blocks = transistor_blocks(name);
        times = [2e-3, 400];
    case 'switching_devices'
        blocks = switching_blocks(name);
        times = struct('D1', [0.04, 400], 'D2', [0.01, 400], 'D3', [0.04, 400], 'D4', [0.02, 400]).(name);
    case 'diodes'
        blocks = diode_blocks(name);
        times = struct('E1', [0.04, 400], 'E2', [0.04, 400], 'E3', [2e-3, 400], 'E4', [0.04, 400]).(name);
    case 'mos_capacitors'
        blocks = mos_capacitor_blocks(name);
        times = [2e-3, 400];
    case 'spice_bjt'
        blocks = spice_bjt_blocks(name);
        times = [2e-3, 40];
    case 'spice_jfet'
        blocks = spice_jfet_blocks(name);
        times = [2e-3, 40];
    case 'spice_mos'
        blocks = spice_mos_blocks(name);
        times = [2e-3, 40];
    case 'optoelectronics'
        blocks = optoelectronic_blocks(name);
        times = struct('O1', [0.04, 400], 'O2', [0.2, 200], 'O3', [2, 200]).(name);
end
connect_blocks(model, blocks);
% 풀이기 설정: {풀이기, RelTol, AbsTol, 첫 걸음}. 접합·게이트 용량이 큰 사례는 기본 설정에서 t = 0 근처의 걸음이
% 반올림 한계로 줄어 멈춘다. 그래서 끝까지 풀리는 설정 가운데 가장 엄격한 것을 쓴다.
solver = {'ode15s', 1e-10, 1e-12, 'auto'};
if any(strcmp(key, {'transistors_Q6', 'spice_bjt_N3', 'spice_bjt_P2', 'diodes_E3'}))
    solver = {'ode15s', 1e-9, 1e-11, 'auto'};
elseif any(strcmp(key, {'spice_jfet_J3', 'spice_jfet_P2'}))
    solver = {'daessc', 1e-9, 1e-11, 'auto'};
elseif any(strcmp(key, {'spice_mos_M3', 'spice_mos_M4'}))
    solver = {'ode15s', 1e-10, 1e-9, '1e-10'};
elseif strcmp(key, 'spice_mos_P2')
    % 이 사례만 RelTol 1e-9에서 풀리지 않는다. 영점 교차 검출도 끈다.
    solver = {'ode15s', 1e-8, 1e-8, 'auto'};
    set_param(model, 'ZeroCrossControl', 'DisableAll');
end
set_param(model, 'StopTime', num2str(times(1), 17), 'Solver', solver{1}, 'InitialStep', solver{4}, ...
    'RelTol', num2str(solver{2} * tolerance_factor, 17), 'AbsTol', num2str(solver{3} * tolerance_factor, 17), ...
    'MaxStep', num2str(times(1) / 4000, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', sprintf('linspace(0, %.17g, %d)', times(1), times(2) + 1), 'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

% ---------------------------------------------------------------------------------------------------------------
% 블록 표: {이름, 라이브러리 경로, 매개변수 {이름, 값, ...}, 포트 {포트, 절점, ...}}
% 절점 'y2'는 출력 2번, 'ground'는 전기 접지다.

function blocks = transistor_blocks(name)
switch name
    case 'Q1'
        % 데이터시트 기본값. parameterization: 1 데이터시트, 2 식 매개변수.
        device = {'Device', semiconductor(['NPN Bipolar' newline 'Transistor']), {'parameterization', '1'}, ...
            {'L1', 'b', 'R1', 'x', 'R2', 'ground'}};
        blocks = {ac_source('Supply', 's', 'ground', '10', '250', '0'); resistor('Load', 's', 'x', '2000')
            ac_source('Input', 'in', 'ground', '1', '1000', '0'); resistor('Base', 'in', 'b', '10e3'); device};
    case 'Q2'
        parameters = {'parameterization', '2', 'IS', '1e-14', 'BF', '50', 'VAF', '100', 'BR', '1', 'prmEquCoeff', '2', ...
            'XTB', '1.5', 'TdeviceEquCoeff_unit', 'K', 'TdeviceEquCoeff', '350'};
        device = {'Device', semiconductor(['PNP Bipolar' newline 'Transistor']), parameters, ...
            {'L1', 'b', 'R1', 'e', 'R2', 'x'}};
        blocks = {ac_source('Supply', 'e', 'ground', '5', '250', '0'); resistor('Load', 'x', 'ground', '1000')
            ac_source('Input', 'in', 'e', '1', '1000', '180'); resistor('Base', 'in', 'b', '20e3'); device};
    case 'Q3'
        device = {'Device', semiconductor('N-Channel JFET'), {}, {'L1', 'g', 'R1', 'x', 'R2', 'ground'}};
        blocks = {ac_source('Supply', 's', 'ground', '15', '250', '0'); resistor('Load', 's', 'x', '2000')
            ac_source('Input', 'in', 'ground', '3', '1000', '0'); resistor('Gate', 'in', 'g', '1000'); device};
    case 'Q4'
        enum = 'ee.enum.semiconductors.';
        parameters = {'parameterization', [enum 'paramJFET.equationParameters'], 'Beta', '6.2e-4', 'Vt0', '2.3', ...
            'Lchannel', '0.003', 'IS', '5e-10', 'C_param', [enum 'paramJFET.equationParameters'], 'C_GS', '3', ...
            'C_GD', '1.5', 'prmEquCoeff', [enum 'paramJFETTemperature.ModelTemperatureDependence'], 'dVt0_dT', '-2', ...
            'BEXEquCoeff', '-1.5', 'TdeviceEquCoeff_unit', 'K', 'TdeviceEquCoeff', '320'};
        device = {'Device', semiconductor('P-Channel JFET'), parameters, {'L1', 'g', 'R1', 'x', 'R2', 'ground'}};
        blocks = {ac_source('Input', 'in', 'ground', '3', '1000', '0'); resistor('Gate', 'in', 'g', '1000')
            ac_source('Drive', 's', 'ground', '5', '750', '0'); resistor('Load', 's', 'x', '500'); device};
    case 'Q5'
        device = {'Device', semiconductor('N-Channel MOSFET'), {}, {'L1', 'g', 'R1', 'x', 'R2', 'ground'}};
        blocks = {ac_source('Supply', 's', 'ground', '20', '250', '0'); resistor('Load', 's', 'x', '10')
            ac_source('Input', 'in', 'ground', '12', '1000', '0'); resistor('Gate', 'in', 'g', '10'); device};
    case 'Q6'
        parameters = {'parameterization', 'ee.enum.mosfet.parameterization.equation', 'Beta', '2', 'Vth', '-1.7', ...
            'Vth0', '-1.7', 'lam', '0.02', 'C_iss', '350', 'C_rss', '80', 'C_oss', '200', ...
            'prmEquCoeff', 'ee.enum.temperatureParameterization.simulation', 'dVth_dT', '-3', 'dVth0_dT', '-3', ...
            'BEXEquCoeff', '-1.5', 'TdeviceEquCoeff_unit', 'K', 'TdeviceEquCoeff', '350'};
        device = {'Device', semiconductor('P-Channel MOSFET'), parameters, {'L1', 'g', 'R1', 'ground', 'R2', 'x'}};
        blocks = {ac_source('Input', 'in', 'ground', '10', '1000', '0'); resistor('Gate', 'in', 'g', '10')
            ac_source('Drive', 's', 'ground', '5', '750', '0'); resistor('Load', 's', 'x', '5'); device};
end
blocks = [blocks; {voltage_sensor('Voltage', 'x', 'y1')}];
end

function blocks = switching_blocks(name)
common = {'Ron', '1e-3', 'Goff', '1e-6', 'diode_param', 'ee.enum.semiconductors.protectionDiode.external'};
gate_sine = 'fl_lib/Physical Signals/Sources/PS Sine Wave';
switch name
    case {'D1', 'D3'}
        latch = [common, {'Vgt', '1', 'Vf', '0.8', 'Ih', '0.5'}];
        if strcmp(name, 'D1')
            gate = {'Gate', 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', '5'}, {'R1', 'gate'}};
            library = ['Thyristor' newline '(Piecewise' newline 'Linear)'];
        else
            gate = {'Gate', gate_sine, sine_parameters('2', '0', '100', '0'), {'R1', 'gate'}};
            library = 'GTO';
            latch = [latch, {'Vgt_off', '-1'}];
        end
        blocks = {gate; ac_source('Supply', 's', 'ground', '100', '50', '0')
            {'Device', semiconductor(library), latch, {'L1', 'gate', 'R1', 's', 'R2', 'k'}}
            resistor('Load', 'k', 'ground', '10'); voltage_sensor('Voltage', 'k', 'y1')};
    case 'D2'
        libraries = {['Ideal Semiconductor' newline 'Switch'], ['MOSFET' newline '(Ideal,' newline 'Switching)'], ...
            ['IGBT' newline '(Ideal,' newline 'Switching)']};
        parameters = {[common, {'Vth', '0.5'}], [{'Rds', '1e-3', 'Vth', '6'}, common(3:end)], ...
            [common, {'Vth', '6', 'Vf', '0.8'}]};
        blocks = {{'Gate', gate_sine, sine_parameters('10', '0', '200', '0'), {'R1', 'gate'}}
            dc_source('Supply', 's', 'ground', '50')};
        for k = 1:3
            node = sprintf('k%d', k);
            blocks = [blocks; {
                {sprintf('Device%d', k), semiconductor(libraries{k}), parameters{k}, {'L1', 'gate', 'R1', 's', 'R2', node}}
                resistor(sprintf('Load%d', k), node, 'ground', '5')
                voltage_sensor(sprintf('Voltage%d', k), node, sprintf('y%d', k))
                }]; %#ok<AGROW>
        end
    case 'D4'
        parameters = {'device_type', 'ee.enum.converters.switches.mosfet', 'mosfet_Vth', '0.5', 'mosfet_Rds', '1e-3', ...
            'Goff', '1e-6', 'diode_param', 'ee.enum.include.yes', 'diode_Vf', '0.8', 'diode_Ron', '1e-3', ...
            'diode_Goff', '1e-8'};
        blocks = {{'UpperGate', gate_sine, sine_parameters('10', '0', '100', '0'), {'R1', 'upper'}}
            {'LowerGate', gate_sine, sine_parameters('-10', '0', '100', '0'), {'R1', 'lower'}}
            {'Gates', 'fl_lib/Physical Signals/Functions/PS Concatenate', {'catColumns', 'true'}, {'L1', 'upper', 'L2', 'lower', 'R1', 'gates'}}
            dc_source('Supply', 's', 'ground', '100')
            {'Device', semiconductor(['Half-Bridge (Ideal,' newline 'Switching)']), parameters, ...
                {'L1', 'gates', 'L3', 's', 'R1', 'm', 'R2', 'ground'}}
            resistor('Load', 'm', 'ground', '10'); voltage_sensor('Voltage', 'm', 'y1')};
end
end

function blocks = diode_blocks(name)
source = struct('E1', {{'10', '50', '100'}}, 'E2', {{'20', '50', '100'}}, 'E3', {{'8', '1000', '100'}}, ...
    'E4', {{'5', '50', '50'}}).(name);
library = semiconductor('Diode');
switch name
    case 'E1'
        parameters = {'ModelType', 'ee.enum.diode.modelType.pwl', 'Vf', '0.6', 'Ron', '0.3', 'Goff', '1e-8', ...
            'ZenerEnable', 'true', 'BV', '5', 'Rz', '1'};
    case 'E2'
        parameters = {'ModelType', 'ee.enum.diode.modelType.exponential', 'ZenerEnable', 'true', 'BV', '8', ...
            'T_param', 'ee.enum.diode.temperatureParam.egap', 'Tdevice', '323.15', 'dBVdT', '0.01', ...
            'N_series', '2', 'N_parallel', '3'};
    case 'E3'
        library = spice('SPICE Diode');
        parameters = {'RS', '1', 'IKF', '0.1', 'ISR', '1e-12', 'C_param', '2', 'CJO', '1e-7', 'TT', '1e-6', ...
            'RevBrk', '2', 'BV', '6', 'IBV', '1e-6', 'TOFFSET', '25'};
    case 'E4'
        library = spice('SPICE Diode');
        parameters = {'AREA', '2', 'SCALE', '3', 'N', '1.5', 'RS', '0.5'};
end
blocks = {ac_source('Supply', 's', 'ground', source{1}, source{2}, '0'); resistor('Series', 's', 'x', source{3})
    {'Device', library, parameters, {'L1', 'x', 'R1', 'ground'}}; voltage_sensor('Voltage', 'x', 'y1')};
end

function blocks = mos_capacitor_blocks(name)
start = zero_start({'vgb'});
if strcmp(name, 'M1')
    library = 'NMOS Capacitor';
    parameters = start;
else
    library = 'PMOS Capacitor';
    parameters = [start, {'Vth', '-1.1471', 'phib', '0.9338', 'highFrequencyModel', 'true', ...
        'prmEquCoeff', 'ee.enum.temperatureParameterization.simulation', 'Tsim_unit', 'K', 'Tsim', '320'}];
end
blocks = {ac_source('Supply', 's', 'ground', '3', '1000', '0'); resistor('Series', 's', 'x', '100')
    {'Device', semiconductor(library), parameters, {'L1', 'x', 'R1', 'ground'}}; voltage_sensor('Voltage', 'x', 'y1')};
end

function blocks = spice_bjt_blocks(name)
static = {'IS', '1e-14', 'BF', '100', 'VAF', '50', 'IKF', '0.05', 'ISE', '1e-13', 'BR', '2', 'VAR', '20', 'IKR', '0.02', ...
    'ISC', '1e-13', 'RB', '10', 'RBM', '2', 'IRB', '1e-3', 'RE', '1', 'RC', '10'};
sign = '';
library = 'SPICE NPN';
if name(1) == 'P'
    sign = '-';
    library = 'SPICE PNP';
end
switch name
    case {'N1', 'P1'}
        parameters = static;
    case 'N2'
        parameters = {'AREA', '2', 'TOFFSET', '49.85', 'XTB', '1.5', 'NF', '1.1', 'VAF', '80', 'IKF', '0.1', ...
            'RB', '20', 'RE', '0.5', 'RC', '5'};
    case 'N3'
        parameters = {'C_param', '2', 'CJE', '1e-6', 'CJC', '5e-7', 'XCJC', '0.7', 'TF', '1e-5', 'XTF', '1', 'ITF', '0.01', ...
            'VTF', '5', 'TR', '1e-4', 'CJS', '2e-6', 'VAF', '50', 'RB', '50', 'RE', '1', 'RC', '10'};
    case 'P2'
        parameters = {'C_param', '2', 'CJE', '1e-6', 'CJC', '5e-7', 'TF', '1e-5', 'TR', '1e-4', 'RB', '50', 'RE', '1', ...
            'RC', '10'};
end
if any(strcmp(name, {'N3', 'P2'}))
    % 기준 모델은 접합 전압 0에서 시작한다.
    parameters = [parameters, {'IC_given', '2', 'ICVBE', '0', 'ICVCE', '0'}];
end
blocks = {ac_source('Input', 'in', 'ground', '1', '1000', '0'); dc_source('Bias', 'biased', 'in', [sign '0.7'])
    dc_source('Supply', 'vcc', 'ground', [sign '5'])
    current_sensor('CollectorCurrent', 'vcc', 'x', 'y1'); resistor('Load', 'x', 'c', '1e3')
    current_sensor('BaseCurrent', 'biased', 'y_node', 'y2'); resistor('Source', 'y_node', 'b', '1e4')
    {'Device', spice(library), parameters, {'L1', 'b', 'R1', 'c', 'R2', 'ground', 'R3', 'ground'}}};
end

function blocks = spice_jfet_blocks(name)
static = {'BETA', '1e-3', 'VTO', '-2', 'LAMBDA', '0.02', 'IS', '1e-14', 'RD', '10', 'RS', '1'};
charge = {'C_param', '2', 'CGS', '1e-6', 'CGD', '5e-7', 'VJ', '0.8', 'M', '0.4', 'FC', '0.5', ...
    'IC_given', '2', 'ICVDS', '0', 'ICVGS', '0'};
bias = '0';
supply = '10';
library = 'SPICE NJFET';
if name(1) == 'P'
    supply = '-10';
    library = 'SPICE PJFET';
end
switch name
    case {'J1', 'P1'}
        parameters = static;
        bias = struct('J1', '-1', 'P1', '1').(name);
    case 'J2'
        parameters = {'AREA', '2', 'TOFFSET', '49.85', 'XTI', '3', 'N', '1.2', 'BETA', '5e-4', 'VTO', '-2', ...
            'LAMBDA', '0.01', 'IS', '1e-14', 'RD', '5', 'RS', '2'};
    case {'J3', 'P2'}
        parameters = [static, charge];
end
blocks = {ac_source('Input', 'in', 'ground', '1', '1000', '0'); dc_source('Bias', 'biased', 'in', bias)
    dc_source('Supply', 'vdd', 'ground', supply)
    current_sensor('DrainCurrent', 'vdd', 'x', 'y1'); resistor('Load', 'x', 'd', '3e3')
    current_sensor('GateCurrent', 'biased', 'y_node', 'y2'); resistor('Source', 'y_node', 'g', '1e4')
    {'Device', spice(library), parameters, {'L1', 'g', 'R1', 'd', 'R2', 'ground'}}};
end

function blocks = spice_mos_blocks(name)
level1 = {'LEVEL', '1', 'LENGTH', '1e-5', 'WIDTH', '1e-4', 'KP', '1e-4', 'VTO', '1', 'GAMMA', '0.5', 'PHI', '0.6', ...
    'LAMBDA', '0.02', 'RD', '10', 'RS', '5'};
level3 = {'LEVEL', '3', 'LENGTH', '5e-6', 'WIDTH', '5e-5', 'LD', '5e-7', 'KP', '1e-4', 'VTO', '1', 'GAMMA', '0.5', ...
    'PHI', '0.6', 'NSUB', '1e15', 'XJ', '3e-7', 'THETA', '0.05', 'ETA', '1', 'VMAX', '1e5', 'NFS', '1e11', ...
    'DELTA', '0.5', 'KAPPA', '0.2', 'RD', '10', 'RS', '5'};
charge = {'Cov_param', 'ee.enum.includeCapacitance.yes', 'CGSO', '1e-3', 'CGDO', '5e-4', 'CGBO', '1e-2', ...
    'C_param', 'ee.enum.includeCapacitance.yes', 'CBD', '1e-7', 'CBS', '1e-7', 'CJSW', '1e-3', 'PD', '1e-4', 'PS', '1e-4', ...
    'MJ', '0.5', 'MJSW', '0.33', 'PB', '0.8', 'IC_given', 'ee.enum.initialCondition.yes'};
switch name
    case {'M1', 'P1'}
        parameters = level1;
    case 'M2'
        parameters = level3;
    case 'M3'
        parameters = [level1, charge, {'ICVGS', '0', 'ICVDS', '0', 'ICVBS', '0'}];
    case 'M4'
        parameters = [level3, charge, {'ICVGS', '1.5', 'ICVDS', '3', 'ICVBS', '-1'}];
    case 'P2'
        parameters = [level3, charge, {'ICVGS', '0', 'ICVDS', '0', 'ICVBS', '0'}];
end
bias = '1.5';
if any(strcmp(name, {'M1', 'M3', 'P1'}))
    bias = '2';
end
sign = '';
opposite = '-';
library = 'SPICE NMOS';
if name(1) == 'P'
    sign = '-';
    opposite = '';
    library = 'SPICE PMOS';
    % 부호 약속: 블록의 PMOS는 SPICE처럼 증가형 VTO가 음수다. fixture (Nuri)는 극성을 뒤집은 값 +1로 적는다.
    parameters{find(strcmp(parameters, 'VTO')) + 1} = '-1';
end
blocks = {ac_source('Input', 'in', 'ground', [sign '1'], '1000', '0'); dc_source('Bias', 'biased', 'in', [sign bias])
    dc_source('Supply', 'vdd', 'ground', [sign '5']); dc_source('BulkSupply', 'vbb', 'ground', [opposite '1'])
    current_sensor('DrainCurrent', 'vdd', 'x', 'y1'); resistor('Load', 'x', 'd', '2e3')
    current_sensor('GateCurrent', 'biased', 'y_node', 'y2'); resistor('Source', 'y_node', 'g', '1e4')
    current_sensor('BulkCurrent', 'vbb', 'b', 'y3')
    {'Device', spice(library), parameters, {'L1', 'g', 'R1', 'd', 'R2', 'b', 'R3', 'ground'}}};
end

function blocks = optoelectronic_blocks(name)
sensors = ['ee_lib/Sensors &' newline 'Transducers/'];
sine = 'fl_lib/Physical Signals/Sources/PS Sine Wave';
switch name
    case 'O1'
        % fixture에는 접합 용량이 없으므로 CJ를 0으로 둔다 (블록 기본값은 20 pF).
        blocks = {ac_source('Supply', 's', 'ground', '3', '50', '0'); resistor('Series', 's', 'x', '100')
            {'Device', [sensors 'Light-Emitting Diode'], {'CJ', '0'}, {'L1', 'y1', 'L2', 'x', 'R1', 'ground'}}
            voltage_sensor('Voltage', 'x', 'y2')};
    case 'O2'
        blocks = {{'Flux', sine, sine_parameters('5', '5', '10', '0'), {'R1', 'flux'}}; dc_source('Bias', 'k', 'ground', '5')
            {'Reverse', [sensors 'Photodiode'], {'CJ', '0'}, {'L1', 'flux', 'L2', 'a1', 'R1', 'k'}}
            resistor('ReverseLoad', 'a1', 'ground', '1e4')
            {'Photovoltaic', [sensors 'Photodiode'], {'CJ', '0'}, {'L1', 'flux', 'L2', 'a2', 'R1', 'ground'}}
            resistor('PhotovoltaicLoad', 'a2', 'ground', '1e6')
            voltage_sensor('ReverseVoltage', 'a1', 'y1'); voltage_sensor('PhotovoltaicVoltage', 'a2', 'y2')};
    case 'O3'
        % 대기압 저장조 위에 압력원을 두어 절대 압력 6e5 + 5e5 sin(2π t) Pa를 만든다.
        % operation_mode: 1 절대압, 2 계기압, 3 밀폐 계기압.
        liquid = 'fl_lib/Isothermal Liquid/';
        port = {'port_type', 'simscape.enum.fluiddomain.IsothermalLiquid'};
        blocks = {{'Pressure', sine, sine_parameters('5e5', '6e5 - 101325', '1', '0'), {'R1', 'pressure'}}
            {'Reservoir', [liquid 'Elements/Reservoir (IL)'], {}, {'L1', 'atmosphere'}}
            {'PressureSource', [liquid 'Sources/Pressure Source (IL)'], {}, {'L1', 'atmosphere', 'L2', 'pressure', 'R1', 'p'}}
            {'Gauge', [sensors 'Pressure Transducer'], [port, {'p_max', '8e5', 'operation_mode', '2', 'r_out', '200'}], ...
                {'L1', 'p', 'R1', 'v1', 'R2', 'ground'}}
            resistor('GaugeLoad', 'v1', 'ground', '1e4')
            {'Sealed', [sensors 'Pressure Transducer'], [port, {'p_max', '1e6', 'operation_mode', '3', 'p_ref', '2e5', ...
                'r_out', '0', 'model_dynamics', '1', 'w_unit', 'Hz', 'w', '2', 'pressure_specify', 'on', ...
                'pressure_priority', 'High', 'pressure', '4e5'}], {'L1', 'p', 'R1', 'v2', 'R2', 'ground'}}
            resistor('SealedLoad', 'v2', 'ground', '1e4')
            voltage_sensor('GaugeVoltage', 'v1', 'y1'); voltage_sensor('SealedVoltage', 'v2', 'y2')};
end
end

% ---------------------------------------------------------------------------------------------------------------
% 공통 부품.

function path = semiconductor(block)
path = ['ee_lib/Semiconductors &' newline 'Converters/' block];
end

function path = spice(block)
path = ['ee_lib/Additional' newline 'Components/SPICE Semiconductors/' block];
end

function block = ac_source(name, positive, negative, amplitude_V, frequency_Hz, shift_deg)
block = {name, 'fl_lib/Electrical/Electrical Sources/AC Voltage Source', {'amp', amplitude_V, 'shift_unit', 'deg', ...
    'shift', shift_deg, 'frequency', frequency_Hz}, {'L1', positive, 'R1', negative}};
end

function block = dc_source(name, positive, negative, voltage_V)
block = {name, 'fl_lib/Electrical/Electrical Sources/DC Voltage Source', {'v0', voltage_V}, {'L1', positive, 'R1', negative}};
end

function block = resistor(name, from, to, resistance_Ohm)
block = {name, 'fl_lib/Electrical/Electrical Elements/Resistor', {'R', resistance_Ohm}, {'L1', from, 'R1', to}};
end

function block = current_sensor(name, from, to, output)
block = {name, 'fl_lib/Electrical/Electrical Sensors/Current Sensor', {}, {'L1', from, 'R2', to, 'R1', output}};
end

function block = voltage_sensor(name, node, output)
block = {name, 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor', {}, {'L1', node, 'R2', 'ground', 'R1', output}};
end

% 변수들의 처음 목표값을 0, 우선순위를 High로 둔다.
function parameters = zero_start(variables)
parameters = {};
for k = 1:numel(variables)
    parameters = [parameters, {[variables{k} '_specify'], 'on', [variables{k} '_priority'], 'High', variables{k}, '0'}]; %#ok<AGROW>
end
end

function parameters = sine_parameters(amplitude, bias, frequency_Hz, phase_rad)
parameters = {'amplitude', amplitude, 'bias', bias, 'frequency_SI', frequency_Hz, 'frequency_SI_unit', 'Hz', ...
    'phase', phase_rad, 'phase_unit', 'rad'};
end

function connect_blocks(model, blocks)
add_block('nesl_utility/Solver Configuration', [model '/Solver'], 'UseLocalSolver', 'off');
nodes = containers.Map();
output_count = 0;
for b = 1:numel(blocks)
    spec = blocks{b};
    path = [model '/' spec{1}];
    add_block(spec{2}, path, 'Position', [100 + 160 * b, 100, 180 + 160 * b, 260]);
    for p = 1:2:numel(spec{3})
        set_param(path, spec{3}{p}, spec{3}{p + 1});
    end
    handles = get_param(path, 'PortHandles');
    ports = spec{4};
    for p = 1:2:numel(ports)
        index = str2double(ports{p}(2:end));
        if ports{p}(1) == 'L'
            handle = handles.LConn(index);
        else
            handle = handles.RConn(index);
        end
        node = ports{p + 1};
        if ~isempty(regexp(node, '^y\d+$', 'once'))
            add_output(model, handle, node);
            output_count = output_count + 1;
        elseif isKey(nodes, node)
            add_line(model, nodes(node), handle, 'autorouting', 'on');
        else
            nodes(node) = handle;
        end
    end
end
% 출력 번호는 모든 출력을 만든 뒤에 정한다.
for k = 1:output_count
    set_param(sprintf('%s/y%d', model, k), 'Port', num2str(k));
end
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/Ground']);
ground = get_param([model '/Ground'], 'PortHandles');
add_line(model, ground.LConn(1), nodes('ground'), 'autorouting', 'on');
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes('ground'), 'autorouting', 'on');
end

function add_output(model, handle, name)
converter = [model '/' name '_ps'];
outport = [model '/' name];
add_block('nesl_utility/PS-Simulink Converter', converter);
add_block('simulink/Sinks/Out1', outport);
converter_ports = get_param(converter, 'PortHandles');
outport_ports = get_param(outport, 'PortHandles');
add_line(model, handle, converter_ports.LConn(1), 'autorouting', 'on');
add_line(model, converter_ports.Outport(1), outport_ports.Inport(1), 'autorouting', 'on');
end
