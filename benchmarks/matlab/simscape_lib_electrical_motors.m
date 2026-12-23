function result = simscape_lib_electrical_motors(output_folder, selected, tolerance_factor)
% 작업 170 (정확도 감사 1차): 전동기 시험 모델을 Simscape Electrical (ee_lib, R2026a)로 풀어 CSV로 쓴다.
%   동기기 M1~M4, B1~B3        -> simscape_lib_electrical_synchronous_machines_M1.csv ...
%   유도기 I1~I4               -> simscape_lib_electrical_induction_machines_I1.csv ...
%   브러시 전동기 D1~D7        -> simscape_lib_electrical_brushed_motors_D1.csv ...
%   스테핑 전동기 S1~S3        -> simscape_lib_electrical_stepper_motors_S1.csv ...
%   스위치드 릴럭턴스 R1~R3    -> simscape_lib_electrical_switched_reluctance_S1.csv ... (fixture 이름은 S1~S3)
% 사용: simscape_lib_electrical_motors()                      -> 모든 사례를 benchmarks/data/에 쓴다
%       simscape_lib_electrical_motors(folder, names)         -> 고른 사례만 그 폴더에 쓴다 (예: {'M1', 'R2'})
%       simscape_lib_electrical_motors(folder, names, 0.1)    -> 허용 오차를 10배 줄여 쓴다 (기록 자체의 오차 확인용)
%       model = simscape_lib_electrical_motors([], name)      -> 출력 인수가 있으면 모델만 만들고 이름을 돌려준다
% 회로, 매개변수, 처음 값, 출력 순서, 시각은 benchmarks/lib_electrical/*_fixtures.jl과 같다.
% 열: [t, 출력...]. 동기기·유도기 [i_a, i_b, ω], 브러시 [i, ω] (D7은 ω만), 스테핑 [i_A, i_B, ω], SRM [i_a, i_b, ω, θ].
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, 가변 걸음. Simscape 지역 풀이기는 쓰지 않는다.
%
% 포트 (R2026a 아이콘으로 확인, L = LConn, R = RConn). 3상 전기 연결은 모두 펼친 포트 (expanded)다.
%   PMSM, BLDC, Synchronous Reluctance: L = [a, b, c, n], R = [R, C]. 델타나 영상 제외면 n이 없다.
%   Induction Machine Squirrel Cage: L = [R, C], R = [pu, a1, b1, c1, a2, b2, c2].
%   Induction Machine Wound Rotor: L = [a1r, b1r, c1r, a2r, b2r, c2r, R, C], R = [pu, a1, b1, c1, a2, b2, c2].
%   DC Motor, Shunt Motor, Universal Motor: L = [+, R], R = [−, C]. 권선 계자 DC Motor: L = [F+, +, R], R = [F−, −, C].
%   Compound Motor: L = [+], R = [R, C, −]. Machine Inertia: L = [R].
%   Stepper Motor: L = [A+, A−, B+, B−], R = [R, C]. Unipolar: L = [A+, A0, A−, B+, B0, B−], R = [R, C].
%   Switched Reluctance: L = [a1, b1, ..., a2, b2, ...], R = [R, C].

names = {'M1', 'M2', 'M3', 'M4', 'B1', 'B2', 'B3', 'I1', 'I2', 'I3', 'I4', ...
    'D1', 'D2', 'D3', 'D4', 'D5', 'D6', 'D7', 'S1', 'S2', 'S3', 'R1', 'R2', 'R3'};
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
for k = 1:numel(names)
    model = build_case(names{k}, tolerance_factor);
    cleanup = onCleanup(@() close_system(model, 0));
    timer = tic;
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, csv_name(names{k})), 'w');
    fprintf(file_id, 't_s%s\n', sprintf(',y%d', 1:size(out.yout, 2)));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    fprintf('%s: %d점, %.1f s. t = 0 행:%s\n', names{k}, size(data, 1), toc(timer), sprintf(' %.6g', data(1, 2:end)));
    clear cleanup
end
end

function file = csv_name(name)
groups = struct('M', 'synchronous_machines', 'B', 'synchronous_machines', 'I', 'induction_machines', ...
    'D', 'brushed_motors', 'S', 'stepper_motors', 'R', 'switched_reluctance');
group = groups.(name(1));
if name(1) == 'R'
    % fixture 이름은 S1~S3이지만 스테핑 전동기와 겹치므로 스크립트 안에서 R1~R3으로 부른다.
    name(1) = 'S';
end
file = ['simscape_lib_electrical_' group '_' name '.csv'];
end

function model = build_case(name, tolerance_factor)
model = ['lib_electrical_motors_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
load_system('fl_lib');
load_system('ee_lib');
load_system('nesl_utility');
new_system(model);
switch name(1)
    case {'M', 'B'}
        blocks = synchronous_blocks(name);
        stop_s = 0.2;
        steps = 400;
        maximum_step_s = 2e-5;
    case 'I'
        blocks = induction_blocks(name);
        stop_s = 0.5;
        steps = 500;
        maximum_step_s = 5e-5;
    case 'D'
        blocks = brushed_blocks(name);
        stop_times_s = [0.5, 1, 2, 1, 2, 2, 5];
        step_counts = [500, 500, 400, 1000, 400, 400, 500];
        index = str2double(name(2));
        stop_s = stop_times_s(index);
        steps = step_counts(index);
        maximum_step_s = 1e-4;
    case 'S'
        blocks = stepper_blocks(name);
        stop_s = 0.5;
        steps = 500;
        maximum_step_s = 2e-5;
    case 'R'
        blocks = switched_reluctance_blocks(name);
        stop_s = 0.4;
        steps = 800;
        maximum_step_s = 2e-5;
end
connect_blocks(model, blocks);
set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', ...
    'RelTol', num2str(1e-10 * tolerance_factor, 17), 'AbsTol', num2str(1e-12 * tolerance_factor, 17), ...
    'MaxStep', num2str(maximum_step_s, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', sprintf('linspace(0, %.17g, %d)', stop_s, steps + 1), 'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

% ---------------------------------------------------------------------------------------------------------------
% 블록 표: {이름, 라이브러리 경로, 매개변수 {이름, 값, ...}, 포트 {포트, 절점, ...}}
% 절점 'y2'는 출력 2번, 'ground'는 전기 접지, 'mground'는 회전 기준점이다.

function blocks = synchronous_blocks(name)
library = 'ee_lib/Electromechanical/';
winding = 'ee.enum.electromech.statorconfiguration.';
common = {'port_option', 'ee.enum.threePhasePort.expanded', 'nPolePairs', '2', 'J', '0.01', 'lam', '1e-3', ...
    'axes_param', 'ee.enum.rotorangle.daxis', 'zero_sequence', 'ee.enum.park.zerosequence.include', ...
    'stator_param', 'ee.enum.statorparam.LdLqL0', 'L0', '1e-3', 'Rs', '0.5', ...
    'i_d_specify', 'on', 'i_d_priority', 'High', 'i_d', '0', 'i_q_specify', 'on', 'i_q_priority', 'High', 'i_q', '0', ...
    'angular_velocity_specify', 'on', 'angular_velocity_priority', 'High', 'angular_velocity_unit', 'rad/s', ...
    'angular_velocity', '2*pi*50/2', ...
    'angular_position_specify', 'on', 'angular_position_priority', 'High', 'angular_position_unit', 'rad', ...
    'angular_position', '0.3'};
ports = {'L1', 'a', 'L2', 'b', 'L3', 'c', 'R1', 'r', 'R2', 'mground'};
switch name
    case 'M1'
        block = 'Permanent Magnet/PMSM';
        special = {'Ld', '2e-3', 'Lq', '3e-3', 'pm_flux_linkage', '0.1'};
        ports = [ports, {'L4', 'ground'}];
    case 'M2'
        block = 'Permanent Magnet/PMSM';
        special = {'Ld', '2e-3', 'Lq', '3e-3', 'pmflux_param', 'ee.enum.pmflux.torqueconstant', ...
            'torque_constant', '0.2', 'axes_param', 'ee.enum.rotorangle.qaxis', ...
            'zero_sequence', 'ee.enum.park.zerosequence.exclude'};
    case 'M3'
        block = 'Permanent Magnet/PMSM';
        special = {'winding_type', [winding 'delta'], 'stator_param', 'ee.enum.statorparam.LsLmMs', ...
            'Ls', '2.5e-3', 'Lm', '-0.3e-3', 'Ms', '0.5e-3', 'pm_flux_linkage', '0.08'};
    case 'M4'
        block = ['Reluctance & Stepper/Synchronous' newline 'Reluctance Machine'];
        special = {'Ld', '0.0031', 'Lq', '0.004', 'L0', '5e-4', 'Rs', '0.7', 'angular_position', '0.5'};
        ports = [ports, {'L4', 'ground'}];
    case 'B1'
        block = 'Permanent Magnet/BLDC';
        special = {'Ld', '2e-3', 'Lq', '2e-3', 'rotor_param', 'ee.enum.pmsm.backemf.trapezoidflux', ...
            'pm_flux_linkage', '0.1', 'theta_constant', 'pi/6'};
        ports = [ports, {'L4', 'ground'}];
    case 'B2'
        block = 'Permanent Magnet/BLDC';
        special = {'Ld', '2e-3', 'Lq', '3e-3', 'rotor_param', 'ee.enum.pmsm.backemf.tabulatedflux', ...
            'DphiDtheta_tab', '[0, -0.2, -0.25, 0.1, 0.3, 0]', 'rotor_angle_tab', '[0, 30, 60, 100, 150, 180]', ...
            'axes_param', 'ee.enum.rotorangle.qaxis', 'winding_type', [winding 'delta']};
    case 'B3'
        block = 'Permanent Magnet/BLDC';
        special = {'Ld', '2e-3', 'Lq', '2e-3', 'rotor_param', 'ee.enum.pmsm.backemf.trapezoidbackemf', ...
            'emf_max', '20', 'w_meas_unit', 'rad/s', 'w_meas', '100', 'theta_constant', 'pi/4', ...
            'zero_sequence', 'ee.enum.park.zerosequence.exclude'};
end
blocks = [three_phase_supply_blocks('100', '50', '1'); {
    {'Machine', [library block], [common, special], ports}
    }; load_blocks('1e-3', 'y3')];
end

function blocks = induction_blocks(name)
library = 'ee_lib/Electromechanical/Asynchronous/Induction Machine';
E = 'fl_lib/Electrical/Electrical Elements/';
parameters = {'port_option', 'ee.enum.threePhasePort.expanded', 'nPolePairs', '1', 'Rs', '0.25', 'Xls', '0.4', ...
    'Rrd', '0.14', 'Xlrd', '0.41', 'Xm', '17', 'X0', '0.4', 'FRated', '60'};
block = 'Squirrel Cage';
fluxes = {'psids', 'psiqs', 'psi0s', 'psidr', 'psiqr'};
line_V = '220';
line_Ohm = '0.1';
stator = {'R2', 'a', 'R3', 'b', 'R4', 'c', 'R5', 'b', 'R6', 'c', 'R7', 'a'};
rotor = {'L1', 'r', 'L2', 'mground'};
external = {};
switch name
    case 'I2'
        parameters = [parameters, {'squirrel_cage', 'ee.enum.squirrelcage.Double', 'nPolePairs', '2', ...
            'Rrd1', '0.28', 'Xlrd1', '0.82', 'Rrd2', '0.28', 'Xlrd2', '0.82'}];
        fluxes = {'psids', 'psiqs', 'psi0s', 'psidr1', 'psiqr1', 'psidr2', 'psiqr2'};
    case 'I3'
        parameters = [parameters, {'zero_sequence', 'ee.enum.park.zerosequence.exclude'}];
        fluxes = {'psids', 'psiqs', 'psidr', 'psiqr'};
    case 'I4'
        block = 'Wound Rotor';
        fluxes = [fluxes, {'psi0r'}];
        parameters = [parameters, {'angular_position_specify', 'on', 'angular_position_priority', 'High', ...
            'angular_position', '0'}];
        rotor = {'L1', 'ra', 'L2', 'rb', 'L3', 'rc', 'L4', 'ground', 'L5', 'ground', 'L6', 'ground', 'L7', 'r', ...
            'L8', 'mground'};
        for phase = 'abc'
            external = [external; {{['External_' phase], [E 'Resistor'], {'R', '1'}, ...
                {'L1', ['r' phase], 'R1', 'ground'}}}]; %#ok<AGROW>
        end
end
if strcmp(name, 'I2') || strcmp(name, 'I3')
    line_V = '380';
    line_Ohm = '0.5';
    stator = {'R2', 'a', 'R3', 'b', 'R4', 'c', 'R5', 'ground', 'R6', 'ground', 'R7', 'ground'};
end
blocks = [three_phase_supply_blocks(line_V, '60', line_Ohm); {
    {'Machine', [library newline block], [parameters, zero_start(fluxes)], [stator, rotor]}
    inertia_block('0.05')
    }; external; load_blocks('0.01', 'y3')];
end

function blocks = brushed_blocks(name)
library = 'ee_lib/Electromechanical/Brushed Motors/';
S = 'fl_lib/Electrical/Electrical Sources/';
if strcmp(name, 'D7')
    blocks = {
        {'Torque', 'fl_lib/Physical Signals/Sources/PS Sine Wave', sine_parameters('1e6', '0', '1', '0'), {'R1', 'torque'}}
        {'TorqueSource', 'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', {}, ...
            {'L1', 'r', 'R1', 'torque', 'R2', 'mground'}}
        {'Machine', ['ee_lib/Electromechanical/Mechanical/Machine' newline 'Inertia'], {}, {'L1', 'r'}}
        speed_block('y1')
        };
    return
end
ports = {'L1', 'm', 'L2', 'r', 'R1', 'ground', 'R2', 'mground'};
extra = {};
source = {{'Supply', [S 'DC Voltage Source'], {'v0', '100'}, {'L1', 'p', 'R1', 'ground'}}};
switch name
    case 'D1'
        source = controlled_source_blocks('Supply', 'p', sine_parameters('6', '6', '5', '-pi/2'));
        block = 'DC Motor';
        parameters = {'Ra', '2', 'La', '1e-3', 'Kv_unit', 'V/(rad/s)', 'Kv', '0.05', 'J_unit', 'kg*m^2', 'J', '1e-5', ...
            'lam', '1e-5'};
        load_damping = '1e-4';
    case 'D2'
        source = controlled_source_blocks('Supply', 'p', sine_parameters('6', '6', '2', '-pi/2'));
        block = 'DC Motor';
        parameters = {'field_option', 'ee.enum.field_option.wound', 'Rf', '100', 'Lf', '1', 'Laf', '0.15', 'If0', '0', ...
            'Ra', '3.9', 'La', '1e-3', 'J_unit', 'kg*m^2', 'J', '1e-5', 'lam', '0'};
        ports = {'L1', 'f', 'L2', 'm', 'L3', 'r', 'R1', 'ground', 'R2', 'ground', 'R3', 'mground'};
        extra = {{'Field', [S 'DC Voltage Source'], {'v0', '100'}, {'L1', 'f', 'R1', 'ground'}}};
        load_damping = '1e-4';
    case 'D3'
        source{1}{3} = {'v0', '220'};
        block = 'Shunt Motor';
        parameters = zero_start({'i_a', 'i_f'});
        extra = {inertia_block('1e-3')};
        load_damping = '1e-4';
    case 'D4'
        source = controlled_source_blocks('Supply', 'p', sine_parameters('240*sqrt(2)', '0', '50', '0'));
        block = 'Universal Motor';
        % fixture는 최대 토크 매개변수화다. 선택지 번호: 1 등가 회로, 2 최대 토크, 3 직류 정격 전력 (블록 기본값), 4 교류 정격값.
        parameters = {'parameterization', '2'};
        load_damping = '1e-5';
    case 'D5'
        block = 'Compound Motor';
        parameters = zero_start({'is', 'ip', 'w'});
        load_damping = '1e-3';
    case 'D6'
        block = 'Compound Motor';
        enum = 'ee.enum.electromech.compoundMotor.';
        parameters = [zero_start({'is', 'ip', 'w'}), {'circuit_topology', [enum 'elecTopology.shortShunt'], ...
            'shunt_winding_polarity', [enum 'windingPolarity.differential'], 'Lpa', '0.1'}];
        load_damping = '1e-3';
end
if strcmp(block, 'Compound Motor')
    ports = {'L1', 'm', 'R1', 'r', 'R2', 'mground', 'R3', 'ground'};
end
blocks = [source; {
    current_block('Current', 'p', 'm', 'y1')
    {'Machine', [library block], parameters, ports}
    }; extra; load_blocks(load_damping, 'y2')];
end

% v_A = 3 cos(2π f t), v_B = 3 sin(2π f t). 단극은 반대쪽 반 권선에 부호가 반대인 전압을 준다.
function blocks = stepper_blocks(name)
library = 'ee_lib/Electromechanical/Reluctance & Stepper/';
if strcmp(name, 'S3')
    sources = [
        controlled_source_blocks('SupplyAp', 'sap', sine_parameters('3', '0', '2', 'pi/2'))
        controlled_source_blocks('SupplyBp', 'sbp', sine_parameters('3', '0', '2', '0'))
        controlled_source_blocks('SupplyAm', 'am', sine_parameters('-3', '0', '2', 'pi/2'))
        controlled_source_blocks('SupplyBm', 'bm', sine_parameters('-3', '0', '2', '0'))
        ];
    machine = {
        current_block('CurrentAp', 'sap', 'ap', 'y1')
        current_block('CurrentBp', 'sbp', 'bp', 'y2')
        {'Machine', [library 'Unipolar Stepper' newline 'Motor'], {'Td', '0.02'}, {'L1', 'ap', 'L2', 'ground', ...
            'L3', 'am', 'L4', 'bp', 'L5', 'ground', 'L6', 'bm', 'R1', 'r', 'R2', 'mground'}}
        };
else
    parameters = {};
    frequency_Hz = '2';
    if strcmp(name, 'S2')
        parameters = {'Td', '0.05', 'Rm', '100', 'theta0_unit', 'rad', 'theta0', '0.01'};
        frequency_Hz = '5';
    end
    sources = [
        controlled_source_blocks('SupplyA', 'sa', sine_parameters('3', '0', frequency_Hz, 'pi/2'))
        controlled_source_blocks('SupplyB', 'sb', sine_parameters('3', '0', frequency_Hz, '0'))
        ];
    machine = {
        current_block('CurrentA', 'sa', 'a', 'y1')
        current_block('CurrentB', 'sb', 'b', 'y2')
        {'Machine', [library 'Stepper Motor'], parameters, {'L1', 'a', 'L2', 'ground', 'L3', 'b', 'L4', 'ground', ...
            'R1', 'r', 'R2', 'mground'}}
        };
end
blocks = [sources; machine; load_blocks('1e-3', 'y3')];
end

function blocks = switched_reluctance_blocks(name)
library = ['ee_lib/Electromechanical/Reluctance & Stepper/Switched Reluctance' newline 'Machine'];
E = 'fl_lib/Electrical/Electrical Elements/';
S = 'fl_lib/Electrical/Electrical Sources/';
common = {'Rs', '3', 'psi_sat', '0.43', 'Lmax', '0.0046', 'Lmin', '6.7e-4', 'J', '0.01'};
% 상마다 {종류, 값, 주파수 [Hz], 위상 [deg]}.
switch name
    case 'R1'
        special = {'port_option', 'ee.enum.threePhasePort.expanded', ...
            'stator_param', 'ee.enum.srm.statorparam3phase.parametric', 'nPoleRotor', '4', 'lam', '0.002'};
        angle_rad = '0.4';
        drives = {{'dc', '30'}, {'sine', '60', '15', '0'}, {'resistor', '5'}};
    case 'R2'
        library = [library newline '(Multi-Phase)'];
        special = {'type_option', 'ee.enum.srm.stator.fourphase', 'nPoleRotor', '8', 'lam', '0'};
        angle_rad = '0.1';
        drives = {{'sine', '80', '25', '0'}, {'sine', '80', '25', '-90'}, {'sine', '80', '25', '-180'}, ...
            {'sine', '80', '25', '-270'}};
    case 'R3'
        library = [library newline '(Multi-Phase)'];
        special = {'type_option', 'ee.enum.srm.stator.fivephase', 'nPoleRotor', '6', 'lam', '0'};
        angle_rad = '-0.2';
        drives = {{'sine', '70', '20', '0'}, {'resistor', '2'}, {'sine', '70', '20', '-288'}, {'resistor', '2'}, ...
            {'sine', '70', '20', '-576'}};
end
phases = 'abcde';
count = numel(drives);
ports = {'R1', 'r', 'R2', 'mground'};
currents = {};
blocks = {};
for k = 1:count
    phase = phases(k);
    drive = drives{k};
    currents = [currents, {['i_' phase]}]; %#ok<AGROW>
    positive = ['p' phase];
    negative = 'ground';
    if k <= 2
        % a, b 상 전류를 잰다. 저항 상은 기계의 2번 단자에서 접지로 가는 전류다.
        if strcmp(drive{1}, 'resistor')
            negative = ['g' phase];
            blocks = [blocks; {current_block(['Current_' phase], negative, 'ground', sprintf('y%d', k))}]; %#ok<AGROW>
        else
            positive = ['s' phase];
            blocks = [blocks; {current_block(['Current_' phase], positive, ['p' phase], sprintf('y%d', k))}]; %#ok<AGROW>
        end
    end
    if strcmp(drive{1}, 'dc')
        element = {['Source_' phase], [S 'DC Voltage Source'], {'v0', drive{2}}, {'L1', positive, 'R1', 'ground'}};
    elseif strcmp(drive{1}, 'sine')
        element = {['Source_' phase], [S 'AC Voltage Source'], {'amp', drive{2}, 'shift_unit', 'deg', ...
            'shift', drive{4}, 'frequency', drive{3}}, {'L1', positive, 'R1', 'ground'}};
    else
        element = {['Load_' phase], [E 'Resistor'], {'R', drive{2}}, {'L1', positive, 'R1', 'ground'}};
    end
    blocks = [blocks; {element}]; %#ok<AGROW>
    ports = [ports, {sprintf('L%d', k), ['p' phase], sprintf('L%d', count + k), negative}]; %#ok<AGROW>
end
start = [zero_start([currents, {'angular_velocity'}]), {'angular_position_diff_specify', 'on', ...
    'angular_position_diff_priority', 'High', 'angular_position_diff_unit', 'rad', 'angular_position_diff', angle_rad}];
speed = speed_block('y3');
speed{3} = {'offset', angle_rad};
speed{4} = [speed{4}, {'R3', 'y4'}];
blocks = [blocks; {
    {'Machine', library, [special, common, start], ports}
    damper_block('0.01')
    speed
    }];
end

% ---------------------------------------------------------------------------------------------------------------
% 공통 부품.

% 균형 3상 전압원 (중성점 접지), a상 직렬 저항, a·b상 전류 센서 (y1, y2). 기계 쪽 마디는 a, b, c다.
function blocks = three_phase_supply_blocks(line_rms_V, frequency_Hz, line_Ohm)
nodes = {'sa', 'sb', 'c'};
offsets = {'0', '-2*pi/3', '2*pi/3'};
blocks = {};
for k = 1:3
    parameters = {'amp', [line_rms_V '*sqrt(2/3)'], 'shift_unit', 'rad', 'shift', offsets{k}, 'frequency', frequency_Hz};
    blocks = [blocks; {{sprintf('Source_%d', k), 'fl_lib/Electrical/Electrical Sources/AC Voltage Source', parameters, ...
        {'L1', nodes{k}, 'R1', 'ground'}}}]; %#ok<AGROW>
end
blocks = [blocks; {
    current_block('CurrentA', 'sa', 'xa', 'y1')
    {'LineA', 'fl_lib/Electrical/Electrical Elements/Resistor', {'R', line_Ohm}, {'L1', 'xa', 'R1', 'a'}}
    current_block('CurrentB', 'sb', 'b', 'y2')
    }];
end

function blocks = controlled_source_blocks(name, node, parameters)
blocks = {
    {[name 'Signal'], 'fl_lib/Physical Signals/Sources/PS Sine Wave', parameters, {'R1', [name 'Signal']}}
    {name, 'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', {}, ...
        {'L1', node, 'R1', [name 'Signal'], 'R2', 'ground'}}
    };
end

function block = current_block(name, from, to, output)
block = {name, 'fl_lib/Electrical/Electrical Sensors/Current Sensor', {}, {'L1', from, 'R2', to, 'R1', output}};
end

function blocks = load_blocks(damping, output)
blocks = {damper_block(damping); speed_block(output)};
end

function block = damper_block(damping)
block = {'LoadDamper', 'fl_lib/Mechanical/Rotational Elements/Rotational Damper', {'D', damping}, ...
    {'L1', 'r', 'R1', 'mground'}};
end

function block = inertia_block(inertia)
block = {'LoadInertia', 'fl_lib/Mechanical/Rotational Elements/Inertia', [{'inertia', inertia}, zero_start({'w'})], ...
    {'L1', 'r'}};
end

function block = speed_block(output)
block = {'Speed', 'fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor', {}, ...
    {'L1', 'r', 'R1', 'mground', 'R2', output}};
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
        if node(1) == 'y'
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
if isKey(nodes, 'ground')
    add_reference(model, 'Ground', 'fl_lib/Electrical/Electrical Elements/Electrical Reference', nodes('ground'));
end
add_reference(model, 'MechanicalGround', ...
    'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', nodes('mground'));
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes('mground'), 'autorouting', 'on');
end

function add_reference(model, name, library, handle)
add_block(library, [model '/' name]);
ports = get_param([model '/' name], 'PortHandles');
add_line(model, ports.LConn(1), handle, 'autorouting', 'on');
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
