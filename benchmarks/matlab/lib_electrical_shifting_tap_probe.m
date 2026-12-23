function lib_electrical_shifting_tap_probe(output_folder)
% Phase-Shifting Transformer와 Tap-Changing Transformer를 Simscape에서 잰다.
% 연결한 단자를 접지 기준 전압원으로 구동하고 linmod로 선형화한다. Y(i,j) = 단자 i로 들어가는 전류 / 단자 j의 전압.
% 어드미턴스 CSV 열: case, frequency_Hz, row, column, real_S, imag_S. 연결하지 않은 단자는 개방이다.
% 위상 이동 변압기의 단자 순서: 1차 a, b, c, 그다음 연결한 2차 포트마다 a, b, c.
% 24·48펄스는 모든 단자를 전압원에 바로 연결하면 Simscape의 선형화가 발산한다.
% 그래서 24펄스는 일부 포트만 저항을 거쳐, 48펄스는 인덕터를 거쳐 연결하고 그 임피던스를 결과에서 뺀다.
if nargin < 1, output_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data'); end
warning('off', 'all');
load_system('ee_lib'); load_system('fl_lib'); load_system('nesl_utility'); load_system('simulink');
frequencies = [60 600];
rating = {'SRated','10','SRated_unit','kV*A','VRated','400','VRated_unit','V','FRated','60', ...
          'pu_Rw1','0.02','pu_Rw2','0.03','pu_Xl1','0.05','pu_Xl2','0.07','pu_Rm','300','pu_Xm','200'};
pulses = @(name) [rating {'pulseNumber', ['ee.enum.transformer_pulse.' name]}];
none = {'none', 0}; resistor = {'Resistor', 1e-3}; inductor = {'Inductor', 1e-3/300};
% 이름, 매개변수, 포트 크기 (3 = 3상, 0 = 개방), 단자 직렬 소자
cases = {
  '12pulse', pulses('twelve'), [3 3 3], none
  '18pulse', pulses('eighteen'), [3 3 3 3], none
  '24pulse_secondary1', pulses('twentyfour'), [3 3 0 0 0], resistor
  '24pulse_secondary2', pulses('twentyfour'), [3 0 3 0 0], resistor
  '24pulse_secondary3', pulses('twentyfour'), [3 0 0 3 0], resistor
  '24pulse_secondary4', pulses('twentyfour'), [3 0 0 0 3], resistor
  '24pulse_secondary1_4', pulses('twentyfour'), [3 3 0 0 3], resistor
  '48pulse', pulses('fortyeight'), 3*ones(1, 9), inductor};
file = open_admittance_file(output_folder, 'simscape_lib_electrical_phase_shifting_transformer_admittance.csv');
for k = 1:size(cases, 1)
  model = add_transformer('ee_lib/Passive/Transformers/Phase-Shifting Transformer', cases{k,2});
  handles = get_param([model '/B'], 'PortHandles');
  terminals = split_ports(model, [handles.LConn handles.RConn], cases{k,3});
  write_admittance(file, cases{k,1}, measure(model, terminals, cases{k,4}, frequencies), frequencies);
  close_system(model, 0);
end
fclose(file);

tap = {'n0','2','Lp','3e-3','Ls','5e-4','Rm','900','Lm','0.8','Rp','0.7','Rs','0.11','Gp','1e-3','Gs','4e-3', ...
       'pmin','-5','pmax','5','delta','4','tapPosition_specify','on','tapPosition_priority','High'};
file = open_admittance_file(output_folder, 'simscape_lib_electrical_tap_changing_transformer_admittance.csv');
sides = {'primary', 'secondary'};
assignin('base', 'nuri_tap_control', [0 0; 1 0]);
for side = 1:2
  for position = [-5 0 3]
    [model, terminals] = tap_model([tap {'prm', num2str(side), 'tapPosition', num2str(position)}]);
    write_admittance(file, sprintf('%s_tap%+d', sides{side}, position), measure(model, terminals, none, frequencies), frequencies);
    close_system(model, 0);
  end
end
fclose(file);

% 탭 논리: 제어 입력의 계단 열과 탭 위치가 바뀐 시각을 쓴다. 한계는 ±5, 문턱은 0.5다.
up_down = [(0:0.5:16)', [repmat([0; 1], 7, 1); repmat([0; -1], 9, 1); 0]];
sequences = {
  'pulses', [0 0; 1 1; 1.5 0; 2 1; 2.5 0; 3 1; 5 0; 6 -1; 6.5 0; 7 -1; 9 0], 0
  'rearm', [0 0; 1 1; 2 0.6; 3 1; 4 0.4; 5 1; 6 -1; 7 1; 8 0], 0
  'threshold', [0 0; 1 0.5; 2 0; 3 0.500001; 4 0.5; 5 0.6; 6 0; 7 -0.5; 8 0; 9 -0.51], 0
  'limits', up_down, 0
  'start_high', [0 1; 1 1; 2 0; 3 1], 0
  'start_position', [0 0; 1 -1; 2 0; 3 -1; 4 0; 5 -1], -4};
file = fopen(fullfile(output_folder, 'simscape_lib_electrical_tap_changing_transformer_logic.csv'), 'w');
fprintf(file, 'case,event,time_s,value\n');
for k = 1:size(sequences, 1)
  control = sequences{k,2};
  assignin('base', 'nuri_tap_control', control);
  model = tap_model([tap {'tapPosition', num2str(sequences{k,3})}]);
  set_param(model, 'StopTime', '20', 'Solver', 'ode23t', 'MaxStep', '0.05', 'SimscapeLogType', 'all', ...
            'SimscapeLogName', 'nuri_log', 'ReturnWorkspaceOutputs', 'on');
  result = sim(model, 'TimeOut', 60);
  series = result.nuri_log.B.tapPosition.series;
  time = series.time; position = series.values;
  changes = [1; find(diff(position) ~= 0) + 1];
  fprintf(file, [sequences{k,1} ',control,%.12g,%.12g\n'], control');
  fprintf(file, [sequences{k,1} ',tap,%.12g,%.12g\n'], [time(changes) position(changes)]');
  close_system(model, 0);
end
fclose(file);
evalin('base', 'clear nuri_tap_control');
end

function file = open_admittance_file(folder, name)
file = fopen(fullfile(folder, name), 'w');
fprintf(file, 'case,frequency_Hz,row,column,real_S,imag_S\n');
end

function write_admittance(file, name, Y, frequencies)
for f = 1:numel(frequencies)
  for row = 1:size(Y, 1)
    for column = 1:size(Y, 2)
      fprintf(file, '%s,%g,%d,%d,%.17g,%.17g\n', name, frequencies(f), row, column, real(Y(row,column,f)), imag(Y(row,column,f)));
    end
  end
end
end

function model = add_transformer(block, parameters)
model = 'nuri_admittance_probe';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
add_block(block, [model '/B'], parameters{:});
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/G']);
add_block('nesl_utility/Solver Configuration', [model '/S']);
add_line(model, get_param([model '/S'], 'PortHandles').RConn(1), get_param([model '/G'], 'PortHandles').LConn(1));
end

function [model, terminals] = tap_model(parameters)
% 왼쪽 포트: 1+, 1-, 제어 입력. 오른쪽 포트: 2+, 2-. 단자 순서: 1+, 1-, 2+, 2-.
model = add_transformer('ee_lib/Passive/Transformers/Tap-Changing Transformer', parameters);
handles = get_param([model '/B'], 'PortHandles');
add_block('simulink/Sources/From Workspace', [model '/control'], 'VariableName', 'nuri_tap_control', ...
          'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
add_block('nesl_utility/Simulink-PS Converter', [model '/control_ps'], 'FilteringAndDerivatives', 'zero');
converter = get_param([model '/control_ps'], 'PortHandles');
add_line(model, get_param([model '/control'], 'PortHandles').Outport(1), converter.Inport(1));
add_line(model, converter.RConn(1), handles.LConn(3));
terminals = [handles.LConn(1:2) handles.RConn];
if nargout < 2 % 시간 해석: 단자를 모두 접지한다.
  ground = get_param([model '/G'], 'PortHandles').LConn(1);
  for terminal = terminals, add_line(model, terminal, ground); end
end
end

function terminals = split_ports(model, ports, sizes)
terminals = [];
for k = find(sizes)
  splitter = sprintf('%s/splitter%d', model, k);
  add_block(['ee_lib/Connectors &' newline 'References/Phase Splitter'], splitter);
  handles = get_param(splitter, 'PortHandles');
  add_line(model, handles.LConn(1), ports(k));
  terminals = [terminals handles.RConn]; %#ok<AGROW>
end
end

function Y = measure(model, terminals, series_element, frequencies)
filter_time = 1e-9; % 입력 필터의 시간 상수 [s]. 결과에서 다시 나눈다.
electrical = 'fl_lib/Electrical/';
ground = get_param([model '/G'], 'PortHandles').LConn(1);
for k = 1:numel(terminals)
  name = @(text) sprintf('%s/%s%d', model, text, k);
  ports = @(text) get_param(name(text), 'PortHandles');
  add_block('simulink/Sources/In1', name('in'));
  add_block('nesl_utility/Simulink-PS Converter', name('to_ps'), 'FilteringAndDerivatives', 'filter', ...
            'SimscapeFilterOrder', '1', 'InputFilterTimeConstant', num2str(filter_time));
  add_block([electrical 'Electrical Sources/Controlled Voltage Source'], name('source'));
  add_block([electrical 'Electrical Sensors/Current Sensor'], name('sensor'));
  add_block('nesl_utility/PS-Simulink Converter', name('from_ps'));
  add_block('simulink/Sinks/Out1', name('out'));
  add_line(model, ports('in').Outport(1), ports('to_ps').Inport(1));
  add_line(model, ports('to_ps').RConn(1), ports('source').RConn(1));
  add_line(model, ports('source').RConn(2), ground);
  add_line(model, ports('source').LConn(1), ports('sensor').LConn(1));
  add_line(model, ports('sensor').RConn(1), ports('from_ps').LConn(1));
  add_line(model, ports('from_ps').Outport(1), ports('out').Inport(1));
  value = num2str(series_element{2}, 17);
  switch series_element{1}
    case 'none'
      add_line(model, ports('sensor').RConn(2), terminals(k));
      continue
    case 'Resistor'
      add_block([electrical 'Electrical Elements/Resistor'], name('series'), 'R', value);
    case 'Inductor'
      add_block([electrical 'Electrical Elements/Inductor'], name('series'), 'l', value, 'r', '0');
  end
  add_line(model, ports('sensor').RConn(2), ports('series').LConn(1));
  add_line(model, ports('series').RConn(1), terminals(k));
end
[A, B, C, D] = linmod(model);
count = numel(terminals);
Y = zeros(count, count, numel(frequencies));
for f = 1:numel(frequencies)
  s = 2i*pi*frequencies(f);
  total = (C*((s*eye(size(A)) - A)\B) + D)*(1 + s*filter_time);
  switch series_element{1}
    case 'none', impedance = 0;
    case 'Resistor', impedance = series_element{2};
    case 'Inductor', impedance = s*series_element{2};
  end
  Y(:,:,f) = total/(eye(count) - impedance*total);
end
end
