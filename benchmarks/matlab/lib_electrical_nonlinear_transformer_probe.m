function lib_electrical_nonlinear_transformer_probe(output_folder)
% Nonlinear Transformer와 Three-Winding Nonlinear Transformer를 Simscape에서 잰다.
% 1) 선형 모드의 단자 어드미턴스. CSV 열: case, frequency_Hz, row, column, real_S, imag_S.
%    단자 순서: 1+, 1-, 2+, 2-, (3+, 3-). Y(i,j) = 단자 i로 들어가는 전류 / 단자 j의 전압 (단자마다 접지 기준 전압원).
% 2) 무부하 시간 해석. 1차에 사인 전압 두 개의 합을 걸고 2차 (3차)는 개방한다.
%    CSV 열: case, t_s, v1_V, i1_A, v2_V, i_m_A, flux_Wb, B_T, H_A_m, M_A_m (B, H, M은 히스테리시스 모드만).
if nargin < 1, output_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data'); end
warning('off', 'all');
load_system('ee_lib'); load_system('fl_lib'); load_system('nesl_utility'); load_system('simulink');
library = 'ee_lib/Passive/Transformers/';
two = [library 'Nonlinear Transformer'];
three = [library 'Three-Winding Nonlinear Transformer'];

core = {'Nw','100','Nw2','250','R_m','700','parameterization_option','1','L','0.4'};
separate = {'R_1','0.7','L_1','3e-3','L1_g','2e-3','R_2','1.1','L_2','5e-3','L2_g','5e-3'};
frequencies = [60 600];
file = fopen(fullfile(output_folder, 'simscape_lib_electrical_nonlinear_transformer_admittance.csv'), 'w');
fprintf(file, 'case,frequency_Hz,row,column,real_S,imag_S\n');
cases = {
  'combined', two, [core {'winding_param_option','1','Req','0.9','Leq','4e-3','Leq_g','2e-3'}]
  'separate', two, [core separate {'winding_param_option','2'}]
  'three_winding', three, [core separate {'Nw3','40','R_3','0.3','L_3','4e-4','L3_g','3e-2'}]};
for k = 1:size(cases, 1)
  Y = admittance(cases{k,2}, cases{k,3}, frequencies);
  for f = 1:numel(frequencies)
    for row = 1:size(Y, 1)
      for column = 1:size(Y, 2)
        fprintf(file, '%s,%g,%d,%d,%.17g,%.17g\n', cases{k,1}, frequencies(f), row, column, real(Y(row,column,f)), imag(Y(row,column,f)));
      end
    end
  end
end
fclose(file);

winding = {'winding_param_option','2','R_1','0.5','L_1','2e-3'};
mode = @(number) {'parameterization_option', num2str(number)};
smooth = {'interpolation_option','2'};
% 이름, 블록, 매개변수, 60 Hz 진폭 [V], 420 Hz 진폭 [V]
cases = {
  'linear', two, [winding mode(1)], 14, 0
  'saturation_point', two, [winding mode(2)], 14, 0
  'flux_current', two, [winding mode(3)], 14, 0
  'bh', two, [winding mode(4)], 14, 0
  'flux_current_smooth', two, [winding mode(3) smooth], 14, 0
  'bh_smooth', two, [winding mode(4) smooth], 14, 0
  'initial_current', two, [winding mode(2) {'i_L0','0.3'}], 14, 0
  'initial_flux', two, [winding mode(2) {'x0_option','2','phi0','-1e-4'}], 14, 0
  'three_winding', three, [{'R_1','0.5','L_1','2e-3'} mode(2)], 14, 0
  'hysteresis', two, [winding mode(5)], 14, 0
  'hysteresis_minor', two, [winding mode(5)], 9, 40
  'hysteresis_other', two, [winding mode(5) {'alpha','2e-4','c','0.2','K','300','H1','600','B1','1.3','dBdH0','0.008'}], 14, 0};
file = fopen(fullfile(output_folder, 'simscape_lib_electrical_nonlinear_transformer_no_load.csv'), 'w');
fprintf(file, 'case,t_s,v1_V,i1_A,v2_V,i_m_A,flux_Wb,B_T,H_A_m,M_A_m\n');
for k = 1:size(cases, 1)
  log = no_load(cases{k,2}, cases{k,3}, cases{k,4}, cases{k,5});
  time = log.Lm.i.series.time;
  value = @(node) node.series.values;
  data = [time, value(log.p1.v), value(log.L1.i), value(log.p2.v), value(log.Lm.i), value(log.Lm.phi)];
  if any(strcmp(childIds(log.Lm), 'M'))
    data = [data, value(log.Lm.B), value(log.Lm.H), value(log.Lm.M)]; %#ok<AGROW>
  else
    data = [data, nan(numel(time), 3)]; %#ok<AGROW>
  end
  if nargin > 0, save(fullfile(output_folder, ['full_' cases{k,1} '.mat']), 'data', '-v7'); end
  samples = interp1(time, (1:numel(time))', (0:2e-4:0.05)', 'nearest');
  for row = data(samples, :)'
    fprintf(file, '%s', cases{k,1});
    fprintf(file, ',%.12g', row);
    fprintf(file, '\n');
  end
end
fclose(file);
end

function model = add_transformer(block, parameters)
model = 'nuri_transformer_probe';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
add_block(block, [model '/B'], parameters{:});
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/G']);
add_block('nesl_utility/Solver Configuration', [model '/S']);
add_line(model, get_param([model '/S'], 'PortHandles').RConn(1), get_param([model '/G'], 'PortHandles').LConn(1));
end

function log = no_load(block, parameters, amplitude, harmonic)
model = add_transformer(block, parameters);
ground = get_param([model '/G'], 'PortHandles').LConn(1);
ports = get_param([model '/B'], 'PortHandles');
source = 'fl_lib/Electrical/Electrical Sources/AC Voltage Source';
add_block(source, [model '/V1'], 'amp', num2str(amplitude), 'frequency', '60', 'frequency_unit', 'Hz');
add_block(source, [model '/V2'], 'amp', num2str(harmonic), 'frequency', '420', 'frequency_unit', 'Hz');
first = get_param([model '/V1'], 'PortHandles');
second = get_param([model '/V2'], 'PortHandles');
add_line(model, first.LConn(1), ports.LConn(1));
add_line(model, first.RConn(1), second.LConn(1));
add_line(model, second.RConn(1), ground);
add_line(model, ports.LConn(2), ground);
for k = 2:2:numel(ports.RConn), add_line(model, ports.RConn(k), ground); end
set_param(model, 'StopTime', '0.05', 'Solver', 'ode23t', 'RelTol', '1e-9', 'AbsTol', '1e-11', 'MaxStep', '1e-5', ...
          'SimscapeLogType', 'all', 'SimscapeLogName', 'nuri_log', 'SimscapeLogLimitData', 'off', 'ReturnWorkspaceOutputs', 'on');
result = sim(model, 'TimeOut', 90);
log = result.nuri_log.B;
close_system(model, 0);
end

function Y = admittance(block, parameters, frequencies)
filter_time = 1e-9; % 입력 필터의 시간 상수 [s]. 결과에서 다시 나눈다.
model = add_transformer(block, parameters);
ground = get_param([model '/G'], 'PortHandles').LConn(1);
handles = get_param([model '/B'], 'PortHandles');
terminals = [handles.LConn handles.RConn];
for k = 1:numel(terminals)
  name = @(text) sprintf('%s/%s%d', model, text, k);
  ports = @(text) get_param(name(text), 'PortHandles');
  add_block('simulink/Sources/In1', name('in'));
  add_block('nesl_utility/Simulink-PS Converter', name('to_ps'), 'FilteringAndDerivatives', 'filter', ...
            'SimscapeFilterOrder', '1', 'InputFilterTimeConstant', num2str(filter_time));
  add_block('fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', name('source'));
  add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', name('sensor'));
  add_block('nesl_utility/PS-Simulink Converter', name('from_ps'));
  add_block('simulink/Sinks/Out1', name('out'));
  add_line(model, ports('in').Outport(1), ports('to_ps').Inport(1));
  add_line(model, ports('to_ps').RConn(1), ports('source').RConn(1));
  add_line(model, ports('source').RConn(2), ground);
  add_line(model, ports('source').LConn(1), ports('sensor').LConn(1));
  add_line(model, ports('sensor').RConn(2), terminals(k));
  add_line(model, ports('sensor').RConn(1), ports('from_ps').LConn(1));
  add_line(model, ports('from_ps').Outport(1), ports('out').Inport(1));
end
[A, B, C, D] = linmod(model);
Y = zeros(numel(terminals), numel(terminals), numel(frequencies));
for f = 1:numel(frequencies)
  s = 2i*pi*frequencies(f);
  Y(:,:,f) = (C*((s*eye(size(A)) - A)\B) + D)*(1 + s*filter_time);
end
close_system(model, 0);
end
