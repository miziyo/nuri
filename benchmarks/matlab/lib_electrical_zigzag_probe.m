function lib_electrical_zigzag_probe(output_folder)
% Earthing Transformer와 Zigzag-Delta-Wye Transformer의 단자 어드미턴스 행렬을 Simscape에서 잰다.
% 모든 단자를 접지 기준 전압원으로 구동하고 linmod로 선형화한다. Y(i,j) = 단자 i로 들어가는 전류 / 단자 j의 전압.
% CSV 열: case, frequency_Hz, row, column, real_S, imag_S. 단자 순서: 묶음 포트마다 a, b, c, 마지막에 중성점.
if nargin < 1, output_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data'); end
warning('off', 'all');
frequencies = [60 600];
include = @(kind) ['ee.enum.transformer_' kind '.include'];
leakage = {'leakage_reactance_option', include('leakage')};
core_loss = {'magnetizing_resistance_option', include('magnetizingResistance')};
magnetizing = {'magnetizing_reactance_option', include('magnetizingReactance')};
configuration = @(name) {'configuration_option', ['ee.enum.zigzagconfiguration.' name]};
delta11 = {'deltaconnection_option', 'ee.enum.deltaconnection.delta11'};
open_ends = {'interconnection_option', 'ee.enum.zigzaginterconnection.accessibleInterconnects'};
shift = @(degrees) {'phaseShift', num2str(degrees)};

earthing = {'SRated','10','SRated_unit','kV*A','VRated','400','VRated_unit','V','FRated','60'};
cases = {
  'pu', [earthing {'pu_Rw','0.01','pu_Xl','0.3','pu_Rm','500','pu_Xm','500'}], [3 1]
  'pu_low_Rm', [earthing {'pu_Rw','0.01','pu_Xl','0.3','pu_Rm','100','pu_Xm','500'}], [3 1]
  'pu_low_Xm', [earthing {'pu_Rw','0.01','pu_Xl','0.3','pu_Rm','500','pu_Xm','100'}], [3 1]
  'si', [earthing {'Unit','ee.enum.unit.si','si_Rw','0.5','si_Ll','0.01','si_Rm','2000','si_Lm','3'}], [3 1]};
record('ee.passive.transformers.earthing_transformer.abc', cases, frequencies, ...
       fullfile(output_folder, 'simscape_lib_electrical_earthing_transformer_admittance.csv'));

zigzag = {'SRated','10','SRated_unit','kV*A','VRated1','400','VRated1_unit','V','VRated2','200','VRated2_unit','V', ...
          'VRated3','100','VRated3_unit','V','FRated','60','pu_Rw1','0.02','pu_Rw2','0.03','pu_Rw3','0.04', ...
          'pu_Xl1','0.05','pu_Xl2','0.07','pu_Xl3','0.09','pu_Rm','300','pu_Xm','200'};
LX = [leakage magnetizing];
RX = [core_loss magnetizing];
all_ports = [3 3 3 1];
cases = {
  'LX_m7.5', [zigzag LX shift(-7.5)], all_ports
  'RX_m7.5', [zigzag RX shift(-7.5)], all_ports
  'LX_m30', [zigzag LX shift(-30)], all_ports
  'LX_p7.5', [zigzag LX shift(7.5)], all_ports
  'RX_p7.5', [zigzag RX shift(7.5)], all_ports
  'LX_p45', [zigzag LX shift(45)], all_ports
  'LX_delta11', [zigzag LX delta11], all_ports
  'LX_delta', [zigzag LX configuration('Delta')], [3 3]
  'LX_wye', [zigzag LX configuration('Wye')], [3 3 1]
  'LX_open_ends', [zigzag LX open_ends], [3 3 3 3 1]};
record('ee.passive.transformers.ZDY.abc', cases, frequencies, ...
       fullfile(output_folder, 'simscape_lib_electrical_zigzag_transformer_admittance.csv'));
end

function record(source, cases, frequencies, path)
file = fopen(path, 'w');
fprintf(file, 'case,frequency_Hz,row,column,real_S,imag_S\n');
for k = 1:size(cases, 1)
  Y = admittance(source, cases{k,2}, cases{k,3}, frequencies);
  for f = 1:numel(frequencies)
    for row = 1:size(Y, 1)
      for column = 1:size(Y, 2)
        fprintf(file, '%s,%g,%d,%d,%.17g,%.17g\n', cases{k,1}, frequencies(f), row, column, real(Y(row,column,f)), imag(Y(row,column,f)));
      end
    end
  end
end
fclose(file);
end

function Y = admittance(source, parameters, port_sizes, frequencies)
% port_sizes(k) = 3 (3상 묶음 포트) 또는 1. 포트 순서는 블록의 왼쪽, 오른쪽이다.
filter_time = 1e-9; % 입력 필터의 시간 상수 [s]. 결과에서 다시 나눈다.
load_system('ee_lib'); load_system('fl_lib'); load_system('nesl_utility'); load_system('simulink');
library_block = find_system('ee_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'SourceFile', source);
model = 'nuri_admittance_probe';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
add_block(library_block{1}, [model '/B'], parameters{:});
handles = get_param([model '/B'], 'PortHandles');
block_ports = [handles.LConn handles.RConn];
assert(numel(block_ports) == numel(port_sizes));
electrical = 'fl_lib/Electrical/';
add_block([electrical 'Electrical Elements/Electrical Reference'], [model '/G']);
ground = get_param([model '/G'], 'PortHandles').LConn(1);
add_block('nesl_utility/Solver Configuration', [model '/S']);
add_line(model, get_param([model '/S'], 'PortHandles').RConn(1), ground);
terminals = [];
for k = 1:numel(block_ports)
  if port_sizes(k) == 1
    terminals = [terminals block_ports(k)]; %#ok<AGROW>
  else
    splitter = sprintf('%s/splitter%d', model, k);
    add_block(['ee_lib/Connectors &' newline 'References/Phase Splitter'], splitter);
    ports = get_param(splitter, 'PortHandles');
    add_line(model, ports.LConn(1), block_ports(k));
    terminals = [terminals ports.RConn]; %#ok<AGROW>
  end
end
for k = 1:numel(terminals)
  name = @(text) sprintf('%s/%s%d', model, text, k);
  add_block('simulink/Sources/In1', name('in'));
  add_block('nesl_utility/Simulink-PS Converter', name('to_ps'), 'FilteringAndDerivatives', 'filter', ...
            'SimscapeFilterOrder', '1', 'InputFilterTimeConstant', num2str(filter_time));
  add_block([electrical 'Electrical Sources/Controlled Voltage Source'], name('source'));
  add_block([electrical 'Electrical Sensors/Current Sensor'], name('sensor'));
  add_block('nesl_utility/PS-Simulink Converter', name('from_ps'));
  add_block('simulink/Sinks/Out1', name('out'));
  ports = @(text) get_param(name(text), 'PortHandles');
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
