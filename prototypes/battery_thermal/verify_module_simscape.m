function verify_module_simscape()
% 직렬 저항 네 개의 전압과 전류를 Simscape에서 독립적으로 읽어 발열을 비교한다.
% module.toml의 합성 입력에 대응하며 실제 전지의 측정 결과가 아니다.
[~, name] = fileparts(tempname);
new_system(name);
cleanup = onCleanup(@() close_system(name, 0));
resistance_Ohm = [0.006 0.009 0.012 0.007];
input_A = 12;
source = [name '/Supply'];
add_block('fl_lib/Electrical/Electrical Sources/DC Current Source', source, 'i0', num2str(input_A));
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [name '/Reference']);
add_block(sprintf('nesl_utility/Solver\nConfiguration'), [name '/Solver']);
power_W = zeros(1, numel(resistance_Ohm));
supply = get_param(source, 'PortHandles');
ground = get_param([name '/Reference'], 'PortHandles');
config = get_param([name '/Solver'], 'PortHandles');
previous = supply.RConn;
for index = 1:numel(resistance_Ohm)
    block = sprintf('%s/C%02d', name, index);
    add_block('fl_lib/Electrical/Electrical Elements/Resistor', block, ...
        'R', num2str(resistance_Ohm(index), 17));
    ports = get_param(block, 'PortHandles');
    add_line(name, previous, ports.LConn);
    previous = ports.RConn;
end
add_line(name, previous, supply.LConn);
add_line(name, previous, ground.LConn);
add_line(name, previous, config.RConn);
set_param(name, 'SimscapeLogType', 'all', 'SimscapeLogName','simlog');
result = sim(name, 'ReturnWorkspaceOutputs','on', 'StopTime','0.01', 'Solver', 'ode23t');
for index = 1:numel(resistance_Ohm)
    component = result.simlog.(sprintf('C%02d', index));
    current_A = component.i.series.values('A');
    voltage_V = component.v.series.values('V');
    power_W(index) = current_A(end) * voltage_V(end);
    fprintf('C%02d %.12g A %.12g V %.12g W\n', index, current_A(end), voltage_V(end), power_W(index));
end
assert(max(abs(power_W - resistance_Ohm * input_A^2)) < 1e-10);
fprintf('TOTAL %.12g W\n', sum(power_W));
end
