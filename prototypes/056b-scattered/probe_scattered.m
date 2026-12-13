function [t, U, y] = probe_scattered(points, f, extrap, amps, freqs, biases)
% PS Scattered Lookup Table (2D 또는 3D)을 사인 입력으로 돌려 출력을 돌려준다 (탐색용).
D = size(points, 2);
m = sprintf('slu_probe_%dd', D);
if bdIsLoaded(m), close_system(m, 0); end
new_system(m);
args = {};
for d = 1:D, args = [args, {sprintf('x%d', d), mat2str(points(:, d)', 17)}]; end %#ok<AGROW>
add_block(sprintf('fl_lib/Physical Signals/Lookup Tables/PS Scattered Lookup Table (%dD)', D), [m '/T'], args{:}, ...
    'f', mat2str(f(:)', 17), 'extrap_method', ['simscape.enum.extrapolation_slu.' extrap]);
hT = get_param([m '/T'], 'PortHandles');
add_block('nesl_utility/Solver Configuration', [m '/Solver']);
for d = 1:D
    s = sprintf('%s/s%d', m, d); c = sprintf('%s/c%d', m, d);
    add_block('simulink/Sources/Sine Wave', s, 'Amplitude', num2str(amps(d), 17), 'Frequency', num2str(freqs(d), 17), 'Bias', num2str(biases(d), 17), 'SampleTime', '0');
    add_block('nesl_utility/Simulink-PS Converter', c);
    hc = get_param(c, 'PortHandles');
    add_line(m, get_param(s, 'PortHandles').Outport(1), hc.Inport(1));
    add_line(m, hc.RConn(1), hT.LConn(d));
end
add_block('nesl_utility/PS-Simulink Converter', [m '/p']); add_block('simulink/Sinks/Out1', [m '/y']);
hp = get_param([m '/p'], 'PortHandles');
add_line(m, hT.RConn(1), hp.LConn(1)); add_line(m, hp.Outport(1), get_param([m '/y'], 'PortHandles').Inport(1));
hs = get_param([m '/Solver'], 'PortHandles'); add_line(m, hs.RConn(1), hT.LConn(1));
set_param(m, 'StopTime', '1', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', 'linspace(0,1,2001)', 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'ReturnWorkspaceOutputs', 'on');
out = sim(m);
t = out.tout(:); y = out.yout(:);
U = zeros(numel(t), D);
for d = 1:D, U(:, d) = amps(d) * sin(freqs(d) * t) + biases(d); end
close_system(m, 0);
end
