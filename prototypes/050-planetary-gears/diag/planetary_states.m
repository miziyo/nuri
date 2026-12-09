function planetary_states(name)
% 050 진단: Simscape 모델의 연속 상태 이름과 크기를 출력한다.
warning('off', 'all');
model = simscape_planetary([], name);
set_param(model, 'SolverName', 'ode45', 'RelTol', '1e-10', 'AbsTol', '1e-13');
feval(model, [], [], [], 'compile');
x0 = Simulink.BlockDiagram.getInitialState(model);
feval(model, [], [], [], 'term');
for k = 1:x0.numElements
    e = x0{k};
    v = e.Values;
    if isa(v, 'timeseries')
        data = v.Data;
    else
        data = v;
    end
    fprintf('%d %s | %s | n=%d\n', k, e.BlockPath.getBlock(1), e.Name, numel(data));
end
op = simscape.op.create(model, 0);
disp(op);
end
