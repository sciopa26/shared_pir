function r = compact_run(x, stopTime)
% Resamples every logged signal of a run to 100 Hz, so the saved file stays small.
g = (0:0.01:stopTime).';  n = fieldnames(x);
for i = 1:numel(n)
    s = x.(n{i});  t = s.Time(:);  d = double(squeeze(s.Data));
    if size(d,1) ~= numel(t), d = d.'; end
    [t,k] = unique(t);  d = d(k,:);  how = 'linear';
    if strcmp(n{i},'trip'), how = 'previous'; end
    r.(n{i}) = struct('Time', g, 'Data', interp1(t, d, g, how, 'extrap'));
end
end
