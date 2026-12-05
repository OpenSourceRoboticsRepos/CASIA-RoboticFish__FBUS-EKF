function S = yaml_read_simple(filepath)
% Minimal reader for matlab/config/camerainfo.yml (replacement for upstream
% YAML.read, whose classdef/Java SnakeYAML wrapper does not load in GNU Octave).
% Supports nested "key:" maps (by indentation), "key: scalar" and matrices
% written as rows "- [a, b, ...]".
lines = strsplit(fileread(filepath), {"\r\n", "\n"});
S = struct(); stack = {}; indents = [];
curKey = ''; rowsBuf = [];
for i = 1:numel(lines)
  l = regexprep(lines{i}, '#.*$', '');
  if isempty(strtrim(l)) || any(strcmp(strtrim(l), {'---','...'})), continue; end
  ind = numel(l) - numel(regexprep(l, '^\s*', ''));
  t = strtrim(l);
  if t(1) == '-'
    v = str2num(strtrim(t(2:end)));
    S = setfield(S, stack{:}, [getfield(S, stack{:}); v(:)']);
    continue;
  end
  tok = regexp(t, '^([^:]+):\s*(.*)$', 'tokens', 'once');
  key = strrep(strtrim(tok{1}), ' ', '_'); val = tok{2};
  while ~isempty(indents) && ind <= indents(end)
    stack(end) = []; indents(end) = [];
  end
  if isempty(val)
    stack{end+1} = key; indents(end+1) = ind;
    S = setfield(S, stack{:}, []);
  else
    num = str2double(val);
    if isnan(num), num = val; end
    S = setfield(S, stack{:}, key, num);
  end
end
end
