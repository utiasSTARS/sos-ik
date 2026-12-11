function opts = optimoptions(varargin)
% Minimal MATLAB optimoptions shim for GNU Octave (replication only).
% optimoptions('fmincon') -> struct; optimoptions(opts, 'Name', value, ...) -> updated struct.
  if nargin >= 1 && isstruct(varargin{1})
    opts = varargin{1}; args = varargin(2:end);
  else
    opts = struct('Solver', 'fmincon'); args = varargin(2:end);
  end
  for i = 1:2:numel(args)
    opts.(args{i}) = args{i+1};
  end
end
