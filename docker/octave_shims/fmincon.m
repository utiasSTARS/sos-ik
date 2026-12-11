function [x, fval, exitflag, output] = fmincon(fun, x0, A, b, Aeq, beq, lb, ub, nonlcon, options)
% fmincon shim for GNU Octave (replication only), implemented with Octave's sqp().
% Supports the subset used by sos-ik: objective, bounds, nonlinear inequality /
% equality constraints (nonlcon returns [c, ceq], c <= 0). Linear constraints are
% folded into the inequality / equality functions.
  if nargin < 10 || isempty(options), options = struct(); end
  if nargin < 9, nonlcon = []; end
  if nargin < 8, ub = []; end
  if nargin < 7, lb = []; end
  if nargin < 6, beq = []; end
  if nargin < 5, Aeq = []; end
  if nargin < 4, b = []; end
  if nargin < 3, A = []; end
  x0 = x0(:); lb = lb(:); ub = ub(:);
  if isempty(lb), lb = -Inf(size(x0)); end
  if isempty(ub), ub = Inf(size(x0)); end
  maxiter = getopt(options, {'MaxIterations', 'MaxIter'}, 400);
  tol = getopt(options, {'OptimalityTolerance', 'TolFun'}, 1e-6);
  % sqp needs finite bounds or none; clip start point into the box
  x0 = min(max(x0, lb), ub);
  g = @(x) eqfun(x, nonlcon, Aeq, beq);
  h = @(x) ineqfun(x, nonlcon, A, b);
  [x, fval, info, iter] = sqp(x0, @(x) fun(x), g, h, lb, ub, maxiter, tol);
  switch info
    case 101, exitflag = 1;   % normal termination
    case 104, exitflag = 2;   % step size too small
    case 102, exitflag = -2;  % BFGS update failed
    case 103, exitflag = 0;   % max iterations
    otherwise, exitflag = -1;
  end
  output = struct('iterations', iter, 'sqp_info', info);
end

function v = getopt(o, names, dflt)
  v = dflt;
  for i = 1:numel(names)
    if isfield(o, names{i}) && ~isempty(o.(names{i})), v = o.(names{i}); return; end
  end
end

function r = eqfun(x, nonlcon, Aeq, beq)
  r = zeros(0, 1);
  if ~isempty(nonlcon), [~, ceq] = nonlcon(x); r = [r; ceq(:)]; end
  if ~isempty(Aeq), r = [r; Aeq*x - beq(:)]; end
end

function r = ineqfun(x, nonlcon, A, b)
  % sqp convention: h(x) >= 0
  r = zeros(0, 1);
  if ~isempty(nonlcon), [c, ~] = nonlcon(x); r = [r; -c(:)]; end
  if ~isempty(A), r = [r; b(:) - A*x]; end
end
