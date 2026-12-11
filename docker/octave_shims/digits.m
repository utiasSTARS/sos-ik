function d = digits(varargin)
% Shim for the Symbolic Math Toolbox digits() called by Sparse_BSOS compCoef.m.
% It only sets the vpa precision, which has no effect on the double arithmetic
% used there, so a no-op returning MATLAB's default (32) is equivalent.
  d = 32;
end
