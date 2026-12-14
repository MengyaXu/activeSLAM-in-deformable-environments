function y = wrapToPi(x)
  % Minimal stand-in for MATLAB Mapping Toolbox wrapToPi (wrap angle to [-pi, pi]).
  y = mod(x + pi, 2*pi) - pi;
  y(y == -pi & x > 0) = pi;
end
