function [r,z] = beta2rz(beta,lambda)


r = lambda*asinh(tan(beta));
z = lambda*cosh(r/lambda) - lambda*cosh(0);
