function f = fb(k, b, y) 

f = cosh(k * (1 - b)) - cosh(k * (-1 - b)) / k - y;
