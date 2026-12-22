function f = fk(k, b, x)

f = sinh(k * (1 - b)) - sinh(k * (-1 - b)) / k - x;
