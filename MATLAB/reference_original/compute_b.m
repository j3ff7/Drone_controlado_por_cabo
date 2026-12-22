function b = compute_b(k, b, y)

b1 = b + 1;
f0 = fb(k, b , y);
f1 = fb(k, b1, y);

steps = 0;
  
while (abs(b1 - b) > 0.00001 && steps < 20)
    g  = b - f0 * (b1 - b) / (f1 - f0);
    f1 = f0;
    b1 = b;
    b  = g;
    f0 = fb(k, b, y);
    
    steps = steps + 1;
end

b;