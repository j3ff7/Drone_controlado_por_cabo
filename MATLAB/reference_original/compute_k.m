function k = compute_k(k, b, x)

k1 = k + 1;
f0 = fk(k , b, x);
f1 = fk(k1, b, x);

steps = 0;
  
while (abs(k1 - k) > 0.00001 && steps < 20) 
    g = k - f0 * (k1 - k) / (f1 - f0);
    
    if (g < 0)
        g = -g
    end
    
    f1 = f0;
    k1 = k;
    k  = g;
    f0 = fk(k, b, x);
    
    steps = steps + 1;
end

k;


  