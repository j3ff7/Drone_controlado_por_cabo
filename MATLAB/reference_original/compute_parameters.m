function [a, x0, y0] = compute_parameters(p1,p2,S)
% p1: coordinate #1
% p2: coordinate #2
% S:  lenght of the tether

x1 = p1(1); y1 = p1(2); 
x2 = p2(1); y2 = p2(2); 

% Solution impossible
if (distance(p1,p2) > S)
    a = 0, x0 = 0, y0 = 0;
end
    
x = (x2 - x1) / 2;
y = (y2 - y1) / x;
    
b = 0; 
k = 1; 
steps = 100;
    
do = true;

while do
    b_aux = compute_b(k, b, y);
    k_aux = compute_k(k, b, S / x);
    
    if (abs(b - b_aux) < 0.00001 && abs(k - k_aux) < 0.00001)
        break;
    end
    
    b = b_aux;
    k = k_aux;
    
    steps = steps - 1;
    
    if(steps > 0)
        do = false;
    end
end
  
a = x / k_aux;
x0 = (x1 + x2) / 2 + b_aux * x;
y0 = y1 - a * cosh((x1 - x0) / a);
