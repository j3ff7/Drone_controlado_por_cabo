function y = catenary(a,x,x0,y0)

y = a * cosh((x - x0) / a) + y0;