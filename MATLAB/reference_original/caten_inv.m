
pt = [1.9950 1.3123]';
pd = [4.9748 14.2261]';
x = linspace(0,5,100);

L = 13.2532;

[a, x0, y0] = compute_parameters(pt,pd,L)

k = 1/a;

y = catenary(k,x,x0,y0);

lw = 1.1;
plot(x,y,'LineWidth',lw); hold on;
grid on;
legend('catenary');
xlabel('x')
ylabel('z')
