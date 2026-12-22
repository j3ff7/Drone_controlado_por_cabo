%% Static Experimental Data without Tension Measurements

dy = 0.00;                  % In the plane
dz = (3.04 - 0.16 - 0.11);  % Distance from the ceiling to the reel

dx1 = 3.00;     % Displacement on Test #1(a~c)
dx2 = 2.40;     % Displacement on Test #2(a~c)
dx3 = 1.80;     % Displacement on Test #3(a~c)
dx4 = 1.20;     % Displacement on Test #4(a~c)
dx5 = 0.60;     % Displacement on Test #5(a~c)

% data_deg = [dx(m) dy(m) dz(m) L(m) beta_t(deg) beta_d(deg)]
data_deg = [dx1 dy dz 4.29 2.3 65.1; ...     % Test 1.a
            dx1 dy dz 4.24 7.2 62.6; ...     % Test 1.b
            dx1 dy dz 4.17 15.5 58.5; ...    % Test 1.c 
            dx2 dy dz 3.87 7.6 71.0; ...     % Test 2.a
            dx2 dy dz 3.77 16.7 66.2; ...    % Test 2.b
            dx2 dy dz 3.71 29.2 61.0; ...    % Test 2.c
            dx3 dy dz 3.49 9.5 76.2; ...     % Test 3.a
            dx3 dy dz 3.43 14.5 73.5; ...    % Test 3.b
            dx3 dy dz 3.35 31.3 68.7; ...    % Test 3.c
            dx4 dy dz 3.20 4.9 82.2; ...     % Test 4.a  BETA_T CHECAR
            dx4 dy dz 3.14 26.9 81.6; ...    % Test 4.b
            dx4 dy dz 3.07 33.9 78.0; ...    % Test 4.c
            dx5 dy dz 2.84 66.9 82.4];      % Test 5.a

dat = data_deg;
% dat = [dx(m) dy(m) dz(m) L(m) beta_t(rad) beta_d(rad)]
dat(:,5:6) = deg2rad(dat(:,5:6));

save('dat','dat')
            