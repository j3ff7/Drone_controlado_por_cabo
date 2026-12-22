function [accel velang] = imu_sim(t,xyz)

Ts = mean(diff(t));

vellin_ = diff(xyz')/Ts;
acclin_ = diff(vellin_)/Ts;

velang_ = zeros(size(acclin_));

accel = [zeros(3,2) acclin_'];
velang = [zeros(3,2) velang_'];