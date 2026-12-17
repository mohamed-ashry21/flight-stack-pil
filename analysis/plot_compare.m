%% Attitude Estimator Comparison: Complementary Filter vs. EKF2
% Loads two SITL-logged .csv exports (from ulog2csv), aligns their time
% bases, converts EKF2's quaternion to Euler angles, and compares against
% the complementary filter's direct roll/pitch output.

clc
clearvars

%% --- Configuration: point these at your exported CSV files ---
cfFile  = '07_53_14_complementary_filter_0';
ekfFile = '07_53_14_vehicle_attitude_0';

cf  = readtable(cfFile,  'VariableNamingRule', 'preserve');
ekf = readtable(ekfFile, 'VariableNamingRule', 'preserve');

%% --- Clean the Simulink/logger startup glitch (leading zero timestamps) ---
cf  = cf(cf.timestamp   > 0, :);
ekf = ekf(ekf.timestamp > 0, :);

% Zero each series independently, convert microseconds -> seconds
tCF  = double(cf.timestamp  - cf.timestamp(1))  / 1e6;
tEKF = double(ekf.timestamp - ekf.timestamp(1)) / 1e6;

dt = diff(tCF);
fprintf('Mean dt: %.6f s (%.1f Hz)\n', mean(dt), 1/mean(dt));
fprintf('Max dt: %.6f s\n', max(dt));
fprintf('Min dt: %.6f s\n', min(dt));

%% --- Extract angles (same underlying math as the original) ---
% Complementary filter: direct roll/pitch output, converted to degrees
cfRollDeg  = rad2deg(cf.phi);
cfPitchDeg = rad2deg(cf.theta);

% EKF2: quaternion -> Euler, same atan2/asin formulation as before
q0 = ekf.("q[0]");  q1 = ekf.("q[1]");
q2 = ekf.("q[2]");  q3 = ekf.("q[3]");

ekfRollDeg  = rad2deg(atan2(2*(q0.*q1 + q2.*q3), 1 - 2*(q1.^2 + q2.^2)));
ekfPitchDeg = rad2deg(asin(2*(q0.*q2 - q3.*q1)));

fprintf('EKF roll range: %.2f to %.2f deg\n', min(ekfRollDeg), max(ekfRollDeg));
fprintf('EKF pitch range: %.2f to %.2f deg\n', min(ekfPitchDeg), max(ekfPitchDeg));

%% --- Plot colors ---
% colorEKF = [0.15 0.35 0.60];   % steel blue
% colorCF  = [0.85 0.45 0.10];   % burnt orange

%% --- Figure 1: Roll ---
figure('Color', 'w');
plot(tEKF, ekfRollDeg, 'Color', 'g', 'LineWidth', 2); hold on;
plot(tCF,  cfRollDeg,  '-', 'Color', 'b', 'LineWidth', 1.8);
title('Roll Comparison');
xlabel('Time (s)');
ylabel('phi (deg)');
legend('EKF2', 'Complementary Filter', 'Location', 'best');
grid on; box on;

%% --- Figure 2: Pitch ---
figure('Color', 'w');
plot(tEKF, ekfPitchDeg, 'Color', 'g', 'LineWidth', 2); hold on;
plot(tCF,  cfPitchDeg,  '-', 'Color', 'b', 'LineWidth', 1.8);
title('Pitch Comparison');
xlabel('Time (s)');
ylabel('theta (deg)');
legend('EKF2', 'Complementary Filter', 'Location', 'best');
grid on; box on;