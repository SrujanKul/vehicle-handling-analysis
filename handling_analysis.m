clear; clc; close all;
vehicle_params;

%% steady-state gains and static margin, dry and icy road
V_kmh = 5:5:180;
mu = [1.0 0.3];
for i = 1:2
    for k = 1:numel(V_kmh)
        V = V_kmh(k)/3.6;
        [C1, C2] = axle_stiffness(V, mu(i));
        Kus = m*g/L*(b/C1 - a/C2);
        den = L*(1 + Kus*V^2/(L*g));
        curv(k,i)   = 1/den;
        yaw(k,i)    = V/den;
        ay(k,i)     = V^2/den;
        beta(k,i)   = (b - a*m*V^2/(L*C2))/den;
        margin(k,i) = (a*C1 - b*C2)/(C1 + C2)/L;
    end
end

figure
subplot(2,2,1); plot(V_kmh, curv);   grid on; ylabel('(1/R)/\delta [1/m]'); legend('\mu = 1.0', '\mu = 0.3')
subplot(2,2,2); plot(V_kmh, beta);   grid on; ylabel('\beta/\delta')
subplot(2,2,3); plot(V_kmh, yaw);    grid on; ylabel('r/\delta [1/s]');     xlabel('V [km/h]')
subplot(2,2,4); plot(V_kmh, ay);     grid on; ylabel('a_y/\delta [m/s^2]'); xlabel('V [km/h]')
figure
plot(V_kmh, margin); grid on
xlabel('V [km/h]'); ylabel('static margin'); legend('\mu = 1.0', '\mu = 0.3')

%% eigenvalues from 5 to 400 km/h
V_eig = (5:2.5:400)/3.6;
for k = 1:numel(V_eig)
    poles(:,k) = eig(bicycle_model(V_eig(k), 1));
end
fprintf('largest real part up to 400 km/h: %.2f 1/s\n', max(real(poles(:))));
figure
plot(real(poles), imag(poles), 'b.'); grid on
xlabel('Re'); ylabel('Im')

%% 1 deg step steer and frequency response at 70 and 120 km/h
V_test = [70 120];
delta  = pi/180;
t = 0:0.005:8;
f = logspace(log10(0.05), log10(4), 300);

for k = 1:2
    V = V_test(k)/3.6;
    [A, B, C, D] = bicycle_model(V, 1);
    [wn, zeta] = damp(ss(A, B, C, D));
    fprintf('%d km/h: natural frequency %.2f Hz, damping ratio %.2f\n', V_test(k), wn(1)/(2*pi), zeta(1));

    % x = [beta; r; psi; X; Y]
    rhs = @(t, x) [A*x(1:2) + B*delta; x(2); ...
                   V*cos(x(3)) - V*x(1)*sin(x(3)); V*sin(x(3)) + V*x(1)*cos(x(3))];
    [~, x] = ode45(rhs, t, zeros(5,1), odeset('RelTol', 1e-7, 'AbsTol', 1e-9));
    fprintf('  yaw rate peak %.2f deg/s, steady %.2f deg/s\n', max(x(:,2))*180/pi, x(end,2)*180/pi);

    figure(4)
    subplot(1,3,1); plot(t, x(:,1)*180/pi); hold on; grid on; xlabel('t [s]'); ylabel('\beta [deg]')
    subplot(1,3,2); plot(t, x(:,2)*180/pi); hold on; grid on; xlabel('t [s]'); ylabel('r [deg/s]')
    subplot(1,3,3); plot(x(:,4), x(:,5));   hold on; grid on; xlabel('X [m]'); ylabel('Y [m]')

    [mag, phase] = bode(ss(A, B, C, D), 2*pi*f);
    mag   = squeeze(mag);
    phase = squeeze(phase);
    figure(5)
    subplot(2,2,1); semilogx(f, 20*log10(mag(1,:))); hold on; grid on; ylabel('|r/\delta| [dB]')
    subplot(2,2,2); semilogx(f, 20*log10(mag(2,:))); hold on; grid on; ylabel('|a_y/\delta| [dB]')
    subplot(2,2,3); semilogx(f, phase(1,:)); hold on; grid on; ylabel('phase [deg]'); xlabel('f [Hz]')
    subplot(2,2,4); semilogx(f, phase(2,:)); hold on; grid on; ylabel('phase [deg]'); xlabel('f [Hz]')
end
figure(4); legend('70 km/h', '120 km/h')
figure(5); legend('70 km/h', '120 km/h')
