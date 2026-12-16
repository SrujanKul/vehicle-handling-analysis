% FWD passenger car
m  = 1150;
g  = 9.81;
Jz = 1850;
a  = 1.084;         % front axle to CG
b  = 1.560;         % rear axle to CG
L  = a + b;

% aero and rolling resistance
S   = 2.06;
Cx  = 0.36;
Cz  = -0.12;
CMy = -0.05;
rho = 1.225;
f0  = 0.013;
Krr = 6.5e-6;       % [s^2/m^2]

% cornering stiffness per tyre [N/rad]
CaF = 1312*180/pi;
CaR =  984*180/pi;
