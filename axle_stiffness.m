function [C1, C2] = axle_stiffness(V, mu)
% axle cornering stiffness at steady speed V
% the drive force on the front tyres reduces their stiffness (friction ellipse)
vehicle_params;

q  = 0.5*rho*V^2;
Fd = q*S*Cx;
Fl = q*S*Cz;
My = q*S*L*CMy;
Fzf = (b*(m*g - Fl) + My)/L;
Fzr = (a*(m*g - Fl) - My)/L;

Fx  = Fd + (Fzf + Fzr)*(f0 + Krr*V^2);
eta = min(Fx/(mu*Fzf), 0.999);

C1 = 2*CaF*sqrt(1 - eta^2);
C2 = 2*CaR;
end
