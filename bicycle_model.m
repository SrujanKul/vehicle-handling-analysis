function [A, B, C, D] = bicycle_model(V, mu)
% x = [beta; r], u = front steer angle, y = [r; ay]
vehicle_params;
[C1, C2] = axle_stiffness(V, mu);

A = [-(C1 + C2)/(m*V),    -1 - (a*C1 - b*C2)/(m*V^2);
     (-a*C1 + b*C2)/Jz,   -(a^2*C1 + b^2*C2)/(Jz*V)];
B = [C1/(m*V); a*C1/Jz];
C = [0 1; V*A(1,:) + [0 V]];
D = [0; V*B(1)];
end
