

% Main body properties:
m_body = 100;
L_body = 2;
W_body = 2;
H_body = 2;

% Solar panels properties:
m_panel = 10;
L_panel = 1;
W_panel = 0.3;
d_y_panel = 0.5 + (W_panel / 2);  % Offset in y
d_z_panel = 0;  % No offset in z

% Forces and torque
Tor = [0.1; 0; 0]; % Torque vector (example)

% Body moment of inertia matrix:
I_xx_body = 1/12 * m_body * (W_body^2 + H_body^2);
I_yy_body = 1/12 * m_body * (L_body^2 + H_body^2);
I_zz_body = 1/12 * m_body * (L_body^2 + W_body^2);

% Solar panels moment of inertia matrix for each panel:
I_xx_panel = 1/12 * m_panel * (L_panel^2 + W_panel^2);
I_yy_panel = 1/12 * m_panel * (L_panel^2 + W_panel^2);
I_zz_panel = 1/12 * m_panel * (L_panel^2 + W_panel^2);

% Solar panels offset moment of inertia (parallel axis theorem):
I_xx_panel_off = m_panel * d_y_panel^2;
I_yy_panel_off = m_panel * d_y_panel^2;
I_zz_panel_off = m_panel * d_y_panel^2;

% Solar panels total moment of inertia for each panel:
I_xx_panel_tt = I_xx_panel + I_xx_panel_off;
I_yy_panel_tt = I_yy_panel + I_yy_panel_off;
I_zz_panel_tt = I_zz_panel + I_zz_panel_off;

% Total spacecraft moment of inertia:
I_xx_SC = I_xx_body + 2 * I_xx_panel_tt;
I_yy_SC = I_yy_body + 2 * I_yy_panel_tt;
I_zz_SC = I_zz_body + 2 * I_zz_panel_tt;

% Total inertia matrix:
I_total = [I_xx_SC 0 0; 
           0 I_yy_SC 0; 
           0 0 I_zz_SC];
I_inv=inv(I_total);
% Equation of motion for SC:
w = [1; 0; 0]; % Example angular velocity vector
w_dot = inv(I_total) * (Tor - cross(w, I_total * w));

% Display stuff
disp('Total Inertia Matrix:');
disp(I_total);
%disp('Angular Acceleration (w_dot):');
%disp(w_dot);
B=[zeros(4,3);I_inv]

% =========================== Model 
% State-space matrices
% A_q here is the quaternion dynamical rotational equation 
A_q = @(wx, wy, wz) [0, -wx/2, -wy/2, -wz/2;
                     wx/2,  0,  wz/2, -wy/2;
                     wy/2, -wz/2,  0,  wx/2;
                     wz/2,  wy/2, -wx/2,  0];

% A_omega is quaternion dynamics AND angular velocity COUPLE 
A_omega = @(q0, q1, q2, q3) (1/2) * [-q1, -q2, -q3;
                                      q0, -q3,  q2;
                                      q3,  q0, -q1;
                                     -q2,  q1,  q0];

% A_omega_omega is Euler's rotational dynamics (REMEMBER)
A_omega_omega = @(wx, wy, wz) I_inv * [0, -wz*I_total(3,3), wy*I_total(2,2);
                                       wz*I_total(3,3), 0, -wx*I_total(1,1);
                                      -wy*I_total(2,2), wx*I_total(1,1), 0];

B = [zeros(4,3); I_inv];

% For Quatrernion output only (The code appends two matrices)
%C = [eye(4), zeros(4, 3)];
C = [eye(4), zeros(4, 3);  % For quaternion outputs
     zeros(3, 4), eye(3)]; % For angular velocity outputs


% Example angular velocity and quaternion state:
wx = 0.1; wy = 0.2; wz = 0.3; % Angular velocity
q0 = 1; q1 = 0; q2 = 0; q3 = 0; % Quaternions (normalized)

% Calculate A
A = [A_q(wx, wy, wz), A_omega(q0, q1, q2, q3);
     zeros(3, 4), A_omega_omega(wx, wy, wz)];

%D = zeros(size(C, 1), size(B, 2));  % Zero matrix matching dimensions
D = zeros(7, 3); % 7 outputs (4 quaternion + 3 angular velocity), 3 inputs (torques)

% Display results
disp('State-Space Matrices:');
disp('A ='); disp(A);
disp('B ='); disp(B);
disp('C ='); disp(C);
disp('D ='); disp(D);



