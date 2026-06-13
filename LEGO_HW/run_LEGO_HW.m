% LEGO Football CWM UOXF 
% -- Trinity Term 2024

clc         % Clears command window
clearvars   % clears workspace
close all   % closes all open figures from previous run.


%% Initialisation
% Use this section to initialize all constants
% to be consistent with other students, we have suggested variable names.

g = 9.81;					% gravity acceleration [m/sec^2]

% Physical Parameters
m = 0.024;					% wheel weight [kg]
R = 0.027;					% wheel radius [m]
Jw = m*R^2/2;                   % wheel inertia moment [kgm^2]
M = 0.6;					% body weight [kg]
W = 0.14;					% body width [m]
D = 0.04;					% body depth [m] 0.04 changed
H = 0.22;					% body height [m]
L = H/2;					% distance of the center of mass from the wheel axle [m]
Jpsi = M*L^2/3;                 % body pitch inertia moment [kgm^2]
Jphi = M*(W^2+D^2)/12;                 % body yaw inertia moment [kgm^2]
b = 0.0022;               	    % friction coefficient between body & DC motor
b_bar = 0.0022; 				% friction coefficient due to rotation along the wheel axis

% DC Motor Parameters (assumed to be similar to NXT after comparison experiments)
Rdc = 6.69;					% DC motor resistance [��]
Ke = 0.468;                   	% DC motor back EMF constant [Vsec/rad]
Kt = 0.317;                   	% DC motor torque constant [Nm/A]

%% Additional parameters for HW 
% HW parameters
Ts = 0.004;                     % Sample time in seconds
a_gc = 0.8;					    % calibrate gyro offset
a_gd = 0.999;						% compensate gyro drift

% Select yaw control and rescale references
dot_theta_ref = 4;
dot_phi_ref = 15*pi/180;
thres_yaw = -1;

%% Linear System Matrices
% Use this section to calculate linear matrices of given system
% tip: Use temperory variables to calculate common long terms.
% tip: It is easier to spot errors if you calculate each element in
% different temperory variable.

%% Setting up state space

q = ((2*m+M)*R^2+2*Jw)*(M*L^2+Jpsi) - M^2*R^2*L^2;

% u1 State Space (for theta and phi dot)

A32=-g*R*M^2*L^2/q;
A33 = -2*(M*R*L+M*L^2+Jpsi)*((Kt*Ke/Rdc)+b)/q - 2*(M*L^2+Jpsi)*b_bar/q;

A34 = 2*(M*R*L+M*L^2+Jpsi)*(Kt*Ke/Rdc+b)/q;
A42 = g*M*L * ((2*m+M)*R^2+2*Jw)/q;
A43 = 2*((2*m+M)*R^2+2*Jw+M*R*L) * (Kt*Ke/Rdc+b)/q + 2*M*R*L*b_bar/q;
A44 = -2*((2*m+M)*R^2+2*Jw+M*R*L) * (Kt*Ke/Rdc+b)/q;

B3 = 2*(M*R*L+M*L^2+Jpsi)*Kt/Rdc/q;
B4 = -2*((2*m+M)*R^2+2*Jw+M*R*L)*Kt/Rdc/q;

A = [0,  0,  1,  0;
     0,  0,  0,  1;
     0,A32,A33,A34;
     0,A42,A43,A44];

B = [0;0;B3;B4];

C = [1,0,0,0;
    0,0,0,1];

D = [0;0];

% u2 State Space (for yaw)

E22 = -W^2/2/R^2 * (Kt*Ke/Rdc + b + b_bar)/(0.5*m*W^2 + Jphi + Jw*W^2/2/R^2);
F2 = -W/R * Kt/Rdc/(0.5*m*W^2 + Jphi + Jw*W^2/2/R^2);

E = [0,1;0,E22];

F = [0;F2];

H = [1,0];

I = 0;


%% Control gains
% add your control gains

s = tf("s");
%G = C*inv((s*eye(4)-A))*B+D;

% Isolating State-Space Transfer functions 
G=ss(A,B,C,D);
G_theta = G(1);
G_psi_dot = G(2);

% Finding poles and zeros
pole(G_psi_dot);
zero(G_psi_dot);
pole(G_theta);
zero(G_theta);

%% PI Controller
z_PI = 10; % Zero location at 10
KP_psi = -12; % KP_psi to ensure stability with PI conroller
KI_psi = z_PI * KP_psi; 

G1 = minreal(G_psi_dot *(s+z_PI)/s);
G_PI = KP_psi*(s+z_PI)/s;

figure
rlocus(-G_psi_dot)
title("Root Locus Without Control")
figure
rlocus(-G1)       
title("Root Locus With Control (Zero placed at -10)")

%% PID Controller
G_bar = G_theta / (1+G_psi_dot*G_PI);
ss(G_bar);
pole(G_bar);
rlocus(minreal(-G_bar));

% Target damping and natural frequency locations based on standard second order system calculations
% damping = 0.6;
% nat_freq = 0.7;

ref = -0.5+0.4i;  % location of target closed loop poles
alpha = real(ref)/imag(ref);
damping = sqrt(alpha^2/(1+alpha^2));   % accurate calculation of damping ratio and natural frequency based on target closed loop pole location
nat_freq = -real(ref)/damping;

r_PD = 2*damping*nat_freq;
r_ID = nat_freq^2;

G3 = (s^2 + r_PD*s + r_ID)/s; % Transfer function without KD scaling
G2 = G_bar * G3;

% Plot to find KD to ensure stability with target closed loop pole
% locations
figure
rlocus(minreal(-G2))
hold on
z1 = -0.42+0.56i; 
z2 = -0.42-0.56i;
plot(real(z1),imag(z1),"Marker","+","Color","k")
plot(real(z2),imag(z2),"Marker","+","Color","k")
axis([-10,10,-0.7,0.7])
title("PID Root Locus with target poles")
hold off

% PID Constants calculations
KD_theta = -1.1;
KP_theta = r_PD*KD_theta;
KI_theta = r_ID*KD_theta;

G_PID = KD_theta*G3;

G_SecondOrder = 1/((s-z1)*(s-z2));

% Bode plot to reflect that desired design criteria are met
bode(minreal(G_SecondOrder))
hold on
bode(minreal(G_PID*G_bar))
margin(minreal(G_PID*G_bar))
hold off

G_overall = minreal(G_bar * G_PID / (1 + G_bar * G_PID));

% Simulaation of theta response to a ramp input
ramp_input = -[linspace(0,4,1000),ones(1,6000)*4];
t = linspace(0,9,length(ramp_input));
size(ramp_input)
size(t)

figure;
lsim(G_overall, ramp_input, t);
title('Ramp Input Response Using lsim');
xlabel('Time (seconds)');
ylabel('System Response');
grid on;
disp("")

%% Yaw Proportional Controller
G_yaw= ss(E,F,H,I);
rlocus(minreal(-G_yaw))

KP_phi = -95;
G4 = KP_phi*G_yaw;
rlocus(minreal(G4))

bode(minreal(G4))
margin(minreal(G4))

%% Pole Placement
% Required Constants (used later in the code)
OL_yaw_gain = E22/F2;
CL_yaw_gain = -KP_phi;
phi_const1 = R/W;

KD_theta = -1.1;
KP_theta = r_PD*KD_theta;
KI_theta = r_ID*KD_theta;

z_PI = 10; 
KP_psi = -12;
KI_psi = z_PI * KP_psi;  


% Pole Placement Method

A = [0,  0,  1,  0;
     0,  0,  0,  1;
     0,A32,A33,A34;
     0,A42,A43,A44];

B = [0;0;B3;B4];

%Constant Vector
K = [KP_theta,KI_psi,KD_theta,KP_psi,KI_theta];

%State Space Matrix
C_bar = C(1,:);
A_bar = [A,[0;0;0;0];C_bar,0]-[B;0]*K;

B_bar = [B*K;-C_bar,0]

%Pole Vector
pole(G_overall)

% Dominant poles chosen exacly at the desired locations; non-dominant poles kept identical as obtained by root-locus method to avoid huge gain and actuator saturation.
p1= -1.326893843220222 + 0.000000000000000i;
p2= -0.010759710626690 + 0.000000000000000i;
p3= -0.002441402207962 + 0.000000000000000i;
p4= (-0.42+0.56i)/1.0e+03;
p5= (-0.42-0.56i)/1.0e+03;

p = [p1,p2,p3,p4,p5]*1.0e+03;

A_bar = [A,[0;0;0;0];C_bar,0];
B_bar = [B;0];
C_bar = [C,[0;0]];
D_bar = D;

K = place(A_bar,B_bar,p)

disp(K)

%% Establish New State Space
KP_theta    = K(1);
KI_psi      = K(2);
KD_theta    = K(3);
KP_psi      = K(4);
KI_theta    = K(5);


G=ss(A,B,C,D);
G_theta = G(1);
G_psi_dot = G(2);
z_PI = KI_psi/KP_psi;
G_PI = KP_psi*(s+z_PI)/s;
G_bar = G_theta / (1+G_psi_dot*G_PI);

r_PD = KP_theta/KD_theta;
r_ID = KI_theta/KD_theta;
G3 = (s^2 + r_PD*s + r_ID)/s;
G_PID = KD_theta*G3;


G_PP_overall = minreal(G_bar * G_PID / (1 + G_bar * G_PID));
step(G_overall);
hold on
step(G_PP_overall)
hold off
legend()


figure(1)
sys = G_theta;
step(sys)
hold on;

A_PolePlaced_CL = A_bar-B_bar*K;
syscl = ss(A_PolePlaced_CL,B_bar,C_bar,D_bar);
PolePlaced = pole(syscl)
