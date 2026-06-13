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



%% Control design
% use this section to calculate controller gains using Linear System Matrices.

s = tf("s");
G = C*inv((s*eye(4)-A))*B+D;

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
figure
rlocus(-G1)       

%% PID Controller
G_bar = G_theta / (1+G_psi_dot*G_PI);
ss(G_bar);
pole(G_bar);
rlocus(minreal(-G_bar));

% Target damping and natural frequency locations based on standard second order system calculations
%damping = 0.6;
%nat_freq = 0.7;

ref = -0.44+0.52i;
alpha = real(ref)/imag(ref);
damping = sqrt(alpha^2/(1+alpha^2));
nat_freq = -real(ref)/damping;

r_PD = 2*damping*nat_freq;
r_ID = nat_freq^2;

G3 = (s^2 + r_PD*s + r_ID)/s; % Transfer function without KD scaling
G2 = G_bar * G3;

% Plot to find KD to ensure stability with target closed loop pole locations
figure
rlocus(minreal(-G2))
hold on
z1 = -0.42+0.56i;
z2 = -0.42-0.56i;
plot(real(z1),imag(z1),"Marker","+","Color","k")
plot(real(z2),imag(z2),"Marker","+","Color","k")
axis([-10,10,-0.7,0.7])
hold off

% PID Constants calculations
KD_theta = -1.1;
KP_theta = r_PD*KD_theta;
KI_theta = r_ID*KD_theta;

G_PID = KD_theta*G3;
bode(minreal(G_PID*G_bar))
margin(minreal(G_PID*G_bar))

G_overall = minreal(G_bar * G_PID / (1 + G_bar * G_PID));
% G_overall  is theta_ref to theta 

step(G_overall)
stepinfo(G_overall)

rlocus(G_overall);
pole(G_overall);



% Yaw Constants calculations
KP_phi = -100;
G_yaw= ss(E,F,H,I);
zpk(G_yaw)

G4 = KP_phi*G_yaw;
zpk(G4)
rlocus(minreal(G4))

bode(minreal(G4))
margin(minreal(G4))
impulse(G4)
step(G4)
