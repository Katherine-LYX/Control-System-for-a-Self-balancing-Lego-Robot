%% Reference Signals for the robot to move to middle, turn 180 degrees, and return to the start position

dot_theta = 4*[0;1;1.5;2;2.5;2;1.5;1;0;0;0;0;0;1;1.5;2;2.5;2;1.5;1;0];
dot_phi =     [0;0;0;0;0;0;0;0;0;5;5;4.5;0;0;0;0;0;0;0;0;0];
time = [0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20];
size(dot_theta)
size(dot_phi)
time = [0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20];
size(time)

% Visualising theta reference signal at input
size(dot_theta)
theta = dot_theta.*0;
i_max = length(dot_theta);

i = 1:0.04:i_max;
theta = i*0;
t = i;
for j = 1:length(i)
    theta(j) = sum(dot_theta(1:floor(i(j))));
end
s
size(dot_theta)
size(t)

plot(t,theta,"Color","k")

disp(dot_theta)
disp(t)