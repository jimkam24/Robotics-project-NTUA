%Robotics I
%Kampanakis Dimitris
%03121012
%% *** Robot (kinematic) model parameters *** 
clear all; 
close all; 


% l(8) is l_0, for every other i l(i) = i_i
l(1) = 20.0;  %% in cm 
l(2) = 60.0;
l(3) =  0.0;
l(4) = 14.0;
l(5) = 55.0;
l(6) = 0.0;
l(7) = 10.0;
l(8) = 81.0;
%% *** sampling period *** 
%% *** for the robot motion, kinematic simulation: 
dt = 0.001; %dt = 0.001; i.e. 1 msec)   

%% *** Create (or load from file) reference signals *** 
%% *** DESIRED MOTION PROFILE - TASK SPACE *** 
Tf=10.0; 	% 10sec duration of motion from a to b (and then from b to a)
t_half=0:dt:Tf; % half trajectory
t = 0:dt:2*Tf; % full trajectory

%xd0,td0,yd1: initial/final end-point position --> desired task-space trajectory
% initial position p_A = (10, 50 , 20) 
% final position p_B = (20, 70, 20)
xda = 10.0;	
xdb =  20.0; 
yda = 50.0; 
ydb = 70.0;
h = 20.0; % zda = zdb

% Example of desired trajectory : linear segment (xa,ya,za)-->(xb,yb, zb); Time duration: 2*Tf; 
disp('Initialising Desired Task-Space Trajectory (Motion Profile) ...'); %% 
disp(' ');   
kmax=2*Tf/dt + 1; 

%% *** DESIRED MOTION PROFILE - TASK SPACE WITH 3 PHASES (4th-Degree Polynomial) *** 
% Parameters for the full motion
delta = 1; % half the time of accelerating (or decelerating) phase
T_acc = 2*delta; % acceleration phase duration
T_steady = Tf-4*delta; % steady speed phase duration
T_dec = 2*delta; % decelaration phase duration

v_steady_x = (xdb - xda) / (Tf - 2*delta); % steady speed phase speed in x axis
v_steady_y = (ydb - yda) / (Tf - 2*delta);  % steady speed phase pseed in y axis

% Time arrays for each phase
t_acc = linspace(0, T_acc, T_acc/dt + 1);
t_steady = linspace(T_acc, T_acc + T_steady, T_steady/dt + 1);
t_dec = linspace(T_acc + T_steady, Tf, T_dec/dt + 1);

% Forward motion (from a to b)
% point where steady speed phase starts
x_mid = xda + 0.5 * v_steady_x * T_acc; 
y_mid = yda + 0.5 * v_steady_y * T_acc;

% point where decelaration starts
x_mid2 = x_mid + v_steady_x * T_steady;
y_mid2 = y_mid + v_steady_y * T_steady;

% Acceleration phase for x
A_acc = [1 0 0 0 0; 
         0 1 0 0 0; 
         0 0 2 0 0; 
         1 T_acc T_acc^2 T_acc^3 T_acc^4; 
         0 1 2*T_acc 3*T_acc^2 4*T_acc^3];

b_acc_x = [xda; 0; 0; x_mid; v_steady_x];
coeff_acc_x = A_acc \ b_acc_x;

xd_acc = coeff_acc_x(1) + coeff_acc_x(2)*t_acc + coeff_acc_x(3)*t_acc.^2 + coeff_acc_x(4)*t_acc.^3 + coeff_acc_x(5)*t_acc.^4;

% Acceleration phase for y
b_acc_y = [yda; 0; 0; y_mid; v_steady_y];
coeff_acc_y = A_acc \ b_acc_y;

yd_acc = coeff_acc_y(1) + coeff_acc_y(2)*t_acc + coeff_acc_y(3)*t_acc.^2 + coeff_acc_y(4)*t_acc.^3 + coeff_acc_y(5)*t_acc.^4;

% Steady-speed phase for x and y
xd_steady = v_steady_x * (t_steady - T_acc) + x_mid;
yd_steady = v_steady_y * (t_steady - T_acc) + y_mid;

% Deceleration phase for x

dec_time = t_dec - T_acc - T_steady;

A_dec = [1 0 0 0 0; 
         0 1 0 0 0; 
         0 0 2 0 0; 
         1 T_dec T_dec^2 T_dec^3 T_dec^4; 
         0 1 2*T_dec 3*T_dec^2 4*T_dec^3];

b_dec_x = [x_mid2; v_steady_x; 0; xdb; 0];
coeff_dec_x = A_dec \ b_dec_x;

xd_dec = coeff_dec_x(1) + coeff_dec_x(2)*dec_time + coeff_dec_x(3)*dec_time.^2 + coeff_dec_x(4)*dec_time.^3 + coeff_dec_x(5)*dec_time.^4;

% Deceleration phase for y
b_dec_y = [y_mid2; v_steady_y; 0; ydb; 0];
coeff_dec_y = A_dec \ b_dec_y;

yd_dec = coeff_dec_y(1) + coeff_dec_y(2)*dec_time + coeff_dec_y(3)*dec_time.^2 + coeff_dec_y(4)*dec_time.^3 + coeff_dec_y(5)*dec_time.^4;

% Combine all phases for x and y
xd_forward = [xd_acc, xd_steady(2:end), xd_dec(2:end)];
yd_forward = [yd_acc, yd_steady(2:end), yd_dec(2:end)];
zd_forward = h * ones(size(xd_forward));


% Return motion (from b to a)

% midpoints for the return motion
x_mid_ret = xdb + 0.5 * (-v_steady_x) * T_acc;
y_mid_ret = ydb + 0.5 * (-v_steady_y) * T_acc;

x_mid2_ret = x_mid_ret + (-v_steady_x) * T_steady;
y_mid2_ret = y_mid_ret + (-v_steady_y) * T_steady;

% Acceleration phase for x (return)
% A_acc is the same
b_acc_x_ret = [xdb; 0; 0; x_mid_ret; -v_steady_x];
coeff_acc_x_ret = A_acc \ b_acc_x_ret;

xd_acc_ret = coeff_acc_x_ret(1) + coeff_acc_x_ret(2)*t_acc + coeff_acc_x_ret(3)*t_acc.^2 + coeff_acc_x_ret(4)*t_acc.^3 + coeff_acc_x_ret(5)*t_acc.^4;

% Acceleration phase for y (return)
b_acc_y_ret = [ydb; 0; 0; y_mid_ret; -v_steady_y];
coeff_acc_y_ret = A_acc \ b_acc_y_ret;
yd_acc_ret = coeff_acc_y_ret(1) + coeff_acc_y_ret(2)*t_acc + coeff_acc_y_ret(3)*t_acc.^2 + coeff_acc_y_ret(4)*t_acc.^3 + coeff_acc_y_ret(5)*t_acc.^4;

% Steady-speed phase for x and y (return)
xd_steady_ret = -v_steady_x * (t_steady - T_acc) + x_mid_ret;
yd_steady_ret = -v_steady_y * (t_steady - T_acc) + y_mid_ret;

% Deceleration phase for x (return)
b_dec_x_ret = [x_mid2_ret; -v_steady_x; 0; xda; 0];
coeff_dec_x_ret = A_dec \ b_dec_x_ret;
xd_dec_ret = coeff_dec_x_ret(1) + coeff_dec_x_ret(2)*dec_time + coeff_dec_x_ret(3)*dec_time.^2 + coeff_dec_x_ret(4)*dec_time.^3 + coeff_dec_x_ret(5)*dec_time.^4;

% Deceleration phase for y (return)
b_dec_y_ret = [y_mid2_ret; -v_steady_y; 0; yda; 0];
coeff_dec_y_ret = A_dec \ b_dec_y_ret;
yd_dec_ret = coeff_dec_y_ret(1) + coeff_dec_y_ret(2)*dec_time + coeff_dec_y_ret(3)*dec_time.^2 + coeff_dec_y_ret(4)*dec_time.^3 + coeff_dec_y_ret(5)*dec_time.^4;

% Combine all phases for x and y (return)
xd_return = [xd_acc_ret, xd_steady_ret(2:end), xd_dec_ret(2:end)];
yd_return = [yd_acc_ret, yd_steady_ret(2:end), yd_dec_ret(2:end)];
zd_return = h * ones(size(xd_return));

% Concatenate forward and return motions to get full motion
xd = [xd_forward, xd_return(2:end)];
yd = [yd_forward, yd_return(2:end)];
zd = [zd_forward, zd_return(2:end)];

% Calculate velocities for concatenated trajectory
ux = [0, diff(xd)/dt];
uy = [0, diff(yd)/dt];
uz = [0, diff(zd)/dt];


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
%% ****** KINEMATIC SIMULATION - Main loop ****** 
disp('Kinematic Simulation ...'); %% 
disp(' '); %%  

%% ***** INVESRE KINEMATICS  -->  DESIRED MOTION - JOINT SPACE ***** 
%% compute the reference joint-motion vectors: 
%% {qd(k,i), i=1,...,n (num of degrees of freedom), with k=1,..., kmax,} 
%% and reference joint (angular) velocities {qd_1(k,i)} 

% reference joint-motion vectors
qd(:,1) = atan2(yd(:), xd(:)); %1st DoF
a = atan2(l(5)+l(7), l(4));
d = sqrt(l(4)^2 + (l(5) + l(7))^2); 
s1 = sin(qd(:, 1));

qd(:,3) = acos(((zd(:) - l(8)).^2 + (yd(:)./s1 - l(1)).^2 - d^2 - l(2)^2)/(2*d*l(2))) - a; %3rd DoF
s3a = sin(qd(:, 3) + a);
c3a = cos(qd(:, 3) + a);
phi = atan2(d*s3a, d*c3a + l(2));
qd(:, 2) = atan2(yd(:)./s1 - l(1), zd(:) - l(8)) - phi; %2nd DoF


% reference joint (angular) velocities

qd_1 = zeros(kmax, 3);

for k = 2:kmax;
    qd_1(k, 1) = (qd(k, 1) - qd(k-1, 1))/dt;
    qd_1(k, 2) = (qd(k, 2) - qd(k-1, 2))/dt;
    qd_1(k, 3) = (qd(k, 3) - qd(k-1, 3))/dt;
end;

%% ***** FORWARD KINEMATICS  JOINT MOTION -->  CARTESIAN POSITIONS ***** 
%%(xd1, yd1, zd1) : cartesian position of the 1st link's local reference frame 
xd1 = l(1)*cos(qd(:,1));   
yd1 = l(1)*sin(qd(:,1));
zd1 = l(8);

%%(xd2, yd2, zd2) : cartesian position of the 2nd link's local reference frame 
xd2 = xd1 + l(2)*cos(qd(:, 1)).*sin(qd(:,2));   
yd2 = yd1 + l(2)*sin(qd(:, 1)).*sin(qd(:,2));  
zd2 = zd1 + l(2)*cos(qd(:, 2));

%%(xd3, yd3, zd3) : cartesian position of the 3rd link's local reference frame 
xd3 = xd2 + l(4)*cos(qd(:, 1)).*sin(qd(:,2) + qd(:, 3));   
yd3 = yd2 +  l(4)*sin(qd(:, 1)).*sin(qd(:,2) + qd(:, 3));  
zd3 = zd2 + l(4)*cos(qd(:, 2) + qd(:, 3));

%%(xde, yde, zde) : cartesian position of the end effector's local reference frame 
xde = xd3 + (l(5) + l(7))*cos(qd(:, 1)).*cos(qd(:, 2) + qd(:, 3));   
yde = yd3 + (l(5) + l(7))*sin(qd(:, 1)).*cos(qd(:, 2) + qd(:, 3));  
zde = zd3 - (l(5) + l(7))*sin(qd(:, 2) + qd(:, 3));


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%  

%% *** SAVE and PLOT output data *** %%** use functions plot(...)  
save;  %% --> save data to 'matlab.mat' file   

%% plot desired position and speed
% 7a
fig1 = figure(1);  
hold on;
subplot(1,2,1); 
plot(t,xd, 'LineWidth', 1.5); 
ylabel('xd (cm)'); 
xlabel('time t (sec)');

subplot(1,2,2); 
plot(t,ux, 'LineWidth', 1.5, 'Color', 'r'); 
ylabel('ux (cm/s)'); 
xlabel('time t (sec)');  
hold off;
fig2 = figure(2); 
hold on;
subplot(1,2,1); 
plot(t,yd, 'LineWidth', 1.5); 
ylabel('yd (cm)'); 
xlabel('time t (sec)');

subplot(1,2,2); 
plot(t,uy, 'LineWidth', 1.5, 'Color', 'r'); 
ylabel('uy (cm/s)'); 
xlabel('time t (sec)');
hold off;

fig3 = figure(3);  
hold on;
subplot(1,2,1); 
plot(t,zd, 'LineWidth', 1.5); 
ylabel('zd (cm)'); 
xlabel('time t (sec)');

subplot(1,2,2); 
plot(t,uz, 'LineWidth', 1.5, 'Color', 'r'); 
ylabel('uz (cm/s)'); 
xlabel('time t (sec)');
hold off;
%% plot the position and the speed of every degree of freedom
% 7b

fig4 = figure(4);
hold on;
subplot(1,2,1); 
plot(t,qd(:,1), 'LineWidth', 1.5); 
ylabel('qd1 (rad)'); 
xlabel('time t (sec)');  

subplot(1,2,2); 
plot(t,qd_1(:,1), 'LineWidth', 1.5, 'Color', 'r'); 
ylabel('qd1_1(speed) (rad/s)'); 
xlabel('time t (sec)');    
hold off;

fig5 = figure(5);
hold on;
subplot(1,2,1); 
plot(t,qd(:,2), 'LineWidth', 1.5); 
ylabel('qd2 (rad)'); 
xlabel('time t (sec)');  

subplot(1,2,2); 
plot(t,qd_1(:,2), 'LineWidth', 1.5, 'Color', 'r'); 
ylabel('qd2_1(speed) (rad/s)'); 
xlabel('time t (sec)');
hold off;

fig6 = figure(6);
hold on;
subplot(1,2,1); 
plot(t,qd(:,3), 'LineWidth', 1.5); 
ylabel('qd3 (rad)'); 
xlabel('time t (sec)');  

subplot(1,2,2); 
plot(t,qd_1(:,3), 'LineWidth', 1.5, 'Color', 'r'); 
ylabel('qd3_1(speed) (rad/s)'); 
xlabel('time t (sec)');
hold off;
%%*** stick diagram --> animate robot motion ... (**optional**) 
%% within a for (or while) loop, use periodic plot(...) functions to draw the geometry (current pos)  
%% of the robot, and thus animate its motion ...
% 7c

% animation that holds on the plot previous states of the robot
fig7 = figure(7); 
cla;
hold on;
axis([0 50 0 100 0 100]) %%set xyz plot axes 
axis on 
hold on 
grid on
xlabel('x (cm)'); 
ylabel('y (cm)');
zlabel('z (cm)');
view(3);


plot3(xd,yd, zd,'rs');

dtk=1000; %% plot robot position every dtk samples, to animate its motion 
plot3([0],[0],[0], 'o');

for tk=1:dtk:kmax;    %%% 	
   
   pause(0.1);	%% pause motion to view successive robot configurations    
   plot3([0,xd1(tk)],[0,yd1(tk)], [0, zd1], 'LineWidth', 1.5);					
   plot3([xd1(tk)],[yd1(tk)], [zd1], 'o');    
   plot3([xd1(tk),xd2(tk)],[yd1(tk),yd2(tk)], [zd1, zd2(tk)], 'LineWidth', 1.5);	
   plot3([xd2(tk)],[yd2(tk)], [zd2(tk)], 'y*');    
   plot3([xd2(tk),xd3(tk)],[yd2(tk),yd3(tk)], [zd2(tk), zd3(tk)], 'LineWidth', 1.5);	
   plot3([xd3(tk),xde(tk)],[yd3(tk),yde(tk)], [zd3(tk), zde(tk)], 'LineWidth', 1.5);	
   plot3([xde(tk)],[yde(tk)], [zde(tk)], 'o');  

   
   if tk == round(kmax/2)
       pause(2);
       cla;
       plot3(xd,yd, zd,'rs');
   end
   
end
hold off;

% animation of the movement of the robot
fig8 = figure(8); 
cla;
hold on;
axis([0 50 0 100 0 100]) %%set xyz plot axes 
axis on 
hold on 
grid on
xlabel('x (cm)'); 
ylabel('y (cm)');
zlabel('z (cm)');
view(3);


plot3(xd,yd, zd,'rs');

dtk=100; %% plot robot position every dtk samples, to animate its motion 
plot3([0],[0],[0], 'o');

for tk=1:dtk:kmax;    %%% 	
   
   pause(0.1);	%% pause motion to view successive robot configurations    
   cla;
   plot3(xd,yd, zd,'rs');
   plot3([0,xd1(tk)],[0,yd1(tk)], [0, zd1], 'LineWidth', 1.5);					
   plot3([xd1(tk)],[yd1(tk)], [zd1], 'o');    
   plot3([xd1(tk),xd2(tk)],[yd1(tk),yd2(tk)], [zd1, zd2(tk)], 'LineWidth', 1.5);	
   plot3([xd2(tk)],[yd2(tk)], [zd2(tk)], 'y*');    
   plot3([xd2(tk),xd3(tk)],[yd2(tk),yd3(tk)], [zd2(tk), zd3(tk)], 'LineWidth', 1.5);	
   plot3([xd3(tk),xde(tk)],[yd3(tk),yde(tk)], [zd3(tk), zde(tk)], 'LineWidth', 1.5);	
   plot3([xde(tk)],[yde(tk)], [zde(tk)], 'o');  
   
end
hold off;