
J_load    = J_r*N_g^2 + 0.5*(m_w/2)*r^2;   % reflected rotor + one wheel [kg m^2]
c_swing   = 0.002;                         % swing-test joint damping [N m s/rad] (EST)
t_m__ = (0:0.01:12)';  pwm_m__ = zeros(size(t_m__));
pwm_m__(t_m__>=1 & t_m__<4) = floor(60*(t_m__(t_m__>=1 & t_m__<4)-1)/3);   % slow ramp (deadband)
lv__ = [4 100; 5 150; 6 200; 7 255; 8 0; 9 -150; 10 -255; 11 0];           % PWM steps
for k__ = 1:size(lv__,1), pwm_m__(t_m__>=lv__(k__,1) & t_m__<lv__(k__,1)+1) = lv__(k__,2); end
pwm_in    = timeseries(pwm_m__, t_m__);    % PWM command for the motor step test
t_stop_m  = 12;                            % motor test length [s]
theta_sw0 = deg2rad(20);                   % swing release angle [rad]
w_sw0     = 0;                             % swing release rate [rad/s]
t_stop_s  = 11;                            % swing test length [s]
clear t_m__ pwm_m__ lv__ k__
