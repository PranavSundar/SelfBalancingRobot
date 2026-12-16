if ~exist('m_add','var'),  m_add  = 0.0;  end   % added test mass on the M6 bolt [kg] (0 / 0.1 / 0.2)
if ~exist('duty_lim','var'), duty_lim = 1.0; end % PWM duty-cycle limit [-] (0.50 / 0.75 / 1.00)

g        = 9.81;      % gravity [m/s^2]
r        = 0.0325;    % wheel radius, 65 mm wheel [m]
m_low    = 0.380;     % lower assembly: motors, bottom plate, L298N, tubes [kg] (EST - weigh)
z_low    = 0.065;     % lower assembly COM height above floor [m] (CAD)
m_top    = 0.226;     % upper assembly: battery, Uno, IMU, top plate [kg] (EST - weigh)
z_top    = 0.128;     % upper assembly COM height above floor [m] (CAD)
I_extra  = 0.0004;    % component inertia about own COMs [kg m^2] (EST)
m_w      = 0.080;     % both wheels [kg] (EST)
z_add    = z_top;     % added mass sits at the top-plate level [m]

R_a      = 8.0;       % armature resistance [ohm] (EST - measure with multimeter)
k_m      = 0.31;      % output-shaft torque/back-EMF constant [N m/A = V s/rad] (EST)
eta      = 0.70;      % gearbox efficiency [-] (EST)
N_g      = 17.0;      % gear ratio [-] (EST - check motor listing)
J_r      = 1.0e-6;    % rotor inertia [kg m^2] (EST)

V_bat    = 11.1;      % 3S LiPo nominal [V]
V_drop   = 2.0;       % L298N H-bridge drop [V]
V_full   = V_bat - V_drop;     % motor voltage at 100 % duty [V]
V_max    = duty_lim * V_full;  % saturation set by duty limit [V]

Ts       = 0.005;     % controller sample time, 200 Hz loop [s]
n_delay  = 1;         % computation/actuation delay [samples]

%% Derived quantities
m_b  = m_low + m_top + m_add;                                 % body mass [kg]
z_c  = (m_low*z_low + m_top*z_top + m_add*z_add)/m_b;         % body COM height [m]
l    = z_c - r;                                               % axle-to-COM distance [m]
I_b  = m_low*(z_low-z_c)^2 + m_top*(z_top-z_c)^2 + m_add*(z_add-z_c)^2 + I_extra; % body inertia about COM [kg m^2]
M_w  = m_w + 2*J_r*N_g^2/r^2;                                 % wheel + reflected rotor mass [kg]
a_m  = eta*k_m/R_a;                                           % torque per volt, one motor [N m/V]
b_m  = eta*k_m^2/R_a;                                         % back-EMF damping, one motor [N m s/rad]

Mm = [M_w+m_b, m_b*l; m_b*l, I_b+m_b*l^2];
Rx = [0, -2*b_m/r^2, 0, 2*b_m/r; 0, 2*b_m/r, m_b*g*l, -2*b_m];
Ru = [2*a_m/r; -2*a_m];
tmp = Mm\Rx;  tmpu = Mm\Ru;
A = [0 1 0 0; tmp(1,:); 0 0 0 1; tmp(2,:)];
B = [0; tmpu(1); 0; tmpu(2)];
C = eye(4);  D = zeros(4,1);

%% Cascade PID gains (inner tilt PID, outer wheel-speed PI)
Kp_t = 30;     % tilt proportional [V/rad]
Ki_t = 5;      % tilt integral [V/(rad s)]
Kd_t = 2.5;    % tilt derivative [V s/rad]
Kp_v = 0.67;   % speed proportional [rad/(m/s)]
Ki_v = 0.10;   % speed integral [rad/m]
v_ref = 0;     % wheel-speed setpoint [m/s]

%% Test conditions
theta0   = deg2rad(10);   % initial tilt [rad]
th_off   = 0;             % IMU mounting offset [rad]
push_t   = 5;             % time of push disturbance [s]
push_F   = 2.0;           % push force on body [N] applied for push_dt
push_dt  = 0.1;           % [s]
T_end    = 10;            % simulation length [s]


h_imu      = 0.1035;          
alpha_cf   = 0.98;            
cpr        = 374;             
d_count    = 2*pi*r/cpr;      
N_win      = 10;              
a_vf       = 0.7;             
th_off_deg = 0.7;             
gyro_bias  = 0.15;            
gyro_sig   = 0.10;            
acc_sig    = 0.004;           
vib_g      = 0.03;            
R_int      = 0.10;            
V_db       = 1.0;             
V_comp     = 0.8;             
noise_seed = [11 12 13 14 15];
