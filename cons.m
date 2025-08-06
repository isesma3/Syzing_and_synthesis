classdef cons
    properties (Constant)
        % General performance constants
        K_TSFC = 0.64;          % Thrust specific fuel consumption constant
        CL_MAX = 2;             % Maximum lift coefficient (CL)
        K_TO = 1.2;             % Takeoff constant (empirical factor)

        % Standard atmospheric constants at sea level
        TEMP_SL = 288.15;       % Temperature at sea level [K]
        SOUND_SL = 340.2941;    % Speed of sound at sea level [m/s]
        PRESS_SL = 101325;      % Pressure at sea level [Pa]
        DENS_SL = 1.225;        % Air density at sea level [kg/m^3]

        % Gravitational constant
        GRAV = 9.8066499;       % Acceleration due to gravity [m/s^2]

        % Drag model coefficients
        K1 = 0.0556;            % Coefficient related to induced drag
        K2 = -0.0197;           % Coefficient related to drag characteristics
        CDR = 0.01;             % Parasitic drag coefficient

        % Ground and friction constants
        MU_FRIC = 0.03;         % Ground friction coefficient during takeoff

        % Climb performance
        CLIMB_HEI = 35;         % Climb height in the initial phase of takeoff [ft]
        ROT_TIME = 3;           % Rotation time during takeoff [s]
        
        % Weight and load constants
        K_WE = 1.15;            % Weight estimation factor
        K_LD = 1.2;             % Load factor for landing
        V_LD = 135;             % Landing speed [kts]
        
        % Second segment climb performance requirements
        SEC_SEG_THR_RAT = 1.15; % Thrust-to-weight ratio for second segment climb
        SEC_SEG_WEI_RAT = 0.995;% Weight ratio for second segment climb (accounting for fuel burn)
        SEC_SEG_EFF = 20;       % Climb gradient efficiency in second segment climb [%]
    end
end
