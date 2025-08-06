classdef ExtFunctions
    % ExtFunctions: This class defines various external functions related to aircraft performance,
    % such as thrust-specific fuel consumption (TSFC), thrust lapse ratio, parasitic drag, drag coefficient,
    % dynamic pressure, and other key aerodynamic properties.

    properties
        mach     % Mach number
        altitude % Altitude [m]
    end

    methods
        % Constructor method to initialize the External functions
        function obj = ExtFunctions(mach, altitude)
            % Initialize Mach number and altitude for the object
            obj.mach = mach;
            obj.altitude = altitude;
        end

        % Thrust-Specific Fuel Consumption (TSFC) method
        function tsfc = tsfc(obj)
            % Calculate the thrust-specific fuel consumption (TSFC) based on altitude and Mach number
            % Outputs:
            %   tsfc - TSFC value [1/h]
            
            tRatio = atmosisa(obj.altitude) / cons.TEMP_SL;    % Temperature ratio relative to sea level
            tsfc = cons.K_TSFC .* (0.45 + 0.54 .* obj.mach) .* sqrt(tRatio);  % TSFC calculation
        end

        % Thrust-lapse ratio method
        function alpha = thurst_laps(obj)
            % Calculate the thrust-lapse ratio, which represents how much thrust is lost due to altitude and Mach number
            % Outputs:
            %   alpha - Thrust-lapse ratio
            
            [~, ~, press] = atmosisa(obj.altitude);  % Get atmospheric pressure at altitude
            pRatio = press / cons.PRESS_SL;          % Pressure ratio relative to sea level
            alpha = (0.568 + 0.25 .* (1.2 - obj.mach).^3) .* pRatio.^0.6;  % Thrust-lapse ratio calculation
        end

        % Parasitic drag coefficient method
        function Cd0 = paras_drag(obj)
            % Calculate the parasitic drag coefficient, which accounts for drag not related to lift
            % Outputs:
            %   Cd0 - Parasitic drag coefficient
            
            Cd0 = 0.0311 * (1 ./ sqrt(1 - obj.mach.^2) - 1.273).^2 - 0.0027 ./ sqrt(1 - obj.mach.^2) ...
                + 7.86 * 1E-8 * obj.altitude * 3.28048 + 0.0215;  % Parasitic drag formula
        end

        % Total drag coefficient method
        function Cd = drag_coef(obj, liftCoef)
            % Calculate the total drag coefficient, which includes parasitic drag and induced drag due to lift
            % Inputs:
            %   liftCoef - Lift coefficient (CL)
            % Outputs:
            %   Cd - Total drag coefficient
            
            Cd = paras_drag(obj) + cons.K1 * liftCoef^2 + cons.K2 * liftCoef;  % Total drag coefficient
        end

        % Xi function method
        function xi = xi(obj, liftCoef)
            % Calculate the Xi function, which is used in various aerodynamic calculations
            % Inputs:
            %   liftCoef - Lift coefficient (CL)
            % Outputs:
            %   xi - Xi function value
            
            xi = drag_coef(obj, liftCoef) + cons.CDR - cons.MU_FRIC * liftCoef;  % Xi calculation
        end

        % Dynamic pressure method
        function q = dyn_press(obj)
            % Calculate the dynamic pressure based on Mach number and altitude
            % Outputs:
            %   q - Dynamic pressure [Pa]
            
            [~, sound, ~, dens] = atmosisa(obj.altitude);  % Get atmospheric density and speed of sound
            speed = obj.mach * sound;                     % Calculate speed from Mach number
            q = 1 / 2 * dens * speed.^2;                  % Dynamic pressure formula
        end

        % Mach vector method
        function mach = mach_vec(~, wsr, beta)
            % Calculate the Mach number based on wing loading (WSR) and weight fraction (beta)
            % Outputs:
            %   mach - Mach number
            
            mach = sqrt(2 / cons.DENS_SL * wsr * beta) * cons.K_TO / cons.CL_MAX/ cons.SOUND_SL;  % Mach number calculation
        end

    end
end
