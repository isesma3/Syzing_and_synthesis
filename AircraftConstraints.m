classdef AircraftConstraints
    % AircraftConstraints: This class defines the various constraints that are used in aircraft performance analysis.
    % It includes methods to calculate constraints for takeoff, climb, acceleration, cruise, approach, loiter, and landing,
    % along with other key constraints like second segment climb, service ceiling, and banked turns.

    properties (Constant)
        % Wing-loading restriction (WSR) vector to evaluate constraints. It is based on gravity and spans a range of values.
        wsr = linspace(100, 800, 1000)*cons.GRAV;
    end

    methods

        % Takeoff constraint
        function twrTakeoff = takeoff(obj, beta, RoC, dist)
            % Calculate the thrust-to-weight ratio (TWR) for takeoff.
            % Inputs:
            %   beta - Weight fraction
            %   RoC - Rate of climb [ft/min]
            %   dist - Takeoff distance [ft]
            
            % Calculate mach vector and related parameters based on WSR and beta
            mach = ExtFunctions(0, 0).mach_vec(obj.wsr, beta);
            alpha = ExtFunctions(mach, 0).thurst_laps();        % Thrust lapse based on mach
            takeoffSpeed = mach * cons.SOUND_SL;                % Takeoff speed [m/s]
            xi = ExtFunctions(mach, 0).xi(cons.CL_MAX);         % Function of lift coefficient and drag
            
            % Convert takeoff distance to meters and calculate relevant distances
            dist = convlength(dist, 'ft', 'm');
            rotDist = cons.ROT_TIME * takeoffSpeed;             % Rotation distance based on rotation time
            climbAngle = asin(1./mach/cons.SOUND_SL*convvel(RoC, 'ft/min', 'm/s')); % Climb angle
            transHeight = cons.K_TO^2*(1 - cos(climbAngle))/cons.GRAV/(0.8*cons.K_TO^2 - 1).*takeoffSpeed.^2; % Transition height
            obsDist = (cons.CLIMB_HEI - transHeight) / tan(climbAngle);  % Obstacle distance
            groundDist = dist - rotDist - obsDist;              % Ground run distance
            
            % Calculate thrust-to-weight ratio for takeoff
            twrDenom = cons.CL_MAX/cons.K_TO^2*(1 - exp(-groundDist.*cons.DENS_SL*cons.GRAV.*xi/beta./obj.wsr));
            twrTakeoff = beta./alpha.*(cons.MU_FRIC + xi./twrDenom);
        end

        % Climb constraint -- Constant KEAS (Knots Equivalent Air Speed)
        function twrClimbKeas = climb_keas(obj, beta, keas, initAlt, finalAlt, RoC)
            % Calculate the thrust-to-weight ratio (TWR) for climb at constant KEAS.
            % Inputs:
            %   beta - Weight fraction
            %   keas - Airspeed [kts]
            %   initAlt, finalAlt - Initial and final altitudes [ft]
            %   RoC - Rate of climb [ft/min]
            
            % Calculate average speed and mach at the midpoint of the climb
            avAlt = (finalAlt + initAlt)/2;
            [~, soundAv, ~, densAv] = atmosisa(convlength(avAlt, 'ft', 'm'));
            avSpeed = convvel(keas, 'kts', 'm/s') * sqrt(cons.DENS_SL/densAv);  % Average speed [m/s]
            avMach = avSpeed/soundAv;                                           % Average mach number
            RoC = convvel(RoC, 'ft/min', 'm/s');                                % Convert RoC to m/s
            
            % Speed change and climb time
            altChange = convlength(finalAlt - initAlt, 'ft', 'm');
            climbTime = altChange / RoC;                                        % Time for climb
            [~, ~, ~, densIni] = atmosisa(convlength(initAlt, 'ft', 'm'));
            [~, ~, ~, densFin] = atmosisa(convlength(finalAlt, 'ft', 'm'));
            initSpeed = convvel(keas, 'kts', 'm/s') * sqrt(cons.DENS_SL/densIni); % Initial speed
            finalSpeed = convvel(keas, 'kts', 'm/s') * sqrt(cons.DENS_SL/densFin); % Final speed
            accel = (finalSpeed - initSpeed) / climbTime;                       % Acceleration during climb
            
            % Obtain mach functions and calculate TWR for climb at constant KEAS
            alpha = ExtFunctions(avMach, convlength(avAlt, 'ft', 'm')).thurst_laps();
            q = ExtFunctions(avMach, convlength(avAlt, 'ft', 'm')).dyn_press(); % Dynamic pressure
            cd0 = ExtFunctions(avMach, convlength(avAlt, 'ft', 'm')).paras_drag(); % Parasite drag
            
            twrClimbKeas = beta./alpha.*(cons.K1*beta./q.*obj.wsr + cons.K2 + cd0.*q./beta./obj.wsr ...
                + 1./avSpeed*RoC + accel/cons.GRAV);
        end

        % Climb constraint -- Constant Mach
        function twrClimbMach = climb_mach(obj, beta, mach, initAlt, finalAlt, RoC)
            % Calculate the thrust-to-weight ratio (TWR) for climb at constant Mach.
            % Inputs:
            %   beta - Weight fraction
            %   mach - Mach number
            %   initAlt, finalAlt - Initial and final altitudes [ft]
            %   RoC - Rate of climb [ft/min]
            
            % Calculate average speed and mach for climb
            avAlt = (finalAlt + initAlt)/2;
            [~, sound, ~, ~] = atmosisa(convlength(avAlt, 'ft', 'm'));
            avSpeed = mach * sound;                          % Average speed for climb
            RoC = convvel(RoC, 'ft/min', 'm/s');             % Convert RoC to m/s
            
            % Speed change and climb time
            altChange = convlength(finalAlt - initAlt, 'ft', 'm');
            climbTime = altChange / RoC;                     % Time for climb
            [~, soundIni, ~, ~] = atmosisa(convlength(initAlt, 'ft', 'm'));
            [~, soundFin, ~, ~] = atmosisa(convlength(finalAlt, 'ft', 'm'));
            initSpeed = mach * soundIni;                     % Initial speed
            finalSpeed = mach * soundFin;                    % Final speed
            
            % Obtain mach functions and calculate TWR for climb at constant Mach
            alpha = ExtFunctions(mach, convlength(avAlt, 'ft', 'm')).thurst_laps();
            q = ExtFunctions(mach, convlength(avAlt, 'ft', 'm')).dyn_press(); % Dynamic pressure
            cd0 = ExtFunctions(mach, convlength(avAlt, 'ft', 'm')).paras_drag(); % Parasite drag
            
            twrClimbMach = beta./alpha.*(cons.K1*beta./q.*obj.wsr + cons.K2 + cd0.*q./beta./obj.wsr ...
                + 1./avSpeed*(RoC + ((finalSpeed - initSpeed)^2/cons.GRAV/2)/climbTime));
        end

        % Acceleration constraint
        function twrAccel = accel(obj, beta, initSpeed, finalSpeed, time, altitude)
            % Calculate the thrust-to-weight ratio (TWR) for acceleration.
            % Inputs:
            %   beta - Weight fraction
            %   initSpeed, finalSpeed - Initial and final speeds [kts]
            %   time - Duration of acceleration [s]
            %   altitude - Altitude [ft]
            
            % Average speed and mach during acceleration
            [~, sound, ~, ~] = atmosisa(convlength(altitude, 'ft', 'm'));
            avSpeed = convvel((finalSpeed + initSpeed) / 2, 'kts', 'm/s');  % Average speed
            avMach = avSpeed / sound;                                       % Average mach number
            accel = convvel((finalSpeed - initSpeed) / time, 'kts', 'm/s'); % Acceleration
            
            % Obtain mach functions and calculate TWR for acceleration
            alpha = ExtFunctions(avMach, convlength(altitude, 'ft', 'm')).thurst_laps();
            q = ExtFunctions(avMach, convlength(altitude, 'ft', 'm')).dyn_press(); % Dynamic pressure
            cd0 = ExtFunctions(avMach, convlength(altitude, 'ft', 'm')).paras_drag(); % Parasite drag
            
            twrAccel = beta/alpha*(cons.K1*beta/q.*obj.wsr + cons.K2 + cd0*q/beta./obj.wsr + 1/cons.GRAV*accel);
        end

        % Cruise constraint
        function twrCruise = cruise(obj, beta, mach, altitude)
            % Calculate the thrust-to-weight ratio (TWR) for cruise.
            % Inputs:
            %   beta - Weight fraction
            %   mach - Mach number
            %   altitude - Altitude [ft]
            
            % Convert altitude to meters and obtain mach functions
            altitude = convlength(altitude, 'ft', 'm');
            alpha = ExtFunctions(mach, altitude).thurst_laps();             % Thrust lapse
            q = ExtFunctions(mach, altitude).dyn_press();                   % Dynamic pressure
            cd0 = ExtFunctions(mach, altitude).paras_drag();                % Parasite drag
            
            % Calculate TWR for cruise
            twrCruise = beta./alpha.*(q./beta./obj.wsr.*(cons.K1.*(beta./q.*obj.wsr).^2 + cons.K2*beta./q.*obj.wsr + cd0));
        end

        % Approach constraint
        function twrAppr = approach(obj, beta, keas, initAlt, finalAlt, angle)
            % Calculate the thrust-to-weight ratio (TWR) for approach.
            % Inputs:
            %   beta - Weight fraction
            %   keas - Airspeed [kts]
            %   initAlt, finalAlt - Initial and final altitudes [ft]
            %   angle - Approach angle [degrees]
            
            % Calculate the rate of descent using the approach angle
            avAlt = (initAlt + finalAlt) / 2;
            [~, ~, ~, densAv] = atmosisa(convlength(avAlt, 'ft', 'm'));
            avSpeed = convvel(keas, 'kts', 'ft/min') * sqrt(cons.DENS_SL / densAv); % Average speed
            RoC = avSpeed * sin(deg2rad(angle));                                 % Rate of climb/descent
            
            % Calculate TWR for approach using the climb_keas method
            twrAppr = climb_keas(obj, beta, keas, initAlt, finalAlt, RoC);
        end

        % Loiter constraint
        function twrLoit = loit(obj, beta, initKeas, altitude)
            % Calculate the thrust-to-weight ratio (TWR) for loiter.
            % Inputs:
            %   beta - Weight fraction
            %   initKeas - Initial airspeed [kts]
            %   altitude - Altitude [ft]
            
            % Calculate speed and mach for loiter
            [~, sound, ~, dens] = atmosisa(convlength(altitude, 'ft', 'm'));
            initSpeed = convvel(initKeas * sqrt(cons.DENS_SL / dens), 'kts', 'm/s');
            initMach = initSpeed / sound;
            
            % Optimum configuration for maximum endurance
            cd0 = ExtFunctions(initMach, atmosisa(convlength(altitude, 'ft', 'm'))).paras_drag();
            liftCoeff = sqrt(cd0 / cons.K1);                     % Optimum lift coefficient
            optSpeed = sqrt(2 * beta * obj.wsr / liftCoeff / dens); % Optimum speed
            optMach = optSpeed / sound;                         % Optimum Mach number
            
            % Calculate TWR for loiter using the cruise method
            twrLoit = cruise(obj, beta, optMach, altitude);
        end

        % Land constraint
        function wsrLand = land(~, beta)
            % Calculate the wing-loading restriction (WSR) for landing.
            % Inputs:
            %   beta - Weight fraction
            
            % Landing speed and WSR calculation
            landSpeed = convvel(cons.V_LD, 'kts', 'm/s');               % Landing speed [m/s]
            wsrLand = cons.DENS_SL * (landSpeed / cons.K_LD)^2 * cons.CL_MAX / beta / 2 / cons.GRAV;
        end

        % Second segment climb constraint
        function twrSecSegm = second_segment(~, engNum, climbRat)
            % Calculate the thrust-to-weight ratio (TWR) for second segment climb.
            % Inputs:
            %   engNum - Number of engines
            %   climbRat - Climb gradient ratio [%]
            
            angle = atan2(climbRat, 100);       % Calculate the climb angle
            aerEff = cons.SEC_SEG_EFF;          % Aerodynamic efficiency for second segment climb
            twrSecSegm = cons.SEC_SEG_THR_RAT * cons.SEC_SEG_WEI_RAT * engNum / (engNum - 1) * (1 / aerEff + angle);
        end

        % Service ceiling constraint
        function twrCeil = serv_ceil(obj, beta, mach, altitude, RoC)
            % Calculate the thrust-to-weight ratio (TWR) for service ceiling.
            % Inputs:
            %   beta - Weight fraction
            %   mach - Mach number
            %   altitude - Altitude [ft]
            %   RoC - Rate of climb [ft/min]
            
            % Calculate speed and mach for service ceiling
            [~, sound, ~, ~] = atmosisa(convlength(altitude, 'ft', 'm'));
            RoC = convvel(RoC, 'ft/min', 'm/s');                     % Convert RoC to m/s
            speed = mach * sound;                                    % Speed for service ceiling
            
            % Obtain mach functions and calculate TWR for service ceiling
            alpha = ExtFunctions(mach, convlength(altitude, 'ft', 'm')).thurst_laps();
            q = ExtFunctions(mach, convlength(altitude, 'ft', 'm')).dyn_press(); % Dynamic pressure
            cd0 = ExtFunctions(mach, convlength(altitude, 'ft', 'm')).paras_drag(); % Parasite drag
            
            twrCeil = beta / alpha * (cons.K1 * beta / q * obj.wsr + cons.K2 + cd0 * q / beta ./ obj.wsr + 1 / speed * RoC);
        end

        % Banked turn constraint
        function twrBank = bank_turn(obj, beta, pitch, mach, altitude)
            % Calculate the thrust-to-weight ratio (TWR) for a banked turn.
            % Inputs:
            %   beta - Weight fraction
            %   pitch - Bank angle [degrees]
            %   mach - Mach number
            %   altitude - Altitude [ft]
            
            % Load factor based on bank angle
            loadFact = 1 / cos(deg2rad(pitch));
            
            % Obtain mach functions and calculate TWR for banked turn
            alpha = ExtFunctions(mach, convlength(altitude, 'ft', 'm')).thurst_laps();
            q = ExtFunctions(mach, convlength(altitude, 'ft', 'm')).dyn_press(); % Dynamic pressure
            cd0 = ExtFunctions(mach, convlength(altitude, 'ft', 'm')).paras_drag(); % Parasite drag
            
            twrBank = beta / alpha * (cons.K1 * loadFact^2 * beta / q * obj.wsr + cons.K2 * loadFact + cd0 * q / beta ./ obj.wsr);
        end

    end
end
