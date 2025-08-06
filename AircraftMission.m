classdef AircraftMission
    % AircraftMission: This class defines the various phases of an aircraft mission, including takeoff, climb, cruise, 
    % approach, and landing. It also includes methods for calculating fuel consumption and weight fractions (betas) 
    % for each phase.

    properties
        twr     % Thrust-to-weight ratio
        wsr     % Wing loading
        weightGuess     % Initial guess for aircraft weight
    end

    methods
        % Constructor method to initialize the mission parameters
        function obj = AircraftMission(twr, wsr, weightGuess)
            % Initialize the thrust-to-weight ratio, wing loading, and initial weight guess for the mission
            obj.twr = twr;
            obj.wsr = wsr;
            obj.weightGuess = weightGuess;
        end

        % Takeoff speed calculation method
        function vTO = take_off_speed(obj)
            % Calculate takeoff speed using wing loading and maximum lift coefficient (CL_MAX)
            vTO = sqrt(2 * obj.wsr * cons.GRAV / cons.DENS_SL / cons.CL_MAX) * cons.K_TO;
        end

        % Taxi phase method
        function betaTaxi = taxi(obj, time, beta)
            % Calculate fuel consumption during taxi phase
            machTO = take_off_speed(obj) / cons.SOUND_SL;    % Mach number during taxi
            funcs = ExtFunctions(machTO, 0);                 % External functions for thrust lapse and TSFC
            
            thrustSL = obj.twr * obj.weightGuess;            % Thrust at sea level
            thurstTO = thrustSL * funcs.thurst_laps();       % Thrust for taxiing
            takeoffFlowRate = funcs.tsfc() * thurstTO;       % Fuel flow rate during takeoff
            taxiFlowRate = 0.1 * takeoffFlowRate;            % Taxi fuel flow rate (assumed 10% of takeoff)
            
            piTaxi = 1 - taxiFlowRate / obj.weightGuess * time / 60;  % Fuel fraction for taxi
            betaTaxi = piTaxi * beta;                        % Update beta after taxi phase
        end

        % Takeoff phase method
        function betaTO = takeoff(obj, RoC, dist, beta)
            % Calculate fuel consumption during takeoff
            % Inputs:
            %   RoC - Rate of climb [ft/min]
            %   dist - Distance for takeoff [ft]
            %   beta - Weight fraction

            % Climb time to specified height
            tClimb = cons.CLIMB_HEI / RoC * 60;               % Time to climb to 35 ft
            
            % Acceleration phase
            accDist = dist * 0.3048 - take_off_speed(obj) * tClimb;  % Remaining distance after climb
            acc = take_off_speed(obj)^2 / accDist / 2;         % Acceleration required
            accTime = take_off_speed(obj) / acc;               % Time required for acceleration
            
            iterTime = linspace(0, accTime, 30);               % Time steps for iteration
            iTime = length(iterTime);                          % Number of iterations

            for i = 2:iTime
                % Update mach number during acceleration
                machAcc = acc / cons.SOUND_SL * iterTime(i);
                funcs = ExtFunctions(machAcc, 0);              % External functions for thrust lapse and TSFC
                
                u = (funcs.xi(cons.CL_MAX) * funcs.dyn_press() / beta * 1 / obj.wsr / cons.GRAV ...
                    + cons.MU_FRIC) * beta / funcs.thurst_laps() * 1 / obj.twr;  % Intermediate variable
                tsfcAcc = funcs.tsfc();                        % Thrust specific fuel consumption
                
                piAcc = exp(- tsfcAcc / (1 - u) * machAcc * cons.SOUND_SL / cons.GRAV / 3600);  % Fuel fraction
                beta = piAcc * beta;                           % Update beta for next iteration
            end

            betaAcc = beta;                                    % Beta after acceleration phase

            % Rotation phase
            piRot = 1 - tsfcAcc * funcs.thurst_laps() / betaAcc * obj.twr * cons.ROT_TIME / 3600;  % Fuel fraction for rotation
            betaRot = piRot * betaAcc;

            % Takeoff climb phase
            piTOClimb = 1 + tsfcAcc / betaRot / obj.weightGuess * tClimb / 3600;  % Fuel fraction for climb
            betaTOClimb = piTOClimb * betaRot;

            betaTO = betaTOClimb;                              % Final beta after takeoff
        end

        % Climb phase method (constant KEAS)
        function betaKeasClimb = climb_keas(obj, beta, initHeight, finalHeight, RoC, keas)
            % Calculate fuel consumption during climb at constant KEAS
            % Inputs:
            %   initHeight, finalHeight - Initial and final altitude [ft]
            %   RoC - Rate of climb [ft/min]
            %   keas - Knots Equivalent Airspeed [kts]
            
            vecAltit = linspace(initHeight, finalHeight, 10000);  % Altitude vector

            % Obtain atmospheric parameters and mach number
            [~, sound, ~, dens] = atmosisa(vecAltit * 0.3048);
            machVec = keas * sqrt(cons.DENS_SL ./ dens) ./ sound * 0.514444;

            funcs = ExtFunctions(machVec, vecAltit * 0.3048);     % External functions for thrust lapse and TSFC

            % Calculate delta weight due to fuel consumption during climb
            deltaWeight = trapz(vecAltit, -funcs.tsfc() .* funcs.thurst_laps() * obj.twr * obj.weightGuess / RoC / 60);
            piKeasClimb = 1 + deltaWeight / obj.weightGuess / beta;  % Fuel fraction for climb
            betaKeasClimb = piKeasClimb * beta;                    % Updated beta after climb
        end

        % Acceleration phase method
        function betaAcc = acc(obj, beta, initSpeed, finalSpeed, altitude)
            % Calculate fuel consumption during acceleration phase
            % Inputs:
            %   initSpeed, finalSpeed - Initial and final speeds [kts]
            %   altitude - Altitude [ft]

            % Obtain atmospheric parameters and mach number for initial and final speeds
            [~, sound, ~, dens] = atmosisa(altitude * 0.3048);
            initMach = initSpeed * sqrt(cons.DENS_SL / dens) / sound * 0.514444;
            finalMach = finalSpeed * sqrt(cons.DENS_SL / dens) / sound * 0.514444;
            machVec = linspace(initMach, finalMach, 10000);

            funcs = ExtFunctions(machVec, altitude * 0.3048);      % External functions for thrust lapse and TSFC

            % Calculate delta weight due to fuel consumption during acceleration
            deltaWeight = trapz(machVec, -funcs.tsfc() .* funcs.thurst_laps() * obj.twr * obj.weightGuess);
            piAcc = 1 + deltaWeight / obj.weightGuess / beta;      % Fuel fraction for acceleration
            betaAcc = piAcc * beta;                                % Updated beta after acceleration
        end

        % Climb phase method (constant Mach)
        function betaMachClimb = climb_mach(obj, beta, initHeight, finalHeight, RoC, mach)
            % Calculate fuel consumption during climb at constant Mach
            % Inputs:
            %   initHeight, finalHeight - Initial and final altitude [ft]
            %   RoC - Rate of climb [ft/min]
            %   mach - Mach number
            
            vecAltit = linspace(initHeight, finalHeight, 10000);   % Altitude vector

            funcs = ExtFunctions(mach, vecAltit * 0.3048);         % External functions for thrust lapse and TSFC

            % Calculate delta weight due to fuel consumption during climb
            deltaWeight = trapz(vecAltit, -funcs.tsfc() .* funcs.thurst_laps() * obj.twr * obj.weightGuess / RoC / 60);
            piMachClimb = 1 + deltaWeight / obj.weightGuess / beta;  % Fuel fraction for climb
            betaMachClimb = piMachClimb * beta;                    % Updated beta after climb
        end

        % Cruise phase method
        function betaCruise = cruise(~, beta, range, mach, altitude)
            % Calculate fuel consumption during cruise phase
            % Inputs:
            %   range - Range to travel [nm]
            %   mach - Mach number
            %   altitude - Altitude [ft]

            range = range * 1852;     % Convert range to meters

            [~, sound, ~, ~] = atmosisa(convlength(altitude, 'ft', 'm'));  % Atmospheric parameters at altitude
            funcs = ExtFunctions(mach, convlength(altitude, 'ft', 'm'));   % External functions for thrust lapse and TSFC

            speed = mach * sound;                          % Cruise speed [m/s]
            maxEffic = sqrt(funcs.paras_drag() / cons.K1) / funcs.drag_coef(sqrt(funcs.paras_drag() / cons.K1));  % Maximum efficiency

            % Fuel fraction for cruise using Breguet equation
            piCruise = exp(-range * funcs.tsfc() / speed / maxEffic / 3600);
            betaCruise = piCruise * beta;                  % Updated beta after cruise
        end

        % Descent phase method
        function betaDescent = descent(~, beta)
            % No fuel consumption during descent phase
            betaDescent = beta;  % Beta remains unchanged
        end

        % Deceleration phase method
        function betaDeccel = deccel(~, beta)
            % No fuel consumption during deceleration phase
            betaDeccel = beta;   % Beta remains unchanged
        end

        % Approach phase method
        function betaAppr = approach(obj, beta, angle, keas, altitude)
            % Calculate fuel consumption during approach phase
            % Inputs:
            %   angle - Approach angle [degrees]
            %   keas - Airspeed [kts]
            %   altitude - Altitude [ft]
            
            speed = keas * 0.514444;                     % Convert speed to m/s
            mach = speed / cons.SOUND_SL;                % Mach number
            deltaTime = altitude / sin(deg2rad(angle)) / speed * 0.3048;  % Descent time

            funcs = ExtFunctions(mach, 0);               % External functions for thrust lapse and TSFC
            thrustSL = obj.twr * obj.weightGuess;        % Thrust at sea level
            thurstTO = thrustSL * funcs.thurst_laps();   % Thrust for approach
            takeoffFlowRate = funcs.tsfc() * thurstTO;   % Fuel flow rate for approach

            deltaWeight = 0.2 * takeoffFlowRate;         % Approximate fuel consumption for approach
            piAppr = 1 - deltaWeight / beta / obj.weightGuess * deltaTime / 3600;  % Fuel fraction for approach
            betaAppr = piAppr * beta;                    % Updated beta after approach
        end

        % Loiter phase method
        function betaLoit = loiter(obj, beta, altitude, time, initSpeed)
            % Calculate fuel consumption during loiter phase
            % Inputs:
            %   altitude - Altitude [ft]
            %   time - Loiter time [minutes]
            %   initSpeed - Initial airspeed [kts]
            
            [~, sound, ~, dens] = atmosisa(altitude * 0.3048);  % Atmospheric parameters at altitude
            initMach = initSpeed * sqrt(cons.DENS_SL / dens) / sound * 0.514444;  % Initial mach number

            funcs = ExtFunctions(initMach, altitude * 0.3048);  % External functions for thrust lapse and TSFC
            initLiftCoeff = sqrt(funcs.paras_drag() / cons.K1);  % Initial lift coefficient

            % Initialize values for iterative calculation of loiter
            liftCoef = initLiftCoeff;
            mach = initMach;
            iterTime = linspace(0, time * 60, 1000);    % Time steps for loiter
            iTime = length(iterTime);                   % Number of iterations

            for i = 2:iTime
                % Update mach number and lift coefficient for each iteration
                funcsIter = ExtFunctions(mach, altitude * 0.3048);
                mach = sqrt(2 * beta * obj.wsr * cons.GRAV / dens / liftCoef) / sound;

                liftCoef = sqrt(funcsIter.paras_drag() / cons.K1);  % Update lift coefficient
                maxEffic = liftCoef / funcsIter.drag_coef(liftCoef);  % Maximum efficiency

                % Update beta for each time step
                piLoit = exp(-(iterTime(i) - iterTime(i - 1)) / maxEffic * funcsIter.tsfc() / 3600);
                beta = piLoit * beta;
            end

            betaLoit = beta;  % Final beta after loiter
        end

        % Landing phase method
        function betaLand = landing(~, beta)
            % No fuel consumption during landing phase
            betaLand = beta;  % Beta remains unchanged
        end

        % Structural weight method
        function betaStruct = struct_weight(obj)
            % Calculate structural weight factor based on weightGuess
            betaStruct = cons.K_WE * obj.weightGuess^(-0.06);
        end

    end
end
