function [newBetas, finalWeight, fuelConsumed] = mission_analysis(betas, optTWRValue, optWSR, initWeight, ...
    crewWeight, payloadWeight, RES_FUEL, tolWeigh, maxIter)
    % mission_analysis: Perform an aircraft mission analysis, iterating to calculate new weight fractions (betas),
    % final weight, and fuel consumed during the mission. The analysis involves multiple phases such as taxi, takeoff,
    % climb, cruise, descent, approach, and landing.
    %
    % Inputs:
    %   betas - Initial weight fractions for different mission phases
    %   optTWRValue - Optimal thrust-to-weight ratio (T/W)
    %   optWSR - Optimal wing loading ratio (W/S)
    %   initWeight - Initial gross weight of the aircraft [kg]
    %   crewWeight - Total crew weight [kg]
    %   payloadWeight - Payload weight [kg]
    %   RES_FUEL - Reserve fuel percentage [%]
    %   tolWeigh - Tolerance for weight convergence in iteration
    %   maxIter - Maximum number of iterations allowed for weight convergence
    %
    % Outputs:
    %   newBetas - Updated weight fractions (betas) for each mission phase
    %   finalWeight - Final aircraft weight after mission analysis [kg]
    %   fuelConsumed - Total fuel consumed during the mission [kg]
    
    % Initialize AircraftMission object with given thrust-to-weight ratio, wing loading, and initial weight
    mission = AircraftMission(optTWRValue, optWSR, initWeight * cons.GRAV);  % AircraftMission object to simulate mission phases
    newBetas = zeros(size(betas));  % Placeholder array to store new betas after analysis
    iterWeight = 0;                 % Initialize iterative weight tracker
    iterCountWeig = 0;              % Counter to track number of iterations
    
    % Loop to iterate until the weight difference converges within the specified tolerance or reaches max iterations
    while abs(initWeight - iterWeight) > tolWeigh && iterCountWeig < maxIter
        iterCountWeig = iterCountWeig + 1;      % Increment iteration counter
        iterWeight = initWeight;                % Store current iteration weight for comparison
    
        % Perform mission analysis, phase by phase, adjusting weight fractions (betas)
        betaTaxIn = mission.taxi(20, 1);        % Taxi-in phase
        betaTO = mission.takeoff(3000, 5500, betaTaxIn);  % Takeoff phase
        betaKeasClimb1 = mission.climb_keas(betaTO, 35, 10000, 3000, 250);  % First climb phase (KEAS)
        betaAcc = mission.acc(betaKeasClimb1, 250, 290, 10000);  % Acceleration phase
        betaKeasClimb2 = mission.climb_keas(betaAcc, 10000, 28650, 3000, 290);  % Second climb phase (KEAS)
        betaMachClimb = mission.climb_mach(betaKeasClimb2, 28650, 35000, 1500, 0.78);  % Climb at constant Mach number
        betaCruise = mission.cruise(betaMachClimb, 3000, 0.78, 35000);  % Cruise phase
        betaDescent1 = mission.descent(betaCruise);  % Initial descent phase
        betaDeccel1 = mission.deccel(betaDescent1);  % Deceleration phase
        betaAppr1 = mission.approach(betaDeccel1, 3, 135, 3000);  % Approach phase
        betaMissed = mission.climb_keas(betaAppr1, 0, 15000, 3000, 250);  % Missed approach and climb
        betaCruise2 = mission.cruise(betaMissed, 200, 0.503, 15000);  % Second cruise phase
        betaLoiter = mission.loiter(betaCruise2, 15000, 45, 250);  % Loiter phase
        betaDescent2 = mission.descent(betaLoiter);  % Second descent phase
        betaAppr2 = mission.approach(betaDescent2, 3, 135, 3000);  % Final approach phase
        betaLand = mission.landing(betaAppr2);  % Landing phase
        betaTaxOut = mission.taxi(20, betaLand);  % Taxi-out phase
        
        % Update the weight after all phases of the mission
        emptyWeight = mission.struct_weight() * initWeight;  % Calculate structural (empty) weight of the aircraft
        fuelTripWeight = initWeight * (1 - betaTaxOut);      % Calculate fuel weight consumed during the mission
        fuelWeight = 100 / (100 - RES_FUEL) * fuelTripWeight; % Adjust for reserve fuel

        % Update the total weight considering fuel, crew, payload, and empty weight
        initWeight = fuelWeight + crewWeight + payloadWeight + emptyWeight;

        % Store the updated weight fractions (betas) for each phase of the mission
        newBetas = [betaTaxIn, betaTO, betaKeasClimb1, betaAcc, betaKeasClimb2, betaMachClimb, betaCruise, ...
            betaAppr1, betaMissed, betaCruise2, betaLoiter, betaAppr2];
    end
    
    % Output the final fuel consumed and final weight
    fuelConsumed = fuelWeight;        % Total fuel consumed during the mission
    finalWeight = initWeight;         % Final aircraft weight after completing the mission analysis
end
