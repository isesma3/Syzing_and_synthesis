function [maxTWR, wsrRestr, constraintValues] = calculate_constraints(constr, betas)
    % calculate_constraints: This function calculates various performance constraints for an aircraft mission 
    % based on input weight fractions (betas) and provided constraint methods. It computes key metrics like 
    % maximum thrust-to-weight ratio (TWR) and wing-loading restrictions.
    %
    % Inputs:
    %   constr - A structure containing constraint methods (takeoff, climb, cruise, etc.)
    %   betas  - An array of weight fractions for different phases of the mission
    %
    % Outputs:
    %   maxTWR - The maximum thrust-to-weight ratio calculated considering all constraints
    %   wsrRestr - Wing-loading restriction (WSR) based on the maximum constraint value
    %   constraintValues - A structure containing all the individual constraint values
    
    % Calculate the constraints for each mission phase using the respective betas
    takeoffConst = constr.takeoff(betas(1), 3000, 5500);                    % Takeoff constraint
    climb1Const = constr.climb_keas(betas(2), 250, 35, 10000, 3000);        % First climb constraint at KEAS
    acc1Const = constr.accel(betas(3), 250, 290, 60, 10000);                % Acceleration constraint
    climb2Const = constr.climb_keas(betas(4), 290, 10000, 28650, 3000);     % Second climb constraint at KEAS
    climb3Const = constr.climb_mach(betas(5), 0.78, 28650, 35000, 1500);    % Third climb constraint at constant Mach number
    cruise1Const = constr.cruise(betas(6), 0.78, 35000);                    % First cruise constraint
    appr1Const = constr.approach(betas(7), 135, 3000, 0, 3);                % First approach constraint
    missAprrConst = constr.climb_keas(betas(8), 250, 0, 15000, 3000);       % Missed approach climb constraint
    cruise2Const = constr.cruise(betas(9), 0.503, 15000);                   % Second cruise constraint
    loiterCont = constr.loit(betas(10), 250, 15000);                        % Loiter constraint
    appr2Const = constr.approach(betas(11), 135, 3000, 0, 3);               % Second approach constraint
    landConst = constr.land(betas(12));                                     % Landing constraint
    
    % Additional constraints for ceiling, second segment climb, bank turn, and extra approach
    ceilConst = constr.serv_ceil(betas(7), 0.78, 41000, 300);               % Service ceiling constraint
    secSegConst = constr.second_segment(2, 5);                              % Second segment climb constraint
    bankConst = constr.bank_turn(betas(7), 45, 0.78, 35000);                % Bank turn constraint at 45 degrees
    extraApprConst = constr.approach(0.85, 245, 3000, 0, 3);                % Additional approach constraint for safety margins
    
    % Store all the constraint values in a structure for easy access
    constraintValues.takeoffConst = takeoffConst;
    constraintValues.climb1Const = climb1Const;
    constraintValues.acc1Const = acc1Const;
    constraintValues.climb2Const = climb2Const;
    constraintValues.climb3Const = climb3Const;
    constraintValues.cruise1Const = cruise1Const;
    constraintValues.appr1Const = appr1Const;
    constraintValues.missAprrConst = missAprrConst;
    constraintValues.cruise2Const = cruise2Const;
    constraintValues.loiterCont = loiterCont;
    constraintValues.appr2Const = appr2Const;
    constraintValues.landConst = landConst;
    constraintValues.ceilConst = ceilConst;
    constraintValues.secSegConst = secSegConst;
    constraintValues.bankConst = bankConst;
    constraintValues.extraApprConst = extraApprConst;

    % Determine the indices where the wing loading restriction (WSR) is satisfied based on landing constraints
    idx_limit = constr.wsr/cons.GRAV <= landConst;
    
    % Find the maximum thrust-to-weight ratio (TWR) considering all applicable constraints
    maxTWR = max([takeoffConst(idx_limit); climb1Const(idx_limit); acc1Const(idx_limit); climb2Const(idx_limit); ...
        climb3Const(idx_limit); cruise1Const(idx_limit); appr1Const(idx_limit); missAprrConst(idx_limit); ...
        cruise2Const(idx_limit); loiterCont(idx_limit); appr2Const(idx_limit); ceilConst(idx_limit); ...
        extraApprConst(idx_limit); bankConst(idx_limit)]);

    % Calculate the wing-loading restriction (WSR) based on the identified limits
    wsrRestr = constr.wsr(idx_limit)/cons.GRAV;
end
