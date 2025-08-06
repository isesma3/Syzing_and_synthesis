%% SIZING AND SYNTHESIS TOOL FOR AE6343
% Author: Ismael Rodríguez Sesma
% This script performs an iterative mission analysis to calculate the optimal design point for an aircraft
% based on thrust-to-weight ratio (TWR) and wing loading (WSR). It computes performance constraints,
% updates the weight fractions (betas), and checks for convergence.

%% PREAMBLE
% Clear previous work
clc; clear; close all

% Format plots for good quality
set(groot,'defaulttextinterpreter','latex');
set(groot, 'defaultAxesTickLabelInterpreter','latex');  
set(groot, 'defaultLegendInterpreter','latex');
set(groot,'defaultLineLineWidth', 2)

%% CODE START
constr = AircraftConstraints();  % Initialize aircraft constraints

% Constant weights
RES_FUEL = 5;     % Percentage of reserve fuel with respect to the total
PASS_WEIGH = 190; % Passenger weight [lbs]
LUGG_WEIGH = 30;  % Luggage weight [lbs]
PL_WEIGH = PASS_WEIGH + LUGG_WEIGH;  % Total payload weight per passenger

payloadWeight = 150 * convmass(PL_WEIGH, 'lbm', 'kg');  % Total payload weight [kg]
crewWeight = 5 * convmass(1050, 'lbm', 'kg');  % Crew weight [kg]

% Iteration data for betas (initial guess)
oldBetas = [0.9971, 0.9763, 0.97, 0.9669, 0.9611, 0.96, 0.7, 0.69, 0.68, 0.65, 0.62, 0.6];
newBetas = oldBetas;

tolBeta = 1E-6;  % Convergence tolerance for betas
iterCountBeta = 0;  % Iteration counter for betas
maxIter = 1000;  % Maximum number of iterations for convergence

converged = false;  % Flag for convergence

% Iteration data for weights
iterWeight = 0;  % Initial weight for iteration
tolWeigh = 10;  % Tolerance for weight convergence
initWeight = 79000;  % Initial guess for aircraft takeoff weight [kg]
iterCountWeig = 0;  % Iteration counter for weight

% Iterative loop for convergence
while ~converged && iterCountBeta < maxIter
    iterCountBeta = iterCountBeta + 1;  % Increment beta iteration counter

    % Calculate constraints for the current betas
    [maxTWR, wsrRestr, constraintValues] = calculate_constraints(constr, newBetas);
        
    % Get the optimal design point (minimize TWR)
    [optTWRValue, optWSR] = design_point(constr, maxTWR);

    % Perform mission analysis for the current betas and update them
    [newBetas, finalWeight, fuelConsumed] = mission_analysis(oldBetas, optTWRValue, optWSR, initWeight, ...
        crewWeight, payloadWeight, RES_FUEL, tolWeigh, maxIter);

    % Check if the betas have converged
    if all(abs(newBetas - oldBetas) < tolBeta)
        converged = true;
    else
        oldBetas = newBetas;  % Update betas for the next iteration
    end
end

% Output relevant values based on convergence status
if converged
    fprintf('Converged after %d iterations.\n', iterCountBeta);
    fprintf('TWR: %f \n', optTWRValue);
    fprintf('WSR: %f kg/m2\n', optWSR);
    fprintf('Takeoff weight: %f kg\n', finalWeight);
    fprintf('Consumed fuel weight: %f kg\n', fuelConsumed);
    fprintf('Wing surface: %f m2\n', finalWeight/optWSR);
else
    fprintf('Did not converge within the maximum number of iterations.\n');
end 

%% Constraint plot
% Plot the constraint curves along with the optimal design point and feasible space
plot_constraints(constraintValues, optWSR, optTWRValue, wsrRestr, maxTWR, constr.wsr)

% EOF
