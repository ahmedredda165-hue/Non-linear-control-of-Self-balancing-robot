%MAIN_SMC  One-click: sliding mode control on the nonlinear robot model.
%   Edit design / test case in smc_init.m, then run this file.

cd(fileparts(mfilename('fullpath')));
addpath(fullfile('..', 'self_balancingR'));   % robot_params, robot_linear, robot_dynamics
clear; clc; close all;
bdclose('all');                               % drop any old robot_smc.slx still in memory

build_smc_model;      % (re)builds robot_smc.slx
run_smc;              % simulate + plot
