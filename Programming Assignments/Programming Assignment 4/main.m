% main: Driver script for Programming Assignment 4 (inverse dynamics tests).
%
% Adds the shared Functions folders to the MATLAB path and runs the
% provided evaluation script on the PA4 functions.
%
% Arael Anaya
% 10920967
% MEGN544
% 11/30/2026

clear; clc;

% Eval_Script loads Test_Cases.mat from the current folder
scriptDir = fileparts(mfilename('fullpath'));
cd(scriptDir);

% Functions/ is two levels above this script, with one subfolder per PA
root = fileparts(fileparts(scriptDir));
addpath(genpath(fullfile(root, 'Functions')));

Eval_Script(4);
