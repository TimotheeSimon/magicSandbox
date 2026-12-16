close all 
bdclose all

rootPath = fileparts(mfilename('fullpath'));

addpath(genpath('Analysis'));
addpath(genpath('Data'));
addpath(genpath('Lib'));
addpath(genpath('Src'));
addpath(genpath('Simulator'));

set(0, 'DefaultFigureColor', [1 1 1]) ;
set(0, 'DefaultLineLineWidth', 1.5);