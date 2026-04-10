%*******************************************************************************
%
% Copyright 2026 NXP
% All rights reserved.
%
% SPDX-License-Identifier: BSD-3-Clause
%
%*******************************************************************************
%
% @file     imx943.m
% @brief    Motor Control Parameter Calculation Script for i.MX93 PMSM
%
% This script calculates optimized control loop parameters for Field-Oriented
% Control (FOC) of PMSM motors including:
% - Current loop PI controller gains (300 Hz bandwidth)
% - Speed loop PI controller gains (1 Hz bandwidth)  
% - Position loop P controller gain with feedforward
% - Back-EMF observer parameters for sensorless operation
% - Encoder PLL parameters
%
% The calculated parameters are output in appconfig.h format for direct
% integration into the motor control application.
%
%*******************************************************************************

clc; clear; close all;
%% Motor parameters
MOTOR = 'TG Drives'; % Linix, MCG, TG Drives,
switch MOTOR
    case 'TG Drives'
        MOTOR_PP = 3;
        MOTOR_Rs = 0.1105;
        MOTOR_Ld = 0.000116467;
        MOTOR_Lq = 0.000134492;
        MOTOR_Ke = 0.058;
        MOTOR_Kt = 0.058;
        MOTOR_J = 0.00005;
        PsiPM = MOTOR_Ke;
    otherwise
        error("You did not choose correct motor name.");
end

f_SAMPLE = 32000;
T_SAMPLE = 1/f_SAMPLE;
foc.Ts_CurrentLoop = T_SAMPLE;
Ts_w = T_SAMPLE*10;

%% Current loop settings
f_i_PI = 100;

% Inverse dynamics
w_i_PI = f_i_PI*2*pi;
T_i_PI = 1/w_i_PI;
foc.PI_d.fltPGain = MOTOR_Ld / T_i_PI;
foc.PI_d.fltIGain = (foc.PI_d.fltPGain / (MOTOR_Ld/MOTOR_Rs)) * T_SAMPLE;
foc.PI_q.fltPGain = MOTOR_Lq / T_i_PI;
foc.PI_q.fltIGain = (foc.PI_q.fltPGain / (MOTOR_Lq/MOTOR_Rs)) * T_SAMPLE;

%% Speed loop
f_w_PI = 5;
E_w_PI = 1;

w_w_PI = f_w_PI*2*pi;
foc.PI_w.fltPGain = ( 2*E_w_PI *w_w_PI*MOTOR_J ) /(MOTOR_PP*MOTOR_Kt);
Ti_w = (MOTOR_PP*MOTOR_Kt*foc.PI_w.fltPGain) / (MOTOR_J*w_w_PI*w_w_PI);
foc.PI_w.fltIGain = (foc.PI_w.fltPGain / Ti_w ) * Ts_w;

% Speed ZC filter
[b,a]=butter(1,1/(Ti_w/(2*pi))*Ts_w,'low');
W_ZC_B0 = b(1);
W_ZC_B1 = b(2);
W_ZC_A1 = -a(2);

%% Position and speed loop
Tust_th = 0.4;
n_th = 3;
ksi_th = 1;
w0_th = 1.5*(n_th+1)/Tust_th;

Kp_w_alt = (2*w0_th*ksi_th+w0_th)*MOTOR_J/(3/2*MOTOR_PP*PsiPM);
Ti_w_alt = Kp_w_alt*3/2*MOTOR_PP*PsiPM/(MOTOR_J*(2*w0_th^2*ksi_th + w0_th^2));
Ki_w_alt = Kp_w_alt/Ti_w_alt;
Ki_w_z_alt = Kp_w_alt/Ti_w_alt*Ts_w;
Kp_th = (w0_th^3*MOTOR_J*Ti_w_alt)/(Kp_w_alt*3/2*MOTOR_PP*PsiPM);

Kff = Kp_th/w0_th;

foc.PI_w.fltPGain = Kp_w_alt;
foc.PI_w.fltIGain = Ki_w_z_alt;
Ti_w = Ti_w_alt;

% Speed ZC filter
[b,a]=butter(1,1/(Ti_w/(2*pi))*Ts_w,'low');
W_ZC_B0 = b(1);
W_ZC_B1 = b(2);
W_ZC_A1 = -a(2);

f0_w_th = ( 2*E_w_PI *Kp_w_alt*MOTOR_J ) /(MOTOR_PP*MOTOR_Kt)/2/pi;

%% Encoder
E_ENC_ATO = 1;
f_ENC_ATO = 100;

ENC.PLL.fltPGain = 12.56637061 * E_ENC_ATO * f_ENC_ATO;
ENC.PLL.fltIGain = (39.4784176 * ( f_ENC_ATO * f_ENC_ATO)) * T_SAMPLE;
ENC.PLL.fltThGain = T_SAMPLE/pi;

%% Bemf Observer
f_BemfObs = 400;
E_BemfObs = 1;

fltIGain = MOTOR_Ld/(MOTOR_Ld+(T_SAMPLE*MOTOR_Rs));
fltUGain = T_SAMPLE/(MOTOR_Ld+(T_SAMPLE*MOTOR_Rs));
fltEGain = fltUGain;
fltWIGain = (MOTOR_Lq*T_SAMPLE)/(MOTOR_Ld+(T_SAMPLE*MOTOR_Rs));
sCtrl_fltPGain = (2*E_BemfObs*f_BemfObs*2*pi*MOTOR_Ld)-MOTOR_Rs;
sCtrl_fltIGain = f_BemfObs*2*pi*f_BemfObs*2*pi*MOTOR_Ld* T_SAMPLE;

%% PLL setting
E_BemfObs_ATO = 1;
f_BemfObs_ATO = 30;

BemfObs_SL.PLL.fltPGain = 12.56637061 * E_BemfObs_ATO * f_BemfObs_ATO;
BemfObs_SL.PLL.fltIGain = (39.4784176 * ( f_BemfObs_ATO * f_BemfObs_ATO)) * T_SAMPLE;

f_AFObs_LPF = 100;
T_AFObs_LPF = 1/(f_AFObs_LPF*2*pi);
AFObs_SL.LPF_w_el_ATO.sFltCoeff.fltB0 = foc.Ts_CurrentLoop/((2*T_AFObs_LPF)+foc.Ts_CurrentLoop);
AFObs_SL.LPF_w_el_ATO.sFltCoeff.fltB1 = AFObs_SL.LPF_w_el_ATO.sFltCoeff.fltB0;
AFObs_SL.LPF_w_el_ATO.sFltCoeff.fltA1 = -(foc.Ts_CurrentLoop-(2*T_AFObs_LPF))/((2*T_AFObs_LPF)+foc.Ts_CurrentLoop);

%% Output in appconfig.h format
format long

fprintf('\n// Motor Parameters - %s\n', MOTOR);
fprintf('#define MOTOR_PP                (%d)\n', MOTOR_PP);
fprintf('#define MOTOR_Rs                (%.6fF)\n', MOTOR_Rs);
fprintf('#define MOTOR_Ld                (%.9fF)\n', MOTOR_Ld);
fprintf('#define MOTOR_Lq                (%.9fF)\n', MOTOR_Lq);
fprintf('#define MOTOR_Ke                (%.6fF)\n', MOTOR_Ke);
fprintf('#define MOTOR_Kt                (%.6fF)\n', MOTOR_Kt);
fprintf('#define MOTOR_J                 (%.8fF)\n', MOTOR_J);

fprintf('\n// Sampling frequency %.0f kHz\n', f_SAMPLE/1000);
fprintf('// Current Loop @ %.0f Hz\n', f_i_PI);
fprintf('#define KP_ID                   (%.15fF)\n', foc.PI_d.fltPGain);
fprintf('#define KI_ID                   (%.15fF)\n', foc.PI_d.fltIGain);
fprintf('#define KP_IQ                   (%.15fF)\n', foc.PI_q.fltPGain);
fprintf('#define KI_IQ                   (%.15fF)\n', foc.PI_q.fltIGain);

fprintf('// Speed Loop\n');
fprintf('#define KP_W                    (%.15fF)\n', foc.PI_w.fltPGain);
fprintf('#define KI_W                    (%.15fF)\n', foc.PI_w.fltIGain);
fprintf('#define UPPER_LIM_W             (10.0F)\n');
fprintf('#define LOWER_LIM_W             (-10.0F)\n');

fprintf('// Speed ZC\n');
fprintf('#define W_ZC_B0                 (%.15fF)\n', W_ZC_B0);
fprintf('#define W_ZC_B1                 (%.15fF)\n', W_ZC_B1);
fprintf('#define W_ZC_A1                 (%.15fF)\n', W_ZC_A1);

fprintf('// Position Loop\n');
fprintf('#define KP_TH                   (%.1fF)\n', Kp_th);
fprintf('#define KI_TH                   (0.0F)\n');
fprintf('#define UPPER_LIM_TH            (MOTOR_MAX_WE)\n');
fprintf('#define LOWER_LIM_TH            (-MOTOR_MAX_WE)\n');

fprintf('// Feedforward\n');
fprintf('#define KFF_TH                  (%.1fF)\n', Kff);

fprintf('\n// Encoder\n');
fprintf('#define POSPE_KP_GAIN           (%.15fF)\n', ENC.PLL.fltPGain);
fprintf('#define POSPE_KI_GAIN           (%.15fF)\n', ENC.PLL.fltIGain);
fprintf('#define POSPE_INTEG_GAIN        (%.15fF)\n', ENC.PLL.fltThGain);

fprintf('\n// Back-EMF Observer\n');
fprintf('#define BEMF_I_SCALE            (%.15fF)\n', fltIGain);
fprintf('#define BEMF_U_SCALE            (%.15fF)\n', fltUGain);
fprintf('#define BEMF_E_SCALE            (%.15fF)\n', fltEGain);
fprintf('#define BEMF_WI_SCALE           (%.15fF)\n', fltWIGain);
fprintf('#define BEMF_DQ_KP_GAIN         (%.15fF)\n', sCtrl_fltPGain);
fprintf('#define BEMF_DQ_KI_GAIN         (%.15fF)\n', sCtrl_fltIGain);
fprintf('#define BEMF_PLL_KP_GAIN        (%.15fF)\n', BemfObs_SL.PLL.fltPGain);
fprintf('#define BEMF_PLL_KI_GAIN        (%.15fF)\n', BemfObs_SL.PLL.fltIGain);
fprintf('#define BEMF_LPF_B0             (%.15fF)\n', AFObs_SL.LPF_w_el_ATO.sFltCoeff.fltB0);
fprintf('#define BEMF_LPF_B1             (%.15fF)\n', AFObs_SL.LPF_w_el_ATO.sFltCoeff.fltB1);
fprintf('#define BEMF_LPF_A1             (%.15fF)\n', AFObs_SL.LPF_w_el_ATO.sFltCoeff.fltA1);

fprintf('\n');