clc;
clear all;

% Carregar as variáveis específicas do AHRS2
dadosNORMAL = load('00000023NORMAL.BIN-639391.mat', 'AHR2', 'AHR2_label');
dadosCC = load('00000023CC.BIN-740716.mat', 'AHR2', 'AHR2_label');

% Extrair os dados e labels
NORMAL_data = dadosNORMAL.AHR2;
CC_data = dadosCC.AHR2;
CC_labels = dadosCC.AHR2_label;

% Mudar o formato de exibição para formato fixo
format long g;  % Mostrar números completos sem notação científica


% Salvar os dados extraídos (os dados em si não mudam, só a exibição)
save('compara.mat', 'NORMAL_data', 'CC_data', 'CC_labels');
disp(' ');
disp('Dados do AHRS2 salvos em compara.mat');

%clear all;