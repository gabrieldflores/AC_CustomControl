
% Extrair a primeira coluna de cada conjunto
coluna_normal = NORMAL_data(65:3549, 9);
coluna_normal2 = NORMAL_data(65:3549, 10);
coluna_normal3 = NORMAL_data(65:3549, 11);
coluna_normal4 = NORMAL_data(65:3549, 12);
coluna_cc = CC_data(:, 9);
coluna_cc2 = CC_data(:, 10);
coluna_cc3 = CC_data(:, 11);
coluna_cc4 = CC_data(:, 12);

% Verificar se os tamanhos são compatíveis
if length(coluna_normal) ~= length(coluna_cc)
    disp(['Tamanhos diferentes: NORMAL = ' num2str(length(coluna_normal)) ...
          ', CC = ' num2str(length(coluna_cc))]);
    
    % Usar o menor tamanho para comparar
    min_length = min(length(coluna_normal), length(coluna_cc));
    coluna_normal = coluna_normal(1:min_length);
    coluna_normal2 = coluna_normal2(1:min_length);
    coluna_normal3 = coluna_normal3(1:min_length);
    coluna_normal4 = coluna_normal4(1:min_length);
    coluna_cc = coluna_cc(1:min_length);
    coluna_cc2 = coluna_cc2(1:min_length);
    coluna_cc3 = coluna_cc3(1:min_length);
    coluna_cc4 = coluna_cc4(1:min_length);
end

% Criar vetor de tempo/amostras
%amostras = 1:length(coluna_normal);
amostras = CC_data(:, 2);

% Gráfico comparativo
figure('Position', [100, 100, 1200, 600]);
%subplot(2,1,1);
plot(amostras, coluna_normal, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Q1 NORMAL');
hold on;
plot(amostras, coluna_normal2, 'y-', 'LineWidth', 1.5, 'DisplayName', 'Q2 NORMAL');
hold on;
plot(amostras, coluna_normal3, 'g-', 'LineWidth', 1.5, 'DisplayName', 'Q3 NORMAL');
hold on;
plot(amostras, coluna_normal4, 'k-', 'LineWidth', 1.5, 'DisplayName', 'Q4 NORMAL');
hold on;
plot(amostras, coluna_cc, 'b', 'LineWidth', 1.5, 'DisplayName', 'Q1 CC');
hold on;
plot(amostras, coluna_cc2, 'y', 'LineWidth', 1.5, 'DisplayName', 'Q2 CC');
hold on;
plot(amostras, coluna_cc3, 'g', 'LineWidth', 1.5, 'DisplayName', 'Q3 CC');
hold on;
plot(amostras, coluna_cc4, 'k', 'LineWidth', 1.5, 'DisplayName', 'Q4 CC');
hold off;
title('Motores');
%title('Comparação da Primeira Coluna - NORMAL vs CC');
xlabel('Time');
ylabel('Valor');
legend('show');
grid on;