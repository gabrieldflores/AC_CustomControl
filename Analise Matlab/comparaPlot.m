%clc;

function [saida] = comparaPlot(NORMAL_data, CC_data, num_coluna, titulo_grafico)
saida  = 1;
% Extrair a primeira coluna de cada conjunto
coluna_normal = NORMAL_data(65:3549, num_coluna);
coluna_cc = CC_data(:, num_coluna);

% Verificar se os tamanhos são compatíveis
if length(coluna_normal) ~= length(coluna_cc)
    disp(['Tamanhos diferentes: NORMAL = ' num2str(length(coluna_normal)) ...
          ', CC = ' num2str(length(coluna_cc))]);
    
    % Usar o menor tamanho para comparar
    min_length = min(length(coluna_normal), length(coluna_cc));
    coluna_normal = coluna_normal(1:min_length);
    coluna_cc = coluna_cc(1:min_length);
end

% Criar vetor de tempo/amostras
%amostras = 1:length(coluna_normal);
amostras = CC_data(:, 2);

% Gráfico comparativo
figure('Position', [100, 100, 1200, 600]);
subplot(2,1,1);
plot(amostras, coluna_normal, 'b-', 'LineWidth', 1.5, 'DisplayName', 'NORMAL');
hold on;
plot(amostras, coluna_cc, 'r-', 'LineWidth', 1.5, 'DisplayName', 'CC');
hold off;
title(titulo_grafico);
%title('Comparação da Primeira Coluna - NORMAL vs CC');
xlabel('Time');
ylabel('Valor');
legend('show');
grid on;

% Diferença entre os dois
subplot(2,1,2);
diferenca = coluna_normal - coluna_cc;
plot(amostras, diferenca, 'k-', 'LineWidth', 1.5);
title('Diferença (NORMAL - CC)');
xlabel('Número da Amostra');
ylabel('Diferença');
grid on;

end