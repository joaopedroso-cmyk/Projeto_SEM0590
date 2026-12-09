# Projeto_SEM0590

Este código em MATLAB realiza a análise cinemática e dinâmica de nosso manipulador robótico de uma junta prismática e duas rotacionais (PRR).
Este programa tem o intuito de visualizar as configurações do robô, calcular a cinemática direta e inversa de forma dinâmica permitindo a escolha do usuário, além de executar trajetórias e determinar as velocidades, acelerações e forças necessárias nas juntas durante o movimento.
Cada seção do código está separada de forma que é possível rodar separadamente cada parte do estudo somente apertando Cntrl+Enter na seção desejada, somente a primeira seção de Definição do Robô deve ser, obrigatoriamente, executada primeiro.

## Parâmetros principais

Estes parâmetros podem ser modificados pelo usuário para mudar a dinâmica do robô

a(1)  Deslocamento da base

a(2)  Comprimento do elo 2

a(3)  Comprimento do elo 3

limite_d1 - Limite da junta prismática


## Cinemática direta

Alterando estes valores é possível calcular as posições exatamente com esses valores das juntas:

d1 - Distância junta prismática

theta2 - Ângulo junta rotacional 2

theta3 - Ângulo junta rotacional 3

Os resultados são salvos nas variaveis x,y,z e beta

## Cinemática inversa

Aqui é possível realizar o inverso da seção anterior colocando os valores desejados de posição e ângulo desde que estejam na área de atuação

x_d - Posição x

z_d - Posição z

beta_d - Ângulo do efetuador


## Trajetória

Nessa seção foi escolhido a atuação de uma trajetoria de um tubo que será percorrido pelo efetuador que pode ser modificado pela mudança de:


xc - Coordenada x do centro 

zc - Coordenada z do centro 

R  - Raio do tubo 

T - Tempo do trajeto

N - Número de pontos a qual a trajetória é subdividida

Se todos os pontos estiverem dentro da área de atuação uma animação será acionada para demonstrar a cinemática em ação

## Parâmetros Dinâmicos

Nessa seção o usuário é capaz de alterar somente as massas dos elos:

m(1) - Massa da junta prismática [kg]

m(2) - Massa do elo 2 [kg]

m(3) - Massa do elo 3 [kg]

Em seguida serão gerados os gráficos de posição, velocidade, aceleração e esforços.
