# Localização de Monte Carlo com Laser — Robotics Academy

Este documento descreve o funcionamento do robô no exercício **Montecarlo Laser Loc** da Robotics Academy (JdeRobot), implementado em `academy.py`.

## Visão geral

O robô se move em um ambiente simulado (Gazebo) sem saber sua posição inicial. Usando leituras de um sensor laser e um mapa conhecido do ambiente, o algoritmo estima continuamente a posição e orientação (pose) do robô através do **filtro de partículas** (Monte Carlo Localization / MCL).

A ideia central: em vez de calcular uma única posição exata, mantemos uma população de "palpites" (partículas), cada um representando uma pose possível do robô. A cada ciclo:

1. As partículas se movem de acordo com o comando de velocidade enviado ao robô.
2. Cada partícula é avaliada comparando o que ela "veria" no mapa (via raycasting) com o que o laser real está medindo.
3. Partículas que combinam bem com a leitura real ganham mais peso; as que não combinam perdem peso.
4. Reamostramos a população, favorecendo as partículas de maior peso.

Com o tempo, a nuvem de partículas converge para a posição real do robô.

## Parâmetros principais

| Parâmetro | Valor | Descrição |
|---|---|---|
| `NUM_PARTICLES` | 150 | Quantidade de partículas no filtro |
| `MAP_URL` | `mapgrannyannie.png` | Mapa do ambiente usado para o raycasting |
| `LASER_BEAMS` | 5 | Número de feixes do laser amostrados por ciclo (de um total de 180) |
| `LINEAR_VEL` | 0.2 m/s | Velocidade linear padrão do robô |
| `ANGULAR_VEL` | 0.2 rad/s | Velocidade angular usada ao desviar de obstáculos |
| `OBSTACLE_DIST` | 0.5 m | Distância frontal mínima antes de iniciar o desvio |

## Funções do algoritmo

### `is_free(x, y)`
Verifica se uma coordenada do mundo (sistema de coordenadas do Gazebo) corresponde a uma célula livre do mapa. Usa `WebGUI.poseToMap()` para converter a coordenada do mundo em pixel do mapa, evitando cálculos manuais de escala/offset que poderiam introduzir erro de calibração.

### `ray_cast(x, y, angle, max_dist, step)`
Simula um feixe de laser a partir de uma posição e ângulo, avançando em passos até encontrar um obstáculo (célula não livre) ou atingir a distância máxima. É o "laser imaginado" de cada partícula, usado para comparação com o laser real.

### `init_particles(num)`
Espalha `num` partículas em posições aleatórias dentro dos limites do mapa, aceitando apenas posições em células livres. Tem um limite de tentativas para evitar loop infinito caso o mapa esteja mal calibrado; nesse caso, emite um aviso no terminal.

### `motion_update(particles, v, w, dt)`
Move cada partícula segundo o modelo de movimento do robô (velocidade linear `v` e angular `w`), com ruído gaussiano adicionado para simular incerteza real de odometria.

### `observation_update(particles, laser_values)`
Para cada partícula, compara os valores simulados de `ray_cast` (em 5 ângulos amostrados) com as leituras reais do laser do robô. Partículas cuja leitura simulada mais se aproxima da leitura real recebem peso maior (função gaussiana de verossimilhança). Partículas em posições não-livres recebem peso mínimo.

### `resample(particles)`
Reamostragem sistemática (*low variance resampling*): sorteia novas partículas com probabilidade proporcional ao peso, concentrando a população nas regiões mais prováveis e descartando hipóteses de baixa verossimilhança.

### `estimate_pose(particles)`
Calcula a pose estimada do robô como a média ponderada das partículas. A orientação (`yaw`) usa **média circular** (`atan2` da soma ponderada de seno e cosseno) para lidar corretamente com o "salto" entre `+π` e `-π`.

### `avoid_obstacles(laser_values)`
Lógica simples de navegação reativa: se o feixe frontal do laser detectar um obstáculo a menos de `OBSTACLE_DIST`, o robô para o avanço e gira em direção ao lado com mais espaço livre (comparando os feixes a 45° e 135°). Caso contrário, segue em frente.

## Ciclo principal

A cada iteração do loop:

1. Lê os 180 valores do laser (`HAL.getLaserData()`).
2. Decide velocidade linear/angular via `avoid_obstacles`.
3. Aplica `motion_update` em todas as partículas.
4. A cada 5 iterações, roda `observation_update` + `resample` (para não sobrecarregar o processamento a cada ciclo).
5. Calcula a pose estimada com `estimate_pose`.
6. Envia para visualização:
   - `WebGUI.showParticles(...)` — nuvem de partículas (posição, ângulo e peso).
   - `WebGUI.showPosition(...)` — pose estimada (mostrada em azul, comparada com a posição real em vermelho).
7. Envia os comandos de velocidade ao robô (`HAL.setV`, `HAL.setW`).

Erros de execução são capturados e impressos no terminal (`print("Erro:", e)`), sem interromper o loop.

## Como verificar se está funcionando

- **Painel do mapa**: observe a nuvem de partículas. No início ela deve estar espalhada por todo o espaço livre; conforme o robô se move e recebe leituras do laser, as partículas devem convergir ao redor da posição real do robô (marcador vermelho).
- **Marcador azul**: representa a pose estimada (`WebGUI.showPosition`). Quanto mais próximo do marcador vermelho, melhor a localização.
- **Terminal**: deve permanecer livre de mensagens de erro. Se aparecer o aviso `"só consegui inicializar X/150 partículas"`, é sinal de possível problema de calibração do mapa.

## Limitações conhecidas

- O desvio de obstáculos é simples (baseado em 3 feixes) e não substitui um planejador de trajetória completo; o robô pode ficar preso em cantos apertados.
- O número de feixes usados na atualização de observação (`LASER_BEAMS = 5`) é um compromisso entre precisão e desempenho — aumentar esse valor melhora a qualidade da estimativa, mas deixa o ciclo mais lento.
- A atualização de observação/reamostragem só ocorre a cada 5 iterações, o que pode atrasar a convergência inicial em ambientes muito dinâmicos.