import HAL
import WebGUI
import math
import random
import numpy as np

# Parâmetros
NUM_PARTICLES = 150
MAP_URL = '/resources/exercises/montecarlo_laser_loc/images/mapgrannyannie.png'
LASER_BEAMS = 5
LINEAR_VEL = 0.2
ANGULAR_VEL = 0.2
OBSTACLE_DIST = 0.5  # distância mínima antes de desviar

# Carrega mapa (valores 0-1, RGBA, 1012x1012)
map_data = WebGUI.getMap(MAP_URL)
map_h, map_w = map_data.shape[:2]

def is_free(x, y):
    # Usa a conversão oficial da API em vez de fórmula manual
    mx, my, _ = WebGUI.poseToMap(x, y, 0)
    mx, my = int(mx), int(my)
    if 0 <= mx < map_w and 0 <= my < map_h:
        return map_data[my, mx, 0] > 0.5
    return False

def ray_cast(x, y, angle, max_dist=10.0, step=0.2):
    dist = 0.0
    while dist < max_dist:
        dist += step
        rx = x + dist * math.cos(angle)
        ry = y + dist * math.sin(angle)
        if not is_free(rx, ry):
            return dist
    return max_dist

def init_particles(num):
    particles = []
    attempts = 0
    max_attempts = num * 200  # evita loop infinito se o mapa estiver mal calibrado
    while len(particles) < num and attempts < max_attempts:
        x = random.uniform(-9, 9)
        y = random.uniform(-9, 9)
        yaw = random.uniform(-math.pi, math.pi)
        if is_free(x, y):
            particles.append([x, y, yaw, 1.0 / num])
        attempts += 1
    if len(particles) < num:
        print(f"Aviso: só consegui inicializar {len(particles)}/{num} partículas. "
              f"Verifique a calibração do mapa.")
        # completa o restante sem checar is_free, pra não travar
        while len(particles) < num:
            x = random.uniform(-9, 9)
            y = random.uniform(-9, 9)
            yaw = random.uniform(-math.pi, math.pi)
            particles.append([x, y, yaw, 1.0 / num])
    return particles

def motion_update(particles, v, w, dt):
    new_p = []
    for p in particles:
        x, y, yaw, weight = p
        x   += (v + random.gauss(0, 0.005)) * math.cos(yaw) * dt
        y   += (v + random.gauss(0, 0.005)) * math.sin(yaw) * dt
        yaw += (w + random.gauss(0, 0.001)) * dt
        new_p.append([x, y, yaw, weight])
    return new_p

def observation_update(particles, laser_values):
    indices = [int(i * 179 / (LASER_BEAMS - 1)) for i in range(LASER_BEAMS)]
    total = 0.0
    for p in particles:
        x, y, yaw, _ = p
        if not is_free(x, y):
            p[3] = 1e-6
        else:
            score = 1.0
            for idx in indices:
                real = laser_values[idx]
                angle = yaw + math.radians(idx - 90)
                sim = ray_cast(x, y, angle)
                score *= math.exp(-((real - sim) ** 2) / 1.0)
            p[3] = max(score, 1e-6)
        total += p[3]
    for p in particles:
        p[3] /= (total + 1e-10)
    return particles

def resample(particles):
    n = len(particles)
    weights = [p[3] for p in particles]
    new_p = []
    r = random.uniform(0, 1.0 / n)
    c = weights[0]
    i = 0
    for m in range(n):
        u = r + m / n
        while u > c and i < n - 1:
            i += 1
            c += weights[i]
        new_p.append(particles[i][:])
        new_p[-1][3] = 1.0 / n
    return new_p

def estimate_pose(particles):
    x = sum(p[0] * p[3] for p in particles)
    y = sum(p[1] * p[3] for p in particles)
    # Média circular pro yaw, pra não quebrar perto de +-pi
    sin_sum = sum(math.sin(p[2]) * p[3] for p in particles)
    cos_sum = sum(math.cos(p[2]) * p[3] for p in particles)
    yaw = math.atan2(sin_sum, cos_sum)
    return x, y, yaw

def avoid_obstacles(laser_values):
    """Desvio simples baseado no feixe frontal do laser."""
    front = laser_values[90]
    if front < OBSTACLE_DIST:
        # gira pra longe do obstáculo (usa lado com mais espaço)
        left = laser_values[135]
        right = laser_values[45]
        w = ANGULAR_VEL if left > right else -ANGULAR_VEL
        return 0.0, w
    return LINEAR_VEL, ANGULAR_VEL * 0.0  # segue reto se livre

particles = init_particles(NUM_PARTICLES)
iteration = 0

while True:
    try:
        laser_data = HAL.getLaserData()
        laser_values = [laser_data.values[i] for i in range(180)]

        v, w = avoid_obstacles(laser_values)

        particles = motion_update(particles, v, w, 0.1)

        # Atualiza observação a cada 5 iterações para não travar
        if iteration % 5 == 0:
            particles = observation_update(particles, laser_values)
            particles = resample(particles)

        ex, ey, eyaw = estimate_pose(particles)

        # Visualização: partículas com peso + posição estimada
        WebGUI.showParticles([[p[0], p[1], p[2], p[3]] for p in particles])
        WebGUI.showPosition(ex, ey, eyaw)

        HAL.setV(v)
        HAL.setW(w)
        iteration += 1

    except Exception as e:
        print("Erro:", e)