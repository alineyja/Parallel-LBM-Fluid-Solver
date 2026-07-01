import lbm_solver
import numpy as np
import matplotlib.pyplot as plt
import time

NX = 400
NY = 100

# Создаем объект C++ симулятора
solver = lbm_solver.LBMSolver(NX, NY)

#matplotlib
plt.ion() # интерактивный режим
fig, ax = plt.subplots(figsize=(10, 4))

# первый кадр
speed_flat = solver.get_speed_field()
speed_grid = np.array(speed_flat).reshape((NY, NX))

# Маскируем препятствия
speed_grid[speed_grid < 0] = np.nan 

#начальное поле скоростей
img = ax.imshow(speed_grid, cmap='jet', origin='lower', vmin=0, vmax=0.08)
fig.colorbar(img, ax=ax, label="Velocity")
ax.set_title("LBM Real-time Simulation")

# Основной цикл симуляции
print("Starting real-time simulation...")
start_time = time.time()

for step in range(50000):
    success = solver.step()
    if not success:
        print(f"Simulation blew up at step {solver.get_step_count()}!")
        break
        
    if step % 50 == 0:
        speed_flat = solver.get_speed_field()
        speed_grid = np.array(speed_flat).reshape((NY, NX))
        speed_grid[speed_grid < 0] = np.nan 
        img.set_data(speed_grid)
        plt.pause(0.001)
        
        fps = step / (time.time() - start_time)
        ax.set_title(f"Step: {step} | Real-time FPS: {fps:.1f}")

plt.ioff()
plt.show()