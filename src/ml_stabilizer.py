import lbm_solver
import numpy as np
import matplotlib.pyplot as plt
from sklearn.tree import DecisionTreeClassifier
import time
NX = 400
NY = 100
print("Сбор данных предвзрывных состояний")
solver = lbm_solver.LBMSolver(NX, NY)
solver.tau = 0.518 # Нестабильное знач
features = []
labels = [] # 0 - стабильно, 1 - опасность взрыва за 20 шагов
history_features = []
for step in range(1000):
    success = solver.step()
    
    # физические метрики
    dens = np.array(solver.get_density_field())
    speed = np.array(solver.get_speed_field())
    
    max_dens_dev = np.max(np.abs(dens - 1.0)) # Аномалия давления
    max_speed = np.max(speed)                 # Макс. скорость
    speed_grad = np.max(np.gradient(speed))   # Резкость перепада скорости
    
    current_features = [max_dens_dev, max_speed, speed_grad]
    history_features.append(current_features)
    
    if not success or max_dens_dev > 0.08:
        print(f"Симуляция взорвалась на шаге {step}. Формируем датасет...")
        # Помечаем последние 20 шагов перед взрывом как "Опасные" (класс 1)
        # Все предыдущие шаги помечаем как "Стабильные" (класс 0)
        for i, f_vector in enumerate(history_features):
            features.append(f_vector)
            if len(history_features) - i <= 20:
                labels.append(1) # Опасно
            else:
                labels.append(0) # Безопасно
        break
    
print(f"Собрано {len(features)} примеров.")

print("\n Обучение ML модели")
X = np.array(features) # обучение дерева решений на собранных признаках
y = np.array(labels)
model = DecisionTreeClassifier(max_depth=3)
model.fit(X, y)
print("Модель успешно обучена")
for name, importance in zip(["Аномалия плотности", "Макс. скорость", "Градиент скорости"], model.feature_importances_):
    print(f"Важность признака '{name}': {importance*100:.1f}%")

print("\nЗапуск под ИИ")
solver.reset()
solver.tau = 0.515 # очень нестабильное значение
plt.ion()
fig, ax = plt.subplots(figsize=(10, 4))
img = ax.imshow(np.zeros((NY, NX)), cmap='jet', origin='lower', vmin=0, vmax=0.08)
fig.colorbar(img, ax=ax)

stable_tau = 0.58
unstable_tau = 0.515

ai_activated_count = 0
for step in range(4001):
    dens = np.array(solver.get_density_field())
    speed = np.array(solver.get_speed_field())
    max_dens_dev = np.max(np.abs(dens - 1.0))
    max_speed = np.max(speed)
    speed_grad = np.max(np.gradient(speed))
    features_now = np.array([[max_dens_dev, max_speed, speed_grad]])
    
    # будет ли взрыв в ближайшие 20 шагов?
    danger_prediction = model.predict(features_now)[0]
    
    if danger_prediction == 1:
        # Если угроза взрыва гасим волну
        solver.tau = stable_tau
        ai_activated_count += 1
        status_text = "AI ACTIVE STABILIZATION"
        color_text = 'red'
    else:
        # Если всё спокойно плавно опускаем вязкость обратно, возвращая турбулентность
        if solver.tau > unstable_tau:
            solver.tau -= 0.002 # Плавный возврат к опасным
        status_text = "AI MONITORING Turbulent Flow"
        color_text = 'green'
        
    success = solver.step()
    if not success:
        print(f"Симуляция не устояла на шаге {step}.")
        break
        
    if step % 50 == 0:
        speed[speed < 0] = np.nan
        img.set_data(speed)
        
        ax.set_title(f"Step: {step} | Tau: {solver.tau:.4f} | {status_text}", color=color_text)
        plt.pause(0.001)

print(f"\nСимуляция успешно завершена ИИ спасал вычисления {ai_activated_count} раз.")
plt.ioff()
plt.show()