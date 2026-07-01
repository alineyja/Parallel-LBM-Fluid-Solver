cmake_minimum_required(VERSION 3.10)
project(LBM_Simulator)

# Включаем стандарт C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Флаги максимальной оптимизации: -O3 (максимальная скорость), -march=native (использовать все фишки i9)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=native")

# Добавляем наш главный файл
add_executable(lbm_sim src/main.cpp)