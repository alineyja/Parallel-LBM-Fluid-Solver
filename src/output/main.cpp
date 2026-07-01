#include <iostream>
#include <array>
#include <vector>
#include <fstream>
#include <cmath>
#include <string>
#include <algorithm>
#include <omp.h>
using std::cout;
using std::endl;
using std::cin;
//using namespace std;
constexpr int Q =  9;
constexpr std::array<double, Q> W = {
    4.0/9.0,    // 0-cenr, 1 - right, 2 -up, 3 - left, 4 - down, 5 - right-up, 6 -left-up, 7 -left-dow, 8- right-down
    1.0/9.0,
    1.0/9.0,
    1.0/9.0,
    1.0/9.0,
    1.0/36.0,
    1.0/36.0,
    1.0/36.0,
    1.0/36.0
};
constexpr std::array<double, Q> opposite = {0,3,4,1,2,7,8,5,6};// массив с индексами противоположными знач индексами для Q
//базис векторы скоростей
constexpr std::array<int, Q> CX {0, 1, 0, -1, 0, 1, -1,-1 ,1};
constexpr std::array<int, Q> CY = { 0, 0, 1, 0, -1, 1, 1, -1, -1};
//сетка
const int NX = 450;
const int NY = 100;
// цилиндр
// const int cx = NX / 5;     
// const int cy = NY / 2;     
// const int radius = 12; 

// опыт юнга
const int rect_x = NX / 5;       // Позиция по оси X (где они начинаются)
const int rect_width = 15;       // Толщина прямоугольников
const int rect_height = 25;      // Высота каждого прямоугольника
const int central_gap = 20;      // Расстояние между ними (средняя щель)

// inline bool is_obstacle(int x, int y) {
//     int dx = x - cx;
//     int dy = y - cy;
//     return (dx * dx + dy * dy) <= (radius * radius);
// }  


inline bool is_obstacle(int x, int y) {
    // Проверяем, попал ли X в пределы толщины блоков
    if (x >= rect_x && x <= rect_x + rect_width) {
        
        int center_y = NY / 2; // Центр трубы (50)
        int top_rect_bottom = center_y - central_gap / 2; // 40
        int top_rect_top = top_rect_bottom - rect_height; // 15
        int bottom_rect_top = center_y + central_gap / 2; // 60
        int bottom_rect_bottom = bottom_rect_top + rect_height; // 85
        if (y >= top_rect_top && y <= top_rect_bottom) {
            return true;
        }
        if (y >= bottom_rect_top && y <= bottom_rect_bottom) {
            return true;
        }
    }
    return false;
}  


inline int index(int i, int x, int y){return i*(NX*NY) +  y*NX + x;}//SoA  
const double u_inflow = 0.06;// скорость потока насоса.
const double tau = 0.53; // чем ближе к 0.5 то нестаблинее(тупо 0ю5 не получится вязкость будет нулевая, а если устремить то получится очень малое)
//collision and stream obiedinenie
void apply_boundaries(std::vector<double>& f, int step) {
    double start_factor = std::min(1.0, (double)step / 1500.0);
    double current_u = u_inflow * start_factor;

    // Вход слева (Парабола)
    for(int y = 0; y < NY; y++) {
        double rho = 1.0;
        double rel_y = (double)y / (NY - 1); 
        double uy_profile = 4.0 * current_u * rel_y * (1.0 - rel_y);
        double u_sq = uy_profile * uy_profile;
        
        for(int i = 0; i < Q; i++) {
            double eu = CX[i] * uy_profile; 
            f[index(i, 0, y)] = W[i] * rho * (1.0 + 3.0 * eu + 4.5 * eu * eu - 1.5 * u_sq);
        }
    }
    
    // Выход справа
    for(int y = 0; y < NY; y++) {
        for (int i = 0; i < Q; i++) {
            f[index(i, NX - 1, y)] = f[index(i, NX - 2, y)];
        }
    }
}

// bool collide_stream(const std::vector<double>& f, std::vector<double>& f_new, int step) {
//     for(int y = 0; y < NY; y++) {
//         for(int x = 0; x < NX; x++) {
//             if (is_obstacle(x, y)) continue;

//             double rho = 0.0, ux = 0.0, uy = 0.0;
//             for(int i = 0; i < Q; i++) {
//                 double val = f[index(i, x, y)];
//                 rho += val;
//                 ux += val * CX[i]; 
//                 uy += val * CY[i]; 
//             }

//             if (std::isnan(rho) || std::isnan(ux)) {
//                 cout << "\n[КРАШ] Ошибка на шаге " << step << " в точке X:" << x << " Y:" << y << endl;
//                 return false; 
//             }

//             if (rho > 0) { ux /= rho; uy /= rho; }
//             double u_sq = ux * ux + uy * uy;

//             for(int i = 0; i < Q; i++) {
//                 double eu = CX[i] * ux + CY[i] * uy;
//                 double feq = W[i] * rho * (1.0 + 3.0 * eu + 4.5 * eu * eu - 1.5 * u_sq);
//                 double f_post_collision = f[index(i, x, y)] - (1.0 / tau) * (f[index(i, x, y)] - feq);
                
//                 int next_x = x + CX[i];
//                 int next_y = y + CY[i];
                
//                 if (next_x >= 0 && next_x < NX && next_y >= 0 && next_y < NY && !is_obstacle(next_x, next_y)) {
//                     f_new[index(i, next_x, next_y)] = f_post_collision;
//                 } 
//                 else if (next_y < 0 || next_y >= NY || is_obstacle(next_x, next_y)) {
//                     f_new[index(opposite[i], x, y)] = f_post_collision;
//                 }
//             }    
//         }
//     }
//     return true; 
// }

bool collide_stream(const std::vector<double>& f, std::vector<double>& f_new, int step) {
    bool success = true;

    // Распараллеливаем внешний цикл по строкам Y
    #pragma omp parallel for schedule(static) shared(success)
    for(int y = 0; y < NY; y++) {
        for(int x = 0; x < NX; x++) {
            if (is_obstacle(x, y)) continue;

            double rho = 0.0, ux = 0.0, uy = 0.0;
            for(int i = 0; i < Q; i++) {
                double val = f[index(i, x, y)];
                rho += val;
                ux += val * CX[i]; 
                uy += val * CY[i]; 
            }

            if (std::isnan(rho) || std::isnan(ux)) {
                #pragma omp critical
                {
                    success = false;
                }
                continue;
            }

            if (rho > 0) { ux /= rho; uy /= rho; }
            double u_sq = ux * ux + uy * uy;

            for(int i = 0; i < Q; i++) {
                double eu = CX[i] * ux + CY[i] * uy;
                double feq = W[i] * rho * (1.0 + 3.0 * eu + 4.5 * eu * eu - 1.5 * u_sq);
                double f_post_collision = f[index(i, x, y)] - (1.0 / tau) * (f[index(i, x, y)] - feq);
                
                int next_x = x + CX[i];
                int next_y = y + CY[i];
                
                if (next_x >= 0 && next_x < NX && next_y >= 0 && next_y < NY && !is_obstacle(next_x, next_y)) {
                    f_new[index(i, next_x, next_y)] = f_post_collision;
                } 
                else if (next_y < 0 || next_y >= NY || is_obstacle(next_x, next_y)) {
                    f_new[index(opposite[i], x, y)] = f_post_collision;
                }
            }    
        }
    }
    return success; 
}


void save_frame(const std::vector<double>& f, int step) {
    std::string filename = "frame_" + std::to_string(step) + ".ppm";
    std::ofstream out(filename);
    out << "P3\n" << NX << " " << NY << "\n255\n";

    for (int y = 0; y < NY; ++y) {
        for (int x = 0; x < NX; ++x) {
            if (is_obstacle(x, y)) {
                out << "255 255 255 "; // Рисуем стену белым цветом
                continue;
            }

            double rho = 0.0, ux = 0.0, uy = 0.0;
            for (int i = 0; i < Q; ++i) {
                double val = f[index(i, x, y)];
                rho += val;
                ux += val * CX[i];
                uy += val * CY[i];
            }
            if (rho > 0) { ux /= rho; uy /= rho; }

            double speed = std::sqrt(ux * ux + uy * uy);

            if (std::isnan(speed)) {
                out << "255 0 0 "; // Красный в случае ошибки
                continue;
            }

            int color = static_cast<int>(speed * 2500.0); 
            if (color > 255) color = 255;

            int r = color;       
            int g = color;       
            int b = color > 100 ? 255 : color + 150; 
            if (b > 255) b = 255;

            out << r << " " << g << " " << b << " ";
        }
        out << "\n";
    }
    out.close();
}

int main() {
    cout << "Available threads: " << omp_get_max_threads() << endl;
    std::vector<double> f(Q * NX * NY, 0.0);
    std::vector<double> f_new(Q * NX * NY, 0.0);
    
    double rho0 = 1.0; 
    
    // Параллельная инициализация
    #pragma omp parallel for schedule(static)
    for(int y = 0; y < NY; y++) {
        for(int x = 0; x < NX; x++) {
            for(int i = 0; i < Q; i++) {
                f[index(i, x, y)] = W[i] * rho0;
                f_new[index(i, x, y)] = f[index(i, x, y)];
            }
        }
    }

    const int max_step = 20000;
    double start_time = omp_get_wtime(); // Засекаем время старта

    for(int step = 0; step <= max_step; ++step) {
        apply_boundaries(f, step);
        
        if (!collide_stream(f, f_new, step)) {
            break; 
        }
        f.swap(f_new);
        
        if (step % 300 == 0) { 
            cout << "Step " << step << " finished." << endl;
            save_frame(f, step);
        }
    }

    double end_time = omp_get_wtime(); // Засекаем время окончания
    cout << "Simulation completed in " << (end_time - start_time) << " seconds." << endl;

    return 0;
}