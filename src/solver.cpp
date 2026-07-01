#include <vector>
#include <cmath>
#include <algorithm>
#include <omp.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h> 

namespace py = pybind11;

class LBMSolver {
private:
    const int NX;
    const int NY;
    const int rect_x;
    const int rect_width;
    const int rect_height;
    const int central_gap;
    const double u_max;

    std::vector<double> f;
    std::vector<double> f_new;
    int step_count;

    // Константы решетки D2Q9
    const std::array<double, 9> W = {4.0/9.0, 1.0/9.0, 1.0/9.0, 1.0/9.0, 1.0/9.0, 1.0/36.0, 1.0/36.0, 1.0/36.0, 1.0/36.0};
    const std::array<int, 9> opposite = {0, 3, 4, 1, 2, 7, 8, 5, 6};
    const std::array<int, 9> CX = {0, 1, 0, -1, 0, 1, -1, -1, 1};
    const std::array<int, 9> CY = {0, 0, 1, 0, -1, 1, 1, -1, -1};

    inline int index(int i, int x, int y) const { 
        return i * (NX * NY) + y * NX + x; 
    }

public:
    double tau;

    LBMSolver(int nx, int ny) 
        : NX(nx), NY(ny), 
          rect_x(nx / 5), rect_width(15), rect_height(25), central_gap(20),
          u_max(0.05), tau(0.55), step_count(0) 
    {
        f.resize(9 * NX * NY, 0.0);
        f_new.resize(9 * NX * NY, 0.0);
        reset();
    }

    bool is_obstacle(int x, int y) const {
        if (x >= rect_x && x <= rect_x + rect_width) {
            int center_y = NY / 2;
            int top_rect_bottom = center_y - central_gap / 2;
            int top_rect_top = top_rect_bottom - rect_height;
            int bottom_rect_top = center_y + central_gap / 2;
            int bottom_rect_bottom = bottom_rect_top + rect_height;

            if (y >= top_rect_top && y <= top_rect_bottom) return true;
            if (y >= bottom_rect_top && y <= bottom_rect_bottom) return true;
        }
        return false;
    }

    void reset() {
        step_count = 0;
        double rho0 = 1.0;
        #pragma omp parallel for schedule(static)
        for(int y = 0; y < NY; y++) {
            for(int x = 0; x < NX; x++) {
                for(int i = 0; i < 9; i++) {
                    f[index(i, x, y)] = W[i] * rho0;
                    f_new[index(i, x, y)] = f[index(i, x, y)];
                }
            }
        }
    }

    void apply_boundaries() {
        double start_factor = std::min(1.0, (double)step_count / 1500.0);
        double current_u = u_max * start_factor;

        for(int y = 0; y < NY; y++) {
            double rho = 1.0;
            double rel_y = (double)y / (NY - 1); 
            double uy_profile = 4.0 * current_u * rel_y * (1.0 - rel_y);
            double u_sq = uy_profile * uy_profile;
            
            for(int i = 0; i < 9; i++) {
                double eu = CX[i] * uy_profile; 
                f[index(i, 0, y)] = W[i] * rho * (1.0 + 3.0 * eu + 4.5 * eu * eu - 1.5 * u_sq);
            }
        }
        
        for(int y = 0; y < NY; y++) {
            for (int i = 0; i < 9; i++) {
                f[index(i, NX - 1, y)] = f[index(i, NX - 2, y)];
            }
        }
    }

    bool step() {
        apply_boundaries();
        bool success = true;

        #pragma omp parallel for schedule(static) shared(success)
        for(int y = 0; y < NY; y++) {
            for(int x = 0; x < NX; x++) {
                if (is_obstacle(x, y)) continue;

                double rho = 0.0, ux = 0.0, uy = 0.0;
                for(int i = 0; i < 9; i++) {
                    double val = f[index(i, x, y)];
                    rho += val;
                    ux += val * CX[i]; 
                    uy += val * CY[i]; 
                }

                if (std::isnan(rho) || std::isnan(ux)) {
                    #pragma omp critical
                    { success = false; }
                    continue;
                }

                if (rho > 0) { ux /= rho; uy /= rho; }
                double u_sq = ux * ux + uy * uy;

                for(int i = 0; i < 9; i++) {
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
        
        f.swap(f_new);
        step_count++;
        return success;
    }

    // Возвращает плоский массив скоростей размером NX * NY
    std::vector<double> get_speed_field() {
        std::vector<double> speed(NX * NY, 0.0);
        
        #pragma omp parallel for schedule(static)
        for(int y = 0; y < NY; y++) {
            for(int x = 0; x < NX; x++) {
                if (is_obstacle(x, y)) {
                    speed[y * NX + x] = -1.0; // Пометка препятствия
                    continue;
                }
                double rho = 0.0, ux = 0.0, uy = 0.0;
                for(int i = 0; i < 9; i++) {
                    double val = f[index(i, x, y)];
                    rho += val;
                    ux += val * CX[i];
                    uy += val * CY[i];
                }
                if (rho > 0) { ux /= rho; uy /= rho; }
                speed[y * NX + x] = std::sqrt(ux * ux + uy * uy);
            }
        }
        return speed;
    }

    // поле пллотности анализ давления
    std::vector<double> get_density_field() {
        std::vector<double> rho(NX * NY, 0.0);
        #pragma omp parallel for schedule(static)
        for(int y = 0; y < NY; y++) {
            for(int x = 0; x < NX; x++) {
                if (is_obstacle(x, y)) {
                    rho[y * NX + x] = -1.0; // Пометка препятствия
                    continue;
                }
                double local_rho = 0.0;
                for(int i = 0; i < 9; i++) {
                    local_rho += f[index(i, x, y)];
                }
                rho[y * NX + x] = local_rho;
            }
        }
        return rho;
    }

    int get_step_count() const { return step_count; }
};

// Блок pybind11 для экспорта класса в Python
PYBIND11_MODULE(lbm_solver, m) {
    m.doc() = "Lattice Boltzmann Method parallel solver module";
    py::class_<LBMSolver>(m, "LBMSolver")
        .def(py::init<int, int>(), py::arg("nx"), py::arg("ny"))
        .def("step", &LBMSolver::step)
        .def("reset", &LBMSolver::reset)
        .def("get_speed_field", &LBMSolver::get_speed_field)
        .def("is_obstacle", &LBMSolver::is_obstacle)
        .def("get_step_count", &LBMSolver::get_step_count);
}