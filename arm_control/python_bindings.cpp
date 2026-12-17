#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>   // 必须：Eigen::Vector2d 自动转换
#include "arm/wbc.hpp"

namespace py = pybind11;

PYBIND11_MODULE(arm_wbc, m) {
    m.def("wbc_solve", [](const Eigen::Vector2d& q,
                          const Eigen::Vector2d& qd,
                          const Eigen::Vector2d& a_des,
                          double tau_max, double eps) {
        auto r = arm::wbc_solve(q, qd, a_des, tau_max, eps);
        return py::make_tuple(r.tau, r.ok);
    },
    py::arg("q"),
    py::arg("qd"),
    py::arg("a_des"),
    py::arg("tau_max") = 50.0,
    py::arg("eps") = 1e-8);
}