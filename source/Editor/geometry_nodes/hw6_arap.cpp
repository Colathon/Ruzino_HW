#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseLU>
#include <algorithm>
#include <cmath>
#include <iostream>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "spdlog/spdlog.h" 

#include "GCore/Components.h"
#include "GCore/Components/MeshComponent.h"
#include "GCore/GOP.h"
#include "GCore/util_openmesh_bind.h"
#include "geom_node_base.h"
#include "nodes/core/def/node_def.hpp"

NODE_DEF_OPEN_SCOPE

NODE_DECLARATION_FUNCTION(hw6_arap)
{
    b.add_input<Geometry>("Input");
    b.add_input<Geometry>("Init_UV");
    b.add_input<int>("Iterations").default_val(20).min(1).max(500);
    // 新增：算法模式选择 (0: ARAP, 1: ASAP, 2: Hybrid)
    b.add_input<int>("Mode").default_val(0).min(0).max(2);
    // 新增：Hybrid 参数 Lambda
    b.add_input<float>("Lambda").default_val(1.0f).min(0.0f).max(100.0f);
    
    b.add_output<std::vector<glm::vec2>>("OutputUV");
    b.add_output<Geometry>("FlatMesh");
}

NODE_EXECUTION_FUNCTION(hw6_arap)
{
    auto input = params.get_input<Geometry>("Input");
    auto init_uv = params.get_input<Geometry>("Init_UV");
    int iterations = params.get_input<int>("Iterations");
    int mode = params.get_input<int>("Mode");
    float lambda = params.get_input<float>("Lambda");

    if (!input.get_component<MeshComponent>() || !init_uv.get_component<MeshComponent>()) {
        spdlog::error("ARAP: Need both 3D Geometry and Init_UV Geometry.");
        return false; 
    }

    auto mesh_3d = operand_to_openmesh(&input);
    auto mesh_2d = operand_to_openmesh(&init_uv);

    int n_verts = static_cast<int>(mesh_3d->n_vertices());
    if (n_verts == 0 || n_verts != mesh_2d->n_vertices()) {
        spdlog::error("ARAP: Invalid or mismatched meshes.");
        return false;
    }

#ifdef _OPENMP
    spdlog::info("🔥 OpenMP is ON! Max threads: {}", omp_get_max_threads());
#else
    spdlog::warn("🐢 OpenMP is OFF! Running in single thread.");
#endif

    /* ----------------------------- Preprocess ------------------------------- */
    struct TriData {
        int v[3];
        double area;
        Eigen::Matrix<double, 3, 2> G; 
    };
    std::vector<TriData> tri_data;
    tri_data.reserve(mesh_3d->n_faces());

    for (auto f_it = mesh_3d->faces_begin(); f_it != mesh_3d->faces_end(); ++f_it) {
        auto fv_it = mesh_3d->cfv_iter(*f_it);
        int v0 = fv_it->idx(); ++fv_it;
        int v1 = fv_it->idx(); ++fv_it;
        int v2 = fv_it->idx();

        auto p0 = mesh_3d->point(mesh_3d->vertex_handle(v0));
        auto p1 = mesh_3d->point(mesh_3d->vertex_handle(v1));
        auto p2 = mesh_3d->point(mesh_3d->vertex_handle(v2));

        Eigen::Vector3d e1(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
        Eigen::Vector3d e2(p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]);

        double l1 = e1.norm();
        double l2 = e2.norm();
        if (l1 < 1e-8 || l2 < 1e-8) continue;

        double cos_t = e1.dot(e2) / (l1 * l2);
        cos_t = std::max(-1.0, std::min(1.0, cos_t));
        double sin_t = std::sqrt(1.0 - cos_t * cos_t);

        Eigen::Vector2d x1(l1, 0.0);
        Eigen::Vector2d x2(l2 * cos_t, l2 * sin_t);

        double area = 0.5 * l1 * x2.y();
        if (area < 1e-8) continue;

        Eigen::Matrix2d X;
        X << x1.x(), x2.x(),
             0.0,    x2.y();

        Eigen::Matrix2d X_inv_T = X.inverse().transpose();
        Eigen::Vector2d grad1 = X_inv_T.col(0);
        Eigen::Vector2d grad2 = X_inv_T.col(1);
        Eigen::Vector2d grad0 = -grad1 - grad2;

        TriData td;
        td.v[0] = v0; td.v[1] = v1; td.v[2] = v2;
        td.area = area;
        td.G.row(0) = grad0.transpose();
        td.G.row(1) = grad1.transpose();
        td.G.row(2) = grad2.transpose();

        tri_data.push_back(td);
    }

    /* -------------------------- Boundary Conditions ------------------------- */
    bool fix_two_points = (mode != 0); 
    
    int fixed_v1 = 0; 
    auto p1 = mesh_2d->point(mesh_2d->vertex_handle(fixed_v1));
    Eigen::Vector2d uv1(p1[0], p1[1]);

    int fixed_v2 = 0;
    Eigen::Vector2d uv2(0, 0);
    if (fix_two_points) {
        double max_dist_sq = 0;
        for (int i = 1; i < n_verts; ++i) {
            auto p = mesh_2d->point(mesh_2d->vertex_handle(i));
            double dist_sq = (p[0] - p1[0]) * (p[0] - p1[0]) + (p[1] - p1[1]) * (p[1] - p1[1]);
            if (dist_sq > max_dist_sq) {
                max_dist_sq = dist_sq;
                fixed_v2 = i;
            }
        }
        auto p2 = mesh_2d->point(mesh_2d->vertex_handle(fixed_v2));
        uv2 = Eigen::Vector2d(p2[0], p2[1]);
    }

    /* ----------------------------- Global Matrix ---------------------------- */
    std::vector<Eigen::Triplet<double>> triplets;

    for (size_t k = 0; k < tri_data.size(); ++k) {
        const TriData& td = tri_data[k];
        Eigen::Matrix3d L_local = td.area * td.G * td.G.transpose();
        for (int i = 0; i < 3; ++i) {
            if (td.v[i] == fixed_v1) continue; 
            if (fix_two_points && td.v[i] == fixed_v2) continue;
            for (int j = 0; j < 3; ++j) {
                triplets.push_back(Eigen::Triplet<double>(td.v[i], td.v[j], L_local(i, j)));
            }
        }
    }
    
    triplets.push_back(Eigen::Triplet<double>(fixed_v1, fixed_v1, 1.0));
    if (fix_two_points) {
        triplets.push_back(Eigen::Triplet<double>(fixed_v2, fixed_v2, 1.0));
    }

    Eigen::SparseMatrix<double> L(n_verts, n_verts);
    L.setFromTriplets(triplets.begin(), triplets.end());
    L.makeCompressed();

    Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;
    solver.compute(L);
    if (solver.info() != Eigen::Success) {
        spdlog::error("Matrix factorization failed!");
        return false;
    }

    /* ----------------------------- Iteration Setup -------------------------- */
    Eigen::MatrixXd U(2, n_verts);
    for (int i = 0; i < n_verts; ++i) {
        auto pt = mesh_2d->point(mesh_2d->vertex_handle(i));
        U(0, i) = pt[0];
        U(1, i) = pt[1];
    }

    /* ----------------------------- ARAP/ASAP Alternating -------------------- */
    for (int iter = 0; iter < iterations; ++iter) {
        Eigen::MatrixXd RHS = Eigen::MatrixXd::Zero(n_verts, 2);

        #pragma omp parallel
        {
            Eigen::MatrixXd RHS_local = Eigen::MatrixXd::Zero(n_verts, 2);

            #pragma omp for
            for (int f = 0; f < static_cast<int>(tri_data.size()); ++f) {
                const TriData& td = tri_data[f];

                Eigen::Matrix<double, 2, 3> U_local;
                U_local.col(0) = U.col(td.v[0]);
                U_local.col(1) = U.col(td.v[1]);
                U_local.col(2) = U.col(td.v[2]);

                Eigen::Matrix2d J = U_local * td.G;
                Eigen::JacobiSVD<Eigen::Matrix2d> svd(J, Eigen::ComputeFullU | Eigen::ComputeFullV);
                
                Eigen::Matrix2d U_mat = svd.matrixU();
                Eigen::Matrix2d V_mat = svd.matrixV();

                if (U_mat.determinant() * V_mat.determinant() < 0) {
                    V_mat.col(1) *= -1.0;
                }
                Eigen::Matrix2d R_t = U_mat * V_mat.transpose();

                // ASAP 和 Hybrid 的缩放系数计算
                double s = 1.0; 
                if (mode == 1 || mode == 2) {
                    double sigma1 = svd.singularValues()(0);
                    double sigma2 = svd.singularValues()(1);
                    if (mode == 1) { // ASAP
                        s = (sigma1 + sigma2) / 2.0;
                    } else { // Hybrid
                        s = (sigma1 + sigma2 + 2.0 * lambda) / (2.0 + 2.0 * lambda);
                    }
                }

                Eigen::Matrix2d L_t = s * R_t;
                Eigen::Matrix<double, 3, 2> rhs_contribution = td.area * td.G * L_t.transpose();
                
                for (int i = 0; i < 3; ++i) {
                    if (td.v[i] != fixed_v1 && (!fix_two_points || td.v[i] != fixed_v2)) {
                        RHS_local.row(td.v[i]) += rhs_contribution.row(i);
                    }
                }
            }

            #pragma omp critical
            {
                RHS += RHS_local;
            }
        }

        // 强加边界条件
        RHS.row(fixed_v1) = uv1.transpose();
        if (fix_two_points) {
            RHS.row(fixed_v2) = uv2.transpose();
        }

        Eigen::MatrixXd U_new = solver.solve(RHS);
        U = U_new.transpose();
    }

    /* ----------------------------- Postprocess ------------------------------ */
    std::vector<glm::vec2> uv_result(n_verts);
    for (int i = 0; i < n_verts; ++i) {
        uv_result[i] = glm::vec2(U(0, i), U(1, i));
    }

    params.set_output("OutputUV", uv_result);
    auto flat_mesh = operand_to_openmesh(&input);
    for (int i = 0; i < n_verts; ++i) {
        auto vh = flat_mesh->vertex_handle(i);
        auto p = flat_mesh->point(vh);
        p[0] = static_cast<float>(U(0, i)); 
        p[1] = static_cast<float>(U(1, i)); 
        p[2] = 0.0f; 
        flat_mesh->set_point(vh, p);
    }
    auto flat_geom = openmesh_to_operand(flat_mesh.get());
    params.set_output("FlatMesh", std::move(*flat_geom));
    return true;
}

NODE_DECLARATION_UI(hw6_arap);

NODE_DEF_CLOSE_SCOPE