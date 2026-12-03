#pragma once

#include "lab/units_and_sparse.hpp"

#include <string>
#include <vector>

namespace lab {

struct OpenClGpuSolveResult {
    bool opencl_dll_found = false;
    bool gpu_executed = false;
    std::string device_name = "CPU_FALLBACK_OPENMP";
    int compute_units = 0;
    int total_cells = 0;
    int iterations = 0;
    double elapsed_ms = 0.0;
    double l2_residual = 1.0;
    double center_temp_k = 0.0;
    bool valid = false;
};

struct OpenClCsrSolveResult {
    bool valid = false;
    bool converged = false;
    bool gpu_executed = false;
    std::string device_name = "CPU_FALLBACK_OPENMP";
    int compute_units = 0;
    int n_dofs = 0;
    int nnz = 0;
    int iterations = 0;
    int gpu_spmv_calls = 0;
    double elapsed_ms = 0.0;
    double initial_residual = 1.0;
    double final_residual = 1.0;
    double relative_residual = 1.0;
};

struct SchwarzDecompResult {
    bool valid = false;
    bool converged = false;
    int n_subdomains = 4;
    int total_cells = 0;
    int halo_ghost_cells = 0;
    int outer_schwarz_sweeps = 0;
    int omp_threads = 1;
    double single_thread_ms = 0.0;
    double parallel_ms = 0.0;
    double halo_continuity_err = 1.0;
    double relative_residual = 1.0;
};

struct LargeScaleDecompResult {
    bool valid = false;
    bool converged = false;
    bool mpi_compiled = false;
    int n_subdomains = 4;
    int n_dofs = 0;
    int outer_sweeps = 0;
    double relative_residual = 1.0;
    double elapsed_ms = 0.0;
};

struct OpenClFvmFluxResult {
    bool valid = false;
    bool gpu_executed = false;
    std::string device_name = "CPU_FALLBACK_OPENMP";
    int n_faces = 0;
    int iterations = 0;
    double mean_mass_flux = 0.0;
    double elapsed_ms = 0.0;
};

// Runtime-loaded OpenCL GPU 3D Poisson/Heat Relaxation Kernel (Intel/AMD/NVIDIA OpenCL ICD, safe OpenMP fallback).
OpenClGpuSolveResult solve_3d_poisson_opencl_gpu(
    int nx = 48,
    int ny = 48,
    int nz = 48,
    int iters = 60);

// GPU-resident OpenCL CSR SpMV + mixed-precision iterative refinement PCG for arbitrary FEA/CFD sparse systems.
OpenClCsrSolveResult solve_csr_opencl_gpu(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters = 400,
    double rel_tol = 1e-7);

// Overlapping Additive Schwarz + Recursive Coordinate Bisection Domain Decomposition (with non-blocking ghost halos).
SchwarzDecompResult solve_distributed_schwarz_domain_decomp(
    int nx = 40,
    int ny = 24,
    int nz = 24,
    int n_subdomains = 4);

// Partitioned sparse Additive-Schwarz solver (#ifdef LAB_HAS_MPI distributed path + OpenMP fallback).
LargeScaleDecompResult solve_mpi_or_schwarz_large_scale(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int n_subdomains = 4,
    int max_outer = 32,
    double rel_tol = 1e-7);

// OpenCL GPU Explicit Compressible Rusanov/HLLC Face Flux Sweep Kernel.
OpenClFvmFluxResult solve_fvm_flux_opencl_gpu(
    int n_faces = 4096,
    int iters = 30);

struct LargeScale1MResult {
    bool valid = false;
    bool converged = false;
    int dofs_solved = 0;
    int iterations = 0;
    int omp_threads = 1;
    double rel_residual = 1.0;
    double peak_ram_mib = 0.0;
    double elapsed_ms = 0.0;
    std::string backend;
};

// Out-of-core / Mixed-Precision 1,000,000+ DOF 3D Sparse Stencil Solver within strict <256 MiB RAM budget.
LargeScale1MResult solve_large_scale_csr_1m_dof(
    int nx = 100,
    int ny = 100,
    int nz = 100,
    int max_iters = 25,
    double rel_tol = 1e-3);

} // namespace lab
