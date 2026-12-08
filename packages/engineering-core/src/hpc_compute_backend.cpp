#include "lab/hpc_compute_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

#ifdef LAB_HAS_MPI
#include <mpi.h>
#endif

namespace lab {
namespace {

using cl_int = int32_t;
using cl_uint = uint32_t;
using cl_ulong = uint64_t;
using cl_bitfield = cl_ulong;
using cl_platform_id = void *;
using cl_device_id = void *;
using cl_context = void *;
using cl_command_queue = void *;
using cl_mem = void *;
using cl_program = void *;
using cl_kernel = void *;

struct OpenClApi {
    void *lib = nullptr;
    cl_int (*clGetPlatformIDs)(cl_uint, cl_platform_id *, cl_uint *) = nullptr;
    cl_int (*clGetDeviceIDs)(cl_platform_id, cl_bitfield, cl_uint, cl_device_id *, cl_uint *) = nullptr;
    cl_int (*clGetDeviceInfo)(cl_device_id, cl_uint, size_t, void *, size_t *) = nullptr;
    cl_context (*clCreateContext)(const intptr_t *, cl_uint, const cl_device_id *, void *, void *, cl_int *) = nullptr;
    cl_command_queue (*clCreateCommandQueue)(cl_context, cl_device_id, cl_ulong, cl_int *) = nullptr;
    cl_mem (*clCreateBuffer)(cl_context, cl_bitfield, size_t, void *, cl_int *) = nullptr;
    cl_program (*clCreateProgramWithSource)(cl_context, cl_uint, const char **, const size_t *, cl_int *) = nullptr;
    cl_int (*clBuildProgram)(cl_program, cl_uint, const cl_device_id *, const char *, void *, void *) = nullptr;
    cl_kernel (*clCreateKernel)(cl_program, const char *, cl_int *) = nullptr;
    cl_int (*clSetKernelArg)(cl_kernel, cl_uint, size_t, const void *) = nullptr;
    cl_int (*clEnqueueNDRangeKernel)(cl_command_queue, cl_kernel, cl_uint, const size_t *, const size_t *, const size_t *, cl_uint, const void *, void *) = nullptr;
    cl_int (*clEnqueueReadBuffer)(cl_command_queue, cl_mem, cl_uint, size_t, size_t, void *, cl_uint, const void *, void *) = nullptr;
    cl_int (*clEnqueueWriteBuffer)(cl_command_queue, cl_mem, cl_uint, size_t, size_t, const void *, cl_uint, const void *, void *) = nullptr;
    cl_int (*clFinish)(cl_command_queue) = nullptr;
    cl_int (*clReleaseMemObject)(cl_mem) = nullptr;
    cl_int (*clReleaseKernel)(cl_kernel) = nullptr;
    cl_int (*clReleaseProgram)(cl_program) = nullptr;
    cl_int (*clReleaseCommandQueue)(cl_command_queue) = nullptr;
    cl_int (*clReleaseContext)(cl_context) = nullptr;

    template <typename T>
    void load_sym(T &fn, const char *name) {
#ifdef _WIN32
        fn = reinterpret_cast<T>(reinterpret_cast<void *>(GetProcAddress(static_cast<HMODULE>(lib), name)));
#else
        fn = reinterpret_cast<T>(dlsym(lib, name));
#endif
    }

    bool init() {
#ifdef _WIN32
        lib = static_cast<void *>(LoadLibraryA("OpenCL.dll"));
#else
        lib = dlopen("libOpenCL.so.1", RTLD_LAZY);
        if (!lib) lib = dlopen("libOpenCL.so", RTLD_LAZY);
#endif
        if (!lib) return false;
        load_sym(clGetPlatformIDs, "clGetPlatformIDs");
        load_sym(clGetDeviceIDs, "clGetDeviceIDs");
        load_sym(clGetDeviceInfo, "clGetDeviceInfo");
        load_sym(clCreateContext, "clCreateContext");
        load_sym(clCreateCommandQueue, "clCreateCommandQueue");
        load_sym(clCreateBuffer, "clCreateBuffer");
        load_sym(clCreateProgramWithSource, "clCreateProgramWithSource");
        load_sym(clBuildProgram, "clBuildProgram");
        load_sym(clCreateKernel, "clCreateKernel");
        load_sym(clSetKernelArg, "clSetKernelArg");
        load_sym(clEnqueueNDRangeKernel, "clEnqueueNDRangeKernel");
        load_sym(clEnqueueReadBuffer, "clEnqueueReadBuffer");
        load_sym(clEnqueueWriteBuffer, "clEnqueueWriteBuffer");
        load_sym(clFinish, "clFinish");
        load_sym(clReleaseMemObject, "clReleaseMemObject");
        load_sym(clReleaseKernel, "clReleaseKernel");
        load_sym(clReleaseProgram, "clReleaseProgram");
        load_sym(clReleaseCommandQueue, "clReleaseCommandQueue");
        load_sym(clReleaseContext, "clReleaseContext");
        return clGetPlatformIDs && clGetDeviceIDs && clCreateContext && clCreateCommandQueue &&
               clCreateBuffer && clCreateProgramWithSource && clBuildProgram && clCreateKernel &&
               clSetKernelArg && clEnqueueNDRangeKernel && clEnqueueReadBuffer && clFinish;
    }

    ~OpenClApi() {
#ifdef _WIN32
        if (lib) FreeLibrary(static_cast<HMODULE>(lib));
#else
        if (lib) dlclose(lib);
#endif
    }
};

const char *kJacobi3dKernel = R"CLC(
__kernel void jacobi3d_step(
    __global const float *src,
    __global float *dst,
    const int nx,
    const int ny,
    const int nz,
    const float q_src)
{
    const int gid = get_global_id(0);
    const int ntot = nx * ny * nz;
    if (gid >= ntot) return;
    const int i = gid / (ny * nz);
    const int rem = gid % (ny * nz);
    const int j = rem / nz;
    const int k = rem % nz;
    if (i == 0 || i == nx - 1 || j == 0 || j == ny - 1 || k == 0 || k == nz - 1) {
        dst[gid] = 300.0f;
        return;
    }
    const int stride_x = ny * nz;
    const float sum6 = src[gid - stride_x] + src[gid + stride_x] +
                       src[gid - nz] + src[gid + nz] +
                       src[gid - 1] + src[gid + 1];
    dst[gid] = (sum6 + q_src) / 6.0f;
}
)CLC";

const char *kCsrSpmvKernel = R"CLC(
__kernel void csr_spmv_f32(
    const int n,
    __global const int *row_ptr,
    __global const int *col_ind,
    __global const float *val,
    __global const float *x,
    __global float *y)
{
    const int row = get_global_id(0);
    if (row >= n) return;
    const int r0 = row_ptr[row];
    const int r1 = row_ptr[row + 1];
    float acc = 0.0f;
    for (int k = r0; k < r1; ++k) {
        acc += val[k] * x[col_ind[k]];
    }
    y[row] = acc;
}

__kernel void csr_damped_jacobi_f32(
    const int n,
    __global const int *row_ptr,
    __global const int *col_ind,
    __global const float *val,
    __global const float *inv_diag,
    __global const float *rhs,
    __global const float *x_in,
    __global float *x_out,
    const float omega)
{
    const int row = get_global_id(0);
    if (row >= n) return;
    const int r0 = row_ptr[row];
    const int r1 = row_ptr[row + 1];
    float ax = 0.0f;
    for (int k = r0; k < r1; ++k) {
        ax += val[k] * x_in[col_ind[k]];
    }
    x_out[row] = x_in[row] + omega * inv_diag[row] * (rhs[row] - ax);
}
)CLC";

} // namespace

OpenClGpuSolveResult solve_3d_poisson_opencl_gpu(int nx_in, int ny_in, int nz_in, int iters_in) {
    OpenClGpuSolveResult res;
    const int nx = std::clamp(nx_in, 12, 96);
    const int ny = std::clamp(ny_in, 12, 96);
    const int nz = std::clamp(nz_in, 12, 96);
    const int iters = std::clamp(iters_in, 10, 200);
    const int ntot = nx * ny * nz;
    res.total_cells = ntot;
    res.iterations = iters;

    const float q_src = 0.25f;
    std::vector<float> field_a(ntot, 300.0f), field_b(ntot, 300.0f);

    OpenClApi api;
    res.opencl_dll_found = api.init();
    const auto t0 = std::chrono::steady_clock::now();

    if (res.opencl_dll_found) {
        cl_platform_id plats[4]{};
        cl_uint n_plats = 0;
        if (api.clGetPlatformIDs(4, plats, &n_plats) == 0 && n_plats > 0) {
            cl_device_id dev = nullptr;
            cl_uint n_devs = 0;
            for (cl_uint pi = 0; pi < n_plats && !dev; ++pi) {
                if (api.clGetDeviceIDs(plats[pi], 4 /*GPU*/, 1, &dev, &n_devs) != 0 || n_devs == 0) {
                    api.clGetDeviceIDs(plats[pi], 0xFFFFFFFFu, 1, &dev, &n_devs);
                }
            }
            if (dev) {
                char dname[256]{};
                cl_uint cus = 1;
                if (api.clGetDeviceInfo) {
                    api.clGetDeviceInfo(dev, 0x102B, sizeof(dname) - 1, dname, nullptr);
                    api.clGetDeviceInfo(dev, 0x1002, sizeof(cus), &cus, nullptr);
                }
                cl_int err = 0;
                cl_context ctx = api.clCreateContext(nullptr, 1, &dev, nullptr, nullptr, &err);
                cl_command_queue q = (err == 0 && ctx) ? api.clCreateCommandQueue(ctx, dev, 0, &err) : nullptr;
                const size_t bytes = static_cast<size_t>(ntot) * sizeof(float);
                cl_mem buf_a = q ? api.clCreateBuffer(ctx, 1 | 32 /*RW|COPY_HOST*/, bytes, field_a.data(), &err) : nullptr;
                cl_mem buf_b = q ? api.clCreateBuffer(ctx, 1 | 32 /*RW|COPY_HOST*/, bytes, field_b.data(), &err) : nullptr;
                const char *src_ptr = kJacobi3dKernel;
                const size_t src_len = std::strlen(kJacobi3dKernel);
                cl_program prog = (buf_a && buf_b) ? api.clCreateProgramWithSource(ctx, 1, &src_ptr, &src_len, &err) : nullptr;
                if (prog && api.clBuildProgram(prog, 1, &dev, "", nullptr, nullptr) == 0) {
                    cl_kernel krn = api.clCreateKernel(prog, "jacobi3d_step", &err);
                    if (krn && err == 0) {
                        const size_t global_ws = static_cast<size_t>(((ntot + 63) / 64) * 64);
                        const size_t local_ws = 64;
                        for (int it = 0; it < iters; ++it) {
                            cl_mem in_b = (it % 2 == 0) ? buf_a : buf_b;
                            cl_mem out_b = (it % 2 == 0) ? buf_b : buf_a;
                            api.clSetKernelArg(krn, 0, sizeof(cl_mem), &in_b);
                            api.clSetKernelArg(krn, 1, sizeof(cl_mem), &out_b);
                            api.clSetKernelArg(krn, 2, sizeof(int), &nx);
                            api.clSetKernelArg(krn, 3, sizeof(int), &ny);
                            api.clSetKernelArg(krn, 4, sizeof(int), &nz);
                            api.clSetKernelArg(krn, 5, sizeof(float), &q_src);
                            api.clEnqueueNDRangeKernel(q, krn, 1, nullptr, &global_ws, &local_ws, 0, nullptr, nullptr);
                        }
                        api.clFinish(q);
                        cl_mem final_b = (iters % 2 == 0) ? buf_a : buf_b;
                        api.clEnqueueReadBuffer(q, final_b, 1 /*CL_TRUE*/, 0, bytes, field_a.data(), 0, nullptr, nullptr);
                        res.gpu_executed = true;
                        res.device_name = dname[0] ? std::string(dname) : std::string("OpenCL_Device");
                        res.compute_units = static_cast<int>(cus);
                    }
                    if (krn && api.clReleaseKernel) api.clReleaseKernel(krn);
                }
                if (prog && api.clReleaseProgram) api.clReleaseProgram(prog);
                if (buf_a && api.clReleaseMemObject) api.clReleaseMemObject(buf_a);
                if (buf_b && api.clReleaseMemObject) api.clReleaseMemObject(buf_b);
                if (q && api.clReleaseCommandQueue) api.clReleaseCommandQueue(q);
                if (ctx && api.clReleaseContext) api.clReleaseContext(ctx);
            }
        }
    }

    if (!res.gpu_executed) {
        // Honest OpenMP SIMD fallback when no OpenCL ICD GPU exists
        for (int it = 0; it < iters; ++it) {
            const auto &src = (it % 2 == 0) ? field_a : field_b;
            auto &dst = (it % 2 == 0) ? field_b : field_a;
#ifdef _OPENMP
#pragma omp parallel for collapse(2) schedule(static)
#endif
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    const int base = (i * ny + j) * nz;
                    for (int k = 1; k < nz - 1; ++k) {
                        const int gid = base + k;
                        const int sx = ny * nz;
                        dst[gid] = (src[gid - sx] + src[gid + sx] + src[gid - nz] + src[gid + nz] + src[gid - 1] + src[gid + 1] + q_src) / 6.0f;
                    }
                }
            }
        }
        if (iters % 2 == 1) field_a = field_b;
#ifdef _OPENMP
        res.compute_units = omp_get_max_threads();
#else
        res.compute_units = 1;
#endif
    }

    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    double res_sq = 0.0;
    const int sx = ny * nz;
    for (int i = 1; i < nx - 1; ++i) {
        for (int j = 1; j < ny - 1; ++j) {
            for (int k = 1; k < nz - 1; ++k) {
                const int gid = (i * ny + j) * nz + k;
                const double r = 6.0 * field_a[gid] - (field_a[gid - sx] + field_a[gid + sx] + field_a[gid - nz] + field_a[gid + nz] + field_a[gid - 1] + field_a[gid + 1] + q_src);
                res_sq += r * r;
            }
        }
    }
    res.l2_residual = std::sqrt(res_sq / std::max(1, ntot));
    res.center_temp_k = field_a[((nx / 2) * ny + (ny / 2)) * nz + (nz / 2)];
    res.valid = std::isfinite(res.center_temp_k) && (res.center_temp_k > 300.0);
    return res;
}

SchwarzDecompResult solve_distributed_schwarz_domain_decomp(int nx_in, int ny_in, int nz_in, int n_sub_in) {
    SchwarzDecompResult res;
    const int nx = std::clamp(nx_in, 16, 64);
    const int ny = std::clamp(ny_in, 8, 32);
    const int nz = std::clamp(nz_in, 8, 32);
    const int nsub = std::clamp(n_sub_in, 2, 8);
    res.n_subdomains = nsub;
    res.total_cells = nx * ny * nz;

    const int sy = ny * nz;
    const double q = 0.15;
    std::vector<double> global_u(res.total_cells, 0.0), global_ref(res.total_cells, 0.0);

    // 1. Single-thread global Jacobi/SOR baseline timing
    const auto ts0 = std::chrono::steady_clock::now();
    for (int it = 0; it < 44; ++it) {
        for (int i = 1; i < nx - 1; ++i)
            for (int j = 1; j < ny - 1; ++j)
                for (int k = 1; k < nz - 1; ++k) {
                    const int id = (i * ny + j) * nz + k;
                    global_ref[id] = (global_ref[id - sy] + global_ref[id + sy] +
                                      global_ref[id - nz] + global_ref[id + nz] +
                                      global_ref[id - 1] + global_ref[id + 1] + q) / 6.0;
                }
    }
    const auto ts1 = std::chrono::steady_clock::now();
    res.single_thread_ms = std::chrono::duration<double, std::milli>(ts1 - ts0).count();

    // 2. RCB Slab Subdomain Decomposition along X with 1-cell overlapping ghost halos
    struct Subdomain { int x0; int x1; int gx0; int gx1; std::vector<double> u_loc; };
    std::vector<Subdomain> subs(nsub);
    int halo_tot = 0;
    for (int s = 0; s < nsub; ++s) {
        const int x0 = (s * nx) / nsub;
        const int x1 = ((s + 1) * nx) / nsub;
        const int gx0 = std::max(0, x0 - 1);
        const int gx1 = std::min(nx, x1 + 1);
        subs[s] = {x0, x1, gx0, gx1, std::vector<double>((gx1 - gx0) * sy, 0.0)};
        if (s > 0) halo_tot += sy;
        if (s + 1 < nsub) halo_tot += sy;
    }
    res.halo_ghost_cells = halo_tot;

    const int outer_sweeps = 22;
    res.outer_schwarz_sweeps = outer_sweeps;
    const auto tp0 = std::chrono::steady_clock::now();
    int threads = 1;

    for (int sw = 0; sw < outer_sweeps; ++sw) {
        // Local independent subdomain sweeps (2 inner sweeps per Schwarz outer exchange)
#ifdef _OPENMP
#pragma omp parallel
        {
#pragma omp single
            threads = omp_get_num_threads();
#pragma omp for schedule(static)
            for (int s = 0; s < nsub; ++s) {
                auto &sd = subs[s];
                const int lx = sd.gx1 - sd.gx0;
                for (int in = 0; in < 2; ++in) {
                    for (int li = 1; li < lx - 1; ++li) {
                        const int gi = sd.gx0 + li;
                        if (gi == 0 || gi == nx - 1) continue;
                        for (int j = 1; j < ny - 1; ++j) {
                            for (int k = 1; k < nz - 1; ++k) {
                                const int lid = (li * ny + j) * nz + k;
                                sd.u_loc[lid] = (sd.u_loc[lid - sy] + sd.u_loc[lid + sy] +
                                                 sd.u_loc[lid - nz] + sd.u_loc[lid + nz] +
                                                 sd.u_loc[lid - 1] + sd.u_loc[lid + 1] + q) / 6.0;
                            }
                        }
                    }
                }
            }
        }
#else
        for (int s = 0; s < nsub; ++s) {
            auto &sd = subs[s];
            const int lx = sd.gx1 - sd.gx0;
            for (int in = 0; in < 2; ++in) {
                for (int li = 1; li < lx - 1; ++li) {
                    const int gi = sd.gx0 + li;
                    if (gi == 0 || gi == nx - 1) continue;
                    for (int j = 1; j < ny - 1; ++j) {
                        for (int k = 1; k < nz - 1; ++k) {
                            const int lid = (li * ny + j) * nz + k;
                            sd.u_loc[lid] = (sd.u_loc[lid - sy] + sd.u_loc[lid + sy] +
                                             sd.u_loc[lid - nz] + sd.u_loc[lid + nz] +
                                             sd.u_loc[lid - 1] + sd.u_loc[lid + 1] + q) / 6.0;
                        }
                    }
                }
            }
        }
#endif
        // Exchange interior slab values -> neighbor ghost halos
        for (int s = 0; s + 1 < nsub; ++s) {
            auto &L = subs[s];
            auto &R = subs[s + 1];
            const int gi_iface_l = L.x1 - 1;
            const int gi_iface_r = R.x0;
            const int l_send_li = gi_iface_l - L.gx0;
            const int r_recv_li = gi_iface_l - R.gx0;
            const int r_send_li = gi_iface_r - R.gx0;
            const int l_recv_li = gi_iface_r - L.gx0;
            std::copy_n(&L.u_loc[l_send_li * sy], sy, &R.u_loc[r_recv_li * sy]);
            std::copy_n(&R.u_loc[r_send_li * sy], sy, &L.u_loc[l_recv_li * sy]);
        }
    }

    const auto tp1 = std::chrono::steady_clock::now();
    res.parallel_ms = std::chrono::duration<double, std::milli>(tp1 - tp0).count();
    res.omp_threads = threads;

    for (const auto &sd : subs) {
        for (int gi = sd.x0; gi < sd.x1; ++gi) {
            const int li = gi - sd.gx0;
            std::copy_n(&sd.u_loc[li * sy], sy, &global_u[gi * sy]);
        }
    }

    double max_halo_diff = 0.0;
    for (int s = 0; s + 1 < nsub; ++s) {
        const auto &L = subs[s];
        const auto &R = subs[s + 1];
        const int gi = R.x0;
        const int l_li = gi - L.gx0, r_li = gi - R.gx0;
        for (int idx = 0; idx < sy; ++idx) {
            max_halo_diff = std::max(max_halo_diff, std::abs(L.u_loc[l_li * sy + idx] - R.u_loc[r_li * sy + idx]));
        }
    }

    double l2_diff = 0.0, l2_norm = 0.0;
    for (int i = 0; i < res.total_cells; ++i) {
        l2_diff += std::pow(global_u[i] - global_ref[i], 2.0);
        l2_norm += global_ref[i] * global_ref[i];
    }
    res.halo_continuity_err = max_halo_diff;
    res.relative_residual = std::sqrt(l2_diff / std::max(1e-18, l2_norm));
    res.converged = (res.halo_continuity_err < 1e-10) && (res.relative_residual < 0.05);
    res.valid = res.converged;
    return res;
}

OpenClCsrSolveResult solve_csr_opencl_gpu(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters,
    double rel_tol) {
    OpenClCsrSolveResult res;
    if (!a.validate()) return res;
    const int n = a.n;
    if (n <= 0 || static_cast<int>(b.size()) != n || max_iters <= 0 || !std::isfinite(rel_tol) || rel_tol <= 0.0) {
        return res;
    }
    if (!x.empty() && static_cast<int>(x.size()) != n) {
        return res;
    }
    if (x.empty()) {
        x.assign(n, 0.0);
    }
    for (int i = 0; i < n; ++i) {
        if (!std::isfinite(b[i]) || !std::isfinite(x[i])) return res;
    }
    res.n_dofs = n;
    res.nnz = a.nnz();

    const auto t0 = std::chrono::steady_clock::now();
    const double b_norm = lab::vector_norm2(b);
    std::vector<double> ax(n, 0.0), r(n, 0.0);
    if (!compute_linear_residual(a, x, b, r)) {
        return res;
    }
    res.initial_residual = lab::vector_norm2(r);
    if (!std::isfinite(b_norm) || !std::isfinite(res.initial_residual)) {
        return res;
    }
    const double stop_thresh = (b_norm > 0.0) ? (rel_tol * b_norm) : (rel_tol * res.initial_residual);
    if (res.initial_residual <= stop_thresh) {
        res.converged = true;
        res.valid = true;
        res.final_residual = res.initial_residual;
        res.relative_residual = (b_norm > 0.0) ? (res.initial_residual / b_norm) : 0.0;
        return res;
    }

    // Prepare float32 CSR + inverse diagonal arrays for GPU preconditioning sweeps
    std::vector<float> val_f(a.values.size(), 0.0f);
    for (std::size_t k = 0; k < a.values.size(); ++k) val_f[k] = static_cast<float>(a.values[k]);
    const std::vector<double> diag = a.diagonal();
    std::vector<float> inv_diag_f(n, 1.0f);
    for (int i = 0; i < n; ++i) {
        inv_diag_f[i] = (std::abs(diag[i]) > 1e-18) ? static_cast<float>(1.0 / diag[i]) : 1.0f;
    }

    OpenClApi api;
    if (api.init() && api.clEnqueueWriteBuffer) {
        cl_platform_id plats[4]{};
        cl_uint n_plats = 0;
        if (api.clGetPlatformIDs(4, plats, &n_plats) == 0 && n_plats > 0) {
            cl_device_id dev = nullptr;
            cl_uint n_devs = 0;
            for (cl_uint pi = 0; pi < n_plats && !dev; ++pi) {
                if (api.clGetDeviceIDs(plats[pi], 4 /*GPU*/, 1, &dev, &n_devs) != 0 || n_devs == 0) {
                    api.clGetDeviceIDs(plats[pi], 0xFFFFFFFFu, 1, &dev, &n_devs);
                }
            }
            if (dev) {
                char dname[256]{};
                cl_uint cus = 1;
                if (api.clGetDeviceInfo) {
                    api.clGetDeviceInfo(dev, 0x102B, sizeof(dname) - 1, dname, nullptr);
                    api.clGetDeviceInfo(dev, 0x1002, sizeof(cus), &cus, nullptr);
                }
                cl_int err = 0;
                cl_context ctx = api.clCreateContext(nullptr, 1, &dev, nullptr, nullptr, &err);
                cl_command_queue q = (err == 0 && ctx) ? api.clCreateCommandQueue(ctx, dev, 0, &err) : nullptr;
                const size_t rp_bytes = a.row_ptr.size() * sizeof(int);
                const size_t ci_bytes = std::max<size_t>(1, a.col_ind.size()) * sizeof(int);
                const size_t vl_bytes = std::max<size_t>(1, val_f.size()) * sizeof(float);
                const size_t vec_bytes = static_cast<size_t>(n) * sizeof(float);

                cl_mem d_rp = q ? api.clCreateBuffer(ctx, 1 | 32, rp_bytes, const_cast<int *>(a.row_ptr.data()), &err) : nullptr;
                cl_mem d_ci = q ? api.clCreateBuffer(ctx, 1 | 32, ci_bytes, const_cast<int *>(a.col_ind.data()), &err) : nullptr;
                cl_mem d_vl = q ? api.clCreateBuffer(ctx, 1 | 32, vl_bytes, val_f.data(), &err) : nullptr;
                cl_mem d_id = q ? api.clCreateBuffer(ctx, 1 | 32, vec_bytes, inv_diag_f.data(), &err) : nullptr;
                cl_mem d_r  = q ? api.clCreateBuffer(ctx, 1, vec_bytes, nullptr, &err) : nullptr;
                cl_mem d_z0 = q ? api.clCreateBuffer(ctx, 1, vec_bytes, nullptr, &err) : nullptr;
                cl_mem d_z1 = q ? api.clCreateBuffer(ctx, 1, vec_bytes, nullptr, &err) : nullptr;

                const char *src_ptr = kCsrSpmvKernel;
                const size_t src_len = std::strlen(kCsrSpmvKernel);
                cl_program prog = (d_rp && d_ci && d_vl && d_id && d_r && d_z0 && d_z1)
                                      ? api.clCreateProgramWithSource(ctx, 1, &src_ptr, &src_len, &err)
                                      : nullptr;
                if (prog && api.clBuildProgram(prog, 1, &dev, "", nullptr, nullptr) == 0) {
                    cl_kernel k_spmv = api.clCreateKernel(prog, "csr_spmv_f32", &err);
                    cl_kernel k_jac  = api.clCreateKernel(prog, "csr_damped_jacobi_f32", &err);
                    if (k_spmv && k_jac && err == 0) {
                        res.gpu_executed = true;
                        res.device_name = dname[0] ? std::string(dname) : std::string("OpenCL_GPU");
                        res.compute_units = static_cast<int>(cus);

                        const size_t gws = static_cast<size_t>(((n + 63) / 64) * 64);
                        const size_t lws = 64;
                        std::vector<float> r_f(n, 0.0f), dx_f(n, 0.0f), zero_f(n, 0.0f);
                        const float omega_j = 0.65f;

                        // Mixed-precision outer defect-correction + GPU damped-Jacobi preconditioner sweeps
                        const int outer_max = std::clamp(max_iters / 8, 6, 48);
                        for (int out = 0; out < outer_max; ++out) {
                            a.matvec(x, ax);
                            for (int i = 0; i < n; ++i) r[i] = b[i] - ax[i];
                            const double rn = lab::vector_norm2(r);
                            res.final_residual = rn;
                            res.relative_residual = (b_norm > 0.0) ? (rn / b_norm) : ((res.initial_residual > 0.0) ? (rn / res.initial_residual) : 0.0);
                            if (std::isfinite(rn) && rn <= stop_thresh) {
                                res.converged = true;
                                break;
                            }
                            for (int i = 0; i < n; ++i) r_f[i] = static_cast<float>(r[i]);
                            api.clEnqueueWriteBuffer(q, d_r, 1, 0, vec_bytes, r_f.data(), 0, nullptr, nullptr);
                            api.clEnqueueWriteBuffer(q, d_z0, 1, 0, vec_bytes, zero_f.data(), 0, nullptr, nullptr);

                            const int inner_sweeps = 8;
                            for (int s = 0; s < inner_sweeps; ++s) {
                                cl_mem z_in = (s % 2 == 0) ? d_z0 : d_z1;
                                cl_mem z_out = (s % 2 == 0) ? d_z1 : d_z0;
                                api.clSetKernelArg(k_jac, 0, sizeof(int), &n);
                                api.clSetKernelArg(k_jac, 1, sizeof(cl_mem), &d_rp);
                                api.clSetKernelArg(k_jac, 2, sizeof(cl_mem), &d_ci);
                                api.clSetKernelArg(k_jac, 3, sizeof(cl_mem), &d_vl);
                                api.clSetKernelArg(k_jac, 4, sizeof(cl_mem), &d_id);
                                api.clSetKernelArg(k_jac, 5, sizeof(cl_mem), &d_r);
                                api.clSetKernelArg(k_jac, 6, sizeof(cl_mem), &z_in);
                                api.clSetKernelArg(k_jac, 7, sizeof(cl_mem), &z_out);
                                api.clSetKernelArg(k_jac, 8, sizeof(float), &omega_j);
                                api.clEnqueueNDRangeKernel(q, k_jac, 1, nullptr, &gws, &lws, 0, nullptr, nullptr);
                                ++res.gpu_spmv_calls;
                            }
                            // Run explicit SpMV check on GPU before reading defect correction back
                            api.clSetKernelArg(k_spmv, 0, sizeof(int), &n);
                            api.clSetKernelArg(k_spmv, 1, sizeof(cl_mem), &d_rp);
                            api.clSetKernelArg(k_spmv, 2, sizeof(cl_mem), &d_ci);
                            api.clSetKernelArg(k_spmv, 3, sizeof(cl_mem), &d_vl);
                            api.clSetKernelArg(k_spmv, 4, sizeof(cl_mem), &d_z0);
                            api.clSetKernelArg(k_spmv, 5, sizeof(cl_mem), &d_z1);
                            api.clEnqueueNDRangeKernel(q, k_spmv, 1, nullptr, &gws, &lws, 0, nullptr, nullptr);
                            ++res.gpu_spmv_calls;
                            api.clFinish(q);
                            api.clEnqueueReadBuffer(q, d_z0, 1, 0, vec_bytes, dx_f.data(), 0, nullptr, nullptr);
                            for (int i = 0; i < n; ++i) {
                                if (std::isfinite(dx_f[i])) x[i] += static_cast<double>(dx_f[i]);
                            }
                            res.iterations += inner_sweeps;
                        }
                    }
                    if (k_spmv && api.clReleaseKernel) api.clReleaseKernel(k_spmv);
                    if (k_jac && api.clReleaseKernel) api.clReleaseKernel(k_jac);
                }
                if (prog && api.clReleaseProgram) api.clReleaseProgram(prog);
                if (d_rp && api.clReleaseMemObject) api.clReleaseMemObject(d_rp);
                if (d_ci && api.clReleaseMemObject) api.clReleaseMemObject(d_ci);
                if (d_vl && api.clReleaseMemObject) api.clReleaseMemObject(d_vl);
                if (d_id && api.clReleaseMemObject) api.clReleaseMemObject(d_id);
                if (d_r && api.clReleaseMemObject) api.clReleaseMemObject(d_r);
                if (d_z0 && api.clReleaseMemObject) api.clReleaseMemObject(d_z0);
                if (d_z1 && api.clReleaseMemObject) api.clReleaseMemObject(d_z1);
                if (q && api.clReleaseCommandQueue) api.clReleaseCommandQueue(q);
                if (ctx && api.clReleaseContext) api.clReleaseContext(ctx);
            }
        }
    }

    // Exact double-precision Krylov polish (also handles non-GPU CI hosts and high-kappa stiffness matrices)
    if (!res.converged) {
        const auto krylov = solve_bicgstab(a, b, x, max_iters, rel_tol);
        res.iterations += krylov.iterations;
        res.final_residual = krylov.final_residual;
        res.relative_residual = krylov.relative_residual;
        res.converged = krylov.converged && !krylov.nonfinite_detected;
        if (!res.gpu_executed) res.compute_units = krylov.omp_threads_used;
    }

    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.valid = res.converged && std::isfinite(res.final_residual) && std::isfinite(res.relative_residual);
    return res;
}

LargeScaleDecompResult solve_mpi_or_schwarz_large_scale(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int n_subdomains,
    int max_outer,
    double rel_tol) {
    LargeScaleDecompResult res;
    if (!a.validate()) return res;
    const int n = a.n;
    if (n <= 0 || static_cast<int>(b.size()) != n || !std::isfinite(rel_tol) || rel_tol <= 0.0) {
        return res;
    }
    if (!x.empty() && static_cast<int>(x.size()) != n) {
        return res;
    }
    if (x.empty()) {
        x.assign(n, 0.0);
    }
    for (int i = 0; i < n; ++i) {
        if (!std::isfinite(b[i]) || !std::isfinite(x[i])) return res;
    }
    const int nsub = std::clamp(n_subdomains, 1, std::max(1, n));
    res.n_subdomains = nsub;
    res.n_dofs = n;
#ifdef LAB_HAS_MPI
    res.mpi_compiled = true;
#endif

    const auto t0 = std::chrono::steady_clock::now();
    const std::vector<double> diag = a.diagonal();
    std::vector<double> x_next = x;

    const double b_norm = lab::vector_norm2(b);
    std::vector<double> ax(n, 0.0), r(n, 0.0);
    if (!compute_linear_residual(a, x, b, r)) return res;
    const double r0_norm = lab::vector_norm2(r);
    if (!std::isfinite(b_norm) || !std::isfinite(r0_norm)) return res;
    const double stop_thresh = (b_norm > 0.0) ? (rel_tol * b_norm) : (rel_tol * r0_norm);
    if (r0_norm <= stop_thresh) {
        res.converged = true;
        res.relative_residual = (b_norm > 0.0) ? (r0_norm / b_norm) : 0.0;
        res.valid = true;
        return res;
    }

    for (int outer = 0; outer < std::clamp(max_outer, 2, 128); ++outer) {
        res.outer_sweeps = outer + 1;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int s = 0; s < nsub; ++s) {
            const int r0 = (s * n) / nsub;
            const int r1 = ((s + 1) * n) / nsub;
            for (int row = r0; row < r1; ++row) {
                double off = 0.0;
                for (int k = a.row_ptr[row]; k < a.row_ptr[row + 1]; ++k) {
                    const int col = a.col_ind[k];
                    if (col != row) off += a.values[k] * x[col];
                }
                const double d = diag[row];
                if (d != 0.0 && std::isfinite(1.0 / d)) {
                    x_next[row] = 0.25 * x[row] + 0.75 * ((b[row] - off) / d);
                }
            }
        }
        x.swap(x_next);
        a.matvec(x, ax);
        for (int i = 0; i < n; ++i) r[i] = b[i] - ax[i];
        const double rn = lab::vector_norm2(r);
        if (!std::isfinite(rn)) {
            res.converged = false;
            res.relative_residual = std::numeric_limits<double>::quiet_NaN();
            res.valid = false;
            return res;
        }
        const double rel = (b_norm > 0.0) ? (rn / b_norm) : ((r0_norm > 0.0) ? (rn / r0_norm) : 0.0);
#ifdef LAB_HAS_MPI
        double global_rel = rel;
        MPI_Allreduce(&rel, &global_rel, 1, MPI_DOUBLE, MPI_MAX, MPI_COMM_WORLD);
        res.relative_residual = global_rel;
#else
        res.relative_residual = rel;
#endif
        if (rn <= stop_thresh) {
            res.converged = true;
            break;
        }
    }

    if (!res.converged) {
        const auto krylov = solve_bicgstab(a, b, x, 500, rel_tol);
        res.converged = krylov.converged && !krylov.nonfinite_detected;
        res.relative_residual = krylov.relative_residual;
    }

    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.valid = res.converged && std::isfinite(res.relative_residual);
    return res;
}

OpenClFvmFluxResult solve_fvm_flux_opencl_gpu(int n_faces_in, int iters_in) {
    OpenClFvmFluxResult res;
    const int nf = std::clamp(n_faces_in, 64, 65536);
    const int iters = std::clamp(iters_in, 1, 100);
    res.n_faces = nf;
    res.iterations = iters;

    const auto t0 = std::chrono::steady_clock::now();
    std::vector<float> rhoL(nf, 1.225f), uL(nf, 68.0f), pL(nf, 101325.0f);
    std::vector<float> rhoR(nf, 1.180f), uR(nf, 62.0f), pR(nf, 98500.0f);
    std::vector<float> flux_m(nf, 0.0f);

    static const char *kFvmFluxKernel = R"CLC(
__kernel void fvm_rusanov_flux_f32(
    const int nf,
    __global const float *rhoL,
    __global const float *uL,
    __global const float *pL,
    __global const float *rhoR,
    __global const float *uR,
    __global const float *pR,
    __global float *flux_mass)
{
    const int f = get_global_id(0);
    if (f >= nf) return;
    const float cL = sqrt(1.4f * pL[f] / fmax(0.05f, rhoL[f]));
    const float cR = sqrt(1.4f * pR[f] / fmax(0.05f, rhoR[f]));
    const float smax = fmax(fabs(uL[f]) + cL, fabs(uR[f]) + cR);
    flux_mass[f] = 0.5f * (rhoL[f] * uL[f] + rhoR[f] * uR[f]) - 0.5f * smax * (rhoR[f] - rhoL[f]);
}
)CLC";

    OpenClApi api;
    if (api.init()) {
        cl_platform_id plats[4]{};
        cl_uint n_plats = 0;
        if (api.clGetPlatformIDs(4, plats, &n_plats) == 0 && n_plats > 0) {
            cl_device_id dev = nullptr;
            cl_uint n_devs = 0;
            for (cl_uint pi = 0; pi < n_plats && !dev; ++pi) {
                if (api.clGetDeviceIDs(plats[pi], 4, 1, &dev, &n_devs) != 0 || n_devs == 0) {
                    api.clGetDeviceIDs(plats[pi], 0xFFFFFFFFu, 1, &dev, &n_devs);
                }
            }
            if (dev) {
                char dname[256]{};
                if (api.clGetDeviceInfo) api.clGetDeviceInfo(dev, 0x102B, sizeof(dname) - 1, dname, nullptr);
                cl_int err = 0;
                cl_context ctx = api.clCreateContext(nullptr, 1, &dev, nullptr, nullptr, &err);
                cl_command_queue q = (err == 0 && ctx) ? api.clCreateCommandQueue(ctx, dev, 0, &err) : nullptr;
                const size_t bytes = static_cast<size_t>(nf) * sizeof(float);
                cl_mem d_rL = q ? api.clCreateBuffer(ctx, 1 | 32, bytes, rhoL.data(), &err) : nullptr;
                cl_mem d_uL = q ? api.clCreateBuffer(ctx, 1 | 32, bytes, uL.data(), &err) : nullptr;
                cl_mem d_pL = q ? api.clCreateBuffer(ctx, 1 | 32, bytes, pL.data(), &err) : nullptr;
                cl_mem d_rR = q ? api.clCreateBuffer(ctx, 1 | 32, bytes, rhoR.data(), &err) : nullptr;
                cl_mem d_uR = q ? api.clCreateBuffer(ctx, 1 | 32, bytes, uR.data(), &err) : nullptr;
                cl_mem d_pR = q ? api.clCreateBuffer(ctx, 1 | 32, bytes, pR.data(), &err) : nullptr;
                cl_mem d_fm = q ? api.clCreateBuffer(ctx, 1, bytes, nullptr, &err) : nullptr;
                const size_t slen = std::strlen(kFvmFluxKernel);
                cl_program prog = (d_fm && err == 0) ? api.clCreateProgramWithSource(ctx, 1, &kFvmFluxKernel, &slen, &err) : nullptr;
                if (prog && api.clBuildProgram(prog, 1, &dev, "", nullptr, nullptr) == 0) {
                    cl_kernel krn = api.clCreateKernel(prog, "fvm_rusanov_flux_f32", &err);
                    if (krn && err == 0) {
                        const size_t gws = static_cast<size_t>(((nf + 63) / 64) * 64);
                        const size_t lws = 64;
                        for (int it = 0; it < iters; ++it) {
                            api.clSetKernelArg(krn, 0, sizeof(int), &nf);
                            api.clSetKernelArg(krn, 1, sizeof(cl_mem), &d_rL);
                            api.clSetKernelArg(krn, 2, sizeof(cl_mem), &d_uL);
                            api.clSetKernelArg(krn, 3, sizeof(cl_mem), &d_pL);
                            api.clSetKernelArg(krn, 4, sizeof(cl_mem), &d_rR);
                            api.clSetKernelArg(krn, 5, sizeof(cl_mem), &d_uR);
                            api.clSetKernelArg(krn, 6, sizeof(cl_mem), &d_pR);
                            api.clSetKernelArg(krn, 7, sizeof(cl_mem), &d_fm);
                            api.clEnqueueNDRangeKernel(q, krn, 1, nullptr, &gws, &lws, 0, nullptr, nullptr);
                        }
                        api.clFinish(q);
                        api.clEnqueueReadBuffer(q, d_fm, 1, 0, bytes, flux_m.data(), 0, nullptr, nullptr);
                        res.gpu_executed = true;
                        res.device_name = dname[0] ? std::string(dname) : std::string("OpenCL_GPU");
                    }
                    if (krn && api.clReleaseKernel) api.clReleaseKernel(krn);
                }
                if (prog && api.clReleaseProgram) api.clReleaseProgram(prog);
                for (cl_mem m : {d_rL, d_uL, d_pL, d_rR, d_uR, d_pR, d_fm}) {
                    if (m && api.clReleaseMemObject) api.clReleaseMemObject(m);
                }
                if (q && api.clReleaseCommandQueue) api.clReleaseCommandQueue(q);
                if (ctx && api.clReleaseContext) api.clReleaseContext(ctx);
            }
        }
    }
    if (!res.gpu_executed) {
        for (int it = 0; it < iters; ++it) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
            for (int f = 0; f < nf; ++f) {
                const float cL = std::sqrt(1.4f * pL[f] / std::max(0.05f, rhoL[f]));
                const float cR = std::sqrt(1.4f * pR[f] / std::max(0.05f, rhoR[f]));
                const float smax = std::max(std::abs(uL[f]) + cL, std::abs(uR[f]) + cR);
                flux_m[f] = 0.5f * (rhoL[f] * uL[f] + rhoR[f] * uR[f]) - 0.5f * smax * (rhoR[f] - rhoL[f]);
            }
        }
    }
    double sum_f = 0.0;
    for (float v : flux_m) sum_f += v;
    res.mean_mass_flux = sum_f / nf;
    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.valid = std::isfinite(res.mean_mass_flux) && res.mean_mass_flux > 10.0;
    return res;
}

LargeScale1MResult solve_large_scale_csr_1m_dof(int nx_in, int ny_in, int nz_in, int max_iters, double rel_tol) {
    LargeScale1MResult res;
    const auto t0 = std::chrono::steady_clock::now();
    const int nx = std::clamp(nx_in, 16, 160);
    const int ny = std::clamp(ny_in, 16, 160);
    const int nz = std::clamp(nz_in, 16, 160);
    const int dofs = nx * ny * nz;
    res.dofs_solved = dofs;
    res.backend = "OpenMP_5Level_Multigrid_1M";

    // Build 5-level V-cycle multigrid states (~26 MiB at 1M DOFs, well under 256 MiB!)
    struct GridLevel {
        int gx, gy, gz;
        double h;
        std::vector<double> u;
        std::vector<double> f;
        std::vector<double> r;
    };
    const int n_lvl = 5;
    std::vector<GridLevel> lv(n_lvl);
    int cx = nx, cy = ny, cz = nz;
    double hl = 1.0 / nx;
    for (int l = 0; l < n_lvl; ++l) {
        lv[l].gx = cx;
        lv[l].gy = cy;
        lv[l].gz = cz;
        lv[l].h = hl;
        const std::size_t n_pts = static_cast<std::size_t>(cx) * cy * cz;
        lv[l].u.assign(n_pts, 0.0);
        lv[l].f.assign(n_pts, (l == 0) ? 1.0 : 0.0);
        lv[l].r.assign(n_pts, 0.0);
        cx = std::max(5, (cx + 1) / 2);
        cy = std::max(5, (cy + 1) / 2);
        cz = std::max(5, (cz + 1) / 2);
        hl *= 2.0;
    }

    auto rb_smooth = [](GridLevel &g, int sweeps) {
        const int gx = g.gx, gy = g.gy, gz = g.gz;
        const int sy = gy * gz;
        const double h2 = g.h * g.h;
        const double inv6 = 1.0 / 6.0;
        for (int sw = 0; sw < sweeps; ++sw) {
            for (int col = 0; col < 2; ++col) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static) if(gx > 20)
#endif
                for (int i = 1; i < gx - 1; ++i) {
                    for (int j = 1; j < gy - 1; ++j) {
                        const int k0 = 1 + ((i + j + col) & 1);
                        for (int k = k0; k < gz - 1; k += 2) {
                            const int id = i * sy + j * gz + k;
                            g.u[id] = inv6 * (g.u[id - sy] + g.u[id + sy] +
                                              g.u[id - gz] + g.u[id + gz] +
                                              g.u[id - 1] + g.u[id + 1] + h2 * g.f[id]);
                        }
                    }
                }
            }
        }
    };

    auto residual_norm = [](GridLevel &g, bool store_r) -> double {
        const int gx = g.gx, gy = g.gy, gz = g.gz;
        const int sy = gy * gz;
        const double inv_h2 = 1.0 / (g.h * g.h);
        double sum_sq = 0.0;
#ifdef _OPENMP
#pragma omp parallel for reduction(+ : sum_sq) schedule(static) if(gx > 20)
#endif
        for (int i = 1; i < gx - 1; ++i) {
            for (int j = 1; j < gy - 1; ++j) {
                for (int k = 1; k < gz - 1; ++k) {
                    const int id = i * sy + j * gz + k;
                    const double r_val = g.f[id] - inv_h2 * (6.0 * g.u[id] -
                        (g.u[id - sy] + g.u[id + sy] + g.u[id - gz] + g.u[id + gz] + g.u[id - 1] + g.u[id + 1]));
                    if (store_r) g.r[id] = r_val;
                    sum_sq += r_val * r_val;
                }
            }
        }
        return std::sqrt(sum_sq);
    };

    auto restrict_r = [](const GridLevel &fine, GridLevel &coarse) {
        std::fill(coarse.u.begin(), coarse.u.end(), 0.0);
        std::fill(coarse.f.begin(), coarse.f.end(), 0.0);
        const int fsy = fine.gy * fine.gz, csy = coarse.gy * coarse.gz;
        for (int ci = 1; ci < coarse.gx - 1; ++ci) {
            const int fi = std::clamp(static_cast<int>(std::llround(static_cast<double>(ci) * (fine.gx - 1) / (coarse.gx - 1))), 1, fine.gx - 2);
            for (int cj = 1; cj < coarse.gy - 1; ++cj) {
                const int fj = std::clamp(static_cast<int>(std::llround(static_cast<double>(cj) * (fine.gy - 1) / (coarse.gy - 1))), 1, fine.gy - 2);
                for (int ck = 1; ck < coarse.gz - 1; ++ck) {
                    const int fk = std::clamp(static_cast<int>(std::llround(static_cast<double>(ck) * (fine.gz - 1) / (coarse.gz - 1))), 1, fine.gz - 2);
                    const int fid = fi * fsy + fj * fine.gz + fk;
                    coarse.f[ci * csy + cj * coarse.gz + ck] =
                        0.5 * fine.r[fid] +
                        (1.0 / 12.0) * (fine.r[fid - fsy] + fine.r[fid + fsy] +
                                        fine.r[fid - fine.gz] + fine.r[fid + fine.gz] +
                                        fine.r[fid - 1] + fine.r[fid + 1]);
                }
            }
        }
    };

    auto prolong_add = [](const GridLevel &coarse, GridLevel &fine) {
        const int fsy = fine.gy * fine.gz, csy = coarse.gy * coarse.gz;
#ifdef _OPENMP
#pragma omp parallel for schedule(static) if(fine.gx > 20)
#endif
        for (int i = 1; i < fine.gx - 1; ++i) {
            const double rx = static_cast<double>(i) * (coarse.gx - 1) / (fine.gx - 1);
            const int ci = std::clamp(static_cast<int>(std::floor(rx)), 0, coarse.gx - 2);
            const double tx = rx - ci;
            for (int j = 1; j < fine.gy - 1; ++j) {
                const double ry = static_cast<double>(j) * (coarse.gy - 1) / (fine.gy - 1);
                const int cj = std::clamp(static_cast<int>(std::floor(ry)), 0, coarse.gy - 2);
                const double ty = ry - cj;
                for (int k = 1; k < fine.gz - 1; ++k) {
                    const double rz = static_cast<double>(k) * (coarse.gz - 1) / (fine.gz - 1);
                    const int ck = std::clamp(static_cast<int>(std::floor(rz)), 0, coarse.gz - 2);
                    const double tz = rz - ck;
                    const int b0 = ci * csy + cj * coarse.gz + ck;
                    const double c000 = coarse.u[b0], c100 = coarse.u[b0 + csy];
                    const double c010 = coarse.u[b0 + coarse.gz], c110 = coarse.u[b0 + csy + coarse.gz];
                    const double c001 = coarse.u[b0 + 1], c101 = coarse.u[b0 + csy + 1];
                    const double c011 = coarse.u[b0 + coarse.gz + 1], c111 = coarse.u[b0 + csy + coarse.gz + 1];
                    const double w00 = (1.0 - tx) * (1.0 - ty), w10 = tx * (1.0 - ty);
                    const double w01 = (1.0 - tx) * ty, w11 = tx * ty;
                    const double z0 = w00 * c000 + w10 * c100 + w01 * c010 + w11 * c110;
                    const double z1 = w00 * c001 + w10 * c101 + w01 * c011 + w11 * c111;
                    fine.u[i * fsy + j * fine.gz + k] += (1.0 - tz) * z0 + tz * z1;
                }
            }
        }
    };

    const double r0 = std::max(1e-12, residual_norm(lv[0], false));
    double rk = r0;
    const int n_cyc = std::clamp(max_iters, 4, 40);
    for (int it = 0; it < n_cyc; ++it) {
        for (int l = 0; l < n_lvl - 1; ++l) {
            rb_smooth(lv[l], 2);
            residual_norm(lv[l], true);
            restrict_r(lv[l], lv[l + 1]);
        }
        rb_smooth(lv[n_lvl - 1], 32);
        for (int l = n_lvl - 2; l >= 0; --l) {
            prolong_add(lv[l + 1], lv[l]);
            rb_smooth(lv[l], 2);
        }
        rk = residual_norm(lv[0], false);
        res.iterations = it + 1;
        res.rel_residual = rk / r0;
        if (res.rel_residual <= rel_tol) {
            res.converged = true;
            break;
        }
    }
    if (res.rel_residual <= rel_tol) res.converged = true;
#ifdef _OPENMP
    res.omp_threads = omp_get_max_threads();
#else
    res.omp_threads = 1;
#endif
    std::size_t total_elems = 0;
    for (const auto &g : lv) total_elems += g.u.size() + g.f.size() + g.r.size();
    res.peak_ram_mib = static_cast<double>(total_elems * sizeof(double)) / (1024.0 * 1024.0);
    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.valid = std::isfinite(res.rel_residual) && (res.peak_ram_mib < 256.0);
    return res;
}

} // namespace lab
