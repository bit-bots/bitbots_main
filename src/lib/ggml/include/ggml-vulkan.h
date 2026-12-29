#pragma once

#include "ggml.h"
#include "ggml-backend.h"

#ifdef  __cplusplus
extern "C" {
#endif

#define GGML_VK_NAME "Vulkan"
#define GGML_VK_MAX_DEVICES 16

// backend API
GGML_BACKEND_API ggml_backend_t ggml_backend_vk_init(size_t dev_num);

GGML_BACKEND_API bool ggml_backend_is_vk(ggml_backend_t backend);
GGML_BACKEND_API int  ggml_backend_vk_get_device_count(void);
GGML_BACKEND_API void ggml_backend_vk_get_device_description(int device, char * description, size_t description_size);
GGML_BACKEND_API void ggml_backend_vk_get_device_memory(int device, size_t * free, size_t * total);

GGML_BACKEND_API ggml_backend_buffer_type_t ggml_backend_vk_buffer_type(size_t dev_num);
// pinned host buffer for use with the CPU backend for faster copies between CPU and GPU
GGML_BACKEND_API ggml_backend_buffer_type_t ggml_backend_vk_host_buffer_type(void);

GGML_BACKEND_API ggml_backend_reg_t ggml_backend_vk_reg(void);

// Programs
//
// A program is a graph of application-provided compute kernels, which is recorded into a command buffer once and then
// replayed with a single submission per evaluation. The nodes of the graph must be GGML_OP_CUSTOM nodes that were created
// with ggml_vk_kernel_node, or views. The sources are bound to the bindings 0..n-1 and the node itself to binding n.

#define GGML_VK_KERNEL_MAX_SPEC 24
#define GGML_VK_KERNEL_MAX_PUSH 128

struct ggml_vk_kernel {
    const char *     name;
    const uint32_t * spirv;
    size_t           spirv_size;      // in bytes
    uint32_t         subgroup_size;   // required subgroup size, 0 if the kernel works with any size
    uint32_t         n_spec;          // number of specialization constants, starting at id 0
    uint32_t         spec[GGML_VK_KERNEL_MAX_SPEC];
    uint32_t         push_size;       // in bytes
    uint8_t          push[GGML_VK_KERNEL_MAX_PUSH];
    uint32_t         groups[3];       // number of workgroups
};

struct ggml_vk_device_caps {
    bool     uma;
    bool     fp16;
    bool     coopmat_khr;        // VK_KHR_cooperative_matrix with 16x16x16 f16 * f16 -> f32 in subgroup scope
    bool     coopmat_nv;         // the same for VK_NV_cooperative_matrix
    bool     coopmat2;           // VK_NV_cooperative_matrix2 with f16 * f16 -> f32 and workgroups with 128 (32x16x16) and 256
                                 // (32x32x16) invocations, where the sizes of the matrices are multiples of these
    bool     host_import;        // kernels can access application memory, see ggml_vk_program_import_external
    bool     subgroup_size_control;
    uint32_t subgroup_size;
    uint32_t subgroup_min_size;
    uint32_t subgroup_max_size;
    uint32_t max_workgroup_invocations;
    uint32_t max_shared_memory;
    uint32_t shader_cores;       // 0 if unknown
};

typedef struct ggml_vk_program * ggml_vk_program_t;

GGML_BACKEND_API void ggml_backend_vk_get_device_caps(ggml_backend_t backend, struct ggml_vk_device_caps * caps);

// The kernel must outlive the graph. A node without dst allocates its result, otherwise it writes to (a view of) dst.
GGML_BACKEND_API struct ggml_tensor * ggml_vk_kernel_node(
        struct ggml_context * ctx, const struct ggml_vk_kernel * kernel, struct ggml_tensor * dst,
        enum ggml_type type, int64_t ne0, int64_t ne1, struct ggml_tensor ** srcs, int n_srcs);

// The graph must be allocated and must not be reallocated during the lifetime of the program. Returns NULL on failure.
// `external` is an optional source of kernels that is a placeholder for host memory, which has to be set before the program
// is run. The kernels access this memory directly, regardless of the shape of the tensor.
GGML_BACKEND_API ggml_vk_program_t ggml_vk_program_create(
        ggml_backend_t backend, struct ggml_cgraph * graph, struct ggml_tensor * input, struct ggml_tensor * output,
        struct ggml_tensor * external);
GGML_BACKEND_API void              ggml_vk_program_free(ggml_vk_program_t program);
// Host memory of the input and the output, both are valid during the lifetime of the program
GGML_BACKEND_API void *            ggml_vk_program_input (ggml_vk_program_t program);
GGML_BACKEND_API const void *      ggml_vk_program_output(ggml_vk_program_t program);
// Uses application memory as the external memory, without copying it. This records all commands again, so it should not be
// done for every run. The binding starts at the page that contains `data`, `offset` is set to the position of `data` in it.
// The memory must stay allocated until other memory is set or the program is freed, and it must not be modified during a run.
// Returns false if the device is unable to access this memory. The previous memory is still used in this case.
GGML_BACKEND_API bool              ggml_vk_program_import_external(ggml_vk_program_t program, const void * data, size_t size, size_t * offset);
// Allocates external memory that is owned by the program and replaces the previous one. Returns NULL on failure.
GGML_BACKEND_API void *            ggml_vk_program_alloc_external(ggml_vk_program_t program, size_t size);
// Uploads the input, runs all kernels, downloads the output and waits for completion
GGML_BACKEND_API enum ggml_status  ggml_vk_program_run(ggml_vk_program_t program);
// Prints the GPU time per kernel of the last run. Needs GGML_VK_PROGRAM_TIMINGS=1 in the environment during creation.
GGML_BACKEND_API void              ggml_vk_program_print_timings(ggml_vk_program_t program);

#ifdef  __cplusplus
}
#endif
