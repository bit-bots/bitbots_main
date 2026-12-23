// Pre-recorded graphs of application-provided kernels, see "Programs" in ggml-vulkan.h
#include "ggml-vulkan-common.h"
#include "ggml-vulkan-shaderc.h"

#include <algorithm>
#include <map>
#include <string>
#include <vector>

static_assert(GGML_MAX_SRC <= MAX_PARAMETER_COUNT);

struct ggml_vk_program_range {
    vk::Buffer buffer;
    uint64_t   begin;
    uint64_t   end;
};

struct ggml_vk_program_node {
    std::string            name;
    const ggml_vk_kernel * kernel;
    vk_pipeline            pipeline;
    vk::DescriptorSet      descriptor_set;
    std::vector<uint32_t>  external_bindings;
    std::vector<ggml_vk_program_range> reads;  // without the external memory, because kernels never write to it
    ggml_vk_program_range  write;
};

struct ggml_vk_program {
    ggml_backend_vk_context * ctx;
    vk_device device;

    ggml_tensor * input;
    ggml_tensor * output;
    ggml_tensor * external;

    vk_buffer staging_in;
    vk_buffer staging_out;
    vk_buffer external_memory;

    vk::DescriptorPool descriptor_pool;
    vk::CommandPool    command_pool;
    vk::CommandBuffer  command_buffer;
    vk::QueryPool      query_pool;
    vk::Fence          fence;

    std::vector<vk_pipeline> pipelines;
    std::vector<ggml_vk_program_node> nodes;
    bool recorded = false;

    ~ggml_vk_program() {
        vk::Device & dev = device->device;
        dev.destroyFence(fence);
        dev.destroyQueryPool(query_pool);
        dev.destroyCommandPool(command_pool);
        dev.destroyDescriptorPool(descriptor_pool);
        for (auto & pipeline : pipelines) {
            ggml_vk_destroy_pipeline(dev, pipeline);
        }
    }
};

static void ggml_vk_kernel_on_host(ggml_tensor * dst, int ith, int nth, void * userdata) {
    GGML_UNUSED(ith);
    GGML_UNUSED(nth);
    GGML_ABORT("node %s: kernel %s can only be run by a Vulkan program", dst->name, ((const ggml_vk_kernel *) userdata)->name);
}

static const ggml_vk_kernel * ggml_vk_node_kernel(const ggml_tensor * node) {
    if (node->op != GGML_OP_CUSTOM) {
        return nullptr;
    }
    ggml_custom_op_params params;
    memcpy(&params, node->op_params, sizeof(params));
    return params.fun == ggml_vk_kernel_on_host ? (const ggml_vk_kernel *) params.userdata : nullptr;
}

ggml_tensor * ggml_vk_kernel_node(ggml_context * ctx, const ggml_vk_kernel * kernel, ggml_tensor * dst, ggml_type type,
                                  int64_t ne0, int64_t ne1, ggml_tensor ** srcs, int n_srcs) {
    GGML_ASSERT(n_srcs < GGML_MAX_SRC);
    if (dst == nullptr) {
        return ggml_custom_4d(ctx, type, ne0, ne1, 1, 1, srcs, n_srcs, ggml_vk_kernel_on_host, 1, const_cast<ggml_vk_kernel *>(kernel));
    }
    // Same as above, but the result is a view. The viewed tensor is a source to order the nodes, but it is not bound.
    ggml_tensor * result = ggml_view_tensor(ctx, dst);
    ggml_custom_op_params params = { ggml_vk_kernel_on_host, 1, const_cast<ggml_vk_kernel *>(kernel) };
    memcpy(result->op_params, &params, sizeof(params));
    result->op = GGML_OP_CUSTOM;
    for (int i = 0; i < n_srcs; i++) {
        result->src[i] = srcs[i];
    }
    result->src[GGML_MAX_SRC - 1] = dst;
    return result;
}

void ggml_backend_vk_get_device_caps(ggml_backend_t backend, ggml_vk_device_caps * caps) {
    GGML_ASSERT(ggml_backend_is_vk(backend));
    const vk_device & device = ((ggml_backend_vk_context *) backend->context)->device;

    *caps = {};
    caps->uma                       = device->uma;
    caps->fp16                      = device->fp16;
    caps->coopmat_khr               = device->coopmat_support && device->coopmat_support_16x16x16_f32acc;
    caps->coopmat2                  = device->coopmat2;
    caps->subgroup_size_control     = device->subgroup_size_control;
    caps->subgroup_size             = device->subgroup_size;
    caps->subgroup_min_size         = device->subgroup_size_control ? device->subgroup_min_size : device->subgroup_size;
    caps->subgroup_max_size         = device->subgroup_size_control ? device->subgroup_max_size : device->subgroup_size;
    caps->max_workgroup_invocations = device->properties.limits.maxComputeWorkGroupInvocations;
    caps->max_shared_memory         = device->properties.limits.maxComputeSharedMemorySize;
    caps->shader_cores              = device->shader_core_count;
    caps->host_import               = device->external_memory_host;

    if (device->coopmat_nv) {
        auto get_properties = (PFN_vkGetPhysicalDeviceCooperativeMatrixPropertiesNV)
            vk_instance.instance.getProcAddr("vkGetPhysicalDeviceCooperativeMatrixPropertiesNV");
        uint32_t count = 0;
        get_properties(device->physical_device, &count, nullptr);
        std::vector<VkCooperativeMatrixPropertiesNV> properties(count, { VK_STRUCTURE_TYPE_COOPERATIVE_MATRIX_PROPERTIES_NV, nullptr, 0, 0, 0, {}, {}, {}, {}, {} });
        get_properties(device->physical_device, &count, properties.data());
        for (const auto & p : properties) {
            caps->coopmat_nv |= p.MSize == 16 && p.NSize == 16 && p.KSize == 16 && p.scope == VK_SCOPE_SUBGROUP_NV &&
                                p.AType == VK_COMPONENT_TYPE_FLOAT16_NV && p.BType == VK_COMPONENT_TYPE_FLOAT16_NV &&
                                p.CType == VK_COMPONENT_TYPE_FLOAT32_NV && p.DType == VK_COMPONENT_TYPE_FLOAT32_NV;
        }
    }
}

static vk_buffer ggml_vk_program_staging(vk_device & device, size_t size) {
    // Cached memory is much faster to read. It also avoids fresh uncached allocations, from which the GPU can read stale
    // data with some combinations of Linux kernels, AMD CPUs and NVIDIA GPUs.
    return ggml_vk_create_buffer_check(device, size,
        vk::MemoryPropertyFlagBits::eHostVisible | vk::MemoryPropertyFlagBits::eHostCoherent | vk::MemoryPropertyFlagBits::eHostCached,
        vk::MemoryPropertyFlagBits::eHostVisible | vk::MemoryPropertyFlagBits::eHostCoherent);
}

static vk_pipeline ggml_vk_program_pipeline(vk_device & device, const ggml_vk_kernel * kernel, uint32_t n_bindings) {
    vk_pipeline pipeline = std::make_shared<vk_pipeline_struct>();
    pipeline->name               = kernel->name;
    pipeline->push_constant_size = GGML_VK_KERNEL_MAX_PUSH;
    ggml_vk_create_pipeline_func(device, pipeline, kernel->spirv_size, kernel->spirv, "main", n_bindings, { 1, 1, 1 },
        std::vector<uint32_t>(kernel->spec, kernel->spec + kernel->n_spec), true, kernel->subgroup_size != 0, kernel->subgroup_size);
    return pipeline;
}

static vk::DescriptorBufferInfo ggml_vk_program_descriptor(const vk_buffer & buffer, uint64_t offset, uint64_t size) {
    // Kernels access whole words, and robustness is disabled
    return { buffer->buffer, offset, GGML_PAD(size, 4) };
}

// Creates everything that does not depend on the external memory
static void ggml_vk_program_prepare(ggml_vk_program & prog, ggml_cgraph * graph) {
    vk::Device & dev = prog.device->device;

    std::vector<ggml_tensor *> tensors;
    for (int i = 0; i < graph->n_nodes; i++) {
        ggml_tensor * node = graph->nodes[i];
        if (ggml_op_is_empty(node->op)) {
            continue;
        }
        if (ggml_vk_node_kernel(node) == nullptr) {
            throw std::runtime_error(std::string("node ") + node->name + " (" + ggml_op_desc(node) + ") is not a kernel node");
        }
        tensors.push_back(node);
    }

    prog.staging_in  = ggml_vk_program_staging(prog.device, ggml_nbytes(prog.input));
    prog.staging_out = ggml_vk_program_staging(prog.device, ggml_nbytes(prog.output));
    prog.fence       = dev.createFence({});

    // The layout always contains all bindings, even if a kernel uses less of them
    const vk::DescriptorPoolSize pool_size(vk::DescriptorType::eStorageBuffer, uint32_t(tensors.size()) * NUM_DESCRIPTOR_BINDINGS);
    prog.descriptor_pool = dev.createDescriptorPool({ {}, uint32_t(tensors.size()), pool_size });

    const uint32_t queue_family = prog.device->compute_queue->queue_family_index;
    prog.command_pool   = dev.createCommandPool({ {}, queue_family });
    prog.command_buffer = dev.allocateCommandBuffers({ prog.command_pool, vk::CommandBufferLevel::ePrimary, 1 }).front();

    if (getenv("GGML_VK_PROGRAM_TIMINGS") != nullptr) {
        prog.query_pool = dev.createQueryPool({ {}, vk::QueryType::eTimestamp, uint32_t(tensors.size()) + 1 });
    }

    std::map<std::pair<std::vector<uint32_t>, const uint32_t *>, vk_pipeline> pipelines;
    for (ggml_tensor * tensor : tensors) {
        const ggml_vk_kernel * kernel = ggml_vk_node_kernel(tensor);
        ggml_vk_program_node & node = prog.nodes.emplace_back();
        node.kernel = kernel;
        node.name   = std::string(kernel->name) + " " + tensor->name;

        std::vector<vk::DescriptorBufferInfo> infos;
        const auto bind = [&](const ggml_tensor * t) {
            const vk_subbuffer sub = ggml_vk_tensor_subbuffer(prog.ctx, t);
            infos.push_back(ggml_vk_program_descriptor(sub.buffer, sub.offset, sub.size));
            return ggml_vk_program_range { sub.buffer->buffer, sub.offset, sub.offset + sub.size };
        };
        for (int s = 0; s < GGML_MAX_SRC - 1 && tensor->src[s] != nullptr; s++) {
            if (tensor->src[s] == prog.external) {
                node.external_bindings.push_back(uint32_t(infos.size()));
                infos.emplace_back();
            } else {
                node.reads.push_back(bind(tensor->src[s]));
            }
        }
        node.write = bind(tensor);

        const uint32_t n_bindings = uint32_t(infos.size());

        std::vector<uint32_t> key(kernel->spec, kernel->spec + kernel->n_spec);
        key.push_back(kernel->subgroup_size);
        key.push_back(n_bindings);
        vk_pipeline & pipeline = pipelines[{ key, kernel->spirv }];
        if (!pipeline) {
            pipeline = ggml_vk_program_pipeline(prog.device, kernel, n_bindings);
            prog.pipelines.push_back(pipeline);
        }
        node.pipeline = pipeline;

        node.descriptor_set = dev.allocateDescriptorSets({ prog.descriptor_pool, prog.device->dsl }).front();
        for (uint32_t b = 0; b < n_bindings; b++) {
            if (infos[b].buffer) {
                dev.updateDescriptorSets(vk::WriteDescriptorSet(node.descriptor_set, b, 0, 1, vk::DescriptorType::eStorageBuffer, nullptr, &infos[b]), {});
            }
        }
    }
}

static void ggml_vk_program_record(ggml_vk_program & prog) {
    vk::Device & dev = prog.device->device;
    prog.recorded = false;
    dev.resetCommandPool(prog.command_pool);

    const bool timings = bool(prog.query_pool);
    vk::CommandBuffer & cmd = prog.command_buffer;
    cmd.begin(vk::CommandBufferBeginInfo{});
    if (timings) {
        cmd.resetQueryPool(prog.query_pool, 0, uint32_t(prog.nodes.size()) + 1);
    }

    using stage  = vk::PipelineStageFlagBits;
    using access = vk::AccessFlagBits;
    const vk_subbuffer in = ggml_vk_tensor_subbuffer(prog.ctx, prog.input);
    cmd.copyBuffer(prog.staging_in->buffer, in.buffer->buffer, vk::BufferCopy(0, in.offset, ggml_nbytes(prog.input)));
    cmd.pipelineBarrier(stage::eTransfer, stage::eComputeShader, {},
        vk::MemoryBarrier(access::eTransferWrite, access::eShaderRead | access::eShaderWrite), {}, {});
    if (timings) {
        cmd.writeTimestamp(stage::eAllCommands, prog.query_pool, 0);
    }

    using range = ggml_vk_program_range;
    std::vector<range> reads, writes;  // since the last barrier
    const auto overlaps = [](const std::vector<range> & ranges, const range & r) {
        return std::any_of(ranges.begin(), ranges.end(), [&](const range & o) {
            return o.buffer == r.buffer && o.begin < r.end && r.begin < o.end;
        });
    };

    for (size_t i = 0; i < prog.nodes.size(); i++) {
        const ggml_vk_program_node & node = prog.nodes[i];
        bool sync = timings || overlaps(writes, node.write) || overlaps(reads, node.write);
        for (const range & r : node.reads) {
            sync = sync || overlaps(writes, r);
        }
        if (sync && i > 0) {
            cmd.pipelineBarrier(stage::eComputeShader, stage::eComputeShader, {},
                vk::MemoryBarrier(access::eShaderWrite, access::eShaderRead | access::eShaderWrite), {}, {});
            reads.clear();
            writes.clear();
        }
        reads.insert(reads.end(), node.reads.begin(), node.reads.end());
        writes.push_back(node.write);

        const ggml_vk_kernel * kernel = node.kernel;
        cmd.bindPipeline(vk::PipelineBindPoint::eCompute, node.pipeline->pipeline);
        cmd.bindDescriptorSets(vk::PipelineBindPoint::eCompute, node.pipeline->layout, 0, node.descriptor_set, {});
        if (kernel->push_size > 0) {
            cmd.pushConstants(node.pipeline->layout, vk::ShaderStageFlagBits::eCompute, 0, kernel->push_size, kernel->push);
        }
        cmd.dispatch(kernel->groups[0], kernel->groups[1], kernel->groups[2]);
        if (timings) {
            cmd.writeTimestamp(stage::eAllCommands, prog.query_pool, uint32_t(i) + 1);
        }
    }

    const vk_subbuffer out = ggml_vk_tensor_subbuffer(prog.ctx, prog.output);
    cmd.pipelineBarrier(stage::eComputeShader, stage::eTransfer, {},
        vk::MemoryBarrier(access::eShaderWrite, access::eTransferRead), {}, {});
    cmd.copyBuffer(out.buffer->buffer, prog.staging_out->buffer, vk::BufferCopy(out.offset, 0, ggml_nbytes(prog.output)));
    cmd.pipelineBarrier(stage::eTransfer, stage::eHost, {},
        vk::MemoryBarrier(access::eTransferWrite, access::eHostRead), {}, {});
    cmd.end();
    prog.recorded = true;
}

ggml_vk_program_t ggml_vk_program_create(ggml_backend_t backend, ggml_cgraph * graph, ggml_tensor * input, ggml_tensor * output,
                                         ggml_tensor * external) {
    GGML_ASSERT(ggml_backend_is_vk(backend));
    auto prog = std::make_unique<ggml_vk_program>();
    prog->ctx      = (ggml_backend_vk_context *) backend->context;
    prog->device   = prog->ctx->device;
    prog->input    = input;
    prog->output   = output;
    prog->external = external;
    try {
        ggml_vk_program_prepare(*prog, graph);
        if (external == nullptr) {
            ggml_vk_program_record(*prog);
        }
    } catch (const std::exception & e) {  // includes vk::SystemError
        GGML_LOG_ERROR("%s: %s\n", __func__, e.what());
        return nullptr;
    }
    return prog.release();
}

static bool ggml_vk_program_set_external(ggml_vk_program & prog, const vk_buffer & buffer) {
    GGML_ASSERT(prog.external != nullptr);
    try {
        // The commands become invalid with the first update. A run is never pending here, because it waits for its completion.
        prog.recorded = false;
        const vk::DescriptorBufferInfo info = ggml_vk_program_descriptor(buffer, 0, buffer->size);
        for (const ggml_vk_program_node & node : prog.nodes) {
            for (const uint32_t binding : node.external_bindings) {
                prog.device->device.updateDescriptorSets(vk::WriteDescriptorSet(node.descriptor_set, binding, 0, 1, vk::DescriptorType::eStorageBuffer, nullptr, &info), {});
            }
        }
        ggml_vk_program_record(prog);
    } catch (const vk::SystemError & e) {
        GGML_LOG_ERROR("%s: %s\n", __func__, e.what());
        return false;
    }
    prog.external_memory = buffer;
    return true;
}

bool ggml_vk_program_import_external(ggml_vk_program_t program, const void * data, size_t size, size_t * offset) {
    if (!program->device->external_memory_host) {
        return false;
    }
    const uintptr_t alignment = program->device->min_imported_host_pointer_alignment;
    const uintptr_t address   = reinterpret_cast<uintptr_t>(data);
    const uintptr_t begin     = address / alignment * alignment;
    const uintptr_t end       = (address + size + alignment - 1) / alignment * alignment;
    const vk_buffer buffer = ggml_vk_buffer_from_host_ptr(program->device, reinterpret_cast<void *>(begin), end - begin);
    if (!buffer || !ggml_vk_program_set_external(*program, buffer)) {
        return false;
    }
    *offset = address - begin;
    return true;
}

void * ggml_vk_program_alloc_external(ggml_vk_program_t program, size_t size) {
    try {
        const vk_buffer buffer = ggml_vk_program_staging(program->device, GGML_PAD(size, 4));
        return ggml_vk_program_set_external(*program, buffer) ? buffer->ptr : nullptr;
    } catch (const vk::SystemError & e) {
        GGML_LOG_ERROR("%s: %s\n", __func__, e.what());
        return nullptr;
    }
}

void ggml_vk_program_free(ggml_vk_program_t program) {
    delete program;
}

void * ggml_vk_program_input(ggml_vk_program_t program) {
    return program->staging_in->ptr;
}

const void * ggml_vk_program_output(ggml_vk_program_t program) {
    return program->staging_out->ptr;
}

ggml_status ggml_vk_program_run(ggml_vk_program_t program) {
    if (!program->recorded) {
        GGML_LOG_ERROR("%s: the external memory is not set\n", __func__);
        return GGML_STATUS_FAILED;
    }
    vk::Device & dev = program->device->device;
    try {
        dev.resetFences({ program->fence });
        const vk::SubmitInfo submit({}, {}, program->command_buffer);
        program->device->compute_queue->handle->submit(submit, program->fence);
        if (dev.waitForFences({ program->fence }, true, UINT64_MAX) != vk::Result::eSuccess) {
            GGML_LOG_ERROR("%s: waiting for the fence failed\n", __func__);
            return GGML_STATUS_FAILED;
        }
    } catch (const vk::SystemError & e) {
        GGML_LOG_ERROR("%s: %s\n", __func__, e.what());
        return GGML_STATUS_FAILED;
    }
    return GGML_STATUS_SUCCESS;
}

void ggml_vk_program_print_timings(ggml_vk_program_t program) {
    if (!program->query_pool) {
        return;
    }
    const uint32_t count = uint32_t(program->nodes.size()) + 1;
    std::vector<uint64_t> ticks(count);
    if (program->device->device.getQueryPoolResults(program->query_pool, 0, count, count * sizeof(uint64_t), ticks.data(),
            sizeof(uint64_t), vk::QueryResultFlagBits::e64 | vk::QueryResultFlagBits::eWait) != vk::Result::eSuccess) {
        GGML_LOG_ERROR("%s: no query results\n", __func__);
        return;
    }
    const double us = program->device->properties.limits.timestampPeriod / 1000.0;
    for (uint32_t i = 1; i < count; i++) {
        GGML_LOG_INFO("%8.2f us  %s\n", double(ticks[i] - ticks[i - 1]) * us, program->nodes[i - 1].name.c_str());
    }
    GGML_LOG_INFO("%8.2f us  total\n", double(ticks[count - 1] - ticks[0]) * us);
}

#if defined(GGML_VULKAN_PROGRAMS_ONLY)
const uint32_t * ggml_vk_compile_shader(size_t size, const char * data, size_t * word_count, const char ** error) {
    GGML_UNUSED(size);
    GGML_UNUSED(data);
    *word_count = 0;
    *error = "ggml was built with GGML_VULKAN_PROGRAMS_ONLY, so the built-in operations are not available";
    return nullptr;
}
#endif
