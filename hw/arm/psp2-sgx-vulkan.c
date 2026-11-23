/*
 * SPDX-License-Identifier: GPL-2.0-only
 * Copyright (c) 2026 Willi Ye
 */
/*
 * PlayStation Vita ("psp2") machine: Vulkan rasterization of decoded SGX draws.
 *
 * The instance, device, render pass, staging buffer, target image and
 * pipelines persist across frames. A frame uploads the render target once,
 * renders its draws in order in one render pass and reads the target back
 * after the fence signals. A failed frame rebuilds everything on the next one.
 */
#include "qemu/osdep.h"
#include <math.h>
#include <vulkan/vulkan.h>
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/lockable.h"
#include "qemu/thread.h"
#include "psp2-sgx-shader.h"
#include "psp2-sgx-vulkan.h"

#define VULKAN_GEOMETRY_MAX (64 * 1024 * 1024)
#define VULKAN_SECONDARY_BYTES (SGX_FRAGMENT_SECONDARY_WORDS * 4)
/* Texels kept resident as images between renders, least recently used evicted. */
#define VULKAN_IMAGE_CACHE_BYTES (256 * 1024 * 1024)

/* Indexed by Psp2SgxTargetFormat. */
static const VkFormat vulkan_target_formats[PSP2_SGX_TARGET_FORMATS] = {
    VK_FORMAT_R8G8B8A8_UNORM, VK_FORMAT_R16G16B16A16_SFLOAT, VK_FORMAT_R32G32_SFLOAT,
    VK_FORMAT_R32_SFLOAT,
};
static const unsigned vulkan_target_bytes[PSP2_SGX_TARGET_FORMATS] = { 4, 8, 8, 4 };
#define VULKAN_DEPTH_FORMAT VK_FORMAT_D32_SFLOAT_S8_UINT

typedef struct VulkanPipeline {
    VkShaderModule fragment;
    VkPipeline pipeline;
} VulkanPipeline;

/*
 * The vertex stage's buffers, in the bindings sgx_vertex_compile() emits: the PA
 * words, the SA words, the outputs, the parameters, then one for each texture.
 */
#define VULKAN_COMPUTE_BUFFERS (4 + SGX_VERTEX_TEXTURES)

typedef struct VulkanCompute {
    VkShaderModule module;
    VkPipeline pipeline;
} VulkanCompute;

typedef struct VulkanTexture {
    guint frame_texture;                /* index into the frame's textures */
    uint32_t width, height, levels;
    Psp2SgxTargetFormat format;
    bool mag_nearest, min_nearest, mip_linear;
    uint8_t addr_u, addr_v;
    uint8_t dadjust;
    bool cube;
} VulkanTexture;

typedef struct VulkanDraw {
    VkPipeline pipeline;
    GBytes *fragment;
    SgxBlend blend;
    unsigned depth_compare;
    bool depth_write;
    uint32_t stencil;
    bool reads_dest;                    /* binds the target as set 1 */
    unsigned sets;                      /* texture coordinate sets at binding 1 */
    unsigned textures;
    VkViewport viewport;
    VkRect2D scissor;
    uint8_t stencil_ref, stencil_compare_mask, stencil_write_mask;
    /* Offsets into the frame geometry; the SA words start at a uniform buffer offset. */
    VkDeviceSize secondary, positions, varyings, index;
    uint32_t indices;
    VulkanTexture texture[SGX_FRAGMENT_TEXTURES];
} VulkanDraw;

QEMU_BUILD_BUG_ON(sizeof(((Psp2SgxDraw *)0)->secondary) != VULKAN_SECONDARY_BYTES);
QEMU_BUILD_BUG_ON(ARRAY_SIZE(((Psp2SgxDraw *)0)->texture) != SGX_FRAGMENT_TEXTURES);

typedef struct VulkanComputeOutput {
    SgxVertexOutput *out;
    VkDeviceSize offset, bytes;
} VulkanComputeOutput;

struct Psp2SgxVulkan {
    /* Vulkan objects: every member before 'pipelines' is zeroed on release. */
    VkInstance instance;
    VkPhysicalDevice physical;
    VkPhysicalDeviceMemoryProperties memory;
    uint32_t family;
    VkDevice device;
    VkQueue queue;
    VkCommandPool pool;
    VkCommandBuffer command;
    VkFence fence;
    /* Indexed by texture count: the SA uniform block at binding 0, then the textures. */
    VkDescriptorSetLayout set_layout[SGX_FRAGMENT_TEXTURES + 1];
    VkPipelineLayout layout[SGX_FRAGMENT_TEXTURES + 1];
    /* Set 1 of a program that reads its target: the colour attachment as a subpass input. */
    VkDescriptorSetLayout dest_set_layout;
    VkPipelineLayout dest_layout[SGX_FRAGMENT_TEXTURES + 1];
    bool order_access;                  /* VK_EXT_rasterization_order_attachment_access */
    bool mirror_clamp;                  /* VK_KHR_sampler_mirror_clamp_to_edge */
    VkDeviceSize uniform_alignment;     /* of uniform buffer offsets, at least 4 */
    /*
     * Indexed by mag_nearest, min_nearest, addr_u, addr_v, mip_linear, then
     * DADJUST; created when a draw first needs one.
     */
    VkSampler sampler[2][2][4][4][2][64];
    VkShaderModule vertex[SGX_VERTEX_SETS + 1]; /* indexed by texture coordinate sets */
    VkRenderPass render_pass[PSP2_SGX_TARGET_FORMATS];        /* indexed by Psp2SgxTargetFormat */
    /* Four samples a pixel resolved into the target, indexed by Psp2SgxTargetFormat. */
    VkRenderPass multisample_pass[PSP2_SGX_TARGET_FORMATS];
    VkRenderPass depth_load_pass[PSP2_SGX_TARGET_FORMATS];  /* single-sampled, depth loaded */
    GArray *background;                 /* SPIR-V of the background fragment stage */
    VkBuffer staging;
    VkDeviceMemory staging_memory;
    VkDeviceSize staging_size;
    uint8_t *mapped;
    uint32_t width, height;
    Psp2SgxTargetFormat format;
    VkImage image;
    VkDeviceMemory image_memory;
    VkImageView view;
    uint32_t samples;
    VkImage sample_image;               /* with four samples, resolved into image */
    VkDeviceMemory sample_memory;
    VkImageView sample_view;
    VkImage depth_image;
    VkDeviceMemory depth_memory;
    VkImageView depth_view;
    VkFramebuffer framebuffer;

    /*
     * The vertex stage: one descriptor set of storage buffers, dispatched and
     * waited for on a logical device of its own. A TA advancing while a render
     * is in flight runs its batches beside the render instead of queueing behind
     * it on the one queue lavapipe offers.
     */
    VkDevice compute_device;
    VkQueue compute_queue;
    VkCommandPool compute_command_pool;
    VkCommandBuffer compute_command;
    VkFence compute_fence;
    VkDescriptorSetLayout compute_set_layout;
    VkPipelineLayout compute_layout;
    VkDescriptorPool compute_pool;
    VkDescriptorSet *compute_sets;      /* one for each job of the largest batch so far */
    unsigned compute_set_capacity;
    VkDeviceSize storage_alignment;     /* of storage buffer offsets, at least 4 */
    VkBuffer compute_buffer[VULKAN_COMPUTE_BUFFERS];
    VkDeviceMemory compute_memory[VULKAN_COMPUTE_BUFFERS];
    VkDeviceSize compute_size[VULKAN_COMPUTE_BUFFERS];
    uint8_t *compute_mapped[VULKAN_COMPUTE_BUFFERS];
    /* A submitted batch not yet finished: where its jobs' positions go. */
    bool compute_pending;
    VulkanComputeOutput *compute_outputs;
    unsigned compute_output_count;

    GHashTable *pipelines;              /* flags word and fragment SPIR-V -> VulkanPipeline */
    GHashTable *images;                 /* VulkanImageKey -> VulkanCachedImage */
    VkDeviceSize image_bytes;           /* texels held by images */
    uint64_t render_serial;             /* renders begun, for least recently used */
    GHashTable *compute_pipelines;      /* vertex SPIR-V -> VulkanCompute */
    /*
     * A TA advancing while a render is in flight (psp2-sgx.c sgx_isp_service)
     * reaches the renderer from the worker as the render thread uses it. The
     * worker's vertex batches hold compute_lock; its residency checks and the
     * render thread's caching of uploaded images hold image_lock; a release, on
     * either thread, holds both. Everything else a render touches the worker
     * leaves alone until the render thread is joined.
     */
    QemuMutex compute_lock, image_lock;
    bool open;
    uint32_t frame_width, frame_height;
    Psp2SgxTargetFormat frame_format;
    float frame_depth;
    unsigned frame_samples;
    SgxRegionMask mask;
    GByteArray *active_tiles;
    uint32_t *depth_out;                /* this frame's I24ZI8S depth store, if any */
    const uint32_t *depth_in;           /* and the I24ZI8S depth it starts from */
    GByteArray *target, *geometry;
    GArray *draws;                      /* VulkanDraw */
    GArray *textures;                   /* VulkanFrameTexture: this frame's uploads */
};

/*
 * An image of texels identified by the hash sgx_texture_load() gives, kept
 * between renders: a title screen samples the same textures every frame, and
 * creating, uploading and freeing an image for each cost most of lavapipe's time.
 */
typedef struct VulkanImageKey {
    uint64_t hash;
    uint32_t width, height, levels;
    Psp2SgxTargetFormat format;
    bool cube;
} VulkanImageKey;

typedef struct VulkanCachedImage {
    VulkanImageKey key;
    VkImage image;
    VkDeviceMemory memory;
    VkImageView view;
    size_t size;
    uint64_t used;                      /* render_serial of the last render sampling it */
} VulkanCachedImage;

/*
 * A texture this frame samples, each distinct one once.  SceShell draws one
 * atlas or one glyph sheet from dozens of draws, and the frame budget is
 * per frame, so a repeat of the same texels is bound to the earlier copy.
 * One already resident needs no upload; one with a source hash becomes resident.
 */
typedef struct VulkanFrameTexture {
    VkDeviceSize offset;                /* into the frame geometry, without cached */
    size_t size;
    uint64_t hash;
    uint32_t width, height, levels;
    Psp2SgxTargetFormat format;
    bool cube;
    bool keep;                          /* the hash is the source's: cache the image */
    VulkanCachedImage *cached;
    VkImage image;                      /* this frame's, without cached */
    VkDeviceMemory memory;
    VkImageView view;
} VulkanFrameTexture;

static guint vulkan_image_key_hash(gconstpointer key)
{
    return ((const VulkanImageKey *)key)->hash;
}

static gboolean vulkan_image_key_equal(gconstpointer a, gconstpointer b)
{
    const VulkanImageKey *x = a, *y = b;

    return x->hash == y->hash && x->width == y->width && x->height == y->height &&
           x->levels == y->levels && x->format == y->format && x->cube == y->cube;
}

/*
 * Eight bytes a step, each word multiplied in and the running value rotated (the
 * byte-at-a-time FNV this replaces was most of a draw for a game's
 * 1536x384 half-float G-buffer reads), then finalised with murmur3's fmix64.
 */
static uint64_t vulkan_texel_hash(const uint8_t *data, size_t size)
{
    uint64_t hash = UINT64_C(0xcbf29ce484222325) ^ size;
    size_t n = 0;

    for (; n + 8 <= size; n += 8) {
        hash = rol64(hash ^ (ldq_le_p(data + n) * UINT64_C(0x9e3779b97f4a7c15)), 31) *
               UINT64_C(0xff51afd7ed558ccd);
    }
    for (; n < size; n++) {
        hash = (hash ^ data[n]) * UINT64_C(0x100000001b3);
    }
    hash ^= hash >> 33;
    hash *= UINT64_C(0xff51afd7ed558ccd);
    hash ^= hash >> 33;
    hash *= UINT64_C(0xc4ceb9fe1a85ec53);
    return hash ^ (hash >> 33);
}

/* g_bytes_hash takes a byte at a time; the pipeline keys are kilobytes of SPIR-V. */
static guint vulkan_bytes_hash(gconstpointer bytes)
{
    gsize size;
    const uint8_t *data = g_bytes_get_data((GBytes *)bytes, &size);

    return vulkan_texel_hash(data, size);
}

static bool vulkan_ok(VkResult result, const char *operation, Error **errp)
{
    if (result != VK_SUCCESS) {
        error_setg(errp, "%s failed: %d", operation, result);
        return false;
    }
    return true;
}

/*
 * An unbounded fence wait cannot tell a slow submission from one that never
 * completes, and both look the same from outside: the SGX event stream simply
 * stops. The guest's own lockup watchdog gives a render 134 to 201 ms before it
 * declares the GPU hung, so an overrun here is
 * the failure worth naming. Wait in slices and report, rather than stop quietly.
 */
static bool vulkan_wait(VkDevice device, VkFence fence, const char *what, Error **errp)
{
    const uint64_t slice_ns = 1000ull * 1000ull * 1000ull;
    const gint64 began = g_get_monotonic_time();

    for (unsigned slice = 0; ; slice++) {
        VkResult result = vkWaitForFences(device, 1, &fence, VK_TRUE, slice_ns);

        if (result == VK_SUCCESS) {
            if (slice) {
                warn_report("psp2.sgx: %s finished after %.1f s", what,
                            (g_get_monotonic_time() - began) / 1e6);
            }
            return true;
        }
        if (result != VK_TIMEOUT) {
            return vulkan_ok(result, "vkWaitForFences", errp);
        }
        warn_report("psp2.sgx: %s has waited %.1f s for the Vulkan device", what,
                    (g_get_monotonic_time() - began) / 1e6);
    }
}

static bool vulkan_allocate_on(Psp2SgxVulkan *vk, VkDevice device,
                               const VkMemoryRequirements *requirements,
                               VkMemoryPropertyFlags flags, VkDeviceMemory *memory,
                               Error **errp)
{
    for (uint32_t i = 0; i < vk->memory.memoryTypeCount; i++) {
        if ((requirements->memoryTypeBits & (1u << i)) &&
            (vk->memory.memoryTypes[i].propertyFlags & flags) == flags) {
            VkMemoryAllocateInfo info = {
                .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
                .allocationSize = requirements->size,
                .memoryTypeIndex = i,
            };

            return vulkan_ok(vkAllocateMemory(device, &info, NULL, memory),
                             "vkAllocateMemory", errp);
        }
    }
    error_setg(errp, "required Vulkan memory type absent");
    return false;
}

static bool vulkan_allocate(Psp2SgxVulkan *vk, const VkMemoryRequirements *requirements,
                            VkMemoryPropertyFlags flags, VkDeviceMemory *memory,
                            Error **errp)
{
    return vulkan_allocate_on(vk, vk->device, requirements, flags, memory, errp);
}

/* An image with its memory and view; release handles on failure too. */
/* SgxTextureAddr to Vulkan: REPEAT, MIRROR, CLAMP and MIRROR_CLAMP */
static const VkSamplerAddressMode vulkan_address_mode[4] = {
    VK_SAMPLER_ADDRESS_MODE_REPEAT,
    VK_SAMPLER_ADDRESS_MODE_MIRRORED_REPEAT,
    VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
    VK_SAMPLER_ADDRESS_MODE_MIRROR_CLAMP_TO_EDGE,
};

/*
 * Modelled SGX texture state: linear or point min and mag filters, each on its
 * own, repeat, mirror, clamp to edge or mirror once and clamp, nearest or
 * linear mip filtering, and DADJUST as the level of detail bias. Image views
 * bound the levels, so the level of detail is left unclamped.
 */
static VkSampler vulkan_sampler(Psp2SgxVulkan *vk, const VulkanTexture *texture, Error **errp)
{
    const unsigned u = texture->addr_u & 3, v = texture->addr_v & 3;
    VkSampler *sampler = &vk->sampler[texture->mag_nearest][texture->min_nearest][u][v]
                                     [texture->mip_linear][texture->dadjust & 63];
    const VkSamplerCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
        .magFilter = texture->mag_nearest ? VK_FILTER_NEAREST : VK_FILTER_LINEAR,
        .minFilter = texture->min_nearest ? VK_FILTER_NEAREST : VK_FILTER_LINEAR,
        .mipmapMode = texture->mip_linear ? VK_SAMPLER_MIPMAP_MODE_LINEAR :
                                            VK_SAMPLER_MIPMAP_MODE_NEAREST,
        .addressModeU = vulkan_address_mode[u],
        .addressModeV = vulkan_address_mode[v],
        .addressModeW = vulkan_address_mode[v],
        .mipLodBias = ((int)(texture->dadjust & 63) - 31) / 8.0f,
        .maxLod = VK_LOD_CLAMP_NONE,
    };

    if (!vk->mirror_clamp &&
        (u == SGX_TEXTURE_ADDR_MIRROR_CLAMP || v == SGX_TEXTURE_ADDR_MIRROR_CLAMP)) {
        error_setg(errp, "MIRROR_CLAMP addressing needs "
                   VK_KHR_SAMPLER_MIRROR_CLAMP_TO_EDGE_EXTENSION_NAME);
        return VK_NULL_HANDLE;
    }
    if (!*sampler &&
        !vulkan_ok(vkCreateSampler(vk->device, &info, NULL, sampler), "vkCreateSampler",
                   errp)) {
        *sampler = VK_NULL_HANDLE;
    }
    return *sampler;
}

/* A 2D image and its view, or with cube six layers viewed as a cube map. */
static bool vulkan_image(Psp2SgxVulkan *vk, uint32_t width, uint32_t height, uint32_t levels,
                         bool cube, VkSampleCountFlagBits samples, VkFormat format,
                         VkImageUsageFlags usage, VkImage *image, VkDeviceMemory *memory,
                         VkImageView *view, Error **errp)
{
    VkImageCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
        .flags = cube ? VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT : 0,
        .imageType = VK_IMAGE_TYPE_2D,
        .format = format,
        .extent = { width, height, 1 },
        .mipLevels = levels,
        .arrayLayers = cube ? 6 : 1,
        .samples = samples,
        .tiling = VK_IMAGE_TILING_OPTIMAL,
        .usage = usage,
    };
    VkImageViewCreateInfo view_info = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
        .viewType = cube ? VK_IMAGE_VIEW_TYPE_CUBE : VK_IMAGE_VIEW_TYPE_2D,
        .format = format,
        .subresourceRange = {
            format == VULKAN_DEPTH_FORMAT ? VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT :
                                            VK_IMAGE_ASPECT_COLOR_BIT,
            0, levels, 0, cube ? 6 : 1,
        },
    };
    VkMemoryRequirements requirements;

    if (!vulkan_ok(vkCreateImage(vk->device, &info, NULL, image), "vkCreateImage", errp)) {
        return false;
    }
    vkGetImageMemoryRequirements(vk->device, *image, &requirements);
    if (!vulkan_allocate(vk, &requirements, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, memory, errp) ||
        !vulkan_ok(vkBindImageMemory(vk->device, *image, *memory, 0), "vkBindImageMemory",
                   errp)) {
        return false;
    }
    view_info.image = *image;
    return vulkan_ok(vkCreateImageView(vk->device, &view_info, NULL, view),
                     "vkCreateImageView", errp);
}

static void vulkan_image_release(Psp2SgxVulkan *vk, VkImage image, VkDeviceMemory memory,
                                 VkImageView view)
{
    vkDestroyImageView(vk->device, view, NULL);
    vkDestroyImage(vk->device, image, NULL);
    vkFreeMemory(vk->device, memory, NULL);
}

static bool vulkan_module_on(VkDevice device, const uint32_t *words, size_t count,
                             VkShaderModule *module, Error **errp)
{
    VkShaderModuleCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
        .codeSize = count * sizeof(uint32_t),
        .pCode = words,
    };

    return vulkan_ok(vkCreateShaderModule(device, &info, NULL, module),
                     "vkCreateShaderModule", errp);
}

static bool vulkan_module(Psp2SgxVulkan *vk, const uint32_t *words, size_t count,
                          VkShaderModule *module, Error **errp)
{
    return vulkan_module_on(vk->device, words, count, module, errp);
}

static bool vulkan_render_passes(Psp2SgxVulkan *vk, Error **errp)
{
    /*
     * Each pass loads the uploaded target and leaves it ready for readback. Its
     * depth starts at the frame's clear value and is kept for a depth store
     * (psp2_sgx_vulkan_depth_readback).
     */
    VkAttachmentDescription attachments[2] = {
        {
            .samples = VK_SAMPLE_COUNT_1_BIT,
            .loadOp = VK_ATTACHMENT_LOAD_OP_LOAD,
            .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
            .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
            .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .initialLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
            .finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        }, {
            .format = VULKAN_DEPTH_FORMAT,
            .samples = VK_SAMPLE_COUNT_1_BIT,
            .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
            .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .stencilStoreOp = VK_ATTACHMENT_STORE_OP_STORE,
            .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
        },
    };
    /*
     * Single-sampled passes also read the colour attachment as a subpass input,
     * for programs that blend in the shader (sgx_fragment_compile reads_dest). With
     * rasterization order access, each fragment reads what earlier ones wrote.
     */
    VkAttachmentReference color = { 0, VK_IMAGE_LAYOUT_GENERAL };
    const VkAttachmentReference input = { 0, VK_IMAGE_LAYOUT_GENERAL };
    VkAttachmentReference depth = { 1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL };
    VkSubpassDescription subpass = {
        .pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS,
        .colorAttachmentCount = 1,
        .pColorAttachments = &color,
        .pDepthStencilAttachment = &depth,
        .inputAttachmentCount = 1,
        .pInputAttachments = &input,
        .flags = vk->order_access ?
                 VK_SUBPASS_DESCRIPTION_RASTERIZATION_ORDER_ATTACHMENT_COLOR_ACCESS_BIT_EXT : 0,
    };
    VkSubpassDependency dependencies[] = {
        {
            .srcSubpass = VK_SUBPASS_EXTERNAL,
            .dstSubpass = 0,
            .srcStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                            VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT |
                            VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
            .srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT,
            .dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT |
                             VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                             VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                             VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
        }, {
            .srcSubpass = 0,
            .dstSubpass = VK_SUBPASS_EXTERNAL,
            .srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
            .dstStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT,
            .srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
            .dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT,
        },
    };
    VkRenderPassCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO,
        .attachmentCount = ARRAY_SIZE(attachments),
        .pAttachments = attachments,
        .subpassCount = 1,
        .pSubpasses = &subpass,
        .dependencyCount = ARRAY_SIZE(dependencies),
        .pDependencies = dependencies,
    };

    for (unsigned i = 0; i < ARRAY_SIZE(vk->render_pass); i++) {
        attachments[0].format = vulkan_target_formats[i];
        if (!vulkan_ok(vkCreateRenderPass(vk->device, &info, NULL, &vk->render_pass[i]),
                       "vkCreateRenderPass", errp)) {
            return false;
        }
    }
    /*
     * A depth load copies the depth and stencil in before the pass, which then
     * keeps them. Load operations do not affect render pass compatibility, so
     * the same pipelines and framebuffers serve both.
     */
    attachments[1].loadOp = attachments[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    attachments[1].initialLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    for (unsigned i = 0; i < ARRAY_SIZE(vk->depth_load_pass); i++) {
        attachments[0].format = vulkan_target_formats[i];
        if (!vulkan_ok(vkCreateRenderPass(vk->device, &info, NULL, &vk->depth_load_pass[i]),
                       "vkCreateRenderPass", errp)) {
            return false;
        }
    }
    attachments[1].loadOp = attachments[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    attachments[1].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

    /*
     * The multisampled passes render four samples a pixel with four-sample depth
     * and resolve them into the target. The background draw covers every sample,
     * so neither the samples nor the resolved target are loaded.
     */
    VkAttachmentDescription multisampled[3] = { attachments[0], attachments[1], attachments[0] };
    VkAttachmentReference resolve = { 2, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };

    multisampled[0].samples = multisampled[1].samples = VK_SAMPLE_COUNT_4_BIT;
    multisampled[0].loadOp = multisampled[2].loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    multisampled[0].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    multisampled[0].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    multisampled[0].finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    subpass.pResolveAttachments = &resolve;
    subpass.inputAttachmentCount = 0;
    subpass.pInputAttachments = NULL;
    subpass.flags = 0;
    color.layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    info.attachmentCount = ARRAY_SIZE(multisampled);
    info.pAttachments = multisampled;
    for (unsigned i = 0; i < ARRAY_SIZE(vk->multisample_pass); i++) {
        multisampled[0].format = multisampled[2].format = vulkan_target_formats[i];
        if (!vulkan_ok(vkCreateRenderPass(vk->device, &info, NULL, &vk->multisample_pass[i]),
                       "vkCreateRenderPass", errp)) {
            return false;
        }
    }
    return true;
}

static bool vulkan_init(Psp2SgxVulkan *vk, Error **errp)
{
    VkApplicationInfo app = {
        .sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
        .pApplicationName = "QEMU psp2 SGX",
        .apiVersion = VK_API_VERSION_1_1,
    };
    VkInstanceCreateInfo instance_info = {
        .sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
        .pApplicationInfo = &app,
    };
    const float priority = 1.0f;
    VkDeviceQueueCreateInfo queue_info = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
        .queueCount = 1,
        .pQueuePriorities = &priority,
    };
    const char *enabled[2];
    VkPhysicalDeviceRasterizationOrderAttachmentAccessFeaturesEXT order_features = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RASTERIZATION_ORDER_ATTACHMENT_ACCESS_FEATURES_EXT,
        .rasterizationOrderColorAttachmentAccess = VK_TRUE,
    };
    VkDeviceCreateInfo device_info = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
        .queueCreateInfoCount = 1,
        .pQueueCreateInfos = &queue_info,
    };
    VkCommandPoolCreateInfo pool_info = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
    };
    VkCommandBufferAllocateInfo command_info = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
        .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
        .commandBufferCount = 1,
    };
    VkFenceCreateInfo fence_info = { .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    /* The SA words at binding 0, then one combined image sampler a texture. */
    VkDescriptorSetLayoutBinding bindings[1 + SGX_FRAGMENT_TEXTURES] = {
        { 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL },
    };
    VkDescriptorSetLayoutCreateInfo set_info = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .pBindings = bindings,
    };
    VkPhysicalDeviceProperties properties;
    g_autofree VkPhysicalDevice *devices = NULL;
    uint32_t count = 0;
    int best = 0;

    if (!vulkan_ok(vkCreateInstance(&instance_info, NULL, &vk->instance), "vkCreateInstance",
                   errp) ||
        !vulkan_ok(vkEnumeratePhysicalDevices(vk->instance, &count, NULL),
                   "vkEnumeratePhysicalDevices", errp)) {
        return false;
    }
    devices = g_new0(VkPhysicalDevice, MAX(count, 1));
    if (!vulkan_ok(vkEnumeratePhysicalDevices(vk->instance, &count, devices),
                   "vkEnumeratePhysicalDevices", errp)) {
        return false;
    }
    for (uint32_t d = 0; d < count; d++) {
        g_autofree VkQueueFamilyProperties *queues = NULL;
        uint32_t families = 0;
        int score;

        vkGetPhysicalDeviceProperties(devices[d], &properties);
        score = properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 3 :
                properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 2 : 1;
        vkGetPhysicalDeviceQueueFamilyProperties(devices[d], &families, NULL);
        queues = g_new0(VkQueueFamilyProperties, MAX(families, 1));
        vkGetPhysicalDeviceQueueFamilyProperties(devices[d], &families, queues);
        for (uint32_t i = 0; i < families; i++) {
            if (queues[i].queueCount && (queues[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) &&
                score > best) {
                vk->physical = devices[d];
                vk->family = i;
                best = score;
            }
        }
    }
    if (!vk->physical) {
        error_setg(errp, "no Vulkan graphics queue");
        return false;
    }
    vkGetPhysicalDeviceProperties(vk->physical, &properties);
    /* Push constants would not do: lavapipe holds 256 bytes, the minimum is 128. */
    if (properties.limits.maxUniformBufferRange < VULKAN_SECONDARY_BYTES) {
        error_setg(errp, "Vulkan uniform buffers hold %u bytes, fewer than %u",
                   properties.limits.maxUniformBufferRange, VULKAN_SECONDARY_BYTES);
        return false;
    }
    vk->uniform_alignment = MAX(properties.limits.minUniformBufferOffsetAlignment, 4);
    vk->storage_alignment = MAX(properties.limits.minStorageBufferOffsetAlignment, 4);
    vkGetPhysicalDeviceMemoryProperties(vk->physical, &vk->memory);
    queue_info.queueFamilyIndex = pool_info.queueFamilyIndex = vk->family;
    {
        uint32_t extensions = 0;
        g_autofree VkExtensionProperties *extension = NULL;

        vkEnumerateDeviceExtensionProperties(vk->physical, NULL, &extensions, NULL);
        extension = g_new0(VkExtensionProperties, MAX(extensions, 1));
        vkEnumerateDeviceExtensionProperties(vk->physical, NULL, &extensions, extension);
        for (uint32_t e = 0; e < extensions; e++) {
            vk->order_access |= !strcmp(extension[e].extensionName,
                                        VK_EXT_RASTERIZATION_ORDER_ATTACHMENT_ACCESS_EXTENSION_NAME);
            vk->mirror_clamp |= !strcmp(extension[e].extensionName,
                                        VK_KHR_SAMPLER_MIRROR_CLAMP_TO_EDGE_EXTENSION_NAME);
        }
    }
    device_info.ppEnabledExtensionNames = enabled;
    if (vk->order_access) {
        enabled[device_info.enabledExtensionCount++] =
            VK_EXT_RASTERIZATION_ORDER_ATTACHMENT_ACCESS_EXTENSION_NAME;
        device_info.pNext = &order_features;
    }
    if (vk->mirror_clamp) {
        enabled[device_info.enabledExtensionCount++] =
            VK_KHR_SAMPLER_MIRROR_CLAMP_TO_EDGE_EXTENSION_NAME;
    }
    if (!vulkan_ok(vkCreateDevice(vk->physical, &device_info, NULL, &vk->device),
                   "vkCreateDevice", errp)) {
        return false;
    }
    vkGetDeviceQueue(vk->device, vk->family, 0, &vk->queue);
    if (!vulkan_ok(vkCreateCommandPool(vk->device, &pool_info, NULL, &vk->pool),
                   "vkCreateCommandPool", errp)) {
        return false;
    }
    command_info.commandPool = vk->pool;
    if (!vulkan_ok(vkAllocateCommandBuffers(vk->device, &command_info, &vk->command),
                   "vkAllocateCommandBuffers", errp) ||
        !vulkan_ok(vkCreateFence(vk->device, &fence_info, NULL, &vk->fence), "vkCreateFence",
                   errp) ||
        !vulkan_render_passes(vk, errp)) {
        return false;
    }
    for (unsigned n = 1; n <= SGX_FRAGMENT_TEXTURES; n++) {
        bindings[n] = (VkDescriptorSetLayoutBinding){
            n, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL,
        };
    }
    for (unsigned n = 0; n <= SGX_FRAGMENT_TEXTURES; n++) {
        set_info.bindingCount = 1 + n;
        if (!vulkan_ok(vkCreateDescriptorSetLayout(vk->device, &set_info, NULL,
                                                   &vk->set_layout[n]),
                       "vkCreateDescriptorSetLayout", errp)) {
            return false;
        }
    }
    for (unsigned i = 0; i < ARRAY_SIZE(vk->vertex); i++) {
        GArray *spirv = sgx_vertex_passthrough(i);
        bool ok = vulkan_module(vk, &g_array_index(spirv, uint32_t, 0), spirv->len,
                                &vk->vertex[i], errp);

        g_array_unref(spirv);
        if (!ok) {
            return false;
        }
    }
    vk->background = sgx_fragment_background();
    {
        const VkDescriptorSetLayoutBinding dest = {
            0, VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT, 1, VK_SHADER_STAGE_FRAGMENT_BIT, NULL,
        };

        set_info.bindingCount = 1;
        set_info.pBindings = &dest;
        if (!vulkan_ok(vkCreateDescriptorSetLayout(vk->device, &set_info, NULL,
                                                   &vk->dest_set_layout),
                       "vkCreateDescriptorSetLayout", errp)) {
            return false;
        }
    }
    for (unsigned n = 0; n < ARRAY_SIZE(vk->layout); n++) {
        const VkDescriptorSetLayout both[2] = { vk->set_layout[n], vk->dest_set_layout };
        VkPipelineLayoutCreateInfo layout_info = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
            .setLayoutCount = 1,
            .pSetLayouts = &vk->set_layout[n],
        };

        if (!vulkan_ok(vkCreatePipelineLayout(vk->device, &layout_info, NULL, &vk->layout[n]),
                       "vkCreatePipelineLayout", errp)) {
            return false;
        }
        layout_info.setLayoutCount = 2;
        layout_info.pSetLayouts = both;
        if (!vulkan_ok(vkCreatePipelineLayout(vk->device, &layout_info, NULL,
                                              &vk->dest_layout[n]),
                       "vkCreatePipelineLayout", errp)) {
            return false;
        }
    }
    info_report("psp2.sgx: rendering on Vulkan device %s", properties.deviceName);
    return true;
}

static void vulkan_release_locked(Psp2SgxVulkan *vk)
{
    GHashTableIter iter;
    gpointer value;

    if (vk->compute_device) {
        VkDevice device = vk->compute_device;

        vkDeviceWaitIdle(device);
        if (vk->compute_pipelines) {
            g_hash_table_iter_init(&iter, vk->compute_pipelines);
            while (g_hash_table_iter_next(&iter, NULL, &value)) {
                VulkanCompute *entry = value;

                vkDestroyPipeline(device, entry->pipeline, NULL);
                vkDestroyShaderModule(device, entry->module, NULL);
            }
        }
        for (unsigned n = 0; n < VULKAN_COMPUTE_BUFFERS; n++) {
            if (vk->compute_mapped[n]) {
                vkUnmapMemory(device, vk->compute_memory[n]);
            }
            vkDestroyBuffer(device, vk->compute_buffer[n], NULL);
            vkFreeMemory(device, vk->compute_memory[n], NULL);
        }
        vkDestroyDescriptorPool(device, vk->compute_pool, NULL);
        vkDestroyPipelineLayout(device, vk->compute_layout, NULL);
        vkDestroyDescriptorSetLayout(device, vk->compute_set_layout, NULL);
        vkDestroyFence(device, vk->compute_fence, NULL);
        vkDestroyCommandPool(device, vk->compute_command_pool, NULL);
        vkDestroyDevice(device, NULL);
    }
    if (vk->compute_pipelines) {
        g_hash_table_remove_all(vk->compute_pipelines);
    }
    g_clear_pointer(&vk->compute_sets, g_free);
    g_clear_pointer(&vk->compute_outputs, g_free);
    if (vk->device) {
        vkDeviceWaitIdle(vk->device);
        g_hash_table_iter_init(&iter, vk->images);
        while (g_hash_table_iter_next(&iter, NULL, &value)) {
            VulkanCachedImage *entry = value;

            vulkan_image_release(vk, entry->image, entry->memory, entry->view);
        }
        g_hash_table_iter_init(&iter, vk->pipelines);
        while (g_hash_table_iter_next(&iter, NULL, &value)) {
            VulkanPipeline *entry = value;

            vkDestroyPipeline(vk->device, entry->pipeline, NULL);
            vkDestroyShaderModule(vk->device, entry->fragment, NULL);
        }
        vkDestroyFramebuffer(vk->device, vk->framebuffer, NULL);
        vulkan_image_release(vk, vk->image, vk->image_memory, vk->view);
        vulkan_image_release(vk, vk->sample_image, vk->sample_memory, vk->sample_view);
        vulkan_image_release(vk, vk->depth_image, vk->depth_memory, vk->depth_view);
        if (vk->mapped) {
            vkUnmapMemory(vk->device, vk->staging_memory);
        }
        vkDestroyBuffer(vk->device, vk->staging, NULL);
        vkFreeMemory(vk->device, vk->staging_memory, NULL);
        for (unsigned i = 0; i < ARRAY_SIZE(vk->vertex); i++) {
            vkDestroyShaderModule(vk->device, vk->vertex[i], NULL);
        }
        for (unsigned n = 0; n < ARRAY_SIZE(vk->layout); n++) {
            vkDestroyPipelineLayout(vk->device, vk->layout[n], NULL);
            vkDestroyPipelineLayout(vk->device, vk->dest_layout[n], NULL);
            vkDestroyDescriptorSetLayout(vk->device, vk->set_layout[n], NULL);
        }
        vkDestroyDescriptorSetLayout(vk->device, vk->dest_set_layout, NULL);
        for (unsigned i = 0; i < ARRAY_SIZE(vk->render_pass); i++) {
            vkDestroyRenderPass(vk->device, vk->render_pass[i], NULL);
            vkDestroyRenderPass(vk->device, vk->multisample_pass[i], NULL);
            vkDestroyRenderPass(vk->device, vk->depth_load_pass[i], NULL);
        }
        for (unsigned i = 0; i < sizeof(vk->sampler) / sizeof(VkSampler); i++) {
            vkDestroySampler(vk->device, (&vk->sampler[0][0][0][0][0][0])[i], NULL);
        }
        vkDestroyFence(vk->device, vk->fence, NULL);
        vkDestroyCommandPool(vk->device, vk->pool, NULL);
        vkDestroyDevice(vk->device, NULL);
    }
    g_hash_table_remove_all(vk->pipelines);
    g_hash_table_remove_all(vk->images);
    vk->image_bytes = 0;
    if (vk->background) {
        g_array_unref(vk->background);
    }
    if (vk->instance) {
        vkDestroyInstance(vk->instance, NULL);
    }
    memset(vk, 0, offsetof(Psp2SgxVulkan, pipelines));
}

static void vulkan_release(Psp2SgxVulkan *vk)
{
    QEMU_LOCK_GUARD(&vk->compute_lock);
    QEMU_LOCK_GUARD(&vk->image_lock);
    vulkan_release_locked(vk);
}

static bool vulkan_staging(Psp2SgxVulkan *vk, VkDeviceSize size, Error **errp)
{
    VkBufferCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
        .size = ROUND_UP(size, 16 * 1024 * 1024),
        .usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                 VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT |
                 VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
    };
    VkMemoryRequirements requirements;
    void *pointer;

    if (size <= vk->staging_size) {
        return true;
    }
    if (vk->mapped) {
        vkUnmapMemory(vk->device, vk->staging_memory);
    }
    vkDestroyBuffer(vk->device, vk->staging, NULL);
    vkFreeMemory(vk->device, vk->staging_memory, NULL);
    vk->mapped = NULL;
    vk->staging = VK_NULL_HANDLE;
    vk->staging_memory = VK_NULL_HANDLE;
    vk->staging_size = 0;
    if (!vulkan_ok(vkCreateBuffer(vk->device, &info, NULL, &vk->staging), "vkCreateBuffer",
                   errp)) {
        return false;
    }
    vkGetBufferMemoryRequirements(vk->device, vk->staging, &requirements);
    if (!vulkan_allocate(vk, &requirements, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                         VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, &vk->staging_memory, errp) ||
        !vulkan_ok(vkBindBufferMemory(vk->device, vk->staging, vk->staging_memory, 0),
                   "vkBindBufferMemory", errp) ||
        !vulkan_ok(vkMapMemory(vk->device, vk->staging_memory, 0, VK_WHOLE_SIZE, 0, &pointer),
                   "vkMapMemory", errp)) {
        return false;
    }
    vk->mapped = pointer;
    vk->staging_size = info.size;
    return true;
}

static bool vulkan_target(Psp2SgxVulkan *vk, uint32_t width, uint32_t height,
                          Psp2SgxTargetFormat format, unsigned samples, Error **errp)
{
    const VkSampleCountFlagBits rate = samples == 4 ? VK_SAMPLE_COUNT_4_BIT :
                                                      VK_SAMPLE_COUNT_1_BIT;
    VkFramebufferCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO,
        .renderPass = samples == 4 ? vk->multisample_pass[format] : vk->render_pass[format],
        .attachmentCount = samples == 4 ? 3 : 2,
        .width = width,
        .height = height,
        .layers = 1,
    };
    VkImageView views[3];

    if (vk->image && vk->width == width && vk->height == height && vk->format == format &&
        vk->samples == samples) {
        return true;
    }
    vkDestroyFramebuffer(vk->device, vk->framebuffer, NULL);
    vulkan_image_release(vk, vk->image, vk->image_memory, vk->view);
    vulkan_image_release(vk, vk->sample_image, vk->sample_memory, vk->sample_view);
    vulkan_image_release(vk, vk->depth_image, vk->depth_memory, vk->depth_view);
    vk->framebuffer = VK_NULL_HANDLE;
    vk->image = vk->sample_image = vk->depth_image = VK_NULL_HANDLE;
    vk->image_memory = vk->sample_memory = vk->depth_memory = VK_NULL_HANDLE;
    vk->view = vk->sample_view = vk->depth_view = VK_NULL_HANDLE;
    vk->width = vk->height = 0;
    if (!vulkan_image(vk, width, height, 1, false, VK_SAMPLE_COUNT_1_BIT,
                      vulkan_target_formats[format],
                      VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                      VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                      VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT,
                      &vk->image, &vk->image_memory, &vk->view, errp) ||
        !vulkan_image(vk, width, height, 1, false, rate, VULKAN_DEPTH_FORMAT,
                      VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                      VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                      &vk->depth_image, &vk->depth_memory, &vk->depth_view, errp) ||
        (samples == 4 &&
         !vulkan_image(vk, width, height, 1, false, rate, vulkan_target_formats[format],
                       VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, &vk->sample_image,
                       &vk->sample_memory, &vk->sample_view, errp))) {
        return false;
    }
    views[0] = samples == 4 ? vk->sample_view : vk->view;
    views[1] = vk->depth_view;
    views[2] = vk->view;
    info.pAttachments = views;
    if (!vulkan_ok(vkCreateFramebuffer(vk->device, &info, NULL, &vk->framebuffer),
                   "vkCreateFramebuffer", errp)) {
        return false;
    }
    vk->width = width;
    vk->height = height;
    vk->format = format;
    vk->samples = samples;
    return true;
}

static VkPipeline vulkan_pipeline(Psp2SgxVulkan *vk, const VulkanDraw *draw, Error **errp)
{
    const unsigned sets = draw->sets;
    size_t fragment_size;
    const uint32_t *fragment = g_bytes_get_data(draw->fragment, &fragment_size);
    /* Positions at binding 0; each set's four lanes at binding 1, set n at location n + 1. */
    const VkVertexInputBindingDescription bindings[] = {
        { 0, 16, VK_VERTEX_INPUT_RATE_VERTEX }, { 1, 16 * sets, VK_VERTEX_INPUT_RATE_VERTEX },
    };
    VkVertexInputAttributeDescription attributes[1 + SGX_VERTEX_SETS] = {
        { 0, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 0 },
    };
    static const VkDynamicState dynamic_states[] = {
        VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR,
        VK_DYNAMIC_STATE_STENCIL_COMPARE_MASK, VK_DYNAMIC_STATE_STENCIL_WRITE_MASK,
        VK_DYNAMIC_STATE_STENCIL_REFERENCE,
    };
    VkPipelineVertexInputStateCreateInfo input = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount = sets ? 2 : 1,
        .pVertexBindingDescriptions = bindings,
        .vertexAttributeDescriptionCount = 1 + sets,
        .pVertexAttributeDescriptions = attributes,
    };
    VkPipelineInputAssemblyStateCreateInfo assembly = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
        .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST,
    };
    VkPipelineViewportStateCreateInfo viewport = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
        .viewportCount = 1,
        .scissorCount = 1,
    };
    VkPipelineRasterizationStateCreateInfo raster = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode = VK_POLYGON_MODE_FILL,
        .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
        .lineWidth = 1.0f,
    };
    VkPipelineMultisampleStateCreateInfo multisample = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
        .rasterizationSamples = vk->frame_samples == 4 ? VK_SAMPLE_COUNT_4_BIT :
                                                         VK_SAMPLE_COUNT_1_BIT,
    };
    VkPipelineColorBlendAttachmentState blend = {
        .blendEnable = draw->blend.enable,
        .srcColorBlendFactor = (VkBlendFactor)draw->blend.src_color,
        .dstColorBlendFactor = (VkBlendFactor)draw->blend.dst_color,
        .colorBlendOp = (VkBlendOp)draw->blend.color_op,
        .srcAlphaBlendFactor = (VkBlendFactor)draw->blend.src_alpha,
        .dstAlphaBlendFactor = (VkBlendFactor)draw->blend.dst_alpha,
        .alphaBlendOp = (VkBlendOp)draw->blend.alpha_op,
        .colorWriteMask = draw->blend.write_mask,
    };
    VkPipelineColorBlendStateCreateInfo color = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
        .flags = draw->reads_dest ?
                 VK_PIPELINE_COLOR_BLEND_STATE_CREATE_RASTERIZATION_ORDER_ATTACHMENT_ACCESS_BIT_EXT :
                 0,
        .attachmentCount = 1,
        .pAttachments = &blend,
    };
    /* The masks and the reference are dynamic. Both faces take the front-face word. */
    VkStencilOpState stencil = {
        .failOp = (VkStencilOp)((draw->stencil >> 22) & 7),
        .depthFailOp = (VkStencilOp)((draw->stencil >> 19) & 7),
        .passOp = (VkStencilOp)((draw->stencil >> 16) & 7),
        .compareOp = (VkCompareOp)((draw->stencil >> 25) & 7),
    };
    VkPipelineDepthStencilStateCreateInfo depth = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
        /* Vulkan writes depth only where the test is enabled; ALWAYS passes every pixel. */
        .depthTestEnable = VK_TRUE,
        .depthWriteEnable = draw->depth_write,
        .depthCompareOp = (VkCompareOp)draw->depth_compare,
        .stencilTestEnable = VK_TRUE,
        .front = stencil,
        .back = stencil,
    };
    VkPipelineDynamicStateCreateInfo dynamic = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount = ARRAY_SIZE(dynamic_states),
        .pDynamicStates = dynamic_states,
    };
    VkPipelineShaderStageCreateInfo stages[2] = {
        {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
            .stage = VK_SHADER_STAGE_VERTEX_BIT,
            .module = vk->vertex[sets],
            .pName = "main",
        }, {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
            .stage = VK_SHADER_STAGE_FRAGMENT_BIT,
            .pName = "main",
        },
    };
    VkGraphicsPipelineCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
        .stageCount = 2,
        .pStages = stages,
        .pVertexInputState = &input,
        .pInputAssemblyState = &assembly,
        .pViewportState = &viewport,
        .pRasterizationState = &raster,
        .pMultisampleState = &multisample,
        .pDepthStencilState = &depth,
        .pColorBlendState = &color,
        .pDynamicState = &dynamic,
        .layout = draw->reads_dest ? vk->dest_layout[draw->textures] :
                                     vk->layout[draw->textures],
        .renderPass = vk->frame_samples == 4 ? vk->multisample_pass[vk->frame_format] :
                                               vk->render_pass[vk->frame_format],
    };
    size_t size = fragment_size + 3 * sizeof(uint32_t);
    uint32_t *words = g_malloc(size);
    g_autoptr(GBytes) key = NULL;
    VulkanPipeline *entry;

    for (unsigned n = 0; n < sets; n++) {
        attributes[n + 1] = (VkVertexInputAttributeDescription){
            n + 1, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 16 * n,
        };
    }
    /* The texture count takes a field of its own: three bits held only up to 7. */
    words[0] = draw->blend.enable << 3 | draw->reads_dest << 4 |
               draw->depth_compare << 5 | draw->depth_write << 8 | sets << 9 |
               (vk->frame_samples == 4) << 13 | draw->blend.write_mask << 14;
    words[1] = draw->blend.src_color | draw->blend.dst_color << 5 | draw->blend.color_op << 10 |
               draw->blend.src_alpha << 13 | draw->blend.dst_alpha << 18 |
               draw->blend.alpha_op << 23;
    words[2] = ((draw->stencil >> 16) & 0xfff) | vk->frame_format << 12 |
               draw->textures << 20;
    memcpy(words + 3, fragment, fragment_size);
    key = g_bytes_new_take(words, size);
    entry = g_hash_table_lookup(vk->pipelines, key);
    if (entry) {
        return entry->pipeline;
    }
    entry = g_new0(VulkanPipeline, 1);
    if (!vulkan_module(vk, fragment, fragment_size / sizeof(uint32_t),
                       &entry->fragment, errp)) {
        g_free(entry);
        return VK_NULL_HANDLE;
    }
    stages[1].module = entry->fragment;
    if (!vulkan_ok(vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1, &info, NULL,
                                             &entry->pipeline),
                   "vkCreateGraphicsPipelines", errp)) {
        vkDestroyShaderModule(vk->device, entry->fragment, NULL);
        g_free(entry);
        return VK_NULL_HANDLE;
    }
    g_hash_table_insert(vk->pipelines, g_bytes_ref(key), entry);
    return entry->pipeline;
}

static void vulkan_draw_clear(gpointer opaque)
{
    VulkanDraw *draw = opaque;

    g_bytes_unref(draw->fragment);
}

Psp2SgxVulkan *psp2_sgx_vulkan_new(void)
{
    Psp2SgxVulkan *vk = g_new0(Psp2SgxVulkan, 1);

    vk->pipelines = g_hash_table_new_full(vulkan_bytes_hash, g_bytes_equal,
                                          (GDestroyNotify)g_bytes_unref, g_free);
    vk->images = g_hash_table_new_full(vulkan_image_key_hash, vulkan_image_key_equal,
                                       NULL, g_free);
    vk->target = g_byte_array_new();
    vk->active_tiles = g_byte_array_new();
    vk->geometry = g_byte_array_new();
    vk->draws = g_array_new(FALSE, FALSE, sizeof(VulkanDraw));
    g_array_set_clear_func(vk->draws, vulkan_draw_clear);
    vk->textures = g_array_new(FALSE, FALSE, sizeof(VulkanFrameTexture));
    qemu_mutex_init(&vk->compute_lock);
    qemu_mutex_init(&vk->image_lock);
    return vk;
}

void psp2_sgx_vulkan_free(Psp2SgxVulkan *vk)
{
    vulkan_release(vk);
    g_hash_table_unref(vk->pipelines);
    g_hash_table_unref(vk->images);
    g_byte_array_unref(vk->target);
    g_byte_array_unref(vk->active_tiles);
    g_byte_array_unref(vk->geometry);
    g_array_unref(vk->draws);
    g_array_unref(vk->textures);
    qemu_mutex_destroy(&vk->compute_lock);
    qemu_mutex_destroy(&vk->image_lock);
    g_free(vk);
}

static VulkanCachedImage *vulkan_image_find(Psp2SgxVulkan *vk, const Psp2SgxTexture *texture)
{
    const VulkanImageKey key = {
        texture->hash, texture->width, texture->height, texture->levels, texture->format,
        texture->cube,
    };

    return texture->hash ? g_hash_table_lookup(vk->images, &key) : NULL;
}

bool psp2_sgx_vulkan_resident(Psp2SgxVulkan *vk, const Psp2SgxTexture *texture)
{
    QEMU_LOCK_GUARD(&vk->image_lock);
    return vk->device && vulkan_image_find(vk, texture);
}

static gint vulkan_image_older(gconstpointer a, gconstpointer b)
{
    const VulkanCachedImage *x = *(VulkanCachedImage *const *)a;
    const VulkanCachedImage *y = *(VulkanCachedImage *const *)b;

    return x->used < y->used ? -1 : x->used > y->used;
}

/* Between renders, nothing is in flight: drop the least recently sampled images. */
static void vulkan_image_evict(Psp2SgxVulkan *vk)
{
    g_autoptr(GPtrArray) entries = NULL;
    GHashTableIter iter;
    gpointer value;

    if (vk->image_bytes <= VULKAN_IMAGE_CACHE_BYTES) {
        return;
    }
    entries = g_ptr_array_sized_new(g_hash_table_size(vk->images));
    g_hash_table_iter_init(&iter, vk->images);
    while (g_hash_table_iter_next(&iter, NULL, &value)) {
        g_ptr_array_add(entries, value);
    }
    g_ptr_array_sort(entries, vulkan_image_older);
    for (guint n = 0; n < entries->len && vk->image_bytes > VULKAN_IMAGE_CACHE_BYTES / 4 * 3;
         n++) {
        VulkanCachedImage *entry = g_ptr_array_index(entries, n);

        vk->image_bytes -= entry->size;
        vulkan_image_release(vk, entry->image, entry->memory, entry->view);
        g_hash_table_remove(vk->images, &entry->key);
    }
}

bool psp2_sgx_vulkan_begin(Psp2SgxVulkan *vk, const uint8_t *pixels, unsigned width,
                           unsigned height, Psp2SgxTargetFormat format, float depth,
                           unsigned samples, const SgxRegionMask *mask, Error **errp)
{
    vk->open = false;
    if (!width || !height || width > 2048 || height > 2048 ||
        format >= ARRAY_SIZE(vulkan_target_formats) || (samples != 1 && samples != 4)) {
        error_setg(errp, "invalid render target");
        return false;
    }
    if (mask && (!mask->active || !mask->tile || mask->tile > 32 ||
                 !mask->width || !mask->height || mask->width > 64 || mask->height > 64)) {
        error_setg(errp, "invalid region mask");
        return false;
    }
    /* A Vulkan depth clear value lies in [0, 1]. */
    if (!(depth >= 0 && depth <= 1)) {
        error_setg(errp, "depth clear value %g outside [0, 1]", depth);
        return false;
    }
    if (!vk->device && !vulkan_init(vk, errp)) {
        vulkan_release(vk);
        return false;
    }
    vulkan_image_evict(vk);
    vk->render_serial++;
    g_byte_array_set_size(vk->target, 0);
    g_byte_array_append(vk->target, pixels, width * height * vulkan_target_bytes[format]);
    g_byte_array_set_size(vk->geometry, 0);
    g_array_set_size(vk->draws, 0);
    g_array_set_size(vk->textures, 0);
    vk->frame_width = width;
    vk->frame_height = height;
    vk->frame_format = format;
    vk->frame_depth = depth;
    vk->frame_samples = samples;
    vk->mask = (SgxRegionMask){ 0 };
    g_byte_array_set_size(vk->active_tiles, 0);
    if (mask) {
        g_byte_array_append(vk->active_tiles, mask->active, mask->width * mask->height);
        vk->mask = *mask;
        vk->mask.active = vk->active_tiles->data;
    }
    vk->depth_out = NULL;
    vk->depth_in = NULL;
    vk->open = true;
    if (samples == 4) {
        /* A full-screen triangle loads each pixel into all of its samples. */
        static const float triangle[12] = { -1, -1, 0, 1, 3, -1, 0, 1, -1, 3, 0, 1 };
        static const uint32_t index[3] = { 0, 1, 2 };
        const Psp2SgxDraw background = {
            .fragment = &g_array_index(vk->background, uint32_t, 0),
            .fragment_words = vk->background->len,
            .blend.write_mask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT,
            .depth_compare = VK_COMPARE_OP_ALWAYS,
            .stencil = 0x0e000000,
            .viewport = { 0, 0, width, height, 0, 1 },
            .scissor = { 0, 0, width, height },
            .vertices = 3,
            .positions = triangle,
            .indices = 3,
            .index = index,
            .textures = 1,
            .texture[0] = {
                .width = width, .height = height, .levels = 1, .format = format,
                .mag_nearest = true, .min_nearest = true,
                .addr_u = SGX_TEXTURE_ADDR_CLAMP, .addr_v = SGX_TEXTURE_ADDR_CLAMP,
                .texels = pixels,
            },
        };

        if (!psp2_sgx_vulkan_draw(vk, &background, errp)) {
            vk->open = false;
            return false;
        }
    }
    return true;
}

static VkDeviceSize vulkan_geometry(Psp2SgxVulkan *vk, const void *data, size_t size)
{
    VkDeviceSize offset = vk->geometry->len;

    /* Four-byte alignment keeps every index buffer offset valid. */
    g_byte_array_append(vk->geometry, data, size);
    g_byte_array_set_size(vk->geometry, ROUND_UP(vk->geometry->len, 4));
    return offset;
}

bool psp2_sgx_vulkan_draw(Psp2SgxVulkan *vk, const Psp2SgxDraw *draw, Error **errp)
{
    VulkanDraw queued = {
        .blend = draw->blend,
        .depth_compare = draw->depth_compare,
        .depth_write = draw->depth_write,
        .stencil = draw->stencil,
        .reads_dest = draw->reads_dest,
        .textures = draw->textures,
        .sets = draw->varyings ? draw->varying_sets : 0,
        .viewport = { draw->viewport[0], draw->viewport[1], draw->viewport[2],
                      draw->viewport[3], draw->viewport[4], draw->viewport[5] },
        .scissor = { { draw->scissor[0], draw->scissor[1] },
                     { draw->scissor[2], draw->scissor[3] } },
        .stencil_ref = draw->stencil_ref,
        .stencil_compare_mask = draw->stencil >> 8,
        .stencil_write_mask = draw->stencil,
        .indices = draw->indices,
    };

    assert(vk->open);
    if (!draw->vertices || draw->vertices > 65535 || !draw->indices ||
        draw->indices > 196605 || draw->indices % 3) {
        error_setg(errp, "unsupported draw bounds");
        return false;
    }
    for (unsigned i = 0; i < draw->indices; i++) {
        if (draw->index[i] >= draw->vertices) {
            error_setg(errp, "index outside vertex buffer");
            return false;
        }
    }
    for (unsigned i = 0; i < draw->vertices * 4; i++) {
        if (!isfinite(draw->positions[i])) {
            error_setg(errp, "nonfinite vertex");
            return false;
        }
    }
    if (draw->varyings && (!draw->varying_sets || draw->varying_sets > SGX_VERTEX_SETS)) {
        error_setg(errp, "%u texture coordinate sets", draw->varying_sets);
        return false;
    }
    for (unsigned i = 0; draw->varyings && i < draw->vertices * draw->varying_sets * 4; i++) {
        if (!isfinite(draw->varyings[i])) {
            uint32_t bits;

            memcpy(&bits, &draw->varyings[i], sizeof(bits));
            error_setg(errp, "nonfinite texture coordinate at vertex %u set %u "
                       "lane %u (0x%08x)", i / (draw->varying_sets * 4),
                       i / 4 % draw->varying_sets, i % 4, bits);
            return false;
        }
    }
    for (unsigned i = 0; i < 6; i++) {
        if (!isfinite(draw->viewport[i])) {
            error_setg(errp, "nonfinite viewport");
            return false;
        }
    }
    /* A negative height flips y (Vulkan 1.1, VK_KHR_maintenance1). */
    if (draw->viewport[2] <= 0 || draw->viewport[3] == 0 || draw->viewport[4] < 0 ||
        draw->viewport[5] > 1 || draw->viewport[4] > draw->viewport[5] ||
        (uint64_t)draw->scissor[0] + draw->scissor[2] > vk->frame_width ||
        (uint64_t)draw->scissor[1] + draw->scissor[3] > vk->frame_height) {
        error_setg(errp, "unsupported draw bounds");
        return false;
    }
    if (draw->textures > SGX_FRAGMENT_TEXTURES) {
        error_setg(errp, "more than %u textures", SGX_FRAGMENT_TEXTURES);
        return false;
    }
    if (draw->blend.write_mask > 15) {
        error_setg(errp, "invalid color write mask %u", draw->blend.write_mask);
        return false;
    }
    if (draw->depth_compare > VK_COMPARE_OP_ALWAYS) {
        error_setg(errp, "invalid depth comparison %u", draw->depth_compare);
        return false;
    }
    for (unsigned t = 0; t < draw->textures; t++) {
        const Psp2SgxTexture *texture = &draw->texture[t];

        if ((!texture->texels && !vulkan_image_find(vk, texture)) || !texture->width || !texture->height ||
            texture->width > 4096 || texture->height > 4096 ||
            !texture->levels || texture->levels > PSP2_SGX_TEXTURE_LEVELS ||
            !(MAX(texture->width, texture->height) >> (texture->levels - 1)) ||
            (texture->cube && texture->width != texture->height) ||
            texture->format >= ARRAY_SIZE(vulkan_target_formats)) {
            error_setg(errp, "invalid texture dimensions");
            return false;
        }
    }
    g_byte_array_set_size(vk->geometry, ROUND_UP(vk->geometry->len, vk->uniform_alignment));
    queued.secondary = vulkan_geometry(vk, draw->secondary, sizeof(draw->secondary));
    queued.positions = vulkan_geometry(vk, draw->positions, draw->vertices * 16);
    if (draw->varyings) {
        queued.varyings = vulkan_geometry(vk, draw->varyings, draw->vertices * queued.sets * 16);
    }
    queued.index = vulkan_geometry(vk, draw->index, draw->indices * 4);
    for (unsigned t = 0; t < draw->textures; t++) {
        const Psp2SgxTexture *texture = &draw->texture[t];
        const unsigned bytes = vulkan_target_bytes[texture->format];
        size_t size = 0;

        for (unsigned n = 0; n < texture->levels; n++) {
            size += (size_t)MAX(texture->width >> n, 1u) * MAX(texture->height >> n, 1u) * bytes;
        }
        size *= texture->cube ? 6 : 1;
        VulkanFrameTexture frame = {
            .size = size, .hash = texture->hash ? texture->hash :
                                      vulkan_texel_hash(texture->texels, size),
            .width = texture->width, .height = texture->height,
            .levels = texture->levels, .format = texture->format,
            .cube = texture->cube, .keep = texture->hash != 0,
        };
        guint earlier = vk->textures->len;

        for (guint n = 0; n < vk->textures->len && earlier == vk->textures->len; n++) {
            const VulkanFrameTexture *e = &g_array_index(vk->textures, VulkanFrameTexture, n);

            if (e->hash == frame.hash && e->size == size && e->width == frame.width &&
                e->height == frame.height && e->levels == frame.levels &&
                e->format == frame.format && e->cube == frame.cube && e->keep == frame.keep &&
                /*
                 * A hash from the texture's state and source bytes (sgx_texture_load)
                 * already identifies its texels; comparing them again cost a full
                 * read of every repeated texture in every draw.
                 */
                (texture->hash ||
                 !memcmp(vk->geometry->data + e->offset, texture->texels, size))) {
                earlier = n;
            }
        }
        if (earlier == vk->textures->len) {
            frame.cached = vulkan_image_find(vk, texture);
            if (frame.cached) {
                frame.cached->used = vk->render_serial;
            } else {
                /* An image copy's buffer offset is a multiple of the texel size. */
                g_byte_array_set_size(vk->geometry, ROUND_UP(vk->geometry->len, bytes));
                frame.offset = vulkan_geometry(vk, texture->texels, size);
            }
            g_array_append_val(vk->textures, frame);
        }
        queued.texture[t] = (VulkanTexture){
            .frame_texture = earlier,
            .width = texture->width,
            .height = texture->height,
            .levels = texture->levels,
            .format = texture->format,
            .mag_nearest = texture->mag_nearest,
            .min_nearest = texture->min_nearest,
            .addr_u = texture->addr_u,
            .addr_v = texture->addr_v,
            .mip_linear = texture->mip_linear,
            .dadjust = texture->dadjust,
            .cube = texture->cube,
        };
    }
    if (vk->geometry->len > VULKAN_GEOMETRY_MAX) {
        error_setg(errp, "geometry exceeds the frame budget");
        return false;
    }
    queued.fragment = g_bytes_new(draw->fragment, draw->fragment_words * sizeof(uint32_t));
    g_array_append_val(vk->draws, queued);
    return true;
}

/* The vertex stage's descriptor set, pipeline layout, command buffer and fence. */
static bool vulkan_compute_objects(Psp2SgxVulkan *vk, Error **errp)
{
    VkDescriptorSetLayoutBinding bindings[VULKAN_COMPUTE_BUFFERS] = { 0 };
    VkDescriptorSetLayoutCreateInfo set_info = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .bindingCount = VULKAN_COMPUTE_BUFFERS,
        .pBindings = bindings,
    };
    VkPipelineLayoutCreateInfo layout_info = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .setLayoutCount = 1,
    };
    VkCommandBufferAllocateInfo command_info = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
        .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
        .commandBufferCount = 1,
    };
    VkFenceCreateInfo fence_info = { .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    const float priority = 1.0f;
    VkDeviceQueueCreateInfo queue_info = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
        .queueFamilyIndex = vk->family,
        .queueCount = 1,
        .pQueuePriorities = &priority,
    };
    VkDeviceCreateInfo device_info = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
        .queueCreateInfoCount = 1,
        .pQueueCreateInfos = &queue_info,
    };
    VkCommandPoolCreateInfo pool_info = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
        .queueFamilyIndex = vk->family,
    };

    if (vk->compute_layout) {
        return true;
    }
    if (!vk->compute_device) {
        if (!vulkan_ok(vkCreateDevice(vk->physical, &device_info, NULL, &vk->compute_device),
                       "vkCreateDevice", errp)) {
            return false;
        }
        vkGetDeviceQueue(vk->compute_device, vk->family, 0, &vk->compute_queue);
    }
    if (!vk->compute_command_pool &&
        !vulkan_ok(vkCreateCommandPool(vk->compute_device, &pool_info, NULL,
                                       &vk->compute_command_pool),
                   "vkCreateCommandPool", errp)) {
        return false;
    }
    for (unsigned n = 0; n < VULKAN_COMPUTE_BUFFERS; n++) {
        bindings[n] = (VkDescriptorSetLayoutBinding){
            .binding = n,
            .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
            .descriptorCount = 1,
            .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT,
        };
    }
    if (!vulkan_ok(vkCreateDescriptorSetLayout(vk->compute_device, &set_info, NULL,
                                               &vk->compute_set_layout),
                   "vkCreateDescriptorSetLayout", errp)) {
        return false;
    }
    layout_info.pSetLayouts = &vk->compute_set_layout;
    command_info.commandPool = vk->compute_command_pool;
    if (!vulkan_ok(vkCreatePipelineLayout(vk->compute_device, &layout_info, NULL, &vk->compute_layout),
                   "vkCreatePipelineLayout", errp) ||
        !vulkan_ok(vkAllocateCommandBuffers(vk->compute_device, &command_info, &vk->compute_command),
                   "vkAllocateCommandBuffers", errp) ||
        !vulkan_ok(vkCreateFence(vk->compute_device, &fence_info, NULL, &vk->compute_fence),
                   "vkCreateFence", errp)) {
        return false;
    }
    return true;
}

/* One descriptor set for each job of the batch, kept for the batches after it. */
static bool vulkan_compute_sets(Psp2SgxVulkan *vk, unsigned jobs, Error **errp)
{
    VkDescriptorPoolSize pool_size = {
        VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, jobs * VULKAN_COMPUTE_BUFFERS,
    };
    VkDescriptorPoolCreateInfo pool_info = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = jobs,
        .poolSizeCount = 1,
        .pPoolSizes = &pool_size,
    };
    VkDescriptorSetAllocateInfo allocate = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorSetCount = jobs,
    };
    g_autofree VkDescriptorSetLayout *layouts = NULL;

    if (jobs <= vk->compute_set_capacity) {
        return true;
    }
    vkDestroyDescriptorPool(vk->compute_device, vk->compute_pool, NULL);
    vk->compute_pool = VK_NULL_HANDLE;
    vk->compute_set_capacity = 0;
    if (!vulkan_ok(vkCreateDescriptorPool(vk->compute_device, &pool_info, NULL, &vk->compute_pool),
                   "vkCreateDescriptorPool", errp)) {
        return false;
    }
    layouts = g_new(VkDescriptorSetLayout, jobs);
    for (unsigned n = 0; n < jobs; n++) {
        layouts[n] = vk->compute_set_layout;
    }
    allocate.descriptorPool = vk->compute_pool;
    allocate.pSetLayouts = layouts;
    vk->compute_sets = g_renew(VkDescriptorSet, vk->compute_sets, jobs);
    if (!vulkan_ok(vkAllocateDescriptorSets(vk->compute_device, &allocate, vk->compute_sets),
                   "vkAllocateDescriptorSets", errp)) {
        return false;
    }
    vk->compute_set_capacity = jobs;
    return true;
}

/* A host-visible storage buffer of at least size bytes, kept across dispatches. */
static bool vulkan_compute_buffer(Psp2SgxVulkan *vk, unsigned n, VkDeviceSize size,
                                  Error **errp)
{
    VkBufferCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
        .size = ROUND_UP(MAX(size, 4), 1024 * 1024),
        .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
    };
    VkMemoryRequirements requirements;
    void *pointer;

    if (size <= vk->compute_size[n]) {
        return true;
    }
    if (vk->compute_mapped[n]) {
        vkUnmapMemory(vk->compute_device, vk->compute_memory[n]);
    }
    vkDestroyBuffer(vk->compute_device, vk->compute_buffer[n], NULL);
    vkFreeMemory(vk->compute_device, vk->compute_memory[n], NULL);
    vk->compute_mapped[n] = NULL;
    vk->compute_buffer[n] = VK_NULL_HANDLE;
    vk->compute_memory[n] = VK_NULL_HANDLE;
    vk->compute_size[n] = 0;
    if (!vulkan_ok(vkCreateBuffer(vk->compute_device, &info, NULL, &vk->compute_buffer[n]),
                   "vkCreateBuffer", errp)) {
        return false;
    }
    vkGetBufferMemoryRequirements(vk->compute_device, vk->compute_buffer[n], &requirements);
    if (!vulkan_allocate_on(vk, vk->compute_device, &requirements,
                            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, &vk->compute_memory[n],
                            errp) ||
        !vulkan_ok(vkBindBufferMemory(vk->compute_device, vk->compute_buffer[n],
                                      vk->compute_memory[n], 0), "vkBindBufferMemory", errp) ||
        !vulkan_ok(vkMapMemory(vk->compute_device, vk->compute_memory[n], 0, VK_WHOLE_SIZE, 0,
                               &pointer), "vkMapMemory", errp)) {
        return false;
    }
    vk->compute_mapped[n] = pointer;
    vk->compute_size[n] = info.size;
    return true;
}

/* The pipeline of one compiled vertex program, kept for as long as the device. */
static bool vulkan_compute_pipeline(Psp2SgxVulkan *vk, const uint32_t *spirv, size_t words,
                                    VkPipeline *pipeline, Error **errp)
{
    g_autoptr(GBytes) key = g_bytes_new(spirv, words * sizeof(*spirv));
    VkComputePipelineCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
        .stage = {
            .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
            .stage = VK_SHADER_STAGE_COMPUTE_BIT,
            .pName = "main",
        },
        .layout = vk->compute_layout,
    };
    VulkanCompute *entry;

    if (!vk->compute_pipelines) {
        vk->compute_pipelines = g_hash_table_new_full(vulkan_bytes_hash, g_bytes_equal,
                                                      (GDestroyNotify)g_bytes_unref, g_free);
    }
    entry = g_hash_table_lookup(vk->compute_pipelines, key);
    if (entry) {
        *pipeline = entry->pipeline;
        return true;
    }
    entry = g_new0(VulkanCompute, 1);
    if (!vulkan_module_on(vk->compute_device, spirv, words, &entry->module, errp)) {
        g_free(entry);
        return false;
    }
    info.stage.module = entry->module;
    if (!vulkan_ok(vkCreateComputePipelines(vk->compute_device, VK_NULL_HANDLE, 1, &info, NULL,
                                            &entry->pipeline),
                   "vkCreateComputePipelines", errp)) {
        vkDestroyShaderModule(vk->compute_device, entry->module, NULL);
        g_free(entry);
        return false;
    }
    g_hash_table_insert(vk->compute_pipelines, g_bytes_ref(key), entry);
    *pipeline = entry->pipeline;
    return true;
}

/* The bytes one job occupies in each of the batch's buffers. */
static void vulkan_job_bytes(const Psp2SgxVertexJob *job, VkDeviceSize *bytes)
{
    bytes[0] = (VkDeviceSize)job->count * SGX_USSE_REGISTERS * sizeof(uint32_t);
    bytes[1] = SGX_USSE_REGISTERS * sizeof(uint32_t);
    bytes[2] = (VkDeviceSize)job->count * sizeof(SgxVertexOutput);
    bytes[3] = sizeof(job->parameters);
    for (unsigned t = 0; t < SGX_VERTEX_TEXTURES; t++) {
        /* A texture the program never reads still needs a bound range. */
        bytes[4 + t] = job->textures[t].texels ?
                       sgx_texture_decoded_bytes(&job->textures[t].layout) : 4;
    }
}

bool psp2_sgx_vulkan_vertex_submit(Psp2SgxVulkan *vk, const Psp2SgxVertexJob *jobs,
                                   unsigned count, Error **errp)
{
    g_autofree VkDeviceSize *offset = NULL;
    g_autofree VkDeviceSize *bytes = NULL;
    g_autofree VkDescriptorBufferInfo *buffers = NULL;
    g_autofree VkWriteDescriptorSet *writes = NULL;
    g_autofree VkPipeline *pipelines = NULL;
    VkDeviceSize size[VULKAN_COMPUTE_BUFFERS] = { 0 };
    VkCommandBufferBeginInfo begin = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
    };
    VkSubmitInfo submit = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
    };

    if (!count) {
        return true;
    }
    QEMU_LOCK_GUARD(&vk->compute_lock);
    assert(!vk->compute_pending);
    if (!vk->device && !vulkan_init(vk, errp)) {
        return false;
    }
    if (!vulkan_compute_objects(vk, errp) || !vulkan_compute_sets(vk, count, errp)) {
        return false;
    }
    offset = g_new0(VkDeviceSize, (size_t)count * VULKAN_COMPUTE_BUFFERS);
    bytes = g_new0(VkDeviceSize, (size_t)count * VULKAN_COMPUTE_BUFFERS);
    pipelines = g_new0(VkPipeline, count);
    /* Each job takes its own aligned run of every buffer. */
    for (unsigned j = 0; j < count; j++) {
        const size_t base = (size_t)j * VULKAN_COMPUTE_BUFFERS;

        if (!vulkan_compute_pipeline(vk, jobs[j].spirv, jobs[j].words, &pipelines[j], errp)) {
            return false;
        }
        vulkan_job_bytes(&jobs[j], bytes + base);
        for (unsigned n = 0; n < VULKAN_COMPUTE_BUFFERS; n++) {
            offset[base + n] = size[n];
            size[n] += ROUND_UP(bytes[base + n], vk->storage_alignment);
        }
    }
    for (unsigned n = 0; n < VULKAN_COMPUTE_BUFFERS; n++) {
        if (!vulkan_compute_buffer(vk, n, size[n], errp)) {
            return false;
        }
    }
    buffers = g_new0(VkDescriptorBufferInfo, (size_t)count * VULKAN_COMPUTE_BUFFERS);
    writes = g_new0(VkWriteDescriptorSet, (size_t)count * VULKAN_COMPUTE_BUFFERS);
    for (unsigned j = 0; j < count; j++) {
        const Psp2SgxVertexJob *job = &jobs[j];
        const size_t base = (size_t)j * VULKAN_COMPUTE_BUFFERS;

        if (job->primary_words == SGX_USSE_REGISTERS) {
            memcpy(vk->compute_mapped[0] + offset[base], job->primary, bytes[base]);
        } else {
            uint8_t *dst = vk->compute_mapped[0] + offset[base] + job->primary_first * 4;
            const size_t span = job->primary_words * 4;

            for (unsigned v = 0; v < job->count; v++) {
                memcpy(dst + (size_t)v * SGX_USSE_REGISTERS * 4,
                       job->primary + (size_t)v * job->primary_words, span);
            }
        }
        memcpy(vk->compute_mapped[1] + offset[base + 1], job->secondary, bytes[base + 1]);
        memcpy(vk->compute_mapped[3] + offset[base + 3], &job->parameters, bytes[base + 3]);
        for (unsigned t = 0; t < SGX_VERTEX_TEXTURES; t++) {
            if (job->textures[t].texels) {
                memcpy(vk->compute_mapped[4 + t] + offset[base + 4 + t],
                       job->textures[t].texels, bytes[base + 4 + t]);
            }
        }
        for (unsigned n = 0; n < VULKAN_COMPUTE_BUFFERS; n++) {
            buffers[base + n] = (VkDescriptorBufferInfo){
                vk->compute_buffer[n], offset[base + n], bytes[base + n],
            };
            writes[base + n] = (VkWriteDescriptorSet){
                .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
                .dstSet = vk->compute_sets[j],
                .dstBinding = n,
                .descriptorCount = 1,
                .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                .pBufferInfo = &buffers[base + n],
            };
        }
    }
    vkUpdateDescriptorSets(vk->compute_device, count * VULKAN_COMPUTE_BUFFERS, writes, 0, NULL);
    if (!vulkan_ok(vkBeginCommandBuffer(vk->compute_command, &begin), "vkBeginCommandBuffer",
                   errp)) {
        return false;
    }
    for (unsigned j = 0; j < count; j++) {
        vkCmdBindPipeline(vk->compute_command, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines[j]);
        vkCmdBindDescriptorSets(vk->compute_command, VK_PIPELINE_BIND_POINT_COMPUTE,
                                vk->compute_layout, 0, 1, &vk->compute_sets[j], 0, NULL);
        vkCmdDispatch(vk->compute_command,
                      (jobs[j].count + SGX_VERTEX_LOCAL_SIZE - 1) / SGX_VERTEX_LOCAL_SIZE,
                      1, 1);
    }
    submit.pCommandBuffers = &vk->compute_command;
    if (!vulkan_ok(vkEndCommandBuffer(vk->compute_command), "vkEndCommandBuffer", errp) ||
        !vulkan_ok(vkResetFences(vk->compute_device, 1, &vk->compute_fence), "vkResetFences", errp) ||
        !vulkan_ok(vkQueueSubmit(vk->compute_queue, 1, &submit, vk->compute_fence), "vkQueueSubmit",
                   errp)) {
        return false;
    }
    /* Where each job's positions land, for the finish. */
    g_free(vk->compute_outputs);
    vk->compute_outputs = g_new(VulkanComputeOutput, count);
    for (unsigned j = 0; j < count; j++) {
        const size_t base = (size_t)j * VULKAN_COMPUTE_BUFFERS;

        vk->compute_outputs[j] = (VulkanComputeOutput){
            jobs[j].out, offset[base + 2], bytes[base + 2],
        };
    }
    vk->compute_output_count = count;
    vk->compute_pending = true;
    return true;
}

bool psp2_sgx_vulkan_vertex_ready(Psp2SgxVulkan *vk)
{
    QEMU_LOCK_GUARD(&vk->compute_lock);
    return !vk->compute_pending ||
           vkGetFenceStatus(vk->compute_device, vk->compute_fence) != VK_NOT_READY;
}

bool psp2_sgx_vulkan_vertex_finish(Psp2SgxVulkan *vk, Error **errp)
{
    QEMU_LOCK_GUARD(&vk->compute_lock);
    if (!vk->compute_pending) {
        /* The render thread released the device after a failure. */
        error_setg(errp, "the vertex batch was lost with the Vulkan device");
        return false;
    }
    vk->compute_pending = false;
    if (!vulkan_wait(vk->compute_device, vk->compute_fence, "vertex batch", errp)) {
        return false;
    }
    for (unsigned j = 0; j < vk->compute_output_count; j++) {
        const VulkanComputeOutput *o = &vk->compute_outputs[j];

        memcpy(o->out, vk->compute_mapped[2] + o->offset, o->bytes);
    }
    return true;
}

bool psp2_sgx_vulkan_vertex_batch(Psp2SgxVulkan *vk, const Psp2SgxVertexJob *jobs,
                                  unsigned count, Error **errp)
{
    return !count || (psp2_sgx_vulkan_vertex_submit(vk, jobs, count, errp) &&
                      psp2_sgx_vulkan_vertex_finish(vk, errp));
}

static bool vulkan_pixel_active(Psp2SgxVulkan *vk, size_t pixel)
{
    unsigned column, row;

    if (!vk->mask.active) {
        return true;
    }
    column = pixel % vk->frame_width / vk->mask.tile;
    row = pixel / vk->frame_width / vk->mask.tile;
    return column < vk->mask.width && row < vk->mask.height &&
           vk->mask.active[row * vk->mask.width + column];
}

static bool vulkan_render(Psp2SgxVulkan *vk, uint8_t *pixels, Error **errp)
{
    const uint32_t width = vk->frame_width, height = vk->frame_height;
    uint32_t rectangle[4];
    const bool rectangular = vk->mask.active &&
                              sgx_region_rectangle(&vk->mask, rectangle);
    const VkDeviceSize size = (VkDeviceSize)width * height *
                              vulkan_target_bytes[vk->frame_format];
    /* The geometry follows the target and its readback, at a uniform buffer offset. */
    const VkDeviceSize base = ROUND_UP(size * 2, vk->uniform_alignment);
    /* A depth store reads the depth, then the stencil, back after the geometry. */
    const VkDeviceSize depth_base = ROUND_UP(base + vk->geometry->len, 16);
    const VkDeviceSize pixels_count = (VkDeviceSize)width * height;
    const bool store_depth = vk->depth_out && vk->frame_samples == 1;
    const bool load_depth = vk->depth_in && vk->frame_samples == 1;
    /* A depth load's float depth and stencil bytes follow the store's. */
    const VkDeviceSize load_base = depth_base + pixels_count * 5;
    const guint count = vk->draws->len;
    g_autofree VkDescriptorSet *sets = g_new0(VkDescriptorSet, count);
    g_autofree VkDescriptorSetLayout *set_layouts = g_new0(VkDescriptorSetLayout, count);
    VkDescriptorPool descriptor_pool = VK_NULL_HANDLE;
    VkDescriptorPoolSize pool_sizes[3] = {
        { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, count },
        { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 0 },
        { VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT, 1 },
    };
    VkDescriptorSet dest_set = VK_NULL_HANDLE;
    bool reads_dest = false;
    VkDescriptorPoolCreateInfo pool_info = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = count + 1,
        .poolSizeCount = 1,
        .pPoolSizes = pool_sizes,
    };
    VkDescriptorSetAllocateInfo allocate = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorSetCount = count,
        .pSetLayouts = set_layouts,
    };
    VkCommandBufferBeginInfo begin = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
    };
    VkImageMemoryBarrier barrier = {
        .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 },
    };
    VkBufferImageCopy copy = {
        .imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
        .imageExtent = { width, height, 1 },
    };
    /* The loaded colour attachment ignores its clear value. */
    VkClearValue clears[2] = { { .color = { .float32 = { 0 } } },
                               { .depthStencil = { vk->frame_depth, 0 } } };
    VkRenderPassBeginInfo pass = {
        .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
        .renderArea.extent = { width, height },
        .clearValueCount = ARRAY_SIZE(clears),
        .pClearValues = clears,
    };
    VkSubmitInfo submit = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
    };
    bool ok = false;

    if (!vulkan_staging(vk, store_depth || load_depth ? load_base + pixels_count * 5 :
                                                        base + vk->geometry->len, errp) ||
        !vulkan_target(vk, width, height, vk->frame_format, vk->frame_samples, errp)) {
        goto out;
    }
    memcpy(vk->mapped, vk->target->data, size);
    memcpy(vk->mapped + base, vk->geometry->data, vk->geometry->len);
    for (guint i = 0; i < count; i++) {
        VulkanDraw *draw = &g_array_index(vk->draws, VulkanDraw, i);

        draw->pipeline = vulkan_pipeline(vk, draw, errp);
        if (!draw->pipeline) {
            goto out;
        }
        set_layouts[i] = vk->set_layout[draw->textures];
        pool_sizes[1].descriptorCount += draw->textures;
        reads_dest |= draw->reads_dest;
    }
    if (reads_dest && (vk->frame_samples != 1 || !vk->order_access)) {
        error_setg(errp, "a program reading its %s target is not modelled",
                   vk->frame_samples != 1 ? "multisampled" : "unordered");
        goto out;
    }
    /* The sampler count may be zero: pool sizes must not be, so keep it last but one. */
    if (!pool_sizes[1].descriptorCount) {
        pool_sizes[1] = pool_sizes[2];
        pool_info.poolSizeCount = 2;
    } else {
        pool_info.poolSizeCount = 3;
    }
    if (!vulkan_ok(vkCreateDescriptorPool(vk->device, &pool_info, NULL, &descriptor_pool),
                   "vkCreateDescriptorPool", errp)) {
        goto out;
    }
    allocate.descriptorPool = descriptor_pool;
    if (!vulkan_ok(vkAllocateDescriptorSets(vk->device, &allocate, sets),
                   "vkAllocateDescriptorSets", errp)) {
        goto out;
    }
    if (reads_dest) {
        const VkDescriptorSetAllocateInfo dest_allocate = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
            .descriptorPool = descriptor_pool,
            .descriptorSetCount = 1,
            .pSetLayouts = &vk->dest_set_layout,
        };
        const VkDescriptorImageInfo target = {
            VK_NULL_HANDLE, vk->view, VK_IMAGE_LAYOUT_GENERAL,
        };
        VkWriteDescriptorSet write = {
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
            .descriptorCount = 1,
            .descriptorType = VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT,
            .pImageInfo = &target,
        };

        if (!vulkan_ok(vkAllocateDescriptorSets(vk->device, &dest_allocate, &dest_set),
                       "vkAllocateDescriptorSets", errp)) {
            goto out;
        }
        write.dstSet = dest_set;
        vkUpdateDescriptorSets(vk->device, 1, &write, 0, NULL);
    }
    for (guint n = 0; n < vk->textures->len; n++) {
        VulkanFrameTexture *frame = &g_array_index(vk->textures, VulkanFrameTexture, n);

        if (!frame->cached &&
            !vulkan_image(vk, frame->width, frame->height, frame->levels, frame->cube,
                          VK_SAMPLE_COUNT_1_BIT, vulkan_target_formats[frame->format],
                          VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                          &frame->image, &frame->memory, &frame->view, errp)) {
            goto out;
        }
    }
    /* Set i belongs to draw i: its SA words, then its textures. */
    for (guint i = 0; i < count; i++) {
        const VulkanDraw *draw = &g_array_index(vk->draws, VulkanDraw, i);
        const VkDescriptorBufferInfo buffer_info = {
            vk->staging, base + draw->secondary, VULKAN_SECONDARY_BYTES,
        };
        VkWriteDescriptorSet write = {
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
            .dstSet = sets[i],
            .descriptorCount = 1,
            .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,
            .pBufferInfo = &buffer_info,
        };

        vkUpdateDescriptorSets(vk->device, 1, &write, 0, NULL);
        for (unsigned t = 0; t < draw->textures; t++) {
            const VulkanTexture *texture = &draw->texture[t];
            const VulkanFrameTexture *frame = &g_array_index(vk->textures, VulkanFrameTexture,
                                                             texture->frame_texture);
            VkDescriptorImageInfo image_info;
            VkSampler sampler;

            sampler = vulkan_sampler(vk, texture, errp);
            if (!sampler) {
                goto out;
            }
            image_info = (VkDescriptorImageInfo){
                sampler, frame->cached ? frame->cached->view : frame->view,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
            };
            write = (VkWriteDescriptorSet){
                .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
                .dstSet = sets[i],
                .dstBinding = 1 + t,
                .descriptorCount = 1,
                .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                .pImageInfo = &image_info,
            };
            vkUpdateDescriptorSets(vk->device, 1, &write, 0, NULL);
        }
    }
    if (!vulkan_ok(vkResetCommandBuffer(vk->command, 0), "vkResetCommandBuffer", errp) ||
        !vulkan_ok(vkBeginCommandBuffer(vk->command, &begin), "vkBeginCommandBuffer", errp)) {
        goto out;
    }
    for (guint i = 0; i < vk->textures->len; i++) {
        const VulkanFrameTexture *texture = &g_array_index(vk->textures, VulkanFrameTexture, i);

        if (!texture->cached) {
            VkBufferImageCopy upload[6 * PSP2_SGX_TEXTURE_LEVELS];
            VkDeviceSize offset = base + texture->offset;
            const unsigned faces = texture->cube ? 6 : 1;

            /* Each level's texels follow the previous level's, each face's the last face's. */
            for (uint32_t face = 0; face < faces; face++) {
                for (uint32_t n = 0; n < texture->levels; n++) {
                    const uint32_t level_width = MAX(texture->width >> n, 1u);
                    const uint32_t level_height = MAX(texture->height >> n, 1u);

                    upload[face * texture->levels + n] = (VkBufferImageCopy){
                        .bufferOffset = offset,
                        .imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, n, face, 1 },
                        .imageExtent = { level_width, level_height, 1 },
                    };
                    offset += (VkDeviceSize)level_width * level_height *
                              vulkan_target_bytes[texture->format];
                }
            }
            barrier.image = texture->image;
            barrier.subresourceRange.levelCount = texture->levels;
            barrier.subresourceRange.layerCount = faces;
            barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            barrier.srcAccessMask = 0;
            barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            vkCmdPipelineBarrier(vk->command, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1,
                                 &barrier);
            vkCmdCopyBufferToImage(vk->command, vk->staging, barrier.image,
                                   VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, faces * texture->levels,
                                   upload);
            barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
            vkCmdPipelineBarrier(vk->command, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, NULL, 0, NULL, 1,
                                 &barrier);
        }
    }
    /* The target is uploaded each frame, so its previous layout never matters. */
    barrier.image = vk->image;
    barrier.subresourceRange.levelCount = 1;
    barrier.subresourceRange.layerCount = 1;
    barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    barrier.srcAccessMask = 0;
    barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    vkCmdPipelineBarrier(vk->command, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &barrier);
    vkCmdCopyBufferToImage(vk->command, vk->staging, vk->image,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
    if (load_depth) {
        float *depth = (float *)(vk->mapped + load_base);
        uint8_t *stencil = vk->mapped + load_base + pixels_count * 4;
        VkBufferImageCopy aspects[2] = {
            {
                .bufferOffset = load_base,
                .imageSubresource = { VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1 },
                .imageExtent = { width, height, 1 },
            }, {
                .bufferOffset = load_base + pixels_count * 4,
                .imageSubresource = { VK_IMAGE_ASPECT_STENCIL_BIT, 0, 0, 1 },
                .imageExtent = { width, height, 1 },
            },
        };

        for (VkDeviceSize n = 0; n < pixels_count; n++) {
            depth[n] = (vk->depth_in[n] & 0xffffff) / 16777215.0f;
            stencil[n] = vk->depth_in[n] >> 24;
        }
        barrier.image = vk->depth_image;
        barrier.subresourceRange = (VkImageSubresourceRange){
            VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, 0, 1, 0, 1,
        };
        barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.srcAccessMask = 0;
        barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        vkCmdPipelineBarrier(vk->command, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &barrier);
        vkCmdCopyBufferToImage(vk->command, vk->staging, vk->depth_image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 2, aspects);
    }
    pass.renderPass = vk->frame_samples == 4 ? vk->multisample_pass[vk->frame_format] :
                      load_depth ? vk->depth_load_pass[vk->frame_format] :
                                   vk->render_pass[vk->frame_format];
    pass.framebuffer = vk->framebuffer;
    vkCmdBeginRenderPass(vk->command, &pass, VK_SUBPASS_CONTENTS_INLINE);
    for (guint i = 0; i < count; i++) {
        const VulkanDraw *draw = &g_array_index(vk->draws, VulkanDraw, i);
        VkDeviceSize positions = base + draw->positions, varyings = base + draw->varyings;

        vkCmdBindPipeline(vk->command, VK_PIPELINE_BIND_POINT_GRAPHICS, draw->pipeline);
        vkCmdSetViewport(vk->command, 0, 1, &draw->viewport);
        vkCmdSetStencilCompareMask(vk->command, VK_STENCIL_FACE_FRONT_AND_BACK,
                                   draw->stencil_compare_mask);
        vkCmdSetStencilWriteMask(vk->command, VK_STENCIL_FACE_FRONT_AND_BACK,
                                 draw->stencil_write_mask);
        vkCmdSetStencilReference(vk->command, VK_STENCIL_FACE_FRONT_AND_BACK, draw->stencil_ref);
        vkCmdBindVertexBuffers(vk->command, 0, 1, &vk->staging, &positions);
        if (draw->sets) {
            vkCmdBindVertexBuffers(vk->command, 1, 1, &vk->staging, &varyings);
        }
        if (draw->reads_dest) {
            const VkDescriptorSet both[2] = { sets[i], dest_set };

            vkCmdBindDescriptorSets(vk->command, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                    vk->dest_layout[draw->textures], 0, 2, both, 0, NULL);
        } else {
            vkCmdBindDescriptorSets(vk->command, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                    vk->layout[draw->textures], 0, 1, &sets[i], 0, NULL);
        }
        vkCmdBindIndexBuffer(vk->command, vk->staging, base + draw->index,
                             VK_INDEX_TYPE_UINT32);
        if (vk->mask.active) {
            const uint32_t scissor[4] = {
                draw->scissor.offset.x, draw->scissor.offset.y,
                draw->scissor.extent.width, draw->scissor.extent.height,
            };

            unsigned tile = 0;
            uint32_t clipped[4];

            if (rectangular) {
                if (sgx_region_clip_rectangle(rectangle, scissor, clipped)) {
                    const VkRect2D region = {
                        { clipped[0], clipped[1] },
                        { clipped[2], clipped[3] },
                    };

                    vkCmdSetScissor(vk->command, 0, 1, &region);
                    vkCmdDrawIndexed(vk->command, draw->indices, 1, 0, 0, 0);
                }
                continue;
            }
            while (sgx_region_next_span(&vk->mask, &tile, scissor, clipped)) {
                const VkRect2D region = {
                    { clipped[0], clipped[1] }, { clipped[2], clipped[3] },
                };

                vkCmdSetScissor(vk->command, 0, 1, &region);
                vkCmdDrawIndexed(vk->command, draw->indices, 1, 0, 0, 0);
            }
        } else {
            vkCmdSetScissor(vk->command, 0, 1, &draw->scissor);
            vkCmdDrawIndexed(vk->command, draw->indices, 1, 0, 0, 0);
        }
    }
    vkCmdEndRenderPass(vk->command);
    copy.bufferOffset = size;
    vkCmdCopyImageToBuffer(vk->command, vk->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                           vk->staging, 1, &copy);
    if (store_depth) {
        VkBufferImageCopy aspects[2] = {
            {
                .bufferOffset = depth_base,
                .imageSubresource = { VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1 },
                .imageExtent = { width, height, 1 },
            }, {
                .bufferOffset = depth_base + pixels_count * 4,
                .imageSubresource = { VK_IMAGE_ASPECT_STENCIL_BIT, 0, 0, 1 },
                .imageExtent = { width, height, 1 },
            },
        };

        barrier.image = vk->depth_image;
        barrier.subresourceRange = (VkImageSubresourceRange){
            VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, 0, 1, 0, 1,
        };
        barrier.oldLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
        barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        barrier.srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        vkCmdPipelineBarrier(vk->command, VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, NULL, 0, NULL, 1, &barrier);
        vkCmdCopyImageToBuffer(vk->command, vk->depth_image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                               vk->staging, 2, aspects);
    }
    submit.pCommandBuffers = &vk->command;

    if (!vulkan_ok(vkEndCommandBuffer(vk->command), "vkEndCommandBuffer", errp) ||
        !vulkan_ok(vkResetFences(vk->device, 1, &vk->fence), "vkResetFences", errp) ||
        !vulkan_ok(vkQueueSubmit(vk->queue, 1, &submit, vk->fence), "vkQueueSubmit", errp) ||
        !vulkan_wait(vk->device, vk->fence, "render", errp)) {
        goto out;
    }
    if (vk->mask.active) {
        const uint32_t scissor[4] = { 0, 0, width, height };
        const unsigned bytes = vulkan_target_bytes[vk->frame_format];

        memcpy(pixels, vk->target->data, size);
        unsigned tile = 0;
        uint32_t clipped[4];

        while (sgx_region_next_span(&vk->mask, &tile, scissor, clipped)) {
            for (unsigned row = clipped[1];
                 row < clipped[1] + clipped[3]; row++) {
                size_t offset = ((size_t)row * width + clipped[0]) * bytes;

                memcpy(pixels + offset, vk->mapped + size + offset,
                       clipped[2] * bytes);
            }
        }
    } else {
        memcpy(pixels, vk->mapped + size, size);
    }
    if (store_depth) {
        const float *depth = (const float *)(vk->mapped + depth_base);
        const uint8_t *stencil = vk->mapped + depth_base + pixels_count * 4;

        /* I24ZI8S: 24-bit unsigned normalised depth under the stencil byte. */
        for (VkDeviceSize n = 0; n < pixels_count; n++) {
            const float z = MIN(MAX(depth[n], 0.0f), 1.0f);

            if (vulkan_pixel_active(vk, n)) {
                vk->depth_out[n] = (uint32_t)lrintf(z * 16777215.0f) |
                                   (uint32_t)stencil[n] << 24;
            }
        }
    }
    ok = true;

out:
    if (!ok && vk->device) {
        vkDeviceWaitIdle(vk->device);
    }
    qemu_mutex_lock(&vk->image_lock);
    for (guint n = 0; n < vk->textures->len; n++) {
        VulkanFrameTexture *frame = &g_array_index(vk->textures, VulkanFrameTexture, n);
        VulkanCachedImage *entry;

        if (frame->cached) {
            continue;
        }
        if (!ok || !frame->keep || g_hash_table_contains(vk->images, &(VulkanImageKey){
                frame->hash, frame->width, frame->height, frame->levels, frame->format,
                frame->cube })) {
            vulkan_image_release(vk, frame->image, frame->memory, frame->view);
            continue;
        }
        /* Uploaded and left shader-readable: later renders bind it as it is. */
        entry = g_new(VulkanCachedImage, 1);
        *entry = (VulkanCachedImage){
            .key = { frame->hash, frame->width, frame->height, frame->levels, frame->format,
                     frame->cube },
            .image = frame->image, .memory = frame->memory, .view = frame->view,
            .size = frame->size, .used = vk->render_serial,
        };
        g_hash_table_replace(vk->images, &entry->key, entry);
        vk->image_bytes += entry->size;
    }
    qemu_mutex_unlock(&vk->image_lock);
    vkDestroyDescriptorPool(vk->device, descriptor_pool, NULL);
    return ok;
}

void psp2_sgx_vulkan_depth_load(Psp2SgxVulkan *vk, const uint32_t *zs)
{
    assert(vk->open);
    vk->depth_in = zs;
}

void psp2_sgx_vulkan_depth_readback(Psp2SgxVulkan *vk, uint32_t *zs)
{
    assert(vk->open);
    vk->depth_out = zs;
}

bool psp2_sgx_vulkan_end(Psp2SgxVulkan *vk, uint8_t *pixels, Error **errp)
{
    bool ok;

    assert(vk->open);
    vk->open = false;
    if (!vk->draws->len) {
        memcpy(pixels, vk->target->data, vk->target->len);
        if (vk->depth_out) {
            /* Nothing drew: every pixel keeps the loaded, or clear, depth and stencil. */
            const uint32_t z = lrintf(MIN(MAX(vk->frame_depth, 0.0f), 1.0f) * 16777215.0f);

            for (size_t n = 0; n < (size_t)vk->frame_width * vk->frame_height; n++) {
                if (vulkan_pixel_active(vk, n)) {
                    vk->depth_out[n] = vk->depth_in && vk->frame_samples == 1 ? vk->depth_in[n] : z;
                }
            }
        }
        vk->depth_out = NULL;
        vk->depth_in = NULL;
        return true;
    }
    ok = vulkan_render(vk, pixels, errp);
    vk->depth_out = NULL;
    vk->depth_in = NULL;
    if (!ok) {
        /* A failed call can leave the command buffer pending or the device lost. */
        vulkan_release(vk);
        return false;
    }
    return true;
}
