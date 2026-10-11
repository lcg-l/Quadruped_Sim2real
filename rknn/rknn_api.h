/****************************************************************************
*
*    Copyright (c) 2017 - 2022 by Rockchip Corp.  All rights reserved.
*
*    The material in this file is confidential and contains trade secrets
*    of Rockchip Corporation. This is proprietary information owned by
*    Rockchip Corporation. No part of this work may be disclosed,
*    reproduced, copied, transmitted, or used in any way for any purpose,
*    without the express written permission of Rockchip Corporation.
*
*****************************************************************************/


#ifndef _RKNN_API_H
#define _RKNN_API_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* rknn_init 扩展标志定义。 */
/* 设置高优先级上下文。 */
#define RKNN_FLAG_PRIOR_HIGH                    0x00000000

/* 设置中优先级上下文。 */
#define RKNN_FLAG_PRIOR_MEDIUM                  0x00000001

/* 设置低优先级上下文。 */
#define RKNN_FLAG_PRIOR_LOW                     0x00000002

/* 异步模式。启用后，rknn_outputs_get 直接返回上一帧结果，减少阻塞并提高单线程帧率，但得到的不是当前帧结果。多线程模式无需启用。 */
#define RKNN_FLAG_ASYNC_MASK                    0x00000004

/* 性能采集模式。启用后可通过 rknn_query(ctx, RKNN_QUERY_PERF_DETAIL, ...) 获取详细性能报告，但会降低帧率。 */
#define RKNN_FLAG_COLLECT_PERF_MASK             0x00000008

/* 所有内存均由外部申请，包括权重、内部缓冲区、输入和输出。 */
#define RKNN_FLAG_MEM_ALLOC_OUTSIDE             0x00000010

/* 相同网络结构之间共享权重。 */
#define RKNN_FLAG_SHARE_WEIGHT_MEM              0x00000020

/* 从外部传入同步栅栏文件描述符。 */
#define RKNN_FLAG_FENCE_IN_OUTSIDE              0x00000040

/* 获取内部同步栅栏文件描述符。 */
#define RKNN_FLAG_FENCE_OUT_OUTSIDE             0x00000080

/* 仅初始化查询功能：只能通过 rknn_query 获取 total_weight_size 和 total_internal_size。 */
#define RKNN_FLAG_COLLECT_MODEL_INFO_ONLY       0x00000100

/* 内部缓冲区内存由外部申请。 */
#define RKNN_FLAG_INTERNAL_ALLOC_OUTSIDE        0x00000200

/* 当 NPU 不支持某算子时，优先选择 GPU 执行后端。 */
#define RKNN_FLAG_EXECUTE_FALLBACK_PRIOR_DEVICE_GPU 0x00000400

/* 允许分配 SRAM 类型缓冲区。 */
#define RKNN_FLAG_ENABLE_SRAM                   0x00000800

/* 不同上下文共享 SRAM 类型缓冲区。 */
#define RKNN_FLAG_SHARE_SRAM                    0x00001000

/* 默认调度优先级为 nice -19；此标志可禁用默认优先级设置。 */
#define RKNN_FLAG_DISABLE_PROC_HIGH_PRIORITY    0x00002000

/* 不刷新输入缓冲区缓存；用户必须在调用 rknn_run 前确保输入张量缓存已刷新。通过 rknn_inputs_set() 设置输入数据时，不得使用此标志。 */
#define RKNN_FLAG_DISABLE_FLUSH_INPUT_MEM_CACHE    0x00004000

/* 不使输出缓冲区缓存失效。直接访问 output_mem->virt_addr 会造成缓存一致性问题；需要访问时，必须先调用 rknn_mem_sync(ctx, mem, RKNN_MEMORY_SYNC_FROM_DEVICE) 同步缓存。通常仅在输出由 GPU 或 RGA 访问、而不由 CPU 访问时使用，以减少缓存同步耗时。通过 rknn_outputs_get() 获取输出时，不得使用此标志。 */
#define RKNN_FLAG_DISABLE_FLUSH_OUTPUT_MEM_CACHE   0x00008000

/* 模型数据缓冲区由 NPU 分配且可被 NPU 直接访问时使用此标志。 */
#define RKNN_FLAG_MODEL_BUFFER_ZERO_COPY           0x00010000

/* 无可用上下文时，供 rknn_create_mem2() 使用的内存分配标志。 */
#define RKNN_MEM_FLAG_ALLOC_NO_CONTEXT             0x00020000


/* RKNN 接口返回的错误码。 */
#define RKNN_SUCC                               0       /* 执行成功。 */
#define RKNN_ERR_FAIL                           -1      /* 执行失败。 */
#define RKNN_ERR_TIMEOUT                        -2      /* 执行超时。 */
#define RKNN_ERR_DEVICE_UNAVAILABLE             -3      /* 设备不可用。 */
#define RKNN_ERR_MALLOC_FAIL                    -4      /* 内存分配失败。 */
#define RKNN_ERR_PARAM_INVALID                  -5      /* 参数无效。 */
#define RKNN_ERR_MODEL_INVALID                  -6      /* 模型无效。 */
#define RKNN_ERR_CTX_INVALID                    -7      /* 上下文无效。 */
#define RKNN_ERR_INPUT_INVALID                  -8      /* 输入无效。 */
#define RKNN_ERR_OUTPUT_INVALID                 -9      /* 输出无效。 */
#define RKNN_ERR_DEVICE_UNMATCH                 -10     /* 设备不匹配，请更新 RKNN SDK 及 NPU 驱动或固件。 */
#define RKNN_ERR_INCOMPATILE_PRE_COMPILE_MODEL  -11     /* 模型使用预编译模式，但与当前驱动不兼容。 */
#define RKNN_ERR_INCOMPATILE_OPTIMIZATION_LEVEL_VERSION  -12     /* 模型指定的优化级别与当前驱动不兼容。 */
#define RKNN_ERR_TARGET_PLATFORM_UNMATCH        -13     /* 模型指定的目标平台与当前平台不兼容。 */

/* 张量相关定义。 */
#define RKNN_MAX_DIMS                           16      /* 张量的最大维度数。 */
#define RKNN_MAX_NUM_CHANNEL                    15      /* 输入张量的最大通道数。 */
#define RKNN_MAX_NAME_LEN                       256     /* 张量名称的最大长度。 */
#define RKNN_MAX_DYNAMIC_SHAPE_NUM              512     /* 每个输入支持的最大动态形状数量。 */

#ifdef __arm__
typedef uint32_t rknn_context;
#else
typedef uint64_t rknn_context;
#endif


/* rknn_query 使用的查询命令。 */
typedef enum _rknn_query_cmd {
    RKNN_QUERY_IN_OUT_NUM = 0,                              /* 查询输入和输出张量数量。 */
    RKNN_QUERY_INPUT_ATTR = 1,                              /* 查询输入张量属性。 */
    RKNN_QUERY_OUTPUT_ATTR = 2,                             /* 查询输出张量属性。 */
    RKNN_QUERY_PERF_DETAIL = 3,                             /* 查询详细性能；调用 rknn_init 时需设置 RKNN_FLAG_COLLECT_PERF_MASK，且必须在 rknn_outputs_get 之后查询。 */
    RKNN_QUERY_PERF_RUN = 4,                                /* 查询运行耗时；必须在 rknn_outputs_get 之后查询。 */
    RKNN_QUERY_SDK_VERSION = 5,                             /* 查询 SDK 和驱动版本。 */

    RKNN_QUERY_MEM_SIZE = 6,                                /* 查询权重和内部缓冲区的内存大小。 */
    RKNN_QUERY_CUSTOM_STRING = 7,                           /* 查询自定义字符串。 */

    RKNN_QUERY_NATIVE_INPUT_ATTR = 8,                       /* 查询原生输入张量属性。 */
    RKNN_QUERY_NATIVE_OUTPUT_ATTR = 9,                      /* 查询原生输出张量属性。 */

    RKNN_QUERY_NATIVE_NC1HWC2_INPUT_ATTR = 8,               /* 查询原生输入张量属性。 */
    RKNN_QUERY_NATIVE_NC1HWC2_OUTPUT_ATTR = 9,              /* 查询原生输出张量属性。 */

    RKNN_QUERY_NATIVE_NHWC_INPUT_ATTR = 10,                 /* 查询原生输入张量属性。 */
    RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR = 11,                /* 查询原生输出张量属性。 */

    RKNN_QUERY_DEVICE_MEM_INFO = 12,                        /* 查询 RKNN 内存信息。 */

    RKNN_QUERY_INPUT_DYNAMIC_RANGE = 13,                    /* 查询输入张量的动态形状范围。 */
    RKNN_QUERY_CURRENT_INPUT_ATTR = 14,                     /* 查询输入张量当前形状，仅适用于动态形状模型。 */
    RKNN_QUERY_CURRENT_OUTPUT_ATTR = 15,                    /* 查询输出张量当前形状，仅适用于动态形状模型。 */

    RKNN_QUERY_CURRENT_NATIVE_INPUT_ATTR = 16,              /* 查询输入张量当前原生形状，仅适用于动态形状模型。 */
    RKNN_QUERY_CURRENT_NATIVE_OUTPUT_ATTR = 17,             /* 查询输出张量当前原生形状，仅适用于动态形状模型。 */


    RKNN_QUERY_CMD_MAX
} rknn_query_cmd;

/* 张量数据类型。 */
typedef enum _rknn_tensor_type {
    RKNN_TENSOR_FLOAT32 = 0,                            /* 数据类型为 float32。 */
    RKNN_TENSOR_FLOAT16,                                /* 数据类型为 float16。 */
    RKNN_TENSOR_INT8,                                   /* 数据类型为 int8。 */
    RKNN_TENSOR_UINT8,                                  /* 数据类型为 uint8。 */
    RKNN_TENSOR_INT16,                                  /* 数据类型为 int16。 */
    RKNN_TENSOR_UINT16,                                 /* 数据类型为 uint16。 */
    RKNN_TENSOR_INT32,                                  /* 数据类型为 int32。 */
    RKNN_TENSOR_UINT32,                                 /* 数据类型为 uint32。 */
    RKNN_TENSOR_INT64,                                  /* 数据类型为 int64。 */
    RKNN_TENSOR_BOOL,
    RKNN_TENSOR_INT4,
    RKNN_TENSOR_BFLOAT16,

    RKNN_TENSOR_TYPE_MAX
} rknn_tensor_type;

inline static const char* get_type_string(rknn_tensor_type type)
{
    switch(type) {
    case RKNN_TENSOR_FLOAT32: return "FP32";
    case RKNN_TENSOR_FLOAT16: return "FP16";
    case RKNN_TENSOR_INT8: return "INT8";
    case RKNN_TENSOR_UINT8: return "UINT8";
    case RKNN_TENSOR_INT16: return "INT16";
    case RKNN_TENSOR_UINT16: return "UINT16";
    case RKNN_TENSOR_INT32: return "INT32";
    case RKNN_TENSOR_UINT32: return "UINT32";
    case RKNN_TENSOR_INT64: return "INT64";
    case RKNN_TENSOR_BOOL: return "BOOL";
    case RKNN_TENSOR_INT4: return "INT4";
    case RKNN_TENSOR_BFLOAT16: return "BF16";
    default: return "UNKNOW";
    }
}

/* 量化类型。 */
typedef enum _rknn_tensor_qnt_type {
    RKNN_TENSOR_QNT_NONE = 0,                           /* 不量化。 */
    RKNN_TENSOR_QNT_DFP,                                /* 动态定点量化。 */
    RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC,                  /* 非对称仿射量化。 */

    RKNN_TENSOR_QNT_MAX
} rknn_tensor_qnt_type;

inline static const char* get_qnt_type_string(rknn_tensor_qnt_type type)
{
    switch(type) {
    case RKNN_TENSOR_QNT_NONE: return "NONE";
    case RKNN_TENSOR_QNT_DFP: return "DFP";
    case RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC: return "AFFINE";
    default: return "UNKNOW";
    }
}

/* 张量数据格式。 */
typedef enum _rknn_tensor_format {
    RKNN_TENSOR_NCHW = 0,                               /* 数据格式为 NCHW。 */
    RKNN_TENSOR_NHWC,                                   /* 数据格式为 NHWC。 */
    RKNN_TENSOR_NC1HWC2,                                /* 数据格式为 NC1HWC2。 */
    RKNN_TENSOR_UNDEFINED,

    RKNN_TENSOR_FORMAT_MAX
} rknn_tensor_format;

/* 目标 NPU 核心的运行模式。 */
typedef enum _rknn_core_mask {
    RKNN_NPU_CORE_AUTO = 0,                                       /* 默认模式，随机选择 NPU 核心运行。 */
    RKNN_NPU_CORE_0 = 1,                                          /* 在 NPU 核心 0 上运行。 */
    RKNN_NPU_CORE_1 = 2,                                          /* 在 NPU 核心 1 上运行。 */
    RKNN_NPU_CORE_2 = 4,                                          /* 在 NPU 核心 2 上运行。 */
    RKNN_NPU_CORE_0_1 = RKNN_NPU_CORE_0 | RKNN_NPU_CORE_1,        /* 联合使用 NPU 核心 0 和 1。 */
    RKNN_NPU_CORE_0_1_2 = RKNN_NPU_CORE_0_1 | RKNN_NPU_CORE_2,    /* 联合使用 NPU 核心 0、1 和 2。 */
    RKNN_NPU_CORE_ALL = 0xffff,                                   /* 根据平台自动选择 NPU 核心。 */

    RKNN_NPU_CORE_UNDEFINED,
} rknn_core_mask;

inline static const char* get_format_string(rknn_tensor_format fmt)
{
    switch(fmt) {
    case RKNN_TENSOR_NCHW: return "NCHW";
    case RKNN_TENSOR_NHWC: return "NHWC";
    case RKNN_TENSOR_NC1HWC2: return "NC1HWC2";
    case RKNN_TENSOR_UNDEFINED: return "UNDEFINED";
    default: return "UNKNOW";
    }
}

/* RKNN_QUERY_IN_OUT_NUM 的查询结果。 */
typedef struct _rknn_input_output_num {
    uint32_t n_input;                                   /* 输入数量。 */
    uint32_t n_output;                                  /* 输出数量。 */
} rknn_input_output_num;

/* RKNN_QUERY_INPUT_ATTR / RKNN_QUERY_OUTPUT_ATTR 的查询结果。 */
typedef struct _rknn_tensor_attr {
    uint32_t index;                                     /* 输入参数：输入或输出张量索引，调用 rknn_query 前必须设置。 */

    uint32_t n_dims;                                    /* 维度数。 */
    uint32_t dims[RKNN_MAX_DIMS];                       /* 维度数组。 */
    char name[RKNN_MAX_NAME_LEN];                       /* 张量名称。 */

    uint32_t n_elems;                                   /* 元素数量。 */
    uint32_t size;                                      /* 张量大小，单位为字节。 */

    rknn_tensor_format fmt;                             /* 张量数据格式。 */
    rknn_tensor_type type;                              /* 张量数据类型。 */
    rknn_tensor_qnt_type qnt_type;                      /* 张量量化类型。 */
    int8_t fl;                                          /* RKNN_TENSOR_QNT_DFP 的小数位长度。 */
    int32_t zp;                                         /* RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC 的零点。 */
    float scale;                                        /* RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC 的缩放系数。 */

    uint32_t w_stride;                                  /* 输入张量宽度方向的步长。只读，0 表示等于宽度。 */
    uint32_t size_with_stride;                          /* 包含步长填充的张量大小，单位为字节。 */

    uint8_t pass_through;                               /* rknn_set_io_mem 接口的直通模式。为 TRUE 时，buf 数据不经转换直接传给模型输入节点，无需设置后续变量；为 FALSE 时，按照后续 type 和 fmt 将数据转换为模型所需输入，因此必须设置这些变量。 */
    uint32_t h_stride;                                  /* 输入高度方向的步长。只写；设为 0 时，h_stride 等于 height。 */
} rknn_tensor_attr;

typedef struct _rknn_input_range {
    uint32_t index;                                                 /* 输入参数：输入或输出张量索引，调用 rknn_query 前必须设置。 */
    uint32_t shape_number;                                          /* 形状数量。 */
    rknn_tensor_format fmt;                                         /* 张量数据格式。 */
    char name[RKNN_MAX_NAME_LEN];                                   /* 张量名称。 */
    uint32_t dyn_range[RKNN_MAX_DYNAMIC_SHAPE_NUM][RKNN_MAX_DIMS];  /* 动态输入维度范围。 */
    uint32_t n_dims;                                                /* 维度数。 */

} rknn_input_range;

/* RKNN_QUERY_PERF_DETAIL 的查询结果。 */
typedef struct _rknn_perf_detail {
    char* perf_data;                                    /* 详细性能字符串指针，用户无需释放。 */
    uint64_t data_len;                                  /* 字符串长度。 */
} rknn_perf_detail;

/* RKNN_QUERY_PERF_RUN 的查询结果。 */
typedef struct _rknn_perf_run {
    int64_t run_duration;                               /* 实际推理耗时，单位为微秒。 */
} rknn_perf_run;

/* RKNN_QUERY_SDK_VERSION 的查询结果。 */
typedef struct _rknn_sdk_version {
    char api_version[256];                              /* RKNN 接口版本。 */
    char drv_version[256];                              /* RKNN 驱动版本。 */
} rknn_sdk_version;

/* RKNN_QUERY_MEM_SIZE 的查询结果。 */
typedef struct _rknn_mem_size {
    uint32_t total_weight_size;                         /* 权重内存大小。 */
    uint32_t total_internal_size;                       /* 内部缓冲区内存大小，不含输入和输出。 */
    uint64_t total_dma_allocated_size;                  /* 已分配的 DMA 内存总大小。 */
    uint32_t total_sram_size;                           /* 系统为 RKNN 预留的 SRAM 总大小。 */
    uint32_t free_sram_size;                            /* 系统为 RKNN 预留的空闲 SRAM 大小。 */
    uint32_t reserved[10];                              /* 保留字段。 */
} rknn_mem_size;

/* RKNN_QUERY_CUSTOM_STRING 的查询结果。 */
typedef struct _rknn_custom_string {
    char string[1024];                                  /* 自定义字符串，最长 1024 字节。 */
} rknn_custom_string;

/* rknn_tensor_mem 的标志位。 */
typedef enum _rknn_tensor_mem_flags {
    RKNN_TENSOR_MEMORY_FLAGS_ALLOC_INSIDE = 1,           /* 指示 rknn_destroy_mem() 是否需要释放 mem 指针本身。设置 RKNN_TENSOR_MEMORY_FLAGS_ALLOC_INSIDE 时，会调用 free(mem)。 */
    RKNN_TENSOR_MEMORY_FLAGS_FROM_FD      = 2,           /* 指示 rknn_create_mem_from_fd() 分配的 mem 指针是否需要释放。设置 RKNN_TENSOR_MEMORY_FLAGS_FROM_FD 时，rknn_destroy_mem() 会调用 free(mem)。 */
    RKNN_TENSOR_MEMORY_FLAGS_FROM_PHYS    = 3,           /* 指示 rknn_create_mem_from_phys() 分配的 mem 指针是否需要释放。设置 RKNN_TENSOR_MEMORY_FLAGS_FROM_PHYS 时，rknn_destroy_mem() 会调用 free(mem)。 */
    RKNN_TENSOR_MEMORY_FLAGS_UNKNOWN
} rknn_tensor_mem_flags;

/* RKNN 内存分配模式。 */
typedef enum _rknn_mem_alloc_flags {
    RKNN_FLAG_MEMORY_FLAGS_DEFAULT = 0 << 0, /* 与 RKNN_FLAG_MEMORY_CACHEABLE 相同。 */
    RKNN_FLAG_MEMORY_CACHEABLE  = 1 << 0, /* 创建可缓存内存。 */
    RKNN_FLAG_MEMORY_NON_CACHEABLE = 1 << 1, /* 创建不可缓存内存。 */
    RKNN_FLAG_MEMORY_TRY_ALLOC_SRAM = 1 << 2, /* 优先从 SRAM 分配；SRAM 不足时，剩余部分从 DRAM 分配。 */
} rknn_mem_alloc_flags;

/* 可缓存 RKNN 内存的同步模式。 */
typedef enum _rknn_mem_sync_mode {
    RKNN_MEMORY_SYNC_TO_DEVICE = 0x1, /* CPU 访问数据后，保证设备访问一致性。 */
    RKNN_MEMORY_SYNC_FROM_DEVICE = 0x2, /* 设备访问数据后，保证 CPU 访问一致性。 */
    RKNN_MEMORY_SYNC_BIDIRECTIONAL = RKNN_MEMORY_SYNC_TO_DEVICE | RKNN_MEMORY_SYNC_FROM_DEVICE, /* 保证设备与 CPU 双向访问数据的一致性。 */
} rknn_mem_sync_mode;

/* 张量内存信息。 */
typedef struct _rknn_tensor_memory {
    void*            virt_addr;                         /* 张量缓冲区虚拟地址。 */
    uint64_t         phys_addr;                         /* 张量缓冲区物理地址。 */
    int32_t          fd;                                /* 张量缓冲区文件描述符。 */
    int32_t          offset;                            /* 内存偏移量。 */
    uint32_t         size;                              /* 张量缓冲区大小。 */
    uint32_t         flags;                             /* 张量缓冲区标志，保留字段。 */
    void *           priv_data;                         /* 张量缓冲区私有数据。 */
} rknn_tensor_mem;

/* rknn_input_set 的输入信息。 */
typedef struct _rknn_input {
    uint32_t index;                                     /* 输入索引。 */
    void* buf;                                          /* 对应索引的输入缓冲区。 */
    uint32_t size;                                      /* 输入缓冲区大小。 */
    uint8_t pass_through;                               /* 直通模式。为 TRUE 时，buf 数据不经转换直接传给模型输入节点，无需设置后续变量；为 FALSE 时，按照后续 type 和 fmt 转换为模型所需输入，因此必须设置这些变量。 */
    rknn_tensor_type type;                              /* 输入缓冲区的数据类型。 */
    rknn_tensor_format fmt;                             /* 输入缓冲区的数据格式。NPU 内部输入默认为 NCHW；传入 NCHW 数据可避免驱动进行格式转换。 */
} rknn_input;

/* rknn_outputs_get 的输出信息。 */
typedef struct _rknn_output {
    uint8_t want_float;                                 /* 是否将输出数据转换为浮点数。 */
    uint8_t is_prealloc;                                /* buf 是否预先分配。为 TRUE 时必须设置后续变量；为 FALSE 时无需设置。 */
    uint32_t index;                                     /* 输出索引。 */
    void* buf;                                          /* 对应索引的输出缓冲区。is_prealloc 为 FALSE 时，调用 rknn_outputs_release 会释放该指针，之后不得再使用。 */
    uint32_t size;                                      /* 输出缓冲区大小。 */
} rknn_output;

/* rknn_init 的扩展信息。 */
typedef struct _rknn_init_extend {
    rknn_context ctx;                                    /* RKNN 上下文。 */
    int32_t      real_model_offset;                      /* 模型文件的实际偏移量，仅在使用文件路径和零拷贝模型初始化上下文时有效。 */
    uint32_t     real_model_size;                        /* 模型文件的实际大小，仅在使用文件路径和零拷贝模型初始化上下文时有效。 */
    int32_t      model_buffer_fd;                        /* 模型缓冲区文件描述符。 */
    uint32_t     model_buffer_flags;                     /* model_buffer 的标志位。 */
    uint8_t      reserved[112];                          /* 保留字段。 */
} rknn_init_extend;

/* rknn_run 的扩展信息。 */
typedef struct _rknn_run_extend {
    uint64_t frame_id;                                  /* 输出参数：本次运行的帧编号。 */
    int32_t non_block;                                  /* 运行阻塞标志：0 为阻塞，1 为非阻塞。 */
    int32_t timeout_ms;                                 /* 阻塞模式的超时时间，单位为毫秒。 */
    int32_t fence_fd;                                   /* 其他单元传入的同步栅栏文件描述符。 */
} rknn_run_extend;

/* rknn_outputs_get 的扩展信息。 */
typedef struct _rknn_output_extend {
    uint64_t frame_id;                                  /* 输出参数：输出对应的帧编号，与 rknn_run_extend.frame_id 对应。 */
} rknn_output_extend;


/* rknn_init：初始化上下文并加载 RKNN 模型。
 * 输入：context 为上下文句柄指针；size > 0 时 model 为模型数据指针，size = 0 时为模型文件路径；size 为模型大小；flag 为 RKNN_FLAG_XXX_XXX 扩展标志；extend 为初始化扩展信息。
 * 返回：int 类型错误码。 */
int rknn_init(rknn_context* context, void* model, uint32_t size, uint32_t flag, rknn_init_extend* extend);

/* rknn_dup_context：初始化上下文并加载 RKNN 模型。
 * 输入：context_in 为输入上下文句柄指针，context_out 为输出上下文句柄指针。
 * 返回：int 类型错误码。 */
int rknn_dup_context(rknn_context* context_in, rknn_context* context_out);

/* rknn_destroy：卸载模型并销毁上下文。输入 context 为上下文句柄；返回 int 类型错误码。 */
int rknn_destroy(rknn_context context);


/* rknn_query：查询模型或其他信息，参见 rknn_query_cmd。输入 context 为上下文句柄，cmd 为查询命令，info 为结果缓冲区指针，size 为信息大小；返回 int 类型错误码。 */
int rknn_query(rknn_context context, rknn_query_cmd cmd, void* info, uint32_t size);


/* rknn_inputs_set：按模型输入索引设置输入信息，参见 rknn_input。输入 context 为上下文句柄，n_inputs 为输入数量，inputs[] 为输入信息数组；返回 int 类型错误码。 */
int rknn_inputs_set(rknn_context context, uint32_t n_inputs, rknn_input inputs[]);

/* rknn_set_batch_core_num：设置批处理核心数。输入 context 为上下文句柄，core_num 为核心数量；返回 int 类型错误码。 */
int rknn_set_batch_core_num(rknn_context context, int core_num);

/* rknn_set_core_mask：设置模型使用的核心掩码，仅支持多核 NPU 平台。
 * RKNN_NPU_CORE_AUTO 为默认自动模式；RKNN_NPU_CORE_0、1、2 分别选择相应单核；RKNN_NPU_CORE_0_1 联合核心 0/1；RKNN_NPU_CORE_0_1_2 联合核心 0/1/2；RKNN_NPU_CORE_ALL 根据平台自动选择多核。
 * 输入 context 为上下文句柄，core_mask 为核心掩码；返回 int 类型错误码。 */
int rknn_set_core_mask(rknn_context context, rknn_core_mask core_mask);

/* rknn_run：运行模型进行推理。输入 context 为上下文句柄，extend 为运行扩展信息；返回 int 类型错误码。 */
int rknn_run(rknn_context context, rknn_run_extend* extend);


/* rknn_wait：等待模型推理完成。输入 context 为上下文句柄，extend 为运行扩展信息；返回 int 类型错误码。 */
int rknn_wait(rknn_context context, rknn_run_extend* extend);


/* rknn_outputs_get：阻塞等待推理完成，并将结果写入 outputs[]。输入 context 为上下文句柄，n_outputs 为输出数量，outputs[] 为输出数组，rknn_output_extend 指针为输出扩展信息；返回 int 类型错误码。 */
int rknn_outputs_get(rknn_context context, uint32_t n_outputs, rknn_output outputs[], rknn_output_extend* extend);


/* rknn_outputs_release：释放 rknn_outputs_get 获取的输出；当 is_prealloc 为 FALSE 时，同时释放相应 rknn_output[x].buf。输入 context 为上下文句柄，n_ouputs 为输出数量，outputs[] 为输出数组；返回 int 类型错误码。 */
int rknn_outputs_release(rknn_context context, uint32_t n_ouputs, rknn_output outputs[]);


/* 零拷贝接口。 */

/* rknn_create_mem_from_phys：从外部分配的物理地址初始化张量内存。输入 ctx 为上下文句柄，phys_addr 为物理地址，virt_addr 为虚拟地址，size 为缓冲区大小；返回张量内存信息指针。 */
rknn_tensor_mem* rknn_create_mem_from_phys(rknn_context ctx, uint64_t phys_addr, void *virt_addr, uint32_t size);


/* rknn_create_mem_from_fd：从外部分配的文件描述符初始化张量内存。输入 ctx 为上下文句柄，fd 为文件描述符，virt_addr 为虚拟地址，size 为缓冲区大小，offset 为内存偏移量（virt_addr 不含此偏移）；返回张量内存信息指针。 */
rknn_tensor_mem* rknn_create_mem_from_fd(rknn_context ctx, int32_t fd, void *virt_addr, uint32_t size, int32_t offset);


/* rknn_create_mem_from_mb_blk：从外部分配的 mb_blk 创建张量内存。输入 ctx 为上下文句柄，mb_blk 为系统接口分配的内存块，offset 为内存偏移量；返回张量内存信息指针。 */
rknn_tensor_mem* rknn_create_mem_from_mb_blk(rknn_context ctx, void *mb_blk, int32_t offset);


/* rknn_create_mem：在内部创建张量内存。输入 ctx 为上下文句柄，size 为缓冲区大小；返回张量内存信息指针。 */
rknn_tensor_mem* rknn_create_mem(rknn_context ctx, uint32_t size);

/* rknn_create_mem2：在内部创建张量内存。输入 ctx 为上下文句柄，size 为缓冲区大小，alloc_flags 为内存分配标志；返回张量内存信息指针。 */
rknn_tensor_mem* rknn_create_mem2(rknn_context ctx, uint64_t size, uint64_t alloc_flags);

/* rknn_destroy_mem：销毁张量内存，支持内部或外部分配的内存。输入 ctx 为上下文句柄，mem 为张量内存信息指针；返回 int 类型错误码。 */
int rknn_destroy_mem(rknn_context ctx, rknn_tensor_mem *mem);


/* rknn_set_weight_mem：设置权重内存。输入 ctx 为上下文句柄，mem 为张量内存信息数组；返回 int 类型错误码。 */
int rknn_set_weight_mem(rknn_context ctx, rknn_tensor_mem *mem);


/* rknn_set_internal_mem：设置内部缓冲区内存。输入 ctx 为上下文句柄，mem 为张量内存信息数组；返回 int 类型错误码。 */
int rknn_set_internal_mem(rknn_context ctx, rknn_tensor_mem *mem);


/* rknn_set_io_mem：设置输入和输出张量缓冲区。输入 ctx 为上下文句柄，mem 为张量内存信息数组，attr 为输入或输出缓冲区的张量属性；返回 int 类型错误码。 */
int rknn_set_io_mem(rknn_context ctx, rknn_tensor_mem *mem, rknn_tensor_attr *attr);

/* rknn_set_input_shape（已弃用）：设置输入张量形状，仅适用于动态形状模型。输入 ctx 为上下文句柄，attr 为输入或输出张量属性；返回 int 类型错误码。 */
int rknn_set_input_shape(rknn_context ctx, rknn_tensor_attr* attr);

/* rknn_set_input_shapes：设置全部输入张量形状；调用后计算图按这组形状运行，仅适用于动态形状模型。输入 ctx 为上下文句柄，n_inputs 为输入数量，attr[] 为全部输入张量属性数组；返回 int 类型错误码。 */
int rknn_set_input_shapes(rknn_context ctx, uint32_t n_inputs, rknn_tensor_attr attr[]);

/* rknn_mem_sync：CPU 和设备均访问数据时，同步可缓存 RKNN 内存。输入 context 为上下文句柄，mem 为张量内存信息指针，mode 为缓存同步模式；返回 int 类型错误码。 */
int rknn_mem_sync(rknn_context context, rknn_tensor_mem* mem, rknn_mem_sync_mode mode);

#ifdef __cplusplus
} // C 语言链接声明结束。
#endif

#endif  // _RKNN_API_H 头文件保护结束。
