/*
 * Standalone board-side smoke test for a converted RKNN policy.
 *
 * Loads policy.rknn through the bundled RKNN 1.6.0 runtime (librknnrt.so) and
 * replays the golden input vectors, so the real runtime -- not the Toolkit2
 * simulator -- is what accepts or rejects the converted graph.
 *
 * Usage:
 *   rknn_smoke <model.rknn> <inputs.bin> <outputs.bin>
 *
 * inputs.bin  : N_INPUTS * 282 float32, row-major
 * outputs.bin : N_INPUTS * 12  float32, row-major
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rknn_api.h"

#define N_INPUTS 4
#define INPUT_SIZE 282
#define OUTPUT_SIZE 12

static void* read_file(const char* path, size_t* size) {
    FILE* file = fopen(path, "rb");
    if (file == NULL) {
        fprintf(stderr, "cannot open %s\n", path);
        return NULL;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        return NULL;
    }
    long end = ftell(file);
    if (end <= 0) {
        fclose(file);
        return NULL;
    }
    rewind(file);
    void* data = malloc((size_t)end);
    if (data == NULL || fread(data, 1, (size_t)end, file) != (size_t)end) {
        free(data);
        fclose(file);
        return NULL;
    }
    fclose(file);
    *size = (size_t)end;
    return data;
}

int main(int argc, char** argv) {
    if (argc != 4) {
        fprintf(stderr, "usage: %s <model.rknn> <inputs.bin> <outputs.bin>\n", argv[0]);
        return 2;
    }

    size_t model_size = 0;
    void* model = read_file(argv[1], &model_size);
    if (model == NULL) {
        return 2;
    }
    printf("model: %s (%zu bytes)\n", argv[1], model_size);

    size_t input_bytes = 0;
    float* inputs = (float*)read_file(argv[2], &input_bytes);
    if (inputs == NULL) {
        free(model);
        return 2;
    }
    const size_t expected_input_bytes = sizeof(float) * INPUT_SIZE * N_INPUTS;
    if (input_bytes != expected_input_bytes) {
        fprintf(stderr, "inputs.bin is %zu bytes, expected %zu\n", input_bytes,
                expected_input_bytes);
        free(inputs);
        free(model);
        return 2;
    }

    rknn_context context = 0;
    int result = rknn_init(&context, model, (uint32_t)model_size, 0, NULL);
    if (result < 0) {
        fprintf(stderr, "FAIL rknn_init returned %d\n", result);
        free(inputs);
        free(model);
        return 1;
    }
    printf("rknn_init: ok\n");

    rknn_sdk_version version;
    memset(&version, 0, sizeof(version));
    if (rknn_query(context, RKNN_QUERY_SDK_VERSION, &version, sizeof(version)) == 0) {
        printf("runtime api_version=%s drv_version=%s\n", version.api_version,
               version.drv_version);
    }

    rknn_input_output_num io;
    memset(&io, 0, sizeof(io));
    result = rknn_query(context, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
    if (result < 0) {
        fprintf(stderr, "FAIL rknn_query(IN_OUT_NUM) returned %d\n", result);
        rknn_destroy(context);
        free(inputs);
        free(model);
        return 1;
    }
    printf("io: n_input=%u n_output=%u\n", io.n_input, io.n_output);

    rknn_tensor_attr in_attr;
    memset(&in_attr, 0, sizeof(in_attr));
    in_attr.index = 0;
    if (rknn_query(context, RKNN_QUERY_INPUT_ATTR, &in_attr, sizeof(in_attr)) == 0) {
        printf("input[0]: name=%s n_dims=%u dims=[", in_attr.name, in_attr.n_dims);
        for (uint32_t i = 0; i < in_attr.n_dims; ++i) {
            printf("%s%u", i ? "," : "", in_attr.dims[i]);
        }
        printf("] type=%d fmt=%d\n", in_attr.type, in_attr.fmt);
    }

    rknn_tensor_attr out_attr;
    memset(&out_attr, 0, sizeof(out_attr));
    out_attr.index = 0;
    if (rknn_query(context, RKNN_QUERY_OUTPUT_ATTR, &out_attr, sizeof(out_attr)) == 0) {
        printf("output[0]: name=%s n_dims=%u dims=[", out_attr.name, out_attr.n_dims);
        for (uint32_t i = 0; i < out_attr.n_dims; ++i) {
            printf("%s%u", i ? "," : "", out_attr.dims[i]);
        }
        printf("] type=%d fmt=%d\n", out_attr.type, out_attr.fmt);
    }

    float* outputs = (float*)calloc((size_t)N_INPUTS * OUTPUT_SIZE, sizeof(float));
    if (outputs == NULL) {
        rknn_destroy(context);
        free(inputs);
        free(model);
        return 2;
    }

    for (int case_index = 0; case_index < N_INPUTS; ++case_index) {
        rknn_input rknn_in;
        memset(&rknn_in, 0, sizeof(rknn_in));
        rknn_in.index = 0;
        rknn_in.buf = inputs + (size_t)case_index * INPUT_SIZE;
        rknn_in.size = (uint32_t)(sizeof(float) * INPUT_SIZE);
        rknn_in.type = RKNN_TENSOR_FLOAT32;
        rknn_in.fmt = RKNN_TENSOR_NHWC;
        /* Matches RknnHostIoContract: float32 host buffer, no pass-through. */
        rknn_in.pass_through = 0;

        result = rknn_inputs_set(context, 1, &rknn_in);
        if (result < 0) {
            fprintf(stderr, "FAIL case %d rknn_inputs_set returned %d\n", case_index, result);
            return 1;
        }
        result = rknn_run(context, NULL);
        if (result < 0) {
            fprintf(stderr, "FAIL case %d rknn_run returned %d\n", case_index, result);
            return 1;
        }

        rknn_output rknn_out;
        memset(&rknn_out, 0, sizeof(rknn_out));
        rknn_out.index = 0;
        rknn_out.want_float = 1;
        result = rknn_outputs_get(context, 1, &rknn_out, NULL);
        if (result < 0) {
            fprintf(stderr, "FAIL case %d rknn_outputs_get returned %d\n", case_index, result);
            return 1;
        }
        if (rknn_out.buf == NULL || rknn_out.size < sizeof(float) * OUTPUT_SIZE) {
            fprintf(stderr, "FAIL case %d short output buffer (%u bytes)\n", case_index,
                    rknn_out.size);
            return 1;
        }
        memcpy(outputs + (size_t)case_index * OUTPUT_SIZE, rknn_out.buf,
               sizeof(float) * OUTPUT_SIZE);

        printf("case %d: [", case_index);
        for (int j = 0; j < OUTPUT_SIZE; ++j) {
            printf("%s%+.8f", j ? ", " : "",
                   outputs[(size_t)case_index * OUTPUT_SIZE + j]);
        }
        printf("]\n");

        if (rknn_outputs_release(context, 1, &rknn_out) < 0) {
            fprintf(stderr, "FAIL case %d rknn_outputs_release failed\n", case_index);
            return 1;
        }
    }

    FILE* out_file = fopen(argv[3], "wb");
    if (out_file == NULL ||
        fwrite(outputs, sizeof(float), (size_t)N_INPUTS * OUTPUT_SIZE, out_file) !=
            (size_t)N_INPUTS * OUTPUT_SIZE) {
        fprintf(stderr, "FAIL cannot write %s\n", argv[3]);
        if (out_file != NULL) {
            fclose(out_file);
        }
        return 1;
    }
    fclose(out_file);

    printf("PASS runtime accepted the model; wrote %s\n", argv[3]);
    rknn_destroy(context);
    free(outputs);
    free(inputs);
    free(model);
    return 0;
}
