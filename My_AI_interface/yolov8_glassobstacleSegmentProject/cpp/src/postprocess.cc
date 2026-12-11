#include "debug.h"
// Copyright (c) 2021 by Rockchip Electronics Co., Ltd. All Rights Reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "yolov8_detect.h"
#include "transform_coordinates.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <vector>
#define LABEL_NALE_TXT_PATH "./model/coco_80_labels_list.txt"

static char *labels[OBJ_CLASS_NUM];

int clamp(float val, int min, int max)
{
    return val > min ? (val < max ? val : max) : min;
}

static char *readLine(FILE *fp, char *buffer, int *len)
{
    int ch;
    int i = 0;
    size_t buff_len = 0;

    buffer = (char *)malloc(buff_len + 1);
    if (!buffer)
        return NULL; // Out of memory

    while ((ch = fgetc(fp)) != '\n' && ch != EOF)
    {
        buff_len++;
        void *tmp = realloc(buffer, buff_len + 1);
        if (tmp == NULL)
        {
            free(buffer);
            return NULL; // Out of memory
        }
        buffer = (char *)tmp;

        buffer[i] = (char)ch;
        i++;
    }
    buffer[i] = '\0';

    *len = buff_len;

    // Detect end
    if (ch == EOF && (i == 0 || ferror(fp)))
    {
        free(buffer);
        return NULL;
    }
    return buffer;
}

static int readLines(const char *fileName, char *lines[], int max_line)
{
    FILE *file = fopen(fileName, "r");
    char *s;
    int i = 0;
    int n = 0;

    if (file == NULL)
    {
        printf("Open %s fail!\n", fileName);
        return -1;
    }

    while ((s = readLine(file, s, &n)) != NULL)
    {
        lines[i++] = s;
        if (i >= max_line)
            break;
    }
    fclose(file);
    return i;
}

static int loadLabelName(const char *locationFilename, char *label[])
{
    printf("load lable %s\n", locationFilename);
    readLines(locationFilename, label, OBJ_CLASS_NUM);
    return 0;
}

static float CalculateOverlap(float xmin0, float ymin0, float xmax0, float ymax0, float xmin1, float ymin1, float xmax1,
                              float ymax1)
{
    float w = fmax(0.f, fmin(xmax0, xmax1) - fmax(xmin0, xmin1) + 1.0);
    float h = fmax(0.f, fmin(ymax0, ymax1) - fmax(ymin0, ymin1) + 1.0);
    float i = w * h;
    float u = (xmax0 - xmin0 + 1.0) * (ymax0 - ymin0 + 1.0) + (xmax1 - xmin1 + 1.0) * (ymax1 - ymin1 + 1.0) - i;
    return u <= 0.f ? 0.f : (i / u);
}

static int nms(int validCount, std::vector<float> &outputLocations, std::vector<int> classIds, std::vector<int> &order,
               int filterId, float threshold)
{
    for (int i = 0; i < validCount; ++i)
    {
        int n = order[i];
        if (n == -1 || classIds[n] != filterId)
        {
            continue;
        }
        for (int j = i + 1; j < validCount; ++j)
        {
            int m = order[j];
            if (m == -1 || classIds[m] != filterId)
            {
                continue;
            }
            float xmin0 = outputLocations[n * 4 + 0];
            float ymin0 = outputLocations[n * 4 + 1];
            float xmax0 = outputLocations[n * 4 + 0] + outputLocations[n * 4 + 2];
            float ymax0 = outputLocations[n * 4 + 1] + outputLocations[n * 4 + 3];

            float xmin1 = outputLocations[m * 4 + 0];
            float ymin1 = outputLocations[m * 4 + 1];
            float xmax1 = outputLocations[m * 4 + 0] + outputLocations[m * 4 + 2];
            float ymax1 = outputLocations[m * 4 + 1] + outputLocations[m * 4 + 3];

            float iou = CalculateOverlap(xmin0, ymin0, xmax0, ymax0, xmin1, ymin1, xmax1, ymax1);

            if (iou > threshold)
            {
                order[j] = -1;
            }
        }
    }
    return 0;
}

static int quick_sort_indice_inverse(std::vector<float> &input, int left, int right, std::vector<int> &indices)
{
    float key;
    int key_index;
    int low = left;
    int high = right;
    if (left < right)
    {
        key_index = indices[left];
        key = input[left];
        while (low < high)
        {
            while (low < high && input[high] <= key)
            {
                high--;
            }
            input[low] = input[high];
            indices[low] = indices[high];
            while (low < high && input[low] >= key)
            {
                low++;
            }
            input[high] = input[low];
            indices[high] = indices[low];
        }
        input[low] = key;
        indices[low] = key_index;
        quick_sort_indice_inverse(input, left, low - 1, indices);
        quick_sort_indice_inverse(input, low + 1, right, indices);
    }
    return low;
}

void resize_by_opencv_fp(float *input_image, int input_width, int input_height, int boxes_num, float *output_image, int target_width, int target_height)
{
    for (int b = 0; b < boxes_num; b++)
    {
        cv::Mat src_image(input_height, input_width, CV_32F, &input_image[b * input_width * input_height]);
        cv::Mat dst_image;
        cv::resize(src_image, dst_image, cv::Size(target_width, target_height), 0, 0, cv::INTER_LINEAR);
        memcpy(&output_image[b * target_width * target_height], dst_image.data, target_width * target_height * sizeof(float));
    }
}

void resize_by_opencv_uint8(uint8_t *input_image, int input_width, int input_height, int boxes_num, uint8_t *output_image, int target_width, int target_height)
{
    for (int b = 0; b < boxes_num; b++)
    {
        cv::Mat src_image(input_height, input_width, CV_8U, &input_image[b * input_width * input_height]);
        cv::Mat dst_image;
        cv::resize(src_image, dst_image, cv::Size(target_width, target_height), 0, 0, cv::INTER_LINEAR);
        memcpy(&output_image[b * target_width * target_height], dst_image.data, target_width * target_height * sizeof(uint8_t));
    }
}

class DrmObject
{
public:
    int drm_buffer_fd;
    int drm_buffer_handle;
    size_t actual_size;
    uint8_t *drm_buf;
};

void crop_mask_fp(float *seg_mask, uint8_t *all_mask_in_one, float *boxes, int boxes_num, int *cls_id, int height, int width)
{
    for (int b = 0; b < boxes_num; b++)
    {
        float x1 = boxes[b * 4 + 0];
        float y1 = boxes[b * 4 + 1];
        float x2 = boxes[b * 4 + 2];
        float y2 = boxes[b * 4 + 3];

        for (int i = 0; i < height; i++)
        {
            for (int j = 0; j < width; j++)
            {
                if (j >= x1 && j < x2 && i >= y1 && i < y2)
                {
                    if (all_mask_in_one[i * width + j] == 0)
                    {
                        if (seg_mask[b * width * height + i * width + j] > 0)
                        {
                            all_mask_in_one[i * width + j] = (cls_id[b] + 1);
                        }
                        else
                        {
                            all_mask_in_one[i * width + j] = 0;
                        }
                    }
                }
            }
        }
    }
}

void crop_mask_uint8(uint8_t *seg_mask, uint8_t *all_mask_in_one, float *boxes, int boxes_num, int *cls_id, int height, int width)
{
    for (int b = 0; b < boxes_num; b++)
    {
        float x1 = boxes[b * 4 + 0];
        float y1 = boxes[b * 4 + 1];
        float x2 = boxes[b * 4 + 2];
        float y2 = boxes[b * 4 + 3];

        for (int i = 0; i < height; i++)
        {
            for (int j = 0; j < width; j++)
            {
                if (j >= x1 && j < x2 && i >= y1 && i < y2)
                {
                    if (all_mask_in_one[i * width + j] == 0)
                    {
                        if (seg_mask[b * width * height + i * width + j] > 0)
                        {
                            all_mask_in_one[i * width + j] = (cls_id[b] + 1);
                        }
                        else
                        {
                            all_mask_in_one[i * width + j] = 0;
                        }
                    }
                }
            }
        }
    }
}

void matmul_by_cpu_fp(std::vector<float> &A, float *B, float *C, int ROWS_A, int COLS_A, int COLS_B)
{

    float temp = 0;
    for (int i = 0; i < ROWS_A; i++)
    {
        for (int j = 0; j < COLS_B; j++)
        {
            temp = 0;
            for (int k = 0; k < COLS_A; k++)
            {
                temp += A[i * COLS_A + k] * B[k * COLS_B + j];
            }
            C[i * COLS_B + j] = temp;
        }
    }
}

void matmul_by_cpu_uint8(std::vector<float> &A, float *B, uint8_t *C, int ROWS_A, int COLS_A, int COLS_B)
{

    float temp = 0;
    for (int i = 0; i < ROWS_A; i++)
    {
        for (int j = 0; j < COLS_B; j++)
        {
            temp = 0;
            for (int k = 0; k < COLS_A; k++)
            {
                temp += A[i * COLS_A + k] * B[k * COLS_B + j];
            }
            if (temp > 0)
            {
                C[i * COLS_B + j] = 4;
            }
            else
            {
                C[i * COLS_B + j] = 0;
            }
        }
    }
}

// // 以下seg_reverse函数，作用是将模型输出的分割结果（seg_mask）进行反向处理，得到与原始输入图像尺寸相匹配的分割掩码（seg_mask_real）。
// // 注：此函数仅适用宽、高相等的输入输出情况（如640x640），如果输入输出尺寸不相等，需根据实际情况调整反向处理逻辑。
// void seg_reverse(uint8_t *seg_mask, uint8_t *cropped_seg, uint8_t *seg_mask_real,
//                  int model_in_height, int model_in_width, int cropped_height, int cropped_width, int ori_in_height, int ori_in_width, int y_pad, int x_pad)
// {

//     if (y_pad == 0 && x_pad == 0 && ori_in_height == model_in_height && ori_in_width == model_in_width)
//     {
//         memcpy(seg_mask_real, seg_mask, ori_in_height * ori_in_width);
//         return;
//     }

//     int cropped_index = 0;
//     for (int i = 0; i < model_in_height; i++)
//     {
//         for (int j = 0; j < model_in_width; j++)
//         {
//             if (i >= y_pad && i < model_in_height - y_pad && j >= x_pad && j < model_in_width - x_pad)
//             {
//                 int seg_index = i * model_in_width + j;
//                 cropped_seg[cropped_index] = seg_mask[seg_index];
//                 cropped_index++;
//             }
//         }
//     }
//     // Note: Here are different methods provided for implementing single-channel image scaling.
//     //       The method of using rga to resize the image requires that the image size is 2 aligned.
//     resize_by_opencv_uint8(cropped_seg, cropped_width, cropped_height, 1, seg_mask_real, ori_in_width, ori_in_height);
//     // resize_by_rga_rk356x(cropped_seg, cropped_width, cropped_height, seg_mask_real, ori_in_width, ori_in_height);
//     // resize_by_rga_rk3588(cropped_seg, cropped_width, cropped_height, seg_mask_real, ori_in_width, ori_in_height);
// }

void seg_reverse(uint8_t *seg_mask, uint8_t *cropped_seg, uint8_t *seg_mask_real,
                 int model_in_height, int model_in_width,
                 int cropped_height, int cropped_width,
                 int ori_in_height, int ori_in_width,
                 int y_pad, int x_pad)
{
    // 对齐 examples/yolov8_seg_glassobstacle：去 letterbox padding 后 INTER_LINEAR 回原图
    if (y_pad == 0 && x_pad == 0 && ori_in_height == model_in_height && ori_in_width == model_in_width)
    {
        memcpy(seg_mask_real, seg_mask, ori_in_height * ori_in_width);
        return;
    }

    int cropped_index = 0;
    for (int i = 0; i < model_in_height; i++)
    {
        for (int j = 0; j < model_in_width; j++)
        {
            if (i >= y_pad && i < model_in_height - y_pad && j >= x_pad && j < model_in_width - x_pad)
            {
                int seg_index = i * model_in_width + j;
                cropped_seg[cropped_index] = seg_mask[seg_index];
                cropped_index++;
            }
        }
    }
    resize_by_opencv_uint8(cropped_seg, cropped_width, cropped_height, 1,
                           seg_mask_real, ori_in_width, ori_in_height);
}

static int box_reverse(int position, int boundary, int pad, float scale)
{
    return (int)((clamp(position, 0, boundary) - pad) / scale);
}

static float sigmoid(float x) { return 1.0 / (1.0 + expf(-x)); }

static float unsigmoid(float y) { return -1.0 * logf((1.0 / y) - 1.0); }

inline static int32_t __clip(float val, float min, float max)
{
    float f = val <= min ? min : (val >= max ? max : val);
    return f;
}

static int8_t qnt_f32_to_affine(float f32, int32_t zp, float scale)
{
    float dst_val = (f32 / scale) + zp;
    int8_t res = (int8_t)__clip(dst_val, -128, 127);
    return res;
}

static float deqnt_affine_to_f32(int8_t qnt, int32_t zp, float scale) { return ((float)qnt - (float)zp) * scale; }

static void compute_dfl(float *tensor, int dfl_len, float *box)
{
    for (int b = 0; b < 4; b++)
    {
        float exp_t[dfl_len];
        float exp_sum = 0;
        float acc_sum = 0;
        for (int i = 0; i < dfl_len; i++)
        {
            exp_t[i] = exp(tensor[i + b * dfl_len]);
            exp_sum += exp_t[i];
        }

        for (int i = 0; i < dfl_len; i++)
        {
            acc_sum += exp_t[i] / exp_sum * i;
        }
        box[b] = acc_sum;
    }
}

static int process_i8(rknn_output *all_input, int input_id, int grid_h, int grid_w, int height, int width, int stride, int dfl_len,
                      std::vector<float> &boxes, std::vector<float> &segments, float *proto, std::vector<float> &objProbs, std::vector<int> &classId, float threshold,
                      rknn_app_context_t *app_ctx)
{
    int validCount = 0;
    int grid_len = grid_h * grid_w;

    // Skip if input_id is not 0, 4, 8, or 12
    if (input_id % 4 != 0)
    {
        return validCount;
    }

    if (input_id == 12)
    {
        int8_t *input_proto = (int8_t *)all_input[input_id].buf;
        int32_t zp_proto = app_ctx->output_attrs[input_id].zp;
        float scale_proto = app_ctx->output_attrs[input_id].scale;
        for (int i = 0; i < PROTO_CHANNEL * PROTO_HEIGHT * PROTO_WEIGHT; i++)
        {
            proto[i] = deqnt_affine_to_f32(input_proto[i], zp_proto, scale_proto);
        }
        return validCount;
    }

    int8_t *box_tensor = (int8_t *)all_input[input_id].buf;
    int32_t box_zp = app_ctx->output_attrs[input_id].zp;
    float box_scale = app_ctx->output_attrs[input_id].scale;

    int8_t *score_tensor = (int8_t *)all_input[input_id + 1].buf;
    int32_t score_zp = app_ctx->output_attrs[input_id + 1].zp;
    float score_scale = app_ctx->output_attrs[input_id + 1].scale;

    int8_t *score_sum_tensor = nullptr;
    int32_t score_sum_zp = 0;
    float score_sum_scale = 1.0;
    score_sum_tensor = (int8_t *)all_input[input_id + 2].buf;
    score_sum_zp = app_ctx->output_attrs[input_id + 2].zp;
    score_sum_scale = app_ctx->output_attrs[input_id + 2].scale;

    int8_t *seg_tensor = (int8_t *)all_input[input_id + 3].buf;
    int32_t seg_zp = app_ctx->output_attrs[input_id + 3].zp;
    float seg_scale = app_ctx->output_attrs[input_id + 3].scale;

    int8_t score_thres_i8 = qnt_f32_to_affine(threshold, score_zp, score_scale);
    int8_t score_sum_thres_i8 = qnt_f32_to_affine(threshold, score_sum_zp, score_sum_scale);

    for (int i = 0; i < grid_h; i++)
    {
        for (int j = 0; j < grid_w; j++)
        {
            int offset = i * grid_w + j;
            int max_class_id = -1;

            int offset_seg = i * grid_w + j;
            int8_t *in_ptr_seg = seg_tensor + offset_seg;

            // for quick filtering through "score sum"
            if (score_sum_tensor != nullptr)
            {
                if (score_sum_tensor[offset] < score_sum_thres_i8)
                {
                    continue;
                }
            }

            int8_t max_score = -score_zp;
            for (int c = 0; c < OBJ_CLASS_NUM; c++)
            {
                if ((score_tensor[offset] > score_thres_i8) && (score_tensor[offset] > max_score))
                {
                    max_score = score_tensor[offset];
                    max_class_id = c;
                }
                offset += grid_len;
            }

            // compute box
            if (max_score > score_thres_i8)
            {

                for (int k = 0; k < PROTO_CHANNEL; k++)
                {
                    float seg_element_fp = deqnt_affine_to_f32(in_ptr_seg[(k)*grid_len], seg_zp, seg_scale);
                    segments.push_back(seg_element_fp);
                }

                offset = i * grid_w + j;
                float box[4];
                float before_dfl[dfl_len * 4];
                for (int k = 0; k < dfl_len * 4; k++)
                {
                    before_dfl[k] = deqnt_affine_to_f32(box_tensor[offset], box_zp, box_scale);
                    offset += grid_len;
                }
                compute_dfl(before_dfl, dfl_len, box);

                float x1, y1, x2, y2, w, h;
                x1 = (-box[0] + j + 0.5) * stride;
                y1 = (-box[1] + i + 0.5) * stride;
                x2 = (box[2] + j + 0.5) * stride;
                y2 = (box[3] + i + 0.5) * stride;
                w = x2 - x1;
                h = y2 - y1;
                boxes.push_back(x1);
                boxes.push_back(y1);
                boxes.push_back(w);
                boxes.push_back(h);

                objProbs.push_back(deqnt_affine_to_f32(max_score, score_zp, score_scale));
                classId.push_back(max_class_id);
                validCount++;
            }
        }
    }
    return validCount;
}

static int process_fp32(rknn_output *all_input, int input_id, int grid_h, int grid_w, int height, int width, int stride, int dfl_len,
                        std::vector<float> &boxes, std::vector<float> &segments, float *proto, std::vector<float> &objProbs, std::vector<int> &classId, float threshold)
{
    int validCount = 0;
    int grid_len = grid_h * grid_w;

    // Skip if input_id is not 0, 4, 8, or 12
    if (input_id % 4 != 0)
    {
        return validCount;
    }

    if (input_id == 12)
    {
        float *input_proto = (float *)all_input[input_id].buf;
        for (int i = 0; i < PROTO_CHANNEL * PROTO_HEIGHT * PROTO_WEIGHT; i++)
        {
            proto[i] = input_proto[i];
        }
        return validCount;
    }

    float *box_tensor = (float *)all_input[input_id].buf;
    float *score_tensor = (float *)all_input[input_id + 1].buf;
    float *score_sum_tensor = (float *)all_input[input_id + 2].buf;
    float *seg_tensor = (float *)all_input[input_id + 3].buf;

    for (int i = 0; i < grid_h; i++)
    {
        for (int j = 0; j < grid_w; j++)
        {
            int offset = i * grid_w + j;
            int max_class_id = -1;

            int offset_seg = i * grid_w + j;
            float *in_ptr_seg = seg_tensor + offset_seg;

            // for quick filtering through "score sum"
            if (score_sum_tensor != nullptr)
            {
                if (score_sum_tensor[offset] < threshold)
                {
                    continue;
                }
            }

            float max_score = 0;
            for (int c = 0; c < OBJ_CLASS_NUM; c++)
            {
                if ((score_tensor[offset] > threshold) && (score_tensor[offset] > max_score))
                {
                    max_score = score_tensor[offset];
                    max_class_id = c;
                }
                offset += grid_len;
            }

            // compute box
            if (max_score > threshold)
            {

                for (int k = 0; k < PROTO_CHANNEL; k++)
                {
                    float seg_element_f32 = in_ptr_seg[(k)*grid_len];
                    segments.push_back(seg_element_f32);
                }

                offset = i * grid_w + j;
                float box[4];
                float before_dfl[dfl_len * 4];
                for (int k = 0; k < dfl_len * 4; k++)
                {
                    before_dfl[k] = box_tensor[offset];
                    offset += grid_len;
                }
                compute_dfl(before_dfl, dfl_len, box);

                float x1, y1, x2, y2, w, h;
                x1 = (-box[0] + j + 0.5) * stride;
                y1 = (-box[1] + i + 0.5) * stride;
                x2 = (box[2] + j + 0.5) * stride;
                y2 = (box[3] + i + 0.5) * stride;
                w = x2 - x1;
                h = y2 - y1;
                boxes.push_back(x1);
                boxes.push_back(y1);
                boxes.push_back(w);
                boxes.push_back(h);

                objProbs.push_back(max_score);
                classId.push_back(max_class_id);
                validCount++;
            }
        }
    }
    return validCount;
}

// int post_process(rknn_app_context_t *app_ctx, rknn_output *outputs, letterbox_t *letter_box, float conf_threshold, float nms_threshold, object_detect_result_list *od_results)
// {

//     std::vector<float> filterBoxes;
//     std::vector<float> objProbs;
//     std::vector<int> classId;

//     std::vector<float> filterSegments;
//     float proto[PROTO_CHANNEL * PROTO_HEIGHT * PROTO_WEIGHT];
//     std::vector<float> filterSegments_by_nms;

//     int model_in_width = app_ctx->model_width;
//     int model_in_height = app_ctx->model_height;

//     int validCount = 0;
//     int stride = 0;
//     int grid_h = 0;
//     int grid_w = 0;

//     memset(od_results, 0, sizeof(object_detect_result_list));

//     int dfl_len = app_ctx->output_attrs[0].dims[1] / 4;
//     int output_per_branch = app_ctx->io_num.n_output / 3; // default 3 branch

//     // process the outputs of rknn
//     for (int i = 0; i < 13; i++)
//     {
//         grid_h = app_ctx->output_attrs[i].dims[2];
//         grid_w = app_ctx->output_attrs[i].dims[3];
//         stride = model_in_height / grid_h;

//         if (app_ctx->is_quant)
//         {
//             validCount += process_i8(outputs, i, grid_h, grid_w, model_in_height, model_in_width, stride, dfl_len, filterBoxes, filterSegments, proto, objProbs,
//                                      classId, conf_threshold, app_ctx);
//         }
//         else
//         {
//             validCount += process_fp32(outputs, i, grid_h, grid_w, model_in_height, model_in_width, stride, dfl_len, filterBoxes, filterSegments, proto, objProbs,
//                                        classId, conf_threshold);
//         }
//     }

//     // nms
//     if (validCount <= 0)
//     {
//         return 0;
//     }
//     std::vector<int> indexArray;
//     for (int i = 0; i < validCount; ++i)
//     {
//         indexArray.push_back(i);
//     }

//     quick_sort_indice_inverse(objProbs, 0, validCount - 1, indexArray);

//     std::set<int> class_set(std::begin(classId), std::end(classId));

//     for (auto c : class_set)
//     {
//         nms(validCount, filterBoxes, classId, indexArray, c, nms_threshold);
//     }

//     int last_count = 0;
//     od_results->count = 0;

//     for (int i = 0; i < validCount; ++i)
//     {
//         if (indexArray[i] == -1 || last_count >= OBJ_NUMB_MAX_SIZE)
//         {
//             continue;
//         }
//         int n = indexArray[i];

//         float x1 = filterBoxes[n * 4 + 0];
//         float y1 = filterBoxes[n * 4 + 1];
//         float x2 = x1 + filterBoxes[n * 4 + 2];
//         float y2 = y1 + filterBoxes[n * 4 + 3];
//         int id = classId[n];
//         float obj_conf = objProbs[i];

//         for (int k = 0; k < PROTO_CHANNEL; k++)
//         {
//             filterSegments_by_nms.push_back(filterSegments[n * PROTO_CHANNEL + k]);
//         }

//         od_results->results[last_count].box.left = x1;
//         od_results->results[last_count].box.top = y1;
//         od_results->results[last_count].box.right = x2;
//         od_results->results[last_count].box.bottom = y2;

//         od_results->results[last_count].prop = obj_conf;
//         od_results->results[last_count].cls_id = id;
//         last_count++;
//     }
//     od_results->count = last_count;
//     int boxes_num = od_results->count;

//     float filterBoxes_by_nms[boxes_num * 4];
//     int cls_id[boxes_num];
//     for (int i = 0; i < boxes_num; i++)
//     {
//         // for crop_mask
//         filterBoxes_by_nms[i * 4 + 0] = od_results->results[i].box.left;   // x1;
//         filterBoxes_by_nms[i * 4 + 1] = od_results->results[i].box.top;    // y1;
//         filterBoxes_by_nms[i * 4 + 2] = od_results->results[i].box.right;  // x2;
//         filterBoxes_by_nms[i * 4 + 3] = od_results->results[i].box.bottom; // y2;
//         cls_id[i] = od_results->results[i].cls_id;

//         // get real box
//         od_results->results[i].box.left = box_reverse(od_results->results[i].box.left, model_in_width, letter_box->x_pad, letter_box->scale);
//         od_results->results[i].box.top = box_reverse(od_results->results[i].box.top, model_in_height, letter_box->y_pad, letter_box->scale);
//         od_results->results[i].box.right = box_reverse(od_results->results[i].box.right, model_in_width, letter_box->x_pad, letter_box->scale);
//         od_results->results[i].box.bottom = box_reverse(od_results->results[i].box.bottom, model_in_height, letter_box->y_pad, letter_box->scale);
//     }

//     TIMER timer;
// #ifdef USE_FP_RESIZE
//     timer.tik();
//     // compute the mask through Matmul
//     int ROWS_A = boxes_num;
//     int COLS_A = PROTO_CHANNEL;
//     int COLS_B = PROTO_HEIGHT * PROTO_WEIGHT;
//     float *matmul_out = (float *)malloc(boxes_num * PROTO_HEIGHT * PROTO_WEIGHT * sizeof(float));
//     matmul_by_cpu_fp(filterSegments_by_nms, proto, matmul_out, ROWS_A, COLS_A, COLS_B);
//     // matmul_by_npu_fp(filterSegments_by_nms, proto, matmul_out, ROWS_A, COLS_A, COLS_B, app_ctx);
//     timer.tok();
//     timer.print_time("matmul_by_cpu_fp");

//     timer.tik();
//     // resize to (boxes_num, model_in_width, model_in_height)
//     float *seg_mask = (float *)malloc(boxes_num * model_in_height * model_in_width * sizeof(float));
//     resize_by_opencv_fp(matmul_out, PROTO_WEIGHT, PROTO_HEIGHT, boxes_num, seg_mask, model_in_width, model_in_height);
//     timer.tok();
//     timer.print_time("resize_by_opencv_fp");

//     timer.tik();
//     // crop mask
//     uint8_t *all_mask_in_one = (uint8_t *)malloc(model_in_height * model_in_width * sizeof(uint8_t));
//     memset(all_mask_in_one, 0, model_in_height * model_in_width * sizeof(uint8_t));
//     crop_mask_fp(seg_mask, all_mask_in_one, filterBoxes_by_nms, boxes_num, cls_id, model_in_height, model_in_width);
//     timer.tok();
//     timer.print_time("crop_mask_fp");
// #else
//     timer.tik();
//     // compute the mask through Matmul
//     int ROWS_A = boxes_num;
//     int COLS_A = PROTO_CHANNEL;
//     int COLS_B = PROTO_HEIGHT * PROTO_WEIGHT;
//     uint8_t *matmul_out = (uint8_t *)malloc(boxes_num * PROTO_HEIGHT * PROTO_WEIGHT * sizeof(uint8_t));
//     matmul_by_cpu_uint8(filterSegments_by_nms, proto, matmul_out, ROWS_A, COLS_A, COLS_B);

//     timer.tok();
//     timer.print_time("matmul_by_cpu_uint8");

//     timer.tik();
//     uint8_t *seg_mask = (uint8_t *)malloc(boxes_num * model_in_height * model_in_width * sizeof(uint8_t));
//     resize_by_opencv_uint8(matmul_out, PROTO_WEIGHT, PROTO_HEIGHT, boxes_num, seg_mask, model_in_width, model_in_height);
//     timer.tok();
//     timer.print_time("resize_by_opencv_uint8");

//     timer.tik();
//     // crop mask
//     uint8_t *all_mask_in_one = (uint8_t *)malloc(model_in_height * model_in_width * sizeof(uint8_t));
//     memset(all_mask_in_one, 0, model_in_height * model_in_width * sizeof(uint8_t));
//     crop_mask_uint8(seg_mask, all_mask_in_one, filterBoxes_by_nms, boxes_num, cls_id, model_in_height, model_in_width);
//     timer.tok();
//     timer.print_time("crop_mask_uint8");
// #endif

//     timer.tik();
//     // get real mask
//     int cropped_height = model_in_height - letter_box->y_pad * 2;
//     int cropped_width = model_in_width - letter_box->x_pad * 2;
//     int ori_in_height = app_ctx->input_image_height;
//     int ori_in_width = app_ctx->input_image_width;
//     int y_pad = letter_box->y_pad;
//     int x_pad = letter_box->x_pad;
//     uint8_t *cropped_seg_mask = (uint8_t *)malloc(cropped_height * cropped_width * sizeof(uint8_t));
//     uint8_t *real_seg_mask = (uint8_t *)malloc(ori_in_height * ori_in_width * sizeof(uint8_t));
//     seg_reverse(all_mask_in_one, cropped_seg_mask, real_seg_mask,
//                 model_in_height, model_in_width, cropped_height, cropped_width, ori_in_height, ori_in_width, y_pad, x_pad);

//     od_results->results_seg[0].seg_mask = real_seg_mask;

//     free(all_mask_in_one);
//     free(cropped_seg_mask);
//     free(seg_mask);
//     free(matmul_out);
//     timer.tok();
//     timer.print_time("seg_reverse");

//     return 0;
// }

/* 后处理流程说明：
模型输出
   ↓
process_xxx
   ↓
候选框 + mask系数 + proto
   ↓
NMS
   ↓
最终框 + mask系数
   ↓
matmul（生成160×160 mask）
   ↓
resize（放大到模型尺寸）
   ↓
crop（按框裁剪）
   ↓
seg_reverse（去padding + 映射原图）
   ↓
最终mask
*/

//  后处理函数 post_process 主要负责将模型的原始输出转换为最终的检测结果，包括以下几个步骤：

// 固定PROTO_HEIGHT * PROTO_WEIGHT，的后处理函数
/*
int post_process(rknn_app_context_t *app_ctx, rknn_output *outputs, letterbox_t *letter_box,
                 float conf_threshold, float nms_threshold, object_detect_result_list *od_results)
{
    std::vector<float> filterBoxes;
    std::vector<float> objProbs;
    std::vector<int> classId;

    std::vector<float> filterSegments;
    // float proto[PROTO_CHANNEL * PROTO_HEIGHT * PROTO_WEIGHT];
    int proto_size = PROTO_CHANNEL * PROTO_HEIGHT * PROTO_WEIGHT;
    float *proto = (float *)malloc(proto_size * sizeof(float));
    if (!proto)
    {
        printf("malloc proto failed\n");
        return -1;
    }
    memset(proto, 0, proto_size * sizeof(float));

    std::vector<float> filterSegments_by_nms;

    int model_in_width = app_ctx->model_width;
    int model_in_height = app_ctx->model_height;

    int validCount = 0;
    int stride = 0;
    int grid_h = 0;
    int grid_w = 0;

    memset(od_results, 0, sizeof(object_detect_result_list));

    int dfl_len = app_ctx->output_attrs[0].dims[1] / 4;

    // ---------------------------
    // 1️⃣ 解析模型输出，生成候选框
    // ---------------------------
    for (int i = 0; i < 13; i++)
    {
        grid_h = app_ctx->output_attrs[i].dims[2];
        grid_w = app_ctx->output_attrs[i].dims[3];
        stride = model_in_height / grid_h;

        if (app_ctx->is_quant)
        {
            validCount += process_i8(outputs, i, grid_h, grid_w, model_in_height, model_in_width,
                                     stride, dfl_len, filterBoxes, filterSegments, proto,
                                     objProbs, classId, conf_threshold, app_ctx);
        }
        else
        {
            validCount += process_fp32(outputs, i, grid_h, grid_w, model_in_height, model_in_width,
                                       stride, dfl_len, filterBoxes, filterSegments, proto,
                                       objProbs, classId, conf_threshold);
        }
    }

    if (validCount <= 0)
        return 0;

    // ---------------------------
    // 2️⃣ NMS 筛选
    // ---------------------------
    std::vector<int> indexArray(validCount);
    for (int i = 0; i < validCount; i++)
        indexArray[i] = i;

    quick_sort_indice_inverse(objProbs, 0, validCount - 1, indexArray);

    std::set<int> class_set(std::begin(classId), std::end(classId));
    for (auto c : class_set)
        nms(validCount, filterBoxes, classId, indexArray, c, nms_threshold);

    int last_count = 0;
    od_results->count = 0;

    for (int i = 0; i < validCount; ++i)
    {
        if (indexArray[i] == -1 || last_count >= OBJ_NUMB_MAX_SIZE)
            continue;

        int n = indexArray[i];

        float x1 = filterBoxes[n * 4 + 0];
        float y1 = filterBoxes[n * 4 + 1];
        float x2 = x1 + filterBoxes[n * 4 + 2];
        float y2 = y1 + filterBoxes[n * 4 + 3];
        int id = classId[n];
        float obj_conf = objProbs[i];

        for (int k = 0; k < PROTO_CHANNEL; k++)
            filterSegments_by_nms.push_back(filterSegments[n * PROTO_CHANNEL + k]);

        od_results->results[last_count].box.left = x1;
        od_results->results[last_count].box.top = y1;
        od_results->results[last_count].box.right = x2;
        od_results->results[last_count].box.bottom = y2;
        od_results->results[last_count].prop = obj_conf;
        od_results->results[last_count].cls_id = id;

        last_count++;
    }

    od_results->count = last_count;
    int boxes_num = od_results->count;

    // ---------------------------
    // 3️⃣ 准备裁剪 mask
    // ---------------------------
    float filterBoxes_by_nms[boxes_num * 4];
    int cls_id[boxes_num];
    for (int i = 0; i < boxes_num; i++)
    {
        filterBoxes_by_nms[i * 4 + 0] = od_results->results[i].box.left;
        filterBoxes_by_nms[i * 4 + 1] = od_results->results[i].box.top;
        filterBoxes_by_nms[i * 4 + 2] = od_results->results[i].box.right;
        filterBoxes_by_nms[i * 4 + 3] = od_results->results[i].box.bottom;
        cls_id[i] = od_results->results[i].cls_id;

        // 还原原图坐标
        od_results->results[i].box.left = box_reverse(od_results->results[i].box.left, model_in_width, letter_box->x_pad, letter_box->scale);
        od_results->results[i].box.top = box_reverse(od_results->results[i].box.top, model_in_height, letter_box->y_pad, letter_box->scale);
        od_results->results[i].box.right = box_reverse(od_results->results[i].box.right, model_in_width, letter_box->x_pad, letter_box->scale);
        od_results->results[i].box.bottom = box_reverse(od_results->results[i].box.bottom, model_in_height, letter_box->y_pad, letter_box->scale);
    }

    TIMER timer;
    uint8_t *seg_mask = (uint8_t *)malloc(boxes_num * model_in_height * model_in_width * sizeof(uint8_t));

    // ---------------------------
    // matmul + resize
    // ---------------------------
#ifdef USE_FP_RESIZE
    float *matmul_out = (float *)malloc(boxes_num * PROTO_HEIGHT * PROTO_WEIGHT * sizeof(float));
    matmul_by_cpu_fp(filterSegments_by_nms, proto, matmul_out, boxes_num, PROTO_CHANNEL, PROTO_HEIGHT * PROTO_WEIGHT);
    resize_by_opencv_fp(matmul_out, PROTO_WEIGHT, PROTO_HEIGHT, boxes_num, seg_mask, model_in_width, model_in_height);
    free(matmul_out);
#else
    uint8_t *matmul_out = (uint8_t *)malloc(boxes_num * PROTO_HEIGHT * PROTO_WEIGHT * sizeof(uint8_t));
    matmul_by_cpu_uint8(filterSegments_by_nms, proto, matmul_out, boxes_num, PROTO_CHANNEL, PROTO_HEIGHT * PROTO_WEIGHT);
    resize_by_opencv_uint8(matmul_out, PROTO_WEIGHT, PROTO_HEIGHT, boxes_num, seg_mask, model_in_width, model_in_height);


    free(matmul_out);
#endif

    // // ---------------------------
    // // 4️⃣ 按目标裁剪 mask 并存储
    // // ---------------------------
    // for (int i = 0; i < boxes_num; i++)
    // {
    //     uint8_t *single_mask = (uint8_t *)malloc(model_in_height * model_in_width * sizeof(uint8_t));
    //     memset(single_mask, 0, model_in_height * model_in_width * sizeof(uint8_t));

    //     #ifdef USE_FP_RESIZE
    //             crop_mask_fp(seg_mask, single_mask, &filterBoxes_by_nms[i * 4], 1, &cls_id[i], model_in_height, model_in_width);
    //     #else
    //             crop_mask_uint8(seg_mask, single_mask, &filterBoxes_by_nms[i * 4], 1, &cls_id[i], model_in_height, model_in_width);
    //     #endif

    //     // 得到原图尺寸 mask
    //     int cropped_height = model_in_height - letter_box->y_pad * 2;
    //     int cropped_width = model_in_width - letter_box->x_pad * 2;
    //     int ori_in_height = app_ctx->input_image_height;
    //     int ori_in_width = app_ctx->input_image_width;
    //     uint8_t *cropped_seg_mask = (uint8_t *)malloc(cropped_height * cropped_width * sizeof(uint8_t));
    //     uint8_t *real_seg_mask = (uint8_t *)malloc(ori_in_height * ori_in_width * sizeof(uint8_t));

    //     seg_reverse(single_mask, cropped_seg_mask, real_seg_mask,
    //                 model_in_height, model_in_width,
    //                 cropped_height, cropped_width,
    //                 ori_in_height, ori_in_width,
    //                 letter_box->y_pad, letter_box->x_pad);

    //     od_results->results_seg[i].seg_mask = real_seg_mask;

    //     free(single_mask);
    //     free(cropped_seg_mask);
    // }


    for (int i = 0; i < app_ctx->io_num.n_output; i++)
    {
        AI_SEG_MASK_PRINTF("[OUT %d] dims = [", i);

        for (int j = 0; j < app_ctx->output_attrs[i].n_dims; j++)
        {
            printf("%d", app_ctx->output_attrs[i].dims[j]);
            if (j != app_ctx->output_attrs[i].n_dims - 1)
                printf(", ");
        }

        printf("]\n");
    }

    // ---------------------------
    // 4️⃣ 按目标裁剪 mask 并存储（带调试）
    // ---------------------------
    for (int i = 0; i < boxes_num; i++)
    {
        AI_SEG_MASK_PRINTF("\n========== [MASK DEBUG] object %d ==========\n", i);

        // 👉 打印 box（模型坐标）
        AI_SEG_MASK_PRINTF("model box: [%.2f, %.2f, %.2f, %.2f]\n",
            filterBoxes_by_nms[i * 4 + 0],
            filterBoxes_by_nms[i * 4 + 1],
            filterBoxes_by_nms[i * 4 + 2],
            filterBoxes_by_nms[i * 4 + 3]);

        // 👉 打印原图 box
        AI_SEG_MASK_PRINTF("orig box:  [%d, %d, %d, %d]\n",
            od_results->results[i].box.left,
            od_results->results[i].box.top,
            od_results->results[i].box.right,
            od_results->results[i].box.bottom);

        uint8_t *single_mask = (uint8_t *)malloc(model_in_height * model_in_width);
        memset(single_mask, 0, model_in_height * model_in_width);


    #ifdef USE_FP_RESIZE
        crop_mask_fp(seg_mask, single_mask,
                    &filterBoxes_by_nms[i * 4],
                    1, &cls_id[i],
                    model_in_height, model_in_width);
    #else
        crop_mask_uint8(seg_mask, single_mask,
                        &filterBoxes_by_nms[i * 4],
                        1, &cls_id[i],
                        model_in_height, model_in_width);
    #endif

        // 👉 统计 mask 非零区域（判断有没有裁对）
        int non_zero = 0;
        for (int p = 0; p < model_in_height * model_in_width; p++)
        {
            if (single_mask[p] > 0)
                non_zero++;
        }
        AI_SEG_MASK_PRINTF("single_mask non-zero pixels: %d\n", non_zero);

        // ---------------------------
        // letterbox 参数打印
        // ---------------------------
        AI_SEG_MASK_PRINTF("letterbox: x_pad=%d, y_pad=%d, scale=%.4f\n",
            letter_box->x_pad,
            letter_box->y_pad,
            letter_box->scale);

        int cropped_height = model_in_height - letter_box->y_pad * 2;
        int cropped_width  = model_in_width  - letter_box->x_pad * 2;

        AI_SEG_MASK_PRINTF("cropped size: %d x %d\n", cropped_width, cropped_height);

        int ori_in_height = app_ctx->input_image_height;
        int ori_in_width  = app_ctx->input_image_width;

        AI_SEG_MASK_PRINTF("original image size: %d x %d\n", ori_in_width, ori_in_height);

        uint8_t *cropped_seg_mask = (uint8_t *)malloc(cropped_height * cropped_width);
        uint8_t *real_seg_mask    = (uint8_t *)malloc(ori_in_height * ori_in_width);

        // ---------------------------
        // seg_reverse
        // ---------------------------
        seg_reverse(single_mask, cropped_seg_mask, real_seg_mask,
                    model_in_height, model_in_width,
                    cropped_height, cropped_width,
                    ori_in_height, ori_in_width,
                    letter_box->y_pad, letter_box->x_pad);

        // 👉 检查最终 mask
        int final_non_zero = 0;
        for (int p = 0; p < ori_in_height * ori_in_width; p++)
        {
            if (real_seg_mask[p] > 0)
                final_non_zero++;
        }
        AI_SEG_MASK_PRINTF("final_mask non-zero pixels: %d\n", final_non_zero);

        // 👉 打印 mask 边界（粗略检测是否偏移）
        int min_x = ori_in_width, min_y = ori_in_height;
        int max_x = 0, max_y = 0;

        for (int y = 0; y < ori_in_height; y++)
        {
            for (int x = 0; x < ori_in_width; x++)
            {
                if (real_seg_mask[y * ori_in_width + x] > 0)
                {
                    if (x < min_x) min_x = x;
                    if (y < min_y) min_y = y;
                    if (x > max_x) max_x = x;
                    if (y > max_y) max_y = y;
                }
            }
        }

        AI_SEG_MASK_PRINTF("mask bbox in original image: [%d, %d, %d, %d]\n",
            min_x, min_y, max_x, max_y);

        od_results->results_seg[i].seg_mask = real_seg_mask;

        free(single_mask);
        free(cropped_seg_mask);
    }

    free(seg_mask);
    timer.tok();
    timer.print_time("seg_reverse");

    free(proto);

    return 0;
}
*/

int post_process(rknn_app_context_t *app_ctx,
                 rknn_output *outputs,
                 letterbox_t *letter_box,
                 float conf_threshold,
                 float nms_threshold,
                 object_detect_result_list *od_results)
{
    // 对齐 examples/yolov8_seg_glassobstacle / OfflineVis：
    // matmul → resize → crop 到 all_mask_in_one → 一次 seg_reverse → results_seg[0]
    std::vector<float> filterBoxes;
    std::vector<float> objProbs;
    std::vector<int> classId;
    std::vector<float> filterSegments;
    std::vector<float> filterSegments_by_nms;

    const int proto_size = PROTO_CHANNEL * PROTO_HEIGHT * PROTO_WEIGHT;
    float *proto = (float *)malloc(proto_size * sizeof(float));
    if (!proto)
    {
        printf("malloc proto failed\n");
        return -1;
    }
    memset(proto, 0, proto_size * sizeof(float));
    memset(od_results, 0, sizeof(object_detect_result_list));

    const int model_in_width = app_ctx->model_width;
    const int model_in_height = app_ctx->model_height;
    int validCount = 0;
    const int dfl_len = app_ctx->output_attrs[0].dims[1] / 4;

    for (int i = 0; i < 13; i++)
    {
        const int grid_h = app_ctx->output_attrs[i].dims[2];
        const int grid_w = app_ctx->output_attrs[i].dims[3];
        const int stride = model_in_height / grid_h;

        if (app_ctx->is_quant)
        {
            validCount += process_i8(outputs, i, grid_h, grid_w,
                                     model_in_height, model_in_width,
                                     stride, dfl_len,
                                     filterBoxes, filterSegments, proto,
                                     objProbs, classId,
                                     conf_threshold, app_ctx);
        }
        else
        {
            validCount += process_fp32(outputs, i, grid_h, grid_w,
                                       model_in_height, model_in_width,
                                       stride, dfl_len,
                                       filterBoxes, filterSegments, proto,
                                       objProbs, classId,
                                       conf_threshold);
        }
    }

    if (validCount <= 0)
    {
        free(proto);
        return 0;
    }

    std::vector<int> indexArray(validCount);
    for (int i = 0; i < validCount; i++)
        indexArray[i] = i;

    quick_sort_indice_inverse(objProbs, 0, validCount - 1, indexArray);

    std::set<int> class_set(std::begin(classId), std::end(classId));
    for (auto c : class_set)
        nms(validCount, filterBoxes, classId, indexArray, c, nms_threshold);

    int last_count = 0;
    std::vector<float> filterBoxes_by_nms;
    std::vector<int> cls_id;

    for (int i = 0; i < validCount; ++i)
    {
        if (indexArray[i] == -1 || last_count >= OBJ_NUMB_MAX_SIZE)
            continue;

        const int n = indexArray[i];
        const float x1 = filterBoxes[n * 4 + 0];
        const float y1 = filterBoxes[n * 4 + 1];
        const float x2 = x1 + filterBoxes[n * 4 + 2];
        const float y2 = y1 + filterBoxes[n * 4 + 3];

        // crop_mask 需要模型坐标
        filterBoxes_by_nms.push_back(x1);
        filterBoxes_by_nms.push_back(y1);
        filterBoxes_by_nms.push_back(x2);
        filterBoxes_by_nms.push_back(y2);
        cls_id.push_back(classId[n]);

        for (int k = 0; k < PROTO_CHANNEL; k++)
            filterSegments_by_nms.push_back(filterSegments[n * PROTO_CHANNEL + k]);

        od_results->results[last_count].box.left =
            box_reverse(x1, model_in_width, letter_box->x_pad, letter_box->scale);
        od_results->results[last_count].box.top =
            box_reverse(y1, model_in_height, letter_box->y_pad, letter_box->scale);
        od_results->results[last_count].box.right =
            box_reverse(x2, model_in_width, letter_box->x_pad, letter_box->scale);
        od_results->results[last_count].box.bottom =
            box_reverse(y2, model_in_height, letter_box->y_pad, letter_box->scale);
        od_results->results[last_count].prop = objProbs[i];
        od_results->results[last_count].cls_id = classId[n];
        last_count++;
    }

    od_results->count = last_count;
    const int boxes_num = last_count;
    if (boxes_num <= 0)
    {
        free(proto);
        return 0;
    }

    uint8_t *matmul_out =
        (uint8_t *)malloc(boxes_num * PROTO_HEIGHT * PROTO_WEIGHT * sizeof(uint8_t));
    uint8_t *seg_mask =
        (uint8_t *)malloc(boxes_num * model_in_height * model_in_width * sizeof(uint8_t));
    uint8_t *all_mask_in_one =
        (uint8_t *)malloc(model_in_height * model_in_width * sizeof(uint8_t));
    if (!matmul_out || !seg_mask || !all_mask_in_one)
    {
        printf("malloc mask buffers failed\n");
        free(matmul_out);
        free(seg_mask);
        free(all_mask_in_one);
        free(proto);
        return -1;
    }

    matmul_by_cpu_uint8(filterSegments_by_nms, proto, matmul_out,
                        boxes_num, PROTO_CHANNEL, PROTO_HEIGHT * PROTO_WEIGHT);
    resize_by_opencv_uint8(matmul_out, PROTO_WEIGHT, PROTO_HEIGHT, boxes_num,
                           seg_mask, model_in_width, model_in_height);

    memset(all_mask_in_one, 0, model_in_height * model_in_width * sizeof(uint8_t));
    crop_mask_uint8(seg_mask, all_mask_in_one, filterBoxes_by_nms.data(),
                    boxes_num, cls_id.data(), model_in_height, model_in_width);

    const int cropped_height = model_in_height - letter_box->y_pad * 2;
    const int cropped_width = model_in_width - letter_box->x_pad * 2;
    const int ori_in_height = app_ctx->input_image_height;
    const int ori_in_width = app_ctx->input_image_width;
    uint8_t *cropped_seg_mask =
        (uint8_t *)malloc(cropped_height * cropped_width * sizeof(uint8_t));
    uint8_t *real_seg_mask =
        (uint8_t *)malloc(ori_in_height * ori_in_width * sizeof(uint8_t));
    if (!cropped_seg_mask || !real_seg_mask)
    {
        printf("malloc seg_reverse buffers failed\n");
        free(cropped_seg_mask);
        free(real_seg_mask);
        free(all_mask_in_one);
        free(seg_mask);
        free(matmul_out);
        free(proto);
        return -1;
    }

    seg_reverse(all_mask_in_one, cropped_seg_mask, real_seg_mask,
                model_in_height, model_in_width,
                cropped_height, cropped_width,
                ori_in_height, ori_in_width,
                letter_box->y_pad, letter_box->x_pad);

    // 合并 mask 放在 [0]（与 OfflineVis / example 一致）
    od_results->results_seg[0].seg_mask = real_seg_mask;

    free(cropped_seg_mask);
    free(all_mask_in_one);
    free(seg_mask);
    free(matmul_out);
    free(proto);
    return 0;
}

int init_post_process()
{
    int ret = 0;
    ret = loadLabelName(LABEL_NALE_TXT_PATH, labels);
    if (ret < 0)
    {
        printf("Load %s failed!\n", LABEL_NALE_TXT_PATH);
        return -1;
    }
    return 0;
}

char *coco_cls_to_name(int cls_id)
{

    if (cls_id >= OBJ_CLASS_NUM)
    {
        return (char *)"null";
    }

    if (labels[cls_id])
    {
        return labels[cls_id];
    }

    return (char *)"null";
}

void deinit_post_process()
{
    for (int i = 0; i < OBJ_CLASS_NUM; i++)
    {
        {
            free(labels[i]);
            labels[i] = nullptr;
        }
    }
}

// void extract_seg_mask_contours(object_detect_result_list &od_results,
//                                int target_index,
//                                int width, int height,
//                                std::vector<std::vector<cv::Point>> &out_contours)
// {
//     if (od_results.count <= target_index)
//         return;

//     uint8_t *seg_mask = od_results.results_seg[target_index].seg_mask;
//     if (!seg_mask)
//         return;

//     // -----------------------------
//     // 1️⃣ seg_mask → cv::Mat
//     // -----------------------------
//     cv::Mat mask(height, width, CV_8UC1, seg_mask);

//     // 二值化（前景 = 非零）
//     cv::Mat bin_mask;
//     cv::threshold(mask, bin_mask, 0, 255, cv::THRESH_BINARY);

//     // -----------------------------
//     // 2️⃣ 提取轮廓
//     // -----------------------------
//     std::vector<std::vector<cv::Point>> contours;
//     std::vector<cv::Vec4i> hierarchy;
//     cv::findContours(
//         bin_mask,
//         contours,
//         hierarchy,
//         cv::RETR_EXTERNAL,      // 只提取最外层闭合轮廓
//         cv::CHAIN_APPROX_SIMPLE // 压缩连续点
//     );

//     // -----------------------------
//     // 3️⃣ 可选轮廓简化
//     // -----------------------------
//     out_contours.clear();
//     for (const auto &cnt : contours)
//     {
//         std::vector<cv::Point> approx;
//         cv::approxPolyDP(cnt, approx, 2.0, true); // 像素精度 2
//         out_contours.push_back(approx);
//     }

//     // -----------------------------
//     // 4️⃣ 释放 mask
//     // -----------------------------
//     free(seg_mask);
//     od_results.results_seg[target_index].seg_mask = nullptr;
// }

bool keepLargestMaskComponentInplace(
    uint8_t *seg_mask,
    int width,
    int height,
    int min_area)
{
    if (!seg_mask || width <= 1 || height <= 1)
        return false;

    cv::Mat mask(height, width, CV_8UC1, seg_mask);
    cv::Mat bin_mask;
    cv::threshold(mask, bin_mask, 0, 255, cv::THRESH_BINARY);

    // 不做开闭运算：只按连通域去掉对角飞点，保留主体边缘
    cv::Mat labels, stats, centroids;
    const int n_labels =
        cv::connectedComponentsWithStats(bin_mask, labels, stats, centroids, 8, CV_32S);
    if (n_labels <= 1)
    {
        memset(seg_mask, 0, static_cast<size_t>(width) * static_cast<size_t>(height));
        return false;
    }

    int best_label = 1;
    int best_area = stats.at<int>(1, cv::CC_STAT_AREA);
    for (int lb = 2; lb < n_labels; ++lb)
    {
        const int a = stats.at<int>(lb, cv::CC_STAT_AREA);
        if (a > best_area)
        {
            best_area = a;
            best_label = lb;
        }
    }
    if (best_area < std::max(1, min_area))
    {
        memset(seg_mask, 0, static_cast<size_t>(width) * static_cast<size_t>(height));
        return false;
    }

    // 相对主体过小的碎片一律丢掉（例如主体对面底角飞点）
    cv::Mat clean = cv::Mat::zeros(bin_mask.size(), CV_8UC1);
    int kept = 0;
    for (int lb = 1; lb < n_labels; ++lb)
    {
        const int a = stats.at<int>(lb, cv::CC_STAT_AREA);
        // 只保留最大块；若还有接近主体的大块（>=35%），一并保留
        const bool is_main = (lb == best_label);
        const bool is_large_secondary =
            (a >= static_cast<int>(0.35f * static_cast<float>(best_area)));
        if (!is_main && !is_large_secondary)
            continue;
        clean.setTo(255, labels == lb);
        ++kept;
    }
    memcpy(seg_mask, clean.data, static_cast<size_t>(width) * static_cast<size_t>(height));

    printf("[glass] keep-largest-cc: components=%d kept=%d main_area=%d\n",
           n_labels - 1, kept, best_area);
    return kept > 0;
}

void filterSmallMarkBlobsInBoxes(
    uint8_t *seg_mask,
    int width,
    int height,
    const object_detect_result_list &od_results,
    int min_area,
    float keep_ratio)
{
    if (!seg_mask || width <= 1 || height <= 1 || od_results.count <= 0)
        return;

    cv::Mat full(height, width, CV_8UC1, seg_mask);

    for (int i = 0; i < od_results.count; ++i)
    {
        const image_rect_t &box = od_results.results[i].box;
        const int x1 = std::max(0, box.left);
        const int y1 = std::max(0, box.top);
        const int x2 = std::min(width, box.right);
        const int y2 = std::min(height, box.bottom);
        if (x2 - x1 <= 1 || y2 - y1 <= 1)
            continue;

        const cv::Rect roi(x1, y1, x2 - x1, y2 - y1);
        cv::Mat roi_mask = full(roi).clone();

        cv::Mat bin;
        cv::threshold(roi_mask, bin, 0, 255, cv::THRESH_BINARY);

        cv::Mat labels, stats, centroids;
        const int n_labels =
            cv::connectedComponentsWithStats(bin, labels, stats, centroids, 8, CV_32S);
        if (n_labels <= 1)
        {
            full(roi).setTo(0);
            continue;
        }

        int best_label = 1;
        int best_area = stats.at<int>(1, cv::CC_STAT_AREA);
        for (int lb = 2; lb < n_labels; ++lb)
        {
            const int a = stats.at<int>(lb, cv::CC_STAT_AREA);
            if (a > best_area)
            {
                best_area = a;
                best_label = lb;
            }
        }

        if (best_area < std::max(1, min_area))
        {
            full(roi).setTo(0);
            continue;
        }

        cv::Mat keep_bin = cv::Mat::zeros(bin.size(), CV_8UC1);
        int kept = 0;
        for (int lb = 1; lb < n_labels; ++lb)
        {
            const int a = stats.at<int>(lb, cv::CC_STAT_AREA);
            const bool is_main = (lb == best_label);
            const bool is_large_secondary =
                (a >= static_cast<int>(keep_ratio * static_cast<float>(best_area)));
            if (!is_main && !is_large_secondary)
                continue;
            keep_bin.setTo(255, labels == lb);
            ++kept;
        }

        cv::Mat cleaned = cv::Mat::zeros(roi_mask.size(), CV_8UC1);
        roi_mask.copyTo(cleaned, keep_bin);
        cleaned.copyTo(full(roi));

        printf("[glass] box%d: cc=%d kept=%d main_area=%d (drop small blobs)\n",
               i, n_labels - 1, kept, best_area);
    }
}

void extract_seg_mask_contours(
    object_segment_result *seg, // 只操作单个目标的 seg_mask
    int width,
    int height,
    std::vector<std::vector<cv::Point>> &out_contours)
{
    if (!seg || !seg->seg_mask)
        return;

    // -----------------------------
    // 1️⃣ seg_mask → cv::Mat
    // -----------------------------
    cv::Mat mask(height, width, CV_8UC1, seg->seg_mask);

    // 二值化（前景 = 非零）
    cv::Mat bin_mask;
    cv::threshold(mask, bin_mask, 0, 255, cv::THRESH_BINARY);

    // -----------------------------
    // 2️⃣ 提取轮廓
    // -----------------------------
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(
        bin_mask,
        contours,
        hierarchy,
        cv::RETR_EXTERNAL,    // 只提取最外层闭合轮廓
        cv::CHAIN_APPROX_NONE // 保留完整边缘点，避免 approx 改变形状
    );

    // -----------------------------
    // 3️⃣ 直接输出原始轮廓（不做多边形逼近）
    // -----------------------------
    out_contours = std::move(contours);

    // 统计总点数并打印
    // -----------------------------
    int total_points = 0;
    for (const auto &cnt : out_contours)
    {
        total_points += static_cast<int>(cnt.size());
    }
    AI_SEG_MASK_PRINTF("extract_seg_mask_contours: total contours = %zu, total points = %d\n",
           out_contours.size(), total_points);

    // -----------------------------
    // 4️⃣ 释放 mask
    // -----------------------------
    free(seg->seg_mask);
    seg->seg_mask = nullptr;
}

// 对mark区域边缘，做移动平滑，减弱mark检测边缘的锯齿型抖动。
void smoothContour(
    const std::vector<cv::Point> &input,
    std::vector<cv::Point> &output,
    int win)
{
    output.clear();
    int n = input.size();
    if (n < win)
    {
        output = input;
        return;
    }

    for (int i = 0; i < n; ++i)
    {
        int count = 0;
        float sx = 0, sy = 0;
        for (int k = -win / 2; k <= win / 2; ++k)
        {
            int idx = (i + k + n) % n; // 闭合轮廓
            sx += input[idx].x;
            sy += input[idx].y;
            count++;
        }
        output.emplace_back(
            static_cast<int>(sx / count),
            static_cast<int>(sy / count));
    }
}

void smoothContourOuterOnly(
    const std::vector<cv::Point> &input,
    std::vector<cv::Point> &output,
    float smooth_factor) // smooth_factor: 平滑强度
{
    output.clear();

    int n = input.size();

    if (n < 3)
    {
        output = input;
        return;
    }

    output.reserve(n);

    for (int i = 0; i < n; ++i)
    {
        const auto &prev =
            input[(i - 1 + n) % n];

        const auto &curr =
            input[i];

        const auto &next =
            input[(i + 1) % n];

        // ============================================
        // 邻域均值
        // ============================================

        float avg_x =
            (prev.x + next.x) * 0.5f;

        float avg_y =
            (prev.y + next.y) * 0.5f;

        // ============================================
        // 当前点到均值方向
        // ============================================

        float dx =
            curr.x - avg_x;

        float dy =
            curr.y - avg_y;

        // ============================================
        // 只轻微平滑
        // 保留外轮廓
        // ============================================

        float new_x =
            curr.x * (1.0f - smooth_factor) +
            (avg_x + dx) * smooth_factor;

        float new_y =
            curr.y * (1.0f - smooth_factor) +
            (avg_y + dy) * smooth_factor;

        output.emplace_back(
            static_cast<int>(std::round(new_x)),
            static_cast<int>(std::round(new_y)));
    }
}

float applyDistancePolyfit(float raw_z, const ConfigInfo &config)
{
    // 先按远端缩放，再做二次多项式校正：y = w0*x^2 + w1*x + w2
    const float scaled = config.camera_z_axle_top_resize_rate * raw_z;
    return config.camera_z_axle_polyfit_w0 * scaled * scaled +
           config.camera_z_axle_polyfit_w1 * scaled +
           config.camera_z_axle_polyfit_w2;
}

static inline float estimateDistance(float x, ConfigInfo &config)
{
    return applyDistancePolyfit(x, config);
}

static inline bool isValidDepth(float z)
{
    return std::isfinite(z) && z > 0.0f;
}

void releaseDetectEdgePoints(object_detect_result *det)
{
    if (!det)
        return;
    if (det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates)
    {
        free(det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates);
        det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates = nullptr;
        det->camera_coordinates.add_edge_point_num = 0;
    }
}

bool extractBBoxBottomLine(
    const image_rect_t &box,
    int sample_num,
    std::vector<cv::Point> &bottom_line_px)
{
    bottom_line_px.clear();

    const int left = box.left;
    const int right = box.right;
    const int bottom = box.bottom;
    if (right - left < 1)
        return false;

    const int n = std::max(2, sample_num);
    bottom_line_px.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
    {
        const float t = static_cast<float>(i) / static_cast<float>(n - 1);
        const int x = static_cast<int>(std::round(left + t * (right - left)));
        bottom_line_px.emplace_back(x, bottom);
    }
    return bottom_line_px.size() >= 2;
}

static int medianYOfLine(const std::vector<cv::Point> &line)
{
    if (line.empty())
        return 0;
    std::vector<int> ys;
    ys.reserve(line.size());
    for (const auto &p : line)
        ys.push_back(p.y);
    const size_t mid = ys.size() / 2;
    std::nth_element(ys.begin(), ys.begin() + static_cast<long>(mid), ys.end());
    return ys[mid];
}

bool stabilizeGlassBottomLineTemporal(
    std::vector<cv::Point> &bottom_line_px,
    const image_rect_t &box,
    const std::vector<cv::Point> *prev_line,
    const image_rect_t *prev_box,
    int max_median_jump_px,
    bool hold_on_flyer,
    float *out_jump_px)
{
    if (out_jump_px)
        *out_jump_px = 0.f;
    if (bottom_line_px.size() < 2)
        return false;
    if (!prev_line || prev_line->size() < 2)
        return true; // 无历史，直接接受

    // 框中心差过大：更像换了目标，不按飞帧处理，允许切换
    if (prev_box)
    {
        const float cx0 = 0.5f * (prev_box->left + prev_box->right);
        const float cx1 = 0.5f * (box.left + box.right);
        const float bw = std::max(1.0f, static_cast<float>(box.right - box.left));
        if (std::fabs(cx1 - cx0) > 0.6f * bw)
            return true;
    }

    const int y_cur = medianYOfLine(bottom_line_px);
    const int y_prev = medianYOfLine(*prev_line);
    const float jump = static_cast<float>(std::abs(y_cur - y_prev));
    if (out_jump_px)
        *out_jump_px = jump;

    const int jump_th = std::max(1, max_median_jump_px);
    if (jump <= static_cast<float>(jump_th))
        return true;

    // 飞帧：端点 y 也一起核对，避免误杀缓慢漂移（中位跳但端点稳则放宽）
    const int dy_l = std::abs(bottom_line_px.front().y - prev_line->front().y);
    const int dy_r = std::abs(bottom_line_px.back().y - prev_line->back().y);
    if (dy_l <= jump_th && dy_r <= jump_th && jump < 1.5f * jump_th)
        return true;

    printf("[glass] bottom-line flyer: median_jump=%.1fpx th=%d (cur_y=%d prev_y=%d) hold=%d\n",
           jump, jump_th, y_cur, y_prev, hold_on_flyer ? 1 : 0);

    if (hold_on_flyer)
    {
        bottom_line_px = *prev_line;
        return true;
    }
    return false;
}

bool extractGlassBottomContactLine(
    const std::vector<std::vector<cv::Point>> &contours,
    int sample_step_px,
    std::vector<cv::Point> &bottom_line_px)
{
    bottom_line_px.clear();
    if (contours.empty())
        return false;

    const int step = std::max(1, sample_step_px);

    // 按列取最大 y：玻璃底端轮廓（接地线的像素表达）
    std::map<int, int> col_max_y;
    for (const auto &cnt : contours)
    {
        for (const auto &p : cnt)
        {
            auto it = col_max_y.find(p.x);
            if (it == col_max_y.end() || p.y > it->second)
                col_max_y[p.x] = p.y;
        }
    }

    if (col_max_y.size() < 2)
        return false;

    int idx = 0;
    for (const auto &kv : col_max_y)
    {
        if ((idx++ % step) != 0 && kv.first != col_max_y.rbegin()->first)
            continue;
        bottom_line_px.emplace_back(kv.first, kv.second);
    }

    // 保证至少两端点
    if (bottom_line_px.size() < 2)
    {
        bottom_line_px.clear();
        bottom_line_px.emplace_back(col_max_y.begin()->first, col_max_y.begin()->second);
        bottom_line_px.emplace_back(col_max_y.rbegin()->first, col_max_y.rbegin()->second);
    }

    return bottom_line_px.size() >= 2;
}

static void medianFilter1D(std::vector<int> &vals, int k)
{
    if (vals.empty())
        return;
    k = std::max(1, k);
    if ((k % 2) == 0)
        k += 1;
    const int r = k / 2;
    std::vector<int> src = vals;
    for (size_t i = 0; i < src.size(); ++i)
    {
        std::vector<int> win;
        win.reserve(static_cast<size_t>(k));
        for (int d = -r; d <= r; ++d)
        {
            int j = static_cast<int>(i) + d;
            if (j < 0)
                j = 0;
            if (j >= static_cast<int>(src.size()))
                j = static_cast<int>(src.size()) - 1;
            win.push_back(src[static_cast<size_t>(j)]);
        }
        std::nth_element(win.begin(), win.begin() + r, win.end());
        vals[i] = win[static_cast<size_t>(r)];
    }
}

// 从凸包中取出“下边缘链”（从最左到最右、走 y 更大的那条路径）
static bool extractLowerHullChain(
    const std::vector<cv::Point> &hull,
    std::vector<cv::Point> &lower_chain)
{
    lower_chain.clear();
    if (hull.size() < 2)
        return false;

    int i_left = 0;
    int i_right = 0;
    for (int i = 1; i < static_cast<int>(hull.size()); ++i)
    {
        if (hull[i].x < hull[i_left].x ||
            (hull[i].x == hull[i_left].x && hull[i].y > hull[i_left].y))
            i_left = i;
        if (hull[i].x > hull[i_right].x ||
            (hull[i].x == hull[i_right].x && hull[i].y > hull[i_right].y))
            i_right = i;
    }

    const int n = static_cast<int>(hull.size());
    auto walk = [&](int step) {
        std::vector<cv::Point> path;
        int i = i_left;
        path.push_back(hull[i]);
        while (i != i_right)
        {
            i = (i + step + n) % n;
            path.push_back(hull[i]);
            if (static_cast<int>(path.size()) > n + 1)
                break;
        }
        return path;
    };

    std::vector<cv::Point> path_a = walk(+1);
    std::vector<cv::Point> path_b = walk(-1);

    auto mean_y = [](const std::vector<cv::Point> &p) {
        double s = 0;
        for (const auto &q : p)
            s += q.y;
        return p.empty() ? 0.0 : s / static_cast<double>(p.size());
    };

    // 图像 y 向下增大：下边缘 = 平均 y 更大的那条链
    lower_chain = (mean_y(path_a) >= mean_y(path_b)) ? std::move(path_a) : std::move(path_b);
    return lower_chain.size() >= 2;
}

bool extractStableGlassBottomLineFromMask(
    const uint8_t *seg_mask,
    int width,
    int height,
    const image_rect_t &box,
    int sample_step_px,
    int median_k,
    bool fit_straight_line,
    int fit_sample_num,
    int overlap_tol_px,
    std::vector<cv::Point> &bottom_line_px)
{
    // OfflineVis 融合版：Huber 拟合 ∩ mask 下沿最长重合段，截断到框内
    bottom_line_px.clear();
    if (!seg_mask || width <= 1 || height <= 1)
        return false;

    const int left = std::max(0, std::min(box.left, width - 1));
    const int right = std::max(0, std::min(box.right, width - 1));
    const int top = std::max(0, std::min(box.top, height - 1));
    const int bottom = std::max(0, std::min(box.bottom, height - 1));
    const int roi_w = right - left + 1;
    const int roi_h = bottom - top + 1;
    if (roi_w < 3 || roi_h < 3)
        return false;

    cv::Mat full(height, width, CV_8UC1, const_cast<uint8_t *>(seg_mask));
    const cv::Rect roi(left, top, roi_w, roi_h);
    cv::Mat roi_mask;
    cv::threshold(full(roi), roi_mask, 0, 255, cv::THRESH_BINARY);

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    cv::morphologyEx(roi_mask, roi_mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(roi_mask, roi_mask, cv::MORPH_CLOSE, kernel);

    cv::Mat labels, stats, centroids;
    const int n_labels =
        cv::connectedComponentsWithStats(roi_mask, labels, stats, centroids, 8, CV_32S);
    if (n_labels <= 1)
        return false;

    int best_label = 1;
    int best_area = stats.at<int>(1, cv::CC_STAT_AREA);
    for (int lb = 2; lb < n_labels; ++lb)
    {
        const int a = stats.at<int>(lb, cv::CC_STAT_AREA);
        if (a > best_area)
        {
            best_area = a;
            best_label = lb;
        }
    }

    const double box_area = static_cast<double>(roi_w) * static_cast<double>(roi_h);
    const double fill_ratio = static_cast<double>(best_area) / (box_area + 1e-6);
    if (best_area < 80 || fill_ratio < 0.03)
    {
        printf("[glass] mask-bottom reject: area=%d fill=%.3f\n", best_area, fill_ratio);
        return false;
    }

    cv::Mat clean = cv::Mat::zeros(roi_mask.size(), CV_8UC1);
    clean.setTo(255, labels == best_label);

    const int step = std::max(1, sample_step_px);
    std::vector<int> xs;
    std::vector<int> ys;
    xs.reserve(static_cast<size_t>(roi_w / step + 2));
    ys.reserve(static_cast<size_t>(roi_w / step + 2));

    int expected_cols = 0;
    for (int x = 0; x < roi_w; x += step)
    {
        ++expected_cols;
        int found_y = -1;
        for (int y = roi_h - 1; y >= 0; --y)
        {
            if (clean.at<uint8_t>(y, x) > 0)
            {
                found_y = y;
                break;
            }
        }
        if (found_y < 0)
            continue;
        xs.push_back(left + x);
        ys.push_back(top + found_y);
    }

    const float hit_ratio =
        expected_cols > 0
            ? static_cast<float>(xs.size()) / static_cast<float>(expected_cols)
            : 0.0f;
    if (xs.size() < 2 || hit_ratio < 0.35f)
    {
        printf("[glass] mask-bottom reject: hits=%zu/%d ratio=%.2f\n",
               xs.size(), expected_cols, hit_ratio);
        return false;
    }

    medianFilter1D(ys, std::min(std::max(1, median_k), 7));

    std::vector<cv::Point> raw_line;
    raw_line.reserve(xs.size());
    int y_min = ys.front();
    int y_max = ys.front();
    int stick_cnt = 0;
    for (size_t i = 0; i < xs.size(); ++i)
    {
        raw_line.emplace_back(xs[i], ys[i]);
        y_min = std::min(y_min, ys[i]);
        y_max = std::max(y_max, ys[i]);
        if (ys[i] >= bottom - 1)
            ++stick_cnt;
    }
    const float stick_ratio =
        static_cast<float>(stick_cnt) / static_cast<float>(raw_line.size());
    if (stick_ratio > 0.90f && (y_max - y_min) <= 2)
    {
        printf("[glass] mask-bottom reject: stick=%.2f y_span=%d\n",
               stick_ratio, y_max - y_min);
        return false;
    }

    auto maskBottomAtX = [&](int x_img) -> int {
        const int lx = x_img - left;
        if (lx < 0 || lx >= roi_w)
            return -1;
        for (int y = roi_h - 1; y >= 0; --y)
        {
            if (clean.at<uint8_t>(y, lx) > 0)
                return top + y;
        }
        return -1;
    };

    const int overlap_tol = std::max(1, overlap_tol_px);
    float fit_x0 = 0.f, fit_y0 = 0.f, fit_vx = 1.f, fit_vy = 0.f;
    bool have_fit = false;

    if (fit_straight_line && raw_line.size() >= 3)
    {
        std::vector<cv::Point2f> pts;
        pts.reserve(raw_line.size());
        for (const auto &p : raw_line)
            pts.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));

        cv::Vec4f line;
        cv::fitLine(pts, line, cv::DIST_HUBER, 0, 0.01, 0.01);
        if (std::fabs(line[0]) > 1e-6f)
        {
            fit_vx = line[0];
            fit_vy = line[1];
            fit_x0 = line[2];
            fit_y0 = line[3];
            have_fit = true;
        }
    }

    auto yFitAtX = [&](int x) -> int {
        if (!have_fit)
            return -1;
        const float y = fit_y0 + (static_cast<float>(x) - fit_x0) * (fit_vy / fit_vx);
        return static_cast<int>(std::round(y));
    };

    const int x_lo = std::max(left, xs.front());
    const int x_hi = std::min(right, xs.back());
    std::vector<int> sample_xs;
    std::vector<char> overlap;
    std::vector<int> y_fit_s;

    for (int x = x_lo; x <= x_hi; x += step)
    {
        const int y_mask = maskBottomAtX(x);
        if (y_mask < 0)
        {
            sample_xs.push_back(x);
            overlap.push_back(0);
            y_fit_s.push_back(0);
            continue;
        }
        int y_fit = have_fit ? yFitAtX(x) : y_mask;
        y_fit = std::max(top, std::min(y_fit, bottom));
        sample_xs.push_back(x);
        y_fit_s.push_back(y_fit);
        overlap.push_back(std::abs(y_fit - y_mask) <= overlap_tol ? 1 : 0);
    }

    int best_s = -1, best_e = -1, best_len = 0;
    int run_s = -1;
    for (int i = 0; i <= static_cast<int>(overlap.size()); ++i)
    {
        const bool on = (i < static_cast<int>(overlap.size()) && overlap[static_cast<size_t>(i)]);
        if (on && run_s < 0)
            run_s = i;
        if (!on && run_s >= 0)
        {
            const int len = i - run_s;
            if (len > best_len)
            {
                best_len = len;
                best_s = run_s;
                best_e = i - 1;
            }
            run_s = -1;
        }
    }

    if (best_len >= 2 && best_s >= 0)
    {
        for (int i = best_s; i <= best_e; ++i)
        {
            const int xi = std::max(left, std::min(sample_xs[static_cast<size_t>(i)], right));
            const int yi = std::max(top, std::min(y_fit_s[static_cast<size_t>(i)], bottom));
            if (bottom_line_px.empty() ||
                bottom_line_px.back().x != xi ||
                bottom_line_px.back().y != yi)
            {
                bottom_line_px.emplace_back(xi, yi);
            }
        }
        printf("[glass] bottom-line(fuse): raw=%zu overlap_run=%d x=[%d,%d] tol=%d "
               "y=[%d,%d] stick=%.2f hit=%.2f fit=%d slope=%.3f\n",
               raw_line.size(), best_len,
               sample_xs[static_cast<size_t>(best_s)],
               sample_xs[static_cast<size_t>(best_e)],
               overlap_tol, y_min, y_max, stick_ratio, hit_ratio,
               have_fit ? 1 : 0,
               have_fit ? (fit_vy / fit_vx) : 0.0f);
        return bottom_line_px.size() >= 2;
    }

    if (have_fit)
    {
        const int n = std::max(2, fit_sample_num);
        const float x0f = static_cast<float>(x_lo);
        const float x1f = static_cast<float>(x_hi);
        for (int i = 0; i < n; ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(n - 1);
            const float x = x0f + t * (x1f - x0f);
            int xi = static_cast<int>(std::round(x));
            int yi = yFitAtX(xi);
            xi = std::max(left, std::min(xi, right));
            yi = std::max(top, std::min(yi, bottom));
            bottom_line_px.emplace_back(xi, yi);
        }
        printf("[glass] bottom-line(fit-clamp): pts=%zu x=[%d,%d]\n",
               bottom_line_px.size(), x_lo, x_hi);
        return bottom_line_px.size() >= 2;
    }

    for (size_t i = 0; i < raw_line.size(); ++i)
    {
        cv::Point p = raw_line[i];
        p.x = std::max(left, std::min(p.x, right));
        p.y = std::max(top, std::min(p.y, bottom));
        bottom_line_px.push_back(p);
    }
    printf("[glass] bottom-line(raw-clamp): pts=%zu\n", bottom_line_px.size());
    return bottom_line_px.size() >= 2;
}

bool isGlassBottomGroundContact(const image_rect_t &box, int image_height, float floating_gap_ratio)
{
    if (image_height <= 1)
        return true;

    const float gap_ratio =
        static_cast<float>(image_height - box.bottom) / static_cast<float>(image_height);

    // 框底离图像底较远 → 更像悬空窗；贴近图像底 → 接地门
    return gap_ratio <= floating_gap_ratio;
}

bool sanitizeGlassBottomLineXYZ(
    const std::vector<CameraCoordinate> &raw_xyz,
    const ConfigInfo &config,
    std::vector<CameraCoordinate> &out_xyz,
    float *line_width_m,
    float *nearest_distance_m)
{
    out_xyz.clear();
    if (line_width_m)
        *line_width_m = -1.0f;
    if (nearest_distance_m)
        *nearest_distance_m = -1.0f;

    if (raw_xyz.size() < 2)
        return false;

    const float z_min = std::max(0.05f, config.min_detect_distance_m * 0.5f);
    // 校正前先用稍宽阈值剔近地平线飞点；校正后再按业务阈值过滤
    const float raw_z_max = std::max(config.max_detect_distance_m * 3.0f, 12.0f);

    std::vector<CameraCoordinate> filtered;
    filtered.reserve(raw_xyz.size());
    for (const auto &p : raw_xyz)
    {
        if (!std::isfinite(p.X) || !std::isfinite(p.Z))
            continue;
        if (p.Z < z_min || p.Z > raw_z_max)
            continue;

        CameraCoordinate q = p;
        q.Z = applyDistancePolyfit(p.Z, config);
        if (!isValidDepth(q.Z))
            continue;
        if (q.Z < config.min_detect_distance_m * 0.5f ||
            q.Z > config.max_detect_distance_m * 1.5f)
        {
            continue;
        }
        filtered.push_back(q);
    }

    if (filtered.size() < 2)
    {
        printf("[glass] sanitize fail: raw=%zu kept=%zu\n",
               raw_xyz.size(), filtered.size());
        return false;
    }

    // 剔除相对邻域跳变过大的点（近地平线噪声）
    out_xyz.reserve(filtered.size());
    out_xyz.push_back(filtered.front());
    for (size_t i = 1; i < filtered.size(); ++i)
    {
        const auto &prev = out_xyz.back();
        const auto &cur = filtered[i];
        const float dz = std::fabs(cur.Z - prev.Z);
        const float dx = std::fabs(cur.X - prev.X);
        // 相邻采样点深度突变超过 2m 且横向变化不大，视为飞点
        if (dz > 2.0f && dx < 0.5f)
            continue;
        out_xyz.push_back(cur);
    }

    if (out_xyz.size() < 2)
        return false;

    const float width = calcBottomLineWidth(out_xyz);
    float nearest = std::numeric_limits<float>::max();
    for (const auto &p : out_xyz)
    {
        if (p.Z < nearest)
            nearest = p.Z;
    }

    if (line_width_m)
        *line_width_m = width;
    if (nearest_distance_m)
        *nearest_distance_m = nearest;
    return width > 0.0f && nearest < std::numeric_limits<float>::max() * 0.5f;
}

float getNearestDetectDistance(const ObjectCameraDetectResult &one)
{
    float nearest = std::numeric_limits<float>::max();
    bool found = false;

    auto consider = [&](float z) {
        if (!isValidDepth(z))
            return;
        if (z < nearest)
        {
            nearest = z;
            found = true;
        }
    };

    // 语义建图线：只用底边三维点
    for (const auto &pt : one.add_edge_point_single_pixel_camera_coordinates)
        consider(pt.Z);

    if (!found)
    {
        for (const auto &pt : one.coords)
            consider(pt.Z);
    }

    return found ? nearest : -1.0f;
}

bool isGlassObstacleValid(const ObjectCameraDetectResult &one,
                          const ConfigInfo &config,
                          float *nearest_distance_m)
{
    const size_t edge_num = one.add_edge_point_single_pixel_camera_coordinates.size();
    if (static_cast<int>(edge_num) < config.min_edge_points)
    {
        printf("[filter] reject: edge_points=%zu < min=%d\n",
               edge_num, config.min_edge_points);
        return false;
    }

    const float nearest = getNearestDetectDistance(one);
    if (nearest_distance_m)
        *nearest_distance_m = nearest;

    if (nearest < 0.0f)
    {
        printf("[filter] reject: no valid bottom-line depth\n");
        return false;
    }

    if (nearest > config.max_detect_distance_m)
    {
        printf("[filter] reject: nearest=%.3fm > max=%.3fm\n",
               nearest, config.max_detect_distance_m);
        return false;
    }

    if (nearest < config.min_detect_distance_m)
    {
        printf("[filter] reject: nearest=%.3fm < min=%.3fm\n",
               nearest, config.min_detect_distance_m);
        return false;
    }

    ObjectSize3D size{};
    if (!calcObjectSizeByAverage(one, size))
    {
        printf("[filter] reject: invalid bottom-line width\n");
        return false;
    }
    const float object_width = size.width;

    if (object_width < config.min_object_width_m || object_width > config.max_object_width_m)
    {
        printf("[filter] reject: width=%.3fm not in [%.3f, %.3f]\n",
               object_width, config.min_object_width_m, config.max_object_width_m);
        return false;
    }

    const int bw = one.target_box.right - one.target_box.left;
    const int bh = one.target_box.bottom - one.target_box.top;
    if (bw <= 2 || bh <= 2)
    {
        printf("[filter] reject: invalid bbox %dx%d\n", bw, bh);
        return false;
    }

    // 高度：针孔近似 H ≈ bh * Z / fy（滤掉过矮小误检）
    if (config.camera_fy <= 1e-3f)
    {
        printf("[filter] reject: invalid camera_fy=%.6f\n", config.camera_fy);
        return false;
    }
    const float object_height =
        static_cast<float>(bh) * nearest / config.camera_fy;
    if (object_height < config.min_object_height_m)
    {
        printf("[filter] reject: height=%.3fm < min=%.3fm (bh=%d, Z=%.3f)\n",
               object_height, config.min_object_height_m, bh, nearest);
        return false;
    }

    printf("[filter] keep: nearest=%.3fm width=%.3fm height=%.3fm prop=%.3f\n",
           nearest, object_width, object_height, one.prop);
    return true;
}

// =========================
// 将 object_detect_result 填充到 ObjectCameraDetectResult
// =========================
void fillCameraDetectResult(
    const object_detect_result *det,
    ObjectCameraDetectResult &one,
    ConfigInfo &config)
{
    // printf("enter Filling camera detect result for one object...\n");
    // printf("edge ptr = %p, num = %d\n",
    //    det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates,
    //    det->camera_coordinates.add_edge_point_num);

    // ---------- 1. 类别 & 置信度 ----------
    one.prop = det->prop;
    one.cls_id = config.BASE_AREA;

    // printf("det->box.top = %d\n", det->box.top);
    // printf("det->box.bottom = %d\n", det->box.bottom);
    // printf("det->box.left = %d\n", det->box.left);
    // printf("det->box.right = %d\n", det->box.right);
    // ---------- 2. 四个角点 ----------
    one.coords.clear();
    one.coords.resize(4);

    one.coords[0].X = det->camera_coordinates.left_top.X;
    one.coords[0].Y = det->camera_coordinates.left_top.Y;
    one.coords[0].Z = estimateDistance(det->camera_coordinates.left_top.Z, config);

    one.coords[1].X = det->camera_coordinates.right_top.X;
    one.coords[1].Y = det->camera_coordinates.right_top.Y;
    one.coords[1].Z = estimateDistance(det->camera_coordinates.right_top.Z, config);

    one.coords[2].X = det->camera_coordinates.right_bottom.X;
    one.coords[2].Y = det->camera_coordinates.right_bottom.Y;
    one.coords[2].Z = estimateDistance(det->camera_coordinates.right_bottom.Z, config);

    one.coords[3].X = det->camera_coordinates.left_bottom.X;
    one.coords[3].Y = det->camera_coordinates.left_bottom.Y;
    one.coords[3].Z = estimateDistance(det->camera_coordinates.left_bottom.Z, config);

    // ---------- 3. 目标框 ----------
    one.target_box.top = det->box.top;
    one.target_box.bottom = det->box.bottom;
    one.target_box.left = det->box.left;
    one.target_box.right = det->box.right;

    // printf("det->box.top = %d\n", det->box.top);
    // printf("det->box.bottom = %d\n", det->box.bottom);
    // printf("det->box.left = %d\n", det->box.left);
    // printf("det->box.right = %d\n", det->box.right);

    // printf("Target Box: left=%d, top=%d, right=%d, bottom=%d\n",
    //        one.target_box.left,
    //        one.target_box.top,
    //        one.target_box.right,
    //        one.target_box.bottom);

    // ---------- 4. 边缘采样点（按真实数量） ----------
    one.add_edge_point_single_pixel_camera_coordinates.clear();

    const int edge_num = det->camera_coordinates.add_edge_point_num;
    const auto *edge_src =
        det->camera_coordinates.add_edge_point_single_pixel_camera_coordinates;

    if (edge_num <= 0 || edge_src == nullptr)
    {
        AI_SEG_MASK_PRINTF("No edge points for this object (edge_num = %d)\n", edge_num);
        return;
    }

    const float z_max = (config.max_edge_point_distance_m > 0.0f)
                            ? config.max_edge_point_distance_m
                            : config.max_detect_distance_m;
    const float z_min = config.min_detect_distance_m;

    one.add_edge_point_single_pixel_camera_coordinates.reserve(edge_num);
    int kept = 0;
    for (int i = 0; i < edge_num; ++i)
    {
        const single_pixel_camera_coordinates &src = edge_src[i];
        CameraCoordinate pt;
        pt.X = src.X;
        pt.Y = src.Y;
        pt.Z = estimateDistance(src.Z, config);

        if (!std::isfinite(pt.X) || !std::isfinite(pt.Z))
            continue;
        if (!isValidDepth(pt.Z))
            continue;
        // 地面假设远距误差大：超出逐点深度窗的下边缘点直接丢掉
        if (pt.Z < z_min || pt.Z > z_max)
            continue;

        one.add_edge_point_single_pixel_camera_coordinates.push_back(pt);
        ++kept;
    }
    AI_SEG_MASK_PRINTF("edge_num = %d kept=%d (z in [%.2f, %.2f])\n",
           edge_num, kept, z_min, z_max);
}

/*
void filter_mask_contours(
    const std::vector<std::vector<cv::Point>> &input_contours, // 输入：原始轮廓集合（来自mask）
    std::vector<std::vector<cv::Point>> &output_contours)      // 输出：过滤+平滑后的轮廓
{
    output_contours.clear(); // 先清空输出

    // 遍历每一个轮廓
    for (const auto &cnt : input_contours)
    {
        // -----------------------------
        // 1️⃣ 面积过滤（最关键）
        // -----------------------------
        // 作用：去除小噪点 / 小碎片（YOLOv8 seg常见问题）
        double area = cv::contourArea(cnt);
        if (area < 200)   // ⚠️ 可调参数：建议根据分辨率调 (100~1000)
            continue;

        // -----------------------------
        // 2️⃣ 外接矩形 + 长宽比过滤
        // -----------------------------
        // 获取最小外接矩形
        cv::Rect rect = cv::boundingRect(cnt);

        // 长宽比 = 宽 / 高
        float aspect_ratio = (float)rect.width / rect.height;

        // 作用：过滤异常细长的区域（如边缘噪声、电线误检等）
        if (aspect_ratio > 10.0 || aspect_ratio < 0.1)
            continue;

        // -----------------------------
        // 3️⃣ 周长过滤
        // -----------------------------
        // 计算轮廓周长（闭合）
        double perimeter = cv::arcLength(cnt, true);

        // 作用：进一步过滤过小或不规则轮廓
        if (perimeter < 50)   // ⚠️ 可调参数
            continue;

        // -----------------------------
        // 4️⃣ 填充率过滤（非常重要）
        // -----------------------------
        // 填充率 = 实际面积 / 外接矩形面积
        float fill_ratio = area / (rect.width * rect.height + 1e-5);

        // 作用：
        // - 过滤“很空”的区域（例如细线、噪声、破碎mask）
        // - 对扫地机器人识别电线特别有效
        if (fill_ratio < 0.2)   // ⚠️ 可调参数（0.1~0.5）
            continue;

        // -----------------------------
        // 5️⃣ 轮廓平滑（多边形逼近）
        // -----------------------------
        // 作用：
        // - 减少轮廓点数量
        // - 提高稳定性（便于后续路径规划/避障）
        std::vector<cv::Point> approx;
        cv::approxPolyDP(cnt, approx, 2.0, true); // 2.0 = 平滑精度（越大越平滑）

        // -----------------------------
        // 6️⃣ 保存结果
        // -----------------------------
        output_contours.push_back(approx);
    }
}*/

void filter_mask_contours(
    const std::vector<std::vector<cv::Point>> &input_contours,
    std::vector<std::vector<cv::Point>> &output_contours)
{
    output_contours.clear();

    for (const auto &cnt : input_contours)
    {
        // 面积：玻璃门/窗在近处通常较大；过小碎片多为分割噪点
        const double area = cv::contourArea(cnt);
        if (area < 80.0)
            continue;

        const cv::Rect rect = cv::boundingRect(cnt);
        if (rect.width <= 1 || rect.height <= 1)
            continue;

        // 填充率：过滤空洞破碎 mask；玻璃主体一般较实心
        const float fill_ratio =
            static_cast<float>(area) / (rect.width * rect.height + 1e-5f);
        if (fill_ratio < 0.08f)
            continue;

        // 周长
        const double perimeter = cv::arcLength(cnt, true);
        if (perimeter < 40.0)
            continue;

        // 长宽比：允许竖条玻璃门，但过滤极端细线噪声
        const float aspect =
            static_cast<float>(rect.width) / (static_cast<float>(rect.height) + 1e-5f);
        if (aspect > 20.0f || aspect < 0.03f)
            continue;

        std::vector<cv::Point> approx;
        cv::approxPolyDP(cnt, approx, 2.0, true);
        if (approx.size() < 3)
            continue;

        output_contours.push_back(std::move(approx));
    }
}
