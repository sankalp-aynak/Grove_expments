/*
 * cvapp_fd_fm.cpp
 *
 *  Created on: Feb 15, 2023
 *      Author: bigcat-himax
 */

#include <cstdio>
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <forward_list>
#include "WE2_device.h"
#include "board.h"
#include "cvapp_fd_fm.h"
#include "cisdp_sensor.h"

#include "WE2_core.h"

#include "ethosu_driver.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/schema/schema_generated.h"
#include "tensorflow/lite/c/common.h"

#if TFLM2209_U55TAG2205
#include "tensorflow/lite/micro/micro_error_reporter.h"
#endif
#include "img_proc_helium.h"
#include "pose_processing.h"


#include "xprintf.h"
#include "spi_master_protocol.h"
#include "cisdp_cfg.h"
#include "memory_manage.h"
#include "common_config.h"
#include "send_result.h"
#include "vision_events.h"
#include "undistort.h"

#define UART_SEND_ALOGO_RESEULT

#ifdef TRUSTZONE_SEC
#define U55_BASE	BASE_ADDR_APB_U55_CTRL_ALIAS
#else
#ifndef TRUSTZONE
#define U55_BASE	BASE_ADDR_APB_U55_CTRL_ALIAS
#else
#define U55_BASE	BASE_ADDR_APB_U55_CTRL
#endif
#endif // TRUSTZONE_SEC

#define INPUT_TENSOR_WIDTH	128
#define INPUT_TENSOR_HEIGHT	128

using namespace std;

namespace {
constexpr int tensor_arena_size = 483 * 1024;
static uint32_t tensor_arena=0, resized_img=0;

struct ethosu_driver ethosu_drv; /* Default Ethos-U device driver */
tflite::MicroInterpreter *fd_int_ptr = nullptr;
TfLiteTensor *fd_input, *fd_output;

static uint32_t g_fd_fm_init = 0, g_image_mapping_init = 0;

static tflite::MicroMutableOpResolver<16> op_resolver;

const CameraIntrinsics* g_intrinsics;

constexpr float kQuantScale = 0.05728913098573685f;
constexpr int8_t kQuantZeroPoint = 19;

constexpr size_t kOutputStride = 5;
constexpr size_t kScoreOffset = 4;

typedef struct { float x[4]; } Anchor;

constexpr size_t kNumAnchors = 896;
static Anchor* g_anchors;

}; // anon

static void Y_to_YYY(const uint8_t* in_image, int8_t* out_image, int32_t in_image_width, int32_t in_image_height)
{
	int32_t x, y;
	const uint8_t* Y_image = in_image;
	
	//channel adjust (in_image Y->YYY)
	for (y = 0; y < in_image_height; y++) {//compute new pixels
		for (x = 0; x < in_image_width; x++) {
			int8_t Y;
			Y = Y_image[y * in_image_width + x] - 128;
			Y = static_cast<int8_t>(Y / model_quantization_scale) + model_quantization_zero_point;
			out_image[(in_image_width * y + x) * 3] = Y;
			out_image[(in_image_width * y + x) * 3 + 1] = Y;
			out_image[(in_image_width * y + x) * 3 + 2] = Y;
		}
	}
}

// // Ainv = A^-1
// static void invert_2x2_matrix(const float A[2][2], float Ainv[2][2])
// {
//     float det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
//     if (det == 0) {
//         xprintf("ERROR: Matrix is singular, cannot be inverted.\n");
//         return;
//     }

//     float invDet = 1.f / det;
//     Ainv[0][0] =  A[1][1] * invDet;
//     Ainv[0][1] = -A[0][1] * invDet;
//     Ainv[1][0] = -A[1][0] * invDet;
//     Ainv[1][1] =  A[0][0] * invDet;
// }

// // y = A * x
// static void apply_2x2_matrix(const float A[2][2], const float x[2], float y[2])
// {
//     y[0] = A[0][0] * x[0] + A[0][1] * x[1];
//     y[1] = A[1][0] * x[0] + A[1][1] * x[1];
// }

// static void undistort(float u, float v, const CameraIntrinsics* intrinsics, float* undistorted_x, float* undistorted_y) 
// {
//     // Apply camera matrix, K, to unproject u,v into metric ray
//     float x_d_final = (u - intrinsics->cx) / intrinsics->fx;
//     float y_d_final = (v - intrinsics->cy) / intrinsics->fy;

//     // Iterative correct for the radial and tangential distortion, introduced by
//     // lens curvature and misalignment of camera optical axis with sensing array.
//     float x_u_i = x_d_final;
//     float y_u_i = y_d_final;

//     // By experiment, a single iteration is enough to converge to a fairly good value,
//     // but leaving it in a for loop so we can increase iterations easily in case of 
//     // different lens properties.
//     static const int kNumIterations = 1;
//     for (int i = 0; i < kNumIterations; ++i) {
        
//         // Variable aliases for convenience
//         float x = x_u_i;
//         float y = y_u_i;
//         float x2 = x * x;
//         float y2 = y * y;
//         float xy = x * y;
//         float r2 = x2 + y2;
//         float r4 = r2 * r2;
//         float r6 = r2 * r4;
//         float rad_dist = 1 + intrinsics->k1 * r2 + intrinsics->k2 * r4 + intrinsics->k3 * r6;
//         float d_rad_dist = intrinsics->k1 + 2 * intrinsics->k2 * r2 + 3 * intrinsics->k3 * r4;

//         // Compute distorted x,y from current estimate of undistorted x,y
//         float x_d_i = x * rad_dist + 2 * intrinsics->p1 * xy + intrinsics->p2 * (r2 + 2 * x2);
//         float y_d_i = y * rad_dist + 2 * intrinsics->p2 * xy + intrinsics->p1 * (r2 + 2 * y2);

//         // Evaluate Jacobian of distorted x,y wrt undistorted x,y at current estimate of undistorted x,y
//         float dxd_dxu = 2 * x2 * d_rad_dist + rad_dist + 2 * intrinsics->p1 * y + 6 * intrinsics->p2 * x;
//         float dyd_dyu = 2 * y2 * d_rad_dist + rad_dist + 2 * intrinsics->p2 * x + 6 * intrinsics->p1 * y;
//         float dxd_dyu = 2 * xy * d_rad_dist + 2 * intrinsics->p1 * x + 2 * intrinsics->p2 * y;
//         float dyd_dxu = dxd_dyu;
//         float J[2][2] = {{dxd_dxu, dxd_dyu}, {dyd_dxu, dyd_dyu}};

//         // Normally, in optimization, we use (J'*J)^-1 * J', but since J is square, we can simply use J^-1.
//         // Normally, Cholesky decomposition is used to speed up matrix inversion for positive definite
//         // Jacobian, but since our matrix is only 2x2 we use a very simple, naive inversion.
//         float Jinv[2][2] = {{1, 0}, {0, 1}};
//         invert_2x2_matrix(J, Jinv);

//         // Calculate Jinv * error, where error is delta between current estimate (x_d_i, y_d_i) and 
//         // final, desired (x_d_final, y_d_final) values of distorted metric ray.
//         float error[2] = {x_d_final - x_d_i, y_d_final - y_d_i};
//         float Jinv_e[2] = {0, 0};
//         apply_2x2_matrix(Jinv, error, Jinv_e);

//         // Apply Jinv * error to update the estimate of the undistorted metric ray (x_u_i, y_u_i)
//         x_u_i += Jinv_e[0];
//         y_u_i += Jinv_e[1];
//     }

//     *undistorted_x = x_u_i;
//     *undistorted_y = y_u_i;
// }

static bool generate_anchors()
{
    float box_widths[8];
    box_widths[0] = 0.08;
    for (size_t i = 1; i < 8; ++i)
    {
        box_widths[i] = box_widths[i - 1] + 0.05285714f;
    }

    size_t ia = 0;

    for (size_t iy = 0; iy < 16; ++iy)
    {
        float cy = iy / 16.f + 1.f / 32;
        for (size_t ix = 0; ix < 16; ++ix)
        {
            float cx = ix / 16.f + 1.f / 32;
            for (size_t iw = 0; iw < 2; ++iw)
            {
                float w = box_widths[iw];
                g_anchors[ia++] = {cx, cy, w, w};
            }
        }
    }

    for (size_t iy = 0; iy < 8; ++iy)
    {
        float cy = iy / 8.f + 1.f / 16;
        for (size_t ix = 0; ix < 8; ++ix)
        {
            float cx = ix / 8.f + 1.f / 16;
            for (size_t iw = 2; iw < 8; ++iw)
            {
                float w = box_widths[iw];
                g_anchors[ia++] = {cx, cy, w, w};
            }
        }
    }

    if (ia != kNumAnchors)
    {
        printf("ERROR! Unexpected number of anchors\n");
        return false;
    }

    printf("Successfully generated anchors\n");
    return true;
}

namespace {
struct BoundingBox
{
    float left;
    float top;
    float right;
    float bottom;

    BoundingBox operator=(const BoundingBox& b)
    {
        BoundingBox result;
        result.left = b.left;
        result.top = b.top;
        result.right = b.right;
        result.bottom = b.bottom;
        return result;
    }

    BoundingBox& operator+=(const BoundingBox& other) {
        this->left += other.left;
        this->top += other.top;
        this->right += other.right;
        this->bottom += other.bottom;
        return *this;
    }

	BoundingBox& operator*=(float x) {
        this->left *= x;
        this->top *= x;
        this->right *= x;
        this->bottom *= x;
        return *this;
    }

    friend BoundingBox operator*(const BoundingBox& b, float x)
    {
        BoundingBox result;
        result.left = b.left * x;
		result.top = b.top * x;
        result.right = b.right * x;
        result.bottom = b.bottom * x;
        return result;
    }
};

constexpr int8_t kMaxNumBoundingBoxes = 4;
struct BoundingBoxes
{
    BoundingBoxes() 
        : num_bounding_boxes(0)
        {}

    // In order of highest to lowest scores.
    BoundingBox bboxes[kMaxNumBoundingBoxes];
    size_t num_bounding_boxes;
};

BoundingBoxes g_candidates;
BoundingBoxes g_selected;
float g_scores[kMaxNumBoundingBoxes];
} //anon

static float jaccard_overlap(const BoundingBox& src, const BoundingBox& dst)
{
    const float intersection_w = max(min(src.right, dst.right) - max(src.left, dst.left), 0.f);
    const float intersection_h = max(min(src.bottom, dst.bottom) - max(src.top, dst.top), 0.f);
    const float intersection = intersection_w * intersection_h;

    const float src_box_size = (src.right - src.left) * (src.bottom - src.top);
    const float dst_box_size = (dst.right - dst.left) * (dst.bottom - dst.top);
    const float box_union = src_box_size + dst_box_size - intersection;
    if (box_union > 0) {
        return intersection / box_union;
    }
    return 0;
}

static void non_maximum_suppression()
{
    g_selected.num_bounding_boxes = 0;

    const size_t n = g_candidates.num_bounding_boxes;
    if (n == 0) {
        return;
    }

    bool discard[kMaxNumBoundingBoxes] = {0};

    for (size_t i = 0; i < n - 1; ++i) {
        if (discard[i]) {
            continue;
        }

        BoundingBox agg = g_candidates.bboxes[i] * g_scores[i];
        float weight = g_scores[i];

        for (size_t j = i + 1; j < n; ++j) {
            float iou = jaccard_overlap(g_candidates.bboxes[i], g_candidates.bboxes[j]);
            constexpr float kNmsIntersectionOverUnionThreshold = 0.3f;
            if (iou > kNmsIntersectionOverUnionThreshold) {
                discard[j] = true;
            }

            agg += (g_candidates.bboxes[j] * g_scores[j]);
            weight += g_scores[j];
        }

        float inv_weight = (1.f / weight);
        agg *= inv_weight;
        //g_selected.bboxes[g_selected.num_bounding_boxes] = agg;
        g_selected.bboxes[g_selected.num_bounding_boxes].left = agg.left;
        g_selected.bboxes[g_selected.num_bounding_boxes].right = agg.right;
        g_selected.bboxes[g_selected.num_bounding_boxes].top = agg.top;
        g_selected.bboxes[g_selected.num_bounding_boxes].bottom = agg.bottom;
        g_selected.num_bounding_boxes++;
    }
}

static void create_bounding_box(BoundingBox& result, int8_t* inference_output, const Anchor& anchor, uint32_t img_w, uint32_t img_h)
{
    float gx = kQuantScale * (inference_output[0] - kQuantZeroPoint);
    float gw = kQuantScale * (inference_output[2] - kQuantZeroPoint);
    const float x = (gx * anchor.x[2] + anchor.x[0]) * img_w;
    const float half_w = (exp(gw) * anchor.x[2]) * img_w / 2;

    float gy = kQuantScale * (inference_output[1] - kQuantZeroPoint);
    float gh = kQuantScale * (inference_output[3] - kQuantZeroPoint);
    const float y = (gy * anchor.x[3] + anchor.x[1]) * img_h;
    const float half_h = (exp(gh) * anchor.x[3]) * img_h / 2;

    result.left = x - half_w;
    result.top = y - half_h;
    result.right = x + half_w;
    result.bottom = y + half_h;
}

static void insert_candidate(float score, int8_t* output, size_t anchor_idx, uint32_t img_w, uint32_t img_h)
{
	const int8_t n = static_cast<int8_t>(g_candidates.num_bounding_boxes);

	int8_t i = n;
	for (int8_t k = 0; k < n; ++k) {
		if (score > g_scores[k]) {
			i = k;
			break;
		}
	}

	if (i == kMaxNumBoundingBoxes) {
		// Lower score than all the top kMaxNumBoundingBox scores. Ignore.
		return;
	}

	int8_t new_last_idx = n < (kMaxNumBoundingBoxes - 1) ? n : (kMaxNumBoundingBoxes - 1);
	for (int8_t j = new_last_idx; j > i; j--) {
		g_scores[j] = g_scores[j - 1];
		g_candidates.bboxes[j] = g_candidates.bboxes[j - 1];
	}

	create_bounding_box(g_candidates.bboxes[i], output, g_anchors[anchor_idx], img_w, img_h);
	g_scores[i] = score;
	g_candidates.num_bounding_boxes = new_last_idx + 1;
}

static void _arm_npu_irq_handler(void)
{
	/* Call the default interrupt handler from the NPU driver */
	ethosu_irq_handler(&ethosu_drv);
}

static void _arm_npu_irq_init(void)
{
	const IRQn_Type ethosu_irqnum = (IRQn_Type)U55_IRQn;

	/* Register the EthosU IRQ handler in our vector table.
		* Note, this handler comes from the EthosU driver */
	EPII_NVIC_SetVector(ethosu_irqnum, (uint32_t)_arm_npu_irq_handler);

	/* Enable the IRQ */
	NVIC_EnableIRQ(ethosu_irqnum);
}

static int _arm_npu_init(bool security_enable, bool privilege_enable)
{
	int err = 0;

	/* Initialise the IRQ */
	_arm_npu_irq_init();

	/* Initialise Ethos-U55 device */
	void* ethosu_base_address = (void*)(U55_BASE);

	if (0 != (err = ethosu_init(
							&ethosu_drv,             /* Ethos-U driver device pointer */
							ethosu_base_address,     /* Ethos-U NPU's base address. */
							NULL,       /* Pointer to fast mem area - NULL for U55. */
							0, /* Fast mem region size. */
							security_enable,                       /* Security enable. */
							privilege_enable))) {                   /* Privilege enable. */
		xprintf("failed to initalise Ethos-U device\n");
		return err;
	}

	xprintf("Ethos-U55 device initialised\n");

	return 0;
}

static void print_tensor_dims(const TfLiteTensor* tensor) {
    if (!tensor || !tensor->dims) {
        printf("Tensor or dims not initialized.\n");
        return;
    }

    TfLiteIntArray* dims = tensor->dims;
    printf("Tensor dimensions: [");
    for (int i = 0; i < dims->size; ++i) {
        printf("%d", dims->data[i]);
        if (i < dims->size - 1) {
            printf(", ");
        }
    }
    printf("]\n");
}

int cv_fd_fm_init(bool security_enable, bool privilege_enable, uint32_t fd_model_addr, uint32_t cal_addr) 
{
	int ercode = 0;

	tensor_arena = mm_reserve_align(tensor_arena_size, 0x20);

	if(_arm_npu_init(security_enable, privilege_enable) != 0)
		return -1;

	g_intrinsics = (CameraIntrinsics*)(void*)(cal_addr);

	static const tflite::Model* model = tflite::GetModel((const void *)fd_model_addr);
	if (model->version() != TFLITE_SCHEMA_VERSION) {
		xprintf(
			"[ERROR] Model's schema version %d is not equal "
			"to supported version %d\n",
			model->version(), TFLITE_SCHEMA_VERSION);
		return false;
	}
	else {
		xprintf("Model's schema version %d\n", model->version());
	}

	#if TFLM2209_U55TAG2205
	static tflite::MicroErrorReporter micro_error_reporter;
	#endif

	if (g_fd_fm_init == 0) {
		if (kTfLiteOk != op_resolver.AddEthosU()) {
			xprintf("Failed to add Arm NPU support to op resolver.");
			return false;
		}
		if(kTfLiteOk != op_resolver.AddPad()) {
			xprintf("Failed to add Padding support to op resolver.");
			return false;
		}
		op_resolver.AddAdd();
		op_resolver.AddConcatenation();
		op_resolver.AddConv2D();
		op_resolver.AddDepthwiseConv2D();
		op_resolver.AddDequantize();
		op_resolver.AddMaxPool2D();
		op_resolver.AddQuantize();
		op_resolver.AddLogistic();
		op_resolver.AddPack();
		op_resolver.AddReshape();
		op_resolver.AddShape();
		op_resolver.AddStridedSlice();
		op_resolver.AddZerosLike();	
	}

	#if TFLM2209_U55TAG2205
	static tflite::MicroInterpreter fd_static_interpreter(model, op_resolver, (uint8_t*)tensor_arena, tensor_arena_size, &micro_error_reporter);
	#else
	static tflite::MicroInterpreter fd_static_interpreter(model, op_resolver, (uint8_t*)tensor_arena, tensor_arena_size);
	#endif

	printf("Allocate Tensors\n");
	if(fd_static_interpreter.AllocateTensors()!= kTfLiteOk) {
		printf("Allocation of tensors failed\n");
		return false;
	}

	printf("Test1\n");
	fd_int_ptr = &fd_static_interpreter;
	printf("Test2n");
	fd_input = fd_static_interpreter.input(0);
	fd_output = fd_static_interpreter.output(0);
	xprintf("Tensor dimensions\n");
	print_tensor_dims(fd_input);
	print_tensor_dims(fd_output);

	g_anchors = (Anchor*)(mm_reserve(sizeof(Anchor) * kNumAnchors));
	generate_anchors();

	xprintf("Initialization done\n");
	g_fd_fm_init = 1;
	return ercode;
}

int cv_fd_fm_run(struct_algoResult *alg_result, struct_fm_algoResult_with_fps *alg_fm_result) 
{
	//xprintf("cv_fd_fm_run\n");

	if (!g_fd_fm_init)
	{
		return -1;
	}

	if(g_image_mapping_init==0) {
		g_image_mapping_init = 1;
		constexpr int resize_image_size = INPUT_TENSOR_WIDTH * INPUT_TENSOR_HEIGHT;
		resized_img = mm_reserve_align(resize_image_size, 0x20); 
		xprintf("addr: resized[%x]\n", resized_img);
	}

	uint32_t img_w = app_get_raw_width();
	uint32_t img_h = app_get_raw_height();
	uint32_t raw_addr = app_get_raw_addr();

	//xprintf("Resize image 0x%x -> 0x%x\n", raw_addr, resized_img);
	float w_scale = (float)(img_w - 1) / (INPUT_TENSOR_WIDTH - 1);
	float h_scale = (float)(img_h - 1) / (INPUT_TENSOR_HEIGHT - 1);
	hx_lib_image_resize_helium((uint8_t*)raw_addr, (uint8_t*)resized_img, img_w, img_h, 1, INPUT_TENSOR_WIDTH, INPUT_TENSOR_HEIGHT, w_scale, h_scale);

	//xprintf("Convert to RGB 0x%x -> 0x%x\n", resized_img, fd_input->data.int8);
	Y_to_YYY((uint8_t*)resized_img, (int8_t*)fd_input->data.int8, INPUT_TENSOR_WIDTH, INPUT_TENSOR_HEIGHT);

	TfLiteStatus invoke_status = fd_int_ptr->Invoke();
	if(invoke_status != kTfLiteOk)
	{
		xprintf("face detection invoke fail\n");
		return -1;
	}
	// else
	// {
	// 	xprintf("face detection invoke pass\n");
	// }

	g_candidates.num_bounding_boxes = 0;
	g_selected.num_bounding_boxes = 0;

	int8_t* outputs = (int8_t*)(fd_output->data.int8);
	for (size_t i = 0; i < kNumAnchors; ++i)
	{
		float score = kQuantScale * (outputs[i * kOutputStride + kScoreOffset] - kQuantZeroPoint);
		constexpr float kGoodScoreThreshold = 0.90f;
		if (score > kGoodScoreThreshold) {
			insert_candidate(score, &outputs[i * kOutputStride], i, img_w, img_h);
		}
	}

	xprintf("Found %d candidate bounding boxes\n", (int)(g_candidates.num_bounding_boxes));

	non_maximum_suppression();

	xprintf("Found %d faces\n", (int)(g_selected.num_bounding_boxes));

	// Send output (selected) + image (JPEG) over UART.
	// Invalidate D-cache to ensure we send the right JPEG image
	hx_InvalidateDCache_by_Addr((volatile void *)app_get_jpeg_addr(), sizeof(uint8_t) * app_get_jpeg_sz());
	el_img_t temp_el_jpg_img = el_img_t{};
	temp_el_jpg_img.data = (uint8_t *)app_get_jpeg_addr();
	temp_el_jpg_img.size = app_get_jpeg_sz();
	temp_el_jpg_img.width = app_get_raw_width();
	temp_el_jpg_img.height = app_get_raw_height();
	temp_el_jpg_img.format = EL_PIXEL_FORMAT_JPEG;
	temp_el_jpg_img.rotate = EL_PIXEL_ROTATE_0;

	std::forward_list<el_box_t> el_fm_face_bbox_algo;
	el_box_t result = {0};
	if (g_selected.num_bounding_boxes >= 1)
	{
		const BoundingBox& b = g_selected.bboxes[0];
		result.x = static_cast<uint16_t>((b.right + b.left) / 2);
		result.y = static_cast<uint16_t>((b.bottom + b.top) / 2);
		result.w = static_cast<uint16_t>(b.right - b.left);
		result.h = static_cast<uint16_t>(b.bottom - b.top);
		result.score = g_scores[0];
	}
	el_fm_face_bbox_algo.emplace_front(result);

	event_reply(
		concat_strings(
			", ", fm_face_bbox_results_2_json_str(el_fm_face_bbox_algo), 
			", ", img_2_json_str(&temp_el_jpg_img)));

	set_model_change_by_uart();

	// Recapture image.
	sensordplib_retrigger_capture();

	return 0;
}

int cv_fd_fm_deinit()
{
	return 0;
}
