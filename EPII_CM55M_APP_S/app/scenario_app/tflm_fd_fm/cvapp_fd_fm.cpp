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
#include "yolo_postprocessing.h"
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

#define MAX_RESIZE_IMAGE_SIDE_LENGTTH	160
#define FD_INPUT_TENSOR_WIDTH			MAX_RESIZE_IMAGE_SIDE_LENGTTH
#define FD_INPUT_TENSOR_HEIGHT			MAX_RESIZE_IMAGE_SIDE_LENGTTH
#define FM_INPUT_TENSOR_WIDTH			192
#define FM_INPUT_TENSOR_HEIGHT			192

#define TOTAL_STEP_TICK 1
#define CPU_CLK	0xffffff+1
static uint32_t capture_image_tick = 0;

#define COMPUTE_ANGLE
#define M_PI 3.14159265358979323846

#define MIN(a,b) (((a)<(b))?(a):(b))
#define MAX(a,b) (((a)>(b))?(a):(b))

using namespace std;

namespace {
constexpr int tensor_arena_model_tail_size = 1224;
constexpr int tensor_arena_size = 460 * 1024;
static uint32_t tensor_arena=0, resized_img=0, crop_img=0, pad_img=0;;

struct ethosu_driver ethosu_drv; /* Default Ethos-U device driver */
tflite::MicroInterpreter *fd_int_ptr=nullptr;
TfLiteTensor *fd_input, *fd_output, *fd_output2;

tflite::MicroInterpreter *fm_int_ptr=nullptr;
TfLiteTensor *fm_input, *fm_output, *fm_output2;

network fd_net;
static uint32_t g_fd_fm_init = 0, g_image_mapping_init = 0;

static tflite::MicroMutableOpResolver<2> op_resolver;

const CameraIntrinsics* g_intrinsics;
}; // anon

//Expand Y channel to 3 Y channel
static void Y_to_YYY(const uint8_t* in_image, int8_t* out_image, int32_t in_image_width, int32_t in_image_height)
{
	int32_t x, y;
	const uint8_t* Y_image = in_image;
	
	//channel adjust (in_image Y->YYY)
	for (y = 0; y < in_image_height; y++) {//compute new pixels
		for (x = 0; x < in_image_width; x++) {
			int8_t Y;
			Y = Y_image[y * in_image_width + x];
			out_image[(in_image_width * y + x) * 3] = Y - 128;
			out_image[(in_image_width * y + x) * 3 + 1] = Y - 128;
			out_image[(in_image_width * y + x) * 3 + 2] = Y - 128;
		}
	}

}

// Ainv = A^-1
static void invert_2x2_matrix(const float A[2][2], float Ainv[2][2]) {
    float det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    if (det == 0) {
        xprintf("ERROR: Matrix is singular, cannot be inverted.\n");
        return;
    }

    float invDet = 1.f / det;
    Ainv[0][0] =  A[1][1] * invDet;
    Ainv[0][1] = -A[0][1] * invDet;
    Ainv[1][0] = -A[1][0] * invDet;
    Ainv[1][1] =  A[0][0] * invDet;
}

// y = A * x
static void apply_2x2_matrix(const float A[2][2], const float x[2], float y[2])
{
    y[0] = A[0][0] * x[0] + A[0][1] * x[1];
    y[1] = A[1][0] * x[0] + A[1][1] * x[1];
}

static void undistort(float u, float v, const CameraIntrinsics* intrinsics, float* undistorted_x, float* undistorted_y) {

    // Apply camera matrix, K, to unproject u,v into metric ray
    float x_d_final = (u - intrinsics->cx) / intrinsics->fx;
    float y_d_final = (v - intrinsics->cy) / intrinsics->fy;

    // Iterative correct for the radial and tangential distortion, introduced by
    // lens curvature and misalignment of camera optical axis with sensing array.
    float x_u_i = x_d_final;
    float y_u_i = y_d_final;

    // By experiment, a single iteration is enough to converge to a fairly good value,
    // but leaving it in a for loop so we can increase iterations easily in case of 
    // different lens properties.
    static const int kNumIterations = 1;
    for (int i = 0; i < kNumIterations; ++i) {
        
        // Variable aliases for convenience
        float x = x_u_i;
        float y = y_u_i;
        float x2 = x * x;
        float y2 = y * y;
        float xy = x * y;
        float r2 = x2 + y2;
        float r4 = r2 * r2;
        float r6 = r2 * r4;
        float rad_dist = 1 + intrinsics->k1 * r2 + intrinsics->k2 * r4 + intrinsics->k3 * r6;
        float d_rad_dist = intrinsics->k1 + 2 * intrinsics->k2 * r2 + 3 * intrinsics->k3 * r4;

        // Compute distorted x,y from current estimate of undistorted x,y
        float x_d_i = x * rad_dist + 2 * intrinsics->p1 * xy + intrinsics->p2 * (r2 + 2 * x2);
        float y_d_i = y * rad_dist + 2 * intrinsics->p2 * xy + intrinsics->p1 * (r2 + 2 * y2);

        // Evaluate Jacobian of distorted x,y wrt undistorted x,y at current estimate of undistorted x,y
        float dxd_dxu = 2 * x2 * d_rad_dist + rad_dist + 2 * intrinsics->p1 * y + 6 * intrinsics->p2 * x;
        float dyd_dyu = 2 * y2 * d_rad_dist + rad_dist + 2 * intrinsics->p2 * x + 6 * intrinsics->p1 * y;
        float dxd_dyu = 2 * xy * d_rad_dist + 2 * intrinsics->p1 * x + 2 * intrinsics->p2 * y;
        float dyd_dxu = dxd_dyu;
        float J[2][2] = {{dxd_dxu, dxd_dyu}, {dyd_dxu, dyd_dyu}};

        // Normally, in optimization, we use (J'*J)^-1 * J', but since J is square, we can simply use J^-1.
        // Normally, Cholesky decomposition is used to speed up matrix inversion for positive definite
        // Jacobian, but since our matrix is only 2x2 we use a very simple, naive inversion.
        float Jinv[2][2] = {{1, 0}, {0, 1}};
        invert_2x2_matrix(J, Jinv);

        // Calculate Jinv * error, where error is delta between current estimate (x_d_i, y_d_i) and 
        // final, desired (x_d_final, y_d_final) values of distorted metric ray.
        float error[2] = {x_d_final - x_d_i, y_d_final - y_d_i};
        float Jinv_e[2] = {0, 0};
        apply_2x2_matrix(Jinv, error, Jinv_e);

        // Apply Jinv * error to update the estimate of the undistorted metric ray (x_u_i, y_u_i)
        x_u_i += Jinv_e[0];
        y_u_i += Jinv_e[1];
    }

    *undistorted_x = x_u_i;
    *undistorted_y = y_u_i;
}

static network yolo_post_processing_init(TfLiteTensor* out_ten, TfLiteTensor* out2_ten)
{
	int input_w = FD_INPUT_TENSOR_WIDTH;
	int input_h = FD_INPUT_TENSOR_HEIGHT;
	int num_classes = 1;
	int num_branch = 2;
	int topN = 0;
	branch* branchs = (branch*)calloc(num_branch, sizeof(branch));
	static float anchor1[] = {38,63, 66,100, 121,163};
	static float anchor2[] = {6,10 , 12,22, 23,39};
	branchs[0] = create_brach(input_w/32, 3, anchor1, out_ten->data.int8, out_ten->bytes , out_ten->params.scale, out_ten->params.zero_point);
	branchs[1] = create_brach(input_w/16, 3, anchor2, out2_ten->data.int8,  out2_ten->bytes, out2_ten->params.scale, out2_ten->params.zero_point);

	network net = creat_network(input_w, input_h, num_classes, num_branch, branchs,topN);
#ifdef FD_FL_DEBUG
	xprintf("is_post_processing_initialized = true\n");

	xprintf("input_w:%d,input_h:%d,num_classes:%d,num_branch:%d,branchs:%x\n",net.input_w,net.input_h,net.num_classes,net.num_branch,net.branchs);
	xprintf("[branch2]resolution:%d\n",net.branchs[1].resolution,net.branchs[1].num_box);
	xprintf("[branch]addr:%x:%x\n",net.branchs[0],net.branchs[1]);
#endif
	return net;
}

static void yolo_post_processing(network* net, struct_algoResult *alg_result)
{
	int nboxes=0;
	float thresh = .50;
	float nms = .45;
	uint8_t counter = 0;
	uint32_t sensor_width = app_get_raw_width();
	uint32_t sensor_height = app_get_raw_height();

	std::forward_list<detection> dets = get_network_boxes(net, sensor_width, sensor_height, thresh, &nboxes);
#ifdef FD_FL_DEBUG
	dbg_printf(DBG_LESS_INFO,"box:%d\n",nboxes);
#endif

	//clear_alg_rsult(&alg_result);
	// do nms
	diounms_sort(dets, net->num_classes, nms);

	for (std::forward_list<detection>::iterator it=dets.begin(); it != dets.end(); ++it){
		/**************
		 *
		 * To let FD bbox do not too tight to do FL
			python code to calculate boxes
			ymin = max(d['y'] - d['h']/2, 0)
			d['w'] = d['w'] * 1.2
			d['h'] = d['h'] * 1.2
			xmin = max(d['x'] - d['w']/2, 0)
			xmax = min(d['x'] + d['w']/2, image_shape[1])
			ymax = min(d['y'] + d['h']/2, image_shape[0])
			boxes.append([xmin, ymin, xmax, ymax])
		**************/
		/*** do not change final it->bbox.w and it->bbox.h value
		 * so combine this part at below code
		//		it->bbox.w = it->bbox.w * 1.2;
		//		it->bbox.h = it->bbox.h * 1.2;
		*****/
		// float ymin = it->bbox.y - it->bbox.h / 2.;
		// float xmin = it->bbox.x - ((it->bbox.w * 1.2) / 2.);
		// float xmax = it->bbox.x + ((it->bbox.w * 1.2) / 2.);
		// float ymax = it->bbox.y + ((it->bbox.h * 1.2) / 2.);

		float box_scale_factor = 1.6;//1.8;

		float ymin = it->bbox.y - ((it->bbox.h * box_scale_factor) / 2.);
		float xmin = it->bbox.x - ((it->bbox.w * box_scale_factor) / 2.);
		float xmax = it->bbox.x + ((it->bbox.w * box_scale_factor) / 2.);
		float ymax = it->bbox.y + ((it->bbox.h * box_scale_factor) / 2.);

		if (xmin < 0) xmin = 0;
		if (ymin < 0) ymin = 0;
		if (xmax > sensor_width) xmax = sensor_width;
		if (ymax > sensor_height) ymax = sensor_height;

		float bx = xmin;
		float by = ymin;
		float bw = xmax - xmin;
		float bh = ymax - ymin;
		for (int j = 0; j < net->num_classes; ++j) {
			if (it->prob[j] > 0 && counter < MAX_TRACKED_ALGO_RES) {
				#ifdef FD_DEBUG
				xprintf("{%d \"bbox\":[%d, %d, %d, %d], \"score\":%d},\n", j, (int)(bx), (int)(by), (int)(bw), (int)(bh), (int)(it->prob[j]*100));
				xprintf("xmin: %d, ymin:%d, xmax: %d, ymax: %d\n",(int)(bx), (int)(by), (int)(bx+bw), (int)(by+bh));
				#endif
				alg_result->ht[counter].upper_body_score = (uint32_t)(it->prob[j]*100);
				alg_result->ht[counter].upper_body_bbox.x = (uint32_t)(bx);      //xmin
				alg_result->ht[counter].upper_body_bbox.y = (uint32_t)(by);      //ymin
				alg_result->ht[counter].upper_body_bbox.width = (uint32_t)(bw);  //xmax
				alg_result->ht[counter].upper_body_bbox.height = (uint32_t)(bh); //ymax
				alg_result->ht[counter].upper_body_scale = j;
				counter++;
				alg_result->num_tracked_human_targets++;
			}
		}
		#ifdef FD_DEBUG
		xprintf("alg_result->num_tracked_human_targets: %d\r\n",alg_result->num_tracked_human_targets);
		#endif
	}
	free_dets(dets);
}

float CaculateDistance(uint32_t x1,uint32_t y1,uint32_t x2,uint32_t y2)
{
	return (float)sqrt(pow((float)x1 - (float)x2,2)+pow((float)y1 - (float)y2,2));
}

#ifdef COMPUTE_ANGLE
void compute_ypr_face_mesh(struct_fm_algoResult_with_fps *algoresult_fm)
{
	//MAX_FACE_LAND_MARK_TRACKED_POINT

	//# Right eyebrow. 10 point
	// 70 63 105 66 107
	// 46 53 52 65 55  // use lower eyebrow

	//# Left  eyebrow. 10 point
	// 300 293 334 296 336
	// 276 283 282 295 285 // use lower eyebrow

	//yaw
	float A = CaculateDistance(algoresult_fm->fmr[46].x, algoresult_fm->fmr[46].y
								, algoresult_fm->fmr[55].x, algoresult_fm->fmr[55].y
								);
	float B = CaculateDistance(algoresult_fm->fmr[276].x, algoresult_fm->fmr[276].y
								, algoresult_fm->fmr[285].x, algoresult_fm->fmr[285].y
								);
	if (A == B)
	{
		algoresult_fm->face_angle.yaw = 0;
	}
    else if(A < B)
	{
		algoresult_fm->face_angle.yaw = -asin(1.0 - (A / B));
	} 
    else
	{
		algoresult_fm->face_angle.yaw = asin(1.0 - (B / A));
	}
    
	// Face oval. 36 point 
	// from upper center: 
	// 10 
	// upper left face to down:
	// 338 297 332 284 251 389  356  454 323 361 288 397 365 379 378 400 377 
	// lower center:  
	// 152 
	// lower right face to up:
	// 148 176 149 150 136 172 58 132 93 234 127 162 21 54 103 67 109

	//pitch 
	//nose : 5
	// right face : 234
	// left face : 454
	//pitch
	float VD;
	int v1_x = algoresult_fm->fmr[454].x - algoresult_fm->fmr[234].x;
	int v1_y = algoresult_fm->fmr[454].y -algoresult_fm->fmr[234].y;
	int v2_x = algoresult_fm->fmr[5].x -algoresult_fm->fmr[234].x;
	int v2_y = algoresult_fm->fmr[5].y -algoresult_fm->fmr[234].y;
	VD = (float)((v1_x*v2_y)-(v1_y*v2_x)) / CaculateDistance( algoresult_fm->fmr[234].x, algoresult_fm->fmr[234].y
								, algoresult_fm->fmr[454].x, algoresult_fm->fmr[454].y);
	float theta1 = asin(VD / CaculateDistance( algoresult_fm->fmr[5].x, algoresult_fm->fmr[5].y
								, algoresult_fm->fmr[234].x, algoresult_fm->fmr[234].y));
    float theta2 = asin(VD / CaculateDistance( algoresult_fm->fmr[5].x, algoresult_fm->fmr[5].y
								, algoresult_fm->fmr[454].x, algoresult_fm->fmr[454].y));
    algoresult_fm->face_angle.pitch = (theta1+theta2) / 2.0;
	
	//roll 
	// right face : 93
	// left face : 323
	//roll
	float rd_roll;
	float vd_roll;
	rd_roll = CaculateDistance( algoresult_fm->fmr[93].x,  algoresult_fm->fmr[93].y
								,  algoresult_fm->fmr[323].x,  algoresult_fm->fmr[323].y);

	vd_roll = CaculateDistance( algoresult_fm->fmr[323].x,  algoresult_fm->fmr[323].y
								,  algoresult_fm->fmr[323].x,  algoresult_fm->fmr[93].y);
	if (rd_roll == vd_roll)
	{
		algoresult_fm->face_angle.roll = 0;
	}
    else
	{
		algoresult_fm->face_angle.roll = asin(vd_roll/rd_roll);
        if( algoresult_fm->fmr[323].y >  algoresult_fm->fmr[93].y)
		{
			algoresult_fm->face_angle.roll = -algoresult_fm->face_angle.roll;
		}
	}      

	//convert from radian to degree
	algoresult_fm->face_angle.yaw = algoresult_fm->face_angle.yaw * 180.0 / M_PI;
	algoresult_fm->face_angle.pitch = algoresult_fm->face_angle.pitch * 180.0 / M_PI;
	algoresult_fm->face_angle.roll = algoresult_fm->face_angle.roll * 180.0 / M_PI;

	#ifdef COMPUTE_ANGLE_DEBUG
		printf("yaw: %f\r\n", algoresult_fm->face_angle.yaw);
		printf("pitch: %f\r\n",algoresult_fm->face_angle.pitch);
		printf("roll: %f\r\n",algoresult_fm->face_angle.roll);
	#endif//COMPUTE_ANGLE_DEBUG

	return ;
}

void compute_ANGLE_face_mesh(struct_fm_algoResult_with_fps *algoresult_fm)
{
	/*
	 MAR = (np.linalg.norm(marks[61, ] - marks[67, ]) +
               np.linalg.norm(marks[62, ] - marks[66, ]) +
               np.linalg.norm(marks[63, ] - marks[65, ])) / (2*np.linalg.norm(marks[60, ] - marks[64, ]))

	REAR = (np.linalg.norm(marks[37, ] - marks[41, ]) +
                   np.linalg.norm(marks[38, ] - marks[40, ])) / (2*np.linalg.norm(marks[39, ] - marks[36, ]))

    LEAR = (np.linalg.norm(marks[43, ] - marks[47, ]) +
                   np.linalg.norm(marks[44, ] - marks[46, ])) / (2*np.linalg.norm(marks[42, ] - marks[45, ]))
	*/

	//lip
	// right center :
	// 78
	// lower: (right->left)
	// 95 88 178 87 14 317 402  318  324  
	// left center :
	// 308
	// upper: (left->right)
	// 415  310  311  312  13  82  81  80  191 


	// face landmark -> face mesh
	// 60 -> 78
	// 64 -> 308
	// upper
	// 61 -> 82 
	// 62 -> 13
	// 63 -> 312
	// lower
	// 67 -> 87
	// 66 -> 14
	// 65 -> 317

	algoresult_fm->face_angle.MAR = (CaculateDistance( algoresult_fm->fmr[82].x,  algoresult_fm->fmr[82].y
						,  algoresult_fm->fmr[87].x,  algoresult_fm->fmr[87].y) +
						CaculateDistance( algoresult_fm->fmr[13].x,  algoresult_fm->fmr[13].y
						,  algoresult_fm->fmr[14].x,  algoresult_fm->fmr[14].y) +
						CaculateDistance( algoresult_fm->fmr[312].x,  algoresult_fm->fmr[312].y
						,  algoresult_fm->fmr[317].x,  algoresult_fm->fmr[317].y)) /
						(2.0 * CaculateDistance( algoresult_fm->fmr[78].x,  algoresult_fm->fmr[78].y
						,  algoresult_fm->fmr[308].x,  algoresult_fm->fmr[308].y));


	// right eye
	// right center:
	// 33
	// lower (right -> left)
	// 7 163 144 145 153 154 155
	// left center:
	// 133
	// upper (right -> left)
	// 246 161 160 159 158 157 173


	// face landmark -> face mesh
	// center
	// 39 -> 133
	// 36 -> 33
	// 37 -> 160
	// 41 -> 144
	// 38 -> 159
	// 40 -> 145

	
	algoresult_fm->face_angle.REAR =  (CaculateDistance( algoresult_fm->fmr[160].x,  algoresult_fm->fmr[160].y
						,  algoresult_fm->fmr[144].x,  algoresult_fm->fmr[144].y) +
						CaculateDistance( algoresult_fm->fmr[159].x,  algoresult_fm->fmr[159].y
						,  algoresult_fm->fmr[145].x,  algoresult_fm->fmr[145].y)) /
						(2.0 * CaculateDistance( algoresult_fm->fmr[133].x,  algoresult_fm->fmr[133].y
						,  algoresult_fm->fmr[33].x,  algoresult_fm->fmr[33].y));


	// left eye
	// right center:
	// 362
	// lower (right -> left)
	// 382 381 380 374 373 390 249
	// left center:
	// 263
	// upper (right -> left)
	// 398 384 385 386 387 388 466


	// face landmark -> face mesh
	// center
	// 42 -> 362
	// 45 -> 263
	// 43 -> 385
	// 47 -> 380
	// 44 -> 386
	// 46 -> 374


	algoresult_fm->face_angle.LEAR =  (CaculateDistance( algoresult_fm->fmr[385].x,  algoresult_fm->fmr[385].y
						,  algoresult_fm->fmr[380].x,  algoresult_fm->fmr[380].y) +
						CaculateDistance( algoresult_fm->fmr[386].x,  algoresult_fm->fmr[386].y
						,  algoresult_fm->fmr[374].x,  algoresult_fm->fmr[374].y)) /
						(2.0 * CaculateDistance( algoresult_fm->fmr[362].x,  algoresult_fm->fmr[362].y
						,  algoresult_fm->fmr[263].x,  algoresult_fm->fmr[263].y));
	#ifdef COMPUTE_ANGLE_DEBUG
		printf("MAR: %f\r\n",algoresult_fm->face_angle.MAR);
		printf("REAR: %f\r\n",algoresult_fm->face_angle.REAR);
		printf("LEAR: %f\r\n",algoresult_fm->face_angle.LEAR);
	#endif//COMPUTE_ANGLE_DEBUG
	return ;
}
#endif//COMPUTE_ANGLE

void blazeface_mesh_post_procees(TfLiteTensor *outputTensor_1,TfLiteTensor *outputTensor_2,struct_fm_algoResult_with_fps *algoresult_fm)
{
	float outputTensor_1_scale = ((TfLiteAffineQuantization*)(outputTensor_1->quantization.params))->scale->data[0];
	int outputTensor_1_zeropoint = ((TfLiteAffineQuantization*)(outputTensor_1->quantization.params))->zero_point->data[0];
	//int outputTensor_1_size = outputTensor_1->bytes;

	float outputTensor_2_scale = ((TfLiteAffineQuantization*)(outputTensor_2->quantization.params))->scale->data[0];
	int outputTensor_2_zeropoint = ((TfLiteAffineQuantization*)(outputTensor_2->quantization.params))->zero_point->data[0];
	//int outputTensor_2_size = outputTensor_2->bytes;

	int org_img_w = algoresult_fm->face_bbox[0].width;
	int org_img_h = algoresult_fm->face_bbox[0].height;

	for(int c=0;c<outputTensor_1->dims->data[3];c++)
	{
		int value =  outputTensor_1->data.int8[ c ];
		
		float deq_value = ((float) value-(float)outputTensor_1_zeropoint) * outputTensor_1_scale ;
		int long_Edge;
		if(org_img_w > org_img_h)
		{
			long_Edge = org_img_w;
		}
		else
		{
			long_Edge = org_img_h;
		}
		if((c%3) == 0)
		{
			deq_value = ((deq_value /(float) FM_INPUT_TENSOR_WIDTH) * (float)long_Edge);
		
			/*update x y face_MESH_landmark point from crop start point*/
			int16_t temp_deq_value = (int16_t) deq_value + (int16_t)algoresult_fm->face_bbox[0].x;
			if(algoresult_fm->face_bbox[0].height > algoresult_fm->face_bbox[0].width)
			{
				temp_deq_value = temp_deq_value - ((int16_t)algoresult_fm->face_bbox[0].height - (int16_t)algoresult_fm->face_bbox[0].width)/2;
			}
			algoresult_fm->fmr[c/3].x =  (int16_t)temp_deq_value;
		}
		else if((c%3) == 1)
		{
			deq_value = ((deq_value /(float) FM_INPUT_TENSOR_HEIGHT) * (float)long_Edge);
			int16_t temp_deq_value = (int16_t) deq_value + (int16_t)algoresult_fm->face_bbox[0].y;
			if(algoresult_fm->face_bbox[0].width > algoresult_fm->face_bbox[0].height)
			{
				temp_deq_value = temp_deq_value - ((int16_t)algoresult_fm->face_bbox[0].width - (int16_t)algoresult_fm->face_bbox[0].height)/2;
			}
			algoresult_fm->fmr[c/3].y =  (int16_t)temp_deq_value;
		}
		else 
		{
			continue;
			// algoresult_fm->fmr[c/3].z =  (int16_t)deq_value;
		}
		// printf("[c/3][c%3] [%d][%d]\r\n",c/3,c%3);
	}
	float sigmoid_out2 = 0;
	//float face_threshold = 0.5;
	for(int c=0;c<outputTensor_2->dims->data[3];c++)
	{
		for(int w=0;w<outputTensor_2->dims->data[2];w++)
		{
			for(int h=0;h<outputTensor_2->dims->data[1];h++)
			{
				int value =  outputTensor_2->data.int8[ (w + h*outputTensor_2->dims->data[2]) * outputTensor_2->dims->data[3] + c];
				
				float deq_value = ((float) value-(float)outputTensor_2_zeropoint) * outputTensor_2_scale ;
				#ifdef BLAZEFACE_MESH_DEBUG
					printf("value: %d\r\n",value);
					printf("outputTensor_2_zeropoint: %d\r\n",outputTensor_2_zeropoint);
					printf("outputTensor_2_scale: %f\r\n",outputTensor_2_scale);
					printf("output1: %f\r\n",deq_value);
				#endif	
				sigmoid_out2 = sigmoid(deq_value);
				algoresult_fm->score = sigmoid_out2;
				#ifdef BLAZEFACE_MESH_DEBUG
					printf("sigmoidf output1: %f\r\n",sigmoid_out2);
				#endif	
			}
		}
	}
}

static void _arm_npu_irq_handler(void)
{
    /* Call the default interrupt handler from the NPU driver */
    ethosu_irq_handler(&ethosu_drv);
}

/**
 * @brief  Initialises the NPU IRQ
 **/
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
#if TFLM2209_U55TAG2205
	const void * ethosu_base_address = (void *)(U55_BASE);
#else 
	void * const ethosu_base_address = (void *)(U55_BASE);
#endif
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

int cv_fd_fm_init(bool security_enable, bool privilege_enable, uint32_t fd_model_addr, uint32_t fm_model_addr, uint32_t, uint32_t cal_addr) {
	int ercode = 0;

	//set memory allocation to tensor_arena, resized_img, crop_img, crop_eye
	tensor_arena = mm_reserve_align(tensor_arena_size, 0x20); //435kb

	if(_arm_npu_init(security_enable, privilege_enable)!=0)
		return -1;

    static const tflite::Model*model = tflite::GetModel((const void *)fd_model_addr);
	static const tflite::Model*FM_model = tflite::GetModel((const void *)fm_model_addr);

	g_intrinsics = (CameraIntrinsics*)(void*)(cal_addr);

	if (model->version() != TFLITE_SCHEMA_VERSION) {
		xprintf(
			"[ERROR] FD model's schema version %d is not equal "
			"to supported version %d\n",
			model->version(), TFLITE_SCHEMA_VERSION);
		return false;
	}
	else {
		xprintf("FD model's schema version %d\n", model->version());
	}

	if (FM_model->version() != TFLITE_SCHEMA_VERSION) {
		xprintf(
			"[ERROR] FM model's schema version %d is not equal "
			"to supported version %d\n",
			FM_model->version(), TFLITE_SCHEMA_VERSION);
		return false;
	}
	else {
		xprintf("FM model's schema version %d\n", FM_model->version());
	}

	#if TFLM2209_U55TAG2205
	static tflite::MicroErrorReporter micro_error_reporter;
	#endif

	if(g_fd_fm_init==0) {
		if (kTfLiteOk != op_resolver.AddEthosU()){
			xprintf("Failed to add Arm NPU support to op resolver.");
			return false;
		}
		if(kTfLiteOk != op_resolver.AddPad()){
			xprintf("Failed to add Padding support to op resolver.");
			return false;
		}
	}

	#if TFLM2209_U55TAG2205
	static tflite::MicroInterpreter fd_static_interpreter(model, op_resolver, (uint8_t*)tensor_arena, tensor_arena_size, &micro_error_reporter);
	static tflite::MicroInterpreter fm_static_interpreter(FM_model, op_resolver, (uint8_t*)tensor_arena, tensor_arena_size-tensor_arena_model_tail_size, &micro_error_reporter);
	#else
	static tflite::MicroInterpreter fd_static_interpreter(model, op_resolver, (uint8_t*)tensor_arena, tensor_arena_size);
	static tflite::MicroInterpreter fm_static_interpreter(FM_model, op_resolver, (uint8_t*)tensor_arena, tensor_arena_size - tensor_arena_model_tail_size);
	#endif

	if(fd_static_interpreter.AllocateTensors()!= kTfLiteOk) {
		return false;
	}
	if(fm_static_interpreter.AllocateTensors()!= kTfLiteOk) {
		return false;
	}

	fd_int_ptr = &fd_static_interpreter;
	fd_input = fd_static_interpreter.input(0);
	fd_output = fd_static_interpreter.output(0);
	fd_output2 = fd_static_interpreter.output(1);

	fd_net = yolo_post_processing_init(fd_output, fd_output2);

	fm_int_ptr = &fm_static_interpreter;
	fm_input = fm_static_interpreter.input(0);
	fm_output = fm_static_interpreter.output(0);
	fm_output2 = fm_static_interpreter.output(1);

	xprintf("initial done\n");

#if HD_RECT_DEBUG
	g_spi_master_initial_status = 0;
#endif
	g_fd_fm_init = 1;
	return ercode;
}

int cv_fd_fm_run(struct_algoResult *alg_result, struct_fm_algoResult_with_fps *alg_fm_result, ASD_Result *asd_result) {

	xprintf("cv_fd_fm_run\n");

	static uint32_t algo_tick = 0;

	uint32_t systick_1, systick_2;
	uint32_t loop_cnt_1, loop_cnt_2;
	SystemGetTick(&systick_1, &loop_cnt_1);

	int ercode = 0;
	TfLiteStatus invoke_status=kTfLiteOk;

	float w_scale;
    float h_scale;
	int pad_sz = 0;

    uint32_t img_w = app_get_raw_width();
    uint32_t img_h = app_get_raw_height();
    uint32_t ch = 1;
	uint32_t raw_addr = app_get_raw_addr();

	if(g_image_mapping_init==0) {
		g_image_mapping_init = 1;
		constexpr int resize_image_size = FM_INPUT_TENSOR_WIDTH * FM_INPUT_TENSOR_HEIGHT; //192*192*1
		resized_img = mm_reserve_align(resize_image_size, 0x20); 
		crop_img = mm_reserve_align(img_w / 2 * img_h / 2 * ch, 0x20);
		if (img_w >= img_h) {
			pad_img = mm_reserve_align(img_w / 2* img_w * ch, 0x20);
		} else {
			pad_img = mm_reserve_align(img_h / 2 * img_h * ch, 0x20);
		}
		xprintf("addr: resized[%x] crop[%x] pad[%x]\n", resized_img, crop_img, pad_img);
	}

    //send jpeg image and no wait
    alg_result->num_tracked_human_targets = 0;
    xprintf("raw info: w[%d] h[%d] ch[%d] addr[%x]\n", img_w, img_h, ch, raw_addr);
    w_scale = (float)(img_w - 1) / (FD_INPUT_TENSOR_WIDTH - 1);
	h_scale = (float)(img_h - 1) / (FD_INPUT_TENSOR_HEIGHT - 1);
	
	xprintf("helium resize\n");
	hx_lib_image_resize_helium((uint8_t*)raw_addr, (uint8_t*)fd_input->data.data, img_w, img_h, 1, FD_INPUT_TENSOR_WIDTH, FD_INPUT_TENSOR_HEIGHT, w_scale, h_scale);
	for (int i = 0; i < fd_input->bytes; ++i) {
		*((int8_t *)fd_input->data.data+i) = *((int8_t *)fd_input->data.data + i) - 128;
	}

	invoke_status = fd_int_ptr->Invoke();
	if(invoke_status != kTfLiteOk)
	{
		xprintf("face detection invoke fail\n");
		return -1;
	}
	else
	{
		xprintf("face detection invoke pass\n");
	}

	//retrieve output data
	yolo_post_processing(&fd_net, alg_result);

	xprintf("detection result: tracked_face_targets[%d]\n",alg_result->num_tracked_human_targets);
	if (alg_result->num_tracked_human_targets > 0)
	{
    	/* sort biggest face */
		for(int i=0;i<MAX_TRACKED_ALGO_RES;i++)
		{
			if((alg_result->ht[0].upper_body_bbox.width*alg_result->ht[0].upper_body_bbox.height)<(alg_result->ht[i].upper_body_bbox.width*alg_result->ht[i].upper_body_bbox.height))
			{
				uint32_t temp_width = alg_result->ht[0].upper_body_bbox.width;
				uint32_t temp_height = alg_result->ht[0].upper_body_bbox.height;
				uint32_t temp_x = alg_result->ht[0].upper_body_bbox.x;
				uint32_t temp_y = alg_result->ht[0].upper_body_bbox.y;
				uint32_t temp_score = alg_result->ht[0].upper_body_score;
				alg_result->ht[0].upper_body_bbox.width = alg_result->ht[i].upper_body_bbox.width;
				alg_result->ht[0].upper_body_bbox.height = alg_result->ht[i].upper_body_bbox.height;
				alg_result->ht[0].upper_body_bbox.x = alg_result->ht[i].upper_body_bbox.x;
				alg_result->ht[0].upper_body_bbox.y = alg_result->ht[i].upper_body_bbox.y;
				alg_result->ht[0].upper_body_score = alg_result->ht[i].upper_body_score;

				alg_result->ht[i].upper_body_bbox.width = temp_width;
				alg_result->ht[i].upper_body_bbox.height = temp_height;
				alg_result->ht[i].upper_body_bbox.x = temp_x;
				alg_result->ht[i].upper_body_bbox.y = temp_y;
				alg_result->ht[i].upper_body_score = temp_score;
			}
		}

		/**copy face detect result to struct_fm_algoResult_with_fps - alg_fm_result*/
		for(int i=0;i<MAX_TRACKED_ALGO_RES;i++)
		{
			alg_fm_result->face_bbox[i].x = (uint16_t)alg_result->ht[i].upper_body_bbox.x;
			alg_fm_result->face_bbox[i].y = (uint16_t)alg_result->ht[i].upper_body_bbox.y;
			alg_fm_result->face_bbox[i].width = (uint16_t)alg_result->ht[i].upper_body_bbox.width;
			alg_fm_result->face_bbox[i].height = (uint16_t)alg_result->ht[i].upper_body_bbox.height;
			alg_fm_result->face_bbox[i].face_score = (uint16_t)alg_result->ht[i].upper_body_score;
		}
		alg_fm_result->num_tracked_face_targets = alg_result->num_tracked_human_targets;
		xprintf("Num Faces: %d\n", (int)alg_fm_result->num_tracked_face_targets);

		//crop face area to crop_img
		xprintf("crop: x[%d] y[%d] w[%d] h[%d]\n", alg_fm_result->face_bbox[0].x, alg_fm_result->face_bbox[0].y, alg_fm_result->face_bbox[0].width, alg_fm_result->face_bbox[0].height);
		if (alg_fm_result->face_bbox[0].width < img_w / 2 && alg_fm_result->face_bbox[0].height < img_h / 2)
		{
			hx_lib_image_copy_helium((uint8_t*)raw_addr, (uint8_t*)crop_img, img_w, img_h, ch, 
					alg_fm_result->face_bbox[0].x, alg_fm_result->face_bbox[0].y, 
					alg_fm_result->face_bbox[0].width, alg_fm_result->face_bbox[0].height);

			if(alg_fm_result->face_bbox[0].height > alg_fm_result->face_bbox[0].width)
			{
				int diff = alg_fm_result->face_bbox[0].height - alg_fm_result->face_bbox[0].width;
				pad_sz = alg_fm_result->face_bbox[0].height;

				xprintf("pad: w[%d] h[%d] ch[%d] diff[%d] pad[%d]\n", alg_fm_result->face_bbox[0].width, alg_fm_result->face_bbox[0].height, ch, diff, pad_sz);
				hx_lib_pad_image((uint8_t*)crop_img, (uint8_t*)pad_img,
						alg_fm_result->face_bbox[0].width, alg_fm_result->face_bbox[0].height, ch,
						0, 0, (diff / 2), (diff / 2 + diff % 2), pad_sz, pad_sz);/**pad_top, pad_bottom, pad_left,  pad_right**/

			}
			else if(alg_fm_result->face_bbox[0].width > alg_fm_result->face_bbox[0].height)
			{
				int diff = alg_fm_result->face_bbox[0].width - alg_fm_result->face_bbox[0].height;
				pad_sz = alg_fm_result->face_bbox[0].width;

				xprintf("Padding image: w[%d] h[%d] ch[%d] diff[%d] pad[%d]\n", alg_fm_result->face_bbox[0].width, alg_fm_result->face_bbox[0].height, ch, diff, pad_sz);
				hx_lib_pad_image((uint8_t*)crop_img, (uint8_t*)pad_img,
						alg_fm_result->face_bbox[0].width, alg_fm_result->face_bbox[0].height, ch,
						(diff / 2), (diff / 2 + diff % 2) , 0,  0, pad_sz, pad_sz);/**pad_top, pad_bottom, pad_left,  pad_right**/
			}
			else
			{
				pad_sz = alg_fm_result->face_bbox[0].width;

				memcpy((void *)pad_img, (void *)crop_img, sizeof(uint8_t) * pad_sz * pad_sz * ch);
			}

			w_scale = (float)(pad_sz- 1) / (FM_INPUT_TENSOR_WIDTH - 1);
			h_scale = (float)(pad_sz - 1) / (FM_INPUT_TENSOR_HEIGHT - 1);
			xprintf("Resizing image\n");
			hx_lib_image_resize_helium((uint8_t*)pad_img, (uint8_t*)resized_img,
						pad_sz, pad_sz, ch, \
						FM_INPUT_TENSOR_WIDTH, FM_INPUT_TENSOR_HEIGHT,w_scale,h_scale);
			xprintf("Color conversion\n");
			Y_to_YYY((uint8_t*)resized_img, (int8_t*)fm_input->data.int8, FM_INPUT_TENSOR_WIDTH, FM_INPUT_TENSOR_HEIGHT);

			xprintf("Running inference\n");
			invoke_status = fm_int_ptr->Invoke();
			if(invoke_status != kTfLiteOk)
			{
				xprintf("face mesh invoke fail\n");
				return -1;
			}
			else
			{
				xprintf("face mesh invoke pass\n");
			}
			blazeface_mesh_post_procees(fm_output, fm_output2, alg_fm_result);

			if(alg_fm_result->score>=0.35)
			{
				xprintf("Computing angle\n");

				compute_ypr_face_mesh(alg_fm_result);
				compute_ANGLE_face_mesh(alg_fm_result);
				printf("alg_fm_result.yaw: %f\r\n",alg_fm_result->face_angle.yaw);
				printf("alg_fm_result.pitch: %f\r\n",alg_fm_result->face_angle.pitch);
				printf("alg_fm_result.roll: %f\r\n",alg_fm_result->face_angle.roll);
				
				printf("alg_fm_result.MAR: %f\r\n",alg_fm_result->face_angle.MAR);
				printf("alg_fm_result.REAR: %f\r\n",alg_fm_result->face_angle.REAR);
				printf("alg_fm_result.LEAR: %f\r\n",alg_fm_result->face_angle.LEAR);
			}
		}
	}

	SystemGetTick(&systick_2, &loop_cnt_2);
	algo_tick = (loop_cnt_2-loop_cnt_1)*CPU_CLK+(systick_1-systick_2);				
	alg_fm_result->algo_tick = algo_tick + capture_image_tick;				

#ifdef UART_SEND_ALOGO_RESEULT
	uint32_t judge_case_data;
	uint32_t g_trans_type;
	hx_drv_swreg_aon_get_appused1(&judge_case_data);
	g_trans_type = (judge_case_data>>16);
	if( g_trans_type == 0 || g_trans_type == 2)// transfer type is (UART) or (UART & SPI) 
	{
		//invalid dcache to let uart can send the right jpeg img out
		hx_InvalidateDCache_by_Addr((volatile void *)app_get_jpeg_addr(), sizeof(uint8_t) *app_get_jpeg_sz());

		el_img_t temp_el_jpg_img = el_img_t{};
		temp_el_jpg_img.data = (uint8_t *)app_get_jpeg_addr();
		temp_el_jpg_img.size = app_get_jpeg_sz();
		temp_el_jpg_img.width = app_get_raw_width();
		temp_el_jpg_img.height = app_get_raw_height();
		temp_el_jpg_img.format = EL_PIXEL_FORMAT_JPEG;
		temp_el_jpg_img.rotate = EL_PIXEL_ROTATE_0;

		std::forward_list<el_fm_point_t> el_fm_point_algo;

		el_fm_point_t temp_el_fm_point_algo;
		temp_el_fm_point_algo.el_box.x = alg_fm_result->face_bbox[0].x;
		temp_el_fm_point_algo.el_box.y = alg_fm_result->face_bbox[0].y;
		temp_el_fm_point_algo.el_box.w = alg_fm_result->face_bbox[0].width;
		temp_el_fm_point_algo.el_box.h = alg_fm_result->face_bbox[0].height;
		temp_el_fm_point_algo.el_box.score = alg_fm_result->face_bbox[0].face_score;
		temp_el_fm_point_algo.el_box.target = 0;
		for(int c=0;c<FACE_MESH_POINT_NUM;c++)
		{
			
			temp_el_fm_point_algo.el_fm_point[c].x = alg_fm_result->fmr[c].x;
			temp_el_fm_point_algo.el_fm_point[c].y = alg_fm_result->fmr[c].y;
			temp_el_fm_point_algo.el_fm_point[c].score = temp_el_fm_point_algo.el_box.score;
			temp_el_fm_point_algo.el_fm_point[c].target = 0;
		}

		temp_el_fm_point_algo.el_fm_angle.yaw = alg_fm_result->face_angle.yaw * 100.0;
		temp_el_fm_point_algo.el_fm_angle.pitch = alg_fm_result->face_angle.pitch* 100.0;
		temp_el_fm_point_algo.el_fm_angle.roll = alg_fm_result->face_angle.roll* 100.0;
		temp_el_fm_point_algo.el_fm_angle.MAR = alg_fm_result->face_angle.MAR* 100.0;
		temp_el_fm_point_algo.el_fm_angle.LEAR = alg_fm_result->face_angle.LEAR* 100.0;
		temp_el_fm_point_algo.el_fm_angle.REAR = alg_fm_result->face_angle.REAR* 100.0;

		temp_el_fm_point_algo.el_fm_angle.left_iris_theta = alg_fm_result->left_iris_theta* 100.0;
		temp_el_fm_point_algo.el_fm_angle.left_iris_phi = alg_fm_result->left_iris_phi* 100.0;
		temp_el_fm_point_algo.el_fm_angle.right_iris_theta = alg_fm_result->right_iris_theta* 100.0;
		temp_el_fm_point_algo.el_fm_angle.right_iris_phi = alg_fm_result->right_iris_phi* 100.0;

		el_fm_point_algo.emplace_front(temp_el_fm_point_algo);

		std::forward_list<el_box_t> el_fm_face_bbox_algo;

		el_box_t temp_el_fm_face_bbox_algo;
		for(int i = 0; i < MAX_TRACKED_ALGO_RES;i++)
		{
			temp_el_fm_face_bbox_algo.x = alg_fm_result->face_bbox[i].x;
			temp_el_fm_face_bbox_algo.y = alg_fm_result->face_bbox[i].y;
			temp_el_fm_face_bbox_algo.w = alg_fm_result->face_bbox[i].width;
			temp_el_fm_face_bbox_algo.h = alg_fm_result->face_bbox[i].height;
			temp_el_fm_face_bbox_algo.score = alg_fm_result->face_bbox[i].face_score;
			temp_el_fm_face_bbox_algo.target = i;

			el_fm_face_bbox_algo.emplace_front(temp_el_fm_face_bbox_algo);
		}

		VisionEventFaceCoordinates face_coords;
		face_coords.num_faces = alg_fm_result->face_bbox[0].face_score > 0.35 ? 1 : 0;
		xprintf("num_faces: %d\n", (int)(face_coords.num_faces));
		for (uint32_t i = 0; i < face_coords.num_faces; ++i)
		{
			static const size_t kMouthLandmarkIndex = 13;
			static const size_t kLeftTempleLandmarkIndex = 352;
			static const size_t kRightTempleLandmarkIndex = 123;

			float z = 0;
			
			float mouth_x, mouth_y;
			float lhs_x, lhs_y;
			float rhs_x, rhs_y;

			uint16_t lhs_u = el_fm_point_algo.front().el_fm_point[kLeftTempleLandmarkIndex].x;
			uint16_t rhs_u = el_fm_point_algo.front().el_fm_point[kRightTempleLandmarkIndex].x;
			float face_width_pixels = lhs_u - rhs_u;

			if (face_width_pixels > 0)
			{
				xprintf("undistort\n");
				undistort(
					static_cast<float>(el_fm_point_algo.front().el_fm_point[kMouthLandmarkIndex].x),
					static_cast<float>(el_fm_point_algo.front().el_fm_point[kMouthLandmarkIndex].y),
					g_intrinsics, &mouth_x, &mouth_y);
				xprintf("undistort done\n");
				
				xprintf("%d %d %d\n", 
					static_cast<int>(el_fm_point_algo.front().el_fm_point[kMouthLandmarkIndex].x),
					static_cast<int>(el_fm_point_algo.front().el_fm_point[kMouthLandmarkIndex].y),
					static_cast<int>(face_width_pixels));

				static const float kExpectedFaceWidthCm = 16;
				z = kExpectedFaceWidthCm * g_intrinsics->fx / face_width_pixels;
				xprintf("z = %d\n", static_cast<int>(z));
			}

			face_coords.face_coords[i].x = mouth_x * z; 
			face_coords.face_coords[i].y = mouth_y * z;
			face_coords.face_coords[i].z = z;
		}

		std::string s = face_coords_2_json_str(face_coords);
		xprintf("got the string\n");
		// xprintf("%s\n", s.c_str());
		// send_device_id();
		// std::string concatenated_data = concat_strings(
		// 	//", ", fm_face_bbox_results_2_json_str(el_fm_face_bbox_algo),
		// 	// ", ", algo_tick_2_json_str(algo_tick),
		// 	// ", ", fm_point_results_2_json_str(el_fm_point_algo),
		// 	", ", face_coords_2_json_str(face_coords),
		// 	", ", img_2_json_str(&temp_el_jpg_img),
		// 	", ", asd_result_2_json_str(*asd_result)
		// );

		// event_reply(concatenated_data);

		
		
		// event_reply(
		// 	concat_strings(
		// 		//", ", fm_face_bbox_results_2_json_str(el_fm_face_bbox_algo), 
		// 		", ", algo_tick_2_json_str(algo_tick),
		// 		", ", fm_point_results_2_json_str(el_fm_point_algo),
		// 		", ", face_coords_2_json_str(face_coords), 
		// 		", ", img_2_json_str(&temp_el_jpg_img)),
		// 		", ", asd_result_2_json_str(asd_result));

		
		// Serialize the data
		auto binary_data = serialize_binary_data(face_coords, temp_el_jpg_img, *asd_result);

		// Send the binary data
		if(send_bytes(binary_data.data(), binary_data.size()) == EL_OK) {
			printf("Send binary data successfully, size: %d\n", (int)binary_data.size());
		}

	}

	set_model_change_by_uart();

	SystemGetTick(&systick_1, &loop_cnt_1);

	//recapture image
	sensordplib_retrigger_capture();

	SystemGetTick(&systick_2, &loop_cnt_2);
	capture_image_tick = (loop_cnt_2-loop_cnt_1)*CPU_CLK+(systick_1-systick_2);				
#endif

	return ercode;
}

int cv_fd_fm_deinit()
{
	free(fd_net.branchs);
	return 0;
}