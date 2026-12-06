#ifndef HIVEMORPH_C_API_H
#define HIVEMORPH_C_API_H
#include <stddef.h>
#if defined(_WIN32)
#define HM_API __declspec(dllexport)
#else
#define HM_API __attribute__((visibility("default")))
#endif
#ifdef __cplusplus
extern "C" {
#endif

/* Opaque experimental estimator. Not for flight control. */
typedef struct hm_model hm_model;
enum hm_status { HM_ERROR = -2, HM_INVALID_SAMPLE = -1, HM_INITIALIZED = 0, HM_UPDATED = 1 };
HM_API int hm_api_version(void);
HM_API hm_model* hm_create(float learning_rate, float decay);
HM_API void hm_destroy(hm_model* model);
HM_API int hm_reset(hm_model* model);
/* Four residual floats: angular x/y/z, vertical. Counts must be exact. */
HM_API int hm_update(hm_model* model, const float* gyro, size_t gyro_count,
                     const float* accel, size_t accel_count, const float* motor, size_t motor_count,
                     float dt_s, float* residual, size_t residual_count);
HM_API int hm_get_state(const hm_model* model, float* latent, size_t latent_count, float* confidence);
#ifdef __cplusplus
}
#endif
#endif
