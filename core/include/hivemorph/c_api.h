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
/* Bounded double-precision spectral estimator; independent of legacy ABI v1. */
#define HM_SPECTRAL_MAX_N 32
typedef struct hm_spectral hm_spectral;
typedef struct hm_spectral_result {
    double wind[3], largest[3], critical[3], ipr[3], effective[3];
    double local_fault[HM_SPECTRAL_MAX_N], anomaly[HM_SPECTRAL_MAX_N], quarantined[HM_SPECTRAL_MAX_N];
    size_t samples;
} hm_spectral_result;
HM_API hm_spectral* hm_spectral_create(size_t nodes, size_t window, const double* sigma,
                                        size_t sigma_count, double c_tw, double alpha,
                                        double local_max, double kappa);
HM_API void hm_spectral_destroy(hm_spectral* filter);
HM_API int hm_spectral_reset(hm_spectral* filter);
/* node-major xyz values, no missing samples. 0 warming, 1 ready, -1 invalid. */
HM_API int hm_spectral_update(hm_spectral* filter, const double* values, size_t count,
                              hm_spectral_result* output);
/* Optional extended update: outputs full eigensystems in axis-major,
 * mode-major, node-major order. Counts must be 3*N and 3*N*N respectively.
 * The original ABI and update are unchanged. During warmup these are zero. */
HM_API int hm_spectral_update_modes(hm_spectral* filter, const double* values, size_t count,
                                   hm_spectral_result* output, double* eigenvalues, size_t eigenvalue_count,
                                   double* modes, size_t mode_count);
/* Experimental acceleration-residual RBF; not a validated wind velocity estimator. */
typedef struct hm_rbf hm_rbf;
typedef struct hm_rbf_result { double mean[3], variance[3]; size_t used, active; } hm_rbf_result;
HM_API hm_rbf* hm_rbf_create(const double* sigma, size_t sigma_count, double length_space,
                             double length_time, double signal_std, double jitter, double max_age,
                             double max_distance, double advection_scale_s);
HM_API void hm_rbf_destroy(hm_rbf* field);
HM_API int hm_rbf_reset(hm_rbf* field);
HM_API int hm_rbf_add(hm_rbf* field, size_t owner, const double* position, size_t position_count,
                      double timestamp, const double* residual, size_t residual_count, double gamma);
HM_API int hm_rbf_predict(const hm_rbf* field, size_t excluded_owner, const double* position,
                          size_t position_count, double timestamp, hm_rbf_result* output);
/* Standalone graph diagnostic, not an integrated classifier or admission policy. */
typedef struct hm_spatial_result {
    double dirichlet, degree[HM_SPECTRAL_MAX_N], divergence[HM_SPECTRAL_MAX_N], gamma[HM_SPECTRAL_MAX_N];
} hm_spatial_result;
HM_API int hm_spatial_diagnostics(size_t nodes, const double* positions, size_t positions_count,
                                  const double* mode, size_t mode_count,
                                  const double* innovation, size_t innovation_count,
                                  double length, double radius, double min_degree, hm_spatial_result* output);
/* Single-rotor projection. Columns are four 6-tuples:
 * world acceleration xyz (m/s^2), body torque xyz (N m). */
typedef struct hm_mixer_result {
    double environmental_acceleration[3], unexplained_torque[3], loss_fraction;
    size_t rotor;
    unsigned char fault_suspected, explained;
} hm_mixer_result;
HM_API int hm_project_mixer_residual(const double* acceleration, size_t acceleration_count,
                                     const double* torque, size_t torque_count,
                                     const double* columns, size_t columns_count, hm_mixer_result* output);
/* Experimental spatial RMT + RBF core; complete synchronized observed batch.
 * Not a security guarantee or flight controller. N<=32, window<=64. */
typedef struct hm_hybrid hm_hybrid;
typedef struct hm_hybrid_result {
    size_t samples, anchors;
    double largest[3], critical[3], ipr[3], effective[3];
    double eigenvalues[3*HM_SPECTRAL_MAX_N], dirichlet[3*HM_SPECTRAL_MAX_N];
    unsigned char regime[3*HM_SPECTRAL_MAX_N]; /* 0 bulk, 1 smooth, 2 local, 3 rough, 4 unsupported */
    double prediction[3*HM_SPECTRAL_MAX_N], variance[3*HM_SPECTRAL_MAX_N];
    double innovation[3*HM_SPECTRAL_MAX_N], divergence[3*HM_SPECTRAL_MAX_N];
    double degree[HM_SPECTRAL_MAX_N], gamma[HM_SPECTRAL_MAX_N];
    unsigned char suspicious[HM_SPECTRAL_MAX_N], pending_scout[HM_SPECTRAL_MAX_N], local_fault[HM_SPECTRAL_MAX_N];
} hm_hybrid_result;
HM_API hm_hybrid* hm_hybrid_create(size_t nodes, size_t window, const double* sigma, size_t sigma_count,
                                    double length, double radius, double min_degree);
typedef struct hm_peeling_result {
    unsigned char removed[HM_SPECTRAL_MAX_N];
    double initial_energy, final_energy;
} hm_peeling_result;
HM_API int hm_peel_spatial_mode(size_t nodes, const double* positions, size_t positions_count,
                                const double* mode, size_t mode_count, const double* innovation, size_t innovation_count,
                                double length, double radius, double min_degree, double max_energy,
                                double min_divergence, double min_innovation, hm_peeling_result* output);

/* Opt-in experimental per-axis masking and robust policy. */
HM_API hm_hybrid* hm_hybrid_create_masked(size_t nodes, size_t window, const double* sigma, size_t sigma_count,
                                          double length, double radius, double min_degree);
typedef struct hm_hybrid_prediction {
    double mean[3], variance[3];
    size_t used_axis[3], active;
} hm_hybrid_prediction;
HM_API int hm_hybrid_predict_masked(const hm_hybrid* filter, size_t excluded_owner,
                                     const double* position, size_t position_count,
                                     double timestamp, hm_hybrid_prediction* output);
typedef struct hm_hybrid_prediction_v2 {
    double mean[3], variance[3];
    size_t used_axis[3], active, recent_validated_axis[3];
} hm_hybrid_prediction_v2;
HM_API int hm_hybrid_predict_v2(const hm_hybrid* filter, size_t excluded_owner,
                                 const double* position, size_t position_count,
                                 double timestamp, hm_hybrid_prediction_v2* output);
typedef struct hm_hybrid_anchor_view {
    size_t owner;
    double position[3], residual[3], timestamp, gamma;
    unsigned char valid_axis[3];
} hm_hybrid_anchor_view;
/* Read-only snapshot of one accepted field anchor, invalid residual axes redacted. */
HM_API int hm_hybrid_anchor(const hm_hybrid* filter, size_t index, hm_hybrid_anchor_view* output);
HM_API void hm_hybrid_destroy(hm_hybrid* filter);
HM_API int hm_hybrid_reset(hm_hybrid* filter);
/* node-major xyz; fault flags are local observed hypotheses (0 or 1).
 * Invalid inputs do not update state or write output. */
HM_API int hm_hybrid_update(hm_hybrid* filter, const double* positions, size_t positions_count,
                             const double* residuals, size_t residuals_count,
                             const unsigned char* fault, size_t fault_count,
                             double timestamp, hm_hybrid_result* output);
HM_API int hm_hybrid_predict(const hm_hybrid* filter, size_t excluded_owner,
                              const double* position, size_t position_count,
                              double timestamp, hm_rbf_result* output);
#ifdef __cplusplus
}
#endif
#endif
