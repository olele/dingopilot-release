#pragma once
#include "rednose/helpers/common_ekf.h"
extern "C" {
void gnss_update_6(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void gnss_update_20(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void gnss_update_7(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void gnss_update_21(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void gnss_err_fun(double *nom_x, double *delta_x, double *out_2519167519173211871);
void gnss_inv_err_fun(double *nom_x, double *true_x, double *out_1709169092233517863);
void gnss_H_mod_fun(double *state, double *out_4707386909882149567);
void gnss_f_fun(double *state, double dt, double *out_7211764079965962248);
void gnss_F_fun(double *state, double dt, double *out_4980143719983719073);
void gnss_h_6(double *state, double *sat_pos, double *out_1526229259724724801);
void gnss_H_6(double *state, double *sat_pos, double *out_7584632327865073082);
void gnss_h_20(double *state, double *sat_pos, double *out_1104267317467552368);
void gnss_H_20(double *state, double *sat_pos, double *out_5281273670738402344);
void gnss_h_7(double *state, double *sat_pos_vel, double *out_8107829163413592769);
void gnss_H_7(double *state, double *sat_pos_vel, double *out_5994618931301497832);
void gnss_h_21(double *state, double *sat_pos_vel, double *out_8107829163413592769);
void gnss_H_21(double *state, double *sat_pos_vel, double *out_5994618931301497832);
void gnss_predict(double *in_x, double *in_P, double *in_Q, double dt);
}