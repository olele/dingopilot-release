#pragma once
#include "rednose/helpers/common_ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_1366190322698832460);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_6661568626054266369);
void car_H_mod_fun(double *state, double *out_7704976434582881070);
void car_f_fun(double *state, double dt, double *out_3974367493038826287);
void car_F_fun(double *state, double dt, double *out_3384473163697505655);
void car_h_25(double *state, double *unused, double *out_3681422185899802869);
void car_H_25(double *state, double *unused, double *out_1148370331844224295);
void car_h_24(double *state, double *unused, double *out_3849051325466286247);
void car_H_24(double *state, double *unused, double *out_164304461002910627);
void car_h_30(double *state, double *unused, double *out_3524235517548673724);
void car_H_30(double *state, double *unused, double *out_5768320009647392460);
void car_h_26(double *state, double *unused, double *out_5940539384154037127);
void car_H_26(double *state, double *unused, double *out_4889873650718280519);
void car_h_27(double *state, double *unused, double *out_8683095453560648514);
void car_H_27(double *state, double *unused, double *out_3452472590787889276);
void car_h_29(double *state, double *unused, double *out_8525908785209519369);
void car_H_29(double *state, double *unused, double *out_767477934673072181);
void car_h_28(double *state, double *unused, double *out_5646309402116315829);
void car_H_28(double *state, double *unused, double *out_3202205046092114058);
void car_h_31(double *state, double *unused, double *out_2906405740576492294);
void car_H_31(double *state, double *unused, double *out_1117724369967263867);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_mass(double x);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}