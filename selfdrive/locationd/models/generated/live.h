#pragma once
#include "rednose/helpers/common_ekf.h"
extern "C" {
void live_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_9(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_12(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_35(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_32(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_33(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_H(double *in_vec, double *out_2088793681363175845);
void live_err_fun(double *nom_x, double *delta_x, double *out_5960437153318482499);
void live_inv_err_fun(double *nom_x, double *true_x, double *out_7463086648449446419);
void live_H_mod_fun(double *state, double *out_6791107610623530210);
void live_f_fun(double *state, double dt, double *out_7053828120489679946);
void live_F_fun(double *state, double dt, double *out_1448993055734466354);
void live_h_4(double *state, double *unused, double *out_8987161881310966134);
void live_H_4(double *state, double *unused, double *out_8406753298359916911);
void live_h_9(double *state, double *unused, double *out_8871069620301431890);
void live_H_9(double *state, double *unused, double *out_8165563651730326266);
void live_h_10(double *state, double *unused, double *out_8911794107026692139);
void live_H_10(double *state, double *unused, double *out_7463002100875505754);
void live_h_12(double *state, double *unused, double *out_1326110938406915568);
void live_H_12(double *state, double *unused, double *out_3387296890327955116);
void live_h_35(double *state, double *unused, double *out_136373905617671474);
void live_H_35(double *state, double *unused, double *out_641733858002941407);
void live_h_32(double *state, double *unused, double *out_7775340448590512442);
void live_H_32(double *state, double *unused, double *out_9187953595050333011);
void live_h_13(double *state, double *unused, double *out_2340372745698985482);
void live_H_13(double *state, double *unused, double *out_8319831646756984785);
void live_h_14(double *state, double *unused, double *out_8871069620301431890);
void live_H_14(double *state, double *unused, double *out_8165563651730326266);
void live_h_33(double *state, double *unused, double *out_7445784687508418570);
void live_H_33(double *state, double *unused, double *out_2508823146635916197);
void live_predict(double *in_x, double *in_P, double *in_Q, double dt);
}