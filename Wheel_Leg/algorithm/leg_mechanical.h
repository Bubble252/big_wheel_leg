#ifndef LEG_MECHANICAL_H
#define LEG_MECHANICAL_H
//这些数组都为矩阵，第二位为第一个数据，前两位表示矩阵维度信息
void leg_kinematics(double phi1, double phi2, double L1a, double L2a, double L1u, double L2u, double L1d, double L2d,
                    double m1u, double m2u, double m1d, double m2d, double lamda_1u, double lamda_2u, double lamda_1d, double lamda_2d,
                    double *l, double *theta, double *Jf, double *Ji, double *Jmc_phi12, double *Jmc_ltheta);
void getFu(double T1, double T2, double ml, double g, double Ji[2 + 4], double Jmc_ltheta[2 + 4], double *F, double *Tbl);
void getTout(double F_needed, double Tbl_needed, double ml, double g, double Jf[2 + 4], double Jmc_phi12[2 + 4], double *T1out, double *T2out);

void vector_len_thetax(double x1, double y1, double x0, double y0, double *len, double *thetax);
void S0S1topresentage(double S0S1, double Ls, double Lp_max, double *presentage);
void presentage2force(double presentage, double *force);
void leg_kinematics_2(double phi1, double phi2, double theta1, double d2, double d3, double d4, double d5, double Lu,
                      double Ld, double mLu, double mLd, double lamda_OB, double lamda_BC, double theta3, double OS0, double BS1,
                      double *l, double *theta, double *x_mc, double *y_mc, double *Jf, double *Ji, double *Jmc_phi12, double *Jmc_ltheta,
                      double *Js0_phi12, double *Js1_phi12, double *Js0_ltheta, double *Js1_ltheta, double *S0S1, double *phi_s);
void ddtheta_ddl_calc(double l, double theta, double a[2], double *ddtheta, double *ddl);
void support_force_calc(double T1, double T2, double Ji[2 + 4], double Jmc_ltheta[2 + 4],
                        double a[2], double ml, double Il, double dd_theta, double *Tbl, double *F);
double get_Tf(double xmc, double xC, double F1, double F2, double *Tf);
#endif // LEG_MECHANICAL_H
