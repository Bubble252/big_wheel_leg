#include "global_workspace.h"
#include "string.h"
//全局变量定义，设备查验，状态机切换

SYSTEM_CONSTANT sys_const;
PHYSICS_DATA_t phy;
SYSTEM_VARIABLE_t sss;
CONTROLLER_OUTPUT_t ctrl_output;
SYSTEM_REF_t ref;
user_referee_t user_rf;

system_state_t sys_s;
// const WHEEL_LEG_TYPE wl_type = SCWL;
const WHEEL_LEG_TYPE wl_type = PCWL;

void global_workspace_init(void)
{
    /**********constant init*************/
    sys_const.Rw = 0.06;
    sys_const.Rl = 0.225;
    sys_const.Lc = 0.025;
    sys_const.mw = 0.668;
    sys_const.ml = 1.5;
    sys_const.mb = 22;
    sys_const.Iw = 0.006095730;
    sys_const.Ib = 0.372204084;
    sys_const.Iz = 0.608078099;
    sys_const.g = 9.78984;
    /**********pcwl***********/
    sys_const.p_leg.L1a = 0.15 / 2;
    sys_const.p_leg.L2a = 0.15 / 2;
    sys_const.p_leg.L1u = 0.15;
    sys_const.p_leg.L2u = 0.15;
    sys_const.p_leg.L1d = 0.27;
    sys_const.p_leg.L2d = 0.27;
    sys_const.p_leg.m1u = 0.2;
    sys_const.p_leg.m1d = 0.3;
    sys_const.p_leg.m2u = 0.2;
    sys_const.p_leg.m2d = 0.3;
    sys_const.p_leg.lamda_1u = 0.5;
    sys_const.p_leg.lamda_1d = 0.5;
    sys_const.p_leg.lamda_2u = 0.5;
    sys_const.p_leg.lamda_2d = 0.5;
    /**********scwl***********/
    sys_const.s_leg.theta1 = 164.7 * 3.1415926 / 180;
    sys_const.s_leg.d2 = 0.117;
    sys_const.s_leg.d3 = 0.098;
    sys_const.s_leg.d4 = 0.0665;
    sys_const.s_leg.d5 = 0.182;
    sys_const.s_leg.Lu = sys_const.s_leg.d3 + 0.12;
    sys_const.s_leg.Ld = 0.26;
    double m1 = 0.05594;
    double m2 = 0.062524;
    double m3 = 0.041385;
    double m4 = 0.579508 * 0.7;
    double m5 = 0.0577;
    double m6 = 0.358546 * 0.7;
    sys_const.s_leg.mLu = m1 + m2 + m3 + m4 + m5 + m6 * sys_const.s_leg.d4 / (sys_const.s_leg.Ld + sys_const.s_leg.d4);
    sys_const.s_leg.mLd = m6 * sys_const.s_leg.Ld / (sys_const.s_leg.Ld + sys_const.s_leg.d4);
    sys_const.s_leg.lamda_OB = 0.5;
    sys_const.s_leg.lamda_BC = 0.5;
    sys_const.s_leg.theta3 = 67.5 * 3.1415926 / 180;
    sys_const.s_leg.OS0 = 0.0465;
    sys_const.s_leg.BS1 = 0.05;
    sys_const.s_leg.Lp_max = 0.08;
    sys_const.s_leg.Ls = 0.225 - sys_const.s_leg.Lp_max;
    /**************matrix init************/
    sss.leg.left_Jf[0] = 2;
    sss.leg.left_Jf[1] = 2;
    sss.leg.left_Ji[0] = 2;
    sss.leg.left_Ji[1] = 2;
    sss.leg.left_Jmc_phi12[0] = 2;
    sss.leg.left_Jmc_phi12[1] = 2;
    sss.leg.left_Jmc_ltheta[0] = 2;
    sss.leg.left_Jmc_ltheta[1] = 2;
    sss.leg.right_Jf[0] = 2;
    sss.leg.right_Jf[1] = 2;
    sss.leg.right_Ji[0] = 2;
    sss.leg.right_Ji[1] = 2;
    sss.leg.right_Jmc_phi12[0] = 2;
    sss.leg.right_Jmc_phi12[1] = 2;
    sss.leg.right_Jmc_ltheta[0] = 2;
    sss.leg.right_Jmc_ltheta[1] = 2;
    /**************scwl matrix init************/
    sss.leg.left_Js0_phi12[0] = 2;
    sss.leg.left_Js0_phi12[1] = 2;
    sss.leg.left_Js1_phi12[0] = 2;
    sss.leg.left_Js1_phi12[1] = 2;
    sss.leg.left_Js0_ltheta[0] = 2;
    sss.leg.left_Js0_ltheta[1] = 2;
    sss.leg.left_Js1_ltheta[0] = 2;
    sss.leg.left_Js1_ltheta[1] = 2;
    sss.leg.right_Js0_phi12[0] = 2;
    sss.leg.right_Js0_phi12[1] = 2;
    sss.leg.right_Js1_phi12[0] = 2;
    sss.leg.right_Js1_phi12[1] = 2;
    sss.leg.right_Js0_ltheta[0] = 2;
    sss.leg.right_Js0_ltheta[1] = 2;
    sss.leg.right_Js1_ltheta[0] = 2;
    sss.leg.right_Js1_ltheta[1] = 2;
    /********************************************************************************************************************************************************************************************************************************/
    /****************************************************************SCWL K********************************************************************************************************************************************************/
    double K0[2 + 4 * 10] = {4, 10,
                             -3.76641937884358, -4.23442337288130, -1.96471797414887, -0.706991352806109, -12.0152277261021, -2.25592559180264, -5.48258156445305, -0.638018230173380, -9.77167399485396, -3.00867699578107,
                             -3.76641937884356, -4.23442337288128, 1.96471797414887, 0.706991352806108, -5.48258156445302, -0.638018230173377, -12.0152277261021, -2.25592559180263, -9.77167399485397, -3.00867699578106,
                             3.73972424900479, 4.04605406438389, -4.72051180905798, -1.92836361536474, 21.1492765866515, 3.33766029592675, -6.94491519719221, -0.473086627986556, -35.2942191017253, -10.5672504558609,
                             3.73972424900482, 4.04605406438392, 4.72051180905794, 1.92836361536474, -6.94491519719218, -0.473086627986553, 21.1492765866515, 3.33766029592674, -35.2942191017253, -10.5672504558609};
    memcpy((void *)sys_const.K_s.K0, (const void *)K0, sizeof(double) * 42);
    double K3[2 + 4 * 10] = {4, 10,
                             -4.10857242599882, -4.59387228482056, -2.26424369941668, -0.813671499132041, -12.3872387293181, -2.42571411705907, -6.12689901734067, -0.710469413986013, -10.9036727356357, -3.35512425083197,
                             -4.10857242599880, -4.59387228482053, 2.26424369941656, 0.813671499132037, -6.12689901734072, -0.710469413986013, -12.3872387293180, -2.42571411705907, -10.9036727356357, -3.35512425083196,
                             4.52297316975540, 4.87606165603478, -5.29365122226102, -2.10879230361468, 23.1758012403184, 3.98006416643011, -6.43888762239667, -0.520869434560933, -40.6400199636685, -12.1671577560576,
                             4.52297316975536, 4.87606165603473, 5.29365122226115, 2.10879230361468, -6.43888762239660, -0.520869434560932, 23.1758012403183, 3.98006416643011, -40.6400199636684, -12.1671577560576};
    memcpy((void *)sys_const.K_s.K3, (const void *)K3, sizeof(double) * 42);
    double K1[2 + 4 * 10] = {4, 10,
                             -4.54777701980653, -5.05724694309568, -2.70886499960944, -0.969528853316340, -12.8298715765080, -2.62825402895664, -6.99672209637731, -0.818694638613220, -12.6795547631943, -3.89720911108446,
                             -4.54777701980654, -5.05724694309571, 2.70886499960947, 0.969528853316342, -6.99672209637736, -0.818694638613227, -12.8298715765080, -2.62825402895665, -12.6795547631944, -3.89720911108447,
                             6.04657550375196, 6.49942301865981, -6.21258588577136, -2.39532654902349, 27.0722591981892, 5.21305769611976, -5.36754968396484, -0.600171462542031, -49.8383205932496, -14.9171823487459,
                             6.04657550375179, 6.49942301865968, 6.21258588577131, 2.39532654902349, -5.36754968396493, -0.600171462542039, 27.0722591981891, 5.21305769611975, -49.8383205932496, -14.9171823487460};
    memcpy((void *)sys_const.K_s.K1, (const void *)K1, sizeof(double) * 42);
    double K2[2 + 4 * 10] = {4, 10,
                             -2.98854208810469, -3.77344719339698, -2.63450914284761, -0.950401560019306, -12.0941019334759, -2.55840041906346, -6.01808760696060, -0.673693353045959, -12.0923896987638, -2.87437511921710,
                             -2.98854208810460, -3.77344719339692, 2.63450914284762, 0.950401560019307, -6.01808760696064, -0.673693353045953, -12.0941019334757, -2.55840041906346, -12.0923896987637, -2.87437511921709,
                             4.75008992765347, 5.85825990439585, -6.09927766712413, -2.35193545209081, 29.2419477921695, 5.94362724872931, -5.28987971157890, -0.521924964899345, -43.2955226052169, -9.20678399922680,
                             4.75008992765328, 5.85825990439570, 6.09927766712411, 2.35193545209081, -5.28987971157900, -0.521924964899374, 29.2419477921692, 5.94362724872929, -43.2955226052172, -9.20678399922682};
    memcpy((void *)sys_const.K_s.K2, (const void *)K2, sizeof(double) * 42);
    /********************************************************************************************************************************************************************************************************************************/
    /****************************************************************PCWL K**********************************************************************************************************************************************************/
    double Kp0[2 + 4 * 10] = {4, 10,
                              -3.76641937884358, -4.23442337288130, -1.96471797414887, -0.706991352806109, -12.0152277261021, -2.25592559180264, -5.48258156445305, -0.638018230173380, -9.77167399485396, -3.00867699578107,
                              -3.76641937884356, -4.23442337288128, 1.96471797414887, 0.706991352806108, -5.48258156445302, -0.638018230173377, -12.0152277261021, -2.25592559180263, -9.77167399485397, -3.00867699578106,
                              3.73972424900479, 4.04605406438389, -4.72051180905798, -1.92836361536474, 21.1492765866515, 3.33766029592675, -6.94491519719221, -0.473086627986556, -35.2942191017253, -10.5672504558609,
                              3.73972424900482, 4.04605406438392, 4.72051180905794, 1.92836361536474, -6.94491519719218, -0.473086627986553, 21.1492765866515, 3.33766029592674, -35.2942191017253, -10.5672504558609};
    memcpy((void *)sys_const.K_p.K0, (const void *)Kp0, sizeof(double) * 42);
    double Kp1[2 + 4 * 10] = {4, 10,
                              -4.23287341410828, -4.62659317059276, -2.63693487143546, -0.946618801938040, -11.8176340121111, -2.21721938270266, -6.33166306448959, -0.721068315828626, -12.0507499384424, -2.90054247807195,
                              -4.23287341410827, -4.62659317059275, 2.63693487143546, 0.946618801938041, -6.33166306448964, -0.721068315828628, -11.8176340121110, -2.21721938270266, -12.0507499384424, -2.90054247807194,
                              6.68777564584979, 7.04053758284128, -6.09156509627167, -2.36311592560034, 27.8004624874667, 4.94598043958148, -4.89550211343120, -0.321692061238739, -43.4879903404859, -9.20398986051258,
                              6.68777564584970, 7.04053758284119, 6.09156509627166, 2.36311592560034, -4.89550211343125, -0.321692061238756, 27.8004624874665, 4.94598043958147, -43.4879903404859, -9.20398986051258};
    memcpy((void *)sys_const.K_p.K1, (const void *)Kp1, sizeof(double) * 42);
    double Kp2[2 + 4 * 10] = {4, 10,
                              -2.98854208810469, -3.77344719339698, -2.63450914284761, -0.950401560019306, -12.0941019334759, -2.55840041906346, -6.01808760696060, -0.673693353045959, -12.0923896987638, -2.87437511921710,
                              -2.98854208810460, -3.77344719339692, 2.63450914284762, 0.950401560019307, -6.01808760696064, -0.673693353045953, -12.0941019334757, -2.55840041906346, -12.0923896987637, -2.87437511921709,
                              4.75008992765347, 5.85825990439585, -6.09927766712413, -2.35193545209081, 29.2419477921695, 5.94362724872931, -5.28987971157890, -0.521924964899345, -43.2955226052169, -9.20678399922680,
                              4.75008992765328, 5.85825990439570, 6.09927766712411, 2.35193545209081, -5.28987971157900, -0.521924964899374, 29.2419477921692, 5.94362724872929, -43.2955226052172, -9.20678399922682};
    memcpy((void *)sys_const.K_p.K2, (const void *)Kp2, sizeof(double) * 42);

    // default ref
    ref.L_d = 0.17;
    ref.Fi_k = 10;
    ref.F_jump = 0;
    ref.jump_flag = 0;
    if (wl_type == SCWL)
    {
        ref.Fg = sys_const.mb * sys_const.g;
        ref.forawrd_feed.Tlwl = 0;
        ref.forawrd_feed.Tlwr = 0;
        ref.forawrd_feed.Tbll = 0;
        ref.forawrd_feed.Tblr = 0;
        ref.forawrd_feed.Fxl = 0;
        ref.forawrd_feed.Fyl = 0;
        ref.forawrd_feed.Fxr = 0;
        ref.forawrd_feed.Fyl = 0;
        ref.x_d.s_d = 0;
        ref.x_d.d_s_d = 0;
        ref.x_d.phi_d = 0;
        ref.x_d.d_phi_d = 0;
        ref.x_d.theta_l_l_d = -0.1;
        ref.x_d.d_theta_l_l_d = 0;
        ref.x_d.theta_l_r_d = -0.1;
        ref.x_d.d_theta_l_r_d = 0;
        ref.x_d.theta_b_d = 0;
        ref.x_d.d_theta_b_d = 0;
        ref.step.step_L_d = 0.35;
        // x range set
        sys_const.x_range.d_s[0] = -3;
        sys_const.x_range.d_s[1] = 3;
        sys_const.x_range.phi[0] = -PI;
        sys_const.x_range.phi[1] = PI;
        sys_const.x_range.d_phi[0] = -PI * 2;
        sys_const.x_range.d_phi[1] = PI * 2;
        sys_const.x_range.theta_l_l[0] = -0.8;
        sys_const.x_range.theta_l_l[1] = 0.8;
        sys_const.x_range.theta_l_r[0] = -0.8;
        sys_const.x_range.theta_l_r[1] = 0.8;
        sys_const.x_range.theta_b[0] = -PI / 8;
        sys_const.x_range.theta_b[1] = PI / 8;
        // x_range_2
        sys_const.x_range_2.d_s[0] = -3;
        sys_const.x_range_2.d_s[1] = 3;
        sys_const.x_range_2.phi[0] = -PI;
        sys_const.x_range_2.phi[1] = PI;
        sys_const.x_range_2.d_phi[0] = -PI * 2;
        sys_const.x_range_2.d_phi[1] = PI * 2;
        sys_const.x_range_2.theta_l_l[0] = -PI / 2 + 0.4;
        sys_const.x_range_2.theta_l_l[1] = PI / 2 - 0.4;
        sys_const.x_range_2.theta_l_r[0] = -PI / 2 + 0.4;
        sys_const.x_range_2.theta_l_r[1] = PI / 2 - 0.4;
        sys_const.x_range_2.theta_b[0] = -PI / 3;
        sys_const.x_range_2.theta_b[1] = PI / 3;
    }
    if (wl_type == PCWL)
    {
        ref.Fg = sys_const.mb * sys_const.g;
        //
        ref.forawrd_feed.Tlwl = 0;
        ref.forawrd_feed.Tlwr = 0;
        ref.forawrd_feed.Tbll = 0.4;
        ref.forawrd_feed.Tblr = 0.4;
        ref.forawrd_feed.Fxl = 0;
        ref.forawrd_feed.Fyl = 0;
        ref.forawrd_feed.Fxr = 0;
        ref.forawrd_feed.Fyl = 0;
        ref.x_d.s_d = 0;
        ref.x_d.d_s_d = 0;
        ref.x_d.phi_d = 0;
        ref.x_d.d_phi_d = 0;
        ref.x_d.theta_l_l_d = -0.03;
        ref.x_d.d_theta_l_l_d = 0;
        ref.x_d.theta_l_r_d = -0.03;
        ref.x_d.d_theta_l_r_d = 0;
        ref.x_d.theta_b_d = 0;
        ref.x_d.d_theta_b_d = 0;
        ref.step.step_L_d = 0.3;
        // x range set
        sys_const.x_range.d_s[0] = -3;
        sys_const.x_range.d_s[1] = 3;
        sys_const.x_range.phi[0] = -PI;
        sys_const.x_range.phi[1] = PI;
        sys_const.x_range.d_phi[0] = -PI * 2;
        sys_const.x_range.d_phi[1] = PI * 2;
        sys_const.x_range.theta_l_l[0] = -0.4;
        sys_const.x_range.theta_l_l[1] = 0.4;
        sys_const.x_range.theta_l_r[0] = -0.4;
        sys_const.x_range.theta_l_r[1] = 0.4;
        sys_const.x_range.theta_b[0] = -PI / 8;
        sys_const.x_range.theta_b[1] = PI / 8;
    }

    // 自定义裁判系统初始化 默认血量冷却 1级
    user_rf.type = 0;
    user_rf.level = 1;
}
//血量冷却
void type0_refresh(void)
{
    switch (user_rf.level)
    {
    case 1:
        user_rf.var.chassis_power_limit = 45;
        user_rf.var.shooter_barrel_cooling_value = 40;
        user_rf.var.shooter_barrel_heat_limit = 50;
        break;
    case 2:
        user_rf.var.chassis_power_limit = 50;
        user_rf.var.shooter_barrel_cooling_value = 45;
        user_rf.var.shooter_barrel_heat_limit = 85;
        break;
    case 3:
        user_rf.var.chassis_power_limit = 55;
        user_rf.var.shooter_barrel_cooling_value = 50;
        user_rf.var.shooter_barrel_heat_limit = 120;
        break;
    case 4:
        user_rf.var.chassis_power_limit = 60;
        user_rf.var.shooter_barrel_cooling_value = 55;
        user_rf.var.shooter_barrel_heat_limit = 155;
        break;
    case 5:
        user_rf.var.chassis_power_limit = 65;
        user_rf.var.shooter_barrel_cooling_value = 60;
        user_rf.var.shooter_barrel_heat_limit = 190;
        break;
    case 6:
        user_rf.var.chassis_power_limit = 70;
        user_rf.var.shooter_barrel_cooling_value = 65;
        user_rf.var.shooter_barrel_heat_limit = 225;
        break;
    case 7:
        user_rf.var.chassis_power_limit = 75;
        user_rf.var.shooter_barrel_cooling_value = 70;
        user_rf.var.shooter_barrel_heat_limit = 260;
        break;
    case 8:
        user_rf.var.chassis_power_limit = 80;
        user_rf.var.shooter_barrel_cooling_value = 75;
        user_rf.var.shooter_barrel_heat_limit = 295;
        break;
    case 9:
        user_rf.var.chassis_power_limit = 90;
        user_rf.var.shooter_barrel_cooling_value = 80;
        user_rf.var.shooter_barrel_heat_limit = 330;
        break;
    case 10:
        user_rf.var.chassis_power_limit = 100;
        user_rf.var.shooter_barrel_cooling_value = 80;
        user_rf.var.shooter_barrel_heat_limit = 400;
        break;
    default:
        break;
    }
}
//功率冷却
void type1_refresh(void)
{
    switch (user_rf.level)
    {
    case 1:
        user_rf.var.chassis_power_limit = 60;
        user_rf.var.shooter_barrel_cooling_value = 40;
        user_rf.var.shooter_barrel_heat_limit = 50;
        break;
    case 2:
        user_rf.var.chassis_power_limit = 65;
        user_rf.var.shooter_barrel_cooling_value = 45;
        user_rf.var.shooter_barrel_heat_limit = 85;
        break;
    case 3:
        user_rf.var.chassis_power_limit = 70;
        user_rf.var.shooter_barrel_cooling_value = 50;
        user_rf.var.shooter_barrel_heat_limit = 120;
        break;
    case 4:
        user_rf.var.chassis_power_limit = 75;
        user_rf.var.shooter_barrel_cooling_value = 55;
        user_rf.var.shooter_barrel_heat_limit = 155;
        break;
    case 5:
        user_rf.var.chassis_power_limit = 80;
        user_rf.var.shooter_barrel_cooling_value = 60;
        user_rf.var.shooter_barrel_heat_limit = 190;
        break;
    case 6:
        user_rf.var.chassis_power_limit = 85;
        user_rf.var.shooter_barrel_cooling_value = 65;
        user_rf.var.shooter_barrel_heat_limit = 225;
        break;
    case 7:
        user_rf.var.chassis_power_limit = 90;
        user_rf.var.shooter_barrel_cooling_value = 70;
        user_rf.var.shooter_barrel_heat_limit = 260;
        break;
    case 8:
        user_rf.var.chassis_power_limit = 95;
        user_rf.var.shooter_barrel_cooling_value = 75;
        user_rf.var.shooter_barrel_heat_limit = 295;
        break;
    case 9:
        user_rf.var.chassis_power_limit = 100;
        user_rf.var.shooter_barrel_cooling_value = 80;
        user_rf.var.shooter_barrel_heat_limit = 330;
        break;
    case 10:
        user_rf.var.chassis_power_limit = 100;
        user_rf.var.shooter_barrel_cooling_value = 80;
        user_rf.var.shooter_barrel_heat_limit = 400;
        break;
    default:
        break;
    }
}
//血量爆发
void type2_refresh(void)
{
    switch (user_rf.level)
    {
    case 1:
        user_rf.var.chassis_power_limit = 45;
        user_rf.var.shooter_barrel_cooling_value = 10;
        user_rf.var.shooter_barrel_heat_limit = 200;
        break;
    case 2:
        user_rf.var.chassis_power_limit = 50;
        user_rf.var.shooter_barrel_cooling_value = 15;
        user_rf.var.shooter_barrel_heat_limit = 250;
        break;
    case 3:
        user_rf.var.chassis_power_limit = 55;
        user_rf.var.shooter_barrel_cooling_value = 20;
        user_rf.var.shooter_barrel_heat_limit = 300;
        break;
    case 4:
        user_rf.var.chassis_power_limit = 60;
        user_rf.var.shooter_barrel_cooling_value = 25;
        user_rf.var.shooter_barrel_heat_limit = 350;
        break;
    case 5:
        user_rf.var.chassis_power_limit = 65;
        user_rf.var.shooter_barrel_cooling_value = 30;
        user_rf.var.shooter_barrel_heat_limit = 400;
        break;
    case 6:
        user_rf.var.chassis_power_limit = 70;
        user_rf.var.shooter_barrel_cooling_value = 35;
        user_rf.var.shooter_barrel_heat_limit = 450;
        break;
    case 7:
        user_rf.var.chassis_power_limit = 75;
        user_rf.var.shooter_barrel_cooling_value = 40;
        user_rf.var.shooter_barrel_heat_limit = 500;
        break;
    case 8:
        user_rf.var.chassis_power_limit = 80;
        user_rf.var.shooter_barrel_cooling_value = 45;
        user_rf.var.shooter_barrel_heat_limit = 550;
        break;
    case 9:
        user_rf.var.chassis_power_limit = 90;
        user_rf.var.shooter_barrel_cooling_value = 50;
        user_rf.var.shooter_barrel_heat_limit = 600;
        break;
    case 10:
        user_rf.var.chassis_power_limit = 100;
        user_rf.var.shooter_barrel_cooling_value = 60;
        user_rf.var.shooter_barrel_heat_limit = 650;
        break;
    default:
        break;
    }
}
//功率爆发
void type3_refresh(void)
{
    switch (user_rf.level)
    {
    case 1:
        user_rf.var.chassis_power_limit = 60;
        user_rf.var.shooter_barrel_cooling_value = 10;
        user_rf.var.shooter_barrel_heat_limit = 200;
        break;
    case 2:
        user_rf.var.chassis_power_limit = 65;
        user_rf.var.shooter_barrel_cooling_value = 15;
        user_rf.var.shooter_barrel_heat_limit = 250;
        break;
    case 3:
        user_rf.var.chassis_power_limit = 70;
        user_rf.var.shooter_barrel_cooling_value = 20;
        user_rf.var.shooter_barrel_heat_limit = 300;
        break;
    case 4:
        user_rf.var.chassis_power_limit = 75;
        user_rf.var.shooter_barrel_cooling_value = 25;
        user_rf.var.shooter_barrel_heat_limit = 350;
        break;
    case 5:
        user_rf.var.chassis_power_limit = 80;
        user_rf.var.shooter_barrel_cooling_value = 30;
        user_rf.var.shooter_barrel_heat_limit = 400;
        break;
    case 6:
        user_rf.var.chassis_power_limit = 85;
        user_rf.var.shooter_barrel_cooling_value = 35;
        user_rf.var.shooter_barrel_heat_limit = 450;
        break;
    case 7:
        user_rf.var.chassis_power_limit = 90;
        user_rf.var.shooter_barrel_cooling_value = 40;
        user_rf.var.shooter_barrel_heat_limit = 500;
        break;
    case 8:
        user_rf.var.chassis_power_limit = 95;
        user_rf.var.shooter_barrel_cooling_value = 45;
        user_rf.var.shooter_barrel_heat_limit = 550;
        break;
    case 9:
        user_rf.var.chassis_power_limit = 100;
        user_rf.var.shooter_barrel_cooling_value = 50;
        user_rf.var.shooter_barrel_heat_limit = 600;
        break;
    case 10:
        user_rf.var.chassis_power_limit = 100;
        user_rf.var.shooter_barrel_cooling_value = 60;
        user_rf.var.shooter_barrel_heat_limit = 650;
        break;
    default:
        break;
    }
}

void user_rf_refresh(void)
{
    switch (user_rf.type)
    {
    case 0:
        type0_refresh();
        break;
    case 1:
        type1_refresh();
        break;
    case 2:
        type2_refresh();
        break;
    case 3:
        type3_refresh();
        break;
    default:
        break;
    }
}
