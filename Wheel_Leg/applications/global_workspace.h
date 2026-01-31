#ifndef GLOBAL_WORKSPACE_H
#define GLOBAL_WORKSPACE_H

#include "cm_device.h"

#ifndef PI
#define PI (3.14159265358979311599796346854418516159057617)
#endif

typedef enum
{
    PCWL = 1,
    SCWL = 2
} WHEEL_LEG_TYPE;

typedef enum
{
    DEVICES_INIT = 0,
    DEVICES_OK = 1,
    CHASSIS_DEAD = 2,
    NO_RC_CMD = 3,
} DEVICES_STATE;
typedef enum
{
    SLEEPING = 0,
    RECOVERING = 1,
    NORMAL = 2,
} CMD_STATE;
typedef enum
{
    BODY_OK = 0,
    LEG_ERROR = 2,
    LEG_DANGER = 3,
    OFF_GROUND = 6,
    BODY_DANGER = 7,
    BODY_ERROR_1 = 8,
    BODY_ERROR_2 = 9,
    LEG_FOR_STEP = 11,
} BODY_POS_STATE;

typedef struct
{
    DEVICES_STATE device_state;
    CMD_STATE cmd_state;
    BODY_POS_STATE body_state;
} system_state_t;

typedef struct
{
    //单位均为rad
    struct
    {
        double theta_w_l;
        double theta_w_r;
        double angle1_l; // 1为前腿
        double angle2_l; // 2为后腿
        double angle1_r;
        double angle2_r;
        double d_theta_w_l;
        double d_theta_w_r;
        double d_angle1_l;
        double d_angle2_l;
        double d_angle1_r;
        double d_angle2_r;
        double last_d_angle1_l;
        double last_d_angle2_l;
        double last_d_angle1_r;
        double last_d_angle2_r;
        double dd_angle1_l;
        double dd_angle2_l;
        double dd_angle1_r;
        double dd_angle2_r;
        double T1_l;
        double T2_l;
        double T1_r;
        double T2_r;
    } motors_data;
    struct
    {
        // 0 1 2 x轴 y轴 z轴
        float gyro[3];
        float euler[3];
        float euler_degree[3];
        float yawTotal;   //从启动开始计算yaw轴总角度
        int yaw_ring_num; //从启动开始计算总圈数
    } pos_data;           //多个imu的融合数据
    struct
    {
        // double s;
        // double vel;
        double delta_s;
        // 0 1 2 x轴 y轴 z轴
        float accel[3];
        float accel_wc[3]; // world coordination
    } motion_data;
    struct
    {
        double left_accel[2];
        double right_accel[2];
    } leg_accel;
    struct
    {
        float accel[3];
        float gyro[3];
    } c_imu;

} PHYSICS_DATA_t;

typedef struct
{
    struct
    {
        double s;
        double d_s;
        double phi;
        double d_phi;
        double theta_l_l;
        double d_theta_l_l;
        double theta_l_r;
        double d_theta_l_r;
        double theta_b;
        double d_theta_b;
        //非控制模型的变量
        double dll;
        double dlr;
    } x; // state_vector 状态变量
    struct
    {
        double s;
        double d_s;
        double phi;
        double d_phi;
        double theta_l_l;
        double d_theta_l_l;
        double theta_l_r;
        double d_theta_l_r;
        double theta_b;
        double d_theta_b;
    } e_x;

    struct
    {
        double min_l;
        double max_theta;
        double general_theta[2];          //左和右
        double general_theta_integral[2]; //左和右
        //腿部坐标 位置和速度
        double xy_l[2];
        double xy_r[2];
        double vel_xy_l[2];
        double vel_xy_r[2];
        //腿部质心位置
        double left_xmc;
        double left_ymc;
        double right_xmc;
        double right_ymc;
        /*left_l,left_theta,left_Jf,left_Ji,left_Jmc_phi12,left_Jmc_ltheta*/
        double left_l; //左腿长
        double left_theta;
        double d_left_l;
        double d_left_theta;
        double left_Jf[2 + 4];
        double left_Ji[2 + 4];
        double left_Jmc_phi12[2 + 4];
        double left_Jmc_ltheta[2 + 4];
        //氮气弹簧部分
        /*Js0_phi12,Js1_phi12,Js0_ltheta,Js1_ltheta,S0S1,phi_s*/
        double left_Js0_phi12[2 + 4];
        double left_Js1_phi12[2 + 4];
        double left_Js0_ltheta[2 + 4];
        double left_Js1_ltheta[2 + 4];
        double left_S0S1;
        double left_phi_s;
        /*right_l,right_theta,right_Jf,right_Ji,right_Jmc_phi12,right_Jmc_ltheta*/
        double right_l; //右腿长
        double right_theta;
        double d_right_l;
        double d_right_theta;
        double right_Jf[2 + 4];
        double right_Ji[2 + 4];
        double right_Jmc_phi12[2 + 4];
        double right_Jmc_ltheta[2 + 4];
        //氮气弹簧部分
        /*Js0_phi12,Js1_phi12,Js0_ltheta,Js1_ltheta,S0S1,phi_s*/
        double right_Js0_phi12[2 + 4];
        double right_Js1_phi12[2 + 4];
        double right_Js0_ltheta[2 + 4];
        double right_Js1_ltheta[2 + 4];
        double right_S0S1;
        double right_phi_s;
        struct
        {
            double left_phi_M;
            double left_a_M[2]; // M点加速度向量，在机体坐标系下
            double left_ddtheta;
            double left_ddl;
            double right_phi_M;
            double right_a_M[2];
            double right_ddtheta;
            double right_ddl;
        } s_leg;
        struct
        {
            double left_F;
            double left_Tbl;
            double right_F;
            double right_Tbl;
        } support_force;

    } leg;
    struct
    {
        // left leg
        double T1_l;
        double T2_l;
        struct
        {
            double left_Fs;
            double left_pp;
        } left_spring;
        // right leg
        double T1_r;
        double T2_r;
        struct
        {
            double right_Fs;
            double right_pp;
        } right_spring;
    } conpensation; //氮气弹簧等价补偿关节电机输出大小

} SYSTEM_VARIABLE_t;

typedef struct
{
    struct
    {
        double s_d;
        double d_s_d;
        double phi_d;
        double d_phi_d;
        double theta_l_l_d;
        double d_theta_l_l_d;
        double theta_l_r_d;
        double d_theta_l_r_d;
        double theta_b_d;
        double d_theta_b_d;
    } x_d;        //目标状态变量
    double psi_d; // psi_desired roll轴目标
    double L_d;
    double Fi_k;
    double Fadd[2]; // 左右腿额外附加力
    double Fg;
    uint8_t jump_flag;
    double F_jump; //垂直向下的力
    int jump_count;
    struct
    {
        double Tlwl;
        double Tlwr;
        double Tbll;
        double Tblr;
        double Fxl;
        double Fyl;
        double Fxr;
        double Fyr;
    } forawrd_feed;
    struct
    {
        double step_L_d;
    } step;

} SYSTEM_REF_t;

typedef struct
{
    struct
    {
        double Tlwl;
        double Tlwr;
        double Tbll1;
        double Tbll2;
        double Tblr1;
        double Tblr2;
    } motors_cmd;
    struct
    {
        double Tlwl;
        double Tlwr;
        double Tbll;
        double Tblr;
    } u;
} CONTROLLER_OUTPUT_t;

typedef struct
{
    //单位均为标准单位
    double Rw; //驱动轮半径
    double Rl; //驱动轮距离除以2
    double Lc; //机体质心到腿关节xz平面距离
    double mw; //驱动轮质量
    double ml; //腿质量
    double mb; //机体质量
    double Iw; //驱动轮转动惯量
    double Ib; //机体俯仰角转动惯量
    double Iz; //机体偏航角转动惯量
    double g;  //重力加速度
    // 5连杆部分
    struct
    {
        double L1a;
        double L2a;
        double L1u;
        double L2u;
        double L1d;
        double L2d;
        double m1u;
        double m2u;
        double m1d;
        double m2d;
        double lamda_1u;
        double lamda_1d;
        double lamda_2u;
        double lamda_2d;
    } p_leg;
    struct
    {
        //串联腿 腿部参数
        double theta1;
        double d2;
        double d3;
        double d4;
        double d5;
        double Lu;
        double Ld;
        double mLu;
        double mLd;
        double lamda_OB;
        double lamda_BC;
        //氮气弹簧相关
        double theta3;
        double OS0;
        double BS1;
        double Lp_max;
        double Ls;
    } s_leg;

    struct
    {
        double K0[2 + 4 * 10];
        double K1[2 + 4 * 10];
        double K2[2 + 4 * 10];
        double K3[2 + 4 * 10];
        double K4[2 + 4 * 10];
        double K5[2 + 4 * 10];
        double K6[2 + 4 * 10];
    } K_s;
    struct
    {
        double K0[2 + 4 * 10];
        double K1[2 + 4 * 10];
        double K2[2 + 4 * 10];
        double K3[2 + 4 * 10];
        double K4[2 + 4 * 10];
        double K5[2 + 4 * 10];
        double K6[2 + 4 * 10];
    } K_p;
    struct
    {
        double s[2];
        double d_s[2];
        double phi[2];
        double d_phi[2];
        double theta_l_l[2];
        double d_theta_l_l[2];
        double theta_l_r[2];
        double d_theta_l_r[2];
        double theta_b[2];
        double d_theta_b[2];
    } x_range; // allowed x(system state variable) range in control model
    struct
    {
        double s[2];
        double d_s[2];
        double phi[2];
        double d_phi[2];
        double theta_l_l[2];
        double d_theta_l_l[2];
        double theta_l_r[2];
        double d_theta_l_r[2];
        double theta_b[2];
        double d_theta_b[2];
    } x_range_2;
} SYSTEM_CONSTANT;

typedef struct
{
    struct
    {
        double chassis_power_limit;
        double shooter_barrel_heat_limit;
        double shooter_barrel_cooling_value;
    } var;
    int type; // 0血量冷却 1功率冷却 2血量爆发 3功率爆发
    int level;
} user_referee_t;

extern const WHEEL_LEG_TYPE wl_type;

extern SYSTEM_CONSTANT sys_const;
extern PHYSICS_DATA_t phy;
extern SYSTEM_VARIABLE_t sss;
extern CONTROLLER_OUTPUT_t ctrl_output;
extern SYSTEM_REF_t ref;
extern DEVICE_STATE device_state_list[MAX_DEVICE_NUM];

extern user_referee_t user_rf;

extern system_state_t sys_s;

void global_workspace_init(void);
void user_rf_refresh(void);

#endif // GLOBAL_WORKSPACE_H
