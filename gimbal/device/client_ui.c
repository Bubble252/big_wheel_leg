#include "client_ui.h"

extern referee_t referee;
static uint8_t UI_Seq;
static uint8_t ui_temp_buf[140] = {0};
#define DEFAULT_ROBOT_ID (103) //蓝3
// middleware部分,修改裁判系统串口即在这里修改
void ui_uart_add(uint8_t data[], int len)
{
    uart1_add_package(data, len);
}
//调用一次就把发送队列的数据包发送一包
void ui_uart_refresh(void) //包与包之前间隔不能太短，30ms就不错
{
    uart1_tx_refresh();
}
/****************************开始标志*********************/
#define UI_SOF 0xA5
/****************************CMD_ID数据********************/
#define UI_CMD_Robo_Exchange 0x0301
/****************************内容ID数据，这部分为自定义********************/
#define UI_Data_ID_Del 0x100
#define UI_Data_ID_Draw1 0x101 //画一个图
#define UI_Data_ID_Draw2 0x102
#define UI_Data_ID_Draw5 0x103
#define UI_Data_ID_Draw7 0x104    //画7个图
#define UI_Data_ID_DrawChar 0x110 //写字符
/****************************红方机器人ID********************/
#define UI_Data_RobotID_RHero 1
#define UI_Data_RobotID_REngineer 2
#define UI_Data_RobotID_RStandard1 3
#define UI_Data_RobotID_RStandard2 4
#define UI_Data_RobotID_RStandard3 5
#define UI_Data_RobotID_RAerial 6
#define UI_Data_RobotID_RSentry 7
#define UI_Data_RobotID_RRadar 9
/****************************蓝方机器人ID********************/
#define UI_Data_RobotID_BHero 101
#define UI_Data_RobotID_BEngineer 102
#define UI_Data_RobotID_BStandard1 103
#define UI_Data_RobotID_BStandard2 104
#define UI_Data_RobotID_BStandard3 105
#define UI_Data_RobotID_BAerial 106
#define UI_Data_RobotID_BSentry 107
#define UI_Data_RobotID_BRadar 109
/**************************红方操作手ID************************/
#define UI_Data_CilentID_RHero 0x0101
#define UI_Data_CilentID_REngineer 0x0102
#define UI_Data_CilentID_RStandard1 0x0103
#define UI_Data_CilentID_RStandard2 0x0104
#define UI_Data_CilentID_RStandard3 0x0105
#define UI_Data_CilentID_RAerial 0x0106
/***************************蓝方操作手ID***********************/
#define UI_Data_CilentID_BHero 0x0165
#define UI_Data_CilentID_BEngineer 0x0166
#define UI_Data_CilentID_BStandard1 0x0167
#define UI_Data_CilentID_BStandard2 0x0168
#define UI_Data_CilentID_BStandard3 0x0169
#define UI_Data_CilentID_BAerial 0x016A
/***************************删除操作***************************/
#define UI_Data_Del_NoOperate 0
#define UI_Data_Del_Layer 1
#define UI_Data_Del_ALL 2
/***************************图形配置参数__图形操作********************/
#define UI_Graph_ADD 1
#define UI_Graph_Change 2
#define UI_Graph_Del 3
/***************************图形配置参数__图形类型********************/
#define UI_Graph_Line 0      //直线
#define UI_Graph_Rectangle 1 //矩形
#define UI_Graph_Circle 2    //整圆
#define UI_Graph_Ellipse 3   //椭圆
#define UI_Graph_Arc 4       //圆弧
#define UI_Graph_Float 5     //浮点型
#define UI_Graph_Int 6       //整形
#define UI_Graph_Char 7      //字符型
/***************************图形配置参数__图形颜色********************/
#define UI_Color_Main 0 //红蓝主色
#define UI_Color_Yellow 1
#define UI_Color_Green 2
#define UI_Color_Orange 3
#define UI_Color_Purplish_red 4 //紫红色
#define UI_Color_Pink 5
#define UI_Color_Cyan 6 //青色
#define UI_Color_Black 7
#define UI_Color_White 8

//帧头部分
typedef __packed struct
{
    uint8_t SOF;          //起始字节,固定0xA5
    uint16_t Data_Length; //帧数据长度
    uint8_t Seq;          //包序号
    uint8_t CRC8;         // CRC8校验值
    uint16_t CMD_ID;      //命令ID
} UI_Packhead;

//针对0x0301命令的 自定义ID
typedef __packed struct
{
    uint16_t Data_ID;     //内容ID ，自定义
    uint16_t Sender_ID;   //发送者ID
    uint16_t Receiver_ID; //接收者ID
} UI_Data_Operate;

//客户端图形操作
typedef __packed struct
{
    uint8_t Delete_Operate; //删除操作
    uint8_t Layer;          //删除图层
} UI_Data_Delete;           //删除图层帧

typedef __packed struct
{
    uint8_t graphic_name[3];
    uint32_t operate_tpye : 3;
    uint32_t graphic_tpye : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t detail_a : 9;
    uint32_t detail_b : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t graph_Float1000; //浮点数据
} Float_Data;

typedef __packed struct
{
    uint8_t graphic_name[3];
    uint32_t operate_tpye : 3;
    uint32_t graphic_tpye : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t detail_a : 9;
    uint32_t detail_b : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t radius : 10;
    uint32_t end_x : 11;
    uint32_t end_y : 11; //图形数据
} Graph_Data;

typedef __packed struct
{
    Graph_Data Graph_Control;
    uint8_t show_Data[30];
} String_Data; //打印字符串数据

uint8_t get_robot_id(void)
{
#ifdef referee
    if (referee.robot_status.robot_id != 0)
        return referee.robot_status.robot_id;
    else
        return DEFAULT_ROBOT_ID;
#endif
#ifndef referee
    return DEFAULT_ROBOT_ID;
#endif
}

static uint16_t get_client_id(void)
{
#ifdef referee
    if (referee.robot_status.robot_id != 0)
    {
        if (referee.robot_status.robot_id < 100)
            return 0x100 + referee.robot_status.robot_id;
        else
            return 0x164 + (referee.robot_status.robot_id - 100);
    }
    else
    {
        if (DEFAULT_ROBOT_ID < 100)
            return 0x100 + DEFAULT_ROBOT_ID;
        else
            return 0x164 + (DEFAULT_ROBOT_ID - 100);
    }
#endif
#ifndef referee
    if (DEFAULT_ROBOT_ID < 100)
        return 0x100 + DEFAULT_ROBOT_ID;
    else
        return 0x164 + (DEFAULT_ROBOT_ID - 100);
#endif
}

static void Line_Draw(Graph_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Line_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x, uint32_t End_y)
{
    int i;
    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];
    image->operate_tpye = Graph_Operate;
    image->graphic_tpye = UI_Graph_Line;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Line_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->end_x = End_x;
    image->end_y = End_y;
}

static void Rectangle_Draw(Graph_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Line_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x, uint32_t End_y)
{
    int i;
    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];
    image->graphic_tpye = UI_Graph_Rectangle;
    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Line_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->end_x = End_x;
    image->end_y = End_y;
}

static void Circle_Draw(Graph_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Line_Width, uint32_t Start_x, uint32_t Start_y, uint32_t Graph_Radius)
{
    int i;
    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];
    image->graphic_tpye = UI_Graph_Circle;
    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Line_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->radius = Graph_Radius;
}

static void Arc_Draw(Graph_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Graph_StartAngle, uint32_t Graph_EndAngle, uint32_t Line_Width, uint32_t Start_x, uint32_t Start_y, uint32_t x_Length, uint32_t y_Length)
{
    int i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];
    image->graphic_tpye = UI_Graph_Arc;
    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Line_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->detail_a = Graph_StartAngle;
    image->detail_b = Graph_EndAngle;
    image->end_x = x_Length;
    image->end_y = y_Length;
}

static void Float_Draw(Float_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Line_Width, uint32_t Start_x, uint32_t Start_y, float Graph_Float)
{
    int i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->graphic_name[2 - i] = imagename[i];
    image->graphic_tpye = UI_Graph_Float;
    image->operate_tpye = Graph_Operate;
    image->layer = Graph_Layer;
    image->color = Graph_Color;
    image->width = Line_Width;
    image->start_x = Start_x;
    image->start_y = Start_y;
    image->detail_a = Graph_Size;
    image->graph_Float1000 = Graph_Float * 1000;
}

static void string_Draw(String_Data *image, char imagename[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color, uint32_t Line_Width, uint32_t SIZE, uint32_t Start_x, uint32_t Start_y, char *Char_Data)
{
    uint8_t i;

    for (i = 0; i < 3 && imagename[i] != '\0'; i++)
        image->Graph_Control.graphic_name[2 - i] = imagename[i];
    image->Graph_Control.graphic_tpye = UI_Graph_Char;
    image->Graph_Control.operate_tpye = Graph_Operate;
    image->Graph_Control.layer = Graph_Layer;
    image->Graph_Control.color = Graph_Color;
    image->Graph_Control.start_x = Start_x;
    image->Graph_Control.start_y = Start_y;
    image->Graph_Control.width = Line_Width;
    image->Graph_Control.detail_a = SIZE;

    i = 0;
    while (Char_Data[i] != '\0' && i < 30)
    {
        image->show_Data[i] = Char_Data[i];
        i++;
    }
    image->Graph_Control.detail_b = i;
    while (i < 30)
    {
        image->show_Data[i++] = 0;
    }
}

static void UI_delete(uint8_t operate_type, uint8_t layer)
{
    UI_Packhead head;
    UI_Data_Operate operate;
    UI_Data_Delete delete_layer;

    head.SOF = UI_SOF;
    head.Data_Length = sizeof(UI_Data_Operate) + sizeof(UI_Data_Delete);
    head.Seq = UI_Seq++;
    head.CMD_ID = UI_CMD_Robo_Exchange;

    operate.Data_ID = UI_Data_ID_Del;
    operate.Sender_ID = get_robot_id();
    operate.Receiver_ID = get_client_id();

    delete_layer.Delete_Operate = operate_type;
    delete_layer.Layer = layer;

    memcpy(ui_temp_buf, &head, sizeof(UI_Packhead));
    memcpy(ui_temp_buf + sizeof(UI_Packhead), &operate, sizeof(UI_Data_Operate));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate), &delete_layer, sizeof(UI_Data_Delete));

    Append_CRC8_Check_Sum(ui_temp_buf, 5);
    Append_CRC16_Check_Sum(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(UI_Data_Delete) + 2);

    ui_uart_add(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(UI_Data_Delete) + 2);
}

static void ui_display_1_graph(Graph_Data *graph1)
{
    UI_Packhead head;
    UI_Data_Operate operate;

    head.SOF = UI_SOF;
    head.Data_Length = sizeof(UI_Data_Operate) + sizeof(Graph_Data);
    head.Seq = UI_Seq++;
    head.CMD_ID = UI_CMD_Robo_Exchange;

    operate.Data_ID = UI_Data_ID_Draw1;
    operate.Sender_ID = get_robot_id();
    operate.Receiver_ID = get_client_id();

    memcpy(ui_temp_buf, &head, sizeof(UI_Packhead));
    memcpy(ui_temp_buf + sizeof(UI_Packhead), &operate, sizeof(UI_Data_Operate));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate), graph1, sizeof(Graph_Data));

    Append_CRC8_Check_Sum(ui_temp_buf, 5);
    Append_CRC16_Check_Sum(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) + 2);

    ui_uart_add(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) + 2);
}

static void ui_display_2_graph(Graph_Data *graph1, Graph_Data *graph2)
{
    UI_Packhead head;
    UI_Data_Operate operate;

    head.SOF = UI_SOF;
    head.Data_Length = sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 2;
    head.Seq = UI_Seq++;
    head.CMD_ID = UI_CMD_Robo_Exchange;

    operate.Data_ID = UI_Data_ID_Draw2;
    operate.Sender_ID = get_robot_id();
    operate.Receiver_ID = get_client_id();

    memcpy(ui_temp_buf, &head, sizeof(UI_Packhead));
    memcpy(ui_temp_buf + sizeof(UI_Packhead), &operate, sizeof(UI_Data_Operate));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate), graph1, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data), graph2, sizeof(Graph_Data));

    Append_CRC8_Check_Sum(ui_temp_buf, 5);
    Append_CRC16_Check_Sum(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 2 + 2);

    ui_uart_add(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 2 + 2);
}

static void ui_display_5_graph(Graph_Data *graph1, Graph_Data *graph2, Graph_Data *graph3, Graph_Data *graph4, Graph_Data *graph5)
{
    UI_Packhead head;
    UI_Data_Operate operate;

    head.SOF = UI_SOF;
    head.Data_Length = sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 5; // ???6+75
    head.Seq = UI_Seq++;
    head.CMD_ID = UI_CMD_Robo_Exchange;

    operate.Data_ID = UI_Data_ID_Draw5;
    operate.Sender_ID = get_robot_id();
    operate.Receiver_ID = get_client_id();

    memcpy(ui_temp_buf, &head, sizeof(UI_Packhead));
    memcpy(ui_temp_buf + sizeof(UI_Packhead), &operate, sizeof(UI_Data_Operate));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate), graph1, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data), graph2, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 2, graph3, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 3, graph4, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 4, graph5, sizeof(Graph_Data));

    Append_CRC8_Check_Sum(ui_temp_buf, 5);
    Append_CRC16_Check_Sum(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 5 + 2);

    ui_uart_add(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 5 + 2);
}

static void ui_display_7_graph(Graph_Data *graph1, Graph_Data *graph2, Graph_Data *graph3, Graph_Data *graph4, Graph_Data *graph5, Graph_Data *graph6, Graph_Data *graph7)
{
    UI_Packhead head;
    UI_Data_Operate operate;

    head.SOF = UI_SOF;
    head.Data_Length = sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 7; // ???6+105
    head.Seq = UI_Seq++;
    head.CMD_ID = UI_CMD_Robo_Exchange;

    operate.Data_ID = UI_Data_ID_Draw7;
    operate.Sender_ID = get_robot_id();
    operate.Receiver_ID = get_client_id();

    memcpy(ui_temp_buf, &head, sizeof(UI_Packhead));
    memcpy(ui_temp_buf + sizeof(UI_Packhead), &operate, sizeof(UI_Data_Operate));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate), graph1, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data), graph2, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 2, graph3, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 3, graph4, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 4, graph5, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 5, graph6, sizeof(Graph_Data));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 6, graph7, sizeof(Graph_Data));

    Append_CRC8_Check_Sum(ui_temp_buf, 5);
    Append_CRC16_Check_Sum(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 7 + 2);

    ui_uart_add(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(Graph_Data) * 7 + 2);
}

static void ui_display_string(String_Data *str_data)
{
    UI_Packhead head;
    UI_Data_Operate operate;

    head.SOF = UI_SOF;
    head.Data_Length = sizeof(UI_Data_Operate) + sizeof(String_Data);
    head.Seq = UI_Seq++;
    head.CMD_ID = UI_CMD_Robo_Exchange;

    operate.Data_ID = UI_Data_ID_DrawChar;
    operate.Sender_ID = get_robot_id();
    operate.Receiver_ID = get_client_id();

    memcpy(ui_temp_buf, &head, sizeof(UI_Packhead));
    memcpy(ui_temp_buf + sizeof(UI_Packhead), &operate, sizeof(UI_Data_Operate));
    memcpy(ui_temp_buf + sizeof(UI_Packhead) + sizeof(UI_Data_Operate), str_data, sizeof(String_Data));

    Append_CRC8_Check_Sum(ui_temp_buf, 5);
    Append_CRC16_Check_Sum(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(String_Data) + 2);

    ui_uart_add(ui_temp_buf, sizeof(UI_Packhead) + sizeof(UI_Data_Operate) + sizeof(String_Data) + 2);
}
/*********************************************************************************************************************/
/****************************************************下面是应用层*******************************************************/
//用户数据区
#define LAYER_USER_DATA (1)
#define USER_DATA_NUM_MAX (7)
#define REBUILD_CYCLE (0.5) //该图层重建时间
#define LABLE_COLOR UI_Color_Yellow
#define DATA_COLOR UI_Color_Cyan
#define USER_DATA_AREA_X_LEN (350)
#define USER_DATA_AREA_Y_LEN (350)
#define USER_DATA_AREA_CENTER_X (270)
#define USER_DATA_AREA_CENTER_Y (700)
#define USER_DATA_SIZE (0.4 * USER_DATA_AREA_Y_LEN / USER_DATA_NUM_MAX)
#define USER_DATA_LINE_WIDTH (USER_DATA_SIZE / 10)
static String_Data data_lable[USER_DATA_NUM_MAX] = {0};
static Float_Data data_flt[USER_DATA_NUM_MAX] = {0};
static uint8_t data_check_list[USER_DATA_NUM_MAX] = {0}; // 0未添加 1已经添加
static uint32_t lbl_refresh_count = 0;
static uint32_t flt_refresh_count = 0;

static uint32_t ui_task_count = 0;
//用户数据区数据标签刷新
static void ClientUI_user_data_lable_refresh()
{
    uint8_t is_add_flag = (lbl_refresh_count % 2); // 2次更新，1次添加
    for (int i = 0; i < USER_DATA_NUM_MAX; i++)
    {
        if (data_check_list[i] == 1)
        {
            if (is_add_flag == 0)
                data_lable[i].Graph_Control.operate_tpye = UI_Graph_ADD;
            ui_display_string(&data_lable[i]);
        }
    }
    lbl_refresh_count++;
}
//用户数据区浮点数据刷新
static void ClientUI_user_data_flt_refresh()
{
    uint8_t data_ok_list[USER_DATA_NUM_MAX] = {0};
    int data_ok_num = 0;
    uint8_t is_add_flag = (flt_refresh_count % 20); // 20次更新，1次添加
    for (int i = 0; i < USER_DATA_NUM_MAX; i++)
    {
        if (data_check_list[i] == 1)
        {
            if (is_add_flag == 0)
                data_flt[i].operate_tpye = UI_Graph_ADD;
            data_ok_list[data_ok_num] = i;
            data_ok_num++;
        }
    }
    int displayed_num = 0;
    while (data_ok_num >= 7)
    {
        ui_display_7_graph((Graph_Data *)(&data_flt[data_ok_list[displayed_num + 0]]), (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 1]]),
                           (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 2]]), (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 3]]), (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 4]]),
                           (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 5]]), (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 6]]));
        displayed_num += 7;
        data_ok_num -= 7;
    }
    while (data_ok_num >= 5)
    {
        ui_display_5_graph((Graph_Data *)(&data_flt[data_ok_list[displayed_num + 0]]), ((Graph_Data *)&data_flt[data_ok_list[displayed_num + 1]]),
                           (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 2]]), ((Graph_Data *)&data_flt[data_ok_list[displayed_num + 3]]), (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 4]]));
        displayed_num += 5;
        data_ok_num -= 5;
    }
    while (data_ok_num >= 2)
    {
        ui_display_2_graph((Graph_Data *)(&data_flt[data_ok_list[displayed_num + 0]]), (Graph_Data *)(&data_flt[data_ok_list[displayed_num + 1]]));
        displayed_num += 2;
        data_ok_num -= 2;
    }
    while (data_ok_num >= 1)
    {
        ui_display_1_graph((Graph_Data *)(&data_flt[data_ok_list[displayed_num + 0]]));
        displayed_num += 1;
        data_ok_num -= 1;
    }
    flt_refresh_count++;
}
static void ClientUI_user_data_delete(void)
{
    UI_delete(UI_Data_Del_Layer, LAYER_USER_DATA);
    for (int i = 0; i < USER_DATA_NUM_MAX; i++)
    {
        data_check_list[i] = 0;
    }
}
// num 1~USER_DATA_NUM_MAX(8)
void ClientUI_user_data_add(char lable[], float data, int num)
{
    if (num > USER_DATA_NUM_MAX)
        return;
    data_check_list[num - 1] = 1;
    char temp_name[3] = "dla";
    temp_name[2] += num;
    uint32_t start_x = USER_DATA_AREA_CENTER_X - USER_DATA_AREA_X_LEN / 2;
    uint32_t start_y = USER_DATA_AREA_CENTER_Y + USER_DATA_AREA_Y_LEN / 2 - (num - 1) * (USER_DATA_AREA_Y_LEN / USER_DATA_NUM_MAX);
    string_Draw(&data_lable[num - 1], temp_name, UI_Graph_Change, LAYER_USER_DATA, LABLE_COLOR, USER_DATA_LINE_WIDTH, USER_DATA_SIZE, start_x, start_y, lable);
    char temp_fnm[3] = "dfa";
    temp_fnm[2] += num;
    start_x = USER_DATA_AREA_CENTER_X + USER_DATA_AREA_X_LEN / 7;
    start_y = USER_DATA_AREA_CENTER_Y + USER_DATA_AREA_Y_LEN / 2 - (num - 1) * (USER_DATA_AREA_Y_LEN / USER_DATA_NUM_MAX);
    Float_Draw(&data_flt[num - 1], temp_fnm, UI_Graph_Change, LAYER_USER_DATA, DATA_COLOR, USER_DATA_SIZE, USER_DATA_LINE_WIDTH, start_x, start_y, data);
    //操作模式默认为修改，在刷新中部分数据包改为添加，防止漏添或者一直添加
}
//默认1000HZ执行
void ClientUI_refresh(void)
{
    if (ui_task_count % 1000 == 100)
        ClientUI_user_data_lable_refresh();
    if (ui_task_count % 100 == 0) // 10HZ
        ClientUI_user_data_flt_refresh();
    //注意数据更新频率不能大于uart刷新频率，否则发不完
    if (ui_task_count % 30 == 0)
        ui_uart_refresh();
    ui_task_count++;
}
