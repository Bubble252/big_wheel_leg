#include "client_ui.h"

extern referee_data_t rf_data;
static uint8_t UI_Seq = 0;
static uint8_t ui_temp_buf[140] = {0};
#define DEFAULT_ROBOT_ID (3) //红一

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
    int32_t graph_Float1000; //浮点数据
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
    if (rf_data.robot_status.robot_id != 0)
        return rf_data.robot_status.robot_id;
    else
        return DEFAULT_ROBOT_ID;
}

static uint16_t get_client_id(void)
{
    if (rf_data.robot_status.robot_id != 0)
    {
        if (rf_data.robot_status.robot_id < 100)
            return 0x100 + rf_data.robot_status.robot_id;
        else
            return 0x164 + (rf_data.robot_status.robot_id - 100);
    }
    else
    {
        if (DEFAULT_ROBOT_ID < 100)
            return 0x100 + DEFAULT_ROBOT_ID;
        else
            return 0x164 + (DEFAULT_ROBOT_ID - 100);
    }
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
#define USER_DATA_NUM_MAX (28)   // 单组最大
#define USER_DATA_SIZE (16)      // 默认字体大小
#define LAYER_USER_DATA (1)      // 默认图层（图层越大优先级越高）
#define USER_DATA_LINE_WIDTH (4) // 字体线宽

static Graph_Data graph_data[USER_DATA_NUM_MAX] = {0};
static String_Data data_lable[USER_DATA_NUM_MAX] = {0};
static Float_Data data_flt[USER_DATA_NUM_MAX] = {0};

static uint8_t data_flt_check_list[USER_DATA_NUM_MAX] = {0};   // 0未添加 1已经添加
static uint8_t data_str_check_list[USER_DATA_NUM_MAX] = {0};   // 0未添加 1已经添加
static uint8_t data_graph_check_list[USER_DATA_NUM_MAX] = {0}; // 0未添加 1已经添加

static uint32_t lbl_refresh_count = 0;
static uint32_t flt_refresh_count = 0;
static uint32_t graph_refresh_count = 0;

static uint32_t ui_task_count = 0;
static uint32_t ui_init_count = 0;

//用户数据区数据标签刷新
static void ClientUI_user_data_str_refresh(int check_begin, int check_end, int Operate_Tpye) // 初始化时从第一个开始，后续转为只对连续的刷新（check_begin：1~USER_DATA_NUM_MAX）
{

    for (int i = check_begin - 1; i < check_end; i++)
    {
        if (data_str_check_list[i] == 1)
        {
            data_lable[i].Graph_Control.operate_tpye = Operate_Tpye;
            ui_display_string(&data_lable[i]);
        }
    }
    lbl_refresh_count++;
}

//用户数据区浮点数据刷新
static void ClientUI_user_data_flt_refresh(int check_begin, int check_end, int Operate_Tpye) // 初始化时从第一个开始，后续转为只对连续的刷新（check_begin：1~USER_DATA_NUM_MAX）
{
    uint8_t data_ok_list[USER_DATA_NUM_MAX] = {0};
    int data_ok_num = 0;
    for (int i = check_begin - 1; i < check_end; i++)
    {
        if (data_flt_check_list[i] == 1)
        {
            data_flt[i].operate_tpye = Operate_Tpye;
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

//用户图形数据刷新区
static void ClientUI_user_data_graph_refresh(int check_begin, int check_end, int Operate_Tpye) // 初始化时从第一个开始，后续转为只对连续的刷新（check_begin：1~USER_DATA_NUM_MAX）
{
    uint8_t data_ok_list[USER_DATA_NUM_MAX] = {0};
    int data_ok_num = 0;

    for (int i = check_begin - 1; i < check_end; i++)
    {
        if (data_graph_check_list[i] == 1)
        {
            graph_data[i].operate_tpye = Operate_Tpye;
            data_ok_list[data_ok_num] = i;
            data_ok_num++;
        }
    }
    int displayed_num = 0;
    while (data_ok_num >= 7)
    {
        ui_display_7_graph((&graph_data[data_ok_list[displayed_num + 0]]), (&graph_data[data_ok_list[displayed_num + 1]]),
                           (&graph_data[data_ok_list[displayed_num + 2]]), (&graph_data[data_ok_list[displayed_num + 3]]), (&graph_data[data_ok_list[displayed_num + 4]]),
                           (&graph_data[data_ok_list[displayed_num + 5]]), (&graph_data[data_ok_list[displayed_num + 6]]));
        displayed_num += 7;
        data_ok_num -= 7;
    }
    while (data_ok_num >= 5)
    {
        ui_display_5_graph((&graph_data[data_ok_list[displayed_num + 0]]), (&graph_data[data_ok_list[displayed_num + 1]]),
                           (&graph_data[data_ok_list[displayed_num + 2]]), (&graph_data[data_ok_list[displayed_num + 3]]), (&graph_data[data_ok_list[displayed_num + 4]]));
        displayed_num += 5;
        data_ok_num -= 5;
    }
    while (data_ok_num >= 2)
    {
        ui_display_2_graph((&graph_data[data_ok_list[displayed_num + 0]]), (&graph_data[data_ok_list[displayed_num + 1]]));
        displayed_num += 2;
        data_ok_num -= 2;
    }
    while (data_ok_num >= 1)
    {
        ui_display_1_graph((&graph_data[data_ok_list[displayed_num + 0]]));
        displayed_num += 1;
        data_ok_num -= 1;
    }
    graph_refresh_count++;
}

void ClientUI_user_str_add(char lable[], uint32_t COLOR, uint32_t Start_x, uint32_t Start_Y, int num)
{
    if (num > USER_DATA_NUM_MAX)
        return;
    data_str_check_list[num - 1] = 1;
    char temp_name[3] = "dla";
    temp_name[2] += num;
    string_Draw(&data_lable[num - 1], temp_name, UI_Graph_ADD, LAYER_USER_DATA, COLOR, USER_DATA_LINE_WIDTH, USER_DATA_SIZE, Start_x, Start_Y, lable);
}

void ClientUI_user_flt_add(float graph_float, uint32_t COLOR, uint32_t Start_x, uint32_t Start_Y, int num)
{
    if (num > USER_DATA_NUM_MAX)
        return;
    data_flt_check_list[num - 1] = 1;
    char temp_name[3] = "dft";
    temp_name[2] += num;
    Float_Draw(&data_flt[num - 1], temp_name, UI_Graph_ADD, LAYER_USER_DATA, COLOR, USER_DATA_SIZE, USER_DATA_LINE_WIDTH, Start_x, Start_Y, graph_float);
}

void ClientUI_user_graph_add(int graph_type, uint32_t COLOR, uint32_t Line_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x, uint32_t End_y, uint32_t Graph_Radius, uint32_t Graph_StartAngle, uint32_t Graph_EndAngle, uint32_t x_Length, uint32_t y_Length, int num)
{
    if (num > USER_DATA_NUM_MAX)
        return;
    data_graph_check_list[num - 1] = 1;
    char temp_name[3] = "dgp";
    temp_name[2] += num;
    switch (graph_type)
    {
    case UI_Graph_Line:
        Line_Draw(&graph_data[num - 1], temp_name, UI_Graph_ADD, LAYER_USER_DATA, COLOR, Line_Width, Start_x, Start_y, End_x, End_y);
        break;

    case UI_Graph_Rectangle:
        Rectangle_Draw(&graph_data[num - 1], temp_name, UI_Graph_ADD, LAYER_USER_DATA, COLOR, Line_Width, Start_x, Start_y, End_x, End_y);
        break;

    case UI_Graph_Circle:
        Circle_Draw(&graph_data[num - 1], temp_name, UI_Graph_ADD, LAYER_USER_DATA, COLOR, Line_Width, Start_x, Start_y, Graph_Radius);
        break;

    case UI_Graph_Arc:
        Arc_Draw(&graph_data[num - 1], temp_name, UI_Graph_ADD, LAYER_USER_DATA, COLOR, Graph_StartAngle, Graph_EndAngle, Line_Width, Start_x, Start_y, x_Length, y_Length);
        break;

    default:
        break;
    }
}

//////////////////////////////////////////////////// cmd层 ////////////////////////////////////////
#define LAYER_USER_DATA (1)
#define LABLE_COLOR UI_Color_Yellow
#define DATA_COLOR UI_Color_Cyan
#define USER_DATA_AREA_X_LEN (350)
#define USER_DATA_AREA_Y_LEN (350)
#define USER_DATA_AREA_CENTER_X (270)
#define USER_DATA_AREA_CENTER_Y (700)

typedef struct
{
    int Key;
    float pitch_totol;
    float Min_pitch;
    float SuperCap_vel_totol;
    float SuperCap_min_vel;
    float Min_speed;
    float Speed_totol;
	  float last_superCap;
} UI_t;

UI_t ui_t;

/**
 * @brief          结构体参数填写
 * @param          max_pitch,min_pitch为角度的上下限，单位为°；superCap_max_vel和superCap_min_vel为超电电压上下限
 *                 max_speed,min_speed为转速的最高位的大小（eg:若速度为速度一般为4500左右，则可max_speed为6000，min_speed为4000）
 *                 CrossHair_X,CrossHair_y为让现在准心再调整多少（eg:若X = 10，y = -5,则代表向右走10像素，向下走5像素）
 * @retval         none
 */
void UI_Init(float max_pitch, float min_pitch, float superCap_max_vel, float superCap_min_vel, int max_speed, int min_speed, int CrossHair_X, int CrossHair_y)
{
    int num;
    while (min_speed >= 10) // 取得最高位
    {
        min_speed /= 10;
        num++;
    }
    ui_t.Min_speed = min_speed * pow(10, num);
    num = 0;
    while (max_speed >= 10)
    {
        max_speed /= 10;
        num++;
    }
    ui_t.Speed_totol = max_speed * pow(10, num) - ui_t.Min_speed;

    ui_t.pitch_totol = max_pitch - min_pitch;
    ui_t.Min_pitch = min_pitch;
    ui_t.SuperCap_vel_totol = superCap_max_vel - superCap_min_vel;
    ui_t.SuperCap_min_vel = superCap_min_vel;

    // 静态，只会在初始化时进行
    // 初始化pitch轴刻度盘，在UI圆弧中为50°-130°
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 30, 916, 529, 0, 0, 0, 89, 90, 400, 400, 1);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 20, 922, 529, 0, 0, 0, 99, 100, 400, 400, 2);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 30, 916, 529, 0, 0, 0, 109, 110, 400, 400, 3);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 20, 922, 529, 0, 0, 0, 119, 120, 400, 400, 4);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 30, 916, 529, 0, 0, 0, 129, 130, 400, 400, 5);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 20, 922, 529, 0, 0, 0, 79, 80, 400, 400, 6);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 30, 916, 529, 0, 0, 0, 69, 70, 400, 400, 7);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 20, 922, 529, 0, 0, 0, 59, 60, 400, 400, 8);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 30, 916, 529, 0, 0, 0, 49, 50, 400, 400, 9);

    ClientUI_user_flt_add(max_pitch, UI_Color_White, 1162, 780, 1);
    ClientUI_user_flt_add(min_pitch + ui_t.pitch_totol * 0.75f, UI_Color_White, 1210, 665, 2);
    ClientUI_user_flt_add(min_pitch + ui_t.pitch_totol * 0.5f, UI_Color_White, 1255, 540, 3);
    ClientUI_user_flt_add(min_pitch + ui_t.pitch_totol * 0.25f, UI_Color_White, 1205, 410, 4);
    ClientUI_user_flt_add(min_pitch, UI_Color_White, 1145, 290, 5);

    // 自瞄状态说明
    char Auto_Aim_OFF[] = "OFF";
    char Auto_Aim_ON[] = "ON";
    ClientUI_user_str_add(Auto_Aim_OFF, UI_Color_White, 860, 235, 1);
    ClientUI_user_str_add(Auto_Aim_ON, UI_Color_White, 1030, 235, 2);

    // 超电刻度盘初始化
    char superCap_Full[] = "F";
    char superCap_Empty[] = "E";
    ClientUI_user_str_add(superCap_Full, UI_Color_White, 660, 728, 3);
    ClientUI_user_str_add(superCap_Empty, UI_Color_White, 662, 350, 4);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 30, 976, 535, 0, 0, 0, 239, 240, 400, 400, 10);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 30, 975, 535, 0, 0, 0, 300, 301, 400, 400, 11);

    // 摩擦轮刻度盘初始化
    int middle = (max_speed + min_speed) / 2;
    ClientUI_user_flt_add(max_speed, UI_Color_White, 1580, 806, 6);
    ClientUI_user_flt_add(middle, UI_Color_White, 1580, 751, 7);
    ClientUI_user_flt_add(min_speed, UI_Color_White, 1580, 696, 8);
    ClientUI_user_graph_add(UI_Graph_Rectangle, UI_Color_White, 1, 1610, 685, 1635, 795, 0, 0, 0, 0, 0, 12);
    ClientUI_user_graph_add(UI_Graph_Rectangle, UI_Color_White, 1, 1545, 685, 1570, 795, 0, 0, 0, 0, 0, 13);

    // 底盘示意辅助线
    ClientUI_user_graph_add(UI_Graph_Circle, UI_Color_White, 1, 1590, 740, 0, 0, 78, 0, 0, 0, 0, 14);

    // 准心校准
    ClientUI_user_graph_add(UI_Graph_Line, UI_Color_White, 1, 700 + CrossHair_X, 540 + CrossHair_y, 1220 + CrossHair_X, 540 + CrossHair_y, 0, 0, 0, 0, 0, 15);
    ClientUI_user_graph_add(UI_Graph_Line, UI_Color_White, 1, 960 + CrossHair_X, 740 + CrossHair_y, 960 + CrossHair_X, 300 + CrossHair_y, 0, 0, 0, 0, 0, 16);
    ClientUI_user_graph_add(UI_Graph_Circle, UI_Color_White, 5, 960 + CrossHair_X, 540 + CrossHair_y, 0, 0, 15, 0, 0, 0, 0, 17);

    // 动态，初始化后实时更新
    // pitch刻度盘变化
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Cyan, 40, 916, 529, 0, 0, 0, 90, 89, 400, 400, 18);

    // 自瞄状态滑
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 20, 960, 650, 0, 0, 0, 180, 188, 400, 400, 19);
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 20, 960, 650, 0, 0, 0, 172, 180, 400, 400, 20);

    // 超电能量条
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Cyan, 21, 975, 535, 0, 0, 0, 240, 300, 400, 400, 21);

    // 摩擦轮转速线
    ClientUI_user_graph_add(UI_Graph_Line, UI_Color_Cyan, 5, 1610, 685, 1635, 685, 0, 0, 0, 0, 0, 22);
    ClientUI_user_graph_add(UI_Graph_Line, UI_Color_Cyan, 5, 1545, 685, 1570, 685, 0, 0, 0, 0, 0, 23);

    // 底盘
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Cyan, 20, 1590, 740, 0, 0, 0, 0, 360, 92, 92, 24);
}

/**
 * @brief          动态数据输入,用于UI数据更新和初始化UI判断
 * @param          key为绑定初始化按键，图传回路获取状态，1为按下，0为松开
 *                 cur_pitch为当前角度，单位为°; atuo_aim_state为当前自瞄状态，1为开，0为关;cur_yaw为yaw现在的角度
 *                 Friction_Wheel_state为当前摩擦轮状态，1为开，0为关;cur_Friction_Wheel_Speed为摩擦轮当前speed
 *                 Spinning_state为当前小陀螺模式，1为开，0为关;chassis_angle为底盘相对于云台的角度，0-360°，顺时针为正方向
 *                 cur_left_Friction_Wheel_Speed为当前的左边的摩擦轮，cur_right_Friction_Wheel_Speed为右边的
 * @retval         none
 */
void UI_upgrade(int key, float cur_pitch, int atuo_aim_state, int superCap_state, float cur_superCap_vel, int Friction_Wheel_state,
                float cur_left_Friction_Wheel_Speed, float cur_right_Friction_Wheel_Speed, int Spinning_state, int chassis_angle)
{
    // 更新绑定初始化按键的状态
    ui_t.Key = key;

    // 动态，实时更新
    // pitch角度
    ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Cyan, 40, 916, 529, 0, 0, 0, 129 - 80 * (cur_pitch - ui_t.Min_pitch) / ui_t.pitch_totol, 130 - 80 * (cur_pitch - ui_t.Min_pitch) / ui_t.pitch_totol, 400, 400, 18);

    // 自瞄状态滑块
    if (atuo_aim_state == 0)
    {
        ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Cyan, 20, 960, 650, 0, 0, 0, 180, 188, 400, 400, 19);
        ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 20, 960, 650, 0, 0, 0, 172, 180, 400, 400, 20);
    };
    if (atuo_aim_state == 1)
    {
        ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_White, 20, 960, 650, 0, 0, 0, 180, 188, 400, 400, 19);
        ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Pink, 20, 960, 650, 0, 0, 0, 172, 180, 400, 400, 20);
    };

		
		if (cur_superCap_vel < ui_t.SuperCap_min_vel)
		{
			cur_superCap_vel = ui_t.SuperCap_min_vel;
		}
    // 超电能量条
    if (superCap_state == 0)
    {
        ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Cyan, 21, 975, 535, 0, 0, 0, 240, 241 + 60 * (cur_superCap_vel - ui_t.SuperCap_min_vel) / ui_t.SuperCap_vel_totol, 400, 400, 21);
    };
    if (superCap_state == 1)
    {
        ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Pink, 21, 975, 535, 0, 0, 0, 240, 241 + 60 * (cur_superCap_vel - ui_t.SuperCap_min_vel) / ui_t.SuperCap_vel_totol, 400, 400, 21);
    };

		
    // 摩擦轮转速提示
    if (Friction_Wheel_state == 0)
    {
        ClientUI_user_graph_add(UI_Graph_Line, UI_Color_Cyan, 5, 1610, 685, 1635, 685, 0, 0, 0, 0, 0, 22);
        ClientUI_user_graph_add(UI_Graph_Line, UI_Color_Cyan, 5, 1545, 685, 1570, 685, 0, 0, 0, 0, 0, 23);
    };
    if (Friction_Wheel_state == 1)
    {
        // 右摩擦轮
        if (cur_right_Friction_Wheel_Speed < ui_t.Min_speed)
        {
            ClientUI_user_graph_add(UI_Graph_Line, UI_Color_Yellow, 5, 1610, 685, 1635, 685, 0, 0, 0, 0, 0, 22);
        };
        if (cur_right_Friction_Wheel_Speed > ui_t.Min_speed)
        {
            ClientUI_user_graph_add(UI_Graph_Line, UI_Color_Pink, 5, 1610, 685 + 110 * (cur_right_Friction_Wheel_Speed - ui_t.Min_speed) / ui_t.Speed_totol, 1635, 685 + 110 * (cur_left_Friction_Wheel_Speed - ui_t.Min_speed) / ui_t.Speed_totol, 0, 0, 0, 0, 0, 22);
        };
        // 左摩擦轮
        if (cur_left_Friction_Wheel_Speed < ui_t.Min_speed)
        {
            ClientUI_user_graph_add(UI_Graph_Line, UI_Color_Yellow, 5, 1545, 685, 1570, 685, 0, 0, 0, 0, 0, 23);
        };
        if (cur_left_Friction_Wheel_Speed > ui_t.Min_speed)
        {
            ClientUI_user_graph_add(UI_Graph_Line, UI_Color_Pink, 5, 1545, 685 + 110 * (cur_left_Friction_Wheel_Speed - ui_t.Min_speed) / ui_t.Speed_totol, 1570, 685 + 110 * (cur_left_Friction_Wheel_Speed - ui_t.Min_speed) / ui_t.Speed_totol, 0, 0, 0, 0, 0, 23);
        };
    };

    // 底盘朝向更新
    chassis_angle = chassis_angle;
    if (chassis_angle > 360)
    {
        chassis_angle = chassis_angle - 360;
    };

    int start_angle = chassis_angle + 10;
    int end_angle = chassis_angle - 10;
    if (start_angle > 360)
    {
        start_angle = start_angle - 360;
    }
    if (end_angle < 0)
    {
        end_angle = end_angle + 360;
    }

    if (Spinning_state == 0)
    {
        ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Cyan, 20, 1590, 740, 0, 0, 0, end_angle, start_angle, 92, 92, 24);
    };
    if (Spinning_state == 1)
    {
        ClientUI_user_graph_add(UI_Graph_Arc, UI_Color_Pink, 20, 1590, 740, 0, 0, 0, end_angle, start_angle, 92, 92, 24);
    };
}

// 提供字符+数字的外接接口1~7
void ClientUI_user_data_add(char lable[], float data, int num)
{
    if (num > USER_DATA_NUM_MAX)
        return;
    data_str_check_list[num - 1 + 4] = 1;
    char temp_name[3] = "dla";
    temp_name[2] += (num + 4);
    uint32_t start_x = USER_DATA_AREA_CENTER_X - USER_DATA_AREA_X_LEN / 2;
    uint32_t start_y = USER_DATA_AREA_CENTER_Y + USER_DATA_AREA_Y_LEN / 2 - (num - 1 ) * (USER_DATA_AREA_Y_LEN / 7);
    string_Draw(&data_lable[num - 1 + 4], temp_name, UI_Graph_Change, LAYER_USER_DATA, LABLE_COLOR, USER_DATA_LINE_WIDTH, USER_DATA_SIZE, start_x, start_y, lable);

    // 上面已经是
    data_flt_check_list[num - 1 + 8] = 1;
    char temp_fnm[3] = "dfa";
    temp_fnm[2] += (num + 8);
    start_x = USER_DATA_AREA_CENTER_X + USER_DATA_AREA_X_LEN / 7;
    start_y = USER_DATA_AREA_CENTER_Y + USER_DATA_AREA_Y_LEN / 2 - (num - 1 ) * (USER_DATA_AREA_Y_LEN / 7);
    Float_Draw(&data_flt[num - 1 + 8], temp_fnm, UI_Graph_Change, LAYER_USER_DATA, DATA_COLOR, USER_DATA_SIZE, USER_DATA_LINE_WIDTH, start_x, start_y, data);
}

//默认1000HZ执行
void ClientUI_refresh(void)
{
    if (ui_t.Key == 1) // 按住按键，持续初始化图形
    {
        if (ui_task_count % 1000 == 0) // 1Hz
            ui_init_count++;
        if (ui_init_count == 4)
            ui_init_count = 0;
        if (ui_task_count % 1000 == 300) // 1Hz
            ClientUI_user_data_str_refresh(1 + ui_init_count * 7, 7 + ui_init_count * 7, UI_Graph_ADD);
        if (ui_task_count % 1000 == 600) // 1HZ
            ClientUI_user_data_flt_refresh(1 + ui_init_count * 7, 7 + ui_init_count * 7, UI_Graph_ADD);
        if (ui_task_count % 1000 == 900) // 1HZ
            ClientUI_user_data_graph_refresh(1 + ui_init_count * 7, 7 + ui_init_count * 7, UI_Graph_ADD);
    }
    if (ui_t.Key == 0)
    {
        if (ui_task_count % 1000 == 100) // 1Hz
            ClientUI_user_data_str_refresh(4, USER_DATA_NUM_MAX, UI_Graph_Change);
        if (ui_task_count % 100 == 0) // 10HZ
            ClientUI_user_data_flt_refresh(8, USER_DATA_NUM_MAX, UI_Graph_Change);
        if (ui_task_count % 100 == 0) // 10HZ
            ClientUI_user_data_graph_refresh(18, USER_DATA_NUM_MAX, UI_Graph_Change);
    }
    //注意数据更新频率不能大于uart刷新频率，否则发不完(上行频率30hz)
    if (ui_task_count % 30 == 0)
        ui_uart_refresh();
    ui_task_count++;
}
