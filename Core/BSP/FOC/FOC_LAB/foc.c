#include "foc.h"
#include "pid.h"

#define MATH_PI 3.14159265358979323846f
#define MATH_2PI 6.28318530717958647693f
#define NUM_OF_POLE_PAIRS 4.0f

//#define GI_D_KP (0.140358f)//1.0f Drag_IF_Mode
//#define GI_D_KI (706.3372224f)//24.0f  Drag_IF_Mode

//#define GI_Q_KP (0.1612076f)//1.0f Drag_IF_Mode
//#define GI_Q_KI (706.3372224f)//24.0f  Drag_IF_Mode
volatile float self_angle = 0,abz_pulse,mag_hudu, elec_hudu;
volatile float Id_ref = 0.0f, Iq_ref;
volatile float vel_cnt, vel_angle_0, vel_angle_1,vel,last_vel,low_alpha,vel_ref,vel_filt,last_vel_filt;
volatile float omega_vel, vel_delta_t = 0.0002f, xian_vel,xian_vel_filt,last_xian_vel,last_xian_vel_filt;
volatile float pos_cnt, pos_angle, last_pos_angle, pos_angle_360, pos_ref ,circle_count ,all_angle;
volatile float delta_angle;
volatile int total_angle;

void FOC_Init(void)
{

}


//VF模式
void VF_RUN(void)
{
    //角度相关
		HAL_GPIO_WritePin(SD_GPIO_Port,SD_Pin,GPIO_PIN_SET);
    self_angle += 0.1;
    if (self_angle > 360)
        self_angle = 0;

    theta_angle = self_angle;
    tran_angle(theta_angle);                //角度转弧度
    sin_cos_val	();                          //三角变换
    //坐标变换
    Vq = 5.0f;
    Vd = 0.0f;
    anti_park_transf();                     //旋转转静止坐标轴
    svpwm_calc();                           //SVPWM转三相
   //svpwm_cal_simple();

    TIM1->CCR1 = (uint16_t)(Tcmp1);
    TIM1->CCR2 = (uint16_t)(Tcmp2);
    TIM1->CCR3 = (uint16_t)(Tcmp3);
		//abz_pulse = CalSensorAngle();
		abz_pulse = self_angle;
    mag_hudu = 0.0174532925199432957692*abz_pulse;
    elec_hudu = fmodf(mag_hudu * NUM_OF_POLE_PAIRS, MATH_2PI);
    if (elec_hudu < 0)
			elec_hudu = elec_hudu + MATH_2PI;

    sin_cos_val();                          //三角变换

    //电流采样
    clark_transf();
    park_transf();
}

void IF_RUN(void)
{
    //角度相关
    self_angle += 0.1;
    if (self_angle > 360)
        self_angle = 0;

    theta_angle = self_angle;
    tran_angle(theta_angle);                //角度转弧度
    sin_cos_val();                          //三角变换

    //电流采样
    clark_transf();
    park_transf();
    //坐标变换
    Vq = PID_realize_q(0.0f,Iq);  //Vq为0.5的时候，Iq大概在1A左右
    //Vq = 0.5f;
    //Vd = PID_realize_d(0.0f, Id);
    Vd = 0.0f;
    //pid限幅
    float max_Vq = 12.0f;
    float max_Vd = 12.0f;
    if(Vq > max_Vq)
        Vq = max_Vq;
    if(Vq < -max_Vq)
        Vq = -max_Vq;
    if(Vd > max_Vd)
        Vd = max_Vd;
    if(Vd < -max_Vd)
        Vd = -max_Vd;
    //坐标变换
    anti_park_transf();                     //旋转转静止坐标轴
    svpwm_calc();                           //SVPWM转三相

    TIM1->CCR1 = (uint16_t)(Tcmp1);
    TIM1->CCR2 = (uint16_t)(Tcmp2);
    TIM1->CCR3 = (uint16_t)(Tcmp3);
}

void Calibration_Zero(void)
{
    //坐标变换
//    Vq = 0.0f;
//    Vd = 3.0f;
 	Valpha = 5.0f;
	Vbeta  = 0.0f;
    //anti_park_transf();                     //旋转转静止坐标轴
    //svpwm_calc_modern();                           //SVPWM转三相
    svpwm_calc();
    TIM1->CCR1 = (uint16_t)(Tcmp1);
    TIM1->CCR2 = (uint16_t)(Tcmp2);
    TIM1->CCR3 = (uint16_t)(Tcmp3);
	
//		HAL_Delay(1000);
		
		//encoder_offset = Read_Encode();
		
		//TIM1->CCR1 = (uint16_t)(0);
    //TIM1->CCR2 = (uint16_t)(0);
    //TIM1->CCR3 = (uint16_t)(0);
			
}
void Voltage_Open_Loop(void)
{

    //角度相关
    abz_pulse = CalSensorAngle();
    mag_hudu = 0.0174532925199432957692*abz_pulse;
    elec_hudu = fmodf(mag_hudu * NUM_OF_POLE_PAIRS, MATH_2PI);
    //elec_hudu >= 0 ? elec_hudu : (elec_hudu + MATH_2PI);
    if(elec_hudu < 0)
        elec_hudu = elec_hudu + MATH_2PI;

    theta_hudu = elec_hudu;
    //tran_angle(theta_angle);                //角度转弧度
    sin_cos_val();                          //三角变换
    //坐标变换
    Vq = 2.0f;
    Vd = 0.0f;
    anti_park_transf();                     //旋转转静止坐标轴
    svpwm_calc();                           //SVPWM转三相
//svpwm_calc_modern();
    TIM1->CCR1 = (uint16_t)(Tcmp1);
    TIM1->CCR2 = (uint16_t)(Tcmp2);
    TIM1->CCR3 = (uint16_t)(Tcmp3);

    //电流采样
    clark_transf();
    park_transf();
}

void Current_Closed_Loop(void)
{
    //角度相关
	  HAL_GPIO_WritePin(SD_GPIO_Port,SD_Pin,GPIO_PIN_SET);
    abz_pulse = CalSensorAngle();
    mag_hudu = 0.0174532925199432957692f*abz_pulse;
    elec_hudu = fmodf(mag_hudu * NUM_OF_POLE_PAIRS, MATH_2PI);
    if (elec_hudu < 0)
			elec_hudu = elec_hudu + MATH_2PI;

    theta_hudu = elec_hudu;
    sin_cos_val();                          //三角变换

    //电流采样
    clark_transf();
    park_transf();
    
    //Iq_ref = 1.0f;
		Id_ref = 0.0f;
    Vd = Pid_Cal(&GI_D, Id_ref, Id);
    Vq = Pid_Cal(&GI_Q, Iq_ref, Iq);
    //坐标变换
    anti_park_transf();                     //旋转转静止坐标轴
		svpwm_calc();
    //svpwm_cal_simple();                           //SVPWM转三相
    //svpwm_calc_modern();
    TIM1->CCR1 = (uint16_t)(Tcmp1);
    TIM1->CCR2 = (uint16_t)(Tcmp2);
    TIM1->CCR3 = (uint16_t)(Tcmp3);
}

	/**
 * @brief FOC???????? (??)
 * @note  ???????????? (???5??????1?)?
 * ???????:1. ??????????2. ????PI???,???Iq_ref?
 */
void FOC_Velocity_Loop(void)
{
    abz_pulse = CalSensorAngle();                                
    mag_hudu = 0.0174532925199432957692f*abz_pulse;     
    //得到机械角度

    static float last_mag_hudu = 0.0f;  
    static float last_xian_vel_filt = 0.0f;
    
    delta_angle = mag_hudu - last_mag_hudu;
    
    if (delta_angle > MATH_PI) {
        delta_angle -= MATH_2PI;
    } else if (delta_angle < -MATH_PI) {
        delta_angle += MATH_2PI;
    }
    
    // 0.00025 是五次电流环一次速度环时候 电流环20khz
    omega_vel = delta_angle / 0.00025f; 
    
    // rpm
    float xian_vel = omega_vel * 60.0f / MATH_2PI;
    
    //xian_vel_filt = (1.0f - VEL_FILTER_ALPHA) * last_xian_vel_filt + VEL_FILTER_ALPHA * xian_vel;
		xian_vel_filt = LOW_PASS_FILTER(last_xian_vel_filt, xian_vel, 0.95f);

    last_mag_hudu = mag_hudu;
    last_xian_vel_filt = xian_vel_filt;
		
    Iq_ref = Pid_Cal(&GVEL, vel_ref, xian_vel_filt);

    Id_ref = 0.0f;
}

/**
 * @brief FOC位置闭环控制函数 (最慢/外环)
 * @note  该函数应以最低的频率调用 (例如每5次速度环调用1次)。
 * 它的主要任务是：1. 累计总角度。2. 运行位置PI控制器，计算出vel_ref。
 */
void FOC_Position_Loop(void)
{
    // --- 1. 获取当前角度，并进行多圈累计 ---
    // mag_hudu 变量应由速度环或电流环中更高频率的角度读取任务进行更新
    static float last_mag_hudu = 0.0f;

    // 处理编码器角度从 2PI->0 或 0->2PI 的跳变，用于计算圈数
    if (mag_hudu - last_mag_hudu > MATH_PI) {
        circle_count--; // 反向转动过零点
    } else if (mag_hudu - last_mag_hudu < -MATH_PI) {
        circle_count++; // 正向转动过零点
    }

    // 计算包含多圈信息的总角度（弧度）
    total_angle = (float)circle_count * MATH_2PI + mag_hudu;

    // 更新上次角度，为下一次计算做准备
    last_mag_hudu = mag_hudu;


    // --- 2. 位置PI控制器 ---
    // 位置环的输出，是速度环的目标值 vel_ref
    // 假设您的Pid_Cal函数原型是: float Pid_Cal(PID_Controller* s, float ref, float fdb);
    // 注意：这里的单位是弧度，如果您的PID控制器是基于角度(360)调参的，需要进行单位转换
    vel_ref = Pid_Cal(&GPOS, pos_ref, total_angle);
    
    // (可选) 对速度环的目标值进行限幅
    // if (vel_ref > MAX_VELOCITY) vel_ref = MAX_VELOCITY;
    // if (vel_ref < -MAX_VELOCITY) vel_ref = -MAX_VELOCITY;
}


void Velocity_Closed_Loop(void)
{
    //角度相关
	  //HAL_GPIO_WritePin(SD_GPIO_Port,SD_Pin,GPIO_PIN_SET);
    abz_pulse = CalSensorAngle();
    mag_hudu = 0.0174532925199432957692*abz_pulse;
    elec_hudu = fmodf(mag_hudu * NUM_OF_POLE_PAIRS, MATH_2PI);
    if (elec_hudu < 0)
			elec_hudu = elec_hudu + MATH_2PI;

    theta_hudu = elec_hudu;
    sin_cos_val();                          //三角变换

    //电流采样
    clark_transf();
    park_transf();

    //速度获取
    if(vel_cnt == 0)
        vel_angle_0 = mag_hudu;
    else if(vel_cnt == 1)
        vel_angle_1 = mag_hudu;
    //速度获取与速度环
    if (vel_cnt == 1)
    {
        //spi_pulse的每个脉冲，对应的弧度为0.00038330078125
        //这个弧度对应的rpm是18.310546875
        vel = (vel_angle_1 - vel_angle_0);
        //角速度计算
        
        omega_vel = vel/vel_delta_t;
        //过零点保护 MATH_PI后期可能更换
        if (vel > MATH_PI)
            omega_vel = (vel_angle_1 - vel_angle_0 - MATH_2PI) / vel_delta_t;
        else if (vel < -MATH_PI)
            omega_vel = (vel_angle_1 - vel_angle_0 + MATH_2PI) / vel_delta_t;
        //线速度计算
        xian_vel = omega_vel * 60.0f / MATH_2PI;
        //更新次数和上次速度
      
                    //last_vel = vel;
                    //vel_cnt = 0;

                    //Iq_ref = Pid_Cal(&GVEL, vel_ref, vel);
                    //last_vel = vel;
        vel_ref = 160.0f;
        xian_vel_filt = LOW_PASS_FILTER(last_xian_vel_filt, xian_vel, 0.95);
        //Iq_ref = Pid_Cal(&GVEL, vel_ref, xian_vel_filt);
        last_xian_vel_filt = xian_vel_filt;

        vel_cnt = 0;
    }
    else
    {
        vel_cnt = 1;
    }

    //Vd = -Pid_Cal(&GI_D, Id_ref, Id);
    //Vq = Pid_Cal(&GI_Q, Iq_ref, Iq);
    //最大不失真电压
    //  if (SQUARE_ROOT_SUM(Vd, Vq) > 12.0f / SQRT3)
		//{
		//	while(1);
		//}
        //return;
    //坐标变换
    anti_park_transf();                     //旋转转静止坐标轴
    svpwm_calc();                           //SVPWM转三相

    TIM1->CCR1 = (uint16_t)(Tcmp1);
    TIM1->CCR2 = (uint16_t)(Tcmp2);
    TIM1->CCR3 = (uint16_t)(Tcmp3);
}

void Position_Closed_Loop(void)
{
    //角度相关
    //spi_pulse = MT6816_Get_AngleData();
    //mag_hudu = (float)((spi_pulse + 206) * MATH_2PI / 16384.0f);
	  abz_pulse = CalSensorAngle();                                
    mag_hudu = 0.0174532925199432957692*abz_pulse;
	
    elec_hudu = fmodf(mag_hudu * NUM_OF_POLE_PAIRS, MATH_2PI);
    if (elec_hudu < 0)
        elec_hudu = elec_hudu + MATH_2PI;

    theta_hudu = elec_hudu;
    sin_cos_val();                          //三角变换

    //电流采样
    clark_transf();
    park_transf();

    //速度获取
    if (vel_cnt == 0)
        vel_angle_0 = mag_hudu;
    else if (vel_cnt == 1)
        vel_angle_1 = mag_hudu;
    //速度获取与速度环
    if (vel_cnt == 1)
    {
        //由此往下十行代码，用于编写位置环
        
        if (pos_cnt == 1)
        {
						//HAL_GPIO_WritePin(CH2_GPIO_Port, CH2_Pin, GPIO_PIN_SET);
            //获取角度
            pos_angle = vel_angle_1;
            //过零点保护     //暂时忽略上电就是过零点的情况
                //如果上电就是0点
                //如果上电弧度超过PI，会直接进入圈数+1的情况，这个也得避免
            if (pos_angle - last_pos_angle > MATH_PI)
            {
                circle_count--;
                //pos_angle = 6
                 //last_pos_angle = 1
                 //6 - 1 > 3.141592653589793
                 //6.28*circle(-1) + pos_angle
            }
            else if (pos_angle - last_pos_angle < -MATH_PI)
            {
                circle_count++;
                //pos_angle = 1
                //last_pos_angle = 5
                //1 - 5 < -3.141592653589793
                //6.28*circle(+1) + pos_angle
            }
            last_pos_angle = pos_angle;
            //角度转弧度
            pos_angle_360 = (circle_count * MATH_2PI + pos_angle) * 360.0f / MATH_2PI;
            //if(vel_angle_1 - vel_angle_0 > MATH_PI)
            //位置环
            //all_angle = (circle_count * MATH_2PI + pos_angle);
            pos_ref = -90.0f;
            //float pid_output = Pid_Cal(&GPOS, pos_ref, pos_angle_360);
            //if (pid_output > 0)
            //    vel_ref = pid_output;
            //else
            //    vel_ref = pid_output;
				
            pos_cnt = 0;
						//HAL_GPIO_WritePin(CH2_GPIO_Port, CH2_Pin, GPIO_PIN_RESET);
        }
        else if (pos_cnt == 0)
        {
            pos_cnt = 1;
        }










        //spi_pulse的每个脉冲，对应的弧度为0.00038330078125
        //这个弧度对应的rpm是18.310546875
        vel = (vel_angle_1 - vel_angle_0);
        //角速度计算

        omega_vel = vel / vel_delta_t;
        //过零点保护 MATH_PI后期可能更换
        if (vel > MATH_PI)
            omega_vel = (vel_angle_1 - vel_angle_0 - MATH_2PI) / vel_delta_t;
        else if (vel < -MATH_PI)
            omega_vel = (vel_angle_1 - vel_angle_0 + MATH_2PI) / vel_delta_t;
        //线速度计算
        xian_vel = omega_vel * 60.0f / MATH_2PI;
        //更新次数和上次速度

                    //last_vel = vel;
                    //vel_cnt = 0;

                    //Iq_ref = Pid_Cal(&GVEL, vel_ref, vel);
                    //last_vel = vel;
        
        xian_vel_filt = LOW_PASS_FILTER(last_xian_vel_filt, xian_vel, 0.7);
        //Iq_ref = Pid_Cal(&GVEL, vel_ref, xian_vel_filt);
        last_xian_vel_filt = xian_vel_filt;

        vel_cnt = 0;
    }
    else
    {
        vel_cnt = 1;
    }

    //Vd = -Pid_Cal(&GI_D, Id_ref, Id);
    //Vq = Pid_Cal(&GI_Q, Iq_ref, Iq);
    //最大不失真电压
  //  if (SQUARE_ROOT_SUM(Vd, Vq) > 12.0f / SQRT3)
        //{
        //	while(1);
        //}
        //return;
    //坐标变换
    anti_park_transf();                     //旋转转静止坐标轴
    svpwm_calc();                           //SVPWM转三相

    TIM1->CCR1 = (uint16_t)(Tcmp1);
    TIM1->CCR2 = (uint16_t)(Tcmp2);
    TIM1->CCR3 = (uint16_t)(Tcmp3);
}