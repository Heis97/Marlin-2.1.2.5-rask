/*
StepDirDriverPos.h - библиотека управления STEP/DIR драйвером шагового двигателя

*/

#include "StepDirDriverPos.h"
#include "../HAL/shared/Delay.h"   // РАСК: DELAY_US для паузы DIR → STEP



// РАСК: 0..3 лифты (MOTOR0..3), 4..7 аутригеры (MOTOR4..7), 8 — ось X (внешний драйвер PA9/PA10, без EN)
int step_pins[AXIS_NUM] {X_STEP_PIN,  Y_STEP_PIN,  Z_STEP_PIN,  I_STEP_PIN,  J_STEP_PIN,  K_STEP_PIN,  U_STEP_PIN,  E0_STEP_PIN,   M8_STEP_PIN  };
int dir_pins [AXIS_NUM] {X_DIR_PIN,   Y_DIR_PIN,   Z_DIR_PIN,   I_DIR_PIN,   J_DIR_PIN,   K_DIR_PIN,   U_DIR_PIN,   E0_DIR_PIN,    M8_DIR_PIN   };
int en_pins  [AXIS_NUM] {X_ENABLE_PIN,Y_ENABLE_PIN,Z_ENABLE_PIN,I_ENABLE_PIN,J_ENABLE_PIN,K_ENABLE_PIN,U_ENABLE_PIN,E0_ENABLE_PIN, M8_ENABLE_PIN};
// Единственный концевик оси (со стороны базирования): аутригеры и X. У лифтов его нет — у них MIN и MAX.
int stop_pins[AXIS_NUM] {-1, -1, -1, -1, END_OUTRIG1_PIN, END_OUTRIG2_PIN, END_OUTRIG3_PIN, END_OUTRIG4_PIN, END_X_PIN};
// Концевики лифтов: MIN — низ, MAX — верх (при «+» вверх)
int stop_min_pins[AXIS_NUM] {M0_END_MIN_PIN, M1_END_MIN_PIN, M2_END_MIN_PIN, M3_END_MIN_PIN, -1, -1, -1, -1, -1};
int stop_max_pins[AXIS_NUM] {M0_END_MAX_PIN, M1_END_MAX_PIN, M2_END_MAX_PIN, M3_END_MAX_PIN, -1, -1, -1, -1, -1};
// РАСК: пауза между установкой DIR и первым импульсом STEP для внешних драйверов, мкс
#ifndef RASK_DIR_SETUP_US
  #define RASK_DIR_SETUP_US 10
#endif

// Вход концевика: без подтяжки для оптических концевиков с выходом 5 В (RASK_END_PULLUP в файле пинов)
#if defined(RASK_END_PULLUP) && RASK_END_PULLUP
  #define END_INPUT(P) SET_INPUT_PULLUP(P)
#else
  #define END_INPUT(P) SET_INPUT(P)
#endif

// Тормоза лифтов (HE0..HE3)
int brake_pins_def[BRAKE_NUM] {BRAKE1_PIN, BRAKE2_PIN, BRAKE3_PIN, BRAKE4_PIN};

// РАСК: USB платы (OTG_HS в режиме FS) по карте варианта MARLIN_H723ZE при запуске забирает себе
// PA8 (SOF), PA9 (VBUS) и PA10 (ID), а PA9/PA10 — это STEP/DIR 9-го мотора (ось X).
// Датчик VBUS в ядре выключен (USBD_VBUS_DETECTION_ENABLE не задан), так что USB хватает DM/DP.
// Эта карта заменяет слабую (WEAK) карту из variants/MARLIN_H723ZE/PeripheralPins.c.
#if defined(STM32H7xx) && defined(USE_USB_HS_IN_FS) && (defined(HAL_PCD_MODULE_ENABLED) || defined(HAL_HCD_MODULE_ENABLED))
const PinMap PinMap_USB_OTG_HS[] = {
  {PA_11,  USB_OTG_HS, STM_PIN_DATA(STM_MODE_AF_PP, GPIO_PULLUP, GPIO_AF_NONE)}, // USB_OTG_HS_DM
  {PA_12,  USB_OTG_HS, STM_PIN_DATA(STM_MODE_AF_PP, GPIO_PULLUP, GPIO_AF_NONE)}, // USB_OTG_HS_DP
  {NC,     NP,         0}
};
#define RASK_USB_PINMAP_OVERRIDE 1
#endif


int servo_pins[SERVO_NUM]{SERVO_C1_PIN ,SERVO_C2_PIN, SERVO_C3_PIN };

int _tool_recognise_pin[8] {TOOL0_RECOGNISE0_PIN,  TOOL0_RECOGNISE1_PIN, TOOL0_RECOGNISE2_PIN, TOOL1_RECOGNISE0_PIN,  TOOL1_RECOGNISE1_PIN, TOOL1_RECOGNISE2_PIN,  TOOL2_RECOGNISE0_PIN,  TOOL3_RECOGNISE0_PIN };

volatile long servo_counter_work[SERVO_NUM]{0,0,0};
volatile long servo_counter_work_max[SERVO_NUM]{120,120,120};
volatile long servo_counter_20ms[SERVO_NUM]{0,0,0};
volatile long servo_counter_20ms_max[SERVO_NUM]{2000,2000,2000}; //20ms


volatile long servo_open_pos[SERVO_NUM]{115,115,115};
volatile long servo_close_pos[SERVO_NUM]{136,136,136};   


int _endstop_val[AXIS_NUM]{0,0,0,0,0,0,0,0,0 }; 
int end_inv[AXIS_NUM]{0, 0, 0, 1, 1, 1, 1, 0, 0 }; 
long home_pos[AXIS_NUM]{0,  0,  0,  0,  0,  0,  0,  0,  0 }; 

long software_endstop_min[AXIS_NUM]{0,  0,  0,  0,  0,  0,  0,  0,  0 }; 
long software_endstop_max[AXIS_NUM]{1000,  1000,  1000,  1000,  1000,  1000,  1000,  1000,  1000 }; 

int home_dir_sdp[AXIS_NUM] {1,  1,  1,  1,  1,  1,  1,  1,  1 };
int motor_dir[AXIS_NUM] {1,  1,  1,  1,  1,  1,  1,  1,  1 };
//int steps_pr_mm[AXIS_NUM] { 800, 160, 240,240, 240, 240, 120, 100  };
float steps_pr_mm[AXIS_NUM] { 80, 80, 80,80, 80, 80, 40, 80, 80  };


float steps_pr_mm_orig[AXIS_NUM] { 80, 80, 80,94, 94, 94, 47, 100, 80  };
float steps_pr_mm_k[AXIS_NUM] { 1, 1, 1, 1, 1, 1, 1, 1, 1};




volatile bool do_step[AXIS_NUM]{false,false,false,false,false,false,false,false,false}; 
volatile bool _homing_need[AXIS_NUM]{false,false,false,false,false,false,false,false,false};     
volatile bool _homed[AXIS_NUM]{false,false,false,false,false,false,false,false,false};     



volatile int _vibro[AXIS_NUM]{0,  0,  0,  1,  1,  1,  1,  1,  0 }; 
volatile int vibro_ampl[AXIS_NUM] {15,  15,  15,  10,  10,  10,  10,  10,  15  };
volatile int vibro_counter[AXIS_NUM] {1,  1,  1,  1,  1,  1,  1,  1,  1  };
volatile int cur_dir[AXIS_NUM] {1,  1,  1,  1,  1,  1,  1,  1,  1  };
//#endif
int count_handl = 0;
#define DIV_VEL_ZERO 10000
StepDirDriverPos motors(step_pins, dir_pins, en_pins, stop_pins);

//#define DEBUG_STEP_DIR
#define DEBUG_STEP_DIR_TARGET 5
#define COUNT_HAND_END 300
//---------------------------- конструктор -----------------------------------
StepDirDriverPos::StepDirDriverPos (int* pinStep, int* pinDir, int* pinEn, int* pinStop) 
{
 // Serial.println("StepDirDriverPos::StepDirDriverPos");
  for (byte i=0; i<AXIS_NUM;i++)
  {

    _pinStep[i] = pinStep[i];
    _pinDir [i] = pinDir[i];
    _pinEn  [i] = pinEn[i];
    _pinStop[i] = pinStop[i];
    _pinStopMin[i] = stop_min_pins[i];
    _pinStopMax[i] = stop_max_pins[i];
    // РАСК: у 9-го мотора нет EN (-1) — к пину -1 не обращаемся
    if(PIN_OK(_pinStep[i])) { SET_OUTPUT(_pinStep[i]); WRITE(_pinStep[i], LOW); }
    if(PIN_OK(_pinDir[i]))  { SET_OUTPUT(_pinDir[i]);  WRITE(_pinDir[i], LOW); }
    if(PIN_OK(_pinEn[i]))   { SET_OUTPUT(_pinEn[i]);   WRITE(_pinEn[i], LOW); }   // LOW — драйвер включён
     
    // концевики: вход (подтяжка — RASK_END_PULLUP); -1 = концевика нет
    if(PIN_OK(_pinStop[i]))    END_INPUT(_pinStop[i]);
    if(PIN_OK(_pinStopMin[i])) END_INPUT(_pinStopMin[i]);
    if(PIN_OK(_pinStopMax[i])) END_INPUT(_pinStopMax[i]);
    _steps[i] = 0;
    //_fixStop = false;
    _divider[i] = DIV_VEL_ZERO;
    _divider_sub[i] = 0;
    _dividerCount[i] = 0;   
    _pos[i] = 0;
    
    do_step[i] = false;
    _homing_need[i] = false;


    setVelDest(2.1,i);
    setAcs(0.5f,i);
 
    _vel_prev[i] = 0;
    vibro_ampl[i] = 15;    
 
    if(home_dir_sdp[i]>0) home_pos[i] = software_endstop_max[i];
    else home_pos[i] = software_endstop_min[i];
  }

  vibro_ampl[E0_AXIS] = 30;
  // РАСК: все моторы включены (у Fabion моторы 3, 5, 7 спали до первого движения)
  pin_stop_delta_calibr = E0_DIAG_PIN;

  // РАСК: тормоза — выходы, при включении зажаты
  for(int b=0; b<BRAKE_NUM; b++)
  {
    brake_pins[b] = brake_pins_def[b];
    _brake_released[b] = false;
    if(PIN_OK(brake_pins[b])) { SET_OUTPUT(brake_pins[b]); WRITE(brake_pins[b], brake_release_level ? LOW : HIGH); }
  }

  for(int i=0; i<SERVO_NUM;i++)
  {
    if(PIN_OK(servo_pins[i])) { SET_OUTPUT(servo_pins[i]); WRITE(servo_pins[i],0); }
    servo_counter_20ms_max[i] = 2000;
    servo_counter_work_max[i] = 120;
  }

  if(PIN_OK(LASER_END1_PIN))
  {
    SET_INPUT_PULLUP(LASER_END1_PIN);
    }
  if(PIN_OK(LASER_END2_PIN))
  {
    SET_INPUT_PULLUP(LASER_END2_PIN);
    }
  if(PIN_OK(LASER_POWER_PIN))
  {
    SET_OUTPUT(LASER_POWER_PIN);
    WRITE(LASER_POWER_PIN,1);
    }
  _laser_end_val[0] = laser_blocked_level ? 0 : 1;   // нет датчика — считаем, что луч цел
  _laser_end_val[1] = laser_blocked_level ? 0 : 1;

  // Fabion: концевики шприцев (SYR_END1..3) — вход с подтяжкой к питанию.
  // Без датчика значение 1 (подтяжка), как у разомкнутого концевика.
  if(PIN_OK(SYR_END1_PIN)) SET_INPUT_PULLUP(SYR_END1_PIN);
  if(PIN_OK(SYR_END2_PIN)) SET_INPUT_PULLUP(SYR_END2_PIN);
  if(PIN_OK(SYR_END3_PIN)) SET_INPUT_PULLUP(SYR_END3_PIN);
  _syr_end_val[0] = 1;
  _syr_end_val[1] = 1;
  _syr_end_val[2] = 1;

  for(int i=0; i<8; i++)
  {
    _tool_recognise_val[i] = 1;
    // ::_tool_recognise_pin — глобальный массив пинов (у класса есть одноимённый пустой член)
    if(PIN_OK(::_tool_recognise_pin[i])) SET_INPUT_PULLUP(::_tool_recognise_pin[i]);
  }

}

// РАСК: повторно выставить режимы пинов в конце setup(): к этому моменту USB, Marlin (endstops.init)
// и периферия уже прошли инициализацию и могли перенастроить общие пины. Состояние тормозов сохраняется.
void StepDirDriverPos::late_init_pins()
{
  for (byte i=0; i<AXIS_NUM; i++)
  {
    if(PIN_OK(_pinStep[i])) { SET_OUTPUT(_pinStep[i]); WRITE(_pinStep[i], LOW); }
    if(PIN_OK(_pinDir[i]))  { SET_OUTPUT(_pinDir[i]); WRITE(_pinDir[i], cur_dir[i] ? HIGH : LOW); }
    if(PIN_OK(_pinEn[i]))   SET_OUTPUT(_pinEn[i]);
    if(PIN_OK(_pinStop[i]))    END_INPUT(_pinStop[i]);
    if(PIN_OK(_pinStopMin[i])) END_INPUT(_pinStopMin[i]);
    if(PIN_OK(_pinStopMax[i])) END_INPUT(_pinStopMax[i]);
  }
  for(int b=0; b<BRAKE_NUM; b++)
    if(PIN_OK(brake_pins[b])) SET_OUTPUT(brake_pins[b]);
  brake_apply_level();
}

long counter_steps = 0;
//------------------------------- управление коммутацией фаз
// метод должен вызываться регулярно с максимальной частотой коммутации фаз
void  StepDirDriverPos::control(byte num) {
   //Serial.println(num);



  if(do_step[num]) { 
  
  WRITE(_pinStep[num], LOW);
    do_step[num] = false; 
    //Serial.println("do_step false");
    if(num==0)
    {

      //debug_count  = -1;
    }
    
  };
  // делитель частоты коммутации
  if ( _steps[num] == 0 ) return;
  // РАСК: ось ждёт отпускания тормоза или общего старта группы
  if ( _brake_hold[num] ) return;
  //двигатель не остановлен
  _dividerCount[num]++;  
  if ( _dividerCount[num] < _divider[num] ) return;  
  else 
  { 
    _dividerCount[num]= 0;
    if(_dividerCount_sub[num] > _divider_sub[num])
    {
      _dividerCount[num]= 1;
    };
    _dividerCount_sub[num]++;
    if(_dividerCount_sub[num]==100)
    {
      _dividerCount_sub[num] = 0;
    }

  };



  if ( _steps[num] != 0 ) {
    //Serial.println("do_step true");
    //debug_count  = ring_buf_cur_count;
    WRITE(_pinStep[num], HIGH); 
    do_step[num] = true;    
    
    if(num==0)
    {
     // debug_count  = 1;

    }
  }   

  if (_steps[num] > 0) 
  { _steps[num]--; _pos[num]++; } // вращение против часовой стрелки
  else
  { _steps[num]++; _pos[num]--; }// вращение по часовой стрелке           
       
}
long prev_count = 0;
long prev_time = 0;
long prev_x = 0;
long prev_y = 0;
long prev_z = 0;
long prev_e = 0;
bool buf_work = false;


int counter_idle = 0;
long counter_rest_e = 0;
long counter_rest_e_max = 10000;
bool e_en = false;

void  StepDirDriverPos::ring_buf_control() 
{
  counter_rest_e=0;
  buf_work = true;
  ring_buf_cur = ring_buf_counter%RING_BUF_NUM;//current command all and in ring
  ring_buf_cur_line = ring_buf_time[ring_buf_cur];
  if(ring_buf_cur_count>=ring_buf_time[ring_buf_cur] && cur_prog_num == ring_buf_prog_num[ring_buf_cur] && ring_buf_counter == ring_buf_line_num[ring_buf_cur])
  {

    ring_buf_cur_count = 0;
    //when next command
  
    gotopos(ring_buf_x[ring_buf_cur], X_AXIS );
    gotopos(ring_buf_y[ring_buf_cur], Y_AXIS );
    gotopos(ring_buf_z[ring_buf_cur], ring_z_axis );
    gotopos(ring_buf_e[ring_buf_cur], ring_e_axis );


    long cur_time = ring_buf_time[ring_buf_cur];
//---------------------------------------------------------------
    long abs_x = ring_buf_x[ring_buf_cur];
    long cur_x = abs_x - prev_x;
    prev_x = abs_x;
    //debug_count = cur_x;
    if(cur_x!=0) 
    {
      setDiv(abs((float)cur_time/(float)cur_x ), X_AXIS);
      //_dividerCount[X_AXIS] = _divider[X_AXIS];
    }
    

    long abs_y = ring_buf_y[ring_buf_cur];
    long cur_y = abs_y - prev_y;
    prev_y = abs_y;

    if(cur_y!=0) 
    {
      setDiv(abs((float)cur_time/(float)cur_y) , Y_AXIS);
      //_dividerCount[Y_AXIS] = _divider[Y_AXIS];
    }
    
//---------------------------------------------------------------
    long abs_z = ring_buf_z[ring_buf_cur];
    long cur_z = abs_z - prev_z;
    prev_z = abs_z;

    if(cur_z!=0) 
    {
      setDiv(abs((float)cur_time/(float)cur_z) , ring_z_axis);
      //_dividerCount[Z_AXIS] = _divider[Z_AXIS];
    }
    
//---------------------------------------------------------------
    long abs_e = ring_buf_e[ring_buf_cur];
    long cur_e = abs_e - prev_e;
    prev_e = abs_e;
    if(cur_e!=0) 
    {
      setDiv(abs((float)cur_time/(float)cur_e) , ring_e_axis);
     // _dividerCount[E_AXIS] = _divider[E_AXIS];
    }
    


    
    //-------------------
    ring_buf_counter++;
    motors.ring_buf_all_counter_write_max = motors.ring_buf_lookup + motors.ring_buf_counter;
  }
  ring_buf_cur_count++;
  
}

long control_counter = 0;
bool servo_counter_work_en[SERVO_NUM] {false,false};
void  StepDirDriverPos::control_servo(byte num)
{
  servo_counter_20ms[num]++;
  if(servo_counter_20ms[num]>servo_counter_20ms_max[num])
  {
    servo_counter_work_en[num] = true;
    servo_counter_20ms[num] = 0L;
    if(PIN_OK(servo_pins[num])) WRITE(servo_pins[num],1);
  }

  if(servo_counter_work_en[num])
  {
    servo_counter_work[num]++;
    if(servo_counter_work[num]>servo_counter_work_max[num])
    {
      if(PIN_OK(servo_pins[num])) WRITE(servo_pins[num],0);
      servo_counter_work_en[num] = false;
      servo_counter_work[num] = 0L;
    }
  }
} 

long debug_prev_pos;
long debug_prev_count;

void  StepDirDriverPos::control() {
  //for (byte i=AXIS_NUM-1; i>0;i--){ control(i); }

  
#ifdef KINEMATIK
  if(ring_buf_en)
  {
    if(ring_buf_counter<ring_buf_end && ring_buf_counter<ring_buf_all_counter_write)
    {
      ring_buf_control();
      _programm_done = 0;
    }


    if(ring_buf_counter==ring_buf_end && _steps[0] == 0 && _steps[1] == 0 && _steps[ring_z_axis] == 0 && _steps[ring_e_axis] == 0)
    {

      _programm_done = 1;
      ring_buf_en = false;
      
      ring_buf_counter = 0;
      ring_buf_all_counter_write_max = motors.ring_buf_lookup;
    }
  }


 
/*
  if(!ring_buf_en && buf_work && _steps[0] == 0 && _steps[1] == 0 && _steps[2] == 0 && _steps[7] == 0)
  {
    buf_work = false;
    if(ring_buf_counter==ring_buf_end)
    {
      _programm_done = 1;
      
    }
    ring_buf_counter = 0;
    ring_buf_all_counter_write_max = motors.ring_buf_lookup;
  }
  */
  #endif
  control_counter++;

  control(8);
  control(7);
  control(6);
  control(5);
  control(4);
  control(3);
  control(2);
  control(1);
  control(0);

  control_servo(0);
  control_servo(1);
  control_servo(2);
  

  /*if( control_counter%10000 ==0)
  {
    debug_count =(long)( 1000000.0f/(float)(_pos[0]-debug_prev_pos));

      debug_prev_pos = _pos[0];
      debug_prev_count = control_counter;
  }*/
 wait_idle();
}
//------------------------------- запуск вращения
// инициирует поворот двигателя на заданное число шагов
void  StepDirDriverPos::step(long steps, byte num) { 

  if(num>=AXIS_NUM) return;
  const uint16_t bit = (uint16_t)(1u << num);

  if(steps==0 ) 
  {
    _steps[num]= 0; 
    _vel[num] = 0;
    _vel_prev[num] = 0;
    _brake_hold[num] = false;          // РАСК: остановленной оси ждать тормоз незачем
    group_hold_mask &= (uint16_t)~bit;
    // Fabion: остановка прерывает базирование — вернуть мягкие концевики, иначе они остались бы выключены
    if(_homing_need[num] || _homing_syr[num])
    {
      _homing_need[num] = false;
      _homing_syr[num] = false;
      software_endstop_en[num] = software_endstop_en_prev[num];
    }
    return;
  }

  // Fabion: при включённых мягких концевиках ось не двигается, пока не прошла базирование
  // (при базировании мягкие концевики на время выключаются, поэтому само базирование не блокируется)
  if(software_endstop_en[num]>0 && !_homed[num])
  {
    _steps[num] = 0;
    return;
  }

  // РАСК: в сработавший концевик не едем. При базировании можно — тогда оно сразу закончится.
  if(!_homing_need[num] && !_homing_syr[num] && end_hit_dir(num, steps > 0 ? 1 : -1))
  {
    _steps[num] = 0;
    limit_hit[num] = 1;
    return;
  }
  // РАСК: ручной режим тормозов (M592 A0) — с зажатым тормозом не едем
  const int b = brake_of_axis(num);
  if(b >= 0 && !brake_auto && !_brake_released[b])
  {
    _steps[num] = 0;
    brake_refused[num] = 1;
    return;
  }
  brake_refused[num] = 0;
  limit_hit[num] = 0;

  // одиночная команда забирает ось из ожидания общего старта группы
  if(!_group_starting) group_hold_mask &= (uint16_t)~bit;
  if(b < 0) _brake_hold[num] = false;
  brake_prepare(num);                       // отпустить тормоз; ось ждёт brake_on_delay_ms
  if(_group_starting) _brake_hold[num] = true;   // общий старт группы — отпускает group_handler()

  wake_up(num);                             // РАСК: любой мотор включается при движении


  const int new_dir = ( SIGN(steps)*motor_dir[num] < 0 ) ? 0 : 1;
  if ( new_dir != cur_dir[num] && _steps[num] != 0 )
  {
    // РАСК: смена направления на ходу — сначала остановить шаги, иначе внешний драйвер
    // может получить импульс STEP сразу после фронта DIR
    _steps[num] = 0;
  }
  if ( new_dir == 0 )//*motor_dir[num]
   {
    WRITE(_pinDir[num], LOW);
    cur_dir[num] = 0;
  }
  else 
  {
    WRITE(_pinDir[num], HIGH);
    cur_dir[num] = 1;
  }
  // РАСК: внешним драйверам нужна пауза между DIR и первым STEP (у DM542/TB6600 — до 5 мкс)
  DELAY_US(RASK_DIR_SETUP_US);
  _steps[num] = (volatile long)steps;

  if(software_endstop_en[num]>0)
  {
    if(_pos[num]+_steps[num]>= software_endstop_max[num]-1) _steps[num] = software_endstop_max[num]-1 - _pos[num];
    if(_pos[num]+_steps[num]<= software_endstop_min[num]+1) _steps[num] = software_endstop_min[num]+1 - _pos[num];
  }
}

void  StepDirDriverPos::step(float dist, byte num) {

  long d = dist_to_steps(dist,num);  
  step(d,num); 
}

void StepDirDriverPos::wake_up(byte num)
{
  if(num<AXIS_NUM && PIN_OK(_pinEn[num])) WRITE(_pinEn[num], LOW);
}

void StepDirDriverPos::wake_up_all()
{
  for (byte i=0; i<AXIS_NUM;i++) wake_up(i);
}

void StepDirDriverPos::sleep(byte num)
{
  if(num<AXIS_NUM && PIN_OK(_pinEn[num])) WRITE(_pinEn[num], HIGH);
}

void StepDirDriverPos::sleep_all()
{
  for (byte i=0; i<AXIS_NUM;i++) sleep(i);
}

void StepDirDriverPos::sleep_string(byte motors_tens[5])
{
  for (byte i=0; i<5;i++) sleep(motors_tens[i]);
}

void  StepDirDriverPos::gotopos(long int koord, byte num) {
   

	  step(koord -_pos[num],num);
}


void  StepDirDriverPos::gotopos(float pos, byte num) {
	  gotopos(dist_to_steps(pos,num),num);
}
//------------------------------ режим коммутации фаз и остановки
//void  StepDirDriverPos::setMode(byte stepMode, boolean fixStop)  {  
//  _fixStop = fixStop;
//}

//------------------------------ установка делителя частоты для коммутации фаз
void StepDirDriverPos::setPos(long int pos, byte num)  {
  _pos[num] = pos;
} 

void StepDirDriverPos::setPos(float pos, byte num)  {
   setPos(dist_to_steps(pos,num),num);
} 


void StepDirDriverPos::setDivider(long int divider, byte num)  {
  _divider[num]  = divider; 
}

void StepDirDriverPos::set_cur_k(float k, byte num)  
{
  if(k<0) k = 0.00001f;
  steps_pr_mm_k[num] = k;
  steps_pr_mm[num] =  steps_pr_mm_k[num]*steps_pr_mm_orig[num];
}


void StepDirDriverPos::setVel(volatile float vel, byte num)  
{
  volatile float vel_steps =(volatile float)(vel*steps_pr_mm[num]);

  if(vel<0.0001) _vel_dest[num] = 0.0001;
  else           _vel_dest[num] = vel_steps;

  #ifdef DEBUG_STEP_DIR
  if(num==DEBUG_STEP_DIR_TARGET)
  {
    Serial.print("set vel ");
    Serial.println((float)_vel_dest[num]);
  }

  #endif
  
  setVelIntern(_vel_dest[num],num);
}

void StepDirDriverPos::setDiv(volatile float div, byte num)  
{
  double integerPart;
  double fractionalPart;

  fractionalPart = modf(double(div), &integerPart);

  _divider[num] = (long)integerPart+1;
  _divider_sub[num] = (int)(fractionalPart*100);
}

void  StepDirDriverPos::setVelIntern(volatile float vel, byte num)
{
  volatile float _vel_ch = vel;
  if(_vel_ch==0) return;
  double div = (104616.18f/_vel_ch);//FREQ_MOTORS
   #ifdef DEBUG_STEP_DIR
  if(num==DEBUG_STEP_DIR_TARGET && count_handl == COUNT_HAND_END-1)
  {
    Serial.print("vel ");
    Serial.print((float)vel);
    Serial.print("div ");
    Serial.print(div);
    Serial.print("_vel_dest ");
    Serial.println((float)_vel_dest[DEBUG_STEP_DIR_TARGET]);
  }
  #endif
  
  if(div<MIN_DIV) div = MIN_DIV;
  _vel[num] = _vel_ch;
  setDiv(div,num);
  //_divider[num]  = (volatile long)div; 
};

void  StepDirDriverPos::setAcs(float acs, byte num)
{
  _acs[num] =  acs*steps_pr_mm[num]/1000.0f;
};

void StepDirDriverPos::setVelDest(volatile float vel, byte num)
{
  _time_ch_vel_prev[num] = micros();
  _vel_prev[num] = _vel[num];
  _vel_dest[num] =  vel*steps_pr_mm[num];
  #ifdef DEBUG_STEP_DIR  
  Serial.print("vel ");
  Serial.print((float)_vel[num]);
  Serial.print(";vel_dest ");
  Serial.println((float)_vel_dest[num]);
  #endif

};
void StepDirDriverPos::setVelDest_direct(volatile float vel, byte num)
{
  _time_ch_vel_prev[num] = micros();
  _vel_prev[num] = _vel[num];
  _vel_dest[num] =  vel;
  #ifdef DEBUG_STEP_DIR  
  Serial.print("vel ");
  Serial.print((float)_vel[num]);
  Serial.print(";vel_dest ");
  Serial.println((float)_vel_dest[num]);
  #endif

};

void  StepDirDriverPos::move_delta_z(float vel, int en)
{
    if(en == 0) 
    {
        step(0l,X_AXIS);
        step(0l,Y_AXIS);
        step(0l,Z_AXIS);
        return;
    }

    setVelDest(vel,X_AXIS);
    setVelDest(vel,Y_AXIS);
    setVelDest(vel,Z_AXIS);

    if(en>0)
    {
        step(1000000l,X_AXIS);
        step(1000000l,Y_AXIS);
        step(1000000l,Z_AXIS);
    }

    if(en<0)
    {
        step(-1000000l,X_AXIS);
        step(-1000000l,Y_AXIS);
        step(-1000000l,Z_AXIS);
    }

    return;

}
void StepDirDriverPos::set_motor_dir(int dir, byte num)  {

  motor_dir[num] = dir;
}

//----------------------------- чтение оставшихся шагов 
volatile long int* StepDirDriverPos::readSteps()  {
  //long int stp;
  //stp = _steps;
  return _steps;
}

//----------------------------- чтение текущей координаты
volatile long int* StepDirDriverPos::readPos()  {
  //long int poz;
  //poz = _poz;
  return _pos;
}
volatile long  StepDirDriverPos::readPosOne(byte num)  {
  //long int poz;
  //poz = _poz;
  return _pos[num];
}
volatile bool* StepDirDriverPos::readHoming()
{
  return _homing_need;
}

volatile bool StepDirDriverPos::readHoming_one(byte ax)
{
  return _homing_need[ax];
}

byte StepDirDriverPos::readEnd(byte num)
{
  if(!PIN_OK(_pinStop[num])) return 0;   // концевика нет
  return READ(_pinStop[num]);
}

float StepDirDriverPos::readVelDest(byte num)
{
  return _vel_dest[num];
};

float StepDirDriverPos::readVel(byte num)
{
  return _vel[num];
};
long int StepDirDriverPos::dist_to_steps(float dist, byte num)
{
   return (long int)(dist*steps_pr_mm[num]);
}

void StepDirDriverPos::home_axis(byte num)
{
  if(num >= AXIS_NUM) return;
  if(!(end_enable_mask & (1u << num))) return;   // РАСК: концевики выключены (M592 E) — базироваться не по чему
  // повторный запуск во время базирования не должен затереть сохранённый флаг мягких концевиков
  if(!_homing_need[num] && !_homing_syr[num]) software_endstop_en_prev[num] = software_endstop_en[num];
  _homing_syr[num] = false;
  _homing_need[num] = true;
  software_endstop_en[num] = 0;
  step(home_dir_sdp[num] * 10000000L,num);
}

void StepDirDriverPos::home_delta(float div_vel)
{
    setDiv(div_vel,X_AXIS);
    setDiv(div_vel,Y_AXIS);
    setDiv(div_vel,Z_AXIS);

    home_axis(X_AXIS);
    home_axis(Y_AXIS);
    home_axis(Z_AXIS);
}

void StepDirDriverPos::home_delta_calibr(float div_vel)
{
    setDiv(div_vel,X_AXIS);
    setDiv(div_vel,Y_AXIS);
    setDiv(div_vel,Z_AXIS);

    delta_calibr = true;
    step(0L,X_AXIS);
    step(0L,Y_AXIS);
    step(0L,Z_AXIS);

    software_endstop_en_prev[X_AXIS] = software_endstop_en[X_AXIS];
    software_endstop_en_prev[Y_AXIS] = software_endstop_en[Y_AXIS];
    software_endstop_en_prev[Z_AXIS] = software_endstop_en[Z_AXIS];

    software_endstop_en[X_AXIS] = 0;
    software_endstop_en[Y_AXIS] = 0;
    software_endstop_en[Z_AXIS] = 0;
    step(-home_dir_sdp[X_AXIS]*10000000L,X_AXIS);
    step(-home_dir_sdp[Y_AXIS]*10000000L,Y_AXIS);
    step(-home_dir_sdp[Z_AXIS]*10000000L,Z_AXIS);


}
void StepDirDriverPos::home_handler(byte _num)
{
  if(delta_calibr )
  {
    if(_num==0)
    {
      int end_val = PIN_OK(E0_DIAG_PIN) ? READ(pin_stop_delta_calibr) : 1;
      
        if(end_val ==0)
        {
          step(0L,X_AXIS);
          step(0L,Y_AXIS);
          step(0L,Z_AXIS);
          delta_calibr = false;
        }
      
    }
  }

      //_laser_end_val[0] = READ(LASER_END1_PIN);;
  // Fabion: какой луч ищет X, а какой Y (0 — датчик LASER_END1, 1 — LASER_END2).
  // Z ищется по лучу Y: сопло опускается на середину, найденную по Y.
  const int LASER_BEAM_X = 1;
  const int LASER_BEAM_Y = 0;
  if(delta_tcp_serach_x == 1)
  {
    if(_num==0)
    {
      //int end_val = READ(LASER_END1_PIN);
      //_laser_end_val[0] = end_val;
        if(_laser_conf[LASER_BEAM_X])
        {
          step(0L,X_AXIS);
          step(0L,Y_AXIS);
          step(0L,ring_z_axis);
          delta_tcp_serach_x = 2;
          ring_buf_en = false;
        }
      
    }
  }
  //_laser_end_val[1]= READ(LASER_END2_PIN);
  if(delta_tcp_serach_y == 1)
  {
    if(_num==0)
    {
      //int end_val = READ(LASER_END2_PIN);
      //_laser_end_val[1] = end_val;
        if(_laser_conf[LASER_BEAM_Y])
        {
          step(0L,X_AXIS);
          step(0L,Y_AXIS);
          step(0L,ring_z_axis);
          delta_tcp_serach_y = 2;
          ring_buf_en = false;
        }
      
    }
  }

  if(delta_tcp_serach_z == 1)
  {
    if(_num==0)
    {
      //int end_val = READ(LASER_END2_PIN);
      //_laser_end_val[1] = end_val;
        if(_laser_conf[LASER_BEAM_Y])
        {
          step(0L,X_AXIS);
          step(0L,Y_AXIS);
          step(0L,ring_z_axis);
          delta_tcp_serach_z = 2;
          ring_buf_en = false;
        }
      
    }
  }

  // РАСК: все концевики оси (MIN, MAX, HOME) читаются в read_endstops() — с проверкой пина на -1
  // (READ(-1) на STM32 роняет плату) и антидребезгом end_debounce_ms.
  read_endstops(_num);
  // концевик со стороны базирования (с антидребезгом)
  const bool home_hit = home_dir_sdp[_num] > 0 ? _hit_pos[_num] : _hit_neg[_num];
  const uint32_t now = millis();
  const uint32_t HOME_DEBOUNCE_MS = (uint32_t)end_debounce_ms;

  // Fabion: захват шприца — остановка по концевику штока (тот же антидребезг) или по основному концевику
  // (на РАСК шприцев нет: _homing_syr включается только командой M587 I<3|5|7> J)
  static uint32_t syr_since[AXIS_NUM] = {0};
  static bool syr_on[AXIS_NUM] = {false};
  if(_num==3 || _num==5 || _num==7)
  {
    const int k = (_num - 3) / 2;   // шприц 0..2
    if(_syr_end_val[k] != syr_end_trig_level) syr_on[_num] = false;
    else if(!syr_on[_num]) { syr_on[_num] = true; syr_since[_num] = now; }

    if(_homing_syr[_num])
    {
      const bool syr_hit  = syr_on[_num]  && (uint32_t)(now - syr_since[_num])  >= HOME_DEBOUNCE_MS;
      const bool main_hit = home_hit;
      if(syr_hit || main_hit)
      {
        _homing_syr[_num] = false;
        software_endstop_en[_num] = software_endstop_en_prev[_num];
        step(0L,_num);
        if(syr_hit && k < SERVO_NUM) servo_counter_work_max[k] = servo_close_pos[k];   // зажать шприц
      }
      return;
    }
  }

  // РАСК: концевики выключили во время базирования — база не найдётся, остановить
  if(_homing_need[_num] && !(end_enable_mask & (1u << _num)))
  {
    _homing_need[_num] = false;
    software_endstop_en[_num] = software_endstop_en_prev[_num];
    step(0L,_num);
    return;
  }

  if(_homing_need[_num])
  {
    if(home_hit)
    {
      _homing_need[_num] = false;
      _homed[_num] = true;
      step(0L,_num);
      if(home_dir_sdp[_num]==1) setPos(software_endstop_max[_num],_num);
      if(home_dir_sdp[_num]==-1) setPos(software_endstop_min[_num],_num);
      software_endstop_en[_num] = software_endstop_en_prev[_num];
      // step(-home_dir_sdp[_num]*100L,_num);       
    }
    return;
  }

  // РАСК: концевики как ограничители хода — ось, едущая в сработавший концевик, останавливается.
  // Если ось запущена групповой командой (M594) и включено M592 G1 — останавливается вся группа.
  if(_steps[_num] != 0 && !_brake_hold[_num])
  {
    const int d = _steps[_num] > 0 ? 1 : -1;
    if((d > 0 && _hit_pos[_num]) || (d < 0 && _hit_neg[_num]))
    {
      step(0L,_num);
      limit_hit[_num] = 1;
      const uint16_t bit = (uint16_t)(1u << _num);
      if(group_stop_on_limit && (group_mask & bit)) group_stop(group_mask);
    }
  }
}

//---------------------------- РАСК: концевики -----------------------------------
void StepDirDriverPos::read_endstops(byte num)
{
  auto rd = [&](int pin) -> int {
    if(!PIN_OK(pin)) return 0;              // концевика нет — «не сработал»
    int v = READ(pin) ? 1 : 0;
    if(end_inv[num]) v = !v;
    return v;
  };
  int vmin = rd(_pinStopMin[num]);
  int vmax = rd(_pinStopMax[num]);
  if(end_swap[num]) { const int t = vmin; vmin = vmax; vmax = t; }
  const int vhome = rd(_pinStop[num]);
  _end_min_val[num]  = vmin;
  _end_max_val[num]  = vmax;
  _end_home_val[num] = vhome;

  // концевик со стороны «-» и со стороны «+»: единственный (HOME) концевик стоит со стороны базирования
  const int raw_neg = vmin || (home_dir_sdp[num] < 0 && vhome);
  const int raw_pos = vmax || (home_dir_sdp[num] > 0 && vhome);
  _endstop_val[num] = home_dir_sdp[num] > 0 ? raw_pos : raw_neg;   // для телеметрии (как у Fabion)

  // антидребезг: сработавшим считается, только если держится end_debounce_ms непрерывно
  static uint32_t since_n[AXIS_NUM] = {0}, since_p[AXIS_NUM] = {0};
  static bool on_n[AXIS_NUM] = {false}, on_p[AXIS_NUM] = {false};
  const uint32_t now = millis();
  const uint32_t db = (uint32_t)(end_debounce_ms < 0 ? 0 : end_debounce_ms);
  if(!raw_neg) on_n[num] = false; else if(!on_n[num]) { on_n[num] = true; since_n[num] = now; }
  if(!raw_pos) on_p[num] = false; else if(!on_p[num]) { on_p[num] = true; since_p[num] = now; }
  _hit_neg[num] = on_n[num] && (uint32_t)(now - since_n[num]) >= db;
  _hit_pos[num] = on_p[num] && (uint32_t)(now - since_p[num]) >= db;
  // РАСК: концевики мотора выключены (M592 E) — не останавливают (показания для экрана остаются)
  if(!(end_enable_mask & (1u << num))) { _hit_neg[num] = false; _hit_pos[num] = false; }
}

bool StepDirDriverPos::end_hit_dir(byte num, int dir)
{
  if(num >= AXIS_NUM) return false;
  return dir > 0 ? _hit_pos[num] : _hit_neg[num];
}

//---------------------------- РАСК: тормоза -----------------------------------
int StepDirDriverPos::brake_of_axis(byte num)
{
  for(int b = 0; b < BRAKE_NUM; b++)
    if(brake_axis[b] == (int)num && PIN_OK(brake_pins[b])) return b;
  return -1;
}

void StepDirDriverPos::brake_write(byte b, bool released)
{
  if(b >= BRAKE_NUM) return;
  _brake_released[b] = released;
  if(released) _brake_t[b] = millis();
  _brake_idle_t[b] = millis();
  if(PIN_OK(brake_pins[b])) WRITE(brake_pins[b], (released == (brake_release_level != 0)) ? HIGH : LOW);
}

void StepDirDriverPos::brake_apply_level()
{
  for(int b = 0; b < BRAKE_NUM; b++)
    if(PIN_OK(brake_pins[b])) WRITE(brake_pins[b], (_brake_released[b] == (brake_release_level != 0)) ? HIGH : LOW);
}

void StepDirDriverPos::brake_engage_all()
{
  for(int b = 0; b < BRAKE_NUM; b++) brake_write(b, false);
}

// Перед движением оси: отпустить её тормоз. Ось ждёт (_brake_hold), пока тормоз не разожмётся.
bool StepDirDriverPos::brake_prepare(byte num)
{
  const int b = brake_of_axis(num);
  if(b < 0) return false;
  _brake_idle_t[b] = millis();
  if(!brake_auto) return false;
  if(_brake_released[b]) return false;
  _brake_hold[num] = true;          // сначала флаг ожидания, потом выход
  brake_write(b, true);
  return true;
}

// Вызывается из idle(): снимает ожидание после brake_on_delay_ms, зажимает тормоз через brake_off_delay_ms после остановки
void StepDirDriverPos::brake_handler()
{
  const uint32_t now = millis();
  for(int b = 0; b < BRAKE_NUM; b++)
  {
    const int ax = brake_axis[b];
    if(ax < 0 || ax >= AXIS_NUM || !PIN_OK(brake_pins[b])) continue;
    const uint16_t bit = (uint16_t)(1u << ax);
    const bool in_group_start = (group_hold_mask & bit) != 0;

    if(!brake_auto)
    {
      if(!in_group_start) _brake_hold[ax] = false;   // в ручном режиме тормоз не ждём
      continue;
    }
    if(!_brake_released[b])
    {
      // тормоз зажат, а ось почему-то ждёт — отпустить тормоз (например, после смены режима)
      if(_brake_hold[ax] && _steps[ax] != 0) brake_write(b, true);
      continue;
    }
    if(_brake_hold[ax] && !in_group_start && (uint32_t)(now - _brake_t[b]) >= (uint32_t)brake_on_delay_ms)
      _brake_hold[ax] = false;

    if(_steps[ax] != 0 || _brake_hold[ax] || _homing_need[ax]) _brake_idle_t[b] = now;
    else if((uint32_t)(now - _brake_idle_t[b]) >= (uint32_t)brake_off_delay_ms) brake_write(b, false);
  }
}

//---------------------------- РАСК: группы моторов -----------------------------------
// Все моторы маски стартуют одновременно: сначала у всех отпускаются тормоза,
// после общей паузы group_handler() снимает ожидание сразу у всех (с выключенными прерываниями).
static void group_finish_start(StepDirDriverPos &m, uint16_t mask)
{
  const uint32_t now = millis();
  uint16_t moving = 0;
  uint32_t need = 0;
  for(byte i = 0; i < AXIS_NUM; i++)
  {
    const uint16_t bit = (uint16_t)(1u << i);
    if(!(mask & bit)) continue;
    if(m._steps[i] == 0) { m._brake_hold[i] = false; continue; }
    moving |= bit;
    const int b = m.brake_of_axis(i);
    if(b >= 0 && m.brake_auto && m._brake_released[b])
    {
      const uint32_t passed = (uint32_t)(now - m._brake_t[b]);
      if(passed < (uint32_t)m.brake_on_delay_ms)
      {
        const uint32_t rest = (uint32_t)m.brake_on_delay_ms - passed;
        if(rest > need) need = rest;
      }
    }
  }
  m.group_hold_t = now;
  m.group_hold_need_ms = need;
  m.group_hold_mask = moving;
  m.group_mask = moving;
}

void StepDirDriverPos::group_move(uint16_t mask, float val, bool absolute, bool in_steps)
{
  _group_starting = true;
  for(byte i = 0; i < AXIS_NUM; i++)
  {
    if(!(mask & (1u << i))) continue;
    const long target = in_steps ? (long)val : dist_to_steps(val, i);
    step(absolute ? target - _pos[i] : target, i);
  }
  _group_starting = false;
  group_finish_start(*this, mask);
}

void StepDirDriverPos::group_home(uint16_t mask)
{
  _group_starting = true;
  for(byte i = 0; i < AXIS_NUM; i++)
    if(mask & (1u << i)) home_axis(i);
  _group_starting = false;
  group_finish_start(*this, mask);
}

void StepDirDriverPos::group_stop(uint16_t mask)
{
  for(byte i = 0; i < AXIS_NUM; i++)
    if(mask & (1u << i)) step(0L, i);
  group_hold_mask &= (uint16_t)~mask;
  group_mask &= (uint16_t)~mask;
}

void StepDirDriverPos::group_vel(uint16_t mask, float vel)
{
  for(byte i = 0; i < AXIS_NUM; i++)
    if(mask & (1u << i)) setVelDest(vel, i);
}

void StepDirDriverPos::group_acs(uint16_t mask, float acs)
{
  for(byte i = 0; i < AXIS_NUM; i++)
    if(mask & (1u << i)) setAcs(acs, i);
}

//---------------------------- РАСК: толчковый режим -----------------------------------
// Ход «до бесконечности»: ограничивают концевики, мягкие пределы и сторожевой таймер.
#define JOG_STEPS 1000000000L

void StepDirDriverPos::jog(uint16_t mask, int dir, bool start_cmd)
{
  dir = dir >= 0 ? 1 : -1;
  jog_last_ms = millis();
  // Повтор (без S) только продлевает сторожевой таймер и никогда не трогает с места:
  // мотор, остановленный концевиком / остановкой группы / M589 S, ждёт нового нажатия кнопки.
  if(!start_cmd) return;
  uint16_t start = 0;
  for(byte i = 0; i < AXIS_NUM; i++)
  {
    const uint16_t bit = (uint16_t)(1u << i);
    if(!(mask & bit)) continue;
    const bool running = (jog_mask & bit) && jog_dir[i] == dir && (_steps[i] != 0 || _brake_hold[i]);
    if(!running) start |= bit;
  }
  if(!start) return;

  _group_starting = true;                     // все новые моторы трогаются вместе (как M594)
  for(byte i = 0; i < AXIS_NUM; i++)
  {
    const uint16_t bit = (uint16_t)(1u << i);
    if(!(start & bit)) continue;
    step((long)dir * JOG_STEPS, i);
    if(_steps[i] != 0) { jog_mask |= bit; jog_dir[i] = (int8_t)dir; }
    else               { jog_mask &= (uint16_t)~bit; }
  }
  _group_starting = false;
  group_finish_start(*this, start);
  group_mask = jog_mask;                      // для M592 G1: концевик одного — стоп всех
}

void StepDirDriverPos::jog_stop(uint16_t mask)
{
  for(byte i = 0; i < AXIS_NUM; i++)
    if((mask & (1u << i)) && (jog_mask & (1u << i))) step(0L, i);
  jog_mask &= (uint16_t)~mask;
  group_hold_mask &= (uint16_t)~mask;
  group_mask &= (uint16_t)~mask;
}

void StepDirDriverPos::jog_handler()
{
  if(!jog_mask) return;
  // сторожевой таймер: интерфейс перестал повторять команду (кнопку отпустили, связь пропала)
  if((uint32_t)(millis() - jog_last_ms) > (uint32_t)jog_timeout_ms) { jog_stop(jog_mask); return; }
  // мотор остановился сам (концевик, M589 S, M587 S0) — снять с толчка
  for(byte i = 0; i < AXIS_NUM; i++)
  {
    const uint16_t bit = (uint16_t)(1u << i);
    if((jog_mask & bit) && _steps[i] == 0 && !_brake_hold[i]) jog_mask &= (uint16_t)~bit;
  }
}

void StepDirDriverPos::group_handler()
{
  if(group_hold_mask)
  {
    if((uint32_t)(millis() - group_hold_t) >= group_hold_need_ms)
    {
      const uint16_t m = group_hold_mask;
      hal.isr_off();                         // все оси группы трогаются в одном такте
      for(byte i = 0; i < AXIS_NUM; i++) if(m & (1u << i)) _brake_hold[i] = false;
      hal.isr_on();
      group_hold_mask = 0;
    }
  }
  if(group_mask && !group_hold_mask)
  {
    bool any = false;
    for(byte i = 0; i < AXIS_NUM; i++) if((group_mask & (1u << i)) && _steps[i] != 0) any = true;
    if(!any) group_mask = 0;
  }
}

void  StepDirDriverPos::tool_recognise()
{
  for(int i=0; i<8; i++)
    if(PIN_OK(::_tool_recognise_pin[i])) _tool_recognise_val[i] = READ(::_tool_recognise_pin[i]);
}

//---------------------------- Fabion: активные Z/E кольцевого буфера
bool StepDirDriverPos::is_ring_axis(byte num)
{
  return num==X_AXIS || num==Y_AXIS || num==ring_z_axis || num==ring_e_axis;
}

void StepDirDriverPos::set_ring_axes(int z_axis, int e_axis)
{
  if(ring_buf_en) return;                 // во время программы не переключаем
  // Моторы: 0 X, 1 Y, 2 Z1, 3 E1, 4 Z2, 5 E2, 6 Z3, 7 E3
  if(z_axis!=2 && z_axis!=4 && z_axis!=6) return;   // Z1..Z3 = моторы 2, 4, 6
  if(e_axis!=3 && e_axis!=5 && e_axis!=7) return;   // E1..E3 = моторы 3, 5, 7
  ring_z_axis = (byte)z_axis;
  ring_e_axis = (byte)e_axis;
  // буфер считает приращения от прошлого кадра — начинаем с текущего положения новых осей
  prev_z = _pos[ring_z_axis];
  prev_e = _pos[ring_e_axis];
}
// Fabion: захват шприца. Каретка поршня (мотор E1/E2/E3 = 3/5/7) едет в сторону базирования (+),
// пока не сработает концевик на каретке (нажат шток, SYR_END). Тогда она останавливается и сервопривод
// этого шприца закрывается. Если шприца нет, каретка остановится на основном концевике оси, без захвата.
void  StepDirDriverPos::home_axis_syr_close(byte num)
{
  if(num!=3 && num!=5 && num!=7) return;
  if(!_homing_need[num] && !_homing_syr[num]) software_endstop_en_prev[num] = software_endstop_en[num];
  _homing_need[num] = false;
  _homing_syr[num] = true;
  software_endstop_en[num] = 0;
  step(home_dir_sdp[num] * 10000000L,num);
}
//---------------------------- Fabion: базирование всех осей
void StepDirDriverPos::home_all_cartesian(float div_vel)
{
  step(0L,X_AXIS); step(0L,Y_AXIS);
  for(byte i=2; i<=6; i+=2) { setDiv(div_vel,i); home_axis(i); }   // Z1, Z2, Z3 = моторы 2, 4, 6
  home_seq_stage = 1;                     // ждём Z1..Z3
}

void StepDirDriverPos::home_seq_handler()
{
  if(home_seq_stage==1 && !_homing_need[2] && !_homing_need[4] && !_homing_need[6])
  {
    setDiv(_divider[2],X_AXIS); setDiv(_divider[2],Y_AXIS);
    home_axis(X_AXIS);
    home_axis(Y_AXIS);
    home_seq_stage = 2;
  }
  else if(home_seq_stage==2 && !_homing_need[X_AXIS] && !_homing_need[Y_AXIS])
  {
    home_seq_stage = 0;
  }
}

void  StepDirDriverPos::home_handler()
{
  for (byte i=0; i<AXIS_NUM;i++){  home_handler(i); }    
}

void  StepDirDriverPos::vel_handler(byte _num)
{
    // РАСК: пока ось ждёт тормоз / старт группы — скорость с нуля, разгон начнётся после ожидания
    if(_brake_hold[_num]) {
       _vel[_num]= 0;
       _vel_prev[_num]= 0;
       _time_ch_vel_prev[_num] = _time_ch_vel;
       setDiv(DIV_VEL_ZERO, _num);
       return;
      }
    if(_steps[_num]== 0) {
       _vel[_num]= 0; 
       _vel_prev[_num]= 0; 
       _time_ch_vel_prev[_num] = _time_ch_vel;
       return;
      }
    unsigned long  _dt_time_ch_vel = _time_ch_vel-_time_ch_vel_prev[_num];

   
    
    _vel[_num]= _vel_prev[_num] +_acs[_num]*((volatile float)_dt_time_ch_vel)/1000;


    if(_vel[_num]>=_vel_dest[_num])
    {
      _vel[_num]=_vel_dest[_num];
    }

 
      
    
    setVelIntern(_vel[_num],_num);
    
}


void  StepDirDriverPos::vel_handler()
{
  _time_ch_vel = micros();

  if(ring_buf_en)
  {
    for(byte i=0; i<AXIS_NUM; i++) if(!is_ring_axis(i)) vel_handler(i);
  }
  else
  {
      for(byte i=0; i<AXIS_NUM; i++) vel_handler(i);
  }
}
void StepDirDriverPos::wait_idle()
{
  if(wait_time_counter_en==1 )
  {
    wait_time_counter++;
    if(wait_time_counter>=wait_time_counter_max)
    {
      wait_time_counter_done = 1;
      wait_time_counter_en = 0;
    }
  }
}

int laser_val_counter1 = 0;
int laser_val_counter2 = 0;
void StepDirDriverPos::idle()
{
    counter_idle++;
    if(counter_idle>100)
    {
      if(!ring_buf_en)
        {
    
            vel_handler();
      

        }
        
      counter_idle=0;
    }   

 //if(ring_buf_counter>=ring_buf_end) ring_buf_en = false;
  home_handler();
  // РАСК: тормоза лифтов и общий старт групп
  brake_handler();
  group_handler();
  jog_handler();

  #ifdef KINEMATIK
  // E1..E3 (моторы 3, 5, 7): мотор поршня отключается после простоя
  if(_steps[3]==0 && _steps[5]==0 && _steps[7]==0)
  {
    counter_rest_e++;
    if(counter_rest_e>counter_rest_e_max &&e_en )
    {
        WRITE(_pinEn[3],1);
        WRITE(_pinEn[5],1);
        WRITE(_pinEn[7],1);
        e_en = false;
    }
    
  }
  else
  {
    e_en = true;
    counter_rest_e = 0;
  }
  home_seq_handler();
  #endif

   #if NUM_BOARD == 1
  tool_recognise();
  if(PIN_OK(LASER_END1_PIN))
  {
    _laser_end_val[0] = READ(LASER_END1_PIN);
    }
  if(PIN_OK(LASER_END2_PIN))
  {
    _laser_end_val[1] = READ(LASER_END2_PIN);
  }
  // Fabion: фильтр лазеров (поиск сопла и телеметрия). Луч считается перекрытым, только когда он
  // перекрыт почти непрерывно в течение laser_filter_ms: пока перекрыт, накопитель растёт со скоростью
  // времени, пока свободен — убывает в 8 раз быстрее (нужно ~90 % времени «перекрыт»). Короткие ложные
  // срабатывания (короче laser_filter_ms) не проходят ни в поиск, ни на экран.
  // Отпускание — когда накопитель снова опустился до 0 (≈ laser_filter_ms/8). 0 — без фильтра.
  {
    static uint32_t last_us = 0;
    const uint32_t now_us = micros();
    uint32_t dt = now_us - last_us;
    last_us = now_us;
    if(dt > 5000) dt = 5000;   // после долгой паузы не прыгать
    const long W = (long)laser_filter_ms * 1000L;
    for(int b = 0; b < 2; b++)
    {
      const bool blocked = (_laser_end_val[b] == laser_blocked_level);
      if(W <= 0) { _laser_conf[b] = blocked; _laser_acc_us[b] = 0; continue; }
      long a = _laser_acc_us[b] + (blocked ? (long)dt : -8L * (long)dt);
      if(a < 0) a = 0;
      if(a > W) a = W;
      _laser_acc_us[b] = a;
      if(a >= W) _laser_conf[b] = true;
      else if(a == 0) _laser_conf[b] = false;
    }
  }

  if(PIN_OK(SYR_END1_PIN))
  {
    _syr_end_val[0] = READ(SYR_END1_PIN);
  }

  if(PIN_OK(SYR_END2_PIN))
  {
    _syr_end_val[1] = READ(SYR_END2_PIN);
  }

  if(PIN_OK(SYR_END3_PIN))
  {
    _syr_end_val[2] = READ(SYR_END3_PIN);
  }
  
  #endif
}