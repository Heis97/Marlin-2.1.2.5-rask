

// РАСК: 9 моторов — 0..3 лифты, 4..7 аутригеры, 8 ось X (внешний драйвер)
#define AXIS_NUM 9
#define BRAKE_NUM 4
#define SERVO_NUM 3
// Пин -1 = не подключён: к нему не обращаемся
#define PIN_OK(p) ((int)(p) >= 0)
#define RING_BUF_NUM 400
#define MIN_DIV  5
#include <Arduino.h>
#include "../inc/MarlinConfig.h"
#include "../module/settings.h"
#include "../module/planner.h"





class StepDirDriverPos {

  public:

    long control_counter;
    StepDirDriverPos(int* pinStep, int* pinDir, int* pinEn, int* pinStop); // конструктор
    void  control();  // управление, метод должен вызываться регулярно с максимальной частотой коммутации фаз.
    void  control_servo(byte num);  
    void  control(byte num); 
    void  ring_buf_control(); 
    void  home_axis(byte num);
    void  home_delta(float div_vel);
    void  home_delta_calibr(float div_vel);
    void  home_handler(byte num);
    void  home_handler();

    void  home_axis_syr_close(byte num);   // Fabion: каретка поршня едет до концевика штока (SYR_END) и зажимает шприц


    void  vel_handler(byte num);
    void  vel_handler();
    void  gotopos(long int koord, byte num);
    void  gotopos(float dist, byte num);
    void  step(long int steps, byte num);  // инициирует поворот двигателя на заданное число шагов
    void  step(float dist, byte num);  // инициирует поворот двигателя на заданное число шагов
    void  setPos(long int pos, byte num); 
    void  setPos(float dist, byte num); 
    void  setDivider(long int divider, byte num);  // установка делителя частоты для коммутации фаз
    void  set_cur_k(float k, byte num);
    void  setVel(float vel, byte num);
    void  setDiv(float div, byte num);
    void  setVelIntern(volatile float vel, byte num);
    void setVelDest(volatile float vel, byte num);
    void setVelDest_direct(volatile float vel, byte num);
    void  setAcs(float acs, byte num);
    void move_delta_z(float vel,int en);
    
    void  set_motor_dir(int dir, byte num);
    volatile long int* readSteps();
    volatile long int* readPos();
    volatile long readPosOne(byte num);
    volatile bool* readHoming();
    volatile bool readHoming_one(byte ax);
    long int dist_to_steps(float dist, byte num);
    byte readEnd(byte num);
    float readVelDest(byte num);
    float readVel(byte num);
    void idle();
    void wait_idle();

    void wake_up(byte num);
    void wake_up_all();
    void sleep(byte num);
    void sleep_all();
    void sleep_string(byte motors_tens[5]);

    void  tool_recognise();

    //---------------- РАСК: концевики MIN/MAX/HOME, тормоза, группы ----------------
    // Концевик в направлении движения dir (+1/-1) сработал (с антидребезгом)
    bool  end_hit_dir(byte num, int dir);
    void  read_endstops(byte num);
    // Тормоза: b = 0..3. released = true — тормоз отпущен
    void  brake_write(byte b, bool released);
    void  brake_handler();
    bool  brake_prepare(byte num);       // перед движением: отпустить тормоз оси; true — тормоз только что отпущен
    int   brake_of_axis(byte num);       // номер тормоза оси или -1
    void  brake_engage_all();
    void  brake_apply_level();           // переписать выходы после смены уровня
    void  late_init_pins();              // в конце setup(): заново выставить режимы пинов моторов, концевиков, тормозов
    // Группы: mask — биты моторов (лифты 0x0F, аутригеры 0xF0, X 0x100)
    void  group_move(uint16_t mask, float val, bool absolute, bool in_steps);
    void  group_home(uint16_t mask);
    void  group_stop(uint16_t mask);
    void  group_vel(uint16_t mask, float vel);
    void  group_acs(uint16_t mask, float acs);
    void  group_handler();
    // Толчковый режим (M595): мотор едет, пока приходят повторы команды; без повторов jog_timeout_ms — стоп
    void  jog(uint16_t mask, int dir, bool start);   // start=false — только продлить таймер
    void  jog_stop(uint16_t mask);
    void  jog_handler();
    volatile uint16_t jog_mask = 0;           // моторы в толчковом режиме
    volatile int8_t   jog_dir[AXIS_NUM]{};    // направление толчка: +1 / -1
    volatile uint32_t jog_last_ms = 0;        // время последнего повтора M595
    volatile int jog_timeout_ms = 400;        // M595 W<мс>

    volatile int  _end_min_val[AXIS_NUM]{};   // состояние концевиков (1 — сработал, после инверсии E, без антидребезга) — для экрана
    volatile int  _end_max_val[AXIS_NUM]{};
    volatile int  _end_home_val[AXIS_NUM]{};
    volatile bool _hit_neg[AXIS_NUM]{};       // сработал концевик со стороны «-» (с антидребезгом)
    volatile bool _hit_pos[AXIS_NUM]{};       // сработал концевик со стороны «+»
    volatile int  limit_hit[AXIS_NUM]{};      // ось остановлена концевиком (сбрасывается при новом движении)
    int   end_swap[AXIS_NUM]{};               // M587 I<n> G1 — поменять местами MIN и MAX
    volatile int end_debounce_ms = 20;        // M592 B<мс>
    // M592 E<маска> — у каких моторов концевики останавливают движение (бит n — мотор n, по умолчанию все).
    // У мотора с выключенными концевиками нет упоров, и базирование запрещено. Индикаторы концевиков работают.
    volatile uint16_t end_enable_mask = (uint16_t)((1u << AXIS_NUM) - 1);

    int   brake_pins[BRAKE_NUM]{};
    int   brake_axis[BRAKE_NUM]{0, 1, 2, 3};  // M592 I<тормоз> X<мотор>
    volatile bool _brake_released[BRAKE_NUM]{};
    volatile uint32_t _brake_t[BRAKE_NUM]{};       // когда тормоз отпущен
    volatile uint32_t _brake_idle_t[BRAKE_NUM]{};  // когда ось последний раз двигалась
    volatile bool _brake_hold[AXIS_NUM]{};    // ось ждёт, пока отпустится тормоз (ISR не шагает)
    volatile int brake_release_level = 1;     // M592 L — уровень выхода, при котором тормоз ОТПУЩЕН
    volatile int brake_auto = 1;              // M592 A — 1: тормоз сам отпускается перед движением и зажимается после
    volatile int brake_on_delay_ms = 200;     // M592 D — пауза после отпускания до начала движения
    volatile int brake_off_delay_ms = 300;    // M592 T — пауза после остановки до зажатия
    volatile int brake_refused[AXIS_NUM]{};   // ручной режим: движение отклонено, т.к. тормоз зажат

    volatile uint16_t group_mask = 0;         // моторы, запущенные последней групповой командой
    volatile uint16_t group_hold_mask = 0;    // моторы группы, ждущие общего старта
    volatile uint32_t group_hold_t = 0;
    volatile uint32_t group_hold_need_ms = 0;
    volatile int group_stop_on_limit = 1;     // M592 G — концевик одного мотора группы останавливает всю группу
    bool _group_starting = false;

    // Fabion: какие моторы ведёт кольцевой буфер вместо Z и E.
    // Моторы: 0 X, 1 Y, 2 Z1, 3 E1, 4 Z2, 5 E2, 6 Z3, 7 E3. M588 K<z> L<e>
    void  set_ring_axes(int z_axis, int e_axis);
    bool  is_ring_axis(byte num);
    volatile byte ring_z_axis = 2;
    volatile byte ring_e_axis = 3;   // E1

    // Fabion: базирование всех осей (M589 X): сначала Z1..Z3, затем X,Y
    void  home_all_cartesian(float div_vel);
    void  home_seq_handler();
    volatile int home_seq_stage = 0;

    long cur_prog_num = 0;


 
    int _laser_end_val[2]{ }; 
    int _syr_end_val[3]{ }; 

    int _tool_recognise_val[8]{}; 
    int software_endstop_en_prev[AXIS_NUM]{ }; 
    int software_endstop_en[AXIS_NUM]{ }; 
    long software_endstop_min[AXIS_NUM]{ }; 
    long software_endstop_max[AXIS_NUM]{ }; 

    volatile int _vibro[AXIS_NUM]{ }; 
    volatile int vibro_ampl[AXIS_NUM] { };
    volatile int vibro_counter[AXIS_NUM] {};
    volatile int cur_dir[AXIS_NUM] {};
      
    volatile long ring_buf_line_num[RING_BUF_NUM]{ }; 
    volatile long ring_buf_prog_num[RING_BUF_NUM]{ }; 
    volatile long ring_buf_x[RING_BUF_NUM]{ }; 
    volatile long ring_buf_y[RING_BUF_NUM]{ }; 
    volatile long ring_buf_z[RING_BUF_NUM]{ }; 
    volatile long ring_buf_e[RING_BUF_NUM]{ }; 
    volatile long ring_buf_time[RING_BUF_NUM]{ }; 
    volatile long ring_buf_dividerCount[RING_BUF_NUM]{ }; 
    volatile int ring_buf_dividerCount_sub[RING_BUF_NUM]{ }; 

    volatile long ring_buf_command_counter = 0;
    volatile long ring_buf_counter = 0;
    volatile long ring_buf_lookup = 200;
    volatile long ring_buf_end = 0;
    volatile long ring_buf_cur_count = 0;
    volatile long ring_buf_cur_line = 0;

    volatile bool delta_calibr = false;

    volatile int delta_tcp_serach_x = 0;
    volatile int delta_tcp_serach_y = 0;
    volatile int delta_tcp_serach_z = 0;
    // Fabion: уровень датчика лазера, когда луч ПЕРЕКРЫТ (у датчиков Fabion — 1). Задаёт шлюз: M589 L<0|1>
    volatile int laser_blocked_level = 1;
    // Fabion: фильтр лазеров при поиске сопла, мс (M589 F<мс>), и его состояние
    volatile int laser_filter_ms = 30;
    volatile bool _laser_conf[2]{};      // луч перекрыт (после фильтра)
    volatile long _laser_acc_us[2]{};
    // для телеметрии: уровень луча после фильтра (одиночные ложные срабатывания не показываются)
    int laser_shown(int b) { return _laser_conf[b] ? laser_blocked_level : (laser_blocked_level ? 0 : 1); }
    // Fabion: уровень концевика штока шприца (SYR_END) при срабатывании. Задаёт шлюз: M589 J<0|1>
    volatile int syr_end_trig_level = 1;
    // Fabion: идёт подъезд каретки поршня к штоку (M587 I<мотор E> J)
    volatile bool _homing_syr[AXIS_NUM]{};

    volatile long debug_count = 0;

    volatile unsigned long ring_buf_all_counter = 0;
    volatile unsigned long ring_buf_all_counter_write = 0;
    volatile unsigned long ring_buf_all_counter_write_max = 0;
    int ring_buf_cur = 0;
    volatile bool ring_buf_en = false;

    volatile long wait_time_counter = 0;
    volatile long wait_time_counter_max = 0;
    volatile int wait_time_counter_en = 0;
    volatile int wait_time_counter_done = 0;

    volatile long _steps[AXIS_NUM]{};// оставшееся число шагов 
    volatile long _pos[AXIS_NUM]{}; 
      
    // boolean _fixStop[AXIS_NUM];  // признак фиксации положения при остановке
    
    volatile  long  _dividerCount[AXIS_NUM]{};  
    volatile  int  _dividerCount_sub[AXIS_NUM]{};  
    byte pin_stop_delta_calibr;
    unsigned long  _time_ch_vel;  
    unsigned long  _time_ch_vel_prev[AXIS_NUM]{}; 

    
    volatile  int  _programm_done = 0;


    volatile  long  _divider[AXIS_NUM]{};  
    volatile  int  _divider_sub[AXIS_NUM]{}; 
    volatile float  _vel[AXIS_NUM]{};  
    volatile float  _vel_dest[AXIS_NUM]{};
    volatile float  _vel_prev[AXIS_NUM]{}; 
    volatile bool _homing_need[AXIS_NUM]{};
    
    int debug_val = 1;

    volatile float  _acs[AXIS_NUM]{};  
    int  _pinStop [AXIS_NUM]{};
    volatile int _endstop_val [AXIS_NUM]{};
    bool  end_inv [AXIS_NUM]{};
    float steps_pr_mm [AXIS_NUM]{};
    int home_dir_sdp[AXIS_NUM] {};
    long home_pos[AXIS_NUM]{};

    
    volatile long servo_counter_20ms[SERVO_NUM]{};
    volatile long servo_counter_work[SERVO_NUM]{};
    volatile long servo_counter_20ms_max[SERVO_NUM]{};
    volatile long servo_counter_work_max[SERVO_NUM]{};

    // Fabion: положения сервоприводов захвата (тики по 10 мкс), задаёт шлюз из настроек: M587 I<серво> U<закрыт> O<открыт>
    volatile long servo_close_pos[SERVO_NUM]{136, 136, 136};
    volatile long servo_open_pos[SERVO_NUM]{115, 115, 115};
int _tool_recognise_pin[8] {};

    int  _pinStopMin[AXIS_NUM]{};
    int  _pinStopMax[AXIS_NUM]{};

  private:
    int _pinStep[AXIS_NUM]{};
    int  _pinDir[AXIS_NUM]{};
    int  _pinEn [AXIS_NUM]{};
    

      
      //long int koord[AXIS_NUM]{};     
      


      
      

} ;
extern StepDirDriverPos motors;